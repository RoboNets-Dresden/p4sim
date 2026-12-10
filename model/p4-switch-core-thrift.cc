/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

// The Thrift server of a switch, with its services guarded. Each switch runs a
// server of its own, in a thread of its own, as BMv2's simple_switch does; its
// services are registered before that thread starts. Their handlers keep a
// plain pointer to the switch, so every service is registered behind a
// processor that runs a call only while the switch is alive, under one lock.
// Before a switch is destroyed, it stops its server, which then takes no client,
// and its services under the same lock (a call that runs then finishes first);
// then the threads of the server end. The
// processor also marks the call in its thread, which is outside the simulation
// (P4SwitchCore::GetRuntimeCallSwitch()).

#include "ns3/log.h"
#include "ns3/p4-switch-core.h"

#include <atomic>
#include <bm/SimplePre.h>
#include <bm/SimplePreLAG.h>
#include <bm/Standard.h>
#include <cstdlib>
#include <future>
#include <iostream>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thrift/TApplicationException.h>
#include <thrift/TProcessor.h>
#include <thrift/processor/TMultiplexedProcessor.h>
#include <thrift/protocol/TBinaryProtocol.h>
#include <thrift/server/TThreadedServer.h>
#include <thrift/transport/TBufferTransports.h>
#include <thrift/transport/TServerSocket.h>
#include <utility>

NS_LOG_COMPONENT_DEFINE("P4SwitchCoreThrift");

// The handlers of BMv2's own services (src/bm_runtime), which its server
// registers for every switch
namespace bm_runtime
{
namespace standard
{
std::shared_ptr<StandardIf> get_handler(bm::SwitchWContexts* sw);
} // namespace standard

namespace simple_pre
{
std::shared_ptr<SimplePreIf> get_handler(bm::SwitchWContexts* sw);
} // namespace simple_pre

namespace simple_pre_lag
{
std::shared_ptr<SimplePreLAGIf> get_handler(bm::SwitchWContexts* sw);
} // namespace simple_pre_lag
} // namespace bm_runtime

namespace ns3
{

namespace
{

/// Held while a Thrift call runs, and while a switch stops its services. Never
/// destroyed: the server threads may outlive the static objects at exit.
std::mutex&
ThriftMutex()
{
    static auto* mutex = new std::mutex;
    return *mutex;
}

/// The IDs of the switches whose Thrift services run calls (under ThriftMutex())
std::set<uint64_t>&
LiveSwitches()
{
    static auto* live = new std::set<uint64_t>;
    return *live;
}

/// The ID of the next switch that starts its Thrift services (under ThriftMutex())
uint64_t g_nextThriftId = 1;

/// The switch whose call this thread runs (P4SwitchCore::GetRuntimeCallSwitch())
thread_local P4SwitchCore* g_runtimeCallSwitch = nullptr;

/// Marks the call of a switch in this thread, while it exists
class RuntimeCallScope
{
  public:
    explicit RuntimeCallScope(P4SwitchCore* core)
        : m_previous(g_runtimeCallSwitch)
    {
        g_runtimeCallSwitch = core;
    }

    ~RuntimeCallScope()
    {
        g_runtimeCallSwitch = m_previous;
    }

    RuntimeCallScope(const RuntimeCallScope&) = delete;
    RuntimeCallScope& operator=(const RuntimeCallScope&) = delete;

  private:
    P4SwitchCore* m_previous; ///< the switch marked before
};

/// A Thrift processor that runs a call only while its switch is alive
class GuardedProcessor : public apache::thrift::TProcessor
{
  public:
    /**
     * \param processor the processor of the service
     * \param core the switch
     * \param id the ID of the switch
     */
    GuardedProcessor(std::shared_ptr<apache::thrift::TProcessor> processor,
                     P4SwitchCore* core,
                     uint64_t id)
        : m_processor(std::move(processor)),
          m_core(core),
          m_id(id)
    {
    }

    bool process(std::shared_ptr<apache::thrift::protocol::TProtocol> in,
                 std::shared_ptr<apache::thrift::protocol::TProtocol> out,
                 void* connectionContext) override
    {
        std::lock_guard<std::mutex> lock(ThriftMutex());
        if (LiveSwitches().count(m_id) == 0)
        {
            return ReplyDestroyed(in, out);
        }
        RuntimeCallScope call(m_core);
        return m_processor->process(in, out, connectionContext);
    }

  private:
    /// Reads the call and answers it with an exception, as a Thrift processor
    /// answers a call it cannot run
    static bool ReplyDestroyed(std::shared_ptr<apache::thrift::protocol::TProtocol> in,
                               std::shared_ptr<apache::thrift::protocol::TProtocol> out)
    {
        std::string name;
        apache::thrift::protocol::TMessageType type;
        int32_t seqid = 0;
        in->readMessageBegin(name, type, seqid);
        in->skip(apache::thrift::protocol::T_STRUCT);
        in->readMessageEnd();
        in->getTransport()->readEnd();
        if (type == apache::thrift::protocol::T_ONEWAY)
        {
            return true;
        }
        apache::thrift::TApplicationException error(
            apache::thrift::TApplicationException::INTERNAL_ERROR,
            "the P4sim switch of this Thrift port was destroyed");
        out->writeMessageBegin(name, apache::thrift::protocol::T_EXCEPTION, seqid);
        error.write(out.get());
        out->writeMessageEnd();
        out->getTransport()->writeEnd();
        out->getTransport()->flush();
        return true;
    }

    std::shared_ptr<apache::thrift::TProcessor> m_processor; ///< the processor of the service
    P4SwitchCore* m_core;                                    ///< the switch
    uint64_t m_id;                                           ///< the ID of the switch
};

/// Tells P4SwitchCore::ServeThrift() that the server listens, or why it does not
class ServerStart : public apache::thrift::server::TServerEventHandler
{
  public:
    /// @param where the switch and the port, for the message of a failure
    explicit ServerStart(std::string where)
        : m_where(std::move(where))
    {
    }

    /// @return the result: an empty string once the server listens, otherwise why not
    std::future<std::string> GetResult()
    {
        return m_result.get_future();
    }

    /// The server listens (Thrift calls it once it has bound its port)
    void preServe() override
    {
        Set("");
    }

    /**
     * The server ended
     * @param error why, or an empty string if it was stopped
     */
    void Ended(const std::string& error)
    {
        if (!m_set)
        {
            Set(error.empty() ? "it ended before it listened" : error);
            return;
        }
        if (!error.empty())
        {
            // It may have left its port open and its connections running, or
            // closed its port while the simulation goes on: end the process, as
            // an exception did in the thread of BMv2's server
            std::cerr << "P4sim: the Thrift server of " << m_where << " failed: " << error
                      << std::endl;
            std::abort();
        }
    }

  private:
    /// @param result the result of GetResult()
    void Set(const std::string& result)
    {
        m_set = true;
        m_result.set_value(result);
    }

    std::promise<std::string> m_result; ///< see GetResult()
    bool m_set{false};                  ///< m_result is set; only the server's thread uses it
    std::string m_where;                ///< the switch and the port
};

} // namespace

P4SwitchCore*
P4SwitchCore::GetRuntimeCallSwitch()
{
    return g_runtimeCallSwitch;
}

void
P4SwitchCore::GuardThriftServices()
{
    NS_LOG_FUNCTION(this);
    {
        std::lock_guard<std::mutex> lock(ThriftMutex());
        m_thriftId = g_nextThriftId++;
        LiveSwitches().insert(m_thriftId);
    }
    // BMv2's services, as bm_runtime::serve() registers them
    AddThriftService("standard",
                     std::make_shared<bm_runtime::standard::StandardProcessor>(
                         bm_runtime::standard::get_handler(this)));
    if (get_cxt_component<bm::McSimplePre>(0) != nullptr)
    {
        AddThriftService("simple_pre",
                         std::make_shared<bm_runtime::simple_pre::SimplePreProcessor>(
                             bm_runtime::simple_pre::get_handler(this)));
    }
    if (get_cxt_component<bm::McSimplePreLAG>(0) != nullptr)
    {
        AddThriftService("simple_pre_lag",
                         std::make_shared<bm_runtime::simple_pre_lag::SimplePreLAGProcessor>(
                             bm_runtime::simple_pre_lag::get_handler(this)));
    }
    AddThriftServices();
}

void
P4SwitchCore::AddThriftService(const std::string& name,
                               std::shared_ptr<apache::thrift::TProcessor> processor)
{
    NS_LOG_FUNCTION(this << name);
    NS_ASSERT_MSG(m_thriftProcessor, "AddThriftService() before ServeThrift()");
    m_thriftProcessor->registerProcessor(
        name,
        std::make_shared<GuardedProcessor>(std::move(processor), this, m_thriftId));
}

void
P4SwitchCore::ServeThrift(int port)
{
    NS_LOG_FUNCTION(this << port);
    using namespace apache::thrift;
    // As bm_runtime::serve() does, but with the services registered before the
    // thread starts: no call can come before them
    m_thriftProcessor = std::make_shared<TMultiplexedProcessor>();
    GuardThriftServices();
    m_thriftServer = std::make_shared<server::TThreadedServer>(
        m_thriftProcessor,
        std::make_shared<transport::TServerSocket>(port),
        std::make_shared<transport::TBufferedTransportFactory>(),
        std::make_shared<protocol::TBinaryProtocolFactory>());
    std::ostringstream where;
    where << "switch ID " << m_p4SwitchId << " (port " << port << ")";
    auto start = std::make_shared<ServerStart>(where.str());
    m_thriftServer->setServerEventHandler(start);
    std::future<std::string> listens = start->GetResult();
    std::atomic<bool>* stopped = &m_thriftStopped;
    m_thriftThread = std::thread([server = m_thriftServer, start, stopped]() {
        try
        {
            server->serve();
            // serve() returns when it is stopped, but also when it cannot take
            // a client any more (accept() fails, for instance without a free
            // file descriptor)
            start->Ended(*stopped ? "" : "it stopped taking clients");
        }
        catch (const std::exception& e)
        {
            start->Ended(e.what());
        }
    });
    std::string error = listens.get();
    if (!error.empty())
    {
        m_thriftThread.join();
        NS_FATAL_ERROR("Switch ID " << m_p4SwitchId << ": the Thrift server cannot listen on port "
                                    << port << ": " << error);
    }
}

void
P4SwitchCore::StopThriftServices()
{
    NS_LOG_FUNCTION(this);
    NS_ASSERT_MSG(GetRuntimeCallSwitch() == nullptr, "StopThriftServices() in a runtime call");
    // Before the server stops, so that its thread knows that it was stopped
    m_thriftStopped = true;
    // The server first: it takes no client any more, and interrupts the reads of
    // its connections, also one that a call waits for under the lock
    if (m_thriftThread.joinable())
    {
        m_thriftServer->stop();
    }
    {
        // Waits for a call that runs now
        std::lock_guard<std::mutex> lock(ThriftMutex());
        LiveSwitches().erase(m_thriftId);
    }
    // Then the server closes its port and its connections, and their threads end
    if (m_thriftThread.joinable())
    {
        m_thriftThread.join();
    }
}

} // namespace ns3
