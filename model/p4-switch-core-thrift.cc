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
// processor that runs a call only while the switch is alive, under a lock of
// the switch's own: a client that stops in the middle of a call holds up the
// calls of its switch alone. Before a switch is destroyed, it stops its server,
// which then takes no client and interrupts its connections, shuts down the
// connection of the call that runs (which may wait for its client to send the
// rest of the call or to read the reply), and stops its services under the
// same lock (the call that runs then ends first); then the threads of the
// server end. The processor also marks the call in its thread, which is
// outside the simulation (P4SwitchCore::GetRuntimeCallSwitch()).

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
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <thrift/TApplicationException.h>
#include <thrift/TProcessor.h>
#include <thrift/processor/TMultiplexedProcessor.h>
#include <thrift/protocol/TBinaryProtocol.h>
#include <thrift/server/TThreadedServer.h>
#include <thrift/transport/TBufferTransports.h>
#include <thrift/transport/TServerSocket.h>
#include <thrift/transport/TSocket.h>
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

/// The guard of the Thrift services of a switch, which the switch shares with
/// the processors of its services
struct P4SwitchCore::ThriftGuard
{
    std::mutex mutex; ///< held while a call runs, and while the switch stops its services
    bool live{true};  ///< the switch runs calls (under mutex)
    /// For the two below. Taken alone, or by a call under mutex; never the
    /// other way round.
    std::mutex socketMutex;
    int callSocket{-1};   ///< the socket of the call that runs now, or -1
    bool stopping{false}; ///< StopThriftServices() has begun
};

/// A Thrift processor that runs a call only while its switch is alive
class P4SwitchCore::GuardedProcessor : public apache::thrift::TProcessor
{
  public:
    /**
     * \param processor the processor of the service
     * \param core the switch
     * \param guard the guard of the switch's services
     */
    GuardedProcessor(std::shared_ptr<apache::thrift::TProcessor> processor,
                     P4SwitchCore* core,
                     std::shared_ptr<ThriftGuard> guard)
        : m_processor(std::move(processor)),
          m_core(core),
          m_guard(std::move(guard))
    {
    }

    bool process(std::shared_ptr<apache::thrift::protocol::TProtocol> in,
                 std::shared_ptr<apache::thrift::protocol::TProtocol> out,
                 void* connectionContext) override
    {
        std::lock_guard<std::mutex> lock(m_guard->mutex);
        if (!m_guard->live)
        {
            return ReplyDestroyed(in, out);
        }
        CallSocketScope connection(*m_guard, SocketOf(*out));
        RuntimeCallScope call(m_core);
        return m_processor->process(in, out, connectionContext);
    }

  private:
    /// Makes the socket of a call known to StopThriftServices() while the call
    /// runs; shuts it down at once if the switch stops already
    class CallSocketScope
    {
      public:
        CallSocketScope(ThriftGuard& guard, int fd)
            : m_guard(guard)
        {
            std::lock_guard<std::mutex> lock(m_guard.socketMutex);
            m_guard.callSocket = fd;
            if (m_guard.stopping && fd >= 0)
            {
                ::shutdown(fd, SHUT_RDWR);
            }
        }

        ~CallSocketScope()
        {
            std::lock_guard<std::mutex> lock(m_guard.socketMutex);
            m_guard.callSocket = -1;
        }

        CallSocketScope(const CallSocketScope&) = delete;
        CallSocketScope& operator=(const CallSocketScope&) = delete;

      private:
        ThriftGuard& m_guard; ///< the guard of the switch
    };

    /// The socket of the connection that \p out writes to, as the server
    /// builds it (a buffered transport over a socket); -1 for another transport
    static int SocketOf(apache::thrift::protocol::TProtocol& out)
    {
        using namespace apache::thrift::transport;
        std::shared_ptr<TTransport> transport = out.getTransport();
        if (auto buffered = std::dynamic_pointer_cast<TBufferedTransport>(transport))
        {
            transport = buffered->getUnderlyingTransport();
        }
        auto tsocket = std::dynamic_pointer_cast<TSocket>(transport);
        return tsocket ? static_cast<int>(tsocket->getSocketFD()) : -1;
    }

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
    std::shared_ptr<ThriftGuard> m_guard;                    ///< the guard of the switch
};

P4SwitchCore*
P4SwitchCore::GetRuntimeCallSwitch()
{
    return g_runtimeCallSwitch;
}

void
P4SwitchCore::GuardThriftServices()
{
    NS_LOG_FUNCTION(this);
    m_thriftGuard = std::make_shared<ThriftGuard>();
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
        std::make_shared<GuardedProcessor>(std::move(processor), this, m_thriftGuard));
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
    // On all addresses, as BMv2's server, unless the switch has one
    auto socket = m_thriftAddress.empty()
                      ? std::make_shared<transport::TServerSocket>(port)
                      : std::make_shared<transport::TServerSocket>(m_thriftAddress, port);
    m_thriftServer = std::make_shared<server::TThreadedServer>(
        m_thriftProcessor,
        socket,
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
        NS_FATAL_ERROR("Switch ID "
                       << m_p4SwitchId << ": the Thrift server cannot listen on port " << port
                       << (m_thriftAddress.empty() ? "" : " of " + m_thriftAddress) << ": "
                       << error);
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
    if (m_thriftGuard)
    {
        {
            // A call of this switch that runs now ends: it may wait for its
            // client to send the rest of the call, which the server interrupts,
            // but also for its client to read the reply, which it does not
            std::lock_guard<std::mutex> lock(m_thriftGuard->socketMutex);
            m_thriftGuard->stopping = true;
            if (m_thriftGuard->callSocket >= 0)
            {
                ::shutdown(m_thriftGuard->callSocket, SHUT_RDWR);
            }
        }
        // Waits for that call
        std::lock_guard<std::mutex> lock(m_thriftGuard->mutex);
        m_thriftGuard->live = false;
    }
    // Then the server closes its port and its connections, and their threads end
    if (m_thriftThread.joinable())
    {
        m_thriftThread.join();
    }
}

} // namespace ns3
