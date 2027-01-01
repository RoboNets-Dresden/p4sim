// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2027 TU Dresden. Author: Mingyu Ma <mingyu.ma@tu-dresden.de>

/*
 * The trace PacketDrop of a switch: every packet that the P4 pipeline drops is
 * reported once, with the reason, its ports, its length and its BMv2 id, and no
 * other packet is.
 *
 * - The P4 program drops frames in the ingress and in the egress (v1model, also
 *   on the VOQ path, PSA, the pipeline core; PNA in its main control).
 * - A full input buffer drops arriving frames, each also reported by MacRxDrop,
 *   and resubmitted and recirculated ones.
 * - Full output queues drop the arriving packet or a queued one, each also
 *   reported by QueueDrop (v1model with strict priority and with a PIFO, PSA,
 *   PNA), and so do the buffers of the traffic manager, each also reported by
 *   its trace Drop. The switch sends the same frames at the same times without
 *   a sink.
 * - A port without an output queue drops a frame while it is busy.
 * - A frame to a multicast group without ports goes nowhere; a clone request
 *   without a destination is no drop.
 * - A frame that goes back into the pipeline without end is dropped.
 * - The log of P4SwitchCore has one line for each drop.
 */

#include "ns3/core-module.h"
#include "ns3/eth-net-device.h"
#include "ns3/network-module.h"
#include "ns3/p4-core-v1model.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/p4-traffic-manager.h"
#include "ns3/p4sim-ns3-compat.h"
#include "ns3/switched-ethernet-channel.h"
#include "ns3/test.h"

#include <bm/bm_sim/simple_pre_lag.h>
#include <functional>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using namespace ns3;

namespace
{

constexpr uint32_t HEADER = 14;                        ///< bytes of an Ethernet header
constexpr uint32_t NO_PORT = P4DropTraceInfo::NO_PORT; ///< no egress port yet

/// A PacketDrop as it fired
struct Drop
{
    Time time;            ///< when
    P4DropTraceInfo info; ///< what it reported
};

/// A drop that another trace reported
struct OtherDrop
{
    Time time;         ///< when
    uint32_t bytes;    ///< the length of the packet
    uint8_t reason{0}; ///< the traffic manager: TmDropReason
};

/// A frame that reached a host
struct Arrival
{
    Time time;      ///< when
    uint32_t host;  ///< which host
    uint32_t bytes; ///< its length

    /// \param o another arrival
    /// \return the same frame at the same time
    bool operator==(const Arrival& o) const
    {
        return std::tie(time, host, bytes) == std::tie(o.time, o.host, o.bytes);
    }
};

/// Records a PacketDrop
void
RecordDrop(std::vector<Drop>* drops, const P4DropTraceInfo& info)
{
    drops->push_back({Simulator::Now(), info});
}

/// Records a MacRxDrop
void
RecordMacRxDrop(std::vector<OtherDrop>* drops, Ptr<const Packet> frame)
{
    drops->push_back({Simulator::Now(), frame->GetSize(), 0});
}

/// Records a Drop of the traffic manager
void
RecordTmDrop(std::vector<OtherDrop>* drops,
             uint8_t reason,
             uint32_t /* inPort */,
             uint32_t /* outPort */,
             uint8_t /* priority */,
             uint32_t sizeBytes)
{
    drops->push_back({Simulator::Now(), sizeBytes, reason});
}

/// Records a QueueDrop
void
RecordQueueDrop(std::vector<P4QueueTraceInfo>* drops, const P4QueueTraceInfo& info)
{
    drops->push_back(info);
}

/// Records a frame that reached \p host, whatever its destination
bool
RecordArrival(std::vector<Arrival>* arrivals,
              uint32_t host,
              Ptr<NetDevice> /* device */,
              Ptr<const Packet> packet,
              uint16_t /* protocol */,
              const Address& /* from */,
              const Address& /* to */,
              NetDevice::PacketType /* type */)
{
    arrivals->push_back({Simulator::Now(), host, packet->GetSize() + HEADER});
    return true;
}

/// The settings of a switch
struct Options
{
    std::string program;                                         ///< the BMv2 JSON, in test/p4src
    uint32_t arch{P4SWITCH_ARCH_V1MODEL};                        ///< P4SwitchArch
    std::vector<std::pair<std::string, std::string>> attributes; ///< name and value
    std::string framing{"None"};                                 ///< of the channels
};

/// A switch with three hosts, port i to host i, and what the traces reported
struct Network
{
    Ptr<P4SwitchNetDevice> sw;                          ///< the switch
    std::vector<Ptr<SwitchedEthernetHostDevice>> hosts; ///< the hosts
    std::vector<Drop> drops;                            ///< PacketDrop
    std::vector<OtherDrop> macRxDrops;                  ///< MacRxDrop
    std::vector<P4QueueTraceInfo> queueDrops;           ///< QueueDrop
    std::vector<Arrival> arrivals;                      ///< the frames at the hosts
};

/// Build the network; ports 0 and 2 have 10 Gbps, port 1 \p rate1
/// \param net the network, which the traces point to
/// \param o the switch
/// \param rate1 the data rate of port 1
/// \param traced connect a sink to PacketDrop
void
Build(Network& net, const Options& o, const std::string& rate1 = "10Gbps", bool traced = true)
{
    Ptr<Node> switchNode = CreateObject<Node>();
    net.sw = CreateObject<P4SwitchNetDevice>();
    net.sw->SetAttribute("P4SwitchArch", UintegerValue(o.arch));
    net.sw->SetAttribute("JsonPath",
                         StringValue(std::string(NS_TEST_SOURCEDIR) + "/p4src/" + o.program));
    net.sw->SetAttribute("FlowTablePath", StringValue(""));
    for (const auto& [name, value] : o.attributes)
    {
        net.sw->SetAttribute(name, StringValue(value));
    }
    switchNode->AddDevice(net.sw);
    for (uint32_t i = 0; i < 3; i++)
    {
        Ptr<SwitchedEthernetChannel> channel = CreateObject<SwitchedEthernetChannel>();
        channel->SetAttribute("DataRate", DataRateValue(DataRate(i == 1 ? rate1 : "10Gbps")));
        channel->SetAttribute("Framing", StringValue(o.framing));
        net.sw->Attach(channel);
        Ptr<Node> node = CreateObject<Node>();
        Ptr<SwitchedEthernetHostDevice> host = CreateObject<SwitchedEthernetHostDevice>();
        host->SetAddress(Mac48Address::Allocate());
        node->AddDevice(host);
        host->Attach(channel);
        host->SetPromiscReceiveCallback(MakeBoundCallback(&RecordArrival, &net.arrivals, i));
        net.hosts.push_back(host);
    }
    if (traced)
    {
        const bool connected =
            net.sw->TraceConnectWithoutContext("PacketDrop",
                                               MakeBoundCallback(&RecordDrop, &net.drops));
        NS_ABORT_MSG_IF(!connected, "No trace source PacketDrop");
    }
    net.sw->TraceConnectWithoutContext("MacRxDrop",
                                       MakeBoundCallback(&RecordMacRxDrop, &net.macRxDrops));
    net.sw->TraceConnectWithoutContext("QueueDrop",
                                       MakeBoundCallback(&RecordQueueDrop, &net.queueDrops));
    net.sw->Initialize();
}

/// Host \p from sends a frame of \p bytes to \p to at \p time; the two bytes after
/// its Ethernet header are \p first (p4src/loop: how often the frame goes back)
void
SendAt(Network& net,
       Time time,
       uint32_t from,
       const char* to,
       uint32_t bytes,
       uint16_t etherType = 0x88b5,
       uint16_t first = 0)
{
    std::vector<uint8_t> payload(bytes - HEADER);
    payload[0] = static_cast<uint8_t>(first >> 8);
    payload[1] = static_cast<uint8_t>(first & 0xff);
    Ptr<Packet> packet = Create<Packet>(payload.data(), static_cast<uint32_t>(payload.size()));
    Ptr<SwitchedEthernetHostDevice> host = net.hosts[from];
    Mac48Address destination(to);
    Simulator::Schedule(time, [host, packet, destination, etherType]() {
        host->Send(packet, destination, etherType);
    });
}

/// "EGRESS 0->1 214" or "INGRESS 0->- 114": the reason, the ports and the length
std::string
Str(const P4DropTraceInfo& info)
{
    std::ostringstream s;
    s << P4DropReasonToString(info.reason) << " " << info.ingressPort << "->";
    if (info.egressPort == NO_PORT)
    {
        s << "-";
    }
    else
    {
        s << info.egressPort;
    }
    s << " " << info.bytes;
    return s.str();
}

/// The drops as text, one after the other
std::string
Str(const std::vector<Drop>& drops)
{
    std::string s;
    for (const Drop& d : drops)
    {
        s += Str(d.info) + "; ";
    }
    return s;
}

/// How many drops have \p reason
size_t
CountReason(const std::vector<Drop>& drops, P4DropReason reason)
{
    size_t n = 0;
    for (const Drop& d : drops)
    {
        n += d.info.reason == reason;
    }
    return n;
}

/// How many packets the drops name: as many as drops, if each is reported once
size_t
CountPackets(const std::vector<Drop>& drops)
{
    std::set<std::pair<uint64_t, uint64_t>> ids;
    for (const Drop& d : drops)
    {
        ids.insert({d.info.packetId, d.info.copyId});
    }
    return ids.size();
}

/// Takes the log while it exists, with the DEBUG lines of P4SwitchCore. If they were
/// on before (NS_LOG), they stay on, and the log is printed at the end.
class DropLog
{
  public:
    DropLog()
        : m_wasOn(LogComponent::GetComponentList()->at("P4SwitchCore")->IsEnabled(LOG_DEBUG)),
          m_clog(std::clog.rdbuf(m_log.rdbuf()))
    {
        LogComponentEnable("P4SwitchCore", LOG_DEBUG);
    }

    ~DropLog()
    {
        std::clog.rdbuf(m_clog);
        if (m_wasOn)
        {
            std::clog << m_log.str();
        }
        else
        {
            LogComponentDisable("P4SwitchCore", LOG_DEBUG);
        }
    }

    DropLog(const DropLog&) = delete;
    DropLog& operator=(const DropLog&) = delete;

    /// \return the lines about dropped packets, each from the id of the packet on
    std::string Drops() const
    {
        std::istringstream log(m_log.str());
        std::string drops;
        for (std::string line; std::getline(log, line);)
        {
            if (line.find(" dropped: ") != std::string::npos)
            {
                drops += line.substr(line.find("packet ")) + "\n";
            }
        }
        return drops;
    }

    /// \param drops what the trace reported
    /// \return what Drops() should give
    static std::string Expected(const std::vector<Drop>& drops)
    {
        std::ostringstream s;
#ifdef NS3_LOG_ENABLE // a release build has no log
        for (const Drop& d : drops)
        {
            s << "packet " << d.info.packetId << "." << d.info.copyId << " from port "
              << d.info.ingressPort;
            if (d.info.egressPort != NO_PORT)
            {
                s << " for port " << d.info.egressPort;
            }
            s << " dropped: " << P4DropReasonToString(d.info.reason) << "\n";
        }
#endif
        return s.str();
    }

  private:
    bool m_wasOn;             ///< the DEBUG lines were on before
    std::ostringstream m_log; ///< the log
    std::streambuf* m_clog;   ///< where it goes otherwise
};

} // namespace

/**
 * \ingroup p4sim-tests
 * A test case that ends its simulation, also when an assertion fails
 */
class DropTraceTestCase : public TestCase
{
  protected:
    using TestCase::TestCase;

  private:
    void DoTeardown() override
    {
        Simulator::Destroy();
    }
};

/**
 * \ingroup p4sim-tests
 * The P4 program drops a frame in the ingress and one in the egress, and
 * forwards a third from port 0 to port 1: two drops, each where the frame was,
 * also in the log.
 */
class ProgramDropTestCase : public DropTraceTestCase
{
  public:
    /**
     * \param what the switch, for the name
     * \param o the switch
     * \param expected the drops, as Str() gives them
     */
    ProgramDropTestCase(const std::string& what, const Options& o, const std::string& expected)
        : DropTraceTestCase(what + ": the program drops frames"),
          m_options(o),
          m_expected(expected)
    {
    }

  private:
    void DoRun() override
    {
        Network net;
        Build(net, m_options);
        DropLog log;
        SendAt(net, MilliSeconds(1), 0, "00:00:00:00:00:dd", 114);
        SendAt(net, MilliSeconds(2), 0, "00:00:00:00:00:ee", 214);
        SendAt(net, MilliSeconds(3), 0, "00:00:00:00:00:01", 314);
        Simulator::Stop(MilliSeconds(4));
        Simulator::Run();
        NS_TEST_EXPECT_MSG_EQ(Str(net.drops), m_expected, "The drops");
        NS_TEST_EXPECT_MSG_EQ(CountPackets(net.drops), net.drops.size(), "Each packet once");
        NS_TEST_EXPECT_MSG_EQ(log.Drops(), DropLog::Expected(net.drops), "The log");
        for (size_t i = 0; i < net.drops.size(); i++)
        {
            NS_TEST_EXPECT_MSG_GT(net.drops[i].time, MilliSeconds(i + 1), "Drop " << i);
            NS_TEST_EXPECT_MSG_LT(net.drops[i].time,
                                  MilliSeconds(i + 1) + MicroSeconds(10),
                                  "Drop " << i);
        }
        NS_TEST_ASSERT_MSG_EQ(net.arrivals.size(), 1, "The third frame arrives");
        NS_TEST_EXPECT_MSG_EQ(net.arrivals[0].host, 1, "at host 1");
        NS_TEST_EXPECT_MSG_EQ(net.arrivals[0].bytes, 314, "with its length");
    }

    Options m_options;      ///< the switch
    std::string m_expected; ///< the drops
};

/**
 * \ingroup p4sim-tests
 * Ten frames, 1 us apart, for a pipeline that takes one in 10 us and has room
 * for two: seven do not fit. PacketDrop reports the same frames as MacRxDrop.
 */
class InputBufferDropTestCase : public DropTraceTestCase
{
  public:
    /**
     * \param what the switch, for the name
     * \param o the switch
     */
    InputBufferDropTestCase(const std::string& what, const Options& o)
        : DropTraceTestCase(what + ": a full input buffer drops arriving frames"),
          m_options(o)
    {
        m_options.attributes.emplace_back("SwitchRate", "100000");
        m_options.attributes.emplace_back("InputBufferSizeLow", "2");
    }

  private:
    void DoRun() override
    {
        Network net;
        Build(net, m_options);
        for (uint32_t k = 0; k < 10; k++)
        {
            SendAt(net, MicroSeconds(1 + k), 0, "00:00:00:00:00:01", 200 + k);
        }
        Simulator::Stop(MilliSeconds(1));
        Simulator::Run();
        NS_TEST_EXPECT_MSG_EQ(net.arrivals.size(), 3, "Frames that arrived");
        NS_TEST_ASSERT_MSG_EQ(net.macRxDrops.size(), 7, "MacRxDrop");
        NS_TEST_ASSERT_MSG_EQ(net.drops.size(), 7, "PacketDrop: " << Str(net.drops));
        NS_TEST_EXPECT_MSG_EQ(CountPackets(net.drops), 7, "Each packet once");
        for (size_t i = 0; i < net.drops.size(); i++)
        {
            const P4DropTraceInfo& info = net.drops[i].info;
            NS_TEST_EXPECT_MSG_EQ((info.reason == P4DropReason::INPUT_BUFFER_FULL),
                                  true,
                                  Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.ingressPort, 0, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.egressPort, NO_PORT, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.bytes, net.macRxDrops[i].bytes, Str(info));
            NS_TEST_EXPECT_MSG_EQ(net.drops[i].time, net.macRxDrops[i].time, Str(info));
        }
    }

    Options m_options; ///< the switch
};

/**
 * \ingroup p4sim-tests
 * p4src/loop sends a frame back into the pipeline: a resubmitted and a
 * recirculated one.
 */
class LoopDropTestCase : public DropTraceTestCase
{
  public:
    /**
     * \param what the switch and what happens, for the name
     * \param o the switch
     * \param times how often a frame is to go back, 0xffff without end
     * \param expected the drops, as Str() gives them
     */
    LoopDropTestCase(const std::string& what,
                     const Options& o,
                     uint16_t times,
                     const std::string& expected)
        : DropTraceTestCase(what),
          m_options(o),
          m_times(times),
          m_expected(expected)
    {
    }

  private:
    void DoRun() override
    {
        Network net;
        Build(net, m_options);
        if (Ptr<P4TrafficManager> tm =
                net.sw->GetV1ModelCore() ? net.sw->GetV1ModelCore()->GetTrafficManager() : nullptr)
        {
            // A transfer through the fabric takes less than the simulator's 1 ns, so
            // that the passes of a frame are at one point in time
            tm->SetAttribute("FabricRate", StringValue("1000000Gbps"));
        }
        SendAt(net, MilliSeconds(1), 0, "00:00:00:00:00:01", 100, 0x9001, m_times);
        SendAt(net, MilliSeconds(2), 0, "00:00:00:00:00:01", 200, 0x9002, m_times);
        // The program forwards this one at once
        SendAt(net, MilliSeconds(3), 0, "00:00:00:00:00:01", 300, 0x88b5, m_times);
        Simulator::Stop(MilliSeconds(4));
        Simulator::Run();
        NS_TEST_EXPECT_MSG_EQ(Str(net.drops), m_expected, "The drops");
        NS_TEST_EXPECT_MSG_EQ(net.arrivals.size(), 1, "The third frame arrives");
        NS_TEST_EXPECT_MSG_EQ(net.macRxDrops.size(), 0, "MacRxDrop is for arriving frames");
    }

    Options m_options;      ///< the switch
    uint16_t m_times;       ///< how often a frame is to go back
    std::string m_expected; ///< the drops
};

/**
 * \ingroup p4sim-tests
 * p4src/loop clones a frame at the egress without end and drops it each time:
 * each packet is reported once, as dropped by the program. On v1model and PSA
 * the last one has no clone, so that the limit drops none; the pipeline core
 * makes the clone and drops it.
 */
class CloneLoopDropTestCase : public DropTraceTestCase
{
  public:
    /**
     * \param what the switch, for the name
     * \param o the switch
     * \param egress the packets that the program drops
     * \param limit the packets that the limit drops
     */
    CloneLoopDropTestCase(const std::string& what, const Options& o, size_t egress, size_t limit)
        : DropTraceTestCase(what + ": a frame that the egress clones and drops without end"),
          m_options(o),
          m_egress(egress),
          m_limit(limit)
    {
    }

  private:
    void DoRun() override
    {
        Network net;
        Build(net, m_options);
        NS_TEST_ASSERT_MSG_EQ(net.sw->AddMirroringSession(5, 1), true, "No mirroring session");
        SendAt(net, MilliSeconds(1), 0, "00:00:00:00:00:01", 100, 0x9003, 0xffff);
        Simulator::Stop(MilliSeconds(2));
        Simulator::Run();
        NS_TEST_EXPECT_MSG_EQ(CountReason(net.drops, P4DropReason::EGRESS), m_egress, "EGRESS");
        NS_TEST_EXPECT_MSG_EQ(CountReason(net.drops, P4DropReason::LOOP_LIMIT),
                              m_limit,
                              "LOOP_LIMIT");
        NS_TEST_EXPECT_MSG_EQ(net.drops.size(), m_egress + m_limit, "No other reason");
        NS_TEST_EXPECT_MSG_EQ(CountPackets(net.drops), net.drops.size(), "Each packet once");
        for (const Drop& d : net.drops)
        {
            NS_TEST_ASSERT_MSG_EQ(d.info.egressPort, 1, Str(d.info));
        }
        NS_TEST_EXPECT_MSG_EQ(net.arrivals.size(), 0, "No frame leaves");
    }

    Options m_options; ///< the switch
    size_t m_egress;   ///< the packets that the program drops
    size_t m_limit;    ///< the packets that the limit drops
};

/**
 * \ingroup p4sim-tests
 * Ten frames back to back at 10 Gbps for a port of 100 Mbps with queues of 4
 * packets: five do not fit. PacketDrop reports the same packets as QueueDrop,
 * also those that a PIFO pushes out, and the hosts get the same frames at the
 * same times as without a sink.
 */
class QueueDropTestCase : public DropTraceTestCase
{
  public:
    /**
     * \param what the switch, for the name
     * \param o the switch
     * \param pushedOut how many of the packets had waited in the queues
     */
    QueueDropTestCase(const std::string& what, const Options& o, size_t pushedOut = 0)
        : DropTraceTestCase(what + ": full output queues drop packets"),
          m_options(o),
          m_pushedOut(pushedOut)
    {
        m_options.attributes.emplace_back("QueueBufferSize", "4");
    }

  private:
    /// Run the burst
    void Run(Network& net, bool traced)
    {
        Build(net, m_options, "100Mbps", traced);
        // p4src/pifo: bits 7:4 of the EtherType are the rank
        const std::vector<uint16_t> ranks = {5, 3, 9, 3, 1, 7, 0, 3, 8, 2};
        for (uint32_t k = 0; k < ranks.size(); k++)
        {
            SendAt(net,
                   MicroSeconds(1),
                   0,
                   "00:00:00:00:00:01",
                   214 + k,
                   static_cast<uint16_t>(0x8800 | (ranks[k] << 4)));
        }
        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();
        Simulator::Destroy();
    }

    void DoRun() override
    {
        Network net;
        Run(net, true);
        Network untraced;
        Run(untraced, false);
        NS_TEST_EXPECT_MSG_EQ((net.arrivals == untraced.arrivals),
                              true,
                              "A sink changes what the switch sends");
        NS_TEST_EXPECT_MSG_EQ(net.arrivals.size(), 5, "Frames that arrived");
        NS_TEST_ASSERT_MSG_EQ(net.queueDrops.size(), 5, "QueueDrop");
        NS_TEST_ASSERT_MSG_EQ(net.drops.size(), 5, "PacketDrop: " << Str(net.drops));
        NS_TEST_EXPECT_MSG_EQ(CountPackets(net.drops), 5, "Each packet once");
        size_t pushedOut = 0;
        for (size_t i = 0; i < net.drops.size(); i++)
        {
            const P4DropTraceInfo& info = net.drops[i].info;
            const P4QueueTraceInfo& queue = net.queueDrops[i];
            pushedOut += queue.sojourn.IsStrictlyPositive();
            NS_TEST_EXPECT_MSG_EQ((info.reason == P4DropReason::OUTPUT_QUEUE), true, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.ingressPort, 0, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.egressPort, 1, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.bytes, queue.bytes, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.packetId, queue.packetId, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.copyId, queue.copyId, Str(info));
        }
        NS_TEST_EXPECT_MSG_EQ(pushedOut, m_pushedOut, "Packets that had waited");
    }

    Options m_options;  ///< the switch
    size_t m_pushedOut; ///< the packets that had waited in the queues
};

/**
 * \ingroup p4sim-tests
 * The burst of QueueDropTestCase through the traffic manager (EnableVoqFabric),
 * whose virtual output queue or egress queue is limited: PacketDrop reports the
 * same packets as the traffic manager's trace Drop.
 */
class TrafficManagerDropTestCase : public DropTraceTestCase
{
  public:
    /**
     * \param limit the attribute of the traffic manager that limits the buffer
     */
    TrafficManagerDropTestCase(const std::string& limit)
        : DropTraceTestCase("v1model, VOQ: " + limit + " drops packets"),
          m_limit(limit)
    {
    }

  private:
    void DoRun() override
    {
        Network net;
        Build(net,
              {"egress_ports/egress_ports_v1model.json",
               P4SWITCH_ARCH_V1MODEL,
               {{"EnableVoqFabric", "true"}}},
              "100Mbps");
        Ptr<P4TrafficManager> tm = net.sw->GetV1ModelCore()->GetTrafficManager();
        // The VOQ fills only if the fabric is slower than the arriving frames
        tm->SetAttribute("FabricRate", StringValue(m_limit == "VoqLimit" ? "100Mbps" : "10Gbps"));
        tm->SetAttribute(m_limit, UintegerValue(1000));
        std::vector<OtherDrop> tmDrops;
        tm->TraceConnectWithoutContext("Drop", MakeBoundCallback(&RecordTmDrop, &tmDrops));
        for (uint32_t k = 0; k < 10; k++)
        {
            SendAt(net, MicroSeconds(1), 0, "00:00:00:00:00:01", 214 + k);
        }
        Simulator::Stop(MilliSeconds(5));
        Simulator::Run();
        NS_TEST_EXPECT_MSG_GT(tmDrops.size(), 0, "The traffic manager dropped nothing");
        NS_TEST_ASSERT_MSG_EQ(net.drops.size(), tmDrops.size(), "PacketDrop: " << Str(net.drops));
        NS_TEST_EXPECT_MSG_EQ(net.arrivals.size() + net.drops.size(), 10, "Frames");
        NS_TEST_EXPECT_MSG_EQ(CountPackets(net.drops), net.drops.size(), "Each packet once");
        const TmDropReason full =
            m_limit == "VoqLimit" ? TmDropReason::VOQ_QUEUE_FULL : TmDropReason::EGRESS_QUEUE_FULL;
        for (size_t i = 0; i < net.drops.size(); i++)
        {
            const P4DropTraceInfo& info = net.drops[i].info;
            NS_TEST_EXPECT_MSG_EQ((tmDrops[i].reason == static_cast<uint8_t>(full)),
                                  true,
                                  "Not " << TmDropReasonToString(full));
            NS_TEST_EXPECT_MSG_EQ((info.reason == P4DropReason::OUTPUT_QUEUE), true, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.ingressPort, 0, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.egressPort, 1, Str(info));
            NS_TEST_EXPECT_MSG_EQ(info.bytes, tmDrops[i].bytes, Str(info));
            NS_TEST_EXPECT_MSG_EQ(net.drops[i].time, tmDrops[i].time, Str(info));
        }
    }

    std::string m_limit; ///< the attribute that limits the buffer
};

/**
 * \ingroup p4sim-tests
 * A target profile without output queues (p4src/latency/profile_queue0.json):
 * hosts 0 and 2 send a frame to host 1 at the same time, and the second one
 * finds the port busy.
 */
class PortBusyDropTestCase : public DropTraceTestCase
{
  public:
    /**
     * \param what the switch, for the name
     * \param arch P4SwitchArch
     */
    PortBusyDropTestCase(const std::string& what, uint32_t arch)
        : DropTraceTestCase(what + ": a busy port without a queue drops a frame"),
          m_arch(arch)
    {
    }

  private:
    void DoRun() override
    {
        Network net;
        Build(net,
              {"latency/egress_size_v1model.json",
               m_arch,
               {{"TargetProfile",
                 std::string(NS_TEST_SOURCEDIR) + "/p4src/latency/profile_queue0.json"}},
               "Ethernet"});
        SendAt(net, MilliSeconds(1), 0, "00:00:00:00:00:0b", 400);
        SendAt(net, MilliSeconds(1), 2, "00:00:00:00:00:0b", 500);
        Simulator::Stop(MilliSeconds(2));
        Simulator::Run();
        NS_TEST_EXPECT_MSG_EQ(net.sw->GetCore()->GetEgressBusyDrops(), 1, "GetEgressBusyDrops()");
        NS_TEST_EXPECT_MSG_EQ(Str(net.drops), "PORT_BUSY 2->1 500; ", "The drops");
        NS_TEST_EXPECT_MSG_EQ(net.arrivals.size(), 1, "The first frame arrives");
    }

    uint32_t m_arch; ///< P4SwitchArch
};

/**
 * \ingroup p4sim-tests
 * The program multicasts a frame to group 1: one that does not exist, then one
 * without a port, then one with port 1. The first two frames go nowhere.
 */
class MulticastDropTestCase : public DropTraceTestCase
{
  public:
    /**
     * \param what the switch, for the name
     * \param o the switch
     */
    MulticastDropTestCase(const std::string& what, const Options& o)
        : DropTraceTestCase(what + ": a frame to a multicast group without ports"),
          m_options(o)
    {
    }

  private:
    void DoRun() override
    {
        Network net;
        Build(net, m_options);
        DropLog log;
        auto pre = net.sw->GetCore()->get_component<bm::McSimplePreLAG>();
        bool ok = true;
        bm::McSimplePre::mgrp_hdl_t group = 0;
        SendAt(net, MilliSeconds(1), 0, "ff:ff:ff:ff:ff:ff", 100);
        Simulator::Schedule(MilliSeconds(2), [pre, &ok, &group]() {
            ok &= pre->mc_mgrp_create(1, &group) == bm::McSimplePre::SUCCESS;
        });
        SendAt(net, MilliSeconds(3), 0, "ff:ff:ff:ff:ff:ff", 200);
        Simulator::Schedule(MilliSeconds(4), [pre, &ok, &group]() {
            bm::McSimplePre::l1_hdl_t node = 0;
            bm::McSimplePre::PortMap ports;
            ports[1] = true;
            ok &= pre->mc_node_create(0, ports, bm::McSimplePreLAG::LagMap(), &node) ==
                      bm::McSimplePre::SUCCESS &&
                  pre->mc_node_associate(group, node) == bm::McSimplePre::SUCCESS;
        });
        SendAt(net, MilliSeconds(5), 0, "ff:ff:ff:ff:ff:ff", 300);
        Simulator::Stop(MilliSeconds(6));
        Simulator::Run();
        NS_TEST_ASSERT_MSG_EQ(ok, true, "Cannot set up the multicast group");
        NS_TEST_EXPECT_MSG_EQ(Str(net.drops),
                              "EMPTY_MULTICAST_GROUP 0->- 100; EMPTY_MULTICAST_GROUP 0->- 200; ",
                              "The drops");
        NS_TEST_EXPECT_MSG_EQ(log.Drops(), DropLog::Expected(net.drops), "The log");
        NS_TEST_ASSERT_MSG_EQ(net.arrivals.size(), 1, "The third frame arrives");
        NS_TEST_EXPECT_MSG_EQ(net.arrivals[0].bytes, 300, "with its length");
    }

    Options m_options; ///< the switch
};

/**
 * \ingroup p4sim-tests
 * The program clones a frame (p4src/clone: EtherType ...1 in the ingress, ...2 in
 * the egress) to a session that does not exist, then to one whose multicast group
 * does not exist: no clone leaves, and the trace reports nothing. Then the
 * session has port 2.
 */
class CloneNowhereTestCase : public DropTraceTestCase
{
  public:
    /**
     * \param what the switch, for the name
     * \param o the switch
     */
    CloneNowhereTestCase(const std::string& what, const Options& o)
        : DropTraceTestCase(what + ": a clone without a destination is no drop"),
          m_options(o)
    {
    }

  private:
    void DoRun() override
    {
        Network net;
        Build(net, m_options);
        P4SwitchCore* core = net.sw->GetCore();
        bool ok = true;
        for (int i = 0; i < 3; i++)
        {
            SendAt(net, MilliSeconds(10 * i + 1), 0, "00:00:00:00:00:01", 100, 0x8801);
            SendAt(net, MilliSeconds(10 * i + 2), 0, "00:00:00:00:00:01", 200, 0x8802);
        }
        Simulator::Schedule(MilliSeconds(5), [core, &ok]() {
            P4SwitchCore::MirroringSessionConfig config{};
            config.mgid = 7;
            config.mgid_valid = true;
            ok &= core->AddMirroringSession(5, config);
        });
        Simulator::Schedule(MilliSeconds(15),
                            [&net, &ok]() { ok &= net.sw->AddMirroringSession(5, 2); });
        Simulator::Stop(MilliSeconds(30));
        Simulator::Run();
        NS_TEST_ASSERT_MSG_EQ(ok, true, "Cannot set up the mirroring session");
        NS_TEST_EXPECT_MSG_EQ(Str(net.drops), "", "The drops");
        size_t frames = 0;
        size_t clones = 0;
        for (const Arrival& a : net.arrivals)
        {
            frames += a.host == 1;
            clones += a.host == 2;
        }
        NS_TEST_EXPECT_MSG_EQ(frames, 6, "Frames at host 1");
        NS_TEST_EXPECT_MSG_EQ(clones, 2, "Clones at host 2");
        NS_TEST_EXPECT_MSG_EQ(net.arrivals.size(), 8, "No other frame");
    }

    Options m_options; ///< the switch
};

/**
 * \ingroup p4sim-tests
 * The trace PacketDrop
 */
static class P4DropTraceTestSuite : public TestSuite
{
  public:
    P4DropTraceTestSuite()
        : TestSuite("p4-drop-trace", TestSuite::Type::UNIT)
    {
        const std::pair<std::string, std::string> voq = {"EnableVoqFabric", "true"};

        const std::string dropV1model = "drop/drop_v1model.json";
        const std::string programDrops = "INGRESS 0->- 114; EGRESS 0->1 214; ";
        AddTestCase(new ProgramDropTestCase("v1model", {dropV1model}, programDrops),
                    P4SIM_TEST_QUICK);
        AddTestCase(new ProgramDropTestCase("v1model, VOQ",
                                            {dropV1model, P4SWITCH_ARCH_V1MODEL, {voq}},
                                            programDrops),
                    P4SIM_TEST_QUICK);
        AddTestCase(new ProgramDropTestCase("pipeline core",
                                            {dropV1model, P4SWITCH_ARCH_PIPELINE},
                                            programDrops),
                    P4SIM_TEST_QUICK);
        AddTestCase(
            new ProgramDropTestCase("PSA", {"drop/drop_psa.json", P4SWITCH_ARCH_PSA}, programDrops),
            P4SIM_TEST_QUICK);
        // drop_packet(), and no send_to_port() for a frame with a new header of 4 bytes
        AddTestCase(new ProgramDropTestCase("PNA",
                                            {"drop/drop_pna.json", P4NIC_ARCH_PNA},
                                            "INGRESS 0->- 114; INGRESS 0->- 218; "),
                    P4SIM_TEST_QUICK);

        AddTestCase(
            new InputBufferDropTestCase("v1model", {"egress_ports/egress_ports_v1model.json"}),
            P4SIM_TEST_QUICK);
        AddTestCase(
            new InputBufferDropTestCase("PSA",
                                        {"egress_ports/egress_ports_psa.json", P4SWITCH_ARCH_PSA}),
            P4SIM_TEST_QUICK);

        const std::string loopV1model = "loop/loop_v1model.json";
        const std::pair<std::string, std::string> noRoom = {"InputBufferSizeHigh", "0"};
        const std::string bufferDrops = "INPUT_BUFFER_FULL 0->- 100; INPUT_BUFFER_FULL 0->- 200; ";
        AddTestCase(new LoopDropTestCase("v1model: no room for frames that go back",
                                         {loopV1model, P4SWITCH_ARCH_V1MODEL, {noRoom}},
                                         1,
                                         bufferDrops),
                    P4SIM_TEST_QUICK);
        AddTestCase(new LoopDropTestCase("v1model, VOQ: no room for frames that go back",
                                         {loopV1model, P4SWITCH_ARCH_V1MODEL, {voq, noRoom}},
                                         1,
                                         bufferDrops),
                    P4SIM_TEST_QUICK);
        const std::string limitDrops = "LOOP_LIMIT 0->- 100; LOOP_LIMIT 0->1 200; ";
        AddTestCase(new LoopDropTestCase("v1model: frames that go back without end",
                                         {loopV1model},
                                         0xffff,
                                         limitDrops),
                    P4SIM_TEST_QUICK);
        AddTestCase(new LoopDropTestCase("v1model, VOQ: frames that go back without end",
                                         {loopV1model, P4SWITCH_ARCH_V1MODEL, {voq}},
                                         0xffff,
                                         limitDrops),
                    P4SIM_TEST_QUICK);
        AddTestCase(new LoopDropTestCase("pipeline core: frames that go back without end",
                                         {loopV1model, P4SWITCH_ARCH_PIPELINE},
                                         0xffff,
                                         "LOOP_LIMIT 0->- 100; LOOP_LIMIT 0->- 200; "),
                    P4SIM_TEST_QUICK);
        // The PSA port for recirculation is 0xfffffffa
        AddTestCase(new LoopDropTestCase("PSA: frames that go back without end",
                                         {"loop/loop_psa.json", P4SWITCH_ARCH_PSA},
                                         0xffff,
                                         "LOOP_LIMIT 0->- 100; LOOP_LIMIT 0->4294967290 200; "),
                    P4SIM_TEST_QUICK);
        AddTestCase(new CloneLoopDropTestCase("v1model", {loopV1model}, 4097, 0), P4SIM_TEST_QUICK);
        AddTestCase(
            new CloneLoopDropTestCase("PSA", {"loop/loop_psa.json", P4SWITCH_ARCH_PSA}, 4097, 0),
            P4SIM_TEST_QUICK);
        // Of its 4096 passes, the first is the ingress
        AddTestCase(new CloneLoopDropTestCase("pipeline core",
                                              {loopV1model, P4SWITCH_ARCH_PIPELINE},
                                              4095,
                                              1),
                    P4SIM_TEST_QUICK);

        AddTestCase(new QueueDropTestCase("v1model, strict priority", {"pifo/pifo_v1model.json"}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new QueueDropTestCase("v1model, a PIFO that pushes out the largest rank",
                                          {"pifo/pifo_v1model.json",
                                           P4SWITCH_ARCH_V1MODEL,
                                           {{"QueueScheduler", "ns3::P4PifoScheduler"}}},
                                          3),
                    P4SIM_TEST_QUICK);
        AddTestCase(
            new QueueDropTestCase("PSA", {"egress_ports/egress_ports_psa.json", P4SWITCH_ARCH_PSA}),
            P4SIM_TEST_QUICK);
        AddTestCase(
            new QueueDropTestCase("PNA", {"egress_ports/egress_ports_pna.json", P4NIC_ARCH_PNA}),
            P4SIM_TEST_QUICK);
        AddTestCase(new TrafficManagerDropTestCase("VoqLimit"), P4SIM_TEST_QUICK);
        AddTestCase(new TrafficManagerDropTestCase("EgressQueueLimit"), P4SIM_TEST_QUICK);

        AddTestCase(new PortBusyDropTestCase("v1model", P4SWITCH_ARCH_V1MODEL), P4SIM_TEST_QUICK);
        AddTestCase(new PortBusyDropTestCase("pipeline core", P4SWITCH_ARCH_PIPELINE),
                    P4SIM_TEST_QUICK);

        const std::string lag = "lag/lag_v1model.json";
        AddTestCase(new MulticastDropTestCase("v1model", {lag}), P4SIM_TEST_QUICK);
        AddTestCase(new MulticastDropTestCase("pipeline core", {lag, P4SWITCH_ARCH_PIPELINE}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new MulticastDropTestCase("PSA", {"drop/drop_psa.json", P4SWITCH_ARCH_PSA}),
                    P4SIM_TEST_QUICK);

        const std::string clone = "clone/clone_v1model.json";
        AddTestCase(new CloneNowhereTestCase("v1model", {clone}), P4SIM_TEST_QUICK);
        AddTestCase(new CloneNowhereTestCase("v1model, VOQ", {clone, P4SWITCH_ARCH_V1MODEL, {voq}}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new CloneNowhereTestCase("pipeline core", {clone, P4SWITCH_ARCH_PIPELINE}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new CloneNowhereTestCase("PSA", {"clone/clone_psa.json", P4SWITCH_ARCH_PSA}),
                    P4SIM_TEST_QUICK);
    }
} g_p4DropTraceTestSuite;
