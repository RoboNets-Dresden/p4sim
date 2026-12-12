// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2025 TU Dresden. Author: Mingyu Ma <mingyu.ma@tu-dresden.de>

/*
 * The transmit queue of SwitchedEthernetHostDevice: two hosts on one 1 Gbps
 * channel, host 0 hands its device a burst of frames at the same time. The
 * device must queue what it cannot send at once and send it back to back, and
 * drop only what does not fit into the queue. When the link of host 0 is
 * detached, its device drops the frames and reports them: through MacTxDrop
 * before a frame is sent, through PhyTxDrop for the frame being sent.
 *
 * On a fast link, a short frame takes a fraction of a nanosecond more than a
 * whole number of nanoseconds (64 bytes: 5.12 ns at 100 Gbps, 1.28 ns at
 * 400 Gbps). The simulator rounds each event time to 1 ns, but back-to-back
 * frames must still keep the exact line rate: the rounding must not add up.
 *
 * A parallel simulator (MPI, Unison for ns-3) runs the nodes of each system on
 * its own and knows only point-to-point links between systems: a link between
 * nodes of two systems stops the simulation when its devices are initialized,
 * between two hosts and between two switches (each case in a child process,
 * which the abort ends). Nodes of one system run, also of a system other than 0.
 */

#include "run-in-child.h"

#include "ns3/core-module.h"
#include "ns3/eth-net-device.h"
#include "ns3/network-module.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/p4sim-ns3-compat.h"
#include "ns3/switched-ethernet-channel.h"
#include "ns3/test.h"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

using namespace ns3;
using p4sim_test::ChildResult;
using p4sim_test::RunInChild;

namespace
{

constexpr uint32_t BURST = 10;
constexpr uint32_t PAYLOAD = 1000; ///< bytes; with the Ethernet header a frame has 1014

/// Records the arrival time of a frame
void
Record(std::vector<Time>* arrivals, Ptr<const Packet> frame)
{
    arrivals->push_back(Simulator::Now());
}

/// Counts a dropped frame
void
Count(uint32_t* drops, Ptr<const Packet> frame)
{
    (*drops)++;
}

/// Records the packet type and size of a frame in the promiscuous callback
bool
Promiscuous(std::vector<std::pair<NetDevice::PacketType, uint32_t>>* frames,
            Ptr<NetDevice>,
            Ptr<const Packet> packet,
            uint16_t,
            const Address&,
            const Address&,
            NetDevice::PacketType type)
{
    frames->emplace_back(type, packet->GetSize());
    return true;
}

/// Counts a frame in the receive callback
bool
Received(uint32_t* frames, Ptr<NetDevice>, Ptr<const Packet>, uint16_t, const Address&)
{
    (*frames)++;
    return true;
}

/// Records the size of a dropped frame
void
RecordSize(std::vector<uint32_t>* sizes, Ptr<const Packet> frame)
{
    sizes->push_back(frame->GetSize());
}

} // namespace

/// Host 0 sends BURST frames at once; queueSize 0 keeps the default queue
class HostTxQueueTestCase : public TestCase
{
  public:
    HostTxQueueTestCase(uint32_t queueSize)
        : TestCase(queueSize == 0 ? "A burst is sent back to back"
                                  : "A full queue drops what does not fit"),
          m_queueSize(queueSize)
    {
    }

  private:
    void DoRun() override;

    void DoTeardown() override
    {
        Simulator::Destroy();
    }

    /// Host 0 hands BURST frames to its device
    void SendBurst();

    uint32_t m_queueSize;
    Ptr<SwitchedEthernetHostDevice> m_hosts[2];
};

void
HostTxQueueTestCase::SendBurst()
{
    for (uint32_t k = 0; k < BURST; k++)
    {
        m_hosts[0]->Send(Create<Packet>(PAYLOAD), m_hosts[1]->GetAddress(), 0x88b5);
    }
}

void
HostTxQueueTestCase::DoRun()
{
    Ptr<SwitchedEthernetChannel> channel = CreateObject<SwitchedEthernetChannel>();
    channel->SetAttribute("DataRate", DataRateValue(DataRate("1Gbps")));
    for (auto& host : m_hosts)
    {
        Ptr<Node> node = CreateObject<Node>();
        host = CreateObject<SwitchedEthernetHostDevice>();
        host->SetAddress(Mac48Address::Allocate());
        node->AddDevice(host);
        host->Attach(channel);
    }
    if (m_queueSize > 0)
    {
        m_hosts[0]->GetQueue()->SetAttribute(
            "MaxSize",
            QueueSizeValue(QueueSize(std::to_string(m_queueSize) + "p")));
    }
    std::vector<Time> arrivals;
    uint32_t drops = 0;
    m_hosts[1]->TraceConnectWithoutContext("MacRx", MakeBoundCallback(&Record, &arrivals));
    m_hosts[0]->TraceConnectWithoutContext("MacTxDrop", MakeBoundCallback(&Count, &drops));

    Simulator::Schedule(MicroSeconds(1), &HostTxQueueTestCase::SendBurst, this);
    Simulator::Run();

    // The first frame goes on the wire at once, the queue holds the next ones
    uint32_t sent = (m_queueSize == 0) ? BURST : 1 + m_queueSize;
    NS_TEST_EXPECT_MSG_EQ(arrivals.size(), sent, "Wrong number of frames received");
    NS_TEST_EXPECT_MSG_EQ(drops, BURST - sent, "Wrong number of frames dropped");
    Time txTime = DataRate("1Gbps").CalculateBytesTxTime(PAYLOAD + 14);
    for (size_t k = 1; k < arrivals.size(); k++)
    {
        NS_TEST_EXPECT_MSG_EQ(arrivals[k] - arrivals[k - 1],
                              txTime,
                              "Frame " << k << " not sent back to back");
    }
}

/// Host 0 sends a burst of 64-byte frames on a fast link
class HostExactRateTestCase : public TestCase
{
  public:
    /// \param rate the DataRate of the channel; empty = its default, 10 Gbps
    HostExactRateTestCase(const std::string& rate)
        : TestCase(rate.empty()
                       ? std::string("Short frames at the default rate (10 Gbps) keep the exact "
                                     "line rate")
                       : "Short frames on a " + rate + " link keep the exact line rate"),
          m_rate(rate)
    {
    }

  private:
    void DoRun() override
    {
        const uint32_t frames = 50;
        const uint32_t payload = 50; // with the Ethernet header a frame has 64 bytes
        Ptr<SwitchedEthernetChannel> channel = CreateObject<SwitchedEthernetChannel>();
        if (!m_rate.empty())
        {
            channel->SetAttribute("DataRate", DataRateValue(DataRate(m_rate)));
        }
        Ptr<SwitchedEthernetHostDevice> hosts[2];
        for (auto& host : hosts)
        {
            Ptr<Node> node = CreateObject<Node>();
            host = CreateObject<SwitchedEthernetHostDevice>();
            host->SetAddress(Mac48Address::Allocate());
            node->AddDevice(host);
            host->Attach(channel);
        }
        std::vector<Time> arrivals;
        hosts[1]->TraceConnectWithoutContext("MacRx", MakeBoundCallback(&Record, &arrivals));
        for (uint32_t k = 0; k < frames; k++)
        {
            Simulator::Schedule(MicroSeconds(1),
                                &SwitchedEthernetHostDevice::Send,
                                hosts[0],
                                Create<Packet>(payload),
                                hosts[1]->GetAddress(),
                                0x88b5);
        }
        Simulator::Run();
        Simulator::Destroy();

        NS_TEST_ASSERT_MSG_EQ(arrivals.size(), frames, "Frames were lost");
        const DataRate rate(m_rate.empty() ? "10Gbps" : m_rate);
        const double txNs = (payload + 14) * 8.0 / static_cast<double>(rate.GetBitRate()) * 1e9;
        for (size_t k = 1; k < arrivals.size(); k++)
        {
            // Frame k arrives k serialisation times after the first one
            double error = (arrivals[k] - arrivals[0]).GetNanoSeconds() - k * txNs;
            NS_TEST_EXPECT_MSG_LT_OR_EQ(std::abs(error),
                                        1.0,
                                        "Frame " << k << " is " << error
                                                 << " ns from its exact arrival");
        }
    }

    std::string m_rate; ///< the data rate of the link; empty = the default
};

/// The link of host 0 is detached before a burst, and during the first frame of
/// another burst; then it is attached again
class HostDetachTestCase : public TestCase
{
  public:
    HostDetachTestCase()
        : TestCase("Frames on a detached link are dropped and counted")
    {
    }

  private:
    void DoRun() override;

    void DoTeardown() override
    {
        Simulator::Destroy();
    }

    /// Host 0 hands \p n frames to its device
    void Send(uint32_t n);

    Ptr<SwitchedEthernetHostDevice> m_hosts[2];
};

void
HostDetachTestCase::Send(uint32_t n)
{
    for (uint32_t k = 0; k < n; k++)
    {
        m_hosts[0]->Send(Create<Packet>(PAYLOAD), m_hosts[1]->GetAddress(), 0x88b5);
    }
}

void
HostDetachTestCase::DoRun()
{
    Ptr<SwitchedEthernetChannel> channel = CreateObject<SwitchedEthernetChannel>();
    channel->SetAttribute("DataRate", DataRateValue(DataRate("1Gbps")));
    for (auto& host : m_hosts)
    {
        Ptr<Node> node = CreateObject<Node>();
        host = CreateObject<SwitchedEthernetHostDevice>();
        host->SetAddress(Mac48Address::Allocate());
        node->AddDevice(host);
        host->Attach(channel);
    }
    const uint32_t slot = 0; // host 0 was attached first
    std::vector<Time> arrivals;
    uint32_t macDrops = 0;
    std::vector<uint32_t> phyDrops;
    m_hosts[1]->TraceConnectWithoutContext("MacRx", MakeBoundCallback(&Record, &arrivals));
    m_hosts[0]->TraceConnectWithoutContext("MacTxDrop", MakeBoundCallback(&Count, &macDrops));
    m_hosts[0]->TraceConnectWithoutContext("PhyTxDrop",
                                           MakeBoundCallback(&RecordSize, &phyDrops));

    // 1) Detached: a burst of 3 frames is dropped (MacTxDrop)
    Simulator::Schedule(MicroSeconds(1), [channel]() { channel->Detach(slot); });
    Simulator::Schedule(MicroSeconds(2), &HostDetachTestCase::Send, this, 3);
    // 2) Attached, then detached 2 us into the first frame of a burst of 3: the
    //    first frame is lost (PhyTxDrop), the other two are dropped (MacTxDrop)
    Simulator::Schedule(MicroSeconds(50), [channel]() { channel->Reattach(slot); });
    Simulator::Schedule(MicroSeconds(60), &HostDetachTestCase::Send, this, 3);
    Simulator::Schedule(MicroSeconds(62), [channel]() { channel->Detach(slot); });
    // 3) Attached again: a burst of 2 frames arrives, back to back
    Simulator::Schedule(MicroSeconds(100), [channel]() { channel->Reattach(slot); });
    Simulator::Schedule(MicroSeconds(110), &HostDetachTestCase::Send, this, 2);
    Simulator::Run();

    NS_TEST_EXPECT_MSG_EQ(macDrops, 5, "Wrong number of frames dropped before sending");
    NS_TEST_EXPECT_MSG_EQ(phyDrops.size(), 1, "Wrong number of frames lost while sending");
    if (!phyDrops.empty())
    {
        NS_TEST_EXPECT_MSG_EQ(phyDrops[0], PAYLOAD + 14, "PhyTxDrop reported the wrong frame");
    }
    NS_TEST_EXPECT_MSG_EQ(arrivals.size(), 2, "Wrong number of frames received");
    if (arrivals.size() == 2)
    {
        NS_TEST_EXPECT_MSG_EQ(arrivals[1] - arrivals[0],
                              DataRate("1Gbps").CalculateBytesTxTime(PAYLOAD + 14),
                              "The last burst was not sent back to back");
    }
}

/// Two hosts, or two P4 switches without a P4 program (NIC mode), on one link,
/// their nodes in the given systems
class LinkSystemsTestCase : public TestCase
{
  public:
    /**
     * \param switches two P4 switches instead of two hosts
     * \param systemA the system of the first node
     * \param systemB the system of the second node
     */
    LinkSystemsTestCase(bool switches, uint32_t systemA, uint32_t systemB)
        : TestCase(std::string(switches ? "Two switches" : "Two hosts") +
                   (systemA != systemB ? " in systems " + std::to_string(systemA) + " and " +
                                             std::to_string(systemB) + " stop the simulation"
                                       : " in system " + std::to_string(systemA) + " run")),
          m_switches(switches),
          m_systems{systemA, systemB}
    {
    }

  private:
    void DoRun() override;

    bool m_switches;       ///< two P4 switches instead of two hosts
    uint32_t m_systems[2]; ///< the systems of the two nodes
};

void
LinkSystemsTestCase::DoRun()
{
    // An abort ends the process: the simulation runs in a child
    const ChildResult r = RunInChild([this]() {
        Ptr<SwitchedEthernetChannel> channel = CreateObject<SwitchedEthernetChannel>();
        for (uint32_t system : m_systems)
        {
            Ptr<Node> node = CreateObject<Node>(system);
            if (m_switches)
            {
                Ptr<P4SwitchNetDevice> device = CreateObject<P4SwitchNetDevice>();
                device->SetAddress(Mac48Address::Allocate());
                node->AddDevice(device);
                device->Attach(channel);
            }
            else
            {
                Ptr<SwitchedEthernetHostDevice> device = CreateObject<SwitchedEthernetHostDevice>();
                device->SetAddress(Mac48Address::Allocate());
                node->AddDevice(device);
                device->Attach(channel);
            }
        }
        Simulator::Run();
        Simulator::Destroy();
        std::cout << "The simulation ended" << std::endl;
    });

    const bool split = m_systems[0] != m_systems[1];
    NS_TEST_EXPECT_MSG_EQ(r.aborted, split, "Wrong ending, output: " << r.output);
    const bool refused =
        r.output.find("share a switched-Ethernet link") != std::string::npos &&
        r.output.find("(system " + std::to_string(m_systems[0]) + ")") != std::string::npos &&
        r.output.find("(system " + std::to_string(m_systems[1]) + ")") != std::string::npos;
    NS_TEST_EXPECT_MSG_EQ(refused, split, "Wrong message, output: " << r.output);
    const bool ended = r.output.find("The simulation ended") != std::string::npos;
    NS_TEST_EXPECT_MSG_EQ(ended, !split, "Wrong ending, output: " << r.output);
}

/// Host 0 sends a frame to host 1, a broadcast, a frame to another host and a
/// multicast. As CsmaNetDevice, host 1 passes every frame to its promiscuous
/// callback, with the Ethernet header removed and the packet type of the
/// destination, and the three frames for it to its receive callback and MacRx.
/// (The promiscuous callback got only the frames for the host, with the header,
/// and always PACKET_OTHERHOST.)
class HostPromiscuousTestCase : public TestCase
{
  public:
    HostPromiscuousTestCase()
        : TestCase("The promiscuous callback gets every frame, with its packet type")
    {
    }

  private:
    void DoTeardown() override
    {
        Simulator::Destroy();
    }

    void DoRun() override
    {
        Ptr<SwitchedEthernetChannel> channel = CreateObject<SwitchedEthernetChannel>();
        Ptr<SwitchedEthernetHostDevice> hosts[2];
        for (auto& host : hosts)
        {
            Ptr<Node> node = CreateObject<Node>();
            host = CreateObject<SwitchedEthernetHostDevice>();
            host->SetAddress(Mac48Address::Allocate());
            node->AddDevice(host);
            host->Attach(channel);
        }
        std::vector<std::pair<NetDevice::PacketType, uint32_t>> promiscuous;
        uint32_t received = 0;
        std::vector<Time> macRx;
        hosts[1]->SetPromiscReceiveCallback(MakeBoundCallback(&Promiscuous, &promiscuous));
        hosts[1]->SetReceiveCallback(MakeBoundCallback(&Received, &received));
        hosts[1]->TraceConnectWithoutContext("MacRx", MakeBoundCallback(&Record, &macRx));
        const Mac48Address destinations[] = {Mac48Address::ConvertFrom(hosts[1]->GetAddress()),
                                             Mac48Address::GetBroadcast(),
                                             Mac48Address("00:00:00:00:99:99"),
                                             Mac48Address::GetMulticast(Ipv4Address("239.1.1.1"))};
        for (const Mac48Address& destination : destinations)
        {
            Simulator::Schedule(MicroSeconds(1), [&hosts, destination]() {
                hosts[0]->Send(Create<Packet>(PAYLOAD), destination, 0x88b5);
            });
        }
        Simulator::Run();

        const NetDevice::PacketType types[] = {NetDevice::PACKET_HOST,
                                               NetDevice::PACKET_BROADCAST,
                                               NetDevice::PACKET_OTHERHOST,
                                               NetDevice::PACKET_MULTICAST};
        NS_TEST_ASSERT_MSG_EQ(promiscuous.size(), 4, "Frames to the promiscuous callback");
        for (size_t i = 0; i < 4; i++)
        {
            NS_TEST_EXPECT_MSG_EQ(promiscuous[i].first, types[i], "Packet type of frame " << i);
            NS_TEST_EXPECT_MSG_EQ(promiscuous[i].second, PAYLOAD, "Header left on frame " << i);
        }
        NS_TEST_EXPECT_MSG_EQ(received, 3, "Frames to the receive callback");
        NS_TEST_EXPECT_MSG_EQ(macRx.size(), 3, "Frames in MacRx");
    }
};

static class SwitchedEthernetHostTestSuite : public TestSuite
{
  public:
    SwitchedEthernetHostTestSuite()
        : TestSuite("switched-ethernet-host", TestSuite::Type::UNIT)
    {
        AddTestCase(new HostTxQueueTestCase(0), P4SIM_TEST_QUICK);
        AddTestCase(new HostTxQueueTestCase(5), P4SIM_TEST_QUICK);
        AddTestCase(new HostDetachTestCase(), P4SIM_TEST_QUICK);
        AddTestCase(new HostPromiscuousTestCase(), P4SIM_TEST_QUICK);
        AddTestCase(new HostExactRateTestCase(""), P4SIM_TEST_QUICK);
        AddTestCase(new HostExactRateTestCase("100Gbps"), P4SIM_TEST_QUICK);
        AddTestCase(new HostExactRateTestCase("400Gbps"), P4SIM_TEST_QUICK);
        AddTestCase(new LinkSystemsTestCase(false, 0, 1), P4SIM_TEST_QUICK);
        AddTestCase(new LinkSystemsTestCase(true, 0, 1), P4SIM_TEST_QUICK);
        AddTestCase(new LinkSystemsTestCase(false, 1, 1), P4SIM_TEST_QUICK);
        AddTestCase(new LinkSystemsTestCase(true, 1, 1), P4SIM_TEST_QUICK);
    }
} g_switchedEthernetHostTestSuite;
