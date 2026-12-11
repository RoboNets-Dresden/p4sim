/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

/**
 * \file
 * Tests of P4MtpHelper, which runs a P4sim network with the multithreaded
 * simulator of Unison for ns-3; built only with --enable-mtp. The network: two
 * v1model switches (p4src/cut_through/l2_switch_v1model.json, which floods a
 * frame to an unknown address), each with two hosts on ports 0 and 1, and the
 * other switch on port 2.
 * - GetSystems(): a switch and its switched-Ethernet hosts are one system; a P4
 *   point-to-point link with a delay between the switches connects two systems,
 *   and each node is a system of its own when every link is one; a link without
 *   a delay or below the minimum lookahead, a CSMA link and a switched-Ethernet
 *   link between the switches keep the network in one system, the last also
 *   with GetSystems()'s default links. With P2P_AND_ETHERNET_LINKS, a
 *   switched-Ethernet link connects two systems too, unless it has no delay or
 *   one below the minimum lookahead.
 * - Partition() without Enable(), a second time, or in an event once
 *   Simulator::Run() has started ends the simulation with its message, and so
 *   do Detach() and Reattach() (by index and by device) on a switched-Ethernet
 *   link that it cut.
 * - Each host sends a broadcast frame: with Unison and two threads, the hosts
 *   receive the same frames at the same times as with ns-3's default simulator,
 *   with a P4 point-to-point link between two systems, with a switched-Ethernet
 *   one, with every switched-Ethernet link cut between cut-through switches, and
 *   with Partition()'s default links, which keep a switched-Ethernet link
 *   between the switches in one system. Partition() adds a point-to-point
 *   SimpleNetDevice to each end of a cut switched-Ethernet link, with the delay
 *   of that link, and no other one.
 */

#include "run-in-child.h"

#include "ns3/core-module.h"
#include "ns3/csma-helper.h"
#include "ns3/eth-net-device.h"
#include "ns3/network-module.h"
#include "ns3/p4-mtp-helper.h"
#include "ns3/p4-p2p-helper.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/p4sim-ns3-compat.h"
#include "ns3/switched-ethernet-channel.h"
#include "ns3/test.h"

#include <algorithm>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

using namespace ns3;

namespace
{

/// A link of the network
enum class Link
{
    SWITCHED_ETHERNET, ///< switched Ethernet
    P4_P2P,            ///< P4 point-to-point (bridge ports at the switches)
    CSMA,              ///< CSMA (bridge ports)
};

/// The frames that a host received and the sum of their arrival times
struct Received
{
    uint32_t frames{0}; ///< frames
    int64_t timeSum{0}; ///< sum of the arrival times, in ns
};

/**
 * Count a received frame
 * \param received the counter of the host
 * \param packet the frame
 */
void
Record(Received* received, Ptr<const Packet>)
{
    received->frames++;
    received->timeSum += Simulator::Now().GetNanoSeconds();
}

/// The network of the tests
struct Network
{
    std::vector<Ptr<Node>> nodes;      ///< switch 0, its two hosts, switch 1, its two hosts
    std::vector<Ptr<NetDevice>> hosts; ///< the devices of the four hosts
    std::vector<Ptr<SwitchedEthernetChannel>> ethernet; ///< its switched-Ethernet links
};

} // namespace

/**
 * \ingroup p4sim-tests
 * A test that builds the network
 */
class P4MtpTestCase : public TestCase
{
  public:
    /// \param name the name of the test
    explicit P4MtpTestCase(const std::string& name)
        : TestCase(name)
    {
    }

  protected:
    /**
     * Build the network
     * \param switchLink the link between the switches
     * \param hostLink the links between a switch and its hosts
     * \param switchDelay the delay of the link between the switches
     * \param hostDelay the delay of the links to the hosts
     * \param profile the TargetProfile of the switches, or "" for none
     * \return the network
     */
    Network Build(Link switchLink,
                  Link hostLink,
                  Time switchDelay,
                  Time hostDelay,
                  const std::string& profile = "")
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Network net;
        Ptr<P4SwitchNetDevice> switches[2];
        for (int s = 0; s < 2; s++)
        {
            Ptr<Node> node = CreateObject<Node>();
            net.nodes.push_back(node);
            switches[s] = CreateObject<P4SwitchNetDevice>();
            switches[s]->SetAttribute("P4SwitchArch", UintegerValue(0));
            switches[s]->SetAttribute(
                "JsonPath",
                StringValue(CreateDataDirFilename("p4src/cut_through/l2_switch_v1model.json")));
            switches[s]->SetAttribute(
                "FlowTablePath",
                StringValue(CreateDataDirFilename("p4src/cut_through/flowtable_3ports.txt")));
            if (!profile.empty())
            {
                switches[s]->SetAttribute("TargetProfile", StringValue(profile));
            }
            node->AddDevice(switches[s]);
            for (int h = 0; h < 2; h++)
            {
                Ptr<Node> hostNode = CreateObject<Node>();
                net.nodes.push_back(hostNode);
                Ptr<NetDevice> hostDevice =
                    Connect(net, switches[s], hostNode, hostLink, hostDelay);
                std::ostringstream address;
                address << "00:00:00:00:00:0" << (2 * s + h + 1);
                hostDevice->SetAddress(Mac48Address(address.str().c_str()));
                net.hosts.push_back(hostDevice);
            }
        }
        Connect(net, switches[0], switches[1]->GetNode(), switchLink, switchDelay, switches[1]);
        return net;
    }

  private:
    /**
     * Connect a switch to a node on its next port
     * \param net the network, which gets a switched-Ethernet link
     * \param sw the switch
     * \param node the node
     * \param link the link
     * \param delay its delay
     * \param otherSwitch the switch of \p node, or nullptr for a host
     * \return the device of \p node
     */
    Ptr<NetDevice> Connect(Network& net,
                           Ptr<P4SwitchNetDevice> sw,
                           Ptr<Node> node,
                           Link link,
                           Time delay,
                           Ptr<P4SwitchNetDevice> otherSwitch = nullptr)
    {
        if (link == Link::SWITCHED_ETHERNET)
        {
            Ptr<SwitchedEthernetChannel> channel = CreateObject<SwitchedEthernetChannel>();
            channel->SetAttribute("Delay", TimeValue(delay));
            net.ethernet.push_back(channel);
            sw->Attach(channel);
            if (otherSwitch)
            {
                otherSwitch->Attach(channel);
                return otherSwitch;
            }
            Ptr<SwitchedEthernetHostDevice> host = CreateObject<SwitchedEthernetHostDevice>();
            node->AddDevice(host);
            host->Attach(channel);
            return host;
        }
        NetDeviceContainer devices;
        if (link == Link::P4_P2P)
        {
            P4PointToPointHelper p2p;
            p2p.SetDeviceAttribute("DataRate", StringValue("10Gbps"));
            p2p.SetChannelAttribute("Delay", TimeValue(delay));
            devices = p2p.Install(sw->GetNode(), node);
        }
        else
        {
            CsmaHelper csma;
            csma.SetChannelAttribute("Delay", TimeValue(delay));
            devices = csma.Install(NodeContainer(sw->GetNode(), node));
        }
        sw->AddBridgePort(devices.Get(0));
        if (otherSwitch)
        {
            otherSwitch->AddBridgePort(devices.Get(1));
        }
        return devices.Get(1);
    }
};

/**
 * \ingroup p4sim-tests
 * GetSystems() for the links of the network: the system of each node, in the
 * order switch 0, its hosts, switch 1, its hosts
 */
class P4MtpSystemsTestCase : public P4MtpTestCase
{
  public:
    /**
     * \param name what the case checks
     * \param switchLink the link between the switches
     * \param hostLink the links to the hosts
     * \param switchDelay the delay of the link between the switches
     * \param hostDelay the delay of the links to the hosts
     * \param minLookahead the first argument of GetSystems()
     * \param links the second one, or none for its default
     * \param expected the system of each node
     */
    P4MtpSystemsTestCase(const std::string& name,
                         Link switchLink,
                         Link hostLink,
                         Time switchDelay,
                         Time hostDelay,
                         Time minLookahead,
                         std::optional<P4MtpHelper::Links> links,
                         std::vector<uint32_t> expected)
        : P4MtpTestCase("GetSystems: " + name),
          m_switchLink(switchLink),
          m_hostLink(hostLink),
          m_switchDelay(switchDelay),
          m_hostDelay(hostDelay),
          m_minLookahead(minLookahead),
          m_links(links),
          m_expected(std::move(expected))
    {
    }

  private:
    void DoRun() override
    {
        Network net = Build(m_switchLink, m_hostLink, m_switchDelay, m_hostDelay);
        std::vector<uint32_t> systems = m_links ? P4MtpHelper::GetSystems(m_minLookahead, *m_links)
                                                : P4MtpHelper::GetSystems(m_minLookahead);
        for (std::size_t i = 0; i < net.nodes.size(); i++)
        {
            NS_TEST_EXPECT_MSG_EQ(systems.at(net.nodes[i]->GetId()),
                                  m_expected[i],
                                  "Node " << i << " of the network");
            // GetSystems() changes nothing
            NS_TEST_EXPECT_MSG_EQ(net.nodes[i]->GetSystemId(), 0, "Node " << i << " changed");
        }
        Simulator::Destroy();
    }

    Link m_switchLink;                ///< the link between the switches
    Link m_hostLink;                  ///< the links to the hosts
    Time m_switchDelay;               ///< the delay of the link between the switches
    Time m_hostDelay;                 ///< the delay of the links to the hosts
    Time m_minLookahead;              ///< the first argument of GetSystems()
    std::optional<P4MtpHelper::Links> m_links; ///< the second one, or none for its default
    std::vector<uint32_t> m_expected;          ///< the system of each node
};

/// A wrong use of P4MtpHelper::Partition()
enum class Misuse
{
    NO_ENABLE,  ///< without Enable()
    TWICE,      ///< a second time
    AT_START,   ///< in an event at 0 s, once Simulator::Run() has started
    DURING_RUN, ///< in an event at 1 ms
    DETACH_INDEX,    ///< then Detach(index) on a switched-Ethernet link that it cut
    DETACH_DEVICE,   ///< then Detach(device) on it
    REATTACH_INDEX,  ///< then Reattach(index) on it
    REATTACH_DEVICE, ///< then Reattach(device) on it
};

/**
 * \ingroup p4sim-tests
 * Partition() without Enable(), a second time, or in an event once
 * Simulator::Run() has started (at 0 s and at 1 ms), or Detach() or Reattach()
 * (by index or by device) on a switched-Ethernet link that it cut, ends the
 * simulation with its message, in a child process
 */
class P4MtpMisuseTestCase : public TestCase
{
  public:
    /// \param misuse how Partition() is called
    explicit P4MtpMisuseTestCase(Misuse misuse)
        : TestCase(std::string("Partition() ") + Text(misuse).how +
                   " ends the simulation with its message"),
          m_misuse(misuse)
    {
    }

  private:
    /// How Partition() is called, and the message that ends the simulation
    struct MisuseText
    {
        const char* how;     ///< for the name of the test case
        const char* message; ///< part of the message
    };

    /**
     * A switch with a case for each Misuse, so that the compiler warns about a
     * new one without its text
     *
     * \param misuse how Partition() is called
     * \return its text
     */
    static MisuseText Text(Misuse misuse)
    {
        switch (misuse)
        {
        case Misuse::NO_ENABLE:
            return {"without Enable()", "Call P4MtpHelper::Enable() first"};
        case Misuse::TWICE:
            return {"a second time", "the network is partitioned already"};
        case Misuse::AT_START:
            return {"in an event at 0 s", "the simulation has started"};
        case Misuse::DURING_RUN:
            return {"in an event at 1 ms", "the simulation has started"};
        case Misuse::DETACH_INDEX:
            return {"and then Detach(index) on a switched-Ethernet link that it cut",
                    "Detach(): the link connects two systems"};
        case Misuse::DETACH_DEVICE:
            return {"and then Detach(device) on a switched-Ethernet link that it cut",
                    "Detach(): the link connects two systems"};
        case Misuse::REATTACH_INDEX:
            return {"and then Reattach(index) on a switched-Ethernet link that it cut",
                    "Reattach(): the link connects two systems"};
        case Misuse::REATTACH_DEVICE:
            return {"and then Reattach(device) on a switched-Ethernet link that it cut",
                    "Reattach(): the link connects two systems"};
        }
        NS_ABORT_MSG("Unknown Misuse " << static_cast<int>(misuse));
        return {};
    }

    void DoRun() override
    {
        const Misuse misuse = m_misuse;
        // The mark comes before the call that ends the simulation
        p4sim_test::ChildResult result = p4sim_test::RunInChild([misuse]() {
            Simulator::Destroy();
            if (misuse != Misuse::NO_ENABLE)
            {
                P4MtpHelper::Enable(2);
            }
            CreateObject<Node>();
            switch (misuse)
            {
            case Misuse::NO_ENABLE:
                P4MtpHelper::Partition();
                break;
            case Misuse::TWICE:
                P4MtpHelper::Partition();
                std::cout << "MARK" << std::endl;
                P4MtpHelper::Partition();
                break;
            case Misuse::AT_START:
            case Misuse::DURING_RUN:
                Simulator::Schedule(misuse == Misuse::AT_START ? Seconds(0) : MilliSeconds(1),
                                    []() {
                                        std::cout << "MARK" << std::endl;
                                        P4MtpHelper::Partition();
                                    });
                Simulator::Run();
                break;
            case Misuse::DETACH_INDEX:
            case Misuse::DETACH_DEVICE:
            case Misuse::REATTACH_INDEX:
            case Misuse::REATTACH_DEVICE: {
                // A switch without a program (a NIC) and a host on a
                // switched-Ethernet link, each a system
                Ptr<SwitchedEthernetChannel> channel = CreateObject<SwitchedEthernetChannel>();
                channel->SetAttribute("Delay", TimeValue(MicroSeconds(1)));
                Ptr<P4SwitchNetDevice> nic = CreateObject<P4SwitchNetDevice>();
                CreateObject<Node>()->AddDevice(nic);
                nic->Attach(channel);
                Ptr<SwitchedEthernetHostDevice> host = CreateObject<SwitchedEthernetHostDevice>();
                CreateObject<Node>()->AddDevice(host);
                host->Attach(channel);
                P4MtpHelper::Partition(Time(0), P4MtpHelper::P2P_AND_ETHERNET_LINKS);
                std::cout << "MARK" << std::endl;
                if (misuse == Misuse::DETACH_INDEX)
                {
                    channel->Detach(uint32_t{1});
                }
                else if (misuse == Misuse::DETACH_DEVICE)
                {
                    channel->Detach(nic);
                }
                else if (misuse == Misuse::REATTACH_INDEX)
                {
                    channel->Reattach(uint32_t{1});
                }
                else
                {
                    channel->Reattach(nic);
                }
                break;
            }
            }
        });
        NS_TEST_EXPECT_MSG_EQ(result.aborted, true, "The simulation did not end");
        NS_TEST_EXPECT_MSG_NE(result.output.find(Text(misuse).message),
                              std::string::npos,
                              "Unexpected message: " << result.output);
        const bool marked = result.output.find("MARK") != std::string::npos;
        const bool expectMark = misuse != Misuse::NO_ENABLE;
        NS_TEST_EXPECT_MSG_EQ(marked,
                              expectMark,
                              "The call before the one that ends it: " << result.output);
    }

    Misuse m_misuse; ///< how Partition() is called
};

/// The links of a run of P4MtpRunTestCase and the systems they make
struct RunSetup
{
    const char* name;          ///< for the name of the test case
    Link switchLink;           ///< the link between the switches
    Time switchDelay;          ///< its delay
    Time minLookahead;         ///< the first argument of Partition()
    std::optional<P4MtpHelper::Links> links; ///< the second one, or none for its default
    const char* profile;                     ///< the TargetProfile of the switches, or ""
    uint32_t systems;          ///< the systems of the network
    uint32_t lookaheadDevices; ///< the devices that Partition() adds
};

/**
 * \ingroup p4sim-tests
 * Hosts 0 to 3 each send a broadcast frame, 10 us apart, over switched-Ethernet
 * links of 1 us and a link between the switches. With Unison and two threads
 * (in a child process), the network is the expected systems, and each host
 * receives the frames of the other three at the same times as with ns-3's
 * default simulator. Partition() adds a point-to-point SimpleNetDevice to each
 * end of a switched-Ethernet link that it cuts, on a channel with its delay, and
 * no other one.
 */
class P4MtpRunTestCase : public P4MtpTestCase
{
  public:
    /// \param setup the links and the systems they make
    explicit P4MtpRunTestCase(const RunSetup& setup)
        : P4MtpTestCase(std::string(setup.name) + ", in two threads: the same frames at the same "
                                                  "times as with the default simulator"),
          m_setup(setup)
    {
    }

  private:
    /**
     * The devices that Partition() added to the nodes: every point-to-point
     * SimpleNetDevice, and those of them that are not as they should be: on a
     * channel with a second device, on a node of another system, and with the
     * delay of the switched-Ethernet link between the two nodes
     * \param net the network
     * \return the number of such devices, and a space, and the number of
     *         wrong ones
     */
    static std::string LookaheadDevices(const Network& net)
    {
        uint32_t n = 0;
        uint32_t wrong = 0;
        for (const Ptr<Node>& node : net.nodes)
        {
            for (uint32_t i = 0; i < node->GetNDevices(); i++)
            {
                Ptr<SimpleNetDevice> device = DynamicCast<SimpleNetDevice>(node->GetDevice(i));
                if (!device || !device->IsPointToPoint())
                {
                    continue;
                }
                n++;
                Ptr<Channel> channel = device->GetChannel();
                if (!channel || channel->GetNDevices() != 2)
                {
                    wrong++;
                    continue;
                }
                Ptr<Node> other =
                    channel->GetDevice(channel->GetDevice(0) == device ? 1 : 0)->GetNode();
                TimeValue delay;
                channel->GetAttribute("Delay", delay);
                const bool link = std::any_of(net.ethernet.begin(),
                                              net.ethernet.end(),
                                              [&](const Ptr<SwitchedEthernetChannel>& ethernet) {
                                                  Ptr<Node> a = ethernet->GetDevice(0)->GetNode();
                                                  Ptr<Node> b = ethernet->GetDevice(1)->GetNode();
                                                  return ((a == node && b == other) ||
                                                          (a == other && b == node)) &&
                                                         ethernet->GetDelay() == delay.Get();
                                              });
                if (other->GetSystemId() == node->GetSystemId() || !link)
                {
                    wrong++;
                }
            }
        }
        return std::to_string(n) + " " + std::to_string(wrong);
    }

    /**
     * Build the network, send the frames and run the simulation
     * \param threads the threads of Unison; 0 for ns-3's default simulator
     * \return the number of systems (1 with the default simulator), the devices
     *         that Partition() added and the wrong ones among them, then for
     *         each host its frames and the sum of their arrival times
     */
    std::string Simulate(uint32_t threads)
    {
        if (threads > 0)
        {
            P4MtpHelper::Enable(threads);
        }
        Network net = Build(m_setup.switchLink,
                            Link::SWITCHED_ETHERNET,
                            m_setup.switchDelay,
                            MicroSeconds(1),
                            m_setup.profile);
        std::vector<Received> received(net.hosts.size());
        for (std::size_t h = 0; h < net.hosts.size(); h++)
        {
            net.hosts[h]->TraceConnectWithoutContext("MacRx",
                                                     MakeBoundCallback(&Record, &received[h]));
            Ptr<NetDevice> host = net.hosts[h];
            Simulator::ScheduleWithContext(
                host->GetNode()->GetId(),
                MicroSeconds(10 * (h + 1)),
                [host]() {
                    host->Send(Create<Packet>(100), Mac48Address::GetBroadcast(), 0x88b5);
                });
        }
        Simulator::Stop(MilliSeconds(1));
        uint32_t systems = 1;
        if (threads > 0)
        {
            systems = m_setup.links ? P4MtpHelper::Partition(m_setup.minLookahead, *m_setup.links)
                                    : P4MtpHelper::Partition(m_setup.minLookahead);
        }
        std::ostringstream result;
        result << systems << " " << LookaheadDevices(net);
        Simulator::Run();
        for (const Received& r : received)
        {
            result << " " << r.frames << " " << r.timeSum;
        }
        Simulator::Destroy();
        return result.str();
    }

    void DoRun() override
    {
        const std::string sequential = Simulate(0);
        p4sim_test::ChildResult child = p4sim_test::RunInChild([this]() {
            Simulator::Destroy();
            const std::string result = Simulate(2);
            std::cout << "RESULT " << result << std::endl;
        });
        const std::size_t at = child.output.find("RESULT ");
        NS_TEST_ASSERT_MSG_NE(at, std::string::npos, "Unison's run failed: " << child.output);
        std::istringstream parallel(child.output.substr(at + 7));
        std::istringstream expected(sequential);
        uint32_t systems = 0;
        uint32_t devices = 0;
        uint32_t wrong = 1;
        uint32_t one = 0;
        uint32_t none = 1;
        uint32_t noneWrong = 1;
        parallel >> systems >> devices >> wrong;
        expected >> one >> none >> noneWrong;
        NS_TEST_EXPECT_MSG_EQ(systems, m_setup.systems, "Systems of the network");
        NS_TEST_EXPECT_MSG_EQ(devices, m_setup.lookaheadDevices, "Devices that Partition() added");
        NS_TEST_EXPECT_MSG_EQ(wrong, 0, "Added devices not on a cut link, or not with its delay");
        NS_TEST_EXPECT_MSG_EQ(none, 0, "Devices without Partition()");
        for (int h = 0; h < 4; h++)
        {
            uint32_t frames = 0;
            uint32_t framesExpected = 0;
            int64_t timeSum = 0;
            int64_t timeSumExpected = 0;
            parallel >> frames >> timeSum;
            expected >> framesExpected >> timeSumExpected;
            NS_TEST_EXPECT_MSG_EQ(framesExpected, 3, "Host " << h << ", default simulator");
            NS_TEST_EXPECT_MSG_EQ(frames, framesExpected, "Frames of host " << h);
            NS_TEST_EXPECT_MSG_EQ(timeSum, timeSumExpected, "Arrival times of host " << h);
        }
    }

    RunSetup m_setup; ///< the links and the systems they make
};

/**
 * \ingroup p4sim-tests
 * The tests of P4MtpHelper
 */
static class P4MtpHelperTestSuite : public TestSuite
{
  public:
    P4MtpHelperTestSuite()
        : TestSuite("p4-mtp-helper", TestSuite::Type::UNIT)
    {
        const Time us = MicroSeconds(1);
        const P4MtpHelper::Links p2p = P4MtpHelper::P2P_LINKS;
        const P4MtpHelper::Links ethernet = P4MtpHelper::P2P_AND_ETHERNET_LINKS;
        AddTestCase(new P4MtpSystemsTestCase("a switch and its switched-Ethernet hosts are one "
                                             "system, a P4 point-to-point link connects two",
                                             Link::P4_P2P,
                                             Link::SWITCHED_ETHERNET,
                                             us,
                                             us,
                                             Time(0),
                                             p2p,
                                             {1, 1, 1, 2, 2, 2}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4MtpSystemsTestCase("every link P4 point to point: each node a system",
                                             Link::P4_P2P,
                                             Link::P4_P2P,
                                             us,
                                             us,
                                             Time(0),
                                             p2p,
                                             {1, 2, 3, 4, 5, 6}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4MtpSystemsTestCase("a P4 point-to-point link below the minimum "
                                             "lookahead keeps its nodes in one system",
                                             Link::P4_P2P,
                                             Link::SWITCHED_ETHERNET,
                                             us,
                                             us,
                                             MicroSeconds(2),
                                             p2p,
                                             {1, 1, 1, 1, 1, 1}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4MtpSystemsTestCase("a P4 point-to-point link without a delay keeps its "
                                             "nodes in one system",
                                             Link::P4_P2P,
                                             Link::SWITCHED_ETHERNET,
                                             Time(0),
                                             Time(0),
                                             Time(0),
                                             p2p,
                                             {1, 1, 1, 1, 1, 1}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4MtpSystemsTestCase("a CSMA link keeps its nodes in one system",
                                             Link::CSMA,
                                             Link::SWITCHED_ETHERNET,
                                             us,
                                             us,
                                             Time(0),
                                             p2p,
                                             {1, 1, 1, 1, 1, 1}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4MtpSystemsTestCase("by default, a switched-Ethernet link between "
                                             "switches keeps them in one system",
                                             Link::SWITCHED_ETHERNET,
                                             Link::SWITCHED_ETHERNET,
                                             us,
                                             us,
                                             Time(0),
                                             std::nullopt,
                                             {1, 1, 1, 1, 1, 1}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4MtpSystemsTestCase("with P2P_AND_ETHERNET_LINKS, every "
                                             "switched-Ethernet link connects two systems",
                                             Link::SWITCHED_ETHERNET,
                                             Link::SWITCHED_ETHERNET,
                                             us,
                                             us,
                                             Time(0),
                                             ethernet,
                                             {1, 2, 3, 4, 5, 6}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4MtpSystemsTestCase("with P2P_AND_ETHERNET_LINKS, switched-Ethernet "
                                             "links below the minimum lookahead keep their "
                                             "nodes in one system",
                                             Link::SWITCHED_ETHERNET,
                                             Link::SWITCHED_ETHERNET,
                                             MicroSeconds(2),
                                             us,
                                             MicroSeconds(2),
                                             ethernet,
                                             {1, 1, 1, 2, 2, 2}),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4MtpSystemsTestCase("with P2P_AND_ETHERNET_LINKS, switched-Ethernet "
                                             "links without a delay keep their nodes in one "
                                             "system",
                                             Link::SWITCHED_ETHERNET,
                                             Link::SWITCHED_ETHERNET,
                                             Time(0),
                                             Time(0),
                                             Time(0),
                                             ethernet,
                                             {1, 1, 1, 1, 1, 1}),
                    P4SIM_TEST_QUICK);
        for (Misuse misuse : {Misuse::NO_ENABLE,
                              Misuse::TWICE,
                              Misuse::AT_START,
                              Misuse::DURING_RUN,
                              Misuse::DETACH_INDEX,
                              Misuse::DETACH_DEVICE,
                              Misuse::REATTACH_INDEX,
                              Misuse::REATTACH_DEVICE})
        {
            AddTestCase(new P4MtpMisuseTestCase(misuse), P4SIM_TEST_QUICK);
        }
        const RunSetup runs[] = {
            {"A P4 point-to-point link between two systems",
             Link::P4_P2P,
             us,
             Time(0),
             p2p,
             "",
             2,
             0},
            {"A switched-Ethernet link between two systems",
             Link::SWITCHED_ETHERNET,
             MicroSeconds(2),
             MicroSeconds(2),
             ethernet,
             "",
             2,
             2},
            {"Cut-through switches, each node a system",
             Link::SWITCHED_ETHERNET,
             us,
             Time(0),
             ethernet,
             "cut-through-reference",
             6,
             10},
            {"By default, a switched-Ethernet link between the switches keeps them in one "
             "system",
             Link::SWITCHED_ETHERNET,
             us,
             Time(0),
             std::nullopt,
             "",
             1,
             0},
        };
        for (const RunSetup& setup : runs)
        {
            AddTestCase(new P4MtpRunTestCase(setup), P4SIM_TEST_QUICK);
        }
    }
} g_p4MtpHelperTestSuite; ///< the suite
