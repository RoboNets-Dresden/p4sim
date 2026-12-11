/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

/**
 * \file
 * Tests of P4sim with ns-3's distributed simulators (MPI); built only with
 * --enable-mpi.
 * - The example p4-mpi, run by mpiexec with 1, 2 and 3 processes (ranks), with
 *   the null message simulator and with the ranks of P4MpiHelper::Partition(),
 *   receives every packet, and each run the same packets at the same times
 *   (built with --enable-examples).
 * - P4MpiHelper::GetRanks() gives the ranks blocks of neighboring switches, each
 *   with its hosts; a P4 point-to-point link shorter than the minimum lookahead
 *   and a CSMA link keep their nodes in one rank.
 * In a child process, with MPI in one process (a singleton of MPI) and nodes of
 * rank 1 that it does not simulate:
 * - P4PointToPointHelper::Install() gives the devices of a link between two
 *   ranks an MpiReceiver each, but not those of a link inside one rank;
 *   P4P2PChannel::EnableMpi() gives them to a link installed before MPI.
 * - A packet to the other rank over a link without an MpiReceiver, a packet
 *   bigger than an MPI message of ns-3, a switch port on a CSMA channel with a
 *   node of another rank, and a switched-Ethernet link between two ranks each
 *   end the simulation with its message.
 * - A switch of another rank gets no P4 core: no BMv2 and no Thrift port, so
 *   that it can have the explicit ThriftPort of a switch of this rank.
 * - P4MpiHelper::Partition() replaces the ranks of the nodes (all 0 in one
 *   process); without MPI, or once the simulation has started (in an event at
 *   0 s or later), it ends the simulation with its message.
 */

#include "run-in-child.h"

#include "ns3/core-module.h"
#include "ns3/csma-helper.h"
#include "ns3/mpi-interface.h"
#include "ns3/mpi-receiver.h"
#include "ns3/network-module.h"
#include "ns3/p4-mpi-helper.h"
#include "ns3/p4-p2p-channel.h"
#include "ns3/p4-p2p-helper.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/p4sim-ns3-compat.h"
#include "ns3/switched-ethernet-helper.h"
#include "ns3/test.h"

#include <array>
#include <cstdio>
#include <filesystem>
#include <netinet/in.h>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

using namespace ns3;

namespace
{

/**
 * Start a new simulation with ns-3's distributed simulator (granted time
 * window): call it before the first node
 */
void
UseDistributedSimulator()
{
    Simulator::Destroy();
    GlobalValue::Bind("SimulatorImplementationType", StringValue("ns3::DistributedSimulatorImpl"));
}

/**
 * Enable MPI in this process: a singleton of MPI, rank 0 of 1. Call it in a
 * child process, after UseDistributedSimulator(): MPI can be initialized only
 * once in a process.
 */
void
EnableMpi()
{
    static int argc = 1;
    static char name[] = "p4-mpi-test";
    static char* args[] = {name, nullptr};
    static char** argv = args;
    MpiInterface::Enable(&argc, &argv);
}

/// Simulate this process's nodes for 1 ms, then end MPI
void
RunAndDisable()
{
    Simulator::Stop(MilliSeconds(1));
    Simulator::Run();
    Simulator::Destroy();
    MpiInterface::Disable();
}

/**
 * A P4 point-to-point link of 10 us between two nodes
 * \param a the first node
 * \param b the second node
 * \return the devices of \p a and \p b
 */
NetDeviceContainer
P4Link(Ptr<Node> a, Ptr<Node> b)
{
    P4PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate", StringValue("10Gbps"));
    p2p.SetChannelAttribute("Delay", StringValue("10us"));
    return p2p.Install(a, b);
}

/**
 * A line of P4 switches, each with a host on a switched-Ethernet port, and P4
 * point-to-point links of 10 us between neighbors; as the first nodes, node 2s
 * is switch s and node 2s + 1 its host. The switches have no P4 program: do not
 * start them.
 * \param n the number of switches
 * \param rank the rank of the nodes
 * \return the switches
 */
std::vector<Ptr<P4SwitchNetDevice>>
SwitchLine(uint32_t n, uint32_t rank)
{
    SwitchedEthernetHelper eth;
    std::vector<Ptr<P4SwitchNetDevice>> switches;
    for (uint32_t s = 0; s < n; s++)
    {
        Ptr<Node> node = CreateObject<Node>(rank);
        Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
        node->AddDevice(sw);
        eth.ConnectHost(sw, CreateObject<Node>(rank));
        switches.push_back(sw);
    }
    for (uint32_t s = 0; s + 1 < n; s++)
    {
        NetDeviceContainer link = P4Link(switches[s]->GetNode(), switches[s + 1]->GetNode());
        switches[s]->AddBridgePort(link.Get(0));
        switches[s + 1]->AddBridgePort(link.Get(1));
    }
    return switches;
}

/**
 * \param ranks the rank of each node
 * \return a digit for each one
 */
std::string
Digits(const std::vector<uint32_t>& ranks)
{
    std::string digits;
    for (uint32_t rank : ranks)
    {
        digits += std::to_string(rank);
    }
    return digits;
}

/**
 * Which devices of a link have an MpiReceiver
 * \param devices the two devices
 * \return "1" or "0" for each one
 */
std::string
Receivers(const NetDeviceContainer& devices)
{
    std::string marks;
    for (uint32_t i = 0; i < devices.GetN(); i++)
    {
        marks += devices.Get(i)->GetObject<MpiReceiver>() ? "1" : "0";
    }
    return marks;
}

/**
 * Send a packet from the first device of a link to the second one at 0 s
 * \param devices the two devices
 * \param bytes its size, before the Ethernet header: bytes of data, since ns-3
 * serializes a payload of zeros (Create<Packet>(size)) as just its size
 */
void
SendAtStart(const NetDeviceContainer& devices, uint32_t bytes)
{
    Ptr<NetDevice> from = devices.Get(0);
    const Address to = devices.Get(1)->GetAddress();
    Simulator::Schedule(Seconds(0), [from, to, bytes]() {
        std::cout << "MARK" << std::endl;
        const std::vector<uint8_t> data(bytes, 0xab);
        from->Send(Create<Packet>(data.data(), bytes), to, 0x0800);
    });
}

/**
 * A TCP port that is free now
 * \return its number, or 0 if none was found
 */
uint16_t
FreeTcpPort()
{
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
    {
        return 0;
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    socklen_t length = sizeof(address);
    uint16_t port = 0;
    if (bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0 &&
        getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) == 0)
    {
        port = ntohs(address.sin_port);
    }
    close(fd);
    return port;
}

} // namespace

/**
 * \ingroup p4sim-tests
 * The devices of a P4 point-to-point link between two ranks get an MpiReceiver
 * each from P4PointToPointHelper::Install(), or from P4P2PChannel::EnableMpi()
 * for a link installed before MPI; a link inside one rank gets none.
 */
class P4MpiReceiversTestCase : public TestCase
{
  public:
    P4MpiReceiversTestCase()
        : TestCase("A P4 point-to-point link between two ranks gets MPI receivers, one inside a "
                   "rank none")
    {
    }

  private:
    void DoRun() override
    {
        p4sim_test::ChildResult child = p4sim_test::RunInChild([]() {
            UseDistributedSimulator();
            // A link between ranks 0 and 1 before MPI is enabled
            NetDeviceContainer before = P4Link(CreateObject<Node>(0), CreateObject<Node>(1));
            const std::string marksBefore = Receivers(before);
            EnableMpi();
            Ptr<Node> a = CreateObject<Node>(0);
            NetDeviceContainer between = P4Link(a, CreateObject<Node>(1));
            NetDeviceContainer inside = P4Link(a, CreateObject<Node>(0));
            DynamicCast<P4P2PChannel>(before.Get(0)->GetChannel())->EnableMpi();
            std::cout << "RECEIVERS before=" << marksBefore << " between=" << Receivers(between)
                      << " inside=" << Receivers(inside) << " later=" << Receivers(before)
                      << std::endl;
            RunAndDisable();
        });
        NS_TEST_EXPECT_MSG_EQ(child.aborted, false, "The child ended: " << child.output);
        NS_TEST_EXPECT_MSG_NE(child.output.find("RECEIVERS before=00 between=11 inside=00 "
                                                "later=11"),
                              std::string::npos,
                              "Unexpected MPI receivers: " << child.output);
    }
};

/// A misuse of MPI that ends the simulation with a message
enum class Misuse
{
    NO_RECEIVER, ///< a packet over a link between ranks that has no MpiReceiver
    TOO_BIG,     ///< a packet bigger than an MPI message of ns-3
    CSMA_PORT,   ///< a switch port on a CSMA channel with a node of another rank
    ETHERNET_LINK,      ///< a switched-Ethernet link between two ranks
    PARTITION_NO_MPI,   ///< P4MpiHelper::Partition() without MPI
    PARTITION_AT_START, ///< P4MpiHelper::Partition() in an event at 0 s
    PARTITION_STARTED,  ///< P4MpiHelper::Partition() in an event at 1 us
};

/**
 * \ingroup p4sim-tests
 * A misuse of MPI ends the simulation with its message.
 */
class P4MpiMisuseTestCase : public TestCase
{
  public:
    /// \param misuse the misuse
    explicit P4MpiMisuseTestCase(Misuse misuse)
        : TestCase(std::string(Text(misuse).what) + " ends the simulation with its message"),
          m_misuse(misuse)
    {
    }

  private:
    /// A misuse and part of its message
    struct MisuseText
    {
        const char* what;    ///< for the name of the test case
        const char* message; ///< part of the message
    };

    /**
     * A switch with a case for each Misuse, so that the compiler warns about a
     * new one without its text
     *
     * \param misuse the misuse
     * \return its text
     */
    static MisuseText Text(Misuse misuse)
    {
        switch (misuse)
        {
        case Misuse::NO_RECEIVER:
            return {"A packet to another rank over a link installed before MPI",
                    "cannot carry packets between the two ranks: its devices have no MpiReceiver"};
        case Misuse::TOO_BIG:
            return {"A packet to another rank bigger than an MPI message",
                    "an MPI message of ns-3 holds at most 1984 bytes of a packet"};
        case Misuse::CSMA_PORT:
            return {"A switch port on a CSMA channel with a node of another rank",
                    "but only point-to-point links connect MPI processes"};
        case Misuse::ETHERNET_LINK:
            return {"A switched-Ethernet link between two ranks",
                    "share a switched-Ethernet link, but only point-to-point links connect MPI "
                    "processes"};
        case Misuse::PARTITION_NO_MPI:
            return {"P4MpiHelper::Partition() without MPI",
                    "P4MpiHelper::Partition(): MPI is not enabled"};
        case Misuse::PARTITION_AT_START:
            return {"P4MpiHelper::Partition() in an event at 0 s",
                    "P4MpiHelper::Partition(): the simulation has started"};
        case Misuse::PARTITION_STARTED:
            return {"P4MpiHelper::Partition() in an event at 1 us",
                    "P4MpiHelper::Partition(): the simulation has started"};
        }
        NS_ABORT_MSG("Unknown Misuse " << static_cast<int>(misuse));
        return {};
    }

    void DoRun() override
    {
        const Misuse misuse = m_misuse;
        // The mark comes before the call that ends the simulation
        p4sim_test::ChildResult child = p4sim_test::RunInChild([misuse]() {
            if (misuse == Misuse::PARTITION_NO_MPI)
            {
                // ns-3's default simulator, as in a program without MPI
                Simulator::Destroy();
            }
            else
            {
                UseDistributedSimulator();
            }
            switch (misuse)
            {
            case Misuse::NO_RECEIVER: {
                NetDeviceContainer link = P4Link(CreateObject<Node>(0), CreateObject<Node>(1));
                EnableMpi();
                SendAtStart(link, 100);
                break;
            }
            case Misuse::TOO_BIG: {
                EnableMpi();
                NetDeviceContainer link = P4Link(CreateObject<Node>(0), CreateObject<Node>(1));
                SendAtStart(link, 1990);
                break;
            }
            case Misuse::CSMA_PORT: {
                EnableMpi();
                Ptr<Node> node = CreateObject<Node>(0);
                Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
                node->AddDevice(sw);
                CsmaHelper csma;
                NetDeviceContainer link = csma.Install(NodeContainer(node, CreateObject<Node>(1)));
                sw->AddBridgePort(link.Get(0));
                std::cout << "MARK" << std::endl;
                break;
            }
            case Misuse::ETHERNET_LINK: {
                // A switch of this rank with a host of rank 1 on a
                // switched-Ethernet port; the switch checks it when it starts
                EnableMpi();
                Ptr<Node> node = CreateObject<Node>(0);
                Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
                node->AddDevice(sw);
                SwitchedEthernetHelper eth;
                eth.ConnectHost(sw, CreateObject<Node>(1));
                std::cout << "MARK" << std::endl;
                break;
            }
            case Misuse::PARTITION_NO_MPI: {
                P4Link(CreateObject<Node>(), CreateObject<Node>());
                std::cout << "MARK" << std::endl;
                P4MpiHelper::Partition();
                break;
            }
            case Misuse::PARTITION_AT_START:
            case Misuse::PARTITION_STARTED: {
                // At 0 s, the event runs after the nodes have started
                EnableMpi();
                P4Link(CreateObject<Node>(), CreateObject<Node>());
                const Time at = misuse == Misuse::PARTITION_AT_START ? Seconds(0) : MicroSeconds(1);
                Simulator::Schedule(at, []() {
                    std::cout << "MARK" << std::endl;
                    P4MpiHelper::Partition();
                });
                break;
            }
            }
            RunAndDisable();
        });
        NS_TEST_EXPECT_MSG_EQ(child.aborted, true, "The simulation did not end: " << child.output);
        NS_TEST_EXPECT_MSG_NE(child.output.find(Text(misuse).message),
                              std::string::npos,
                              "Unexpected message: " << child.output);
        NS_TEST_EXPECT_MSG_NE(child.output.find("MARK"),
                              std::string::npos,
                              "It ended before the misuse: " << child.output);
    }

    Misuse m_misuse; ///< the misuse
};

/**
 * \ingroup p4sim-tests
 * Two switches with the same explicit ThriftPort, one of this rank and one of
 * another rank: only the first one gets a P4 core and a Thrift port, so they do
 * not clash, as they would in two processes of one machine.
 */
class P4MpiRemoteSwitchTestCase : public TestCase
{
  public:
    P4MpiRemoteSwitchTestCase()
        : TestCase("A switch of another rank gets no P4 core and no Thrift port")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        const std::string json = CreateDataDirFilename("p4src/cut_through/l2_switch_v1model.json");
        const std::string flowTable =
            CreateDataDirFilename("p4src/cut_through/flowtable_3ports.txt");
        const uint16_t port = FreeTcpPort();
        NS_TEST_ASSERT_MSG_NE(port, 0, "No free TCP port");
        p4sim_test::ChildResult child = p4sim_test::RunInChild([json, flowTable, port]() {
            UseDistributedSimulator();
            EnableMpi();
            std::vector<Ptr<P4SwitchNetDevice>> switches;
            for (uint32_t rank = 0; rank < 2; rank++)
            {
                Ptr<Node> node = CreateObject<Node>(rank);
                Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
                sw->SetAttribute("P4SwitchArch", UintegerValue(0));
                sw->SetAttribute("JsonPath", StringValue(json));
                sw->SetAttribute("FlowTablePath", StringValue(flowTable));
                sw->SetAttribute("ThriftPort", UintegerValue(port));
                node->AddDevice(sw);
                switches.push_back(sw);
            }
            NetDeviceContainer link = P4Link(switches[0]->GetNode(), switches[1]->GetNode());
            switches[0]->AddBridgePort(link.Get(0));
            switches[1]->AddBridgePort(link.Get(1));
            Simulator::Stop(MilliSeconds(1));
            Simulator::Run();
            std::cout << "CORES rank0=" << (switches[0]->GetCore() != nullptr)
                      << " rank1=" << (switches[1]->GetCore() != nullptr) << std::endl;
            Simulator::Destroy();
            MpiInterface::Disable();
        });
        NS_TEST_EXPECT_MSG_EQ(child.aborted, false, "The child ended: " << child.output);
        NS_TEST_EXPECT_MSG_NE(child.output.find("CORES rank0=1 rank1=0"),
                              std::string::npos,
                              "Unexpected P4 cores: " << child.output);
    }
};

/**
 * \ingroup p4sim-tests
 * P4MpiHelper::GetRanks() on a line of 4 switches, each with a host: blocks of
 * neighboring switches with their hosts, the highest ranks empty with more ranks
 * than switches; a minimum lookahead above the delay of the links, or a CSMA
 * link between two switches, keeps their nodes in one rank.
 */
class P4MpiGetRanksTestCase : public TestCase
{
  public:
    P4MpiGetRanksTestCase()
        : TestCase("P4MpiHelper::GetRanks() gives each rank neighboring switches with their hosts")
    {
    }

  private:
    void DoRun() override
    {
        // In a child process, as the other tests, for a list of nodes of its own
        p4sim_test::ChildResult child = p4sim_test::RunInChild([]() {
            Simulator::Destroy();
            std::vector<Ptr<P4SwitchNetDevice>> switches = SwitchLine(4, 0);
            std::cout << "RANKS";
            for (uint32_t ranks = 1; ranks <= 5; ranks++)
            {
                std::cout << " " << ranks << ":" << Digits(P4MpiHelper::GetRanks(ranks));
            }
            std::cout << " 10us:" << Digits(P4MpiHelper::GetRanks(4, MicroSeconds(10)))
                      << " 20us:" << Digits(P4MpiHelper::GetRanks(4, MicroSeconds(20)));
            CsmaHelper csma;
            csma.Install(NodeContainer(switches[1]->GetNode(), switches[2]->GetNode()));
            std::cout << " csma:" << Digits(P4MpiHelper::GetRanks(2)) << std::endl;
            Simulator::Destroy();
        });
        NS_TEST_EXPECT_MSG_EQ(child.aborted, false, "The child ended: " << child.output);
        NS_TEST_EXPECT_MSG_NE(child.output.find("RANKS 1:00000000 2:00001111 3:00111122 "
                                                "4:00112233 5:00112233 10us:00112233 "
                                                "20us:00000000 csma:00111111"),
                              std::string::npos,
                              "Unexpected ranks: " << child.output);
    }
};

/**
 * \ingroup p4sim-tests
 * P4MpiHelper::Partition() in one process (a singleton of MPI): the nodes of a
 * line of two switches, created in rank 1, are of rank 0 then, and the links
 * get no MpiReceiver.
 */
class P4MpiPartitionTestCase : public TestCase
{
  public:
    P4MpiPartitionTestCase()
        : TestCase("P4MpiHelper::Partition() replaces the ranks of the nodes")
    {
    }

  private:
    void DoRun() override
    {
        p4sim_test::ChildResult child = p4sim_test::RunInChild([]() {
            UseDistributedSimulator();
            EnableMpi();
            std::vector<Ptr<P4SwitchNetDevice>> switches = SwitchLine(2, 1);
            const bool localBefore = P4MpiHelper::IsLocal(switches[0]->GetNode());
            const uint32_t groups = P4MpiHelper::Partition();
            std::vector<uint32_t> ranks;
            for (uint32_t id = 0; id < NodeList::GetNNodes(); id++)
            {
                ranks.push_back(NodeList::GetNode(id)->GetSystemId());
            }
            NetDeviceContainer link; // port 1 of both: the P4 point-to-point link
            link.Add(switches[0]->GetBridgePort(1));
            link.Add(switches[1]->GetBridgePort(1));
            std::cout << "PARTITION groups=" << groups << " ranks=" << Digits(ranks)
                      << " local=" << localBefore << P4MpiHelper::IsLocal(switches[0]->GetNode())
                      << " receivers=" << Receivers(link) << std::endl;
            // The switches have no P4 program: they do not start
            Simulator::Destroy();
            MpiInterface::Disable();
        });
        NS_TEST_EXPECT_MSG_EQ(child.aborted, false, "The child ended: " << child.output);
        NS_TEST_EXPECT_MSG_NE(child.output.find("PARTITION groups=2 ranks=0000 local=01 "
                                                "receivers=00"),
                              std::string::npos,
                              "Unexpected partition: " << child.output);
    }
};

#ifdef P4SIM_MPI_EXAMPLE
/**
 * \ingroup p4sim-tests
 * The example p4-mpi, run by mpiexec through ./ns3 run (as ns-3's tests of its
 * MPI examples do; from the top folder of ns-3, as test.py runs the tests) with
 * 1, 2 and 3 ranks, with 3 ranks of the null message simulator, and with the
 * ranks of P4MpiHelper::Partition() (--partition): every run receives every
 * packet, and the same packets at the same times.
 */
class P4MpiRanksTestCase : public TestCase
{
  public:
    P4MpiRanksTestCase()
        : TestCase("p4-mpi in 1, 2 and 3 ranks receives the same packets at the same times")
    {
    }

  private:
    /**
     * Run the example
     * \param ranks the number of processes
     * \param args more arguments
     * \param[out] output what it wrote
     * \return its line "received ...", or "" if it wrote none
     */
    std::string Run(uint32_t ranks, const std::string& args, std::string& output)
    {
        const std::filesystem::path dir =
            std::filesystem::absolute(CreateTempDirFilename("p4-mpi-run"));
        std::filesystem::create_directories(dir);
        std::ostringstream command;
        command << "python3 ./ns3 run p4-mpi --no-build --cwd=" << dir
                << " --command-template=\"mpiexec -n " << ranks << " %s --packets=200 " << args
                << "\" 2>&1";
        output = "$ " + command.str() + "\n";
        FILE* pipe = popen(command.str().c_str(), "r");
        if (!pipe)
        {
            return "";
        }
        std::array<char, 4096> buffer;
        for (size_t n; (n = fread(buffer.data(), 1, buffer.size(), pipe)) > 0;)
        {
            output.append(buffer.data(), n);
        }
        const int status = pclose(pipe);
        std::istringstream lines(output);
        std::string received;
        for (std::string line; std::getline(lines, line);)
        {
            if (line.rfind("received ", 0) == 0)
            {
                received = line;
            }
        }
        return status == 0 ? received : "";
    }

    void DoRun() override
    {
        NS_TEST_ASSERT_MSG_EQ(std::filesystem::exists("ns3"),
                              true,
                              "Run the tests from the top folder of ns-3 (test.py does)");
        std::string output;
        const std::string expected = Run(1, "", output);
        // 8 hosts of 200 packets
        NS_TEST_ASSERT_MSG_EQ(expected.rfind("received 1600 of 1600 packets, ", 0),
                              0,
                              "One rank: " << output);
        NS_TEST_EXPECT_MSG_NE(output.find("switches per rank: 4\n"),
                              std::string::npos,
                              "One rank: " << output);

        /// A run in several ranks
        struct Ranks
        {
            uint32_t ranks;       ///< the number of ranks
            std::string args;     ///< more arguments
            std::string switches; ///< the switches of each rank
        };

        // Switch s in rank s % ranks, or blocks of neighbors with --partition
        const std::vector<Ranks> runs = {{2, "", "2 2"},
                                         {3, "", "2 1 1"},
                                         {3, "--nullmsg", "2 1 1"},
                                         {2, "--partition", "2 2"},
                                         {3, "--partition --nullmsg", "1 2 1"}};
        for (const auto& run : runs)
        {
            NS_TEST_EXPECT_MSG_EQ(Run(run.ranks, run.args, output),
                                  expected,
                                  run.ranks << " ranks " << run.args << ": " << output);
            NS_TEST_EXPECT_MSG_NE(output.find("switches per rank: " + run.switches + "\n"),
                                  std::string::npos,
                                  run.ranks << " ranks " << run.args << ": " << output);
        }
    }
};
#endif

/**
 * \ingroup p4sim-tests
 * Tests of P4sim with ns-3's distributed simulators (MPI)
 */
class P4MpiTestSuite : public TestSuite
{
  public:
    P4MpiTestSuite()
        : TestSuite("p4-mpi", TestSuite::Type::UNIT)
    {
        AddTestCase(new P4MpiReceiversTestCase(), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiMisuseTestCase(Misuse::NO_RECEIVER), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiMisuseTestCase(Misuse::TOO_BIG), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiMisuseTestCase(Misuse::CSMA_PORT), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiMisuseTestCase(Misuse::ETHERNET_LINK), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiRemoteSwitchTestCase(), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiGetRanksTestCase(), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiPartitionTestCase(), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiMisuseTestCase(Misuse::PARTITION_NO_MPI), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiMisuseTestCase(Misuse::PARTITION_AT_START), P4SIM_TEST_QUICK);
        AddTestCase(new P4MpiMisuseTestCase(Misuse::PARTITION_STARTED), P4SIM_TEST_QUICK);
#ifdef P4SIM_MPI_EXAMPLE
        AddTestCase(new P4MpiRanksTestCase(), P4SIM_TEST_QUICK);
#endif
    }
};

/// The test suite
static P4MpiTestSuite g_p4MpiTestSuite;
