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
 * - The example p4-mpi, run by mpiexec with 1, 2 and 3 processes (ranks), and
 *   with the null message simulator, receives every packet, and each run the
 *   same packets at the same times (built with --enable-examples).
 * In a child process, with MPI in one process (a singleton of MPI) and nodes of
 * rank 1 that it does not simulate:
 * - P4PointToPointHelper::Install() gives the devices of a link between two
 *   ranks an MpiReceiver each, but not those of a link inside one rank;
 *   P4P2PChannel::EnableMpi() gives them to a link installed before MPI.
 * - A packet to the other rank over a link without an MpiReceiver, a packet
 *   bigger than an MPI message of ns-3, and a switch port on a CSMA channel with
 *   a node of another rank each end the simulation with its message.
 * - A switch of another rank gets no P4 core: no BMv2 and no Thrift port, so
 *   that it can have the explicit ThriftPort of a switch of this rank.
 */

#include "run-in-child.h"

#include "ns3/core-module.h"
#include "ns3/csma-helper.h"
#include "ns3/mpi-interface.h"
#include "ns3/mpi-receiver.h"
#include "ns3/network-module.h"
#include "ns3/p4-p2p-channel.h"
#include "ns3/p4-p2p-helper.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/p4sim-ns3-compat.h"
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
        }
        NS_ABORT_MSG("Unknown Misuse " << static_cast<int>(misuse));
        return {};
    }

    void DoRun() override
    {
        const Misuse misuse = m_misuse;
        // The mark comes before the call that ends the simulation
        p4sim_test::ChildResult child = p4sim_test::RunInChild([misuse]() {
            UseDistributedSimulator();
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

#ifdef P4SIM_MPI_EXAMPLE
/**
 * \ingroup p4sim-tests
 * The example p4-mpi, run by mpiexec through ./ns3 run (as ns-3's tests of its
 * MPI examples do; from the top folder of ns-3, as test.py runs the tests) with
 * 1, 2 and 3 ranks, and with 3 ranks of the null message simulator: every run
 * receives every packet, and the same packets at the same times.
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
        const std::vector<std::pair<uint32_t, std::string>> runs = {{2, ""},
                                                                    {3, ""},
                                                                    {3, "--nullmsg"}};
        for (const auto& [ranks, args] : runs)
        {
            NS_TEST_EXPECT_MSG_EQ(Run(ranks, args, output),
                                  expected,
                                  ranks << " ranks " << args << ": " << output);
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
        AddTestCase(new P4MpiRemoteSwitchTestCase(), P4SIM_TEST_QUICK);
#ifdef P4SIM_MPI_EXAMPLE
        AddTestCase(new P4MpiRanksTestCase(), P4SIM_TEST_QUICK);
#endif
    }
};

/// The test suite
static P4MpiTestSuite g_p4MpiTestSuite;
