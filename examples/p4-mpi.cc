/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

/**
 * A P4sim network in several MPI processes (ranks), with ns-3's distributed
 * simulator; built only in an ns-3 configured with --enable-mpi.
 *
 *   h0 h1        h2 h3        h4 h5        h6 h7
 *    \ /          \ /          \ /          \ /
 *    sw0 ──────── sw1 ──────── sw2 ──────── sw3
 *         P4 point-to-point links of 10 us
 *
 * The switches (simple_v1model: IPv4 forwarding) have their hosts on
 * switched-Ethernet ports and P4 point-to-point links between them. Switch s and
 * its hosts are in rank s % ranks (Node::GetSystemId()): every rank builds the
 * whole network, but simulates only its own nodes, and runs a P4 core (BMv2)
 * only for its own switches. A packet to a node of another rank crosses the P4
 * point-to-point link through MPI, and the ranks may be as far apart in
 * simulation time as the delay of the links between them. Host i sends
 * --packets UDP packets to host i + hosts/2, across the middle of the line.
 *
 *   ./ns3 run p4-mpi                                            # one process
 *   ./ns3 run p4-mpi --command-template="mpiexec -n 2 %s"       # two ranks
 *   ./ns3 run p4-mpi --command-template="mpiexec -n 4 %s --nullmsg --packets=20000"
 *
 * Every run receives the same packets at the same times, whatever the number of
 * ranks (rank 0 prints the sum of their arrival times); the wall-clock time shows
 * the speed-up. Each rank writes the flow tables of its own switches into
 * p4-mpi-files/ in the working directory.
 *
 * With --partition, the program creates every node in rank 0, as for one
 * process, and P4MpiHelper::Partition() gives the ranks blocks of neighboring
 * switches with their hosts: with 2 ranks, sw0 and sw1 in rank 0, sw2 and sw3 in
 * rank 1, so only one link connects the ranks.
 */

#include "example-check.h"

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/format-utils.h"
#include "ns3/internet-module.h"
#include "ns3/mpi-interface.h"
#include "ns3/network-module.h"
#include "ns3/p4-helper.h"
#include "ns3/p4-mpi-helper.h"
#include "ns3/p4-p2p-helper.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/switched-ethernet-helper.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mpi.h>

using namespace ns3;

namespace
{

/// What the hosts of this rank received
struct Received
{
    uint64_t packets{0}; ///< packets
    int64_t timeSum{0};  ///< sum of their arrival times, in ns
};

/// A packet reached the sink of a host
void
Receive(Received* received, Ptr<const Packet>, const Address&)
{
    received->packets++;
    received->timeSum += Simulator::Now().GetNanoSeconds();
}

} // namespace

int
main(int argc, char* argv[])
{
    uint32_t nSwitches = 4;
    uint32_t hostsPerSwitch = 2;
    uint32_t packets = 1000;
    uint32_t packetSize = 1000;
    bool nullmsg = false;
    bool partition = false;

    CommandLine cmd(__FILE__);
    cmd.AddValue("switches", "Switches in the line, at least 2", nSwitches);
    cmd.AddValue("hostsPerSwitch", "Hosts on each switch", hostsPerSwitch);
    cmd.AddValue("packets", "UDP packets that each host sends", packets);
    cmd.AddValue("packetSize", "UDP payload of a packet, in bytes", packetSize);
    cmd.AddValue("nullmsg", "Use the null message simulator, not the granted time window", nullmsg);
    cmd.AddValue("partition",
                 "Let P4MpiHelper::Partition() choose the ranks, not switch % ranks",
                 partition);
    cmd.Parse(argc, argv);
    const uint32_t nHosts = nSwitches * hostsPerSwitch;
    NS_ABORT_MSG_IF(nSwitches < 2 || hostsPerSwitch < 1 || nHosts > 254,
                    "--switches must be at least 2, with 1 to 254 hosts in all");

    // 1. MPI, before any node or event
    GlobalValue::Bind(
        "SimulatorImplementationType",
        StringValue(nullmsg ? "ns3::NullMessageSimulatorImpl" : "ns3::DistributedSimulatorImpl"));
    MpiInterface::Enable(&argc, &argv);
    const uint32_t rank = MpiInterface::GetSystemId();
    const uint32_t ranks = MpiInterface::GetSize();
    auto rankOf = [ranks, partition](uint32_t sw) { return partition ? 0 : sw % ranks; };

    // 2. The switches and their hosts, in the rank of the switch (in rank 0
    //    with --partition): host h of switch s is host s * hostsPerSwitch + h,
    //    on port h of its switch
    const std::string dir = "p4-mpi-files/";
    std::filesystem::create_directories(dir);
    NodeContainer switches;
    NodeContainer hosts;
    for (uint32_t s = 0; s < nSwitches; s++)
    {
        switches.Add(CreateObject<Node>(rankOf(s)));
        for (uint32_t h = 0; h < hostsPerSwitch; h++)
        {
            hosts.Add(CreateObject<Node>(rankOf(s)));
        }
    }
    P4Helper p4;
    p4.SetDeviceAttribute("JsonPath",
                          StringValue(GetP4ExamplePath() + "/simple_v1model/simple_v1model.json"));
    SwitchedEthernetHelper eth;
    eth.SetChannelAttribute("DataRate", StringValue("1Gbps"));
    eth.SetChannelAttribute("Delay", StringValue("1us"));
    std::vector<Ptr<P4SwitchNetDevice>> sw;
    NetDeviceContainer hostDevs;
    for (uint32_t s = 0; s < nSwitches; s++)
    {
        p4.SetDeviceAttribute("FlowTablePath",
                              StringValue(dir + "flowtable_" + std::to_string(s) + ".txt"));
        sw.push_back(DynamicCast<P4SwitchNetDevice>(p4.Install(switches.Get(s)).Get(0)));
        for (uint32_t h = 0; h < hostsPerSwitch; h++)
        {
            hostDevs.Add(eth.ConnectHost(sw[s], hosts.Get(s * hostsPerSwitch + h)));
        }
    }

    // 3. P4 point-to-point links between neighbors, on the next ports of both;
    //    the ones between two ranks carry packets through MPI
    std::vector<uint32_t> leftPort(nSwitches);
    std::vector<uint32_t> rightPort(nSwitches);
    P4PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate", StringValue("10Gbps"));
    p2p.SetChannelAttribute("Delay", StringValue("10us"));
    for (uint32_t s = 0; s + 1 < nSwitches; s++)
    {
        NetDeviceContainer link = p2p.Install(switches.Get(s), switches.Get(s + 1));
        rightPort[s] = sw[s]->GetNPorts();
        sw[s]->AddBridgePort(link.Get(0));
        leftPort[s + 1] = sw[s + 1]->GetNPorts();
        sw[s + 1]->AddBridgePort(link.Get(1));
    }

    // With --partition, the ranks of the nodes, now that the network is built
    uint32_t groups = 0;
    if (partition)
    {
        groups = P4MpiHelper::Partition();
    }

    // 4. Host i has the address 10.0.0.<i+1>; the hosts know each other's MAC
    //    addresses, so the switches need not handle ARP
    InternetStackHelper internet;
    internet.Install(hosts);
    Ipv4AddressHelper ipv4("10.0.0.0", "255.255.255.0");
    Ipv4InterfaceContainer ip = ipv4.Assign(hostDevs);
    for (uint32_t i = 0; i < nHosts; i++)
    {
        Ptr<ArpCache> arp =
            hosts.Get(i)->GetObject<Ipv4L3Protocol>()->GetInterface(1)->GetArpCache();
        for (uint32_t j = 0; j < nHosts; j++)
        {
            if (j != i)
            {
                ArpCache::Entry* entry = arp->Add(ip.GetAddress(j));
                entry->SetMacAddress(hostDevs.Get(j)->GetAddress());
                entry->MarkPermanent();
            }
        }
    }

    // 5. The flow tables of the switches of this rank: a packet to a host of the
    //    switch goes to its port, any other one to the neighbor on the side of
    //    the host's switch. The switches of other ranks read no flow table here.
    uint32_t localSwitches = 0;
    for (uint32_t s = 0; s < nSwitches; s++)
    {
        if (!P4MpiHelper::IsLocal(switches.Get(s)))
        {
            continue;
        }
        localSwitches++;
        std::ofstream table(dir + "flowtable_" + std::to_string(s) + ".txt");
        table << "table_set_default ipv4_nhop drop\n";
        for (uint32_t i = 0; i < nHosts; i++)
        {
            const uint32_t to = i / hostsPerSwitch;
            const uint32_t port =
                to == s ? i % hostsPerSwitch : (to < s ? leftPort[s] : rightPort[s]);
            table << "table_add ipv4_nhop ipv4_forward " << Uint32IpToHex(ip.GetAddress(i).Get())
                  << " => " << Mac48Address::ConvertFrom(hostDevs.Get(i)->GetAddress()) << " "
                  << port << "\n";
        }
    }

    // 6. Host i sends UDP packets at 400 Mbps (of 1000 bytes) to host
    //    i + hosts/2. Only the hosts of this rank get applications: those of
    //    other ranks are simulated there.
    const Time interval = MicroSeconds(20);
    const Time start = MilliSeconds(1);
    Received received;
    PacketSinkHelper sink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), 9));
    for (uint32_t i = 0; i < nHosts; i++)
    {
        if (!P4MpiHelper::IsLocal(hosts.Get(i)))
        {
            continue;
        }
        Ptr<Application> app = sink.Install(hosts.Get(i)).Get(0);
        app->TraceConnectWithoutContext("Rx", MakeBoundCallback(&Receive, &received));
        UdpClientHelper client(Address(ip.GetAddress((i + nHosts / 2) % nHosts)), 9);
        client.SetAttribute("MaxPackets", UintegerValue(packets));
        client.SetAttribute("Interval", TimeValue(interval));
        client.SetAttribute("PacketSize", UintegerValue(packetSize));
        client.Install(hosts.Get(i)).Start(start);
    }
    Simulator::Stop(start + interval * packets + MilliSeconds(1));

    const auto wallStart = std::chrono::steady_clock::now();
    Simulator::Run();
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wallStart).count();
    Simulator::Destroy();

    // 7. Rank 0 adds up what the hosts of all ranks received
    uint64_t rx = 0;
    int64_t timeSum = 0;
    MPI_Comm comm = MpiInterface::GetCommunicator();
    std::vector<uint32_t> switchesPerRank(ranks);
    MPI_Gather(&localSwitches, 1, MPI_UINT32_T, switchesPerRank.data(), 1, MPI_UINT32_T, 0, comm);
    MPI_Reduce(&received.packets, &rx, 1, MPI_UINT64_T, MPI_SUM, 0, comm);
    MPI_Reduce(&received.timeSum, &timeSum, 1, MPI_INT64_T, MPI_SUM, 0, comm);
    int failed = 0;
    if (rank == 0)
    {
        const uint64_t sent = static_cast<uint64_t>(packets) * nHosts;
        std::cout << nSwitches << " switches, " << nHosts << " hosts, " << nHosts << " flows of "
                  << packets << " packets\n"
                  << "simulator: " << (nullmsg ? "null message" : "granted time window") << ", "
                  << ranks << (ranks == 1 ? " rank" : " ranks");
        if (partition)
        {
            std::cout << ", partitioned into " << groups << " groups";
        }
        std::cout << "\nswitches per rank:";
        for (uint32_t n : switchesPerRank)
        {
            std::cout << " " << n;
        }
        std::cout << "\n"
                  << "wall clock: " << std::fixed << std::setprecision(3) << wall << " s\n"
                  << "received " << rx << " of " << sent << " packets, sum of arrival times "
                  << timeSum << " ns\n";
        failed = p4sim_example::Check(rx == sent, "every packet arrived");
    }
    MpiInterface::Disable();
    return failed;
}
