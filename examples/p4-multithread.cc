/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

/**
 * A P4sim network in several threads, with the multithreaded simulator of Unison
 * for ns-3 (P4MtpHelper); built only in an ns-3 of Unison configured with
 * --enable-mtp.
 *
 *   h0 h1        h2 h3        h4 h5        h6 h7
 *    \ /          \ /          \ /          \ /
 *    sw0 ──────── sw1 ──────── sw2 ──────── sw3
 *         P4 point-to-point links of 10 us
 *
 * The switches (simple_v1model: IPv4 forwarding) have their hosts on
 * switched-Ethernet ports and P4 point-to-point links between them.
 * P4MtpHelper::Partition() makes each switch with its hosts a system, and Unison
 * runs the systems in --threads threads, which may be as far apart in simulation
 * time as the delay of the links between them. Host i sends --packets UDP packets
 * to host i + hosts/2, across the middle of the line. With --ethernet, the links
 * between the switches are switched-Ethernet links of 10 us, which
 * P4MtpHelper::Partition(MicroSeconds(10), P4MtpHelper::P2P_AND_ETHERNET_LINKS)
 * cuts; the hosts' links of 1 us keep the hosts in the systems of their switches.
 *
 *   ./ns3 run "p4-multithread --threads=0"                  # ns-3's default simulator
 *   ./ns3 run "p4-multithread --threads=4"                  # Unison, 4 threads
 *   ./ns3 run "p4-multithread --threads=4 --packets=20000"  # long enough to time
 *   ./ns3 run "p4-multithread --threads=4 --ethernet"       # switched Ethernet between switches
 *
 * Every run with the same links receives the same packets at the same times (the
 * sum of their arrival times is printed); the wall-clock time shows the speed-up.
 * The flow tables are written into p4-multithread-files/ in the working directory.
 */

#include "example-check.h"

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/format-utils.h"
#include "ns3/internet-module.h"
#include "ns3/network-module.h"
#include "ns3/p4-helper.h"
#include "ns3/p4-mtp-helper.h"
#include "ns3/p4-p2p-helper.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/switched-ethernet-channel.h"
#include "ns3/switched-ethernet-helper.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>

using namespace ns3;

namespace
{

/// What a host received. Each host has its own: Unison runs the hosts of
/// different systems in different threads, which must not write one counter.
/// Each is also on a cache line of its own, so that two threads never write one
/// line (false sharing). In this example that makes no measurable difference: a
/// host counts a packet far less often than BMv2 works on one
struct alignas(64) Received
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
    uint32_t threads = 2;
    uint32_t nSwitches = 4;
    uint32_t hostsPerSwitch = 2;
    uint32_t packets = 1000;
    bool ethernet = false;

    CommandLine cmd(__FILE__);
    cmd.AddValue("threads", "Threads of Unison; 0 for ns-3's default simulator", threads);
    cmd.AddValue("switches", "Switches in the line, at least 2", nSwitches);
    cmd.AddValue("hostsPerSwitch", "Hosts on each switch", hostsPerSwitch);
    cmd.AddValue("packets", "UDP packets that each host sends", packets);
    cmd.AddValue("ethernet",
                 "Switched-Ethernet links between the switches instead of P4 point-to-point ones",
                 ethernet);
    cmd.Parse(argc, argv);
    const uint32_t nHosts = nSwitches * hostsPerSwitch;
    NS_ABORT_MSG_IF(nSwitches < 2 || hostsPerSwitch < 1 || nHosts > 254,
                    "--switches must be at least 2, with 1 to 254 hosts in all");

    // 1. Unison, before any node or event
    if (threads > 0)
    {
        P4MtpHelper::Enable(threads);
    }

    // 2. The switches and their hosts: host h of switch s is host
    //    s * hostsPerSwitch + h, on port h of its switch
    const std::string dir = "p4-multithread-files/";
    std::filesystem::create_directories(dir);
    NodeContainer switches(nSwitches);
    NodeContainer hosts(nHosts);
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

    // 3. Links of 10 us between neighbors, on the next ports of both: P4 point to
    //    point, or with --ethernet switched Ethernet
    std::vector<uint32_t> leftPort(nSwitches);
    std::vector<uint32_t> rightPort(nSwitches);
    P4PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate", StringValue("10Gbps"));
    p2p.SetChannelAttribute("Delay", StringValue("10us"));
    for (uint32_t s = 0; s + 1 < nSwitches; s++)
    {
        rightPort[s] = sw[s]->GetNPorts();
        leftPort[s + 1] = sw[s + 1]->GetNPorts();
        if (ethernet)
        {
            Ptr<SwitchedEthernetChannel> channel = CreateObject<SwitchedEthernetChannel>();
            channel->SetAttribute("DataRate", StringValue("10Gbps"));
            channel->SetAttribute("Delay", StringValue("10us"));
            sw[s]->Attach(channel);
            sw[s + 1]->Attach(channel);
            continue;
        }
        NetDeviceContainer link = p2p.Install(switches.Get(s), switches.Get(s + 1));
        sw[s]->AddBridgePort(link.Get(0));
        sw[s + 1]->AddBridgePort(link.Get(1));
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

    // 5. The flow tables: a packet to a host of the switch goes to its port, any
    //    other one to the neighbor on the side of the host's switch
    for (uint32_t s = 0; s < nSwitches; s++)
    {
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

    // 6. Host i sends 1000-byte UDP packets at 400 Mbps to host i + hosts/2
    const Time interval = MicroSeconds(20);
    const Time start = MilliSeconds(1);
    std::vector<Received> received(nHosts);
    PacketSinkHelper sink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), 9));
    for (uint32_t i = 0; i < nHosts; i++)
    {
        Ptr<Application> app = sink.Install(hosts.Get(i)).Get(0);
        app->TraceConnectWithoutContext("Rx", MakeBoundCallback(&Receive, &received[i]));
        UdpClientHelper client(Address(ip.GetAddress((i + nHosts / 2) % nHosts)), 9);
        client.SetAttribute("MaxPackets", UintegerValue(packets));
        client.SetAttribute("Interval", TimeValue(interval));
        client.SetAttribute("PacketSize", UintegerValue(1000));
        client.Install(hosts.Get(i)).Start(start);
    }
    Simulator::Stop(start + interval * packets + MilliSeconds(1));

    // 7. Each switch with its hosts becomes a system, right before the run. With
    //    --ethernet, the switched-Ethernet links of 10 us connect systems, and
    //    the hosts' links of 1 us do not
    const auto wallStart = std::chrono::steady_clock::now();
    uint32_t systems = 1;
    if (threads > 0)
    {
        systems =
            ethernet ? P4MtpHelper::Partition(MicroSeconds(10), P4MtpHelper::P2P_AND_ETHERNET_LINKS)
                     : P4MtpHelper::Partition();
    }
    Simulator::Run();
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - wallStart).count();
    Simulator::Destroy();

    uint64_t rx = 0;
    int64_t timeSum = 0;
    for (const Received& r : received)
    {
        rx += r.packets;
        timeSum += r.timeSum;
    }
    const uint64_t sent = static_cast<uint64_t>(packets) * nHosts;
    std::cout << nSwitches << " switches, " << nHosts << " hosts, " << nHosts << " flows of "
              << packets << " packets, " << (ethernet ? "switched-Ethernet" : "P4 point-to-point")
              << " links between the switches\n"
              << "simulator: "
              << (threads > 0 ? "Unison, " + std::to_string(threads) + " threads, " +
                                    std::to_string(systems) + " systems"
                              : std::string("ns-3's default"))
              << "\n"
              << "wall clock: " << std::fixed << std::setprecision(3) << wall << " s\n"
              << "received " << rx << " of " << sent << " packets, sum of arrival times " << timeSum
              << " ns\n";
    int failed = p4sim_example::Check(rx == sent, "every packet arrived");
    if (threads > 0)
    {
        failed |= p4sim_example::Check(systems == nSwitches,
                                       "each switch with its hosts is a system of its own");
    }
    return failed;
}
