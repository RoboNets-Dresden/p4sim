/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

/**
 * A bottleneck link between two switches: a link of a known, small data rate,
 * with the queueing and scheduling of a hardware switch at both of its ends.
 *
 *   host0 (10.1.1.1) ──1 Gbps── s0 ══100 Mbps══ s1 ──1 Gbps── host1 (10.1.1.2)
 *
 * Each host sends to the other a bulk flow to UDP port 6000, host0 at 120 Mbps
 * and host1 at 150 Mbps, and a small flow of 8 Mbps (a packet every ms) to UDP
 * port 5000, with 1000-byte UDP payloads at constant rates. Both switches run
 * bottleneck.p4: it forwards by IPv4 address, puts UDP port 5000 into priority
 * 7, and counts per output queue the packets, their time in the queue
 * (deq_timedelta) and the deepest queue that a packet found (enq_qdepth). The
 * port of each switch onto the 100 Mbps link is congested, so in each
 * direction:
 *  - the link carries its data rate: a frame takes 1054 bytes on the wire and
 *    a gap of 12 bytes before the next (Ethernet framing), so a new frame
 *    starts every 85.28 us;
 *  - the backlog stays in the output queues of the switch, where the P4
 *    program sees it, as a port takes its next packet only when it is free.
 *    The one-way delay of a bulk packet is the delay without queueing plus the
 *    time in the queue that the P4 program measured (and the gap after the
 *    frame before it, which a frame waits after it left the queue);
 *  - queue 0 holds 128 packets (QueueBufferSize), about 11 ms of the link, and
 *    the bulk flow loses what does not fit;
 *  - strict priority: a packet of the small flow waits at most for the frame on
 *    the wire, and none is lost.
 *
 * A BMv2 switch in Mininet behaves differently: its queues fill only after the
 * kernel queue of the link and the transmit buffer of simple_switch are full,
 * and the scheduler of the switch no longer decides the order on the link
 * (doc/mininet-queues.md). --transfer=128 gives each port a buffer of 128
 * frames after the egress (TransferBufferSize), as simple_switch has one: the
 * P4 program then sees only part of the delay, and the small flow waits behind
 * the frames in the buffer. --rate, --bulkRate, --reverseBulkRate and
 * --smallRate change the data rates.
 */

#include "example-check.h"

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/format-utils.h"
#include "ns3/internet-module.h"
#include "ns3/network-module.h"
#include "ns3/p4-helper.h"
#include "ns3/p4-switch-core.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/switched-ethernet-channel.h"
#include "ns3/switched-ethernet-helper.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("P4Bottleneck");

namespace
{

const uint32_t PAYLOAD = 1000;           ///< UDP payload of every packet (bytes)
const uint32_t WIRE_BYTES = 1054;        ///< + 8 UDP, 20 IPv4, 14 Ethernet, 8 preamble, 4 FCS
const uint32_t GAP_BYTES = 12;           ///< interframe gap before the next frame
const uint32_t LINK_PORT = 1;            ///< port of each switch onto the bottleneck link
const Time START = Seconds(0.1);         ///< when the flows start
const Time LINK_DELAY = MicroSeconds(1); ///< propagation delay of every link

/// A flow and what its receiver measured
struct Flow
{
    std::string name;          ///< for the output
    uint16_t port;             ///< UDP destination port
    uint32_t sent{0};          ///< packets sent
    std::vector<Time> delay;   ///< one-way delay of each packet received
    std::vector<Time> arrival; ///< when each packet arrived
};

void
Sent(Flow* flow, Ptr<const Packet>)
{
    flow->sent++;
}

void
Received(Flow* flow, Ptr<const Packet>, const Address&, const Address&, const SeqTsSizeHeader& h)
{
    flow->delay.push_back(Simulator::Now() - h.GetTs());
    flow->arrival.push_back(Simulator::Now());
}

/// Fills the ARP caches of the hosts with each other's addresses: the P4
/// program forwards IPv4 only, so ARP requests would go nowhere
void
FillArpCaches(const Ipv4InterfaceContainer& interfaces)
{
    for (uint32_t i = 0; i < interfaces.GetN(); i++)
    {
        auto [ipv4, ifIndex] = interfaces.Get(i);
        Ptr<ArpCache> cache =
            DynamicCast<Ipv4L3Protocol>(ipv4)->GetInterface(ifIndex)->GetArpCache();
        for (uint32_t j = 0; j < interfaces.GetN(); j++)
        {
            if (i != j)
            {
                ArpCache::Entry* entry = cache->Add(interfaces.GetAddress(j));
                entry->SetMacAddress(
                    interfaces.Get(j).first->GetNetDevice(interfaces.Get(j).second)->GetAddress());
                entry->MarkPermanent();
            }
        }
    }
}

/// Entry \p queue (egress port * 8 + priority) of register MyEgress.<name>
uint64_t
Register(Ptr<P4SwitchNetDevice> sw, const std::string& name, size_t queue)
{
    bm::Data value;
    sw->GetCore()->register_read(0, "MyEgress." + name, queue, &value);
    return value.get<uint64_t>();
}

/// Mean of \p v in microseconds
double
MeanUs(const std::vector<Time>& v)
{
    double sum = 0;
    for (const Time& t : v)
    {
        sum += t.ToDouble(Time::US);
    }
    return v.empty() ? 0 : sum / v.size();
}

/// Largest value of \p v in microseconds
double
MaxUs(const std::vector<Time>& v)
{
    return v.empty() ? 0 : std::max_element(v.begin(), v.end())->ToDouble(Time::US);
}

} // namespace

int
main(int argc, char* argv[])
{
    std::string rate = "100Mbps";
    std::string bulkRate = "120Mbps";
    std::string reverseBulkRate = "150Mbps";
    std::string smallRate = "8Mbps";
    double seconds = 1.0;
    uint32_t transfer = 0;
    CommandLine cmd;
    cmd.AddValue("rate", "Data rate of the link between the switches", rate);
    cmd.AddValue("bulkRate", "Data rate of the bulk flow from host0 (UDP payload)", bulkRate);
    cmd.AddValue("reverseBulkRate",
                 "Data rate of the bulk flow from host1 (UDP payload)",
                 reverseBulkRate);
    cmd.AddValue("smallRate", "Data rate of each small flow (UDP payload)", smallRate);
    cmd.AddValue("seconds", "How long the flows send", seconds);
    cmd.AddValue("transfer",
                 "TransferBufferSize: frames that a port holds after the egress (0: none, as "
                 "in a hardware switch; 128: like the transmit buffer of simple_switch)",
                 transfer);
    cmd.Parse(argc, argv);
    NS_ABORT_MSG_IF(seconds <= 0, "--seconds must be above 0");
    const DataRate linkRate(rate);
    const DataRate hostRate("1Gbps");

    // The switches: port 0 to the host, port 1 onto the bottleneck link
    std::string p4Dir = GetP4ExamplePath() + "/bottleneck";
    P4Helper p4;
    p4.SetDeviceAttribute("JsonPath", StringValue(p4Dir + "/bottleneck.json"));
    p4.SetDeviceAttribute("P4SwitchArch", UintegerValue(P4SWITCH_ARCH_V1MODEL));
    p4.SetDeviceAttribute("TransferBufferSize", UintegerValue(transfer));
    std::vector<Ptr<P4SwitchNetDevice>> switches;
    for (uint32_t s = 0; s < 2; s++)
    {
        p4.SetDeviceAttribute("FlowTablePath",
                              StringValue(p4Dir + "/flowtable_" + std::to_string(s) + ".txt"));
        Ptr<Node> node = CreateObject<Node>();
        switches.push_back(DynamicCast<P4SwitchNetDevice>(p4.Install(node).Get(0)));
    }

    NodeContainer hosts;
    hosts.Create(2);
    SwitchedEthernetHelper eth;
    eth.SetChannelAttribute("DataRate", DataRateValue(hostRate));
    eth.SetChannelAttribute("Delay", TimeValue(LINK_DELAY));
    eth.SetChannelAttribute("Framing", StringValue("Ethernet"));
    NetDeviceContainer devices;
    for (uint32_t h = 0; h < 2; h++)
    {
        devices.Add(eth.ConnectHost(switches[h], hosts.Get(h)));
    }
    Ptr<SwitchedEthernetChannel> link = CreateObject<SwitchedEthernetChannel>();
    link->SetAttribute("DataRate", DataRateValue(linkRate));
    link->SetAttribute("Delay", TimeValue(LINK_DELAY));
    link->SetAttribute("Framing", StringValue("Ethernet"));
    switches[0]->Attach(link);
    switches[1]->Attach(link);

    InternetStackHelper internet;
    internet.Install(hosts);
    Ipv4AddressHelper ipv4;
    ipv4.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer interfaces = ipv4.Assign(devices);
    FillArpCaches(interfaces);

    // flows[d]: from host d to the other host; [0] small, [1] bulk
    std::vector<std::vector<Flow>> flows(2);
    for (uint32_t d = 0; d < 2; d++)
    {
        flows[d] = {{"small, UDP 5000", 5000}, {"bulk,  UDP 6000", 6000}};
        for (uint32_t f = 0; f < 2; f++)
        {
            Flow* flow = &flows[d][f];
            PacketSinkHelper sink("ns3::UdpSocketFactory",
                                  InetSocketAddress(Ipv4Address::GetAny(), flow->port));
            sink.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
            ApplicationContainer sinkApp = sink.Install(hosts.Get(1 - d));
            sinkApp.Get(0)->TraceConnectWithoutContext("RxWithSeqTsSize",
                                                       MakeBoundCallback(&Received, flow));

            OnOffHelper source("ns3::UdpSocketFactory",
                               InetSocketAddress(interfaces.GetAddress(1 - d), flow->port));
            std::string bulk = d == 0 ? bulkRate : reverseBulkRate;
            source.SetConstantRate(DataRate(f == 0 ? smallRate : bulk), PAYLOAD);
            source.SetAttribute("EnableSeqTsSizeHeader", BooleanValue(true));
            ApplicationContainer sourceApp = source.Install(hosts.Get(d));
            sourceApp.Start(START);
            sourceApp.Stop(START + Seconds(seconds));
            sourceApp.Get(0)->TraceConnectWithoutContext("Tx", MakeBoundCallback(&Sent, flow));
        }
    }

    Simulator::Stop(START + Seconds(seconds + 1));
    Simulator::Run();

    // Without queueing, a packet takes three serialisations and three propagation delays
    const Time frameOnLink = linkRate.CalculateBytesTxTime(WIRE_BYTES);
    const Time noQueue =
        2 * hostRate.CalculateBytesTxTime(WIRE_BYTES) + frameOnLink + 3 * LINK_DELAY;
    // A frame and the gap before the next one
    const Time slotOnLink = linkRate.CalculateBytesTxTime(WIRE_BYTES + GAP_BYTES);
    const Time slotOnHostLink = hostRate.CalculateBytesTxTime(WIRE_BYTES + GAP_BYTES);
    const double capacity = 1.0 / slotOnLink.GetSeconds(); // frames per second
    // In steady state, from 0.1 s after the start until the flows stop
    const Time from = START + Seconds(std::min(0.1, seconds / 2));
    const Time to = START + Seconds(seconds);

    std::cout << "\nA " << rate << " link between s0 and s1, TransferBufferSize " << transfer
              << ". Without queueing a packet takes " << std::fixed << std::setprecision(2)
              << noQueue.ToDouble(Time::US) << " us; on the link a new frame can start every "
              << slotOnLink.ToDouble(Time::US) << " us.\n";

    bool linkFull = true;
    bool delayInQueue = true;
    bool priority = true;
    for (uint32_t d = 0; d < 2; d++)
    {
        Ptr<P4SwitchNetDevice> sw = switches[d]; // the switch that sends onto the link
        std::cout << "\nhost" << d << " -> host" << 1 - d << ", through port " << LINK_PORT
                  << " of s" << d << "\n"
                  << "flow               sent  received    lost   one-way delay (us):     mean"
                     "        max\n";
        uint64_t onLink = 0; // frames that arrived in steady state
        for (const Flow& f : flows[d])
        {
            size_t n = f.delay.size();
            double lost = f.sent ? 100.0 * (f.sent - n) / f.sent : 0;
            std::cout << std::left << std::setw(16) << f.name << std::right << std::setw(7)
                      << f.sent << std::setw(10) << n << std::setprecision(1) << std::setw(7)
                      << lost << "%" << std::setprecision(2) << std::setw(29) << MeanUs(f.delay)
                      << std::setw(11) << MaxUs(f.delay) << "\n";
            onLink += std::count_if(f.arrival.begin(), f.arrival.end(), [&](const Time& t) {
                return t >= from && t < to;
            });
        }
        double perSecond = onLink / (to - from).GetSeconds();
        std::cout << "frames over the link: " << std::setprecision(1) << perSecond
                  << " per second; its data rate allows " << capacity << "\n"
                  << "P4 program, queues of port " << LINK_PORT << " of s" << d
                  << ":  queue   packets   time in the queue (us): mean        max   deepest\n";
        for (uint32_t prio : {7u, 0u})
        {
            size_t q = LINK_PORT * 8 + prio;
            uint64_t n = Register(sw, "packets", q);
            double mean = n ? Register(sw, "queue_time", q) / 1000.0 / n : 0;
            std::cout << std::setw(41) << prio << std::setw(10) << n << std::setprecision(2)
                      << std::setw(31) << mean << std::setw(11)
                      << Register(sw, "max_queue_time", q) / 1000.0 << std::setw(10)
                      << Register(sw, "max_qdepth", q) << "\n";
        }

        // The checks
        const Flow& small = flows[d][0];
        const Flow& bulk = flows[d][1];
        size_t q0 = LINK_PORT * 8;
        uint64_t n0 = Register(sw, "packets", q0);
        double p4Queue = n0 ? Register(sw, "queue_time", q0) / 1000.0 / n0 : 0;
        double outside = MeanUs(bulk.delay) - noQueue.ToDouble(Time::US) - p4Queue;
        std::cout << "bulk: mean one-way delay - delay without queueing - time in queue 0 = "
                  << std::setprecision(3) << outside << " us\n";
        linkFull = linkFull && std::abs(perSecond - capacity) < 0.005 * capacity;
        // Besides its time in the queue, a bulk packet waits for the gap after the
        // frame before it, and at its host now and then for a packet of the small flow
        delayInQueue =
            delayInQueue && n0 == bulk.delay.size() &&
            std::abs(outside) < (slotOnLink - frameOnLink + slotOnHostLink).ToDouble(Time::US);
        // A small packet waits at most for the frame on the link and for one frame
        // at each host link
        priority =
            priority && small.sent > 0 && small.delay.size() == small.sent &&
            MaxUs(small.delay) <= (noQueue + slotOnLink + 2 * slotOnHostLink).ToDouble(Time::US);
    }
    Simulator::Destroy();

    std::cout << "\n";
    int rc = p4sim_example::Check(linkFull, "both directions carry the data rate of the link");
    if (transfer > 0)
    {
        std::cout << "With TransferBufferSize " << transfer
                  << ", the frames also wait after the egress, where the P4 program and the "
                     "priorities do not reach (no checks of the queues)\n";
        return rc;
    }
    rc |= p4sim_example::Check(delayInQueue,
                               "the queueing delay of the bulk flows is the time in queue 0 "
                               "that the P4 program measured");
    rc |= p4sim_example::Check(priority,
                               "the small flows lost nothing and waited at most for the frames "
                               "already on the wire");
    return rc;
}
