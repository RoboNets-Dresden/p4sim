/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

/**
 * Minimum rate guarantees with a PIFO, as in the PIFO paper (Sivaraman et al.,
 * SIGCOMM 2016): a scheduling transaction, without shaping.
 *
 *   host0 (10.1.1.1, at least 40 Mbps) ──1 Gbps──┐
 *                                                ├── P4 switch ──100 Mbps──> host2
 *   host1 (10.1.1.2, at least 20 Mbps) ──1 Gbps──┘
 *
 * Host 0 sends 50 Mbps of UDP to host 2, host 1 sends 150 Mbps, with random
 * times between the packets (Poisson arrivals): 200 Mbps into a port of
 * 100 Mbps. The P4 program (minrate.p4) keeps a token bucket per flow, which
 * fills at the flow's guaranteed rate from the flow table; a packet that finds
 * the bits of its frame there gets rank 0, the others rank 1. The PIFO
 * (QueueScheduler ns3::P4PifoScheduler) sends rank 0 first: each flow gets its
 * guaranteed rate, and the rest of the port goes to the packets above the
 * rates in the order of their arrival, mostly to host 1, which sends more.
 *
 * With --scheduler=strict the switch serves one FIFO: the flows share the port
 * by their arrival rates, so host 0 gets about a quarter, below its guarantee.
 * The rates are of the frames, as the buckets count them (1042 bytes for 1000
 * bytes of UDP data).
 */

#include "pifo-example.h"

#include <iomanip>

using namespace ns3;
using namespace p4sim_example;

NS_LOG_COMPONENT_DEFINE("P4PifoMinRate");

namespace
{

/// Ethernet, IPv4 and UDP headers: a frame has PACKET_SIZE + 42 bytes
const uint32_t FRAME_SIZE = PoissonSource::PACKET_SIZE + 14 + 20 + 8;

/// A flow and what reached the receiver
struct Flow
{
    const char* rate;     ///< what it sends
    double guaranteed;    ///< Mbps, in the flow table
    uint64_t sent{0};     ///< packets sent
    uint64_t inWindow{0}; ///< packets received in the measurement window
    uint32_t received{0}; ///< packets received, in all
};

/// The measurement window: after the start, until the senders stop
Time g_measureFrom;
Time g_measureTo;

void
Received(Flow* flow, Ptr<const Packet>, const Address&)
{
    flow->received++;
    if (Simulator::Now() >= g_measureFrom && Simulator::Now() <= g_measureTo)
    {
        flow->inWindow++;
    }
}

} // namespace

int
main(int argc, char* argv[])
{
    std::string scheduler = "pifo";
    double seconds = 2.0;
    CommandLine cmd;
    cmd.AddValue("scheduler",
                 "pifo: ranks for the guaranteed rates in one PIFO per port; strict: one FIFO",
                 scheduler);
    cmd.AddValue("seconds", "How long the flows send", seconds);
    cmd.Parse(argc, argv);
    NS_ABORT_MSG_IF(seconds <= 0, "--seconds must be above 0");
    NS_ABORT_MSG_IF(scheduler != "pifo" && scheduler != "strict",
                    "--scheduler must be pifo or strict");
    bool pifo = scheduler == "pifo";

    PifoNetwork net = BuildPifoNetwork(
        "minrate",
        3,
        {scheduler.c_str(), pifo ? "ns3::P4PifoScheduler" : "ns3::P4StrictPriorityScheduler", 0},
        MicroSeconds(1));

    const Time start = Seconds(0.1);
    g_measureFrom = start + Seconds(0.2); // after the queue has filled
    g_measureTo = start + Seconds(seconds);
    Flow flows[2] = {{"50Mbps", 40}, {"150Mbps", 20}};
    for (uint32_t f = 0; f < 2; f++)
    {
        uint16_t port = 5000 + f;
        PacketSinkHelper sink("ns3::UdpSocketFactory",
                              InetSocketAddress(Ipv4Address::GetAny(), port));
        ApplicationContainer sinkApp = sink.Install(net.hosts.Get(2));
        sinkApp.Get(0)->TraceConnectWithoutContext("Rx", MakeBoundCallback(&Received, &flows[f]));

        Ptr<PoissonSource> source =
            CreateObject<PoissonSource>(InetSocketAddress(net.interfaces.GetAddress(2), port),
                                        DataRate(flows[f].rate),
                                        f,
                                        &flows[f].sent);
        net.hosts.Get(f)->AddApplication(source);
        source->SetStartTime(start);
        source->SetStopTime(start + Seconds(seconds));
    }

    Simulator::Stop(start + Seconds(seconds + 1));
    Simulator::Run();

    double window = (g_measureTo - g_measureFrom).GetSeconds();
    std::cout << (pifo ? "Guaranteed rates as ranks in a PIFO per port"
                       : "Strict priority, all packets in queue 0")
              << ": 50 and 150 Mbps into 100 Mbps\n\n"
              << "flow     sends  guaranteed     sent  received   rate (Mbps)"
              << (pifo ? "   within the rate" : "") << "\n";
    double mbps[2];
    std::cout << std::fixed;
    for (uint32_t f = 0; f < 2; f++)
    {
        const Flow& flow = flows[f];
        mbps[f] = flow.inWindow * FRAME_SIZE * 8 / window / 1e6;
        std::cout << std::setw(4) << f << std::setw(10) << flow.rate << std::setw(12)
                  << std::setprecision(0) << flow.guaranteed << std::setw(9) << flow.sent
                  << std::setw(10) << flow.received << std::setprecision(1) << std::setw(14)
                  << mbps[f];
        if (pifo)
        {
            std::cout << std::setw(18) << ReadP4Register(net.sw, "within", f);
        }
        std::cout << "\n";
    }
    int failed = 0;
    if (pifo)
    {
        std::cout << "\nThe PIFO dropped " << QueueDrops(net) << " packets\n";
        for (uint32_t f = 0; f < 2; f++)
        {
            failed |= Check(mbps[f] >= 0.97 * flows[f].guaranteed,
                            "flow " + std::to_string(f) + " got at least its guaranteed rate, " +
                                std::to_string(static_cast<int>(flows[f].guaranteed)) +
                                " Mbps (within 3 %)");
        }
    }
    Simulator::Destroy();
    return failed; // a FIFO shares the port by the arrival rates
}
