/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

#ifndef P4_MTP_HELPER_H
#define P4_MTP_HELPER_H

#include "ns3/nstime.h"

#include <cstdint>
#include <vector>

namespace ns3
{

/**
 * \ingroup p4sim
 * \brief Runs a P4sim network with the multithreaded simulator of Unison for
 * ns-3, an option for simulations that need the speed
 *
 * Only in an ns-3 of Unison for ns-3 configured with --enable-mtp. Unison runs
 * the nodes of each system (Node::GetSystemId()) in its own logical process and
 * keeps the systems in step through the delay of the point-to-point links
 * between them. Its automatic partition (MtpInterface::Enable(threads)) does not
 * see the ports of a P4 switch: it sees one channel for all bridge ports, which
 * joins the whole network into one system, and only port 0 of a switch with
 * switched-Ethernet ports. Partition() looks at each port:
 *
 * - the nodes at the ends of a CSMA link or any other channel that is not point
 *   to point are in one system, and by default those of a switched-Ethernet link;
 * - a point-to-point link (P4PointToPointHelper, PointToPointHelper) with a
 *   delay of at least \p minLookahead connects two systems, so each node with
 *   only such links is a system of its own; one without a delay, or a shorter
 *   one, keeps its nodes in one system;
 * - with P2P_AND_ETHERNET_LINKS, a switched-Ethernet link with a delay of at
 *   least \p minLookahead connects two systems too. Unison computes how far a
 *   system may run ahead of the others only from the point-to-point devices of
 *   its nodes (LogicalProcess::CalculateLookAhead()), so Partition() adds a
 *   SimpleNetDevice in point-to-point mode to each end of such a link, on a
 *   SimpleChannel with the delay of the link. They never send, and come after
 *   the other devices of their nodes (Node::GetDevice()). Detaching a device
 *   from such a link stops the simulation, and its Delay, DataRate and Framing
 *   must not change afterwards: the two ends run in different threads.
 *
 * \code
 * P4MtpHelper::Enable(8);   // first, before any node is created
 * // ... the network, the applications, Simulator::Stop() ...
 * P4MtpHelper::Partition(); // right before Simulator::Run()
 * Simulator::Run();
 * \endcode
 *
 * Partition(MicroSeconds(5), P4MtpHelper::P2P_AND_ETHERNET_LINKS), for
 * instance, cuts the switched-Ethernet links between switches with a delay of
 * 5 us and keeps hosts with links of 1 us in the system of their switch.
 *
 * Without these calls nothing changes: P4sim runs with the simulator that the
 * program chooses, ns-3's default one unless it chooses another. The shorter
 * the delays of the links between systems, the more often the threads wait for
 * each other. Callbacks that a P4Controller gets from switches in different
 * systems run in different threads at once.
 */
class P4MtpHelper
{
  public:
    /// The links that may connect two systems
    enum Links
    {
        P2P_LINKS,              ///< point-to-point links only (the default)
        P2P_AND_ETHERNET_LINKS, ///< point-to-point and switched-Ethernet links
    };

    /**
     * \brief Choose Unison's multithreaded simulator, before the program creates
     * its nodes or schedules an event
     *
     * \param threads the most threads that run the systems
     */
    static void Enable(uint32_t threads);

    /**
     * \brief The system that Partition() gives each node; changes nothing
     *
     * \param minLookahead a link with a shorter delay keeps its nodes in one
     *        system; by default, any delay above 0 connects two systems
     * \param links the links that may connect two systems
     * \return the system of each node, at its ID (Node::GetId()): 1, 2, ... in
     *         the order of the nodes
     */
    static std::vector<uint32_t> GetSystems(Time minLookahead = Time(0), Links links = P2P_LINKS);

    /**
     * \brief Give each node its system (GetSystems(), Node::SetSystemId()) and
     * set up Unison's logical processes for them, after the set-up, right
     * before Simulator::Run()
     *
     * The events at time 0, such as the start of the devices, run now, in their
     * order, as in Unison's own partition. Ends the simulation if Enable() did
     * not choose Unison's simulator, if it runs a second time, or in an event,
     * once Simulator::Run() has started.
     *
     * \param minLookahead see GetSystems()
     * \param links see GetSystems()
     * \return the number of systems
     */
    static uint32_t Partition(Time minLookahead = Time(0), Links links = P2P_LINKS);
};

} // namespace ns3

#endif /* P4_MTP_HELPER_H */
