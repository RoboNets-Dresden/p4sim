/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

#ifndef P4_MPI_HELPER_H
#define P4_MPI_HELPER_H

#include "ns3/node.h"
#include "ns3/nstime.h"

#include <cstdint>
#include <vector>

namespace ns3
{

/**
 * \ingroup p4sim
 * \brief Partitions a P4sim network into the processes (ranks) of ns-3's
 * distributed simulators, an option for simulations that need the speed
 *
 * Only in an ns-3 configured with --enable-mpi. ns-3's distributed simulators
 * run the nodes of each rank (Node::GetSystemId()) in a process of their own;
 * every rank builds the whole network, and the P4 point-to-point links between
 * ranks carry their packets through MPI (P4P2PChannel::EnableMpi()). Instead of
 * giving each node its rank when it is created, a program can build its network
 * as for one process and let Partition() choose the ranks by the ports of the
 * switches, as P4MtpHelper chooses systems:
 *
 * - the nodes at the ends of a switched-Ethernet link, a CSMA link or any other
 *   link that is not a P4 point-to-point link are in one group;
 * - a P4 point-to-point link (P4PointToPointHelper) with a delay of at least
 *   \p minLookahead connects two groups; one without a delay, or a shorter one,
 *   keeps its nodes in one group. ns-3's own point-to-point links keep them in
 *   one group too: their channel cannot cross ranks once created.
 *
 * The groups, in the order of their nodes, go to the ranks in blocks of about
 * the same number of P4 switches (of nodes, in a network without switches), so
 * a network built along its topology has few links between ranks. It does not
 * weigh the traffic: when a few switches carry most of the packets, ranks
 * chosen by hand can be faster.
 *
 * \code
 * GlobalValue::Bind("SimulatorImplementationType",
 *                   StringValue("ns3::DistributedSimulatorImpl"));
 * MpiInterface::Enable(&argc, &argv); // first, before any node is created
 * // ... the whole network, in every rank ...
 * P4MpiHelper::Partition();
 * // ... the flow tables, applications and traces of the nodes of this rank
 * //     (P4MpiHelper::IsLocal()) ...
 * Simulator::Run();
 * \endcode
 */
class P4MpiHelper
{
  public:
    /**
     * \brief The rank that Partition() gives each node, for a number of ranks;
     * changes nothing, and needs no MPI
     *
     * \param ranks the number of ranks
     * \param minLookahead a P4 point-to-point link with a shorter delay keeps
     *        its nodes in one group; by default, any delay above 0 connects two
     * \return the rank of each node, at its ID (Node::GetId()); with fewer
     *         groups than ranks, the highest ranks get no node
     */
    static std::vector<uint32_t> GetRanks(uint32_t ranks, Time minLookahead = Time(0));

    /**
     * \brief Give each node its rank among those of MPI (GetRanks(),
     * MpiInterface::GetSize()) and let the P4 point-to-point links between
     * ranks carry their packets through MPI; after the network is built, before
     * the applications and Simulator::Run()
     *
     * Replaces the ranks that the nodes had. Every rank must call it with the
     * same network. Ends the simulation if MPI is not enabled
     * (MpiInterface::Enable()), if the simulation has started (also in an
     * event at 0 s), or if a node of another rank has applications: they would
     * run in this rank too. Not with Unison's hybrid simulator (--enable-mtp
     * with --enable-mpi).
     *
     * \param minLookahead see GetRanks()
     * \return the number of groups; with fewer groups than ranks, the highest
     *         ranks simulate no node
     */
    static uint32_t Partition(Time minLookahead = Time(0));

    /**
     * \param node a node
     * \return whether this rank simulates \p node: it is of this rank, or MPI
     *         is not enabled
     */
    static bool IsLocal(Ptr<Node> node);
};

} // namespace ns3

#endif /* P4_MPI_HELPER_H */
