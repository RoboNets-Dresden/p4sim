/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

#include "ns3/p4-mpi-helper.h"

#include "p4-node-groups.h"

#include "ns3/abort.h"
#include "ns3/channel-list.h"
#include "ns3/log.h"
#include "ns3/mpi-interface.h"
#include "ns3/node-list.h"
#include "ns3/p4-p2p-channel.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("P4MpiHelper");

namespace
{

/**
 * Whether a link can connect two ranks: only a P4 point-to-point link carries
 * packets through MPI
 * \param channel the channel of the link
 * \param minLookahead the shortest delay that connects two ranks
 * \return whether it can
 */
bool
ConnectsRanks(Ptr<Channel> channel, Time minLookahead)
{
    Ptr<P4P2PChannel> p2p = DynamicCast<P4P2PChannel>(channel);
    if (!p2p)
    {
        return false;
    }
    TimeValue delay;
    p2p->GetAttribute("Delay", delay);
    return delay.Get().IsStrictlyPositive() && delay.Get() >= minLookahead;
}

/**
 * \param node a node
 * \return whether it has a P4 switch
 */
bool
HasSwitch(Ptr<Node> node)
{
    for (uint32_t i = 0; i < node->GetNDevices(); i++)
    {
        if (DynamicCast<P4SwitchNetDevice>(node->GetDevice(i)))
        {
            return true;
        }
    }
    return false;
}

/**
 * \param minLookahead the shortest delay of a P4 point-to-point link that
 *        connects two ranks
 * \return the group of each node (P4NodeGroups::GroupNodes())
 */
std::vector<uint32_t>
Groups(Time minLookahead)
{
    return P4NodeGroups::GroupNodes([minLookahead](Ptr<NetDevice>, Ptr<Channel> channel) {
        return ConnectsRanks(channel, minLookahead);
    });
}

/**
 * The groups of nodes in order go to the ranks in blocks of about the same
 * weight: their switches, or their nodes in a network without switches
 * \param groups the group of each node
 * \param ranks the number of ranks
 * \return the rank of each node
 */
std::vector<uint32_t>
RanksOfGroups(const std::vector<uint32_t>& groups, uint32_t ranks)
{
    if (groups.empty())
    {
        return {};
    }
    // The weight of each group: its switches, or its nodes in a network
    // without switches
    const uint32_t nGroups = *std::max_element(groups.begin(), groups.end());
    std::vector<uint64_t> switches(nGroups + 1, 0);
    std::vector<uint64_t> nodes(nGroups + 1, 0);
    for (uint32_t id = 0; id < groups.size(); id++)
    {
        nodes[groups[id]]++;
        switches[groups[id]] += HasSwitch(NodeList::GetNode(id)) ? 1 : 0;
    }
    uint64_t total = 0;
    for (uint64_t n : switches)
    {
        total += n;
    }
    const std::vector<uint64_t>& weight = total > 0 ? switches : nodes;
    total = total > 0 ? total : groups.size();
    // Each group in order goes to the rank of the middle of its weight, in
    // integers so that every rank computes the same; the ranks that get groups
    // are then numbered from 0, so that with fewer groups than ranks the
    // highest ranks are the empty ones
    std::vector<uint32_t> groupRanks(nGroups + 1, 0);
    uint64_t before = 0;
    uint32_t last = 0;
    uint32_t used = 0;
    for (uint32_t g = 1; g <= nGroups; g++)
    {
        const uint64_t middle2 = 2 * before + weight[g]; // twice the middle
        const uint32_t rank = std::min<uint64_t>(ranks - 1, middle2 * ranks / (2 * total));
        if (g == 1 || rank != last)
        {
            used++;
            last = rank;
        }
        groupRanks[g] = used - 1;
        before += weight[g];
    }
    std::vector<uint32_t> nodeRanks(groups.size());
    for (uint32_t id = 0; id < groups.size(); id++)
    {
        nodeRanks[id] = groupRanks[groups[id]];
    }
    return nodeRanks;
}

} // namespace

std::vector<uint32_t>
P4MpiHelper::GetRanks(uint32_t ranks, Time minLookahead)
{
    NS_LOG_FUNCTION(ranks << minLookahead);
    NS_ABORT_MSG_IF(ranks == 0, "P4MpiHelper::GetRanks(): at least one rank");
    return RanksOfGroups(Groups(minLookahead), ranks);
}

uint32_t
P4MpiHelper::Partition(Time minLookahead)
{
    NS_LOG_FUNCTION(minLookahead);
#ifdef NS3_MTP
    // Unison's nodes have the system of the thread as their system ID
    NS_FATAL_ERROR("P4MpiHelper::Partition(): Unison's hybrid simulator (--enable-mtp with "
                   "--enable-mpi) is not supported");
#endif
    NS_ABORT_MSG_IF(!MpiInterface::IsEnabled(),
                    "P4MpiHelper::Partition(): MPI is not enabled. Call MpiInterface::Enable() "
                    "first in the program, before it creates nodes.");
    // An event at 0 s counts too: by then Simulator::Run() has computed the
    // lookahead from the ranks the nodes had, and they start at 0 s
    // (Node::Initialize()) in those ranks
    NS_ABORT_MSG_IF(!Simulator::Now().IsZero() || Simulator::GetEventCount() > 0,
                    "P4MpiHelper::Partition(): the simulation has started (now "
                        << Simulator::Now().As(Time::S) << "); call it before Simulator::Run()");
    const uint32_t rank = MpiInterface::GetSystemId();
    const std::vector<uint32_t> groups = Groups(minLookahead);
    const std::vector<uint32_t> ranks = RanksOfGroups(groups, MpiInterface::GetSize());
    for (uint32_t id = 0; id < ranks.size(); id++)
    {
        Ptr<Node> node = NodeList::GetNode(id);
        NS_ABORT_MSG_IF(ranks[id] != rank && node->GetNApplications() > 0,
                        "P4MpiHelper::Partition(): node "
                            << id << " has applications, but rank " << ranks[id]
                            << " simulates it. Install the applications after Partition(), on "
                               "the nodes of this rank only (P4MpiHelper::IsLocal()).");
        node->SetAttribute("SystemId", UintegerValue(ranks[id]));
        NS_LOG_INFO("Node " << id << ": rank " << ranks[id]);
    }
    for (uint32_t i = 0; i < ChannelList::GetNChannels(); i++)
    {
        if (Ptr<P4P2PChannel> channel = DynamicCast<P4P2PChannel>(ChannelList::GetChannel(i)))
        {
            channel->EnableMpi();
        }
    }
    return groups.empty() ? 0 : *std::max_element(groups.begin(), groups.end());
}

bool
P4MpiHelper::IsLocal(Ptr<Node> node)
{
    return !MpiInterface::IsEnabled() || node->GetSystemId() == MpiInterface::GetSystemId();
}

} // namespace ns3
