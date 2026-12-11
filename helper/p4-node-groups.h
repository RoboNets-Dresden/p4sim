/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

#ifndef P4_NODE_GROUPS_H
#define P4_NODE_GROUPS_H

#include "ns3/channel.h"
#include "ns3/net-device.h"

#include <functional>
#include <vector>

namespace ns3
{

/**
 * \ingroup p4sim
 * \brief The groups of nodes that a parallel simulator must keep together, by
 * the ports of the P4 switches; for P4MtpHelper and P4MpiHelper, not installed
 *
 * A parallel simulator keeps its parts (systems, ranks) in step only through the
 * delay of point-to-point links, so the nodes at the ends of any other link must
 * be in one part. ns-3 sees one channel for all bridge ports of a P4 switch,
 * which would join the whole network into one group, and only port 0 of a
 * switch with switched-Ethernet ports. GroupNodes() looks at each port instead:
 * a bridge port is a device of the switch's node, with the channel of its link,
 * and each switched-Ethernet port has a channel of its own
 * (P4SwitchNetDevice::GetPortChannel()).
 */
class P4NodeGroups
{
  public:
    /**
     * Whether a link can connect two groups
     * \param device a device of the link; for a switched-Ethernet port, the P4
     *        switch
     * \param channel the channel of the link
     */
    using LinkConnects = std::function<bool(Ptr<NetDevice> device, Ptr<Channel> channel)>;

    /**
     * \brief The group of each node: the nodes at the ends of every link that
     * cannot connect two groups are in one
     *
     * \param connects whether a link can connect two groups
     * \return the group of each node, at its ID (Node::GetId()): 1, 2, ... in
     *         the order of the nodes
     */
    static std::vector<uint32_t> GroupNodes(const LinkConnects& connects);
};

} // namespace ns3

#endif /* P4_NODE_GROUPS_H */
