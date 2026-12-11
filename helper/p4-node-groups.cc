/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

#include "p4-node-groups.h"

#include "ns3/node-container.h"
#include "ns3/node-list.h"
#include "ns3/node.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/switched-ethernet-channel.h"

#include <algorithm>
#include <map>
#include <numeric>

namespace ns3
{

namespace
{

/// The sets of nodes that must be in one group, by node ID (union-find)
class NodeSets
{
  public:
    /// \param n the number of nodes
    explicit NodeSets(uint32_t n)
        : m_parent(n)
    {
        std::iota(m_parent.begin(), m_parent.end(), 0);
    }

    /**
     * \param id a node ID
     * \return the smallest node ID of its set
     */
    uint32_t Find(uint32_t id)
    {
        while (m_parent[id] != id)
        {
            m_parent[id] = m_parent[m_parent[id]];
            id = m_parent[id];
        }
        return id;
    }

    /**
     * Put \p node and the nodes of the devices on \p channel into one set
     * \param node a node
     * \param channel a channel of one of its devices
     */
    void Join(Ptr<Node> node, Ptr<Channel> channel)
    {
        for (std::size_t i = 0; i < channel->GetNDevices(); i++)
        {
            Ptr<NetDevice> device = channel->GetDevice(i);
            Ptr<Node> other = device ? device->GetNode() : nullptr;
            if (other)
            {
                uint32_t a = Find(node->GetId());
                uint32_t b = Find(other->GetId());
                m_parent[std::max(a, b)] = std::min(a, b);
            }
        }
    }

  private:
    std::vector<uint32_t> m_parent; ///< the parent of each node in its set
};

} // namespace

std::vector<uint32_t>
P4NodeGroups::GroupNodes(const LinkConnects& connects)
{
    const NodeContainer nodes = NodeContainer::GetGlobal();
    NodeSets sets(NodeList::GetNNodes());
    for (auto it = nodes.Begin(); it != nodes.End(); ++it)
    {
        Ptr<Node> node = *it;
        for (uint32_t i = 0; i < node->GetNDevices(); i++)
        {
            Ptr<NetDevice> device = node->GetDevice(i);
            if (Ptr<P4SwitchNetDevice> sw = DynamicCast<P4SwitchNetDevice>(device))
            {
                // The channel of a switch joins its bridge ports, which are
                // devices of this node themselves; each switched-Ethernet port
                // has a channel of its own
                for (uint32_t port = 0; port < sw->GetNPorts(); port++)
                {
                    Ptr<SwitchedEthernetChannel> channel = sw->GetPortChannel(port);
                    if (channel && !connects(sw, channel))
                    {
                        sets.Join(node, channel);
                    }
                }
                continue;
            }
            Ptr<Channel> channel = device->GetChannel();
            if (channel && !connects(device, channel))
            {
                sets.Join(node, channel);
            }
        }
    }
    std::vector<uint32_t> groups(NodeList::GetNNodes(), 0);
    std::map<uint32_t, uint32_t> setGroups; // the smallest node ID of a set, its group
    for (auto it = nodes.Begin(); it != nodes.End(); ++it)
    {
        const uint32_t id = (*it)->GetId();
        const uint32_t next = setGroups.size() + 1;
        groups[id] = setGroups.emplace(sets.Find(id), next).first->second;
    }
    return groups;
}

} // namespace ns3
