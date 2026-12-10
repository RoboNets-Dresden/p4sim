/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

#include "ns3/p4-mtp-helper.h"

#include "ns3/abort.h"
#include "ns3/boolean.h"
#include "ns3/channel-list.h"
#include "ns3/channel.h"
#include "ns3/global-value.h"
#include "ns3/log.h"
#include "ns3/mtp-interface.h"
#include "ns3/net-device.h"
#include "ns3/node-container.h"
#include "ns3/node-list.h"
#include "ns3/object-factory.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/simple-channel.h"
#include "ns3/simple-net-device.h"
#include "ns3/simulator-impl.h"
#include "ns3/simulator.h"
#include "ns3/string.h"
#include "ns3/switched-ethernet-channel.h"

#include <algorithm>
#include <map>
#include <numeric>
#include <string>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("P4MtpHelper");

namespace
{

/// The threads that P4MtpHelper::Enable() chose; 0 before
uint32_t g_threads = 0;

/// Whether P4MtpHelper::Partition() ran since P4MtpHelper::Enable()
bool g_partitioned = false;

/**
 * Whether a link with this delay can connect two systems
 * \param delay the delay of the link
 * \param minLookahead the shortest delay that connects two systems
 * \return whether it can
 */
bool
LongEnough(Time delay, Time minLookahead)
{
    return delay.IsStrictlyPositive() && delay >= minLookahead;
}

/**
 * Whether the link of \p device can connect two systems. Unison keeps the
 * systems in step only through point-to-point links and their Delay attribute
 * (LogicalProcess::CalculateLookAhead()); Partition() makes it see a
 * switched-Ethernet link that it cuts.
 * \param device a device of the link
 * \param channel its channel
 * \param minLookahead the shortest delay that connects two systems
 * \param links the links that may connect two systems
 * \return whether the link can connect two systems
 */
bool
ConnectsSystems(Ptr<NetDevice> device,
                Ptr<Channel> channel,
                Time minLookahead,
                P4MtpHelper::Links links)
{
    if (Ptr<SwitchedEthernetChannel> ethernet = DynamicCast<SwitchedEthernetChannel>(channel))
    {
        return links == P4MtpHelper::P2P_AND_ETHERNET_LINKS &&
               LongEnough(ethernet->GetDelay(), minLookahead);
    }
    if (!device->IsPointToPoint())
    {
        return false;
    }
    TypeId::AttributeInformation info;
    if (!channel->GetInstanceTypeId().LookupAttributeByName("Delay", &info))
    {
        return false;
    }
    TimeValue delay;
    channel->GetAttribute("Delay", delay);
    return LongEnough(delay.Get(), minLookahead);
}

/**
 * Let Unison see a switched-Ethernet link between two systems: a
 * SimpleNetDevice in point-to-point mode at each end, on a SimpleChannel with
 * the delay of the link. Unison takes the lookahead of each system, and the
 * systems whose events it receives, from them; they never send.
 * \param channel the channel of the link
 */
void
ShowToUnison(Ptr<SwitchedEthernetChannel> channel)
{
    Ptr<SimpleChannel> lookahead = CreateObject<SimpleChannel>();
    lookahead->SetAttribute("Delay", TimeValue(channel->GetDelay()));
    for (std::size_t i = 0; i < channel->GetNDevices(); i++)
    {
        Ptr<SimpleNetDevice> device = CreateObject<SimpleNetDevice>();
        device->SetAttribute("PointToPointMode", BooleanValue(true));
        channel->GetDevice(i)->GetNode()->AddDevice(device);
        device->SetChannel(lookahead);
    }
}

/// The sets of nodes that must be in one system, by node ID (union-find)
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

void
P4MtpHelper::Enable(uint32_t threads)
{
    NS_LOG_FUNCTION(threads);
    NS_ABORT_MSG_IF(threads == 0, "P4MtpHelper::Enable(): at least one thread");
    g_threads = threads;
    g_partitioned = false;
    // Unison's manual partition: one system until Partition() knows them all
    MtpInterface::Enable(threads, 1);
}

std::vector<uint32_t>
P4MtpHelper::GetSystems(Time minLookahead, Links links)
{
    NS_LOG_FUNCTION(minLookahead << links);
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
                    if (channel && !ConnectsSystems(sw, channel, minLookahead, links))
                    {
                        sets.Join(node, channel);
                    }
                }
                continue;
            }
            Ptr<Channel> channel = device->GetChannel();
            if (channel && !ConnectsSystems(device, channel, minLookahead, links))
            {
                sets.Join(node, channel);
            }
        }
    }
    std::vector<uint32_t> systems(NodeList::GetNNodes(), 0);
    std::map<uint32_t, uint32_t> setSystems; // the smallest node ID of a set, its system
    for (auto it = nodes.Begin(); it != nodes.End(); ++it)
    {
        const uint32_t id = (*it)->GetId();
        const uint32_t next = setSystems.size() + 1;
        systems[id] = setSystems.emplace(sets.Find(id), next).first->second;
    }
    return systems;
}

uint32_t
P4MtpHelper::Partition(Time minLookahead, Links links)
{
    NS_LOG_FUNCTION(minLookahead << links);
    const std::string simulator = Simulator::GetImplementation()->GetInstanceTypeId().GetName();
    NS_ABORT_MSG_IF(g_threads == 0 || simulator != "ns3::MultithreadedSimulatorImpl",
                    "P4MtpHelper::Partition(): the simulator is "
                        << simulator
                        << ", not Unison's multithreaded simulator. Call "
                           "P4MtpHelper::Enable() first in the program, before it creates "
                           "nodes or schedules events.");
    // The logical processes of a partition hold the events of their systems:
    // a second one would take over only those of the main thread
    NS_ABORT_MSG_IF(g_partitioned,
                    "P4MtpHelper::Partition(): the network is partitioned already; call it "
                    "once, right before Simulator::Run()");
    // Before Simulator::Run(), the main thread is in Unison's public logical
    // process at time 0, and no event has run. An event that calls this would
    // replace the logical processes that run it, and give the pending events
    // later times: Schedule() takes a delay from now.
    NS_ABORT_MSG_IF(!Simulator::Now().IsZero() || MtpInterface::GetSystem()->GetEventCount() > 0,
                    "P4MtpHelper::Partition(): the simulation has started (now "
                        << Simulator::Now().As(Time::S)
                        << "); call it once, right before Simulator::Run()");
    const std::vector<uint32_t> systems = GetSystems(minLookahead, links);
    NS_ABORT_MSG_IF(systems.empty(), "P4MtpHelper::Partition(): there are no nodes");
    // The switched-Ethernet links between systems, before the devices start
    // (SwitchedEthernetChannel::CheckOneSystem()) and the channel list grows.
    // Their added devices go to the nodes while all of them are still in
    // system 0: Node::AddDevice() schedules the start of a device in the
    // system of its node, and only system 0 exists until below.
    std::vector<Ptr<SwitchedEthernetChannel>> cut;
    for (uint32_t i = 0; i < ChannelList::GetNChannels(); i++)
    {
        Ptr<SwitchedEthernetChannel> channel =
            DynamicCast<SwitchedEthernetChannel>(ChannelList::GetChannel(i));
        if (!channel || channel->GetNDevices() != 2)
        {
            continue;
        }
        Ptr<NetDevice> a = channel->GetDevice(0);
        Ptr<NetDevice> b = channel->GetDevice(1);
        if (a && b && a->GetNode() && b->GetNode() &&
            systems[a->GetNode()->GetId()] != systems[b->GetNode()->GetId()])
        {
            cut.push_back(channel);
        }
    }
    for (const Ptr<SwitchedEthernetChannel>& channel : cut)
    {
        ShowToUnison(channel);
        channel->SetBetweenSystems(true);
        NS_LOG_INFO("Switched-Ethernet link between nodes "
                    << channel->GetDevice(0)->GetNode()->GetId() << " and "
                    << channel->GetDevice(1)->GetNode()->GetId() << ", "
                    << channel->GetDelay().As(Time::US));
    }
    for (uint32_t id = 0; id < systems.size(); id++)
    {
        NodeList::GetNode(id)->SetSystemId(systems[id]);
        NS_LOG_INFO("Node " << id << ": system " << systems[id]);
    }
    const uint32_t systemCount = *std::max_element(systems.begin(), systems.end());
    const uint32_t threadCount = std::min(g_threads, systemCount);

    // As MultithreadedSimulatorImpl::Partition() does after its own assignment:
    // new logical processes, which take over the events of the one so far
    const Ptr<Scheduler> events = MtpInterface::GetSystem()->GetPendingEvents();
    MtpInterface::Disable();
    MtpInterface::Enable(threadCount, systemCount);
    StringValue schedulerType;
    GlobalValue::GetValueByName("SchedulerType", schedulerType);
    ObjectFactory schedulerFactory;
    schedulerFactory.SetTypeId(schedulerType.Get());
    for (uint32_t i = 0; i <= systemCount; i++)
    {
        MtpInterface::GetSystem(i)->SetScheduler(schedulerFactory);
    }
    Ptr<SimulatorImpl> impl = Simulator::GetImplementation();
    while (!events->IsEmpty())
    {
        Scheduler::Event event = events->RemoveNext();
        if (event.key.m_ts == 0)
        {
            // The start of the nodes and devices: now, in their order
            const uint32_t system = event.key.m_context == Simulator::NO_CONTEXT
                                        ? 0
                                        : NodeList::GetNode(event.key.m_context)->GetSystemId();
            MtpInterface::GetSystem(system)->InvokeNow(event);
        }
        else if (event.key.m_context == Simulator::NO_CONTEXT)
        {
            impl->Schedule(TimeStep(event.key.m_ts), event.impl);
        }
        else
        {
            impl->ScheduleWithContext(event.key.m_context, TimeStep(event.key.m_ts), event.impl);
        }
    }
    g_partitioned = true;
    NS_LOG_INFO(systemCount << " systems share " << threadCount << " threads");
    return systemCount;
}

} // namespace ns3
