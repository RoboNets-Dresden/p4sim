/*
 * Copyright (c) 2025 TU Dresden
 * Based on ns-3's PointToPointChannel, Copyright (c) 2007, 2008 University of Washington
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/log.h"
#include "ns3/p4-p2p-channel.h"
#include "ns3/packet.h"
#include "ns3/simulator.h"
#include "ns3/trace-source-accessor.h"

#ifdef NS3_MPI
#include "ns3/abort.h"
#include "ns3/mpi-interface.h"
#include "ns3/mpi-receiver.h"
#include "ns3/node.h"
#include "ns3/simulator-impl.h"
#endif

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("P4P2PChannel");

#ifdef NS3_MPI
namespace
{

/// The size of an MPI message of ns-3: its receive buffers have this size
/// (MAX_MPI_MSG_SIZE, NULL_MESSAGE_MAX_MPI_MSG_SIZE), and a longer message
/// aborts the receiving process with a truncation error of MPI
constexpr uint32_t MPI_MESSAGE_BYTES = 2000;

/**
 * The header of a packet's MPI message: the time of arrival, the node and the
 * device; with the null message simulator also a guarantee time
 * (GrantedTimeWindowMpiInterface::SendPacket(),
 * NullMessageMpiInterface::SendPacket())
 * \return its size in bytes
 */
uint32_t
MpiHeaderBytes()
{
    const bool nullMessage = Simulator::GetImplementation()->GetInstanceTypeId().GetName() ==
                             "ns3::NullMessageSimulatorImpl";
    return nullMessage ? 2 * sizeof(uint64_t) + 2 * sizeof(uint32_t)
                       : sizeof(uint64_t) + 2 * sizeof(uint32_t);
}

/**
 * Send a packet to a device of another rank through MPI
 * \param p the packet
 * \param src the device that sends it
 * \param dst the device at the other end, in another rank
 * \param arrival when it arrives, from now
 */
void
SendToRank(Ptr<const Packet> p,
           Ptr<CustomP2PNetDevice> src,
           Ptr<CustomP2PNetDevice> dst,
           Time arrival)
{
#ifdef NS3_MTP
    NS_FATAL_ERROR("A P4 point-to-point link between MPI processes needs an ns-3 configured "
                   "without --enable-mtp: P4sim does not support Unison's hybrid simulator");
#endif
    const uint32_t from = src->GetNode()->GetId();
    const uint32_t to = dst->GetNode()->GetId();
    const uint32_t toRank = dst->GetNode()->GetSystemId();
    NS_ABORT_MSG_IF(!dst->GetObject<MpiReceiver>(),
                    "The P4 point-to-point link from node "
                        << from << " (rank " << MpiInterface::GetSystemId() << ") to node " << to
                        << " (rank " << toRank
                        << ") cannot carry packets between the two ranks: its devices have no "
                           "MpiReceiver. Enable MPI (MpiInterface::Enable()) and give the nodes "
                           "their ranks before P4PointToPointHelper::Install() connects them, "
                           "or call P4P2PChannel::EnableMpi() for the link before the run.");
    const uint32_t packetBytes = p->GetSerializedSize();
    const uint32_t headerBytes = MpiHeaderBytes();
    NS_ABORT_MSG_IF(packetBytes + headerBytes > MPI_MESSAGE_BYTES,
                    "A packet of "
                        << p->GetSize() << " bytes from node " << from << " to node " << to
                        << " (rank " << toRank << ") is " << packetBytes
                        << " bytes serialized, but an MPI message of ns-3 holds at most "
                        << MPI_MESSAGE_BYTES - headerBytes << " bytes of a packet ("
                        << MPI_MESSAGE_BYTES << " with a header of " << headerBytes
                        << "). Send smaller packets between MPI processes, or put both nodes "
                           "into one rank.");
    MpiInterface::SendPacket(p->Copy(), Simulator::Now() + arrival, to, dst->GetIfIndex());
}

} // namespace
#endif

NS_OBJECT_ENSURE_REGISTERED(P4P2PChannel);

TypeId
P4P2PChannel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::P4P2PChannel")
            .SetParent<Channel>()
            .SetGroupName("PointToPoint")
            .AddConstructor<P4P2PChannel>()
            .AddAttribute("Delay",
                          "Propagation delay through the channel",
                          TimeValue(Seconds(0)),
                          MakeTimeAccessor(&P4P2PChannel::m_delay),
                          MakeTimeChecker())
            .AddTraceSource("TxRxPointToPoint",
                            "Trace source indicating transmission of packet "
                            "from the P4P2PChannel, used by the Animation "
                            "interface.",
                            MakeTraceSourceAccessor(&P4P2PChannel::m_txrxPointToPoint),
                            "ns3::P4P2PChannel::TxRxAnimationCallback");
    return tid;
}

P4P2PChannel::P4P2PChannel()
    : Channel(),
      m_delay(Seconds(0.)),
      m_nDevices(0)
{
    NS_LOG_INFO("P4P2PChannel created.");
}

P4P2PChannel::~P4P2PChannel()
{
    NS_LOG_INFO("P4P2PChannel destroyed.");
}

void
P4P2PChannel::Attach(Ptr<CustomP2PNetDevice> device)
{
    NS_LOG_FUNCTION(this << device);
    NS_ASSERT_MSG(m_nDevices < N_DEVICES, "Only two devices permitted");
    NS_ASSERT(device != nullptr);

    m_link[m_nDevices++].m_src = device;
    //
    // If we have both devices connected to the channel, then finish introducing
    // the two halves and set the links to IDLE.
    //
    if (m_nDevices == N_DEVICES)
    {
        m_link[0].m_dst = m_link[1].m_src;
        m_link[1].m_dst = m_link[0].m_src;
        m_link[0].m_state = IDLE;
        m_link[1].m_state = IDLE;
    }
}

bool
P4P2PChannel::TransmitStart(Ptr<const Packet> p, Ptr<CustomP2PNetDevice> src, Time txTime)
{
    NS_LOG_FUNCTION(this << p << src);
    NS_LOG_LOGIC("UID is " << p->GetUid() << ")");

    NS_ASSERT(m_link[0].m_state != INITIALIZING);
    NS_ASSERT(m_link[1].m_state != INITIALIZING);

    uint32_t wire = src == m_link[0].m_src ? 0 : 1;

#ifdef NS3_MPI
    // A node of another rank: the packet goes there through MPI
    if (MpiInterface::IsEnabled() &&
        m_link[wire].m_dst->GetNode()->GetSystemId() != MpiInterface::GetSystemId())
    {
        SendToRank(p, src, m_link[wire].m_dst, txTime + m_delay);
        m_txrxPointToPoint(p, src, m_link[wire].m_dst, txTime, txTime + m_delay);
        return true;
    }
#endif

    Simulator::ScheduleWithContext(m_link[wire].m_dst->GetNode()->GetId(),
                                   txTime + m_delay,
                                   &CustomP2PNetDevice::Receive,
                                   m_link[wire].m_dst,
                                   p->Copy());

    // Call the tx anim callback on the net device
    m_txrxPointToPoint(p, src, m_link[wire].m_dst, txTime, txTime + m_delay);
    return true;
}

void
P4P2PChannel::EnableMpi()
{
    NS_LOG_FUNCTION(this);
#ifdef NS3_MPI
    if (!MpiInterface::IsEnabled() || m_nDevices < N_DEVICES ||
        m_link[0].m_src->GetNode()->GetSystemId() == m_link[1].m_src->GetNode()->GetSystemId())
    {
        return;
    }
    for (std::size_t i = 0; i < N_DEVICES; i++)
    {
        Ptr<CustomP2PNetDevice> device = m_link[i].m_src;
        if (!device->GetObject<MpiReceiver>())
        {
            Ptr<MpiReceiver> receiver = CreateObject<MpiReceiver>();
            receiver->SetReceiveCallback(MakeCallback(&CustomP2PNetDevice::Receive, device));
            device->AggregateObject(receiver);
        }
    }
#endif
}

std::size_t
P4P2PChannel::GetNDevices(void) const
{
    NS_LOG_FUNCTION_NOARGS();
    return m_nDevices;
}

Ptr<CustomP2PNetDevice>
P4P2PChannel::GetPointToPointDevice(std::size_t i) const
{
    NS_LOG_FUNCTION_NOARGS();
    NS_ASSERT(i < 2);
    return m_link[i].m_src;
}

Ptr<NetDevice>
P4P2PChannel::GetDevice(std::size_t i) const
{
    NS_LOG_FUNCTION_NOARGS();
    return GetPointToPointDevice(i);
}

Time
P4P2PChannel::GetDelay(void) const
{
    return m_delay;
}

Ptr<CustomP2PNetDevice>
P4P2PChannel::GetSource(uint32_t i) const
{
    return m_link[i].m_src;
}

Ptr<CustomP2PNetDevice>
P4P2PChannel::GetDestination(uint32_t i) const
{
    return m_link[i].m_dst;
}

bool
P4P2PChannel::IsInitialized(void) const
{
    NS_ASSERT(m_link[0].m_state != INITIALIZING);
    NS_ASSERT(m_link[1].m_state != INITIALIZING);
    return true;
}

} // namespace ns3
