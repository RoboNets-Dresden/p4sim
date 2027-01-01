/* Copyright 2013-present Barefoot Networks, Inc.
 * Copyright 2021 VMware, Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Authors: Antonin Bas <antonin@barefootnetworks.com>
 * Modified: Mingyu Ma <mingyu.ma@tu-dresden.de>
 *           Vineet Goel <vineetgoel692@gmail.com>
 */

#include "ns3/p4-queued-core.h"

#include "ns3/data-rate.h"
#include "ns3/log.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/p4-traffic-manager.h"
#include "ns3/p4sim-ns3-compat.h"
#include "ns3/register-access-v1model.h"
#include "ns3/simulator.h"
#include "ns3/switched-ethernet-channel.h"

#include <utility>

#undef LOG_INFO
#undef LOG_ERROR
#undef LOG_DEBUG
#undef LOG_WARN
#undef LOG_LOGIC

NS_LOG_COMPONENT_DEFINE("P4QueuedCore");

namespace ns3
{

P4QueuedCore::P4QueuedCore(P4SwitchNetDevice* netDevice,
                           bool enableSwap,
                           uint64_t packetRate,
                           size_t nbQueuesPerPort)
    : P4SwitchCore(netDevice, enableSwap),
      m_switchRate(packetRate),
      m_nbQueuesPerPort(nbQueuesPerPort)
{
}

void
P4QueuedCore::swap_notify_()
{
    NS_LOG_FUNCTION("p4_switch has been notified of a config swap");
    CheckQueueingMetadata();
}

void
P4QueuedCore::ProgramSwapped()
{
    m_programFound = false; // the new program has other objects and another PHV
}

void
P4QueuedCore::CalculateScheduleTime()
{
    // SwitchRate limits the whole pipeline (see StartIngress()); 0 = no limit.
    // The egress queues have no rate limit unless SetEgressQueueRate() and the
    // like set one, as in BMv2.
    SetPipelineRate(m_switchRate);

    // Port 0 supplies the Traffic Manager's initial rate. Keep the default
    // of 1 Gbps if the switch has no port yet or the rate is unknown.
    if (m_switchNetDevice && m_switchNetDevice->GetNPorts() > 0)
    {
        uint64_t rate = m_switchNetDevice->GetPortDataRate(0).GetBitRate();
        if (rate > 0)
        {
            m_linkRateBps = rate;
            NS_LOG_INFO("Switch ID " << m_p4SwitchId
                                     << ": link rate from port 0 = " << m_linkRateBps << " bps");
        }
        else
        {
            NS_LOG_DEBUG("Switch ID " << m_p4SwitchId
                                      << ": no data rate on port 0; using default 1 Gbps");
        }
    }

    NS_LOG_DEBUG("Switch ID: " << m_p4SwitchId << " SwitchRate = " << m_switchRate
                               << " pps (0 = no limit), link rate = " << m_linkRateBps << " bps");
}

void
P4QueuedCore::CancelPortEvents()
{
    // BMv2 pushes a sentinel into each buffer to stop its worker threads. In
    // ns-3 there are no such threads, and a push into a full queue would wait
    // or retry forever. ~P4SwitchCore() cancels a pending ServeIngress().
    // Per-port events also point to this core. Cancel the dequeue, the
    // completion of a refused transmission and the send from the buffer.
    for (auto& kv : m_portTxState)
    {
        Simulator::Cancel(kv.second.pendingEvent);
        Simulator::Cancel(kv.second.txCompleteEvent);
        Simulator::Cancel(kv.second.bufferEvent);
    }
}

namespace
{

/// What the queue traces report about \p packet of \p port, as far as the
/// packet tells it: its length, its id, and its time in the queues until \p now
/// if it entered them (else 0)
P4QueueTraceInfo
QueueTraceInfo(uint32_t port, bm::Packet& packet, uint64_t now, bool queued)
{
    P4QueueTraceInfo info;
    info.port = port;
    info.bytes = static_cast<uint32_t>(packet.get_register(RegisterAccess::PACKET_LENGTH_REG_IDX));
    info.packetId = packet.get_packet_id();
    info.copyId = packet.get_copy_id();
    if (queued)
    {
        info.sojourn =
            NanoSeconds(now - packet.get_register(RegisterAccess::QUEUE_ENTRY_TIME_REG_IDX));
    }
    return info;
}

} // namespace

void
P4QueuedCore::QueuePacket(uint32_t port,
                          const P4QueueMetadata& meta,
                          std::unique_ptr<bm::Packet>&& packet)
{
    const uint64_t now = meta.timestamp; // the switch's clock now
    packet->set_register(RegisterAccess::QUEUE_ENTRY_TIME_REG_IDX, now);

    // The queue traces cost nothing unless they have a sink
    const bool traced = m_switchNetDevice && m_switchNetDevice->HasQueueTraceSinks();
    P4QueueTraceInfo arriving;
    if (traced)
    {
        arriving = QueueTraceInfo(port, *packet, now, false);
        arriving.queueDepth = static_cast<uint32_t>(m_queueScheduler->GetEnqueueDepth(port, meta));
    }

    std::unique_ptr<bm::Packet> pushedOut;
    const bool queued = m_queueScheduler->Enqueue(port, meta, packet, &pushedOut);
    if (!queued || pushedOut)
    {
        TraceDrop(P4DropReason::OUTPUT_QUEUE, queued ? *pushedOut : *packet, port);
    }
    if (traced)
    {
        const auto backlog = static_cast<uint32_t>(m_queueScheduler->GetSize(port));
        if (!queued)
        {
            arriving.queueDepth = 0;
            arriving.portBacklog = backlog;
            m_switchNetDevice->NotifyQueue(P4SwitchNetDevice::QUEUE_DROP, arriving);
        }
        else
        {
            if (pushedOut)
            {
                // The queued packet left, then the arriving one entered
                P4QueueTraceInfo dropped = QueueTraceInfo(port, *pushedOut, now, true);
                dropped.portBacklog = backlog - 1;
                m_switchNetDevice->NotifyQueue(P4SwitchNetDevice::QUEUE_DROP, dropped);
            }
            arriving.portBacklog = backlog;
            m_switchNetDevice->NotifyQueue(P4SwitchNetDevice::QUEUE_ENQUEUE, arriving);
        }
    }

    if (!queued || pushedOut)
    {
        // A full queue dropped the packet, or a queued one: the switch may hold
        // no packet now
        NS_LOG_DEBUG("Port " << port << ": the output queues dropped a packet");
        pushedOut.reset();
        packet.reset();
        CheckPendingSwap();
    }
    else
    {
        NS_LOG_DEBUG("Port " << port << ": packet queued, priority " << meta.priority);
    }

    // Event-driven scheduler: trigger a dequeue attempt for this port if it is
    // currently idle and no event is already pending.
    ScheduleEgressIfNeeded(port);
}

bool
P4QueuedCore::TransmitterFree(uint32_t port)
{
    if (m_portTxState[port].busy)
    {
        return false;
    }
    Ptr<SwitchedEthernetChannel> ch = m_switchNetDevice->GetPortChannel(port);
    return !(ch && ch->IsBusy(m_switchNetDevice->GetPortDeviceId(port)));
}

void
P4QueuedCore::ScheduleEgressIfNeeded(uint32_t port)
{
    NS_LOG_FUNCTION(this << port);

    auto& pstate = m_portTxState[port];

    // If the port can take no packet (it is sending and its transfer buffer is
    // full), do nothing: PortTxComplete() calls this again when the link is free.
    if (!PortCanTakePacket(port, TransmitterFree(port)))
    {
        NS_LOG_DEBUG("Port " << port << " busy (awaiting PhyTxEnd) – deferring to PortTxComplete");
        return;
    }

    // If a dequeue event is already pending for this port, cancel it and
    // reschedule so we always use the tightest eligible time.
    if (P4simIsPending(pstate.pendingEvent))
    {
        NS_LOG_DEBUG("Port " << port
                             << ": cancelling stale pending dequeue event and rescheduling");
        Simulator::Cancel(pstate.pendingEvent);
        pstate.pendingEvent = EventId();
    }

    // GetNextDequeueTime() returns a time at or before now if a packet
    // can leave, a future time if rate-limited, or Time::Max() if empty.
    Time now = SimulationNow();
    Time nextEligible = m_queueScheduler->GetNextDequeueTime(port);

    if (nextEligible == Time::Max())
    {
        // Port queue is empty; nothing to schedule.
        NS_LOG_DEBUG("Port " << port << ": queue empty, not scheduling dequeue");
        return;
    }

    Time delay = (nextEligible > now) ? (nextEligible - now) : Time(0);

    NS_LOG_DEBUG("Port " << port << ": scheduling EventDrivenEgressDequeue in "
                         << delay.GetNanoSeconds() << " ns (at " << (now + delay).GetNanoSeconds()
                         << " ns)");

    pstate.pendingEvent =
        Simulator::Schedule(delay, &P4QueuedCore::EventDrivenEgressDequeue, this, port);
}

void
P4QueuedCore::QueuesChanged(uint32_t port)
{
    // A port without packets has no next one; others may have a pending
    // dequeue at the time the scheduler gave before
    if (m_queueScheduler->GetSize(port) > 0)
    {
        ScheduleEgressIfNeeded(port);
    }
}

void
P4QueuedCore::EventDrivenEgressDequeue(uint32_t port)
{
    NS_LOG_FUNCTION(this << port);

    auto& pstate = m_portTxState[port];
    // Clear the pending event handle – we are now executing it.
    pstate.pendingEvent = EventId();

    if (!PortCanTakePacket(port, TransmitterFree(port)))
    {
        // A frame is still being serialised on this port and its transfer
        // buffer is full. The device calls PortTxComplete() when it is done,
        // which retries the dequeue.
        NS_LOG_DEBUG("Port " << port << " still busy – PortTxComplete will retry");
        return;
    }

    // The queue scheduler picks the next packet of this port that may leave now
    std::unique_ptr<bm::Packet> bm_packet;
    size_t out_port = static_cast<size_t>(port);
    P4DequeueInfo info; // its queue, the packets left there, the output fields

    if (!m_queueScheduler->Dequeue(port, &bm_packet, &info))
    {
        NS_LOG_DEBUG("Port " << port << ": no eligible packet right now (rate-limited)");
        // Reschedule at the exact moment this port's next packet becomes eligible.
        Time now = SimulationNow();
        Time nextEligible = m_queueScheduler->GetNextDequeueTime(port);
        if (nextEligible != Time::Max() && nextEligible > now)
        {
            Time delay = nextEligible - now;
            NS_LOG_DEBUG("Port " << port << ": rescheduling dequeue in " << delay.GetNanoSeconds()
                                 << " ns");
            pstate.pendingEvent =
                Simulator::Schedule(delay, &P4QueuedCore::EventDrivenEgressDequeue, this, port);
        }
        else if (nextEligible != Time::Max() && HasThreadClocks())
        {
            // Another system can lift a rate limit between Dequeue() and
            // GetNextDequeueTime(). It cannot wake this port, so retry now.
            pstate.pendingEvent =
                Simulator::ScheduleNow(&P4QueuedCore::EventDrivenEgressDequeue, this, port);
        }
        return;
    }

    if (m_switchNetDevice && m_switchNetDevice->HasQueueTraceSinks())
    {
        P4QueueTraceInfo dequeued = QueueTraceInfo(port, *bm_packet, GetTimeStamp(), true);
        dequeued.queueDepth = static_cast<uint32_t>(info.depth);
        dequeued.queueId = info.queueId;
        dequeued.portBacklog = static_cast<uint32_t>(m_queueScheduler->GetSize(port));
        m_switchNetDevice->NotifyQueue(P4SwitchNetDevice::QUEUE_DEQUEUE, dequeued);
    }

    ProcessEgress(out_port, std::move(bm_packet), info);
}

void
P4QueuedCore::EgressDone(uint32_t port)
{
    CheckPendingSwap(); // the egress dropped the packet, or it left for ingress
    NoteEgressDrop(port);
    if (m_queueScheduler->GetSize(port) > 0)
    {
        ScheduleEgressIfNeeded(port);
    }
}

void
P4QueuedCore::SendOrBuffer(uint32_t port, TransferFrame&& frame)
{
    std::deque<TransferFrame>& buffer = m_transferBuffers[port];
    buffer.push_back(std::move(frame));
    if (TransmitterFree(port))
    {
        // Only an immediate refusal of the arriving TM frame counts as a drop.
        const bool checkForTmDrop = m_tmPorts && buffer.size() == 1;
        if (!TransmitNext(port) && checkForTmDrop && m_tmPorts->inBuffer.erase(port) > 0)
        {
            m_tmPorts->notify(port, TmTxOutcome::DROPPED);
        }
    }
    // With a transfer buffer, the port can take its next packet while it sends
    ScheduleEgressIfNeeded(port);
    ReleaseTmFrame(port);
}

bool
P4QueuedCore::TransmitNext(uint32_t port)
{
    std::deque<TransferFrame>& buffer = m_transferBuffers[port];
    TransferFrame frame = std::move(buffer.front());
    buffer.pop_front();
    CheckPendingSwap(); // the last buffered frame may leave the switch now

    // Mark the port busy so that any re-entrant Enqueue() correctly sees it as
    // occupied, then transmit. The device calls PortTxComplete() once the
    // channel has serialised the frame.
    auto& pstate = m_portTxState[port];
    pstate.busy = true;
    if (!m_switchNetDevice->SendNs3Packet(frame.packet,
                                          static_cast<int>(port),
                                          frame.protocol,
                                          GetDestination(frame.addressIndex)))
    {
        // Dropped by the device: nothing is on the wire, free the port.
        pstate.txCompleteEvent = Simulator::ScheduleNow(&P4QueuedCore::PortTxComplete, this, port);
        return false;
    }
    return true;
}

void
P4QueuedCore::TransmitFromBuffer(uint32_t port)
{
    m_portTxState[port].bufferEvent = EventId();
    if (GetTransferBufferLength(port) > 0 && TransmitterFree(port))
    {
        TransmitNext(port);
    }
    // The transfer buffer has room again
    ScheduleEgressIfNeeded(port);
    ReleaseTmFrame(port);
}

void
P4QueuedCore::PortTxComplete(uint32_t port)
{
    NS_LOG_FUNCTION(this << port);
    if (m_tmPorts && m_tmPorts->onBridgePort.erase(port) > 0)
    {
        // The bridge port has sent the TM's frame (see TmTransmit()). Notify the
        // TM in an event of its own: the device calls this from its end of
        // transmission, and the TM sends the port's next frame at once.
        m_tmPorts->notify(port, TmTxOutcome::TRANSMITTED);
        return;
    }
    CheckPendingSwap(); // a frame left the port, or the device refused it

    auto& pstate = m_portTxState[port];
    pstate.busy = false;

    if (GetTransferBufferLength(port) > 0)
    {
        // The next frame waits in the transfer buffer: send it in this instant,
        // after the device has finished its end of transmission
        if (!P4simIsPending(pstate.bufferEvent))
        {
            pstate.bufferEvent =
                Simulator::ScheduleNow(&P4QueuedCore::TransmitFromBuffer, this, port);
        }
    }
    else if (m_queueScheduler->GetSize(port) > 0)
    {
        NS_LOG_DEBUG("Port " << port
                             << ": PortTxComplete – queued packets remain in the output queues,"
                                " scheduling next dequeue");
        ScheduleEgressIfNeeded(port);
    }
    else
    {
        NS_LOG_DEBUG("Port " << port << ": PortTxComplete – all queues empty, port idle");
    }
}

void
P4QueuedCore::ReleaseTmFrame(uint32_t port)
{
    if (m_tmPorts && m_tmPorts->inBuffer.count(port) > 0 &&
        PortCanTakePacket(port, TransmitterFree(port)))
    {
        m_tmPorts->inBuffer.erase(port);
        m_tmPorts->notify(port, TmTxOutcome::TRANSMITTED);
    }
}

// Queue commands take the queue index. PSA maps priority p to queue
// nbQueues - 1 - p in EnqueueNow() unless ClassOfServiceQueues is set.

int
P4QueuedCore::SetEgressPriorityQueueDepth(size_t port, size_t priority, const size_t depth_pkts)
{
    return m_queueScheduler->SetCapacity(port, priority, depth_pkts);
}

int
P4QueuedCore::SetEgressQueueDepth(size_t port, const size_t depth_pkts)
{
    return m_queueScheduler->SetPortCapacity(port, depth_pkts);
}

int
P4QueuedCore::SetAllEgressQueueDepths(const size_t depth_pkts)
{
    return m_queueScheduler->SetAllCapacities(depth_pkts);
}

int
P4QueuedCore::SetEgressPriorityQueueRate(size_t port, size_t priority, const uint64_t rate_pps)
{
    return m_queueScheduler->SetRate(port, priority, rate_pps);
}

int
P4QueuedCore::SetEgressQueueRate(size_t port, const uint64_t rate_pps)
{
    return m_queueScheduler->SetPortRate(port, rate_pps);
}

int
P4QueuedCore::SetAllEgressQueueRates(const uint64_t rate_pps)
{
    return m_queueScheduler->SetAllRates(rate_pps);
}

size_t
P4QueuedCore::GetNQueuesPerPort() const
{
    return m_nbQueuesPerPort;
}

size_t
P4QueuedCore::GetEgressPriorityQueueDepth(size_t port, size_t priority) const
{
    return m_queueScheduler->GetCapacity(port, priority);
}

uint64_t
P4QueuedCore::GetEgressPriorityQueueRate(size_t port, size_t priority) const
{
    return m_queueScheduler->GetRate(port, priority);
}

} // namespace ns3
