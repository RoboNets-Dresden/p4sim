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

#ifndef P4_CORE_V1MODEL_H
#define P4_CORE_V1MODEL_H

#include "ns3/p4-queue-scheduler.h"
#include "ns3/p4-queue.h"
#include "ns3/p4-queued-core.h"
#include "ns3/p4-traffic-manager.h"

#include <bm/bm_sim/counters.h>
#include <bm/bm_sim/phv.h>
#include <string_view>
#include <unordered_map>
#include <vector>

#define SSWITCH_VIRTUAL_QUEUE_NUM_V1MODEL 8

#undef LOG_INFO
#undef LOG_ERROR
#undef LOG_DEBUG
#undef LOG_WARN
#undef LOG_LOGIC

namespace ns3
{

class P4CoreV1model : public P4QueuedCore
{
  public:
    // === Constructor & Destructor ===
    P4CoreV1model(P4SwitchNetDevice* net_device,
                  bool enable_swap,
                  uint64_t packet_rate,
                  size_t input_buffer_size_low,
                  size_t input_buffer_size_high,
                  size_t queue_buffer_size,
                  size_t nb_queues_per_port = SSWITCH_VIRTUAL_QUEUE_NUM_V1MODEL);
    ~P4CoreV1model();

    /**
     * @brief Packet instance types used to distinguish processing paths.
     */
    enum PktInstanceTypeV1model
    {
        PKT_INSTANCE_TYPE_NORMAL,
        PKT_INSTANCE_TYPE_INGRESS_CLONE,
        PKT_INSTANCE_TYPE_EGRESS_CLONE,
        PKT_INSTANCE_TYPE_COALESCED,
        PKT_INSTANCE_TYPE_RECIRC,
        PKT_INSTANCE_TYPE_REPLICATION,
        PKT_INSTANCE_TYPE_RESUBMIT,
    };

    // === Packet Processing (P4SwitchCore overrides) ===
    int ReceivePacket(Ptr<Packet> packetIn,
                      int inPort,
                      uint16_t protocol,
                      const Address& destination) override;
    void start_and_return_() override;
    void HandleIngressPipeline() override;
    size_t GetNInputPackets() const override;
    void EnqueueNow(uint32_t egress_port, std::unique_ptr<bm::Packet>&& packet) override;

    // === Optional VOQ + fabric Traffic Manager (opt-in, default OFF) ===
    //
    // Additive integration layer.  When disabled (the default), the switch uses
    // the output queues (the queue scheduler + event-driven dequeue) and
    // NONE of the methods below have any effect.  When enabled via
    // SetEnableVoqFabric(true) before the switch starts, packets leaving the
    // ingress pipeline are steered into a P4TrafficManager (VOQ -> priority-first
    // fabric -> strict-priority egress) instead of the output queues.  The
    // output queues are left fully intact for side-by-side comparison / review.

    /**
     * @brief Enable or disable the VOQ + fabric Traffic Manager path.
     *
     * Must be called before start_and_return_() (the TM is constructed there,
     * once the ports/link rate are known).  Default is disabled.
     */
    void SetEnableVoqFabric(bool enable);
    bool GetEnableVoqFabric() const;

    /** @brief The Traffic Manager instance, or nullptr if the VOQ path is off. */
    Ptr<P4TrafficManager> GetTrafficManager() const;

    // === Internal helpers ===

    /**
     * @brief Put the copies of \p packet for a multicast group into the egress
     *        queues
     * @param packet the packet
     * @param mgid the multicast group
     * @return the number of copies, 0 for a group that is empty or does not exist
     */
    size_t MulticastPacket(bm::Packet* packet, unsigned int mgid);
    void CopyFieldList(const std::unique_ptr<bm::Packet>& packet,
                       const std::unique_ptr<bm::Packet>& packetCopy,
                       PktInstanceTypeV1model copyType,
                       int fieldListId);

  protected:
    /**
     * @brief Add the "simple_switch" Thrift service, which simple_switch_CLI uses
     * for its own commands: mirroring_add, set_queue_depth, get_time_elapsed and
     * the like (defined in p4-core-v1model-thrift.cc)
     */
    void AddThriftServices() override;

  private:
    Time m_timeInterval;       ///< Statistics logging interval
    double m_virtualQueueRate; ///< Per-queue rate (pps)

    uint64_t m_startTimestamp; ///< Simulation start timestamp

    std::unique_ptr<InputBuffer> input_buffer;

    /**
     * @brief What the core uses of the loaded program on every packet, found by
     * name once per program (Program()): its parser, pipelines and deparser, and
     * the standard, intrinsic and queueing metadata fields and the scheduler's
     * fields. A program swap makes the core find them again.
     */
    struct ProgramObjects
    {
        size_t headers{0};                  ///< the headers of the program's PHV (a check)
        bm::Parser* parser{nullptr};        ///< "parser"
        bm::Pipeline* ingress{nullptr};     ///< "ingress"
        bm::Pipeline* egress{nullptr};      ///< "egress"
        bm::Deparser* deparser{nullptr};    ///< "deparser"
        PhvField ingressPort;               ///< standard_metadata.ingress_port
        PhvField packetLength;              ///< standard_metadata.packet_length
        PhvField instanceType;              ///< standard_metadata.instance_type
        PhvField egressSpec;                ///< standard_metadata.egress_spec
        PhvField egressPort;                ///< standard_metadata.egress_port
        PhvField parserError;               ///< standard_metadata.parser_error
        PhvField checksumError;             ///< standard_metadata.checksum_error
        PhvField ingressTimestamp;          ///< intrinsic_metadata.ingress_global_timestamp
        PhvField egressTimestamp;           ///< intrinsic_metadata.egress_global_timestamp
        PhvField mcastGrp;                  ///< intrinsic_metadata.mcast_grp
        PhvField priority;                  ///< intrinsic_metadata.priority
        PhvField egressRid;                 ///< intrinsic_metadata.egress_rid
        PhvField lagHash;                   ///< intrinsic_metadata.lag_hash
        PhvField enqTimestamp;              ///< queueing_metadata.enq_timestamp
        PhvField enqQdepth;                 ///< queueing_metadata.enq_qdepth
        PhvField deqTimedelta;              ///< queueing_metadata.deq_timedelta
        PhvField deqQdepth;                 ///< queueing_metadata.deq_qdepth
        PhvField qid;                       ///< queueing_metadata.qid
        std::vector<PhvField> inputFields;  ///< the scheduler's input fields (m_inputFields)
        std::vector<PhvField> outputFields; ///< the scheduler's output fields (m_outputFields)
    };

    ProgramObjects m_program; ///< found for the loaded program, once a packet came

    /**
     * @param phv a PHV of the loaded program
     * @return the program's objects, found with \p phv if they are not yet
     */
    const ProgramObjects& Program(bm::PHV* phv);

    /**
     * @brief Put \p packet into the input buffer and let the ingress pipeline
     * take it as SwitchRate allows (see P4SwitchCore::StartIngress()).
     * @return false if the input buffer is full; the packet is then dropped
     */
    bool AdmitToIngress(InputBuffer::PacketType type, std::unique_ptr<bm::Packet>&& packet);

    void ProcessEgress(size_t outPort,
                       std::unique_ptr<bm::Packet>&& packet,
                       const P4DequeueInfo& info) override;

    // ---- VOQ + fabric Traffic Manager (opt-in) ----

    /// When true, HandleIngressPipeline's Enqueue() steers packets into m_trafficManager
    /// instead of the output queues.  Default false keeps the output queues.
    bool m_enableVoqFabric{false};

    /// The Traffic Manager (VOQ + fabric + egress).  Null unless m_enableVoqFabric.
    Ptr<P4TrafficManager> m_trafficManager;

    /// Steer a post-ingress bm::Packet into the Traffic Manager's VOQ.
    void EnqueueToTrafficManager(uint32_t egress_port, std::unique_ptr<bm::Packet>&& packet);

    /// TransmitCallback target: run egress pipeline + deparse + send for a packet
    /// the Traffic Manager has selected for transmission.
    void TmTransmit(uint32_t outPort, uint8_t priority, std::unique_ptr<TmPayload> payload);

    /// Datapath -> Traffic Manager completion hook.  Scheduled by TmTransmit()
    /// for the moment the output port finishes serialising the current frame;
    /// forwards to P4TrafficManager::NotifyEgressTxComplete() so the TM accounts
    /// for the frame (transmitted, dropped, or recirculated) and serves the next
    /// one.  \p outcome tells the TM what actually happened to the frame.
    void TmNotifyTxDone(uint32_t outPort, TmTxOutcome outcome);

    /// Drop trace of the Traffic Manager: the frame it drops may be the last
    /// one in the switch, so a pending swap may take place now (also for a drop
    /// in a fabric round, an event of the Traffic Manager)
    void TmDropped(uint8_t reason,
                   uint32_t inPort,
                   uint32_t outPort,
                   uint8_t priority,
                   uint32_t sizeBytes);

    /// Schedule a TmNotifyTxDone() for \p outPort after \p delay, recording its
    /// EventId in m_pendingTxDone so the destructor can cancel it before the TM
    /// is disposed (a pending completion must never fire on a torn-down core).
    void ScheduleTmNotifyTxDone(uint32_t outPort, Time delay, TmTxOutcome outcome);

    /// Pending TmNotifyTxDone events, keyed by output port.  At most one frame
    /// is in flight per port in completion-driven egress, so at most one entry
    /// per port.  Cancelled in the destructor before m_trafficManager->Dispose().
    std::unordered_map<uint32_t, EventId> m_pendingTxDone;
}; // class P4CoreV1model

} // namespace ns3

#endif // P4_CORE_V1MODEL_H
