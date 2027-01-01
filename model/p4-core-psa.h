/* Copyright 2013-present Barefoot Networks, Inc.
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
 * Authors: Antonin Bas<antonin@barefootnetworks.com>
 * Modified: Mingyu Ma<mingyu.ma@tu-dresden.de>
 */

#ifndef P4_CORE_PSA_H
#define P4_CORE_PSA_H

#include "ns3/p4-queue.h"
#include "ns3/p4-queued-core.h"

#include <vector>

#define SSWITCH_VIRTUAL_QUEUE_NUM_PSA 8

namespace ns3
{

class P4CorePsa : public P4QueuedCore
{
  public:
    // === Constructor & Destructor ===
    P4CorePsa(
        P4SwitchNetDevice* net_device,
        bool enable_swap,
        uint64_t packet_rate,
        size_t input_buffer_size,
        size_t queue_buffer_size,
        size_t nb_queues_per_port = SSWITCH_VIRTUAL_QUEUE_NUM_PSA); // by default, swapping is off
    ~P4CorePsa();

    enum PktInstanceTypePsa
    {
        PACKET_PATH_NORMAL,
        PACKET_PATH_NORMAL_UNICAST,
        PACKET_PATH_NORMAL_MULTICAST,
        PACKET_PATH_CLONE_I2E,
        PACKET_PATH_CLONE_E2E,
        PACKET_PATH_RESUBMIT,
        PACKET_PATH_RECIRCULATE,
    };

    // === Public Methods ===
    int ReceivePacket(Ptr<Packet> packetIn,
                      int inPort,
                      uint16_t protocol,
                      const Address& destination) override;

    // === override ===

    void start_and_return_() override;

    void HandleIngressPipeline() override;
    size_t GetNInputPackets() const override;
    void EnqueueNow(uint32_t egress_port, std::unique_ptr<bm::Packet>&& packet) override;

    /**
     * @brief Put the copies of \p packet for a multicast group into the egress
     *        queues
     * @param packet the packet
     * @param mgid the multicast group
     * @param path the packet path that the egress sees
     * @param class_of_service the class of service that the egress sees
     * @return the number of copies, 0 for a group that is empty or does not exist
     */
    size_t MultiCastPacket(bm::Packet* packet,
                           unsigned int mgid,
                           PktInstanceTypePsa path,
                           unsigned int class_of_service);

    /**
     * @brief Let the class of service choose the output queue (the
     * ClassOfServiceQueues attribute of P4SwitchNetDevice)
     * @param enable if true, a packet goes to the queue of its
     *        psa_egress_input_metadata.class_of_service (the ingress's class; 0
     *        for a clone), and a class without a queue becomes class 0, as the
     *        PSA specification says, with a warning;
     *        if false (the default), as in psa_switch, all packets of a port
     *        share one queue
     */
    void SetClassOfServiceQueues(bool enable);

  protected:
    /**
     * @brief Add the "psa_switch" Thrift service, which psa_switch_CLI uses for
     * its own commands: mirroring_add, set_queue_depth, get_time_elapsed and the
     * like (defined in p4-core-psa-thrift.cc)
     */
    void AddThriftServices() override;

  private:
    static constexpr uint32_t PSA_PORT_RECIRCULATE = 0xfffffffa;
    size_t m_inputBufferSize;           //!< Capacity of input_buffer (packets)
    bool m_classOfServiceQueues{false}; //!< see SetClassOfServiceQueues()

    /**
     * @brief What the core uses of the loaded program on every packet, found by
     * name once per program (Program()): its parsers, pipelines and deparsers,
     * the PSA metadata fields and the scheduler's fields. A program swap makes
     * the core find them again.
     */
    struct ProgramObjects
    {
        size_t headers{0};                      ///< the headers of the program's PHV (a check)
        bm::Parser* ingressParser{nullptr};     ///< "ingress_parser"
        bm::Pipeline* ingress{nullptr};         ///< "ingress"
        bm::Deparser* ingressDeparser{nullptr}; ///< "ingress_deparser"
        bm::Parser* egressParser{nullptr};      ///< "egress_parser"
        bm::Pipeline* egress{nullptr};          ///< "egress"
        bm::Deparser* egressDeparser{nullptr};  ///< "egress_deparser"
        PhvField igParserPort;                  ///< psa_ingress_parser_input_metadata.ingress_port
        PhvField igParserPath;                  ///< psa_ingress_parser_input_metadata.packet_path
        PhvField igPort;                        ///< psa_ingress_input_metadata.ingress_port
        PhvField igPath;                        ///< psa_ingress_input_metadata.packet_path
        PhvField igTimestamp;                   ///< psa_ingress_input_metadata.ingress_timestamp
        PhvField igParserError;                 ///< psa_ingress_input_metadata.parser_error
        PhvField igOutCos;                      ///< psa_ingress_output_metadata.class_of_service
        PhvField igOutClone;                    ///< psa_ingress_output_metadata.clone
        PhvField igOutSession;                  ///< psa_ingress_output_metadata.clone_session_id
        PhvField igOutDrop;                     ///< psa_ingress_output_metadata.drop
        PhvField igOutResubmit;                 ///< psa_ingress_output_metadata.resubmit
        PhvField igOutGroup;                    ///< psa_ingress_output_metadata.multicast_group
        PhvField igOutPort;                     ///< psa_ingress_output_metadata.egress_port
        PhvField egParserPort;                  ///< psa_egress_parser_input_metadata.egress_port
        PhvField egParserPath;                  ///< psa_egress_parser_input_metadata.packet_path
        PhvField egCos;                         ///< psa_egress_input_metadata.class_of_service
        PhvField egPort;                        ///< psa_egress_input_metadata.egress_port
        PhvField egPath;                        ///< psa_egress_input_metadata.packet_path
        PhvField egInstance;                    ///< psa_egress_input_metadata.instance
        PhvField egTimestamp;                   ///< psa_egress_input_metadata.egress_timestamp
        PhvField egParserError;                 ///< psa_egress_input_metadata.parser_error
        PhvField egOutClone;                    ///< psa_egress_output_metadata.clone
        PhvField egOutSession;                  ///< psa_egress_output_metadata.clone_session_id
        PhvField egOutDrop;                     ///< psa_egress_output_metadata.drop
        PhvField egDeparserPort;                ///< psa_egress_deparser_input_metadata.egress_port
        PhvField priority;                      ///< intrinsic_metadata.priority, if any
        std::vector<PhvField> inputFields;      ///< the scheduler's input fields (m_inputFields)
        std::vector<PhvField> outputFields;     ///< the scheduler's output fields (m_outputFields)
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
    bool AdmitToIngress(std::unique_ptr<bm::Packet>&& packet);

    // Buffers; the output queues are those of the queue scheduler
    // (P4SwitchCore::SetQueueScheduler())
    bm::Queue<std::unique_ptr<bm::Packet>> input_buffer;
    bm::Queue<std::unique_ptr<bm::Packet>> output_buffer;

    void ProcessEgress(size_t outPort,
                       std::unique_ptr<bm::Packet>&& packet,
                       const P4DequeueInfo& info) override;
};

} // namespace ns3

#endif // !P4_CORE_PSA_H