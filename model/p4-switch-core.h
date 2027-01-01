/*
 * Copyright (c) 2025 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

#ifndef P4_SWITCH_CORE_H
#define P4_SWITCH_CORE_H

#include "ns3/event-id.h"
#include "ns3/nstime.h"
#include "ns3/p4-latency-features.h"
#include "ns3/p4-learning-table.h"
#include "ns3/p4-program-core.h"
#include "ns3/p4-queue-scheduler.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/simulator.h"
#include "ns3/target-profile.h"

#include <atomic>
#include <bm/bm_sim/packet.h>
#include <bm/bm_sim/simple_pre_lag.h>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#define SSWITCH_DROP_PORT 511

namespace ns3
{

class P4SwitchNetDevice;

/**
 * @ingroup p4sim
 * @brief The ports, packet pipelines and queues of a target running a P4 program.
 */
class P4SwitchCore : public P4ProgramCore
{
  public:
    /**
     * @brief Construct a new P4SwitchCore object
     * @param netDevice the P4 switch net device
     * @param enableSwap enable swap
     * @param dropPort the drop port (default: SSWITCH_DROP_PORT)
     */
    P4SwitchCore(P4SwitchNetDevice* netDevice,
                 bool enableSwap,
                 uint32_t dropPort = SSWITCH_DROP_PORT);

    ~P4SwitchCore();

    /**
     * @brief Set the drop port (the DropPort attribute of P4SwitchNetDevice),
     *        before InitializeSwitchFromP4Json()
     * @param port the port, SSWITCH_DROP_PORT (511) by default
     *
     * As with simple_switch's --drop-port, mark_to_drop() and drop() of v1model
     * set egress_spec to it, and v1model and the pipeline core drop a packet
     * whose egress_spec is the drop port at the end of the ingress or the
     * egress. InitializeSwitchFromP4Json() ends the simulation if the program's
     * standard_metadata.egress_spec cannot hold it.
     */
    void SetDropPort(uint32_t port);

    /**
     * @brief Get the drop port
     * @return the port set by SetDropPort()
     */
    uint32_t GetDropPort() const;

    /**
     * @brief The drop port of the switch that is loading a P4 program (see
     *        LoadingRandomEngine()); mark_to_drop() and drop() take it from here
     * @return the drop port of that switch; outside a load, SSWITCH_DROP_PORT
     */
    static uint32_t LoadingDropPort();

    /**
     * @brief Set the time a packet spends in the P4 pipeline (the PipelineDelay
     *        attribute of P4SwitchNetDevice)
     * @param delay the delay, not negative; 0 (the default) means none
     *
     * Every packet that the switch puts into its egress queues gets there this
     * much later: packets that leave the ingress, ingress and egress clones, and
     * multicast copies. The pipeline takes the next packet at once, so the delay
     * adds latency but does not lower the throughput. A recirculated packet
     * passes the pipeline again and is delayed again.
     */
    void SetPipelineDelay(Time delay);

    /**
     * @brief Get the time a packet spends in the P4 pipeline
     * @return the delay set by SetPipelineDelay()
     */
    Time GetPipelineDelay() const;

    /**
     * @brief Use a target profile (the TargetProfile attribute of
     *        P4SwitchNetDevice; doc/latency-model.md), before
     *        InitializeSwitchFromP4Json()
     * @param profile the profile; nullptr: none
     *
     * A packet that passes the ingress then reaches the egress queues at its own
     * time, by the profile's latency model, instead of PipelineDelay later; the
     * packets keep their order. With a queue_capacity of 0, an egress port takes
     * a frame only if it has been idle for egress_guard_ns when the frame would
     * start (when it reaches the egress queues); otherwise the frame is dropped
     * on that port. The port is then busy for the frame that the egress sends
     * (see NoteDeparture() and NoteEgressDrop()).
     */
    void SetTargetProfile(std::shared_ptr<const TargetProfile> profile);

    /**
     * @brief Get the target profile
     * @return the profile, or nullptr
     */
    const TargetProfile* GetTargetProfile() const;

    /**
     * @brief The arrival of the frame that the next ReceivePacket() gets
     * @param firstBit when its first bit arrived (the preamble's, on a link with
     *        Ethernet framing)
     * @param lastBit when its last bit arrived
     */
    void NoteArrival(Time firstBit, Time lastBit);

    /**
     * @brief A frame goes out on a port now, after the egress
     *        (P4SwitchNetDevice::SendNs3Packet() calls it for each frame its
     *        port takes). With a queue_capacity of 0, the port is busy for this
     *        frame: its booking (made when the frame reached the egress queues,
     *        for the size it had then) takes the size the egress gave it.
     * @param port the port
     * @param frameBytes the frame, Ethernet header included
     */
    void NoteDeparture(uint32_t port, uint32_t frameBytes);

    /**
     * @brief The egress dropped (or recirculated) the packet that a port
     *        without a queue took last: the port is free again, as before that
     *        packet. A core calls it where its egress drops a packet.
     * @param port the port
     */
    void NoteEgressDrop(uint32_t port);

    /**
     * @brief Get the frames dropped because their egress port was busy
     * @return the frames dropped at ports without a queue (queue_capacity 0)
     */
    uint64_t GetEgressBusyDrops() const;

    /**
     * @brief Learn into a table of the P4 program from its digests (see
     *        P4LearningTable). Call it before the Thrift server starts: a runtime
     *        call reads the learning table from the server's thread.
     * @param config the table and the target's limits
     */
    void SetLearningTable(const P4LearningTable::Config& config);

    /**
     * @brief Get the learning table
     * @return the table, or nullptr if none is set
     */
    P4LearningTable* GetLearningTable() const;

    /**
     * @brief Set the size of each port's transfer buffer (the TransferBufferSize
     *        attribute of P4SwitchNetDevice)
     * @param frames how many frames a port holds after the egress pipeline,
     *        besides the one it is sending; 0 (the default) means none
     *
     * The transfer buffer stands for the hardware port queue after the egress.
     * A port takes its next packet from the egress queues when it is idle or its
     * transfer buffer has room; the packet passes the egress pipeline at once and
     * waits in the transfer buffer, in order, until the port has sent the frames
     * before it. So the backlog of a congested port stays in the egress queues,
     * where the priorities are applied, and a frame in the transfer buffer is not
     * overtaken any more. The transfer buffer never drops. With 0, a port takes
     * its next packet only when it is idle. v1model (with the VOQ traffic
     * manager too, which then hands the port its next frame) and PSA; PNA and
     * the pipeline core have no egress queues and do not use it.
     */
    void SetTransferBufferSize(uint32_t frames);

    /**
     * @brief Get the size of each port's transfer buffer
     * @return the size set by SetTransferBufferSize()
     */
    uint32_t GetTransferBufferSize() const;

    /**
     * @brief Get the number of frames in a port's transfer buffer
     * @param port the port
     * @return the frames that passed the egress pipeline and wait for the port
     */
    uint32_t GetTransferBufferLength(uint32_t port) const;

    /**
     * @brief Load the flow table to the switch
     *
     * With FlowTableLoader Auto (the default), P4FlowTableLoader runs the
     * commands in the process, as the runtime CLI would, and reports the
     * commands that fail as ExecuteCliCommands() does. A file with a command or
     * value that only the CLI handles goes to ExecuteCliCommands() as a whole,
     * with a warning on stderr (once per command). With Cli, it always does.
     * It can also run a file later in the simulation, such as one with
     * set_node_rate, which changes the buckets of a PIFO tree at once.
     *
     * @param flowTablePath the path to the flow table file, empty for none
     * @return 0 if every command ran without an error, 1 otherwise
     */
    int LoadFlowTableToSwitch(const std::string& flowTablePath);

    /**
     * @brief Receive a packet from the network
     * @param packetIn the incoming packet
     * @param inPort the switch port where the packet is received
     * @param protocol the protocol of the packet
     * @param destination the destination address of the packet
     * @return int the status code
     */
    virtual int ReceivePacket(Ptr<Packet> packetIn,
                              int inPort,
                              uint16_t protocol,
                              const Address& destination) = 0;

    /**
     * @brief Convert a bm packet to ns-3 packet
     *
     * @param bmPacket the bm packet
     * @return Ptr<Packet> the ns-3 packetclear
     */
    Ptr<Packet> ConvertToNs3Packet(std::unique_ptr<bm::Packet>&& bmPacket);

    /**
     * @brief Convert a ns-3 packet to bm packet
     *
     * @param nsPacket the ns-3 packet
     * @param inPort the port where the packet is received
     * @return std::unique_ptr<bm::Packet> the bm packet
     */
    std::unique_ptr<bm::Packet> ConvertToBmPacket(Ptr<Packet> nsPacket, int inPort);

    /**
     * @brief The switch whose runtime call this thread runs
     *
     * A runtime call (Thrift: the runtime CLI or a controller) runs in a thread
     * of the switch's Thrift server, outside the simulation. With a simulator that has
     * a clock per thread (HasThreadClocks()), it must not schedule or cancel
     * events, and it reads the time through SimulationNow(). With any other
     * simulator, it must not schedule or cancel events either: they are not
     * safe from another thread. The switch's events, in turn, may run in any
     * thread of a parallel simulator.
     *
     * @return the switch, or nullptr outside a runtime call
     */
    static P4SwitchCore* GetRuntimeCallSwitch();

    /**
     * @brief Reset the target-specific state of the switch
     */
    void reset_target_state_() override;

    /**
     * @brief Swap to the program loaded by load_new_config() (BMv2 runtime API;
     *        also behind the runtime CLI and P4Controller::SwapConfigs())
     *
     * BMv2 swaps only when the switch holds no packet, and its swap_configs()
     * waits for that, which in a simulation would wait forever. So the switch
     * swaps at once if it holds no packet, and otherwise when its last packet
     * has left. Until then the packets in the switch go on with the old program,
     * and the frames that arrive wait; after the swap they enter the pipeline in
     * their order, with the new program. simple_switch also takes no new packet
     * during a swap. A swap asked for in a runtime call, outside the simulation
     * (GetRuntimeCallSwitch()), or in an event of another system that runs in
     * another thread (IsOutsideOwnEvents()), takes place in the simulation, at
     * the next packet event of the switch.
     *
     * @return SUCCESS if the swap is done or waits, otherwise the BMv2 error
     *         (CONFIG_SWAP_DISABLED, NO_ONGOING_SWAP)
     */
    bm::RuntimeInterface::ErrorCode swap_configs() override;

    // === Table entries of the runtime API (runtime CLI, P4RuntimeApi, P4Controller) ===
    // The learning table (SetLearningTable()) follows what the control plane
    // removes from its table, so that it does not keep entries BMv2 no longer has.
    // These three calls hold its lock across BMv2's change, so that the
    // simulation learns nothing in between (P4LearningTable::LockControlPlane()).

    /// @brief Delete an entry (runtime API); the learning table forgets it if it learned it
    bm::MatchErrorCode mt_delete_entry(bm::cxt_id_t cxt_id,
                                       const std::string& table_name,
                                       bm::entry_handle_t handle) override;

    /// @brief Remove all entries of a table (runtime API); the learning table
    ///        of that table forgets its entries
    bm::MatchErrorCode mt_clear_entries(bm::cxt_id_t cxt_id,
                                        const std::string& table_name,
                                        bool reset_default_entry) override;

    /// @brief Reset the state of the switch (runtime API): its tables are empty
    ///        afterwards, so the learning table forgets its entries. The groups of
    ///        action selectors are deleted first, since BMv2 keeps their handles.
    bm::RuntimeInterface::ErrorCode reset_state() override;

    /**
     * @brief Whether a swap waits for the switch to empty (see swap_configs())
     * @return true while it waits
     */
    bool IsSwapPending() const;

    /**
     * @brief Keep a frame that arrives while a swap waits (see swap_configs())
     * @param frame the frame
     * @param inPort the port where it arrived
     * @param protocol its protocol
     * @param destination its destination address
     * @return true if the frame was kept: it enters the pipeline after the swap
     */
    bool HoldDuringSwap(Ptr<Packet> frame,
                        int inPort,
                        uint16_t protocol,
                        const Address& destination);

    /**
     * @brief Configuration for a mirroring session
     * @details The configuration includes the egress port and the multicast group ID. The egress
     * port is the port where the cloned packet is sent to. The multicast group ID is the ID of the
     * multicast group where the cloned packet is sent to.
     */
    struct MirroringSessionConfig
    {
        uint32_t egress_port;
        bool egress_port_valid;
        unsigned int mgid;
        bool mgid_valid;
    };

    /**
     * @brief Add a mirroring session to the switch
     * @param mirrorId the ID of the mirroring session, 0 to 32767
     * @param config the configuration of the mirroring session
     * @return bool true if the mirroring session is added successfully, false otherwise
     */
    bool AddMirroringSession(int mirrorId, const MirroringSessionConfig& config);

    /**
     * @brief Delete a mirroring session from the switch
     * @param mirrorId the ID of the mirroring session
     * @return bool true if the mirroring session is deleted successfully, false otherwise
     */
    bool DeleteMirroringSession(int mirrorId);

    /**
     * @brief Get the configuration of a mirroring session
     * @param mirrorId the ID of the mirroring session, 0 to 32767
     * @param config the configuration of the mirroring session
     * @return bool true if the mirroring session is found, false otherwise
     */
    bool GetMirroringSession(int mirrorId, MirroringSessionConfig* config) const;

    /// \name The output queues of v1model and PSA switches
    /// \{
    /**
     * @brief Replace the output queues by those of \p scheduler (the QueueScheduler
     * attribute of P4SwitchNetDevice), which this function configures with
     * QueueBufferSize and the number of priorities. Call it before the flow table
     * sets queue depths or rates, and before the switch starts. The default is a
     * P4StrictPriorityScheduler. The switch looks up the scheduler's input and
     * output fields (P4QueueScheduler::GetInputFields(), GetOutputFields()) when
     * it starts and after a program swap; it reads the input fields into each
     * packet's P4QueueMetadata, and writes the output fields before the egress.
     * @param scheduler the scheduler
     */
    void SetQueueScheduler(Ptr<P4QueueScheduler> scheduler);

    /// @brief The scheduler of the output queues; none for the PNA NIC, which
    ///        has queues of its own, and the pipeline core, which has none
    Ptr<P4QueueScheduler> GetQueueScheduler() const;

    /// @brief The names in the PHV ("scalars.<struct type>.<field>") of the
    ///        scheduler's input fields, in its order, once the switch has started;
    ///        empty for a field without a name
    const std::vector<std::string>& GetSchedulerInputFields() const;

    /// @brief The names in the PHV of the scheduler's output fields, as
    ///        GetSchedulerInputFields()
    const std::vector<std::string>& GetSchedulerOutputFields() const;
    /// \}

    // Disabling copy and move operations
    P4SwitchCore(const P4SwitchCore&) = delete;
    P4SwitchCore& operator=(const P4SwitchCore&) = delete;
    P4SwitchCore(P4SwitchCore&&) = delete;
    P4SwitchCore&& operator=(P4SwitchCore&&) = delete;

  protected:
    /**
     * @brief Check the queueing metadata
     */
    void CheckQueueingMetadata();

    /**
     * @brief Give the switch output queues: a core with them (v1model, PSA)
     * calls this in its constructor; it sets the default scheduler, a
     * P4StrictPriorityScheduler (see SetQueueScheduler())
     * @param capacity QueueBufferSize: the packets of each queue
     * @param nbQueuesPerPort the priorities of each port
     */
    void InitQueueScheduler(size_t capacity, size_t nbQueuesPerPort);

    /**
     * @brief Look up the scheduler's input and output fields in the loaded
     * program and fix the scheduler; a core with output queues calls it when it
     * starts (TrySwap() again after a swap). Ends the simulation if a field is
     * missing.
     */
    void StartQueueScheduler();

    Ptr<P4QueueScheduler> m_queueScheduler;  ///< the output queues and their scheduler
    std::vector<std::string> m_inputFields;  ///< the scheduler's input fields in the PHV
    std::vector<std::string> m_outputFields; ///< the scheduler's output fields in the PHV

    /**
     * @brief Called after a program swap, before the frames held during the swap
     * enter the new program. Unlike swap_notify_(), which BMv2 calls while it
     * holds its config lock, it may read the new program with get_config(). The
     * default does nothing.
     */
    virtual void ProgramSwapped();

    /**
     * @brief Whether frames that have passed the pipeline wait in queues of the
     * target's own, where they hold no PHV (PNA's output queues). A program swap
     * waits for them too, as for the frames in the transfer buffers; call
     * CheckPendingSwap() when such a frame leaves. The default: none.
     */
    virtual bool HoldsQueuedFrames() const;

    /**
     * @brief Called when the queue scheduler says that the next packet of
     * \p port may leave at another time than it said before, such as after a
     * rate set during the simulation (P4QueueScheduler::SetWakeCallback()). A
     * core with output queues then asks the scheduler again. The default does
     * nothing.
     * @param port the egress port
     */
    virtual void QueuesChanged(uint32_t port);

    /**
     * @brief Ingress processing pipeline
     */
    virtual void HandleIngressPipeline() = 0;

    /**
     * @brief Set the packet rate of the ingress pipeline (SwitchRate)
     * @param pps packets per second; 0 = no limit
     */
    void SetPipelineRate(uint64_t pps);

    /**
     * @brief Let the ingress pipeline take the packets in the input buffer as
     * the pipeline rate allows: at once if the rate is 0 or the pipeline is
     * idle, otherwise when the pipeline is free again. Call it after each push
     * into the input buffer. Without a rate, a packet that a pass puts back
     * into the input buffer (resubmit) enters the ingress once that pass is
     * over: the passes do not nest.
     */
    void StartIngress();

    /**
     * @brief Get the number of packets in the input buffer
     * @return the number of packets; a core that calls StartIngress() must override this
     */
    virtual size_t GetNInputPackets() const
    {
        return 0;
    }

    /// How often a packet and its copies may go back into the pipeline at one
    /// point in time: into the ingress (resubmit, recirculation), or into the
    /// egress queues as an egress clone. Without SwitchRate, a resubmitted pass
    /// takes no simulated time; without PipelineDelay, nor does a recirculated
    /// one, nor an egress clone that the egress drops again before it reaches a
    /// port. A program that does so without end would never let the simulation
    /// go on. See CountReentry().
    static constexpr uint32_t MAX_REENTRIES = 4096;

    /**
     * @brief Count that a packet goes back into the pipeline: into the ingress
     * (resubmit, recirculation), or into the egress queues as an egress clone;
     * call it before it goes back
     * @param packet the packet, or the packet whose egress clones it
     * @return false if the packet and its copies (same packet ID) went back
     *         MAX_REENTRIES times at this point in time: the core drops it, or
     *         makes no clone, with a warning on stderr the first time
     */
    bool CountReentry(const bm::Packet& packet);

    /**
     * @brief Report a packet that the pipeline drops now: one line in the log of
     *        P4SwitchCore (level DEBUG), and the trace PacketDrop of the device if
     *        it has a sink. Each core calls it once for a packet, where it drops it.
     * @param reason why
     * @param packet the packet
     * @param egressPort the port that it was for, if it had one
     */
    void TraceDrop(P4DropReason reason,
                   bm::Packet& packet,
                   uint32_t egressPort = P4DropTraceInfo::NO_PORT);

    /**
     * @brief Put a packet into the egress queues once the pipeline delay is over
     *        (see SetPipelineDelay()); without a delay, at once. Every packet that
     *        goes to the egress queues passes here.
     * @param egress_port the egress port
     * @param packet the packet to enqueue
     */
    void Enqueue(uint32_t egress_port, std::unique_ptr<bm::Packet>&& packet);

    /**
     * @brief Put a packet into the egress queues of the target, now
     * @param egress_port the egress port
     * @param packet the packet to enqueue
     */
    virtual void EnqueueNow(uint32_t egress_port, std::unique_ptr<bm::Packet>&& packet) = 0;

    /**
     * @brief Send a recirculated packet back to the ingress once the pipeline
     *        delay is over, as Enqueue() sends a packet to the egress queues:
     *        for a core whose egress runs before the delay (the pipeline core),
     *        so that a packet is delayed on each of its passes. The packet keeps
     *        its place among the packets in the pipeline; ReenterIngress() takes
     *        it when it leaves: without a delay at once, while the core may
     *        still run the pass that sent it.
     * @param packet the packet, ready for the ingress parser
     */
    void EnqueueRecirculation(std::unique_ptr<bm::Packet>&& packet);

    /**
     * @brief Take a packet that EnqueueRecirculation() sends back to the
     *        ingress; a core that calls EnqueueRecirculation() overrides it
     * @param packet the packet
     */
    virtual void ReenterIngress(std::unique_ptr<bm::Packet>&& packet);

    /**
     * @brief One pass of a packet through the ingress, with a target profile
     *
     * Create it before the ingress parser and call IngressDone() after the
     * ingress control. It collects the headers that the parser extracts and
     * the tables that the control applies (BMv2's pipeline events) and then
     * computes when the packet reaches the egress queues; Enqueue() uses that
     * time for the packet and its copies until the pass ends. Without a target
     * profile it does nothing.
     */
    class IngressPass
    {
      public:
        /**
         * @param core the switch
         * @param packet the packet, before the parser
         * @param parser the name of the ingress parser in the BMv2 JSON
         * @param pipeline the name of the ingress control in the BMv2 JSON
         */
        IngressPass(P4SwitchCore& core,
                    const bm::Packet& packet,
                    const std::string& parser,
                    const std::string& pipeline);
        ~IngressPass();

        /// The ingress control is done: compute when the packet leaves the pipeline
        void IngressDone();

        IngressPass(const IngressPass&) = delete;
        IngressPass& operator=(const IngressPass&) = delete;

      private:
        P4SwitchCore& m_core;                                 ///< the switch
        uint64_t m_packetId;                                  ///< the packet
        uint32_t m_inPort;                                    ///< its ingress port
        uint32_t m_bytes;                                     ///< its size before the parser
        std::string m_parser;                                 ///< the ingress parser
        PacketLatencyFeatures m_features;                     ///< what it did
        std::unique_ptr<LatencyFeatureCollector> m_collector; ///< while it passes
        bool m_previousSet;       ///< the pass that this one interrupts (resubmit)...
        Time m_previousRelease;   ///< ...its release time
        uint32_t m_previousBytes; ///< ...its frame size
    };

    /**
     * @brief Forget the arrival of a packet that the switch dropped before its ingress
     * @param packetId the packet
     */
    void ForgetArrival(uint64_t packetId);

    /**
     * @brief If a swap waits (see swap_configs()), check after the current event
     *        whether the switch still holds a packet, and swap if not. Call it
     *        where a packet may leave the switch: sent, dropped or done.
     */
    void CheckPendingSwap();

    /**
     * @brief Pass on the digest of \p packet: digest() in the ingress chose the
     *        learn list \p listId. Call it at the end of the ingress, where
     *        simple_switch calls learn(). As there, the fields are read now, from
     *        the PHV of the packet. BMv2's learn engine gets the packet (for its
     *        notification socket), and the device the record (see
     *        P4SwitchNetDevice::NotifyDigest()); every call gives one record.
     * @param listId the learn list
     * @param packet the packet
     */
    void Learn(int listId, const bm::Packet& packet);

    /**
     * @brief Retrieves the index of the given destination address.
     *
     * This function checks if the specified destination address already exists
     * in the internal address map. If it exists, the corresponding index is returned.
     * If not, a new index is assigned by adding the address to the destination list,
     * updating the map, and then returning the newly assigned index.
     *
     * @param destination The destination address to look up.
     * @return The index of the destination address in the internal list.
     *
     * @note This function updates the internal address map and destination list
     *       if the address is not found, ensuring a unique index for each address.
     */
    int GetAddressIndex(const Address& destination);

    /**
     * @brief The destination address with an index that GetAddressIndex() gave
     * @param index the index, as the packet registers keep it
     * @return the address; another index aborts in a build with asserts (a
     *         packet copy whose registers were not set, for example)
     */
    const Address& GetDestination(int index) const;

    /// A frame that passed the egress pipeline and waits for its port
    struct TransferFrame
    {
        Ptr<Packet> packet; //!< the frame
        uint16_t protocol;  //!< its protocol
        int addressIndex;   //!< index of its destination address in m_destinationList
    };

    /**
     * @brief Whether a port can take its next packet from the egress queues
     *        (see SetTransferBufferSize())
     * @param port the port
     * @param transmitterFree whether the port could send a frame now
     * @return true if the port is idle with an empty transfer buffer, or its
     *         transfer buffer has room
     */
    bool PortCanTakePacket(uint32_t port, bool transmitterFree) const;

    /// The transfer buffer of each port, oldest frame first (see SetTransferBufferSize())
    std::unordered_map<uint32_t, std::deque<TransferFrame>> m_transferBuffers;

    bool m_enableQueueingMetadata{false};      //!< Enable queueing metadata
    uint32_t m_dropPort;                       //!< Port to drop packets
    std::shared_ptr<bm::McSimplePreLAG> m_pre; //!< Multicast pre-LAG

    std::vector<Address> m_destinationList; //!< The addresses, by index
    /// The index of each address in m_destinationList, by its type, length and
    /// bytes (Address::CopyAllTo()). A std::map<Address, int> was slower: in
    /// ns-3.39, Address::operator< calls GetLength() for each byte.
    std::unordered_map<std::string, int> m_addressMap;

  private:
    /// Put their switch into the mode of a simulator with a clock per thread
    friend class ::P4RuntimeCallTestCase;
    friend class ::P4OtherSystemCallTestCase;
    friend class ::P4OtherSystemMeterTestCase;
    friend class ::P4OtherSystemQueueTestCase;
    friend class ::P4RateChangeRetryTestCase;
    /// Holds the service lock while a write queues and the switch starts stopping
    friend class ::P4ThriftQueuedCallTestCase;
    /// Tells whether a call holds the service lock
    friend class ::P4ThriftLockProbe;
    /// Calls WarnOnce() from several threads
    friend class ::P4WarnOnceThreadsTestCase;

    /// Load the latency model and check the direct meters and drop port.
    void OnProgramLoaded(const std::string& jsonPath) final;

    /// Look up the scheduler's input and output fields in the loaded program;
    /// end the simulation if one is missing
    void ResolveSchedulerFields();

    class MirroringSessions;            //!< Mirroring sessions for clone .etc
    size_t m_nbQueuesPerPort{0};        //!< Priorities per port (InitQueueScheduler())
    size_t m_queueBufferSize{0};        //!< QueueBufferSize: capacity of an output queue
    bool m_queuesStarted{false};        //!< StartQueueScheduler() has run
    std::unique_ptr<MirroringSessions> m_mirroringSessions; //!< Mirroring sessions

    /**
     * @brief Run the ingress pipeline on the next packet of the input buffer,
     * and schedule the one after it one service time (1/SwitchRate) later.
     */
    void ServeIngress();

    Time m_ingressServiceTime; //!< 1/SwitchRate, the pipeline's time per packet; 0 = no limit
    Time m_ingressFreeAt;      //!< when the pipeline can take the next packet
    EventId m_ingressEvent;    //!< the pending ServeIngress()
    bool m_inIngress{false};   //!< StartIngress() runs the ingress, without a rate

    Time m_reentryTime; //!< the point in time of m_reentries
    /// CountReentry(): how often each packet went back into the ingress at
    /// m_reentryTime, by packet ID
    std::unordered_map<uint64_t, uint32_t> m_reentries;

    /**
     * @brief Put the packets whose pipeline delay is over into the egress queues,
     * and schedule this again for the next one.
     */
    void ReleaseFromPipeline();

    /**
     * @brief A packet enters the pipeline: Enqueue() and EnqueueRecirculation()
     * @param egress_port the egress port; unused if \p toIngress
     * @param toIngress true for a packet that goes back to the ingress
     * @param packet the packet
     */
    void EnterPipeline(uint32_t egress_port, bool toIngress, std::unique_ptr<bm::Packet>&& packet);

    /**
     * @brief A packet leaves the pipeline now: back to the ingress if
     *        \p toIngress, else into the egress queues, unless its port has no
     *        queue and is busy (see ReserveEgress())
     * @param egress_port the egress port
     * @param toIngress true for a packet that goes back to the ingress
     * @param frameBytes its size as known now (see PipelinePacket)
     * @param packet the packet
     */
    void LeavePipeline(uint32_t egress_port,
                       bool toIngress,
                       uint32_t frameBytes,
                       std::unique_ptr<bm::Packet>&& packet);

    /// A packet in the pipeline: it waits for the end of its pipeline delay
    struct PipelinePacket
    {
        Time leaves;                        //!< when it reaches the egress queues
        uint32_t egressPort;                //!< its egress port
        bool toIngress;                     //!< it goes back to the ingress instead
        uint32_t frameBytes;                //!< its frame size before the egress
        std::unique_ptr<bm::Packet> packet; //!< the packet
    };

    uint32_t m_transferBufferSize{0};             //!< see SetTransferBufferSize(); 0 = none
    Time m_pipelineDelay;                         //!< see SetPipelineDelay(); 0 = none
    std::deque<PipelinePacket> m_pipelinePackets; //!< the packets in the pipeline, oldest first
    EventId m_pipelineEvent;                      //!< the pending ReleaseFromPipeline()

    /// Whether the switch holds a packet, as BMv2 counts them for a swap, or a frame
    /// in a transfer buffer or in another queue after the pipeline (HoldsQueuedFrames())
    bool HoldsPackets();

    /// Do the waiting swap if the switch holds no packet, then let in the held frames
    void TrySwap();

    /// A frame that arrived while a swap waited
    struct HeldFrame
    {
        Ptr<Packet> frame;   //!< the frame
        int inPort;          //!< the port where it arrived
        uint16_t protocol;   //!< its protocol
        Address destination; //!< its destination address
    };

    std::atomic<bool> m_swapPending{false};     //!< swap_configs() waits for the switch to empty
    std::deque<HeldFrame> m_heldFrames;         //!< frames that arrived while a swap waited
    EventId m_swapEvent;                        //!< the pending TrySwap()

    /// A learn list of the P4 program ("learn_lists" in the BMv2 JSON)
    struct LearnList
    {
        std::string name;                ///< its name
        std::vector<std::string> fields; ///< its fields, "header.field", in their order
    };

    /// Read the learn lists of the P4 program, unless they are read since the last swap
    void ReadLearnLists();

    std::map<int, LearnList> m_learnLists; //!< the learn lists of the P4 program, by ID
    bool m_learnListsRead{false};          //!< m_learnLists holds those of the current program

    /// The latency that the target profile gives a packet, in two parts
    struct ProfileDelay
    {
        Time beforePipeline; //!< from its arrival until the pipeline can take it
        Time inPipeline;     //!< from when the pipeline takes it to the egress queues
    };

    /**
     * @brief The latency that the target profile gives a packet, from its
     *        arrival (cut-through: its first bit; else its last bit) to the
     *        egress queues (see IngressPass). A packet that waits for the
     *        pipeline (SwitchRate) gets inPipeline after the wait.
     * @param inPort its ingress port
     * @param bytes its size
     * @param parser the ingress parser
     * @param features what it did in the ingress
     * @return the latency
     */
    ProfileDelay ProfileLatency(uint32_t inPort,
                                uint32_t bytes,
                                const std::string& parser,
                                const PacketLatencyFeatures& features);

    /**
     * @brief Book an egress port without a queue for a frame, if it is free
     * @param port the port
     * @param start when the frame would start on it
     * @param frameBytes the frame's size before the egress; NoteDeparture()
     *        and NoteEgressDrop() correct the booking after the egress
     * @return false if the port is busy then: the frame is dropped
     */
    bool ReserveEgress(uint32_t port, Time start, uint32_t frameBytes);

    /**
     * @brief The time a frame occupies a port on the wire
     * @param port the port
     * @param frameBytes the frame, Ethernet header included
     * @return its time with what the port's link or device puts around it; 0
     *         for a port without a data rate
     */
    Time GetEgressWireTime(uint32_t port, uint32_t frameBytes) const;

    /// End the simulation if the program's standard_metadata.egress_spec cannot
    /// hold the drop port (see SetDropPort())
    void CheckDropPort();

    /// When a frame arrived
    struct Arrival
    {
        Time firstBit; //!< its first bit
        Time lastBit;  //!< its last bit
    };

    std::shared_ptr<const TargetProfile> m_targetProfile; //!< see SetTargetProfile()
    std::unique_ptr<P4LatencyFeatures> m_programFeatures; //!< of the P4 program, for Model A
    bool m_arrivalNoted{false};                           //!< NoteArrival() was called...
    Arrival m_notedArrival;                               //!< ...with this
    std::unordered_map<uint64_t, Arrival> m_arrivals;     //!< by packet ID, until the ingress
    bool m_passReleaseSet{false}; //!< an IngressPass gave the release time of its packet
    Time m_passRelease;           //!< when the packet of the pass reaches the egress queues
    uint32_t m_passBytes{0};      //!< its size
    std::unordered_map<uint32_t, Time> m_egressFrameEnd; //!< end of the last frame, per port

    /// The frame that a port without a queue took last, until it leaves the egress
    struct EgressBooking
    {
        Time start;     //!< when it reached the egress queues
        bool hadFrame;  //!< the port had a frame before it...
        Time endBefore; //!< ...which ended then
    };

    std::unordered_map<uint32_t, EgressBooking> m_egressBookings; //!< per port
    uint64_t m_egressBusyDrops{0};                                //!< see GetEgressBusyDrops()
    std::unique_ptr<P4LearningTable> m_learningTable;    //!< see SetLearningTable()

    /// @return the lock of the learning table (P4LearningTable::LockControlPlane()),
    ///         or no lock if the switch has none
    std::unique_lock<std::recursive_mutex> LockLearningTable();
};

} // namespace ns3

#endif // P4_SWITCH_CORE_H
