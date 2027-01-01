/*
 * Copyright (c) 2025 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

#define SPDLOG_ACTIVE_LEVEL SPDLOG_LEVEL_OFF

#ifdef Mutex
#undef Mutex
#endif

// Undefine conflicting macro if it exists
#ifdef registry_t
#undef registry_t
#endif

#include <bm/spdlog/spdlog.h>
#undef LOG_INFO
#undef LOG_ERROR
#undef LOG_DEBUG

#include "ns3/log.h"
#include "ns3/p4-switch-core.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/p4sim-ns3-compat.h"
#include "ns3/register-access-v1model.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <json/json.h>
#include <memory>
#include <sstream>
#include <utility>

NS_LOG_COMPONENT_DEFINE("P4SwitchCore");

namespace
{

/**
 * BMv2 swaps the P4 program only when no packet of the switch holds a PHV
 * (bm::SwitchWContexts::do_swap() waits for that), but it has no public way to
 * ask for this count: the PHV source of the switch is a private member. An
 * explicit template instantiation may name a private member (the usual access
 * checking does not apply to it, C++ standard [temp.explicit]), so
 * PhvSourceAccess, instantiated below, defines PhvSource(), which returns a
 * pointer to that member.
 */
using PhvSourceMember = std::unique_ptr<bm::PHVSourceIface> bm::SwitchWContexts::*;

/// Selects PhvSource()
struct PhvSourceTag
{
    friend PhvSourceMember PhvSource(PhvSourceTag);
};

/// Defines PhvSource() to return \p Member
template <PhvSourceMember Member>
struct PhvSourceAccess
{
    friend PhvSourceMember PhvSource(PhvSourceTag)
    {
        return Member;
    }
};

template struct PhvSourceAccess<&bm::SwitchWContexts::phv_source>;

} // namespace

namespace ns3
{

static constexpr uint16_t MAX_MIRROR_SESSION_ID = (1u << 15) - 1;

class P4SwitchCore::MirroringSessions
{
  public:
    bool add_session(int mirror_id, const MirroringSessionConfig& config)
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (0 <= mirror_id && mirror_id <= MAX_MIRROR_SESSION_ID)
        {
            sessions_map[mirror_id] = config;
            NS_LOG_INFO("Session added with mirror_id=" << mirror_id);
            return true;
        }
        else
        {
            NS_LOG_ERROR("mirror_id out of range. No session added.");
            return false;
        }
    }

    bool delete_session(int mirror_id)
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (0 <= mirror_id && mirror_id <= MAX_MIRROR_SESSION_ID)
        {
            bool erased = sessions_map.erase(mirror_id) == 1;
            if (erased)
            {
                NS_LOG_INFO("Session deleted with mirror_id=" << mirror_id);
            }
            else
            {
                NS_LOG_WARN("No session found for mirror_id=" << mirror_id);
            }
            return erased;
        }
        else
        {
            NS_LOG_ERROR("mirror_id out of range. No session deleted.");
            return false;
        }
    }

    bool get_session(int mirror_id, MirroringSessionConfig* config) const
    {
        std::lock_guard<std::mutex> lock(mutex);
        auto it = sessions_map.find(mirror_id);
        if (it == sessions_map.end())
        {
            NS_LOG_WARN("No session found for mirror_id=" << mirror_id);
            return false;
        }
        *config = it->second;
        NS_LOG_INFO("Session retrieved for mirror_id=" << mirror_id);
        return true;
    }

  private:
    mutable std::mutex mutex;
    std::unordered_map<int, MirroringSessionConfig> sessions_map;
};

P4SwitchCore::P4SwitchCore(P4SwitchNetDevice* netDevice, bool enableSwap, uint32_t dropPort)
    : P4ProgramCore(netDevice, enableSwap),
      m_dropPort(dropPort),
      m_pre(new bm::McSimplePreLAG()),
      m_mirroringSessions(new MirroringSessions())
{
    NS_LOG_INFO("Initialized P4 Switch with ID: " << m_p4SwitchId);
}

P4SwitchCore::~P4SwitchCore()
{
    // A pending ServeIngress() must not run on a destroyed core, nor a pending
    // ReleaseFromPipeline() or TrySwap(). The packets still in the pipeline and
    // the frames held for a swap are freed with it.
    Simulator::Cancel(m_ingressEvent);
    Simulator::Cancel(m_pipelineEvent);
    Simulator::Cancel(m_swapEvent);
    // In case P4SwitchNetDevice::DoDispose() did not: no Thrift call may reach
    // this switch any more
    StopThriftServices();
    // A queued packet returns its PHV to this switch when it is freed: free
    // them now, as someone may keep the scheduler (GetQueueScheduler())
    if (m_queueScheduler)
    {
        m_queueScheduler->Dispose();
    }
}

bm::RuntimeInterface::ErrorCode
P4SwitchCore::swap_configs()
{
    {
        // TrySwap must not consume this program between the check and the request.
        auto lock = LockForSystems(m_configMutex);
        if (!m_newConfigLoaded)
        {
            // Swapping is disabled, or no program is loaded: BMv2 returns the error
            return bm::SwitchWContexts::swap_configs();
        }
        m_swapPending = true;
    }
    // A runtime call runs outside the simulation, and with a clock per thread
    // an event of another system in another thread: then the simulation swaps
    // at the next packet event of this switch. Any other caller is an event of
    // the system of this switch, which a parallel simulator may run in any of
    // its threads.
    if (!IsOutsideOwnEvents())
    {
        TrySwap();
    }
    return bm::RuntimeInterface::SUCCESS;
}

std::unique_lock<std::recursive_mutex>
P4SwitchCore::LockLearningTable()
{
    return m_learningTable ? m_learningTable->LockControlPlane()
                           : std::unique_lock<std::recursive_mutex>();
}

bm::MatchErrorCode
P4SwitchCore::mt_delete_entry(bm::cxt_id_t cxt_id,
                              const std::string& table_name,
                              bm::entry_handle_t handle)
{
    std::unique_lock<std::recursive_mutex> learning = LockLearningTable();
    bm::MatchErrorCode rc = bm::SwitchWContexts::mt_delete_entry(cxt_id, table_name, handle);
    if (rc == bm::MatchErrorCode::SUCCESS && cxt_id == 0 && m_learningTable)
    {
        m_learningTable->OnEntryDeleted(table_name, handle);
    }
    return rc;
}

bm::MatchErrorCode
P4SwitchCore::mt_clear_entries(bm::cxt_id_t cxt_id,
                               const std::string& table_name,
                               bool reset_default_entry)
{
    std::unique_lock<std::recursive_mutex> learning = LockLearningTable();
    bm::MatchErrorCode rc =
        bm::SwitchWContexts::mt_clear_entries(cxt_id, table_name, reset_default_entry);
    if (rc == bm::MatchErrorCode::SUCCESS && cxt_id == 0 && m_learningTable)
    {
        m_learningTable->OnTableCleared(table_name);
    }
    return rc;
}

bm::RuntimeInterface::ErrorCode
P4SwitchCore::reset_state()
{
    std::unique_lock<std::recursive_mutex> learning = LockLearningTable();
    bm::RuntimeInterface::ErrorCode rc = ResetProgramState();
    if (m_learningTable)
    {
        m_learningTable->Forget(); // BMv2 emptied every table
    }
    return rc;
}

bool
P4SwitchCore::IsSwapPending() const
{
    return m_swapPending;
}

bool
P4SwitchCore::HoldDuringSwap(Ptr<Packet> frame,
                             int inPort,
                             uint16_t protocol,
                             const Address& destination)
{
    if (!m_swapPending)
    {
        return false;
    }
    m_heldFrames.push_back({frame, inPort, protocol, destination});
    CheckPendingSwap();
    return true;
}

void
P4SwitchCore::CheckPendingSwap()
{
    // After the current event, which may still own the packet that leaves
    if (m_swapPending && !P4simIsPending(m_swapEvent))
    {
        m_swapEvent = Simulator::ScheduleNow(&P4SwitchCore::TrySwap, this);
    }
}

bool
P4SwitchCore::HoldsPackets()
{
    // Frames in a transfer buffer have passed the pipeline and hold no PHV, but
    // they have not left the switch; so have those in PNA's output queues
    for (const auto& kv : m_transferBuffers)
    {
        if (!kv.second.empty())
        {
            return true;
        }
    }
    if (HoldsQueuedFrames())
    {
        return true;
    }
    const std::unique_ptr<bm::PHVSourceIface>& phvSource = this->*PhvSource(PhvSourceTag{});
    for (bm::cxt_id_t cxt = 0; cxt < get_nb_cxts(); cxt++)
    {
        if (phvSource->phvs_in_use(cxt) > 0)
        {
            return true;
        }
    }
    return false;
}

void
P4SwitchCore::TrySwap()
{
    auto lock = LockForSystems(m_configMutex);
    if (!m_swapPending || HoldsPackets())
    {
        return; // CheckPendingSwap() tries again when a packet leaves
    }
    // No packet left: BMv2 swaps at once
    m_swapPending = false;
    m_newConfigLoaded = false;
    bm::RuntimeInterface::ErrorCode rc = bm::SwitchWContexts::swap_configs();
    NS_ABORT_MSG_IF(rc != bm::RuntimeInterface::SUCCESS,
                    "Switch " << m_p4SwitchId << ": the swap failed (BMv2 error " << rc << ")");
    m_learnListsRead = false; // those of the new program
    if (m_learningTable)
    {
        m_learningTable->Forget(); // the tables of the new program are empty
    }
    if (m_programFeatures)
    {
        std::string config = get_config();
        std::string error;
        NS_ABORT_MSG_IF(!m_programFeatures->Load(config, &error),
                        "Switch " << m_p4SwitchId << ": " << error);
    }
    if (m_queueScheduler)
    {
        ResolveSchedulerFields(); // the new program may name them differently
    }
    CheckDirectMeters();
    CheckDropPort();
    ProgramSwapped();
    // A held frame can call the controller and request the next program.
    if (lock.owns_lock())
    {
        lock.unlock();
    }
    NS_LOG_INFO("Switch " << m_p4SwitchId << " swapped its P4 program; " << m_heldFrames.size()
                          << " held frames enter the pipeline");
    std::deque<HeldFrame> held;
    held.swap(m_heldFrames);
    for (HeldFrame& f : held)
    {
        ReceivePacket(f.frame, f.inPort, f.protocol, f.destination);
    }
}

void
P4SwitchCore::Learn(int listId, const bm::Packet& packet)
{
    NS_LOG_FUNCTION(this << listId);
    get_learn_engine()->learn(listId, packet);

    ReadLearnLists();
    auto list = m_learnLists.find(listId);
    if (list == m_learnLists.end())
    {
        NS_LOG_WARN("Switch " << m_p4SwitchId << ": the P4 program has no learn list " << listId);
        return;
    }
    P4Digest digest;
    digest.listId = static_cast<uint32_t>(listId);
    digest.listName = list->second.name;
    const bm::PHV* phv = packet.get_phv();
    for (const std::string& name : list->second.fields)
    {
        const bm::Field& field = phv->get_field(name);
        const bm::ByteContainer& bytes = field.get_bytes();
        digest.fields.push_back({name,
                                 static_cast<uint32_t>(field.get_nbits()),
                                 std::string(bytes.data(), bytes.size())});
    }
    NS_LOG_DEBUG("Switch " << m_p4SwitchId << ": digest " << digest);
    m_switchNetDevice->NotifyDigest(digest);
    if (m_learningTable)
    {
        m_learningTable->OnDigest(digest);
    }
}

void
P4SwitchCore::ReadLearnLists()
{
    if (m_learnListsRead)
    {
        return;
    }
    m_learnListsRead = true;
    m_learnLists.clear();
    Json::Value root;
    Json::CharReaderBuilder reader;
    std::string errors;
    std::istringstream config(get_config());
    if (!Json::parseFromStream(reader, config, &root, &errors))
    {
        // BMv2 has loaded this JSON, so this does not happen
        NS_LOG_WARN("Switch " << m_p4SwitchId << ": cannot read the learn lists: " << errors);
        return;
    }
    for (const Json::Value& jsonList : root["learn_lists"])
    {
        LearnList& list = m_learnLists[jsonList["id"].asInt()];
        list.name = jsonList["name"].asString();
        for (const Json::Value& element : jsonList["elements"])
        {
            // BMv2 accepts only fields (P4Objects::init_learn_lists())
            if (element["type"].asString() == "field")
            {
                list.fields.push_back(element["value"][0].asString() + "." +
                                      element["value"][1].asString());
            }
        }
    }
}

void
P4SwitchCore::SetPipelineRate(uint64_t pps)
{
    m_ingressServiceTime = (pps == 0) ? Time(0) : Seconds(1.0 / static_cast<double>(pps));
}

void
P4SwitchCore::SetPipelineDelay(Time delay)
{
    NS_ABORT_MSG_IF(delay.IsStrictlyNegative(), "The pipeline delay must not be negative");
    m_pipelineDelay = delay;
}

Time
P4SwitchCore::GetPipelineDelay() const
{
    return m_pipelineDelay;
}

void
P4SwitchCore::SetTargetProfile(std::shared_ptr<const TargetProfile> profile)
{
    m_targetProfile = profile;
}

const TargetProfile*
P4SwitchCore::GetTargetProfile() const
{
    return m_targetProfile.get();
}

void
P4SwitchCore::NoteArrival(Time firstBit, Time lastBit)
{
    m_arrivalNoted = true;
    m_notedArrival = {firstBit, lastBit};
}

void
P4SwitchCore::ForgetArrival(uint64_t packetId)
{
    m_arrivals.erase(packetId);
}

uint64_t
P4SwitchCore::GetEgressBusyDrops() const
{
    return m_egressBusyDrops;
}

void
P4SwitchCore::SetLearningTable(const P4LearningTable::Config& config)
{
    m_learningTable = std::make_unique<P4LearningTable>(*this, config);
}

P4LearningTable*
P4SwitchCore::GetLearningTable() const
{
    return m_learningTable.get();
}

void
P4SwitchCore::CheckDropPort()
{
    Json::Value root;
    Json::CharReaderBuilder reader;
    std::string errors;
    std::istringstream config(get_config());
    if (!Json::parseFromStream(reader, config, &root, &errors))
    {
        return; // BMv2 has loaded this JSON, so this does not happen
    }
    // The type of the standard_metadata header (v1model programs; PSA and PNA
    // have none), then the width of its egress_spec
    std::string type;
    for (const Json::Value& header : root["headers"])
    {
        if (header["name"].asString() == "standard_metadata")
        {
            type = header["header_type"].asString();
        }
    }
    for (const Json::Value& headerType : root["header_types"])
    {
        if (type.empty() || headerType["name"].asString() != type)
        {
            continue;
        }
        for (const Json::Value& field : headerType["fields"])
        {
            if (field[0].asString() != "egress_spec" || !field[1].isInt())
            {
                continue;
            }
            const int bits = field[1].asInt();
            NS_ABORT_MSG_IF(bits < 32 && m_dropPort >= (uint64_t{1} << bits),
                            "Switch " << m_p4SwitchId << ": the drop port " << m_dropPort
                                      << " (DropPort) does not fit the program's "
                                         "standard_metadata.egress_spec of "
                                      << bits << " bits");
        }
    }
}

P4SwitchCore::IngressPass::IngressPass(P4SwitchCore& core,
                                       const bm::Packet& packet,
                                       const std::string& parser,
                                       const std::string& pipeline)
    : m_core(core),
      m_packetId(packet.get_packet_id()),
      m_inPort(static_cast<uint32_t>(packet.get_ingress_port())),
      m_bytes(static_cast<uint32_t>(packet.get_data_size())),
      m_parser(parser),
      m_previousSet(core.m_passReleaseSet),
      m_previousRelease(core.m_passRelease),
      m_previousBytes(core.m_passBytes)
{
    core.m_passReleaseSet = false;
    if (core.m_targetProfile &&
        core.m_targetProfile->ingressModel == TargetProfile::IngressModel::FRANCO_LINEAR)
    {
        m_collector = std::make_unique<LatencyFeatureCollector>(&m_features, parser, pipeline);
    }
}

void
P4SwitchCore::IngressPass::IngressDone()
{
    if (m_collector)
    {
        m_collector->Stop();
    }
    if (!m_core.m_targetProfile)
    {
        return;
    }
    // The latency counts from the first bit (cut-through) or the last bit of
    // the frame; a packet that is not a received frame (resubmit,
    // recirculation) enters the pipeline now
    Time now = m_core.SimulationNow();
    Time base = now;
    auto arrival = m_core.m_arrivals.find(m_packetId);
    if (arrival != m_core.m_arrivals.end())
    {
        base = m_core.m_targetProfile->forwardingMode == TargetProfile::ForwardingMode::CUT_THROUGH
                   ? arrival->second.firstBit
                   : arrival->second.lastBit;
        m_core.m_arrivals.erase(arrival);
    }
    // A packet that waited for the pipeline (SwitchRate) takes the time of the
    // pipeline after the wait, as with PipelineDelay
    ProfileDelay delay = m_core.ProfileLatency(m_inPort, m_bytes, m_parser, m_features);
    m_core.m_passRelease = std::max(now, base + delay.beforePipeline) + delay.inPipeline;
    m_core.m_passBytes = m_bytes;
    m_core.m_passReleaseSet = true;
}

P4SwitchCore::IngressPass::~IngressPass()
{
    m_core.m_arrivals.erase(m_packetId);
    m_core.m_passReleaseSet = m_previousSet;
    m_core.m_passRelease = m_previousRelease;
    m_core.m_passBytes = m_previousBytes;
}

P4SwitchCore::ProfileDelay
P4SwitchCore::ProfileLatency(uint32_t inPort,
                             uint32_t bytes,
                             const std::string& parser,
                             const PacketLatencyFeatures& features)
{
    const TargetProfile& profile = *m_targetProfile;
    if (profile.ingressModel == TargetProfile::IngressModel::FIXED)
    {
        // Cut-through: the fixed latency counts from the first bit, while the
        // frame is still arriving (and the switch has no input buffer);
        // store-and-forward: from when the pipeline takes the frame
        if (profile.forwardingMode == TargetProfile::ForwardingMode::CUT_THROUGH)
        {
            return {profile.fixedLatency, Time(0)};
        }
        return {Time(0), profile.fixedLatency};
    }

    // Model A for the ingress pipeline. Its baseline contains the first parse
    // state (Ethernet); the other states and the tables that matched add to it.
    std::vector<uint32_t> states =
        m_programFeatures->GetStateBytes(parser, features.extractedHeaders);
    if (states.empty())
    {
        WarnOnce("Model A: the ingress parser extracted no header; the baseline counts one");
    }
    else
    {
        states.erase(states.begin());
    }
    std::vector<std::string> unknown;
    std::vector<LatencyTableFeature> tables =
        m_programFeatures->GetTableFeatures(features.hitTables, &unknown);
    for (const std::string& name : unknown)
    {
        WarnOnce("Model A: the program has no table " + name);
    }
    for (const std::string& name : features.missedTables)
    {
        const LatencyTableFeature* table = m_programFeatures->FindTable(name);
        if (table && table->keyCount == 0)
        {
            continue; // no lookup (see GetTableFeatures())
        }
        // Franco et al. fitted the control term on tables that matched
        WarnOnce("Model A counts the tables that matched; " + name +
                 " was applied without a match and adds nothing");
    }
    double portSpeedBps =
        static_cast<double>(m_switchNetDevice->GetPortDataRate(inPort).GetBitRate());
    IngressLatencyEstimate ingress =
        profile.TofinoIngressLatencyNs(bytes, portSpeedBps, states, tables);
    for (const std::string& warning : ingress.warnings)
    {
        WarnOnce(warning);
    }

    // Model B before and after it: the MAC receive delay, before the pipeline,
    // and the egress up to the start of serialization. The egress delay is
    // fixed, so it can be added before the traffic manager: the frames start
    // on the wire at the same times (doc/latency-model.md).
    double beforeNs = 0;
    double inNs = ingress.TotalNs();
    for (const TargetProfile::MeasuredDelay* delay : {&profile.macRxDelay, &profile.egressDelay})
    {
        if (!delay->given)
        {
            continue;
        }
        (delay == &profile.macRxDelay ? beforeNs : inNs) += delay->meanNs;
        if (delay->lineRateBps > 0 && delay->lineRateBps != portSpeedBps)
        {
            WarnOnce("Model B: " + delay->source + " was measured at another port speed");
        }
    }
    return {Time::FromDouble(beforeNs, Time::NS), Time::FromDouble(inNs, Time::NS)};
}

Time
P4SwitchCore::GetEgressWireTime(uint32_t port, uint32_t frameBytes) const
{
    DataRate rate = m_switchNetDevice->GetPortDataRate(port);
    if (rate.GetBitRate() == 0)
    {
        return Time(0);
    }
    // The frame occupies the port from its first to its last bit on the wire,
    // with what the port's link or device puts around it
    return rate.CalculateBytesTxTime(m_switchNetDevice->GetPortWireBytes(port, frameBytes));
}

bool
P4SwitchCore::ReserveEgress(uint32_t port, Time start, uint32_t frameBytes)
{
    const TargetProfile& profile = *m_targetProfile;
    DataRate rate = m_switchNetDevice->GetPortDataRate(port);
    if (rate.GetBitRate() == 0)
    {
        return true; // not a port of this switch: the device drops the frame
    }
    // After its previous frame, the port needs to be idle for the guard time,
    // at least the gap, and at least as long as its channel stays busy with
    // that frame (CSMA)
    Time idle = std::max({profile.egressGuard,
                          rate.CalculateBytesTxTime(profile.ipgBytes),
                          m_switchNetDevice->GetPortChannelHold(port)});
    auto previous = m_egressFrameEnd.find(port);
    const bool hadFrame = previous != m_egressFrameEnd.end();
    if (hadFrame && start < previous->second + idle)
    {
        m_egressBusyDrops++;
        return false;
    }
    m_egressBookings[port] = {start, hadFrame, hadFrame ? previous->second : Time(0)};
    m_egressFrameEnd[port] = start + GetEgressWireTime(port, frameBytes);
    return true;
}

void
P4SwitchCore::NoteDeparture(uint32_t port, uint32_t frameBytes)
{
    if (!m_targetProfile || m_targetProfile->queueCapacity != 0 ||
        m_switchNetDevice->GetPortDataRate(port).GetBitRate() == 0)
    {
        return;
    }
    // The frame on the wire sets when the port is free again, whatever size it
    // had when the port was booked: the egress may have added or removed headers
    m_egressFrameEnd[port] = SimulationNow() + GetEgressWireTime(port, frameBytes);
    m_egressBookings.erase(port);
}

void
P4SwitchCore::NoteEgressDrop(uint32_t port)
{
    // The egress runs on a packet when it reaches the egress queues, where its
    // port was booked; a packet that waited there (its port was busy in the
    // device for longer than booked) may not be the one booked last, and keeps
    // the booking
    auto booking = m_egressBookings.find(port);
    if (booking == m_egressBookings.end() || booking->second.start != SimulationNow())
    {
        return;
    }
    if (booking->second.hadFrame)
    {
        m_egressFrameEnd[port] = booking->second.endBefore;
    }
    else
    {
        m_egressFrameEnd.erase(port);
    }
    m_egressBookings.erase(booking);
}

void
P4SwitchCore::SetTransferBufferSize(uint32_t frames)
{
    m_transferBufferSize = frames;
}

uint32_t
P4SwitchCore::GetTransferBufferSize() const
{
    return m_transferBufferSize;
}

uint32_t
P4SwitchCore::GetTransferBufferLength(uint32_t port) const
{
    auto it = m_transferBuffers.find(port);
    return it == m_transferBuffers.end() ? 0 : static_cast<uint32_t>(it->second.size());
}

bool
P4SwitchCore::PortCanTakePacket(uint32_t port, bool transmitterFree) const
{
    uint32_t waiting = GetTransferBufferLength(port);
    return (transmitterFree && waiting == 0) || waiting < m_transferBufferSize;
}

void
P4SwitchCore::Enqueue(uint32_t egress_port, std::unique_ptr<bm::Packet>&& packet)
{
    EnterPipeline(egress_port, false, std::move(packet));
}

void
P4SwitchCore::EnqueueRecirculation(std::unique_ptr<bm::Packet>&& packet)
{
    EnterPipeline(0, true, std::move(packet));
}

void
P4SwitchCore::ReenterIngress(std::unique_ptr<bm::Packet>&& packet)
{
    NS_FATAL_ERROR("Switch " << m_p4SwitchId
                             << ": this core does not take packets back into its ingress");
}

void
P4SwitchCore::EnterPipeline(uint32_t egress_port,
                            bool toIngress,
                            std::unique_ptr<bm::Packet>&& packet)
{
    CheckPendingSwap(); // a full egress queue, or a busy port without one, drops the packet
    Time now = SimulationNow();
    // The packet of an ingress pass leaves at the time the target profile
    // gives it (IngressPass); other packets PipelineDelay later
    Time leaves = m_passReleaseSet ? std::max(m_passRelease, now) : now + m_pipelineDelay;
    // The pipeline keeps the order of its packets: none overtakes another
    if (!m_pipelinePackets.empty())
    {
        leaves = std::max(leaves, m_pipelinePackets.back().leaves);
    }
    // Its frame size as far as known before the egress: the frame received,
    // for the packet of an ingress pass
    const uint32_t frameBytes =
        m_passReleaseSet ? m_passBytes : static_cast<uint32_t>(packet->get_data_size());
    if (leaves == now && m_pipelinePackets.empty())
    {
        LeavePipeline(egress_port, toIngress, frameBytes, std::move(packet));
        return;
    }
    m_pipelinePackets.push_back({leaves, egress_port, toIngress, frameBytes, std::move(packet)});
    if (!P4simIsPending(m_pipelineEvent))
    {
        m_pipelineEvent = Simulator::Schedule(m_pipelinePackets.front().leaves - now,
                                              &P4SwitchCore::ReleaseFromPipeline,
                                              this);
    }
}

void
P4SwitchCore::ReleaseFromPipeline()
{
    CheckPendingSwap(); // a full egress queue drops the packet
    Time now = SimulationNow();
    while (!m_pipelinePackets.empty() && m_pipelinePackets.front().leaves <= now)
    {
        PipelinePacket next = std::move(m_pipelinePackets.front());
        m_pipelinePackets.pop_front();
        LeavePipeline(next.egressPort, next.toIngress, next.frameBytes, std::move(next.packet));
    }
    // EnqueueNow() or ReenterIngress() may have scheduled this again, for a new
    // packet (an egress clone, a recirculated packet's next pass): replace that
    // event with one for the oldest packet.
    Simulator::Cancel(m_pipelineEvent);
    if (!m_pipelinePackets.empty())
    {
        m_pipelineEvent = Simulator::Schedule(m_pipelinePackets.front().leaves - now,
                                              &P4SwitchCore::ReleaseFromPipeline,
                                              this);
    }
}

void
P4SwitchCore::LeavePipeline(uint32_t egress_port,
                            bool toIngress,
                            uint32_t frameBytes,
                            std::unique_ptr<bm::Packet>&& packet)
{
    if (toIngress)
    {
        ReenterIngress(std::move(packet));
        return;
    }
    // A port without a queue takes the frame only if it is free now, when the
    // frame would start on it. This is decided now, not when the packet
    // entered the pipeline: the frames before it on that port have passed the
    // egress by now, and they keep the port busy for their size after it.
    if (m_targetProfile && m_targetProfile->queueCapacity == 0 &&
        !ReserveEgress(egress_port, SimulationNow(), frameBytes))
    {
        NS_LOG_DEBUG("Switch " << m_p4SwitchId << ": egress port " << egress_port
                               << " busy, frame dropped");
        TraceDrop(P4DropReason::PORT_BUSY, *packet, egress_port);
        return;
    }
    EnqueueNow(egress_port, std::move(packet));
}

void
P4SwitchCore::StartIngress()
{
    CheckPendingSwap(); // the ingress may drop the packet
    if (m_ingressServiceTime.IsZero())
    {
        // No rate limit: the pipeline takes the packet at once. A packet that
        // the running pass puts back (resubmit) waits until that pass is over,
        // and the loop below takes it: the stack does not grow with each pass.
        if (m_inIngress)
        {
            return;
        }
        m_inIngress = true;
        while (GetNInputPackets() > 0)
        {
            HandleIngressPipeline();
        }
        m_inIngress = false;
        return;
    }
    if (P4simIsPending(m_ingressEvent))
    {
        return; // the pending ServeIngress() takes it
    }
    // An idle pipeline takes the packet at once, a busy one when it is free
    Time now = SimulationNow();
    if (now >= m_ingressFreeAt)
    {
        ServeIngress();
    }
    else
    {
        m_ingressEvent =
            Simulator::Schedule(m_ingressFreeAt - now, &P4SwitchCore::ServeIngress, this);
    }
}

void
P4SwitchCore::ServeIngress()
{
    CheckPendingSwap(); // the ingress may drop the packet
    if (GetNInputPackets() == 0)
    {
        return;
    }
    // The pipeline is busy with this packet for one service time
    m_ingressFreeAt = SimulationNow() + m_ingressServiceTime;
    HandleIngressPipeline();
    if (GetNInputPackets() > 0 && !P4simIsPending(m_ingressEvent))
    {
        m_ingressEvent =
            Simulator::Schedule(m_ingressServiceTime, &P4SwitchCore::ServeIngress, this);
    }
}

bool
P4SwitchCore::CountReentry(const bm::Packet& packet)
{
    // Only the passes at one point in time count: a loop in which time goes on
    // (SwitchRate, PipelineDelay, a busy port) does not stop the simulation
    Time now = SimulationNow();
    if (now != m_reentryTime)
    {
        m_reentries.clear();
        m_reentryTime = now;
    }
    if (++m_reentries[packet.get_packet_id()] <= MAX_REENTRIES)
    {
        return true;
    }
    NS_LOG_DEBUG("Switch " << m_p4SwitchId << ": packet " << packet.get_packet_id()
                           << " went back into the pipeline " << MAX_REENTRIES
                           << " times at this point in time: dropped");
    WarnOnce("a packet and its copies went back into the pipeline (resubmit, recirculation, "
             "egress clone) " +
             std::to_string(MAX_REENTRIES) +
             " times at one point in time; further copies are dropped. Does the program "
             "pass packets on without end? SwitchRate (resubmit) or PipelineDelay "
             "(recirculation, egress clone) lets each pass take time, without this limit.");
    return false;
}

void
P4SwitchCore::TraceDrop(P4DropReason reason, bm::Packet& packet, uint32_t egressPort)
{
    NS_LOG_DEBUG("Switch " << m_p4SwitchId << ": packet " << packet.get_packet_id() << "."
                           << packet.get_copy_id() << " from port " << packet.get_ingress_port()
                           << (egressPort == P4DropTraceInfo::NO_PORT
                                   ? std::string()
                                   : " for port " + std::to_string(egressPort))
                           << " dropped: " << P4DropReasonToString(reason));
    if (!m_switchNetDevice || !m_switchNetDevice->HasPacketDropSinks())
    {
        return;
    }
    P4DropTraceInfo info;
    info.reason = reason;
    info.ingressPort = static_cast<uint32_t>(packet.get_ingress_port());
    info.egressPort = egressPort;
    info.bytes = static_cast<uint32_t>(packet.get_register(RegisterAccess::PACKET_LENGTH_REG_IDX));
    info.packetId = packet.get_packet_id();
    info.copyId = packet.get_copy_id();
    m_switchNetDevice->NotifyPacketDrop(info);
}

void
P4SwitchCore::OnProgramLoaded(const std::string& jsonPath)
{
    if (m_targetProfile &&
        m_targetProfile->ingressModel == TargetProfile::IngressModel::FRANCO_LINEAR)
    {
        NS_ABORT_MSG_IF(!LatencyFeatureCollector::EventsAvailable(),
                        "Switch " << m_p4SwitchId << ": the target profile "
                                  << m_targetProfile->name
                                  << " needs BMv2's pipeline events; this BMv2 was built "
                                     "without its event logger (--disable-elogger)");
        // Now, before the packets: a parallel simulator runs the packets of the
        // switches in several threads, which all read BMv2's list of observers
        LatencyFeatureCollector::RegisterObserver();
        m_programFeatures = std::make_unique<P4LatencyFeatures>();
        std::string error;
        NS_ABORT_MSG_IF(!m_programFeatures->LoadFile(jsonPath, &error),
                        "Switch " << m_p4SwitchId << ": " << error);
    }
    CheckDirectMeters();
    CheckDropPort();
}

void
P4SwitchCore::SetDropPort(uint32_t port)
{
    m_dropPort = port;
}

uint32_t
P4SwitchCore::GetDropPort() const
{
    return m_dropPort;
}

uint32_t
P4SwitchCore::LoadingDropPort()
{
    auto* core = dynamic_cast<P4SwitchCore*>(GetLoadingProgram());
    return core ? core->m_dropPort : SSWITCH_DROP_PORT;
}

P4SwitchCore*
P4SwitchCore::GetRuntimeCallSwitch()
{
    return dynamic_cast<P4SwitchCore*>(GetRuntimeCallProgram());
}

int
P4SwitchCore::LoadFlowTableToSwitch(const std::string& flowTablePath)
{
    return LoadFlowTable(*this, flowTablePath);
}

Ptr<Packet>
P4SwitchCore::ConvertToNs3Packet(std::unique_ptr<bm::Packet>&& bm_packet)
{
    CheckPendingSwap(); // the caller frees the packet once it is sent
    return MakeNs3Packet(std::move(bm_packet));
}

std::unique_ptr<bm::Packet>
P4SwitchCore::ConvertToBmPacket(Ptr<Packet> nsPacket, int inPort)
{
    return MakeBmPacket(nsPacket, inPort, [this](uint64_t packetId) {
        if (m_arrivalNoted && m_targetProfile)
        {
            m_arrivals[packetId] = m_notedArrival;
        }
        m_arrivalNoted = false;
    });
}

int
P4SwitchCore::GetAddressIndex(const Address& destination)
{
    // Addresses with the same type, length and bytes (Address::CopyAllTo()) share
    // an index
    uint8_t bytes[Address::MAX_SIZE + 2];
    uint32_t size = destination.CopyAllTo(bytes, sizeof(bytes));
    auto [it, added] =
        m_addressMap.try_emplace(std::string(reinterpret_cast<const char*>(bytes), size),
                                 static_cast<int>(m_destinationList.size()));
    if (added)
    {
        m_destinationList.push_back(destination);
    }
    return it->second;
}

const Address&
P4SwitchCore::GetDestination(int index) const
{
    NS_ASSERT_MSG(index >= 0 && static_cast<size_t>(index) < m_destinationList.size(),
                  "Switch " << m_p4SwitchId << ": no destination address " << index
                            << " (a packet copy whose registers were not set?)");
    return m_destinationList[index];
}

void
P4SwitchCore::ProgramSwapped()
{
}

bool
P4SwitchCore::HoldsQueuedFrames() const
{
    return false;
}

void
P4SwitchCore::QueuesChanged(uint32_t /* port */)
{
}

void
P4SwitchCore::reset_target_state_()
{
    NS_LOG_DEBUG("Resetting simple_switch target-specific state");
    get_component<bm::McSimplePreLAG>()->reset_state();
}

bool
P4SwitchCore::AddMirroringSession(int mirror_id, const MirroringSessionConfig& config)
{
    return m_mirroringSessions->add_session(mirror_id, config);
}

bool
P4SwitchCore::DeleteMirroringSession(int mirror_id)
{
    return m_mirroringSessions->delete_session(mirror_id);
}

bool
P4SwitchCore::GetMirroringSession(int mirror_id, MirroringSessionConfig* config) const
{
    return m_mirroringSessions->get_session(mirror_id, config);
}

void
P4SwitchCore::CheckQueueingMetadata()
{
    // TODO(antonin): add qid in required fields
    bool enq_timestamp_e = field_exists("queueing_metadata", "enq_timestamp");
    bool enq_qdepth_e = field_exists("queueing_metadata", "enq_qdepth");
    bool deq_timedelta_e = field_exists("queueing_metadata", "deq_timedelta");
    bool deq_qdepth_e = field_exists("queueing_metadata", "deq_qdepth");
    if (enq_timestamp_e || enq_qdepth_e || deq_timedelta_e || deq_qdepth_e)
    {
        if (enq_timestamp_e && enq_qdepth_e && deq_timedelta_e && deq_qdepth_e)
        {
            m_enableQueueingMetadata = true;
            return;
        }
        else
        {
            NS_LOG_WARN("Switch ID: "
                        << m_p4SwitchId
                        << " Your JSON input defines some but not all queueing metadata fields");
        }
    }
    else
    {
        NS_LOG_WARN(
            "Switch ID: " << m_p4SwitchId
                          << " Your JSON input does not define any queueing metadata fields");
    }
    m_enableQueueingMetadata = false;
}

void
P4SwitchCore::InitQueueScheduler(size_t capacity, size_t nbQueuesPerPort)
{
    m_queueBufferSize = capacity;
    m_nbQueuesPerPort = nbQueuesPerPort;
    // The output queues of BMv2's simple_switch and psa_switch until
    // SetQueueScheduler() replaces them
    SetQueueScheduler(CreateObject<P4StrictPriorityScheduler>());
}

void
P4SwitchCore::StartQueueScheduler()
{
    ResolveSchedulerFields();
    m_queuesStarted = true;
}

void
P4SwitchCore::SetQueueScheduler(Ptr<P4QueueScheduler> scheduler)
{
    NS_LOG_FUNCTION(this << scheduler);
    NS_ABORT_MSG_IF(!scheduler, "Switch ID " << m_p4SwitchId << ": no queue scheduler");
    NS_ABORT_MSG_IF(m_nbQueuesPerPort == 0,
                    "Switch ID " << m_p4SwitchId << ": this switch has no output queues");
    NS_ABORT_MSG_IF(m_queuesStarted,
                    "Switch ID " << m_p4SwitchId
                                 << ": SetQueueScheduler() after the switch has started");
    // With a single clock the queues keep reading Simulator::Now() directly.
    scheduler->m_clock = HasThreadClocks() ? this : nullptr;
    scheduler->Configure(m_p4SwitchId, m_queueBufferSize, m_nbQueuesPerPort);
    scheduler->SetWakeCallback(MakeCallback(&P4SwitchCore::QueuesChanged, this));
    if (m_queueScheduler && m_queueScheduler != scheduler)
    {
        m_queueScheduler->Dispose(); // so it no longer calls this switch
    }
    m_queueScheduler = scheduler;
}

Ptr<P4QueueScheduler>
P4SwitchCore::GetQueueScheduler() const
{
    return m_queueScheduler;
}

const std::vector<std::string>&
P4SwitchCore::GetSchedulerInputFields() const
{
    return m_inputFields;
}

const std::vector<std::string>&
P4SwitchCore::GetSchedulerOutputFields() const
{
    return m_outputFields;
}

void
P4SwitchCore::ResolveSchedulerFields()
{
    const std::string scheduler = m_queueScheduler->GetInstanceTypeId().GetName();
    std::string config; // the program's JSON, read once a field needs it
    auto resolve = [&](const std::vector<P4SchedulerField>& fields,
                       const std::string& kind,
                       std::vector<std::string>* resolved) {
        NS_ABORT_MSG_IF(fields.size() > P4QueueMetadata::MAX_FIELDS,
                        "Switch ID " << m_p4SwitchId << ": " << scheduler << " names "
                                     << fields.size() << " " << kind << " fields, at most "
                                     << P4QueueMetadata::MAX_FIELDS);
        resolved->assign(fields.size(), "");
        for (size_t i = 0; i < fields.size(); i++)
        {
            if (fields[i].name.empty())
            {
                continue;
            }
            if (config.empty())
            {
                config = get_config();
            }
            std::string error =
                FindMetadataField(config, fields[i].name, fields[i].attribute, &(*resolved)[i]);
            NS_ABORT_MSG_IF(!error.empty(),
                            "Switch ID " << m_p4SwitchId << ": " << scheduler << ": " << error);
            NS_LOG_INFO("Switch ID " << m_p4SwitchId << ": " << kind << " field "
                                     << fields[i].attribute << " is " << (*resolved)[i]);
        }
    };
    resolve(m_queueScheduler->GetInputFields(), "input", &m_inputFields);
    resolve(m_queueScheduler->GetOutputFields(), "output", &m_outputFields);
}

} // namespace ns3