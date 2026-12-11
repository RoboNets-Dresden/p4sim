// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 TU Dresden. Author: Mingyu Ma <mingyu.ma@tu-dresden.de>

#include "ns3/p4-learning-table.h"

#include "ns3/log.h"
#include "ns3/p4-runtime-api.h"
#include "ns3/p4-switch-core.h"
#include "ns3/p4sim-ns3-compat.h"
#include "ns3/simulator.h"

#include <algorithm>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("P4LearningTable");

P4LearningTable::P4LearningTable(P4SwitchCore& core, const Config& config)
    : m_core(core),
      m_config(config)
{
}

P4LearningTable::~P4LearningTable()
{
    // The switch stopped its Thrift services before: no runtime call runs now
    for (auto& [key, entry] : m_entries)
    {
        Simulator::Cancel(entry.expiry);
    }
    for (EventId& event : m_pending)
    {
        Simulator::Cancel(event);
    }
}

void
P4LearningTable::OnDigest(const P4Digest& digest)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    Sweep();
    if (digest.fields.size() < 2)
    {
        NS_LOG_WARN("Digest " << digest.listName << " has no field for the action; not learned");
        return;
    }
    if (m_config.dataPlane)
    {
        Apply(digest);
        return;
    }
    m_pending.erase(std::remove_if(m_pending.begin(),
                                   m_pending.end(),
                                   [](const EventId& event) { return !P4simIsPending(event); }),
                    m_pending.end());
    m_pending.push_back(
        Simulator::Schedule(m_config.controlPlaneDelay, &P4LearningTable::Apply, this, digest));
}

void
P4LearningTable::Apply(const P4Digest& digest)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    Sweep();
    const std::string& key = digest.fields.front().value;
    std::vector<std::string> params;
    for (size_t i = 1; i < digest.fields.size(); i++)
    {
        params.push_back(digest.fields[i].value);
    }

    auto known = m_entries.find(key);
    if (known != m_entries.end())
    {
        // A known address: refresh its age and, if it moved, its parameters
        if (known->second.params != params)
        {
            if (P4RuntimeApi(m_core).ModifyFlowEntry(m_config.table,
                                                     known->second.handle,
                                                     m_config.action,
                                                     MakeActionData(params)) != 0)
            {
                NS_LOG_WARN("Cannot change the entry of a learned key in " << m_config.table);
            }
            known->second.params = params;
        }
        known->second.lastSeen = Simulator::Now();
        StartAging(key, known->second);
        return;
    }

    if (m_config.capacity > 0 && m_entries.size() >= m_config.capacity && !m_config.evictOldest)
    {
        m_rejected++;
        return;
    }

    // Add first, and make room only for an entry that BMv2 took: a key that the
    // P4 table holds already (the controller or the flow table installed it)
    // gives DUPLICATE_ENTRY and must not cost a learned entry
    Entry entry;
    entry.params = params;
    entry.lastSeen = Simulator::Now();
    bm::MatchErrorCode rc = Add(key, params, &entry.handle);
    if (rc == bm::MatchErrorCode::TABLE_FULL && m_config.evictOldest && !m_entries.empty())
    {
        // The P4 table is full before the target's capacity, or the target
        // gives none: it limits the learning table. (BMv2 reports a duplicate
        // key before a full table.)
        EvictOldest();
        rc = Add(key, params, &entry.handle);
    }
    if (rc != bm::MatchErrorCode::SUCCESS)
    {
        m_rejected++;
        NS_LOG_WARN("Cannot add a learned entry to " << m_config.table << " (BMv2 error "
                                                     << static_cast<int>(rc) << ")");
        return;
    }
    if (m_config.capacity > 0 && m_entries.size() >= m_config.capacity)
    {
        EvictOldest(); // the new key is not in m_entries yet
    }
    StartAging(key, m_entries.emplace(key, entry).first->second);
}

bm::ActionData
P4LearningTable::MakeActionData(const std::vector<std::string>& params)
{
    bm::ActionData data;
    for (const std::string& param : params)
    {
        data.push_back_action_data(param.data(), static_cast<int>(param.size()));
    }
    return data;
}

bm::MatchErrorCode
P4LearningTable::Add(const std::string& key,
                     const std::vector<std::string>& params,
                     bm::entry_handle_t* handle)
{
    std::vector<bm::MatchKeyParam> match = {bm::MatchKeyParam(bm::MatchKeyParam::Type::EXACT, key)};
    return m_core
        .mt_add_entry(0, m_config.table, match, m_config.action, MakeActionData(params), handle);
}

void
P4LearningTable::EvictOldest()
{
    auto oldest = m_entries.begin();
    for (auto it = m_entries.begin(); it != m_entries.end(); ++it)
    {
        if (it->second.lastSeen < oldest->second.lastSeen)
        {
            oldest = it;
        }
    }
    if (oldest != m_entries.end())
    {
        m_evictions++;
        Remove(oldest->first);
    }
}

void
P4LearningTable::Forget()
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    for (auto& [key, entry] : m_entries)
    {
        MarkForgotten(entry);
    }
    Sweep();
}

void
P4LearningTable::OnEntryDeleted(const std::string& table, bm::entry_handle_t handle)
{
    if (table != m_config.table)
    {
        return;
    }
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    for (auto& [key, entry] : m_entries)
    {
        if (entry.handle == handle && !entry.forgotten)
        {
            MarkForgotten(entry);
            Sweep();
            return;
        }
    }
}

void
P4LearningTable::OnTableCleared(const std::string& table)
{
    if (table == m_config.table)
    {
        Forget();
    }
}

std::unique_lock<std::recursive_mutex>
P4LearningTable::LockControlPlane()
{
    return std::unique_lock<std::recursive_mutex>(m_mutex);
}

void
P4LearningTable::MarkForgotten(Entry& entry)
{
    if (!entry.forgotten)
    {
        entry.forgotten = true;
        m_nForgotten++;
    }
}

void
P4LearningTable::Sweep()
{
    if (m_nForgotten == 0 || P4SwitchCore::GetRuntimeCallSwitch() != nullptr)
    {
        return;
    }
    for (auto it = m_entries.begin(); it != m_entries.end();)
    {
        if (it->second.forgotten)
        {
            Simulator::Cancel(it->second.expiry);
            it = m_entries.erase(it);
        }
        else
        {
            ++it;
        }
    }
    m_nForgotten = 0;
}

void
P4LearningTable::StartAging(const std::string& key, Entry& entry)
{
    Simulator::Cancel(entry.expiry);
    if (m_config.lifetime.IsStrictlyPositive())
    {
        entry.expiry = Simulator::Schedule(m_config.lifetime, &P4LearningTable::Age, this, key);
    }
}

void
P4LearningTable::Age(const std::string& key)
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    Sweep();
    auto it = m_entries.find(key);
    if (it != m_entries.end() && Simulator::Now() - it->second.lastSeen >= m_config.lifetime)
    {
        Remove(key);
    }
}

void
P4LearningTable::Remove(const std::string& key)
{
    // Apply() and Age() swept: no entry is marked, which m_nForgotten counts
    NS_ASSERT(m_nForgotten == 0);
    auto it = m_entries.find(key);
    if (it == m_entries.end())
    {
        return;
    }
    Simulator::Cancel(it->second.expiry);
    bm::entry_handle_t handle = it->second.handle;
    // Forget it first: the switch reports the deletion back (OnEntryDeleted())
    m_entries.erase(it);
    if (P4RuntimeApi(m_core).DeleteFlowEntry(m_config.table, handle) != 0)
    {
        NS_LOG_WARN("Cannot remove a learned entry from " << m_config.table);
    }
}

uint32_t
P4LearningTable::GetNEntries() const
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    return static_cast<uint32_t>(m_entries.size()) - m_nForgotten;
}

bool
P4LearningTable::Lookup(const std::string& key, std::vector<std::string>* params) const
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    auto it = m_entries.find(key);
    if (it == m_entries.end() || it->second.forgotten)
    {
        return false;
    }
    *params = it->second.params;
    return true;
}

uint64_t
P4LearningTable::GetNEvictions() const
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    return m_evictions;
}

uint64_t
P4LearningTable::GetNRejected() const
{
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    return m_rejected;
}

} // namespace ns3
