/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

#ifndef P4_FLOW_TABLE_LOADER_H
#define P4_FLOW_TABLE_LOADER_H

#include <bm/bm_sim/match_units.h>
#include <bm/bm_sim/meters.h>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#undef LOG_INFO
#undef LOG_ERROR
#undef LOG_DEBUG
#undef LOG_WARN
#undef LOG_LOGIC

namespace ns3
{

class P4SwitchCore;

/**
 * @ingroup p4sim
 * @brief Runs the commands of a flow-table file (the FlowTablePath attribute)
 * in the process, as the runtime CLI of the switch would.
 *
 * The runtime CLIs of BMv2 1.15.9 (simple_switch_CLI for v1model and the
 * pipeline core, psa_switch_CLI for PSA, bm_CLI for PNA) are Python programs
 * that talk to the switch over Thrift. The loader reads the commands the same
 * way: the names of tables, actions, meters, counters and registers, also
 * their unique suffixes, from the switch's P4 program; the values as the CLI's
 * parse_param() does (decimal, 0x hex, IPv4, IPv6 and MAC addresses by field
 * width; lpm value/length, ternary value&&&mask, range lo->hi, the priority
 * of ternary and range tables). It then makes the BMv2 calls that the CLI's
 * Thrift calls make, in the same order, so handles (table entries, members and
 * groups of action profiles, multicast nodes) get the same numbers. A command
 * that the CLI rejects gets the CLI's message.
 *
 * Commands:
 * - tables: table_add, table_set_default, table_set_timeout, table_modify,
 *   table_delete, table_clear, table_reset_default;
 * - action profiles and selectors: act_prof_create_member,
 *   act_prof_modify_member, act_prof_delete_member, act_prof_create_group,
 *   act_prof_delete_group, act_prof_add_member_to_group,
 *   act_prof_remove_member_from_group;
 * - their deprecated forms, which name an indirect table instead of its
 *   action profile: table_indirect_create_member, table_indirect_modify_member,
 *   table_indirect_delete_member, table_indirect_create_group,
 *   table_indirect_delete_group, table_indirect_add_member_to_group,
 *   table_indirect_remove_member_from_group;
 * - indirect tables: table_indirect_add, table_indirect_add_with_group,
 *   table_indirect_delete, table_indirect_set_default,
 *   table_indirect_set_default_with_group, table_indirect_reset_default;
 * - meters, counters and registers: meter_set_rates, meter_array_set_rates,
 *   counter_write, counter_reset, register_write, register_reset;
 * - parser value sets: pvs_add, pvs_remove, pvs_clear; custom CRCs:
 *   set_crc16_parameters, set_crc32_parameters; reset_state. pvs_add and
 *   pvs_remove send the value in the bytes that BMv2 expects: BMv2 1.15.9's
 *   CLI sends a byte more unless the width is 8n+1 (Python 3 divides
 *   (bitwidth + 7) / 8 as floats), and BMv2 stops on an assertion (a file
 *   that the CLI runs as a whole still meets the bug);
 * - on v1model, PSA and the pipeline core, the packet replication engine:
 *   mc_mgrp_create, mc_mgrp_destroy, mc_node_create, mc_node_update,
 *   mc_node_associate, mc_node_dissociate, mc_node_destroy,
 *   mc_set_lag_membership; and mirroring_add, mirroring_add_mc;
 * - on v1model and PSA set_queue_depth and set_queue_rate, on v1model and the
 *   pipeline core mirroring_delete;
 * - P4sim's own commands, which no runtime CLI has: set_node_rate and
 *   set_node_limit set the token buckets and backlog limits of a PIFO tree
 *   (P4PifoTreeScheduler::SetNodeRates() and SetNodeLimits(), with the
 *   entries of its NodeRates and NodeLimits attributes, separated by spaces or
 *   commas). A file that the CLI runs (see below, and FlowTableLoader Cli)
 *   gets the CLI's "*** Unknown syntax" for them.
 *
 * The CLI's output is not kept, only its errors (P4SwitchCore), so for the
 * commands that only read and print the loader makes the calls that can fail
 * and reports their errors: table_num_entries, table_dump, table_dump_entry,
 * table_dump_entry_from_key, table_dump_member, table_dump_group,
 * act_prof_dump, act_prof_dump_member, act_prof_dump_group, counter_read,
 * register_read, meter_get_rates, pvs_get, show_tables, show_actions,
 * show_pvs, show_ports, switch_info, table_info, table_show_actions, greet;
 * on v1model, PSA and the pipeline core get_time_elapsed and
 * get_time_since_epoch, on v1model and the pipeline core mirroring_get. A
 * command that the CLI does not know gets its "*** Unknown syntax" line.
 *
 * Parse() reads the whole file first: if a line holds another command (help,
 * shell, EOF, load_new_config_file, swap_configs, port_add, port_remove,
 * write_config_to_file, serialize_state, set_toeplitz_hash_key, mc_dump, on
 * PSA mirroring_get, the multicast commands of PNA, which bm_CLI cannot run
 * either), or anything that
 * the CLI would not survive (it stops there and skips the rest of the file),
 * Parse() names it and the caller runs the whole file in the CLI instead, so
 * that nothing changes.
 */
class P4FlowTableLoader
{
  public:
    /// The runtime CLI that the loader stands in for
    enum class Cli
    {
        SIMPLE_SWITCH, //!< simple_switch_CLI (v1model, pipeline core)
        PSA_SWITCH,    //!< psa_switch_CLI (PSA)
        BM,            //!< bm_CLI (PNA)
    };

    /// The switch, as far as the commands of its CLI depend on it
    struct Target
    {
        Cli cli{Cli::SIMPLE_SWITCH}; //!< its runtime CLI
        bool pre{false};             //!< it has the packet replication engine that the CLI uses
        bool service{false};         //!< it has the CLI's own Thrift service (mirroring, queues)
        bool queues{false};          //!< it has egress queues for the service's queue commands
        size_t priorities{0};        //!< priority queues per port (set_queue_depth with a priority)
    };

    /// A line of the file: its number and the command
    using Line = std::pair<uint32_t, std::string>;

    /// Called for a command that fails: the line and the message the CLI prints
    using Report = std::function<void(const Line& line, const std::string& error)>;

    /**
     * @brief Read the P4 program as the CLI does when it starts
     * @param programJson the BMv2 JSON that the switch runs
     * @param target the switch
     */
    P4FlowTableLoader(const std::string& programJson, const Target& target);
    ~P4FlowTableLoader();

    /**
     * @brief The target of a switch core
     * @param core the core
     * @return its CLI and what it offers
     */
    static Target TargetOf(P4SwitchCore& core);

    /**
     * @brief The name of a runtime CLI
     * @param cli the CLI
     * @return e.g. "simple_switch_CLI"
     */
    static std::string CliName(Cli cli);

    /**
     * @brief Parse the commands of a file
     * @param lines its commands, without empty lines and comments
     * @param command if not null, set to the command of the line that only
     *        the CLI can run
     * @return empty if the loader can run every command as the CLI would;
     *         otherwise why not, with the line and its command
     */
    std::string Parse(const std::vector<Line>& lines, std::string* command = nullptr);

    /**
     * @brief Run the parsed commands on a switch, in their order. Where the
     *        CLI would end (mc_node_destroy of a node whose group
     *        mc_mgrp_destroy removed: BMv2 throws), Apply() ends too, with the
     *        message that P4SwitchCore prints for the CLI.
     * @param core the switch, of the target given to the constructor
     * @param report called for each command that fails
     * @return whether a command failed
     */
    bool Apply(P4SwitchCore& core, const Report& report) const;

    /// The resources of the P4 program, as the CLI's load_json_str() reads them
    struct Program;
    /// A parsed command
    struct Command;

    P4FlowTableLoader(const P4FlowTableLoader&) = delete;
    P4FlowTableLoader& operator=(const P4FlowTableLoader&) = delete;

  private:
    Target m_target;                    //!< the switch
    std::unique_ptr<Program> m_program; //!< its P4 program
    std::vector<Command> m_commands;    //!< the parsed commands, in file order
};

} // namespace ns3

#endif // P4_FLOW_TABLE_LOADER_H
