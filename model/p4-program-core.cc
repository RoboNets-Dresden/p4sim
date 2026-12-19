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
// The externs of PSA and PNA programs (before the #undef: they include syslog.h)
#include "../utils/psa_externs/psa_counter.h"
#include "../utils/psa_externs/psa_meter.h"
#undef LOG_INFO
#undef LOG_ERROR
#undef LOG_DEBUG

#include "ns3/log.h"
#include "ns3/node-list.h"
#include "ns3/node.h"
#include "ns3/p4-flow-table-loader.h"
#include "ns3/p4-program-core.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/rng-seed-manager.h"
#include "ns3/simulator-impl.h"
#include "ns3/simulator.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bm/bm_sim/dev_mgr.h>
#include <bm/bm_sim/meters.h>
#include <bm/bm_sim/options_parse.h>
#include <bm/bm_sim/port_monitor.h>
#include <bm/bm_sim/transport.h>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <json/json.h>
#include <map>
#include <memory>
#include <netinet/in.h>
#include <spawn.h>
#include <sstream>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <type_traits>
#include <unistd.h>

#ifndef MFD_NOEXEC_SEAL // glibc before 2.39
#define MFD_NOEXEC_SEAL 0x0008U
#endif

NS_LOG_COMPONENT_DEFINE("P4ProgramCore");

namespace
{

/// Whether the simulator has a clock per thread, and none for any other thread:
/// the multithreaded and the hybrid simulator of Unison for ns-3
bool
SimulatorHasThreadClocks()
{
    const std::string name = ns3::Simulator::GetImplementation()->GetInstanceTypeId().GetName();
    return name == "ns3::MultithreadedSimulatorImpl" || name == "ns3::HybridSimulatorImpl";
}

/// The switch loading a program in this thread (see LoadingSwitchScope)
thread_local ns3::P4ProgramCore* g_loadingSwitch = nullptr;

/// BMv2 creates meters while loading the program. The caller may be an event
/// of another system, whose clock is not the switch's, or a Thrift thread.
/// A packet executes its meters in the switch's own event.
bm::Meter::clock::time_point
MeterClockNow()
{
    auto* core = g_loadingSwitch ? g_loadingSwitch : ns3::P4ProgramCore::GetRuntimeCallProgram();
    ns3::Time now = core ? core->SimulationNow() : ns3::Simulator::Now();
    return bm::Meter::clock::time_point(std::chrono::duration_cast<bm::Meter::clock::duration>(
        std::chrono::nanoseconds(now.GetNanoSeconds())));
}

/// Whether BMv2's meters take a time source (patches/bmv2-meter-clock.patch)
template <typename M, typename = void>
struct HasMeterTimeSource : std::false_type
{
};

template <typename M>
struct HasMeterTimeSource<M, std::void_t<decltype(M::set_time_source(&MeterClockNow))>>
    : std::true_type
{
};

/// Make BMv2's meters count simulation time, if they take a time source
template <typename M>
void
UseSimulationTimeForMeters()
{
    if constexpr (HasMeterTimeSource<M>::value)
    {
        M::set_time_source(&MeterClockNow);
    }
}

/**
 * Run a shell command with this standard input and return what it writes to its
 * standard output and error. The command gets no other descriptor of this process:
 * a runtime CLI that held the listening Thrift sockets of the switches would wait
 * for itself forever if this process ended while it runs. (With glibc before 2.34,
 * which cannot close them, it inherits them as before.)
 */
std::string
RunWithInput(const std::string& command, int input)
{
    int out[2];
    if (pipe2(out, O_CLOEXEC) != 0)
    {
        return std::string("cannot create a pipe: ") + std::strerror(errno);
    }
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, input, STDIN_FILENO);
    posix_spawn_file_actions_adddup2(&actions, out[1], STDOUT_FILENO);
    posix_spawn_file_actions_adddup2(&actions, out[1], STDERR_FILENO);
#if defined(__GLIBC__) && __GLIBC_PREREQ(2, 34)
    posix_spawn_file_actions_addclosefrom_np(&actions, STDERR_FILENO + 1);
#endif
    const char* argv[] = {"sh", "-c", command.c_str(), nullptr};
    pid_t pid;
    int rc =
        posix_spawn(&pid, "/bin/sh", &actions, nullptr, const_cast<char* const*>(argv), environ);
    posix_spawn_file_actions_destroy(&actions);
    close(out[1]);
    std::string output;
    if (rc != 0)
    {
        output = std::string("cannot run /bin/sh: ") + std::strerror(rc);
    }
    else
    {
        std::array<char, 4096> buffer;
        for (ssize_t n; (n = read(out[0], buffer.data(), buffer.size())) != 0;)
        {
            if (n > 0)
            {
                output.append(buffer.data(), n);
            }
            else if (errno != EINTR)
            {
                break;
            }
        }
        while (waitpid(pid, nullptr, 0) < 0 && errno == EINTR)
        {
        }
    }
    close(out[0]);
    return output;
}

/**
 * BMv2 device manager without ports. P4sim moves the packets between BMv2 and
 * ns-3 itself, so a switch needs no BMv2 port and P4sim never starts a device
 * manager. Without this one, init_from_options_parser() creates BMv2's default
 * device manager (BMI), whose destructor joins a thread that only a start
 * creates: with glibc 2.43 (Ubuntu 26.04) every simulation then crashes at its
 * end (BMv2 1.15.9, bmi_port_destroy_mgr()). This one starts no thread and
 * opens no socket.
 */
class NoPortsDevMgr : public bm::DevMgrIface
{
  public:
    NoPortsDevMgr()
    {
        p_monitor = bm::PortMonitorIface::make_dummy();
    }

  private:
    ReturnCode port_add_(const std::string& /* ifaceName */,
                         port_t /* port */,
                         const PortExtras& /* extras */) override
    {
        return ReturnCode::UNSUPPORTED;
    }

    ReturnCode port_remove_(port_t /* port */) override
    {
        return ReturnCode::UNSUPPORTED;
    }

    void transmit_fn_(port_t /* port */, const char* /* buffer */, int /* len */) override
    {
    }

    void start_() override
    {
    }

    ReturnCode set_packet_handler_(const PacketHandler& /* handler */, void* /* cookie */) override
    {
        return ReturnCode::SUCCESS;
    }

    bool port_is_up_(port_t /* port */) const override
    {
        return false;
    }

    std::map<port_t, PortInfo> get_port_info_() const override
    {
        return {};
    }
};

/// Default first port of the automatic Thrift port allocation
constexpr int P4SIM_DEFAULT_THRIFT_PORT_BASE = 9090;
/// The first port that Linux gives to outgoing connections, unless
/// /proc/sys/net/ipv4/ip_local_port_range names another
constexpr int P4SIM_DEFAULT_LOCAL_PORT_BASE = 32768;
/// The ports that the automatic allocation tries at least, wherever the ports
/// of outgoing connections start: as many as it tried before it knew of them
constexpr int P4SIM_THRIFT_PORT_MIN_RANGE = 1000;

/// First port of the automatic allocation: $P4SIM_THRIFT_PORT_BASE or 9090
int
GetThriftPortBase()
{
    const char* env = std::getenv("P4SIM_THRIFT_PORT_BASE");
    if (env == nullptr || *env == '\0')
    {
        return P4SIM_DEFAULT_THRIFT_PORT_BASE;
    }
    char* end = nullptr;
    long base = std::strtol(env, &end, 10);
    if (*end != '\0' || base < 1 || base > 65535)
    {
        NS_FATAL_ERROR("Invalid P4SIM_THRIFT_PORT_BASE='" << env
                                                          << "' (expected a port number)");
    }
    return static_cast<int>(base);
}

/**
 * One past the last port of the automatic allocation that starts at \p base.
 *
 * The allocation stops before the ports that the system gives to outgoing
 * connections (32768 to 60999 unless ip_local_port_range says otherwise). A
 * switch reserves its port when it starts, but its Thrift server listens on it
 * only later, when a runtime CLI first runs or with StartThriftServer. In
 * between, any program's outgoing connection could get such a port as its
 * source port, and the server could not listen on it. With a base in that
 * range, which only P4SIM_THRIFT_PORT_BASE gives, the allocation ends at 65535.
 *
 * The allocation has P4SIM_THRIFT_PORT_MIN_RANGE ports at least, the 1000 that
 * it always tried: on a host whose outgoing connections start close above the
 * base (an ip_local_port_range of "10000 65535" leaves 910 ports from 9090), it
 * goes on into their ports rather than start fewer switches than before.
 */
int
GetThriftPortEnd(int base)
{
    int localBase = P4SIM_DEFAULT_LOCAL_PORT_BASE;
    std::ifstream range("/proc/sys/net/ipv4/ip_local_port_range");
    int first = 0;
    if (range >> first && first > 0 && first <= 65535)
    {
        localBase = first;
    }
    if (base >= localBase)
    {
        return 65536;
    }
    return std::max(localBase, std::min(base + P4SIM_THRIFT_PORT_MIN_RANGE, 65536));
}

/// True if nothing listens on TCP port \p port (a bind attempt succeeds)
bool
IsTcpPortFree(int port)
{
    int sock = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (sock < 0)
    {
        return true; // cannot check; the Thrift server reports a real conflict later
    }
    int one = 1;
    // Like the Thrift server: a connection in TIME_WAIT does not make the port busy
    ::setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));
    bool isFree = ::bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
    ::close(sock);
    return isFree;
}

/**
 * Reserve \p port for this process if it is free.
 *
 * The reservation is an exclusive flock() on /tmp/p4sim-thrift-<port>.lock. It
 * is held until the process exits (the kernel also releases it on a crash), so
 * p4sim processes running in parallel, e.g. under test.py, never pick the same
 * port. A port that another program listens on is skipped as well.
 */
bool
TryReservePort(int port)
{
    std::string lockPath = "/tmp/p4sim-thrift-" + std::to_string(port) + ".lock";
    int fd = ::open(lockPath.c_str(), O_RDONLY | O_CREAT | O_CLOEXEC, 0666);
    if (fd < 0)
    {
        return false;
    }
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0)
    {
        ::close(fd); // reserved by another p4sim process (or another switch of ours)
        return false;
    }
    if (!IsTcpPortFree(port))
    {
        ::close(fd); // releases the lock
        return false;
    }
    // Keep the descriptor open on purpose: it holds the reservation.
    static std::vector<int> s_reservations;
    s_reservations.push_back(fd);
    return true;
}

/// Thrift port for a switch: \p requested if it is free, or the first free port (0)
int
AllocateThriftPort(uint16_t requested, int switchId)
{
    // The switches of a program start in one thread, also on a simulator with
    // threads (P4MtpHelper::Partition() runs the events at time 0 itself). A
    // device that a program adds while such a simulation runs starts in the
    // thread of its node: the state below, and the reservations of
    // TryReservePort(), are for one switch at a time
    static std::mutex s_mutex;
    std::lock_guard<std::mutex> lock(s_mutex);
    if (requested != 0)
    {
        if (!TryReservePort(requested))
        {
            NS_FATAL_ERROR("P4 switch " << switchId << ": Thrift port " << requested
                                        << " is already in use by another p4sim process or "
                                           "another program. Choose another ThriftPort, or "
                                           "use 0 to pick a free port automatically.");
        }
        return requested;
    }
    // Every port from the base up to GetThriftPortEnd(): each switch of the
    // process takes one, and a simulation may have thousands. These are TCP
    // ports of the host; they have nothing to do with the ports of the
    // simulated packets (an application's port, CustomP2PNetDevice's
    // CustomDstPortMin and CustomDstPortMax). The ports before s_next were not
    // free when a switch asked for one, most of them because the switches
    // before it have them, so the search starts at s_next and comes to them
    // last; starting at the base for each switch would try each port of the
    // switches before it.
    const int base = GetThriftPortBase();
    static int s_base = 0;
    static int s_end = 0;
    static int s_next = 0;
    if (s_base != base)
    {
        s_base = base;
        s_end = GetThriftPortEnd(base);
        s_next = base;
    }
    for (int tried = 0; tried < s_end - base; ++tried)
    {
        const int port = s_next;
        s_next = s_next + 1 < s_end ? s_next + 1 : base;
        if (TryReservePort(port))
        {
            return port;
        }
    }
    NS_FATAL_ERROR("P4 switch "
                   << switchId << ": no free Thrift port in [" << base << ", " << s_end
                   << "). Each switch of this process takes one"
                   << (s_end < 65536 ? ", and beyond the first 1000 ports the search stops before "
                                       "the ports that the system gives to outgoing connections "
                                       "(/proc/sys/net/ipv4/ip_local_port_range)"
                                     : "")
                   << ". Set P4SIM_THRIFT_PORT_BASE to a lower port.");
    return -1;
}

/**
 * The transport for the notifications that BMv2 publishes for other programs
 * (digests, the ageing of entries, the state of ports, a program swap).
 *
 * BMv2 opens a nanomsg socket per switch for them, at \p address, and nanomsg
 * has 512 sockets for a process: the next switch would end the process with an
 * uncaught nn::exception ("Too many open files", although the process may open
 * more files; see CheckFileDescriptors()). Such a switch gets a transport that
 * publishes nothing, and the first of them says so. P4sim itself does not read
 * these notifications: a digest reaches the controller and the Digest trace
 * without them.
 * @param address the nanomsg address of the switch's notifications
 * @param switchId the ID of the switch, for the warning
 * @return nullptr while nanomsg has a socket left: BMv2 opens it, and then
 *         knows the address that the Thrift call bm_mgmt_get_info returns;
 *         otherwise a transport without a socket
 */
std::shared_ptr<bm::TransportIface>
MakeNotificationTransport(const std::string& address, int switchId)
{
#ifdef BM_NANOMSG_ON
    try
    {
        // Opens a nanomsg socket and closes it again
        bm::TransportIface::make_nanomsg(address);
        return nullptr;
    }
    catch (const std::exception& e)
    {
        static std::atomic<bool> warned{false};
        if (!warned.exchange(true))
        {
            std::cerr << "P4sim warning: switch " << switchId
                      << " and the switches after it publish no BMv2 notifications ("
                      << address << " for this one): nanomsg has no socket left (" << e.what()
                      << "), it has 512 for a process. The simulation is not affected." << std::endl;
        }
    }
#endif
    return bm::TransportIface::make_dummy();
}

/// BMv2 log level for a name such as "trace" or "off" (case-insensitive)
bm::Logger::LogLevel
ParseBmLogLevel(std::string name)
{
    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) {
        return std::tolower(c);
    });
    using L = bm::Logger::LogLevel;
    static const std::map<std::string, L> levels = {
        {"trace", L::TRACE},
        {"debug", L::DEBUG},
        {"info", L::INFO},
        {"notice", L::NOTICE},
        {"warn", L::WARN},
        {"warning", L::WARN},
        {"error", L::ERROR},
        {"critical", L::CRITICAL},
        {"alert", L::ALERT},
        {"emerg", L::EMERG},
        {"off", L::OFF},
    };
    auto it = levels.find(name);
    if (it == levels.end())
    {
        NS_FATAL_ERROR("Invalid BmLogLevel '" << name
                                              << "': expected trace, debug, info, notice, warn, "
                                                 "error, critical, alert, emerg or off");
    }
    return it->second;
}

} // namespace

namespace ns3
{

namespace
{

/// Marks \p sw as the switch that loads a program in this thread, while it exists
class LoadingSwitchScope
{
  public:
    explicit LoadingSwitchScope(P4ProgramCore* sw)
        : m_previous(g_loadingSwitch)
    {
        g_loadingSwitch = sw;
    }

    ~LoadingSwitchScope()
    {
        g_loadingSwitch = m_previous;
    }

    LoadingSwitchScope(const LoadingSwitchScope&) = delete;
    LoadingSwitchScope& operator=(const LoadingSwitchScope&) = delete;

  private:
    P4ProgramCore* m_previous; ///< the switch marked before
};

/// The file descriptors that a switch keeps open, and those that its Thrift
/// server adds
constexpr int SWITCH_FILE_DESCRIPTORS = 3;
constexpr int THRIFT_FILE_DESCRIPTORS = 5;

/// Serialize server startup across switches while counting process file descriptors.
std::mutex g_thriftStartMutex;

/**
 * Check that \p needed more file descriptors fit under the limit of open files
 * of the process. BMv2 ends the process when it cannot open one, with a message
 * about a nanomsg address only. The first call raises the soft limit to the
 * hard limit: with the usual soft limit of 1024, about 330 switches would fit.
 * @param needed the descriptors that the caller opens next
 * @return an empty string, or why they do not fit
 */
std::string
CheckFileDescriptors(int needed)
{
    static bool raised = false;
    rlimit limit{};
    if (getrlimit(RLIMIT_NOFILE, &limit) != 0)
    {
        return "";
    }
    if (!raised)
    {
        raised = true;
        const rlim_t soft = limit.rlim_cur;
        if (soft < limit.rlim_max)
        {
            limit.rlim_cur = limit.rlim_max;
            if (setrlimit(RLIMIT_NOFILE, &limit) == 0)
            {
                NS_LOG_INFO("Raised the soft limit of open files from " << soft << " to "
                                                                        << limit.rlim_cur);
            }
            else
            {
                limit.rlim_cur = soft;
            }
        }
    }
    if (limit.rlim_cur == RLIM_INFINITY)
    {
        return "";
    }
    // The open descriptors: /proc/self/fd lists them, and the one that reads it
    std::error_code error;
    std::filesystem::directory_iterator it("/proc/self/fd", error);
    rlim_t open = 0;
    for (; !error && it != std::filesystem::directory_iterator(); it.increment(error))
    {
        open++;
    }
    if (error || open == 0)
    {
        return "";
    }
    open--;
    if (open + needed <= limit.rlim_cur)
    {
        return "";
    }
    std::ostringstream reason;
    reason << "too many open files: the process has " << open << " of the " << limit.rlim_cur
           << " file descriptors that it may open, and needs " << needed
           << " more. Each switch keeps " << SWITCH_FILE_DESCRIPTORS << " open, "
           << SWITCH_FILE_DESCRIPTORS + THRIFT_FILE_DESCRIPTORS
           << " with its Thrift server. P4sim raises the soft limit to the hard "
              "limit (ulimit -Hn); raise the hard limit (as root, e.g. in "
              "/etc/security/limits.conf) or simulate fewer switches.";
    return reason.str();
}

} // namespace

P4ProgramCore::P4ProgramCore(P4SwitchNetDevice* netDevice, bool enableSwap)
    : bm::Switch(enableSwap),
      m_switchNetDevice(netDevice),
      m_startTimestamp(Simulator::Now().GetNanoSeconds())
{
    static std::atomic<int> switch_id{1}; // see AllocateThriftPort()
    m_p4SwitchId = switch_id++;
    m_threadClocks = SimulatorHasThreadClocks();
    if (netDevice != nullptr && netDevice->GetNode() != nullptr)
    {
        m_nodeId = netDevice->GetNode()->GetId();
    }
    // With a clock per thread: what the runtime calls read until the switch
    // reads the clock again
    SimulationNow();
    // Before the first program is loaded: its meters count time from now on
    UseSimulationTimeForMeters<bm::Meter>();
}

bm::RuntimeInterface::ErrorCode
P4ProgramCore::load_new_config(const std::string& newConfig)
{
    // BMv2 creates the primitives and externs of the program now (see
    // LoadingRandomEngine())
    auto configLock = LockForSystems(m_configMutex);
    LoadingSwitchScope loading(this);
    bm::RuntimeInterface::ErrorCode rc = bm::SwitchWContexts::load_new_config(newConfig);
    if (rc == bm::RuntimeInterface::SUCCESS)
    {
        m_newConfigLoaded = true;
        // The runtime API now works on the new program's action profiles
        std::lock_guard<std::mutex> lock(m_staleGroupHandlesMutex);
        m_staleGroupHandles.clear();
    }
    return rc;
}

bm::RuntimeInterface::ErrorCode
P4ProgramCore::ResetProgramState()
{
    // BMv2's ActionProfile::reset_state() (1.15.9, also its main branch in
    // December 2026) forgets the groups of an action selector but not their
    // handles: reading the groups afterwards writes past the end of a vector,
    // and a new group gets a handle that BMv2 no longer holds. Deleting the
    // groups first frees their handles. A group that an entry points to cannot
    // be deleted, so the entries of the tables with a selector are deleted
    // first, which reset_state does anyway; one by one, since BMv2's
    // table_clear keeps the references. After a table_clear of such a table,
    // its groups stay in use and BMv2's fault remains: then reading the groups
    // of that action profile would write past the end of a vector, so it is
    // left alone until a new program is loaded (m_staleGroupHandles).
    Json::Value root;
    Json::CharReaderBuilder reader;
    std::string errors;
    std::istringstream config(get_config());
    if (Json::parseFromStream(reader, config, &root, &errors))
    {
        for (const Json::Value& pipeline : root["pipelines"])
        {
            for (const Json::Value& table : pipeline["tables"])
            {
                if (table["type"].asString() == "indirect_ws")
                {
                    const std::string name = table["name"].asString();
                    for (const auto& entry : mt_indirect_ws_get_entries(0, name))
                    {
                        mt_indirect_delete_entry(0, name, entry.handle);
                    }
                    mt_indirect_reset_default_entry(0, name);
                }
            }
            std::lock_guard<std::mutex> lock(m_staleGroupHandlesMutex);
            for (const Json::Value& profile : pipeline["action_profiles"])
            {
                const std::string name = profile["name"].asString();
                if (m_staleGroupHandles.count(name) != 0)
                {
                    continue;
                }
                for (const auto& group : mt_act_prof_get_groups(0, name))
                {
                    if (mt_act_prof_delete_group(0, name, group.grp) != bm::MatchErrorCode::SUCCESS)
                    {
                        m_staleGroupHandles.insert(name);
                    }
                }
                if (m_staleGroupHandles.count(name) != 0)
                {
                    WarnOnce("reset_state cannot delete the groups of action profile " + name +
                             ", which table_clear left in use; BMv2 keeps their handles, so new "
                             "groups of this profile are not safe (see doc/TODO.md)");
                }
            }
        }
    }
    return bm::SwitchWContexts::reset_state();
}

// The counter and meter calls of the runtime API, as in BMv2's psa_switch: a
// name of a Counter or Meter extern reaches the extern; any other name goes
// to BMv2's counter and meter arrays. The extern is looked up in its own
// block: the lookup holds a lock that BMv2's array calls take again.

bm::Counter::CounterErrorCode
P4ProgramCore::read_counters(bm::cxt_id_t cxt_id,
                             const std::string& counter_name,
                             size_t index,
                             bm::MatchTableAbstract::counter_value_t* bytes,
                             bm::MatchTableAbstract::counter_value_t* packets)
{
    {
        auto ex = get_context(cxt_id)->get_extern_instance(counter_name);
        if (auto* counter = dynamic_cast<bm::psa::PSA_Counter*>(ex.get()))
        {
            if (index >= counter->size())
            {
                return bm::Counter::CounterErrorCode::INVALID_INDEX;
            }
            return counter->get_counter(index).query_counter(bytes, packets);
        }
    }
    return bm::Switch::read_counters(cxt_id, counter_name, index, bytes, packets);
}

bm::Counter::CounterErrorCode
P4ProgramCore::reset_counters(bm::cxt_id_t cxt_id, const std::string& counter_name)
{
    {
        auto ex = get_context(cxt_id)->get_extern_instance(counter_name);
        if (auto* counter = dynamic_cast<bm::psa::PSA_Counter*>(ex.get()))
        {
            return counter->reset_counters();
        }
    }
    return bm::Switch::reset_counters(cxt_id, counter_name);
}

bm::Counter::CounterErrorCode
P4ProgramCore::write_counters(bm::cxt_id_t cxt_id,
                              const std::string& counter_name,
                              size_t index,
                              bm::MatchTableAbstract::counter_value_t bytes,
                              bm::MatchTableAbstract::counter_value_t packets)
{
    {
        auto ex = get_context(cxt_id)->get_extern_instance(counter_name);
        if (auto* counter = dynamic_cast<bm::psa::PSA_Counter*>(ex.get()))
        {
            if (index >= counter->size())
            {
                return bm::Counter::CounterErrorCode::INVALID_INDEX;
            }
            return counter->get_counter(index).write_counter(bytes, packets);
        }
    }
    return bm::Switch::write_counters(cxt_id, counter_name, index, bytes, packets);
}

bm::Meter::MeterErrorCode
P4ProgramCore::meter_array_set_rates(bm::cxt_id_t cxt_id,
                                     const std::string& meter_name,
                                     const std::vector<bm::Meter::rate_config_t>& configs)
{
    {
        auto ex = get_context(cxt_id)->get_extern_instance(meter_name);
        if (auto* meter = dynamic_cast<bm::psa::PSA_Meter*>(ex.get()))
        {
            return meter->set_rates(configs);
        }
    }
    return bm::Switch::meter_array_set_rates(cxt_id, meter_name, configs);
}

bm::Meter::MeterErrorCode
P4ProgramCore::meter_set_rates(bm::cxt_id_t cxt_id,
                               const std::string& meter_name,
                               size_t idx,
                               const std::vector<bm::Meter::rate_config_t>& configs)
{
    {
        auto ex = get_context(cxt_id)->get_extern_instance(meter_name);
        if (auto* meter = dynamic_cast<bm::psa::PSA_Meter*>(ex.get()))
        {
            if (idx >= meter->size())
            {
                return bm::Meter::MeterErrorCode::INVALID_INDEX;
            }
            return meter->get_meter(idx).set_rates(configs);
        }
    }
    return bm::Switch::meter_set_rates(cxt_id, meter_name, idx, configs);
}

bm::Meter::MeterErrorCode
P4ProgramCore::meter_get_rates(bm::cxt_id_t cxt_id,
                               const std::string& meter_name,
                               size_t idx,
                               std::vector<bm::Meter::rate_config_t>* configs)
{
    {
        auto ex = get_context(cxt_id)->get_extern_instance(meter_name);
        if (auto* meter = dynamic_cast<bm::psa::PSA_Meter*>(ex.get()))
        {
            if (idx >= meter->size())
            {
                return bm::Meter::MeterErrorCode::INVALID_INDEX;
            }
            // Replace the caller's list, as BMv2 does for meter arrays (v1model)
            *configs = meter->get_meter(idx).get_rates();
            return bm::Meter::MeterErrorCode::SUCCESS;
        }
    }
    return bm::Switch::meter_get_rates(cxt_id, meter_name, idx, configs);
}

bm::Meter::MeterErrorCode
P4ProgramCore::meter_reset_rates(bm::cxt_id_t cxt_id, const std::string& meter_name, size_t idx)
{
    {
        auto ex = get_context(cxt_id)->get_extern_instance(meter_name);
        if (auto* meter = dynamic_cast<bm::psa::PSA_Meter*>(ex.get()))
        {
            if (idx >= meter->size())
            {
                return bm::Meter::MeterErrorCode::INVALID_INDEX;
            }
            return meter->get_meter(idx).reset_rates();
        }
    }
    return bm::Switch::meter_reset_rates(cxt_id, meter_name, idx);
}

void
P4ProgramCore::WarnOnce(const std::string& message)
{
    // reset_state() warns in a runtime call, while the simulation may warn too
    std::lock_guard<std::mutex> lock(m_warningsMutex);
    if (m_warnings.insert(message).second)
    {
        std::cerr << "P4sim warning: switch " << m_p4SwitchId << ": " << message << std::endl;
    }
}

bool
P4ProgramCore::DirectMetersCountSimulationTime()
{
    return HasMeterTimeSource<bm::Meter>::value;
}

void
P4ProgramCore::CheckDirectMeters()
{
    if (DirectMetersCountSimulationTime())
    {
        return;
    }
    Json::Value root;
    Json::CharReaderBuilder reader;
    std::string errors;
    std::istringstream config(get_config());
    if (!Json::parseFromStream(reader, config, &root, &errors))
    {
        return; // BMv2 has loaded this JSON, so this does not happen
    }
    for (const Json::Value& meter : root["meter_arrays"])
    {
        if (meter["is_direct"].asBool())
        {
            WarnOnce("the direct meter " + meter["name"].asString() +
                     " counts wall-clock time, so its colours depend on how fast the "
                     "simulation runs: this BMv2 lacks patches/bmv2-meter-clock.patch "
                     "(install.sh with BMV2_REBUILD=1 installs a BMv2 with it)");
        }
    }
}

void
P4ProgramCore::InitializeSwitchFromP4Json(const std::string& jsonPath)
{
    NS_LOG_FUNCTION(this);
    NS_LOG_INFO("Applying p4 json to switch.");
    int status = 0;

    bm::Logger::LogLevel logLevel = ParseBmLogLevel(m_bmLogLevel);
    m_thriftPort = AllocateThriftPort(m_requestedThriftPort, m_p4SwitchId);

    std::cout << "P4 switch " << m_p4SwitchId << " thrift port: " << m_thriftPort << std::endl;

    // The Thrift port is unique among the p4sim processes of this host (see
    // AllocateThriftPort()), so the IPC sockets and the log file named after it
    // are unique too.
    const std::string portStr = std::to_string(m_thriftPort);
    bm::OptionsParser opt_parser;
    opt_parser.config_file_path = jsonPath;
    opt_parser.debugger_addr = "ipc:///tmp/bmv2-" + portStr + "-debug.ipc";
    opt_parser.notifications_addr = "ipc:///tmp/bmv2-" + portStr + "-notifications.ipc";
    if (logLevel != bm::Logger::LogLevel::OFF)
    {
        opt_parser.file_logger = "/tmp/bmv2-" + portStr + "-pipeline.log";
    }
    opt_parser.log_level = logLevel;
    opt_parser.thrift_port = m_thriftPort;
    opt_parser.console_logging = false;

    std::string unsupported = CheckPrimitives(jsonPath);
    if (!unsupported.empty())
    {
        NS_FATAL_ERROR(unsupported);
    }

    // The random numbers of the P4 program follow ns-3's seed and run; the node id
    // and the device index give each switch numbers of its own
    uint64_t run = RngSeedManager::GetRun();
    uint32_t nodeId = 0;
    uint32_t deviceIndex = 0;
    if (Ptr<Node> node = m_switchNetDevice->GetNode())
    {
        nodeId = node->GetId();
        deviceIndex = m_switchNetDevice->GetIfIndex();
    }
    std::seed_seq seed{RngSeedManager::GetSeed(),
                       static_cast<uint32_t>(run),
                       static_cast<uint32_t>(run >> 32),
                       nodeId,
                       deviceIndex};
    m_randomEngine.seed(seed);

    // Its descriptors, and the program's file while BMv2 reads it
    std::string files = CheckFileDescriptors(SWITCH_FILE_DESCRIPTORS + 1);
    NS_ABORT_MSG_IF(!files.empty(), "Switch ID " << m_p4SwitchId << ": " << files);

    // Initialize the switch, with a device manager without ports (NoPortsDevMgr).
    // BMv2 creates the primitives and externs of the program now (see
    // LoadingRandomEngine()).
    LoadingSwitchScope loading(this);
    status = init_from_options_parser(
        opt_parser,
        MakeNotificationTransport(opt_parser.notifications_addr, m_p4SwitchId),
        std::make_unique<NoPortsDevMgr>());
    if (status != 0)
    {
        // BMv2 prints the reason to std::cout without flushing it; flush it so
        // the message is not lost, and stop here instead of crashing later on
        // the first packet (the PHV factory is not initialized).
        std::cout.flush();
        NS_FATAL_ERROR("Switch ID " << m_p4SwitchId << ": failed to load P4 JSON " << jsonPath
                                    << " (BMv2 init status " << status << ")");
    }

    OnProgramLoaded(jsonPath);
    NS_LOG_INFO("P4 json applied successfully.");
}

std::string
P4ProgramCore::CheckPrimitives(const std::string& jsonPath) const
{
    std::map<std::string, std::string> missing = GetMissingPrimitives();
    if (missing.empty())
    {
        return "";
    }
    Json::Value root;
    Json::CharReaderBuilder reader;
    std::string errors;
    std::ifstream config(jsonPath);
    if (!config || !Json::parseFromStream(reader, config, &root, &errors))
    {
        return ""; // BMv2 reports a file that it cannot read
    }
    for (const Json::Value& action : root["actions"])
    {
        for (const Json::Value& primitive : action["primitives"])
        {
            auto it = missing.find(primitive["op"].asString());
            if (it == missing.end())
            {
                continue;
            }
            std::ostringstream message;
            message << "Switch ID " << m_p4SwitchId << ": ";
            const Json::Value& source = primitive["source_info"];
            if (source.isObject())
            {
                message << source["filename"].asString() << " line " << source["line"].asInt()
                        << ": ";
            }
            message << it->first << "() is not supported: " << it->second;
            return message.str();
        }
    }
    return "";
}

std::map<std::string, std::string>
P4ProgramCore::GetMissingPrimitives() const
{
    return {};
}

std::mt19937_64&
P4ProgramCore::GetRandomEngine()
{
    return m_randomEngine;
}

std::mt19937_64&
P4ProgramCore::LoadingRandomEngine()
{
    if (g_loadingSwitch)
    {
        return g_loadingSwitch->m_randomEngine;
    }
    static std::mt19937_64 engine;
    return engine;
}

P4ProgramCore*
P4ProgramCore::GetLoadingProgram()
{
    return g_loadingSwitch;
}

void
P4ProgramCore::SetBmLogLevel(const std::string& level)
{
    m_bmLogLevel = level;
}

void
P4ProgramCore::SetThriftPort(uint16_t port)
{
    m_requestedThriftPort = port;
}

int
P4ProgramCore::GetThriftPort() const
{
    return m_thriftPort;
}

void
P4ProgramCore::SetThriftAddress(const std::string& address)
{
    // The runtime CLI gets it on its command line (ExecuteCliCommands())
    NS_ABORT_MSG_IF(std::any_of(address.begin(),
                                address.end(),
                                [](unsigned char c) {
                                    return !std::isalnum(c) && c != '.' && c != ':' && c != '-';
                                }),
                    "Switch ID " << m_p4SwitchId << ": invalid ThriftAddress '" << address
                                 << "' (expected an IP address or a host name)");
    NS_ABORT_MSG_IF(m_thriftServerStarted && address != m_thriftAddress,
                    "Switch ID " << m_p4SwitchId
                                 << ": cannot change ThriftAddress after the Thrift server starts");
    m_thriftAddress = address;
}

int
P4ProgramCore::InitFromCommandLineOptions(int argc, char* argv[])
{
    bm::OptionsParser parser;
    parser.parse(argc, argv, m_argParser);

    std::shared_ptr<bm::TransportIface> transport = std::shared_ptr<bm::TransportIface>(
        bm::TransportIface::make_dummy()); // create a dummy transport

    int status = 0;
    if (parser.no_p4)
        status = init_objects_empty(parser.device_id, transport);
    else
        status = init_objects(parser.config_file_path, parser.device_id, transport);
    return status;
}

namespace
{

/// Print an error of a flow table: the file, the line and its command (if
/// given), and the message
void
PrintFlowTableError(const std::string& file,
                    const std::pair<uint32_t, std::string>* command,
                    const std::string& error)
{
    std::cerr << file;
    if (command)
    {
        std::cerr << ":" << command->first << ": " << command->second;
    }
    std::cerr << "\n    " << error << std::endl;
}

} // namespace

void
P4ProgramCore::SetFlowTableLoader(P4SwitchNetDevice::FlowTableLoader loader)
{
    m_flowTableLoader = loader;
}

void
P4ProgramCore::StartThriftServer()
{
    // The server is started once per switch: later calls use it. A second
    // server could not bind the port. A stopped switch does not serve again.
    // Two systems can run the first CLI command on the same switch.
    auto lock = LockForSystems(g_thriftStartMutex);
    if (m_thriftServerStarted || m_thriftStopped)
    {
        return;
    }
    NS_ABORT_MSG_IF(m_thriftPort == 0,
                    "Switch ID " << m_p4SwitchId
                                 << ": StartThriftServer() before InitializeSwitchFromP4Json()");
    if (!lock.owns_lock())
    {
        lock = std::unique_lock<std::mutex>(g_thriftStartMutex);
    }
    std::string files = CheckFileDescriptors(THRIFT_FILE_DESCRIPTORS);
    NS_ABORT_MSG_IF(!files.empty(), "Switch ID " << m_p4SwitchId << ": " << files);
    m_thriftServerStarted = true;
    // Not BMv2's bm_runtime::start_server(): for the second switch of a process
    // it returns before its server has registered the services, and nothing
    // stops that server
    ServeThrift(get_runtime_port());
}

bool
P4ProgramCore::IsThriftServerStarted() const
{
    auto lock = LockForSystems(g_thriftStartMutex);
    return m_thriftServerStarted;
}

int
P4ProgramCore::LoadFlowTable(P4SwitchCore& core, const std::string& flowTablePath)
{
    NS_LOG_INFO("Loading flow table from: " << flowTablePath);
    if (m_flowTableLoader == P4SwitchNetDevice::FLOW_TABLE_CLI || flowTablePath.empty() ||
        m_thriftCommand.empty())
    {
        return ExecuteCliCommands(flowTablePath);
    }
    std::vector<std::pair<uint32_t, std::string>> commands = ReadFlowTable(flowTablePath);
    if (commands.empty())
    {
        return 0;
    }
    P4FlowTableLoader::Target target = P4FlowTableLoader::TargetOf(core);
    P4FlowTableLoader loader(get_config(), target);
    std::string command;
    std::string reason = loader.Parse(commands, &command);
    if (!reason.empty())
    {
        // Once per command: a large network may have many such files
        static std::set<std::string> warned;
        static std::mutex warnedMutex;
        bool first;
        {
            auto lock = LockForSystems(warnedMutex);
            first = warned.insert(command).second;
        }
        if (first)
        {
            std::cerr << "P4sim warning: " << flowTablePath << " " << reason << "; "
                      << P4FlowTableLoader::CliName(target.cli)
                      << " runs the whole file (FlowTableLoader)" << std::endl;
        }
        return RunCli(flowTablePath, commands);
    }
    NS_LOG_DEBUG("Switch ID " << m_p4SwitchId << ": " << commands.size()
                              << " flow table commands in the process");
    bool failed =
        loader.Apply(core, [&](const P4FlowTableLoader::Line& line, const std::string& error) {
            PrintFlowTableError(flowTablePath, &line, error);
        });
    return failed ? 1 : 0;
}

bool
P4ProgramCore::ReportCliErrors(const std::string& file,
                               const std::vector<std::pair<uint32_t, std::string>>& commands,
                               const std::string& output) const
{
    // The CLI prints its prompt before the output of each command, and once more
    // at the end of the commands
    const std::string prompt = "RuntimeCmd: ";
    const std::vector<std::string> signs = {"Error: ", "Invalid ", "*** Unknown syntax"};
    size_t command = 0;
    std::string last;    // the last line of this command that is not empty
    bool errors = false; // whether an error was printed
    auto report = [&](const std::string& error) {
        errors = true;
        PrintFlowTableError(file,
                            (command >= 1 && command <= commands.size()) ? &commands[command - 1]
                                                                         : nullptr,
                            error);
    };

    std::istringstream lines(output);
    for (std::string line; std::getline(lines, line);)
    {
        while (line.rfind(prompt, 0) == 0)
        {
            command++;
            last.clear();
            line.erase(0, prompt.size());
        }
        if (std::any_of(signs.begin(), signs.end(), [&line](const std::string& sign) {
                return line.rfind(sign, 0) == 0;
            }))
        {
            report(line);
        }
        if (!line.empty())
        {
            last = line;
        }
    }
    if (command <= commands.size())
    {
        report(m_thriftCommand +
               (command == 0 ? " failed, the file is skipped"
                             : " stopped here, the rest of the file is skipped") +
               (last.empty() ? "" : ": " + last));
    }
    return errors;
}

int
P4ProgramCore::ExecuteCliCommands(const std::string& commandsFile)
{
    NS_LOG_FUNCTION(this << " Switch ID: " << m_p4SwitchId << " Running CLI commands from "
                         << commandsFile);

    if (m_thriftCommand.empty())
    {
        NS_LOG_ERROR("Thrift command not set for switch ID: " << m_p4SwitchId);
        return 1;
    }

    // Without a flow table the tables keep the entries of the P4 program
    if (commandsFile.empty())
    {
        return 0;
    }
    return RunCli(commandsFile, ReadFlowTable(commandsFile));
}

std::vector<std::pair<uint32_t, std::string>>
P4ProgramCore::ReadFlowTable(const std::string& commandsFile) const
{
    std::vector<std::pair<uint32_t, std::string>> commands; // (line number, command)
    std::ifstream file(commandsFile);
    if (!file || std::filesystem::is_directory(commandsFile))
    {
        NS_FATAL_ERROR("Switch ID " << m_p4SwitchId << ": cannot open the flow table "
                                    << commandsFile);
    }
    // The CLI repeats the last command for an empty line and does not know
    // comments or the byte order mark of UTF-8, so it gets none of them
    uint32_t number = 0;
    for (std::string line; std::getline(file, line);)
    {
        number++;
        if (number == 1 && line.rfind("\xEF\xBB\xBF", 0) == 0)
        {
            line.erase(0, 3);
        }
        size_t start = line.find_first_not_of(" \t\r");
        if (start != std::string::npos && line[start] != '#')
        {
            line.erase(line.find_last_not_of(" \t\r") + 1);
            commands.emplace_back(number, line);
        }
    }
    return commands;
}

int
P4ProgramCore::RunCli(const std::string& commandsFile,
                      const std::vector<std::pair<uint32_t, std::string>>& commands)
{
    std::ostringstream input;
    for (const auto& command : commands)
    {
        input << command.second << "\n";
    }

    StartThriftServer();
    int port = get_runtime_port();

    // The CLI reads the commands from a file in memory, which leaves nothing on the
    // disk if this process is killed. Hosts with vm.memfd_noexec=2 want the flag,
    // and Linux before 6.3 does not know it.
    int fd = memfd_create("p4sim-cli", MFD_NOEXEC_SEAL);
    if (fd < 0 && errno == EINVAL)
    {
        fd = memfd_create("p4sim-cli", 0);
    }
    std::string text = input.str();
    if (fd < 0 || write(fd, text.data(), text.size()) != static_cast<ssize_t>(text.size()) ||
        lseek(fd, 0, SEEK_SET) != 0)
    {
        NS_FATAL_ERROR("Switch ID " << m_p4SwitchId
                                    << ": cannot pass the flow table to the runtime CLI");
    }
    // The encoding lets the CLI read bytes that are not UTF-8: it reads the commands
    // in blocks, so such a byte would end it before the commands above run
    std::string cmd = "PYTHONIOENCODING=utf-8:surrogateescape " + m_thriftCommand +
                      " --thrift-port " + std::to_string(port);
    if (!m_thriftAddress.empty())
    {
        cmd += " --thrift-ip " + m_thriftAddress; // otherwise the CLI connects to localhost
    }
    NS_LOG_DEBUG("Executing CLI command: " << cmd);
    // With a clock per thread, sample this event's time for the CLI unless
    // another system runs it. In that case the CLI reads the last sample.
    SimulationNow();
    std::string output = RunWithInput(cmd, fd);
    close(fd);
    return ReportCliErrors(commandsFile, commands, output) ? 1 : 0;
}

uint64_t
P4ProgramCore::GetTimeStamp()
{
    return SimulationNow().GetNanoSeconds() - m_startTimestamp;
}

Time
P4ProgramCore::SimulationNow()
{
    if (!m_threadClocks)
    {
        return Simulator::Now();
    }
    if (IsOutsideOwnEvents())
    {
        return TimeStep(m_clock.load(std::memory_order_relaxed));
    }
    Time now = Simulator::Now();
    m_clock.store(now.GetTimeStep(), std::memory_order_relaxed);
    return now;
}

bool
P4ProgramCore::HasThreadClocks() const
{
    return m_threadClocks;
}

bool
P4ProgramCore::IsOutsideOwnEvents() const
{
    if (GetRuntimeCallProgram() != nullptr)
    {
        return true;
    }
    if (!m_threadClocks)
    {
        return false;
    }
    // An event of a node of another system runs in another thread. An event
    // without a node runs while the threads of the systems wait.
    const uint32_t context = Simulator::GetContext();
    if (context == m_nodeId)
    {
        return false; // an event of the switch itself, the usual caller
    }
    Ptr<Node> node = m_switchNetDevice ? m_switchNetDevice->GetNode() : nullptr;
    if (context == Simulator::NO_CONTEXT || !node || context >= NodeList::GetNNodes())
    {
        return false;
    }
    return NodeList::GetNode(context)->GetSystemId() != node->GetSystemId();
}

int
P4ProgramCore::receive_(uint32_t port_num, const char* buffer, int len)
{
    NS_LOG_FUNCTION("Ignoring packet passed to BMv2's receive hook. P4sim has no BMv2 ports.");
    return 0;
}

void
P4ProgramCore::start_and_return_()
{
    NS_LOG_FUNCTION("Switch begin to start.");
}

void
P4ProgramCore::swap_notify_()
{
    NS_LOG_FUNCTION("P4 switch has been notified of a config swap.");
}

P4ProgramCore::PhvField
P4ProgramCore::FindField(bm::PHV* phv, const std::string& name)
{
    PhvField found;
    if (name.empty() || !phv->has_field(name))
    {
        return found;
    }
    // The name may be an alias (intrinsic_metadata.ingress_global_timestamp is
    // standard_metadata.ingress_global_timestamp): find the field's header
    const bm::Field& field = phv->get_field(name);
    int index = 0;
    for (auto it = phv->header_begin(); it != phv->header_end(); ++it, ++index)
    {
        int offset = it->get_field_offset(field);
        if (offset >= 0)
        {
            found.header = index;
            found.offset = offset;
            return found;
        }
    }
    return found;
}

P4ProgramCore::PhvField
P4ProgramCore::Required(PhvField field, std::string_view name) const
{
    NS_ABORT_MSG_IF(!field.Exists(),
                    "Switch ID " << m_p4SwitchId << ": the P4 program has no field " << name);
    return field;
}

void
P4ProgramCore::AddThriftServices()
{
}

std::string
P4ProgramCore::FindMetadataField(const std::string& config,
                                 const std::string& name,
                                 const std::string& attribute,
                                 std::string* field)
{
    // P4c puts the fields of the user metadata into the header "scalars", named
    // "<struct type>.<field>" (meta.rank of a struct metadata_t: metadata_t.rank),
    // next to its temporaries (tmp_0, ...), which have no dot. In a PSA program the
    // ingress and the egress share the fields of a user metadata type. p4c-bm2-psa
    // also puts copies of the PSA standard metadata there
    // (psa_ingress_output_metadata_t.egress_port), which nothing reads or writes:
    // the program uses the headers of those types (psa_ingress_output_metadata).
    Json::Value root;
    Json::CharReaderBuilder reader;
    std::string errors;
    std::istringstream stream(config);
    if (!Json::parseFromStream(reader, stream, &root, &errors))
    {
        return "cannot read the P4 program: " + errors;
    }
    std::string scalarsType;
    std::set<std::string> headerTypes; // the types of the other headers
    for (const Json::Value& header : root["headers"])
    {
        if (header["name"].asString() == "scalars")
        {
            scalarsType = header["header_type"].asString();
        }
        else
        {
            headerTypes.insert(header["header_type"].asString());
        }
    }
    std::vector<std::pair<std::string, int>> matches; // name, bits
    std::string fields;                               // the metadata fields, for the message
    const std::string suffix = "." + name;
    for (const Json::Value& type : root["header_types"])
    {
        if (type["name"].asString() != scalarsType)
        {
            continue;
        }
        for (const Json::Value& f : type["fields"])
        {
            std::string candidate = f[0].asString();
            const size_t dot = candidate.find('.');
            if (dot == std::string::npos)
            {
                continue; // a temporary or padding
            }
            if (headerTypes.count(candidate.substr(0, dot)))
            {
                continue; // a copy of a header's field (PSA standard metadata)
            }
            fields += (fields.empty() ? "" : ", ") + candidate;
            bool endsWith =
                candidate.size() > suffix.size() &&
                candidate.compare(candidate.size() - suffix.size(), suffix.size(), suffix) == 0;
            if (candidate == name || endsWith)
            {
                matches.emplace_back(candidate, f[1].asInt());
            }
        }
    }
    if (matches.empty())
    {
        return "the P4 program has no metadata field \"" + name + "\" for " + attribute +
               "; its metadata fields: " + (fields.empty() ? std::string("none") : fields);
    }
    if (matches.size() > 1)
    {
        std::string names;
        for (const auto& m : matches)
        {
            names += (names.empty() ? "" : ", ") + m.first;
        }
        return "several metadata fields match " + attribute + " \"" + name + "\": " + names +
               "; give the full name";
    }
    if (matches[0].second > 64)
    {
        return "the field " + matches[0].first + " (" + attribute + ") has " +
               std::to_string(matches[0].second) + " bits, at most 64";
    }
    *field = "scalars." + matches[0].first;
    return "";
}

} // namespace ns3
