// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2025 TU Dresden. Author: Mingyu Ma <mingyu.ma@tu-dresden.de>

/*
 * P4Controller: flow entries, action profiles, meter arrays and mirroring
 * sessions on a v1model switch; flow entries on PSA, PNA and the pipeline core,
 * and mirroring sessions on PSA. Every change is read back from the switch
 * through the BMv2 runtime API or, for mirroring sessions, the API of the P4
 * core. Also the commands that simple_switch_CLI adds to the runtime CLI, through
 * the "simple_switch" Thrift service, and those of psa_switch_CLI on a PSA switch,
 * through the "psa_switch" service. Switches that start their Thrift servers in
 * several threads at once each serve their own services. The server of a
 * destroyed switch closes its connections and its port, and one that cannot
 * take a client ends the process with a message. A client that stops in the
 * middle of a call holds up no other switch, and a switch stops its server
 * also while a client does not read a reply. ThriftAddress chooses the address
 * that the server listens on.
 */

#include "run-in-child.h"

#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/p4-controller.h"
#include "ns3/p4-core-v1model.h"
#include "ns3/p4-runtime-api.h"
#include "ns3/p4-switch-net-device.h"
#include "ns3/p4sim-ns3-compat.h"
#include "ns3/test.h"

#include <algorithm>
#include <arpa/inet.h>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <future>
#include <memory>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <sys/resource.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace ns3;

namespace
{

/// Test case that destroys the simulator in DoTeardown(), also after a failed assertion
class P4TestCase : public TestCase
{
  protected:
    using TestCase::TestCase;

    void DoTeardown() override
    {
        Simulator::Destroy();
    }
};

/// An initialized switch without ports, of the architecture \p arch (P4SwitchArch).
/// An empty \p flowTable loads none.
Ptr<P4SwitchNetDevice>
CreateSwitch(const std::string& json,
             const std::string& flowTable,
             uint32_t arch = P4SWITCH_ARCH_V1MODEL)
{
    Ptr<Node> node = CreateObject<Node>();
    Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
    sw->SetAttribute("P4SwitchArch", UintegerValue(arch));
    sw->SetAttribute("JsonPath", StringValue(json));
    sw->SetAttribute("FlowTablePath", StringValue(flowTable));
    sw->SetAttribute("BmLogLevel", StringValue("off"));
    node->AddDevice(sw);
    sw->Initialize();
    return sw;
}

/// Runs the shell command \p cmd; returns what it prints
std::string
RunCommand(const std::string& cmd)
{
    std::string out;
    FILE* pipe = popen(cmd.c_str(), "r");
    if (pipe == nullptr)
    {
        return out;
    }
    char buffer[256];
    while (fgets(buffer, sizeof(buffer), pipe) != nullptr)
    {
        out += buffer;
    }
    pclose(pipe);
    return out;
}

/// Runs \p cli (simple_switch_CLI, psa_switch_CLI) with \p commands on \p thriftPort;
/// returns what it prints
std::string
RunCli(const std::string& cli, int thriftPort, const std::vector<std::string>& commands)
{
    std::string cmd = "printf '%s\\n'";
    for (const std::string& command : commands)
    {
        cmd += " '" + command + "'";
    }
    return RunCommand(cmd + " | " + cli + " --thrift-port " + std::to_string(thriftPort) + " 2>&1");
}

/**
 * Deletes mirroring session \p session through the "psa_switch" Thrift service,
 * then gets and deletes it again; returns one line per call. It uses a Thrift
 * client of its own, because psa_switch_CLI's mirroring_delete calls an RPC that
 * the service does not have (BMv2 1.15.9). The client finds the Thrift modules as
 * psa_switch_CLI does, in the folder that the CLI adds to sys.path, so BMv2's Python
 * environment does not have to be active.
 */
std::string
DeletePsaMirroringSession(int thriftPort, int session)
{
    const std::string script = R"py(
import re, shutil, sys
for line in open(shutil.which("psa_switch_CLI") or "/dev/null"):
    folder = re.match(r"sys\.path\.append\(.(.+).\)", line.strip())
    if folder:
        sys.path.append(folder.group(1))
from thrift.protocol import TBinaryProtocol, TMultiplexedProtocol
from thrift.transport import TSocket, TTransport
from pswitch_runtime import PsaSwitch
from pswitch_runtime.ttypes import InvalidMirroringOperation
transport = TTransport.TBufferedTransport(TSocket.TSocket("localhost", int(sys.argv[1])))
transport.open()
client = PsaSwitch.Client(TMultiplexedProtocol.TMultiplexedProtocol(
    TBinaryProtocol.TBinaryProtocol(transport), "psa_switch"))
for rpc in [client.mirroring_session_delete, client.mirroring_session_get,
            client.mirroring_session_delete]:
    try:
        rpc(int(sys.argv[2]))
        print(rpc.__name__, "ok")
    except InvalidMirroringOperation as e:
        print(rpc.__name__, "error", e.code)
)py";
    return RunCommand("python3 -c '" + script + "' " + std::to_string(thriftPort) + " " +
                      std::to_string(session) + " 2>&1");
}

/**
 * The command of a client that calls one RPC of a Thrift service on \p thriftPort:
 * bm_get_config of "standard" (what the runtime CLIs call first), or
 * get_time_elapsed_us of "simple_switch" or "psa_switch". It prints "ok", "error
 * <message>" (the service answered with an exception), "cannot connect", or
 * "closed" (the server closed the connection). With \p goFile, it prints
 * "connected" once it is, and calls when that file exists, or after 30 s at the
 * latest, so that a test that fails does not leave it waiting. The client finds
 * BMv2's Python modules as \p cli does (see DeletePsaMirroringSession()).
 */
std::string
ThriftCallCommand(const std::string& cli,
                  int thriftPort,
                  const std::string& service,
                  const std::string& goFile = "")
{
    const std::string script = R"py(
import logging, os, re, shutil, sys, time
logging.disable(logging.CRITICAL)
for line in open(shutil.which(sys.argv[1]) or "/dev/null"):
    folder = re.match(r"sys\.path\.append\(.(.+).\)", line.strip())
    if folder:
        sys.path.append(folder.group(1))
from thrift.Thrift import TApplicationException
from thrift.protocol import TBinaryProtocol, TMultiplexedProtocol
from thrift.transport import TSocket, TTransport
service = sys.argv[3]
if service == "standard":
    from bm_runtime.standard import Standard as Service
    call = lambda client: client.bm_get_config()
elif service == "simple_switch":
    from sswitch_runtime import SimpleSwitch as Service
    call = lambda client: client.get_time_elapsed_us()
else:
    from pswitch_runtime import PsaSwitch as Service
    call = lambda client: client.get_time_elapsed_us()
transport = TTransport.TBufferedTransport(TSocket.TSocket("localhost", int(sys.argv[2])))
try:
    transport.open()
except TTransport.TTransportException:
    print("cannot connect")
    sys.exit()
client = Service.Client(TMultiplexedProtocol.TMultiplexedProtocol(
    TBinaryProtocol.TBinaryProtocol(transport), service))
if len(sys.argv) > 4:
    print("connected", flush=True)
    for _ in range(3000):
        if os.path.exists(sys.argv[4]):
            break
        time.sleep(0.01)
try:
    call(client)
    print("ok")
except TApplicationException as e:
    print("error", e.message)
except (TTransport.TTransportException, OSError):
    print("closed")
)py";
    return "python3 -W ignore -c '" + script + "' " + cli + " " + std::to_string(thriftPort) + " " +
           service + (goFile.empty() ? "" : " " + goFile) + " 2>&1";
}

/// Calls one RPC of a Thrift service; returns what the client prints (ThriftCallCommand())
std::string
CallThrift(const std::string& cli, int thriftPort, const std::string& service)
{
    return RunCommand(ThriftCallCommand(cli, thriftPort, service));
}

/// A client of ThriftCallCommand() that connects now and calls later
class LaterThriftCall
{
  public:
    /**
     * Starts the client and waits until it is connected (Connected())
     * \param cli the runtime CLI whose Python modules the client uses
     * \param thriftPort the Thrift port
     * \param service the Thrift service
     * \param goFile the client calls when this file exists
     */
    LaterThriftCall(const std::string& cli,
                    int thriftPort,
                    const std::string& service,
                    const std::string& goFile)
        : m_pipe(popen(ThriftCallCommand(cli, thriftPort, service, goFile).c_str(), "r"))
    {
        char line[256];
        if (m_pipe != nullptr && fgets(line, sizeof(line), m_pipe) != nullptr)
        {
            m_output = line;
        }
    }

    ~LaterThriftCall()
    {
        if (m_pipe != nullptr)
        {
            pclose(m_pipe);
        }
    }

    LaterThriftCall(const LaterThriftCall&) = delete;
    LaterThriftCall& operator=(const LaterThriftCall&) = delete;

    /// @return whether the client connected
    bool Connected() const
    {
        return m_output == "connected\n";
    }

    /// @return what the client printed: after "connected", the result of its call
    std::string Finish()
    {
        if (m_pipe != nullptr)
        {
            char buffer[256];
            while (fgets(buffer, sizeof(buffer), m_pipe) != nullptr)
            {
                m_output += buffer;
            }
            pclose(m_pipe);
            m_pipe = nullptr;
        }
        return m_output;
    }

  private:
    FILE* m_pipe;         ///< the client's output
    std::string m_output; ///< what it printed so far
};

/**
 * A TCP connection to \p address (an IPv4 address) on \p port; -1 if it fails.
 * A \p receiveBuffer other than 0 is the size of its receive buffer, in bytes.
 */
int
ConnectTcp(const std::string& address, int port, int receiveBuffer = 0)
{
    const int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(static_cast<uint16_t>(port));
    if (fd < 0 ||
        (receiveBuffer > 0 &&
         setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &receiveBuffer, sizeof(receiveBuffer)) != 0) ||
        inet_pton(AF_INET, address.c_str(), &to.sin_addr) != 1 ||
        connect(fd, reinterpret_cast<sockaddr*>(&to), sizeof(to)) != 0)
    {
        if (fd >= 0)
        {
            close(fd);
        }
        return -1;
    }
    return fd;
}

/**
 * The bytes of a call of \p method, which takes no arguments, of the "standard"
 * Thrift service, as the runtime CLIs send it (TBinaryProtocol through
 * TMultiplexedProtocol): with \p complete, the whole call; otherwise only its
 * header, as a client that stops in the middle of the call sends it
 */
std::string
StandardCall(const std::string& method, bool complete)
{
    std::string bytes;
    auto put32 = [&bytes](uint32_t value) {
        value = htonl(value);
        bytes.append(reinterpret_cast<const char*>(&value), 4);
    };
    const std::string name = "standard:" + method;
    put32(0x80010001); // version 1, T_CALL
    put32(static_cast<uint32_t>(name.size()));
    bytes += name;
    put32(1); // the sequence number
    if (complete)
    {
        bytes += '\0'; // the arguments: none, T_STOP
    }
    return bytes;
}

/// Whether the server answers a call on \p fd with a reply within \p timeout
bool
ReadsReply(int fd, std::chrono::milliseconds timeout)
{
    pollfd readable{fd, POLLIN, 0};
    uint32_t head = 0;
    return poll(&readable, 1, static_cast<int>(timeout.count())) == 1 &&
           recv(fd, &head, sizeof(head), MSG_WAITALL) == sizeof(head) &&
           ntohl(head) == 0x80010002; // version 1, T_REPLY
}

/**
 * Waits until a call holds the lock of the Thrift services of the switch with
 * Thrift port \p port: a call on a new connection then gets no answer within
 * 500 ms. Returns that connection, whose call waits for the lock, or -1 if the
 * calls within 10 s got answers.
 */
int
ConnectWhileInCall(int port)
{
    const std::string call = StandardCall("bm_get_config_md5", true);
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < end)
    {
        const int fd = ConnectTcp("127.0.0.1", port);
        if (fd < 0)
        {
            return -1;
        }
        pollfd answer{fd, POLLIN, 0};
        if (send(fd, call.data(), call.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(call.size()) &&
            poll(&answer, 1, 500) == 0)
        {
            return fd;
        }
        close(fd);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return -1;
}

/**
 * The local addresses that listen on TCP port \p port, in hexadecimal as
 * /proc/net/tcp and /proc/net/tcp6 write them: 0100007F is 127.0.0.1, eight
 * or 32 zeros the address of all interfaces
 */
std::vector<std::string>
ListeningAddresses(int port)
{
    char suffix[8];
    std::snprintf(suffix, sizeof(suffix), ":%04X", port);
    std::vector<std::string> addresses;
    for (const char* table : {"/proc/net/tcp", "/proc/net/tcp6"})
    {
        std::ifstream in(table);
        std::string line;
        std::getline(in, line); // the header
        while (std::getline(in, line))
        {
            std::istringstream fields(line);
            std::string slot;
            std::string local;
            std::string remote;
            std::string state;
            fields >> slot >> local >> remote >> state;
            if (state == "0A" && local.size() > 5 && local.substr(local.size() - 5) == suffix)
            {
                addresses.push_back(local.substr(0, local.size() - 5)); // LISTEN
            }
        }
    }
    return addresses;
}

/// Action data with a single value
bm::ActionData
OneValue(uint32_t value)
{
    bm::ActionData data;
    data.push_back_action_data(bm::Data(value));
    return data;
}

} // namespace

/**
 * \ingroup p4sim-tests
 * Flow entries: the flow table file is loaded (Thrift and simple_switch_CLI),
 * then an entry is added, modified and deleted.
 */
class P4ControllerFlowEntryTestCase : public P4TestCase
{
  public:
    P4ControllerFlowEntryTestCase()
        : P4TestCase("Flow entries: load, add, modify, delete")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Ptr<P4SwitchNetDevice> sw =
            CreateSwitch(CreateDataDirFilename("p4src/simple_v1model/simple_v1model.json"),
                         CreateDataDirFilename("p4src/simple_v1model/flowtable_0.txt"));
        P4Controller controller;
        controller.RegisterSwitch(sw);
        const std::string table = "MyIngress.ipv4_nhop";
        NS_TEST_ASSERT_MSG_EQ(controller.GetTableEntryCount(0, table), 2, "Flow table not loaded");
        NS_TEST_ASSERT_MSG_EQ(controller.GetTableEntryCount(0, "MyIngress.arp_simple"),
                              2,
                              "Flow table not loaded");

        // Add 10.1.1.5 -> drop
        std::vector<bm::MatchKeyParam> key = {
            bm::MatchKeyParam(bm::MatchKeyParam::Type::EXACT, std::string("\x0a\x01\x01\x05", 4))};
        bm::entry_handle_t handle = 0;
        controller.AddFlowEntry(0, table, key, "MyIngress.drop", bm::ActionData(), handle);
        NS_TEST_ASSERT_MSG_EQ(controller.GetTableEntryCount(0, table), 3, "Entry not added");

        // Modify it to ipv4_forward(00:00:00:00:00:09, port 2) and read it back
        bm::ActionData forward;
        forward.push_back_action_data(bm::Data(0x9));
        forward.push_back_action_data(bm::Data(2));
        controller.ModifyFlowEntry(0, table, handle, "MyIngress.ipv4_forward", std::move(forward));
        bm::MatchTable::Entry e;
        bool found = sw->GetV1ModelCore()->mt_get_entry(0, table, handle, &e) ==
                     bm::MatchErrorCode::SUCCESS;
        NS_TEST_EXPECT_MSG_EQ(found && e.action_fn &&
                                  e.action_fn->get_name() == "MyIngress.ipv4_forward",
                              true,
                              "Action not modified");
        NS_TEST_EXPECT_MSG_EQ(found && e.action_data.size() == 2 &&
                                  e.action_data.get(1).get<uint32_t>() == 2,
                              true,
                              "Port not modified");

        controller.DeleteFlowEntry(0, table, handle);
        NS_TEST_EXPECT_MSG_EQ(controller.GetTableEntryCount(0, table), 2, "Entry not deleted");
    }
};

/**
 * \ingroup p4sim-tests
 * Action profile with a selector: members are added, modified, grouped and
 * deleted.
 */
class P4ControllerActionProfileTestCase : public P4TestCase
{
  public:
    P4ControllerActionProfileTestCase()
        : P4TestCase("Action profile: add, modify, group, delete members")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Ptr<P4SwitchNetDevice> sw =
            CreateSwitch(CreateDataDirFilename("p4src/action_profile_v1model/action-profile.json"),
                         "");
        P4Controller controller;
        controller.RegisterSwitch(sw);
        P4CoreV1model* core = sw->GetV1ModelCore();
        const std::string profile = "action_profile_1"; // has a selector, so it has groups

        bm::ActionProfile::mbr_hdl_t m1 = 0;
        bm::ActionProfile::mbr_hdl_t m2 = 0;
        controller.AddActionProfileMember(0, profile, "cIngress.foo1", OneValue(0x0a0a0a01), m1);
        controller.AddActionProfileMember(0, profile, "cIngress.foo1", OneValue(0x0a0a0a02), m2);
        NS_TEST_ASSERT_MSG_EQ(controller.GetActionProfileMembers(0, profile).size(),
                              2u,
                              "Members not added");
        NS_TEST_ASSERT_MSG_NE(m1, m2, "Both members got the same handle");

        // Modify m2 to foo2(10.10.10.3) and read it back
        controller.ModifyActionProfileMember(0, profile, m2, "cIngress.foo2", OneValue(0x0a0a0a03));
        bm::ActionProfile::Member m;
        bool found =
            core->mt_act_prof_get_member(0, profile, m2, &m) == bm::MatchErrorCode::SUCCESS;
        NS_TEST_EXPECT_MSG_EQ(found && m.action_fn && m.action_fn->get_name() == "cIngress.foo2",
                              true,
                              "Action not modified");
        NS_TEST_EXPECT_MSG_EQ(found && m.action_data.size() == 1 &&
                                  m.action_data.get(0).get<uint32_t>() == 0x0a0a0a03u,
                              true,
                              "Action data not modified");

        // Put m1 into a new group and read the group back
        bm::ActionProfile::grp_hdl_t grp = 0;
        controller.CreateActionProfileGroup(0, profile, &grp);
        controller.AddMemberToGroup(0, profile, m1, grp);
        bm::ActionProfile::Group g;
        found = core->mt_act_prof_get_group(0, profile, grp, &g) == bm::MatchErrorCode::SUCCESS;
        NS_TEST_EXPECT_MSG_EQ(found && g.mbr_handles.size() == 1 && g.mbr_handles[0] == m1,
                              true,
                              "The group should hold exactly m1");

        controller.DeleteActionProfileMember(0, profile, m2);
        NS_TEST_EXPECT_MSG_EQ(controller.GetActionProfileMembers(0, profile).size(),
                              1u,
                              "Member not deleted");
    }
};

/**
 * \ingroup p4sim-tests
 * Flow entries on a switch of another architecture: an entry is added, read
 * back, modified and deleted. The controller programs of PSA and PNA have the
 * table of the v1model one, which the pipeline core runs.
 */
class P4ControllerArchFlowEntryTestCase : public P4TestCase
{
  public:
    /**
     * \param archName the name of the architecture, for the test name
     * \param arch the P4SwitchArch of the switch
     * \param program the BMv2 JSON in p4src/controller
     * \param control the control that holds the table
     */
    P4ControllerArchFlowEntryTestCase(const std::string& archName,
                                      uint32_t arch,
                                      const std::string& program,
                                      const std::string& control)
        : P4TestCase("Flow entries on " + archName + ": add, modify, delete"),
          m_arch(arch),
          m_program(program),
          m_control(control)
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Ptr<P4SwitchNetDevice> sw =
            CreateSwitch(CreateDataDirFilename("p4src/controller/" + m_program), "", m_arch);
        P4Controller controller;
        controller.RegisterSwitch(sw);
        if (sw->GetCore() == nullptr)
        {
            NS_TEST_ASSERT_MSG_NE(sw->GetCore(), nullptr, "The switch has no core");
            return;
        }
        P4RuntimeApi api(*sw->GetCore());
        const std::string table = m_control + ".mac_port";
        NS_TEST_ASSERT_MSG_EQ(controller.GetTableEntryCount(0, table), 0, "Table not empty");

        // Add 00:00:00:00:00:02 -> to_port(2) and read it back
        std::vector<bm::MatchKeyParam> key = {
            bm::MatchKeyParam(bm::MatchKeyParam::Type::EXACT, std::string("\0\0\0\0\0\x02", 6))};
        bm::entry_handle_t handle = 0;
        controller.AddFlowEntry(0, table, key, m_control + ".to_port", OneValue(2), handle);
        NS_TEST_ASSERT_MSG_EQ(controller.GetTableEntryCount(0, table), 1, "Entry not added");
        bm::MatchTable::Entry e;
        NS_TEST_ASSERT_MSG_EQ(api.GetEntry(table, handle, &e), 0, "Entry not found");
        NS_TEST_EXPECT_MSG_EQ(e.action_fn && e.action_fn->get_name() == m_control + ".to_port",
                              true,
                              "Wrong action");
        NS_TEST_EXPECT_MSG_EQ(
            (e.action_data.size() == 1 && e.action_data.get(0).get<uint32_t>() == 2),
            true,
            "Wrong port");

        // Modify it to drop, then delete it
        controller.ModifyFlowEntry(0, table, handle, m_control + ".drop", bm::ActionData());
        NS_TEST_ASSERT_MSG_EQ(api.GetEntry(table, handle, &e), 0, "Entry lost");
        NS_TEST_EXPECT_MSG_EQ(e.action_fn && e.action_fn->get_name() == m_control + ".drop",
                              true,
                              "Action not modified");
        controller.DeleteFlowEntry(0, table, handle);
        NS_TEST_EXPECT_MSG_EQ(controller.GetTableEntryCount(0, table), 0, "Entry not deleted");
    }

    uint32_t m_arch;       ///< P4SwitchArch of the switch
    std::string m_program; ///< BMv2 JSON in p4src/controller
    std::string m_control; ///< the control that holds the table
};

/**
 * \ingroup p4sim-tests
 * Meter arrays: the rates of one meter are set, read and reset, and the other
 * meters of the array keep no rates. P4Controller and P4RuntimeApi read the same
 * rates; a failed read gives none. The index is an int, which the old overloads
 * (SetMeterRates() with a size_t) did not accept.
 */
class P4ControllerMeterTestCase : public P4TestCase
{
  public:
    P4ControllerMeterTestCase()
        : P4TestCase("Meter array: set, read, reset the rates of one meter")
    {
    }

  private:
    /// Whether \p read holds the two rates of \p expected
    static bool SameRates(const std::vector<bm::Meter::rate_config_t>& read,
                          const std::vector<bm::Meter::rate_config_t>& expected)
    {
        return read.size() == 2 && read[0].info_rate == expected[0].info_rate &&
               read[0].burst_size == expected[0].burst_size &&
               read[1].info_rate == expected[1].info_rate &&
               read[1].burst_size == expected[1].burst_size;
    }

    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Ptr<P4SwitchNetDevice> sw =
            CreateSwitch(CreateDataDirFilename("p4src/controller/controller_v1model.json"), "");
        P4Controller controller;
        controller.RegisterSwitch(sw);
        P4RuntimeApi api(*sw->GetCore());
        const std::string meter = "MyIngress.port_meter"; // 4 meters, packets

        // Committed and peak rate (packets per microsecond) and burst sizes of meter 2
        const std::vector<bm::Meter::rate_config_t> rates = {
            bm::Meter::rate_config_t::make(0.001, 10),
            bm::Meter::rate_config_t::make(0.002, 20)};
        controller.MeterSetRates(0, meter, 2, rates);
        std::vector<bm::Meter::rate_config_t> read;
        NS_TEST_ASSERT_MSG_EQ(api.MeterGetRates(meter, 2, &read), 0, "Cannot read meter 2");
        NS_TEST_EXPECT_MSG_EQ(SameRates(read, rates), true, "Meter 2 has other rates");
        controller.MeterGetRates(0, meter, 2, &read);
        NS_TEST_EXPECT_MSG_EQ(SameRates(read, rates),
                              true,
                              "P4Controller reads other rates of meter 2");
        NS_TEST_ASSERT_MSG_EQ(api.MeterGetRates(meter, 1, &read), 0, "Cannot read meter 1");
        NS_TEST_EXPECT_MSG_EQ(read.size(), 0u, "Meter 1 got rates too");

        // Failed reads: no such meter, an index past the end, no such switch
        read = rates;
        controller.MeterGetRates(0, "MyIngress.none", 2, &read);
        NS_TEST_EXPECT_MSG_EQ(read.size(), 0u, "Rates of a meter that does not exist");
        read = rates;
        controller.MeterGetRates(0, meter, 4, &read);
        NS_TEST_EXPECT_MSG_EQ(read.size(), 0u, "Rates of a meter past the end");
        read = rates;
        controller.MeterGetRates(1, meter, 2, &read);
        NS_TEST_EXPECT_MSG_EQ(read.size(), 0u, "Rates of a switch that does not exist");

        controller.MeterResetRates(0, meter, 2);
        NS_TEST_ASSERT_MSG_EQ(api.MeterGetRates(meter, 2, &read), 0, "Cannot read meter 2");
        NS_TEST_EXPECT_MSG_EQ(read.size(), 0u, "Meter 2 not reset");
        read = rates;
        controller.MeterGetRates(0, meter, 2, &read);
        NS_TEST_EXPECT_MSG_EQ(read.size(), 0u, "P4Controller reads rates of a reset meter");
    }
};

/**
 * \ingroup p4sim-tests
 * A call of P4RuntimeApi with a null output argument fails (-1) and leaves the
 * switch as it was, also through P4Controller.
 */
class P4RuntimeApiNullOutputTestCase : public P4TestCase
{
  public:
    P4RuntimeApiNullOutputTestCase()
        : P4TestCase("P4RuntimeApi: a null output argument gives -1")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Ptr<P4SwitchNetDevice> sw =
            CreateSwitch(CreateDataDirFilename("p4src/controller/controller_v1model.json"), "");
        Ptr<P4SwitchNetDevice> profileSw =
            CreateSwitch(CreateDataDirFilename("p4src/action_profile_v1model/action-profile.json"),
                         "");
        P4RuntimeApi api(*sw->GetCore());
        P4RuntimeApi profileApi(*profileSw->GetCore());
        const std::string table = "MyIngress.mac_port";
        std::vector<bm::MatchKeyParam> key = {
            bm::MatchKeyParam(bm::MatchKeyParam::Type::EXACT, std::string("\0\0\0\0\0\x02", 6))};

        NS_TEST_EXPECT_MSG_EQ(
            api.AddFlowEntry(table, key, "MyIngress.to_port", OneValue(1), nullptr),
            -1,
            "AddFlowEntry");
        NS_TEST_EXPECT_MSG_EQ(api.GetNumEntries(table), 0, "AddFlowEntry added an entry");
        NS_TEST_EXPECT_MSG_EQ(api.GetEntry(table, 0, nullptr), -1, "GetEntry");
        NS_TEST_EXPECT_MSG_EQ(api.GetDefaultEntry(table, nullptr), -1, "GetDefaultEntry");
        NS_TEST_EXPECT_MSG_EQ(api.GetEntryFromKey(table, key, nullptr), -1, "GetEntryFromKey");
        NS_TEST_EXPECT_MSG_EQ(api.MeterGetRates("MyIngress.port_meter", 0, nullptr),
                              -1,
                              "MeterGetRates");
        NS_TEST_EXPECT_MSG_EQ(api.RegisterRead("MyIngress.none", 0, nullptr), -1, "RegisterRead");
        NS_TEST_EXPECT_MSG_EQ(api.Serialize(nullptr), -1, "Serialize");
        NS_TEST_EXPECT_MSG_EQ(api.GetConfig(nullptr), -1, "GetConfig");

        const std::string profile = "action_profile_1";
        NS_TEST_EXPECT_MSG_EQ(
            profileApi.AddActionProfileMember(profile, "cIngress.foo1", OneValue(1), nullptr),
            -1,
            "AddActionProfileMember");
        NS_TEST_EXPECT_MSG_EQ(profileApi.CreateActionProfileGroup(profile, nullptr),
                              -1,
                              "CreateActionProfileGroup");
        NS_TEST_EXPECT_MSG_EQ(profileApi.GetActionProfileMembers(profile, nullptr),
                              -1,
                              "GetActionProfileMembers");
        std::vector<bm::ActionProfile::Member> members;
        profileApi.GetActionProfileMembers(profile, &members);
        NS_TEST_EXPECT_MSG_EQ(members.size(), 0u, "AddActionProfileMember added a member");

        // P4Controller passes the caller's stream on
        P4Controller controller;
        controller.RegisterSwitch(sw);
        controller.Serialize(0, nullptr);
    }
};

/**
 * \ingroup p4sim-tests
 * Mirroring sessions: added to a port and to a multicast group, read, and
 * deleted, like mirroring_add, mirroring_add_mc, mirroring_get and
 * mirroring_delete of simple_switch_CLI.
 */
class P4ControllerMirroringTestCase : public P4TestCase
{
  public:
    /**
     * \param archName the name of the architecture, for the test name
     * \param arch the P4SwitchArch of the switch
     * \param program the BMv2 JSON in p4src/clone
     */
    P4ControllerMirroringTestCase(const std::string& archName,
                                  uint32_t arch,
                                  const std::string& program)
        : P4TestCase("Mirroring sessions on " + archName + ": add, get, delete"),
          m_arch(arch),
          m_program(program)
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Ptr<P4SwitchNetDevice> sw =
            CreateSwitch(CreateDataDirFilename("p4src/clone/" + m_program), "", m_arch);
        P4Controller controller;
        controller.RegisterSwitch(sw);
        P4SwitchCore* core = sw->GetCore();
        if (core == nullptr)
        {
            NS_TEST_ASSERT_MSG_NE(core, nullptr, "The switch has no core");
            return;
        }

        // Session 5 to port 2, read back from the core
        NS_TEST_ASSERT_MSG_EQ(controller.MirroringAdd(0, 5, 2), true, "Session 5 not added");
        P4SwitchCore::MirroringSessionConfig config{};
        NS_TEST_ASSERT_MSG_EQ(core->GetMirroringSession(5, &config), true, "No session 5");
        NS_TEST_EXPECT_MSG_EQ(config.egress_port_valid && config.egress_port == 2,
                              true,
                              "Session 5 should send its clones to port 2");
        NS_TEST_EXPECT_MSG_EQ(config.mgid_valid, false, "Session 5 has no multicast group");

        // Session 6 to multicast group 3, read back with MirroringGet()
        NS_TEST_ASSERT_MSG_EQ(controller.MirroringAddMc(0, 6, 3), true, "Session 6 not added");
        config = {};
        NS_TEST_ASSERT_MSG_EQ(controller.MirroringGet(0, 6, &config), true, "No session 6");
        NS_TEST_EXPECT_MSG_EQ(config.mgid_valid && config.mgid == 3,
                              true,
                              "Session 6 should send its clones to multicast group 3");
        NS_TEST_EXPECT_MSG_EQ(config.egress_port_valid, false, "Session 6 has no port");

        // Session IDs are 0 to 32767, as in simple_switch
        NS_TEST_EXPECT_MSG_EQ(controller.MirroringAdd(0, 32768, 1), false, "Session ID too big");
        NS_TEST_EXPECT_MSG_EQ(controller.MirroringGet(0, 32768), false, "Session 32768 added");
        NS_TEST_EXPECT_MSG_EQ(controller.MirroringAdd(1, 5, 2), false, "There is no switch 1");

        // Delete session 5: session 6 stays
        NS_TEST_EXPECT_MSG_EQ(controller.MirroringDelete(0, 5), true, "Session 5 not deleted");
        NS_TEST_EXPECT_MSG_EQ(core->GetMirroringSession(5, &config), false, "Session 5 left");
        NS_TEST_EXPECT_MSG_EQ(controller.MirroringGet(0, 5), false, "Session 5 left");
        NS_TEST_EXPECT_MSG_EQ(controller.MirroringDelete(0, 5), false, "Session 5 deleted twice");
        NS_TEST_EXPECT_MSG_EQ(controller.MirroringGet(0, 6), true, "Session 6 deleted too");
    }

    uint32_t m_arch;       ///< P4SwitchArch of the switch
    std::string m_program; ///< BMv2 JSON in p4src/clone
};

/**
 * \ingroup p4sim-tests
 * The commands that simple_switch_CLI adds to the runtime CLI, which use the
 * "simple_switch" Thrift service. The flow table file adds mirroring session 5
 * (port 2), 6 (multicast group 1) and 7, deletes 7 again, gives egress port 1
 * room for one frame and lets port 2 send 100 frames per second. Two frames that
 * the P4 program clones to session 5 show that the clones use the session and
 * that the queues follow these settings. Then simple_switch_CLI reads the
 * sessions and the time of the switch.
 *
 * An idle port sends a frame at once, and a frame waits in the
 * queue only while the port is busy. So the switch's ports send at 1 Gbps, and
 * a first frame, L0, keeps port 1 busy: the first original then waits in the
 * queue, which is full, and the second one is dropped.
 */
class P4SimpleSwitchCliTestCase : public P4TestCase
{
  public:
    P4SimpleSwitchCliTestCase()
        : P4TestCase("simple_switch_CLI: mirroring sessions, queue depth and rate, time")
    {
    }

  private:
    /// Host 0 sends a frame with this EtherType into port 0 (see clone_v1model.p4)
    void Send(uint16_t etherType)
    {
        m_hosts[0]->Send(Create<Packet>(4), Mac48Address("00:00:00:00:00:01"), etherType);
    }

    /// A host received a frame from the switch: note its EtherType and the time
    bool Receive(Ptr<NetDevice> host,
                 Ptr<const Packet> packet,
                 uint16_t protocol,
                 const Address& from,
                 const Address& to,
                 NetDevice::PacketType type)
    {
        auto port = std::find(m_hosts.begin(), m_hosts.end(), host) - m_hosts.begin();
        m_received[port].emplace_back(protocol, Simulator::Now());
        return true;
    }

    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Ptr<Node> switchNode = CreateObject<Node>();
        Ptr<Node> hostNode = CreateObject<Node>();
        Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
        sw->SetAttribute("JsonPath",
                         StringValue(CreateDataDirFilename("p4src/clone/clone_v1model.json")));
        sw->SetAttribute("FlowTablePath",
                         StringValue(CreateDataDirFilename("p4src/clone/flowtable_cli.txt")));
        sw->SetAttribute("FlowTableLoader", StringValue("Cli")); // and starts the Thrift server
        sw->SetAttribute("BmLogLevel", StringValue("off"));
        switchNode->AddDevice(sw);
        for (uint32_t i = 0; i < 3; i++)
        {
            Ptr<SimpleChannel> channel = CreateObject<SimpleChannel>();
            Ptr<SimpleNetDevice> port = CreateObject<SimpleNetDevice>();
            Ptr<SimpleNetDevice> host = CreateObject<SimpleNetDevice>();
            port->SetAddress(Mac48Address::Allocate());
            port->SetAttribute("DataRate", DataRateValue(DataRate("1Gbps")));
            host->SetAddress(Mac48Address::Allocate());
            port->SetChannel(channel);
            host->SetChannel(channel);
            switchNode->AddDevice(port);
            hostNode->AddDevice(host);
            sw->AddBridgePort(port);
            host->SetPromiscReceiveCallback(
                MakeCallback(&P4SimpleSwitchCliTestCase::Receive, this));
            m_hosts.push_back(host);
        }
        sw->Initialize(); // runs simple_switch_CLI with the flow table file

        P4CoreV1model* core = sw->GetV1ModelCore();
        P4SwitchCore::MirroringSessionConfig config{};
        NS_TEST_ASSERT_MSG_EQ(core->GetMirroringSession(5, &config),
                              true,
                              "mirroring_add did not add session 5");
        NS_TEST_EXPECT_MSG_EQ(config.egress_port_valid && config.egress_port == 2 &&
                                  !config.mgid_valid,
                              true,
                              "Session 5 should send its clones to port 2");
        config = {};
        NS_TEST_ASSERT_MSG_EQ(core->GetMirroringSession(6, &config),
                              true,
                              "mirroring_add_mc did not add session 6");
        NS_TEST_EXPECT_MSG_EQ(config.mgid_valid && config.mgid == 1 && !config.egress_port_valid,
                              true,
                              "Session 6 should send its clones to multicast group 1");
        NS_TEST_EXPECT_MSG_EQ(core->GetMirroringSession(7, &config),
                              false,
                              "mirroring_delete did not delete session 7");

        // L0 (not cloned) keeps port 1 busy. Then two frames that are cloned to
        // session 5: the originals go to port 1, the clones to port 2
        Simulator::Schedule(MilliSeconds(1), &P4SimpleSwitchCliTestCase::Send, this, 0x9000);
        Simulator::Schedule(MilliSeconds(1), &P4SimpleSwitchCliTestCase::Send, this, 0x9001);
        Simulator::Schedule(MilliSeconds(1), &P4SimpleSwitchCliTestCase::Send, this, 0x9004);
        Simulator::Stop(Seconds(1));
        Simulator::Run();

        // set_queue_depth 1 1: while port 1 sends L0, its queue holds one frame, so
        // the second original is dropped
        NS_TEST_EXPECT_MSG_EQ(m_received[1].size(),
                              2u,
                              "Port 1 should send L0 and only one original");
        if (m_received[1].size() == 2)
        {
            NS_TEST_EXPECT_MSG_EQ(m_received[1][1].first, 0x9001, "Wrong original on port 1");
        }
        // set_queue_rate 100 2: port 2 sends one frame per 10 ms
        NS_TEST_EXPECT_MSG_EQ(m_received[2].size(), 2u, "Port 2 should send both clones");
        if (m_received[2].size() == 2)
        {
            NS_TEST_EXPECT_MSG_EQ(m_received[2][0].first, 0x9001, "Wrong first clone");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(m_received[2][1].second - m_received[2][0].second,
                                        MilliSeconds(10),
                                        "Port 2 should send the clones 10 ms apart");
        }

        // The clock of the switch is the simulation clock: 1 s since the start
        std::string out = RunCli("simple_switch_CLI",
                                 sw->GetThriftPort(),
                                 {"mirroring_get 5",
                                  "mirroring_get 6",
                                  "mirroring_get 7",
                                  "get_time_elapsed",
                                  "get_time_since_epoch"});
        const std::vector<std::string> expected = {
            "RuntimeCmd: MirroringSessionConfig(port=2, mgid=None)\n",
            "RuntimeCmd: MirroringSessionConfig(port=None, mgid=1)\n",
            "RuntimeCmd: Invalid mirroring operation (SESSION_NOT_FOUND)\n",
            "RuntimeCmd: 1000000\nRuntimeCmd: 1000000\n", // the two times
        };
        for (const std::string& line : expected)
        {
            NS_TEST_EXPECT_MSG_NE(out.find(line),
                                  std::string::npos,
                                  "simple_switch_CLI should print '" << line << "':\n"
                                                                      << out);
        }
    }

    std::vector<Ptr<SimpleNetDevice>> m_hosts;           ///< one per switch port
    std::vector<std::pair<uint16_t, Time>> m_received[3]; ///< (EtherType, time) per port
};

/**
 * \ingroup p4sim-tests
 * The commands that psa_switch_CLI adds to the runtime CLI, which use the
 * "psa_switch" Thrift service, on a PSA switch. The flow table file adds
 * mirroring sessions 5 (port 2) and 6 (multicast group 1), gives every egress
 * queue room for one frame and port 2 room for eight, lets every port send 100
 * frames per second and port 2 send 50, and in its last line sends frames for
 * unknown addresses to port 0. Frames check the queues and the last line. Then
 * psa_switch_CLI reads the sessions and the time of the switch, and a Thrift
 * client deletes a session.
 *
 * As in P4SimpleSwitchCliTestCase, a first frame, L0, keeps port 1 busy, so that
 * the frames after it wait in the queue.
 */
class P4PsaSwitchCliTestCase : public P4TestCase
{
  public:
    P4PsaSwitchCliTestCase()
        : P4TestCase("psa_switch_CLI: mirroring sessions, queue depth and rate, time")
    {
    }

  private:
    /// Host 0 sends a frame with this EtherType to \p dst (see egress_ports_psa.p4)
    void Send(const char* dst, uint16_t etherType)
    {
        m_hosts[0]->Send(Create<Packet>(4), Mac48Address(dst), etherType);
    }

    /// A host received a frame from the switch: note its EtherType and the time
    bool Receive(Ptr<NetDevice> host,
                 Ptr<const Packet> packet,
                 uint16_t protocol,
                 const Address& from,
                 const Address& to,
                 NetDevice::PacketType type)
    {
        auto port = std::find(m_hosts.begin(), m_hosts.end(), host) - m_hosts.begin();
        m_received[port].emplace_back(protocol, Simulator::Now());
        return true;
    }

    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Ptr<Node> switchNode = CreateObject<Node>();
        Ptr<Node> hostNode = CreateObject<Node>();
        Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
        sw->SetAttribute("P4SwitchArch", UintegerValue(P4SWITCH_ARCH_PSA));
        sw->SetAttribute(
            "JsonPath",
            StringValue(CreateDataDirFilename("p4src/egress_ports/egress_ports_psa.json")));
        sw->SetAttribute(
            "FlowTablePath",
            StringValue(CreateDataDirFilename("p4src/egress_ports/flowtable_psa_cli.txt")));
        sw->SetAttribute("FlowTableLoader", StringValue("Cli")); // and starts the Thrift server
        sw->SetAttribute("BmLogLevel", StringValue("off"));
        switchNode->AddDevice(sw);
        for (uint32_t i = 0; i < 3; i++)
        {
            Ptr<SimpleChannel> channel = CreateObject<SimpleChannel>();
            Ptr<SimpleNetDevice> port = CreateObject<SimpleNetDevice>();
            Ptr<SimpleNetDevice> host = CreateObject<SimpleNetDevice>();
            port->SetAddress(Mac48Address::Allocate());
            port->SetAttribute("DataRate", DataRateValue(DataRate("1Gbps")));
            host->SetAddress(Mac48Address::Allocate());
            port->SetChannel(channel);
            host->SetChannel(channel);
            switchNode->AddDevice(port);
            hostNode->AddDevice(host);
            sw->AddBridgePort(port);
            host->SetPromiscReceiveCallback(MakeCallback(&P4PsaSwitchCliTestCase::Receive, this));
            m_hosts.push_back(host);
        }
        sw->Initialize(); // runs psa_switch_CLI with the flow table file

        // Three frames for port 1, the first of them L0; three for port 2; one for
        // an unknown address
        Simulator::Schedule(MilliSeconds(1), [this]() {
            for (uint16_t etherType : {0x9000, 0x9001, 0x9002})
            {
                Send("00:00:00:00:00:01", etherType);
            }
            for (uint16_t etherType : {0x9003, 0x9004, 0x9005})
            {
                Send("00:00:00:00:00:02", etherType);
            }
            Send("00:00:00:00:00:03", 0x9006);
        });
        Simulator::Stop(Seconds(1));
        Simulator::Run();

        // set_queue_depth 1 and set_queue_rate 100: port 1 sends L0, and 10 ms
        // later the frame that waited in its queue. The third frame is dropped
        NS_TEST_EXPECT_MSG_EQ(m_received[1].size(), 2u, "Port 1 should send L0 and one frame");
        if (m_received[1].size() == 2)
        {
            NS_TEST_EXPECT_MSG_EQ(m_received[1][1].first, 0x9001, "Wrong second frame on port 1");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(m_received[1][1].second - m_received[1][0].second,
                                        MilliSeconds(10),
                                        "Port 1 should send its frames 10 ms apart");
        }
        // set_queue_depth 8 2 and set_queue_rate 50 2: port 2 sends all three
        // frames, 20 ms apart
        NS_TEST_EXPECT_MSG_EQ(m_received[2].size(), 3u, "Port 2 should send all three frames");
        for (size_t i = 1; i < m_received[2].size(); i++)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(m_received[2][i].second - m_received[2][i - 1].second,
                                        MilliSeconds(20),
                                        "Port 2 should send its frames 20 ms apart");
        }
        // table_set_default, the last line of the file
        NS_TEST_EXPECT_MSG_EQ(m_received[0].size(),
                              1u,
                              "The frame for an unknown address should leave on port 0");

        // Sessions 7 and 8 (to a port and a multicast group, which no CLI
        // command makes) are added with the API of the device, so mirroring_get
        // reads the sessions of the P4 core. The clock of the switch is the
        // simulation clock: 1 s since the start
        NS_TEST_ASSERT_MSG_EQ(sw->AddMirroringSession(7, 1), true, "Cannot add session 7");
        NS_TEST_ASSERT_MSG_EQ(sw->AddMirroringSession(8, 1, 3), true, "Cannot add session 8");
        std::string out = RunCli("psa_switch_CLI",
                                 sw->GetThriftPort(),
                                 {"mirroring_get 5",
                                  "mirroring_get 6",
                                  "mirroring_get 7",
                                  "mirroring_get 8",
                                  "get_time_elapsed",
                                  "get_time_since_epoch"});
        const std::vector<std::string> expected = {
            "RuntimeCmd: MirroringSessionConfig(port=2, mgid=None)\n",
            "RuntimeCmd: MirroringSessionConfig(port=None, mgid=1)\n",
            "RuntimeCmd: MirroringSessionConfig(port=1, mgid=None)\n",
            "RuntimeCmd: MirroringSessionConfig(port=1, mgid=3)\n",
            "RuntimeCmd: 1000000\nRuntimeCmd: 1000000\n", // the two times
        };
        for (const std::string& line : expected)
        {
            NS_TEST_EXPECT_MSG_NE(out.find(line),
                                  std::string::npos,
                                  "psa_switch_CLI should print '" << line << "':\n"
                                                                  << out);
        }

        // Once session 6 is deleted, getting or deleting it fails with
        // SESSION_NOT_FOUND (1)
        out = DeletePsaMirroringSession(sw->GetThriftPort(), 6);
        NS_TEST_EXPECT_MSG_EQ(out,
                              "mirroring_session_delete ok\n"
                              "mirroring_session_get error 1\n"
                              "mirroring_session_delete error 1\n",
                              "Wrong replies of the psa_switch service");
    }

    std::vector<Ptr<SimpleNetDevice>> m_hosts;            ///< one per switch port
    std::vector<std::pair<uint16_t, Time>> m_received[3]; ///< (EtherType, time) per port
};

/**
 * \ingroup p4sim-tests
 * StartThriftServer: a runtime CLI of your own reads the flow table that the
 * switch loaded in the process. Without the attribute, the in-process load
 * starts no Thrift server; with FlowTableLoader Cli as well, the attribute
 * finds the server of the CLI running and starts no second one (which could
 * not bind the port and would end the process).
 */
class P4StartThriftServerTestCase : public P4TestCase
{
  public:
    P4StartThriftServerTestCase()
        : P4TestCase("StartThriftServer: simple_switch_CLI reads a flow table loaded in the "
                     "process")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        const std::string json = CreateDataDirFilename("p4src/flow_table/flow_table_v1model.json");
        const std::string flowTable = CreateTempDirFilename("flowtable_two.txt");
        std::ofstream(flowTable) << "table_add t_lpm forward 10.0.0.0/8 => 1\n"
                                    "table_add t_lpm forward 10.1.0.0/16 => 2\n";
        auto create = [&](const std::string& loader, bool start) {
            Ptr<Node> node = CreateObject<Node>();
            Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
            sw->SetAttribute("JsonPath", StringValue(json));
            sw->SetAttribute("FlowTablePath", StringValue(flowTable));
            sw->SetAttribute("FlowTableLoader", StringValue(loader));
            sw->SetAttribute("StartThriftServer", BooleanValue(start));
            node->AddDevice(sw);
            sw->Initialize();
            return sw;
        };
        Ptr<P4SwitchNetDevice> plain = create("Auto", false);
        Ptr<P4SwitchNetDevice> started = create("Auto", true);
        Ptr<P4SwitchNetDevice> cli = create("Cli", true);

        NS_TEST_EXPECT_MSG_EQ(plain->GetCore()->IsThriftServerStarted(),
                              false,
                              "The in-process load started the Thrift server");
        for (const auto& sw : {started, cli})
        {
            NS_TEST_ASSERT_MSG_EQ(sw->GetCore()->IsThriftServerStarted(),
                                  true,
                                  "StartThriftServer did not start the server");
            std::string out =
                RunCli("simple_switch_CLI", sw->GetThriftPort(), {"table_num_entries t_lpm"});
            NS_TEST_EXPECT_MSG_NE(out.find("RuntimeCmd: 2\n"),
                                  std::string::npos,
                                  "simple_switch_CLI should count 2 entries:\n"
                                      << out);
        }
    }
};

/**
 * \ingroup p4sim-tests
 * StartThriftServer() of four switches in four threads at once, as a parallel
 * simulator may run them: each switch runs a server of its own, and each port
 * answers on the "simple_switch" service of its switch.
 */
class P4ThriftStartThreadsTestCase : public P4TestCase
{
  public:
    P4ThriftStartThreadsTestCase()
        : P4TestCase("StartThriftServer in several threads at once: every switch serves the "
                     "commands of its target")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        const std::string json = CreateDataDirFilename("p4src/flow_table/flow_table_v1model.json");
        std::vector<Ptr<P4SwitchNetDevice>> switches;
        for (int i = 0; i < 4; i++)
        {
            switches.push_back(CreateSwitch(json, ""));
        }
        std::vector<std::thread> threads;
        for (const auto& sw : switches)
        {
            threads.emplace_back([core = sw->GetCore()]() { core->StartThriftServer(); });
        }
        for (std::thread& thread : threads)
        {
            thread.join();
        }
        for (const auto& sw : switches)
        {
            NS_TEST_EXPECT_MSG_EQ(
                CallThrift("simple_switch_CLI", sw->GetThriftPort(), "simple_switch"),
                "ok\n",
                "The simple_switch service of port " << sw->GetThriftPort() << " should answer");
        }
    }
};

/**
 * \ingroup p4sim-tests
 * The Thrift server of a switch stops with the switch. No client may reach the
 * freed switch (when BMv2's server kept running, the test runner died with
 * SIGSEGV): neither one that connected before and calls after, nor a runtime
 * CLI that comes after. Before, the CLI reads the clock of the switch, and a
 * Thrift call of each service succeeds; after, a connection opened before is
 * closed, and the CLI and a new client cannot connect.
 */
class P4DestroyedSwitchThriftTestCase : public P4TestCase
{
  public:
    /**
     * \param archName "v1model" or "psa"
     * \param arch P4SwitchArch
     * \param cli the runtime CLI of the architecture
     * \param service the Thrift service of the architecture
     * \param json the P4 program, relative to the test directory
     */
    P4DestroyedSwitchThriftTestCase(const std::string& archName,
                                    uint32_t arch,
                                    const std::string& cli,
                                    const std::string& service,
                                    const std::string& json)
        : P4TestCase(cli + ": the Thrift server of a destroyed " + archName +
                     " switch closes its connections and its port"),
          m_arch(arch),
          m_cli(cli),
          m_service(service),
          m_json(json)
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        // No flow table: StartThriftServer starts the server
        Ptr<Node> node = CreateObject<Node>();
        Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
        sw->SetAttribute("P4SwitchArch", UintegerValue(m_arch));
        sw->SetAttribute("JsonPath", StringValue(CreateDataDirFilename(m_json)));
        sw->SetAttribute("StartThriftServer", BooleanValue(true));
        sw->SetAttribute("BmLogLevel", StringValue("off"));
        node->AddDevice(sw);
        sw->Initialize();
        const int port = sw->GetThriftPort();

        std::string out = RunCli(m_cli, port, {"get_time_elapsed"});
        NS_TEST_EXPECT_MSG_NE(out.find("RuntimeCmd: 0\n"),
                              std::string::npos,
                              m_cli << " should read the clock of the switch:\n"
                                    << out);
        const std::vector<std::string> services{"standard", m_service};
        for (const std::string& service : services)
        {
            NS_TEST_EXPECT_MSG_EQ(CallThrift(m_cli, port, service),
                                  "ok\n",
                                  "The " << service << " service should answer");
        }

        // Clients that connect now and call once the switch is destroyed
        const std::string go = CreateTempDirFilename("go");
        std::remove(go.c_str()); // left by an earlier run in the same folder
        std::vector<std::unique_ptr<LaterThriftCall>> later;
        for (const std::string& service : services)
        {
            later.push_back(std::make_unique<LaterThriftCall>(m_cli, port, service, go));
            NS_TEST_ASSERT_MSG_EQ(later.back()->Connected(),
                                  true,
                                  "A client of " << service
                                                 << " did not connect: " << later.back()->Finish());
        }

        sw->Dispose(); // deletes the P4 core and stops its Thrift server
        NS_TEST_ASSERT_MSG_EQ((sw->GetCore() == nullptr), true, "The switch was not destroyed");

        std::ofstream(go).close();
        for (size_t i = 0; i < services.size(); i++)
        {
            NS_TEST_EXPECT_MSG_EQ(later[i]->Finish(),
                                  "connected\nclosed\n",
                                  "The connection to " << services[i]
                                                       << " should be closed with the switch");
        }
        std::remove(go.c_str());
        out = RunCli(m_cli, port, {"get_time_elapsed"});
        NS_TEST_EXPECT_MSG_NE(out.find("Could not connect to thrift client on port"),
                              std::string::npos,
                              m_cli << " should not connect to the destroyed switch:\n"
                                    << out);
        for (const std::string& service : services)
        {
            NS_TEST_EXPECT_MSG_EQ(CallThrift(m_cli, port, service),
                                  "cannot connect\n",
                                  "A client of " << service << " should not connect");
        }
    }

    uint32_t m_arch;       ///< P4SwitchArch
    std::string m_cli;     ///< the runtime CLI
    std::string m_service; ///< the Thrift service of the architecture
    std::string m_json;    ///< the P4 program
};

/**
 * \ingroup p4sim-tests
 * A Thrift server that stops taking clients without StopThriftServices() ends
 * the process with a message, instead of closing its port while the
 * simulation goes on. In a child process, a v1model switch starts its server,
 * the process takes all its file descriptors but one, and a client connects
 * with the last: the server's accept() fails (EMFILE), and its serve() returns.
 */
class P4ThriftServerFailureTestCase : public P4TestCase
{
  public:
    P4ThriftServerFailureTestCase()
        : P4TestCase("A Thrift server that cannot take a client ends the process with a message")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        const std::string json = CreateDataDirFilename("p4src/simple_v1model/simple_v1model.json");
        const p4sim_test::ChildResult result = p4sim_test::RunInChild([json]() {
            Simulator::Destroy();
            Ptr<Node> node = CreateObject<Node>();
            Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
            sw->SetAttribute("P4SwitchArch", UintegerValue(0));
            sw->SetAttribute("JsonPath", StringValue(json));
            sw->SetAttribute("StartThriftServer", BooleanValue(true));
            sw->SetAttribute("BmLogLevel", StringValue("off"));
            node->AddDevice(sw);
            sw->Initialize();
            const int port = sw->GetThriftPort();

            // All file descriptors but one (at most 4096, not a large limit)
            rlimit files{};
            getrlimit(RLIMIT_NOFILE, &files);
            files.rlim_cur = std::min<rlim_t>(files.rlim_cur, 4096);
            setrlimit(RLIMIT_NOFILE, &files);
            std::vector<int> taken;
            for (int fd; (fd = dup(STDERR_FILENO)) >= 0;)
            {
                taken.push_back(fd);
            }
            if (taken.empty())
            {
                std::cout << "no file descriptor to take" << std::endl;
                return;
            }
            close(taken.back());
            const int client = socket(AF_INET, SOCK_STREAM, 0);
            sockaddr_in address{};
            address.sin_family = AF_INET;
            address.sin_port = htons(static_cast<uint16_t>(port));
            address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            const bool connected =
                client >= 0 &&
                connect(client, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0;
            std::cout << "MARK connected " << connected << std::endl;
            // The server's thread ends the process meanwhile
            std::this_thread::sleep_for(std::chrono::seconds(10));
            std::cout << "the process still runs" << std::endl;
        });
        NS_TEST_EXPECT_MSG_NE(result.output.find("MARK connected 1"),
                              std::string::npos,
                              "The client did not connect: " << result.output);
        NS_TEST_EXPECT_MSG_EQ(result.aborted, true, "The process did not end: " << result.output);
        NS_TEST_EXPECT_MSG_NE(result.output.find("failed: it stopped taking clients"),
                              std::string::npos,
                              "Unexpected message: " << result.output);
    }
};

/**
 * \ingroup p4sim-tests
 * Each switch guards its Thrift services with a lock of its own. A client of
 * switch A sends the header of a call and stops: the call holds A's lock while
 * it waits for the rest, until another call to A gets no answer. Meanwhile
 * switch B answers a call and stops its server (as when it is destroyed), each
 * within 10 s. Then A stops too: it ends the call that waits.
 */
class P4ThriftStuckClientTestCase : public P4TestCase
{
  public:
    P4ThriftStuckClientTestCase()
        : P4TestCase("A Thrift client that stops in the middle of a call holds up no other switch")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        const std::string json = CreateDataDirFilename("p4src/flow_table/flow_table_v1model.json");
        Ptr<P4SwitchNetDevice> a = CreateSwitch(json, "");
        Ptr<P4SwitchNetDevice> b = CreateSwitch(json, "");
        a->GetCore()->StartThriftServer();
        b->GetCore()->StartThriftServer();

        const int stuck = ConnectTcp("127.0.0.1", a->GetThriftPort());
        NS_TEST_ASSERT_MSG_NE(stuck, -1, "Cannot connect to switch A");
        const std::string header = StandardCall("bm_get_config", false);
        const bool stuckSent = send(stuck, header.data(), header.size(), MSG_NOSIGNAL) ==
                               static_cast<ssize_t>(header.size());
        // A's server reads the header and waits for the rest, under A's lock
        const int waiting = ConnectWhileInCall(a->GetThriftPort());

        const int client = ConnectTcp("127.0.0.1", b->GetThriftPort());
        const std::string call = StandardCall("bm_get_config", true);
        const bool answered = client >= 0 &&
                              send(client, call.data(), call.size(), MSG_NOSIGNAL) ==
                                  static_cast<ssize_t>(call.size()) &&
                              ReadsReply(client, std::chrono::seconds(10));
        std::future<void> stopB =
            std::async(std::launch::async, [core = b->GetCore()]() { core->StopThriftServices(); });
        const bool stopped = stopB.wait_for(std::chrono::seconds(10)) == std::future_status::ready;

        a->GetCore()->StopThriftServices(); // ends the call that waits
        stopB.wait();
        for (int fd : {client, waiting, stuck})
        {
            if (fd >= 0)
            {
                close(fd);
            }
        }
        NS_TEST_EXPECT_MSG_EQ(stuckSent, true, "Cannot send to switch A");
        NS_TEST_EXPECT_MSG_NE(waiting, -1, "The call of A's client never held A's lock");
        NS_TEST_EXPECT_MSG_EQ(answered, true, "Switch B did not answer while A's client waited");
        NS_TEST_EXPECT_MSG_EQ(stopped, true, "Switch B did not stop while A's client waited");
    }
};

/**
 * \ingroup p4sim-tests
 * A client sends a whole call and does not read the reply: the call holds the
 * lock of the switch's Thrift services while it writes the reply, which here
 * (bm_get_config of a program padded to 16 MiB) does not fit into the buffers
 * of the two sockets. The switch still stops its server within 10 s: it shuts
 * down the connection of the call (StopThriftServices()).
 */
class P4ThriftUnreadReplyTestCase : public P4TestCase
{
  public:
    P4ThriftUnreadReplyTestCase()
        : P4TestCase("A switch stops its Thrift server while a client does not read a reply")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        std::ifstream program(CreateDataDirFilename("p4src/flow_table/flow_table_v1model.json"));
        std::ostringstream text;
        text << program.rdbuf();
        const std::string json = CreateTempDirFilename("padded_v1model.json");
        const size_t padding = 16 << 20;
        std::ofstream(json) << text.str() << std::string(padding, ' ');
        Ptr<P4SwitchNetDevice> sw = CreateSwitch(json, "");
        P4SwitchCore* core = sw->GetCore();
        NS_TEST_ASSERT_MSG_GT(core->get_config().size(),
                              padding,
                              "The switch did not keep the padded program");
        core->StartThriftServer();

        const int reader = ConnectTcp("127.0.0.1", sw->GetThriftPort(), 4096);
        NS_TEST_ASSERT_MSG_NE(reader, -1, "Cannot connect to the switch");
        const std::string call = StandardCall("bm_get_config", true);
        const bool sent = send(reader, call.data(), call.size(), MSG_NOSIGNAL) ==
                          static_cast<ssize_t>(call.size());
        // The server writes the reply until the buffers are full, under the lock
        const int waiting = ConnectWhileInCall(sw->GetThriftPort());
        std::future<void> stop =
            std::async(std::launch::async, [core]() { core->StopThriftServices(); });
        const bool stopped = stop.wait_for(std::chrono::seconds(10)) == std::future_status::ready;
        close(reader); // otherwise the write of a server that waits never ends
        stop.wait();
        if (waiting >= 0)
        {
            close(waiting);
        }
        NS_TEST_EXPECT_MSG_EQ(sent, true, "Cannot send the call");
        NS_TEST_EXPECT_MSG_NE(waiting, -1, "The call never held the lock of the switch");
        NS_TEST_EXPECT_MSG_EQ(stopped, true, "The switch did not stop while the reply was unread");
    }
};

/**
 * Hold the service lock in place of a running call. Let the server buffer a
 * reset, then reproduce the interval in StopThriftServices() after it sets
 * stopping but before it takes the service lock and clears live.
 */
class P4ThriftQueuedCallTestCase : public P4TestCase
{
  public:
    P4ThriftQueuedCallTestCase()
        : P4TestCase("A queued Thrift reset cannot clear tables while the switch stops")
    {
    }

  private:
    // The complete call fits in one loopback write. Wait for the server to
    // drain its receive queue while the service lock is still held.
    static bool Buffered(int fd, int port)
    {
        sockaddr_in client{};
        socklen_t size = sizeof(client);
        if (getsockname(fd, reinterpret_cast<sockaddr*>(&client), &size) != 0)
        {
            return false;
        }
        char endpoints[64];
        std::snprintf(endpoints,
                      sizeof(endpoints),
                      "0100007F:%04X 0100007F:%04X 01 00000000:00000000",
                      port,
                      ntohs(client.sin_port));
        const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (std::chrono::steady_clock::now() < end)
        {
            std::ifstream in("/proc/net/tcp");
            std::string line;
            while (std::getline(in, line))
            {
                if (line.find(endpoints) != std::string::npos)
                {
                    return true;
                }
            }
        }
        return false;
    }

    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        Ptr<Node> node = CreateObject<Node>();
        Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
        sw->SetAttribute(
            "JsonPath",
            StringValue(CreateDataDirFilename("p4src/simple_v1model/simple_v1model.json")));
        sw->SetAttribute(
            "FlowTablePath",
            StringValue(CreateDataDirFilename("p4src/simple_v1model/flowtable_0.txt")));
        sw->SetAttribute("ThriftAddress", StringValue("127.0.0.1"));
        sw->SetAttribute("BmLogLevel", StringValue("off"));
        node->AddDevice(sw);
        sw->Initialize();
        P4Controller controller;
        controller.RegisterSwitch(sw);
        const std::string table = "MyIngress.ipv4_nhop";
        NS_TEST_ASSERT_MSG_EQ(controller.GetTableEntryCount(0, table), 2, "Flow table not loaded");
        auto core = sw->GetCore();
        core->StartThriftServer();
        const int port = sw->GetThriftPort();
        const int fd = ConnectTcp("127.0.0.1", port);
        NS_TEST_ASSERT_MSG_NE(fd, -1, "Cannot connect to switch");
        const std::string reset = StandardCall("bm_reset_state", true);
        auto& guard = *core->m_thriftGuard;
        bool buffered;
        {
            std::lock_guard<std::mutex> service(guard.mutex);
            buffered = send(fd, reset.data(), reset.size(), MSG_NOSIGNAL) ==
                           static_cast<ssize_t>(reset.size()) &&
                       Buffered(fd, port);
            std::lock_guard<std::mutex> sockets(guard.socketMutex);
            guard.stopping = true;
        }
        // Give the queued call the lock before StopThriftServices() can take it.
        pollfd answer{fd, POLLIN, 0};
        char byte;
        const bool closed = poll(&answer, 1, 10000) == 1 && recv(fd, &byte, 1, 0) == 0;
        close(fd);
        core->StopThriftServices();
        NS_TEST_EXPECT_MSG_EQ(buffered, true, "The server did not buffer the reset");
        NS_TEST_EXPECT_MSG_EQ(controller.GetTableEntryCount(0, table), 2, "Queued reset ran");
        NS_TEST_EXPECT_MSG_EQ(closed, true, "The connection did not end without a reply");
    }
};

/**
 * \ingroup p4sim-tests
 * ThriftAddress: by default the Thrift server listens on all addresses, as
 * BMv2's does; with 127.0.0.2 (which the loopback interface has on Linux), on
 * that address alone. The runtime CLI that loads the flow table (FlowTableLoader
 * Cli) connects to the address of its switch: both switches hold the two
 * entries. A client of localhost reaches the first switch, not the second.
 */
class P4ThriftAddressTestCase : public P4TestCase
{
  public:
    P4ThriftAddressTestCase()
        : P4TestCase("ThriftAddress: the Thrift server listens on all addresses or on the given "
                     "one, where the runtime CLI of the switch connects")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        const std::string json = CreateDataDirFilename("p4src/flow_table/flow_table_v1model.json");
        const std::string flowTable = CreateTempDirFilename("flowtable_address.txt");
        std::ofstream(flowTable) << "table_add t_lpm forward 10.0.0.0/8 => 1\n"
                                    "table_add t_lpm forward 10.1.0.0/16 => 2\n";
        auto create = [&](const std::string& address) {
            Ptr<Node> node = CreateObject<Node>();
            Ptr<P4SwitchNetDevice> sw = CreateObject<P4SwitchNetDevice>();
            sw->SetAttribute("JsonPath", StringValue(json));
            sw->SetAttribute("FlowTablePath", StringValue(flowTable));
            sw->SetAttribute("FlowTableLoader", StringValue("Cli"));
            sw->SetAttribute("ThriftAddress", StringValue(address));
            sw->SetAttribute("BmLogLevel", StringValue("off"));
            node->AddDevice(sw);
            sw->Initialize();
            return sw;
        };
        Ptr<P4SwitchNetDevice> all = create("");
        Ptr<P4SwitchNetDevice> given = create("127.0.0.2");

        std::vector<std::string> addresses = ListeningAddresses(all->GetThriftPort());
        NS_TEST_EXPECT_MSG_EQ(addresses.size(), 1, "The default server listens on one socket");
        NS_TEST_EXPECT_MSG_EQ(
            (!addresses.empty() && addresses[0].find_first_not_of('0') == std::string::npos),
            true,
            "The default server does not listen on all addresses");
        addresses = ListeningAddresses(given->GetThriftPort());
        NS_TEST_EXPECT_MSG_EQ(addresses.size(), 1, "The server listens on one socket");
        NS_TEST_EXPECT_MSG_EQ((addresses.empty() ? std::string() : addresses[0]),
                              "0200007F",
                              "The server does not listen on 127.0.0.2 alone");
        for (const auto& sw : {all, given})
        {
            size_t entries = 0;
            sw->GetCore()->mt_get_num_entries(0, "MyIngress.t_lpm", &entries);
            NS_TEST_EXPECT_MSG_EQ(entries, 2, "The CLI did not load the flow table");
        }
        NS_TEST_EXPECT_MSG_EQ(CallThrift("simple_switch_CLI", all->GetThriftPort(), "standard"),
                              "ok\n",
                              "A client of localhost should reach the default server");
        NS_TEST_EXPECT_MSG_EQ(CallThrift("simple_switch_CLI", given->GetThriftPort(), "standard"),
                              "cannot connect\n",
                              "A client of localhost reached the server on 127.0.0.2");
    }
};

/// The first CLI starts the server with the address set after initialization.
class P4ThriftLateAddressTestCase : public P4TestCase
{
  public:
    P4ThriftLateAddressTestCase()
        : P4TestCase("ThriftAddress set after initialization reaches the server and CLI")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        auto sw =
            CreateSwitch(CreateDataDirFilename("p4src/simple_v1model/simple_v1model.json"), "");
        NS_TEST_ASSERT_MSG_EQ(sw->GetCore()->IsThriftServerStarted(),
                              false,
                              "Server already started");
        sw->SetAttribute("ThriftAddress", StringValue("127.0.0.2"));
        StringValue address;
        sw->GetAttribute("ThriftAddress", address);
        NS_TEST_EXPECT_MSG_EQ(address.Get(), "127.0.0.2", "Wrong ThriftAddress read back");

        const auto file = CreateDataDirFilename("p4src/simple_v1model/flowtable_0.txt");
        NS_TEST_EXPECT_MSG_EQ(sw->GetCore()->ExecuteCliCommands(file), 0, "CLI failed");
        const auto addresses = ListeningAddresses(sw->GetThriftPort());
        NS_TEST_ASSERT_MSG_EQ(addresses.size(), 1, "Expected a single listening socket");
        NS_TEST_EXPECT_MSG_EQ((addresses.empty() ? std::string() : addresses.front()),
                              "0200007F",
                              "Expected 127.0.0.2 alone");
        size_t entries = 0;
        sw->GetCore()->mt_get_num_entries(0, "MyIngress.ipv4_nhop", &entries);
        NS_TEST_EXPECT_MSG_EQ(entries, 2, "The CLI did not load the flow table");
    }
};

/// Both the attribute and the core reject a change after the server starts.
class P4ThriftAddressChangeTestCase : public P4TestCase
{
  public:
    P4ThriftAddressChangeTestCase()
        : P4TestCase("Only the same ThriftAddress is allowed after server startup")
    {
    }

  private:
    void DoRun() override
    {
        SetDataDir(NS_TEST_SOURCEDIR);
        const auto json = CreateDataDirFilename("p4src/simple_v1model/simple_v1model.json");
        for (bool attribute : {true, false})
        {
            const auto result = p4sim_test::RunInChild([json, attribute]() {
                Simulator::Destroy();
                auto sw = CreateSwitch(json, "");
                sw->GetCore()->StartThriftServer();
                auto set = [&](const std::string& address) {
                    if (attribute)
                    {
                        sw->SetAttribute("ThriftAddress", StringValue(address));
                    }
                    else
                    {
                        sw->GetCore()->SetThriftAddress(address);
                    }
                };
                set("");
                std::cout << "Same address accepted" << std::endl;
                set("127.0.0.1");
            });
            const char* path = attribute ? "ThriftAddress" : "SetThriftAddress";
            NS_TEST_EXPECT_MSG_NE(result.output.find("Same address accepted"),
                                  std::string::npos,
                                  path << " rejected the same address: " << result.output);
            NS_TEST_EXPECT_MSG_EQ(result.aborted, true, path << " allowed an address change");
            NS_TEST_EXPECT_MSG_NE(
                result.output.find("cannot change ThriftAddress after the Thrift server starts"),
                std::string::npos,
                path << " unexpected message: " << result.output);
        }
    }
};

/**
 * \ingroup p4sim-tests
 * P4Controller tests.
 */
class P4ControllerTestSuite : public TestSuite
{
  public:
    P4ControllerTestSuite()
        : TestSuite("p4-controller", TestSuite::Type::UNIT)
    {
        AddTestCase(new P4ControllerFlowEntryTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ControllerActionProfileTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ControllerMeterTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4RuntimeApiNullOutputTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ControllerArchFlowEntryTestCase("PSA",
                                                          P4SWITCH_ARCH_PSA,
                                                          "controller_psa.json",
                                                          "IngressImpl"),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4ControllerArchFlowEntryTestCase("PNA",
                                                          P4NIC_ARCH_PNA,
                                                          "controller_pna.json",
                                                          "MainControlImpl"),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4ControllerArchFlowEntryTestCase("the pipeline core",
                                                          P4SWITCH_ARCH_PIPELINE,
                                                          "controller_v1model.json",
                                                          "MyIngress"),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4ControllerMirroringTestCase("v1model",
                                                      P4SWITCH_ARCH_V1MODEL,
                                                      "clone_v1model.json"),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4ControllerMirroringTestCase("PSA", P4SWITCH_ARCH_PSA, "clone_psa.json"),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4SimpleSwitchCliTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4PsaSwitchCliTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4StartThriftServerTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ThriftStartThreadsTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4DestroyedSwitchThriftTestCase("v1model",
                                                        0,
                                                        "simple_switch_CLI",
                                                        "simple_switch",
                                                        "p4src/simple_v1model/simple_v1model.json"),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4DestroyedSwitchThriftTestCase("PSA",
                                                        1,
                                                        "psa_switch_CLI",
                                                        "psa_switch",
                                                        "p4src/simple_psa/simple_psa.json"),
                    P4SIM_TEST_QUICK);
        AddTestCase(new P4ThriftServerFailureTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ThriftStuckClientTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ThriftUnreadReplyTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ThriftQueuedCallTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ThriftAddressTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ThriftLateAddressTestCase, P4SIM_TEST_QUICK);
        AddTestCase(new P4ThriftAddressChangeTestCase, P4SIM_TEST_QUICK);
    }
};

static P4ControllerTestSuite g_p4ControllerTestSuite; //!< Static variable for test initialization
