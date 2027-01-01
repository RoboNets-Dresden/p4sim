# Switched Ethernet: switch and host devices

A switched-Ethernet port connects a P4 switch to one device over its own
full-duplex `SwitchedEthernetChannel`. A switch can also have bridge ports
(see the [README](../README.md#switch-ports)).

## Devices and helpers

- **`P4SwitchNetDevice`** (on the switch node) runs the P4 program. A frame that
  arrives on a port goes through the pipeline, and the program picks the output
  ports. `P4Helper` creates it; its attributes are the P4 ones (`JsonPath`,
  `FlowTablePath`, `P4SwitchArch`, `SwitchRate`, ...).
  The device's core inherits program loading, the simulation clock and the
  runtime services from `P4ProgramCore`. Its subclass `P4SwitchCore` manages
  the ports, pipeline timing, queues and learning. It waits for the switch
  to drain before swapping programs.
- **`SwitchedEthernetHostDevice`** (on each host) is a plain Ethernet NIC. It adds
  the Ethernet header, puts the frames on the channel one at a time from its
  transmit queue, and passes received payloads up to the IP stack.
  Without IP, ns-3's packet sockets (`PacketSocketHelper`) send and receive
  raw frames through it, for headers of your own: the socket gives the
  EtherType, and the payload follows the Ethernet header unchanged (set the
  protocol of a receiving `PacketSocketAddress`, 0 for every EtherType; its
  constructor leaves it unset).
  `SwitchedEthernetHelper` creates it. It cannot be a bridge port of a switch
  (`AddBridgePort()` refuses it): a switch connects to a `SwitchedEthernetChannel`
  with `Attach()`.

`SwitchedEthernetHelper::Install(sw, hosts)` creates, for each host, a channel
(the switch at one end, the host at the other) and the host's device, and returns
the host devices. Its channel attributes are `DataRate`, `Delay` and `Framing`.

```cpp
P4Helper p4;
p4.SetDeviceAttribute("JsonPath",      StringValue(jsonPath));
p4.SetDeviceAttribute("FlowTablePath", StringValue(flowTable));
p4.SetDeviceAttribute("P4SwitchArch",  UintegerValue(0));  // v1model
Ptr<P4SwitchNetDevice> sw =
    DynamicCast<P4SwitchNetDevice>(p4.Install(switchNode).Get(0));

SwitchedEthernetHelper eth;
eth.SetChannelAttribute("DataRate", StringValue("1Gbps"));
eth.SetChannelAttribute("Delay",    StringValue("0.01ms"));
NetDeviceContainer hostDevs = eth.Install(sw, terminals);
// hostDevs.Get(i) is the device of terminals.Get(i)
```

### Parallel simulators

For help choosing a simulator and running your first parallel network,
see [Running simulations in parallel](parallel.md).

A parallel simulation is an option for users who need the speed; P4sim needs no
setting of its own for it and follows the simulator that the program chooses.
With ns-3's default simulator, nothing in this section applies.

A parallel simulator (ns-3's MPI simulators, or the multithreaded simulator of
[Unison for ns-3](https://github.com/NASA-NJU/UNISON-for-ns-3)) runs the nodes of
each system (`Node::GetSystemId()`) on its own and keeps the systems in step only
through the delay of the point-to-point links between them. It does not know a
`SwitchedEthernetChannel`: a switched-Ethernet link between nodes of two systems
stops the simulation when its devices are initialized, instead of delivering
frames into the past of their receiver. Connect the parts of a parallel
simulation with P4 point-to-point links (`P4PointToPointHelper`), or with Unison
let `P4MtpHelper` cut switched-Ethernet links (below).

Unison's automatic partition (`MtpInterface::Enable()`) does not see the ports
of a P4 switch: it sees one channel for all bridge ports, which joins the whole
network into one system, and only port 0 of a switch with switched-Ethernet
ports, which stops the simulation. In an ns-3 of Unison configured with
`--enable-mtp` ([installation.md](installation.md#several-threads-unison-for-ns-3)),
`P4MtpHelper` partitions a P4sim network by its ports: the ends
of a CSMA link or another link that is not point to point are in one system, and
by default those of a switched-Ethernet link; a point-to-point link with a delay
(of at least the `minLookahead` argument) connects two systems.

```cpp
#include "ns3/p4-mtp-helper.h"

P4MtpHelper::Enable(8);   // first, before any node is created
// ... the network, the applications, Simulator::Stop() ...
P4MtpHelper::Partition(); // right before Simulator::Run(); returns the systems
Simulator::Run();
```

`examples/p4-multithread.cc` is a small network that does this.
`P4MtpHelper::GetSystems()` returns the system of each node without changing
anything. Each switch with its switched-Ethernet hosts becomes a system, and so
does each node of a network of P4 point-to-point links. The more systems and the
longer the delays between them, the less the threads wait for each other; a
network of one system gains nothing. Callbacks that a `P4Controller` gets from
switches of different systems run in different threads at once; one that
changes a switch of another system acts as a runtime call (below).

`P4MtpHelper::Partition(minLookahead, P4MtpHelper::P2P_AND_ETHERNET_LINKS)` lets
a switched-Ethernet link with a delay (of at least `minLookahead`) connect two
systems too. A frame changes only the side of the channel that sends it, so the
two ends can run in two threads; detaching a device from such a link
(`SwitchedEthernetChannel::Detach()`) stops the simulation, and its `Delay`,
`DataRate` and `Framing` must not change once it is cut. Unison computes how
far a system may run ahead of the others only from the point-to-point devices of
its nodes, so `Partition()` adds a `SimpleNetDevice` in point-to-point mode to
each end of a link that it cuts, on a `SimpleChannel` with the delay of the
link; they never send, and come after the other devices of their nodes. With `Partition(MicroSeconds(5), P4MtpHelper::P2P_AND_ETHERNET_LINKS)`,
for instance, links of 5 us between switches connect systems, and hosts on links
of 1 us stay in the system of their switch.

Unison runs the systems in several threads of one process, the switches of
different systems at the same time. A runtime call (Thrift: the runtime CLI, or
a controller of your own) runs in a thread of the switch's Thrift server, for which
Unison has no clock and no events. With Unison's multithreaded or hybrid
simulator (`P4SwitchCore::HasThreadClocks()`), `get_time_elapsed` and
`get_time_since_epoch` there report the time at which the switch last read the
clock. `ExecuteCliCommands()` samples the event time before running the CLI,
including when loading a flow table. If an event of another system runs the
CLI, the switch keeps its last sample and the commands read that time.
With any other simulator, they read the simulation clock as before.
With any simulator, a runtime call uses no
simulator event: a learning table forgets the entries that it removes at once,
and erases them and cancels their aging at its next event, in the simulation.
A swap asked for in a runtime call takes place in the simulation, at the
next packet event of the switch, as always; the switches start their Thrift
servers one at a time. With Unison's simulators, an event of one system that
changes a switch of another system through the runtime API, such as a
`P4Controller` callback, runs in the thread of its own system: it acts as a
runtime call too (`P4SwitchCore::IsOutsideOwnEvents()`).

During such a call, the queues use the switch's last clock sample. With
[the meter clock patch](../patches/bmv2-meter-clock.patch), BMv2 also uses
that sample when it creates a direct meter for a new program. Setting a
meter's rates leaves its time origin unchanged. Setting a priority queue's
rate or depth needs no clock read. The in-process command `set_node_rate`
uses the sample to compute how many bits a PIFO bucket still lacks. Only
the switch's own system can reschedule a dequeue, so a packet that the new
rate would release earlier may wait for the original dequeue event.

ns-3's MPI simulators run the systems in several processes (ranks), on one
machine or several. In an ns-3 configured with `--enable-mpi`
([installation.md](installation.md#several-processes-mpi)), a P4 point-to-point
link between nodes of two ranks carries its packets through MPI, and they arrive
at the same times as inside one process; `P4PointToPointHelper::Install()` sets
the link up for this (`P4P2PChannel::EnableMpi()` does it for a link installed
before MPI was enabled). Every rank builds the whole network but simulates only
the nodes of its rank, which each node gets when it is created
(`CreateObject<Node>(rank)`):

```cpp
#include "ns3/mpi-interface.h"

GlobalValue::Bind("SimulatorImplementationType",
                  StringValue("ns3::DistributedSimulatorImpl")); // or ns3::NullMessageSimulatorImpl
MpiInterface::Enable(&argc, &argv); // first, before any node is created
const uint32_t rank = MpiInterface::GetSystemId();
Ptr<Node> sw = CreateObject<Node>(1); // a switch of rank 1, in every rank
// ... the whole network; the flow tables, applications and traces of the
//     nodes of this rank (Node::GetSystemId() == rank) only ...
Simulator::Run();
Simulator::Destroy();
MpiInterface::Disable();
```

Instead, a program can build its network as for one process and let
`P4MpiHelper::Partition()` choose the ranks once the links are installed, before
the applications and before `Simulator::Run()` (not in an event, even at 0 s:
the nodes start at 0 s in the ranks they have then). It partitions the network
by the ports of the switches, as `P4MtpHelper` does for Unison: the nodes at the
ends of a switched-Ethernet link, a CSMA link or any other link but a P4
point-to-point link stay in one rank, and so do those of a P4 point-to-point
link shorter than the minimum lookahead (its argument; ns-3's own point-to-point
links stay inside a rank too, as they choose a channel between ranks when they
are installed). The groups go to the ranks in blocks of about the same number of
switches, in the order of the nodes, so a network built along its topology has
few links between ranks; with more ranks than groups, the highest ranks get no
node. It weighs switches, not traffic: when a few switches carry most of the
packets, ranks chosen by hand can be faster (in `p4-mpi` with 3 ranks, where
every packet crosses the two middle switches, `--partition` puts both in one
rank and takes 3.0 s against 2.3 s with switch % ranks).
`P4MpiHelper::GetRanks()` shows the ranks without MPI. A node that goes to
another rank must not have applications yet: they would run in this rank too.

```cpp
#include "ns3/p4-mpi-helper.h"

// ... MPI enabled; the whole network, with CreateObject<Node>() ...
P4MpiHelper::Partition();
// ... the flow tables, applications and traces of the nodes for which
//     P4MpiHelper::IsLocal(node) is true ...
```

`examples/p4-mpi.cc` runs a line of switches in any number of ranks, for example
`./ns3 run p4-mpi --command-template="mpiexec -n 4 %s"`, with the ranks of
`P4MpiHelper::Partition()` with `--partition`, and receives the same packets at
the same times with each. A switch of another rank gets no P4 core in
this process: no BMv2, no Thrift port (so that an explicit `ThriftPort` does not
clash between the ranks of one machine) and no flow table; its `GetCore()`
returns null, and a `P4Controller` reaches only the switches of its rank. The
number in P4sim's log lines (`P4 switch 1 thrift port: 9090`) counts the
switches of the rank. Only point-to-point links connect ranks: a switch port on
a CSMA channel with a node of another rank stops the simulation when the switch
is initialized, as a switched-Ethernet link between two ranks does. An MPI
message of ns-3 has 2000 bytes: a packet between two ranks whose serialized size
(headers, tags and payload; a payload of zeros, which ns-3's applications send,
takes a few bytes only) does not fit beside the 16 bytes of its header (24 with
the null message simulator) stops the simulation on the sending rank with a
message, rather than with a truncation error of MPI on the receiving one.
Unison's hybrid simulator (`--enable-mtp` with `--enable-mpi`) is not supported
yet: a P4 point-to-point link between two ranks stops the simulation there, and
so does `P4MpiHelper::Partition()`.

## Pipeline and queues of the switch

On v1model and PSA, a frame that arrives on a port enters the input buffer of
the pipeline (`InputBufferSizeLow` packets), passes the P4 pipeline and waits in
the output queues (`QueueBufferSize` packets each) until its port is free;
[event-driven-tm-scheduler.md](event-driven-tm-scheduler.md) describes how a port
takes its next frame. PNA takes the same path with an input buffer of 1024
packets. The pipeline core sends a frame to its port after the pipeline (and
`PipelineDelay`), without input buffer or output queues: its egress runs right
after the ingress, for the frame and for each copy that the packet replication
engine makes (multicast groups, clones). A resubmitted packet passes the ingress
again at once, a recirculated one after the `PipelineDelay` of its pass. Copies
of one packet for the same port therefore reach it at the same time: a
switched-Ethernet port sends the first and drops the others. A frame and its
copies make at most `P4CorePipeline::MAX_PASSES` (4096) passes at one point in
time; further copies are dropped, with a warning, so that a program that
resubmits, recirculates without a delay or clones without end cannot stop the
simulation. The attributes of `P4SwitchNetDevice` set the timing:

- **`SwitchRate`** (v1model and PSA) models a slower switch, such as a software
  switch: an idle pipeline takes a packet at once, and packets that arrive while
  it is busy wait in the input buffer, or are dropped (`MacRxDrop`) when it is
  full. Resubmitted and recirculated passes count too. With the default, 0, only
  the links limit the traffic, as in a hardware switch. A resubmitted pass then
  takes no simulated time; without `PipelineDelay`, nor does a recirculated
  one, nor an egress clone that the egress drops again before it reaches a
  port (with `EnableVoqFabric` both take the transfer time of the fabric,
  [traffic-manager.md](traffic-manager.md)). A packet and its copies therefore go back into the pipeline
  (resubmit, recirculation, egress clone) at most
  `P4SwitchCore::MAX_REENTRIES` (4096) times at one point in time. Further
  copies are dropped, with a warning on stderr, so that a program that passes
  packets on without end cannot stop the simulation; BMv2 would pass them for
  ever.
- **`PipelineDelay`** adds a fixed latency to every packet instead and does not
  change the throughput.
- **`TransferBufferSize`** stands for the port queue after the egress of a
  hardware switch (v1model and PSA): a port takes packets from the output queues
  (with `EnableVoqFabric`, from the traffic manager,
  [traffic-manager.md](traffic-manager.md)) while this buffer has room, and they
  pass the egress then. A frame in the
  buffer is not overtaken any more: a high-priority packet that arrives later
  waits behind it. The backlog of a congested port stays in the output queues,
  where the priorities apply, and `enq_qdepth`/`deq_qdepth` count only those. On
  v1model, `deq_timedelta` likewise ends when the packet leaves its output queue:
  it does not contain the wait in this buffer. A port can hold
  `TransferBufferSize` more frames than `QueueBufferSize` allows.
- **`EnableSwap`** allows swapping the P4 program at run time. The swap waits
  until the switch holds no packet, the frames in the transfer buffers and in
  PNA's output queues included; frames that arrive meanwhile wait and use the
  new program.
- **`DropPort`** (v1model and the pipeline core, 511 by default) is the drop
  port, as with `simple_switch --drop-port`, chosen per switch: `mark_to_drop()`
  sets `egress_spec` to it, and a packet whose `egress_spec` is the drop port at
  the end of the ingress or the egress is dropped. The egress starts with
  `egress_spec` set to the drop port + 1. A port with the drop port's number can
  still send multicast copies and clones, but no packet that the ingress sends
  to it. The port must fit the program's `egress_spec` (9 bits), or the switch
  ends the simulation when it loads the program; PSA and PNA, which drop with
  metadata or `drop_packet()`, take only the default.

The flow-table file (`FlowTablePath`) holds commands of `simple_switch_CLI`
(v1model and the pipeline core), `psa_switch_CLI` (PSA) or `bm_CLI` (PNA). On
v1model, PSA and the pipeline core, besides the table commands, it can use
`mirroring_add` and `mirroring_add_mc`, on v1model and PSA `set_queue_depth` and
`set_queue_rate`, and on v1model and the pipeline core `mirroring_delete`: BMv2 1.15.9's `psa_switch_CLI` stops at `mirroring_delete`, as
at any failed mirroring command, and skips the rest of the file. P4sim prints the
commands that fail, with the file and the line; a flow-table file that cannot be
opened ends the simulation. Empty lines and lines that start with `#` are skipped.
The device adds mirroring sessions during the simulation too:
`AddMirroringSession(session, port)`, `AddMulticastMirroringSession(session,
group)`, and `AddMirroringSession(session, port, group)`, whose clones go to the
multicast group and to the port, as BMv2's Thrift API allows (no CLI command
makes such a session). As in BMv2, the clone on the port keeps the `egress_rid`
(PSA: the instance) of the group's last copy.

With `FlowTableLoader` `Auto` (the default), P4sim runs these commands in the
process (`P4FlowTableLoader`), as the CLI would: the same names (also unique
suffixes such as `ipv4_lpm` for `MyIngress.ipv4_lpm`), the same values (decimal,
`0x` hex, IPv4, IPv6 and MAC addresses by field width, `lpm` `value/length`,
`ternary` `value&&&mask`, `range` `low->high`, the priority last for ternary and
range tables), the same BMv2 calls in the same order (so `mc_node_create`,
`act_prof_create_member` and `act_prof_create_group` give the handles that later
lines use) and the same error messages. It runs the table commands
(`table_add`, `table_set_default`, `table_set_timeout`, `table_modify`,
`table_delete`, `table_clear`, `table_reset_default`), those of action profiles
and selectors (`act_prof_create_member`, `act_prof_modify_member`,
`act_prof_delete_member`, `act_prof_create_group`, `act_prof_delete_group`,
`act_prof_add_member_to_group`, `act_prof_remove_member_from_group`), also in
their deprecated forms that name an indirect table (`table_indirect_create_member`
and the like; as in the CLI, not for an action profile that two tables share),
and of indirect tables (`table_indirect_add`, `table_indirect_add_with_group`,
`table_indirect_delete`, `table_indirect_set_default`,
`table_indirect_set_default_with_group`, `table_indirect_reset_default`),
`meter_set_rates`, `meter_array_set_rates`, `counter_write`, `counter_reset`,
`register_write`, `register_reset`, `reset_state` (BMv2 keeps the mirroring
sessions and the values of parser value sets), the parser value sets
(`pvs_add`, `pvs_remove`, `pvs_clear`), the custom CRCs (`set_crc16_parameters`,
`set_crc32_parameters`), on v1model, PSA and the pipeline core those of the
packet replication engine (`mc_mgrp_create`, `mc_mgrp_destroy`,
`mc_node_create`, `mc_node_update`, `mc_node_associate`, `mc_node_dissociate`,
`mc_node_destroy`, `mc_set_lag_membership`), and the mirroring and queue
commands above. One deviation: for a parser value set whose width is not 8n+1
bits, BMv2 1.15.9's CLI sends the value of `pvs_add` and `pvs_remove` with a
byte too many (Python 3 divides `(bitwidth + 7) / 8` as floats) and BMv2 stops
on an assertion; the loader sends the bytes that BMv2 expects (a file that runs
in the CLI as a whole, see below, still meets the bug, which stops the
simulation). The CLI's output
is not kept, only its errors, so for the commands that only read and print
(`table_dump`, `table_dump_entry`, `counter_read`, `register_read`,
`meter_get_rates`, `pvs_get`, `show_tables`, `get_time_elapsed` and the like)
the loader makes the calls that can fail and reports their errors. It also runs
two commands of P4sim's own, `set_node_rate` and `set_node_limit`, for the
buckets and limits of a PIFO tree ([Queue schedulers](#queue-schedulers)). Any
other command that the CLI does not know gets its `*** Unknown syntax` line, as
in the CLI. A file with one of the remaining commands (`help`, `shell`,
`load_new_config_file`,
`swap_configs`, `port_add`, `port_remove`, `write_config_to_file`,
`serialize_state`, `set_toeplitz_hash_key`, `mc_dump`, `EOF`, on PSA `mirroring_get`, the multicast commands
of PNA, which `bm_CLI` cannot run either), or with a value at which the CLI
itself would stop (an IPv4 byte above 255, for example), runs in the CLI as a
whole, with a warning on stderr that names the command (once per command while
the program runs). `Cli` always runs the CLI,
a Python program per switch: about 85 ms per switch and 0.2 ms per entry,
against 3 µs per entry in the process
([performance.md](performance.md)). The in-process load starts no Thrift server;
the CLI does. To connect a runtime CLI of your own to a switch (`ThriftPort`),
set `StartThriftServer` to true: the switch then starts its server after the
flow table (`P4SwitchCore::StartThriftServer()`, `IsThriftServerStarted()`).
A switch reserves its port at start-up, but its server binds the port only when
it starts; if a program other than P4sim takes the port meanwhile, the server cannot
bind it and the simulation ends with a message. `StartThriftServer` closes that gap.
The server listens on all addresses, as BMv2's does, and takes calls without
authentication: `ThriftAddress` `127.0.0.1` keeps it to this machine, and the
CLI that the switch runs connects to that address. Give an IP address: for a
host name, Thrift listens on one of its addresses only (an IPv6 one first), so
`localhost` may mean `::1` alone, where a client of `127.0.0.1` cannot connect.
Set `ThriftAddress` before the server starts. You can still set it after device
initialization if the server has yet to start. Once it starts, setting a
different address ends the simulation. Setting the same address again is safe.
Each switch guards its services with a lock of its own, so a client that stops
in the middle of a call, or does not read the reply, holds up only its own
switch, until the switch stops its server and with it that call.

## Queue schedulers

The output queues of a v1model or PSA switch are a module of their own, a
`P4QueueScheduler` (`utils/p4-queue-scheduler.h`): it holds the packets that
have passed the ingress, picks the next packet of a port when the port can take
one, and drops packets when it is full. The attribute `QueueScheduler` chooses
it by its type, with its own attributes:

```cpp
p4.SetDeviceAttribute("QueueScheduler", StringValue("ns3::P4StrictPriorityScheduler"));
// a scheduler with attributes: "ns3::<type>[<attribute>=<value>|<attribute>=<value>]"
```

`ns3::P4StrictPriorityScheduler`, the default, works as BMv2's simple_switch:
each port has one FIFO per priority (`standard_metadata.priority`, 0 to 7) of
`QueueBufferSize` packets, and sends from the highest priority that has a packet
allowed to leave; a full queue drops the arriving packet. `set_queue_depth` and
`set_queue_rate` set the capacity and a packet rate of a queue; `enq_qdepth`,
`deq_qdepth` and `qid` describe the packet's queue. `GetDrops()` counts the
packets that the queues dropped (`GetCore()->GetQueueScheduler()->GetDrops()`).
A PSA switch works as BMv2's psa_switch built with priority queues
(`SSWITCH_PRIORITY_QUEUEING_ON`, which the stock psa_switch leaves off): priority
0 is served first, so the switch puts a packet of priority p
(`intrinsic_metadata.priority`) into queue 7 − p. PSA programs have no such
field, so every packet goes to queue 7, which makes one FIFO per port, as in the
stock psa_switch. psa_switch_CLI, and so the flow table file, has only the forms
of `set_queue_depth` and `set_queue_rate` for a port and for all ports (it
ignores a priority); the core's `SetEgressPriorityQueueDepth()` and
`SetEgressPriorityQueueRate()` set a single queue. PSA has no queueing
metadata. With `ClassOfServiceQueues` (false by default), the class of service
that the ingress sets (`psa_ingress_output_metadata.class_of_service`, which the
egress gets) chooses the queue instead, as the PSA specification allows: class c
goes to queue c, so strict priority serves the highest class first, and
`SetEgressPriorityQueueDepth(port, c, depth)` sets the queue of class c. A clone
has class 0, as BMv2's clone sessions have no class; a class without a queue (8
or more) gets class 0, as the PSA specification says for a class that is not
supported, with a warning. It needs the default scheduler: the
PIFO schedulers below order packets by rank and have no such queues.

A recirculated PSA packet keeps the length it had when it entered the switch,
as in BMv2's psa_switch, even if the egress deparser changed it; v1model sets
the length of the deparsed packet, as simple_switch does. A scheduler that
counts bytes (`P4QueueMetadata::bytes`, such as the `NodeRates` of the PIFO
trees) sees that length.

A new scheduler derives from `P4QueueScheduler`. The switch gives it every
packet that leaves the ingress, with the metadata it needs (`Enqueue()`), and
asks for the next packet of a port when the port can take one (`Dequeue()`,
`GetNextDequeueTime()`); it passes `set_queue_depth` and `set_queue_rate` on.
A scheduler may name up to sixteen fields of the P4 program's user metadata that
the switch reads for it when a packet enters the queues (`GetInputFields()`, in
`P4QueueMetadata::fields`, with the switch's clock in
`P4QueueMetadata::timestamp`), and up to sixteen that the switch writes before
the egress control with the values that `Dequeue()` returns (`GetOutputFields()`,
`P4DequeueInfo::fields`; in PSA after the egress parser); the switch looks them
up as `RankField` below. In a PSA program the ingress and the egress share the
fields of a user metadata type: a rank that the ingress writes into `meta.rank`
is the field `metadata_t.rank` of both. The PSA standard metadata
(`psa_ingress_output_metadata` and the like) is no user metadata: a scheduler
cannot read or write it.
The scheduler's own settings are attributes of its `TypeId`. A scheduler other
than the default works with v1model and PSA switches, not with the PNA NIC,
`EnableVoqFabric` or a target profile without queues; the switch stops with a
message otherwise. A scheduler whose settings change during the simulation
calls `Wake(port)`, and the switch asks it again when the port's next packet
may leave. When the switch is destroyed it disposes its scheduler, which frees
its packets: a scheduler kept with `GetQueueScheduler()` still gives its
counters (`GetDrops()`), but holds no packet.

### Queue traces

Three trace sources of `P4SwitchNetDevice` follow the packets through the
output queues of a v1model or PSA switch, with any scheduler, and of a PNA NIC:

| Trace source | Fires when |
|---|---|
| `QueueEnqueue` | a packet enters the queues of its port |
| `QueueDequeue` | a packet leaves them for the egress pipeline (PNA: for the port) |
| `QueueDrop` | the queues drop a packet: a full queue the arriving one, a PIFO with `DropPolicy=LargestRank` a queued one |

Each reports a `P4QueueTraceInfo`: the port; the packet's length (v1model and
PSA: as it entered the switch, `packet_length`; PNA: the deparsed frame); its
BMv2 id (`packetId` and `copyId`, the `<packetId>.<copyId>` of the pipeline
log), which pairs a packet's `QueueEnqueue` with its `QueueDequeue` or
`QueueDrop`; the packets it found in its queue (`QueueEnqueue`, as `enq_qdepth`)
or left there (`QueueDequeue`, as `deq_qdepth`); its queue (`QueueDequeue`, as
`qid`: the priority queue, the leaf of a PIFO tree, 0 for a PIFO and for PNA);
the packets of the port after the event, in all its queues; and its time in the
queues (`QueueDequeue`, and `QueueDrop` of a queued packet). When a packet
pushes a queued one out, `QueueDrop` of the queued packet fires first, then
`QueueEnqueue` of the arriving one. A sink that prints each packet that leaves:

```cpp
void
Dequeued(const P4QueueTraceInfo& info)
{
    std::cout << Simulator::Now().GetNanoSeconds() << " port " << info.port << " waited "
              << info.sojourn.GetNanoSeconds() << " ns, " << info.portBacklog << " left\n";
}

p4Device->TraceConnectWithoutContext("QueueDequeue", MakeCallback(&Dequeued));
```

The traces fire at once, while the switch works on the packet: a sink must not
change the switch or send a frame into it (schedule an event for that). Under
Unison, a sink runs in the thread of its switch's system. The traces cost
nothing while they have no sink. The VOQ + fabric traffic manager
(`EnableVoqFabric`) has trace sources of its own (`VoqEnqueue` and the like,
[traffic-manager.md](traffic-manager.md)), and the pipeline core has no queues.

### Drop trace

The trace source `PacketDrop` of `P4SwitchNetDevice` reports every packet that the
P4 pipeline of a switch or NIC drops, once, with the reason (`P4DropReason`):

| Reason | The packet | Also reported by |
|---|---|---|
| `INGRESS` | was dropped by the P4 program in the ingress (PNA: in the main control, by `drop_packet()` or without a `send_to_port()`) | |
| `EGRESS` | was dropped by the P4 program in the egress, where an AQM such as RED or CoDel drops | |
| `INPUT_BUFFER_FULL` | found the input buffer full (`SwitchRate`): an arriving packet, or a resubmitted or recirculated one | `MacRxDrop`, for an arriving packet |
| `OUTPUT_QUEUE` | was not taken by the output queues of its port, or was pushed out of them | `QueueDrop`, or the traffic manager's `Drop` |
| `PORT_BUSY` | found its port busy, with a target profile that has no output queues | `GetEgressBusyDrops()` |
| `EMPTY_MULTICAST_GROUP` | went to a multicast group that has no port or does not exist | |
| `LOOP_LIMIT` | reached, with its copies, the limit of 4096 passes through the pipeline at one point in time, mostly by a resubmit, recirculation or clone without end | a warning on stderr, once |

The traffic manager (`EnableVoqFabric`) also reports the drops in the egress of the
packets that left its queues, as `EGRESS_POST_DEQUEUE_DROP`, without their id and
together with the frames that the port refused.

`P4DropTraceInfo` holds the reason, the port on which the frame arrived
(`ingressPort`), the port that it was for (`egressPort`; `NO_PORT` if it had none
yet), its length at this moment (BMv2's packet length register, which follows the
headers that the program adds and removes), and its BMv2 id (`packetId` and `copyId`,
as in the queue traces). A sink that counts the packets that an AQM in the egress of
port 2 drops:

```cpp
void
Dropped(uint32_t* early, const P4DropTraceInfo& info)
{
    if (info.reason == P4DropReason::EGRESS && info.egressPort == 2)
    {
        (*early)++;
    }
}

uint32_t early = 0; // must exist until the simulation ends
p4Device->TraceConnectWithoutContext("PacketDrop", MakeBoundCallback(&Dropped, &early));
```

`p4-codel` and `p4-red` count their drops in this way (`examples/aqm-example.h`).
`P4DropReasonToString()` gives the name of a reason. A program that floods a frame
to all ports and drops the copy for the port on which it arrived (L2 switches do)
drops that copy in the egress, so the trace reports it as `EGRESS`.

The trace covers a packet from its entry into the pipeline to the end of the
egress. A frame that a port does not take afterwards (no such port, a link that is
down, a frame shorter than an Ethernet header) is reported by `MacTxDrop`, and a
frame that loses the lookup arbitration of a target profile by `MacRxDrop`. A clone
request without a destination (no such session, or one whose multicast group has no
port) gives no copy, and the trace does not report it. The rules of the queue traces
hold: the trace fires at once, a sink must not change the switch, and without a sink
no report is made.

The log of the component `P4SwitchCore` has one line for each of these drops, at
level DEBUG, also without a sink. As all logs of ns-3, it is off by default, and the
build profiles `release` and `optimized` do not have it. The id of the packet is
`packetId.copyId`:

```console
$ NS_LOG="P4SwitchCore=level_debug|prefix_time" ./ns3 run ...
+0.001000091s Switch 1: packet 0.0 from port 0 dropped: INGRESS
+0.002000171s Switch 1: packet 1.0 from port 0 for port 1 dropped: EGRESS
```

### PIFOs: programmable scheduling

`ns3::P4PifoScheduler` gives each port one PIFO (push-in first-out queue [1])
instead of eight priority queues: the P4 program writes a rank into a field of
its user metadata, and the port sends the packet with the smallest rank first;
packets of equal rank leave in the order they came. The switch reads the rank
when the packet enters its queue, after the ingress.

```cpp
p4.SetDeviceAttribute("QueueScheduler", StringValue("ns3::P4PifoScheduler"));
p4.SetDeviceAttribute("QueueScheduler",
                      StringValue("ns3::P4PifoScheduler[RankField=prio|DropPolicy=Arriving]"));
```

- `RankField` (default `rank`) names the field: a field of that name in any
  struct of the user metadata, or the full name, such as `metadata_t.rank`, if
  several structs have one. It may have up to 64 bits. A program without such a
  field stops the simulation with a message that lists the metadata fields. A
  program swap (`EnableSwap`) looks up the field of the new program.
- A PIFO holds `QueueBufferSize` packets, for the whole port (strict priority has
  that many per priority); `set_queue_depth` without a priority sets it for one
  port or all ports. When a PIFO is full, `DropPolicy` `LargestRank` (default)
  drops the packet with the largest rank, which is the arriving one if its rank
  is not smaller (of equal ranks, the later one); `Arriving` drops the arriving
  packet, a tail drop. `GetDrops()` counts the drops.
- `enq_qdepth` and `deq_qdepth` count the packets in the port's PIFO, `qid` is 0;
  `priority` chooses no queue. `set_queue_rate` and `set_queue_depth` for one
  priority do not apply and are ignored, with a warning on stderr (once per
  command).
- With one rank for all packets a PIFO is a FIFO, and with rank 7 − priority it
  gives strict priority: the test suite `p4-queue-scheduler` checks that both
  send the same frames at the same times as the priority queues.
- `TransferBufferSize` works as with the priority queues.

[`p4-pifo-stfq`](examples.md) computes the ranks of start-time fair queueing in
the ingress and shares a port by weights. [`p4-pifo-las`](examples.md) (least
attained service: short TCP flows pass long ones) and
[`p4-pifo-edf`](examples.md) (earliest deadline first) compare the PIFO with two
ways to serve the same ranks on a switch without PIFOs, side by side:

- SP-PIFO [2] (`examples/p4src/pifo_approx/sp_pifo.p4`) maps the ranks to the
  eight priority queues of `ns3::P4StrictPriorityScheduler`, with a bound per
  queue that follows the ranks.
- AIFO [3] (`examples/p4src/pifo_approx/aifo.p4`) keeps one FIFO and drops, in the
  ingress, the packets whose rank is large among the last 16 while the queue fills;
  the egress tells the ingress the queue's length.

Both are P4 controls that a program applies after it has computed the rank and
the egress port; `las.p4` and `edf.p4` include them.

### PIFO trees: hierarchical scheduling

One PIFO orders all packets of a port by one rank. Hierarchical policies, such
as sharing a port between classes and each class between its flows, need a PIFO
tree [1]: `ns3::P4PifoTreeScheduler` gives each port a tree of PIFOs.

```cpp
p4.SetDeviceAttribute("QueueScheduler",
                      StringValue("ns3::P4PifoTreeScheduler[Tree=root(a(a1,a2),b)|"
                                  "DequeueRankFields=deq_rank0,deq_rank1]"));
```

- `Tree` (default `root`, a single PIFO) is the shape: a node name, then its
  children in parentheses, separated by commas; at most 4 levels. The leaves are
  numbered in the order of the text: `a1` = 0, `a2` = 1, `b` = 2. Leaves may sit
  at different depths. No spaces in the attribute string: ns-3 stops on them.
- The P4 program writes the packet's leaf into `LeafField` (default `leaf`) and a
  rank per level on the path to that leaf into `RankFields` (default `rank0` to
  `rank3`, from the root down; the tree reads as many as it has levels). In the
  example, `a1` needs `rank0` (the root orders class `a`), `rank1` (`a` orders
  leaf `a1`) and `rank2` (the packets within `a1`); `b` needs `rank0` and `rank1`.
  The fields are found as `RankField` above. A tree of one leaf, such as `root`,
  reads no `LeafField`.
- The leaves hold the packets, the other nodes references to their children. To
  send, the root gives out its smallest reference, which names a child; that
  child gives out its smallest, and so on down to a leaf, whose smallest packet
  leaves. Of equal ranks, the earlier one goes first.
- A reference names a child, not a packet, so the rank that a level above the
  leaf gave out may be another packet's. The switch writes the rank that each
  level gave out into `DequeueRankFields` (one field per level, from the root;
  default none) before the egress; a level below the packet's leaf gets 0. A
  program that keeps a virtual time per node (fair queueing) takes it from there.
- A tree holds `QueueBufferSize` packets for the whole port; a full tree drops
  the arriving packet, and so does a leaf number that the tree does not have
  (with a warning, once). `GetDrops()` counts both. `enq_qdepth` and
  `deq_qdepth` count the packets in the packet's leaf. The queue commands work as
  with `ns3::P4PifoScheduler`. The tree `root` is `ns3::P4PifoScheduler` with
  `DropPolicy` `Arriving`, also for a program without a leaf field; the test
  suite checks that both send the same frames at the same times.
- Shaping (non-work-conserving nodes, the shaping transactions of [1]): an
  element (the packet in its leaf, a reference above) may wait before it enters
  its node, and is not scheduled until then. Two things hold it: the token
  bucket of the node below (`NodeRates`, built in) and a time from the P4
  program (`ShapingFields`). Both are described below.
- Token buckets and backlog limits per node, without P4 code:

  ```cpp
  p4.SetDeviceAttribute("QueueScheduler",
                        StringValue("ns3::P4PifoTreeScheduler[Tree=root(a,b)|"
                                    "NodeRates=a:30Mbps:3000|NodeLimits=a:32,b:32]"));
  ```

  `NodeRates` gives a node a token bucket, `node:rate[:burst]`, separated by
  commas: the rate as ns-3's `DataRate`, the burst in bytes (default 0). It
  limits how fast references to the node enter its parent: one enters once the
  bucket holds the bytes of its packet (the shaping of the PIFO paper). The
  bucket fills at the rate up to the burst, and holds at least one packet. With
  burst 0 the references are spaced by their packets' lengths at the rate (a
  leaky bucket); after an idle time, `burst` bytes pass at once, as with Linux
  `tbf` and `TbfQueueDisc`. Unlike those, the bucket sits in front of the
  parent, not at the output: the parent schedules the references that passed
  by rank, so while it serves a sibling first, they wait there and then leave
  back to back. The rate holds over time; at the output it holds exactly when
  the node has priority over its siblings (as class A in `p4-pifo-shaping`),
  or with the root's rate. The root's rate shapes the port: it sends a packet
  once the root's bucket holds the packet's bytes. The buckets count the frame as it
  entered the switch (`packet_length` in v1model, without preamble and FCS) and
  compute in integers, without drift (the shaper form of GCRA).
- `NodeLimits` caps the packets in a node's subtree, the waiting ones too: a
  packet beyond the limit is dropped when it arrives, and counted in
  `GetDrops()` and `GetNodeDrops("a")`. A shaped class holds its packets until
  its bucket lets them go; a limit keeps it from filling `QueueBufferSize`,
  which all classes of the port share. Each port's tree has its own buckets and
  limits.
- Per port and at run time: by default every port's tree gets the same buckets
  and limits. A port before the node, `2/a:50Mbps` or `2/a:8`, gives the node at
  that port its own, in place of the one for all ports (in any order:
  `NodeRates=a:30Mbps,2/a:50Mbps`). During the simulation, the scheduler's
  functions change them:

  ```cpp
  Ptr<P4PifoTreeScheduler> tree = DynamicCast<P4PifoTreeScheduler>(
      sw->GetV1ModelCore()->GetQueueScheduler());
  tree->SetNodeRate(2, "a", DataRate("50Mbps"), 3000); // port 2; burst 3000 bytes
  tree->SetNodeRate("b", DataRate("10Mbps"));          // every port, later ones too
  tree->SetNodeLimit(2, "a", 16);                      // 0: no limit
  tree->GetNodeRate(2, "a");                           // {50Mbps, 3000}
  ```

  A node's setting for every port replaces those for single ports; rate 0
  removes the bucket. A new rate holds at once: the bucket keeps the bits that
  it lacks and fills at the new rate, the references that passed it and still
  wait pass it again at the new rate, and the switch looks again when the
  port's next packet may leave. A lower limit drops no packet that is queued,
  only those that arrive.

  The flow table file does the same with two commands of P4sim's own, which
  take the entries of `NodeRates` and `NodeLimits`, separated by spaces or
  commas; 0 removes a bucket or a limit, and a port's own entry wins in any
  order, as in the attributes:

  ```text
  set_node_rate a:30Mbps:3000 2/b:10Mbps
  set_node_limit a:32, 2/a:0
  ```

  A command with a mistake (a node that the tree does not have, a rate that is
  none) changes nothing and is reported with its line, as a command that the
  CLI rejects; so is the command on a switch without a PIFO tree. The switch
  can also run such a file during the simulation
  (`sw->GetCore()->LoadFlowTableToSwitch("rates.txt")` in a scheduled event),
  and the new rates hold at once, as with `SetNodeRate()`. No runtime CLI has
  these commands: a file that a CLI runs as a whole (`FlowTableLoader` Cli, or
  a file with a command that only the CLI runs) gets `*** Unknown syntax` for
  them.
- A packet goes up the tree one level at a time: once its element has entered
  a node, the element of the level above waits for its time from the program,
  then for the bucket of the node below, and enters the parent. So a bucket sees
  the elements in the order in which they reach it: when their element below
  entered, or at their time from the program if that is later. Nested rates
  work as nested shapers: in a class of 50 Mbps whose flow `a1` is limited to
  10 Mbps, `a1`'s backlog waits in `a1` and the class's other flows do not wait
  behind it (the test suite checks this). A reference names a node, not a
  packet: a bucket counts the bytes of the packet whose reference it holds,
  while the parent sends the node's smallest packet. The bytes are exact when
  the node sends its packets in their order of arrival (a FIFO leaf, as in
  `p4-pifo-shaping`) and its references reach the bucket in that order too (no
  time from the program holds them and no node below has a rate); otherwise
  the rate holds over time, and short bursts may
  differ by the lengths of the packets. The root's bucket counts the packets
  that leave.
- Times from the P4 program: `ShapingFields` (default none) names a field per
  level, from the root, with a time before which the packet's element of that
  level does not enter its node. At level 0 the element is the root's reference
  to the packet's class, so a time there shapes the class; at the leaf's level
  it holds the packet itself. An element waits at least as long as the one
  below it. The times are in the switch's clock, nanoseconds as
  `ingress_global_timestamp` (PSA: `ingress_timestamp`); a time not after the
  packet's arrival in the queues (0 too) holds nothing. An empty name skips its
  level. Every packet of a
  class shaped this way needs its time: a reference names a node, so one
  without lets one of the class's waiting packets out at once. Times suit
  pacing, the earliest-departure-time model of Carousel [7]: the program gives
  each packet the time at which it may leave, for example a flow's packets a
  fixed gap apart (with `Tree=root|ShapingFields=shape0`; `pace_gap` holds the
  gap of each flow in ns, written by the controller):

  ```p4
  register<bit<64>>(1024) pace_gap; // per flow: ns between its packets
  register<bit<64>>(1024) pace_next; // per flow: when its next packet may leave
  ...
  bit<64> now = (bit<64>) std.ingress_global_timestamp;
  bit<64> gap;
  bit<64> next;
  pace_gap.read(gap, flow);
  pace_next.read(next, flow);
  if (next < now) {
      next = now; // the flow was idle: no credit for it
  }
  meta.shape0 = next; // the packet waits in the leaf until then
  pace_next.write(flow, next + gap);
  ```

  The program computes its times when the packet arrives, unlike the
  transactions of [1], which run for a parent when an element comes out of its
  shaper. An element that waited keeps its place of arrival in its node, so of
  equal ranks it goes before the elements that came while it waited. With
  `NodeRates` too, an element waits for its time first, then for the bucket.
- While all packets of a port wait, the port stays idle (shaping is not
  work-conserving), and the switch wakes it when the root may send next.
  Waiting packets count against `QueueBufferSize`, and in `enq_qdepth` and
  `deq_qdepth` of their leaf.

[`p4-pifo-hpfq`](examples.md) runs hierarchical fair queueing [4] in a tree next to
flat fair queueing in one PIFO: when one flow of a class stops, the tree keeps
its share in the class. [`p4-pifo-shaping`](examples.md) gives a class strict
priority with a rate limit, the token bucket of its node: while another class
sends, the shaped one gets its limit and the other the rest; alone, it still
gets only its limit. Its P4 program only classifies.
[`p4-pifo-minrate`](examples.md) guarantees each flow a minimum rate with one
PIFO and no shaping, as in [1]: the ingress keeps a token bucket per flow
(registers) and gives a packet rank 0 while its flow is within its rate, else
rank 1; what is left of the port goes to the packets above their rates.

PIFO trees come from the hardware design of the PIFO paper [1] and later
hardware, such as BMW-Tree [5], and NIC schedulers such as Loom [6]. The traffic
managers of today's programmable switches (Tofino, for example) have no PIFO
trees: their hierarchical scheduling is fixed function, a few queues per port
with priorities, weights and shapers. SP-PIFO and AIFO above are what such
switches can do. The trees model programmable traffic managers of research
hardware and NICs.

[1] A. Sivaraman et al., "Programmable Packet Scheduling at Line Rate", ACM
SIGCOMM 2016.
[2] R. Alcoz, A. Dietmüller, L. Vanbever, "SP-PIFO: Approximating Push-In
First-Out Behaviors using Strict-Priority Queues", USENIX NSDI 2020.
[3] Z. Yu et al., "Programmable Packet Scheduling with a Single Queue", ACM
SIGCOMM 2021.
[4] J. C. R. Bennett, H. Zhang, "Hierarchical Packet Fair Queueing Algorithms",
IEEE/ACM Transactions on Networking 5(5), 1997.
[5] R. Yao et al., "BMW Tree: Large-scale, High-throughput and Modular PIFO
Implementation using Balanced Multi-Way Sorting Tree", ACM SIGCOMM 2023.
[6] B. Stephens, A. Akella, M. Swift, "Loom: Flexible and Efficient NIC Packet
Scheduling", USENIX NSDI 2019.
[7] A. Saeed et al., "Carousel: Scalable Traffic Shaping at End Hosts", ACM
SIGCOMM 2017.

## Time and random numbers in the P4 program

The timestamps that the P4 program reads count simulation time in nanoseconds
since the switch was created; BMv2 counts microseconds. (`get_time_elapsed` of
`simple_switch_CLI` and `psa_switch_CLI` reports microseconds, as in BMv2.) A
field wraps around
when the time no longer fits:

| Field | Bits | Wraps after |
|---|---|---|
| v1model `ingress_global_timestamp`, `egress_global_timestamp` | 48 | 78 hours |
| v1model `enq_timestamp` | 32 | 4.29 s |
| v1model `deq_timedelta`, the time in the output queue | 32 | 4.29 s |
| PSA `ingress_timestamp`, `egress_timestamp`, PNA `timestamp` | 64 | 585 years |

From 4.29 s after the switch was created, `enq_timestamp` wraps: take the time
in the queue from `deq_timedelta`, not from
`egress_global_timestamp - enq_timestamp`.

A simulation gives the same results every time it runs with the same ns-3 seed
and run number (`RngSeedManager`, `--RngSeed`, `--RngRun`):

- `random()` of v1model and the `Random` extern of PSA and PNA draw from an
  engine of their switch. The switch seeds it from the seed, the run, its node
  id and its device index when it loads its program; a program swap keeps it.
  So each switch draws its own numbers, a switch created during the simulation
  does not change those of the others, and another run gives other numbers.
- `meter.execute_meter()` of v1model and the `Meter` extern of PSA and PNA
  count simulation time from time 0. Direct meters (`direct_meter`) count
  simulation time from the time their switch loaded its program, if BMv2 has
  [patches/bmv2-meter-clock.patch](../patches/bmv2-meter-clock.patch), as
  `install.sh` and the `Dockerfile` build it. BMv2 runs a direct meter inside
  its match table, so P4sim gives all of BMv2's meters the simulation time as
  their clock. With another BMv2 a direct meter counts wall-clock time, so its
  colors depend on how fast the simulation runs, and the switch warns once per
  direct meter when it loads the program.

This holds for ns-3's default simulator and for Unison. With MPI, events of
different ranks in the same nanosecond can run in another order from one run
to the next, so a congested network can give slightly different results
([parallel.md](parallel.md#same-results-as-the-default-simulator)).

## Timing on the wire

A frame takes (its bytes × 8 / `DataRate`) on the wire, then `Delay` to reach
the far end, which gets it whole (store and forward). The defaults are 10 Gbps
and no delay. The sender can start the next frame as soon as the last bit of
the previous one has left; it does not wait for the propagation delay. The
channel keeps the exact times, so that rounding to the simulator's 1 ns
resolution does not add up over back-to-back frames.

By default a frame takes only its own bytes. Real Ethernet puts more on the
wire; set `Framing` to `Ethernet` to model it (IEEE 802.3, the same for every
data rate):

| On the wire | Bytes |
|---|---|
| preamble and start-of-frame delimiter | 8 |
| frame check sequence (FCS) | 4 |
| padding of a frame shorter than 60 bytes (64 with the FCS) | up to 60 |
| interframe gap before the next frame | 12 |

```cpp
eth.SetChannelAttribute("Framing", StringValue("Ethernet"));
```

A 1500-byte IP packet (a 1514-byte frame) then takes 1526 bytes on the wire and
a 12-byte gap, and a 100 Gbps link carries at most 148.8 million minimum frames
per second. These bytes only take time: the far end receives the frame as it was
sent. The line coding and FEC of the physical layer (8b/10b, 64b/66b, RS-FEC)
are not added: Ethernet runs the line faster to absorb them, so the data rate is
the nominal one, on copper and fibre alike.

The P4 point-to-point device (`CustomP2PNetDevice`, installed by
`P4PointToPointHelper`) has the same `Framing` attribute; set it on both ends of
the link. A P4 switch frees such a bridge port when the device has sent the
frame, with its framing:

```cpp
p2p.SetDeviceAttribute("Framing", StringValue("Ethernet"));
```

## Queues and traffic control on hosts

A host device sends one frame at a time; the frames handed to it meanwhile wait
in its transmit queue, a `DropTailQueue<Packet>` of 100 packets by default.

Like `PointToPointHelper` and `CsmaHelper`, `SwitchedEthernetHelper` enables
flow control on the host devices: when the transmit queue is full, the device
stops the ns-3 traffic control layer, and the packets wait in the queue disc of
the device, which decides what is sent next. `Ipv4AddressHelper` installs
`FqCoDelQueueDisc` on each host device; choose another one with
`TrafficControlHelper` before assigning the addresses:

```cpp
SwitchedEthernetHelper eth;
eth.SetQueue("ns3::DropTailQueue<Packet>", "MaxSize", StringValue("5p"));
NetDeviceContainer hostDevs = eth.Install(sw, terminals);

InternetStackHelper internet;
internet.Install(terminals);
TrafficControlHelper tch;
tch.SetRootQueueDisc("ns3::PfifoFastQueueDisc");
tch.Install(hostDevs);
Ipv4AddressHelper ipv4;
ipv4.SetBase("10.1.1.0", "255.255.255.0");
ipv4.Assign(hostDevs);
```

A queue disc can only schedule packets that wait in it, so a small device queue
leaves it more to do. `eth.DisableFlowControl()` turns flow control off: no
queue disc is then installed by default, and an installed one passes every
packet on at once.
