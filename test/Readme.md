# P4sim tests

## Run

From the ns-3 root, with `./ns3 configure --enable-tests --enable-examples`:

```bash
./test.py -s p4sim                               # one suite
./ns3 run "test-runner --suite=p4sim --verbose"  # one suite, with each test case
./ns3 run p4-basic-example                       # one example
contrib/p4sim/test/run-tests.sh                  # every suite and example, with a summary
```

No environment variable is needed, and suites can run in parallel.

## Suites

25 suites, 429 test cases (425 with a BMv2 without
[`patches/bmv2-meter-clock.patch`](../patches/bmv2-meter-clock.patch), see
`p4-packet` and `p4-latency`). The first seven do not need BMv2. In an ns-3 of
[Unison for ns-3](https://github.com/NASA-NJU/UNISON-for-ns-3) configured with
`--enable-mtp`, `p4-mtp-helper` is built too: 26 suites, 450 test cases;
`run-tests.sh` skips it in any other ns-3. `run-tests.sh --no-skip` fails on
a suite or an example that is not built, as the CI's jobs with Unison do.

In an ns-3 configured with `--enable-mpi` and with OpenMPI (or another MPI)
installed, `p4-mpi` is built too: 26 suites, 441 test cases (440 without
`--enable-examples`). `run-tests.sh` skips it, and the example `p4-mpi`, in an
ns-3 without `--enable-mpi`, also with `--no-skip`; the CI's job with ns-3.49
and MPI requires both to pass. Its test that runs the example starts `mpiexec`
with up to 3 ranks, and the fat-tree comparison below up to 4; OpenMPI starts
more ranks than the machine has cores only with
`OMPI_MCA_rmaps_base_oversubscribe=1`, and runs as root only with
`OMPI_ALLOW_RUN_AS_ROOT=1 OMPI_ALLOW_RUN_AS_ROOT_CONFIRM=1`.

| Suite | Checks |
|---|---|
| `format-utils` | the decimal and hexadecimal (IPv4) strings of `UintToString` and `Uint32IpToHex`; the P4 file paths and `P4SIM_DIR`; a call to one of the removed conversions does not compile (checked at compile time) |
| `p4-topology-reader` | reading a topology file; blank lines after the header are ignored and missing or malformed links fail the file; a file with a node index out of range, also a negative one, a network function of a switch that does not exist, or a negative count fails, and the network functions are optional; a node without a link is still created; a file that fails creates no node, and a right one creates its nodes in the order of its links; more switches and hosts than an `int` holds, or more links over several reads of one reader, stop the program with a message; a line beyond the links and the network functions that the first line declares fails the read, and the reader says so on stderr; a fat tree needs an even number of pods, from 2 to 1420, else both fat-tree helpers stop the program |
| `p4-p2p-channel` | the P4 point-to-point channel; short frames on a 100 Gbps link keep the exact line rate; `CustomHeader` fields of 1 to 64 bits take the values that fit, and survive a round trip; `CustomP2PNetDevice` puts a custom header on each layer and operator where the protocol fields say (the field before it names it, 0xDC, and the custom header holds what that field named) and the receiving device takes it off: UDP and TCP (with options), for a port in the range and another, with checksums, and the fragments of a datagram arrive as they were sent; on layer 3 and 4 REPLACE the receiving device drops the frames with the custom header; ICMP passes every placement unchanged; `SetWithCustomHeader (true)` adds no custom header until one is set; a custom header needs a protocol field that exists and is wide enough for the number it holds |
| `channel-state-test-suite` | the states of the switched-Ethernet channel |
| `switched-ethernet-host` | the transmit queue of a host device; short frames keep the exact line rate on 100 and 400 Gbps links and at the default rate, 10 Gbps; a link between nodes of two systems (`Node::GetSystemId()`, as a parallel simulator gives them) stops the simulation, between hosts and between switches (each in a child process), and nodes of one system run; as in CSMA, the promiscuous callback gets every frame, without its header and with its packet type, and the receive callback the frames for the host; a P4 switch without a P4 program (NIC mode) has no transmit queue on a switched-Ethernet port, and its `Send()` returns false when no port takes the frame; in NIC mode it passes the frames for its address, a group or the broadcast address up the stack, and every frame to its promiscuous callback with its packet type, as a host does; a host sends and receives raw frames through packet sockets (`PacketSocket`), with the bytes after the EtherType as sent, also a VLAN tag |
| `p4-queue` | egress queue: capacity, rate, FIFO, per-port rate, priorities; the first element of a rate, per port or for all ports, leaves at once |
| `p4-traffic-manager` | the VOQ + fabric traffic manager; its `Drop` trace fires for every drop that it counts, also for a frame that the datapath drops after the dequeue, and then with the port free again, so that the sink may dispose of the traffic manager; a disposed traffic manager keeps its statistics, answers its queries with 0 and takes no frame; a datapath may report the outcome of a frame from the transmit callback itself; the fabric moves a frame only when it has moved the one before, at `FabricRate`, with a backlog or without |
| `p4sim` | v1model, PSA and PNA load their program; Thrift ports, also from a base close below the ports of outgoing connections; a switch starts without BMv2's notification socket when nanomsg has none left (512 for a process; this case needs nanomsg's headers and a BMv2 built with nanomsg); `BmLogLevel` and its default, `off`; errors in a flow table are printed with file and line; a switch runs commands again during the simulation; `WarnOnce()` from eight threads at once prints each warning once, and nothing else; `P4Helper`'s ASCII trace writes the switch events, in whole lines also when eight threads share one stream; the version macros of `ns3/p4sim-version.h` agree with each other |
| `p4-packet` | frames sent into a switch and the frames that leave it, on v1model, PNA, PSA and the pipeline core; a frame from a host on a switched-Ethernet port enters on that port; the PSA and PNA externs `Counter`, `Meter`, `Hash` (also with a max of 0, which counts as 1) and `InternetChecksum`, and `Random`, which p4c compiles into v1model's `random()`; `remove_header` on a member of a header union: the packet length loses the bytes of the member that BMv2 invalidates (since BMv2 1.15.9 any member invalidates the union); `random()` follows ns-3's seed and run, with an engine per switch; a direct meter counts simulation time on v1model and the pipeline core (only with a BMv2 that has `patches/bmv2-meter-clock.patch`), and a switch warns once per direct meter if it counts wall-clock time (also after a program swap); v1model gives the program the ingress and egress timestamps and the parser error (`PacketTooShort`, `NoError`); clones to a multicast group and a port at once (`AddMirroringSession(session, port, group)`) on v1model, PSA and the pipeline core; another drop port (`DropPort`) on v1model and the pipeline core, per switch; the pipeline core's resubmit, recirculation, clones (also to a multicast group), multicast and LAG multicast, action profiles and selectors, multicast groups and nodes that the runtime CLI commands of an `.stf` file change (`P4FlowTableLoader`), and its limit of passes for a program that resubmits or clones without end; a resubmitted pass on PSA starts with the frame, the length and the ingress port of the pass before it, no valid header and empty header stacks; PSA's egress parser starts with empty header stacks, also if the ingress parser filled them; v1model and PSA drop a frame that goes back into the pipeline (resubmit, recirculation, an egress clone that the egress drops) more than 4096 times at one point in time, with one warning per switch, and each frame on its own; a frame whose passes take time (`PipelineDelay`, `SwitchRate`, the fabric of the VOQ path) goes back more often and still leaves |
| `p4-externs` | a meter extern of a PSA or PNA program counts simulation time (rates set by `psa_switch_CLI` or `P4RuntimeApi`); `P4RuntimeApi` reads, writes and resets a PSA counter extern and sets, reads and unsets meter rates, by index and for the whole array |
| `p4-controller` | `P4Controller`, read back from the switch: flow entries on v1model, PSA, PNA and the pipeline core, the registered switches by index (`GetSwitch()`, read through `P4RuntimeApi`), action profiles and a meter array on v1model (the rates read through `P4Controller` too), mirroring sessions on v1model and PSA, also one to a port and a multicast group (read with `psa_switch_CLI`); `P4RuntimeApi` with a null output argument fails; the mirroring, queue and time commands of `simple_switch_CLI` and `psa_switch_CLI`; `StartThriftServer` with a flow table loaded in the process; four switches that start their Thrift servers in four threads at once each serve the commands of their target; the Thrift server of a destroyed switch closes the connections opened before and its port, and one that cannot take a client (`accept()` fails) ends the process with a message (in a child process); a client that stops in the middle of a call holds up neither the calls nor the stop of another switch, and a switch stops its server also while a client does not read a reply of 16 MiB; a queued reset cannot clear the tables once the switch marks its services as stopping; `ThriftAddress`: by default the server listens on all addresses, with `127.0.0.2` on that address alone, where the CLI that loads the flow table connects, also when set after initialization; changing it after the server starts ends the simulation, through the attribute or the core (in child processes) |
| `p4-flow-table-loader` | the in-process flow-table loader against the runtime CLI: a flow table goes into two switches, one each way, and everything its commands can change (entries with key, priority, timeout, action and data or member and group, direct counters and meters, default entries, members and groups of action profiles, multicast groups, nodes and LAGs, mirroring sessions, queue depths and rates, registers, counters, meters, values of parser value sets) and the errors printed must be the same. [`p4src/flow_table/flowtable_v1model.txt`](p4src/flow_table/flowtable_v1model.txt) holds every command (also of action profiles, selectors and indirect tables, their deprecated forms, an action profile that two tables share, parser value sets, custom CRCs, the commands that only print, and unknown commands), match kind (exact, lpm, ternary, optional, range) and value format, and the CLI's errors; also a `valid` key (in a program the test generates), PSA, its externs, PNA and the pipeline core; `reset_state` in a flow table; values of parser value sets of 16 and 12 bits, which BMv2 1.15.9's CLI sends with a byte too many (only in the process); a file with a command that only the CLI runs, or a value that ends the CLI, goes to the CLI as a whole; `mc_node_destroy` of a node whose group `mc_mgrp_destroy` removed (BMv2 throws) ends the file as in the CLI, with its message; `reset_state` on v1model and the pipeline core clears what a flow table set, also the multicast groups and the members and groups of action profiles (a new group gets handle 0 again) |
| `p4-digest` | every `digest()` gives one record to the `Digest` trace, with the fields of its learn list, when the ingress processes the frame (v1model, pipeline core); after a program swap the records follow the new program; L2 learning with `P4Controller`'s digest callback: learned hosts are no longer flooded; a destroyed controller gets no digests, and each switch is registered once; `P4Controller` logs each switch event once, also when connected twice, and none once destroyed, and sets the flow table file of a switch and the file it shows |
| `p4-drop-trace` | the trace `PacketDrop`: every packet that the pipeline drops is reported once, with its reason, ports, length and id. The program drops a frame in the ingress and one in the egress (v1model, also on the VOQ path, PSA, the pipeline core; PNA in its main control); a full input buffer, for arriving frames the same as `MacRxDrop`, and for resubmitted and recirculated ones; full output queues, the same packets as `QueueDrop` (strict priority, a PIFO that pushes packets out, PSA, PNA), with the same frames at the same times as without a sink; the buffers of the traffic manager, the same as its `Drop`; a busy port without a queue; a multicast group that does not exist or has no port; a frame that goes back into the pipeline without end, also as an egress clone. A clone request without a destination is not reported. The log of `P4SwitchCore` has a line for each drop (checked for the drops of the program and of a multicast group) |
| `p4-config-swap` | `EnableSwap`: an idle switch swaps its program at once, a busy one when its last packet has left; frames that arrive meanwhile wait and use the new program, whose PHV has one header more (v1model through `P4Controller` and `simple_switch_CLI`, PSA; also with frames in the transfer buffer; PNA also busy, waiting for the frames in its output queues, and a swap that waits for a frame in the pipeline takes place when the full output queue drops it; v1model with the VOQ fabric the same when the traffic manager drops it; the pipeline core idle only); a swap asked for in another thread than the one that created the switch, as a parallel simulator runs the events, also takes effect at once in an idle switch; without `EnableSwap` the program stays |
| `p4-egress` | a congested switched-Ethernet port sends back to back at its line rate; a switch with a full egress queue, or one whose port just refused a frame, can be destroyed |
| `p4-switch-rate` | `SwitchRate` limits the whole pipeline, 0 means no limit, a full input buffer drops |
| `p4-pipeline-delay` | `PipelineDelay` delays every packet by the same time without lowering the throughput (default egress path, VOQ, PSA, PNA, pipeline core, with `SwitchRate`, on a congested port), once per pass for recirculated frames and clones, once for a resubmitted frame (v1model and the pipeline core, whose egress clone leaves with its original); a switch with packets in its pipeline can be destroyed |
| `p4-transfer-buffer` | `TransferBufferSize`: a congested port holds that many frames after the egress and still sends back to back (v1model, PSA; default 0); a high-priority frame does not overtake the frames in the buffer; a packet that the egress drops does not free a sending port; the same on v1model with `EnableVoqFabric`, where the traffic manager counts the frames that reach the wire, and their bytes with the headers that the parser extracted |
| `p4-queue-scheduler` | `QueueScheduler`: strict priority is the default, also by its name, and counts the drops of its full queues; in PSA, priority 0 goes to queue 7 as in psa_switch with priority queues, which `SetEgressPriorityQueueDepth()` names. `PifoQueues` alone. `P4PifoScheduler`: frames leave by rank, of equal ranks in their order, also with a transfer buffer; `enq_qdepth` and `deq_qdepth` count the PIFO; a full PIFO drops the largest rank or the arriving frame; one rank for all frames gives the same frames at the same times, and the same drops, as a priority queue (also when full), rank 7 − priority the same as strict priority; `RankField` by its name or full name, and the errors for a missing, ambiguous or too wide field (in PSA, the copies of the standard metadata are no fields); the queue commands that do not apply; a program swap finds the new program's rank field. A scheduler's input fields reach it, with the switch's clock and the frame's length, and its output fields the egress (64 bits, fields without a name), in v1model and PSA (after the egress parser). `PifoTreeShape` and `PifoTree` alone: the text of a tree and why a text is none; the ranks that the levels give out, which above the leaf may be another packet's; random operations against a plain reference; one node is a PIFO with tail drop. `P4PifoTreeScheduler`: the order of the reference, `enq_qdepth` and `deq_qdepth` of the leaf and the ranks the levels gave out (`DequeueRankFields`); a full tree and a missing leaf drop; the tree `root` sends the same frames at the same times as `P4PifoScheduler` with tail drop, and runs a program without a leaf field. Shaping: `PifoTree` with times by hand (a held class lets the other pass, an element waits for the one below, a class reference lets out the class's smallest packet, pacing in one node, waiting packets count) and random operations with times against the reference; in the switch (`ShapingFields`), held frames let others pass and leave at their time while the port idles meanwhile, a paced tree `root` spaces its frames, a shaped class with priority leaves at its times, a time at a lower level (`shape1`, also with level 0 unnamed) holds that node's references, and shaping fields without delays change nothing. Token buckets and limits (`NodeRates`, `NodeLimits`): `PifoTree` by hand (a rate spaces a class, a burst lets its bytes out at once and fills again when idle, nested rates do not hold back a sibling, the bucket runs after the program's time, references that passed a bucket wait behind a sibling with priority, limits drop and count, the root's rate shapes the output) and random operations against a plain reference of buckets and limits, where no item leaves before the next dequeue time; in the switch, frames leave at the rate of their bytes, a burst leaves back to back, a limit drops and counts (`GetNodeDrops`), and the root's rate spaces the frames by rank. A rate set while references wait: the bucket keeps the bits it lacks, and the references that passed it pass again at the new rate (faster, slower, none; the root at its next item). Buckets and limits per port (`2/a:50Mbps`) and from `SetNodeRate` and `SetNodeLimit`, on the scheduler alone: the port's own wins, a node's for all ports replaces them, a rate wakes the ports with a tree in their order, a limit none; `Dispose` frees the packets and keeps the drops. In the switch, a rate set during the simulation reaches the waiting frames at once, and a scheduler kept after its switch was destroyed (strict priority, PIFO, PIFO tree) holds no packet. Buckets and limits from a text (`SetNodeRates`, `SetNodeLimits`): a port's own entry wins in any order, 0 removes one, a text with a mistake says what is wrong and changes nothing; the flow-table commands `set_node_rate` and `set_node_limit` at start-up (v1model and PSA; a mistake and a switch without a PIFO tree are reported with their line) and in a file that the switch runs during the simulation, which sends the same frames at the same times as `SetNodeRate`. In PSA, `P4PifoScheduler` and a PIFO tree whose root has a rate send by rank, the tree at the rate of the frames' bytes. In PSA with `ClassOfServiceQueues`, the class of service chooses the queue: the highest class leaves first, a class without a queue becomes class 0, also for the egress; without it, the frames keep their order; the attribute aborts on v1model and with `P4PifoScheduler` (each switch in a child process); the queue traces (`QueueEnqueue`, `QueueDequeue`, `QueueDrop`) on v1model with strict priority and with a PIFO that pushes packets out, on PSA and on PNA: each packet that enters leaves or is dropped, with its id, its time in the queues, the backlog of the port and the queue depths that the program sees; a queue command for a priority that a port does not have returns an error |
| `p4-bridge-port` | CSMA and point-to-point bridge ports next to a switched-Ethernet port; ports whose device has no `PhyTxEnd`; a port whose device drops frames inside `SendFrom()`; a port whose link is down drops its frames and stays free (also a CSMA device detached from its channel, which asserts in `SendFrom()` on ns-3.49); with and without the VOQ fabric, also with a transfer buffer, where the traffic manager counts the refused frames as dropped; devices that cannot be bridge ports (`SwitchedEthernetHostDevice`, no `SendFrom()`) are refused; the promiscuous callback of a switch with a P4 program gets every frame of a switched-Ethernet port and of a bridge port without the Ethernet header, with its EtherType, its addresses and its packet type, and the frame goes on into the program unchanged |
| `p4-latency` | target profiles ([doc/latency-model.md](../doc/latency-model.md)): Model A's vectors A1-A8 and its warnings; a profile number that does not fit its field is an error; the latency features of a program (also one that extracts into a header union stack) and of a packet, and the observer of BMv2's events registered when the program loads, not at the first packet; store-and-forward with the tofino-like profile (latency, first and last bit, order); the cut-through scenarios C1-C9 of the reference ASIC, cycle for cycle; the promiscuous callback of a cut-through switch gets every frame once, when its decision bytes have arrived; learning tables (capacity, replace the oldest, aging, control-plane delay, entries the control plane deletes, clears or resets, through the runtime API and through the runtime CLI); on the default simulator and with a simulator that has a clock per thread (Unison's, which the test stands in for), the runtime CLI reads the time, removes learned entries, asks for a swap and sets the rate and depth of a queue that has no packet yet without a simulator event or a clock read in its thread (which such a simulator does not have, and the default one does not protect), and the learning table no longer counts the removed entries; with a clock per thread, nor does an event of a node of another system that removes learned entries and asks for a swap through the runtime API (on the default simulator it uses the events at once, as before). An event in another system loads a direct meter (with the BMv2 meter clock patch), sets meter rates, changes priority queue rates and depths and sets PIFO node rates. The tests check meter colours, queue eligibility and port wakeups with both clock models. v1model and PSA retry if a rate change makes a packet eligible between a failed dequeue and the next time check. The suite also checks the bytes each kind of port puts on the wire around a frame; without a queue, a CSMA bridge port is busy for a frame, its FCS and the channel's delay (v1model, pipeline core), and the first bit of a frame it receives; without a queue, a port is busy for the frame as the egress sends it (a header added or removed, the frame dropped) |
| `p4-pna` | a PNA switch forwards, and drops what its program does not send; its flow table file (`bm_CLI` commands) is loaded; a full output queue drops; frames wait in the output queue while a frame that the node itself sent through the device is on the wire; a program that calls `recirculate()` or `mirror_packet()` is rejected with a clear message |
| `link-framing` | Ethernet framing (preamble, FCS, padding, interframe gap) on the switched-Ethernet channel and the P4 point-to-point device; between two hosts, through a switch, and when a point-to-point bridge port reports the end of a frame |
| `p4-mtp-helper` | only with Unison's `--enable-mtp`: `P4MtpHelper::GetSystems()` puts a switch and its switched-Ethernet hosts into one system and lets a P4 point-to-point link with a delay connect two, so that each node of a network of such links is a system; a link without a delay or below the minimum lookahead, a CSMA link and by default (without the second argument) a switched-Ethernet link between switches keep the network in one system; with `P2P_AND_ETHERNET_LINKS` a switched-Ethernet link with a delay connects two systems too, one without a delay or below the minimum lookahead does not; `Partition()` without `Enable()`, a second time, or in an event once `Simulator::Run()` has started (at 0 s and at 1 ms), and `Detach()` or `Reattach()` (by index and by device) on a switched-Ethernet link that it cut, stop the simulation (each in a child process); in two threads, the network delivers the same frames at the same times as with ns-3's default simulator with a P4 point-to-point link between two systems, with a switched-Ethernet one, with cut-through switches and every switched-Ethernet link between systems, and with `Partition()`'s default links (one system), and `Partition()` adds a point-to-point `SimpleNetDevice` with the link's delay to each end of a cut switched-Ethernet link and nowhere else (in child processes) |
| `p4-mpi` | only with `--enable-mpi`: the example `p4-mpi`, run by `mpiexec` with 1, 2 and 3 ranks, with 3 ranks of the null message simulator and with the ranks of `P4MpiHelper::Partition()` in 2 and 3 ranks, receives every packet, each run the same packets at the same times, and each rank simulates the switches it should (only with `--enable-examples`; from the top folder of ns-3, as `test.py` runs the tests). `P4MpiHelper::GetRanks()` on a line of 4 switches with a host each gives 1 to 5 ranks blocks of neighboring switches with their hosts, the highest ranks empty with more ranks than switches; a minimum lookahead above the delay of the links, or a CSMA link between two switches, keeps their nodes in one rank. In a child process with MPI in one process and nodes of rank 1: `P4PointToPointHelper::Install()` gives the devices of a link between two ranks an `MpiReceiver` each and those of a link inside a rank none, and `P4P2PChannel::EnableMpi()` gives them to a link installed before MPI; a packet to the other rank over a link without them, a packet whose serialized size does not fit into an MPI message, a switch port on a CSMA channel with a node of another rank, and a switched-Ethernet link between two ranks stop the simulation with their messages; a switch of another rank gets no P4 core and no Thrift port, so it can have the explicit `ThriftPort` of a switch of this rank; `P4MpiHelper::Partition()` gives the nodes of rank 1 rank 0 in one process, and stops the simulation without MPI or once the simulation has started (in an event at 0 s and at 1 us) |
| `switched-ethernet-traffic-control` | flow control on host devices: a queue disc schedules the backlog of a host, `FqCoDelQueueDisc` is the default, `DisableFlowControl()` installs none; byte queue limits (`SetQueueLimits()`) keep the backlog in the queue disc even when the device queue has room |

`p4-controller` also needs `simple_switch_CLI` and `psa_switch_CLI`, `p4sim`,
`p4-config-swap` and `p4-latency` `simple_switch_CLI`, `p4-externs` `psa_switch_CLI`,
`p4-flow-table-loader` all three runtime CLIs.

[`examples-to-run.py`](examples-to-run.py) lists the examples that `test.py` and
`run-tests.sh` run, with their arguments, and that must exit with 0. The examples
check their results: they print `[PASS]` or `[FAIL]` and exit with 1 if a check
fails (`examples/example-check.h`). `test.py --example` takes no arguments, so
`run-tests.sh` runs an entry with arguments with `./ns3 run`.

With Unison or MPI, `run-tests.sh` also compares runs of `p4-benchmark` on
a fat tree with `--k=4 --ports=mixed --linkDelay=1us --load=0.1 --packets=50`.
Every run must deliver all 400 packets (`--MinDelivery=1`). At this low load,
the number of packets received, the number of frames sent by the switches
and the sum of packet arrival times in nanoseconds must match exactly.

- With Unison, the runs in 2 and 4 threads must match ns-3's default simulator
  (`--threads=0`). For `p4-multithread`, the script also compares the packet
  count and arrival sum in 4 threads with the default simulator, once with
  point-to-point links between switches and once with `--ethernet`.
- With MPI, the runs with `--mpi` in 2 and 4 ranks must match the run in 1 rank.

Use `run-tests.sh --repeat-parallel=N` to repeat just these comparisons
(`N` is a positive integer, default 1). Each round runs its own reference
and every round must pass. The weekly CI run uses 20 rounds in its Unison
and MPI jobs.

The summary counts each invocation in each round as one example run.
As for the suites, the totals include entries skipped because they were
not built.

## Test data

Each P4 program has a directory under [`p4src/`](p4src) with its source, compiled
JSON and, if used, flow table (`flowtable_*.txt`) and topology (`topo.txt`). The
tests never read `examples/p4src`. The JSON is committed, so p4c is not needed; to
regenerate it, run `p4c-bm2-ss` (v1model), `p4c-bm2-psa` or `p4c-bm2-pna` with
`--p4v 16 -o <name>.json <name>.p4`, then run the tests again (another p4c version
can change details such as generated names; `resubmit_psa.json` comes from p4c
1.2.5.19, as 1.2.5.17 leaves the header stack out of it).

## Packet tests

`p4-packet` runs the `.stf` files in [`p4src/forward`](p4src/forward) on a switch
with three ports, once per architecture: `forward_v1model.p4`, `forward_pna.p4` and
`forward_psa.p4` behave the same, and the pipeline core (`P4SwitchArch` 3) runs
`forward_v1model.p4`. [`p4src/drop`](p4src/drop) checks `mark_to_drop()` in the
ingress and in the egress, on v1model and the pipeline core, also with `DropPort` 0 (`drop_port.stf`, next to a switch with the default drop port; `clone_drop_port.stf`: port 0 still sends clones); `drop_psa.p4` and `drop_pna.p4` are for `p4-drop-trace`. [`p4src/priority`](p4src/priority) checks the
priority queues of v1model, [`p4src/resubmit`](p4src/resubmit) and
[`p4src/recirculate`](p4src/recirculate) its resubmit and recirculation (`resubmit_psa.stf`: PSA's resubmit, and header stacks in its egress),
[`p4src/clone`](p4src/clone) its clones and those of PSA (also to a multicast group, and with `*_port_mc*.stf` to a group and a port at once, a session that the test adds with `AddMirroringSession(5, 2, 1)`), the instance type of a multicast copy and of a resubmitted packet in the egress, [`p4src/primitives`](p4src/primitives)
`digest()`, `hash()` with max 0, `random()` with lo > hi and meters on simulation
time (`meter.stf`; `direct_meter.stf` for a direct meter, with a BMv2 that has
`patches/bmv2-meter-clock.patch`), [`p4src/lag`](p4src/lag) the LAG member that its multicast picks, and multicast groups and nodes that the commands change (`update.stf`), [`p4src/selector`](p4src/selector) action profiles and action selectors (the member that a group's hash picks). The
pipeline core runs the resubmit, recirculation, clone, LAG and selector programs of v1model
too; `*_pipeline.stf` expect its frame order (its egress runs right after the
ingress, without queues), and `clone_loop_pipeline.stf` checks that it stops a
program that resubmits or clones without end. [`p4src/bounds`](p4src/bounds) checks register, counter
and meter indices out of bounds and a frame that `truncate()` makes shorter than an Ethernet header, and
[`p4src/externs`](p4src/externs) the externs of PSA and PNA programs
(`externs_pna.p4` has no `Counter`: p4c cannot compile it for BMv2's PNA yet).
[`p4src/loop`](p4src/loop) checks that v1model and PSA drop a frame that goes back
into the pipeline without end (resubmit, recirculation, egress clone), once it has
done so 4096 times at one point in time.
The format is a subset of p4c's STF, with the commands of the runtime CLI:

```
# comment
mirroring_add 5 2                             # clones of mirroring session 5 leave port 2
mirroring_add_mc 6 1                          # clones of session 6 go to multicast group 1
mc_set_lag_membership 3 1 2                   # v1model: LAG 3 has the ports 1 and 2
mc_mgrp_create 1                              # multicast group 1
mc_node_create 0 2 | 3                        # node 0 (rid 0): port 2 and LAG 3
mc_node_associate 1 0                         # node 0 is in group 1
meter_set_rates MyIngress.mtr 0 0.001:1 0.002:2   # as in simple_switch_CLI, per microsecond
at 1100                                       # the following frames are sent at 1100 µs
packet 0 0000000000fe 000000000010 0800 ...   # send this frame into port 0
expect 1 000000000011 0000000000fe 0800 ...   # this frame leaves port 1
register MyEgress.egress_frames 0 2           # after the run, this register holds 2
counter IngressImpl.frames 0 1                # after the run, this counter has counted 1 packet
enqueue 1 18                                  # a frame of 18 bytes enters the queues of port 1
```

A line that is not `packet`, `expect`, `at`, `register`, `counter` or `enqueue` is a
command of the switch's runtime CLI (`simple_switch_CLI`, `psa_switch_CLI` or
`bm_CLI`), as in a flow-table file: `P4FlowTableLoader` runs these lines in file
order before the first frame (so `table_add`, `act_prof_create_member`,
`mc_node_update` and the others work too), and a command that fails, or that
only the CLI runs, fails the test.
Frames are Ethernet frames in hex; spaces are ignored and `*` in `expect` matches
any nibble. A test passes if each port sends exactly the frames expected on it, in
that order. Frames are sent at 1 ms unless an `at` comes before them, so frames
to one port queue up. A file with `enqueue` lines needs one for each frame that
enters the output queues, in that order, with the length that the trace
`QueueEnqueue` reports (PSA's recirculation port is 4294967290).
To add a case, add an `.stf` file and its name in `p4-packet-test-suite.cc`; a new
program goes in its own directory as `<dir>/<dir>_<arch>.p4`.

## Writing a test

- Find data with `SetDataDir(NS_TEST_SOURCEDIR)` and `CreateDataDirFilename()`.
- Leave `BmLogLevel` at `off` (the default); at `trace` the BMv2 log is written
  for every packet.
- Leave `ThriftPort` at 0. A switch reserves a free port starting at
  `$P4SIM_THRIFT_PORT_BASE` (9090) with a lock on `/tmp/p4sim-thrift-<port>.lock`,
  so parallel runs never share a port.
- Keep tests small: every packet runs through the BMv2 pipeline.
- Call `Simulator::Destroy()` in `DoTeardown()`, which also runs after a failed check.
- A failed `NS_TEST_ASSERT_*` check does not end the test case (the test runner
  continues on failure unless it runs with `--stop-on-failure`): check a size or
  a pointer with an `if` before you use it.
- A P4 JSON that fails to load aborts the process (`NS_FATAL_ERROR`), so it can
  only be tested in a separate process.
