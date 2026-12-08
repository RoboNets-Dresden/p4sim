# p4sim: open items and plans

This file lists what is known to be missing or wrong in p4sim, and what is
planned. Most items were found while reviewing the PRs of November 2026. Each
item says what the problem is, what we propose, and where it stands. A PR that
resolves an item removes it from this file.

Branches: `main` holds P4sim 2.0 and later. `main-deprecated` keeps the 1.x
line (bridge ports only, the old timing model) and gets no more changes.

## Design questions

### Where does a congested switch hold its backlog?
- **Today.** The backlog builds up in the TM queues between the ingress and the
  egress (the queue scheduler, or the VOQs), where scheduling and AQM belong. After
  the egress, each port has a transfer buffer (`TransferBufferSize` frames): a
  plain FIFO that stands for the hardware port queue. A port takes packets from
  the TM while it is idle or its transfer buffer has room; the buffer never
  drops, and its frames are not overtaken. The default, 0, keeps the earlier
  behaviour: a port takes the next packet only when it is idle. (#22's per-port
  ns-3 `QueueDisc` after the egress was removed before 2.0: as the port took one
  packet at a time, it never held more than one.)
- **Literature check (November 2026), Tofino and Tofino 2.** We have not
  measured this on hardware; these are published sources.
  - The backlog of an oversubscribed port sits in the TM's shared buffer
    between the ingress and the egress pipelines; all admission control and
    drop thresholds are in the TM (Tofino Native Architecture application note
    §2, §5.7; Bosshart et al., SIGCOMM 2013, §4; Arista 7170 white paper).
  - The TM scheduler dequeues per port at the port's speed, and the path after
    it (egress parser buffer, egress pipeline, deparser, egress buffer, MAC) is
    flow-controlled by credits: only a few packets are in flight after the
    dequeue, and the egress parser never drops. The sizes of these buffers are
    not public.
  - `enq_qdepth` and `deq_qdepth` are TM queue depths (in 80-byte cells on
    Tofino, 176-byte cells on Tofino 2); packets already dequeued are not
    counted. Whether the dequeued packet itself counts is not documented
    (BurstRadar, APSys 2018, assumes it does; Intel's open-source tofino-model
    and BMv2 do not).
  - So this design matches the hardware.
- **Still open.**
  - The default size of the transfer buffer: no public value; a rough
    estimate is one or two full-size frames at 100 Gbps. It is 0 for now.
  - The queue depth: the dequeued packet does not count in `deq_qdepth` (as in
    BMv2), and neither do the frames in the transfer buffer.

### Store and forward, or cut-through?
- **Today.** Every hop is store and forward: a device gets a frame only when its
  last bit has arrived, so each hop adds one serialisation time (120 ns for a
  1500-byte frame at 100 Gbps). The exception is a switch with the
  `cut-through-reference` target profile ([latency-model.md](latency-model.md)),
  a zero-buffer cut-through switch.
- **Question.** Tofino can also forward cut-through, starting on a frame before
  it has fully arrived (it is store and forward by default). Cut-through with a
  queue is not modelled: no published data covers it.

## Feature gaps

- **PSA and PNA.**
  - PNA has no Thrift service of its own (BMv2's `pna_nic` has one, for the
    time commands of `pna_nic_CLI`); its `FlowTablePath` holds `bm_CLI` commands.
    Not planned: the service adds only `get_time_elapsed` and
    `get_time_since_epoch`, P4sim keeps only the errors of a flow-table file,
    not its output, and a simulation reads its time with `Simulator::Now()`.
  - PSA and PNA give no digest records: BMv2's `psa_switch` and `pna_nic` do
    not pass digests on either, and p4c 1.2.5.19 rejects `Digest.pack()` in a
    PSA or PNA deparser ("not supported within a deparser on this target"), so
    no BMv2 JSON holds a PSA or PNA digest. Report this to p4c first.
  - PNA has no `recirculate()` and no `mirror_packet()`, as `pna_nic` has
    neither; a PNA program that calls one is rejected when it loads.
  - Externs (`utils/psa_externs`): `Counter`, `Meter`, `Hash`,
    `InternetChecksum` and `Random` work in PSA and PNA programs. p4c does not
    compile the rest for BMv2: p4c 1.2.5.17 leaves a PSA `DirectCounter` out of
    the JSON and stops on a `DirectMeter`; p4c 1.2.5.17 and 1.2.5.19 stop with a
    compiler bug on a PNA `Counter` (`PNA_CounterType_t`). Report these to p4c.
    The flow-table file of a PNA switch (`bm_CLI` commands, also in the
    process) does not know the meter externs; `P4RuntimeApi` and `P4Controller`
    do.
- **Queue schedulers** (`QueueScheduler`, [switch.md](switch.md#queue-schedulers)):
  v1model and PSA switches. The PNA NIC keeps queues of its own, the pipeline
  core has none, and the VOQ + fabric traffic manager is a path of its own and
  stays apart. PSA maps `class_of_service` to a queue with `ClassOfServiceQueues`
  (off by default, as psa_switch does not).
  - PIFO trees (`ns3::P4PifoTreeScheduler`) schedule (`p4-pifo-hpfq`) and shape
    (token buckets and backlog limits per node, `NodeRates` and `NodeLimits`,
    also per port and at run time with `SetNodeRate` and `SetNodeLimit` or the
    flow-table commands `set_node_rate` and `set_node_limit`,
    `p4-pifo-shaping`; times from the program, `ShapingFields`); a PIFO gives
    minimum rates from a token bucket in the ingress (`p4-pifo-minrate`). Open:
    the scheduling transactions of the parent at
    the time a shaped element comes out, as in the PIFO paper (here the ranks
    and times come from the ingress; only the built-in buckets run then); a
    bucket below the root that holds its node's packets at the
    output, as Linux `tbf` (now it holds the node's references in front of
    the parent, which may send those that wait there back to back);
    `set_queue_rate` of `P4StrictPriorityScheduler` during the simulation
    takes effect at the port's next dequeue, as in BMv2 (a port waiting for a
    rate-limited packet keeps the time of the old rate). Not
    planned: a P4 program per node
    that runs at enqueue and dequeue (as PIFO-TM), one tree shape per port,
    changing the tree at run time, and dropping the largest rank in a full tree
    (it would have to remove a reference at every level). The rank examples
    (STFQ, LAS, EDF, HPFQ) and the approximations SP-PIFO and AIFO exist
    (`p4-pifo-*`).
  - AIFO (`examples/p4src/pifo_approx/aifo.p4`) learns the queue length from the
    egress, after a packet left; the ingress of real hardware may see it sooner.
    With LAS, whose ranks only grow, it drops a long flow's retransmissions too
    (`p4-pifo-las`); a sampled or per-flow window is not tried.
  - A `P4QueueDisc` (P4 in an ns-3 queue disc, for NICs and hosts) waits for a
    test with a P4 SmartNIC.
- **`PipelineDelay` follow-ups (#59).**
  - No separate egress delay (decided November 2026): one delay before the TM is
    enough. With the same total and a port that takes its packets early enough
    to keep the line busy, a second delay after the TM would send the same frames
    in the same order at the same times (by analysis, not measured). Only the
    timestamps that the P4 program sees and the timing of egress clones would
    differ.
  - A model per stage (Tofino's ingress and egress share a fixed number of
    match-action stages; register accesses may add time). BMv2's JSON has no
    stage allocation, so p4sim cannot see the stages.
  - The default is 0. No published figure covers the whole pipeline; the
    attribute's help text gives a measured one for scale.
- **Runtime CLI during the simulation.** The Thrift server of a switch runs in
  its own thread, so a CLI that runs during the simulation changes the switch
  without synchronisation with it. The CLIs are for before and after the
  simulation, `P4Controller` for changes during it. (A CLI that connects after
  its switch was destroyed gets an error: the services of a switch stop before
  it is destroyed.)
- **Target profiles** ([latency-model.md](latency-model.md)).
  - Cut-through works with v1model, switched-Ethernet ports and no buffer only;
    Tofino's cut-through with a queue, PSA and bridge ports have no model.
  - No egress pipeline model, no Model A data for 25G and 40G, means only (the
    DPTP ranges are in the profile but not used for jitter).
  - The fixed time from the ingress pipeline into the queue (between Model A's
    T2 and DPTP's Q) has no value; no control-plane delay for Tofino.

## Performance

Measured in [performance.md](performance.md) (November 2026); the shares are of
the run time in the default build.

- **Flow-table commands that only the CLI runs.** The flow table runs in the
  process (`P4FlowTableLoader`), but a file with one of the few commands left
  (`help`, `shell`, `load_new_config_file`, `swap_configs`, `port_add`,
  `port_remove`, `write_config_to_file`, `serialize_state`,
  `set_toeplitz_hash_key`, `mc_dump`, `EOF`, on PSA `mirroring_get`, the multicast commands of PNA, which
  `bm_CLI` cannot run either) still starts the Python CLI for the whole file, at
  about 85 ms per switch. Add them to the loader, with cases in
  `p4-flow-table-loader`, when a flow table needs them.
- **The time per hop grows with the network**: the instructions per hop stay the
  same, but from k=4 to k=8 the cycles per hop double (77,000 to 151,000), as the
  state of 80 BMv2 switches no longer fits in the caches. Fewer allocations per
  packet (`ConvertToBmPacket()`, below) help here too.
- **`ConvertToBmPacket()`** allocates and copies each frame twice (1 to 2 %).

## Bugs and cleanups

- **BMv2.**
  - Upstream fix for BMv2's bundled spdlog (`registry.h`), which GCC rejects from
    C++20 on; until then, P4sim builds with a fixed copy of these headers
    (`CMakeLists.txt`, `patches/bmv2-spdlog-cxx20.patch`).
  - Upstream fix for BMv2's log macros: `BMLOG_DEBUG` and `BMLOG_TRACE` evaluate
    their arguments (packet IDs, table keys and entries as strings) before the
    logger checks the level: 23 to 40 % of the instructions of a simulation while
    the log is off ([performance.md](performance.md#build-options)). Until then,
    `install.sh` and the `Dockerfile` build BMv2 with
    `patches/bmv2-log-level-check.patch`; a BMv2 installed otherwise lacks it.
  - Upstream fix for BMv2's meters: a time source (`Meter::set_time_source()`),
    so that a simulator can give them its clock. BMv2's match tables execute a
    `direct_meter` themselves, with the wall clock. Until then, `install.sh` and
    the `Dockerfile` build BMv2 with `patches/bmv2-meter-clock.patch`; with a
    BMv2 installed otherwise, direct meters count wall-clock time, and the
    switch warns.
  - Upstream fix for BMv2's field writes: `Field::export_bytes()` copies the
    field's value (a GMP bignum) twice at every write, also when a header is
    reset; a fast path for 0 and for values of at most 64 bits makes simulations
    1.1 to 1.3 times as fast, with the same results. Until then, `install.sh` and
    the `Dockerfile` build BMv2 with `patches/bmv2-field-fast-path.patch`.
  - Find BMv2 with CMake imported targets instead of the fixed `/usr/local/lib`.
  - `set_pkg_config_env.sh` also writes `boost_system.pc` (Boost 1.83,
    `-lboost_system`), which P4sim does not use; Ubuntu 26.04 has Boost 1.90 and
    no `libboost_system`. Drop it, or derive the Boost version.
  - Upstream fix for `psa_switch_CLI` (1.15.9): `mirroring_delete` calls
    `mirroring_mapping_delete`, which the `psa_switch` service does not have;
    and the CLI does not import `InvalidMirroringOperation`, so any failed
    mirroring command raises a `NameError`. Both end the CLI.
  - Upstream fix for BMv2's install (1.15.9): `include/Makefile.am` does not
    install `bm/bm_sim/event_observer.h`, which the installed `event_logger.h`
    includes; P4sim carries a copy (`utils/bm-event-observer.h`).
  - Upstream fix for BMI (1.15.9): `bmi_port_destroy_mgr()` joins the port
    manager's thread even when the manager was never started, which crashes
    with glibc 2.43 (Ubuntu 26.04). P4sim is not affected: its switches have a
    device manager without ports instead of BMI.
  - Upstream fix for BMv2's action profiles (1.15.9, also its main branch):
    `ActionProfile::reset_state()` does not free the handles of the groups, so
    reading the groups afterwards (`act_prof_dump`) writes past the end of a
    vector, and a new group gets a handle that BMv2 no longer holds;
    `P4SwitchCore::reset_state()` deletes the groups first. And `table_clear` of
    an indirect table keeps the references of its entries: their members and
    groups stay in use, and `P4SwitchCore::reset_state()` cannot delete them;
    it then warns and leaves the groups of that action profile alone until a
    new program is loaded.
- **Deprecated, to remove in the next major version:** the attributes
  `ChannelType` and `EnableTracing`, and the meter-array overloads of
  `P4Controller::SetMeterRates()`, `GetMeterRates()` and `ResetMeterRates()`
  (replaced by `MeterSetRates()`, `MeterGetRates()` and `MeterResetRates()`).
