P4Sim: P4-Driven Network Simulation
------------------------------------

.. include:: replace.txt
.. highlight:: cpp

.. heading hierarchy:
   ------------- Chapter
   ************* Section (#.#)
   ============= Subsection (#.#.#)
   ############# Paragraph (no number)

P4sim is a P4-driven network simulator that integrates
`P4 <https://p4.org/>`_, the programmable data plane language, with
|ns3|.  It embeds the `BMv2 behavioral model
<https://github.com/p4lang/behavioral-model>`_ so that user-written P4
programs execute inside |ns3| simulations, producing bit-accurate
forwarding behaviour.

Model Description
*****************

The source code lives in ``contrib/p4sim``.

Design
======

A ``P4SwitchNetDevice`` is an |ns3| ``NetDevice`` that forwards frames with a P4
program.  Each switch loads a P4 program compiled for BMv2 (JSON) and, at
start-up, runs a flow-table file with commands of the runtime CLI of its
architecture (``simple_switch_CLI``, ``psa_switch_CLI``, or ``bm_CLI`` for PNA),
in the process (``P4FlowTableLoader``) or in the CLI itself, on its own Thrift
port (attribute ``FlowTableLoader``).  BMv2 is
linked as a library: the parser, the match-action tables, the externs and the
deparser are those of BMv2, while |ns3| provides the ports, the queues and the
time.

The attribute ``P4SwitchArch`` selects the architecture:

.. list-table::
   :header-rows: 1

   * - Value
     - Architecture
     - BMv2 target
     - Core class
   * - 0
     - V1model
     - ``simple_switch``
     - ``P4CoreV1model``
   * - 1
     - PSA
     - ``psa_switch``
     - ``P4CorePsa``
   * - 2
     - PNA
     - ``pna_nic``
     - ``P4PnaNic``
   * - 3
     - Pipeline
     - none
     - ``P4CorePipeline``

**Ports.**  A switch has two kinds of port, which can be mixed.  The port
number is the order in which the ports are added.

* *Switched-Ethernet ports*: ``P4SwitchNetDevice::Attach()`` with a
  ``SwitchedEthernetChannel``, a full-duplex link between the switch and one
  device, usually a ``SwitchedEthernetHostDevice``.  ``SwitchedEthernetHelper``
  creates the channels and the host devices.
* *Bridge ports*: an ordinary |ns3| device of the switch's node, such as a CSMA
  device or the P4 point-to-point device (``CustomP2PNetDevice``, created by
  ``P4PointToPointHelper``), added with ``P4SwitchNetDevice::AddBridgePort()`` or
  ``P4Helper::Install(node, devices)``.  Switches are connected to each other
  this way, and the topology reader builds its networks with them.

**Packet path and timing.**

1. A frame received on a port enters the input buffer of the pipeline
   (``InputBufferSizeLow`` packets on v1model and PSA, 1024 on PNA; on v1model,
   resubmitted and recirculated packets use a second buffer,
   ``InputBufferSizeHigh``, which is served first). A full input buffer drops the
   frame (trace ``MacRxDrop``). The pipeline core has no input buffer.
2. On v1model and PSA, the pipeline takes the packets at ``SwitchRate`` packets
   per second (0, the default, means no limit). Every architecture delays each
   packet by ``PipelineDelay`` (0 by default).
3. The packets then wait in output queues of ``QueueBufferSize`` packets: one
   per port and priority (v1model, PSA) or one per port (PNA).  On v1model,
   ``QueueScheduler`` can replace the priority queues of a port with a PIFO or
   a PIFO tree, whose ranks the P4 program computes (``doc/switch.md``), and
   ``EnableVoqFabric`` replaces the output queues with a traffic manager of
   virtual output queues and a fabric scheduler (``P4TrafficManager``).
4. A port takes its next packet when its device reports that the previous frame
   has been sent, so a congested port sends back to back at its line rate.  With
   ``TransferBufferSize`` (v1model and PSA; 0 by default), it also takes packets
   while its transfer buffer, the port queue after the egress, has room: they
   pass the egress pipeline then and wait there in order, and are not overtaken
   any more; v1model's ``deq_timedelta`` does not contain this wait.  A pending
   program swap waits for these frames too.  The links
   serialise every frame at their data rate, and every device stores a frame
   completely before it forwards it.

**Control plane.**  Besides the flow-table file, the tables of a switch can be
changed during the simulation with ``P4Controller`` (flow entries, action
profiles, counters, meters, registers, mirroring sessions), on every
architecture.  It calls the BMv2 runtime API of the switch through
``P4RuntimeApi``, which a simulation can also use directly.  The records of
``digest()`` (v1model and the pipeline core) reach the trace source ``Digest``
of the switch and the digest callback of ``P4Controller``, so that a controller
in the simulation can learn from them; the example ``p4-l2-learning`` does.  The runtime CLIs of
BMv2 connect to the Thrift port of a switch (attribute ``ThriftPort``; by
default the first free port from ``$P4SIM_THRIFT_PORT_BASE``, 9090), whose
server starts with the attribute ``StartThriftServer`` or when a runtime CLI
first runs on the switch.

**Custom headers.**  A P4 program can define headers of its own, which |ns3|
does not have.  ``CustomP2PNetDevice`` adds one, a ``CustomHeader`` (fields of
1 to 64 bits, a layer and an operator), to the IPv4 packets with UDP or TCP for
a destination port in [``CustomDstPortMin``, ``CustomDstPortMax``] (10000 to
12000), and takes it off the frames it receives; other packets pass unchanged,
so one device carries both.  The two devices of a link need the same header and
port range (``SetCustomHeader()``, ``examples/p4-basic-tunnel.cc``).  Each
header's protocol field names the next header: a field that named the header
that the custom header now follows or replaces names the custom header (0xDC),
and the custom header's protocol field (field 0, or the one that
``CustomHeader::SetProtocolFieldNumber()`` chooses) holds what that field
named.  The device writes it into each packet.

.. list-table::
   :header-rows: 1

   * - Layer and operator
     - Frame (protocol field)
     - Receiving device
   * - 2 ``ADD_BEFORE``
     - custom, Ethernet, IPv4
     - takes the custom header off
   * - 2 ``ADD_AFTER``, 3 ``ADD_BEFORE``
     - Ethernet (0xDC), custom (0x0800), IPv4
     - takes the custom header off
   * - 2 ``REPLACE``
     - custom (0x0800), IPv4
     - takes the custom header off
   * - 3 ``ADD_AFTER``, 4 ``ADD_BEFORE``
     - Ethernet, IPv4 (0xDC), custom (17 or 6), UDP or TCP
     - takes the custom header off
   * - 3 ``REPLACE``
     - Ethernet (0xDC), custom (17 or 6), UDP or TCP
     - drops the frame
   * - 4 ``ADD_AFTER``
     - Ethernet, IPv4, UDP or TCP, custom
     - takes the custom header off
   * - 4 ``REPLACE``
     - Ethernet, IPv4 (0xDC), custom
     - drops the frame

Where nothing names the custom header (layer 2 ``ADD_BEFORE`` and
``REPLACE``, layer 4 ``ADD_AFTER``), the receiving device finds it by its own
header and the destination port; a frame that begins with the custom header
can go only to such a device, not to a switch port.  The IPv4 length counts the
custom header, and on layer 4 ``ADD_AFTER`` the UDP length too; the UDP and TCP
checksums stay those of the packet without it.  With ``ChecksumEnabled``, the
device recomputes the checksum of an IPv4 header that it changes.  Only the
first fragment of a datagram, which has the port, gets the custom header.  A
dropped frame fires the trace source ``MacRxDrop`` of the device, and the first
one a warning.

The main classes are:

* **Model** -- ``P4SwitchNetDevice``; ``P4ProgramCore`` (the BMv2 base of
  ``P4SwitchCore``); ``P4SwitchCore`` and its subclasses
  ``P4QueuedCore`` (the base of ``P4CoreV1model`` and ``P4CorePsa``),
  ``P4PnaNic`` and ``P4CorePipeline``;
  ``SwitchedEthernetChannel`` and ``SwitchedEthernetHostDevice``;
  ``CustomP2PNetDevice``, ``P4P2PChannel`` and ``P4BridgeChannel``;
  ``LinkFraming``; ``CustomHeader``; ``P4Controller`` and ``P4RuntimeApi``;
  ``P4TopologyReader``.
* **Helpers** -- ``P4Helper``, ``SwitchedEthernetHelper``,
  ``P4PointToPointHelper``, ``P4TopologyReaderHelper``,
  ``BuildNetworkFromTopology()`` (``p4-net-builder.h``), ``BuildFlowtableHelper``.
* **Utilities** -- ``format-utils`` (paths of the P4 files, conversions),
  the input buffer and output queues (``p4-queue.h``), the queue schedulers
  (``P4StrictPriorityScheduler``, ``P4PifoScheduler``,
  ``P4PifoTreeScheduler``), ``P4TrafficManager``,
  ``FattreeTopoHelper``.

``doc/switch.md`` describes the switched-Ethernet devices and their timing, and
``doc/traffic-manager.md`` the traffic manager.

Scope and Limitations
=====================

* P4sim runs P4 programs as BMv2 does.  Its timing model is that of the links
  and queues above; it does not model the stages of a hardware pipeline.  A
  target profile (``TargetProfile``, ``doc/latency-model.md``) adds a
  per-packet latency (a Tofino-like switch, by published measurements) or a
  zero-buffer cut-through switch; otherwise every hop is store and forward.
* P4sim builds with ns-3.39 to ns-3.49 and has been tested with BMv2 1.15.9
  on Ubuntu 24.04 and 26.04.  The CI tests ns-3.39, ns-3.49 with and without
  MPI, and Unison 3.39 and 3.46.1 with MTP.  From ns-3.41 on, |ns3| builds as
  C++20 or C++23, and the spdlog that BMv2 bundles does not compile as C++20;
  P4sim then uses a copy of these headers with the fix
  (``patches/bmv2-spdlog-cxx20.patch``).
* The P4 program sees every frame, ARP included, and must forward it; the
  example programs do.
* On v1model and PSA, a packet and its copies go back into the pipeline
  (resubmit, recirculation, egress clone) at most 4096 times at one point in
  time; further copies are dropped, with a warning.  Without ``SwitchRate``, a
  resubmitted pass takes no simulated time; without ``PipelineDelay``, nor does
  a recirculated one, nor an egress clone that the egress drops again.  A
  program that does so without end would otherwise stop the simulation.
* PNA has no Thrift service of its own: its ``FlowTablePath`` holds commands of
  BMv2's generic ``bm_CLI``, which has the table commands but not the time
  commands of ``pna_nic_CLI``.
* PSA and PNA programs give no digest records, as BMv2's ``psa_switch`` and
  ``pna_nic`` give none.
* PSA and PNA programs can use the externs ``Counter``, ``Meter``, ``Hash``,
  ``InternetChecksum`` and ``Random`` (BMv2's, in ``utils/psa_externs``).  p4c
  does not compile ``DirectCounter`` and ``DirectMeter``, or a ``Counter`` in a
  PNA program, for BMv2 yet.  Their meters measure simulation time, as the
  meters of v1model programs do.  v1model direct meters (``direct_meter``)
  measure simulation time only with a BMv2 built with
  ``patches/bmv2-meter-clock.patch`` (``install.sh`` and the ``Dockerfile``
  apply it); with another BMv2 they measure the wall clock, and the switch
  warns.
* The pipeline core (``P4SwitchArch`` 3) has no output queue: a congested port
  can lose frames, and the egress runs right after the ingress.  An egress
  clone therefore leaves with its original, after one ``PipelineDelay`` (on
  v1model after two).  Copies of one packet for the same switched-Ethernet
  port meet there, and only the first leaves.  A frame and its copies make at
  most 4096 passes at one point in time, so that a program that resubmits or
  clones without end cannot stop the simulation.  The queue commands of
  ``simple_switch_CLI`` change nothing.
* The Thrift server of a switch runs in its own thread.  It starts with
  ``StartThriftServer`` or with the first runtime CLI that runs on the switch.
  Use the runtime CLIs before and after the simulation, and ``P4Controller``
  during it.  The server stops with its switch: it closes its connections
  and its port.  It listens on all addresses, as BMv2's does, and takes calls
  without authentication; ``ThriftAddress`` ``127.0.0.1`` keeps it to the
  machine.  Give ``ThriftAddress`` an IP address: for a host name, the server
  listens on one of its addresses only (an IPv6 one first).  Set the address
  before the server starts.  Changing it afterwards ends the simulation.
* A parallel simulator (|ns3|'s MPI simulators, or the multithreaded simulator
  of Unison for |ns3|) keeps its systems in step only through point-to-point
  links.  A switched-Ethernet link between nodes of two systems stops the
  simulation when its devices are initialized (``doc/switch.md``); connect the
  systems with P4 point-to-point links.  With Unison (``--enable-mtp``),
  ``P4MtpHelper`` partitions a P4sim network by the ports of its switches,
  which Unison's automatic partition does not see, and with
  ``P2P_AND_ETHERNET_LINKS`` it cuts switched-Ethernet links too.  With
  Unison, a runtime call through Thrift reads the time at which the switch
  last read the clock, since Unison has no clock for the thread of the Thrift
  server.  With ``--enable-mpi``, a P4 point-to-point link between two MPI
  processes (ranks) carries its packets through MPI, a switch of another rank
  starts no BMv2, and ``P4MpiHelper`` partitions a network into ranks by the
  ports of its switches (``examples/p4-mpi.cc``); Unison's hybrid simulator is
  not supported yet.  A parallel simulation is an option that the program
  chooses; with |ns3|'s default simulator, none of this applies.
  See ``doc/parallel.md`` for a walkthrough and ``doc/performance.md`` for
  measurements.

``doc/TODO.md`` in the module lists the open items.

References
==========

* Mingyu Ma and Giang T. Nguyen. **"P4sim: Programming Protocol-independent
  Packet Processors in ns-3."** In Proc. of the 2025 International Conference
  on ns-3 (ICNS3), 2025.
  `[ACM DL] <https://dl.acm.org/doi/10.1145/3747204.3747210>`__
  `[arXiv] <https://arxiv.org/abs/2503.17554>`__
* Jiasong Bai, Jun Bi, Peng Kuang, Chengze Fan, Yu Zhou, and Cheng
  Zhang. **"NS4: Enabling programmable data plane simulation."**
  In Proc. of the Symposium on SDN Research, pp. 1--7, 2018.
  `[ACM DL] <https://dl.acm.org/doi/abs/10.1145/3185467.3185470>`__
* Chengze Fan, Jun Bi, Yu Zhou, Cheng Zhang, and Haisu Yu.
  **"NS4: A P4-driven network simulator."**
  In Proc. of the SIGCOMM Posters and Demos, pp. 105--107, 2017.
  `[ACM DL] <https://dl.acm.org/doi/10.1145/3123878.3132002>`__

Usage
*****

Prerequisites
=============

The quickest way is ``install.sh`` in ``contrib/p4sim``: on Ubuntu 24.04 or
26.04, it installs the packages, p4c and BMv2 1.15.9, then builds and tests
|ns3| with P4sim::

  git clone --depth 1 -b ns-3.39 https://github.com/nsnam/ns-3-dev-git.git ns3.39
  git clone https://github.com/RoboNets-Dresden/p4sim.git ns3.39/contrib/p4sim
  ns3.39/contrib/p4sim/install.sh

Otherwise:

1. Install BMv2, p4c and their dependencies, for example with the install
   script of `p4lang/tutorials <https://github.com/p4lang/tutorials>`_
   (Ubuntu 24.04).
2. Run ``sudo ./set_pkg_config_env.sh`` inside ``contrib/p4sim/`` to
   register the ``bm`` pkg-config package.
3. No environment variable is needed: P4sim reads the P4 files from the
   p4sim folder of the build.

``doc/installation.md`` has the full guide, and ``doc/docker.md`` describes
the Docker image.

Building
========

After cloning P4sim into ``contrib/``, configure and build |ns3| as
usual::

  ./ns3 configure --enable-tests --enable-examples
  ./ns3 build

P4sim requires the external library ``libbmall`` (from BMv2) and
``libgmp``.  These are located automatically via ``pkg-config``.

Helpers
=======

A switch with two hosts on switched-Ethernet ports::

  P4Helper p4;
  p4.SetDeviceAttribute("JsonPath", StringValue(GetP4ExamplePath() + "/simple_v1model/simple_v1model.json"));
  p4.SetDeviceAttribute("FlowTablePath", StringValue(GetP4ExamplePath() + "/simple_v1model/flowtable_0.txt"));
  NetDeviceContainer swDevs = p4.Install(switchNode);
  Ptr<P4SwitchNetDevice> sw = DynamicCast<P4SwitchNetDevice>(swDevs.Get(0));

  SwitchedEthernetHelper eth;
  eth.SetChannelAttribute("DataRate", DataRateValue(DataRate("1Gbps")));
  NetDeviceContainer hostDevs = eth.Install(sw, hosts);

``P4Helper``
  Installs a ``P4SwitchNetDevice`` on a node: without ports
  (``Install(node)``), or with the given devices of the node as bridge ports
  (``Install(node, devices)``).

``SwitchedEthernetHelper``
  Connects hosts to a switch: one ``SwitchedEthernetChannel`` and one
  ``SwitchedEthernetHostDevice`` per host.  Like ``CsmaHelper``, it enables flow
  control on the host devices, so the queue disc of a host holds its backlog.

``P4PointToPointHelper``
  Creates point-to-point links of ``CustomP2PNetDevice`` devices, for bridge
  ports and custom headers.

``P4TopologyReaderHelper`` and ``BuildNetworkFromTopology()``
  Read a topology file (``topo.txt``) and build its switches, hosts and links.

``BuildFlowtableHelper`` and ``FattreeTopoHelper``
  Build a k-ary fat tree and its flow tables.

Attributes
==========

Attributes of ``ns3::P4SwitchNetDevice``:

.. list-table::
   :header-rows: 1

   * - Attribute
     - Default
     - Description
   * - ``JsonPath``
     - empty
     - Path to the compiled P4 program (JSON)
   * - ``FlowTablePath``
     - empty
     - Path to the flow-table file, commands of the runtime CLI (and P4sim's own ``set_node_rate`` and ``set_node_limit`` for a PIFO tree), run at start-up
   * - ``FlowTableLoader``
     - Auto
     - ``Auto``: run the flow table in the process, as the runtime CLI would; a file with a command that only the CLI runs goes to the CLI. ``Cli``: always the CLI
   * - ``StartThriftServer``
     - false
     - Start the Thrift server of the switch at start-up, for a runtime CLI of your own; the CLI that runs a flow table starts it anyway
   * - ``P4SwitchArch``
     - 0
     - Architecture: 0 V1model, 1 PSA, 2 PNA, 3 Pipeline
   * - ``SwitchRate``
     - 0
     - V1model and PSA: packets per second that the pipeline takes; 0 means no limit
   * - ``PipelineDelay``
     - 0 s
     - Latency of every packet in the pipeline
   * - ``InputBufferSizeLow``
     - 128
     - V1model and PSA: input buffer for the packets received on the ports, in packets (PNA: 1024)
   * - ``InputBufferSizeHigh``
     - 128
     - V1model: input buffer for resubmitted and recirculated packets
   * - ``QueueBufferSize``
     - 128
     - Each output queue, in packets: per port and priority (v1model, PSA), or per port (PNA)
   * - ``TransferBufferSize``
     - 0
     - Frames a port holds after the egress pipeline, besides the one it sends (v1model, also with ``EnableVoqFabric``, and PSA)
   * - ``EnableVoqFabric``
     - false
     - V1model: use the VOQ + fabric traffic manager instead of the output queues
   * - ``ClassOfServiceQueues``
     - false
     - PSA: the ``class_of_service`` that the ingress sets chooses the output queue (class c, queue c; the highest class first; default scheduler only); false: one queue per port, as BMv2's psa_switch
   * - ``QueueScheduler``
     - ``ns3::P4StrictPriorityScheduler``
     - V1model: the output queues and the scheduler of each port, by type and attributes; ``ns3::P4PifoScheduler`` (a PIFO per port) or ``ns3::P4PifoTreeScheduler`` (a PIFO tree per port) instead of the eight strict-priority queues (``doc/switch.md``)
   * - ``BmLogLevel``
     - off
     - Level of the BMv2 pipeline log in ``/tmp/bmv2-<thrift port>-pipeline.log.txt``; ``off`` writes none, ``trace`` logs every packet and is slower
   * - ``ThriftPort``
     - 0
     - Thrift port of the runtime CLI (the server starts with ``StartThriftServer`` or the first CLI that runs on the switch); 0 picks the first free port
   * - ``ThriftAddress``
     - empty
     - IP address that the Thrift server listens on, such as ``127.0.0.1`` for this machine alone; empty means all addresses, as BMv2's ``simple_switch``; a host name gives one of its addresses only. Set it before the server starts. Changing it afterwards ends the simulation.
   * - ``EnableSwap``
     - false
     - Swapping the P4 program at run time; the swap waits until the switch holds no packet, also none in the output queues of a PNA NIC
   * - ``TargetProfile``
     - empty
     - A target profile (``tofino-like``, ``cut-through-reference`` or a JSON file, ``doc/latency-model.md``): the latency of each packet instead of ``PipelineDelay``, and the forwarding mode and limits of the target
   * - ``LearningTable``, ``LearningAction``
     - empty
     - A table that the switch fills from the program's digests, and the action of its entries, with the limits of the target profile
   * - ``ControlPlaneDelay``
     - -1 ns
     - Time from a digest to its entry in ``LearningTable`` when the target learns through the control plane; negative: the target profile's value
   * - ``Mtu``
     - 1500
     - Maximum transmission unit

The data rate and delay of a switched-Ethernet port are attributes of
``ns3::SwitchedEthernetChannel`` (``DataRate``, default 10 Gbps; ``Delay``).
``Framing`` adds the Ethernet preamble, FCS, padding and interframe gap, on the
channel and on ``CustomP2PNetDevice`` (``doc/switch.md``).

Output
======

* **Pcap and ASCII traces** -- with the pcap and ASCII helpers of
  ``P4Helper``, ``SwitchedEthernetHelper``, ``CsmaHelper`` or
  ``P4PointToPointHelper``.  ``P4Helper`` writes the lines of its ASCII trace
  (the switch events) under a lock, so that under Unison switches in several
  threads can share one stream; the traces of the other helpers have no lock,
  and, as Unison recommends, need a file per node (``EnableAscii()`` with a
  prefix) under Unison.
* **Trace sources** of ``P4SwitchNetDevice`` -- ``MacTx``, ``MacTxDrop``,
  ``MacRx``, ``MacRxDrop`` (full input buffer), ``Sniffer``,
  ``PromiscSniffer``, ``SwitchEvent``, ``Digest`` (the records of
  ``digest()``), ``QueueEnqueue``, ``QueueDequeue`` and ``QueueDrop``
  (the packets in the output queues, with their time in the queues), and
  ``PacketDrop`` (each packet that the P4 pipeline drops, with the reason: the
  program in the ingress or the egress, a full buffer or queue, ...;
  ``doc/switch.md``).
* **Version** -- ``ns3/p4sim-version.h`` gives the version of P4sim
  (``P4SIM_VERSION_STRING``, ``P4SIM_VERSION_AT_LEAST()``), for code that
  builds on P4sim.
* **Logging** -- each component has its own ``NS_LOG`` component
  (e.g. ``P4SwitchNetDevice``, ``P4CoreV1model``, ``P4Controller``), and BMv2
  writes its pipeline log as set by ``BmLogLevel``.  ``P4SwitchCore`` has a line
  for each packet that the P4 pipeline drops, with the reason (level DEBUG).

Portable Paths
==============

All example scripts resolve P4 artefact paths (JSON, flow tables,
topology files) through two helper functions declared in
``ns3/format-utils.h``::

  std::string GetP4SimDir();      // the p4sim folder of the build
  std::string GetP4ExamplePath(); // GetP4SimDir() + "/examples/p4src"

Typical usage in a simulation script::

  #include "ns3/format-utils.h"

  std::string p4SrcDir         = GetP4ExamplePath() + "/p4_basic";
  std::string p4JsonPath       = p4SrcDir + "/p4_basic.json";
  std::string flowTableDirPath = p4SrcDir + "/";
  std::string topoInput        = p4SrcDir + "/topo.txt";

Examples
========

Run any built-in example with::

  ./ns3 run p4-v1model-ipv4-forwarding

``doc/examples.md`` lists all examples.  A selection:

.. list-table::
   :header-rows: 1

   * - Example
     - Description
   * - ``p4-v1model-ipv4-forwarding``
     - Two hosts and a switch with IPv4 forwarding, on switched-Ethernet ports
   * - ``p4-v1model-ipv4-forwarding-bridge``
     - The same over point-to-point or CSMA bridge ports
   * - ``p4-psa-ipv4-forwarding``, ``p4-pna-ipv4-forwarding``
     - The same with PSA and PNA
   * - ``p4-psa-meter``, ``p4-psa-ecmp``
     - PSA externs: a policer with ``Meter`` and ``Counter``, ECMP with ``Hash``
   * - ``p4-basic-example``
     - Four hosts and four switches (p4lang tutorial ``basic``)
   * - ``p4-basic-controller``
     - Flow entries changed by ``P4Controller`` during the simulation
   * - ``p4-l2-learning``
     - L2 learning: ``P4Controller`` fills the tables from the digests of the switch
   * - ``p4-basic-tunnel``
     - A tunnel with a custom header
   * - ``p4-firewall``
     - A stateful TCP firewall (p4lang tutorial ``firewall``)
   * - ``p4-ecn``, ``p4-mri``, ``p4-multicast``
     - The p4lang tutorials ``ecn``, ``mri`` and ``multicast``, with their solutions
       unchanged; they also check your own solution (``doc/tutorials.md``)
   * - ``p4-spine-leaf-topo``
     - Spine-leaf network with ECMP load balancing
   * - ``p4-topo-fattree``
     - Generated k-ary fat tree with its flow tables
   * - ``p4-priority-queues``
     - Strict-priority queues, with the classification in the P4 program
   * - ``p4-latency``
     - What makes up the one-way delay through a P4 switch
   * - ``p4-bottleneck``
     - A 100 Mbps link between two switches, with the queues of a hardware
       switch at both ends (``doc/mininet-queues.md``)
   * - ``p4-voq-fabric-throughput``
     - Throughput of the VOQ + fabric traffic manager

Each example reads its P4 program, flow tables and topology from a folder of
``examples/p4src/``.

Troubleshooting
===============

* If ``./ns3 configure`` reports that ``bm`` is not found, re-run
  ``sudo ./set_pkg_config_env.sh`` and verify with
  ``pkg-config --modversion bm``.
* If a simulation ends with "failed to load P4 JSON" or "cannot open the flow
  table", check that the file is in ``contrib/p4sim/examples/p4src/`` of the
  ns-3 tree that you built.
* P4sim prints each command of a flow table that fails, with the file, the line
  and the message of the runtime CLI, and goes on.
* BMv2 writes no pipeline log by default. To see how a P4 program handles
  each packet, set ``BmLogLevel`` to ``trace`` (for example with
  ``--ns3::P4SwitchNetDevice::BmLogLevel=trace``); the log slows long
  simulations down.

Validation
**********

The module has 24 test suites with 387 test cases, from unit tests of
single classes to packet tests that send frames through a switch and check the
frames that leave it (``p4-packet``, with test files in the format of p4c's
STF).  Among them:

* ``p4-packet`` -- forwarding on every architecture; drops, priorities,
  resubmit, recirculation, clones, multicast and LAG.
* ``p4-egress``, ``p4-switch-rate``, ``p4-pipeline-delay``,
  ``p4-transfer-buffer``, ``link-framing`` -- the timing of ports, pipeline and
  links.
* ``p4-traffic-manager`` -- the VOQ + fabric traffic manager.
* ``p4-controller`` -- ``P4Controller`` and the runtime CLIs.
* ``p4-flow-table-loader`` -- the in-process flow-table loader gives the same
  switch and the same errors as the runtime CLIs.
* ``p4-digest`` -- the records of ``digest()``, and L2 learning with
  ``P4Controller``.
* ``p4-config-swap`` -- swapping the P4 program at run time.

``test/Readme.md`` describes every suite and how to run them, for example::

  ./test.py -s p4-packet

``test/examples-to-run.py`` lets ``./test.py`` run every example as a smoke
test.  End-to-end results of the paper are in the companion artifact
repository: `p4sim-artifact-icns3
<https://github.com/HapCommSys/p4sim-artifact-icns3>`_.
