/*
 * Copyright (c) 2025 TU Dresden
 * SPDX-License-Identifier: Apache-2.0
 */

#include "run-in-child.h"

#include "ns3/test.h"
#include "ns3/log.h"
#include "ns3/p4-topology-reader-helper.h"
#include "ns3/p4sim-ns3-compat.h"
#include "ns3/build-flowtable-helper.h"
#include "ns3/fattree-topo-helper.h"

#include <fstream>
#include <string>

using namespace ns3;

 NS_LOG_COMPONENT_DEFINE ("P4TopoReaderTest");

// Define a TestCase for the P4 topology reader
class P4TopologyReaderTestCase : public TestCase
{
public:
  P4TopologyReaderTestCase () : TestCase ("Read the dumbbell topology")
  {
  }

private:
  virtual void
  DoRun ()
  {
    SetDataDir (NS_TEST_SOURCEDIR);
    std::string fileName = CreateDataDirFilename ("p4src/topology-files/dumbbell-topo.txt");
    std::string fileType = "P2P";

    // Set up topology reader
    P4TopologyReaderHelper topoHelper;
    topoHelper.SetFileName (fileName);
    topoHelper.SetFileType (fileType);

    Ptr<P4TopologyReader> reader = topoHelper.GetTopologyReader ();

    // Validate if reader was created successfully
    NS_TEST_ASSERT_MSG_NE (reader, nullptr, "Failed to load the topology.");

    NS_TEST_ASSERT_MSG_EQ (reader->GetFileName (), fileName,
                           "Topology Reader set file name incorrectly.");

    // Validate hosts and switches node counts
    NodeContainer hosts = reader->GetHosts ();
    NodeContainer switches = reader->GetSwitches ();
    size_t hostCount = hosts.GetN ();
    size_t switchCount = switches.GetN ();
    NS_TEST_ASSERT_MSG_EQ (hostCount, 6, "There should be 6 hosts in the topology.");
    NS_TEST_ASSERT_MSG_EQ (switchCount, 2, "There should be 2 switches in the topology.");

    // Validate if the link was created successfully
    NS_TEST_ASSERT_MSG_EQ (reader->LinksSize (), 7, "Topology contains incorrect number of links.");
  }

};

/**
 * \ingroup p4sim-tests
 * Topology files that are wrong or short. A node index outside 0 to the number
 * of switches and hosts - 1 (in a link or a network function line), or a
 * negative count, fails the file, and the helper gives no reader (it wrote past
 * its vectors). The network functions are optional: the file may end before
 * them, with a newline or without one (with one, the file failed). A node that
 * no link names is created after the others (it was a null pointer in the
 * containers). Blank lines are ignored, but every declared link must parse.
 */
class P4TopologyReaderFilesTestCase : public TestCase
{
public:
  P4TopologyReaderFilesTestCase () : TestCase ("Wrong or short topology files") {}

private:
  /// Read the topology \p text; \return the reader, null if the helper failed
  Ptr<P4TopologyReader> Read (const std::string &name, const std::string &text)
  {
    const std::string path = CreateTempDirFilename (name);
    std::ofstream (path) << text;
    P4TopologyReaderHelper helper;
    helper.SetFileName (path);
    helper.SetFileType ("P2P");
    return helper.GetTopologyReader ();
  }

  void DoRun () override
  {
    const std::string first = "1 h 0 s 1Gbps 1ms";
    const std::string second = "2 h 0 s 1Gbps 1ms";
    const std::string partial = "1 2 2\n" + first;
    const std::string links = partial + "\n" + second + "\n";
    NS_TEST_EXPECT_MSG_EQ (Read ("short.txt", partial + "\n"), nullptr, "Missing last link");
    NS_TEST_EXPECT_MSG_EQ (Read ("short-no-newline.txt", partial), nullptr,
                           "Missing last link without a final newline");
    NS_TEST_EXPECT_MSG_EQ (Read ("broken.txt", partial + "\nbroken\n"), nullptr, "Bad last link");
    NS_TEST_EXPECT_MSG_EQ (Read ("broken-no-newline.txt", partial + "\nbroken"), nullptr,
                           "Bad last link without a final newline");
    NS_TEST_EXPECT_MSG_EQ (Read ("middle.txt", "1 2 3\n" + first + "\nbroken\n" + second + "\n"),
                           nullptr, "Bad middle link");

    Ptr<P4TopologyReader> spaced
        = Read ("blanks.txt", partial + "\n \t\r\n" + second + "\n\n \r\n");
    // A failed assertion does not end the test case (ns-3 goes on unless run
    // with --stop-on-failure): check a reader before using it
    NS_TEST_ASSERT_MSG_NE (spaced, nullptr, "Blank lines between and after links");
    if (spaced)
      {
        NS_TEST_EXPECT_MSG_EQ (spaced->LinksSize (), 2, "Blank lines do not count as links");
      }
    Ptr<P4TopologyReader> spacedFunctions
        = Read ("blank-before-function.txt", links + "\n0 BASIC\n");
    NS_TEST_ASSERT_MSG_NE (spacedFunctions, nullptr, "Blank line before a network function");
    if (spacedFunctions)
      {
        NS_TEST_EXPECT_MSG_EQ (spacedFunctions->GetSwitchNetFunc ().at (0), "BASIC",
                               "Blank lines do not count as network functions");
      }

    NS_TEST_EXPECT_MSG_NE (Read ("no-functions.txt", links), nullptr, "Newline at the end");
    NS_TEST_EXPECT_MSG_NE (
        Read ("no-functions-no-newline.txt", links.substr (0, links.size () - 1)), nullptr,
        "No newline at the end");
    Ptr<P4TopologyReader> named = Read ("functions.txt", links + "0 BASIC\n");
    NS_TEST_ASSERT_MSG_NE (named, nullptr, "With the network functions");
    if (named)
      {
        NS_TEST_EXPECT_MSG_EQ (named->GetSwitchNetFunc ().at (0), "BASIC", "Network function");
      }

    NS_TEST_EXPECT_MSG_EQ (Read ("link-index.txt", "1 2 2\n1 h 0 s 1Gbps 1ms\n3 h 0 s 1Gbps 1ms\n"),
                           nullptr, "Node 3 of 3 nodes");
    NS_TEST_EXPECT_MSG_EQ (Read ("negative-index.txt", "1 2 1\n-1 h 0 s 1Gbps 1ms\n"), nullptr,
                           "Node -1");
    NS_TEST_EXPECT_MSG_EQ (Read ("function-index.txt", links + "1 BASIC\n"), nullptr,
                           "Network function of switch 1 of 1 switch");
    NS_TEST_EXPECT_MSG_EQ (Read ("negative-count.txt", "1 -2 0\n"), nullptr, "-2 hosts");

    Ptr<P4TopologyReader> unlinked
        = Read ("unlinked.txt", "1 3 2\n1 h 0 s 1Gbps 1ms\n2 h 0 s 1Gbps 1ms\n");
    NS_TEST_ASSERT_MSG_NE (unlinked, nullptr, "A host without a link");
    if (unlinked)
      {
        const NodeContainer hosts = unlinked->GetHostNodeContainer ();
        NS_TEST_EXPECT_MSG_EQ (hosts.GetN (), 3, "Hosts");
        for (uint32_t i = 0; i < hosts.GetN (); i++)
          {
            NS_TEST_EXPECT_MSG_NE (hosts.Get (i), nullptr, "Host " << i);
          }
      }
  }
};

/**
 * \ingroup p4sim-tests
 * A fat tree has an even number of pods, at least 2: FattreeTopoHelper and the
 * fat-tree flow tables of BuildFlowtableHelper stop with a message for 3 pods
 * (they wrote past the end of a vector), and build 4 pods.
 */
class P4FattreePodsTestCase : public TestCase
{
public:
  P4FattreePodsTestCase () : TestCase ("Fat trees need an even number of pods") {}

private:
  void DoRun () override
  {
    for (unsigned int pods : { 3u, 0u })
      {
        p4sim_test::ChildResult topo
            = p4sim_test::RunInChild ([pods] () { FattreeTopoHelper tree (pods, "unused.txt"); });
        NS_TEST_EXPECT_MSG_EQ (topo.aborted, true, "FattreeTopoHelper built " << pods << " pods");
        NS_TEST_EXPECT_MSG_NE (topo.output.find ("even number of pods"), std::string::npos,
                               "Message: " << topo.output);
        p4sim_test::ChildResult tables
            = p4sim_test::RunInChild ([pods] () { BuildFlowtableHelper helper ("fattree", pods); });
        NS_TEST_EXPECT_MSG_EQ (tables.aborted, true,
                               "BuildFlowtableHelper took " << pods << " pods");
      }
    FattreeTopoHelper tree (4, "unused.txt");
    NS_TEST_EXPECT_MSG_EQ (tree.GetPodNum (), 4, "4 pods");
  }
};

// Define a TestSuite for P4 topology reader
class P4TopologyReaderTestSuite : public TestSuite
{
public:
  P4TopologyReaderTestSuite () : TestSuite ("p4-topology-reader", TestSuite::Type::UNIT)
  {
    AddTestCase (new P4TopologyReaderTestCase, P4SIM_TEST_QUICK);
    AddTestCase (new P4TopologyReaderFilesTestCase, P4SIM_TEST_QUICK);
    AddTestCase (new P4FattreePodsTestCase, P4SIM_TEST_QUICK);
  }
};

// Allocate an instance of the test suite
static P4TopologyReaderTestSuite p4TopologyReaderTestSuite;
