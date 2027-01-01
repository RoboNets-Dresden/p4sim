# P4sim builds with ns-3.39 to ns-3.49. ns-3 sets the C++ standard (C++17 up to
# ns-3.40, C++20 from ns-3.41, C++23 from ns-3.46), and P4SIM_NS3_MINOR (39 for
# ns-3.39, 99 for a development tree) selects the ns-3 API in
# utils/p4sim-ns3-compat.h.
if(NS3_VER MATCHES "^3\\.([0-9]+)")
  set(P4SIM_NS3_MINOR ${CMAKE_MATCH_1})
else()
  set(P4SIM_NS3_MINOR 99)
endif()
add_compile_definitions(P4SIM_NS3_MINOR=${P4SIM_NS3_MINOR})
message(STATUS "P4sim: ns-${NS3_VER}, C++${CMAKE_CXX_STANDARD}")

# The core headers of ns-3.39 and ns-3.40 name constructors Singleton<T>(...),
# which GCC 14 and newer report in every file that includes them
# (-Wtemplate-id-cdtor). ns-3.41 fixed the headers, so only this one warning is
# off, and only for these two releases.
if(P4SIM_NS3_MINOR LESS 41)
  include(CheckCXXCompilerFlag)
  check_cxx_compiler_flag(-Wtemplate-id-cdtor P4SIM_HAS_WTEMPLATE_ID_CDTOR)
  if(P4SIM_HAS_WTEMPLATE_ID_CDTOR)
    add_compile_options(-Wno-template-id-cdtor)
  endif()
endif()

# Check if stdint.h is supported
check_include_file_cxx(stdint.h HAVE_STDINT_H)
if(HAVE_STDINT_H)
    add_definitions(-DHAVE_STDINT_H)
endif()

# Include CMake script to use pkg-config
include(FindPkgConfig)

# List of third-party libraries to search
set(third_party_libraries
    "bm"
    "gmp"
    "jsoncpp"
    "libpcap"
    "nanomsg"
    "libxxhash"
    "thrift"
)

# Initialize variables to collect sources and libraries
set(third_party_sources)
set(third_party_libs)

# Iterate over each library to configure it
if(PKG_CONFIG_FOUND)
  foreach(lib ${third_party_libraries})
    pkg_check_modules(${lib} ${lib})

    # Check if the library is found
    if(${lib}_FOUND)
      # Include third-party include directories
      include_directories(${${lib}_INCLUDE_DIRS})

      # Use exported CFLAGS required by the third-party library
      add_compile_options(${${lib}_CFLAGS})

      # Add the library to the third-party libs
      list(APPEND third_party_libs ${${lib}_LIBRARIES})
    else()
      message(WARNING "Library ${lib} not found. Make sure it is installed and available.")
    endif()
  endforeach()
endif()

# P4sim uses nanomsg only through BMv2. One test calls it directly
# (test/p4sim-test-suite.cc, the socket limit of nanomsg) and is built only if
# nanomsg's own headers and library are here.
if(nanomsg_FOUND)
  add_compile_definitions(P4SIM_HAVE_NANOMSG)
endif()

# P4sim needs BMv2 1.15.8 or newer: its multicast passes BMv2's packet
# replication engine the hash that selects the member port of a LAG
# (McSimplePre::McIn::hash), which 1.15.8 added. Without it P4sim does not
# compile, so an older BMv2 stops the configuration here, with its version. The
# header tells, not the pkg-config version: set_pkg_config_env.sh writes one
# number for every BMv2. It tells by the name of the member, whatever type a
# later BMv2 gives it.
if(bm_INCLUDEDIR)
  set(bm_include_dir "${bm_INCLUDEDIR}")
else()
  # pkg-config does not know BMv2: the header that CMake finds, in the
  # prefixes of CMAKE_PREFIX_PATH before /usr/local
  unset(p4sim_bm_header_dir CACHE)
  find_path(p4sim_bm_header_dir bm_sim/simple_pre.h PATH_SUFFIXES bm)
  if(p4sim_bm_header_dir)
    set(bm_include_dir "${p4sim_bm_header_dir}")
  else()
    set(bm_include_dir "/usr/local/include/bm")
  endif()
endif()
if(EXISTS "${bm_include_dir}/bm_sim/simple_pre.h")
  file(READ "${bm_include_dir}/bm_sim/simple_pre.h" bm_simple_pre)
  if(NOT bm_simple_pre MATCHES "struct McIn[^}]*[ \t]hash[ \t]*[{=;]")
    set(bm_found_version "an unknown version")
    if(EXISTS "${bm_include_dir}/config.h")
      file(STRINGS "${bm_include_dir}/config.h" bm_version_line
           REGEX "^#define BM_VERSION \"" LIMIT_COUNT 1)
      if(bm_version_line MATCHES "\"([^\"]*)\"")
        set(bm_found_version "${CMAKE_MATCH_1}")
      endif()
    endif()
    message(FATAL_ERROR
      "P4sim needs BMv2 1.15.8 or newer, but ${bm_include_dir} holds the headers of "
      "${bm_found_version}. Install a newer BMv2 in /usr/local, for example with "
      "BMV2_REBUILD=1 contrib/p4sim/install.sh bmv2 (BMv2 1.15.9 with P4sim's patches), "
      "then configure again (contrib/p4sim/doc/installation.md).")
  endif()
endif()

# BMv2's bundled spdlog names two constructors registry_t<Mutex>(...) in
# bm/spdlog/details/registry.h, which C++20 forbids and g++ rejects. From C++20
# on, P4sim compiles with a copy of BMv2's spdlog headers in which these two
# lines are fixed (patches/bmv2-spdlog-cxx20.patch); the installed BMv2 is not
# changed. BMv2 includes them as <bm/spdlog/...>, so the copy comes first.
set(p4sim_bm_overlay)
if(CMAKE_CXX_STANDARD GREATER_EQUAL 20)
  if(bm_INCLUDEDIR)
    set(bm_spdlog_dir "${bm_INCLUDEDIR}/spdlog")
  else()
    set(bm_spdlog_dir "/usr/local/include/bm/spdlog")
  endif()
  set(bm_registry "${bm_spdlog_dir}/details/registry.h")
  if(EXISTS "${bm_registry}")
    file(READ "${bm_registry}" registry)
    if(registry MATCHES "registry_t<Mutex>\\(")
      # Files are only written when they change, so that configuring again does
      # not make P4sim rebuild
      set(p4sim_bm_overlay "${CMAKE_CURRENT_BINARY_DIR}/bm-spdlog-fix")
      file(COPY "${bm_spdlog_dir}" DESTINATION "${p4sim_bm_overlay}/bm"
           PATTERN "registry.h" EXCLUDE)
      string(REPLACE "registry_t<Mutex>(){}" "registry_t(){}" registry "${registry}")
      string(REPLACE "registry_t<Mutex>(const registry_t<Mutex>&)"
                     "registry_t(const registry_t<Mutex>&)" registry "${registry}")
      set(fixed_registry "${p4sim_bm_overlay}/bm/spdlog/details/registry.h")
      set(old_registry "")
      if(EXISTS "${fixed_registry}")
        file(READ "${fixed_registry}" old_registry)
      endif()
      if(NOT old_registry STREQUAL registry)
        file(WRITE "${fixed_registry}" "${registry}")
      endif()
      include_directories(BEFORE "${p4sim_bm_overlay}")
      message(STATUS "P4sim: using BMv2's spdlog headers with the C++20 fix (${p4sim_bm_overlay})")
    endif()
  endif()
endif()

# Prefer pkg-config, but also add fallback libraries from /usr/local/lib
# to avoid unresolved BMv2/Thrift symbols when module names differ.
find_library(RUNTIMESTUBS_LIB runtimestubs PATHS /usr/local/lib)
if(RUNTIMESTUBS_LIB)
  list(APPEND third_party_libs ${RUNTIMESTUBS_LIB})
endif()

# The "simple_switch" Thrift service of simple_switch_CLI (p4-core-v1model-thrift.cc)
find_library(SIMPLESWITCH_THRIFT_LIB simpleswitch_thrift PATHS /usr/local/lib)
if(SIMPLESWITCH_THRIFT_LIB)
  list(APPEND third_party_libs ${SIMPLESWITCH_THRIFT_LIB})
endif()

# The "psa_switch" Thrift service of psa_switch_CLI (p4-core-psa-thrift.cc)
find_library(PSASWITCH_THRIFT_LIB psaswitch_thrift PATHS /usr/local/lib)
if(PSASWITCH_THRIFT_LIB)
  list(APPEND third_party_libs ${PSASWITCH_THRIFT_LIB})
endif()

find_library(THRIFT_LIB thrift PATHS /usr/local/lib)
if(THRIFT_LIB)
  list(APPEND third_party_libs ${THRIFT_LIB})
endif()

list(APPEND third_party_libs -L/usr/local/lib)

# P4MtpHelper runs a P4sim network with the multithreaded simulator of Unison
# for ns-3, an option for simulations that need the speed. It is built only in
# an ns-3 of Unison configured with --enable-mtp (NS3_MTP), and nothing else
# changes then.
set(p4sim_mtp_sources)
set(p4sim_mtp_headers)
set(p4sim_mtp_libraries)
set(p4sim_mtp_tests)
if(NS3_MTP)
  set(p4sim_mtp_sources helper/p4-mtp-helper.cc)
  set(p4sim_mtp_headers helper/p4-mtp-helper.h)
  set(p4sim_mtp_libraries ${libmtp})
  set(p4sim_mtp_tests test/p4-mtp-helper-test-suite.cc)
endif()

# P4 point-to-point links between the processes (ranks) of ns-3's distributed
# simulators, another option for speed, and P4MpiHelper, which partitions a
# network into ranks. The code is compiled only in an ns-3 configured with
# --enable-mpi (NS3_MPI, which MPI::MPI_CXX brings), and nothing else changes
# then. Unison's hybrid simulator (--enable-mtp with --enable-mpi) is not
# supported yet.
set(p4sim_mpi_sources)
set(p4sim_mpi_headers)
set(p4sim_mpi_libraries)
set(p4sim_mpi_tests)
if(ENABLE_MPI)
  set(p4sim_mpi_sources helper/p4-mpi-helper.cc)
  set(p4sim_mpi_headers helper/p4-mpi-helper.h)
  set(p4sim_mpi_libraries ${libmpi} MPI::MPI_CXX)
  set(p4sim_mpi_tests test/p4-mpi-test-suite.cc)
  # The test that runs the example p4-mpi with mpiexec
  if(ENABLE_EXAMPLES)
    set_source_files_properties(test/p4-mpi-test-suite.cc
                                PROPERTIES COMPILE_DEFINITIONS P4SIM_MPI_EXAMPLE)
  endif()
  if(NS3_MTP)
    message(WARNING "P4sim: with --enable-mtp and --enable-mpi (Unison's hybrid simulator), "
                    "a P4 point-to-point link between two MPI processes stops the simulation; "
                    "P4sim supports MPI without --enable-mtp only")
  endif()
endif()

# The groups of nodes that P4MtpHelper and P4MpiHelper partition by the ports
# of the switches (helper/p4-node-groups.h, not installed)
set(p4sim_parallel_sources)
if(NS3_MTP OR ENABLE_MPI)
  set(p4sim_parallel_sources helper/p4-node-groups.cc)
endif()

# Core module construction
build_lib(
    LIBNAME p4sim
    SOURCE_FILES # equivalent to module.source        utils/format-utils.cc
        utils/format-utils.cc
        utils/p4-queue.cc
        utils/p4-traffic-manager.cc
        utils/p4-queue-scheduler.cc
        utils/p4-pifo-scheduler.cc
        utils/p4-pifo-tree-scheduler.cc
        utils/fattree-topo-helper.cc
        utils/psa_externs/psa_counter.cpp
        utils/psa_externs/psa_hash.cpp
        utils/psa_externs/psa_internet_checksum.cpp
        utils/psa_externs/psa_meter.cpp
        utils/psa_externs/psa_random.cpp
        model/switched-ethernet-channel.cc
        model/link-framing.cc
        model/eth-net-device.cc
        model/p4-program-core.cc
        model/p4-switch-core.cc
        model/p4-switch-core-thrift.cc
        model/p4-flow-table-values.cc
        model/p4-flow-table-program.cc
        model/p4-flow-table-parser.cc
        model/p4-flow-table-commands.cc
        model/p4-flow-table-loader.cc
        model/p4-queued-core.cc
        model/p4-core-v1model.cc
        model/p4-core-v1model-thrift.cc
        model/p4-core-psa.cc
        model/p4-core-psa-thrift.cc
        model/p4-nic-pna.cc
        model/p4-switch-net-device.cc
        helper/p4-helper.cc
        helper/switched-ethernet-helper.cc
        helper/build-flowtable-helper.cc
        model/p4-bridge-channel.cc
        model/p4-p2p-channel.cc
        model/custom-header.cc
        model/p4-topology-reader.cc
        model/p4-core-pipeline.cc
        model/custom-p2p-net-device.cc
        model/p4-controller.cc
        model/p4-runtime-api.cc
        model/target-profile.cc
        model/p4-latency-features.cc
        model/p4-learning-table.cc
        helper/p4-topology-reader-helper.cc
        helper/p4-p2p-helper.cc
        ${p4sim_mtp_sources}
        ${p4sim_mpi_sources}
        ${p4sim_parallel_sources}
    HEADER_FILES # equivalent to headers.source
        utils/p4-queue.h
        utils/p4-queue-scheduler.h
        utils/p4-pifo-queue.h
        utils/p4-pifo-scheduler.h
        utils/p4-pifo-tree.h
        utils/p4-pifo-tree-scheduler.h
        utils/p4-traffic-manager.h
        utils/format-utils.h
        utils/register-access-v1model.h
        utils/primitives-v1model.h
        utils/primitives-pna.h
        utils/psa_externs/psa-externs.h
        utils/fattree-topo-helper.h
        utils/p4sim-ns3-compat.h
        utils/p4sim-version.h
        model/switched-ethernet-channel.h
        model/link-framing.h
        model/eth-net-device.h
        model/p4-program-core.h
        model/p4-switch-core.h
        model/p4-flow-table-loader.h
        model/p4-queued-core.h
        model/p4-core-v1model.h
        model/p4-core-psa.h
        model/p4-nic-pna.h
        model/p4-switch-net-device.h
        model/p4-digest.h
        helper/p4-helper.h
        helper/switched-ethernet-helper.h
        helper/build-flowtable-helper.h
        model/p4-bridge-channel.h
        model/p4-p2p-channel.h
        model/custom-header.h
        model/p4-topology-reader.h
        model/p4-core-pipeline.h
        model/custom-p2p-net-device.h
        model/p4-controller.h
        model/p4-runtime-api.h
        model/target-profile.h
        model/p4-latency-features.h
        model/p4-learning-table.h
        utils/bm-event-observer.h
        helper/p4-topology-reader-helper.h
        helper/p4-p2p-helper.h
        helper/p4-net-builder.h
        ${p4sim_mtp_headers}
        ${p4sim_mpi_headers}
    LIBRARIES_TO_LINK 
        ${libcore} 
        ${libnetwork}  
        ${libtraffic-control}
        ${libapplications}
        ${libpoint-to-point}
        ${libcsma}
        ${libbridge}
        ${p4sim_mtp_libraries}
        ${p4sim_mpi_libraries}
        ${third_party_libs}
    TEST_SOURCES # equivalent to module_test.source
        test/p4-traffic-manager-test-suite.cc
        test/channel-state-test-suite.cc
        test/p4-egress-test-suite.cc
        test/p4-bridge-port-test-suite.cc
        test/p4-pna-test-suite.cc
        test/p4-switch-rate-test-suite.cc
        test/p4-pipeline-delay-test-suite.cc
        test/p4-transfer-buffer-test-suite.cc
        test/p4-config-swap-test-suite.cc
        test/switched-ethernet-host-test-suite.cc
        test/switched-ethernet-tc-test-suite.cc
        test/link-framing-test-suite.cc
        test/p4-controller-test-suite.cc
        test/p4-digest-test-suite.cc
        test/p4-drop-trace-test-suite.cc
        test/p4-externs-test-suite.cc
        test/p4-flow-table-loader-test-suite.cc
        test/p4sim-test-suite.cc
        test/format-utils-test-suite.cc
        test/p4-topology-reader-test-suite.cc
        test/p4-p2p-channel-test-suite.cc
        test/p4-queue-test-suite.cc
        test/p4-packet-test-suite.cc
        test/p4-latency-test-suite.cc
        test/p4-queue-scheduler-test-suite.cc
        ${p4sim_mtp_tests}
        ${p4sim_mpi_tests}
)

# GetP4SimDir() (utils/format-utils.cc) returns the p4sim folder of this build,
# so that every ns-3 tree reads its own P4 files
set_source_files_properties(
    utils/format-utils.cc
    PROPERTIES COMPILE_DEFINITIONS "P4SIM_SOURCE_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}\""
)

# Programs outside this folder that use P4sim (scratch/, other modules) need the
# same ns-3 version define and spdlog headers
if(TARGET ${libp4sim})
  target_compile_definitions(${libp4sim} INTERFACE P4SIM_NS3_MINOR=${P4SIM_NS3_MINOR})
  if(p4sim_bm_overlay)
    target_include_directories(${libp4sim} BEFORE INTERFACE "$<BUILD_INTERFACE:${p4sim_bm_overlay}>")
  endif()
endif()

# The build compiles the P4 programs of the folders in P4SIM_P4_DIRS (default:
# scratch/, with its subfolders) with p4c: each .p4 file that declares a main
# ("... ) main;") becomes a .json of the same name next to it. The compiler
# follows the architecture that the program includes, or another .p4 file of
# its folder: <v1model.p4> p4c-bm2-ss, <psa.p4> or <bmv2/psa.p4> p4c-bm2-psa,
# <pna.p4> or <bmv2/pna.p4> p4c-bm2-pna. A program is compiled again when a .p4
# file of its folder changes (not when a file of another folder that it
# includes changes). P4sim depends on these programs, so that "./ns3 run" compiles them
# before it starts a simulation. The P4 programs of examples/ and test/ come
# compiled and are not touched.
option(P4SIM_COMPILE_P4 "Compile the P4 programs in P4SIM_P4_DIRS with p4c" ON)
set(P4SIM_P4_DIRS "${PROJECT_SOURCE_DIR}/scratch"
    CACHE STRING "Folders (separated by ;) whose P4 programs the build compiles with p4c")
if(P4SIM_COMPILE_P4 AND TARGET ${libp4sim})
  set(p4sim_p4_jsons)
  foreach(p4_dir ${P4SIM_P4_DIRS})
    file(GLOB_RECURSE p4_files CONFIGURE_DEPENDS "${p4_dir}/*.p4")
    foreach(p4_file ${p4_files})
      file(READ "${p4_file}" p4_text)
      if(NOT p4_text MATCHES "[)][ \t\r\n]*main[ \t\r\n]*;")
        continue() # included by a program, not one itself
      endif()
      get_filename_component(p4_folder "${p4_file}" DIRECTORY)
      file(GLOB p4_folder_files "${p4_folder}/*.p4")
      file(RELATIVE_PATH p4_name "${PROJECT_SOURCE_DIR}" "${p4_file}")
      set(p4_arch_include "#include[ \t]*<(bmv2/)?(v1model|psa|pna)[.]p4>")
      set(p4_arch_text "${p4_text}")
      if(NOT p4_arch_text MATCHES "${p4_arch_include}")
        set(p4_arch_text "")
        foreach(p4_other ${p4_folder_files})
          file(READ "${p4_other}" p4_other_text)
          string(APPEND p4_arch_text "${p4_other_text}")
        endforeach()
      endif()
      if(p4_arch_text MATCHES "${p4_arch_include}")
        if(CMAKE_MATCH_2 STREQUAL "v1model")
          set(p4_compiler p4c-bm2-ss)
        else()
          set(p4_compiler p4c-bm2-${CMAKE_MATCH_2})
        endif()
      else()
        message(WARNING "P4sim: ${p4_name} is not compiled: it includes none of v1model.p4, "
                        "psa.p4 and pna.p4")
        continue()
      endif()
      string(REPLACE "-" "_" p4_compiler_var "P4SIM_${p4_compiler}")
      find_program(${p4_compiler_var} ${p4_compiler})
      if(NOT ${p4_compiler_var})
        message(WARNING "P4sim: ${p4_name} is not compiled: it needs ${p4_compiler}, "
                        "which is not installed")
        continue()
      endif()
      string(REGEX REPLACE "[.]p4$" ".json" p4_json "${p4_file}")
      add_custom_command(
        OUTPUT "${p4_json}"
        COMMAND ${${p4_compiler_var}} --p4v 16 -o "${p4_json}" "${p4_file}"
        DEPENDS ${p4_folder_files}
        WORKING_DIRECTORY "${p4_folder}"
        COMMENT "Compiling ${p4_name} with ${p4_compiler}"
        VERBATIM
      )
      list(APPEND p4sim_p4_jsons "${p4_json}")
    endforeach()
  endforeach()
  list(LENGTH p4sim_p4_jsons p4sim_p4_count)
  message(STATUS "P4sim: the build compiles ${p4sim_p4_count} P4 programs in ${P4SIM_P4_DIRS}")
  if(p4sim_p4_jsons)
    add_custom_target(p4sim-p4-programs ALL DEPENDS ${p4sim_p4_jsons})
    add_dependencies(${libp4sim} p4sim-p4-programs)
  endif()
endif()
