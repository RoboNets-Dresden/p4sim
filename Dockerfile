# P4sim in a container: ns-3 with P4sim, BMv2 1.15.9, Thrift 0.16.0 and the
# P4 compiler p4c 1.2.5.19 on Ubuntu 24.04, the versions P4sim is tested with.
# NS3_VERSION selects the ns-3 release, ns-3.39 (default) to ns-3.49. NS3_REPO
# and NS3_MTP build Unison for ns-3 with its multithreaded simulator instead.
#
#   docker build -t p4sim .
#   docker build --build-arg NS3_VERSION=ns-3.49 -t p4sim:ns-3.49 .
#   docker build --build-arg NS3_REPO=https://github.com/NASA-NJU/UNISON-for-ns-3.git \
#       --build-arg NS3_VERSION=unison-3.39 --build-arg NS3_MTP=yes -t p4sim:unison .
#   docker run --rm -it p4sim ./ns3 run p4-v1model-ipv4-forwarding

ARG P4C_VERSION=1.2.5.19

# The official p4c image, also on Ubuntu 24.04; its back ends are linked
# statically except for the C and C++ libraries
FROM p4lang/p4c:${P4C_VERSION} AS p4c

FROM ubuntu:24.04

ARG THRIFT_VERSION=0.16.0
ARG BMV2_VERSION=1.15.9
# Parallel build jobs; empty means one per CPU
ARG JOBS=

ENV DEBIAN_FRONTEND=noninteractive

# Build tools and the libraries that Thrift, BMv2 and ns-3 need
RUN apt-get update && apt-get install -y --no-install-recommends \
        autoconf automake bison build-essential ca-certificates cmake flex git \
        libboost-dev libboost-filesystem-dev libboost-program-options-dev \
        libboost-system-dev libboost-thread-dev libevent-dev libffi-dev libgmp-dev \
        libjsoncpp-dev libnanomsg-dev libpcap-dev libprotobuf-dev libreadline-dev \
        libssl-dev libtool libtool-bin libxxhash-dev pkg-config protobuf-compiler \
        python-is-python3 python3 python3-dev python3-pip python3-six \
    && rm -rf /var/lib/apt/lists/*

# Thrift, for the runtime CLIs of BMv2 (C++ library and Python package)
RUN git clone --depth 1 -b v${THRIFT_VERSION} https://github.com/apache/thrift.git /tmp/thrift \
    && cd /tmp/thrift \
    && ./bootstrap.sh \
    && ./configure --with-cpp=yes --with-python=yes --enable-tests=no --enable-tutorial=no \
        --with-as3=no --with-c_glib=no --with-cl=no --with-csharp=no --with-d=no \
        --with-dart=no --with-dotnetcore=no --with-erlang=no --with-go=no \
        --with-haskell=no --with-haxe=no --with-java=no --with-js=no --with-lua=no \
        --with-netstd=no --with-nodejs=no --with-nodets=no --with-perl=no \
        --with-php=no --with-qt5=no --with-ruby=no --with-rs=no --with-swift=no \
    && make -j${JOBS:-$(nproc)} \
    && make install \
    && pip3 install --no-cache-dir --break-system-packages ./lib/py \
    && ldconfig \
    && rm -rf /tmp/thrift

# BMv2 with its Thrift services (simple_switch, psa_switch, pna_nic), with
# P4sim's patches: its log macros check the log level before they build their
# message, its meters take their time from P4sim, so that direct meters count
# simulation time, and its fields write their value into their bytes without
# copying it. Only the patches are copied here, so that this layer stays in the
# build cache until they change.
COPY patches/bmv2-log-level-check.patch patches/bmv2-meter-clock.patch \
     patches/bmv2-field-fast-path.patch /tmp/
RUN git clone --depth 1 -b ${BMV2_VERSION} https://github.com/p4lang/behavioral-model.git /tmp/bmv2 \
    && cd /tmp/bmv2 \
    && git apply /tmp/bmv2-log-level-check.patch /tmp/bmv2-meter-clock.patch \
        /tmp/bmv2-field-fast-path.patch \
    && ./autogen.sh \
    && ./configure --with-thrift \
    && make -j${JOBS:-$(nproc)} \
    && make install-strip \
    && ldconfig \
    && rm -rf /tmp/bmv2 /tmp/bmv2-log-level-check.patch /tmp/bmv2-meter-clock.patch \
        /tmp/bmv2-field-fast-path.patch

# p4c: the driver and the back ends for BMv2 (v1model, PSA, PNA)
COPY --from=p4c /usr/local/bin/p4c /usr/local/bin/p4c-bm2-ss /usr/local/bin/p4c-bm2-psa \
     /usr/local/bin/p4c-bm2-pna /usr/local/bin/
COPY --from=p4c /usr/local/share/p4c /usr/local/share/p4c

# ns-3 with P4sim from this repository, in two steps: first the ns-3 modules that
# P4sim and its examples use, then P4sim. Only the second step depends on this
# repository, so after a change to P4sim the first one comes from the build cache.
#
# Without DEBUG_INFO=yes, the debug information is stripped from the objects,
# libraries and programs; strip -p keeps their times, so ./ns3 does not rebuild
# them. ns-3 is configured twice because ns-3.49 changes some compile flags the
# second time; otherwise the first program added to scratch/ would rebuild about
# 200 objects of other modules.
ARG NS3_VERSION=ns-3.39
# The repository of ns-3; Unison's is https://github.com/NASA-NJU/UNISON-for-ns-3.git,
# with NS3_VERSION=unison-3.39
ARG NS3_REPO=https://github.com/nsnam/ns-3-dev-git.git
# "yes" builds Unison's multithreaded simulator (--enable-mtp and its module mtp),
# and with it P4sim's P4MtpHelper, its tests and p4-multithread
ARG NS3_MTP=no
# Tests and examples are built for the modules listed here, separated by ";";
# empty means all modules of the image. The CI uses NS3_FILTER=p4sim, which
# halves the time of the ns-3 build.
ARG NS3_FILTER=
# "yes" keeps the debug information of the ns-3 build (about 2 GB more)
ARG DEBUG_INFO=no
# ns-3's build profile. "default" keeps NS_LOG and NS_ASSERT; "release" builds
# with -O3 and without them, and runs faster (doc/performance.md);
# "optimized" adds -march=native, so that the image runs only on CPUs like the
# one that built it.
ARG NS3_PROFILE=default
# The ns-3 modules besides P4sim: those it needs, and netanim and
# nix-vector-routing for two of its examples
ARG NS3_MODULES="applications;bridge;csma;point-to-point;traffic-control;netanim;nix-vector-routing"

RUN git clone --depth 1 -b ${NS3_VERSION} ${NS3_REPO} /ns3
WORKDIR /ns3
RUN if [ "$NS3_MTP" = yes ]; then mtp=--enable-mtp; modules="mtp;$NS3_MODULES"; \
    else mtp=; modules="$NS3_MODULES"; fi \
    && for i in 1 2; do \
           ./ns3 configure $mtp --build-profile="$NS3_PROFILE" --enable-tests --enable-examples \
               --enable-modules="$modules" \
               ${NS3_FILTER:+--filter-module-examples-and-tests="$NS3_FILTER"} || exit 1; \
       done \
    && ./ns3 build -j ${JOBS:-$(nproc)} \
    && if [ "$DEBUG_INFO" != yes ]; then \
           suffix=$(sed -n 's/^build_profile_suffix:INTERNAL=//p' cmake-cache/CMakeCache.txt); \
           find build cmake-cache -type f \
               \( -name '*.o' -o -name '*.so' -o -name "ns3.*$suffix" \) \
               -exec strip --strip-debug -p {} + ; \
       fi

# P4sim; only the files built in this step are stripped, so that the image does
# not hold a second copy of the ns-3 build
COPY . /ns3/contrib/p4sim
RUN bash contrib/p4sim/set_pkg_config_env.sh \
    && touch /tmp/p4sim-start \
    && if [ "$NS3_MTP" = yes ]; then mtp=--enable-mtp; modules="mtp;$NS3_MODULES"; \
       else mtp=; modules="$NS3_MODULES"; fi \
    && for i in 1 2; do \
           ./ns3 configure $mtp --build-profile="$NS3_PROFILE" --enable-tests --enable-examples \
               --enable-modules="p4sim;$modules" \
               ${NS3_FILTER:+--filter-module-examples-and-tests="$NS3_FILTER"} || exit 1; \
       done \
    && ./ns3 build -j ${JOBS:-$(nproc)} \
    && if [ "$DEBUG_INFO" != yes ]; then \
           suffix=$(sed -n 's/^build_profile_suffix:INTERNAL=//p' cmake-cache/CMakeCache.txt); \
           find build cmake-cache -type f -newer /tmp/p4sim-start \
               \( -name '*.o' -o -name '*.so' -o -name "ns3.*$suffix" \) \
               -exec strip --strip-debug -p {} + ; \
       fi \
    && rm /tmp/p4sim-start

CMD ["bash"]
