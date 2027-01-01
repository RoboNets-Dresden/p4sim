// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2027 TU Dresden. Author: Mingyu Ma <mingyu.ma@tu-dresden.de>

// Test program for p4-drop-trace (PNA). A frame to 00:00:00:00:00:01 goes to port
// 1. One to 00:00:00:00:00:dd would go there too, but for the drop_packet() that
// follows. Any other frame gets a header of 4 bytes, and no send_to_port(), so that
// PNA drops it.

#include <core.p4>
#include <pna.p4>

header ethernet_t {
    bit<48> dstAddr;
    bit<48> srcAddr;
    bit<16> etherType;
}

header extra_t {
    bit<32> value;
}

struct headers_t {
    ethernet_t ethernet;
    extra_t extra;
}

struct metadata_t {
}

parser MainParserImpl(packet_in pkt, out headers_t hdr, inout metadata_t meta,
                      in pna_main_parser_input_metadata_t istd) {
    state start {
        pkt.extract(hdr.ethernet);
        transition accept;
    }
}

control PreControlImpl(in headers_t hdr, inout metadata_t meta,
                       in pna_pre_input_metadata_t istd,
                       inout pna_pre_output_metadata_t ostd) {
    apply { }
}

control MainControlImpl(inout headers_t hdr, inout metadata_t meta,
                        in pna_main_input_metadata_t istd,
                        inout pna_main_output_metadata_t ostd) {
    apply {
        if (hdr.ethernet.dstAddr == 0x000000000001) {
            send_to_port((PortId_t) 1);
        } else if (hdr.ethernet.dstAddr == 0x0000000000dd) {
            send_to_port((PortId_t) 1);
            drop_packet();
        } else {
            hdr.extra.setValid();
            hdr.extra.value = 1;
        }
    }
}

control MainDeparserImpl(packet_out pkt, in headers_t hdr, in metadata_t meta,
                         in pna_main_output_metadata_t ostd) {
    apply {
        pkt.emit(hdr.ethernet);
        pkt.emit(hdr.extra);
    }
}

PNA_NIC(MainParserImpl(), PreControlImpl(), MainControlImpl(), MainDeparserImpl()) main;
