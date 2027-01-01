// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2027 TU Dresden. Author: Mingyu Ma <mingyu.ma@tu-dresden.de>

// Packet test program for resubmit (PSA). The frames leave on port 1. What the
// first pass does depends on the EtherType:
//   0x9001  adds the header `added`, which no parser extracts, and resubmits
//   0x9002  removes the second of the two tags after the Ethernet header, which
//           fill the header stack `tags`, and resubmits
//   0x9003  recirculates; the recirculated pass resubmits
//   0x9004  nothing; the frame has two tags, as 0x9002
//
// A resubmitted pass must get the frame and the ingress_port of the pass before
// it, and its parser must start with no valid header and an empty stack. It writes
// what it finds into the MAC addresses:
//   destination, bits 15:8   1 in a resubmitted pass
//   destination, bits 23:16  1 if `added` is valid
//   destination, bits 31:24  1 if the parser failed
//   source, bits 7:0         ingress_port (0xfa for PSA_PORT_RECIRCULATE)
//
// The egress parser extracts the tags again, so it must start with an empty stack
// too. Bits 39:32 of the destination MAC are 1 if it failed.

#include <core.p4>
#include <bmv2/psa.p4>

header ethernet_t {
    bit<48> dstAddr;
    bit<48> srcAddr;
    bit<16> etherType;
}

header tag_t {
    bit<16> value;
}

struct headers_t {
    ethernet_t ethernet;
    tag_t      added;
    tag_t[2]   tags;
}

struct empty_t {
}

parser IngressParserImpl(packet_in pkt, out headers_t hdr, inout empty_t meta,
                         in psa_ingress_parser_input_metadata_t istd,
                         in empty_t resubmit_meta, in empty_t recirculate_meta) {
    state start {
        pkt.extract(hdr.ethernet);
        transition select(hdr.ethernet.etherType) {
            0x9002: parse_tags;
            0x9004: parse_tags;
            default: accept;
        }
    }
    state parse_tags {
        pkt.extract(hdr.tags.next);
        pkt.extract(hdr.tags.next);
        transition accept;
    }
}

control IngressImpl(inout headers_t hdr, inout empty_t meta,
                    in psa_ingress_input_metadata_t istd,
                    inout psa_ingress_output_metadata_t ostd) {
    apply {
        send_to_port(ostd, (PortId_t) 32w1);
        if (istd.packet_path == PSA_PacketPath_t.RESUBMIT) {
            hdr.ethernet.dstAddr[15:8] = 1;
            hdr.ethernet.srcAddr[7:0] = ((PortIdUint_t) istd.ingress_port)[7:0];
            if (hdr.added.isValid()) {
                hdr.ethernet.dstAddr[23:16] = 1;
            }
            if (istd.parser_error != error.NoError) {
                hdr.ethernet.dstAddr[31:24] = 1;
            }
        } else if (hdr.ethernet.etherType == 0x9001) {
            hdr.added.setValid();
            hdr.added.value = 0xdead;
            ostd.resubmit = true;
        } else if (hdr.ethernet.etherType == 0x9002) {
            hdr.tags[1].setInvalid();
            ostd.resubmit = true;
        } else if (hdr.ethernet.etherType == 0x9003) {
            if (istd.packet_path == PSA_PacketPath_t.RECIRCULATE) {
                ostd.resubmit = true;
            } else {
                send_to_port(ostd, PSA_PORT_RECIRCULATE);
            }
        }
    }
}

control IngressDeparserImpl(packet_out pkt, out empty_t clone_i2e_meta,
                            out empty_t resubmit_meta, out empty_t normal_meta,
                            inout headers_t hdr, in empty_t meta,
                            in psa_ingress_output_metadata_t istd) {
    apply {
        pkt.emit(hdr.ethernet);
        pkt.emit(hdr.added);
        pkt.emit(hdr.tags);
    }
}

parser EgressParserImpl(packet_in pkt, out headers_t hdr, inout empty_t meta,
                        in psa_egress_parser_input_metadata_t istd,
                        in empty_t normal_meta, in empty_t clone_i2e_meta,
                        in empty_t clone_e2e_meta) {
    state start {
        pkt.extract(hdr.ethernet);
        transition select(hdr.ethernet.etherType) {
            0x9002: parse_tags;
            0x9004: parse_tags;
            default: accept;
        }
    }
    state parse_tags {
        pkt.extract(hdr.tags.next);
        pkt.extract(hdr.tags.next);
        transition accept;
    }
}

control EgressImpl(inout headers_t hdr, inout empty_t meta,
                   in psa_egress_input_metadata_t istd,
                   inout psa_egress_output_metadata_t ostd) {
    apply {
        if (istd.parser_error != error.NoError) {
            hdr.ethernet.dstAddr[39:32] = 1;
        }
    }
}

control EgressDeparserImpl(packet_out pkt, out empty_t clone_e2e_meta,
                           out empty_t recirculate_meta, inout headers_t hdr,
                           in empty_t meta, in psa_egress_output_metadata_t istd,
                           in psa_egress_deparser_input_metadata_t edstd) {
    apply {
        pkt.emit(hdr.ethernet);
        pkt.emit(hdr.tags);
    }
}

IngressPipeline(IngressParserImpl(), IngressImpl(), IngressDeparserImpl()) ip;

EgressPipeline(EgressParserImpl(), EgressImpl(), EgressDeparserImpl()) ep;

PSA_Switch(ip, PacketReplicationEngine(), ep, BufferingQueueingEngine()) main;
