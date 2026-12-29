#include <cstdint>
#include <algorithm>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "util.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/rx/rx_route_meta.hpp"

// this module must output the input ipUdpMeta (remote address, remote port, local port, length, tos)
// 1. to rx_route_meta_2_rx_rsp_length for ROUTE_WRITE, with its rxUdpInfo (length, entropy = remote port, ecn = IP ECN is CE, dscp = IP DSCP) on rx_route_meta_2_rx_rsp_check
// 2. to rx_route_meta_2_rx_rsp_parse_probe for ROUTE_PROBE
// 3. to rx_route_meta_2_rx_req_parse for ROUTE_REQ

namespace 
{
    #define RX_SPLIT_UDP_META_INSTID 2 // own instance (mrc_transport_protocol uses 0 and 1)

    struct SplitIpUdpMetaTestCase 
    {
        // misc
        const char* name;

        // ipUdpMeta
        ap_uint<128> their_address;
        uint16_t their_port;
        uint16_t my_port;
        uint16_t	length;
        uint8_t tos = IPV4_DEFAULT_TOS; // IP TOS / IPv6 Traffic Class: DSCP[7:2] | ECN[1:0]
        rxRoute route;

        // expected
        ap_uint<128> exp_data_their_address;
        uint16_t exp_data_their_port;
        uint16_t exp_data_my_port;
        uint16_t	exp_data_length;
        // ROUTE_REQ and ROUTE_PROBE
        ap_uint<128> exp_ctrl_their_address;
        uint16_t exp_ctrl_their_port;
        uint16_t exp_ctrl_my_port;
        uint16_t	exp_ctrl_length;
        bool exp_ecn; // rx_route_meta_2_rx_rsp_check.ecn: ECN = CE (0b11), whatever the DSCP
    };

    struct RxUdpMetaTestBench
    {
        hls::stream<ipUdpMeta> s_axis_rx_meta;
        hls::stream<rxRoute>   rx_parse_bth_2_rx_route_meta;

        hls::stream<ipUdpMeta> rx_route_meta_2_rx_rsp_length;
        hls::stream<rxUdpInfo> rx_route_meta_2_rx_rsp_check;
        hls::stream<ipUdpMeta> rx_route_meta_2_rx_rsp_parse_probe;
        hls::stream<ipUdpMeta> rx_route_meta_2_rx_req_parse;

        void tickOneCycle() 
        {
            rx_route_meta<RX_SPLIT_UDP_META_INSTID>(
                s_axis_rx_meta,
                rx_parse_bth_2_rx_route_meta,
                rx_route_meta_2_rx_rsp_length,
                rx_route_meta_2_rx_rsp_check,
                rx_route_meta_2_rx_rsp_parse_probe,
                rx_route_meta_2_rx_req_parse
            );
        }
    };

    ipUdpMeta buildIpUdpMeta(const SplitIpUdpMetaTestCase& testCase)
    {
        return ipUdpMeta(testCase.their_address, testCase.their_port, testCase.my_port, testCase.length, testCase.tos);
    }

    bool checkWhichOutputIsUsed(RxUdpMetaTestBench& tb, const SplitIpUdpMetaTestCase& tc) 
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            returnValue = false;
        };
        auto expect = [&](const std::string& field, const ap_uint<128>& got, const ap_uint<128>& exp) {
            if (got != exp) fail(field + " " + got.to_string(16) + " != " + exp.to_string(16));
        };

        // exactly one meta, on the output chosen by rx_parse_bth_2_rx_route_meta, none on the others
        const size_t expData = tc.route == ROUTE_WRITE ? 1 : 0;
        const size_t expProbe = tc.route == ROUTE_PROBE ? 1 : 0;
        const size_t expCtrl = tc.route == ROUTE_REQ ? 1 : 0;
        if (tb.rx_route_meta_2_rx_rsp_length.size() != expData) fail("rx_route_meta_2_rx_rsp_length: expected " + std::to_string(expData) + " meta, got " + std::to_string(tb.rx_route_meta_2_rx_rsp_length.size()));
        if (tb.rx_route_meta_2_rx_rsp_check.size() != expData) fail("rx_route_meta_2_rx_rsp_check: expected " + std::to_string(expData) + " info, got " + std::to_string(tb.rx_route_meta_2_rx_rsp_check.size()));
        if (tb.rx_route_meta_2_rx_rsp_parse_probe.size() != expProbe) fail("rx_route_meta_2_rx_rsp_parse_probe: expected " + std::to_string(expProbe) + " meta, got " + std::to_string(tb.rx_route_meta_2_rx_rsp_parse_probe.size()));
        if (tb.rx_route_meta_2_rx_req_parse.size() != expCtrl) fail("rx_route_meta_2_rx_req_parse: expected " + std::to_string(expCtrl) + " meta, got " + std::to_string(tb.rx_route_meta_2_rx_req_parse.size()));
        
        // the meta is forwarded unchanged
        if (expData && !tb.rx_route_meta_2_rx_rsp_length.empty()) {
            const ipUdpMeta m = tb.rx_route_meta_2_rx_rsp_length.read();
            expect("rx_route_meta_2_rx_rsp_length.their_address", m.their_address, tc.exp_data_their_address);
            expect("rx_route_meta_2_rx_rsp_length.their_port",    m.their_port,    tc.exp_data_their_port);
            expect("rx_route_meta_2_rx_rsp_length.my_port",       m.my_port,       tc.exp_data_my_port);
            expect("rx_route_meta_2_rx_rsp_length.length",        m.length,        tc.exp_data_length);
            expect("rx_route_meta_2_rx_rsp_length.tos",           m.tos,           tc.tos);
        }
        // what rx_rsp_check needs for the SACK: length, entropy = UDP source port (flow label not carried yet), ECN = CE
        if (expData && !tb.rx_route_meta_2_rx_rsp_check.empty()) {
            const rxUdpInfo i = tb.rx_route_meta_2_rx_rsp_check.read();
            expect("rx_route_meta_2_rx_rsp_check.length",    i.length,        tc.exp_data_length);
            expect("rx_route_meta_2_rx_rsp_check.entropy",   i.entropy,       tc.exp_data_their_port);
            expect("rx_route_meta_2_rx_rsp_check.ecn",       i.ecn,           tc.exp_ecn);
            expect("rx_route_meta_2_rx_rsp_check.dscp",      i.dscp,          tc.tos >> 2); // DSCP 10 / 11: trimmed by a switch (7.5.3)
        }
        if (tc.route != ROUTE_WRITE) {
            hls::stream<ipUdpMeta>& out = expProbe ? tb.rx_route_meta_2_rx_rsp_parse_probe : tb.rx_route_meta_2_rx_req_parse;
            const std::string outName = expProbe ? "rx_route_meta_2_rx_rsp_parse_probe" : "rx_route_meta_2_rx_req_parse";
            if (!out.empty()) {
                const ipUdpMeta m = out.read();
                expect(outName + ".their_address", m.their_address, tc.exp_ctrl_their_address);
                expect(outName + ".their_port",    m.their_port,    tc.exp_ctrl_their_port);
                expect(outName + ".my_port",       m.my_port,       tc.exp_ctrl_my_port);
                expect(outName + ".length",        m.length,        tc.exp_ctrl_length);
                expect(outName + ".tos",           m.tos,           tc.tos);
            }
        }

        // both inputs consumed
        if (!tb.s_axis_rx_meta.empty())   fail("input meta not consumed");
        if (!tb.rx_parse_bth_2_rx_route_meta.empty()) fail("rx_parse_bth_2_rx_route_meta not consumed");

        // whatever is left (wrong counts above) must not leak into the next test case
        while (!tb.rx_route_meta_2_rx_rsp_length.empty())     tb.rx_route_meta_2_rx_rsp_length.read();
        while (!tb.rx_route_meta_2_rx_rsp_check.empty()) tb.rx_route_meta_2_rx_rsp_check.read();
        while (!tb.rx_route_meta_2_rx_rsp_parse_probe.empty()) tb.rx_route_meta_2_rx_rsp_parse_probe.read();
        while (!tb.rx_route_meta_2_rx_req_parse.empty())     tb.rx_route_meta_2_rx_req_parse.read();
        while (!tb.s_axis_rx_meta.empty())       tb.s_axis_rx_meta.read();
        while (!tb.rx_parse_bth_2_rx_route_meta.empty())     tb.rx_parse_bth_2_rx_route_meta.read();

        return returnValue;
    }

    // the expected meta of the unused output is all zeros (not checked). Every row has different values,
    // so a meta left over by a previous row cannot pass as this row's output
    const SplitIpUdpMetaTestCase splitIpUdpMetaTestCases[] = {
        // typical RoCE values: IPv4 peer in the low 32 bits, source port from the sender, local port 4791
        {.name = "ROUTE META 01 data RoCE", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC000, .my_port = 0x12B7, .length = 1080, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC000, .exp_data_my_port = 0x12B7, .exp_data_length = 1080, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 02 ctrl RoCE", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC000, .my_port = 0x12B7, .length = 28, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x0A000002"), .exp_ctrl_their_port = 0xC000, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 28},

        // all fields zero / all fields at their maximum
        {.name = "ROUTE META 03 data all zero", .their_address = 0, .their_port = 0x0000, .my_port = 0x0000, .length = 0x0000, .route = ROUTE_WRITE,
         .exp_data_their_address = 0, .exp_data_their_port = 0x0000, .exp_data_my_port = 0x0000, .exp_data_length = 0x0000, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 04 ctrl all zero", .their_address = 0, .their_port = 0x0000, .my_port = 0x0000, .length = 0x0000, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0x0000, .exp_ctrl_my_port = 0x0000, .exp_ctrl_length = 0x0000},
        {.name = "ROUTE META 05 data all ones", .their_address = ap_uint<128>("0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF"), .their_port = 0xFFFF, .my_port = 0xFFFF, .length = 0xFFFF, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF"), .exp_data_their_port = 0xFFFF, .exp_data_my_port = 0xFFFF, .exp_data_length = 0xFFFF, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 06 ctrl all ones", .their_address = ap_uint<128>("0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF"), .their_port = 0xFFFF, .my_port = 0xFFFF, .length = 0xFFFF, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF"), .exp_ctrl_their_port = 0xFFFF, .exp_ctrl_my_port = 0xFFFF, .exp_ctrl_length = 0xFFFF},

        // the whole 128-bit address is carried, not only the low 32 or 64 bits
        {.name = "ROUTE META 07 data IPv6", .their_address = ap_uint<128>("0x20010DB8000000000000000000000001"), .their_port = 0xC001, .my_port = 0x12B7, .length = 500, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x20010DB8000000000000000000000001"), .exp_data_their_port = 0xC001, .exp_data_my_port = 0x12B7, .exp_data_length = 500, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 08 ctrl IPv6", .their_address = ap_uint<128>("0xFE800000000000000202B3FFFE1E8329"), .their_port = 0xC002, .my_port = 0x12B7, .length = 48, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0xFE800000000000000202B3FFFE1E8329"), .exp_ctrl_their_port = 0xC002, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 48},
        {.name = "ROUTE META 09 data bit 127", .their_address = ap_uint<128>("0x80000000000000000000000000000000"), .their_port = 0x0001, .my_port = 0x0001, .length = 1, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x80000000000000000000000000000000"), .exp_data_their_port = 0x0001, .exp_data_my_port = 0x0001, .exp_data_length = 1, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 10 ctrl bit 64", .their_address = ap_uint<128>("0x00000000000000010000000000000000"), .their_port = 0x0002, .my_port = 0x0002, .length = 2, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x00000000000000010000000000000000"), .exp_ctrl_their_port = 0x0002, .exp_ctrl_my_port = 0x0002, .exp_ctrl_length = 2},
        {.name = "ROUTE META 11 data bit 32", .their_address = ap_uint<128>("0x00000000000000000000000100000000"), .their_port = 0x0003, .my_port = 0x0003, .length = 3, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x00000000000000000000000100000000"), .exp_data_their_port = 0x0003, .exp_data_my_port = 0x0003, .exp_data_length = 3, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},

        // every field different, so two swapped fields are caught
        {.name = "ROUTE META 12 data distinct", .their_address = ap_uint<128>("0x00112233445566778899AABBCCDDEEFF"), .their_port = 0x1234, .my_port = 0x5678, .length = 0x9ABC, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x00112233445566778899AABBCCDDEEFF"), .exp_data_their_port = 0x1234, .exp_data_my_port = 0x5678, .exp_data_length = 0x9ABC, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 13 ctrl distinct", .their_address = ap_uint<128>("0xFFEEDDCCBBAA99887766554433221100"), .their_port = 0x4321, .my_port = 0x8765, .length = 0xCBA9, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0xFFEEDDCCBBAA99887766554433221100"), .exp_ctrl_their_port = 0x4321, .exp_ctrl_my_port = 0x8765, .exp_ctrl_length = 0xCBA9},

        // the routing only depends on rx_parse_bth_2_rx_route_meta: two in a row on each side, then alternating
        {.name = "ROUTE META 14 ctrl twice (1)", .their_address = ap_uint<128>("0x0A000003"), .their_port = 0xC010, .my_port = 0x12B7, .length = 36, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x0A000003"), .exp_ctrl_their_port = 0xC010, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 36},
        {.name = "ROUTE META 15 ctrl twice (2)", .their_address = ap_uint<128>("0x0A000004"), .their_port = 0xC011, .my_port = 0x12B7, .length = 60, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x0A000004"), .exp_ctrl_their_port = 0xC011, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 60},
        {.name = "ROUTE META 16 data twice (1)", .their_address = ap_uint<128>("0x0A000005"), .their_port = 0xC012, .my_port = 0x12B7, .length = 1060, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000005"), .exp_data_their_port = 0xC012, .exp_data_my_port = 0x12B7, .exp_data_length = 1060, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 17 data twice (2)", .their_address = ap_uint<128>("0x0A000006"), .their_port = 0xC013, .my_port = 0x12B7, .length = 1064, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000006"), .exp_data_their_port = 0xC013, .exp_data_my_port = 0x12B7, .exp_data_length = 1064, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 18 ctrl alternate", .their_address = ap_uint<128>("0x0A000007"), .their_port = 0xC014, .my_port = 0x12B7, .length = 40, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x0A000007"), .exp_ctrl_their_port = 0xC014, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 40},
        {.name = "ROUTE META 19 data alternate", .their_address = ap_uint<128>("0x0A000008"), .their_port = 0xC015, .my_port = 0x12B7, .length = 100, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000008"), .exp_data_their_port = 0xC015, .exp_data_my_port = 0x12B7, .exp_data_length = 100, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 20 ctrl alternate", .their_address = ap_uint<128>("0x0A000009"), .their_port = 0xC016, .my_port = 0x12B7, .length = 32, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x0A000009"), .exp_ctrl_their_port = 0xC016, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 32},

        // ECN (7.5.5.1): only CE = 0b11 is a congestion mark. ECT(0) / ECT(1) / Not-ECT are not, and the DSCP bits must neither hide nor fake it
        {.name = "ROUTE META 21 Not-ECT", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC100, .my_port = 0x12B7, .length = 1080, .tos = 0x00, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC100, .exp_data_my_port = 0x12B7, .exp_data_length = 1080, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = false},
        {.name = "ROUTE META 22 ECT(1)", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC101, .my_port = 0x12B7, .length = 1084, .tos = 0x01, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC101, .exp_data_my_port = 0x12B7, .exp_data_length = 1084, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = false},
        {.name = "ROUTE META 23 ECT(0)", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC102, .my_port = 0x12B7, .length = 1088, .tos = 0x02, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC102, .exp_data_my_port = 0x12B7, .exp_data_length = 1088, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = false},
        {.name = "ROUTE META 24 CE", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC103, .my_port = 0x12B7, .length = 1092, .tos = 0x03, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC103, .exp_data_my_port = 0x12B7, .exp_data_length = 1092, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = true},
        {.name = "ROUTE META 25 DSCP 46 Not-ECT", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC104, .my_port = 0x12B7, .length = 1096, .tos = 0xB8, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC104, .exp_data_my_port = 0x12B7, .exp_data_length = 1096, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = false},
        {.name = "ROUTE META 26 DSCP 46 CE", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC105, .my_port = 0x12B7, .length = 1100, .tos = 0xBB, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC105, .exp_data_my_port = 0x12B7, .exp_data_length = 1100, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = true},
        {.name = "ROUTE META 27 DSCP all ones ECT(0)", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC106, .my_port = 0x12B7, .length = 1104, .tos = 0xFE, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC106, .exp_data_my_port = 0x12B7, .exp_data_length = 1104, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = false},
        {.name = "ROUTE META 28 all ones CE", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC107, .my_port = 0x12B7, .length = 1108, .tos = 0xFF, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC107, .exp_data_my_port = 0x12B7, .exp_data_length = 1108, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = true},
        {.name = "ROUTE META 29 DSCP 46 ECT(1)", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC108, .my_port = 0x12B7, .length = 1112, .tos = 0xB9, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC108, .exp_data_my_port = 0x12B7, .exp_data_length = 1112, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = false},
        {.name = "ROUTE META 29b DSCP 10 (trimmed) ECT(0)", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC109, .my_port = 0x12B7, .length = 1116, .tos = 0x2A, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A000002"), .exp_data_their_port = 0xC109, .exp_data_my_port = 0x12B7, .exp_data_length = 1116, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0, .exp_ecn = false},
        // the control path gets the TOS unchanged, CE included (a CE marked SACK / NACK / probe is not a SACK trigger)
        {.name = "ROUTE META 30 ctrl CE", .their_address = ap_uint<128>("0x0A000002"), .their_port = 0xC110, .my_port = 0x12B7, .length = 52, .tos = 0xBB, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x0A000002"), .exp_ctrl_their_port = 0xC110, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 52},

        // probes: twice in a row, then between data and control
        {.name = "ROUTE META 31 probe twice (1)", .their_address = ap_uint<128>("0x0A00000A"), .their_port = 0xC120, .my_port = 0x12B7, .length = 40, .tos = 0xB8, .route = ROUTE_PROBE,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x0A00000A"), .exp_ctrl_their_port = 0xC120, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 40},
        {.name = "ROUTE META 32 probe twice (2) IPv6, CE", .their_address = ap_uint<128>("0x20010DB8000000000000000000000002"), .their_port = 0xC121, .my_port = 0x12B7, .length = 41, .tos = 0xBB, .route = ROUTE_PROBE,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x20010DB8000000000000000000000002"), .exp_ctrl_their_port = 0xC121, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 41},
        {.name = "ROUTE META 33 data after probe", .their_address = ap_uint<128>("0x0A00000B"), .their_port = 0xC122, .my_port = 0x12B7, .length = 1120, .tos = 0x02, .route = ROUTE_WRITE,
         .exp_data_their_address = ap_uint<128>("0x0A00000B"), .exp_data_their_port = 0xC122, .exp_data_my_port = 0x12B7, .exp_data_length = 1120, .exp_ctrl_their_address = 0, .exp_ctrl_their_port = 0, .exp_ctrl_my_port = 0, .exp_ctrl_length = 0},
        {.name = "ROUTE META 34 probe after data", .their_address = ap_uint<128>("0x0A00000C"), .their_port = 0xC123, .my_port = 0x12B7, .length = 42, .tos = 0x00, .route = ROUTE_PROBE,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x0A00000C"), .exp_ctrl_their_port = 0xC123, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 42},
        {.name = "ROUTE META 35 ctrl after probe", .their_address = ap_uint<128>("0x0A00000D"), .their_port = 0xC124, .my_port = 0x12B7, .length = 60, .tos = 0xB8, .route = ROUTE_REQ,
         .exp_data_their_address = 0, .exp_data_their_port = 0, .exp_data_my_port = 0, .exp_data_length = 0, .exp_ctrl_their_address = ap_uint<128>("0x0A00000D"), .exp_ctrl_their_port = 0xC124, .exp_ctrl_my_port = 0x12B7, .exp_ctrl_length = 60},
    };
} // namespace

int runRxRouteMetaTest()
{
    RxUdpMetaTestBench tb;

    int failures = 0;
    const size_t testCaseCount = sizeof(splitIpUdpMetaTestCases) / sizeof(splitIpUdpMetaTestCases[0]);
    for (size_t tcIndex = 0; tcIndex < testCaseCount; ++tcIndex) {
        const SplitIpUdpMetaTestCase& tc = splitIpUdpMetaTestCases[tcIndex];
        std::cout << "\n" << tc.name << "\n" << std::endl;

        tb.s_axis_rx_meta.write(buildIpUdpMeta(tc));
        tb.rx_parse_bth_2_rx_route_meta.write(tc.route);

        tb.tickOneCycle(); // one meta per call
        failures += !checkWhichOutputIsUsed(tb, tc);
    }

    return failures;
}