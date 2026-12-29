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
#include "mrc_transport_protocol/rx/rx_parse_bth.hpp"

// this module must output
// 1. process BTH (extract opcode, partition key, destination QP, psn, and so on)
// 2. opcode
// 3. whole unchanged packet
// 4. extract metadata of control packets, or only the destination QP of a PROBE
// 5. say which path the packet takes (rxRoute)
// 6. count how many packets passed through it

namespace 
{
    #define RX_PROCESS_IBH_INSTID 2

    struct BthTestCase
    {
        // misc
        const char* name;

        // BTH
        uint8_t opcode;
        uint16_t p_key;
        uint32_t dqp;   // 24 bits
        uint8_t a;      // 1 bit
        uint8_t R;      // 1 bit
        uint8_t rtx;    // 1 bit
        uint8_t ts;     // 1 bit
        uint32_t psn;   // 24 bits

        // bytes after the BTH (not parsed by rx_parse_bth, only forwarded)
        uint16_t payload_len;

        // expected
        ibhMeta exp_metaToIbhFsmOut;
        mrcEthMeta exp_metaToStripCtrlOut;
        mrcCtrlBthMeta exp_metaToProcCtrlOut;
        rxRoute exp_routeData;
        rxRoute exp_routeMeta;
        ap_uint<32> exp_regIbvCountRx;
    };

    struct RxProcessIbhTestBench
    {
#ifdef DBG_IBV
        hls::stream<psnPkg> m_axis_dbg_0;
#endif
        hls::stream<net_axis<DATA_WIDTH> > s_axis_rx_data;
    
        hls::stream<ibhMeta> rx_parse_bth_2_rx_rsp_check;           // data path only (requests), to rx_rsp_check, contains op_code, partition_key, dest_qp, psn, ...
        hls::stream<mrcEthMeta> rx_parse_bth_2_rx_rsp_parse_meth;     // data path only, you only need to know if it has METH and TSETH, to rx_rsp_parse_meth, contains op_code and ts (bool saying if it has tseth with timestamp or not)
        hls::stream<mrcCtrlBthMeta> rx_parse_bth_2_rx_req_parse;  // control path only, you must have all the possible information of BTH needed for ctrl, to rx_req_parse, contains op_code, partition_key, dest_qp, psn, ackReq, rtx
        hls::stream<ap_uint<24> > rx_parse_bth_2_rx_rsp_parse_probe; // PROBE only, dest_qp
        hls::stream<rxRoute> rx_parse_bth_2_rx_route_data;             // every packet
        hls::stream<rxRoute> rx_parse_bth_2_rx_route_meta;             // every packet
        hls::stream<net_axis<DATA_WIDTH> > rx_parse_bth_2_rx_shift_bth;
        ap_uint<32>		regIbvCountRx;
    
        void tickOneCycle()
        {
            rx_parse_bth<DATA_WIDTH, RX_PROCESS_IBH_INSTID>(
#ifdef DBG_IBV
                m_axis_dbg_0,
#endif
                s_axis_rx_data,
                rx_parse_bth_2_rx_rsp_check, rx_parse_bth_2_rx_rsp_parse_meth, rx_parse_bth_2_rx_rsp_parse_probe, rx_parse_bth_2_rx_req_parse,
                rx_parse_bth_2_rx_route_data, rx_parse_bth_2_rx_route_meta,
                rx_parse_bth_2_rx_shift_bth,
                regIbvCountRx
            );
#ifdef DBG_IBV
            while (!m_axis_dbg_0.empty()) m_axis_dbg_0.read();
#endif
        }
    };

    std::vector<uint8_t> buildBthHeader(const BthTestCase& testCase)
    {
        std::vector<uint8_t> packet;
        
        appendNetworkOrder8(packet, testCase.opcode);
        appendNetworkOrder8(packet, 0); // pad and tver=0
        appendNetworkOrder16(packet, testCase.p_key);
        appendNetworkOrder8(packet, 0); // var-res
        appendNetworkOrder24(packet, testCase.dqp);
        appendNetworkOrder8(packet, (testCase.a << 7) | (testCase.R << 6) | (testCase.rtx << 5) | (testCase.ts << 4)); // a, R, rtx, ts
        appendNetworkOrder24(packet, testCase.psn);

        return packet;
    }

    bool checkBthProcessed(RxProcessIbhTestBench& tb, const BthTestCase& tc, const std::vector<net_axis<DATA_WIDTH> >& sentWords)
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            returnValue = false;
        };
        auto expect = [&](const std::string& field, uint64_t got, uint64_t exp) {
            if (got != exp) fail(field + " 0x" + [&]{ std::ostringstream s; s << std::hex << got << " != 0x" << exp; return s.str(); }());
        };

        // routes: exactly one per packet on each stream, also for packets of many words
        if (tb.rx_parse_bth_2_rx_route_data.size() != 1) fail("rx_parse_bth_2_rx_route_data: expected 1 value, got " + std::to_string(tb.rx_parse_bth_2_rx_route_data.size()));
        if (!tb.rx_parse_bth_2_rx_route_data.empty())    expect("rx_parse_bth_2_rx_route_data", tb.rx_parse_bth_2_rx_route_data.read(), tc.exp_routeData);
        if (tb.rx_parse_bth_2_rx_route_meta.size() != 1)  fail("rx_parse_bth_2_rx_route_meta: expected 1 value, got " + std::to_string(tb.rx_parse_bth_2_rx_route_meta.size()));
        if (!tb.rx_parse_bth_2_rx_route_meta.empty())     expect("rx_parse_bth_2_rx_route_meta", tb.rx_parse_bth_2_rx_route_meta.read(), tc.exp_routeMeta);

        // data path metadata: one ibhMeta and one mrcEthMeta for a request, none for a control packet
        const size_t expDataMetas = tc.exp_routeData == ROUTE_WRITE ? 1 : 0;
        if (tb.rx_parse_bth_2_rx_rsp_check.size() != expDataMetas)    fail("rx_parse_bth_2_rx_rsp_check: expected " + std::to_string(expDataMetas) + " meta, got " + std::to_string(tb.rx_parse_bth_2_rx_rsp_check.size()));
        if (tb.rx_parse_bth_2_rx_rsp_parse_meth.size() != expDataMetas) fail("rx_parse_bth_2_rx_rsp_parse_meth: expected " + std::to_string(expDataMetas) + " meta, got " + std::to_string(tb.rx_parse_bth_2_rx_rsp_parse_meth.size()));
        if (expDataMetas && !tb.rx_parse_bth_2_rx_rsp_check.empty()) {
            const ibhMeta m = tb.rx_parse_bth_2_rx_rsp_check.read();
            const ibhMeta& e = tc.exp_metaToIbhFsmOut;
            expect("ibhMeta.op_code",       m.op_code,       e.op_code);
            expect("ibhMeta.partition_key", m.partition_key, e.partition_key);
            expect("ibhMeta.dest_qp",       m.dest_qp,       e.dest_qp);
            expect("ibhMeta.psn",           m.psn,           e.psn);
            expect("ibhMeta.validPSN",      m.validPSN,      e.validPSN);
            expect("ibhMeta.numPkg",        m.numPkg,        e.numPkg);
            expect("ibhMeta.ackReq",        m.ackReq,        e.ackReq);
            expect("ibhMeta.rtx",           m.rtx,           e.rtx);
            expect("ibhMeta.ts",            m.ts,            e.ts);
            // do not check msnInc and cack because they are untouched by this module
        }
        if (expDataMetas && !tb.rx_parse_bth_2_rx_rsp_parse_meth.empty()) {
            const mrcEthMeta m = tb.rx_parse_bth_2_rx_rsp_parse_meth.read();
            const mrcEthMeta& e = tc.exp_metaToStripCtrlOut;
            expect("mrcEthMeta.op_code", m.op_code, e.op_code);
            expect("mrcEthMeta.ts",      m.ts,      e.ts);
        }

        // control path metadata: one mrcCtrlBthMeta for a control packet, none for a request
        const size_t expCtrlMetas = tc.exp_routeData == ROUTE_REQ ? 1 : 0;
        if (tb.rx_parse_bth_2_rx_req_parse.size() != expCtrlMetas) fail("rx_parse_bth_2_rx_req_parse: expected " + std::to_string(expCtrlMetas) + " meta, got " + std::to_string(tb.rx_parse_bth_2_rx_req_parse.size()));
        if (expCtrlMetas && !tb.rx_parse_bth_2_rx_req_parse.empty()) {
            const mrcCtrlBthMeta m = tb.rx_parse_bth_2_rx_req_parse.read();
            const mrcCtrlBthMeta& e = tc.exp_metaToProcCtrlOut;
            expect("mrcCtrlBthMeta.op_code",       m.op_code,       e.op_code);
            expect("mrcCtrlBthMeta.partition_key", m.partition_key, e.partition_key);
            expect("mrcCtrlBthMeta.dest_qp",       m.dest_qp,       e.dest_qp);
            expect("mrcCtrlBthMeta.psn",           m.psn,           e.psn);
            expect("mrcCtrlBthMeta.ackReq",        m.ackReq,        e.ackReq);
            expect("mrcCtrlBthMeta.rtx",           m.rtx,           e.rtx);
        }

        // PROBE path metadata: the destination QP of a PROBE, nothing for the other packets
        const size_t expProbeMetas = tc.exp_routeData == ROUTE_PROBE ? 1 : 0;
        if (tb.rx_parse_bth_2_rx_rsp_parse_probe.size() != expProbeMetas) fail("rx_parse_bth_2_rx_rsp_parse_probe: expected " + std::to_string(expProbeMetas) + " value, got " + std::to_string(tb.rx_parse_bth_2_rx_rsp_parse_probe.size()));
        if (expProbeMetas && !tb.rx_parse_bth_2_rx_rsp_parse_probe.empty()) expect("rx_parse_bth_2_rx_rsp_parse_probe", tb.rx_parse_bth_2_rx_rsp_parse_probe.read(), tc.dqp);

        // forwarded packet: every word, unchanged, BTH included
        if (tb.rx_parse_bth_2_rx_shift_bth.size() != sentWords.size())
            fail("rx_parse_bth_2_rx_shift_bth: expected " + std::to_string(sentWords.size()) + " word(s), got " + std::to_string(tb.rx_parse_bth_2_rx_shift_bth.size()));
        for (size_t i = 0; i < sentWords.size() && !tb.rx_parse_bth_2_rx_shift_bth.empty(); ++i) {
            const net_axis<DATA_WIDTH> word = tb.rx_parse_bth_2_rx_shift_bth.read();
            if (word.data != sentWords[i].data) fail("forwarded word " + std::to_string(i) + ": data changed");
            if (word.keep != sentWords[i].keep) fail("forwarded word " + std::to_string(i) + ": keep changed");
            if (word.last != sentWords[i].last) fail("forwarded word " + std::to_string(i) + ": last " + std::to_string(word.last.to_uint()));
        }

        // packet counter: cumulative, control packets included
        expect("regIbvCountRx", tb.regIbvCountRx, tc.exp_regIbvCountRx);

        // whatever is left (wrong counts above) must not leak into the next test case
        while (!tb.rx_parse_bth_2_rx_route_data.empty())      tb.rx_parse_bth_2_rx_route_data.read();
        while (!tb.rx_parse_bth_2_rx_route_meta.empty())       tb.rx_parse_bth_2_rx_route_meta.read();
        while (!tb.rx_parse_bth_2_rx_rsp_check.empty())    tb.rx_parse_bth_2_rx_rsp_check.read();
        while (!tb.rx_parse_bth_2_rx_rsp_parse_meth.empty()) tb.rx_parse_bth_2_rx_rsp_parse_meth.read();
        while (!tb.rx_parse_bth_2_rx_rsp_parse_probe.empty()) tb.rx_parse_bth_2_rx_rsp_parse_probe.read();
        while (!tb.rx_parse_bth_2_rx_req_parse.empty())  tb.rx_parse_bth_2_rx_req_parse.read();
        while (!tb.rx_parse_bth_2_rx_shift_bth.empty())    tb.rx_parse_bth_2_rx_shift_bth.read();

        return returnValue;
    }

    // rx_parse_bth only parses the BTH, the bytes after it are random-looking filler of payload_len bytes.
    // A request carries every BTH field into ibhMeta (validPSN = true, numPkg = 1); a control packet into mrcCtrlBthMeta (no ts), a PROBE only its dest_qp.
    // exp_regIbvCountRx counts every packet since the start of the test, so the rows must stay in this order.
    const BthTestCase bthTestCases[] = {
        // requests: every MRC write opcode, flags one at a time, packets of 1, 2 and many words
        {.name = "BTH 01 WRITE ONLY", .opcode = MRC_RDMA_WRITE_ONLY, .p_key = 0xFFFF, .dqp = 0x000005, .a = 1, .R = 0, .rtx = 0, .ts = 0, .psn = 0x0A0B00,
         .payload_len = 64,
         .exp_metaToIbhFsmOut = ibhMeta(MRC_RDMA_WRITE_ONLY, 0xFFFF, 0x000005, 0x0A0B00, true, true, false, false), .exp_metaToStripCtrlOut = mrcEthMeta(MRC_RDMA_WRITE_ONLY, false), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_WRITE, .exp_routeMeta = ROUTE_WRITE, .exp_regIbvCountRx = 1},
        {.name = "BTH 02 WRITE FIRST ts", .opcode = MRC_RDMA_WRITE_FIRST, .p_key = 0xFFFF, .dqp = 0x000005, .a = 1, .R = 0, .rtx = 0, .ts = 1, .psn = 0x0A0B01,
         .payload_len = 1024,
         .exp_metaToIbhFsmOut = ibhMeta(MRC_RDMA_WRITE_FIRST, 0xFFFF, 0x000005, 0x0A0B01, true, true, false, true), .exp_metaToStripCtrlOut = mrcEthMeta(MRC_RDMA_WRITE_FIRST, true), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_WRITE, .exp_routeMeta = ROUTE_WRITE, .exp_regIbvCountRx = 2},
        {.name = "BTH 03 WRITE MIDDLE", .opcode = MRC_RDMA_WRITE_MIDDLE, .p_key = 0xFFFF, .dqp = 0x000005, .a = 0, .R = 0, .rtx = 1, .ts = 0, .psn = 0x0A0B02,
         .payload_len = 1024,
         .exp_metaToIbhFsmOut = ibhMeta(MRC_RDMA_WRITE_MIDDLE, 0xFFFF, 0x000005, 0x0A0B02, true, false, true, false), .exp_metaToStripCtrlOut = mrcEthMeta(MRC_RDMA_WRITE_MIDDLE, false), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_WRITE, .exp_routeMeta = ROUTE_WRITE, .exp_regIbvCountRx = 3},
        {.name = "BTH 04 WRITE LAST R", .opcode = MRC_RDMA_WRITE_LAST, .p_key = 0x1234, .dqp = 0x000005, .a = 1, .R = 1, .rtx = 0, .ts = 0, .psn = 0x0A0B03,
         .payload_len = 100,
         .exp_metaToIbhFsmOut = ibhMeta(MRC_RDMA_WRITE_LAST, 0x1234, 0x000005, 0x0A0B03, true, true, false, false), .exp_metaToStripCtrlOut = mrcEthMeta(MRC_RDMA_WRITE_LAST, false), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_WRITE, .exp_routeMeta = ROUTE_WRITE, .exp_regIbvCountRx = 4},
        {.name = "BTH 05 WRITE LAST IMM", .opcode = MRC_RDMA_WRITE_LAST_IMM, .p_key = 0xFFFF, .dqp = 0x000006, .a = 1, .R = 0, .rtx = 0, .ts = 1, .psn = 0x000000,
         .payload_len = 52,
         .exp_metaToIbhFsmOut = ibhMeta(MRC_RDMA_WRITE_LAST_IMM, 0xFFFF, 0x000006, 0x000000, true, true, false, true), .exp_metaToStripCtrlOut = mrcEthMeta(MRC_RDMA_WRITE_LAST_IMM, true), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_WRITE, .exp_routeMeta = ROUTE_WRITE, .exp_regIbvCountRx = 5},
        {.name = "BTH 06 WRITE ONLY IMM", .opcode = MRC_RDMA_WRITE_ONLY_IMM, .p_key = 0x0000, .dqp = 0xFFFFFF, .a = 1, .R = 1, .rtx = 1, .ts = 1, .psn = 0xFFFFFF,
         .payload_len = 53,
         .exp_metaToIbhFsmOut = ibhMeta(MRC_RDMA_WRITE_ONLY_IMM, 0x0000, 0xFFFFFF, 0xFFFFFF, true, true, true, true), .exp_metaToStripCtrlOut = mrcEthMeta(MRC_RDMA_WRITE_ONLY_IMM, true), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_WRITE, .exp_routeMeta = ROUTE_WRITE, .exp_regIbvCountRx = 6},
        {.name = "BTH 07 BTH only", .opcode = MRC_RDMA_WRITE_ONLY, .p_key = 0xFFFF, .dqp = 0x123456, .a = 0, .R = 0, .rtx = 0, .ts = 0, .psn = 0x654321,
         .payload_len = 0,
         .exp_metaToIbhFsmOut = ibhMeta(MRC_RDMA_WRITE_ONLY, 0xFFFF, 0x123456, 0x654321, true, false, false, false), .exp_metaToStripCtrlOut = mrcEthMeta(MRC_RDMA_WRITE_ONLY, false), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_WRITE, .exp_routeMeta = ROUTE_WRITE, .exp_regIbvCountRx = 7},

        // control packets: every control opcode, header-sized payload (AETH 4, SETH+CC 36, NETH 20, PETH/ERTH 16, EETH 36)
        {.name = "BTH 08 ACK", .opcode = MRC_ACK, .p_key = 0xFFFF, .dqp = 0x000008, .a = 0, .R = 0, .rtx = 0, .ts = 0, .psn = 0x000202,
         .payload_len = 4,
         .exp_metaToIbhFsmOut = ibhMeta(), .exp_metaToStripCtrlOut = mrcEthMeta(), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(MRC_ACK, 0xFFFF, 0x000008, 0x000202, false, false), .exp_routeData = ROUTE_REQ, .exp_routeMeta = ROUTE_REQ, .exp_regIbvCountRx = 8},
        {.name = "BTH 09 SACK", .opcode = MRC_SACK, .p_key = 0xFFFF, .dqp = 0x000008, .a = 0, .R = 0, .rtx = 0, .ts = 0, .psn = 0x00ABCD,
         .payload_len = 36,
         .exp_metaToIbhFsmOut = ibhMeta(), .exp_metaToStripCtrlOut = mrcEthMeta(), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(MRC_SACK, 0xFFFF, 0x000008, 0x00ABCD, false, false), .exp_routeData = ROUTE_REQ, .exp_routeMeta = ROUTE_REQ, .exp_regIbvCountRx = 9},
        {.name = "BTH 10 NACK", .opcode = MRC_NACK, .p_key = 0xFFFF, .dqp = 0x000009, .a = 0, .R = 0, .rtx = 0, .ts = 0, .psn = 0x000200,
         .payload_len = 20,
         .exp_metaToIbhFsmOut = ibhMeta(), .exp_metaToStripCtrlOut = mrcEthMeta(), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(MRC_NACK, 0xFFFF, 0x000009, 0x000200, false, false), .exp_routeData = ROUTE_REQ, .exp_routeMeta = ROUTE_REQ, .exp_regIbvCountRx = 10},
        {.name = "BTH 11 PROBE", .opcode = MRC_PROBE_REQ, .p_key = 0xFFFF, .dqp = 0x000005, .a = 0, .R = 0, .rtx = 0, .ts = 0, .psn = 0x000000,
         .payload_len = 16,
         .exp_metaToIbhFsmOut = ibhMeta(), .exp_metaToStripCtrlOut = mrcEthMeta(), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_PROBE, .exp_routeMeta = ROUTE_PROBE, .exp_regIbvCountRx = 11},
        {.name = "BTH 12 EP REQ", .opcode = MRC_EP_REQ, .p_key = 0xFFFF, .dqp = 0x000002, .a = 0, .R = 0, .rtx = 0, .ts = 0, .psn = 0x003002,
         .payload_len = 16,
         .exp_metaToIbhFsmOut = ibhMeta(), .exp_metaToStripCtrlOut = mrcEthMeta(), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(MRC_EP_REQ, 0xFFFF, 0x000002, 0x003002, false, false), .exp_routeData = ROUTE_REQ, .exp_routeMeta = ROUTE_REQ, .exp_regIbvCountRx = 12},
        {.name = "BTH 13 EP RES", .opcode = MRC_EP_RSP, .p_key = 0xFFFF, .dqp = 0x000002, .a = 0, .R = 0, .rtx = 0, .ts = 0, .psn = 0x003002,
         .payload_len = 36,
         .exp_metaToIbhFsmOut = ibhMeta(), .exp_metaToStripCtrlOut = mrcEthMeta(), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(MRC_EP_RSP, 0xFFFF, 0x000002, 0x003002, false, false), .exp_routeData = ROUTE_REQ, .exp_routeMeta = ROUTE_REQ, .exp_regIbvCountRx = 13},

        // control packet with every flag set (ts is not carried on the control path) and a payload longer than one word
        {.name = "BTH 14 NACK flags", .opcode = MRC_NACK, .p_key = 0xABCD, .dqp = 0xFFFFFF, .a = 1, .R = 1, .rtx = 1, .ts = 1, .psn = 0xFFFFFF,
         .payload_len = 200,
         .exp_metaToIbhFsmOut = ibhMeta(), .exp_metaToStripCtrlOut = mrcEthMeta(), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(MRC_NACK, 0xABCD, 0xFFFFFF, 0xFFFFFF, true, true), .exp_routeData = ROUTE_REQ, .exp_routeMeta = ROUTE_REQ, .exp_regIbvCountRx = 14},

        // PROBE with every flag set, a 24-bit QP and more than one word
        {.name = "BTH 14b PROBE flags", .opcode = MRC_PROBE_REQ, .p_key = 0xABCD, .dqp = 0xFEDCBA, .a = 1, .R = 1, .rtx = 1, .ts = 1, .psn = 0xFFFFFF,
         .payload_len = 200,
         .exp_metaToIbhFsmOut = ibhMeta(), .exp_metaToStripCtrlOut = mrcEthMeta(), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_PROBE, .exp_routeMeta = ROUTE_PROBE, .exp_regIbvCountRx = 15},

        // any opcode that is not MRC control (here RC RDMA WRITE ONLY 0x0A) 
        // CURRENT BEHAVIOUR: goes to the data path
        {.name = "BTH 15 RC opcode", .opcode = 0x0A, .p_key = 0xFFFF, .dqp = 0x000005, .a = 1, .R = 0, .rtx = 0, .ts = 0, .psn = 0x0A0B04,
         .payload_len = 64,
         .exp_metaToIbhFsmOut = ibhMeta((mrcOpCode)0x0A, 0xFFFF, 0x000005, 0x0A0B04, true, true, false, false), .exp_metaToStripCtrlOut = mrcEthMeta((mrcOpCode)0x0A, false), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_WRITE, .exp_routeMeta = ROUTE_WRITE, .exp_regIbvCountRx = 16},

        // back to a request after control packets: the parser restarted cleanly at every last
        {.name = "BTH 16 WRITE ONLY", .opcode = MRC_RDMA_WRITE_ONLY, .p_key = 0xFFFF, .dqp = 0x000007, .a = 0, .R = 0, .rtx = 1, .ts = 1, .psn = 0x000002,
         .payload_len = 128,
         .exp_metaToIbhFsmOut = ibhMeta(MRC_RDMA_WRITE_ONLY, 0xFFFF, 0x000007, 0x000002, true, false, true, true), .exp_metaToStripCtrlOut = mrcEthMeta(MRC_RDMA_WRITE_ONLY, true), .exp_metaToProcCtrlOut = mrcCtrlBthMeta(), .exp_routeData = ROUTE_WRITE, .exp_routeMeta = ROUTE_WRITE, .exp_regIbvCountRx = 17},
    };

}

int runRxParseBthTest()
{
    RxProcessIbhTestBench tb;

    int failures = 0;
    const size_t testCaseCount = sizeof(bthTestCases) / sizeof(bthTestCases[0]);
    for (size_t tcIndex = 0; tcIndex < testCaseCount; ++tcIndex) {
        const BthTestCase& tc = bthTestCases[tcIndex];
        std::cout << "\n" << tc.name << "\n" << std::endl;

        std::vector<uint8_t> packet;
        // BTH
        packet = buildBthHeader(tc);

        // payload
        for (size_t i = 0; i < tc.payload_len; ++i) packet.push_back(static_cast<uint8_t>(tcIndex * 16 + i));

        std::vector<net_axis<DATA_WIDTH> > words;
        const size_t bytesPerWord = DATA_WIDTH / 8;
        for (size_t byteIndex = 0; byteIndex < packet.size(); byteIndex += bytesPerWord) {
            net_axis<DATA_WIDTH> wordToSend;
            wordToSend.data = 0;
            wordToSend.keep = 0;

            const size_t howManyBytes = std::min(bytesPerWord, packet.size() - byteIndex);
            for (size_t byte = 0; byte < howManyBytes; byte++) {
                wordToSend.data(byte * 8 + 7, byte * 8) = packet[byteIndex + byte];
                wordToSend.keep[byte] = 1;
            }
            wordToSend.last = byteIndex + bytesPerWord >= packet.size();

            words.push_back(wordToSend);
            tb.s_axis_rx_data.write(wordToSend);
        }

        for (size_t c = 0; c < words.size() + 1; ++c) tb.tickOneCycle(); // one word per call
        failures += !checkBthProcessed(tb, tc, words);
    }

    return failures;
}