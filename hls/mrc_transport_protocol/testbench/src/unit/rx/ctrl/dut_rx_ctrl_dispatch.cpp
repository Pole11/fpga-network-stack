#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "mrc_transport_protocol/rx/ctrl/rx_ctrl_dispatch.hpp"

// it receives:
// 1. rx_ctrl_parse_2_rx_ctrl_dispatch     one parsed control packet (rx_ctrl_parse): BTH fields, UDP/IP source, lengthOk, raw extension header
// it outputs
// 1. rx_ctrl_dispatch_2_rx_req_fsm     ACK (0xD1), SACK (0xDC), NACK (0xDD): the meta itself, unchanged, for rx_req_fsm (requestor side)
// 2. rx_ctrl_dispatch_2_rx_rsp_check   PROBE request (0xDE, 6.5.1): probeEvent(dest_qp, PETH.probe_id, entropy = UDP source port,
//               PETH.tx_timestamp when ftype says it carries one, 0 otherwise) for rx_rsp_check (responder side)
// EP_REQ / EP_RSP are only logged today (TODO in the DUT), any other opcode is not a control packet: no output.
// lengthOk = false (UDP length too small for the header of the opcode): dropped, no output whatever the opcode.
// One rx_ctrl_parse_2_rx_ctrl_dispatch per call, never more, never less when rx_ctrl_parse_2_rx_ctrl_dispatch is not empty (II=1, it must never backpressure RX).

namespace
{
    #define RX_CTRL_FSM_INSTID 10 // no static state, own instance anyway (10-19 belong to this test set)

    enum Route { NONE, REQ, PROBE };

    struct CtrlFsmTestBench
    {
        hls::stream<mrcCtrlMeta<DATA_WIDTH> > rx_ctrl_parse_2_rx_ctrl_dispatch;
        hls::stream<mrcCtrlMeta<DATA_WIDTH> > rx_ctrl_dispatch_2_rx_req_fsm;
        hls::stream<probeEvent>               rx_ctrl_dispatch_2_rx_rsp_check;

        void tickOneCycle()
        {
            rx_ctrl_dispatch<DATA_WIDTH, RX_CTRL_FSM_INSTID>(rx_ctrl_parse_2_rx_ctrl_dispatch, rx_ctrl_dispatch_2_rx_req_fsm, rx_ctrl_dispatch_2_rx_rsp_check);
        }

        void drain()
        {
            while (!rx_ctrl_parse_2_rx_ctrl_dispatch.empty())   rx_ctrl_parse_2_rx_ctrl_dispatch.read();
            while (!rx_ctrl_dispatch_2_rx_req_fsm.empty())   rx_ctrl_dispatch_2_rx_req_fsm.read();
            while (!rx_ctrl_dispatch_2_rx_rsp_check.empty()) rx_ctrl_dispatch_2_rx_rsp_check.read();
        }
    };

    std::string hex(uint64_t v) { std::ostringstream s; s << "0x" << std::hex << v; return s.str(); }

    // where a control packet should go, from the opcode alone (Table 7-6 and the DUT header comment)
    Route expectedRoute(unsigned op, bool lengthOk)
    {
        if (!lengthOk) return NONE;
        if (op == MRC_ACK || op == MRC_SACK || op == MRC_NACK) return REQ;
        if (op == MRC_PROBE_REQ) return PROBE;
        return NONE;
    }

    // a meta with every field set to something recognisable, so that a field lost or rewritten on the way shows up
    mrcCtrlMeta<DATA_WIDTH> buildMeta(unsigned op, uint32_t qpn, uint32_t psn, bool lengthOk, uint32_t seed)
    {
        mrcCtrlMeta<DATA_WIDTH> m;
        m.op_code       = (mrcOpCode) op;
        m.partition_key = 0xFFFF ^ (seed & 0xFFFF);
        m.dest_qp       = qpn;
        m.psn           = psn;
        m.ackReq        = seed & 1;
        m.rtx           = (seed >> 1) & 1;
        m.udpLength     = 8 + 12 + 36 + 4 + (seed & 0xFF);
        m.srcAddress    = 0;
        m.srcAddress(127, 96) = 0xFE800000 + seed;
        m.srcAddress(31, 0)   = 0x0A000000 + seed;
        m.srcPort       = (uint16_t) (0xC000 + seed * 7);
        m.lengthOk      = lengthOk;
        m.raw           = 0;
        for (int b = 0; b < (int) (MRC_CTRL_HDR_SIZE / 8); ++b)
            mrcSet8(m.raw, b, (ap_uint<8>) ((seed * 31 + b * 17) & 0xFF));
        return m;
    }

    // PETH (Table 7-18): probe_id bytes 4-5, tx_timestamp bytes 12-13, byte 15 = ...ftype[3:0]
    void setPeth(mrcCtrlMeta<DATA_WIDTH>& m, uint16_t probeId, uint16_t ts, uint8_t byte15)
    {
        mrcSet16(m.raw, 4, (ap_uint<16>) probeId);
        mrcSet16(m.raw, 12, (ap_uint<16>) ts);
        mrcSet8(m.raw, 15, (ap_uint<8>) byte15);
    }

    bool sameMeta(const mrcCtrlMeta<DATA_WIDTH>& a, const mrcCtrlMeta<DATA_WIDTH>& b)
    {
        return a.op_code == b.op_code && a.partition_key == b.partition_key && a.dest_qp == b.dest_qp && a.psn == b.psn &&
               a.ackReq == b.ackReq && a.rtx == b.rtx && a.udpLength == b.udpLength && a.srcAddress == b.srcAddress &&
               a.srcPort == b.srcPort && a.lengthOk == b.lengthOk && a.raw == b.raw;
    }

    struct ProbeTestCase
    {
        const char* name;
        uint32_t qpn;       // 24 bits: rx_rsp_check checks it against MAX_QPS, this module must not truncate it
        uint16_t probeId;
        uint16_t srcPort;
        uint16_t ts;        // PETH.tx_timestamp on the wire
        uint8_t  byte15;    // PETH byte 15: ftype in [3:0], other bits are other fields
        uint16_t exp_ts;    // tx_timestamp in the probeEvent
    };

    const ProbeTestCase probeTestCases[] = {
        // ftype = 1 (MRC_FTYPE_TS): the timestamp is carried and must be reflected
        {.name = "CTRL P01 probe with timestamp",            .qpn = 5,        .probeId = 0x1234, .srcPort = 0xC001, .ts = 0xBEEF, .byte15 = 0x01, .exp_ts = 0xBEEF},
        // ftype = 0: tx_timestamp holds garbage that must not leak into the event
        {.name = "CTRL P02 probe without timestamp",         .qpn = 5,        .probeId = 0x1234, .srcPort = 0xC001, .ts = 0xBEEF, .byte15 = 0x00, .exp_ts = 0},
        // ftype only in [3:0]: upper bits of byte 15 set must not change the decision
        {.name = "CTRL P03 ftype 1, upper bits of byte 15",  .qpn = 7,        .probeId = 0x0001, .srcPort = 0x0001, .ts = 0x0102, .byte15 = 0xF1, .exp_ts = 0x0102},
        {.name = "CTRL P04 ftype 0, upper bits of byte 15",  .qpn = 7,        .probeId = 0x0001, .srcPort = 0x0001, .ts = 0x0102, .byte15 = 0x10, .exp_ts = 0},
        // other ftype values are not "timestamp carried"
        {.name = "CTRL P05 ftype 2",                         .qpn = 9,        .probeId = 0xFFFF, .srcPort = 0xFFFF, .ts = 0xFFFF, .byte15 = 0x02, .exp_ts = 0},
        {.name = "CTRL P06 ftype 0xF",                       .qpn = 9,        .probeId = 0xFFFF, .srcPort = 0xFFFF, .ts = 0xFFFF, .byte15 = 0x0F, .exp_ts = 0},
        // zero / max values, dest_qp above 16 bits and >= MAX_QPS passed through untouched (validated by rx_rsp_check)
        {.name = "CTRL P07 all zero",                        .qpn = 0,        .probeId = 0,      .srcPort = 0,      .ts = 0,      .byte15 = 0x01, .exp_ts = 0},
        {.name = "CTRL P08 dest_qp 0xFFFFFF",                .qpn = 0xFFFFFF, .probeId = 0xFFFF, .srcPort = 0xFFFF, .ts = 0xFFFF, .byte15 = 0x01, .exp_ts = 0xFFFF},
        {.name = "CTRL P09 dest_qp 0x010005 (16-bit alias)", .qpn = 0x010005, .probeId = 0xA5A5, .srcPort = 0x5A5A, .ts = 0x1111, .byte15 = 0x01, .exp_ts = 0x1111},
        {.name = "CTRL P10 dest_qp MAX_QPS",                 .qpn = MAX_QPS,  .probeId = 0x0002, .srcPort = 0x1000, .ts = 0x2222, .byte15 = 0x01, .exp_ts = 0x2222},
    };

    bool runProbeCase(CtrlFsmTestBench& tb, const ProbeTestCase& tc)
    {
        bool ok = true;
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl; ok = false; };

        mrcCtrlMeta<DATA_WIDTH> m = buildMeta(MRC_PROBE_REQ, tc.qpn, 0x123456, true, tc.probeId);
        m.srcPort = tc.srcPort;
        setPeth(m, tc.probeId, tc.ts, tc.byte15);
        tb.rx_ctrl_parse_2_rx_ctrl_dispatch.write(m);
        tb.tickOneCycle();

        if (!tb.rx_ctrl_parse_2_rx_ctrl_dispatch.empty()) fail("meta not consumed");
        if (tb.rx_ctrl_dispatch_2_rx_rsp_check.size() != 1) fail("probe events " + std::to_string(tb.rx_ctrl_dispatch_2_rx_rsp_check.size()) + " != 1");
        if (!tb.rx_ctrl_dispatch_2_rx_rsp_check.empty()) {
            probeEvent e = tb.rx_ctrl_dispatch_2_rx_rsp_check.read();
            if (e.qpn != tc.qpn)            fail("qpn " + hex(e.qpn) + " != " + hex(tc.qpn));
            if (e.probeId != tc.probeId)    fail("probe_id " + hex(e.probeId) + " != " + hex(tc.probeId));
            // 7.5.2.1: entropy = UDP source port (flow label in [31:16] is a TODO, so [31:16] = 0 today)
            if (e.entropy != tc.srcPort)    fail("entropy " + hex(e.entropy) + " != srcPort " + hex(tc.srcPort));
            if (e.txTimestamp != tc.exp_ts) fail("tx_timestamp " + hex(e.txTimestamp) + " != " + hex(tc.exp_ts));
        }
        if (!tb.rx_ctrl_dispatch_2_rx_req_fsm.empty()) fail("probe also sent to rx_ctrl_dispatch_2_rx_req_fsm");
        tb.drain();
        return ok;
    }

    // every opcode value 0x00..0xFF, with lengthOk true and false, one at a time: routed to the right output exactly once,
    // unchanged, or dropped
    int runEveryOpcode(CtrlFsmTestBench& tb)
    {
        int failures = 0;
        for (int lenOk = 1; lenOk >= 0; --lenOk) {
            for (unsigned op = 0; op < 256; ++op) {
                bool ok = true;
                std::string name = std::string("CTRL O opcode ") + hex(op) + (lenOk ? " lengthOk" : " short");
                auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

                mrcCtrlMeta<DATA_WIDTH> m = buildMeta(op, 0x000100 + op, 0xABC000 + op, lenOk, op);
                setPeth(m, (uint16_t) (0x4000 + op), (uint16_t) (0x8000 + op), 0x01);
                tb.rx_ctrl_parse_2_rx_ctrl_dispatch.write(m);
                tb.tickOneCycle();

                const Route r = expectedRoute(op, lenOk);
                if (!tb.rx_ctrl_parse_2_rx_ctrl_dispatch.empty()) fail("meta not consumed in one call");
                if (tb.rx_ctrl_dispatch_2_rx_req_fsm.size()   != (r == REQ ? 1u : 0u))   fail("rx_ctrl_dispatch_2_rx_req_fsm "   + std::to_string(tb.rx_ctrl_dispatch_2_rx_req_fsm.size()));
                if (tb.rx_ctrl_dispatch_2_rx_rsp_check.size() != (r == PROBE ? 1u : 0u)) fail("rx_ctrl_dispatch_2_rx_rsp_check " + std::to_string(tb.rx_ctrl_dispatch_2_rx_rsp_check.size()));
                if (r == REQ && !tb.rx_ctrl_dispatch_2_rx_req_fsm.empty() && !sameMeta(tb.rx_ctrl_dispatch_2_rx_req_fsm.read(), m)) fail("meta on rx_ctrl_dispatch_2_rx_req_fsm differs from the input");
                if (r == PROBE && !tb.rx_ctrl_dispatch_2_rx_rsp_check.empty()) {
                    probeEvent e = tb.rx_ctrl_dispatch_2_rx_rsp_check.read();
                    if (e.qpn != m.dest_qp || e.probeId != (0x4000 + op) || e.entropy != m.srcPort || e.txTimestamp != (0x8000 + op))
                        fail("probe event fields");
                }
                // nothing more on a second call: no output is produced twice or late
                tb.tickOneCycle();
                if (!tb.rx_ctrl_dispatch_2_rx_req_fsm.empty() || !tb.rx_ctrl_dispatch_2_rx_rsp_check.empty()) fail("output on an idle call");
                tb.drain();
                failures += !ok;
            }
        }
        return failures;
    }

    // a short PROBE (lengthOk = false) never reaches rx_rsp_check, even with a valid PETH
    bool runShortProbeAndShortAck(CtrlFsmTestBench& tb)
    {
        bool ok = true;
        const char* name = "CTRL S01 short probe / ACK / SACK / NACK between good ones";
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

        // good ACK, short SACK, good PROBE, short PROBE, short NACK, good NACK: only the 3 good ones come out, in order
        mrcCtrlMeta<DATA_WIDTH> in[6] = {
            buildMeta(MRC_ACK, 1, 10, true, 1),  buildMeta(MRC_SACK, 1, 11, false, 2), buildMeta(MRC_PROBE_REQ, 2, 0, true, 3),
            buildMeta(MRC_PROBE_REQ, 2, 0, false, 4), buildMeta(MRC_NACK, 1, 12, false, 5), buildMeta(MRC_NACK, 3, 13, true, 6)};
        for (int i = 0; i < 6; ++i) tb.rx_ctrl_parse_2_rx_ctrl_dispatch.write(in[i]);
        for (int i = 0; i < 6; ++i) {
            tb.tickOneCycle();
            if (tb.rx_ctrl_parse_2_rx_ctrl_dispatch.size() != (size_t) (5 - i)) fail("call " + std::to_string(i) + " consumed " + std::to_string(6 - i - tb.rx_ctrl_parse_2_rx_ctrl_dispatch.size()) + " metas");
        }
        if (tb.rx_ctrl_dispatch_2_rx_req_fsm.size() != 2)   fail("rx_ctrl_dispatch_2_rx_req_fsm " + std::to_string(tb.rx_ctrl_dispatch_2_rx_req_fsm.size()) + " != 2");
        if (tb.rx_ctrl_dispatch_2_rx_rsp_check.size() != 1) fail("rx_ctrl_dispatch_2_rx_rsp_check " + std::to_string(tb.rx_ctrl_dispatch_2_rx_rsp_check.size()) + " != 1");
        if (tb.rx_ctrl_dispatch_2_rx_req_fsm.size() == 2) {
            if (!sameMeta(tb.rx_ctrl_dispatch_2_rx_req_fsm.read(), in[0])) fail("first rx_ctrl_dispatch_2_rx_req_fsm is not the ACK");
            if (!sameMeta(tb.rx_ctrl_dispatch_2_rx_req_fsm.read(), in[5])) fail("second rx_ctrl_dispatch_2_rx_req_fsm is not the good NACK");
        }
        if (tb.rx_ctrl_dispatch_2_rx_rsp_check.size() == 1 && tb.rx_ctrl_dispatch_2_rx_rsp_check.read().qpn != 2) fail("probe of the wrong packet");
        tb.drain();
        return ok;
    }

    // long back-to-back burst of mixed opcodes, QPs and lengthOk: exactly one meta consumed per call,
    // per-output order preserved, nothing lost or duplicated
    bool runBurst(CtrlFsmTestBench& tb)
    {
        bool ok = true;
        const char* name = "CTRL B01 back-to-back burst of 2000 mixed metas";
        auto fail = [&](const std::string& msg) { if (ok) std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

        const unsigned ops[] = {MRC_ACK, MRC_SACK, MRC_NACK, MRC_PROBE_REQ, MRC_EP_REQ, MRC_EP_RSP, MRC_RDMA_WRITE_ONLY, 0x00, 0xFF, MRC_READ_CPL};
        const int N = 2000;
        std::vector<mrcCtrlMeta<DATA_WIDTH> > expReq;
        std::vector<probeEvent> expProbe;
        uint32_t lfsr = 0xACE1u;
        auto rnd = [&]() { lfsr ^= lfsr << 13; lfsr ^= lfsr >> 17; lfsr ^= lfsr << 5; return lfsr; };

        for (int i = 0; i < N; ++i) {
            const uint32_t r = rnd();
            const unsigned op = ops[r % 10];
            const bool lenOk = (r >> 8) % 8 != 0;                     // 1 in 8 short
            const uint32_t qpn = ((r >> 12) % 4 == 0) ? (r >> 4) & 0xFFFFFF : (r >> 12) % 8;
            mrcCtrlMeta<DATA_WIDTH> m = buildMeta(op, qpn, i, lenOk, i);
            const uint16_t ts = (uint16_t) (i * 3);
            setPeth(m, (uint16_t) i, ts, (r >> 20) & 1 ? 0x01 : 0x00);
            tb.rx_ctrl_parse_2_rx_ctrl_dispatch.write(m);
            const Route route = expectedRoute(op, lenOk);
            if (route == REQ) expReq.push_back(m);
            if (route == PROBE) expProbe.push_back(probeEvent(qpn, (uint16_t) i, m.srcPort, (r >> 20) & 1 ? ts : 0));
        }

        for (int i = 0; i < N; ++i) {
            tb.tickOneCycle();
            if (tb.rx_ctrl_parse_2_rx_ctrl_dispatch.size() != (size_t) (N - 1 - i)) fail("call " + std::to_string(i) + ": rx_ctrl_parse_2_rx_ctrl_dispatch " + std::to_string(tb.rx_ctrl_parse_2_rx_ctrl_dispatch.size()) + " != " + std::to_string(N - 1 - i));
        }
        if (tb.rx_ctrl_dispatch_2_rx_req_fsm.size() != expReq.size())     fail("rx_ctrl_dispatch_2_rx_req_fsm " + std::to_string(tb.rx_ctrl_dispatch_2_rx_req_fsm.size()) + " != " + std::to_string(expReq.size()));
        if (tb.rx_ctrl_dispatch_2_rx_rsp_check.size() != expProbe.size()) fail("rx_ctrl_dispatch_2_rx_rsp_check " + std::to_string(tb.rx_ctrl_dispatch_2_rx_rsp_check.size()) + " != " + std::to_string(expProbe.size()));
        for (size_t i = 0; i < expReq.size() && !tb.rx_ctrl_dispatch_2_rx_req_fsm.empty(); ++i)
            if (!sameMeta(tb.rx_ctrl_dispatch_2_rx_req_fsm.read(), expReq[i])) fail("rx_ctrl_dispatch_2_rx_req_fsm #" + std::to_string(i) + " out of order or changed");
        for (size_t i = 0; i < expProbe.size() && !tb.rx_ctrl_dispatch_2_rx_rsp_check.empty(); ++i) {
            probeEvent e = tb.rx_ctrl_dispatch_2_rx_rsp_check.read();
            if (e.qpn != expProbe[i].qpn || e.probeId != expProbe[i].probeId || e.entropy != expProbe[i].entropy || e.txTimestamp != expProbe[i].txTimestamp)
                fail("rx_ctrl_dispatch_2_rx_rsp_check #" + std::to_string(i) + " out of order or changed");
        }
        if (expReq.size() < 400 || expProbe.size() < 100) fail("burst does not exercise both outputs enough");
        tb.drain();
        return ok;
    }

    // an empty rx_ctrl_parse_2_rx_ctrl_dispatch produces nothing, ever
    bool runIdle(CtrlFsmTestBench& tb)
    {
        for (int i = 0; i < 16; ++i) tb.tickOneCycle();
        if (!tb.rx_ctrl_dispatch_2_rx_req_fsm.empty() || !tb.rx_ctrl_dispatch_2_rx_rsp_check.empty()) {
            std::cerr << "[FAIL CTRL I01 idle] output without input" << std::endl;
            tb.drain();
            return false;
        }
        return true;
    }
} // namespace

int runRxCtrlDispatchTest()
{
    CtrlFsmTestBench tb;
    int failures = 0;

    failures += !runIdle(tb);
    for (size_t i = 0; i < sizeof(probeTestCases) / sizeof(probeTestCases[0]); ++i) {
        std::cout << "\n" << probeTestCases[i].name << "\n" << std::endl;
        failures += !runProbeCase(tb, probeTestCases[i]);
    }
    failures += runEveryOpcode(tb);
    failures += !runShortProbeAndShortAck(tb);
    failures += !runBurst(tb);
    failures += !runIdle(tb);

    return failures;
}
