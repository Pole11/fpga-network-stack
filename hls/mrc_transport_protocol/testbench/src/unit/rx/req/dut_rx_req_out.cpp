#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "mrc_transport_protocol/rx/req/rx_req_out.hpp"

// it receives:
// 1. retransmitter_2_rx_req_out   one retransmitter entry released by a transport ACK (in posted order), or flushed in error (err)
// 2. tx_req_wqe_2_rx_req_out          one work request completed in error by tx_req_wqe without being sent (rd = it was a READ)
// 3. rx_req_fsm_2_rx_req_out             a QP entered ERROR: only logged
// it outputs
// 1. m_axis_rx_ack_meta  one completion per released / flushed / not-sent work request:
//                        ackMeta(op = MRC_READ_CPL for a READ from tx_req_wqe, MRC_ACK otherwise, qpn, host,
//                                dst = laddr[51:48] and strm = laddr[53:52] when host = 1 (0 for card memory), lst, err)
// At most one completion per call, priority retransmitter_2_rx_req_out > tx_req_wqe_2_rx_req_out. rx_req_fsm_2_rx_req_out is read only in a call that produced no completion.

namespace
{
    #define RX_ACK_CPL_INSTID 11 // no static state, own instance anyway (10-19 belong to this test set)

    struct AckCplTestBench
    {
        hls::stream<retransRdInit> retransmitter_2_rx_req_out;
        hls::stream<retransRdInit> tx_req_wqe_2_rx_req_out;
        hls::stream<reqErrEvent>   rx_req_fsm_2_rx_req_out;
        hls::stream<ackMeta>       m_axis_rx_ack_meta;

        void tickOneCycle()
        {
            rx_req_out<RX_ACK_CPL_INSTID>(retransmitter_2_rx_req_out, tx_req_wqe_2_rx_req_out, rx_req_fsm_2_rx_req_out, m_axis_rx_ack_meta);
        }

        void drain()
        {
            while (!retransmitter_2_rx_req_out.empty())    retransmitter_2_rx_req_out.read();
            while (!tx_req_wqe_2_rx_req_out.empty())           tx_req_wqe_2_rx_req_out.read();
            while (!rx_req_fsm_2_rx_req_out.empty())              rx_req_fsm_2_rx_req_out.read();
            while (!m_axis_rx_ack_meta.empty()) m_axis_rx_ack_meta.read();
        }
    };

    std::string hex(uint64_t v) { std::ostringstream s; s << "0x" << std::hex << v; return s.str(); }

    // the completion the host must see for one work request (spec of the module, see header comment above)
    ackMeta expectedCpl(const retransRdInit& in, bool fromLrh)
    {
        const bool host = in.host == 1;
        const ap_uint<64> la = in.laddr;
        return ackMeta((fromLrh && in.rd) ? MRC_READ_CPL : MRC_ACK, in.qpn, in.host,
                       host ? (ap_uint<4>) la(51, 48) : (ap_uint<4>) 0, host ? (ap_uint<2>) la(53, 52) : (ap_uint<2>) 0, in.lst, in.err);
    }

    std::string diffCpl(const ackMeta& got, const ackMeta& exp)
    {
        std::string s;
        if (got.op_code != exp.op_code) s += " op " + hex(got.op_code) + " != " + hex(exp.op_code);
        if (got.qpn != exp.qpn)         s += " qpn " + hex(got.qpn) + " != " + hex(exp.qpn);
        if (got.host != exp.host)       s += " host " + hex(got.host) + " != " + hex(exp.host);
        if (got.dst != exp.dst)         s += " dst " + hex(got.dst) + " != " + hex(exp.dst);
        if (got.strm != exp.strm)       s += " strm " + hex(got.strm) + " != " + hex(exp.strm);
        if (got.lst != exp.lst)         s += " lst " + hex(got.lst) + " != " + hex(exp.lst);
        if (got.err != exp.err)         s += " err " + hex(got.err) + " != " + hex(exp.err);
        return s;
    }

    enum Src { RETRANS, LRH };

    struct CplTestCase
    {
        const char* name;
        Src      src;
        uint32_t qpn;
        uint64_t laddr;
        uint8_t  lst, host, err, rd;
        // expected completion
        unsigned exp_op;
        uint8_t  exp_dst, exp_strm;
    };

    // laddr: [53:52] strm, [51:48] dst (Coyote vaddr layout)
    const uint64_t LA_DST_A_STRM_3 = (3ull << 52) | (0xAull << 48) | 0x1234;
    const CplTestCase cplTestCases[] = {
        {.name = "CPL 01 release, host",                .src = RETRANS, .qpn = 5,      .laddr = LA_DST_A_STRM_3, .lst = 1, .host = 1, .err = 0, .rd = 0, .exp_op = MRC_ACK,      .exp_dst = 0xA, .exp_strm = 3},
        // card memory: dst / strm are not meaningful, must be 0 whatever laddr holds
        {.name = "CPL 02 release, card",                .src = RETRANS, .qpn = 5,      .laddr = LA_DST_A_STRM_3, .lst = 1, .host = 0, .err = 0, .rd = 0, .exp_op = MRC_ACK,      .exp_dst = 0,   .exp_strm = 0},
        {.name = "CPL 03 release lst 0",                .src = RETRANS, .qpn = 6,      .laddr = LA_DST_A_STRM_3, .lst = 0, .host = 1, .err = 0, .rd = 0, .exp_op = MRC_ACK,      .exp_dst = 0xA, .exp_strm = 3},
        // flushed in error by the retransmitter (QP in ERROR)
        {.name = "CPL 04 flush in error",               .src = RETRANS, .qpn = 7,      .laddr = LA_DST_A_STRM_3, .lst = 1, .host = 1, .err = 1, .rd = 0, .exp_op = MRC_ACK,      .exp_dst = 0xA, .exp_strm = 3},
        // rd is only meaningful from tx_req_wqe (MRC never sends a READ): a retransmitter entry is always MRC_ACK
        {.name = "CPL 05 retrans rd = 1 stays ACK",     .src = RETRANS, .qpn = 7,      .laddr = LA_DST_A_STRM_3, .lst = 1, .host = 1, .err = 1, .rd = 1, .exp_op = MRC_ACK,      .exp_dst = 0xA, .exp_strm = 3},
        {.name = "CPL 06 lrh write in error",           .src = LRH,     .qpn = 8,      .laddr = LA_DST_A_STRM_3, .lst = 1, .host = 1, .err = 1, .rd = 0, .exp_op = MRC_ACK,      .exp_dst = 0xA, .exp_strm = 3},
        {.name = "CPL 07 lrh READ in error",            .src = LRH,     .qpn = 8,      .laddr = LA_DST_A_STRM_3, .lst = 1, .host = 1, .err = 1, .rd = 1, .exp_op = MRC_READ_CPL, .exp_dst = 0xA, .exp_strm = 3},
        {.name = "CPL 08 lrh READ card",                .src = LRH,     .qpn = 8,      .laddr = LA_DST_A_STRM_3, .lst = 0, .host = 0, .err = 1, .rd = 1, .exp_op = MRC_READ_CPL, .exp_dst = 0,   .exp_strm = 0},
        // boundaries of the laddr fields: all ones, only the bits next to the fields, zero
        {.name = "CPL 09 laddr all ones, host",         .src = RETRANS, .qpn = 0xFFFF, .laddr = ~0ull,                                 .lst = 1, .host = 1, .err = 0, .rd = 0, .exp_op = MRC_ACK, .exp_dst = 0xF, .exp_strm = 3},
        {.name = "CPL 10 laddr all ones, card",         .src = LRH,     .qpn = 0xFFFF, .laddr = ~0ull,                                 .lst = 1, .host = 0, .err = 0, .rd = 0, .exp_op = MRC_ACK, .exp_dst = 0,   .exp_strm = 0},
        {.name = "CPL 11 bits 54 and 47 only",          .src = RETRANS, .qpn = 0,      .laddr = (1ull << 54) | (1ull << 47),           .lst = 0, .host = 1, .err = 0, .rd = 0, .exp_op = MRC_ACK, .exp_dst = 0,   .exp_strm = 0},
        {.name = "CPL 12 dst 1 strm 2",                 .src = LRH,     .qpn = 0x100,  .laddr = (2ull << 52) | (1ull << 48),           .lst = 1, .host = 1, .err = 1, .rd = 0, .exp_op = MRC_ACK, .exp_dst = 1,   .exp_strm = 2},
        {.name = "CPL 13 dst 8 strm 1",                 .src = RETRANS, .qpn = 0x8000, .laddr = (1ull << 52) | (8ull << 48) | 0xFFFF, .lst = 0, .host = 1, .err = 1, .rd = 0, .exp_op = MRC_ACK, .exp_dst = 8,   .exp_strm = 1},
    };

    bool runCplCase(AckCplTestBench& tb, const CplTestCase& tc)
    {
        bool ok = true;
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl; ok = false; };

        retransRdInit in(tc.qpn, 0x123456, tc.laddr, tc.lst, tc.host, tc.err, tc.rd);
        (tc.src == RETRANS ? tb.retransmitter_2_rx_req_out : tb.tx_req_wqe_2_rx_req_out).write(in);
        tb.tickOneCycle();

        if (!tb.retransmitter_2_rx_req_out.empty() || !tb.tx_req_wqe_2_rx_req_out.empty()) fail("input not consumed");
        if (tb.m_axis_rx_ack_meta.size() != 1) fail("completions " + std::to_string(tb.m_axis_rx_ack_meta.size()) + " != 1");
        if (!tb.m_axis_rx_ack_meta.empty()) {
            const ackMeta exp(( mrcOpCode) tc.exp_op, tc.qpn, tc.host, tc.exp_dst, tc.exp_strm, tc.lst, tc.err);
            const std::string d = diffCpl(tb.m_axis_rx_ack_meta.read(), exp);
            if (!d.empty()) fail("completion:" + d);
        }
        tb.tickOneCycle();
        if (!tb.m_axis_rx_ack_meta.empty()) fail("completion on an idle call");
        tb.drain();
        return ok;
    }

    // rx_req_fsm_2_rx_req_out alone: consumed, no completion (the work requests complete in error through retransmitter / tx_req_wqe)
    bool runErrOnly(AckCplTestBench& tb)
    {
        bool ok = true;
        const char* name = "CPL E01 rx_req_fsm_2_rx_req_out alone";
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };
        for (int t = 0; t <= 5; ++t) tb.rx_req_fsm_2_rx_req_out.write(reqErrEvent(t, 0x100, 0x19, (reqErrType) t));
        for (int t = 0; t <= 5; ++t) {
            tb.tickOneCycle();
            if (tb.rx_req_fsm_2_rx_req_out.size() != (size_t) (5 - t)) fail("call " + std::to_string(t) + " did not consume exactly one rx_req_fsm_2_rx_req_out");
        }
        if (!tb.m_axis_rx_ack_meta.empty()) fail("completion from an rx_req_fsm_2_rx_req_out");
        tb.drain();
        return ok;
    }

    // all three inputs non-empty in the same call: exactly one completion per call, retrans first, then lrh, rx_req_fsm_2_rx_req_out last
    bool runAllPending(AckCplTestBench& tb)
    {
        bool ok = true;
        const char* name = "CPL C01 all three inputs pending";
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

        retransRdInit r1(1, 1, 0, 1, 0), r2(2, 2, 0, 0, 0);
        retransRdInit l1(3, 3, 0, 1, 0, 1, 1);
        tb.retransmitter_2_rx_req_out.write(r1); tb.retransmitter_2_rx_req_out.write(r2);
        tb.tx_req_wqe_2_rx_req_out.write(l1);
        tb.rx_req_fsm_2_rx_req_out.write(reqErrEvent(9, 0, 0, REQ_ERR_TIMEOUT));

        // call 1, 2: retrans; call 3: lrh; call 4: rx_req_fsm_2_rx_req_out (no completion)
        const size_t expRet[] = {1, 0, 0, 0}, expLrh[] = {1, 1, 0, 0}, expErr[] = {1, 1, 1, 0}, expCpl[] = {1, 1, 1, 0};
        const retransRdInit* expIn[] = {&r1, &r2, &l1};
        for (int c = 0; c < 4; ++c) {
            tb.tickOneCycle();
            const std::string call = "call " + std::to_string(c + 1) + ": ";
            if (tb.retransmitter_2_rx_req_out.size() != expRet[c]) fail(call + "retransmitter_2_rx_req_out " + std::to_string(tb.retransmitter_2_rx_req_out.size()) + " != " + std::to_string(expRet[c]));
            if (tb.tx_req_wqe_2_rx_req_out.size() != expLrh[c])        fail(call + "tx_req_wqe_2_rx_req_out " + std::to_string(tb.tx_req_wqe_2_rx_req_out.size()) + " != " + std::to_string(expLrh[c]));
            if (tb.rx_req_fsm_2_rx_req_out.size() != expErr[c])           fail(call + "rx_req_fsm_2_rx_req_out " + std::to_string(tb.rx_req_fsm_2_rx_req_out.size()) + " != " + std::to_string(expErr[c]));
            if (tb.m_axis_rx_ack_meta.size() != expCpl[c]) fail(call + "completions " + std::to_string(tb.m_axis_rx_ack_meta.size()) + " != " + std::to_string(expCpl[c]));
            if (c < 3 && !tb.m_axis_rx_ack_meta.empty()) {
                const std::string d = diffCpl(tb.m_axis_rx_ack_meta.read(), expectedCpl(*expIn[c], c == 2));
                if (!d.empty()) fail(call + d);
            }
            while (!tb.m_axis_rx_ack_meta.empty()) tb.m_axis_rx_ack_meta.read();
        }
        tb.drain();
        return ok;
    }

    // long burst with inputs written while the module runs (several of them non-empty in most calls), many QPs interleaved:
    // every call consumes exactly one item, the one the priority says, completions follow, per input, the input order,
    // with their own qpn and fields, and nothing is lost
    bool runBurst(AckCplTestBench& tb)
    {
        bool ok = true;
        const char* name = "CPL B01 long mixed burst";
        auto fail = [&](const std::string& msg) { if (ok) std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

        uint32_t lfsr = 0x1234567u;
        auto rnd = [&]() { lfsr ^= lfsr << 13; lfsr ^= lfsr >> 17; lfsr ^= lfsr << 5; return lfsr; };
        auto mk = [&](uint32_t i) {
            const uint32_t r = rnd();
            return retransRdInit((r % 16 == 0) ? (r >> 8) & 0xFFFF : r % 12, i, ((uint64_t) rnd() << 32) | rnd(), (r >> 4) & 1, (r >> 5) & 1, (r >> 6) & 1, (r >> 7) & 1);
        };

        std::vector<ackMeta> expected;      // completions in the order the module must emit them
        size_t produced = 0, served[3] = {0, 0, 0};
        uint32_t id = 0;
        const int CALLS = 6000;
        for (int c = 0; c < CALLS; ++c) {
            // bursty arrivals: retrans often, lrh less, rx_req_fsm_2_rx_req_out rarely; sometimes nothing for a while
            const uint32_t r = rnd();
            const bool quiet = (c / 200) % 5 == 4;
            if (!quiet && r % 3 == 0)  tb.retransmitter_2_rx_req_out.write(mk(id++));
            if (!quiet && r % 5 == 0)  tb.tx_req_wqe_2_rx_req_out.write(mk(id++));
            if (!quiet && r % 11 == 0) tb.rx_req_fsm_2_rx_req_out.write(reqErrEvent(r & 0xFF, id++, 0, REQ_ERR_REMOTE_OP));

            const size_t nR = tb.retransmitter_2_rx_req_out.size(), nL = tb.tx_req_wqe_2_rx_req_out.size(), nE = tb.rx_req_fsm_2_rx_req_out.size();
            retransRdInit headR, headL;
            if (nR) { headR = tb.retransmitter_2_rx_req_out.read(); tb.retransmitter_2_rx_req_out.write(headR); for (size_t k = 1; k < nR; ++k) tb.retransmitter_2_rx_req_out.write(tb.retransmitter_2_rx_req_out.read()); }
            if (nL) { headL = tb.tx_req_wqe_2_rx_req_out.read();        tb.tx_req_wqe_2_rx_req_out.write(headL);        for (size_t k = 1; k < nL; ++k) tb.tx_req_wqe_2_rx_req_out.write(tb.tx_req_wqe_2_rx_req_out.read()); }

            tb.tickOneCycle();

            const size_t dR = nR - tb.retransmitter_2_rx_req_out.size(), dL = nL - tb.tx_req_wqe_2_rx_req_out.size(), dE = nE - tb.rx_req_fsm_2_rx_req_out.size();
            const std::string call = "call " + std::to_string(c) + ": ";
            // the one the priority picks
            const size_t expR = nR ? 1 : 0, expL = (!nR && nL) ? 1 : 0, expE = (!nR && !nL && nE) ? 1 : 0;
            if (dR != expR || dL != expL || dE != expE)
                fail(call + "consumed retrans " + std::to_string(dR) + " lrh " + std::to_string(dL) + " err " + std::to_string(dE) +
                     ", expected " + std::to_string(expR) + " " + std::to_string(expL) + " " + std::to_string(expE));
            if (expR) expected.push_back(expectedCpl(headR, false));
            if (expL) expected.push_back(expectedCpl(headL, true));
            served[0] += dR; served[1] += dL; served[2] += dE;

            const size_t cpl = tb.m_axis_rx_ack_meta.size();
            if (cpl != expR + expL) fail(call + "completions " + std::to_string(cpl) + " != " + std::to_string(expR + expL));
            while (!tb.m_axis_rx_ack_meta.empty()) {
                const ackMeta got = tb.m_axis_rx_ack_meta.read();
                if (produced < expected.size()) {
                    const std::string d = diffCpl(got, expected[produced]);
                    if (!d.empty()) fail(call + "completion #" + std::to_string(produced) + d);
                }
                ++produced;
            }
        }
        // drain what is left: it must all come out
        for (int c = 0; c < 10000 && (!tb.retransmitter_2_rx_req_out.empty() || !tb.tx_req_wqe_2_rx_req_out.empty() || !tb.rx_req_fsm_2_rx_req_out.empty()); ++c) {
            const bool r = !tb.retransmitter_2_rx_req_out.empty(), l = !r && !tb.tx_req_wqe_2_rx_req_out.empty();
            retransRdInit head;
            if (r) { head = tb.retransmitter_2_rx_req_out.read(); }
            else if (l) { head = tb.tx_req_wqe_2_rx_req_out.read(); }
            // put the head back in front
            if (r) { std::vector<retransRdInit> rest; while (!tb.retransmitter_2_rx_req_out.empty()) rest.push_back(tb.retransmitter_2_rx_req_out.read());
                     tb.retransmitter_2_rx_req_out.write(head); for (auto& x : rest) tb.retransmitter_2_rx_req_out.write(x); expected.push_back(expectedCpl(head, false)); }
            if (l) { std::vector<retransRdInit> rest; while (!tb.tx_req_wqe_2_rx_req_out.empty()) rest.push_back(tb.tx_req_wqe_2_rx_req_out.read());
                     tb.tx_req_wqe_2_rx_req_out.write(head); for (auto& x : rest) tb.tx_req_wqe_2_rx_req_out.write(x); expected.push_back(expectedCpl(head, true)); }
            tb.tickOneCycle();
            while (!tb.m_axis_rx_ack_meta.empty()) {
                const ackMeta got = tb.m_axis_rx_ack_meta.read();
                if (produced < expected.size()) {
                    const std::string d = diffCpl(got, expected[produced]);
                    if (!d.empty()) fail("drain: completion #" + std::to_string(produced) + d);
                }
                ++produced;
            }
        }
        if (produced != expected.size()) fail("completions " + std::to_string(produced) + " != " + std::to_string(expected.size()));
        if (!tb.retransmitter_2_rx_req_out.empty() || !tb.tx_req_wqe_2_rx_req_out.empty() || !tb.rx_req_fsm_2_rx_req_out.empty()) fail("inputs left after the drain");
        if (served[1] == 0 || served[2] == 0) fail("burst never served lrh / rx_req_fsm_2_rx_req_out: not exercised");
        tb.drain();
        return ok;
    }
} // namespace

int runRxReqOutTest()
{
    AckCplTestBench tb;
    int failures = 0;

    for (int i = 0; i < 8; ++i) tb.tickOneCycle();
    if (!tb.m_axis_rx_ack_meta.empty()) { std::cerr << "[FAIL CPL I01 idle] completion without input" << std::endl; ++failures; tb.drain(); }

    for (size_t i = 0; i < sizeof(cplTestCases) / sizeof(cplTestCases[0]); ++i) {
        std::cout << "\n" << cplTestCases[i].name << "\n" << std::endl;
        failures += !runCplCase(tb, cplTestCases[i]);
    }
    failures += !runErrOnly(tb);
    failures += !runAllPending(tb);
    failures += !runBurst(tb);

    return failures;
}
