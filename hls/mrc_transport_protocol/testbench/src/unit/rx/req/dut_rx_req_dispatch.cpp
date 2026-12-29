#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "mrc_transport_protocol/rx/req/rx_req_dispatch.hpp"

// it receives:
// 1. rx_req_parse_2_rx_req_dispatch     one parsed control packet (rx_req_parse): BTH fields, UDP/IP source, lengthOk, raw extension header
// it outputs
// 1. rx_req_dispatch_2_rx_req_fsm     ACK (0xD1), SACK (0xDC), NACK (0xDD): the meta itself, unchanged, for rx_req_fsm (requestor side)
// EP_REQ / EP_RSP are only logged today (TODO in the DUT), any other opcode never gets here (PROBEs go to rx_rsp_parse_probe): no output.
// lengthOk = false (UDP length too small for the header of the opcode): dropped, no output whatever the opcode.
// One rx_req_parse_2_rx_req_dispatch per call, never more, never less when rx_req_parse_2_rx_req_dispatch is not empty (II=1, it must never backpressure RX).

namespace
{
    #define RX_CTRL_FSM_INSTID 10 // no static state, own instance anyway (10-19 belong to this test set)

    enum Route { NONE, REQ };

    struct CtrlFsmTestBench
    {
        hls::stream<mrcCtrlMeta<DATA_WIDTH> > rx_req_parse_2_rx_req_dispatch;
        hls::stream<mrcCtrlMeta<DATA_WIDTH> > rx_req_dispatch_2_rx_req_fsm;

        void tickOneCycle()
        {
            rx_req_dispatch<DATA_WIDTH, RX_CTRL_FSM_INSTID>(rx_req_parse_2_rx_req_dispatch, rx_req_dispatch_2_rx_req_fsm);
        }

        void drain()
        {
            while (!rx_req_parse_2_rx_req_dispatch.empty())   rx_req_parse_2_rx_req_dispatch.read();
            while (!rx_req_dispatch_2_rx_req_fsm.empty())   rx_req_dispatch_2_rx_req_fsm.read();
        }
    };

    std::string hex(uint64_t v) { std::ostringstream s; s << "0x" << std::hex << v; return s.str(); }

    // where a control packet should go, from the opcode alone (Table 7-6 and the DUT header comment)
    Route expectedRoute(unsigned op, bool lengthOk)
    {
        if (!lengthOk) return NONE;
        if (op == MRC_ACK || op == MRC_SACK || op == MRC_NACK) return REQ;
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

    bool sameMeta(const mrcCtrlMeta<DATA_WIDTH>& a, const mrcCtrlMeta<DATA_WIDTH>& b)
    {
        return a.op_code == b.op_code && a.partition_key == b.partition_key && a.dest_qp == b.dest_qp && a.psn == b.psn &&
               a.ackReq == b.ackReq && a.rtx == b.rtx && a.udpLength == b.udpLength && a.srcAddress == b.srcAddress &&
               a.srcPort == b.srcPort && a.lengthOk == b.lengthOk && a.raw == b.raw;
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
                tb.rx_req_parse_2_rx_req_dispatch.write(m);
                tb.tickOneCycle();

                const Route r = expectedRoute(op, lenOk);
                if (!tb.rx_req_parse_2_rx_req_dispatch.empty()) fail("meta not consumed in one call");
                if (tb.rx_req_dispatch_2_rx_req_fsm.size()   != (r == REQ ? 1u : 0u))   fail("rx_req_dispatch_2_rx_req_fsm "   + std::to_string(tb.rx_req_dispatch_2_rx_req_fsm.size()));
                if (r == REQ && !tb.rx_req_dispatch_2_rx_req_fsm.empty() && !sameMeta(tb.rx_req_dispatch_2_rx_req_fsm.read(), m)) fail("meta on rx_req_dispatch_2_rx_req_fsm differs from the input");
                // nothing more on a second call: no output is produced twice or late
                tb.tickOneCycle();
                if (!tb.rx_req_dispatch_2_rx_req_fsm.empty()) fail("output on an idle call");
                tb.drain();
                failures += !ok;
            }
        }
        return failures;
    }

    // a short packet (lengthOk = false) never reaches rx_req_fsm
    bool runShortPackets(CtrlFsmTestBench& tb)
    {
        bool ok = true;
        const char* name = "CTRL S01 short ACK / SACK / NACK between good ones";
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

        // good ACK, short SACK, good SACK, short ACK, short NACK, good NACK: only the 3 good ones come out, in order
        mrcCtrlMeta<DATA_WIDTH> in[6] = {
            buildMeta(MRC_ACK, 1, 10, true, 1),  buildMeta(MRC_SACK, 1, 11, false, 2), buildMeta(MRC_SACK, 2, 0, true, 3),
            buildMeta(MRC_ACK, 2, 0, false, 4), buildMeta(MRC_NACK, 1, 12, false, 5), buildMeta(MRC_NACK, 3, 13, true, 6)};
        for (int i = 0; i < 6; ++i) tb.rx_req_parse_2_rx_req_dispatch.write(in[i]);
        for (int i = 0; i < 6; ++i) {
            tb.tickOneCycle();
            if (tb.rx_req_parse_2_rx_req_dispatch.size() != (size_t) (5 - i)) fail("call " + std::to_string(i) + " consumed " + std::to_string(6 - i - tb.rx_req_parse_2_rx_req_dispatch.size()) + " metas");
        }
        if (tb.rx_req_dispatch_2_rx_req_fsm.size() != 3)   fail("rx_req_dispatch_2_rx_req_fsm " + std::to_string(tb.rx_req_dispatch_2_rx_req_fsm.size()) + " != 3");
        if (tb.rx_req_dispatch_2_rx_req_fsm.size() == 3) {
            if (!sameMeta(tb.rx_req_dispatch_2_rx_req_fsm.read(), in[0])) fail("first rx_req_dispatch_2_rx_req_fsm is not the ACK");
            if (!sameMeta(tb.rx_req_dispatch_2_rx_req_fsm.read(), in[2])) fail("second rx_req_dispatch_2_rx_req_fsm is not the good SACK");
            if (!sameMeta(tb.rx_req_dispatch_2_rx_req_fsm.read(), in[5])) fail("third rx_req_dispatch_2_rx_req_fsm is not the good NACK");
        }
        tb.drain();
        return ok;
    }

    // long back-to-back burst of mixed opcodes, QPs and lengthOk: exactly one meta consumed per call,
    // order preserved, nothing lost or duplicated
    bool runBurst(CtrlFsmTestBench& tb)
    {
        bool ok = true;
        const char* name = "CTRL B01 back-to-back burst of 2000 mixed metas";
        auto fail = [&](const std::string& msg) { if (ok) std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

        const unsigned ops[] = {MRC_ACK, MRC_SACK, MRC_NACK, MRC_PROBE_REQ, MRC_EP_REQ, MRC_EP_RSP, MRC_RDMA_WRITE_ONLY, 0x00, 0xFF, MRC_READ_CPL};
        const int N = 2000;
        std::vector<mrcCtrlMeta<DATA_WIDTH> > expReq;
        uint32_t lfsr = 0xACE1u;
        auto rnd = [&]() { lfsr ^= lfsr << 13; lfsr ^= lfsr >> 17; lfsr ^= lfsr << 5; return lfsr; };

        for (int i = 0; i < N; ++i) {
            const uint32_t r = rnd();
            const unsigned op = ops[r % 10];
            const bool lenOk = (r >> 8) % 8 != 0;                     // 1 in 8 short
            const uint32_t qpn = ((r >> 12) % 4 == 0) ? (r >> 4) & 0xFFFFFF : (r >> 12) % 8;
            mrcCtrlMeta<DATA_WIDTH> m = buildMeta(op, qpn, i, lenOk, i);
            tb.rx_req_parse_2_rx_req_dispatch.write(m);
            if (expectedRoute(op, lenOk) == REQ) expReq.push_back(m);
        }

        for (int i = 0; i < N; ++i) {
            tb.tickOneCycle();
            if (tb.rx_req_parse_2_rx_req_dispatch.size() != (size_t) (N - 1 - i)) fail("call " + std::to_string(i) + ": rx_req_parse_2_rx_req_dispatch " + std::to_string(tb.rx_req_parse_2_rx_req_dispatch.size()) + " != " + std::to_string(N - 1 - i));
        }
        if (tb.rx_req_dispatch_2_rx_req_fsm.size() != expReq.size())     fail("rx_req_dispatch_2_rx_req_fsm " + std::to_string(tb.rx_req_dispatch_2_rx_req_fsm.size()) + " != " + std::to_string(expReq.size()));
        for (size_t i = 0; i < expReq.size() && !tb.rx_req_dispatch_2_rx_req_fsm.empty(); ++i)
            if (!sameMeta(tb.rx_req_dispatch_2_rx_req_fsm.read(), expReq[i])) fail("rx_req_dispatch_2_rx_req_fsm #" + std::to_string(i) + " out of order or changed");
        if (expReq.size() < 400) fail("burst does not exercise the output enough");
        tb.drain();
        return ok;
    }

    // an empty rx_req_parse_2_rx_req_dispatch produces nothing, ever
    bool runIdle(CtrlFsmTestBench& tb)
    {
        for (int i = 0; i < 16; ++i) tb.tickOneCycle();
        if (!tb.rx_req_dispatch_2_rx_req_fsm.empty()) {
            std::cerr << "[FAIL CTRL I01 idle] output without input" << std::endl;
            tb.drain();
            return false;
        }
        return true;
    }
} // namespace

int runRxReqDispatchTest()
{
    CtrlFsmTestBench tb;
    int failures = 0;

    failures += !runIdle(tb);
    failures += runEveryOpcode(tb);
    failures += !runShortPackets(tb);
    failures += !runBurst(tb);
    failures += !runIdle(tb);

    return failures;
}
