#include <cstdint>
#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_fsm.hpp"

// rx_rsp_fsm gets one packet accepted by rx_rsp_check at a time:
// 1. rx_rsp_check_2_rx_rsp_fsm (ibhMeta)            op_code, dest_qp, padCnt and the decisions of rx_rsp_check: msnInc (messages completed by this packet),
//                                immInc (WriteIMMs completed), cack (cack_psn after the packet), ackReq, rqmsnHead (RQMSN ring head before)
// 2. rx_rsp_length_2_rx_rsp_fsm_hdr (ExHeader)      RETH + mrcExt (METH rqmsn, TSETH, ImmDt), paired with rx_rsp_check_2_rx_rsp_fsm
// 3. rx_rsp_length_2_rx_rsp_fsm_len               UDP length, from rx_rsp_length
// 4. msn_table_2_rx_rsp_fsm          MSN of the QP, answer to the read it writes on rx_rsp_fsm_2_msn_table
// it outputs, per packet:
// 1. rx_rsp_fsm_2_msn_table      one read (qpn) per packet, then the write old MSN + msnInc (24-bit) only when msnInc != 0. Same stream:
//                                the read of the next packet comes after the write of this one, so it sees the new MSN
// 2. m_axis_mem_write_cmd              when the payload is not empty: {op, qpn, addr = RETH va, len = payload, lst = immInc != 0 (6.3.2)}
//                                payload = UDP length - (UDP 8 + BTH 12 + METH 4 + TSETH 4? + RETH 16 + ImmDt 4? + ICRC 4) - padCnt
//                                a zero-length Write accesses no memory (6.2.2.2): no command
// 3. rx_rsp_fsm_2_imm_table          when the opcode carries an ImmDt or immInc != 0: {qpn, hasImmDt, rqmsn, immDt, head = rqmsnHead, immInc,
//                                noData = zero-length}
// 4. rx_rsp_fsm_2_rx_ack_merge         Transport ACK (6.3.1) only when ackReq: {qpn, psn = cack, msn = old MSN + msnInc}
// 5. rx_rsp_fsm_2_rx_rsp_payload_split         every packet: {op, drop = zero-length}
// 6. rx_rsp_fsm_2_rx_rsp_payload_merge         when the payload is not empty: {SHIFT_RETH_IMM for *_IMM else SHIFT_RETH, qpn, padCnt}
// nothing comes out of a packet before its meta, header, UDP length and MSN are all there

namespace
{
    #define RX_EXH_FSM_INSTID 22 // own static state

    // UDP + BTH + METH + RETH + ICRC: the headers of every MRC Write (TSETH and ImmDt are added when present)
    const uint32_t HDR_BYTES = 8 + 12 + 4 + 16 + 4;

    struct ExhPkt
    {
        // input: ibhMeta
        mrcOpCode op;
        uint32_t qpn;
        uint32_t psn;
        uint8_t  msnInc;
        uint8_t  immInc;
        uint32_t cack;
        bool     ackReq;
        uint16_t rqmsnHead;
        uint8_t  pad;
        // input: ExHeader
        bool     ts;
        uint16_t rqmsn;
        uint32_t immDt;
        uint64_t va;
        // input: UDP length (built from the payload: wire format)
        uint16_t udpLen;
        // expected
        uint32_t exp_len; // payload bytes, 0 = zero-length Write
        uint32_t exp_msn; // MSN after this packet: written when msnInc != 0, carried by the ACK
    };

    bool isImm(mrcOpCode op) { return op == MRC_RDMA_WRITE_LAST_IMM || op == MRC_RDMA_WRITE_ONLY_IMM; }
    bool isLast(mrcOpCode op)
    {
        return op == MRC_RDMA_WRITE_LAST || op == MRC_RDMA_WRITE_ONLY || op == MRC_RDMA_WRITE_LAST_IMM || op == MRC_RDMA_WRITE_ONLY_IMM;
    }

    ExhPkt P(mrcOpCode op, uint32_t qpn, uint32_t psn, uint32_t payload, uint8_t pad, bool ts,
             uint8_t msnInc, uint8_t immInc, uint32_t cack, bool ackReq, uint16_t head, uint16_t rqmsn, uint32_t immDt,
             uint64_t va, uint32_t expMsn)
    {
        const uint32_t udp = HDR_BYTES + (ts ? 4 : 0) + (isImm(op) ? 4 : 0) + payload + pad;
        return {op, qpn, psn, msnInc, immInc, cack, ackReq, head, pad, ts, rqmsn, immDt, va, (uint16_t) udp, payload, expMsn};
    }

    // when each input of packet i is written: meta at i * metaGap, header metaLag calls later, UDP length lenLag calls after the meta
    // (lenLag < 0: all UDP lengths before the first call). The MSN table answers a read rspLatency calls after the one that reads it
    struct ExhSchedule
    {
        int metaGap;
        int headerLag;
        int lenLag;
        int rspLatency;
    };
    const ExhSchedule BACK_TO_BACK = {0, 0, 0, 0};

    struct RxExhTestCase
    {
        std::string name;
        std::vector<std::pair<uint16_t, uint32_t> > msnInit; // MSN of the QPs before the case (others 0)
        std::vector<ExhPkt> pkts;
        ExhSchedule sched;
    };

    ibhMeta buildMeta(const ExhPkt& p)
    {
        ibhMeta m(p.op, 0xFFFF, p.qpn, p.psn, true);
        m.msnInc    = p.msnInc;
        m.immInc    = p.immInc;
        m.cack      = p.cack;
        m.ackReq    = p.ackReq;
        m.sackReq   = false;
        m.rqmsnHead = p.rqmsnHead;
        m.padCnt    = p.pad;
        m.ts        = p.ts;
        return m;
    }

    ExHeader<DATA_WIDTH> buildHeader(const ExhPkt& p)
    {
        RdmaExHeader<DATA_WIDTH> reth;
        reth.setVirtualAddress(p.va);
        reth.setRemoteKey(0x0BADC0DE);
        reth.setLength(p.exp_len);
        ExHeader<DATA_WIDTH> h(reth);
        h.mrc.hasMeth     = true;
        h.mrc.rqmsn       = p.rqmsn;
        h.mrc.msn         = 0;
        h.mrc.hasTseth    = p.ts;
        h.mrc.txTimestamp = p.ts ? 0x7517 : 0;
        h.mrc.hasImmDt    = isImm(p.op);
        h.mrc.immDt       = isImm(p.op) ? p.immDt : 0;
        return h;
    }

    // what rx_rsp_fsm writes on rx_rsp_fsm_2_msn_table, as seen by the bench
    struct MsnReqLog { uint16_t qpn; bool write; uint32_t msn; };

    struct RxExhFsmTestBench
    {
        hls::stream<psnPkg>               m_axis_dbg_2;
        hls::stream<ibhMeta>              rx_rsp_check_2_rx_rsp_fsm;
        hls::stream<ap_uint<16> >         rx_rsp_length_2_rx_rsp_fsm_len;
        hls::stream<dmaState>             msn_table_2_rx_rsp_fsm;
        hls::stream<ExHeader<DATA_WIDTH> > rx_rsp_length_2_rx_rsp_fsm_hdr;
        hls::stream<memCmd>               m_axis_mem_write_cmd;
        hls::stream<rxMsnReq>             rx_rsp_fsm_2_msn_table;
        hls::stream<rxImmReq>             rx_rsp_fsm_2_imm_table;
        hls::stream<ackEvent>             rx_rsp_fsm_2_rx_ack_merge;
        hls::stream<pkgSplit>             rx_rsp_fsm_2_rx_rsp_payload_split;
        hls::stream<pkgShift>             rx_rsp_fsm_2_rx_rsp_payload_merge;

        void tickOneCycle()
        {
            rx_rsp_fsm<DATA_WIDTH, RX_EXH_FSM_INSTID>(m_axis_dbg_2, rx_rsp_check_2_rx_rsp_fsm, rx_rsp_length_2_rx_rsp_fsm_len, msn_table_2_rx_rsp_fsm, rx_rsp_length_2_rx_rsp_fsm_hdr,
                                                     m_axis_mem_write_cmd, rx_rsp_fsm_2_msn_table, rx_rsp_fsm_2_imm_table,
                                                     rx_rsp_fsm_2_rx_ack_merge, rx_rsp_fsm_2_rx_rsp_payload_split, rx_rsp_fsm_2_rx_rsp_payload_merge);
        }
    };

    bool runAndCheck(RxExhFsmTestBench& tb, const RxExhTestCase& tc)
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            returnValue = false;
        };
        auto expect = [&](const std::string& field, const ap_uint<64>& got, const ap_uint<64>& exp) {
            if (got != exp) fail(field + " " + got.to_string(16) + " != " + exp.to_string(16));
        };

        const ExhSchedule& s = tc.sched;
        const size_t n = tc.pkts.size();
        std::map<uint16_t, uint32_t> msnModel; // the MSN table: processes the requests in stream order
        for (const auto& e : tc.msnInit) msnModel[e.first] = e.second;
        std::vector<std::pair<int, uint32_t> > pendingRsp; // (call it is written in, msn)
        std::vector<MsnReqLog> reqLog;

        int lastPush = 0;
        for (size_t i = 0; i < n; ++i) {
            const int t = (int) i * s.metaGap;
            lastPush = std::max(lastPush, std::max(t + s.headerLag, s.lenLag < 0 ? 0 : t + s.lenLag));
        }
        const int cycles = lastPush + (int) n * (6 + s.rspLatency) + 20;

        size_t metas = 0, headers = 0, lens = 0, rsps = 0;
        std::vector<memCmd> cmds;
        std::vector<rxImmReq> imms;
        std::vector<ackEvent> acks;
        std::vector<pkgSplit> splits;
        std::vector<pkgShift> shifts;

        for (int c = 0; c < cycles; ++c) {
            for (size_t i = 0; i < n; ++i) {
                const int t = (int) i * s.metaGap;
                if (t == c) { tb.rx_rsp_check_2_rx_rsp_fsm.write(buildMeta(tc.pkts[i])); metas++; }
                if (t + s.headerLag == c) { tb.rx_rsp_length_2_rx_rsp_fsm_hdr.write(buildHeader(tc.pkts[i])); headers++; }
                if ((s.lenLag < 0 ? 0 : t + s.lenLag) == c) { tb.rx_rsp_length_2_rx_rsp_fsm_len.write(tc.pkts[i].udpLen); lens++; }
            }
            for (auto it = pendingRsp.begin(); it != pendingRsp.end();) {
                if (it->first == c) {
                    dmaState d;
                    d.msn = it->second; d.vaddr = 0; d.dma_length = 0; d.r_key = 0; d.lst = 0;
                    tb.msn_table_2_rx_rsp_fsm.write(d);
                    rsps++;
                    it = pendingRsp.erase(it);
                } else ++it;
            }

            tb.tickOneCycle();

            while (!tb.rx_rsp_fsm_2_msn_table.empty()) {
                const rxMsnReq r = tb.rx_rsp_fsm_2_msn_table.read();
                reqLog.push_back({(uint16_t) r.qpn, r.write, (uint32_t) r.msn});
                if (r.write) msnModel[r.qpn] = r.msn;
                else         pendingRsp.push_back({c + 1 + s.rspLatency, msnModel[r.qpn]});
            }
            while (!tb.m_axis_mem_write_cmd.empty())      cmds.push_back(tb.m_axis_mem_write_cmd.read());
            while (!tb.rx_rsp_fsm_2_imm_table.empty())  imms.push_back(tb.rx_rsp_fsm_2_imm_table.read());
            while (!tb.rx_rsp_fsm_2_rx_ack_merge.empty()) acks.push_back(tb.rx_rsp_fsm_2_rx_ack_merge.read());
            while (!tb.rx_rsp_fsm_2_rx_rsp_payload_merge.empty()) shifts.push_back(tb.rx_rsp_fsm_2_rx_rsp_payload_merge.read());
            while (!tb.rx_rsp_fsm_2_rx_rsp_payload_split.empty()) splits.push_back(tb.rx_rsp_fsm_2_rx_rsp_payload_split.read());
            while (!tb.m_axis_dbg_2.empty())          tb.m_axis_dbg_2.read();

            // a packet is done (pkgSplit, written for every packet) only once all its inputs exist
            const size_t avail = std::min(std::min(metas, headers), std::min(lens, rsps));
            if (splits.size() > avail)
                fail("call " + std::to_string(c) + ": packet " + std::to_string(splits.size() - 1) + " output before all its inputs were there");
            size_t reads = 0;
            for (const MsnReqLog& r : reqLog) reads += !r.write;
            if (reads > std::min(metas, headers))
                fail("call " + std::to_string(c) + ": MSN read without a packet");
        }

        if (!tb.rx_rsp_check_2_rx_rsp_fsm.empty())             fail("rx_rsp_check_2_rx_rsp_fsm not consumed");
        if (!tb.rx_rsp_length_2_rx_rsp_fsm_hdr.empty())        fail("rx_rsp_length_2_rx_rsp_fsm_hdr not consumed");
        if (!tb.rx_rsp_length_2_rx_rsp_fsm_len.empty())      fail("rx_rsp_length_2_rx_rsp_fsm_len not consumed");
        if (!tb.msn_table_2_rx_rsp_fsm.empty()) fail("MSN response not consumed");
        if (!pendingRsp.empty())            fail("MSN response not consumed");

        // MSN table requests: read, then write (only when msnInc != 0), packet after packet
        std::vector<MsnReqLog> expReq;
        for (const ExhPkt& p : tc.pkts) {
            expReq.push_back({(uint16_t) p.qpn, false, 0});
            if (p.msnInc != 0) expReq.push_back({(uint16_t) p.qpn, true, p.exp_msn & 0xFFFFFF});
        }
        expect("MSN request count", reqLog.size(), expReq.size());
        for (size_t k = 0; k < reqLog.size() && k < expReq.size(); ++k) {
            const std::string i = "MSN request " + std::to_string(k) + " ";
            expect(i + "qpn",   reqLog[k].qpn,   expReq[k].qpn);
            expect(i + "write", reqLog[k].write, expReq[k].write);
            if (expReq[k].write && reqLog[k].write) expect(i + "msn", reqLog[k].msn, expReq[k].msn);
        }

        size_t ci = 0, ii = 0, ai = 0, si = 0;
        for (size_t k = 0; k < n; ++k) {
            const ExhPkt& p = tc.pkts[k];
            const std::string pk = "pkt " + std::to_string(k) + " ";
            if (p.exp_len != 0) {
                if (ci < cmds.size()) {
                    const memCmd& m = cmds[ci];
                    expect(pk + "memCmd op",   m.op_code, p.op);
                    expect(pk + "memCmd qpn",  m.qpn,     p.qpn & 0xFFFF);
                    expect(pk + "memCmd addr", m.addr,    p.va & 0xFFFFFFFFFFFFull);
                    expect(pk + "memCmd len",  m.len,     p.exp_len);
                    expect(pk + "memCmd lst",  m.lst,     p.immInc != 0);
                }
                ci++;
                if (si < shifts.size()) {
                    expect(pk + "pkgShift type", shifts[si].type, isImm(p.op) ? SHIFT_RETH_IMM : SHIFT_RETH);
                    expect(pk + "pkgShift qpn",  shifts[si].qpn,  p.qpn);
                    expect(pk + "pkgShift pad",  shifts[si].pad,  p.pad);
                }
                si++;
            }
            if (isImm(p.op) || p.immInc != 0) {
                if (ii < imms.size()) {
                    const rxImmReq& r = imms[ii];
                    expect(pk + "immReq qpn",      r.qpn,      p.qpn & 0xFFFF);
                    expect(pk + "immReq hasImmDt", r.hasImmDt, isImm(p.op));
                    if (isImm(p.op)) {
                        expect(pk + "immReq rqmsn", r.rqmsn, p.rqmsn);
                        expect(pk + "immReq immDt", r.immDt, p.immDt);
                    }
                    expect(pk + "immReq immInc",   r.immInc,   p.immInc);
                    if (p.immInc != 0) expect(pk + "immReq head", r.head, p.rqmsnHead);
                    expect(pk + "immReq noData",   r.noData,   p.exp_len == 0);
                }
                ii++;
            }
            if (p.ackReq) {
                if (ai < acks.size()) {
                    const ackEvent& a = acks[ai];
                    expect(pk + "ack qpn",      a.qpn,      p.qpn);
                    expect(pk + "ack psn",      a.psn,      p.cack);
                    expect(pk + "ack validPsn", a.validPsn, true);
                    expect(pk + "ack isNak",    a.isNak,    false);
                    expect(pk + "ack validMsn", a.validMsn, true);
                    expect(pk + "ack msn",      a.msn,      p.exp_msn & 0xFFFFFF);
                }
                ai++;
            }
            if (k < splits.size()) {
                expect(pk + "pkgSplit op",   splits[k].op_code, p.op);
                expect(pk + "pkgSplit drop", splits[k].drop,    p.exp_len == 0);
            }
        }
        expect("memCmd count",   cmds.size(),   ci);
        expect("immReq count",   imms.size(),   ii);
        expect("ackEvent count", acks.size(),   ai);
        expect("pkgSplit count", splits.size(), n);
        expect("pkgShift count", shifts.size(), si);
        return returnValue;
    }

    const mrcOpCode WRITE_OPS[] = {MRC_RDMA_WRITE_FIRST, MRC_RDMA_WRITE_MIDDLE, MRC_RDMA_WRITE_LAST,
                                   MRC_RDMA_WRITE_ONLY, MRC_RDMA_WRITE_LAST_IMM, MRC_RDMA_WRITE_ONLY_IMM};
    const char* opName(mrcOpCode op)
    {
        switch (op) {
        case MRC_RDMA_WRITE_FIRST:    return "FIRST";
        case MRC_RDMA_WRITE_MIDDLE:   return "MIDDLE";
        case MRC_RDMA_WRITE_LAST:     return "LAST";
        case MRC_RDMA_WRITE_ONLY:     return "ONLY";
        case MRC_RDMA_WRITE_LAST_IMM: return "LAST_IMM";
        default:                      return "ONLY_IMM";
        }
    }

    const mrcOpCode FIRST = MRC_RDMA_WRITE_FIRST, MIDDLE = MRC_RDMA_WRITE_MIDDLE, LAST = MRC_RDMA_WRITE_LAST,
                    ONLY = MRC_RDMA_WRITE_ONLY, LAST_IMM = MRC_RDMA_WRITE_LAST_IMM, ONLY_IMM = MRC_RDMA_WRITE_ONLY_IMM;

    std::vector<RxExhTestCase> buildCases()
    {
        std::vector<RxExhTestCase> cases;

        // 1. every opcode x TSETH x padCnt, in order (one message completed by LAST/ONLY), payload PMTU - pad or 1024 - pad
        std::vector<ExhPkt> sweep;
        uint32_t qpn = 2;
        for (mrcOpCode op : WRITE_OPS)
            for (int ts = 0; ts < 2; ++ts)
                for (int pad = 0; pad < 4; ++pad, ++qpn) {
                    const uint32_t payload = ((op == FIRST || op == MIDDLE) ? PMTU : 1024) - pad;
                    const uint8_t msnInc = isLast(op) ? 1 : 0;
                    const ExhPkt p = P(op, qpn, 0x100 + qpn, payload, pad, ts, msnInc, isImm(op) ? 1 : 0, 0x100 + qpn, isLast(op),
                                       0x40 + qpn, 0x40 + qpn, 0xC0DE0000 | qpn, 0x0000100000000000ull | (qpn << 12), 0x100 + msnInc);
                    sweep.push_back(p);
                    cases.push_back({std::string("EXH 01 ") + opName(op) + " ts " + std::to_string(ts) + " pad " + std::to_string(pad),
                                     {{(uint16_t) qpn, 0x100}}, {p}, BACK_TO_BACK});
                }
        // the same 48 packets back to back, 48 QPs
        {
            RxExhTestCase tc{"EXH 02 48 packets back to back", {}, sweep, BACK_TO_BACK};
            for (const ExhPkt& p : sweep) tc.msnInit.push_back({(uint16_t) p.qpn, 0x100});
            cases.push_back(tc);
        }

        // 2. corner cases of a single packet
        //                     op        qpn  psn     payload pad ts  msnInc immInc cack      ackReq head   rqmsn   immDt       va                    expMsn
        cases.push_back({"EXH 10 zero-length ONLY", {{1, 7}},
            {P(ONLY,     1,   10,     0,      0,  0,  1,     0,     10,       true,  0,     0,      0,          0x1000,               8)}, BACK_TO_BACK});
        cases.push_back({"EXH 11 zero-length ONLY_IMM, noData", {{1, 8}},
            {P(ONLY_IMM, 1,   11,     0,      0,  1,  1,     1,     11,       true,  5,     5,      0x12345678, 0x2000,               9)}, BACK_TO_BACK});
        cases.push_back({"EXH 12 1 byte, pad 3", {{1, 9}},
            {P(ONLY,     1,   12,     1,      3,  0,  1,     0,     12,       true,  6,     6,      0,          0x3001,               10)}, BACK_TO_BACK});
        cases.push_back({"EXH 13 UDP length 0xFFFF", {{1, 10}},
            {P(ONLY_IMM, 1,   13,     0xFFFF - (HDR_BYTES + 8) - 3, 3, 1, 1, 1, 13, true, 6, 6, 0xFFFFFFFF, 0x4000,          11)}, BACK_TO_BACK});
        cases.push_back({"EXH 14 va 0 and max 48 bit", {{1, 11}},
            {P(ONLY,     1,   14,     64,     0,  0,  1,     0,     14,       true,  7,     7,      0,          0x0,                  12),
             P(ONLY,     1,   15,     64,     0,  0,  1,     0,     15,       true,  7,     7,      0,          0xFFFFFFFFFFFFull,    13)}, BACK_TO_BACK});
        // a LAST / LAST_IMM after a hole: completes nothing (msnInc = immInc = 0), the ACK carries the current MSN, the LAST_IMM only
        // stores its ImmDt
        cases.push_back({"EXH 15 LAST out of order, ackReq", {{1, 13}},
            {P(LAST,     1,   20,     100,    0,  0,  0,     0,     17,       true,  7,     7,      0,          0x5000,               13)}, BACK_TO_BACK});
        cases.push_back({"EXH 16 LAST_IMM out of order, store only", {{1, 13}},
            {P(LAST_IMM, 1,   21,     100,    0,  0,  0,     0,     17,       false, 7,     9,      0x99999999, 0x6000,               13)}, BACK_TO_BACK});
        // a MIDDLE / FIRST closing a hole completes the messages behind it: lst = 1, its immReq has no ImmDt
        cases.push_back({"EXH 17 MIDDLE closes hole, 3 msgs 2 WriteIMMs", {{1, 13}},
            {P(MIDDLE,   1,   18,     PMTU,   0,  1,  3,     2,     21,       true,  0x10,  0x12,   0,          0x7000,               16)}, BACK_TO_BACK});
        cases.push_back({"EXH 18 FIRST closes hole, msnInc 128 immInc 32, MSN wraps", {{1, 0xFFFFF0}},
            {P(FIRST,    1,   0,      PMTU,   0,  0,  128,   32,    0xFFFFFF, true,  0xFFF0, 0xFFF0, 0,        0x8000,               0x70)}, BACK_TO_BACK});
        cases.push_back({"EXH 19 MSN 0xFFFFFF + 1 = 0", {{1, 0xFFFFFF}},
            {P(ONLY,     1,   1,      8,      0,  0,  1,     0,     1,        true,  0,     0,      0,          0x9000,               0)}, BACK_TO_BACK});
        cases.push_back({"EXH 20 msnInc, no ackReq", {{1, 0x20}},
            {P(ONLY,     1,   2,      8,      0,  0,  1,     0,     2,        false, 0,     0,      0,          0xA000,               0x21)}, BACK_TO_BACK});
        cases.push_back({"EXH 21 ackReq, msnInc 0", {{1, 0x21}},
            {P(FIRST,    1,   3,      PMTU,   0,  0,  0,     0,     3,        true,  0,     0,      0,          0xB000,               0x21)}, BACK_TO_BACK});
        cases.push_back({"EXH 22 QP 0 and QP 255", {{0, 0x30}, {255, 0x40}},
            {P(ONLY_IMM, 0,   0,      4,      0,  0,  1,     1,     0,        true,  0,     0,      0x00000000, 0xC000,               0x31),
             P(ONLY_IMM, 255, 0xFFFFFF, 4,    0,  0,  1,     1,     0xFFFFFF, true,  0xFFFF, 0xFFFF, 0xFFFFFFFF, 0xD000,             0x41)}, BACK_TO_BACK});
        cases.push_back({"EXH 23 zero-length ONLY closes hole, 3 WriteIMMs", {{3, 4}},
            {P(ONLY,     3,   30,     0,      0,  0,  4,     3,     33,       true,  0x20,  0x23,   0,          0xE000,               8)}, BACK_TO_BACK});

        // 3. stalls: nothing early, nothing consumed twice
        const std::vector<ExhPkt> two = {
            P(ONLY,     4,   0,      100,    0,  0,  1,     0,     0,        true,  0,     0,      0,          0x10000,              1),
            P(ONLY_IMM, 4,   1,      200,    0,  0,  1,     1,     1,        true,  0,     0,      0xAAAA0000, 0x20000,              2)};
        cases.push_back({"EXH 30 MSN response 25 calls late",     {}, two, {0, 0, 0, 25}});
        cases.push_back({"EXH 31 UDP length 30 calls late",       {}, two, {0, 0, 30, 0}});
        cases.push_back({"EXH 32 header 10 calls after meta",     {}, two, {0, 10, 0, 0}});
        cases.push_back({"EXH 33 UDP lengths before the metas",   {}, two, {12, 0, -1, 3}});
        cases.push_back({"EXH 34 one meta every 9 calls, late",   {}, two, {9, 4, 7, 5}});

        // 4. back to back on the same QP: every packet sees the MSN written by the one before (one message per LAST/ONLY)
        const std::vector<ExhPkt> sameQp = {
            P(FIRST,    5,   0,      PMTU,   0,  0,  0,     0,     0,        false, 0,     0,      0,          0x30000,              3),
            P(MIDDLE,   5,   1,      PMTU,   0,  1,  0,     0,     1,        false, 0,     0,      0,          0x31000,              3),
            P(LAST,     5,   2,      10,     2,  0,  1,     0,     2,        true,  0,     0,      0,          0x32000,              4),
            P(ONLY,     5,   3,      0,      0,  0,  1,     0,     3,        true,  0,     0,      0,          0x33000,              5),
            P(ONLY_IMM, 5,   4,      7,      1,  1,  1,     1,     4,        true,  0,     0,      0x55550000, 0x34000,              6),
            P(LAST_IMM, 5,   7,      9,      3,  0,  0,     0,     4,        true,  1,     2,      0x55550002, 0x35000,              6),
            P(ONLY_IMM, 5,   5,      0,      0,  0,  1,     1,     5,        true,  1,     1,      0x55550001, 0x36000,              7)};
        cases.push_back({"EXH 40 same QP back to back",          {{5, 3}}, sameQp, BACK_TO_BACK});
        cases.push_back({"EXH 41 same QP, MSN latency 3",        {{5, 3}}, sameQp, {0, 0, 0, 3}});
        cases.push_back({"EXH 42 same QP, one meta per call",    {{5, 3}}, sameQp, {1, 0, 0, 0}});
        // interleaved QPs: QP 0 and QP 255, the second wraps its MSN
        cases.push_back({"EXH 43 QP 0 / QP 255 interleaved", {{0, 0x10}, {255, 0xFFFFFE}}, {
            P(ONLY,     0,   0,      16,     0,  0,  1,     0,     0,        true,  0,     0,      0,          0x40000,              0x11),
            P(ONLY,     255, 0,      16,     0,  0,  1,     0,     0,        true,  0,     0,      0,          0x41000,              0xFFFFFF),
            P(ONLY,     0,   1,      16,     0,  0,  1,     0,     1,        true,  0,     0,      0,          0x42000,              0x12),
            P(ONLY,     255, 1,      16,     0,  0,  1,     0,     1,        true,  0,     0,      0,          0x43000,              0),
            P(ONLY,     0,   2,      0,      0,  0,  1,     0,     2,        false, 0,     0,      0,          0x44000,              0x13),
            P(ONLY,     255, 2,      0,      0,  0,  1,     0,     2,        true,  0,     0,      0,          0x45000,              1)}, BACK_TO_BACK});
        return cases;
    }

    // rx_rsp_fsm + msn_table + imm_table wired as in mrc_transport_protocol.cpp
    template <int INSTID>
    struct CompletionPipelineBench
    {
        hls::stream<psnPkg>               m_axis_dbg_2;
        hls::stream<ibhMeta>              rx_rsp_check_2_rx_rsp_fsm;
        hls::stream<ap_uint<16> >         rx_rsp_length_2_rx_rsp_fsm_len;
        hls::stream<ExHeader<DATA_WIDTH> > rx_rsp_length_2_rx_rsp_fsm_hdr;
        hls::stream<memCmd>               m_axis_mem_write_cmd;
        hls::stream<ackEvent>             rx_rsp_fsm_2_rx_ack_merge;
        hls::stream<pkgSplit>             rx_rsp_fsm_2_rx_rsp_payload_split;
        hls::stream<pkgShift>             rx_rsp_fsm_2_rx_rsp_payload_merge;
        // internal
        hls::stream<dmaState>             msn_table_2_rx_rsp_fsm;
        hls::stream<rxMsnReq>             rx_rsp_fsm_2_msn_table;
        hls::stream<rxImmReq>             rx_rsp_fsm_2_imm_table;
        // msn_table ports of tx (tx_hdr_ext) and qp_ctrl
        hls::stream<ap_uint<16> >         tx_hdr_ext_2_msn_table;
        hls::stream<ifMsnReq>             qp_ctrl_2_msn_table;
        hls::stream<txMsnRsp>             msn_table_2_tx_hdr_ext;
        hls::stream<immMeta>              m_axis_rx_imm_meta;

        void tickOneCycle()
        {
            rx_rsp_fsm<DATA_WIDTH, INSTID>(m_axis_dbg_2, rx_rsp_check_2_rx_rsp_fsm, rx_rsp_length_2_rx_rsp_fsm_len, msn_table_2_rx_rsp_fsm, rx_rsp_length_2_rx_rsp_fsm_hdr,
                                          m_axis_mem_write_cmd, rx_rsp_fsm_2_msn_table, rx_rsp_fsm_2_imm_table,
                                          rx_rsp_fsm_2_rx_ack_merge, rx_rsp_fsm_2_rx_rsp_payload_split, rx_rsp_fsm_2_rx_rsp_payload_merge);
            msn_table<INSTID>(rx_rsp_fsm_2_msn_table, tx_hdr_ext_2_msn_table, qp_ctrl_2_msn_table, msn_table_2_rx_rsp_fsm, msn_table_2_tx_hdr_ext);
            imm_table<INSTID>(rx_rsp_fsm_2_imm_table, m_axis_rx_imm_meta);
        }
    };

    struct ExpCpl { uint32_t imm; bool last; bool nodata; };

    // 3 QPs (0, 128, 255) after setup, as rx_rsp_check would accept them:
    // QP 0:   ONLY; ONLY_IMM; WriteIMM RQMSN 2 before RQMSN 1; FIRST / MIDDLE / LAST_IMM with the FIRST last (it closes the hole: lst = 1)
    // QP 128: zero-length ONLY_IMM; WriteIMM RQMSN 2 before the zero-length RQMSN 1 (nodata on both); ONLY of PMTU
    // QP 255: WriteIMMs RQMSN 1 .. 31 before RQMSN 0, which releases all 32; then RQMSN 32 (slot 0 again) and a zero-length RQMSN 33.
    //         epsn starts at 0, so cack_psn is 0xFFFFFF until PSN 0 arrives
    // the packets are interleaved QP 0, 128, 255, 0, ... In the meantime qp_ctrl updates the r_key of QP 128 (init = false: MSN kept)
    // and sets up QP 7 (init = true): neither may touch the MSN of the other QPs
    template <int INSTID>
    int runPipeline(const std::string& name, int metaGap)
    {
        CompletionPipelineBench<INSTID> tb;
        int failures = 0;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << name << "] " << msg << std::endl;
            failures++;
        };
        auto expect = [&](const std::string& field, const ap_uint<64>& got, const ap_uint<64>& exp) {
            if (got != exp) fail(field + " " + got.to_string(16) + " != " + exp.to_string(16));
        };

        //                op        qpn  psn  payload pad ts  msnInc immInc cack      ackReq head rqmsn immDt        va        expMsn
        const std::vector<ExhPkt> qpA = {
            P(ONLY,      0,   0,   64,     0,  0,  1,     0,     0,        true,  0,   0,    0,           0x0A00000,  1),
            P(ONLY_IMM,  0,   1,   32,     0,  1,  1,     1,     1,        true,  0,   0,    0xA0000000,  0x0A01000,  2),
            P(ONLY_IMM,  0,   3,   15,     1,  0,  0,     0,     1,        false, 1,   2,    0xA0000002,  0x0A02000,  2),
            P(ONLY_IMM,  0,   2,   8,      0,  0,  2,     2,     3,        true,  1,   1,    0xA0000001,  0x0A03000,  4),
            P(MIDDLE,    0,   5,   PMTU,   0,  1,  0,     0,     3,        false, 3,   3,    0,           0x0A05000,  4),
            P(LAST_IMM,  0,   6,   99,     1,  0,  0,     0,     3,        false, 3,   3,    0xA0000003,  0x0A06000,  4),
            P(FIRST,     0,   4,   PMTU,   0,  0,  1,     1,     6,        true,  3,   3,    0,           0x0A04000,  5)};
        const std::vector<ExpCpl> cplA = {{0xA0000000, true, false}, {0xA0000001, false, false}, {0xA0000002, true, false},
                                          {0xA0000003, true, false}};
        const std::vector<ExhPkt> qpB = {
            P(ONLY_IMM,  128, 0,   0,      0,  0,  1,     1,     0,        true,  0,   0,    0xB0000000,  0x0B00000,  1),
            P(ONLY_IMM,  128, 2,   64,     0,  0,  0,     0,     0,        false, 1,   2,    0xB0000002,  0x0B02000,  1),
            P(ONLY_IMM,  128, 1,   0,      0,  1,  2,     2,     2,        true,  1,   1,    0xB0000001,  0x0B01000,  3),
            P(ONLY,      128, 3,   PMTU,   0,  0,  1,     0,     3,        true,  3,   3,    0,           0x0B03000,  4)};
        const std::vector<ExpCpl> cplB = {{0xB0000000, true, true}, {0xB0000001, false, true}, {0xB0000002, true, true}};
        std::vector<ExhPkt> qpC;
        std::vector<ExpCpl> cplC;
        for (uint32_t k = 1; k <= 31; ++k) {
            const uint32_t payload = 8 + k;
            const uint8_t pad = (4 - payload % 4) % 4;
            qpC.push_back(P(ONLY_IMM, 255, k, payload, pad, k % 2, 0, 0, 0xFFFFFF, false, 0, k, 0xC0000000 | k, 0x0C00000 + (k << 12), 0));
        }
        qpC.push_back(P(ONLY_IMM, 255, 0,  8,  0, 0, 32, 32, 31, true, 0,  0,  0xC0000000, 0x0C00000, 32));
        qpC.push_back(P(ONLY_IMM, 255, 32, 40, 0, 0, 1,  1,  32, true, 32, 32, 0xC0000020, 0x0C20000, 33));
        qpC.push_back(P(ONLY_IMM, 255, 33, 0,  0, 1, 1,  1,  33, true, 33, 33, 0xC0000021, 0x0C21000, 34));
        for (uint32_t k = 0; k < 32; ++k) cplC.push_back({0xC0000000 | k, k == 31, false});
        cplC.push_back({0xC0000020, true, false});
        cplC.push_back({0xC0000021, true, true});

        std::vector<ExhPkt> pkts;
        for (size_t k = 0; k < qpC.size(); ++k) {
            if (k < qpA.size()) pkts.push_back(qpA[k]);
            if (k < qpB.size()) pkts.push_back(qpB[k]);
            pkts.push_back(qpC[k]);
        }

        // setup before the traffic (qp_ctrl, init = true)
        tb.qp_ctrl_2_msn_table.write(ifMsnReq(0,   0x0000000A, true));
        tb.qp_ctrl_2_msn_table.write(ifMsnReq(128, 0x0000000B, true));
        tb.qp_ctrl_2_msn_table.write(ifMsnReq(255, 0x0000000C, true));
        for (int c = 0; c < 4; ++c) tb.tickOneCycle();

        tb.qp_ctrl_2_msn_table.write(ifMsnReq(128, 0x000000BB, false));
        tb.qp_ctrl_2_msn_table.write(ifMsnReq(7,   0x00000007, true));

        std::vector<memCmd> cmds;
        std::vector<ackEvent> acks;
        std::vector<pkgSplit> splits;
        std::vector<pkgShift> shifts;
        std::map<uint32_t, std::vector<immMeta> > cpls;
        const int cycles = (int) pkts.size() * (metaGap + 8) + 200;
        for (int c = 0; c < cycles; ++c) {
            for (size_t i = 0; i < pkts.size(); ++i) {
                if ((int) i * metaGap == c) {
                    tb.rx_rsp_check_2_rx_rsp_fsm.write(buildMeta(pkts[i]));
                    tb.rx_rsp_length_2_rx_rsp_fsm_hdr.write(buildHeader(pkts[i]));
                }
                if ((int) i * metaGap + (metaGap ? 1 : 0) == c) tb.rx_rsp_length_2_rx_rsp_fsm_len.write(pkts[i].udpLen);
            }
            tb.tickOneCycle();
            while (!tb.m_axis_mem_write_cmd.empty())      cmds.push_back(tb.m_axis_mem_write_cmd.read());
            while (!tb.rx_rsp_fsm_2_rx_ack_merge.empty()) acks.push_back(tb.rx_rsp_fsm_2_rx_ack_merge.read());
            while (!tb.rx_rsp_fsm_2_rx_rsp_payload_split.empty()) splits.push_back(tb.rx_rsp_fsm_2_rx_rsp_payload_split.read());
            while (!tb.rx_rsp_fsm_2_rx_rsp_payload_merge.empty()) shifts.push_back(tb.rx_rsp_fsm_2_rx_rsp_payload_merge.read());
            while (!tb.m_axis_dbg_2.empty())          tb.m_axis_dbg_2.read();
            while (!tb.m_axis_rx_imm_meta.empty()) { const immMeta m = tb.m_axis_rx_imm_meta.read(); cpls[m.qpn].push_back(m); }
        }

        if (!tb.rx_rsp_check_2_rx_rsp_fsm.empty() || !tb.rx_rsp_length_2_rx_rsp_fsm_hdr.empty() || !tb.rx_rsp_length_2_rx_rsp_fsm_len.empty()) fail("inputs not consumed");
        if (!tb.rx_rsp_fsm_2_msn_table.empty() || !tb.msn_table_2_rx_rsp_fsm.empty() || !tb.rx_rsp_fsm_2_imm_table.empty() || !tb.qp_ctrl_2_msn_table.empty())
            fail("internal streams not empty at the end");

        // memCmds, ACKs, pkgSplit / pkgShift: in packet order
        size_t ci = 0, ai = 0, si = 0;
        for (size_t k = 0; k < pkts.size(); ++k) {
            const ExhPkt& p = pkts[k];
            const std::string pk = "pkt " + std::to_string(k) + " (QP " + std::to_string(p.qpn) + " psn " + std::to_string(p.psn) + ") ";
            if (p.exp_len != 0) {
                if (ci < cmds.size()) {
                    expect(pk + "memCmd qpn",  cmds[ci].qpn,     p.qpn);
                    expect(pk + "memCmd op",   cmds[ci].op_code, p.op);
                    expect(pk + "memCmd addr", cmds[ci].addr,    p.va);
                    expect(pk + "memCmd len",  cmds[ci].len,     p.exp_len);
                    expect(pk + "memCmd lst",  cmds[ci].lst,     p.immInc != 0);
                }
                if (si < shifts.size()) {
                    expect(pk + "pkgShift type", shifts[si].type, isImm(p.op) ? SHIFT_RETH_IMM : SHIFT_RETH);
                    expect(pk + "pkgShift qpn",  shifts[si].qpn,  p.qpn);
                    expect(pk + "pkgShift pad",  shifts[si].pad,  p.pad);
                }
                ci++; si++;
            }
            if (p.ackReq) {
                if (ai < acks.size()) {
                    expect(pk + "ack qpn", acks[ai].qpn, p.qpn);
                    expect(pk + "ack psn", acks[ai].psn, p.cack);
                    expect(pk + "ack msn", acks[ai].msn, p.exp_msn);
                }
                ai++;
            }
            if (k < splits.size()) expect(pk + "pkgSplit drop", splits[k].drop, p.exp_len == 0);
        }
        expect("memCmd count",   cmds.size(),   ci);
        expect("ackEvent count", acks.size(),   ai);
        expect("pkgSplit count", splits.size(), pkts.size());
        expect("pkgShift count", shifts.size(), si);

        // ImmDt completions: per QP, in RQMSN order, last only on the final one of each releasing packet
        const std::map<uint32_t, const std::vector<ExpCpl>*> expCpl = {{0, &cplA}, {128, &cplB}, {255, &cplC}};
        size_t totalCpl = 0;
        for (const auto& q : cpls) totalCpl += q.second.size();
        expect("completion count", totalCpl, cplA.size() + cplB.size() + cplC.size());
        for (const auto& e : expCpl) {
            const std::vector<immMeta>& got = cpls[e.first];
            const std::vector<ExpCpl>& exp = *e.second;
            expect("QP " + std::to_string(e.first) + " completion count", got.size(), exp.size());
            for (size_t k = 0; k < got.size() && k < exp.size(); ++k) {
                const std::string i = "QP " + std::to_string(e.first) + " completion " + std::to_string(k) + " ";
                expect(i + "ImmDt",  got[k].imm,    exp[k].imm);
                expect(i + "last",   got[k].last,   exp[k].last);
                expect(i + "nodata", got[k].nodata, exp[k].nodata);
            }
        }

        // final MSN and r_key, through the tx port of msn_table
        const uint16_t qps[] = {0, 128, 255, 7};
        const uint32_t expMsn[] = {5, 4, 34, 0}, expKey[] = {0x0A, 0xBB, 0x0C, 0x07};
        for (uint16_t q : qps) tb.tx_hdr_ext_2_msn_table.write(q);
        for (int c = 0; c < 8; ++c) tb.tickOneCycle();
        expect("final tx response count", tb.msn_table_2_tx_hdr_ext.size(), 4);
        for (int k = 0; k < 4 && !tb.msn_table_2_tx_hdr_ext.empty(); ++k) {
            const txMsnRsp r = tb.msn_table_2_tx_hdr_ext.read();
            expect("QP " + std::to_string(qps[k]) + " final msn",   r.msn,   expMsn[k]);
            expect("QP " + std::to_string(qps[k]) + " final r_key", r.r_key, expKey[k]);
        }
        if (!tb.m_axis_mem_write_cmd.empty() || !tb.rx_rsp_fsm_2_rx_ack_merge.empty() || !tb.m_axis_rx_imm_meta.empty() || !tb.msn_table_2_rx_rsp_fsm.empty())
            fail("outputs after the end of the traffic");
        return failures;
    }
} // namespace

int runRxRspFsmTest()
{
    RxExhFsmTestBench tb;

    int failures = 0;
    for (const RxExhTestCase& tc : buildCases()) {
        std::cout << "\n" << tc.name << "\n" << std::endl;
        failures += !runAndCheck(tb, tc);
    }
    return failures;
}

int runRxCompletionPipelineTest()
{
    int failures = 0;
    std::cout << "\nCPL 01 rx_rsp_fsm + msn_table + imm_table, all inputs at once\n" << std::endl;
    failures += runPipeline<23>("CPL 01 pipeline, all inputs at once", 0) != 0;
    std::cout << "\nCPL 02 rx_rsp_fsm + msn_table + imm_table, one packet every 3 calls\n" << std::endl;
    failures += runPipeline<24>("CPL 02 pipeline, one packet every 3 calls", 3) != 0;
    return failures;
}
