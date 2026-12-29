#include <cstdint>
#include <algorithm>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "util.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_check.hpp"

// it receives:
// 1. metadata          (op_code, partition_key, dest_qp, psn, validPSN, numPkg, ar = BTH.a, rtx, ts)
// 2. rx_route_meta_2_rx_rsp_check         (length, entropy, ecn, dscp of the request: DSCP 10 / 11 marks a packet trimmed by a switch, 7.5.3)
// 3. rx_rsp_parse_reth_2_rx_rsp_check       (numPkg, rqmsn: METH RQMSN, checked against the head on WriteIMMs, txTimestamp: TSETH, reflected in the SACK,
//                       dmaLen: RETH DMA length, checked against the payload, Table 6-14 length errors)
// 4. rx_rsp_parse_probe_2_rx_rsp_check           (qpn, probeId, entropy, txTimestamp): Reliability Probes, answered with a SACK pr = 1
// 5. state_table_2_rx_rsp_check    (epsn, bitmap, lastmap, immmap, prevAr, maxRcvPsn, lowestUnsackedPsn, rcvdBytes, sackTriggerCnt, rqmsn = head, recvs)
// it outputs:
// 1. rx_rsp_check_2_state_table        (qpn, epsn, bitmap, lastmap, immmap, prevAr, maxRcvPsn, lowestUnsackedPsn, rcvdBytes, sackTriggerCnt, rqmsn = head + immInc, error)
// 2. rx_rsp_check_2_rx_rsp_fsm                   (ibhMeta in, plus msnInc, immInc, cack, ackReq = Transport ACK, sackReq = SACK, rqmsnHead = head before the packet,
//                              ackOnly = duplicate: rx_rsp_fsm only sends its Transport ACK, with the MSN it reads in order)
// 3. rx_rsp_check_2_rx_ack_merge              (qpn, psn, validPsn, isNak, nakCode): NAKs only, a duplicate's ACK goes through rx_rsp_check_2_rx_rsp_fsm
// 4. rx_rsp_check_2_tx_sched_sack                   (qpn, cack, ackPsnOffset, sackOffset, sackBitmap, entropy, m, pr, rtx, txTimestamp, oooCount, rcvdBytes)
// 5. rx_rsp_check_2_tx_sched_nack                   (qpn, psn, reason, entropy, rtx, txTimestamp, udpLen): NACK PSN_OOR_WINDOW for a Write out of the window,
//                              NACK TRIMMED / TRIMMED_LASTHOP for a trimmed Write with a new PSN, udpLen = its length before trimming
// 6. rx_rsp_check_2_rx_rsp_drop
// 7. rx_rsp_check_2_rx_rsp_length           (isDrop, ackOnly = false: a duplicate's ExHeader and length go on with its meta)
// 8. regInvalidPsnDropCount

namespace
{
    #define RX_IBH_FSM_INSTID 3 // it is a static module (fsm state, cache, drop counter)!

    struct IbhFsmTestCase
    {
        // misc
        const char* name;

        // input: ibhMeta (msnInc and cack are outputs, validPSN / numPkg are only passed through)
        mrcOpCode op_code;
        uint16_t partition_key;
        uint32_t dest_qp;   // 24 bits
        uint32_t psn;       // 24 bits
        bool ar;            // BTH.a
        bool rtx;
        bool ts;
        bool ecn;           // input: rx_route_meta_2_rx_rsp_check.ecn (IP ECN = CE)
        uint16_t udp_len;   // input: rx_route_meta_2_rx_rsp_check.length
        uint16_t rqmsn; // input: rx_rsp_parse_reth_2_rx_rsp_check, METH RQMSN (only checked on WriteIMMs)
        uint8_t pad;        // input: ibhMeta.padCnt (BTH PadCnt), pad bytes between payload and ICRC
        int64_t dma_len = -1; // input: rx_rsp_parse_reth_2_rx_rsp_check, RETH DMA length. -1 = a legal one: the payload for ONLY, PMTU + payload for LAST, 1 MB for FIRST / MIDDLE
        bool key_bad = false; // input: rx_rsp_parse_reth_2_rx_rsp_check.keyOk = !key_bad, RETH.r_key against the QP's memory region
        int64_t room = -1;    // input: rx_rsp_parse_reth_2_rx_rsp_check.room, bytes of the region from RETH.va. -1 = no region (all ones)
        uint8_t dscp = 0;     // input: rx_route_meta_2_rx_rsp_check.dscp, IP DSCP (DSCP_TRIMMED / DSCP_TRIMMED_LASTHOP: trimmed by a switch)

        // input: state of dest_qp in the state table, written before the packet (like a QP setup) if preload
        bool preload;
        uint32_t epsn;
        ap_uint<MRC_MPR> bitmap;
        ap_uint<MRC_MPR> lastmap;
        ap_uint<MRC_MPR> immmap;
        bool prevAr;
        uint16_t head; // RQMSN of the oldest WriteIMM not completed, 0 = 1 like after a QP setup
        uint16_t recvs; // resp_recvs_posted: receive WQEs posted on the QP since setup, one is consumed by every WriteIMM completion
        uint16_t used;  // resp_recvs_used: receive WQEs consumed since setup (16-bit counters, available = recvs - used modulo 2^16)
        uint16_t trig;  // sack_trigger_cnt
        // input: receive WQEs posted before the packet, also without preload (qp_ctrl: resp_recvs_posted += post)
        uint16_t post;

        // expected: state table
        //bool exp_read;              // false = cache hit, no read request
        bool exp_write;             // only accepted packets update the state
        uint32_t exp_epsn;
        ap_uint<MRC_MPR> exp_bitmap;
        ap_uint<MRC_MPR> exp_lastmap;
        ap_uint<MRC_MPR> exp_immmap;
        bool exp_prevAr;
        uint32_t exp_maxRcvPsn;
        uint32_t exp_lowestUnsackedPsn;
        uint32_t exp_rcvdBytes;
        uint32_t exp_sackTriggerCnt;
        uint16_t exp_rqmsn; // RQMSN head written back, 0 = not checked
        bool exp_error;
        int exp_recvsUsed = -1; // resp_recvs_used written back: the new total since setup, not a delta. -1 = not checked

        // expected: rx_rsp_check_2_rx_rsp_fsm (accepted packets and duplicates), the other ibhMeta fields must be unchanged
        bool exp_metaOut;
        uint8_t exp_msnInc;
        uint8_t exp_immInc;
        bool exp_sackReq;           // Reliability SACK (7.5.2), expected on rx_rsp_check_2_tx_sched_sack (every duplicate has one, 6.3.1 rule 5)
        bool exp_ackReq;            // Transport ACK (6.3.1): AR packet covered by cack, or the last hole before max_rcv_psn closed with an AR pending
        uint32_t exp_cack;
        // expected: rx_rsp_check_2_tx_sched_sack (cack = exp_cack; bitmap derived from exp_bitmap and exp_sackOffset)
        uint32_t exp_sackOffset;
        uint32_t exp_oooCount;

        // expected: rx_rsp_check_2_rx_ack_merge, NAKs only (WriteIMM beyond max_wimm_inflight: a NAK Invalid Request with psn)
        bool exp_event;
        uint32_t exp_event_psn;
        uint8_t exp_nak; // AETH NAK code, 0 = an ACK

        // expected: rx_rsp_check_2_rx_rsp_drop, rx_rsp_check_2_rx_rsp_length, regInvalidPsnDropCount (cumulative)
        bool exp_drop;
        bool exp_isDrop;
        bool exp_ackOnly;           // duplicate: rx_rsp_check_2_rx_rsp_fsm.ackOnly, cack = epsn - 1, sackReq and ackReq set, msnInc = immInc = 0
        uint32_t exp_regInvalidPsnDropCount;

        // expected: rx_rsp_check_2_tx_sched_nack, the NACK reason (mrcNackReason), 0 = no NACK. psn, entropy, rtx and txTimestamp are the packet's
        uint8_t exp_nack = 0;
    };

    struct RxIbhFsmTestBench
    {
#ifdef DBG_IBV
        hls::stream<psnPkg>         m_axis_dbg_1;
#endif
        hls::stream<ibhMeta>        rx_parse_bth_2_rx_rsp_check;
        hls::stream<rxUdpInfo>      rx_route_meta_2_rx_rsp_check;
        hls::stream<exhMeta>        rx_rsp_parse_reth_2_rx_rsp_check;
        hls::stream<probeEvent>     rx_rsp_parse_probe_2_rx_rsp_check;
        hls::stream<rxStateRsp>     state_table_2_rx_rsp_check;

        hls::stream<rxStateReq>     rx_rsp_check_2_state_table;
        hls::stream<ibhMeta>        rx_rsp_check_2_rx_rsp_fsm;
        hls::stream<ackEvent>       rx_rsp_check_2_rx_ack_merge;
        hls::stream<sackEvent>      rx_rsp_check_2_tx_sched_sack;
        hls::stream<nackEvent>      rx_rsp_check_2_tx_sched_nack;
        hls::stream<bool>           rx_rsp_check_2_rx_rsp_drop;
        hls::stream<fwdPolicy>      rx_rsp_check_2_rx_rsp_length;
        //hls::stream<ap_uint<16> >   stateTableInv;
        ap_uint<32>                 regInvalidPsnDropCount = 0;

        // the bench is the state table: it answers reads and applies writes, like state_table does
        std::map<uint32_t, rxStateRsp> stateTable;
        size_t reads = 0;
        std::vector<rxStateReq> writes;

        void tickOneCycle()
        {
            rx_rsp_check<RX_IBH_FSM_INSTID>(
#ifdef DBG_IBV
                m_axis_dbg_1,
    #endif
                rx_parse_bth_2_rx_rsp_check,
                rx_route_meta_2_rx_rsp_check,
                rx_rsp_parse_reth_2_rx_rsp_check,
                rx_rsp_parse_probe_2_rx_rsp_check,
                state_table_2_rx_rsp_check,
                rx_rsp_check_2_state_table,
                rx_rsp_check_2_rx_rsp_fsm,
                rx_rsp_check_2_rx_ack_merge,
                rx_rsp_check_2_tx_sched_sack,
                rx_rsp_check_2_tx_sched_nack,
                rx_rsp_check_2_rx_rsp_drop,
                rx_rsp_check_2_rx_rsp_length,
                //stateTableInv,
                regInvalidPsnDropCount
            );
#ifdef DBG_IBV
            while (!m_axis_dbg_1.empty()) m_axis_dbg_1.read();
#endif

            while (!rx_rsp_check_2_state_table.empty()) {
                const rxStateReq req = rx_rsp_check_2_state_table.read();
                rxStateRsp& entry = stateTable[req.qpn];
                if (req.write) {
                    entry.epsn    = req.epsn;
                    entry.bitmap  = req.bitmap;
                    entry.lastmap = req.lastmap;
                    entry.immmap  = req.immmap;
                    entry.prevAr  = req.prevAr;
                    entry.maxRcvPsn         = req.maxRcvPsn;
                    entry.lowestUnsackedPsn = req.lowestUnsackedPsn;
                    entry.rcvdBytes         = req.rcvdBytes;
                    entry.sackTriggerCnt    = req.sackTriggerCnt;
                    entry.rqmsn = req.rqmsn;
                    entry.recvsUsed = req.recvsUsed; // written like state_table does, recvsPosted is not touched by RX
                    if (req.error) entry.valid = false; // state_table moves the QP to ERROR: its packets are dropped from now on
                    writes.push_back(req);
                } else {
                    state_table_2_rx_rsp_check.write(entry);
                    ++reads;
                }
            }
        }
    };

    ibhMeta buildIbhMeta(const IbhFsmTestCase& testCase)
    {
        ibhMeta m(testCase.op_code, testCase.partition_key, testCase.dest_qp, testCase.psn, true, testCase.ar, testCase.rtx, testCase.ts);
        m.padCnt = testCase.pad;
        return m;
    }

    // UDP + BTH + METH + [TSETH] + RETH + [ImmDt] + ICRC (Table 6-2): what the requestor puts around the payload
    int headerBytes(const IbhFsmTestCase& tc)
    {
        const bool imm = tc.op_code == MRC_RDMA_WRITE_ONLY_IMM || tc.op_code == MRC_RDMA_WRITE_LAST_IMM;
        return 8 + 12 + 4 + (tc.ts ? 4 : 0) + 16 + (imm ? 4 : 0) + 4;
    }

    // RETH DMA length of the row: the one given, or the one a correct requestor sends (the whole message, Table 6-5)
    uint32_t rowDmaLen(const IbhFsmTestCase& tc)
    {
        if (tc.dma_len >= 0) return (uint32_t) tc.dma_len;
        const bool only = tc.op_code == MRC_RDMA_WRITE_ONLY || tc.op_code == MRC_RDMA_WRITE_ONLY_IMM;
        const int payload = (int) tc.udp_len - headerBytes(tc) - tc.pad;
        const bool last = tc.op_code == MRC_RDMA_WRITE_LAST || tc.op_code == MRC_RDMA_WRITE_LAST_IMM;
        if (only) return (uint32_t) std::max(payload, 0);
        if (last) return PMTU + (uint32_t) std::max(payload, 0); // a FIRST of PMTU, then this LAST: it carries what is left
        return 0x100000u;                                        // FIRST / MIDDLE of a 1 MB message
    }

    rxStateRsp buildRxStateRsp(const IbhFsmTestCase& testCase)
    {
        rxStateRsp state(testCase.epsn, 0, testCase.epsn, 0x7);
        state.bitmap  = testCase.bitmap;
        state.lastmap = testCase.lastmap;
        state.immmap  = testCase.immmap;
        state.prevAr  = testCase.prevAr;
        // like a QP setup, except max_rcv_psn which must match the preloaded bitmap
        state.maxRcvPsn = testCase.epsn - 1;
        for (int i = 0; i < MRC_MPR; i++)
            if (testCase.bitmap[i]) state.maxRcvPsn = testCase.epsn + i;
        state.lowestUnsackedPsn = testCase.epsn - 1;
        state.rcvdBytes         = 0;
        state.sackTriggerCnt    = testCase.trig;
        state.valid             = true;
        state.rqmsn = testCase.head ? testCase.head : 1;
        state.recvsPosted = testCase.recvs;
        state.recvsUsed   = testCase.used;

        return state;
    }

    // per-row values that only travel through the module: every row has different ones
    uint32_t rowEntropy(size_t i)   { return 0xE0000000u | (0x100u * i) | 0xC0u; }
    uint16_t rowTimestamp(size_t i) { return 0x7000 + i; }

    // SACK bitmap from the state after the packet (7.5.2.2): bit i = PSN cack + sackOffset + i,
    // cack and everything before it received, cack + 1 + j received if bit j of the window bitmap is set
    ap_uint<64> expectedSackBitmap(const ap_uint<MRC_MPR>& bitmap, uint32_t sackOffset)
    {
        ap_uint<64> b = 0;
        for (int i = 0; i < 64; i++) {
            const uint32_t k = sackOffset + i; // distance from cack
            b[i] = (k == 0) || (k <= MRC_MPR && bitmap[k - 1]);
        }
        return b;
    }

    int popcount(const ap_uint<MRC_MPR>& b) { int n = 0; for (int i = 0; i < MRC_MPR; i++) n += b[i]; return n; }

    // head: RQMSN head of dest_qp in the state table before the packet
    bool checkIbhFsm(RxIbhFsmTestBench& tb, const IbhFsmTestCase& tc, uint16_t head, uint32_t entropy, uint16_t txTimestamp)
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            returnValue = false;
        };
        auto expect = [&](const std::string& field, const ap_uint<MRC_MPR>& got, const ap_uint<MRC_MPR>& exp) {
            if (got != exp) fail(field + " " + got.to_string(16) + " != " + exp.to_string(16));
        };

        //// state table: one read on a cache miss, none on a hit; one write for an accepted packet
        //expect("state table reads",  tb.reads,         tc.exp_read ? 1 : 0);
        // state table: one read per packet; one write for an accepted packet or a duplicate
        expect("state table reads",  tb.reads,         1);
        expect("state table writes", tb.writes.size(), tc.exp_write ? 1 : 0);
        if (tc.exp_write && !tb.writes.empty()) {
            const rxStateReq& w = tb.writes[0];
            expect("write.qpn",                 w.qpn,                  tc.dest_qp & 0xFFFF);
            expect("write.epsn",                w.epsn,                 tc.exp_epsn);
            expect("write.bitmap",              w.bitmap,               tc.exp_bitmap);
            expect("write.lastmap",             w.lastmap,              tc.exp_lastmap);
            expect("write.immmap",              w.immmap,               tc.exp_immmap);
            expect("write.prevAr",              w.prevAr,               tc.exp_prevAr);
            expect("write.maxRcvPsn",           w.maxRcvPsn,            tc.exp_maxRcvPsn);
            expect("write.lowestUnsackedPsn",   w.lowestUnsackedPsn,    tc.exp_lowestUnsackedPsn);
            expect("write.rcvdBytes",           w.rcvdBytes,            tc.exp_rcvdBytes);
            expect("write.sackTriggerCnt",      w.sackTriggerCnt,       tc.exp_sackTriggerCnt);
            if (tc.exp_rqmsn) expect("write.rqmsn", w.rqmsn, tc.exp_rqmsn); 
            expect("write.error", w.error, tc.exp_error);
            if (tc.exp_recvsUsed >= 0) expect("write.recvsUsed", w.recvsUsed, tc.exp_recvsUsed);
        }

        // rx_rsp_check_2_rx_rsp_fsm: accepted packets and duplicates (ackOnly), with msnInc / immInc / ackReq / cack computed and everything else unchanged
        expect("rx_rsp_check_2_rx_rsp_fsm count", tb.rx_rsp_check_2_rx_rsp_fsm.size(), tc.exp_metaOut ? 1 : 0);
        if (tc.exp_metaOut && !tb.rx_rsp_check_2_rx_rsp_fsm.empty()) {
            const ibhMeta m = tb.rx_rsp_check_2_rx_rsp_fsm.read();
            expect("rx_rsp_check_2_rx_rsp_fsm.op_code",       m.op_code,       tc.op_code);
            expect("rx_rsp_check_2_rx_rsp_fsm.partition_key", m.partition_key, tc.partition_key);
            expect("rx_rsp_check_2_rx_rsp_fsm.dest_qp",       m.dest_qp,       tc.dest_qp);
            expect("rx_rsp_check_2_rx_rsp_fsm.psn",           m.psn,           tc.psn);
            expect("rx_rsp_check_2_rx_rsp_fsm.validPSN",      m.validPSN,      true);
            expect("rx_rsp_check_2_rx_rsp_fsm.numPkg",        m.numPkg,        1);
            expect("rx_rsp_check_2_rx_rsp_fsm.ar",            m.ar,            tc.ar);
            expect("rx_rsp_check_2_rx_rsp_fsm.rtx",           m.rtx,           tc.rtx);
            expect("rx_rsp_check_2_rx_rsp_fsm.ts",            m.ts,            tc.ts);
            expect("rx_rsp_check_2_rx_rsp_fsm.msnInc",        m.msnInc,        tc.exp_msnInc);
            expect("rx_rsp_check_2_rx_rsp_fsm.immInc",        m.immInc,        tc.exp_immInc);
            expect("rx_rsp_check_2_rx_rsp_fsm.sackReq",       m.sackReq,       tc.exp_sackReq);
            expect("rx_rsp_check_2_rx_rsp_fsm.ackReq",        m.ackReq,        tc.exp_ackReq);
            expect("rx_rsp_check_2_rx_rsp_fsm.cack",          m.cack,          tc.exp_cack);
            expect("rx_rsp_check_2_rx_rsp_fsm.ackOnly",       m.ackOnly,       tc.exp_ackOnly);
            expect("rx_rsp_check_2_rx_rsp_fsm.rqmsnHead",     m.rqmsnHead,     head); // imm_table completes immInc ImmDts from here
        }

        // rx_rsp_check_2_tx_sched_sack: accepted packets with sackReq, and every duplicate (6.3.1 rule 5, its sackReq is set)
        const bool exp_sack = tc.exp_metaOut && tc.exp_sackReq;
        expect("rx_rsp_check_2_tx_sched_sack count", tb.rx_rsp_check_2_tx_sched_sack.size(), exp_sack ? 1 : 0);
        if (exp_sack && !tb.rx_rsp_check_2_tx_sched_sack.empty()) {
            const sackEvent e = tb.rx_rsp_check_2_tx_sched_sack.read();
            const uint32_t cack = tc.exp_cack;
            expect("sack.qpn",          e.qpn,          tc.dest_qp);
            expect("sack.cack",         e.cack,         cack);
            expect("sack.ackPsnOffset", e.ackPsnOffset, (tc.psn - cack) & 0xFFFF);
            expect("sack.sackOffset",   e.sackOffset,   tc.exp_sackOffset);
            expect("sack.sackBitmap",   e.sackBitmap,   expectedSackBitmap(tc.exp_bitmap, tc.exp_sackOffset));
            expect("sack.entropy",      e.entropy,      entropy);
            expect("sack.m",            e.m,            tc.ecn ? SACK_M_SKIP : SACK_M_NONE);
            expect("sack.pr",           e.pr,           false);
            expect("sack.rtx",          e.rtx,          tc.rtx);
            expect("sack.txTimestamp",  e.txTimestamp,  txTimestamp);
            expect("sack.oooCount",     e.oooCount,     tc.exp_oooCount);
            expect("sack.oooCount = popcount(bitmap)", e.oooCount, popcount(tc.exp_bitmap));
            expect("sack.rcvdBytes",    e.rcvdBytes,    (tc.exp_rcvdBytes + 255) >> 8); // 256 B units, rounded up
        }

        // rx_rsp_check_2_tx_sched_nack: out of the window (Table 7-3) or trimmed (7.5.3). Only a trimmed NACK carries the UDP length (7.5.5.6)
        expect("rx_rsp_check_2_tx_sched_nack count", tb.rx_rsp_check_2_tx_sched_nack.size(), tc.exp_nack ? 1 : 0);
        if (tc.exp_nack && !tb.rx_rsp_check_2_tx_sched_nack.empty()) {
            const nackEvent e = tb.rx_rsp_check_2_tx_sched_nack.read();
            const bool trimNack = tc.exp_nack == NACK_TRIMMED || tc.exp_nack == NACK_TRIMMED_LASTHOP;
            expect("nack.qpn",         e.qpn,         tc.dest_qp);
            expect("nack.psn",         e.psn,         tc.psn);
            expect("nack.reason",      e.reason,      tc.exp_nack);
            expect("nack.entropy",     e.entropy,     entropy);
            expect("nack.rtx",         e.rtx,         tc.rtx);
            expect("nack.txTimestamp", e.txTimestamp, txTimestamp);
            expect("nack.udpLen",      e.udpLen,      trimNack ? tc.udp_len : 0);
        }

        // rx_rsp_check_2_rx_ack_merge: NAKs (Invalid Request, Remote Access, Remote Operational Error). A duplicate's ACK is in rx_rsp_check_2_rx_rsp_fsm
        expect("event count", tb.rx_rsp_check_2_rx_ack_merge.size(), tc.exp_event ? 1 : 0);
        if (tc.exp_event && !tb.rx_rsp_check_2_rx_ack_merge.empty()) {
            const ackEvent e = tb.rx_rsp_check_2_rx_ack_merge.read();
            expect("event.qpn",      e.qpn,      tc.dest_qp);
            expect("event.psn",      e.psn,      tc.exp_event_psn);
            expect("event.validPsn", e.validPsn, true);
            expect("event.isNak",    e.isNak,    tc.exp_nak != 0);
            if (tc.exp_nak) expect("event.nakCode", e.nakCode, tc.exp_nak);
        }

        // drop decision: one value on each stream for every packet
        expect("rx_rsp_check_2_rx_rsp_drop count", tb.rx_rsp_check_2_rx_rsp_drop.size(), 1);
        if (!tb.rx_rsp_check_2_rx_rsp_drop.empty()) expect("rx_rsp_check_2_rx_rsp_drop", tb.rx_rsp_check_2_rx_rsp_drop.read(), tc.exp_drop);
        expect("rx_rsp_check_2_rx_rsp_length count", tb.rx_rsp_check_2_rx_rsp_length.size(), 1);
        if (!tb.rx_rsp_check_2_rx_rsp_length.empty()) {
            const fwdPolicy p = tb.rx_rsp_check_2_rx_rsp_length.read();
            expect("fwdPolicy.isDrop",  p.isDrop,  tc.exp_isDrop);
            expect("fwdPolicy.ackOnly", p.ackOnly, false);
        }
        expect("regInvalidPsnDropCount", tb.regInvalidPsnDropCount, tc.exp_regInvalidPsnDropCount);

        // both inputs consumed
        if (!tb.rx_parse_bth_2_rx_rsp_check.empty())         fail("rx_parse_bth_2_rx_rsp_check not consumed");
        if (!tb.rx_rsp_parse_reth_2_rx_rsp_check.empty())    fail("rx_rsp_parse_reth_2_rx_rsp_check not consumed");
        if (!tb.state_table_2_rx_rsp_check.empty()) fail("state_table_2_rx_rsp_check not consumed");
        if (!tb.rx_route_meta_2_rx_rsp_check.empty())      fail("rx_route_meta_2_rx_rsp_check not consumed");

        // whatever is left must not leak into the next test case
        while (!tb.rx_rsp_check_2_rx_rsp_fsm.empty())         tb.rx_rsp_check_2_rx_rsp_fsm.read();
        while (!tb.rx_rsp_check_2_rx_ack_merge.empty())    tb.rx_rsp_check_2_rx_ack_merge.read();
        while (!tb.rx_rsp_check_2_tx_sched_sack.empty())         tb.rx_rsp_check_2_tx_sched_sack.read();
        while (!tb.rx_rsp_check_2_tx_sched_nack.empty())         tb.rx_rsp_check_2_tx_sched_nack.read();
        while (!tb.rx_rsp_check_2_rx_rsp_drop.empty())     tb.rx_rsp_check_2_rx_rsp_drop.read();
        while (!tb.rx_rsp_check_2_rx_rsp_length.empty()) tb.rx_rsp_check_2_rx_rsp_length.read();
        while (!tb.rx_parse_bth_2_rx_rsp_check.empty())          tb.rx_parse_bth_2_rx_rsp_check.read();
        while (!tb.rx_route_meta_2_rx_rsp_check.empty())       tb.rx_route_meta_2_rx_rsp_check.read();
        while (!tb.rx_rsp_parse_reth_2_rx_rsp_check.empty())     tb.rx_rsp_parse_reth_2_rx_rsp_check.read();
        while (!tb.state_table_2_rx_rsp_check.empty())  tb.state_table_2_rx_rsp_check.read();
        tb.reads = 0;
        tb.writes.clear();

        return returnValue;
    }

    #define BIT(i) (ap_uint<MRC_MPR>(1) << (i))
    #define ALL_BUT_0 (~ap_uint<MRC_MPR>(1))
    #define ODD_BITS ap_uint<MRC_MPR>("0xAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA")


    // bit i of the maps is psn epsn + i. The state persists between rows (bench state table), so the rows must stay in this order
    // accepted packets: drop false, policy (false, false).
    // duplicates (bit already set or behind epsn): payload dropped, policy (false, false), ackOnly meta with cack epsn - 1, state written back (rcvd_bytes counted, sack_trigger_cnt reset)
    // out of window (epsn + 128 or more ahead): a Write of a valid QP is NACKed PSN_OOR_WINDOW (Table 7-3), drop, policy (true, false), nothing written.
    // preloaded QPs start like after a QP setup: lowest_unsacked_psn = epsn - 1, counters 0, max_rcv_psn from the bitmap.
    // rows: designated initializers in the order of IbhFsmTestCase, a field that is not listed is 0 / false.
    // one line per group: packet, preloaded state, expected state write, expected rx_rsp_check_2_rx_rsp_fsm, expected event and drop
    const IbhFsmTestCase ibhFsmTestCases[] = {
        {.name = "RSP CHECK 01 in order ONLY a", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x100, .ar = true, .udp_len = 1080,
         .preload = true, .epsn = 0x100,
         .exp_write = true, .exp_epsn = 0x101, .exp_maxRcvPsn = 0x100, .exp_lowestUnsackedPsn = 0x140, .exp_rcvdBytes = 1120,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x100},
        {.name = "RSP CHECK 02 in order ONLY rtx", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0x1234, .dest_qp = 1, .psn = 0x101, .rtx = true, .ts = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x102, .exp_maxRcvPsn = 0x101, .exp_lowestUnsackedPsn = 0x141, .exp_rcvdBytes = 2240,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_cack = 0x101},
        {.name = "RSP CHECK 03 ahead +3 LAST a", .op_code = MRC_RDMA_WRITE_LAST, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x105, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x102, .exp_bitmap = BIT(3), .exp_lastmap = BIT(3), .exp_prevAr = true, .exp_maxRcvPsn = 0x105, .exp_lowestUnsackedPsn = 0x141, .exp_rcvdBytes = 3360,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_sackReq = true, .exp_cack = 0x101, .exp_oooCount = 1},
        {.name = "RSP CHECK 04 ahead +1 FIRST", .op_code = MRC_RDMA_WRITE_FIRST, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x103, .udp_len = 4140,
         .exp_write = true, .exp_epsn = 0x102, .exp_bitmap = BIT(1)|BIT(3), .exp_lastmap = BIT(3), .exp_prevAr = true, .exp_maxRcvPsn = 0x105, .exp_lowestUnsackedPsn = 0x103, .exp_rcvdBytes = 7540, .exp_sackTriggerCnt = 4096,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x101, .exp_oooCount = 2},
        {.name = "RSP CHECK 05 ahead +2 MIDDLE", .op_code = MRC_RDMA_WRITE_MIDDLE, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x104, .udp_len = 4140,
         .exp_write = true, .exp_epsn = 0x102, .exp_bitmap = BIT(1)|BIT(2)|BIT(3), .exp_lastmap = BIT(3), .exp_prevAr = true, .exp_maxRcvPsn = 0x105, .exp_lowestUnsackedPsn = 0x103, .exp_rcvdBytes = 11720, .exp_sackTriggerCnt = 8192,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x101, .exp_oooCount = 3},
        // a duplicate is not length checked: 06 is a 1036 byte MIDDLE (not PMTU) and is still acknowledged as a duplicate
        {.name = "RSP CHECK 06 duplicate in window", .op_code = MRC_RDMA_WRITE_MIDDLE, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x104, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x102, .exp_bitmap = BIT(1)|BIT(2)|BIT(3), .exp_lastmap = BIT(3), .exp_prevAr = true, .exp_maxRcvPsn = 0x105, .exp_lowestUnsackedPsn = 0x141, .exp_rcvdBytes = 12840,
         .exp_metaOut = true, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x101,
         .exp_oooCount = 3,
         .exp_drop = true, .exp_ackOnly = true, .exp_regInvalidPsnDropCount = 1},
        {.name = "RSP CHECK 07 hole filled", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x102, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x106, .exp_maxRcvPsn = 0x105, .exp_lowestUnsackedPsn = 0x145, .exp_rcvdBytes = 13960,
         .exp_metaOut = true, .exp_msnInc = 2, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x105,
         .exp_regInvalidPsnDropCount = 1},
        {.name = "RSP CHECK 08 behind by 1", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x105, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x106, .exp_maxRcvPsn = 0x105, .exp_lowestUnsackedPsn = 0x145, .exp_rcvdBytes = 15080,
         .exp_metaOut = true, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x105,
         .exp_drop = true, .exp_ackOnly = true, .exp_regInvalidPsnDropCount = 2},
        {.name = "RSP CHECK 09 far behind", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x6, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x106, .exp_maxRcvPsn = 0x105, .exp_lowestUnsackedPsn = 0x145, .exp_rcvdBytes = 16200,
         .exp_metaOut = true, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x105,
         .exp_drop = true, .exp_ackOnly = true, .exp_regInvalidPsnDropCount = 3},
        {.name = "RSP CHECK 10 epsn + 128", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x186, .ar = true, .udp_len = 1080,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 4, .exp_nack = NACK_PSN_OOR_WINDOW},
        {.name = "RSP CHECK 11 far ahead", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x500000, .ar = true, .udp_len = 1080,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 5, .exp_nack = NACK_PSN_OOR_WINDOW},
        {.name = "RSP CHECK 12 epsn + 127 ONLY a", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x185, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x106, .exp_bitmap = BIT(127), .exp_lastmap = BIT(127), .exp_prevAr = true, .exp_maxRcvPsn = 0x185, .exp_lowestUnsackedPsn = 0x185, .exp_rcvdBytes = 17320,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_sackReq = true, .exp_cack = 0x105, .exp_sackOffset = 64, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 5},
        {.name = "RSP CHECK 13 QP2 ONLY a", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 2, .psn = 0x200, .ar = true, .udp_len = 1080,
         .preload = true, .epsn = 0x200, .recvs = 2,
         .exp_write = true, .exp_epsn = 0x201, .exp_maxRcvPsn = 0x200, .exp_lowestUnsackedPsn = 0x240, .exp_rcvdBytes = 1120,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x200,
         .exp_regInvalidPsnDropCount = 5},
        {.name = "RSP CHECK 14 QP2 ONLY IMM", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 2, .psn = 0x201, .udp_len = 1080, .rqmsn = 1,
         .exp_write = true, .exp_epsn = 0x202, .exp_maxRcvPsn = 0x201, .exp_lowestUnsackedPsn = 0x240, .exp_rcvdBytes = 2240, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 2,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_immInc = 1, .exp_cack = 0x201,
         .exp_regInvalidPsnDropCount = 5},
        {.name = "RSP CHECK 15 QP2 LAST IMM", .op_code = MRC_RDMA_WRITE_LAST_IMM, .partition_key = 0xFFFF, .dest_qp = 2, .psn = 0x202, .udp_len = 1080, .rqmsn = 2,
         .exp_write = true, .exp_epsn = 0x203, .exp_maxRcvPsn = 0x202, .exp_lowestUnsackedPsn = 0x240, .exp_rcvdBytes = 3360, .exp_sackTriggerCnt = 2064, .exp_rqmsn = 3, .exp_recvsUsed = 2,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_immInc = 1, .exp_cack = 0x202,
         .exp_regInvalidPsnDropCount = 5},
        {.name = "RSP CHECK 16 QP1 again", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x106, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x107, .exp_bitmap = BIT(126), .exp_lastmap = BIT(126), .exp_prevAr = true, .exp_maxRcvPsn = 0x185, .exp_lowestUnsackedPsn = 0x185, .exp_rcvdBytes = 18440,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x106, .exp_sackOffset = 63, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 5},
        {.name = "RSP CHECK 17 QP1 AR still pending", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 1, .psn = 0x107, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x108, .exp_bitmap = BIT(125), .exp_lastmap = BIT(125), .exp_prevAr = true, .exp_maxRcvPsn = 0x185, .exp_lowestUnsackedPsn = 0x185, .exp_rcvdBytes = 19560, .exp_sackTriggerCnt = 1036,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x107, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 5},
        {.name = "RSP CHECK 18 wrap +2", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 3, .psn = 0x0, .udp_len = 1080,
         .preload = true, .epsn = 0xFFFFFE,
         .exp_write = true, .exp_epsn = 0xFFFFFE, .exp_bitmap = BIT(2), .exp_lastmap = BIT(2), .exp_lowestUnsackedPsn = 0xFFFFFD, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0xFFFFFD, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 5},
        {.name = "RSP CHECK 19 wrap +1", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 3, .psn = 0xFFFFFF, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0xFFFFFE, .exp_bitmap = BIT(1)|BIT(2), .exp_lastmap = BIT(1)|BIT(2), .exp_lowestUnsackedPsn = 0xFFFFFD, .exp_rcvdBytes = 2240, .exp_sackTriggerCnt = 2072,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0xFFFFFD, .exp_oooCount = 2,
         .exp_regInvalidPsnDropCount = 5},
        {.name = "RSP CHECK 20 wrap hole filled", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 3, .psn = 0xFFFFFE, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x1, .exp_rcvdBytes = 3360, .exp_sackTriggerCnt = 3108,
         .exp_metaOut = true, .exp_msnInc = 3, .exp_cack = 0x0,
         .exp_regInvalidPsnDropCount = 5},
        {.name = "RSP CHECK 21 wrap duplicate", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 3, .psn = 0xFFFFFF, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x1, .exp_lowestUnsackedPsn = 0x40, .exp_rcvdBytes = 4480, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x0,
         .exp_drop = true, .exp_ackOnly = true, .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 22 full window", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 4, .psn = 0x1000, .udp_len = 1080,
         .preload = true, .epsn = 0x1000, .bitmap = ALL_BUT_0, .lastmap = ALL_BUT_0, .immmap = ODD_BITS, .prevAr = true, .recvs = 64,
         .exp_write = true, .exp_epsn = 0x1080, .exp_maxRcvPsn = 0x107F, .exp_lowestUnsackedPsn = 0x10BF, .exp_rcvdBytes = 1120, .exp_rqmsn = 65, .exp_recvsUsed = 64,
         .exp_metaOut = true, .exp_msnInc = 128, .exp_immInc = 64, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x107F,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 23 QP setup again", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 4, .psn = 0x2000, .ar = true, .udp_len = 1080,
         .preload = true, .epsn = 0x2000,
         .exp_write = true, .exp_epsn = 0x2001, .exp_maxRcvPsn = 0x2000, .exp_lowestUnsackedPsn = 0x2040, .exp_rcvdBytes = 1120, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x2000,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 24 small pkt counts 1KB", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 5, .psn = 0x500, .udp_len = 100,
         .preload = true, .epsn = 0x500,
         .exp_write = true, .exp_epsn = 0x501, .exp_maxRcvPsn = 0x500, .exp_lowestUnsackedPsn = 0x500, .exp_rcvdBytes = 140, .exp_sackTriggerCnt = 1024,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x500,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 25 PMTU pkt counts payload", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 5, .psn = 0x501, .udp_len = 4140,
         .exp_write = true, .exp_epsn = 0x502, .exp_maxRcvPsn = 0x501, .exp_lowestUnsackedPsn = 0x501, .exp_rcvdBytes = 4320, .exp_sackTriggerCnt = 5120,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x501,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 26 PMTU pkt, cnt below thr", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 5, .psn = 0x502, .udp_len = 4140,
         .exp_write = true, .exp_epsn = 0x503, .exp_maxRcvPsn = 0x502, .exp_lowestUnsackedPsn = 0x502, .exp_rcvdBytes = 8500, .exp_sackTriggerCnt = 9216,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x502,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 27 rtx triggers SACK", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 5, .psn = 0x503, .rtx = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x504, .exp_maxRcvPsn = 0x503, .exp_lowestUnsackedPsn = 0x543, .exp_rcvdBytes = 9620,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_cack = 0x503,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 28 +10 no AR", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 6, .psn = 0x60A, .udp_len = 1080,
         .preload = true, .epsn = 0x600,
         .exp_write = true, .exp_epsn = 0x600, .exp_bitmap = BIT(10), .exp_lastmap = BIT(10), .exp_maxRcvPsn = 0x60A, .exp_lowestUnsackedPsn = 0x5FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x5FF, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 29 +100 AR", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 6, .psn = 0x664, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x600, .exp_bitmap = BIT(10)|BIT(100), .exp_lastmap = BIT(10)|BIT(100), .exp_prevAr = true, .exp_maxRcvPsn = 0x664, .exp_lowestUnsackedPsn = 0x63F, .exp_rcvdBytes = 2240,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_sackReq = true, .exp_cack = 0x5FF, .exp_oooCount = 2,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 30 +101 AR right edge", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 6, .psn = 0x665, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x600, .exp_bitmap = BIT(10)|BIT(100)|BIT(101), .exp_lastmap = BIT(10)|BIT(100)|BIT(101), .exp_prevAr = true, .exp_maxRcvPsn = 0x665, .exp_lowestUnsackedPsn = 0x665, .exp_rcvdBytes = 3360,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_sackReq = true, .exp_cack = 0x5FF, .exp_sackOffset = 38, .exp_oooCount = 3,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 31 +5 below lowest", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 6, .psn = 0x605, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x600, .exp_bitmap = BIT(5)|BIT(10)|BIT(100)|BIT(101), .exp_lastmap = BIT(5)|BIT(10)|BIT(100)|BIT(101), .exp_prevAr = true, .exp_maxRcvPsn = 0x665, .exp_lowestUnsackedPsn = 0x605, .exp_rcvdBytes = 4480, .exp_sackTriggerCnt = 1036,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x5FF, .exp_oooCount = 4,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 32 +0 cack advances", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 6, .psn = 0x600, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x601, .exp_bitmap = BIT(4)|BIT(9)|BIT(99)|BIT(100), .exp_lastmap = BIT(4)|BIT(9)|BIT(99)|BIT(100), .exp_prevAr = true, .exp_maxRcvPsn = 0x665, .exp_lowestUnsackedPsn = 0x605, .exp_rcvdBytes = 5600, .exp_sackTriggerCnt = 2072,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x600, .exp_oooCount = 4,
         .exp_regInvalidPsnDropCount = 6},
        {.name = "RSP CHECK 33 duplicate resets cnt", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 6, .psn = 0x605, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x601, .exp_bitmap = BIT(4)|BIT(9)|BIT(99)|BIT(100), .exp_lastmap = BIT(4)|BIT(9)|BIT(99)|BIT(100), .exp_prevAr = true, .exp_maxRcvPsn = 0x665, .exp_lowestUnsackedPsn = 0x645, .exp_rcvdBytes = 6720,
         .exp_metaOut = true, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x600,
         .exp_sackOffset = 5, .exp_oooCount = 4,
         .exp_drop = true, .exp_ackOnly = true, .exp_regInvalidPsnDropCount = 7},
        {.name = "RSP CHECK 34 TSETH is not payload", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 5, .psn = 0x504, .ts = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0x505, .exp_maxRcvPsn = 0x504, .exp_lowestUnsackedPsn = 0x543, .exp_rcvdBytes = 10740, .exp_sackTriggerCnt = 1032,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x504,
         .exp_regInvalidPsnDropCount = 7},
        // two WriteIMMs ahead of a hole are marked in immmap but not completed; the FIRST that closes the hole completes both
        {.name = "RSP CHECK 35 +2 LAST IMM", .op_code = MRC_RDMA_WRITE_LAST_IMM, .partition_key = 0xFFFF, .dest_qp = 7, .psn = 0x702, .udp_len = 1080, .rqmsn = 2,
         .preload = true, .epsn = 0x700, .recvs = 2,
         .exp_write = true, .exp_epsn = 0x700, .exp_bitmap = BIT(2), .exp_lastmap = BIT(2), .exp_immmap = BIT(2), .exp_maxRcvPsn = 0x702, .exp_lowestUnsackedPsn = 0x6FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x6FF, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 7},
        {.name = "RSP CHECK 36 +1 ONLY IMM", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 7, .psn = 0x701, .udp_len = 1080, .rqmsn = 1,
         .exp_write = true, .exp_epsn = 0x700, .exp_bitmap = BIT(1)|BIT(2), .exp_lastmap = BIT(1)|BIT(2), .exp_immmap = BIT(1)|BIT(2), .exp_maxRcvPsn = 0x702, .exp_lowestUnsackedPsn = 0x6FF, .exp_rcvdBytes = 2240, .exp_sackTriggerCnt = 2064, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x6FF, .exp_oooCount = 2,
         .exp_regInvalidPsnDropCount = 7},
        {.name = "RSP CHECK 37 +0 FIRST closes hole", .op_code = MRC_RDMA_WRITE_FIRST, .partition_key = 0xFFFF, .dest_qp = 7, .psn = 0x700, .udp_len = 4140,
         .exp_write = true, .exp_epsn = 0x703, .exp_maxRcvPsn = 0x702, .exp_lowestUnsackedPsn = 0x702, .exp_rcvdBytes = 6420, .exp_sackTriggerCnt = 6160, .exp_rqmsn = 3, .exp_recvsUsed = 2,
         .exp_metaOut = true, .exp_msnInc = 2, .exp_immInc = 2, .exp_cack = 0x702,
         .exp_regInvalidPsnDropCount = 7},
        // max_wimm_inflight (MRC_MAX_WIMM = 32): a WriteIMM fits only with RQMSN head .. head + 31 (6.3.3). Beyond it: NAK Invalid Request
        // with the packet psn, packet dropped, state written back unchanged (counters apart) with error = true (Table 6-15)
        {.name = "RSP CHECK 38 IMM head + 31", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 8, .psn = 0x801, .udp_len = 1080, .rqmsn = 32,
         .preload = true, .epsn = 0x800,
         .exp_write = true, .exp_epsn = 0x800, .exp_bitmap = BIT(1), .exp_lastmap = BIT(1), .exp_immmap = BIT(1), .exp_maxRcvPsn = 0x801, .exp_lowestUnsackedPsn = 0x7FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x7FF, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 7},
        {.name = "RSP CHECK 39 IMM head + 32 NAK", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 8, .psn = 0x802, .ar = true, .udp_len = 1080, .rqmsn = 33,
         .exp_write = true, .exp_epsn = 0x800, .exp_bitmap = BIT(1), .exp_lastmap = BIT(1), .exp_immmap = BIT(1), .exp_maxRcvPsn = 0x801, .exp_lowestUnsackedPsn = 0x7FF, .exp_rcvdBytes = 2240, .exp_sackTriggerCnt = 2064, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x802, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 7},
        // the same across the 16-bit RQMSN wrap: head 0xFFF0, head + 31 = 0x000F
        {.name = "RSP CHECK 40 IMM wrap head + 31", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 9, .psn = 0x901, .udp_len = 1080, .rqmsn = 0x000F,
         .preload = true, .epsn = 0x900, .head = 0xFFF0,
         .exp_write = true, .exp_epsn = 0x900, .exp_bitmap = BIT(1), .exp_lastmap = BIT(1), .exp_immmap = BIT(1), .exp_maxRcvPsn = 0x901, .exp_lowestUnsackedPsn = 0x8FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 0xFFF0,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x8FF, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 7},
        {.name = "RSP CHECK 41 IMM wrap head + 32 NAK", .op_code = MRC_RDMA_WRITE_LAST_IMM, .partition_key = 0xFFFF, .dest_qp = 9, .psn = 0x902, .udp_len = 1080, .rqmsn = 0x0010,
         .exp_write = true, .exp_epsn = 0x900, .exp_bitmap = BIT(1), .exp_lastmap = BIT(1), .exp_immmap = BIT(1), .exp_maxRcvPsn = 0x901, .exp_lowestUnsackedPsn = 0x8FF, .exp_rcvdBytes = 2240, .exp_sackTriggerCnt = 2064, .exp_rqmsn = 0xFFF0, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x902, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 7},
        // a retransmitted WriteIMM already completed (RQMSN 1 behind head 3) is a duplicate, not a NAK
        {.name = "RSP CHECK 42 old IMM duplicate", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 2, .psn = 0x201, .udp_len = 1080, .rqmsn = 1,
         .exp_write = true, .exp_epsn = 0x203, .exp_maxRcvPsn = 0x202, .exp_lowestUnsackedPsn = 0x242, .exp_rcvdBytes = 4480, .exp_rqmsn = 3,
         .exp_metaOut = true, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x202,
         .exp_drop = true, .exp_ackOnly = true, .exp_regInvalidPsnDropCount = 8},
        // receive WQEs: every WriteIMM completion consumes one. A packet that completes more WriteIMMs than the receives left:
        // NAK Remote Operational Error with the PSN of the first released WriteIMM that finds no receive WQE (the packet psn when it is the
        // only one), packet dropped, no rx_rsp_check_2_rx_rsp_fsm, none of its completions released, QP to ERROR (6.3.3, Table 6-15)
        {.name = "RSP CHECK 43 IMM ahead of hole, 1 recv", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 10, .psn = 0xA01, .udp_len = 1080, .rqmsn = 2,
         .preload = true, .epsn = 0xA00, .recvs = 1,
         .exp_write = true, .exp_epsn = 0xA00, .exp_bitmap = BIT(1), .exp_lastmap = BIT(1), .exp_immmap = BIT(1), .exp_maxRcvPsn = 0xA01, .exp_lowestUnsackedPsn = 0x9FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 1, .exp_recvsUsed = 0,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x9FF, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 8},
        {.name = "RSP CHECK 44 IMM closes hole, 2 cpl 1 recv", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 10, .psn = 0xA00, .udp_len = 1080, .rqmsn = 1,
         .exp_write = true, .exp_epsn = 0xA02, .exp_maxRcvPsn = 0xA01, .exp_lowestUnsackedPsn = 0xA01, .exp_rcvdBytes = 2240, .exp_sackTriggerCnt = 2064, .exp_rqmsn = 3, .exp_error = true, .exp_recvsUsed = 0,
         .exp_event = true, .exp_event_psn = 0xA01, .exp_nak = AETH_NAK_REMOTE_OP_ERR, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 8},
        {.name = "RSP CHECK 45 plain ONLY, no recv", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 11, .psn = 0xB00, .udp_len = 1080,
         .preload = true, .epsn = 0xB00,
         .exp_write = true, .exp_epsn = 0xB01, .exp_maxRcvPsn = 0xB00, .exp_lowestUnsackedPsn = 0xB00, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_recvsUsed = 0,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0xB00,
         .exp_regInvalidPsnDropCount = 8},
        {.name = "RSP CHECK 46 ONLY IMM, no recv", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 11, .psn = 0xB01, .udp_len = 1080, .rqmsn = 1,
         .exp_write = true, .exp_epsn = 0xB02, .exp_maxRcvPsn = 0xB01, .exp_lowestUnsackedPsn = 0xB01, .exp_rcvdBytes = 2240, .exp_sackTriggerCnt = 2068, .exp_rqmsn = 2, .exp_error = true, .exp_recvsUsed = 0,
         .exp_event = true, .exp_event_psn = 0xB01, .exp_nak = AETH_NAK_REMOTE_OP_ERR, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 8},
        // the counters wrap at 16 bits: posted 0x0001, used 0xFFFF is 2 receives available. A post served between two packets
        // (only resp_recvs_posted changes) is seen by the next one
        {.name = "RSP CHECK 47 IMM, used wraps", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 12, .psn = 0xC00, .udp_len = 1080, .rqmsn = 1,
         .preload = true, .epsn = 0xC00, .recvs = 0x0001, .used = 0xFFFF,
         .exp_write = true, .exp_epsn = 0xC01, .exp_maxRcvPsn = 0xC00, .exp_lowestUnsackedPsn = 0xC00, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 2, .exp_recvsUsed = 0x0000,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_immInc = 1, .exp_cack = 0xC00,
         .exp_regInvalidPsnDropCount = 8},
        {.name = "RSP CHECK 48 IMM, last recv", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 12, .psn = 0xC01, .udp_len = 1080, .rqmsn = 2,
         .exp_write = true, .exp_epsn = 0xC02, .exp_maxRcvPsn = 0xC01, .exp_lowestUnsackedPsn = 0xC01, .exp_rcvdBytes = 2240, .exp_sackTriggerCnt = 2064, .exp_rqmsn = 3, .exp_recvsUsed = 0x0001,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_immInc = 1, .exp_cack = 0xC01,
         .exp_regInvalidPsnDropCount = 8},
        {.name = "RSP CHECK 49 post 1, IMM", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 12, .psn = 0xC02, .udp_len = 1080, .rqmsn = 3,
         .post = 1,
         .exp_write = true, .exp_epsn = 0xC03, .exp_maxRcvPsn = 0xC02, .exp_lowestUnsackedPsn = 0xC02, .exp_rcvdBytes = 3360, .exp_sackTriggerCnt = 3096, .exp_rqmsn = 4, .exp_recvsUsed = 0x0002,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_immInc = 1, .exp_cack = 0xC02,
         .exp_regInvalidPsnDropCount = 8},
        {.name = "RSP CHECK 50 IMM, posted == used NAK", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 12, .psn = 0xC03, .udp_len = 1080, .rqmsn = 4,
         .exp_write = true, .exp_epsn = 0xC04, .exp_maxRcvPsn = 0xC03, .exp_lowestUnsackedPsn = 0xC03, .exp_rcvdBytes = 4480, .exp_sackTriggerCnt = 4128, .exp_rqmsn = 5, .exp_error = true, .exp_recvsUsed = 0x0002,
         .exp_event = true, .exp_event_psn = 0xC03, .exp_nak = AETH_NAK_REMOTE_OP_ERR, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 8},
        // ECN CE marked: SACK with m = SKIP (7.5.2.1), not a Transport ACK
        {.name = "RSP CHECK 51 ECN triggers SACK m=1", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 13, .psn = 0xD00, .ecn = true, .udp_len = 1080,
         .preload = true, .epsn = 0xD00,
         .exp_write = true, .exp_epsn = 0xD01, .exp_maxRcvPsn = 0xD00, .exp_lowestUnsackedPsn = 0xD40, .exp_rcvdBytes = 1120,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_cack = 0xD00,
         .exp_regInvalidPsnDropCount = 8},
        // lowest_unsacked_psn only moves back to a lower PSN for packets that do not send a SACK (7.5.2):
        // 52 opens a window 0xE50 ahead, 53 (AR) is SACKed and rotates lowest to 0xE3F, 54 (AR, below lowest) must not move it back to 0xE02
        {.name = "RSP CHECK 52 +0x50 no AR", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 14, .psn = 0xE50, .udp_len = 1080,
         .preload = true, .epsn = 0xE00,
         .exp_write = true, .exp_epsn = 0xE00, .exp_bitmap = BIT(0x50), .exp_lastmap = BIT(0x50), .exp_maxRcvPsn = 0xE50, .exp_lowestUnsackedPsn = 0xDFF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0xDFF,
         .exp_regInvalidPsnDropCount = 8},
        {.name = "RSP CHECK 53 +1 AR", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 14, .psn = 0xE01, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0xE00, .exp_bitmap = BIT(1)|BIT(0x50), .exp_lastmap = BIT(1)|BIT(0x50), .exp_prevAr = true, .exp_maxRcvPsn = 0xE50, .exp_lowestUnsackedPsn = 0xE3F, .exp_rcvdBytes = 2240,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_sackReq = true, .exp_cack = 0xDFF, .exp_sackOffset = 0, .exp_oooCount = 2,
         .exp_regInvalidPsnDropCount = 8},
        {.name = "RSP CHECK 54 +2 AR below lowest", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 14, .psn = 0xE02, .ar = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0xE00, .exp_bitmap = BIT(1)|BIT(2)|BIT(0x50), .exp_lastmap = BIT(1)|BIT(2)|BIT(0x50), .exp_prevAr = true, .exp_maxRcvPsn = 0xE50, .exp_lowestUnsackedPsn = 0xE50, .exp_rcvdBytes = 3360,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_sackReq = true, .exp_cack = 0xDFF, .exp_sackOffset = 0x11, .exp_oooCount = 3,
         .exp_regInvalidPsnDropCount = 8},
        // ECN CE on QP 13 (after row 51: epsn 0xD01, lowest 0xD40). CE is a trigger of its own and sets m = SKIP on whatever SACK
        // the packet sends: a duplicate, a packet ahead of a hole, a packet that also has a / rtx
        {.name = "RSP CHECK 55 ECN duplicate m=1", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 13, .psn = 0xD00, .ecn = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0xD01, .exp_maxRcvPsn = 0xD00, .exp_lowestUnsackedPsn = 0xD40, .exp_rcvdBytes = 2240,
         .exp_metaOut = true, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0xD00,
         .exp_drop = true, .exp_ackOnly = true, .exp_regInvalidPsnDropCount = 9},
        {.name = "RSP CHECK 56 ECN +2 ahead of hole", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 13, .psn = 0xD03, .ecn = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0xD01, .exp_bitmap = BIT(2), .exp_lastmap = BIT(2), .exp_maxRcvPsn = 0xD03, .exp_lowestUnsackedPsn = 0xD40, .exp_rcvdBytes = 3360,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_sackReq = true, .exp_cack = 0xD00, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 9},
        {.name = "RSP CHECK 57 ECN + a + rtx", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 13, .psn = 0xD01, .ar = true, .rtx = true, .ecn = true, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0xD02, .exp_bitmap = BIT(1), .exp_lastmap = BIT(1), .exp_prevAr = true, .exp_maxRcvPsn = 0xD03, .exp_lowestUnsackedPsn = 0xD41, .exp_rcvdBytes = 4480,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0xD01, .exp_oooCount = 1,
         .exp_regInvalidPsnDropCount = 9},
        // CE (and a) on packets dropped without touching the state: no SACK (58 is NACKed). 59 has an old PSN: with a new one it is NAKed (row 87)
        {.name = "RSP CHECK 58 ECN out of window", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 13, .psn = 0xD82, .ar = true, .ecn = true, .udp_len = 1080,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10, .exp_nack = NACK_PSN_OOR_WINDOW},
        {.name = "RSP CHECK 59 ECN unsupported opcode, old PSN", .op_code = MRC_EP_REQ, .partition_key = 0xFFFF, .dest_qp = 13, .psn = 0xD00, .ar = true, .ecn = true, .udp_len = 1080,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 60 ECN 24-bit QPN aliasing QP 13", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 0x01000D, .psn = 0xD02, .ar = true, .ecn = true, .udp_len = 1080,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        // 58-60 left QP 13 alone (rcvd_bytes 4480 + 1120): 0xD02 closes the hole up to max_rcv_psn with the AR of 57 pending
        {.name = "RSP CHECK 61 QP 13 untouched, AR done", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 13, .psn = 0xD02, .udp_len = 1080,
         .exp_write = true, .exp_epsn = 0xD04, .exp_maxRcvPsn = 0xD03, .exp_lowestUnsackedPsn = 0xD43, .exp_rcvdBytes = 5600,
         .exp_metaOut = true, .exp_msnInc = 2, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0xD03,
         .exp_regInvalidPsnDropCount = 10},
        // CE and a on a WriteIMM dropped for no receive WQE: NAK Remote Operational Error, the SACK is dropped with the packet
        {.name = "RSP CHECK 62 ECN + a, no recv", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 15, .psn = 0xF00, .ar = true, .ecn = true, .udp_len = 1080, .rqmsn = 1,
         .preload = true, .epsn = 0xF00,
         .exp_write = true, .exp_epsn = 0xF01, .exp_maxRcvPsn = 0xF00, .exp_lowestUnsackedPsn = 0xF00, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 2, .exp_error = true, .exp_recvsUsed = 0,
         .exp_event = true, .exp_event_psn = 0xF00, .exp_nak = AETH_NAK_REMOTE_OP_ERR, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        // sack_trigger_cnt > MRC_SACK_GEN_THRESHOLD is strict: 12288 + a PMTU payload = exactly 16384 sends nothing, the next packet does
        {.name = "RSP CHECK 63 trigger cnt == thr", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 17, .psn = 0x1100, .udp_len = 4140,
         .preload = true, .epsn = 0x1100, .trig = MRC_SACK_GEN_THRESHOLD - 4096,
         .exp_write = true, .exp_epsn = 0x1101, .exp_maxRcvPsn = 0x1100, .exp_lowestUnsackedPsn = 0x1100, .exp_rcvdBytes = 4180, .exp_sackTriggerCnt = MRC_SACK_GEN_THRESHOLD,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x1100,
         .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 64 trigger cnt thr + 1024", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 17, .psn = 0x1101, .udp_len = 100,
         .exp_write = true, .exp_epsn = 0x1102, .exp_maxRcvPsn = 0x1101, .exp_lowestUnsackedPsn = 0x1141, .exp_rcvdBytes = 4320,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_cack = 0x1101,
         .exp_regInvalidPsnDropCount = 10},
        // Length errors (Table 6-14 2 and 3, "Same as RC"), only on a new PSN: NAK Invalid Request with the packet PSN, packet dropped,
        // no rx_rsp_check_2_rx_rsp_fsm and no SACK (even with a and CE), QP to ERROR. The QP state is written back as it was (counters apart) with error.
        // payload = UDP length - headers (Table 6-2: UDP 8, BTH 12, METH 4, [TSETH 4], RETH 16, [ImmDt 4], ICRC 4) - BTH PadCnt
        // 2) ONLY must carry exactly the DMA length (the whole message, Table 6-5), any other packet at most the DMA length
        // 3) a: 0 <= ONLY <= PMTU, b: FIRST, MIDDLE == PMTU, c: 1 <= LAST <= PMTU
        {.name = "RSP CHECK 65 ONLY < dmaLen, a + CE", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 22, .psn = 0x1600, .ar = true, .ecn = true, .udp_len = 1080, .dma_len = 1037,
         .preload = true, .epsn = 0x1600,
         .exp_write = true, .exp_epsn = 0x1600, .exp_maxRcvPsn = 0x15FF, .exp_lowestUnsackedPsn = 0x15FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x1600, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        // QP 22 is in ERROR now: a correct packet is dropped silently, nothing is written
        {.name = "RSP CHECK 66 QP in ERROR drops", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 22, .psn = 0x1600, .ar = true, .udp_len = 1080,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 67 ONLY > dmaLen", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 23, .psn = 0x1700, .udp_len = 1080, .dma_len = 1035,
         .preload = true, .epsn = 0x1700,
         .exp_write = true, .exp_epsn = 0x1700, .exp_maxRcvPsn = 0x16FF, .exp_lowestUnsackedPsn = 0x16FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x1700, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 68 ONLY = PMTU", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 24, .psn = 0x1800, .udp_len = 4140,
         .preload = true, .epsn = 0x1800,
         .exp_write = true, .exp_epsn = 0x1801, .exp_maxRcvPsn = 0x1800, .exp_lowestUnsackedPsn = 0x1800, .exp_rcvdBytes = 4180, .exp_sackTriggerCnt = 4096, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x1800,
         .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 69 ONLY > PMTU", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 25, .psn = 0x1900, .udp_len = 4144, .dma_len = 4100,
         .preload = true, .epsn = 0x1900,
         .exp_write = true, .exp_epsn = 0x1900, .exp_maxRcvPsn = 0x18FF, .exp_lowestUnsackedPsn = 0x18FF, .exp_rcvdBytes = 4184, .exp_sackTriggerCnt = 4100, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x1900, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 70 ONLY 0 bytes", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 26, .psn = 0x1A00, .udp_len = 44,
         .preload = true, .epsn = 0x1A00,
         .exp_write = true, .exp_epsn = 0x1A01, .exp_maxRcvPsn = 0x1A00, .exp_lowestUnsackedPsn = 0x1A00, .exp_rcvdBytes = 84, .exp_sackTriggerCnt = 1024, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x1A00,
         .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 71 ONLY 0 bytes, dmaLen 1", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 27, .psn = 0x1B00, .udp_len = 44, .dma_len = 1,
         .preload = true, .epsn = 0x1B00,
         .exp_write = true, .exp_epsn = 0x1B00, .exp_maxRcvPsn = 0x1AFF, .exp_lowestUnsackedPsn = 0x1AFF, .exp_rcvdBytes = 84, .exp_sackTriggerCnt = 1024, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x1B00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 72 FIRST < PMTU", .op_code = MRC_RDMA_WRITE_FIRST, .partition_key = 0xFFFF, .dest_qp = 28, .psn = 0x1C00, .udp_len = 4136,
         .preload = true, .epsn = 0x1C00,
         .exp_write = true, .exp_epsn = 0x1C00, .exp_maxRcvPsn = 0x1BFF, .exp_lowestUnsackedPsn = 0x1BFF, .exp_rcvdBytes = 4176, .exp_sackTriggerCnt = 4092, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x1C00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 73 FIRST = PMTU > dmaLen", .op_code = MRC_RDMA_WRITE_FIRST, .partition_key = 0xFFFF, .dest_qp = 29, .psn = 0x1D00, .udp_len = 4140, .dma_len = 4095,
         .preload = true, .epsn = 0x1D00,
         .exp_write = true, .exp_epsn = 0x1D00, .exp_maxRcvPsn = 0x1CFF, .exp_lowestUnsackedPsn = 0x1CFF, .exp_rcvdBytes = 4180, .exp_sackTriggerCnt = 4096, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x1D00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 74 MIDDLE > PMTU", .op_code = MRC_RDMA_WRITE_MIDDLE, .partition_key = 0xFFFF, .dest_qp = 30, .psn = 0x1E00, .udp_len = 4144,
         .preload = true, .epsn = 0x1E00,
         .exp_write = true, .exp_epsn = 0x1E00, .exp_maxRcvPsn = 0x1DFF, .exp_lowestUnsackedPsn = 0x1DFF, .exp_rcvdBytes = 4184, .exp_sackTriggerCnt = 4100, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x1E00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 75 LAST 0 bytes", .op_code = MRC_RDMA_WRITE_LAST, .partition_key = 0xFFFF, .dest_qp = 31, .psn = 0x1F00, .udp_len = 44,
         .preload = true, .epsn = 0x1F00,
         .exp_write = true, .exp_epsn = 0x1F00, .exp_maxRcvPsn = 0x1EFF, .exp_lowestUnsackedPsn = 0x1EFF, .exp_rcvdBytes = 84, .exp_sackTriggerCnt = 1024, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x1F00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 76 LAST = PMTU", .op_code = MRC_RDMA_WRITE_LAST, .partition_key = 0xFFFF, .dest_qp = 32, .psn = 0x2000, .udp_len = 4140,
         .preload = true, .epsn = 0x2000,
         .exp_write = true, .exp_epsn = 0x2001, .exp_maxRcvPsn = 0x2000, .exp_lowestUnsackedPsn = 0x2000, .exp_rcvdBytes = 4180, .exp_sackTriggerCnt = 4096, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x2000,
         .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 77 LAST > PMTU", .op_code = MRC_RDMA_WRITE_LAST, .partition_key = 0xFFFF, .dest_qp = 33, .psn = 0x2100, .udp_len = 4144,
         .preload = true, .epsn = 0x2100,
         .exp_write = true, .exp_epsn = 0x2100, .exp_maxRcvPsn = 0x20FF, .exp_lowestUnsackedPsn = 0x20FF, .exp_rcvdBytes = 4184, .exp_sackTriggerCnt = 4100, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x2100, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 78 LAST > what dmaLen leaves", .op_code = MRC_RDMA_WRITE_LAST, .partition_key = 0xFFFF, .dest_qp = 34, .psn = 0x2200, .udp_len = 1080, .dma_len = PMTU + 1035,
         .preload = true, .epsn = 0x2200,
         .exp_write = true, .exp_epsn = 0x2200, .exp_maxRcvPsn = 0x21FF, .exp_lowestUnsackedPsn = 0x21FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x2200, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        // the ImmDt, the TSETH and the pad bytes are not payload
        {.name = "RSP CHECK 79 ONLY IMM, ImmDt not payload", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 35, .psn = 0x2300, .udp_len = 1080, .rqmsn = 1,
         .preload = true, .epsn = 0x2300, .recvs = 1,
         .exp_write = true, .exp_epsn = 0x2301, .exp_maxRcvPsn = 0x2300, .exp_lowestUnsackedPsn = 0x2300, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 2, .exp_recvsUsed = 1,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_immInc = 1, .exp_cack = 0x2300,
         .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 80 ONLY IMM, ImmDt counted", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 36, .psn = 0x2400, .udp_len = 1080, .rqmsn = 1, .dma_len = 1036,
         .preload = true, .epsn = 0x2400, .recvs = 1,
         .exp_write = true, .exp_epsn = 0x2400, .exp_maxRcvPsn = 0x23FF, .exp_lowestUnsackedPsn = 0x23FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 1, .exp_error = true, .exp_recvsUsed = 0,
         .exp_event = true, .exp_event_psn = 0x2400, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 81 ONLY TSETH counted", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 37, .psn = 0x2500, .ts = true, .udp_len = 1080, .dma_len = 1036,
         .preload = true, .epsn = 0x2500,
         .exp_write = true, .exp_epsn = 0x2500, .exp_maxRcvPsn = 0x24FF, .exp_lowestUnsackedPsn = 0x24FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x2500, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 82 ONLY 45 bytes + 3 pad", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 38, .psn = 0x2600, .udp_len = 92, .pad = 3,
         .preload = true, .epsn = 0x2600,
         .exp_write = true, .exp_epsn = 0x2601, .exp_maxRcvPsn = 0x2600, .exp_lowestUnsackedPsn = 0x2600, .exp_rcvdBytes = 132, .exp_sackTriggerCnt = 1024, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x2600,
         .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 83 ONLY pad counted", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 39, .psn = 0x2700, .udp_len = 92, .pad = 3, .dma_len = 48,
         .preload = true, .epsn = 0x2700,
         .exp_write = true, .exp_epsn = 0x2700, .exp_maxRcvPsn = 0x26FF, .exp_lowestUnsackedPsn = 0x26FF, .exp_rcvdBytes = 132, .exp_sackTriggerCnt = 1024, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x2700, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        {.name = "RSP CHECK 84 UDP shorter than headers", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 40, .psn = 0x2800, .udp_len = 40, .dma_len = 0,
         .preload = true, .epsn = 0x2800,
         .exp_write = true, .exp_epsn = 0x2800, .exp_maxRcvPsn = 0x27FF, .exp_lowestUnsackedPsn = 0x27FF, .exp_rcvdBytes = 80, .exp_sackTriggerCnt = 1024, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x2800, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 10},
        // a length error on an old PSN is a duplicate (ACK epsn - 1 and SACK), out of the window it is NACKed PSN_OOR_WINDOW, not checked
        {.name = "RSP CHECK 85 bad length duplicate", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 38, .psn = 0x2600, .udp_len = 92, .dma_len = 45,
         .exp_write = true, .exp_epsn = 0x2601, .exp_maxRcvPsn = 0x2600, .exp_lowestUnsackedPsn = 0x2640, .exp_rcvdBytes = 264, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x2600,
         .exp_sackOffset = 0, .exp_oooCount = 0,
         .exp_drop = true, .exp_ackOnly = true, .exp_regInvalidPsnDropCount = 11},
        {.name = "RSP CHECK 86 bad length out of window", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 38, .psn = 0x2681, .udp_len = 92, .dma_len = 0,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12, .exp_nack = NACK_PSN_OOR_WINDOW},
        // unsupported opcode (Table 6-14 "Same as RC") on a new PSN, in order or ahead: NAK Invalid Request, QP to ERROR, no SACK.
        // On a PSN out of the window or already received (bit set): dropped silently, nothing written
        {.name = "RSP CHECK 87 unsupported opcode, a + CE", .op_code = (mrcOpCode) 0xC4, .partition_key = 0xFFFF, .dest_qp = 41, .psn = 0x2900, .ar = true, .ecn = true, .udp_len = 1080,
         .preload = true, .epsn = 0x2900,
         .exp_write = true, .exp_epsn = 0x2900, .exp_maxRcvPsn = 0x28FF, .exp_lowestUnsackedPsn = 0x28FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x2900, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 88 unsupported opcode ahead", .op_code = (mrcOpCode) 0xC4, .partition_key = 0xFFFF, .dest_qp = 42, .psn = 0x2A05, .udp_len = 1080,
         .preload = true, .epsn = 0x2A00,
         .exp_write = true, .exp_epsn = 0x2A00, .exp_maxRcvPsn = 0x29FF, .exp_lowestUnsackedPsn = 0x29FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x2A05, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 89 unsupported opcode out of window", .op_code = (mrcOpCode) 0xC4, .partition_key = 0xFFFF, .dest_qp = 43, .psn = 0x2B80, .udp_len = 1080,
         .preload = true, .epsn = 0x2B00, .bitmap = BIT(1), .lastmap = BIT(1),
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 90 unsupported opcode, PSN received", .op_code = (mrcOpCode) 0xC4, .partition_key = 0xFFFF, .dest_qp = 43, .psn = 0x2B01, .udp_len = 1080,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        // more than one error on the same packet: a single NAK Invalid Request (length first, then the inflight WriteIMM limit, then receives)
        {.name = "RSP CHECK 91 bad length + WriteIMM limit", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 44, .psn = 0x2C00, .udp_len = 1080, .rqmsn = 33, .dma_len = 1,
         .preload = true, .epsn = 0x2C00, .recvs = 1,
         .exp_write = true, .exp_epsn = 0x2C00, .exp_maxRcvPsn = 0x2BFF, .exp_lowestUnsackedPsn = 0x2BFF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 1, .exp_error = true, .exp_recvsUsed = 0,
         .exp_event = true, .exp_event_psn = 0x2C00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 92 bad length + no recv", .op_code = MRC_RDMA_WRITE_ONLY_IMM, .partition_key = 0xFFFF, .dest_qp = 45, .psn = 0x2D00, .udp_len = 1080, .rqmsn = 1, .dma_len = 1,
         .preload = true, .epsn = 0x2D00,
         .exp_write = true, .exp_epsn = 0x2D00, .exp_maxRcvPsn = 0x2CFF, .exp_lowestUnsackedPsn = 0x2CFF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 1, .exp_error = true, .exp_recvsUsed = 0,
         .exp_event = true, .exp_event_psn = 0x2D00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        // a length error on the hole in front of a received packet: cack does not move, nothing is completed. The QP is in ERROR,
        // so the correct retransmission is dropped too
        {.name = "RSP CHECK 93 bad length closes hole", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 46, .psn = 0x2E00, .udp_len = 1080, .dma_len = 1037,
         .preload = true, .epsn = 0x2E00, .bitmap = BIT(1), .lastmap = BIT(1),
         .exp_write = true, .exp_epsn = 0x2E00, .exp_bitmap = BIT(1), .exp_lastmap = BIT(1), .exp_maxRcvPsn = 0x2E01, .exp_lowestUnsackedPsn = 0x2DFF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x2E00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 94 hole retransmitted, QP in ERROR", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 46, .psn = 0x2E00, .udp_len = 1080,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        // DMA length of multi-packet messages (Table 6-14 2, note 3; Table 6-5): every packet but the LAST carries PMTU, so the LAST must
        // carry exactly what the DMA length leaves, ((dmaLen - 1) mod PMTU) + 1 bytes, and a FIRST / MIDDLE / LAST needs dmaLen > PMTU
        {.name = "RSP CHECK 95 LAST < what dmaLen leaves", .op_code = MRC_RDMA_WRITE_LAST, .partition_key = 0xFFFF, .dest_qp = 47, .psn = 0x2F00, .udp_len = 1080, .dma_len = 2 * PMTU + 1037,
         .preload = true, .epsn = 0x2F00,
         .exp_write = true, .exp_epsn = 0x2F00, .exp_maxRcvPsn = 0x2EFF, .exp_lowestUnsackedPsn = 0x2EFF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x2F00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 96 LAST = what dmaLen leaves", .op_code = MRC_RDMA_WRITE_LAST, .partition_key = 0xFFFF, .dest_qp = 48, .psn = 0x3000, .udp_len = 1080, .dma_len = 2 * PMTU + 1036,
         .preload = true, .epsn = 0x3000,
         .exp_write = true, .exp_epsn = 0x3001, .exp_maxRcvPsn = 0x3000, .exp_lowestUnsackedPsn = 0x3000, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x3000,
         .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 97 LAST IMM = what dmaLen leaves", .op_code = MRC_RDMA_WRITE_LAST_IMM, .partition_key = 0xFFFF, .dest_qp = 49, .psn = 0x3100, .udp_len = 1080, .rqmsn = 1, .dma_len = PMTU + 1032,
         .preload = true, .epsn = 0x3100, .recvs = 1,
         .exp_write = true, .exp_epsn = 0x3101, .exp_maxRcvPsn = 0x3100, .exp_lowestUnsackedPsn = 0x3100, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1032, .exp_rqmsn = 2, .exp_recvsUsed = 1,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_immInc = 1, .exp_cack = 0x3100,
         .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 98 LAST, dmaLen = payload", .op_code = MRC_RDMA_WRITE_LAST, .partition_key = 0xFFFF, .dest_qp = 50, .psn = 0x3200, .udp_len = 1080, .dma_len = 1036,
         .preload = true, .epsn = 0x3200,
         .exp_write = true, .exp_epsn = 0x3200, .exp_maxRcvPsn = 0x31FF, .exp_lowestUnsackedPsn = 0x31FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x3200, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 99 FIRST, dmaLen = PMTU", .op_code = MRC_RDMA_WRITE_FIRST, .partition_key = 0xFFFF, .dest_qp = 51, .psn = 0x3300, .udp_len = 4140, .dma_len = PMTU,
         .preload = true, .epsn = 0x3300,
         .exp_write = true, .exp_epsn = 0x3300, .exp_maxRcvPsn = 0x32FF, .exp_lowestUnsackedPsn = 0x32FF, .exp_rcvdBytes = 4180, .exp_sackTriggerCnt = 4096, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x3300, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 100 MIDDLE, dmaLen = PMTU", .op_code = MRC_RDMA_WRITE_MIDDLE, .partition_key = 0xFFFF, .dest_qp = 52, .psn = 0x3400, .udp_len = 4140, .dma_len = PMTU,
         .preload = true, .epsn = 0x3400,
         .exp_write = true, .exp_epsn = 0x3400, .exp_maxRcvPsn = 0x33FF, .exp_lowestUnsackedPsn = 0x33FF, .exp_rcvdBytes = 4180, .exp_sackTriggerCnt = 4096, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x3400, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        // a MIDDLE sits between a FIRST and a LAST: its message is longer than 2 PMTU
        {.name = "RSP CHECK 101 MIDDLE, dmaLen = PMTU + 1", .op_code = MRC_RDMA_WRITE_MIDDLE, .partition_key = 0xFFFF, .dest_qp = 53, .psn = 0x3500, .udp_len = 4140, .dma_len = PMTU + 1,
         .preload = true, .epsn = 0x3500,
         .exp_write = true, .exp_epsn = 0x3500, .exp_maxRcvPsn = 0x34FF, .exp_lowestUnsackedPsn = 0x34FF, .exp_rcvdBytes = 4180, .exp_sackTriggerCnt = 4096, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x3500, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 102 MIDDLE, dmaLen = 2 PMTU", .op_code = MRC_RDMA_WRITE_MIDDLE, .partition_key = 0xFFFF, .dest_qp = 54, .psn = 0x3600, .udp_len = 4140, .dma_len = 2 * PMTU,
         .preload = true, .epsn = 0x3600,
         .exp_write = true, .exp_epsn = 0x3600, .exp_maxRcvPsn = 0x35FF, .exp_lowestUnsackedPsn = 0x35FF, .exp_rcvdBytes = 4180, .exp_sackTriggerCnt = 4096, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x3600, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 103 MIDDLE, dmaLen = 2 PMTU + 1", .op_code = MRC_RDMA_WRITE_MIDDLE, .partition_key = 0xFFFF, .dest_qp = 55, .psn = 0x3700, .udp_len = 4140, .dma_len = 2 * PMTU + 1,
         .preload = true, .epsn = 0x3700,
         .exp_write = true, .exp_epsn = 0x3701, .exp_maxRcvPsn = 0x3700, .exp_lowestUnsackedPsn = 0x3700, .exp_rcvdBytes = 4180, .exp_sackTriggerCnt = 4096, .exp_rqmsn = 1,
         .exp_metaOut = true, .exp_msnInc = 0, .exp_cack = 0x3700,
         .exp_regInvalidPsnDropCount = 12},
        // Table 6-14 length error 4: a message larger than the port supports (MRC_MAX_MSG_SIZE), the LAST payload matches dmaLen
        {.name = "RSP CHECK 104 LAST, dmaLen > 2^31", .op_code = MRC_RDMA_WRITE_LAST, .partition_key = 0xFFFF, .dest_qp = 56, .psn = 0x3800, .udp_len = 1080, .dma_len = 0x80000000u + 1036,
         .preload = true, .epsn = 0x3800,
         .exp_write = true, .exp_epsn = 0x3800, .exp_maxRcvPsn = 0x37FF, .exp_lowestUnsackedPsn = 0x37FF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x3800, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        // response opcodes (0xCD READ RESPONSE FIRST) and other transport classes (0x0A RC WRITE ONLY) with a new PSN: silently dropped,
        // no NAK and the QP stays usable (Table 6-11 Unsupported Opcode, Table 6-14 Packet Header Violation)
        {.name = "RSP CHECK 105 response opcode", .op_code = (mrcOpCode) 0xCD, .partition_key = 0xFFFF, .dest_qp = 57, .psn = 0x3900, .udp_len = 1080,
         .preload = true, .epsn = 0x3900,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 106 RC opcode", .op_code = (mrcOpCode) 0x0A, .partition_key = 0xFFFF, .dest_qp = 58, .psn = 0x3A00, .udp_len = 1080,
         .preload = true, .epsn = 0x3A00,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        // R_Key violation (Table 6-14): wrong key, or a payload (1036 bytes) larger than the region left from va. NAK Remote Access Error
        // with the packet PSN, packet dropped, QP to ERROR, like a length error
        {.name = "RSP CHECK 107 R_Key wrong key", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 59, .psn = 0x3B00, .udp_len = 1080, .key_bad = true, .room = 0x1000,
         .preload = true, .epsn = 0x3B00,
         .exp_write = true, .exp_epsn = 0x3B00, .exp_maxRcvPsn = 0x3AFF, .exp_lowestUnsackedPsn = 0x3AFF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x3B00, .exp_nak = AETH_NAK_REMOTE_ACCESS, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        {.name = "RSP CHECK 108 R_Key region too short", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 60, .psn = 0x3C00, .udp_len = 1080, .room = 1035,
         .preload = true, .epsn = 0x3C00,
         .exp_write = true, .exp_epsn = 0x3C00, .exp_maxRcvPsn = 0x3BFF, .exp_lowestUnsackedPsn = 0x3BFF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x3C00, .exp_nak = AETH_NAK_REMOTE_ACCESS, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        // the payload ends exactly at the end of the region: accepted
        {.name = "RSP CHECK 109 R_Key region exact", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 61, .psn = 0x3D00, .udp_len = 1080, .room = 1036,
         .preload = true, .epsn = 0x3D00,
         .exp_write = true, .exp_epsn = 0x3D01, .exp_maxRcvPsn = 0x3D00, .exp_lowestUnsackedPsn = 0x3D00, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x3D00,
         .exp_regInvalidPsnDropCount = 12},
        // length error and wrong key: Invalid Request wins
        {.name = "RSP CHECK 110 R_Key + length error", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 62, .psn = 0x3E00, .udp_len = 1080, .dma_len = 1037, .key_bad = true, .room = 0,
         .preload = true, .epsn = 0x3E00,
         .exp_write = true, .exp_epsn = 0x3E00, .exp_maxRcvPsn = 0x3DFF, .exp_lowestUnsackedPsn = 0x3DFF, .exp_rcvdBytes = 1120, .exp_sackTriggerCnt = 1036, .exp_rqmsn = 1, .exp_error = true,
         .exp_event = true, .exp_event_psn = 0x3E00, .exp_nak = AETH_NAK_INVALID_REQ, .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12},
        // a zero-length Write touches no memory: key and region are not checked
        {.name = "RSP CHECK 111 R_Key zero length", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 63, .psn = 0x3F00, .udp_len = 44, .key_bad = true, .room = 0,
         .preload = true, .epsn = 0x3F00,
         .exp_write = true, .exp_epsn = 0x3F01, .exp_maxRcvPsn = 0x3F00, .exp_lowestUnsackedPsn = 0x3F00, .exp_rcvdBytes = 84, .exp_sackTriggerCnt = 1024,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_cack = 0x3F00,
         .exp_regInvalidPsnDropCount = 12},
        // trimmed by a switch (IP DSCP 10 / 11, 7.5.3): a Write of a valid QP with a new PSN is NACKed TRIMMED / TRIMMED_LASTHOP with its
        // psn, entropy, rtx, tx_timestamp and UDP length (before trimming), and dropped. No placement, no semantic check, nothing written:
        // bitmap, rcvd_bytes and sack_trigger_cnt are untouched (114 is accepted as if the trims never came). The drop counter does not move
        {.name = "RSP CHECK 112 trimmed in order", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 64, .psn = 0x4000, .ar = true, .rtx = true, .ts = true, .udp_len = 1084, .dscp = DSCP_TRIMMED,
         .preload = true, .epsn = 0x4000,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12, .exp_nack = NACK_TRIMMED},
        {.name = "RSP CHECK 113 trimmed last hop, ahead", .op_code = MRC_RDMA_WRITE_MIDDLE, .partition_key = 0xFFFF, .dest_qp = 64, .psn = 0x4005, .udp_len = 4140, .dscp = DSCP_TRIMMED_LASTHOP,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 12, .exp_nack = NACK_TRIMMED_LASTHOP},
        // DSCP 12 is not a trimmed codepoint: a normal packet
        {.name = "RSP CHECK 114 full packet after the trims", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 64, .psn = 0x4000, .ar = true, .udp_len = 1080, .dscp = 12,
         .exp_write = true, .exp_epsn = 0x4001, .exp_maxRcvPsn = 0x4000, .exp_lowestUnsackedPsn = 0x4040, .exp_rcvdBytes = 1120,
         .exp_metaOut = true, .exp_msnInc = 1, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x4000,
         .exp_regInvalidPsnDropCount = 12},
        // a trimmed copy of a PSN already received is a duplicate like any other (ACK and SACK), but its bytes are not counted
        {.name = "RSP CHECK 115 trimmed duplicate", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 64, .psn = 0x4000, .udp_len = 1080, .dscp = DSCP_TRIMMED,
         .exp_write = true, .exp_epsn = 0x4001, .exp_maxRcvPsn = 0x4000, .exp_lowestUnsackedPsn = 0x4040, .exp_rcvdBytes = 1120,
         .exp_metaOut = true, .exp_sackReq = true, .exp_ackReq = true, .exp_cack = 0x4000,
         .exp_drop = true, .exp_ackOnly = true, .exp_regInvalidPsnDropCount = 13},
        // out of the window it is PSN_OOR_WINDOW, without the UDP length
        {.name = "RSP CHECK 116 trimmed out of window", .op_code = MRC_RDMA_WRITE_ONLY, .partition_key = 0xFFFF, .dest_qp = 64, .psn = 0x4081, .udp_len = 1080, .dscp = DSCP_TRIMMED,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 14, .exp_nack = NACK_PSN_OOR_WINDOW},
        // not a Write: no NACK and, since a trimmed packet gets no semantic check, no NAK Invalid Request either. Silently dropped
        {.name = "RSP CHECK 117 trimmed unsupported opcode", .op_code = (mrcOpCode) 0xC4, .partition_key = 0xFFFF, .dest_qp = 64, .psn = 0x4001, .udp_len = 1080, .dscp = DSCP_TRIMMED,
         .exp_drop = true, .exp_isDrop = true, .exp_regInvalidPsnDropCount = 14},
    };
} // namespace

// Reliability Probes (7.4.6, 6.5.1): answered with a SACK pr = 1 built from the current state, ack_psn_offset = probe_id.
// A probe consumes no PSN: only lowest_unsacked_psn (window rotation) and sack_trigger_cnt (reset) are written back
static int runProbeChecks(RxIbhFsmTestBench& tb)
{
    int failures = 0;
    std::string name;
    auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ++failures; };
    auto expect = [&](const std::string& field, const ap_uint<MRC_MPR>& got, const ap_uint<MRC_MPR>& exp) {
        if (got != exp) fail(field + " " + got.to_string(16) + " != " + exp.to_string(16));
    };
    auto noSideOutputs = [&]() {
        expect("rx_rsp_check_2_rx_rsp_fsm count",         tb.rx_rsp_check_2_rx_rsp_fsm.size(),         0);
        expect("event count",           tb.rx_rsp_check_2_rx_ack_merge.size(),    0);
        expect("rx_rsp_check_2_tx_sched_nack count",         tb.rx_rsp_check_2_tx_sched_nack.size(),         0);
        expect("rx_rsp_check_2_rx_rsp_drop count",     tb.rx_rsp_check_2_rx_rsp_drop.size(),     0);
        expect("rx_rsp_check_2_rx_rsp_length count", tb.rx_rsp_check_2_rx_rsp_length.size(), 0);
        if (!tb.rx_rsp_parse_probe_2_rx_rsp_check.empty())        fail("rx_rsp_parse_probe_2_rx_rsp_check not consumed");
        if (!tb.state_table_2_rx_rsp_check.empty()) fail("state_table_2_rx_rsp_check not consumed");
    };
    auto drain = [&]() {
        while (!tb.rx_rsp_check_2_rx_rsp_fsm.empty())         tb.rx_rsp_check_2_rx_rsp_fsm.read();
        while (!tb.rx_rsp_check_2_rx_ack_merge.empty())    tb.rx_rsp_check_2_rx_ack_merge.read();
        while (!tb.rx_rsp_check_2_rx_rsp_drop.empty())     tb.rx_rsp_check_2_rx_rsp_drop.read();
        while (!tb.rx_rsp_check_2_rx_rsp_length.empty()) tb.rx_rsp_check_2_rx_rsp_length.read();
        while (!tb.rx_rsp_check_2_tx_sched_sack.empty())         tb.rx_rsp_check_2_tx_sched_sack.read();
        while (!tb.rx_rsp_check_2_tx_sched_nack.empty())         tb.rx_rsp_check_2_tx_sched_nack.read();
        while (!tb.rx_rsp_parse_probe_2_rx_rsp_check.empty())         tb.rx_rsp_parse_probe_2_rx_rsp_check.read();
        while (!tb.state_table_2_rx_rsp_check.empty())  tb.state_table_2_rx_rsp_check.read();
        tb.reads = 0;
        tb.writes.clear();
    };
    auto checkProbeSack = [&](uint32_t qpn, uint32_t cack, uint16_t id, uint32_t entropy, uint16_t ts,
                              uint32_t offset, ap_uint<64> bitmap, uint32_t ooo, uint32_t rcvd) {
        expect("rx_rsp_check_2_tx_sched_sack count", tb.rx_rsp_check_2_tx_sched_sack.size(), 1);
        if (tb.rx_rsp_check_2_tx_sched_sack.empty()) return;
        const sackEvent e = tb.rx_rsp_check_2_tx_sched_sack.read();
        expect("sack.qpn",          e.qpn,          qpn);
        expect("sack.cack",         e.cack,         cack);
        expect("sack.ackPsnOffset", e.ackPsnOffset, id);
        expect("sack.sackOffset",   e.sackOffset,   offset);
        expect("sack.sackBitmap",   e.sackBitmap,   bitmap);
        expect("sack.entropy",      e.entropy,      entropy);
        expect("sack.m",            e.m,            SACK_M_NONE);
        expect("sack.pr",           e.pr,           true);
        expect("sack.rtx",          e.rtx,          false);
        expect("sack.txTimestamp",  e.txTimestamp,  ts);
        expect("sack.oooCount",     e.oooCount,     ooo);
        expect("sack.rcvdBytes",    e.rcvdBytes,    rcvd);
    };
    auto checkWrite = [&](const rxStateRsp& before, uint32_t qpn, uint32_t lowest) {
        expect("state table writes", tb.writes.size(), 1);
        if (tb.writes.empty()) return;
        const rxStateReq& w = tb.writes[0];
        expect("write.qpn",               w.qpn,               qpn);
        expect("write.epsn",              w.epsn,              before.epsn);
        expect("write.bitmap",            w.bitmap,            before.bitmap);
        expect("write.lastmap",           w.lastmap,           before.lastmap);
        expect("write.immmap",            w.immmap,            before.immmap);
        expect("write.prevAr",            w.prevAr,            before.prevAr);
        expect("write.maxRcvPsn",         w.maxRcvPsn,         before.maxRcvPsn);
        expect("write.lowestUnsackedPsn", w.lowestUnsackedPsn, lowest);
        expect("write.rcvdBytes",         w.rcvdBytes,         before.rcvdBytes); // a probe is not a received request
        expect("write.sackTriggerCnt",    w.sackTriggerCnt,    0);
        expect("write.rqmsn",             w.rqmsn,             before.rqmsn);
        expect("write.recvsUsed",         w.recvsUsed,         before.recvsUsed);
        expect("write.error",             w.error,             false);
    };
    const uint32_t regBefore = tb.regInvalidPsnDropCount;

    // QP 20: cack 0x1FFF, 0x2002 and 0x2046 received out of order, AR pending, counters non-zero
    rxStateRsp qp20(0x2000, 0, 0x2000, 0x7);
    qp20.bitmap = BIT(2) | BIT(70); qp20.lastmap = BIT(2) | BIT(70); qp20.immmap = 0; qp20.prevAr = true;
    qp20.maxRcvPsn = 0x2046; qp20.lowestUnsackedPsn = 0x1FFF; qp20.rcvdBytes = 1000; qp20.sackTriggerCnt = 5000;
    qp20.rqmsn = 7; qp20.recvsPosted = 3; qp20.recvsUsed = 1; qp20.valid = true;
    tb.stateTable[20] = qp20;

    name = "RSP CHECK P1 probe";
    std::cout << "\n" << name << "\n" << std::endl;
    tb.rx_rsp_parse_probe_2_rx_rsp_check.write(probeEvent(20, 0xBEEF, 0x1234C0DE, 0x5555));
    for (int c = 0; c < 4; ++c) tb.tickOneCycle();
    expect("state table reads", tb.reads, 1);
    // max_rcv_psn - lowest = 71 > 64: no rotation, sack_base = cack. bit 0 = 0x1FFF, bit 3 = 0x2002, 0x2046 is bit 71 (outside)
    checkProbeSack(20, 0x1FFF, 0xBEEF, 0x1234C0DE, 0x5555, 0, 0x9, 2, (1000 + 255) >> 8);
    checkWrite(qp20, 20, 0x1FFF + 64);
    noSideOutputs();
    drain();

    name = "RSP CHECK P2 probe again, window rotated";
    std::cout << "\n" << name << "\n" << std::endl;
    rxStateRsp before = tb.stateTable[20];
    tb.rx_rsp_parse_probe_2_rx_rsp_check.write(probeEvent(20, 0x0001, 0xABCD0001, 0));
    for (int c = 0; c < 4; ++c) tb.tickOneCycle();
    expect("state table reads", tb.reads, 1);
    // max_rcv_psn - lowest (0x203F) = 7 <= 64: sack_base = max_rcv_psn - 64 = 0x2006, offset 7 from cack
    checkProbeSack(20, 0x1FFF, 0x0001, 0xABCD0001, 0, 7, expectedSackBitmap(before.bitmap, 7), 2, (1000 + 255) >> 8);
    checkWrite(before, 20, 0x2006 + 64);
    noSideOutputs();
    drain();

    name = "RSP CHECK P3 probe on invalid QP";
    std::cout << "\n" << name << "\n" << std::endl;
    rxStateRsp qp21(0x100, 0); qp21.valid = false;
    tb.stateTable[21] = qp21;
    tb.rx_rsp_parse_probe_2_rx_rsp_check.write(probeEvent(21, 0x0002, 0, 0));
    for (int c = 0; c < 4; ++c) tb.tickOneCycle();
    expect("state table reads", tb.reads, 1);
    expect("state table writes", tb.writes.size(), 0);
    expect("rx_rsp_check_2_tx_sched_sack count", tb.rx_rsp_check_2_tx_sched_sack.size(), 0);
    noSideOutputs();
    drain();

    // a request and a probe both waiting: the request is served first, the probe SACK carries its cack
    name = "RSP CHECK P4 request before probe";
    std::cout << "\n" << name << "\n" << std::endl;
    tb.rx_parse_bth_2_rx_rsp_check.write(ibhMeta(MRC_RDMA_WRITE_ONLY, 0xFFFF, 20, 0x2000, true, false, false, false));
    tb.rx_route_meta_2_rx_rsp_check.write(rxUdpInfo(1080, 0x11, false));
    tb.rx_rsp_parse_reth_2_rx_rsp_check.write(exhMeta(1, 0, 0, 1080 - 44));
    tb.rx_rsp_parse_probe_2_rx_rsp_check.write(probeEvent(20, 0x0003, 0x22, 0x33));
    for (int c = 0; c < 6; ++c) tb.tickOneCycle();
    expect("state table reads", tb.reads, 2);
    expect("state table writes", tb.writes.size(), 2);
    expect("rx_rsp_check_2_rx_rsp_fsm count", tb.rx_rsp_check_2_rx_rsp_fsm.size(), 1);
    expect("rx_rsp_check_2_tx_sched_sack count", tb.rx_rsp_check_2_tx_sched_sack.size(), 1);
    if (!tb.rx_rsp_check_2_tx_sched_sack.empty()) {
        const sackEvent e = tb.rx_rsp_check_2_tx_sched_sack.read();
        expect("sack.pr",   e.pr,   true);
        expect("sack.cack", e.cack, 0x2000);
        expect("sack.ackPsnOffset", e.ackPsnOffset, 0x0003);
    }
    expect("rx_rsp_check_2_rx_rsp_drop count", tb.rx_rsp_check_2_rx_rsp_drop.size(), 1);
    if (!tb.rx_rsp_parse_probe_2_rx_rsp_check.empty()) fail("rx_rsp_parse_probe_2_rx_rsp_check not consumed");
    drain();

    expect("regInvalidPsnDropCount", tb.regInvalidPsnDropCount, regBefore);
    return failures;
}

int runRxRspCheckTest()
{
    RxIbhFsmTestBench tb;

    int failures = 0;
    const size_t testCaseCount = sizeof(ibhFsmTestCases) / sizeof(ibhFsmTestCases[0]);
    for (size_t tcIndex = 0; tcIndex < testCaseCount; ++tcIndex) {
        const IbhFsmTestCase& tc = ibhFsmTestCases[tcIndex];
        std::cout << "\n" << tc.name << "\n" << std::endl;

        if (tc.preload) {
            tb.stateTable[tc.dest_qp & 0xFFFF] = buildRxStateRsp(tc);
            //tb.stateTableInv.write(tc.dest_qp & 0xFFFF); // like state_table does on a QP setup
        }
        tb.stateTable[tc.dest_qp & 0xFFFF].recvsPosted += tc.post; // like qp_ctrl does on a post
        tb.rx_parse_bth_2_rx_rsp_check.write(buildIbhMeta(tc));
        tb.rx_route_meta_2_rx_rsp_check.write(rxUdpInfo(tc.udp_len, rowEntropy(tcIndex), tc.ecn, tc.dscp));
        exhMeta em(1, tc.rqmsn, rowTimestamp(tcIndex), rowDmaLen(tc));
        em.keyOk = !tc.key_bad;
        if (tc.room >= 0) em.room = (uint32_t) tc.room;
        tb.rx_rsp_parse_reth_2_rx_rsp_check.write(em);
        const uint16_t head = tb.stateTable[tc.dest_qp & 0xFFFF].rqmsn.to_uint();

        // 5 is the number of cycles needed for every input to be processed (would be 4 without cache! Reason about it)
        for (int c = 0; c < 4; ++c) tb.tickOneCycle(); // LOAD, PROCESS, spare
        failures += !checkIbhFsm(tb, tc, head, rowEntropy(tcIndex), rowTimestamp(tcIndex));
    }

    failures += runProbeChecks(tb);
    return failures;
}