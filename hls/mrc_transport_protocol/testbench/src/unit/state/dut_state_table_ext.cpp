#include <cstdint>
#include <functional>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/state/state_table.hpp"

// state_table, what dut_state_table.cpp does not cover (see the port list there):
// - every port with several requests pending at once: rx > ctrl > tx > qpi, one request per call, in order per port, nothing lost;
//   a continuous stream on a higher port starves the lower ones (strict priority, by design)
// - field-level ownership: every writer changes only its own fields, whatever the others hold
//     rx_ibh   resp_epsn, retryCounter, resp_bitmap / lastmap / immmap, resp_prev_ar, resp_max_rcv_psn, resp_lowest_unsacked_psn,
//              resp_rcvd_bytes, resp_sack_trigger_cnt, resp_rqmsn, resp_recvs_used (+ state = ERROR with error)
//     rx_ctrl  req_old_unack, req_retries (+ state = ERROR with error)
//     tx_ibh   req_next_psn
//     qpi post resp_recvs_posted
//     qpi selective (remote psn only) req_next_psn = req_old_unack = req_old_valid = remote psn, req_retries = 0
//     qpi full setup: every field
// - ERROR: (qpn, true) once on both event streams, in the call that moves the QP to ERROR; RX / CTRL reads invalid; only a
//   full setup leaves it, with (qpn, false)
// - qpn >= MAX_QPS on every port with every kind of write: nothing changes, no event, reads answered (RX / CTRL invalid)
// - QP 0 / QP 255 boundaries

namespace
{
    #define STATE_TABLE_EXT_INSTID 32

    struct StateTableExtTestBench
    {
        hls::stream<rxStateReq>      rx_rsp_check_2_state_table;
        hls::stream<reqStateReq>     rx_req_fsm_2_state_table;
        hls::stream<txStateReq>      tx_hdr_bth_2_state_table;
        hls::stream<ifStateReq>      qp_ctrl_2_state_table;
        hls::stream<rxStateRsp>      state_table_2_rx_rsp_check;
        hls::stream<reqStateRsp>     state_table_2_rx_req_fsm;
        hls::stream<stateTableEntry> state_table_2_tx_hdr_bth;
        hls::stream<stateTableEntry> state_table_2_qp_ctrl;
        hls::stream<qpStateEvent>    state_table_2_tx_req_wqe;
        hls::stream<qpStateEvent>    m_axis_qp_state;

        void tickOneCycle()
        {
            state_table<STATE_TABLE_EXT_INSTID>(rx_rsp_check_2_state_table, rx_req_fsm_2_state_table, tx_hdr_bth_2_state_table,
                                                qp_ctrl_2_state_table, state_table_2_rx_rsp_check, state_table_2_rx_req_fsm,
                                                state_table_2_tx_hdr_bth, state_table_2_qp_ctrl, state_table_2_tx_req_wqe, m_axis_qp_state);
        }

        // requests, served by one call each (nothing else may be pending)
        void setup(uint32_t qpn, uint32_t rpsn, uint32_t lpsn)
        {
            qp_ctrl_2_state_table.write(ifStateReq(qpn, READY_SEND, rpsn, lpsn));
            tickOneCycle();
        }
        void selective(uint32_t qpn, uint32_t rpsn)
        {
            qp_ctrl_2_state_table.write(ifStateReq(qpn, rpsn, true));
            tickOneCycle();
        }
        void post(uint32_t qpn, uint16_t total)
        {
            qp_ctrl_2_state_table.write(ifStateReq(ap_uint<16>(qpn), ap_uint<16>(total)));
            tickOneCycle();
        }
        void rxWrite(uint32_t qpn, const stateTableEntry& v, bool error)
        {
            rx_rsp_check_2_state_table.write(rxWriteReq(qpn, v, error));
            tickOneCycle();
        }
        void ctrlWrite(uint32_t qpn, uint32_t unack, uint8_t retries, bool error)
        {
            rx_req_fsm_2_state_table.write(reqStateReq(qpn, unack, retries, error));
            tickOneCycle();
        }
        void txWrite(uint32_t qpn, uint32_t psn)
        {
            tx_hdr_bth_2_state_table.write(txStateReq(qpn, psn));
            tickOneCycle();
        }

        static rxStateReq rxWriteReq(uint32_t qpn, const stateTableEntry& v, bool error)
        {
            rxStateReq r(qpn, false);
            r.write = true;
            r.epsn = v.resp_epsn;
            r.retryCounter = v.retryCounter;
            r.bitmap = v.resp_bitmap;
            r.lastmap = v.resp_lastmap;
            r.immmap = v.resp_immmap;
            r.prevAr = v.resp_prev_ar;
            r.maxRcvPsn = v.resp_max_rcv_psn;
            r.lowestUnsackedPsn = v.resp_lowest_unsacked_psn;
            r.rcvdBytes = v.resp_rcvd_bytes;
            r.sackTriggerCnt = v.resp_sack_trigger_cnt;
            r.rqmsn = v.resp_rqmsn;
            r.recvsUsed = v.resp_recvs_used;
            r.error = error;
            return r;
        }

        // reads (served by one call each); an absent answer is reported by the caller through answered
        bool answered;
        stateTableEntry readTx(uint32_t qpn)
        {
            tx_hdr_bth_2_state_table.write(txStateReq(qpn));
            tickOneCycle();
            answered = !state_table_2_tx_hdr_bth.empty();
            return answered ? state_table_2_tx_hdr_bth.read() : stateTableEntry();
        }
        stateTableEntry readQpi(uint32_t qpn)
        {
            qp_ctrl_2_state_table.write(ifStateReq(ap_uint<24>(qpn)));
            tickOneCycle();
            answered = !state_table_2_qp_ctrl.empty();
            return answered ? state_table_2_qp_ctrl.read() : stateTableEntry();
        }
        bool rxValid(uint32_t qpn)
        {
            rx_rsp_check_2_state_table.write(rxStateReq(qpn, false));
            tickOneCycle();
            answered = !state_table_2_rx_rsp_check.empty();
            return answered && state_table_2_rx_rsp_check.read().valid;
        }
        bool ctrlValid(uint32_t qpn)
        {
            rx_req_fsm_2_state_table.write(reqStateReq(qpn));
            tickOneCycle();
            answered = !state_table_2_rx_req_fsm.empty();
            return answered && state_table_2_rx_req_fsm.read().valid;
        }
    };

    std::string hex(uint64_t v)
    {
        std::ostringstream s;
        s << "0x" << std::hex << v;
        return s.str();
    }

    typedef std::function<void(const std::string&)> FailFn;

    std::vector<std::pair<std::string, std::string> > entryFields(const stateTableEntry& e)
    {
        return {
            {"resp_epsn", e.resp_epsn.to_string(16)},
            {"resp_old_outstanding", e.resp_old_outstanding.to_string(16)},
            {"resp_bitmap", e.resp_bitmap.to_string(16)},
            {"resp_lastmap", e.resp_lastmap.to_string(16)},
            {"resp_immmap", e.resp_immmap.to_string(16)},
            {"resp_prev_ar", std::to_string(e.resp_prev_ar)},
            {"resp_max_rcv_psn", e.resp_max_rcv_psn.to_string(16)},
            {"resp_lowest_unsacked_psn", e.resp_lowest_unsacked_psn.to_string(16)},
            {"resp_rcvd_bytes", e.resp_rcvd_bytes.to_string(16)},
            {"resp_sack_trigger_cnt", e.resp_sack_trigger_cnt.to_string(16)},
            {"resp_rqmsn", e.resp_rqmsn.to_string(16)},
            {"resp_recvs_posted", e.resp_recvs_posted.to_string(16)},
            {"resp_recvs_used", e.resp_recvs_used.to_string(16)},
            {"req_next_psn", e.req_next_psn.to_string(16)},
            {"req_old_unack", e.req_old_unack.to_string(16)},
            {"req_old_valid", e.req_old_valid.to_string(16)},
            {"retryCounter", e.retryCounter.to_string(16)},
            {"req_retries", e.req_retries.to_string(16)},
            {"state", std::to_string((int) e.state)},
        };
    }

    void expectEntry(const FailFn& fail, const std::string& label, const stateTableEntry& got, const stateTableEntry& exp)
    {
        const auto g = entryFields(got);
        const auto e = entryFields(exp);
        for (size_t i = 0; i < g.size(); ++i)
            if (g[i].second != e[i].second) fail(label + " " + g[i].first + " " + g[i].second + " != " + e[i].second);
    }

    // a value for every field: base + an offset per field, all fields distinct
    stateTableEntry patternEntry(uint32_t base)
    {
        stateTableEntry e;
        e.resp_epsn = base + 1;
        e.resp_old_outstanding = base + 2;
        e.resp_bitmap = (ap_uint<128>(base + 3) << 96) | ap_uint<128>(base + 3);
        e.resp_lastmap = (ap_uint<128>(base + 4) << 64) | ap_uint<128>(base + 4);
        e.resp_immmap = (ap_uint<128>(base + 5) << 32) | ap_uint<128>(base + 5);
        e.resp_prev_ar = (base & 1) != 0;
        e.resp_max_rcv_psn = base + 6;
        e.resp_lowest_unsacked_psn = base + 7;
        e.resp_rcvd_bytes = 0x10000000u + base + 8;
        e.resp_sack_trigger_cnt = base + 9;
        e.resp_rqmsn = base + 10;
        e.resp_recvs_posted = base + 11;
        e.resp_recvs_used = base + 12;
        e.req_next_psn = base + 13;
        e.req_old_unack = base + 14;
        e.req_old_valid = base + 15;
        e.retryCounter = (base + 1) & 7;
        e.req_retries = (base + 2) & 7;
        e.state = READY_SEND;
        return e;
    }

    stateTableEntry onesEntry()
    {
        stateTableEntry e;
        ap_uint<128> ones = 0;
        ones = ~ones;
        e.resp_epsn = 0xFFFFFF; e.resp_old_outstanding = 0xFFFFFF; e.resp_bitmap = ones; e.resp_lastmap = ones; e.resp_immmap = ones;
        e.resp_prev_ar = true; e.resp_max_rcv_psn = 0xFFFFFF; e.resp_lowest_unsacked_psn = 0xFFFFFF; e.resp_rcvd_bytes = 0xFFFFFFFF;
        e.resp_sack_trigger_cnt = 0xFFFFFF; e.resp_rqmsn = 0xFFFF; e.resp_recvs_posted = 0xFFFF; e.resp_recvs_used = 0xFFFF;
        e.req_next_psn = 0xFFFFFF; e.req_old_unack = 0xFFFFFF; e.req_old_valid = 0xFFFFFF; e.retryCounter = 7; e.req_retries = 7;
        e.state = READY_SEND;
        return e;
    }

    // a QP with every field at a known value (setup, then every writer): returns the entry read back
    stateTableEntry dirty(StateTableExtTestBench& tb, uint32_t qpn, uint32_t base)
    {
        const stateTableEntry p = patternEntry(base);
        tb.setup(qpn, p.req_old_valid, p.resp_old_outstanding); // resp_old_outstanding and req_old_valid: only the setup writes them
        tb.rxWrite(qpn, p, false);
        tb.ctrlWrite(qpn, p.req_old_unack, p.req_retries, false);
        tb.txWrite(qpn, p.req_next_psn);
        tb.post(qpn, p.resp_recvs_posted);
        while (!tb.state_table_2_tx_req_wqe.empty()) tb.state_table_2_tx_req_wqe.read();
        while (!tb.m_axis_qp_state.empty()) tb.m_axis_qp_state.read();
        return tb.readTx(qpn);
    }

    void expectEvents(const FailFn& fail, StateTableExtTestBench& tb, const std::vector<qpStateEvent>& exp, const std::string& when = "")
    {
        for (int t = 0; t < 2; ++t) {
            hls::stream<qpStateEvent>& s = t == 0 ? tb.state_table_2_tx_req_wqe : tb.m_axis_qp_state;
            const std::string p = (t == 0 ? "state_table_2_tx_req_wqe" : "m_axis_qp_state") + (when.empty() ? "" : " " + when);
            if (s.size() != exp.size()) fail(p + " events " + std::to_string(s.size()) + " != " + std::to_string(exp.size()));
            for (size_t i = 0; i < exp.size() && !s.empty(); ++i) {
                const qpStateEvent ev = s.read();
                if (ev.qpn != exp[i].qpn || ev.error != exp[i].error)
                    fail(p + " event (qpn " + hex(ev.qpn.to_uint()) + ", error " + std::to_string(ev.error) + ") != (qpn " +
                         hex(exp[i].qpn.to_uint()) + ", error " + std::to_string(exp[i].error) + ")");
            }
            while (!s.empty()) s.read();
        }
    }

    // queue sizes and answers after a call: which port was served
    void expectSizes(const FailFn& fail, StateTableExtTestBench& tb, const std::string& when, size_t rx, size_t ctrl, size_t tx, size_t qpi)
    {
        if (tb.rx_rsp_check_2_state_table.size() != rx || tb.rx_req_fsm_2_state_table.size() != ctrl ||
            tb.tx_hdr_bth_2_state_table.size() != tx || tb.qp_ctrl_2_state_table.size() != qpi)
            fail(when + ": pending rx/ctrl/tx/qpi " + std::to_string(tb.rx_rsp_check_2_state_table.size()) + "/" +
                 std::to_string(tb.rx_req_fsm_2_state_table.size()) + "/" + std::to_string(tb.tx_hdr_bth_2_state_table.size()) + "/" +
                 std::to_string(tb.qp_ctrl_2_state_table.size()) + " != " + std::to_string(rx) + "/" + std::to_string(ctrl) + "/" +
                 std::to_string(tx) + "/" + std::to_string(qpi));
    }

    void expectAnswers(const FailFn& fail, StateTableExtTestBench& tb, const std::string& when, size_t rx, size_t ctrl, size_t tx, size_t qpi)
    {
        if (tb.state_table_2_rx_rsp_check.size() != rx || tb.state_table_2_rx_req_fsm.size() != ctrl ||
            tb.state_table_2_tx_hdr_bth.size() != tx || tb.state_table_2_qp_ctrl.size() != qpi)
            fail(when + ": answers rx/ctrl/tx/qpi " + std::to_string(tb.state_table_2_rx_rsp_check.size()) + "/" +
                 std::to_string(tb.state_table_2_rx_req_fsm.size()) + "/" + std::to_string(tb.state_table_2_tx_hdr_bth.size()) + "/" +
                 std::to_string(tb.state_table_2_qp_ctrl.size()) + " != " + std::to_string(rx) + "/" + std::to_string(ctrl) + "/" +
                 std::to_string(tx) + "/" + std::to_string(qpi));
    }


    // every port with two or three requests: served rx, rx, rx, ctrl, ctrl, tx, tx, qpi, qpi, one per call. A read sees
    // the write queued before it on its own port and the writes of the higher ports
    void caseAllPortsQueued(StateTableExtTestBench& tb, const FailFn& fail)
    {
        for (uint32_t q = 10; q < 14; ++q) dirty(tb, q, 0x100000 * (q - 9));
        const stateTableEntry e10 = tb.readTx(10);
        const stateTableEntry e11 = tb.readTx(11);

        stateTableEntry n10 = e10;
        n10.resp_epsn = 0xABCDEF;
        tb.rx_rsp_check_2_state_table.write(rxStateReq(10, false));                            // old epsn
        tb.rx_rsp_check_2_state_table.write(StateTableExtTestBench::rxWriteReq(10, n10, false));
        tb.rx_rsp_check_2_state_table.write(rxStateReq(10, false));                            // new epsn
        tb.rx_req_fsm_2_state_table.write(reqStateReq(11, 0x111111, 1, false));
        tb.rx_req_fsm_2_state_table.write(reqStateReq(11));                                 // new unack
        tb.tx_hdr_bth_2_state_table.write(txStateReq(11, 0x222222));
        tb.tx_hdr_bth_2_state_table.write(txStateReq(11));                                   // sees ctrl and tx writes
        tb.qp_ctrl_2_state_table.write(ifStateReq(ap_uint<16>(12), ap_uint<16>(0x4321)));   // post
        tb.qp_ctrl_2_state_table.write(ifStateReq(ap_uint<24>(10)));                        // sees everything

        tb.tickOneCycle();
        expectSizes(fail, tb, "call 1", 2, 2, 2, 2);
        expectAnswers(fail, tb, "call 1", 1, 0, 0, 0);
        if (!tb.state_table_2_rx_rsp_check.empty() && tb.state_table_2_rx_rsp_check.read().epsn != e10.resp_epsn) fail("call 1: RX read not the old epsn");
        tb.tickOneCycle();
        expectSizes(fail, tb, "call 2", 1, 2, 2, 2);
        expectAnswers(fail, tb, "call 2", 0, 0, 0, 0);
        tb.tickOneCycle();
        expectSizes(fail, tb, "call 3", 0, 2, 2, 2);
        expectAnswers(fail, tb, "call 3", 1, 0, 0, 0);
        if (!tb.state_table_2_rx_rsp_check.empty() && tb.state_table_2_rx_rsp_check.read().epsn != 0xABCDEF) fail("call 3: RX read not the new epsn");
        tb.tickOneCycle();
        expectSizes(fail, tb, "call 4", 0, 1, 2, 2);
        expectAnswers(fail, tb, "call 4", 0, 0, 0, 0);
        tb.tickOneCycle();
        expectSizes(fail, tb, "call 5", 0, 0, 2, 2);
        expectAnswers(fail, tb, "call 5", 0, 1, 0, 0);
        if (!tb.state_table_2_rx_req_fsm.empty()) {
            const reqStateRsp r = tb.state_table_2_rx_req_fsm.read();
            if (r.unack_psn != 0x111111 || r.retries != 1) fail("call 5: CTRL read does not see the CTRL write");
            if (r.max_psn_sent != (ap_uint<24>) (e11.req_next_psn - 1)) fail("call 5: CTRL read sees the TX write served after it");
        }
        tb.tickOneCycle();
        expectSizes(fail, tb, "call 6", 0, 0, 1, 2);
        expectAnswers(fail, tb, "call 6", 0, 0, 0, 0);
        tb.tickOneCycle();
        expectSizes(fail, tb, "call 7", 0, 0, 0, 2);
        expectAnswers(fail, tb, "call 7", 0, 0, 1, 0);
        if (!tb.state_table_2_tx_hdr_bth.empty()) {
            stateTableEntry exp = e11;
            exp.req_old_unack = 0x111111;
            exp.req_retries = 1;
            exp.req_next_psn = 0x222222;
            expectEntry(fail, "call 7 TX read QP11", tb.state_table_2_tx_hdr_bth.read(), exp);
        }
        tb.tickOneCycle();
        expectSizes(fail, tb, "call 8", 0, 0, 0, 1);
        expectAnswers(fail, tb, "call 8", 0, 0, 0, 0);
        tb.tickOneCycle();
        expectSizes(fail, tb, "call 9", 0, 0, 0, 0);
        expectAnswers(fail, tb, "call 9", 0, 0, 0, 1);
        if (!tb.state_table_2_qp_ctrl.empty()) expectEntry(fail, "call 9 QPI read QP10", tb.state_table_2_qp_ctrl.read(), n10);
        tb.tickOneCycle();
        expectAnswers(fail, tb, "call 10 (idle)", 0, 0, 0, 0);
        expectEvents(fail, tb, {});
        if (tb.readTx(12).resp_recvs_posted != 0x4321) fail("post to QP12 lost");
    }

    // strict priority: while RX has a request every call, CTRL / TX / QPI are never served (starvation, by design).
    // When RX stops they are served in priority order, nothing was lost
    void caseRxStarvesOthers(StateTableExtTestBench& tb, const FailFn& fail)
    {
        tb.rx_req_fsm_2_state_table.write(reqStateReq(11));
        tb.tx_hdr_bth_2_state_table.write(txStateReq(11));
        tb.qp_ctrl_2_state_table.write(ifStateReq(ap_uint<24>(11)));
        for (int i = 0; i < 64; ++i) {
            tb.rx_rsp_check_2_state_table.write(rxStateReq(10, false));
            tb.tickOneCycle();
            if (tb.state_table_2_rx_rsp_check.size() != 1 || !tb.state_table_2_rx_req_fsm.empty() || !tb.state_table_2_tx_hdr_bth.empty() ||
                !tb.state_table_2_qp_ctrl.empty()) {
                fail("call " + std::to_string(i) + ": not the RX request served");
                break;
            }
            tb.state_table_2_rx_rsp_check.read();
        }
        expectSizes(fail, tb, "after 64 RX calls", 0, 1, 1, 1);
        tb.tickOneCycle();
        expectAnswers(fail, tb, "RX stopped, call 1", 0, 1, 0, 0);
        tb.tickOneCycle();
        expectAnswers(fail, tb, "RX stopped, call 2", 0, 1, 1, 0);
        tb.tickOneCycle();
        expectAnswers(fail, tb, "RX stopped, call 3", 0, 1, 1, 1);
        expectEvents(fail, tb, {});
        while (!tb.state_table_2_rx_req_fsm.empty()) tb.state_table_2_rx_req_fsm.read();
        while (!tb.state_table_2_tx_hdr_bth.empty()) tb.state_table_2_tx_hdr_bth.read();
        while (!tb.state_table_2_qp_ctrl.empty()) tb.state_table_2_qp_ctrl.read();
    }

    // the same QP from several ports in one batch: each request sees exactly the requests served before it
    void caseSameQpAcrossPorts(StateTableExtTestBench& tb, const FailFn& fail)
    {
        // QP 14 never set up: RX and CTRL reads served before the setup are invalid, after it valid
        tb.qp_ctrl_2_state_table.write(ifStateReq(14, READY_SEND, 0x000500, 0x000600));
        tb.rx_rsp_check_2_state_table.write(rxStateReq(14, false));
        tb.rx_req_fsm_2_state_table.write(reqStateReq(14));
        tb.tickOneCycle();
        expectAnswers(fail, tb, "setup batch call 1", 1, 0, 0, 0);
        if (!tb.state_table_2_rx_rsp_check.empty() && tb.state_table_2_rx_rsp_check.read().valid) fail("RX read before the setup is valid");
        expectEvents(fail, tb, {}, "call 1");
        tb.tickOneCycle();
        expectAnswers(fail, tb, "setup batch call 2", 0, 1, 0, 0);
        if (!tb.state_table_2_rx_req_fsm.empty() && tb.state_table_2_rx_req_fsm.read().valid) fail("CTRL read before the setup is valid");
        expectEvents(fail, tb, {}, "call 2");
        tb.tickOneCycle();
        expectEvents(fail, tb, {qpStateEvent(14, false)}, "call 3 (setup)");
        if (!tb.rxValid(14) || !tb.ctrlValid(14)) fail("QP 14 not valid after the setup");

        // CTRL error and RX read pending together: RX (served first) still valid, the event comes in the call of the CTRL write
        tb.rx_req_fsm_2_state_table.write(reqStateReq(14, 0x000500, 7, true));
        tb.rx_rsp_check_2_state_table.write(rxStateReq(14, false));
        tb.tickOneCycle();
        if (tb.state_table_2_rx_rsp_check.empty() || !tb.state_table_2_rx_rsp_check.read().valid) fail("RX read served before the CTRL error is not valid");
        expectEvents(fail, tb, {}, "RX read call");
        tb.tickOneCycle();
        expectEvents(fail, tb, {qpStateEvent(14, true)}, "CTRL error call");
        if (tb.rxValid(14)) fail("QP 14 valid after the CTRL error");

        // TX write and QPI read pending together: the QPI read sees it. QPI setup and TX read pending together: TX reads the old entry
        tb.setup(14, 0x000500, 0x000600);
        expectEvents(fail, tb, {qpStateEvent(14, false)}, "setup again");
        tb.tx_hdr_bth_2_state_table.write(txStateReq(14, 0x000ABC));
        tb.qp_ctrl_2_state_table.write(ifStateReq(ap_uint<24>(14)));
        tb.tickOneCycle();
        tb.tickOneCycle();
        if (tb.state_table_2_qp_ctrl.empty() || tb.state_table_2_qp_ctrl.read().req_next_psn != 0x000ABC) fail("QPI read does not see the TX write before it");
        tb.qp_ctrl_2_state_table.write(ifStateReq(14, READY_SEND, 0x000DDD, 0x000EEE));
        tb.tx_hdr_bth_2_state_table.write(txStateReq(14));
        tb.tickOneCycle();
        if (tb.state_table_2_tx_hdr_bth.empty() || tb.state_table_2_tx_hdr_bth.read().req_next_psn != 0x000ABC) fail("TX read sees the setup served after it");
        tb.tickOneCycle();
        expectEvents(fail, tb, {qpStateEvent(14, false)}, "setup after TX read");
        if (tb.readTx(14).req_next_psn != 0x000DDD) fail("setup after the TX read lost");
    }

    // every writer, from a QP where every field holds a distinct value, written with two patterns: only its own fields change
    enum Writer { W_RX, W_CTRL, W_TX, W_POST, W_SELECTIVE };

    void checkOwnership(StateTableExtTestBench& tb, const FailFn& fail, Writer w, const stateTableEntry& p, const std::string& pname)
    {
        const uint32_t qpn = 20;
        const stateTableEntry base = dirty(tb, qpn, 0x010000);
        stateTableEntry exp = base;
        switch (w) {
        case W_RX:
            tb.rxWrite(qpn, p, false);
            exp.resp_epsn = p.resp_epsn; exp.retryCounter = p.retryCounter; exp.resp_bitmap = p.resp_bitmap; exp.resp_lastmap = p.resp_lastmap;
            exp.resp_immmap = p.resp_immmap; exp.resp_prev_ar = p.resp_prev_ar; exp.resp_max_rcv_psn = p.resp_max_rcv_psn;
            exp.resp_lowest_unsacked_psn = p.resp_lowest_unsacked_psn; exp.resp_rcvd_bytes = p.resp_rcvd_bytes;
            exp.resp_sack_trigger_cnt = p.resp_sack_trigger_cnt; exp.resp_rqmsn = p.resp_rqmsn; exp.resp_recvs_used = p.resp_recvs_used;
            break;
        case W_CTRL:
            tb.ctrlWrite(qpn, p.req_old_unack, p.req_retries, false);
            exp.req_old_unack = p.req_old_unack; exp.req_retries = p.req_retries;
            break;
        case W_TX:
            tb.txWrite(qpn, p.req_next_psn);
            exp.req_next_psn = p.req_next_psn;
            break;
        case W_POST:
            tb.post(qpn, p.resp_recvs_posted);
            exp.resp_recvs_posted = p.resp_recvs_posted;
            break;
        case W_SELECTIVE:
            tb.selective(qpn, p.req_next_psn);
            exp.req_next_psn = p.req_next_psn; exp.req_old_unack = p.req_next_psn; exp.req_old_valid = p.req_next_psn; exp.req_retries = 0;
            break;
        }
        expectEvents(fail, tb, {}, pname);
        expectEntry(fail, pname, tb.readTx(qpn), exp);
        if (!tb.rxValid(qpn) || !tb.ctrlValid(qpn)) fail(pname + ": QP no longer valid");
    }

    void caseOwnershipRx(StateTableExtTestBench& tb, const FailFn& fail)        { checkOwnership(tb, fail, W_RX, onesEntry(), "ones");  checkOwnership(tb, fail, W_RX, patternEntry(0xA5A500), "pattern"); }
    void caseOwnershipCtrl(StateTableExtTestBench& tb, const FailFn& fail)      { checkOwnership(tb, fail, W_CTRL, onesEntry(), "ones"); checkOwnership(tb, fail, W_CTRL, patternEntry(0xA5A500), "pattern"); }
    void caseOwnershipTx(StateTableExtTestBench& tb, const FailFn& fail)        { checkOwnership(tb, fail, W_TX, onesEntry(), "ones");   checkOwnership(tb, fail, W_TX, patternEntry(0xA5A500), "pattern"); }
    void caseOwnershipPost(StateTableExtTestBench& tb, const FailFn& fail)      { checkOwnership(tb, fail, W_POST, onesEntry(), "ones"); checkOwnership(tb, fail, W_POST, patternEntry(0xA5A500), "pattern"); }
    void caseOwnershipSelective(StateTableExtTestBench& tb, const FailFn& fail) { checkOwnership(tb, fail, W_SELECTIVE, onesEntry(), "ones"); checkOwnership(tb, fail, W_SELECTIVE, patternEntry(0xA5A500), "pattern"); }

    // a full setup from a QP with every field at its maximum: every field reset (retryCounter not asserted, see dut_state_table.cpp)
    void caseSetupFromOnes(StateTableExtTestBench& tb, const FailFn& fail)
    {
        const uint32_t qpn = 21;
        tb.setup(qpn, 0, 0);
        tb.rxWrite(qpn, onesEntry(), false);
        tb.ctrlWrite(qpn, 0xFFFFFF, 7, false);
        tb.txWrite(qpn, 0xFFFFFF);
        tb.post(qpn, 0xFFFF);
        expectEvents(fail, tb, {qpStateEvent(qpn, false)}, "first setup");
        tb.setup(qpn, 0x000001, 0x000001);
        expectEvents(fail, tb, {qpStateEvent(qpn, false)}, "second setup");
        stateTableEntry exp = patternEntry(0);
        exp.resp_epsn = 1; exp.resp_old_outstanding = 1; exp.resp_bitmap = 0; exp.resp_lastmap = 0; exp.resp_immmap = 0;
        exp.resp_prev_ar = false; exp.resp_max_rcv_psn = 0; exp.resp_lowest_unsacked_psn = 0; exp.resp_rcvd_bytes = 0;
        exp.resp_sack_trigger_cnt = 0; exp.resp_rqmsn = 1; exp.resp_recvs_posted = 0; exp.resp_recvs_used = 0;
        exp.req_next_psn = 1; exp.req_old_unack = 1; exp.req_old_valid = 1; exp.req_retries = 0; exp.state = READY_SEND;
        const stateTableEntry got = tb.readTx(qpn);
        exp.retryCounter = got.retryCounter;
        expectEntry(fail, "after setup", got, exp);
    }

    // ERROR through RX: one event on each stream; further errors from RX or CTRL emit nothing; reads invalid; post, selective and
    // TX writes do not leave ERROR and emit nothing; a full setup leaves it with (qpn, false); then ERROR again through CTRL
    void caseErrorLifecycle(StateTableExtTestBench& tb, const FailFn& fail)
    {
        const uint32_t qpn = 22;
        const stateTableEntry base = dirty(tb, qpn, 0x020000);
        tb.rxWrite(qpn, base, true);
        expectEvents(fail, tb, {qpStateEvent(qpn, true)}, "first RX error");
        tb.rxWrite(qpn, base, true);
        expectEvents(fail, tb, {}, "second RX error");
        tb.ctrlWrite(qpn, base.req_old_unack, base.req_retries, true);
        expectEvents(fail, tb, {}, "CTRL error in ERROR");
        if (tb.rxValid(qpn)) fail("RX read valid in ERROR");
        if (tb.ctrlValid(qpn)) fail("CTRL read valid in ERROR");
        if (tb.readQpi(qpn).state != ERROR) fail("QPI read: state not ERROR");

        tb.post(qpn, 9);
        tb.selective(qpn, 0x123456);
        tb.txWrite(qpn, 0x123460);
        tb.ctrlWrite(qpn, 0x123456, 0, false); // a CTRL write without error does not clear ERROR either
        tb.rxWrite(qpn, base, false);
        expectEvents(fail, tb, {}, "writes in ERROR");
        if (tb.rxValid(qpn) || tb.ctrlValid(qpn)) fail("left ERROR without a full setup");
        if (tb.readTx(qpn).state != ERROR) fail("TX read: state not ERROR after the writes");

        tb.setup(qpn, 0x000100, 0x000200);
        expectEvents(fail, tb, {qpStateEvent(qpn, false)}, "setup");
        if (!tb.rxValid(qpn) || !tb.ctrlValid(qpn)) fail("not valid after the setup");

        tb.ctrlWrite(qpn, 0x000100, 7, true);
        expectEvents(fail, tb, {qpStateEvent(qpn, true)}, "CTRL error after setup");
        tb.rxWrite(qpn, base, true);
        expectEvents(fail, tb, {}, "RX error after CTRL error");
        tb.setup(qpn, 0x000100, 0x000200);
        expectEvents(fail, tb, {qpStateEvent(qpn, false)}, "final setup");
    }

    // RX error and CTRL error on the same QP pending together: one event, in the first call
    void caseTwoErrorsOneBatch(StateTableExtTestBench& tb, const FailFn& fail)
    {
        const uint32_t qpn = 23;
        const stateTableEntry base = dirty(tb, qpn, 0x030000);
        tb.rx_rsp_check_2_state_table.write(StateTableExtTestBench::rxWriteReq(qpn, base, true));
        tb.rx_req_fsm_2_state_table.write(reqStateReq(qpn, 0, 0, true));
        tb.tickOneCycle();
        expectEvents(fail, tb, {qpStateEvent(qpn, true)}, "call 1");
        tb.tickOneCycle();
        expectEvents(fail, tb, {}, "call 2");
    }

    // errors on two QPs and an error + setup on a third, in one batch: events in service order, the neighbours untouched
    void caseErrorsSeveralQps(StateTableExtTestBench& tb, const FailFn& fail)
    {
        for (uint32_t q = 24; q < 28; ++q) dirty(tb, q, 0x040000 + 0x100 * q);
        const stateTableEntry e27 = tb.readTx(27);
        const stateTableEntry e24 = tb.readTx(24);
        tb.rx_rsp_check_2_state_table.write(StateTableExtTestBench::rxWriteReq(24, e24, true));
        tb.rx_req_fsm_2_state_table.write(reqStateReq(25, 0, 0, true));
        tb.rx_req_fsm_2_state_table.write(reqStateReq(26, 0, 0, true));
        tb.qp_ctrl_2_state_table.write(ifStateReq(26, READY_SEND, 0x000300, 0x000400));
        for (int i = 0; i < 4; ++i) tb.tickOneCycle();
        expectEvents(fail, tb, {qpStateEvent(24, true), qpStateEvent(25, true), qpStateEvent(26, true), qpStateEvent(26, false)});
        if (tb.rxValid(24) || tb.rxValid(25)) fail("QP 24 / 25 valid after the error");
        if (!tb.rxValid(26)) fail("QP 26 not valid after error then setup");
        if (!tb.rxValid(27)) fail("QP 27 (neighbour) not valid");
        expectEntry(fail, "QP 27 untouched", tb.readTx(27), e27);
    }

    // a remote-psn-only update and a post on a QP never set up: no event, the QP stays in RESET (invalid)
    void caseNeverSetUp(StateTableExtTestBench& tb, const FailFn& fail)
    {
        const uint32_t qpn = 29;
        tb.selective(qpn, 0x000777);
        tb.post(qpn, 4);
        tb.txWrite(qpn, 0x000778);
        expectEvents(fail, tb, {});
        if (tb.rxValid(qpn) || tb.ctrlValid(qpn)) fail("valid without a full setup");
        const stateTableEntry e = tb.readTx(qpn);
        if (e.state != RESET) fail("state " + std::to_string((int) e.state) + " != RESET");
    }

    // qpn >= MAX_QPS on every port, every kind of write (errors too): no event, the aliases (qpn % 256) and their neighbours
    // unchanged; every read answered once, RX / CTRL reads invalid even if the alias is valid
    void caseInvalidQpn(StateTableExtTestBench& tb, const FailFn& fail)
    {
        const uint32_t aliases[] = {0, 1, 5, 254, 255};
        std::vector<stateTableEntry> before;
        for (uint32_t a : aliases) before.push_back(dirty(tb, a, 0x050000 + 0x100 * a));
        const stateTableEntry w = onesEntry();
        for (uint32_t qpn : {0x100u, 0x105u, 0x1FFu, 0x8005u, 0xFFFFu}) {
            const std::string q = hex(qpn);
            tb.rxWrite(qpn, w, false);
            tb.rxWrite(qpn, w, true);
            tb.ctrlWrite(qpn, 0xFFFFFF, 7, false);
            tb.ctrlWrite(qpn, 0xFFFFFF, 7, true);
            tb.txWrite(qpn, 0xFFFFFF);
            tb.post(qpn, 0xFFFF);
            tb.selective(qpn, 0xFFFFFF);
            tb.setup(qpn, 0xFFFFFF, 0xFFFFFF);
            expectEvents(fail, tb, {}, "qpn " + q);
            if (tb.rxValid(qpn) || !tb.answered) fail("qpn " + q + ": RX read valid or not answered");
            if (tb.ctrlValid(qpn) || !tb.answered) fail("qpn " + q + ": CTRL read valid or not answered");
            tb.readTx(qpn);
            if (!tb.answered) fail("qpn " + q + ": TX read not answered");
            tb.readQpi(qpn);
            if (!tb.answered) fail("qpn " + q + ": QPI read not answered");
        }
        for (size_t i = 0; i < sizeof(aliases) / sizeof(aliases[0]); ++i) {
            expectEntry(fail, "QP " + std::to_string(aliases[i]), tb.readTx(aliases[i]), before[i]);
            if (!tb.rxValid(aliases[i])) fail("QP " + std::to_string(aliases[i]) + " no longer valid");
        }
    }

    // QP 0 and QP 255: a write to one end never reaches the other end or the neighbours
    void caseBoundaries(StateTableExtTestBench& tb, const FailFn& fail)
    {
        const uint32_t qps[] = {0, 1, 254, 255};
        std::vector<stateTableEntry> before;
        for (uint32_t q : qps) before.push_back(dirty(tb, q, 0x060000 + 0x100 * q));
        const stateTableEntry w = onesEntry();
        for (uint32_t target : {255u, 0u}) {
            tb.rxWrite(target, w, false);
            tb.ctrlWrite(target, 0xFFFFFF, 7, false);
            tb.txWrite(target, 0xFFFFFF);
            tb.post(target, 0xFFFF);
            for (size_t i = 0; i < 4; ++i) {
                if (qps[i] == target) continue;
                if (qps[i] == 255 && target == 0) continue; // 255 was written in the first round
                expectEntry(fail, "write " + std::to_string(target) + ", QP " + std::to_string(qps[i]), tb.readTx(qps[i]), before[i]);
            }
        }
        expectEvents(fail, tb, {});
        stateTableEntry e = tb.readTx(255);
        if (e.resp_rcvd_bytes != 0xFFFFFFFF || e.req_next_psn != 0xFFFFFF || e.resp_recvs_posted != 0xFFFF) fail("QP 255 writes lost");
        e = tb.readTx(0);
        if (e.resp_rcvd_bytes != 0xFFFFFFFF || e.req_next_psn != 0xFFFFFF || e.resp_recvs_posted != 0xFFFF) fail("QP 0 writes lost");
    }

    struct StateTableExtTestCase
    {
        const char* name;
        void (*run)(StateTableExtTestBench& tb, const FailFn& fail);
    };

    const StateTableExtTestCase stateTableExtTestCases[] = {
        {.name = "STATEX 01 all ports, several requests each", .run = caseAllPortsQueued},
        {.name = "STATEX 02 continuous RX starves the others", .run = caseRxStarvesOthers},
        {.name = "STATEX 03 same QP across ports",             .run = caseSameQpAcrossPorts},
        {.name = "STATEX 04 RX writes only its fields",        .run = caseOwnershipRx},
        {.name = "STATEX 05 CTRL writes only its fields",      .run = caseOwnershipCtrl},
        {.name = "STATEX 06 TX writes only req_next_psn",      .run = caseOwnershipTx},
        {.name = "STATEX 07 post writes only recvs_posted",    .run = caseOwnershipPost},
        {.name = "STATEX 08 remote psn only",                  .run = caseOwnershipSelective},
        {.name = "STATEX 09 setup from all ones",              .run = caseSetupFromOnes},
        {.name = "STATEX 10 ERROR lifecycle",                  .run = caseErrorLifecycle},
        {.name = "STATEX 11 RX and CTRL error in one batch",   .run = caseTwoErrorsOneBatch},
        {.name = "STATEX 12 errors on several QPs",            .run = caseErrorsSeveralQps},
        {.name = "STATEX 13 QP never set up",                  .run = caseNeverSetUp},
        {.name = "STATEX 14 qpn >= MAX_QPS on every port",     .run = caseInvalidQpn},
        {.name = "STATEX 15 QP 0 / QP 255 boundaries",         .run = caseBoundaries},
    };
}

int runStateTableExtTest()
{
    StateTableExtTestBench tb;
    int failures = 0;
    for (const StateTableExtTestCase& tc : stateTableExtTestCases) {
        std::cout << "\n" << tc.name << "\n" << std::endl;
        bool ok = true;
        FailFn fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            ok = false;
        };
        tc.run(tb, fail);

        // nothing left: every request served, no stray answer or event
        tb.tickOneCycle();
        if (!tb.rx_rsp_check_2_state_table.empty() || !tb.rx_req_fsm_2_state_table.empty() ||
            !tb.tx_hdr_bth_2_state_table.empty() || !tb.qp_ctrl_2_state_table.empty()) fail("requests left");
        if (!tb.state_table_2_rx_rsp_check.empty() || !tb.state_table_2_rx_req_fsm.empty() ||
            !tb.state_table_2_tx_hdr_bth.empty() || !tb.state_table_2_qp_ctrl.empty()) fail("stray answers");
        if (!tb.state_table_2_tx_req_wqe.empty() || !tb.m_axis_qp_state.empty()) fail("stray events");
        while (!tb.rx_rsp_check_2_state_table.empty()) tb.rx_rsp_check_2_state_table.read();
        while (!tb.rx_req_fsm_2_state_table.empty()) tb.rx_req_fsm_2_state_table.read();
        while (!tb.tx_hdr_bth_2_state_table.empty()) tb.tx_hdr_bth_2_state_table.read();
        while (!tb.qp_ctrl_2_state_table.empty()) tb.qp_ctrl_2_state_table.read();
        while (!tb.state_table_2_rx_rsp_check.empty()) tb.state_table_2_rx_rsp_check.read();
        while (!tb.state_table_2_rx_req_fsm.empty()) tb.state_table_2_rx_req_fsm.read();
        while (!tb.state_table_2_tx_hdr_bth.empty()) tb.state_table_2_tx_hdr_bth.read();
        while (!tb.state_table_2_qp_ctrl.empty()) tb.state_table_2_qp_ctrl.read();
        while (!tb.state_table_2_tx_req_wqe.empty()) tb.state_table_2_tx_req_wqe.read();
        while (!tb.m_axis_qp_state.empty()) tb.m_axis_qp_state.read();
        failures += !ok;
    }
    return failures;
}
