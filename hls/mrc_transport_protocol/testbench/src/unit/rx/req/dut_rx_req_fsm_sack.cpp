#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/rx/req/rx_req_fsm.hpp"
#include "mrc_transport_protocol/state/state_table.hpp"

// SACK based fast loss detection (6.2.3, 7.4.5) and max_psn_range (7.4.4, 7.5.4): rx_req_fsm wired to a real state_table,
// so the per-QP rtxmap (PSNs already resent) and mpr are kept between SACKs
// it receives:
// 1. rx_req_dispatch_2_rx_req_fsm   SACKs (SETH: cack_psn, ack_psn_offset, sack_offset, 64-bit bitmap, mpr) and NACKs
// it outputs:
// 1. rx_req_fsm_2_retransmitter_req  one (base, 64-bit mask) request per SACK with lost PSNs: a hole is lost when it is
//                                    outstanding, MRC_SACK_LOSS_THRESH or more PSNs below the highest received PSN and was not
//                                    resent yet after a SACK or a NACK
// 2. rx_req_fsm_2_tx_req_gate        (qpn, acked, mpr) whenever unack_psn advances or the mpr changes
// 3. rx_req_fsm_2_transport_timer    re-arm (keep retries) when the head is among the lost PSNs

namespace
{
    #define RX_REQ_FSM_SACK_INSTID 42

    struct RxReqFsmSackTestBench
    {
        hls::stream<rxStateReq>               rx_rsp_check_2_state_table;
        hls::stream<reqStateReq>              rx_req_fsm_2_state_table;
        hls::stream<txStateReq>               tx_hdr_bth_2_state_table;
        hls::stream<ifStateReq>               qp_ctrl_2_state_table;
        hls::stream<rxStateRsp>               state_table_2_rx_rsp_check;
        hls::stream<reqStateRsp>              state_table_2_rx_req_fsm;
        hls::stream<stateTableEntry>          state_table_2_tx_hdr_bth;
        hls::stream<stateTableEntry>          state_table_2_qp_ctrl;
        hls::stream<qpStateEvent>             state_table_2_tx_req_gate;
        hls::stream<qpStateEvent>             m_axis_qp_state;

        hls::stream<mrcCtrlMeta<DATA_WIDTH> > rx_req_dispatch_2_rx_req_fsm;
        hls::stream<rxTimerUpdate>            rx_req_fsm_2_transport_timer;
        hls::stream<retransUpdate>            rx_req_fsm_2_retransmitter_upd;
        hls::stream<retransmission>           rx_req_fsm_2_retransmitter_req;
        hls::stream<ap_uint<16> >             transport_timer_2_rx_req_fsm;
        hls::stream<wqeErr>                   tx_req_wqe_2_rx_req_fsm;
        hls::stream<mprWindowUpd>             rx_req_fsm_2_tx_req_gate;
        hls::stream<reqErrEvent>              rx_req_fsm_2_rx_req_out;

        std::vector<retransmission> requests;
        std::vector<mprWindowUpd>   windows;
        std::vector<rxTimerUpdate>  timers;

        void tickOneCycle()
        {
            state_table<RX_REQ_FSM_SACK_INSTID>(rx_rsp_check_2_state_table, rx_req_fsm_2_state_table, tx_hdr_bth_2_state_table, qp_ctrl_2_state_table,
                                                state_table_2_rx_rsp_check, state_table_2_rx_req_fsm, state_table_2_tx_hdr_bth, state_table_2_qp_ctrl,
                                                state_table_2_tx_req_gate, m_axis_qp_state);
            rx_req_fsm<DATA_WIDTH, RX_REQ_FSM_SACK_INSTID>(rx_req_dispatch_2_rx_req_fsm, state_table_2_rx_req_fsm, rx_req_fsm_2_state_table,
                                                           rx_req_fsm_2_transport_timer, rx_req_fsm_2_retransmitter_upd, rx_req_fsm_2_retransmitter_req,
                                                           transport_timer_2_rx_req_fsm, tx_req_wqe_2_rx_req_fsm, rx_req_fsm_2_tx_req_gate, rx_req_fsm_2_rx_req_out);
            while (!rx_req_fsm_2_retransmitter_req.empty()) requests.push_back(rx_req_fsm_2_retransmitter_req.read());
            while (!rx_req_fsm_2_tx_req_gate.empty()) windows.push_back(rx_req_fsm_2_tx_req_gate.read());
            while (!rx_req_fsm_2_transport_timer.empty()) timers.push_back(rx_req_fsm_2_transport_timer.read());
            while (!rx_req_fsm_2_retransmitter_upd.empty()) rx_req_fsm_2_retransmitter_upd.read();
            while (!state_table_2_tx_req_gate.empty()) state_table_2_tx_req_gate.read();
            while (!m_axis_qp_state.empty()) m_axis_qp_state.read();
        }
        void run(int n) { for (int i = 0; i < n; i++) tickOneCycle(); }
        void clear() { requests.clear(); windows.clear(); timers.clear(); }

        void sack(int qpn, uint32_t cack, int16_t ackOff, int16_t sackOff, ap_uint<64> bitmap, uint8_t mpr = 0, bool pr = false)
        {
            SackExHeader<DATA_WIDTH> h;
            h.setRawHeader(0);
            h.setMarkAndPr(0, pr);
            h.setAckPsnOffset((ap_uint<16>) (uint16_t) ackOff);
            h.setPdcids(qpn, qpn);
            h.setCackPsn(cack);
            h.setMpr(mpr);
            h.setSackOffset((ap_uint<16>) (uint16_t) sackOff);
            h.setSackBitmap(bitmap);
            mrcCtrlMeta<DATA_WIDTH> m;
            m.op_code  = MRC_SACK;
            m.dest_qp  = qpn;
            m.psn      = cack;
            m.lengthOk = true;
            m.raw      = 0;
            m.raw(SACK_SIZE - 1, 0) = h.getRawHeader();
            rx_req_dispatch_2_rx_req_fsm.write(m);
            run(20);
        }

        void nack(int qpn, uint32_t psn, uint8_t reason)
        {
            mrcCtrlMeta<DATA_WIDTH> m;
            m.op_code  = MRC_NACK;
            m.dest_qp  = qpn;
            m.psn      = psn;
            m.lengthOk = true;
            m.raw      = 0;
            mrcSet8 (m.raw, 2,  (ap_uint<8>) reason);   // NETH.nack_reason
            mrcSet24(m.raw, 13, (ap_uint<24>) psn);     // NETH.nack_psn
            rx_req_dispatch_2_rx_req_fsm.write(m);
            run(20);
        }
    };

    // bits 0..n-1 set (PSNs sack_base .. sack_base + n - 1 received) except the holes
    ap_uint<64> received(int n, std::vector<int> holes)
    {
        ap_uint<64> b = n >= 64 ? ~(ap_uint<64>) 0 : (ap_uint<64>) ((((ap_uint<65>) 1) << n) - 1);
        for (int h : holes) b[h] = 0;
        return b;
    }
    ap_uint<64> bits(std::vector<int> set)
    {
        ap_uint<64> b = 0;
        for (int i : set) b[i] = 1;
        return b;
    }
}

int runRxReqFsmSackTest()
{
    RxReqFsmSackTestBench tb;
    int failures = 0;
    auto check = [&](const std::string& name, bool ok) {
        if (!ok) { std::cerr << "[FAIL " << name << "]" << std::endl; ++failures; }
    };
    auto oneRequest = [&](const std::string& name, uint32_t base, ap_uint<64> mask) {
        bool ok = tb.requests.size() == 1 && tb.requests[0].single && tb.requests[0].psn == base && tb.requests[0].mask == mask;
        if (!ok && !tb.requests.empty())
            std::cerr << "  got " << tb.requests.size() << " request(s), first base 0x" << std::hex << tb.requests[0].psn
                      << " mask 0x" << tb.requests[0].mask.to_string(16) << std::dec << std::endl;
        check(name + " (" + std::to_string(tb.requests.size()) + " requests)", ok);
    };
    const int qpn = 2;

    // PSNs 0x100..0x13B sent (60 packets)
    tb.qp_ctrl_2_state_table.write(ifStateReq(qpn, READY_SEND, 0x100, 0));
    tb.run(10);
    tb.tx_hdr_bth_2_state_table.write(txStateReq(qpn, 0x100 + 60));
    tb.run(10);
    tb.clear();

    // S1: cack 0x100, bitmap at 0x101: 0x101..0x11F received except 0x103 and 0x10A. Highest 0x11F, limit 0x11F - 16 = 0x10F
    tb.sack(qpn, 0x100, 31, 1, received(31, {2, 9}));
    oneRequest("S1 holes 0x103 and 0x10A lost", 0x101, bits({2, 9}));
    check("S1 tx_req_gate told: 1 acked, mpr MRC_MPR", tb.windows.size() == 1 && tb.windows[0].qpn == qpn && tb.windows[0].acked == 1 && tb.windows[0].mpr == MRC_MPR);
    check("S1 progress restarts the timer", tb.timers.size() == 1 && !tb.timers[0].stop && !tb.timers[0].keepRetries);
    tb.clear();

    // S2: the same SACK again: at most once
    tb.sack(qpn, 0x100, 31, 1, received(31, {2, 9}));
    check("S2 nothing resent twice", tb.requests.empty());

    // S3: a hole less than MRC_SACK_LOSS_THRESH below the front is reordering (0x119 > 0x10F)
    tb.sack(qpn, 0x100, 31, 1, received(31, {2, 9, 24}));
    check("S3 hole near the front not resent", tb.requests.empty());

    // S4: cack 0x104, bitmap at 0x105, received up to 0x132: 0x10A was resent, 0x119 is now far enough below (limit 0x122)
    tb.clear();
    tb.sack(qpn, 0x104, 46, 1, received(46, {5, 20}));
    oneRequest("S4 only 0x119 is new", 0x105, bits({20}));

    // S5: the mark follows unack_psn: cack 0x118, 0x119 missing again, received up to 0x136
    tb.clear();
    tb.sack(qpn, 0x118, 30, 1, received(30, {0}));
    check("S5 0x119 stays marked after unack_psn moved", tb.requests.empty());

    // S6: no progress, 0x11A lost (the head 0x119 was already resent): no timer update
    tb.clear();
    tb.sack(qpn, 0x118, 0, 1, received(34, {0, 1}));
    oneRequest("S6 0x11A lost", 0x119, bits({1}));
    check("S6 a lost PSN after the head does not touch the timer", tb.timers.empty());

    // S7: probe response (pr = 1): ack_psn_offset is a probe id, only the bitmap counts. Received up to 0x13A but 0x11C
    tb.clear();
    tb.sack(qpn, 0x118, 0x7FFF, 1, received(34, {0, 1, 3}), 0, true);
    oneRequest("S7 probe response: only 0x11C", 0x119, bits({3}));

    // S8: holes past max_psn_sent are not lost (never sent)
    tb.clear();
    tb.sack(qpn, 0x130, 40, 1, received(11, {}) | bits({20, 39}));
    check("S8 nothing past max_psn_sent 0x13B", tb.requests.empty());

    // S9: a NACK marks its PSN: SACK loss detection leaves it to the NACK retry
    tb.clear();
    tb.nack(qpn, 0x135, NACK_TRIMMED);
    check("S9 NACK resends 0x135", tb.requests.size() == 1 && tb.requests[0].psn == 0x135 && tb.requests[0].mask == 1);
    tb.clear();
    tb.sack(qpn, 0x130, 0x0B, 1, received(11, {4}));   // 0x131..0x13B received except 0x135
    check("S9 0x135 not resent again", tb.requests.empty());

    // S10: without Dynamic MPR SACK.mpr is ignored (7.5.4). With it, max_psn_range comes from a SACK that advances cack_psn
    // (2 * 128 packets), ignored without progress
    tb.clear();
    tb.sack(qpn, 0x131, 0, 1, 0, 2);
    check("S10 mpr 2 ignored without Dynamic MPR", tb.windows.size() == 1 && tb.windows[0].mpr == MRC_MPR && tb.windows[0].acked == 1);
    tb.qp_ctrl_2_state_table.write(ifStateReq::dynMpr(qpn, true));
    tb.run(10);
    tb.clear();
    tb.sack(qpn, 0x132, 0, 1, 0, 2);
    check("S10 mpr 256 reported with 1 acked", tb.windows.size() == 1 && tb.windows[0].mpr == 256 && tb.windows[0].acked == 1);
    tb.clear();
    tb.sack(qpn, 0x132, 0, 1, 0, 1);
    check("S10 mpr ignored without cack progress", tb.windows.empty());
    tb.sack(qpn, 0x133, 0, 1, 0, 0);
    check("S10 mpr 0 keeps 256", tb.windows.size() == 1 && tb.windows[0].mpr == 256);

    // S11: everything acknowledged: no loss, the timer runs until the transport ACK (7.4.1)
    tb.clear();
    tb.sack(qpn, 0x13B, 0, 1, 0);
    check("S11 all acked", tb.requests.empty() && tb.timers.size() == 1 && !tb.timers[0].stop);

    // S12: the head itself lost, without progress: the timer goes back to the default value, retries kept (7.4.4)
    const int q3 = 5;
    tb.qp_ctrl_2_state_table.write(ifStateReq(q3, READY_SEND, 0x200, 0));
    tb.run(10);
    tb.tx_hdr_bth_2_state_table.write(txStateReq(q3, 0x200 + 40));
    tb.run(10);
    tb.clear();
    tb.sack(q3, 0x1FF, 0, 1, received(40, {0}));   // cack = unack - 1, 0x200 missing, 0x201..0x227 received
    oneRequest("S12 head 0x200 lost", 0x200, bits({0}));
    check("S12 head lost re-arms the timer, retries kept", tb.timers.size() == 1 && !tb.timers[0].stop && tb.timers[0].keepRetries);
    check("S12 no progress, no window update", tb.windows.empty());

    // S13: across the 24-bit wrap
    const int q2 = 4;
    tb.qp_ctrl_2_state_table.write(ifStateReq(q2, READY_SEND, 0xFFFFF0, 0));
    tb.run(10);
    tb.tx_hdr_bth_2_state_table.write(txStateReq(q2, 0x000030));
    tb.run(10);
    tb.clear();
    tb.sack(q2, 0xFFFFF0, 40, 1, received(40, {14}));   // 0xFFFFF1.. received except 0xFFFFFF, highest 0x000018
    oneRequest("S13 0xFFFFFF lost across the wrap", 0xFFFFF1, bits({14}));
    return failures;
}
