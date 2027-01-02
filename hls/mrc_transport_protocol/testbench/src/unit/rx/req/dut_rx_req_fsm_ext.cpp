#include <cstdint>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "mrc_transport_protocol/rx/req/rx_req_fsm.hpp"

// Sequences through rx_req_fsm (the single packets are in dut_rx_req_fsm.cpp).
// The state table is a stateful fake with the requestor-side behaviour of state_table:
//   - one request served per call, in FIFO order, so a read always sees the writes issued before it
//   - read of qpn (16 bits): (unack, max_psn_sent, retries, valid = set up && !ERROR && qpn < MAX_QPS) of entry qpn % MAX_QPS
//   - write (qpn < MAX_QPS only): unack, retries; error = true moves the QP to ERROR for good
// it receives:
// 1. rx_req_dispatch_2_rx_req_fsm          ACK / NAK (AETH), SACK (SETH.cack_psn), NACK (NETH.nack_psn, nack_reason)
// 2. transport_timer_2_rx_req_fsm       Local ACK Timeout retry limit exceeded -> QP ERROR (Table 6-11)
// 3. tx_req_wqe_2_rx_req_fsm        work request not sent (bad opcode / protection) -> QP ERROR (Table 6-11)
// priority rx_req_dispatch_2_rx_req_fsm > transport_timer_2_rx_req_fsm > tx_req_wqe_2_rx_req_fsm, one event in flight at a time (read, then at most one write)
// it outputs
// 1. rx_req_fsm_2_state_table  read, then at most one write of (unack, retries, error)
// 2. rx_req_fsm_2_transport_timer  restart when unack advances with PSNs still outstanding, stop on the transport ACK of max_psn_sent or on ERROR
// 3. rx_req_fsm_2_retransmitter_upd  release up to cack_psn: transport ACK only, also when stale (never for SACK)
// 4. rx_req_fsm_2_retransmitter_req  single retransmission of a NACKed PSN (retriable reasons, Table 7-3)
// 5. rx_req_fsm_2_rx_req_out          QP to ERROR, with the PSN and the reason

namespace
{
    #define RX_REQ_FSM_EXT_INSTID 12 // own static state (10-19 belong to this test set)

    enum Kind { ACK, SACK, NACK, TMO, WQE, PROT };
    const int NO = -1;
    const int RESTART = 0, STOP = 1, REARM = 2; // REARM: back to the default timeout, retries kept (7.4.4)

    struct QpInit { uint32_t qpn, unack, maxSent, retries; bool setup; };
    struct QpState
    {
        uint32_t unack, maxSent, retries; bool setup, error;
        bool operator==(const QpState& o) const { return unack == o.unack && maxSent == o.maxSent && retries == o.retries && setup == o.setup && error == o.error; }
        bool operator!=(const QpState& o) const { return !(*this == o); }
    };

    std::string hex(uint64_t v) { std::ostringstream s; s << "0x" << std::hex << v; return s.str(); }

    struct ReqFsmExtTestBench
    {
        hls::stream<mrcCtrlMeta<DATA_WIDTH> > rx_req_dispatch_2_rx_req_fsm;
        hls::stream<reqStateRsp>              state_table_2_rx_req_fsm;
        hls::stream<reqStateReq>              rx_req_fsm_2_state_table;
        hls::stream<rxTimerUpdate>            rx_req_fsm_2_transport_timer;
        hls::stream<retransUpdate>            rx_req_fsm_2_retransmitter_upd;
        hls::stream<retransmission>           rx_req_fsm_2_retransmitter_req;
        hls::stream<ap_uint<16> >             transport_timer_2_rx_req_fsm;
        hls::stream<wqeErr>                   tx_req_wqe_2_rx_req_fsm;
        hls::stream<mprWindowUpd>             rx_req_fsm_2_tx_req_gate;
        hls::stream<reqErrEvent>              rx_req_fsm_2_rx_req_out;

        // fake state table
        QpState table[MAX_QPS];
        std::vector<reqStateReq> reqLog; // every request served, in order
        bool stalled = false;

        void reset(const std::vector<QpInit>& qps)
        {
            for (unsigned q = 0; q < MAX_QPS; ++q) table[q] = QpState{0x777, 0x776, 0, false, false};
            for (const QpInit& i : qps) table[i.qpn] = QpState{i.unack, i.maxSent, i.retries, i.setup, false};
            reqLog.clear();
            stalled = false;
        }

        void serveOne()
        {
            if (rx_req_fsm_2_state_table.empty()) return;
            const reqStateReq r = rx_req_fsm_2_state_table.read();
            reqLog.push_back(r);
            if (r.write) {
                if (r.qpn < MAX_QPS) {
                    QpState& e = table[(unsigned) r.qpn];
                    e.unack   = r.unack_psn;
                    e.retries = r.retries;
                    if (r.error) e.error = true;
                }
            } else {
                const QpState& e = table[(unsigned) r.qpn % MAX_QPS];
                state_table_2_rx_req_fsm.write(reqStateRsp(e.unack, e.maxSent, e.retries, e.setup && !e.error && r.qpn < MAX_QPS));
            }
        }

        void tickOneCycle()
        {
            rx_req_fsm<DATA_WIDTH, RX_REQ_FSM_EXT_INSTID>(rx_req_dispatch_2_rx_req_fsm, state_table_2_rx_req_fsm, rx_req_fsm_2_state_table,
                                                          rx_req_fsm_2_transport_timer, rx_req_fsm_2_retransmitter_upd, rx_req_fsm_2_retransmitter_req, transport_timer_2_rx_req_fsm, tx_req_wqe_2_rx_req_fsm, rx_req_fsm_2_tx_req_gate, rx_req_fsm_2_rx_req_out);
            if (!stalled) serveOne();
        }

        bool idle() { return rx_req_dispatch_2_rx_req_fsm.empty() && transport_timer_2_rx_req_fsm.empty() && tx_req_wqe_2_rx_req_fsm.empty() && rx_req_fsm_2_state_table.empty() && state_table_2_rx_req_fsm.empty(); }

        // run until every event is processed (bounded), then a few idle calls to catch late outputs
        void settle()
        {
            for (int i = 0; i < 100000 && !idle(); ++i) tickOneCycle();
            for (int i = 0; i < 4; ++i) tickOneCycle();
        }

        void drainOutputs()
        {
            while (!rx_req_fsm_2_transport_timer.empty()) rx_req_fsm_2_transport_timer.read();
            while (!rx_req_fsm_2_retransmitter_upd.empty())   rx_req_fsm_2_retransmitter_upd.read();
            while (!rx_req_fsm_2_retransmitter_req.empty())   rx_req_fsm_2_retransmitter_req.read();
            while (!rx_req_fsm_2_rx_req_out.empty())           rx_req_fsm_2_rx_req_out.read();
        }

        void drainAll()
        {
            stalled = false;
            settle();
            drainOutputs();
            while (!rx_req_fsm_2_state_table.empty()) rx_req_fsm_2_state_table.read();
            while (!state_table_2_rx_req_fsm.empty()) state_table_2_rx_req_fsm.read();
        }

        // events
        void push(Kind k, uint32_t qpn, uint32_t psn, uint32_t code, int64_t bthPsn = NO)
        {
            if (k == TMO) { transport_timer_2_rx_req_fsm.write(qpn); return; }
            if (k == WQE || k == PROT) { tx_req_wqe_2_rx_req_fsm.write(wqeErr(qpn, k == PROT)); return; }
            mrcCtrlMeta<DATA_WIDTH> m;
            m.dest_qp       = qpn;
            m.partition_key = 0xFFFF;
            m.lengthOk      = true;
            m.udpLength     = 100;
            m.srcPort       = 0xC0DE;
            m.raw           = 0;
            if (k == ACK) {
                m.op_code = MRC_ACK;
                m.psn     = psn;                              // cack_psn of a transport ACK (Table 7-6)
                mrcSet8 (m.raw, 0, (ap_uint<8>) code);         // AETH syndrome
                mrcSet24(m.raw, 1, (ap_uint<24>) 0xABCDEF);    // MSN: only logged, completion is decided by PSN
            } else if (k == SACK) {
                m.op_code = MRC_SACK;
                m.psn     = bthPsn == NO ? psn : (uint32_t) bthPsn;
                mrcSet24(m.raw, 13, (ap_uint<24>) psn);        // SETH.cack_psn
                mrcSet64(m.raw, 20, (ap_uint<64>) 0);                     // bitmap empty: no hole to declare lost (loss detection: dut_rx_req_fsm_sack)
                mrcSet16(m.raw, 2, (ap_uint<16>) 3);           // ack_psn_offset
            } else {
                m.op_code = MRC_NACK;
                m.psn     = bthPsn == NO ? psn : (uint32_t) bthPsn;
                mrcSet8 (m.raw, 2,  (ap_uint<8>) code);        // NETH.nack_reason
                mrcSet24(m.raw, 13, (ap_uint<24>) psn);        // NETH.nack_psn
                mrcSet16(m.raw, 18, (ap_uint<16>) 0x1234);     // tx_timestamp
            }
            rx_req_dispatch_2_rx_req_fsm.write(m);
        }
    };

    // Step tables: one event, settle, check every output, the request log and the whole table
    struct Step
    {
        Kind     kind;
        uint32_t qpn;      // 24 bits for packets, 16 for timeout / wqe
        uint32_t psn;      // ACK: BTH.psn (cack); SACK: SETH.cack_psn; NACK: NETH.nack_psn
        uint32_t code;     // ACK: AETH syndrome; NACK: nack_reason
        int64_t  bthPsn;   // SACK / NACK: BTH.psn, NO = same as psn
        // expected outputs
        int      rel;      // release psn on rx_req_fsm_2_retransmitter_upd, NO = none
        int      timer;    // RESTART / STOP / NO
        int      rtx;      // retransmitted psn, NO = none
        int      err;      // reqErrType, NO = none
        bool     write;    // one state write
        // expected state of qpn afterwards (ignored when qpn >= MAX_QPS: the whole table must be untouched)
        uint32_t unack, retries; bool error;
    };

    struct SeqTestCase
    {
        const char* name;
        std::vector<QpInit> qps;
        std::vector<Step> steps;
    };

    const uint32_t A1F = 0x1F; // AETH ACK, credits 0x1F (always in MRC, 6.4)

    const SeqTestCase seqTestCases[] = {
        {"EXT S01 SACK sequence", {{20, 0x100, 0x105, 0, true}}, {
            //  kind  qpn psn    code bth  rel timer    rtx err write unack  retr  error
            {SACK, 20, 0x0FF, 0, NO, NO, NO,      NO, NO, false, 0x100, 0, false}, // cack = unack - 1: nothing new
            {SACK, 20, 0x100, 0, NO, NO, RESTART, NO, NO, true,  0x101, 0, false}, // cack = unack: progress by one
            {SACK, 20, 0x103, 0, NO, NO, RESTART, NO, NO, true,  0x104, 0, false},
            {SACK, 20, 0x101, 0, NO, NO, NO,      NO, NO, false, 0x104, 0, false}, // stale, reordered SACK
            {SACK, 20, 0x106, 0, NO, NO, NO,      NO, NO, false, 0x104, 0, false}, // max_psn_sent + 1: never sent
            {SACK, 20, 0x800104, 0, NO, NO, NO,   NO, NO, false, 0x104, 0, false}, // half the PSN space away
            {SACK, 20, 0x105, 0, NO, NO, RESTART, NO, NO, true,  0x106, 0, false}, // cack = max_psn_sent: the transport ACK is still missing, restart
            {SACK, 20, 0x105, 0, NO, NO, NO,      NO, NO, false, 0x106, 0, false}, // nothing outstanding any more
        }},
        {"EXT S02 SACK across the 24-bit wrap", {{21, 0xFFFFFD, 0x000002, 0, true}}, {
            {SACK, 21, 0xFFFFFE, 0, NO, NO, RESTART, NO, NO, true,  0xFFFFFF, 0, false},
            {SACK, 21, 0xFFFFFF, 0, NO, NO, RESTART, NO, NO, true,  0x000000, 0, false}, // unack wraps to 0
            {SACK, 21, 0xFFFFFC, 0, NO, NO, NO,      NO, NO, false, 0x000000, 0, false}, // stale, before the wrap
            {SACK, 21, 0x000003, 0, NO, NO, NO,      NO, NO, false, 0x000000, 0, false}, // never sent
            {SACK, 21, 0x000001, 0, NO, NO, RESTART, NO, NO, true,  0x000002, 0, false},
            {SACK, 21, 0x000002, 0, NO, NO, RESTART, NO, NO, true,  0x000003, 0, false},
            {SACK, 21, 0xFFFFFF, 0, NO, NO, NO,      NO, NO, false, 0x000003, 0, false},
        }},
        // SETH.cack_psn decides, BTH.psn is reserved in probe responses (7.4.6)
        {"EXT S03 SACK uses SETH.cack_psn, not BTH.psn", {{22, 0x100, 0x105, 0, true}}, {
            {SACK, 22, 0x101, 0, 0x104, NO, RESTART, NO, NO, true,  0x102, 0, false},
            {SACK, 22, 0x0FF, 0, 0x105, NO, NO,      NO, NO, false, 0x102, 0, false},
            {SACK, 22, 0x106, 0, 0x103, NO, NO,      NO, NO, false, 0x102, 0, false},
        }},
        // retries count NACKs since unack_psn last advanced (Table 7-3): a stale SACK keeps them, progress resets them
        {"EXT S04 SACK resets retries only on progress", {{23, 0x100, 0x105, 3, true}}, {
            {SACK, 23, 0x0FF, 0, NO, NO, NO,      NO, NO, false, 0x100, 3, false},
            {SACK, 23, 0x100, 0, NO, NO, RESTART, NO, NO, true,  0x101, 0, false},
        }},
        {"EXT A01 ACK sequence", {{24, 0x100, 0x105, 0, true}}, {
            {ACK, 24, 0x101, A1F, NO, 0x101, RESTART, NO, NO, true,  0x102, 0, false},
            {ACK, 24, 0x0FF, A1F, NO, 0x0FF, NO,      NO, NO, false, 0x102, 0, false}, // stale: released (nothing left), no write
            {ACK, 24, 0x106, A1F, NO, NO,    NO,      NO, NO, false, 0x102, 0, false}, // acknowledges a PSN never sent
            {ACK, 24, 0x105, A1F, NO, 0x105, STOP,    NO, NO, true,  0x106, 0, false},
            {ACK, 24, 0x105, A1F, NO, 0x105, STOP,    NO, NO, false, 0x106, 0, false}, // duplicate: stops a timer re-armed by a retransmission
        }},
        // a SACK already moved unack_psn: the ACKs still release (only the transport ACK completes, 7.2) but write nothing
        {"EXT A02 ACK after SACK moved unack", {{25, 0x100, 0x105, 0, true}}, {
            {SACK, 25, 0x104, 0,  NO, NO,    RESTART, NO, NO, true,  0x105, 0, false},
            {ACK,  25, 0x102, A1F, NO, 0x102, NO,     NO, NO, false, 0x105, 0, false},
            {ACK,  25, 0x104, A1F, NO, 0x104, NO,     NO, NO, false, 0x105, 0, false},
            {ACK,  25, 0x105, A1F, NO, 0x105, STOP,   NO, NO, true,  0x106, 0, false},
        }},
        // a SACK acknowledges everything: the timer runs until the transport ACK of the last packet, in case that ACK is lost (7.4.1)
        {"EXT A02b SACK of everything before its ACK", {{28, 0x100, 0x105, 0, true}}, {
            {SACK, 28, 0x105, 0,  NO, NO,    RESTART, NO, NO, true,  0x106, 0, false},
            {ACK,  28, 0x103, A1F, NO, 0x103, NO,     NO, NO, false, 0x106, 0, false}, // the last WRITE is not complete yet
            {ACK,  28, 0x105, A1F, NO, 0x105, STOP,   NO, NO, false, 0x106, 0, false},
        }},
        {"EXT A03 ACK across the 24-bit wrap", {{26, 0xFFFFFE, 0x000001, 2, true}}, {
            {ACK, 26, 0xFFFFFF, A1F, NO, 0xFFFFFF, RESTART, NO, NO, true,  0x000000, 0, false},
            {ACK, 26, 0x000001, A1F, NO, 0x000001, STOP,    NO, NO, true,  0x000002, 0, false},
            {ACK, 26, 0x000002, A1F, NO, NO,       NO,      NO, NO, false, 0x000002, 0, false},
        }},
        // AETH: the credit field of an ACK is not checked (6.4); RNR NAK not applicable (Table 6-11); NAK of a PSN not
        // outstanding is a Ghost Acknowledge (dropped); NAK at max_psn_sent is outstanding -> Class B, QP ERROR
        {"EXT A04 AETH variants and NAK window", {{27, 0x100, 0x105, 0, true}}, {
            {ACK, 27, 0x100, 0x00, NO, 0x100, RESTART, NO, NO, true, 0x101, 0, false},              // ACK, credits 0
            {ACK, 27, 0x101, 0x21, NO, NO,    NO,      NO, NO, false, 0x101, 0, false},             // RNR NAK
            {ACK, 27, 0x106, 0x62, NO, NO,    NO,      NO, NO, false, 0x101, 0, false},             // NAK max + 1
            {ACK, 27, 0x100, 0x62, NO, NO,    NO,      NO, NO, false, 0x101, 0, false},             // NAK unack - 1
            {ACK, 27, 0x105, 0x63, NO, NO,    STOP,    NO, REQ_ERR_REMOTE_NAK, true, 0x101, 0, true}, // NAK max
            {ACK, 27, 0x105, A1F,  NO, NO,    NO,      NO, NO, false, 0x101, 0, true},              // QP in ERROR
            {SACK, 27, 0x105, 0,   NO, NO,    NO,      NO, NO, false, 0x101, 0, true},
            {NACK, 27, 0x101, NACK_TRIMMED, NO, NO, NO, NO, NO, false, 0x101, 0, true},
            {TMO, 27, 0, 0,        NO, NO,    NO,      NO, NO, false, 0x101, 0, true},
        }},
        {"EXT A05 NAK Remote Access at unack", {{28, 0x100, 0x105, 4, true}}, {
            {ACK, 28, 0x100, 0x62, NO, NO, STOP, NO, REQ_ERR_REMOTE_NAK, true, 0x100, 4, true},
        }},
        // every retriable reason (Table 7-3) retransmits; non-head NACKs are free, head NACKs count; the 8th head NACK errors
        {"EXT N01 NACK retriable reasons and retry limit", {{30, 0x100, 0x105, 0, true}}, {
            {NACK, 30, 0x102, NACK_TRIMMED,         NO, NO, NO, 0x102, NO, true , 0x100, 0, false},
            {NACK, 30, 0x102, NACK_TRIMMED_LASTHOP, NO, NO, NO, 0x102, NO, true , 0x100, 0, false},
            {NACK, 30, 0x103, NACK_NO_BITMAP,       NO, NO, NO, 0x103, NO, true , 0x100, 0, false},
            {NACK, 30, 0x104, NACK_NO_PKT_BUFFER,   NO, NO, NO, 0x104, NO, true , 0x100, 0, false},
            {NACK, 30, 0x105, NACK_NO_RESOURCE,     NO, NO, NO, 0x105, NO, true , 0x100, 0, false},
            {NACK, 30, 0x101, NACK_PSN_OOR_WINDOW,  NO, NO, NO, 0x101, NO, true , 0x100, 0, false},
            {NACK, 30, 0x100, NACK_TRIMMED,         NO, NO, REARM, 0x100, NO, true,  0x100, 1, false},
            {NACK, 30, 0x100, NACK_TRIMMED_LASTHOP, NO, NO, REARM, 0x100, NO, true,  0x100, 2, false},
            {NACK, 30, 0x100, NACK_NO_BITMAP,       NO, NO, REARM, 0x100, NO, true,  0x100, 3, false},
            {NACK, 30, 0x100, NACK_NO_PKT_BUFFER,   NO, NO, REARM, 0x100, NO, true,  0x100, 4, false},
            {NACK, 30, 0x100, NACK_NO_RESOURCE,     NO, NO, REARM, 0x100, NO, true,  0x100, 5, false},
            {NACK, 30, 0x100, NACK_PSN_OOR_WINDOW,  NO, NO, REARM, 0x100, NO, true,  0x100, 6, false},
            {NACK, 30, 0x100, NACK_TRIMMED,         NO, NO, REARM, 0x100, NO, true,  0x100, 7, false}, // MRC_REQ_MAX_RETRIES-th retry
            {NACK, 30, 0x100, NACK_TRIMMED,         NO, NO, STOP, NO, REQ_ERR_RETRY_EXCEEDED, true, 0x100, 7, true},
            {NACK, 30, 0x100, NACK_TRIMMED,         NO, NO, NO, NO, NO, false, 0x100, 7, true},     // in ERROR
        }},
        // reserved / unknown NACK reasons: not in Table 7-17, ignored (no retry, no error, no counter change)
        {"EXT N02 NACK unknown reasons ignored", {{31, 0x100, 0x105, 2, true}}, {
            {NACK, 31, 0x100, 0x00, NO, NO, NO, NO, NO, false, 0x100, 2, false},
            {NACK, 31, 0x100, 0x03, NO, NO, NO, NO, NO, false, 0x100, 2, false},
            {NACK, 31, 0x100, 0x04, NO, NO, NO, NO, NO, false, 0x100, 2, false},
            {NACK, 31, 0x100, 0x05, NO, NO, NO, NO, NO, false, 0x100, 2, false},
            {NACK, 31, 0x100, 0x08, NO, NO, NO, NO, NO, false, 0x100, 2, false},
            {NACK, 31, 0x100, 0x09, NO, NO, NO, NO, NO, false, 0x100, 2, false},
            {NACK, 31, 0x100, 0x0C, NO, NO, NO, NO, NO, false, 0x100, 2, false},
            {NACK, 31, 0x100, 0x18, NO, NO, NO, NO, NO, false, 0x100, 2, false},
            {NACK, 31, 0x100, 0x1A, NO, NO, NO, NO, NO, false, 0x100, 2, false},
            {NACK, 31, 0x100, 0xFF, NO, NO, NO, NO, NO, false, 0x100, 2, false},
        }},
        // UNEXP_EVENT: Remote Operation Error, QP to ERROR (Table 7-3), only for an outstanding PSN
        {"EXT N03 NACK UNEXP_EVENT", {{32, 0x100, 0x105, 1, true}}, {
            {NACK, 32, 0x106, NACK_UNEXP_EVENT, NO, NO, NO,   NO, NO, false, 0x100, 1, false},
            {NACK, 32, 0x0FF, NACK_UNEXP_EVENT, NO, NO, NO,   NO, NO, false, 0x100, 1, false},
            {NACK, 32, 0x103, NACK_UNEXP_EVENT, NO, NO, STOP, NO, REQ_ERR_REMOTE_OP, true, 0x100, 1, true},
            {SACK, 32, 0x104, 0,                NO, NO, NO,   NO, NO, false, 0x100, 1, true},
            {ACK,  32, 0x104, A1F,              NO, NO, NO,   NO, NO, false, 0x100, 1, true},
        }},
        {"EXT N04 NACK window boundaries", {{33, 0x100, 0x105, 0, true}}, {
            {NACK, 33, 0x0FF, NACK_TRIMMED, NO, NO, NO, NO,    NO, false, 0x100, 0, false}, // unack - 1: already acked
            {NACK, 33, 0x106, NACK_TRIMMED, NO, NO, NO, NO,    NO, false, 0x100, 0, false}, // max + 1: never sent
            {NACK, 33, 0x105, NACK_TRIMMED, NO, NO, NO, 0x105, NO, true , 0x100, 0, false}, // = max_psn_sent
            {NACK, 33, 0x100, NACK_TRIMMED, NO, NO, REARM, 0x100, NO, true,  0x100, 1, false}, // = unack (head)
        }},
        {"EXT N05 NACK window across the wrap", {{34, 0xFFFFFE, 0x000001, 0, true}}, {
            {NACK, 34, 0xFFFFFD, NACK_TRIMMED, NO, NO, NO, NO,       NO, false, 0xFFFFFE, 0, false},
            {NACK, 34, 0x000002, NACK_TRIMMED, NO, NO, NO, NO,       NO, false, 0xFFFFFE, 0, false},
            {NACK, 34, 0x7FFFFE, NACK_TRIMMED, NO, NO, NO, NO,       NO, false, 0xFFFFFE, 0, false},
            {NACK, 34, 0xFFFFFF, NACK_TRIMMED, NO, NO, NO, 0xFFFFFF, NO, true , 0xFFFFFE, 0, false},
            {NACK, 34, 0x000000, NACK_TRIMMED, NO, NO, NO, 0x000000, NO, true , 0xFFFFFE, 0, false},
            {NACK, 34, 0x000001, NACK_TRIMMED, NO, NO, NO, 0x000001, NO, true , 0xFFFFFE, 0, false},
            {NACK, 34, 0xFFFFFE, NACK_TRIMMED, NO, NO, REARM, 0xFFFFFE, NO, true,  0xFFFFFE, 1, false},
        }},
        // NETH.nack_psn is the PSN of the trimmed / lost packet (7.5.5.6): BTH.psn must not be used instead
        {"EXT N06 NETH.nack_psn wins over BTH.psn", {{35, 0x100, 0x105, 0, true}}, {
            {NACK, 35, 0x101, NACK_TRIMMED, 0x100,    NO, NO, 0x101, NO, true , 0x100, 0, false},
            {NACK, 35, 0x100, NACK_TRIMMED, 0x200,    NO, REARM, 0x100, NO, true,  0x100, 1, false},
            {NACK, 35, 0x200, NACK_TRIMMED, 0x100,    NO, NO, NO,    NO, false, 0x100, 1, false},
            {NACK, 35, 0x200, NACK_UNEXP_EVENT, 0x103, NO, NO, NO,   NO, false, 0x100, 1, false},
        }},
        {"EXT N07 retries reset when unack advances", {{36, 0x100, 0x105, 0, true}}, {
            {NACK, 36, 0x100, NACK_TRIMMED, NO, NO,    REARM,      0x100, NO, true,  0x100, 1, false},
            {NACK, 36, 0x100, NACK_TRIMMED, NO, NO,    REARM,      0x100, NO, true,  0x100, 2, false},
            {NACK, 36, 0x100, NACK_TRIMMED, NO, NO,    REARM,      0x100, NO, true,  0x100, 3, false},
            {ACK,  36, 0x0FF, A1F,          NO, 0x0FF, NO,      NO,    NO, false, 0x100, 3, false}, // stale: keeps retries
            {SACK, 36, 0x100, 0,            NO, NO,    RESTART, NO,    NO, true,  0x101, 0, false},
            {NACK, 36, 0x101, NACK_TRIMMED, NO, NO,    REARM,      0x101, NO, true,  0x101, 1, false},
            {ACK,  36, 0x101, A1F,          NO, 0x101, RESTART, NO,    NO, true,  0x102, 0, false},
            {NACK, 36, 0x101, NACK_TRIMMED, NO, NO,    NO,      NO,    NO, false, 0x102, 0, false}, // now acked
        }},
        // retries already at the limit: NACKs of later PSNs never consume one, never error
        {"EXT N08 non-head NACKs at the retry limit", {{37, 0x100, 0x105, 7, true}}, {
            {NACK, 37, 0x101, NACK_TRIMMED, NO, NO, NO,   0x101, NO, true , 0x100, 7, false},
            {NACK, 37, 0x105, NACK_TRIMMED, NO, NO, NO,   0x105, NO, true , 0x100, 7, false},
            {NACK, 37, 0x101, NACK_TRIMMED, NO, NO, NO,   0x101, NO, true , 0x100, 7, false},
            {NACK, 37, 0x100, NACK_TRIMMED, NO, NO, STOP, NO,    REQ_ERR_RETRY_EXCEEDED, true, 0x100, 7, true},
        }},
        // local errors: once in ERROR, nothing more happens for the QP (not even a second error event)
        {"EXT L01 timeout then everything ignored", {{38, 0x100, 0x105, 0, true}}, {
            {TMO,  38, 0,     0,            NO, NO, STOP, NO, REQ_ERR_TIMEOUT, true, 0x100, 0, true},
            {TMO,  38, 0,     0,            NO, NO, NO,   NO, NO, false, 0x100, 0, true},
            {WQE,  38, 0,     0,            NO, NO, NO,   NO, NO, false, 0x100, 0, true},
            {SACK, 38, 0x102, 0,            NO, NO, NO,   NO, NO, false, 0x100, 0, true},
        }},
        {"EXT L02 wqe / protection errors", {{39, 0x100, 0x105, 0, true}, {40, 0x200, 0x1FF, 0, true}}, {
            {PROT, 39, 0, 0, NO, NO, STOP, NO, REQ_ERR_LOCAL_PROT, true, 0x100, 0, true},
            {WQE,  40, 0, 0, NO, NO, STOP, NO, REQ_ERR_LOCAL_WQE,  true, 0x200, 0, true}, // nothing outstanding: still ERROR
            {PROT, 40, 0, 0, NO, NO, NO,   NO, NO,                false, 0x200, 0, true},
        }},
        {"EXT L03 QP never set up", {{41, 0x100, 0x105, 0, false}}, {
            {SACK, 41, 0x101, 0,            NO, NO, NO, NO, NO, false, 0x100, 0, false},
            {ACK,  41, 0x101, A1F,          NO, NO, NO, NO, NO, false, 0x100, 0, false},
            {NACK, 41, 0x100, NACK_TRIMMED, NO, NO, NO, NO, NO, false, 0x100, 0, false},
            {TMO,  41, 0,     0,            NO, NO, NO, NO, NO, false, 0x100, 0, false},
            {WQE,  41, 0,     0,            NO, NO, NO, NO, NO, false, 0x100, 0, false},
        }},
        // a fresh connection: unack = initial PSN, max_psn_sent = initial - 1 (nothing sent)
        {"EXT L04 nothing sent yet", {{42, 0x000000, 0xFFFFFF, 0, true}}, {
            {SACK, 42, 0xFFFFFF, 0,            NO, NO,       NO, NO, NO, false, 0, 0, false},
            {ACK,  42, 0xFFFFFF, A1F,          NO, 0xFFFFFF, STOP, NO, NO, false, 0, 0, false},
            {ACK,  42, 0x000000, A1F,          NO, NO,       NO, NO, NO, false, 0, 0, false},
            {NACK, 42, 0x000000, NACK_TRIMMED, NO, NO,       NO, NO, NO, false, 0, 0, false},
            {NACK, 42, 0xFFFFFF, NACK_TRIMMED, NO, NO,       NO, NO, NO, false, 0, 0, false},
        }},
        // dest_qp >= MAX_QPS (24 bits): the 16-bit state read may alias a live QP, the packet must still be dropped
        {"EXT Q01 QPN aliasing", {{5, 0x100, 0x105, 0, true}, {0, 0x100, 0x105, 0, true}, {255, 0x100, 0x105, 0, true}}, {
            {SACK, 0x010005, 0x102, 0,                NO, NO, NO, NO, NO, false, 0, 0, false},
            {NACK, 0x010005, 0x100, NACK_TRIMMED,     NO, NO, NO, NO, NO, false, 0, 0, false},
            {NACK, 0x010005, 0x100, NACK_UNEXP_EVENT, NO, NO, NO, NO, NO, false, 0, 0, false},
            {ACK,  0x800005, 0x102, A1F,              NO, NO, NO, NO, NO, false, 0, 0, false},
            {ACK,  0x800005, 0x102, 0x61,             NO, NO, NO, NO, NO, false, 0, 0, false},
            {SACK, 0x000105, 0x102, 0,                NO, NO, NO, NO, NO, false, 0, 0, false},
            {SACK, 0x000100, 0x102, 0,                NO, NO, NO, NO, NO, false, 0, 0, false},
            {SACK, 0xFFFFFF, 0x102, 0,                NO, NO, NO, NO, NO, false, 0, 0, false},
            {SACK, 0x0100FF, 0x102, 0,                NO, NO, NO, NO, NO, false, 0, 0, false},
            {TMO,  0x0105,   0,     0,                NO, NO, NO, NO, NO, false, 0, 0, false},
            {WQE,  0xFFFF,   0,     0,                NO, NO, NO, NO, NO, false, 0, 0, false},
            {SACK, 5,        0x102, 0,                NO, NO, RESTART, NO, NO, true, 0x103, 0, false}, // QP 5 untouched
            {SACK, 0,        0x105, 0,                NO, NO, RESTART, NO, NO, true, 0x106, 0, false}, // lowest QPN
            {SACK, 255,      0x101, 0,                NO, NO, RESTART, NO, NO, true, 0x102, 0, false}, // highest QPN
        }},
        // two QPs, one in ERROR: the other keeps working, the ERROR one never changes
        {"EXT I01 error isolation", {{50, 0x100, 0x105, 0, true}, {51, 0x100, 0x105, 0, true}}, {
            {TMO,  50, 0,     0,            NO, NO,    STOP,    NO,    REQ_ERR_TIMEOUT, true, 0x100, 0, true},
            {SACK, 51, 0x101, 0,            NO, NO,    RESTART, NO,    NO, true,  0x102, 0, false},
            {SACK, 50, 0x101, 0,            NO, NO,    NO,      NO,    NO, false, 0x100, 0, true},
            {NACK, 51, 0x102, NACK_TRIMMED, NO, NO,    REARM,      0x102, NO, true,  0x102, 1, false},
            {ACK,  50, 0x103, A1F,          NO, NO,    NO,      NO,    NO, false, 0x100, 0, true},
            {ACK,  51, 0x105, A1F,          NO, 0x105, STOP,    NO,    NO, true,  0x106, 0, false},
        }},
    };

    bool runStep(ReqFsmExtTestBench& tb, const std::string& name, const Step& s)
    {
        bool ok = true;
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

        QpState before[MAX_QPS];
        for (unsigned q = 0; q < MAX_QPS; ++q) before[q] = tb.table[q];
        tb.reqLog.clear();

        tb.push(s.kind, s.qpn, s.psn, s.code, s.bthPsn);
        tb.settle();

        const uint32_t q16 = s.qpn & 0xFFFF;
        const bool exists = s.qpn < MAX_QPS;

        if (!tb.idle()) fail("event not fully processed");
        // requests: the read of qpn first, then at most the write of the same qpn
        size_t reads = 0, writes = 0;
        for (size_t i = 0; i < tb.reqLog.size(); ++i) {
            const reqStateReq& r = tb.reqLog[i];
            if (r.qpn != q16) fail("request for qpn " + hex(r.qpn) + " != " + hex(q16));
            if (!r.write) { ++reads; if (i != 0) fail("read after a write"); }
            else {
                ++writes;
                if (exists && (r.unack_psn != s.unack || r.retries != s.retries || r.error != s.error))
                    fail("write (" + hex(r.unack_psn) + ", " + hex(r.retries) + ", " + hex(r.error) + ") != (" + hex(s.unack) + ", " + hex(s.retries) + ", " + hex(s.error) + ")");
            }
        }
        if (reads != 1) fail("state reads " + std::to_string(reads) + " != 1");
        if (writes != (s.write ? 1u : 0u)) fail("state writes " + std::to_string(writes) + " != " + std::to_string(s.write));

        // outputs
        if (tb.rx_req_fsm_2_retransmitter_upd.size() != (s.rel == NO ? 0u : 1u)) fail("releases " + std::to_string(tb.rx_req_fsm_2_retransmitter_upd.size()) + " != " + std::to_string(s.rel != NO));
        if (!tb.rx_req_fsm_2_retransmitter_upd.empty()) {
            const retransUpdate u = tb.rx_req_fsm_2_retransmitter_upd.read();
            if (u.qpn != q16 || u.latest_acked_req != (uint32_t) s.rel || u.flush || u.op_code != MRC_ACK)
                fail("release (" + hex(u.qpn) + ", " + hex(u.latest_acked_req) + ", flush " + hex(u.flush) + ") != (" + hex(q16) + ", " + hex(s.rel) + ")");
        }
        if (tb.rx_req_fsm_2_transport_timer.size() != (s.timer == NO ? 0u : 1u)) fail("timer updates " + std::to_string(tb.rx_req_fsm_2_transport_timer.size()) + " != " + std::to_string(s.timer != NO));
        if (!tb.rx_req_fsm_2_transport_timer.empty()) {
            const rxTimerUpdate t = tb.rx_req_fsm_2_transport_timer.read();
            if (t.qpn != q16 || t.stop != (s.timer == STOP) || (!t.stop && t.keepRetries != (s.timer == REARM)))
                fail("timer (" + hex(t.qpn) + ", stop " + hex(t.stop) + ", keep retries " + hex(t.keepRetries) + ") != (" + hex(q16) + ", stop " + hex(s.timer == STOP) + ", keep retries " + hex(s.timer == REARM) + ")");
        }
        if (tb.rx_req_fsm_2_retransmitter_req.size() != (s.rtx == NO ? 0u : 1u)) fail("retransmissions " + std::to_string(tb.rx_req_fsm_2_retransmitter_req.size()) + " != " + std::to_string(s.rtx != NO));
        if (!tb.rx_req_fsm_2_retransmitter_req.empty()) {
            const retransmission r = tb.rx_req_fsm_2_retransmitter_req.read();
            if (r.qpn != q16 || r.psn != (uint32_t) s.rtx || !r.single)
                fail("retransmission (" + hex(r.qpn) + ", " + hex(r.psn) + ", single " + hex(r.single) + ") != (" + hex(q16) + ", " + hex(s.rtx) + ", single 1)");
        }
        if (tb.rx_req_fsm_2_rx_req_out.size() != (s.err == NO ? 0u : 1u)) fail("error events " + std::to_string(tb.rx_req_fsm_2_rx_req_out.size()) + " != " + std::to_string(s.err != NO));
        if (!tb.rx_req_fsm_2_rx_req_out.empty()) {
            const reqErrEvent e = tb.rx_req_fsm_2_rx_req_out.read();
            // psn: the PSN the error refers to (NAKed / NACKed PSN, unack_psn for local errors); code: AETH value or NACK reason
            const uint32_t expPsn  = (s.kind == ACK || s.kind == NACK) ? s.psn : before[q16 % MAX_QPS].unack;
            const uint32_t expCode = s.kind == ACK ? (s.code & 0x1F) : s.kind == NACK ? s.code : 0;
            if (e.qpn != q16 || e.type != (unsigned) s.err || e.psn != expPsn || e.code != expCode)
                fail("error event (" + hex(e.qpn) + ", type " + hex(e.type) + ", psn " + hex(e.psn) + ", code " + hex(e.code) + ") != (" +
                     hex(q16) + ", type " + hex(s.err) + ", psn " + hex(expPsn) + ", code " + hex(expCode) + ")");
        }

        // table: only qpn may change, and to the expected state
        for (unsigned q = 0; q < MAX_QPS; ++q) {
            if (exists && q == s.qpn) {
                const QpState& e = tb.table[q];
                if (e.unack != s.unack || e.retries != s.retries || e.error != s.error)
                    fail("state of qpn after (" + hex(e.unack) + ", " + hex(e.retries) + ", err " + hex(e.error) + ") != (" + hex(s.unack) + ", " + hex(s.retries) + ", err " + hex(s.error) + ")");
                if (e.maxSent != before[q].maxSent || e.setup != before[q].setup) fail("max_psn_sent / setup changed");
            } else if (tb.table[q] != before[q]) {
                fail("state of qpn " + hex(q) + " changed by an event of qpn " + hex(s.qpn));
            }
        }

        tb.drainOutputs();
        return ok;
    }

    int runSeqCase(ReqFsmExtTestBench& tb, const SeqTestCase& tc)
    {
        int failures = 0;
        tb.reset(tc.qps);
        for (size_t i = 0; i < tc.steps.size(); ++i) {
            const std::string name = std::string(tc.name) + " step " + std::to_string(i + 1);
            failures += !runStep(tb, name, tc.steps[i]);
        }
        tb.drainAll();
        return failures ? 1 : 0;
    }

    // Concurrency
    struct Ev { Kind kind; uint32_t qpn, psn, code; };

    // everything one QP produced, per stream, in order
    struct QpTrace
    {
        std::vector<std::string> writes, timer, rel, rtx, err;
        bool operator==(const QpTrace& o) const { return writes == o.writes && timer == o.timer && rel == o.rel && rtx == o.rtx && err == o.err; }
    };

    void collect(ReqFsmExtTestBench& tb, std::map<uint32_t, QpTrace>& tr, std::vector<uint32_t>* readOrder)
    {
        for (const reqStateReq& r : tb.reqLog) {
            if (r.write) tr[r.qpn].writes.push_back(hex(r.unack_psn) + "/" + hex(r.retries) + "/" + hex(r.error));
            else if (readOrder) readOrder->push_back(r.qpn);
        }
        tb.reqLog.clear();
        while (!tb.rx_req_fsm_2_transport_timer.empty()) { rxTimerUpdate t = tb.rx_req_fsm_2_transport_timer.read(); tr[t.qpn].timer.push_back(hex(t.stop)); }
        while (!tb.rx_req_fsm_2_retransmitter_upd.empty())   { retransUpdate u = tb.rx_req_fsm_2_retransmitter_upd.read();   tr[u.qpn].rel.push_back(hex(u.latest_acked_req) + "/" + hex(u.flush)); }
        while (!tb.rx_req_fsm_2_retransmitter_req.empty())   { retransmission r = tb.rx_req_fsm_2_retransmitter_req.read();  tr[r.qpn].rtx.push_back(hex(r.psn) + "/" + hex(r.single)); }
        while (!tb.rx_req_fsm_2_rx_req_out.empty())           { reqErrEvent e = tb.rx_req_fsm_2_rx_req_out.read();             tr[e.qpn].err.push_back(hex(e.type) + "/" + hex(e.psn) + "/" + hex(e.code)); }
    }

    // Three QPs (lowest, highest QPN, one across the PSN wrap) plus aliases of them, packets interleaved back to back with no
    // idle call. Each QP's outputs and final state must be exactly those of its packets processed alone.
    int runInterleavedIsolation(ReqFsmExtTestBench& tb)
    {
        int failures = 0;
        const char* name = "EXT C01 three QPs interleaved back to back";
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ++failures; };

        const std::vector<QpInit> qps = {{0, 0x10, 0x20, 0, true}, {1, 0xFFFFF0, 0x00000F, 0, true}, {255, 0x500, 0x510, 0, true}};
        const std::vector<std::vector<Ev> > seqs = {
            {{SACK, 0, 0x12, 0}, {NACK, 0, 0x13, NACK_TRIMMED}, {NACK, 0, 0x15, NACK_NO_BITMAP}, {ACK, 0, 0x14, A1F},
             {NACK, 0, 0x15, NACK_TRIMMED}, {ACK, 0, 0x0F, A1F}, {SACK, 0, 0x20, 0}, {NACK, 0, 0x20, NACK_TRIMMED}},
            {{SACK, 1, 0xFFFFFF, 0}, {ACK, 1, 0x5, A1F}, {NACK, 1, 0x6, NACK_TRIMMED}, {NACK, 1, 0x6, NACK_TRIMMED},
             {NACK, 1, 0x6, NACK_NO_RESOURCE}, {NACK, 1, 0x10, NACK_TRIMMED}, {SACK, 1, 0x0F, 0}, {ACK, 1, 0x0F, A1F}},
            {{NACK, 255, 0x500, NACK_TRIMMED}, {SACK, 255, 0x503, 0}, {NACK, 255, 0x504, NACK_UNEXP_EVENT}, {SACK, 255, 0x510, 0},
             {ACK, 255, 0x510, A1F}, {NACK, 255, 0x505, NACK_TRIMMED}},
            // aliases: dest_qp >= MAX_QPS whose 16 or 8 low bits are QPs 0, 1 and 255
            {{SACK, 0x010000, 0x15, 0}, {NACK, 0x0100FF, 0x500, NACK_TRIMMED}, {SACK, 0x000100, 0x12, 0}, {ACK, 0x010001, 0x5, A1F},
             {NACK, 0x800000, 0x10, NACK_UNEXP_EVENT}},
        };
        // expected final states, from the rules (not from a run)
        const QpState expFinal[3] = {{0x21, 0x20, 0, true, false}, {0x10, 0x0F, 0, true, false}, {0x504, 0x510, 0, true, true}};
        const uint32_t qpIdx[3] = {0, 1, 255};

        // reference: each QP alone, one packet at a time
        std::map<uint32_t, QpTrace> solo;
        QpState soloFinal[MAX_QPS];
        tb.reset(qps);
        for (const auto& seq : seqs)
            for (const Ev& e : seq) { tb.push(e.kind, e.qpn, e.psn, e.code); tb.settle(); collect(tb, solo, nullptr); }
        for (unsigned q = 0; q < MAX_QPS; ++q) soloFinal[q] = tb.table[q];
        for (int i = 0; i < 3; ++i)
            if (soloFinal[qpIdx[i]] != expFinal[i]) fail("QP " + hex(qpIdx[i]) + " alone: final state (" + hex(soloFinal[qpIdx[i]].unack) + ", " + hex(soloFinal[qpIdx[i]].retries) + ", err " + hex(soloFinal[qpIdx[i]].error) + ") not the expected one");
        if (solo.count(0x100) || solo.count(0x0100) || solo.count(0xFF00)) fail("output for an alias QPN");

        // interleaved, everything written before the first call
        std::vector<uint32_t> pushOrder, readOrder;
        tb.reset(qps);
        for (size_t k = 0; k < 8; ++k)
            for (const auto& seq : seqs)
                if (k < seq.size()) { tb.push(seq[k].kind, seq[k].qpn, seq[k].psn, seq[k].code); pushOrder.push_back(seq[k].qpn & 0xFFFF); }
        tb.settle();
        std::map<uint32_t, QpTrace> inter;
        collect(tb, inter, &readOrder);

        if (readOrder != pushOrder) fail("state reads not in arrival order (" + std::to_string(readOrder.size()) + " reads for " + std::to_string(pushOrder.size()) + " packets)");
        for (unsigned q = 0; q < MAX_QPS; ++q)
            if (tb.table[q] != soloFinal[q]) fail("QP " + hex(q) + ": final state differs from the QP alone");
        for (const auto& kv : solo)
            if (!(inter[kv.first] == kv.second)) fail("QP " + hex(kv.first) + ": outputs differ from the QP alone");
        for (const auto& kv : inter)
            if (!solo.count(kv.first) && !(kv.second == QpTrace())) fail("outputs for QP " + hex(kv.first) + " that had none alone");

        tb.drainAll();
        return failures ? 1 : 0;
    }

    // a packet, a timeout and a wqe error pending in the same call: rx_req_dispatch_2_rx_req_fsm > transport_timer_2_rx_req_fsm > tx_req_wqe_2_rx_req_fsm, nothing lost
    int runPriority(ReqFsmExtTestBench& tb)
    {
        int failures = 0;
        std::string name = "EXT C02 all three inputs pending";
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ++failures; };
        const std::vector<QpInit> qps = {{60, 0x100, 0x105, 0, true}, {61, 0x100, 0x105, 0, true}, {62, 0x200, 0x205, 0, true},
                                         {63, 0x300, 0x305, 0, true}, {64, 0x400, 0x405, 0, true}};

        tb.reset(qps);
        tb.push(SACK, 60, 0x101, 0);
        tb.push(SACK, 60, 0x102, 0);
        tb.push(NACK, 60, 0x103, NACK_TRIMMED);
        tb.push(TMO, 61, 0, 0);
        tb.push(TMO, 63, 0, 0);
        tb.push(WQE, 62, 0, 0);
        tb.push(PROT, 64, 0, 0);
        tb.settle();
        std::vector<uint32_t> reads;
        std::map<uint32_t, QpTrace> tr;
        collect(tb, tr, &reads);
        const std::vector<uint32_t> expReads = {60, 60, 60, 61, 63, 62, 64};
        if (reads != expReads) fail("service order is not packets, then timeouts, then wqe errors");
        const QpState exp60 = {0x103, 0x105, 1, true, false};
        if (tb.table[60] != exp60) fail("QP 60 state after its 3 packets");
        if (tr[60].rtx != std::vector<std::string>{hex(0x103) + "/" + hex(1)}) fail("QP 60 retransmission");
        if (tr[61].err != std::vector<std::string>{hex(REQ_ERR_TIMEOUT) + "/" + hex(0x100) + "/" + hex(0)})    fail("QP 61 timeout error");
        if (tr[63].err != std::vector<std::string>{hex(REQ_ERR_TIMEOUT) + "/" + hex(0x300) + "/" + hex(0)})    fail("QP 63 timeout error");
        if (tr[62].err != std::vector<std::string>{hex(REQ_ERR_LOCAL_WQE) + "/" + hex(0x200) + "/" + hex(0)})  fail("QP 62 wqe error");
        if (tr[64].err != std::vector<std::string>{hex(REQ_ERR_LOCAL_PROT) + "/" + hex(0x400) + "/" + hex(0)}) fail("QP 64 protection error");
        for (uint32_t q : {61u, 62u, 63u, 64u}) if (!tb.table[q].error) fail("QP " + hex(q) + " not in ERROR");
        tb.drainAll();

        // a packet arriving while a timeout is in flight is served right after it, before the other pending local events
        name = "EXT C03 packet arriving while a timeout is processed";
        tb.reset(qps);
        tb.push(TMO, 61, 0, 0);
        tb.push(TMO, 63, 0, 0);
        tb.push(WQE, 62, 0, 0);
        tb.tickOneCycle();                    // timeout of 61 loaded
        tb.push(SACK, 60, 0x104, 0);
        tb.settle();
        reads.clear(); tr.clear();
        collect(tb, tr, &reads);
        const std::vector<uint32_t> expReads2 = {61, 60, 63, 62};
        if (reads != expReads2) fail("service order is not 61 (in flight), 60 (packet), 63 (timeout), 62 (wqe)");
        if (tb.table[60].unack != 0x105 || tb.table[60].error) fail("QP 60 SACK not applied");
        if (tr[60].err.size() || tr[61].err.size() != 1 || tr[62].err.size() != 1 || tr[63].err.size() != 1) fail("error events per QP");
        tb.drainAll();
        return failures;
    }

    // back-to-back events of the SAME QP: every read must see the write of the previous event (read-after-write through the table)
    int runReadAfterWrite(ReqFsmExtTestBench& tb)
    {
        int failures = 0;
        std::string name;
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ++failures; };
        std::map<uint32_t, QpTrace> tr;

        // a) SACK and timeout of the same QP pending together: the SACK is applied first, the error reports the new unack_psn
        name = "EXT R01 SACK then timeout, same QP, back to back";
        tb.reset({{70, 0x100, 0x105, 0, true}});
        tb.push(SACK, 70, 0x102, 0);
        tb.push(TMO, 70, 0, 0);
        tb.settle(); tr.clear(); collect(tb, tr, nullptr);
        if (tr[70].err != std::vector<std::string>{hex(REQ_ERR_TIMEOUT) + "/" + hex(0x103) + "/" + hex(0)}) fail("timeout error does not carry the unack_psn written by the SACK");
        if (tr[70].timer != std::vector<std::string>{hex(0), hex(1)}) fail("timer: restart (SACK) then stop (ERROR)");
        if (tb.table[70] != QpState{0x103, 0x105, 0, true, true}) fail("final state");
        tb.drainAll();

        // b) 9 NACKs of the head back to back: retries 1..7, error on the 8th, the 9th finds the QP in ERROR
        name = "EXT R02 9 head NACKs back to back";
        tb.reset({{71, 0x100, 0x105, 0, true}});
        for (int i = 0; i < 9; ++i) tb.push(NACK, 71, 0x100, NACK_TRIMMED);
        tb.settle(); tr.clear(); collect(tb, tr, nullptr);
        std::vector<std::string> expW;
        for (int i = 1; i <= 7; ++i) expW.push_back(hex(0x100) + "/" + hex(i) + "/" + hex(0));
        expW.push_back(hex(0x100) + "/" + hex(7) + "/" + hex(1));
        if (tr[71].writes != expW) fail("writes are not retries 1..7 then ERROR");
        if (tr[71].rtx.size() != 7) fail("retransmissions " + std::to_string(tr[71].rtx.size()) + " != 7");
        if (tr[71].err != std::vector<std::string>{hex(REQ_ERR_RETRY_EXCEEDED) + "/" + hex(0x100) + "/" + hex(NACK_TRIMMED)}) fail("one RETRY_EXCEEDED error");
        // each of the 7 retried head NACKs re-arms the timer at the default value (7.4.4), the 8th stops it
        if (tr[71].timer != std::vector<std::string>{hex(0), hex(0), hex(0), hex(0), hex(0), hex(0), hex(0), hex(1)}) fail("7 re-arms then one timer stop");
        tb.drainAll();

        // c) NACK head, SACK of the head, NACK of the new head, NACK of the old head: 1, reset, 1, ignored
        name = "EXT R03 NACK / SACK / NACK back to back";
        tb.reset({{72, 0x100, 0x105, 0, true}});
        tb.push(NACK, 72, 0x100, NACK_TRIMMED);
        tb.push(SACK, 72, 0x100, 0);
        tb.push(NACK, 72, 0x101, NACK_TRIMMED);
        tb.push(NACK, 72, 0x100, NACK_TRIMMED);
        tb.settle(); tr.clear(); collect(tb, tr, nullptr);
        if (tr[72].rtx != std::vector<std::string>{hex(0x100) + "/" + hex(1), hex(0x101) + "/" + hex(1)}) fail("retransmissions");
        if (tr[72].writes != std::vector<std::string>{hex(0x100) + "/" + hex(1) + "/" + hex(0), hex(0x101) + "/" + hex(0) + "/" + hex(0),
                                                      hex(0x101) + "/" + hex(1) + "/" + hex(0)}) fail("writes");
        if (tb.table[72] != QpState{0x101, 0x105, 1, true, false}) fail("final state");
        tb.drainAll();

        // d) 6 SACKs, one PSN each, back to back up to max_psn_sent: 6 restarts, only a transport ACK stops
        name = "EXT R04 SACK train back to back";
        tb.reset({{73, 0x100, 0x105, 0, true}});
        for (uint32_t p = 0x100; p <= 0x105; ++p) tb.push(SACK, 73, p, 0);
        tb.settle(); tr.clear(); collect(tb, tr, nullptr);
        if (tr[73].timer != std::vector<std::string>{hex(0), hex(0), hex(0), hex(0), hex(0), hex(0)}) fail("timer updates");
        if (tr[73].writes.size() != 6) fail("writes " + std::to_string(tr[73].writes.size()) + " != 6");
        if (tb.table[73] != QpState{0x106, 0x105, 0, true, false}) fail("final state");
        if (!tr[73].rel.empty()) fail("a SACK released retransmitter entries");
        tb.drainAll();

        // e) ACK train interleaved with stale duplicates
        name = "EXT R05 ACK train with duplicates back to back";
        tb.reset({{74, 0x100, 0x105, 0, true}});
        const uint32_t acks[] = {0x101, 0x101, 0x100, 0x103, 0x102, 0x105, 0x105};
        for (uint32_t p : acks) tb.push(ACK, 74, p, A1F);
        tb.settle(); tr.clear(); collect(tb, tr, nullptr);
        if (tr[74].rel.size() != 7) fail("every ACK releases: " + std::to_string(tr[74].rel.size()) + " != 7");
        if (tr[74].writes != std::vector<std::string>{hex(0x102) + "/" + hex(0) + "/" + hex(0), hex(0x104) + "/" + hex(0) + "/" + hex(0),
                                                      hex(0x106) + "/" + hex(0) + "/" + hex(0)}) fail("writes only on progress");
        if (tr[74].timer != std::vector<std::string>{hex(0), hex(0), hex(1), hex(1)}) fail("timer updates");
        tb.drainAll();
        return failures;
    }

    // the state table answers late: nothing else is consumed, nothing is emitted until the response arrives
    int runStall(ReqFsmExtTestBench& tb)
    {
        int failures = 0;
        const char* name = "EXT C04 state table stalled";
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ++failures; };

        tb.reset({{80, 0x100, 0x105, 0, true}, {81, 0x100, 0x105, 0, true}, {82, 0x100, 0x105, 0, true}});
        tb.stalled = true;
        tb.push(SACK, 80, 0x101, 0);
        tb.push(SACK, 80, 0x102, 0);
        tb.push(TMO, 81, 0, 0);
        tb.push(WQE, 82, 0, 0);
        for (int i = 0; i < 20; ++i) tb.tickOneCycle();
        if (tb.rx_req_fsm_2_state_table.size() != 1) fail("requests while waiting " + std::to_string(tb.rx_req_fsm_2_state_table.size()) + " != 1");
        if (tb.rx_req_dispatch_2_rx_req_fsm.size() != 1 || tb.transport_timer_2_rx_req_fsm.size() != 1 || tb.tx_req_wqe_2_rx_req_fsm.size() != 1) fail("an input was consumed while waiting for the state");
        if (!tb.rx_req_fsm_2_transport_timer.empty() || !tb.rx_req_fsm_2_retransmitter_upd.empty() || !tb.rx_req_fsm_2_retransmitter_req.empty() || !tb.rx_req_fsm_2_rx_req_out.empty()) fail("output before the state arrived");

        // serve the read only: the decision happens, then everything else
        tb.serveOne();
        tb.tickOneCycle();
        tb.stalled = false;
        tb.settle();
        std::map<uint32_t, QpTrace> tr;
        collect(tb, tr, nullptr);
        if (tb.table[80] != QpState{0x103, 0x105, 0, true, false}) fail("QP 80 final state");
        if (!tb.table[81].error || !tb.table[82].error) fail("QP 81 / 82 not in ERROR");
        if (tr[80].timer.size() != 2) fail("QP 80 timer updates");
        tb.drainAll();
        return failures;
    }
} // namespace

int runRxReqFsmExtTest()
{
    ReqFsmExtTestBench tb;
    int failures = 0;

    tb.reset({});
    for (int i = 0; i < 8; ++i) tb.tickOneCycle();
    if (!tb.rx_req_fsm_2_state_table.empty() || !tb.rx_req_fsm_2_transport_timer.empty() || !tb.rx_req_fsm_2_retransmitter_upd.empty() || !tb.rx_req_fsm_2_retransmitter_req.empty() || !tb.rx_req_fsm_2_rx_req_out.empty()) {
        std::cerr << "[FAIL EXT I00 idle] output without input" << std::endl;
        ++failures;
    }
    tb.drainAll();

    for (size_t i = 0; i < sizeof(seqTestCases) / sizeof(seqTestCases[0]); ++i) {
        std::cout << "\n" << seqTestCases[i].name << "\n" << std::endl;
        failures += runSeqCase(tb, seqTestCases[i]);
    }
    failures += runInterleavedIsolation(tb);
    failures += runPriority(tb);
    failures += runReadAfterWrite(tb);
    failures += runStall(tb);

    return failures;
}
