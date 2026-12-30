#include <cstdint>
#include <iostream>
#include <string>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "mrc_transport_protocol/rx/req/rx_req_fsm.hpp"

// it receives:
// 1. rx_req_dispatch_2_rx_req_fsm            requestor-side control packets (ACK / NAK, SACK, NACK) from rx_req_dispatch
// 2. state_table_2_rx_req_fsm    requestor state of dest_qp: unack_psn, max_psn_sent, retries, error, valid
// it outputs
// 1. rx_req_fsm_2_state_table    the state read of dest_qp, then at most one write back
// 2. rx_req_fsm_2_transport_timer  Local ACK timer stop / restart
// 3. rx_req_fsm_2_retransmitter_upd    release up to cack_psn (transport ACK only)
// 4. rx_req_fsm_2_retransmitter_req    retransmission of a NACKed PSN
// 5. rx_req_fsm_2_rx_req_out            QP in ERROR
// a Local ACK Timeout retry limit exceeded (transport_timer_2_rx_req_fsm) is processed like a packet
// a packet for a QP whose state says valid = false produces only the read

namespace
{
    #define RX_REQ_FSM_INSTID 2 // own static state, not shared with the integration test (instances 0 and 1)

    struct ReqFsmTestCase
    {
        const char* name;

        // input: the packet
        uint8_t syndrome; // AETH: 0x1F ACK, 0x61 NAK Invalid Request
        uint32_t qpn;
        uint32_t psn;     // cack_psn of an ACK

        // input: the state of qpn
        uint32_t unack_psn;
        uint32_t max_psn_sent;
        bool valid;

        // expected outputs
        bool exp_state_write;
        bool exp_release;
        bool exp_timer;
        bool exp_error;

        bool timeout; // input is a transport_timer_2_rx_req_fsm event for qpn instead of a packet
        bool wqe;     // input is a tx_req_wqe_2_rx_req_fsm event for qpn instead of a packet
        bool prot;    // with wqe: the event is a Local Memory Protection Error
    };

    struct ReqFsmTestBench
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

        void tickOneCycle()
        {
            rx_req_fsm<DATA_WIDTH, RX_REQ_FSM_INSTID>(rx_req_dispatch_2_rx_req_fsm, state_table_2_rx_req_fsm, rx_req_fsm_2_state_table,
                                                      rx_req_fsm_2_transport_timer, rx_req_fsm_2_retransmitter_upd, rx_req_fsm_2_retransmitter_req, transport_timer_2_rx_req_fsm, tx_req_wqe_2_rx_req_fsm, rx_req_fsm_2_tx_req_gate, rx_req_fsm_2_rx_req_out);
        }
    };

    bool runAndCheck(ReqFsmTestBench& tb, const ReqFsmTestCase& tc)
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            returnValue = false;
        };
        auto expect = [&](const std::string& field, size_t got, size_t exp) {
            if (got != exp) fail(field + " " + std::to_string(got) + " != " + std::to_string(exp));
        };

        mrcCtrlMeta<DATA_WIDTH> m;
        m.op_code  = MRC_ACK;
        m.dest_qp  = tc.qpn;
        m.psn      = tc.psn;
        m.lengthOk = true;
        m.raw      = tc.syndrome;
        if (tc.timeout)
            tb.transport_timer_2_rx_req_fsm.write(tc.qpn);
        else if (tc.wqe)
            tb.tx_req_wqe_2_rx_req_fsm.write(wqeErr(tc.qpn, tc.prot));
        else
            tb.rx_req_dispatch_2_rx_req_fsm.write(m);

        // LOAD: the read of dest_qp, answered like the state table does
        tb.tickOneCycle();
        expect("state reads", tb.rx_req_fsm_2_state_table.size(), 1);
        if (!tb.rx_req_fsm_2_state_table.empty()) {
            const reqStateReq read = tb.rx_req_fsm_2_state_table.read();
        if (read.write || read.qpn != (tc.qpn & 0xFFFF)) fail("first request is not the read of qpn");        }
        tb.state_table_2_rx_req_fsm.write(reqStateRsp(tc.unack_psn, tc.max_psn_sent, 0, tc.valid));

        // PROCESS
        tb.tickOneCycle();
        expect("state writes",    tb.rx_req_fsm_2_state_table.size(),   tc.exp_state_write);
        expect("releases",        tb.rx_req_fsm_2_retransmitter_upd.size(),   tc.exp_release);
        expect("timer updates",   tb.rx_req_fsm_2_transport_timer.size(), tc.exp_timer);
        expect("error events",    tb.rx_req_fsm_2_rx_req_out.size(),           tc.exp_error);
        if (tc.wqe && !tb.rx_req_fsm_2_rx_req_out.empty()) // the reason reported for a work request that is not sent
            expect("error type", tb.rx_req_fsm_2_rx_req_out.read().type, tc.prot ? REQ_ERR_LOCAL_PROT : REQ_ERR_LOCAL_WQE);
        expect("retransmissions", tb.rx_req_fsm_2_retransmitter_req.size(),   0);
        if (!tb.state_table_2_rx_req_fsm.empty()) fail("state response not consumed");

        while (!tb.rx_req_fsm_2_state_table.empty())   tb.rx_req_fsm_2_state_table.read();
        while (!tb.rx_req_fsm_2_retransmitter_upd.empty())   tb.rx_req_fsm_2_retransmitter_upd.read();
        while (!tb.rx_req_fsm_2_transport_timer.empty()) tb.rx_req_fsm_2_transport_timer.read();
        while (!tb.rx_req_fsm_2_rx_req_out.empty())           tb.rx_req_fsm_2_rx_req_out.read();
        while (!tb.state_table_2_rx_req_fsm.empty())   tb.state_table_2_rx_req_fsm.read();

        return returnValue;
    }

    // each ACK / NAK is sent twice: once to a valid QP (the reference), once with the same state but valid = false
    const ReqFsmTestCase reqFsmTestCases[] = {
        // ACK of 0x102 with 0x100..0x105 outstanding: unack moves to 0x103, 0x100..0x102 released, timer restarted
        {.name = "REQ 01 ACK valid QP",     .syndrome = 0x1F, .qpn = 5,     .psn = 0x102, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = true,  .exp_release = true,  .exp_timer = true,  .exp_error = false},
        {.name = "REQ 02 ACK invalid QP",   .syndrome = 0x1F, .qpn = 6,     .psn = 0x102, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = false,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false},
        {.name = "REQ 03 ACK qpn 0x105",    .syndrome = 0x1F, .qpn = 0x105, .psn = 0x102, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = false,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false},

        // NAK Invalid Request: QP in ERROR, state written, timer stopped
        {.name = "REQ 04 NAK valid QP",     .syndrome = 0x61, .qpn = 5,     .psn = 0x103, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = true,  .exp_release = false, .exp_timer = true,  .exp_error = true},
        {.name = "REQ 05 NAK invalid QP",   .syndrome = 0x61, .qpn = 6,     .psn = 0x103, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = false,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false},
        // dest_qp 0x010005: the state read keeps 16 bits and gets QP 5's state (valid), but the QP does not exist
        {.name = "REQ 06 ACK qpn 0x010005", .syndrome = 0x1F, .qpn = 0x010005, .psn = 0x102, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false},

        // Ghost Acknowledge (Table 6-11): NAK of 0x0FF, already acknowledged (unack 0x100), silently dropped
        {.name = "REQ 07 NAK ghost psn",    .syndrome = 0x61, .qpn = 5,     .psn = 0x0FF, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false},
        // NAK PSN Sequence Error: not applicable in MRC (Table 6-11), ignored
        {.name = "REQ 08 NAK PSN seq err",  .syndrome = 0x60, .qpn = 5,     .psn = 0x103, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false},
        // Local ACK Timeout retry limit exceeded (Table 6-11): QP in ERROR, state written, timer stopped
        {.name = "REQ 09 timeout valid QP", .syndrome = 0x00, .qpn = 5,     .psn = 0,     .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = true,  .exp_release = false, .exp_timer = true,  .exp_error = true,  .timeout = true},
        // the QP is already in ERROR: nothing happens
        {.name = "REQ 10 timeout invalid QP", .syndrome = 0x00, .qpn = 6,   .psn = 0,     .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = false,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false, .timeout = true},

        // Local Operation Error - WQE (Table 6-11): QP in ERROR, state written, timer stopped; nothing if already in ERROR
        {.name = "REQ 11 bad WQE valid QP",   .syndrome = 0x00, .qpn = 5,   .psn = 0,     .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = true,  .exp_release = false, .exp_timer = true,  .exp_error = true,  .timeout = false, .wqe = true},
        {.name = "REQ 12 bad WQE invalid QP", .syndrome = 0x00, .qpn = 6,   .psn = 0,     .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = false,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false, .timeout = false, .wqe = true},
        // reserved NAK code (0x05-0x1F) or reserved type (0b10): malformed, silently dropped (IBTA C9-120, C9-135)
        {.name = "REQ 13 NAK reserved code 0x05", .syndrome = 0x65, .qpn = 5, .psn = 0x103, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false},
        {.name = "REQ 14 NAK reserved code 0x1F", .syndrome = 0x7F, .qpn = 5, .psn = 0x103, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false},
        {.name = "REQ 15 reserved type 0b10",     .syndrome = 0x41, .qpn = 5, .psn = 0x103, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false},
        // NAK Invalid RD Request (0x04) is a defined code: Class B like the others
        {.name = "REQ 16 NAK code 0x04",          .syndrome = 0x64, .qpn = 5, .psn = 0x103, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = true,  .exp_release = false, .exp_timer = true,  .exp_error = true},
        // Local Memory Protection Error (Table 6-11): like a bad WQE, QP in ERROR, state written, timer stopped
        {.name = "REQ 20 local protection valid QP",   .syndrome = 0x00, .qpn = 5, .psn = 0, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = true,
         .exp_state_write = true,  .exp_release = false, .exp_timer = true,  .exp_error = true,  .timeout = false, .wqe = true, .prot = true},
        {.name = "REQ 21 local protection invalid QP", .syndrome = 0x00, .qpn = 6, .psn = 0, .unack_psn = 0x100, .max_psn_sent = 0x105, .valid = false,
         .exp_state_write = false, .exp_release = false, .exp_timer = false, .exp_error = false, .timeout = false, .wqe = true, .prot = true},
    };

    // one NACK through LOAD and PROCESS, the state read answered with (unack, maxSent, retries, valid)
    struct StepResult { size_t writes, errors, retrans; reqStateReq write; };

    StepResult nackStep(ReqFsmTestBench& tb, uint32_t qpn, uint32_t npsn, uint32_t unack, uint32_t maxSent, uint8_t retries)
    {
        mrcCtrlMeta<DATA_WIDTH> m;
        m.op_code  = MRC_NACK;
        m.dest_qp  = qpn;
        m.psn      = npsn;
        m.lengthOk = true;
        m.raw      = 0;
        mrcSet8 (m.raw, 2,  (ap_uint<8>) NACK_TRIMMED);
        mrcSet24(m.raw, 13, (ap_uint<24>) npsn);
        tb.rx_req_dispatch_2_rx_req_fsm.write(m);

        tb.tickOneCycle();
        if (!tb.rx_req_fsm_2_state_table.empty()) tb.rx_req_fsm_2_state_table.read();
        tb.state_table_2_rx_req_fsm.write(reqStateRsp(unack, maxSent, retries, true));
        tb.tickOneCycle();

        StepResult r = {tb.rx_req_fsm_2_state_table.size(), tb.rx_req_fsm_2_rx_req_out.size(), tb.rx_req_fsm_2_retransmitter_req.size(), reqStateReq()};
        if (!tb.rx_req_fsm_2_state_table.empty()) r.write = tb.rx_req_fsm_2_state_table.read();
        while (!tb.rx_req_fsm_2_state_table.empty())   tb.rx_req_fsm_2_state_table.read();
        while (!tb.rx_req_fsm_2_transport_timer.empty()) tb.rx_req_fsm_2_transport_timer.read();
        while (!tb.rx_req_fsm_2_rx_req_out.empty())           tb.rx_req_fsm_2_rx_req_out.read();
        while (!tb.rx_req_fsm_2_retransmitter_req.empty())   tb.rx_req_fsm_2_retransmitter_req.read();
        return r;
    }

    // retry counter (Table 7-3): only NACKs of unack_psn count
    int runNackRetryChecks(ReqFsmTestBench& tb)
    {
        int failures = 0;
        auto expect = [&](const std::string& name, size_t got, size_t exp) {
            if (got != exp) { std::cerr << "[FAIL " << name << "] " << got << " != " << exp << std::endl; ++failures; }
        };
        StepResult r;

        r = nackStep(tb, 8, 0x402, 0x400, 0x405, 7);
        expect("REQ 17 NACK not head, retries = max: retrans", r.retrans, 1);
        // one write: the retries stay at 7, rtxmap marks psn 0x402 as resent so SACK loss detection does not resend it (7.4.5)
        expect("REQ 17 NACK not head, retries = max: writes",  r.writes, 1);
        expect("REQ 17 NACK not head, retries = max: write.retries", r.write.retries, 7);
        expect("REQ 17 NACK not head, retries = max: write.rtxmap",  r.write.rtxmap == ((ap_uint<MRC_MPR>) 1 << 2), 1);
        expect("REQ 17 NACK not head, retries = max: errors",  r.errors, 0);

        r = nackStep(tb, 8, 0x400, 0x400, 0x405, 3);
        expect("REQ 18 NACK head: retrans",       r.retrans, 1);
        expect("REQ 18 NACK head: writes",        r.writes, 1);
        expect("REQ 18 NACK head: write.retries", r.write.retries, 4);

        r = nackStep(tb, 8, 0x400, 0x400, 0x405, 7);
        expect("REQ 19 NACK head, retries = max: retrans",     r.retrans, 0);
        expect("REQ 19 NACK head, retries = max: write.error", r.write.error, true);
        expect("REQ 19 NACK head, retries = max: errors",      r.errors, 1);

        return failures;
    }
} // namespace

int runRxReqFsmTest()
{
    ReqFsmTestBench tb;

    int failures = 0;
    const size_t testCaseCount = sizeof(reqFsmTestCases) / sizeof(reqFsmTestCases[0]);
    for (size_t tcIndex = 0; tcIndex < testCaseCount; ++tcIndex) {
        const ReqFsmTestCase& tc = reqFsmTestCases[tcIndex];
        std::cout << "\n" << tc.name << "\n" << std::endl;
        failures += !runAndCheck(tb, tc);
    }
    failures += runNackRetryChecks(tb);

    return failures;
}