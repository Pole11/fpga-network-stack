#include <cstdint>
#include <iostream>
#include <string>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/tx/local_req_handler.hpp"

// it receives (priority: pending region check > stateEvtIn > retransEventFifo > s_axis_sq_meta):
// 1. s_axis_sq_meta    work requests (Coyote posts the 5-bit RC opcode, the module adds the MRC class)
// 2. retransEventFifo  retransmissions: sent without any check (their buffer was checked on the first send)
// 3. lmrRspIn          the QP's local source buffer, answered for lmrReqOut by the bench like mr_table<.., 1>
// 4. stateEvtIn        qpStateEvent from state_table: (qpn, true) the QP entered ERROR, (qpn, false) full setup
// it outputs, for a Write whose [laddr[47:0], + len) is inside the region (or no region, or len 0):
// 1. tx_localTxMeta, tx_local_memCmdFifo (the local read), tx2retrans_insertAddrLen
// otherwise (Table 6-11, Requestor Class B, nothing is read or sent):
// 2. wqeErrOut         {qpn, prot = true}: Local Memory Protection Error; {qpn, prot = false}: unsupported opcode
// 3. cplErrOut         the work request completed in error (err = 1, rd for a READ), the QP is in ERROR for the next ones
// every work request of a QP in ERROR (local error, or stateEvtIn) is not looked up nor sent: only cplErrOut, no wqeErrOut.
// 4. retransEvtOut     every stateEvtIn, forwarded once applied (after every work request accepted before it)

namespace
{
    #define LOCAL_REQ_HANDLER_INSTID 2 // own static state, not shared with the integration test (instances 0 and 1)

    struct LocalReqHandlerTestCase
    {
        const char* name;

        // input: the work request
        uint8_t  op_code;   // 5-bit RC opcode, as Coyote posts it
        uint16_t qpn;
        uint64_t laddr;     // [51:48] dst, [53:52] strm: Coyote routing, not part of the address
        uint32_t len;
        // input: the QP's local source buffer returned for the lookup
        bool     lmr_valid;
        uint64_t lmr_base;
        uint32_t lmr_len;

        // expected
        bool exp_lookup; // a lookup for qpn
        bool exp_sent;   // event + local read + retransmitter insert
        bool exp_error;  // wqeErrOut, and the work request completed in error on cplErrOut
        bool exp_prot;   // wqeErrOut.prot
    };

    struct LocalReqHandlerTestBench
    {
        hls::stream<txMeta>          sq;
        hls::stream<retransEvent>    retrans;
        hls::stream<retransAddrLen>  retransInsert;
        hls::stream<memCmdInternal>  memCmd;
        hls::stream<event>           txMetaOut;
        hls::stream<wqeErr>          errOut;
        hls::stream<ap_uint<16> >    lmrReq;
        hls::stream<mrEntry>         lmrRsp;
        hls::stream<qpStateEvent>    stateEvt;
        hls::stream<qpStateEvent>    retransEvt;
        hls::stream<retransRdInit>   cplErr;
        ap_uint<32>                  regRetransCount;

        mrEntry lmr;
        size_t  lookups = 0;
        uint16_t lookupQpn = 0;

        void tickOneCycle()
        {
            local_req_handler<LOCAL_REQ_HANDLER_INSTID>(sq, retrans, retransInsert, memCmd, txMetaOut, errOut, lmrReq, lmrRsp,
                                                        stateEvt, retransEvt, cplErr, regRetransCount);
            // mr_table: one cycle later
            if (!lmrReq.empty()) {
                lookupQpn = lmrReq.read();
                lmrRsp.write(lmr);
                lookups++;
            }
        }

        void drain()
        {
            while (!sq.empty())            sq.read();
            while (!retrans.empty())       retrans.read();
            while (!retransInsert.empty()) retransInsert.read();
            while (!memCmd.empty())        memCmd.read();
            while (!txMetaOut.empty())     txMetaOut.read();
            while (!errOut.empty())        errOut.read();
            while (!lmrRsp.empty())        lmrRsp.read();
            while (!retransEvt.empty())    retransEvt.read();
            while (!cplErr.empty())        cplErr.read();
            lookups = 0;
        }
    };

    const LocalReqHandlerTestCase localReqHandlerTestCases[] = {
        // no region registered: no check
        {.name = "LRH 01 no region", .op_code = 0x0A, .qpn = 3, .laddr = 0x5000000ULL, .len = 0x100, .lmr_valid = false, .lmr_base = 0, .lmr_len = 0,
         .exp_lookup = true, .exp_sent = true, .exp_error = false, .exp_prot = false},
        // region [0x10000, 0x11000). The routing bits of laddr are ignored by the check and kept in the read
        {.name = "LRH 02 inside, routing bits", .op_code = 0x0A, .qpn = 3, .laddr = (0x5ULL << 48) | 0x10000, .len = 0x100, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = true, .exp_error = false, .exp_prot = false},
        {.name = "LRH 03 ends at the end", .op_code = 0x06, .qpn = 3, .laddr = 0x10F00, .len = 0x100, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = true, .exp_error = false, .exp_prot = false},
        {.name = "LRH 04 crosses the end", .op_code = 0x0A, .qpn = 3, .laddr = 0x10F01, .len = 0x100, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = false, .exp_error = true, .exp_prot = true},
        {.name = "LRH 05 below the base", .op_code = 0x0A, .qpn = 3, .laddr = 0xFFF0, .len = 0x10, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = false, .exp_error = true, .exp_prot = true},
        // a zero-length Write reads nothing: not checked
        {.name = "LRH 06 zero length outside", .op_code = 0x0A, .qpn = 3, .laddr = 0x20000, .len = 0, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = true, .exp_error = false, .exp_prot = false},
        // not a Write (RDMA READ request): Local Operation Error - WQE, no lookup
        {.name = "LRH 07 unsupported opcode", .op_code = 0x0C, .qpn = 3, .laddr = 0x10000, .len = 0x10, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = false, .exp_sent = false, .exp_error = true, .exp_prot = false},
    };
}

int runLocalReqHandlerTest()
{
    LocalReqHandlerTestBench tb;
    int failures = 0;
    std::string n;
    auto expect = [&](const std::string& name, uint64_t got, uint64_t exp) {
        if (got != exp) { std::cerr << "[FAIL " << name << "] 0x" << std::hex << got << " != 0x" << exp << std::dec << std::endl; ++failures; }
    };
    // one work request completed in error on cplErrOut, with the fields rx_ack_cpl turns into the ackMeta
    auto expectCplErr = [&](uint16_t qpn, uint64_t laddr, bool lst, bool host, bool rd) {
        expect(n + ": completions in error", tb.cplErr.size(), 1);
        if (tb.cplErr.empty()) return;
        const retransRdInit c = tb.cplErr.read();
        expect(n + ": cpl qpn",   c.qpn,   qpn);
        expect(n + ": cpl laddr", c.laddr, laddr);
        expect(n + ": cpl lst",   c.lst,   lst);
        expect(n + ": cpl host",  c.host,  host);
        expect(n + ": cpl err",   c.err,   1);
        expect(n + ": cpl rd",    c.rd,    rd);
    };
    // a qpStateEvent is forwarded to the retransmitter unchanged
    auto expectForwarded = [&](uint16_t qpn, bool error) {
        expect(n + ": forwarded events", tb.retransEvt.size(), 1);
        if (tb.retransEvt.empty()) return;
        const qpStateEvent e = tb.retransEvt.read();
        expect(n + ": forwarded qpn",   e.qpn,   qpn);
        expect(n + ": forwarded error", e.error, error);
    };
    auto expectNothingSent = [&]() {
        expect(n + ": lookups",       tb.lookups,              0);
        expect(n + ": tx meta",       tb.txMetaOut.size(),     0);
        expect(n + ": local read",    tb.memCmd.size(),        0);
        expect(n + ": retransmitter", tb.retransInsert.size(), 0);
    };
    auto setRegion = [&](bool valid, uint64_t base, uint32_t len) {
        tb.lmr = mrEntry();
        tb.lmr.valid = valid;
        tb.lmr.base  = base;
        tb.lmr.len   = len;
    };

    // every row starts with a full setup of its QP: a local error of the previous row leaves the QP in ERROR
    const size_t testCaseCount = sizeof(localReqHandlerTestCases) / sizeof(localReqHandlerTestCases[0]);
    for (size_t i = 0; i < testCaseCount; ++i) {
        const LocalReqHandlerTestCase& tc = localReqHandlerTestCases[i];
        n = tc.name;
        std::cout << "\n" << tc.name << "\n" << std::endl;

        setRegion(tc.lmr_valid, tc.lmr_base, tc.lmr_len);
        tb.lookups = 0;
        tb.stateEvt.write(qpStateEvent(tc.qpn, false));
        tb.sq.write(txMeta((mrcOpCode) tc.op_code, tc.qpn, 1, 1, 0, tc.laddr, 0xA00000, tc.len, 0));
        for (int c = 0; c < 5; ++c) tb.tickOneCycle(); // setup, read, lookup, check, spare

        expectForwarded(tc.qpn, false);
        expect(n + ": lookups", tb.lookups, tc.exp_lookup ? 1 : 0);
        if (tc.exp_lookup) expect(n + ": lookup qpn", tb.lookupQpn, tc.qpn);
        expect(n + ": tx meta",           tb.txMetaOut.size(),     tc.exp_sent ? 1 : 0);
        expect(n + ": local read",        tb.memCmd.size(),        tc.exp_sent ? 1 : 0);
        expect(n + ": retransmitter",     tb.retransInsert.size(), tc.exp_sent ? 1 : 0);
        if (!tb.memCmd.empty()) {
            const memCmdInternal m = tb.memCmd.read();
            expect(n + ": read addr", m.addr, tc.laddr);
            expect(n + ": read len",  m.len,  tc.len);
        }
        expect(n + ": errors", tb.errOut.size(), tc.exp_error ? 1 : 0);
        if (!tb.errOut.empty()) {
            const wqeErr e = tb.errOut.read();
            expect(n + ": error qpn",  e.qpn,  tc.qpn);
            expect(n + ": error prot", e.prot, tc.exp_prot);
        }
        if (tc.exp_error) expectCplErr(tc.qpn, tc.laddr, 1, 1, tc.op_code == 0x0C);
        else              expect(n + ": completions in error", tb.cplErr.size(), 0);
        if (!tb.lmrRsp.empty()) { std::cerr << "[FAIL " << n << "] region response not consumed" << std::endl; ++failures; }

        tb.drain();
    }

    // LRH 08: a retransmission is not checked (its buffer passed on the first send), even with a region it falls outside of
    n = "LRH 08 retransmission";
    std::cout << "\n" << n << "\n" << std::endl;
    setRegion(true, 0x10000, 0x1000);
    tb.stateEvt.write(qpStateEvent(3, false));
    tb.retrans.write(retransEvent(MRC_RDMA_WRITE_ONLY, 3, 0x90000, 0xA00000, 0x40, 0x123, 1, 0));
    for (int c = 0; c < 4; ++c) tb.tickOneCycle();
    expectForwarded(3, false);
    expect(n + ": lookups",    tb.lookups, 0);
    expect(n + ": local read", tb.memCmd.size(), 1);
    expect(n + ": tx meta",    tb.txMetaOut.size(), 1);
    expect(n + ": errors",     tb.errOut.size(), 0);
    expect(n + ": completions in error", tb.cplErr.size(), 0);
    tb.drain();

    // LRH 09: the QP enters ERROR in state_table (a NAK, a timeout, ...): forwarded to the retransmitter, then every work request
    // is flushed: no lookup, nothing read or sent, completed in error (a READ with rd). rx_req_fsm is not told again (no wqeErrOut)
    n = "LRH 09 flushed in ERROR";
    std::cout << "\n" << n << "\n" << std::endl;
    setRegion(false, 0, 0);
    tb.stateEvt.write(qpStateEvent(4, true));
    tb.sq.write(txMeta(MRC_RDMA_WRITE_ONLY, 4, 0, 0, 0, (0x3ULL << 48) | 0x7000, 0xA00000, 0x100, 0));
    for (int c = 0; c < 5; ++c) tb.tickOneCycle();
    expectForwarded(4, true);
    expectNothingSent();
    expect(n + ": errors", tb.errOut.size(), 0);
    expectCplErr(4, (0x3ULL << 48) | 0x7000, 0, 0, false);
    tb.sq.write(txMeta((mrcOpCode) 0x0C, 4, 1, 1, 0, 0x8000, 0xA00000, 0x40, 0)); // READ
    for (int c = 0; c < 4; ++c) tb.tickOneCycle();
    expectNothingSent();
    expect(n + ": errors", tb.errOut.size(), 0);
    expectCplErr(4, 0x8000, 1, 1, true);
    tb.drain();

    // LRH 10: a local error moves only its own QP to ERROR: the next work request of QP 5 is flushed, QP 6 is still served
    n = "LRH 10 local error flushes the next";
    std::cout << "\n" << n << "\n" << std::endl;
    setRegion(true, 0x10000, 0x1000);
    tb.stateEvt.write(qpStateEvent(5, false));
    tb.stateEvt.write(qpStateEvent(6, false));
    tb.sq.write(txMeta(MRC_RDMA_WRITE_ONLY, 5, 1, 0, 0, 0x20000, 0xA00000, 0x40, 0)); // outside: protection error
    tb.sq.write(txMeta(MRC_RDMA_WRITE_ONLY, 5, 1, 1, 0, 0x10000, 0xA00000, 0x40, 0)); // inside, but QP 5 is in ERROR now
    tb.sq.write(txMeta(MRC_RDMA_WRITE_ONLY, 6, 1, 1, 0, 0x10000, 0xA00000, 0x40, 0)); // inside, QP 6
    for (int c = 0; c < 12; ++c) tb.tickOneCycle();
    expect(n + ": forwarded events", tb.retransEvt.size(), 2);
    expect(n + ": lookups",       tb.lookups, 2); // first of QP 5, QP 6
    expect(n + ": lookup qpn",    tb.lookupQpn, 6);
    expect(n + ": errors",        tb.errOut.size(), 1); // only the work request that caused it
    expect(n + ": tx meta",       tb.txMetaOut.size(), 1);
    expect(n + ": local read",    tb.memCmd.size(), 1);
    expect(n + ": retransmitter", tb.retransInsert.size(), 1);
    if (!tb.memCmd.empty()) expect(n + ": read qpn", tb.memCmd.read().qpn, 6);
    expect(n + ": completions in error", tb.cplErr.size(), 2);
    if (tb.cplErr.size() == 2) {
        const retransRdInit a = tb.cplErr.read(), b = tb.cplErr.read();
        expect(n + ": first cpl qpn",  a.qpn, 5);
        expect(n + ": first cpl lst",  a.lst, 0);
        expect(n + ": second cpl qpn", b.qpn, 5);
        expect(n + ": second cpl lst", b.lst, 1);
    }
    tb.drain();

    // LRH 11: a full setup takes the QP out of ERROR: the next work request is checked and sent again
    n = "LRH 11 setup clears ERROR";
    std::cout << "\n" << n << "\n" << std::endl;
    tb.stateEvt.write(qpStateEvent(5, false));
    tb.sq.write(txMeta(MRC_RDMA_WRITE_ONLY, 5, 1, 1, 0, 0x10000, 0xA00000, 0x40, 0));
    for (int c = 0; c < 5; ++c) tb.tickOneCycle();
    expectForwarded(5, false);
    expect(n + ": lookups",       tb.lookups, 1);
    expect(n + ": local read",    tb.memCmd.size(), 1);
    expect(n + ": retransmitter", tb.retransInsert.size(), 1);
    expect(n + ": completions in error", tb.cplErr.size(), 0);
    tb.drain();

    // LRH 12: an event that arrives while a Write waits for its region is applied after it: the Write (accepted before the QP
    // went to ERROR) is sent and inserted, and only then is the event forwarded, so that the retransmitter flushes it too
    n = "LRH 12 event during a check";
    std::cout << "\n" << n << "\n" << std::endl;
    tb.sq.write(txMeta(MRC_RDMA_WRITE_ONLY, 6, 1, 1, 0, 0x10000, 0xA00000, 0x40, 0));
    tb.tickOneCycle(); // read, lookup
    tb.stateEvt.write(qpStateEvent(6, true));
    int insertCycle = -1, forwardCycle = -1;
    for (int c = 0; c < 5; ++c) {
        tb.tickOneCycle();
        if (insertCycle  < 0 && !tb.retransInsert.empty()) insertCycle  = c;
        if (forwardCycle < 0 && !tb.retransEvt.empty())    forwardCycle = c;
    }
    expect(n + ": retransmitter", tb.retransInsert.size(), 1);
    expectForwarded(6, true);
    if (insertCycle < 0 || forwardCycle <= insertCycle) {
        std::cerr << "[FAIL " << n << "] event forwarded at cycle " << forwardCycle << ", insert at " << insertCycle << std::endl;
        ++failures;
    }
    expect(n + ": completions in error", tb.cplErr.size(), 0);
    tb.drain();

    return failures;
}
