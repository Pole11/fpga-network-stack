#include <cstdint>
#include <iostream>
#include <string>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/tx/tx_req_wqe.hpp"

// it receives (priority: pending region check > state_table_2_tx_req_wqe > retransmitter_2_tx_req_wqe > s_axis_sq_meta):
// 1. s_axis_sq_meta    work requests, one per packet
// 2. retransmitter_2_tx_req_wqe  retransmissions: sent without any check (their buffer was checked on the first send)
// 3. lmr_table_2_tx_req_wqe          the QP's local source buffer, answered for tx_req_wqe_2_lmr_table by the bench like mr_table<.., 1>
// 4. state_table_2_tx_req_wqe        qpStateEvent from state_table: (qpn, true) the QP entered ERROR, (qpn, false) full setup
// it outputs, for a Write whose [laddr, + len) is inside the region (or no region, or len 0):
// 1. tx_req_wqe_2_tx_sched, tx_local_memCmdFifo (the local read), tx_req_wqe_2_retrans_insert_merge
// otherwise (Table 6-11, Requestor Class B, nothing is read or sent):
// 2. tx_req_wqe_2_rx_req_fsm         {qpn, prot = true}: Local Memory Protection Error; {qpn, prot = false}: unsupported opcode
// 3. tx_req_wqe_2_rx_req_out         the work request completed in error (err = 1, user of the work request), the QP is in ERROR for the next ones
// every work request of a QP in ERROR (local error, or state_table_2_tx_req_wqe) is not looked up nor sent: only tx_req_wqe_2_rx_req_out, no tx_req_wqe_2_rx_req_fsm.
// 4. tx_req_wqe_2_retransmitter     every state_table_2_tx_req_wqe, forwarded once applied (after every work request accepted before it)

namespace
{
    #define LOCAL_REQ_HANDLER_INSTID 2 // own static state, not shared with the integration test (instances 0 and 1)

    struct LocalReqHandlerTestCase
    {
        const char* name;

        // input: the work request
        uint8_t  op_code;
        uint16_t qpn;
        uint64_t laddr;
        uint16_t user;      // bits of the porting layer: returned with the read and the completion
        uint32_t len;
        // input: the QP's local source buffer returned for the lookup
        bool     lmr_valid;
        uint64_t lmr_base;
        uint32_t lmr_len;

        // expected
        bool exp_lookup; // a lookup for qpn
        bool exp_sent;   // event + local read + retransmitter insert
        bool exp_error;  // tx_req_wqe_2_rx_req_fsm, and the work request completed in error on tx_req_wqe_2_rx_req_out
        bool exp_prot;   // tx_req_wqe_2_rx_req_fsm.prot
    };

    struct LocalReqHandlerTestBench
    {
        hls::stream<workReq>         s_axis_sq_meta;
        hls::stream<retransEvent>    retransmitter_2_tx_req_wqe;
        hls::stream<retransAddrLen>  tx_req_wqe_2_retrans_insert_merge;
        hls::stream<memCmdInternal>  tx_req_wqe_2_tx_req_mem_read;
        hls::stream<event>           tx_req_wqe_2_tx_sched;
        hls::stream<wqeErr>          tx_req_wqe_2_rx_req_fsm;
        hls::stream<ap_uint<16> >    tx_req_wqe_2_lmr_table;
        hls::stream<mrEntry>         lmr_table_2_tx_req_wqe;
        hls::stream<qpStateEvent>    state_table_2_tx_req_wqe;
        hls::stream<qpStateEvent>    tx_req_wqe_2_retransmitter;
        hls::stream<retransRdInit>   tx_req_wqe_2_rx_req_out;
        ap_uint<32>                  regRetransCount;

        mrEntry lmr;
        size_t  lookups = 0;
        uint16_t lookupQpn = 0;

        void tickOneCycle()
        {
            tx_req_wqe<LOCAL_REQ_HANDLER_INSTID>(s_axis_sq_meta, retransmitter_2_tx_req_wqe, tx_req_wqe_2_retrans_insert_merge, tx_req_wqe_2_tx_req_mem_read, tx_req_wqe_2_tx_sched, tx_req_wqe_2_rx_req_fsm, tx_req_wqe_2_lmr_table, lmr_table_2_tx_req_wqe,
                                                        state_table_2_tx_req_wqe, tx_req_wqe_2_retransmitter, tx_req_wqe_2_rx_req_out, regRetransCount);
            // mr_table: one cycle later
            if (!tx_req_wqe_2_lmr_table.empty()) {
                lookupQpn = tx_req_wqe_2_lmr_table.read();
                lmr_table_2_tx_req_wqe.write(lmr);
                lookups++;
            }
        }

        void drain()
        {
            while (!s_axis_sq_meta.empty())            s_axis_sq_meta.read();
            while (!retransmitter_2_tx_req_wqe.empty())       retransmitter_2_tx_req_wqe.read();
            while (!tx_req_wqe_2_retrans_insert_merge.empty()) tx_req_wqe_2_retrans_insert_merge.read();
            while (!tx_req_wqe_2_tx_req_mem_read.empty())        tx_req_wqe_2_tx_req_mem_read.read();
            while (!tx_req_wqe_2_tx_sched.empty())     tx_req_wqe_2_tx_sched.read();
            while (!tx_req_wqe_2_rx_req_fsm.empty())        tx_req_wqe_2_rx_req_fsm.read();
            while (!lmr_table_2_tx_req_wqe.empty())        lmr_table_2_tx_req_wqe.read();
            while (!tx_req_wqe_2_retransmitter.empty())    tx_req_wqe_2_retransmitter.read();
            while (!tx_req_wqe_2_rx_req_out.empty())        tx_req_wqe_2_rx_req_out.read();
            lookups = 0;
        }
    };

    const LocalReqHandlerTestCase localReqHandlerTestCases[] = {
        // no region registered: no check
        {.name = "WQE 01 no region", .op_code = 0xCA, .qpn = 3, .laddr = 0x5000000ULL, .user = 0x9A53, .len = 0x100, .lmr_valid = false, .lmr_base = 0, .lmr_len = 0,
         .exp_lookup = true, .exp_sent = true, .exp_error = false, .exp_prot = false},
        // region [0x10000, 0x11000)
        {.name = "WQE 02 inside", .op_code = 0xCA, .qpn = 3, .laddr = 0x10000, .user = 0x34A6, .len = 0x100, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = true, .exp_error = false, .exp_prot = false},
        {.name = "WQE 03 ends at the end", .op_code = 0xC6, .qpn = 3, .laddr = 0x10F00, .user = 0xCEF9, .len = 0x100, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = true, .exp_error = false, .exp_prot = false},
        {.name = "WQE 04 crosses the end", .op_code = 0xCA, .qpn = 3, .laddr = 0x10F01, .user = 0x694C, .len = 0x100, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = false, .exp_error = true, .exp_prot = true},
        {.name = "WQE 05 below the base", .op_code = 0xCA, .qpn = 3, .laddr = 0xFFF0, .user = 0x039F, .len = 0x10, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = false, .exp_error = true, .exp_prot = true},
        // a zero-length Write reads nothing: not checked
        {.name = "WQE 06 zero length outside", .op_code = 0xCA, .qpn = 3, .laddr = 0x20000, .user = 0x9DF2, .len = 0, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = true, .exp_sent = true, .exp_error = false, .exp_prot = false},
        // not a Write (RDMA READ request): Local Operation Error - WQE, no lookup
        {.name = "WQE 07 unsupported opcode", .op_code = 0xCC, .qpn = 3, .laddr = 0x10000, .user = 0x3845, .len = 0x10, .lmr_valid = true, .lmr_base = 0x10000, .lmr_len = 0x1000,
         .exp_lookup = false, .exp_sent = false, .exp_error = true, .exp_prot = false},
    };
}

int runTxReqWqeTest()
{
    LocalReqHandlerTestBench tb;
    int failures = 0;
    std::string n;
    auto expect = [&](const std::string& name, uint64_t got, uint64_t exp) {
        if (got != exp) { std::cerr << "[FAIL " << name << "] 0x" << std::hex << got << " != 0x" << exp << std::dec << std::endl; ++failures; }
    };
    // one work request completed in error on tx_req_wqe_2_rx_req_out, with the fields rx_req_out turns into the workCpl
    auto expectCplErr = [&](uint16_t qpn, bool lst, uint16_t user) {
        expect(n + ": completions in error", tb.tx_req_wqe_2_rx_req_out.size(), 1);
        if (tb.tx_req_wqe_2_rx_req_out.empty()) return;
        const retransRdInit c = tb.tx_req_wqe_2_rx_req_out.read();
        expect(n + ": cpl qpn",   c.qpn,   qpn);
        expect(n + ": cpl lst",   c.lst,   lst);
        expect(n + ": cpl err",   c.err,   1);
        expect(n + ": cpl user",  c.user,  user);
    };
    // a qpStateEvent is forwarded to the retransmitter unchanged
    auto expectForwarded = [&](uint16_t qpn, bool error) {
        expect(n + ": forwarded events", tb.tx_req_wqe_2_retransmitter.size(), 1);
        if (tb.tx_req_wqe_2_retransmitter.empty()) return;
        const qpStateEvent e = tb.tx_req_wqe_2_retransmitter.read();
        expect(n + ": forwarded qpn",   e.qpn,   qpn);
        expect(n + ": forwarded error", e.error, error);
    };
    auto expectNothingSent = [&]() {
        expect(n + ": lookups",       tb.lookups,              0);
        expect(n + ": tx meta",       tb.tx_req_wqe_2_tx_sched.size(),     0);
        expect(n + ": local read",    tb.tx_req_wqe_2_tx_req_mem_read.size(),        0);
        expect(n + ": retransmitter", tb.tx_req_wqe_2_retrans_insert_merge.size(), 0);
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
        tb.state_table_2_tx_req_wqe.write(qpStateEvent(tc.qpn, false));
        tb.s_axis_sq_meta.write(workReq((mrcOpCode) tc.op_code, tc.qpn, 1, tc.laddr, 0xA00000, tc.len, tc.len, 0, tc.user));
        for (int c = 0; c < 5; ++c) tb.tickOneCycle(); // setup, read, lookup, check, spare

        expectForwarded(tc.qpn, false);
        expect(n + ": lookups", tb.lookups, tc.exp_lookup ? 1 : 0);
        if (tc.exp_lookup) expect(n + ": lookup qpn", tb.lookupQpn, tc.qpn);
        expect(n + ": tx meta",           tb.tx_req_wqe_2_tx_sched.size(),     tc.exp_sent ? 1 : 0);
        expect(n + ": local read",        tb.tx_req_wqe_2_tx_req_mem_read.size(),        tc.exp_sent ? 1 : 0);
        expect(n + ": retransmitter",     tb.tx_req_wqe_2_retrans_insert_merge.size(), tc.exp_sent ? 1 : 0);
        if (!tb.tx_req_wqe_2_tx_req_mem_read.empty()) {
            const memCmdInternal m = tb.tx_req_wqe_2_tx_req_mem_read.read();
            expect(n + ": read addr", m.addr, tc.laddr);
            expect(n + ": read len",  m.len,  tc.len);
            expect(n + ": read user", m.user, tc.user);
            expect(n + ": read retrans", m.retrans, false);
        }
        if (!tb.tx_req_wqe_2_retrans_insert_merge.empty()) {
            const retransAddrLen r = tb.tx_req_wqe_2_retrans_insert_merge.read();
            expect(n + ": retransmitter laddr", r.localAddr, tc.laddr);
            expect(n + ": retransmitter user",  r.user,      tc.user);
        }
        expect(n + ": errors", tb.tx_req_wqe_2_rx_req_fsm.size(), tc.exp_error ? 1 : 0);
        if (!tb.tx_req_wqe_2_rx_req_fsm.empty()) {
            const wqeErr e = tb.tx_req_wqe_2_rx_req_fsm.read();
            expect(n + ": error qpn",  e.qpn,  tc.qpn);
            expect(n + ": error prot", e.prot, tc.exp_prot);
        }
        if (tc.exp_error) expectCplErr(tc.qpn, 1, tc.user);
        else              expect(n + ": completions in error", tb.tx_req_wqe_2_rx_req_out.size(), 0);
        if (!tb.lmr_table_2_tx_req_wqe.empty()) { std::cerr << "[FAIL " << n << "] region response not consumed" << std::endl; ++failures; }

        tb.drain();
    }

    // LRH 08: a retransmission is not checked (its buffer passed on the first send), even with a region it falls outside of
    n = "WQE 08 retransmission";
    std::cout << "\n" << n << "\n" << std::endl;
    setRegion(true, 0x10000, 0x1000);
    tb.state_table_2_tx_req_wqe.write(qpStateEvent(3, false));
    tb.retransmitter_2_tx_req_wqe.write(retransEvent(MRC_RDMA_WRITE_ONLY, 3, 0x90000, 0xA00000, 0x40, 0x123, 1, 0xBEAD));
    for (int c = 0; c < 4; ++c) tb.tickOneCycle();
    expectForwarded(3, false);
    expect(n + ": lookups",    tb.lookups, 0);
    expect(n + ": local read", tb.tx_req_wqe_2_tx_req_mem_read.size(), 1);
    if (!tb.tx_req_wqe_2_tx_req_mem_read.empty()) {
        const memCmdInternal m = tb.tx_req_wqe_2_tx_req_mem_read.read();
        expect(n + ": read retrans", m.retrans, true);
        expect(n + ": read user",    m.user,    0xBEAD);
    }
    expect(n + ": tx meta",    tb.tx_req_wqe_2_tx_sched.size(), 1);
    expect(n + ": errors",     tb.tx_req_wqe_2_rx_req_fsm.size(), 0);
    expect(n + ": completions in error", tb.tx_req_wqe_2_rx_req_out.size(), 0);
    tb.drain();

    // LRH 09: the QP enters ERROR in state_table (a NAK, a timeout, ...): forwarded to the retransmitter, then every work request
    // is flushed: no lookup, nothing read or sent, completed in error. rx_req_fsm is not told again (no tx_req_wqe_2_rx_req_fsm)
    n = "WQE 09 flushed in ERROR";
    std::cout << "\n" << n << "\n" << std::endl;
    setRegion(false, 0, 0);
    tb.state_table_2_tx_req_wqe.write(qpStateEvent(4, true));
    tb.s_axis_sq_meta.write(workReq(MRC_RDMA_WRITE_ONLY, 4, 0, 0x7000, 0xA00000, 0x100, 0x100, 0, 0x0003));
    for (int c = 0; c < 5; ++c) tb.tickOneCycle();
    expectForwarded(4, true);
    expectNothingSent();
    expect(n + ": errors", tb.tx_req_wqe_2_rx_req_fsm.size(), 0);
    expectCplErr(4, 0, 0x0003);
    tb.s_axis_sq_meta.write(workReq((mrcOpCode) 0xCC, 4, 1, 0x8000, 0xA00000, 0x40, 0x40, 0, 0x2001)); // READ
    for (int c = 0; c < 4; ++c) tb.tickOneCycle();
    expectNothingSent();
    expect(n + ": errors", tb.tx_req_wqe_2_rx_req_fsm.size(), 0);
    expectCplErr(4, 1, 0x2001);
    tb.drain();

    // LRH 10: a local error moves only its own QP to ERROR: the next work request of QP 5 is flushed, QP 6 is still served
    n = "WQE 10 local error flushes the next";
    std::cout << "\n" << n << "\n" << std::endl;
    setRegion(true, 0x10000, 0x1000);
    tb.state_table_2_tx_req_wqe.write(qpStateEvent(5, false));
    tb.state_table_2_tx_req_wqe.write(qpStateEvent(6, false));
    tb.s_axis_sq_meta.write(workReq(MRC_RDMA_WRITE_ONLY, 5, 0, 0x20000, 0xA00000, 0x40, 0x40, 0, 0)); // outside: protection error
    tb.s_axis_sq_meta.write(workReq(MRC_RDMA_WRITE_ONLY, 5, 1, 0x10000, 0xA00000, 0x40, 0x40, 0, 0)); // inside, but QP 5 is in ERROR now
    tb.s_axis_sq_meta.write(workReq(MRC_RDMA_WRITE_ONLY, 6, 1, 0x10000, 0xA00000, 0x40, 0x40, 0, 0)); // inside, QP 6
    for (int c = 0; c < 12; ++c) tb.tickOneCycle();
    expect(n + ": forwarded events", tb.tx_req_wqe_2_retransmitter.size(), 2);
    expect(n + ": lookups",       tb.lookups, 2); // first of QP 5, QP 6
    expect(n + ": lookup qpn",    tb.lookupQpn, 6);
    expect(n + ": errors",        tb.tx_req_wqe_2_rx_req_fsm.size(), 1); // only the work request that caused it
    expect(n + ": tx meta",       tb.tx_req_wqe_2_tx_sched.size(), 1);
    expect(n + ": local read",    tb.tx_req_wqe_2_tx_req_mem_read.size(), 1);
    expect(n + ": retransmitter", tb.tx_req_wqe_2_retrans_insert_merge.size(), 1);
    if (!tb.tx_req_wqe_2_tx_req_mem_read.empty()) expect(n + ": read qpn", tb.tx_req_wqe_2_tx_req_mem_read.read().qpn, 6);
    expect(n + ": completions in error", tb.tx_req_wqe_2_rx_req_out.size(), 2);
    if (tb.tx_req_wqe_2_rx_req_out.size() == 2) {
        const retransRdInit a = tb.tx_req_wqe_2_rx_req_out.read(), b = tb.tx_req_wqe_2_rx_req_out.read();
        expect(n + ": first cpl qpn",  a.qpn, 5);
        expect(n + ": first cpl lst",  a.lst, 0);
        expect(n + ": second cpl qpn", b.qpn, 5);
        expect(n + ": second cpl lst", b.lst, 1);
    }
    tb.drain();

    // LRH 11: a full setup takes the QP out of ERROR: the next work request is checked and sent again
    n = "WQE 11 setup clears ERROR";
    std::cout << "\n" << n << "\n" << std::endl;
    tb.state_table_2_tx_req_wqe.write(qpStateEvent(5, false));
    tb.s_axis_sq_meta.write(workReq(MRC_RDMA_WRITE_ONLY, 5, 1, 0x10000, 0xA00000, 0x40, 0x40, 0, 0));
    for (int c = 0; c < 5; ++c) tb.tickOneCycle();
    expectForwarded(5, false);
    expect(n + ": lookups",       tb.lookups, 1);
    expect(n + ": local read",    tb.tx_req_wqe_2_tx_req_mem_read.size(), 1);
    expect(n + ": retransmitter", tb.tx_req_wqe_2_retrans_insert_merge.size(), 1);
    expect(n + ": completions in error", tb.tx_req_wqe_2_rx_req_out.size(), 0);
    tb.drain();

    // LRH 12: an event that arrives while a Write waits for its region is applied after it: the Write (accepted before the QP
    // went to ERROR) is sent and inserted, and only then is the event forwarded, so that the retransmitter flushes it too
    n = "WQE 12 event during a check";
    std::cout << "\n" << n << "\n" << std::endl;
    tb.s_axis_sq_meta.write(workReq(MRC_RDMA_WRITE_ONLY, 6, 1, 0x10000, 0xA00000, 0x40, 0x40, 0, 0));
    tb.tickOneCycle(); // read, lookup
    tb.state_table_2_tx_req_wqe.write(qpStateEvent(6, true));
    int insertCycle = -1, forwardCycle = -1;
    for (int c = 0; c < 5; ++c) {
        tb.tickOneCycle();
        if (insertCycle  < 0 && !tb.tx_req_wqe_2_retrans_insert_merge.empty()) insertCycle  = c;
        if (forwardCycle < 0 && !tb.tx_req_wqe_2_retransmitter.empty())    forwardCycle = c;
    }
    expect(n + ": retransmitter", tb.tx_req_wqe_2_retrans_insert_merge.size(), 1);
    expectForwarded(6, true);
    if (insertCycle < 0 || forwardCycle <= insertCycle) {
        std::cerr << "[FAIL " << n << "] event forwarded at cycle " << forwardCycle << ", insert at " << insertCycle << std::endl;
        ++failures;
    }
    expect(n + ": completions in error", tb.tx_req_wqe_2_rx_req_out.size(), 0);
    tb.drain();

    // LRH 13: METH, RETH DMA length and ImmDt of each packet (6.2.2): a 3-packet WRITE (the FIRST carries the length of the
    // whole work request in msgLen), a WRITE ONLY with immediate and a 2-packet WRITE with immediate, on QP 7. The retransmitter
    // gets the same values. A full setup starts MSN and RQMSN again from 1
    n = "WQE 13 METH, DMA length, ImmDt";
    std::cout << "\n" << n << "\n" << std::endl;
    setRegion(false, 0, 0);
    tb.state_table_2_tx_req_wqe.write(qpStateEvent(7, false));
    struct Pkt { int op; uint32_t len, msgLen, imm; uint32_t expDma; uint16_t expMsn, expRqmsn; uint32_t expImm; };
    const Pkt pkts[] = {
        {0xC6, PMTU, 2 * PMTU + 100, 0xBAD, 2 * PMTU + 100, 1, 1, 0},  // FIRST: its imm is not used
        {0xC7, PMTU, 0,              0,     2 * PMTU + 100, 1, 1, 0},  // MIDDLE
        {0xC8, 100,  0,              0,     2 * PMTU + 100, 1, 1, 0},  // LAST
        {0xCB, 64,   64,  0xCAFE0001,       64,             2, 1, 0xCAFE0001}, // ONLY with immediate
        {0xC6, PMTU, PMTU + 8,       0,     PMTU + 8,       3, 2, 0},  // FIRST of a WRITE with immediate: RQMSN of that WRITE
        {0xC9, 8,    0,   0xCAFE0002,       PMTU + 8,       3, 2, 0xCAFE0002}, // LAST with immediate
        {0xCA, 32,   32,             0,     32,             4, 3, 0},  // ONLY
    };
    for (const Pkt& p : pkts)
        tb.s_axis_sq_meta.write(workReq((mrcOpCode) p.op, 7, 0, 0x10000, 0xA00000, p.len, p.msgLen, p.imm, 0));
    for (int c = 0; c < 6 * 8; ++c) tb.tickOneCycle();
    expectForwarded(7, false);
    expect(n + ": tx meta",       tb.tx_req_wqe_2_tx_sched.size(), 7);
    expect(n + ": retransmitter", tb.tx_req_wqe_2_retrans_insert_merge.size(), 7);
    for (const Pkt& p : pkts) {
        if (tb.tx_req_wqe_2_tx_sched.empty() || tb.tx_req_wqe_2_retrans_insert_merge.empty()) break;
        const event ev = tb.tx_req_wqe_2_tx_sched.read();
        const retransAddrLen ra = tb.tx_req_wqe_2_retrans_insert_merge.read();
        expect(n + ": opcode",        ev.op_code,      p.op);
        expect(n + ": dma length",    ev.req.dmaLen,   p.expDma);
        expect(n + ": msn",           ev.req.msn,      p.expMsn);
        expect(n + ": rqmsn",         ev.req.rqmsn,    p.expRqmsn);
        expect(n + ": immdt",         ev.req.immDt,    p.expImm);
        expect(n + ": retrans dma",   ra.req.dmaLen,   p.expDma);
        expect(n + ": retrans msn",   ra.req.msn,      p.expMsn);
        expect(n + ": retrans rqmsn", ra.req.rqmsn,    p.expRqmsn);
        expect(n + ": retrans immdt", ra.req.immDt,    p.expImm);
    }
    expect(n + ": completions in error", tb.tx_req_wqe_2_rx_req_out.size(), 0);
    tb.drain();
    tb.state_table_2_tx_req_wqe.write(qpStateEvent(7, false));
    tb.s_axis_sq_meta.write(workReq(MRC_RDMA_WRITE_ONLY, 7, 1, 0x10000, 0xA00000, 0x40, 0x40, 0, 0));
    for (int c = 0; c < 6; ++c) tb.tickOneCycle();
    expectForwarded(7, false);
    if (!tb.tx_req_wqe_2_tx_sched.empty()) {
        const event ev = tb.tx_req_wqe_2_tx_sched.read();
        expect(n + ": msn after setup",   ev.req.msn,   1);
        expect(n + ": rqmsn after setup", ev.req.rqmsn, 1);
    } else { std::cerr << "[FAIL " << n << "] nothing sent after the setup" << std::endl; ++failures; }
    tb.drain();

    return failures;
}
