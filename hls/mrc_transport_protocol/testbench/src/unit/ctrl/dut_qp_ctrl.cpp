#include <algorithm>
#include <cstdint>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/ctrl/qp_ctrl.hpp"

// qp_ctrl: one host command (qpContext) per transaction, selected by virtual_address:
//   QP_CMD_SET_RKEY        r_key update only            -> qp_ctrl_2_msn_table (qpn, r_key, init = false)
//   QP_CMD_SET_REMOTE_PSN  remote PSN only              -> qp_ctrl_2_state_table selective (requestor PSNs reset, responder kept)
//   QP_CMD_MR_SET_KEY      local memory region key      -> qp_ctrl_2_mr_table  (MR_SET_KEY, value = r_key)
//   QP_CMD_MR_SET_REGION   local memory region          -> qp_ctrl_2_mr_table  (MR_SET_REGION, base = {remote_psn, local_psn}, len = r_key)
//   QP_CMD_LMR_SET_REGION  local source buffer          -> qp_ctrl_2_lmr_table (MR_SET_REGION, base = {remote_psn, local_psn}, len = r_key)
//   QP_CMD_POST_RECV       post r_key receive WQEs      -> qp_ctrl_2_state_table post_recv, recvs = posted (from the state read) + r_key, 16 bits
//   anything else          full setup (new connection)  -> state (newState, remote_psn, local_psn), MSN init (r_key, init = true),
//                                                          MR_CLEAR on both MR tables
// Every command first reads the state of its QP (one read on qp_ctrl_2_state_table, answered on state_table_2_qp_ctrl)
// and produces its outputs once the answer is there. Nothing else is produced.
//
// runQpCtrlTest:           qp_ctrl alone (INSTID 30), the testbench plays the state table
// runQpConfigPipelineTest: qp_ctrl + state_table + msn_table + mr_table<0> + mr_table<1> (INSTID 31), wired like
//                          mrc_transport_protocol.cpp: a host command must change only its own QP, in every table

namespace
{
    #define QPI_INSTID          30 // qp_ctrl alone
    #define QPI_PIPELINE_INSTID 31 // qp_ctrl + tables

    // A table indexed with qpn >= MAX_QPS is out of bounds in C-sim (in hardware the index is truncated and aliases a valid QP):
    // those cases run in a child process, so that a crash or a stray write cannot reach the static state of the other tests.
    // A crash (sanitizer report, signal) counts as one failure
    int runInChild(const std::string& name, const std::function<int()>& body)
    {
        std::cout.flush();
        std::cerr.flush();
        const pid_t pid = fork();
        if (pid < 0) {
            std::cerr << "[FAIL " << name << "] fork failed" << std::endl;
            return 1;
        }
        if (pid == 0) {
            const int f = body();
            std::cout.flush();
            std::cerr.flush();
            _exit(f == 0 ? 0 : 100 + std::min(f, 100));
        }
        int status = 0;
        waitpid(pid, &status, 0);
        if (WIFEXITED(status) && WEXITSTATUS(status) == 0) return 0;
        if (WIFEXITED(status) && WEXITSTATUS(status) >= 100) return WEXITSTATUS(status) - 100;
        std::cerr << "[FAIL " << name << "] the DUT crashed ("
                  << (WIFSIGNALED(status) ? "signal " : "exit code ")
                  << (WIFSIGNALED(status) ? WTERMSIG(status) : WEXITSTATUS(status))
                  << "): out-of-bounds table access for qpn >= MAX_QPS" << std::endl;
        return 1;
    }

    std::string hex(uint64_t v)
    {
        std::ostringstream s;
        s << "0x" << std::hex << v;
        return s.str();
    }

    stateTableEntry zeroEntry()
    {
        stateTableEntry e;
        e.resp_epsn = 0; e.resp_old_outstanding = 0; e.resp_bitmap = 0; e.resp_lastmap = 0; e.resp_immmap = 0;
        e.resp_prev_ar = false; e.resp_max_rcv_psn = 0; e.resp_lowest_unsacked_psn = 0; e.resp_rcvd_bytes = 0;
        e.resp_sack_trigger_cnt = 0; e.resp_rqmsn = 0; e.resp_recvs_posted = 0; e.resp_recvs_used = 0;
        e.req_next_psn = 0; e.req_old_unack = 0; e.req_old_valid = 0; e.retryCounter = 0; e.req_retries = 0; e.dyn_mpr = false; e.state = RESET;
        return e;
    }

    // runQpCtrlTest

    enum QpiCmd { CMD_SETUP, CMD_RKEY, CMD_RPSN, CMD_MR_KEY, CMD_MR_REGION, CMD_LMR_REGION, CMD_POST };

    struct QpiTestCase
    {
        const char* name;

        // input: host command
        qpState  newState;
        uint32_t qpn;
        uint32_t remote_psn;
        uint32_t local_psn;
        uint32_t r_key;
        uint64_t vaddr;

        // input: resp_recvs_posted in the state the table answers with (the other fields are noise)
        uint16_t posted;

        // expected: the command the virtual address selects and its derived values
        QpiCmd   cmd;
        uint64_t exp_base;  // MR / LMR region: {remote_psn, local_psn}, 48 bits
        uint16_t exp_recvs; // post: posted + r_key, 16 bits
    };

    struct QpiTestBench
    {
        hls::stream<qpContext>       s_axis_qp_interface;
        hls::stream<stateTableEntry> state_table_2_qp_ctrl;
        hls::stream<ifStateReq>      qp_ctrl_2_state_table;
        hls::stream<ifMsnReq>        qp_ctrl_2_msn_table;
        hls::stream<ifMrReq>         qp_ctrl_2_mr_table;
        hls::stream<ifMrReq>         qp_ctrl_2_lmr_table;
        hls::stream<timerCfgReq>     qp_ctrl_2_transport_timer;

        void tickOneCycle()
        {
            qp_ctrl<QPI_INSTID>(s_axis_qp_interface, state_table_2_qp_ctrl, qp_ctrl_2_state_table, qp_ctrl_2_msn_table, qp_ctrl_2_mr_table, qp_ctrl_2_lmr_table, qp_ctrl_2_transport_timer);
        }

        bool outputsEmpty()
        {
            return qp_ctrl_2_state_table.empty() && qp_ctrl_2_msn_table.empty() && qp_ctrl_2_mr_table.empty() && qp_ctrl_2_lmr_table.empty();
        }

        void drain()
        {
            while (!s_axis_qp_interface.empty()) s_axis_qp_interface.read();
            while (!state_table_2_qp_ctrl.empty()) state_table_2_qp_ctrl.read();
            while (!qp_ctrl_2_state_table.empty()) qp_ctrl_2_state_table.read();
            while (!qp_ctrl_2_msn_table.empty()) qp_ctrl_2_msn_table.read();
            while (!qp_ctrl_2_mr_table.empty()) qp_ctrl_2_mr_table.read();
            while (!qp_ctrl_2_lmr_table.empty()) qp_ctrl_2_lmr_table.read();
        }
    };

    // the state the table answers with: noise everywhere but resp_recvs_posted, only that one may be used (post)
    stateTableEntry qpiResponse(uint16_t posted)
    {
        stateTableEntry e = zeroEntry();
        e.resp_epsn = 0x111111; e.resp_old_outstanding = 0x222222; e.req_next_psn = 0x333333; e.req_old_unack = 0x444444;
        e.req_old_valid = 0x555555; e.resp_recvs_used = 0x5A5A; e.resp_rqmsn = 0x77; e.state = ERROR;
        e.resp_recvs_posted = posted;
        return e;
    }

    const uint64_t REGION_BASE = 0xFEDCBA987654ULL;

    // a row: one command, the table keeps no state across rows (qp_ctrl has no table), rows are independent
    const QpiTestCase qpiTestCases[] = {
        // full setup: any virtual address that is not a command, newState / PSNs / r_key forwarded unchanged
        {.name = "QP CTRL 01 setup QP1",                  .newState = READY_RECV, .qpn = 1,   .remote_psn = 0x000A00, .local_psn = 0x000100, .r_key = 0x00001234, .vaddr = 0x70000,          .posted = 0,      .cmd = CMD_SETUP},
        {.name = "QP CTRL 02 setup max values",           .newState = READY_SEND, .qpn = 255, .remote_psn = 0xFFFFFF, .local_psn = 0xFFFFFF, .r_key = 0xFFFFFFFF, .vaddr = 0xFFFFFFFFFFFFULL, .posted = 0xFFFF, .cmd = CMD_SETUP},
        {.name = "QP CTRL 03 setup zero values QP0",      .newState = RESET,      .qpn = 0,   .remote_psn = 0,        .local_psn = 0,        .r_key = 0,          .vaddr = 0,                .posted = 7,      .cmd = CMD_SETUP},
        // only the exact 48-bit value selects a command: neighbours and the same low 32 bits with upper bits set are a setup
        {.name = "QP CTRL 04 setup vaddr 0xDEADBEEE",     .newState = READY_RECV, .qpn = 2,   .remote_psn = 0x000B00, .local_psn = 0x000200, .r_key = 0x00002345, .vaddr = 0xDEADBEEEULL,    .posted = 0,      .cmd = CMD_SETUP},
        {.name = "QP CTRL 05 setup vaddr 0x1DEADBEEF",    .newState = READY_RECV, .qpn = 2,   .remote_psn = 0x000B00, .local_psn = 0x000200, .r_key = 0x00002345, .vaddr = 0x1DEADBEEFULL,   .posted = 0,      .cmd = CMD_SETUP},
        {.name = "QP CTRL 06 setup vaddr 0xFEEDBEF0",     .newState = READY_RECV, .qpn = 2,   .remote_psn = 0x000B00, .local_psn = 0x000200, .r_key = 0x00002345, .vaddr = 0xFEEDBEF0ULL,    .posted = 0,      .cmd = CMD_SETUP},
        {.name = "QP CTRL 07 setup vaddr 0xCAFEBEEE",     .newState = READY_RECV, .qpn = 2,   .remote_psn = 0x000B00, .local_psn = 0x000200, .r_key = 0x00002345, .vaddr = 0xCAFEBEEEULL,    .posted = 0,      .cmd = CMD_SETUP},
        {.name = "QP CTRL 08 setup vaddr 0x8000CAFEBEEF", .newState = READY_RECV, .qpn = 2,   .remote_psn = 0x000B00, .local_psn = 0x000200, .r_key = 0x00002345, .vaddr = 0x8000CAFEBEEFULL, .posted = 0,      .cmd = CMD_SETUP},
        {.name = "QP CTRL 09 setup vaddr 0xBEEFC0DF",     .newState = READY_RECV, .qpn = 2,   .remote_psn = 0x000B00, .local_psn = 0x000200, .r_key = 0x00002345, .vaddr = 0xBEEFC0DFULL,    .posted = 0,      .cmd = CMD_SETUP},
        {.name = "QP CTRL 10 setup vaddr 0xBEEFF00C",     .newState = READY_RECV, .qpn = 2,   .remote_psn = 0x000B00, .local_psn = 0x000200, .r_key = 0x00002345, .vaddr = 0xBEEFF00CULL,    .posted = 0,      .cmd = CMD_SETUP},
        {.name = "QP CTRL 11 setup vaddr 0x1BEEF10CA",    .newState = READY_RECV, .qpn = 2,   .remote_psn = 0x000B00, .local_psn = 0x000200, .r_key = 0x00002345, .vaddr = 0x1BEEF10CAULL,   .posted = 0,      .cmd = CMD_SETUP},

        // r_key update only: MSN kept (init = false), nothing to the state or MR tables
        {.name = "QP CTRL 12 r_key update",               .newState = READY_RECV, .qpn = 3,   .remote_psn = 0x123456, .local_psn = 0x654321, .r_key = 0x89ABCDEF, .vaddr = 0xDEADBEEFULL,    .posted = 0,      .cmd = CMD_RKEY},
        {.name = "QP CTRL 13 r_key update 0",             .newState = READY_RECV, .qpn = 0,   .remote_psn = 0,        .local_psn = 0,        .r_key = 0,          .vaddr = 0xDEADBEEFULL,    .posted = 0,      .cmd = CMD_RKEY},
        {.name = "QP CTRL 14 r_key update max QP255",     .newState = READY_RECV, .qpn = 255, .remote_psn = 0,        .local_psn = 0,        .r_key = 0xFFFFFFFF, .vaddr = 0xDEADBEEFULL,    .posted = 0,      .cmd = CMD_RKEY},

        // remote PSN only (never executed by any other test): one selective state write with remote_psn
        {.name = "QP CTRL 15 remote psn",                 .newState = READY_RECV, .qpn = 4,   .remote_psn = 0x123456, .local_psn = 0x654321, .r_key = 0x0BADF00D, .vaddr = 0xFEEDBEEFULL,    .posted = 0,      .cmd = CMD_RPSN},
        {.name = "QP CTRL 16 remote psn 0",               .newState = READY_RECV, .qpn = 0,   .remote_psn = 0,        .local_psn = 0xFFFFFF, .r_key = 0,          .vaddr = 0xFEEDBEEFULL,    .posted = 0,      .cmd = CMD_RPSN},
        {.name = "QP CTRL 17 remote psn max QP255",       .newState = READY_RECV, .qpn = 255, .remote_psn = 0xFFFFFF, .local_psn = 0,        .r_key = 0,          .vaddr = 0xFEEDBEEFULL,    .posted = 0,      .cmd = CMD_RPSN},

        // memory region key / region, local source buffer region
        {.name = "QP CTRL 18 MR key",                     .newState = READY_RECV, .qpn = 5,   .remote_psn = 0x111111, .local_psn = 0x222222, .r_key = 0xAAAA5555, .vaddr = QP_CMD_MR_SET_KEY,    .posted = 0,     .cmd = CMD_MR_KEY},
        {.name = "QP CTRL 19 MR key 0",                   .newState = READY_RECV, .qpn = 5,   .remote_psn = 0,        .local_psn = 0,        .r_key = 0,          .vaddr = QP_CMD_MR_SET_KEY,    .posted = 0,     .cmd = CMD_MR_KEY},
        {.name = "QP CTRL 20 MR key max",                 .newState = READY_RECV, .qpn = 255, .remote_psn = 0,        .local_psn = 0,        .r_key = 0xFFFFFFFF, .vaddr = QP_CMD_MR_SET_KEY,    .posted = 0,     .cmd = CMD_MR_KEY},
        {.name = "QP CTRL 21 MR region",                  .newState = READY_RECV, .qpn = 6,   .remote_psn = 0xFEDCBA, .local_psn = 0x987654, .r_key = 0x00100000, .vaddr = QP_CMD_MR_SET_REGION, .posted = 0,     .cmd = CMD_MR_REGION, .exp_base = REGION_BASE},
        {.name = "QP CTRL 22 MR region remote psn high",  .newState = READY_RECV, .qpn = 6,   .remote_psn = 0x000001, .local_psn = 0,        .r_key = 1,          .vaddr = QP_CMD_MR_SET_REGION, .posted = 0,     .cmd = CMD_MR_REGION, .exp_base = 0x000001000000ULL},
        {.name = "QP CTRL 23 MR region local psn low",    .newState = READY_RECV, .qpn = 6,   .remote_psn = 0,        .local_psn = 0x000001, .r_key = 1,          .vaddr = QP_CMD_MR_SET_REGION, .posted = 0,     .cmd = CMD_MR_REGION, .exp_base = 0x000000000001ULL},
        {.name = "QP CTRL 24 MR region max",              .newState = READY_RECV, .qpn = 255, .remote_psn = 0xFFFFFF, .local_psn = 0xFFFFFF, .r_key = 0xFFFFFFFF, .vaddr = QP_CMD_MR_SET_REGION, .posted = 0,     .cmd = CMD_MR_REGION, .exp_base = 0xFFFFFFFFFFFFULL},
        {.name = "QP CTRL 25 MR region zero",             .newState = READY_RECV, .qpn = 0,   .remote_psn = 0,        .local_psn = 0,        .r_key = 0,          .vaddr = QP_CMD_MR_SET_REGION, .posted = 0,     .cmd = CMD_MR_REGION, .exp_base = 0},
        {.name = "QP CTRL 26 LMR region",                 .newState = READY_RECV, .qpn = 7,   .remote_psn = 0xFEDCBA, .local_psn = 0x987654, .r_key = 0x00002000, .vaddr = QP_CMD_LMR_SET_REGION, .posted = 0,    .cmd = CMD_LMR_REGION, .exp_base = REGION_BASE},
        {.name = "QP CTRL 27 LMR region max",             .newState = READY_RECV, .qpn = 255, .remote_psn = 0xFFFFFF, .local_psn = 0xFFFFFF, .r_key = 0xFFFFFFFF, .vaddr = QP_CMD_LMR_SET_REGION, .posted = 0,    .cmd = CMD_LMR_REGION, .exp_base = 0xFFFFFFFFFFFFULL},
        {.name = "QP CTRL 28 LMR region zero",            .newState = READY_RECV, .qpn = 0,   .remote_psn = 0,        .local_psn = 0,        .r_key = 0,          .vaddr = QP_CMD_LMR_SET_REGION, .posted = 0,    .cmd = CMD_LMR_REGION, .exp_base = 0},

        // post receives: the new total is the posted count of the state read + r_key, in 16 bits
        {.name = "QP CTRL 29 post 3 on 5",                .newState = READY_RECV, .qpn = 8,   .remote_psn = 0,        .local_psn = 0,        .r_key = 3,          .vaddr = 0xCAFEBEEFULL,    .posted = 5,      .cmd = CMD_POST, .exp_base = 0, .exp_recvs = 8},
        {.name = "QP CTRL 30 post 0 on 0",                .newState = READY_RECV, .qpn = 8,   .remote_psn = 0,        .local_psn = 0,        .r_key = 0,          .vaddr = 0xCAFEBEEFULL,    .posted = 0,      .cmd = CMD_POST, .exp_base = 0, .exp_recvs = 0},
        {.name = "QP CTRL 31 post 0 keeps total",         .newState = READY_RECV, .qpn = 8,   .remote_psn = 0,        .local_psn = 0,        .r_key = 0,          .vaddr = 0xCAFEBEEFULL,    .posted = 0x1234, .cmd = CMD_POST, .exp_base = 0, .exp_recvs = 0x1234},
        {.name = "QP CTRL 32 post wraps 0xFFFF + 1",      .newState = READY_RECV, .qpn = 8,   .remote_psn = 0,        .local_psn = 0,        .r_key = 1,          .vaddr = 0xCAFEBEEFULL,    .posted = 0xFFFF, .cmd = CMD_POST, .exp_base = 0, .exp_recvs = 0},
        {.name = "QP CTRL 33 post wraps 0xFFF0 + 0x20",   .newState = READY_RECV, .qpn = 8,   .remote_psn = 0,        .local_psn = 0,        .r_key = 0x20,       .vaddr = 0xCAFEBEEFULL,    .posted = 0xFFF0, .cmd = CMD_POST, .exp_base = 0, .exp_recvs = 0x10},
        {.name = "QP CTRL 34 post r_key above 16 bits",   .newState = READY_RECV, .qpn = 8,   .remote_psn = 0,        .local_psn = 0,        .r_key = 0x00010005, .vaddr = 0xCAFEBEEFULL,    .posted = 3,      .cmd = CMD_POST, .exp_base = 0, .exp_recvs = 8},
        {.name = "QP CTRL 35 post max r_key",             .newState = READY_RECV, .qpn = 255, .remote_psn = 0,        .local_psn = 0,        .r_key = 0xFFFFFFFF, .vaddr = 0xCAFEBEEFULL,    .posted = 0,      .cmd = CMD_POST, .exp_base = 0, .exp_recvs = 0xFFFF},
        {.name = "QP CTRL 36 post on QP0",                .newState = READY_RECV, .qpn = 0,   .remote_psn = 0,        .local_psn = 0,        .r_key = 16,         .vaddr = 0xCAFEBEEFULL,    .posted = 2,      .cmd = CMD_POST, .exp_base = 0, .exp_recvs = 18},
    };

    int runQpiRow(QpiTestBench& tb, const QpiTestCase& tc)
    {
        bool ok = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            ok = false;
        };
        auto expect = [&](const std::string& field, uint64_t got, uint64_t exp) {
            if (got != exp) fail(field + " " + hex(got) + " != " + hex(exp));
        };
        std::cout << "\n" << tc.name << "\n" << std::endl;

        // 1. the command is taken and the state of its QP is read, nothing else yet
        tb.s_axis_qp_interface.write(qpContext(tc.newState, tc.qpn, tc.remote_psn, tc.local_psn, tc.r_key, tc.vaddr));
        tb.tickOneCycle();
        expect("command consumed", tb.s_axis_qp_interface.empty(), true);
        expect("state reads", tb.qp_ctrl_2_state_table.size(), 1);
        if (!tb.qp_ctrl_2_state_table.empty()) {
            const ifStateReq r = tb.qp_ctrl_2_state_table.read();
            expect("state read: write", r.write, false);
            expect("state read: qpn", r.qpn, tc.qpn);
        }
        if (!tb.outputsEmpty()) fail("output before the state answer");

        // 2. no answer yet: it waits, nothing is produced
        tb.tickOneCycle();
        tb.tickOneCycle();
        if (!tb.outputsEmpty()) fail("output without the state answer");

        // 3. the answer: exactly the outputs of the command
        tb.state_table_2_qp_ctrl.write(qpiResponse(tc.posted));
        tb.tickOneCycle();
        expect("state answer consumed", tb.state_table_2_qp_ctrl.empty(), true);

        const bool expState = tc.cmd == CMD_SETUP || tc.cmd == CMD_RPSN || tc.cmd == CMD_POST;
        const bool expMsn   = tc.cmd == CMD_SETUP || tc.cmd == CMD_RKEY;
        const bool expMr    = tc.cmd == CMD_SETUP || tc.cmd == CMD_MR_KEY || tc.cmd == CMD_MR_REGION;
        const bool expLmr   = tc.cmd == CMD_SETUP || tc.cmd == CMD_LMR_REGION;
        expect("state writes", tb.qp_ctrl_2_state_table.size(), expState);
        expect("msn requests", tb.qp_ctrl_2_msn_table.size(), expMsn);
        expect("mr requests", tb.qp_ctrl_2_mr_table.size(), expMr);
        expect("lmr requests", tb.qp_ctrl_2_lmr_table.size(), expLmr);

        if (expState && !tb.qp_ctrl_2_state_table.empty()) {
            const ifStateReq r = tb.qp_ctrl_2_state_table.read();
            expect("state: qpn", r.qpn, tc.qpn);
            expect("state: write", r.write, true);
            expect("state: post_recv", r.post_recv, tc.cmd == CMD_POST);
            if (tc.cmd == CMD_POST) {
                expect("state: recvs (new total)", r.recvs, tc.exp_recvs);
            } else {
                expect("state: selective", r.selective_update_remote_psn, tc.cmd == CMD_RPSN);
                expect("state: remote_psn", r.remote_psn, tc.remote_psn);
                if (tc.cmd == CMD_SETUP) {
                    expect("state: newState", r.newState, tc.newState);
                    expect("state: local_psn", r.local_psn, tc.local_psn);
                }
            }
        }
        if (expMsn && !tb.qp_ctrl_2_msn_table.empty()) {
            const ifMsnReq r = tb.qp_ctrl_2_msn_table.read();
            expect("msn: qpn", r.qpn, tc.qpn);
            expect("msn: r_key", r.r_key, tc.r_key);
            expect("msn: init", r.init, tc.cmd == CMD_SETUP);
        }
        for (int t = 0; t < 2; ++t) {
            const bool exp = t == 0 ? expMr : expLmr;
            hls::stream<ifMrReq>& s = t == 0 ? tb.qp_ctrl_2_mr_table : tb.qp_ctrl_2_lmr_table;
            const std::string p = t == 0 ? "mr: " : "lmr: ";
            if (!exp || s.empty()) continue;
            const ifMrReq r = s.read();
            expect(p + "qpn", r.qpn, tc.qpn);
            if (tc.cmd == CMD_SETUP) {
                expect(p + "op", r.op, MR_CLEAR);
            } else if (tc.cmd == CMD_MR_KEY) {
                expect(p + "op", r.op, MR_SET_KEY);
                expect(p + "key", r.value, tc.r_key);
            } else {
                expect(p + "op", r.op, MR_SET_REGION);
                expect(p + "base", r.base, tc.exp_base);
                expect(p + "len", r.value, tc.r_key);
            }
        }

        // 4. back to idle: no further output
        tb.tickOneCycle();
        if (!tb.outputsEmpty()) fail("stray output");
        tb.drain();
        return ok ? 0 : 1;
    }

    // Commands queued back to back, the testbench answers every state read with a model of resp_recvs_posted.
    // Every command gets exactly one read, the read of a command comes after the writes of the one before it on the same
    // stream (so the state table serves the read after the write: read-modify-write of the posted count is safe), nothing is lost
    int runQpiBackToBack(QpiTestBench& tb)
    {
        const char* name = "QP CTRL 37 back to back, every command";
        bool ok = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << name << "] " << msg << std::endl;
            ok = false;
        };
        std::cout << "\n" << name << "\n" << std::endl;

        const qpContext cmds[] = {
            qpContext(READY_RECV, 9, 0x100, 0x200, 0x11, 0x70000),           // setup
            qpContext(READY_RECV, 9, 0, 0, 4, 0xCAFEBEEF),                   // post 4  -> 4
            qpContext(READY_RECV, 9, 0, 0, 6, 0xCAFEBEEF),                   // post 6  -> 10
            qpContext(READY_RECV, 9, 0, 0, 0x22, 0xDEADBEEF),                // r_key
            qpContext(READY_RECV, 9, 0x300, 0, 0, 0xFEEDBEEF),               // remote psn
            qpContext(READY_RECV, 9, 0, 0, 0x33, QP_CMD_MR_SET_KEY),            // MR key
            qpContext(READY_RECV, 9, 0xAB, 0xCD, 0x44, QP_CMD_MR_SET_REGION),   // MR region
            qpContext(READY_RECV, 9, 0xEF, 0x12, 0x55, QP_CMD_LMR_SET_REGION),  // LMR region
            qpContext(READY_RECV, 9, 0, 0, 0xFFFF, 0xCAFEBEEF),              // post 0xFFFF -> 9 (wrap)
        };
        const size_t n = sizeof(cmds) / sizeof(cmds[0]);
        for (const qpContext& c : cmds) tb.s_axis_qp_interface.write(c);

        uint16_t posted = 7; // whatever the QP had: the setup does not reset it in the model, qp_ctrl only adds
        size_t reads = 0, pendingReads = 0;
        std::vector<std::string> order; // what came out on qp_ctrl_2_state_table
        std::vector<uint16_t> recvs;
        size_t msn = 0, mr = 0, lmr = 0;
        for (int cycle = 0; cycle < 100; ++cycle) {
            tb.tickOneCycle();
            while (!tb.qp_ctrl_2_state_table.empty()) {
                const ifStateReq r = tb.qp_ctrl_2_state_table.read();
                if (!r.write) {
                    order.push_back("read");
                    ++reads;
                    ++pendingReads;
                } else if (r.post_recv) {
                    order.push_back("post");
                    recvs.push_back(r.recvs);
                    posted = r.recvs; // the table writes the new total
                } else {
                    order.push_back(r.selective_update_remote_psn ? "rpsn" : "setup");
                    if (!r.selective_update_remote_psn) posted = 0; // a full setup clears it in the table
                }
            }
            while (!tb.qp_ctrl_2_msn_table.empty()) { tb.qp_ctrl_2_msn_table.read(); ++msn; }
            while (!tb.qp_ctrl_2_mr_table.empty()) { tb.qp_ctrl_2_mr_table.read(); ++mr; }
            while (!tb.qp_ctrl_2_lmr_table.empty()) { tb.qp_ctrl_2_lmr_table.read(); ++lmr; }
            // the state table answers one cycle later
            if (pendingReads > 0) {
                if (pendingReads > 1) fail("a second state read before the answer of the first");
                tb.state_table_2_qp_ctrl.write(qpiResponse(posted));
                pendingReads = 0;
            }
        }
        if (reads != n) fail("state reads " + std::to_string(reads) + " != " + std::to_string(n));
        const std::vector<std::string> expOrder = {"read", "setup", "read", "post", "read", "post", "read", "read", "rpsn",
                                                   "read", "read", "read", "read", "post"};
        if (order != expOrder) {
            std::string got;
            for (const std::string& s : order) got += s + " ";
            fail("state stream order: " + got);
        }
        const std::vector<uint16_t> expRecvs = {4, 10, 9};
        if (recvs != expRecvs) fail("post totals " + std::to_string(recvs.size()) + " values, expected 4, 10, 9");
        if (msn != 2) fail("msn requests " + std::to_string(msn) + " != 2");
        if (mr != 3)  fail("mr requests " + std::to_string(mr) + " != 3");
        if (lmr != 2) fail("lmr requests " + std::to_string(lmr) + " != 2");
        if (!tb.s_axis_qp_interface.empty()) fail("commands left");
        if (!tb.state_table_2_qp_ctrl.empty()) fail("state answer not consumed");
        tb.drain();
        return ok ? 0 : 1;
    }

    // qpn >= MAX_QPS: qp_ctrl has no table, either it drops the command or it forwards it with the same qpn (the table
    // must then ignore it). What it must not do is send a write for a valid QP. Not asserted here: which of the two it does
    int runQpiInvalidQpn(QpiTestBench& tb, const char* name, uint32_t qpn, uint64_t vaddr)
    {
        bool ok = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << name << "] " << msg << std::endl;
            ok = false;
        };
        std::cout << "\n" << name << "\n" << std::endl;
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, qpn, 0x123, 0x456, 3, vaddr));
        for (int cycle = 0; cycle < 6; ++cycle) {
            tb.tickOneCycle();
            while (!tb.qp_ctrl_2_state_table.empty()) {
                const ifStateReq r = tb.qp_ctrl_2_state_table.read();
                if (!r.write) { tb.state_table_2_qp_ctrl.write(qpiResponse(5)); continue; }
                // DUT BUG?: a 24-bit qp_num is cut to 16 bits by the request structs, 0x010005 becomes a write to QP 5
                if (r.qpn < MAX_QPS) fail("state write for valid QP " + hex(r.qpn.to_uint()));
            }
            while (!tb.qp_ctrl_2_msn_table.empty()) {
                const ifMsnReq r = tb.qp_ctrl_2_msn_table.read();
                // DUT BUG?: as above, 24-bit qp_num truncated to a valid QP
                if (r.qpn < MAX_QPS) fail("msn request for valid QP " + hex(r.qpn.to_uint()));
            }
            for (hls::stream<ifMrReq>* s : {&tb.qp_ctrl_2_mr_table, &tb.qp_ctrl_2_lmr_table}) {
                while (!s->empty()) {
                    const ifMrReq r = s->read();
                    // DUT BUG?: as above, 24-bit qp_num truncated to a valid QP
                    if (r.qpn < MAX_QPS) fail("mr request for valid QP " + hex(r.qpn.to_uint()));
                }
            }
        }
        if (!tb.s_axis_qp_interface.empty()) fail("command not consumed");
        if (!tb.state_table_2_qp_ctrl.empty()) fail("state answer not consumed: the FSM is stuck");
        tb.drain();
        return ok ? 0 : 1;
    }

    // runQpConfigPipelineTest

    struct QpConfigTestBench
    {
        // host
        hls::stream<qpContext>       s_axis_qp_interface;
        // qp_ctrl <-> tables, like mrc_transport_protocol.cpp
        hls::stream<stateTableEntry> state_table_2_qp_ctrl;
        hls::stream<ifStateReq>      qp_ctrl_2_state_table;
        hls::stream<ifMsnReq>        qp_ctrl_2_msn_table;
        hls::stream<ifMrReq>         qp_ctrl_2_mr_table;
        hls::stream<ifMrReq>         qp_ctrl_2_lmr_table;
        hls::stream<timerCfgReq>     qp_ctrl_2_transport_timer;
        // the other clients of the tables: the testbench uses them to dirty and to read the state
        hls::stream<rxStateReq>      rx_rsp_check_2_state_table;
        hls::stream<reqStateReq>     rx_req_fsm_2_state_table;
        hls::stream<txStateReq>      tx_hdr_bth_2_state_table;
        hls::stream<rxStateRsp>      state_table_2_rx_rsp_check;
        hls::stream<reqStateRsp>     state_table_2_rx_req_fsm;
        hls::stream<stateTableEntry> state_table_2_tx_hdr_bth;
        hls::stream<qpStateEvent>    state_table_2_tx_req_wqe;
        hls::stream<qpStateEvent>    m_axis_qp_state;
        hls::stream<rxMsnReq>        rx_rsp_fsm_2_msn_table;
        hls::stream<ap_uint<16> >    tx_hdr_ext_2_msn_table;
        hls::stream<dmaState>        msn_table_2_rx_rsp_fsm;
        hls::stream<txMsnRsp>        msn_table_2_tx_hdr_ext;
        hls::stream<ap_uint<16> >    rx_rsp_parse_reth_2_mr_table;
        hls::stream<mrEntry>         mr_table_2_rx_rsp_parse_reth;
        hls::stream<ap_uint<16> >    tx_req_wqe_2_lmr_table;
        hls::stream<mrEntry>         lmr_table_2_tx_req_wqe;

        void tickOneCycle()
        {
            qp_ctrl<QPI_PIPELINE_INSTID>(s_axis_qp_interface, state_table_2_qp_ctrl, qp_ctrl_2_state_table, qp_ctrl_2_msn_table, qp_ctrl_2_mr_table, qp_ctrl_2_lmr_table, qp_ctrl_2_transport_timer);
            mr_table<QPI_PIPELINE_INSTID, 0>(rx_rsp_parse_reth_2_mr_table, mr_table_2_rx_rsp_parse_reth, qp_ctrl_2_mr_table);
            mr_table<QPI_PIPELINE_INSTID, 1>(tx_req_wqe_2_lmr_table, lmr_table_2_tx_req_wqe, qp_ctrl_2_lmr_table);
            state_table<QPI_PIPELINE_INSTID>(rx_rsp_check_2_state_table, rx_req_fsm_2_state_table, tx_hdr_bth_2_state_table, qp_ctrl_2_state_table,
                                             state_table_2_rx_rsp_check, state_table_2_rx_req_fsm, state_table_2_tx_hdr_bth, state_table_2_qp_ctrl,
                                             state_table_2_tx_req_wqe, m_axis_qp_state);
            msn_table<QPI_PIPELINE_INSTID>(rx_rsp_fsm_2_msn_table, tx_hdr_ext_2_msn_table, qp_ctrl_2_msn_table, msn_table_2_rx_rsp_fsm, msn_table_2_tx_hdr_ext);
        }

        void settle(int cycles = 16)
        {
            for (int i = 0; i < cycles; ++i) tickOneCycle();
        }
    };

    // the whole state of a QP, in every table, read through the ports of the other clients
    struct QpView
    {
        bool            answered;
        stateTableEntry st;
        bool            rxValid;
        bool            ctrlValid;
        dmaState        msn;
        mrEntry         mr;
        mrEntry         lmr;
    };

    QpView readView(QpConfigTestBench& tb, uint16_t qpn)
    {
        QpView v;
        v.st = zeroEntry();
        v.msn.msn = 0; v.msn.vaddr = 0; v.msn.dma_length = 0; v.msn.r_key = 0; v.msn.lst = 0;
        v.rxValid = v.ctrlValid = false;
        tb.tx_hdr_bth_2_state_table.write(txStateReq(qpn));
        tb.rx_rsp_check_2_state_table.write(rxStateReq(qpn, false));
        tb.rx_req_fsm_2_state_table.write(reqStateReq(qpn));
        tb.rx_rsp_fsm_2_msn_table.write(rxMsnReq(qpn));
        tb.rx_rsp_parse_reth_2_mr_table.write(qpn);
        tb.tx_req_wqe_2_lmr_table.write(qpn);
        tb.settle(8);
        v.answered = !tb.state_table_2_tx_hdr_bth.empty() && !tb.state_table_2_rx_rsp_check.empty() && !tb.state_table_2_rx_req_fsm.empty() &&
                     !tb.msn_table_2_rx_rsp_fsm.empty() && !tb.mr_table_2_rx_rsp_parse_reth.empty() && !tb.lmr_table_2_tx_req_wqe.empty();
        if (!tb.state_table_2_tx_hdr_bth.empty())  v.st = tb.state_table_2_tx_hdr_bth.read();
        if (!tb.state_table_2_rx_rsp_check.empty())  v.rxValid = tb.state_table_2_rx_rsp_check.read().valid;
        if (!tb.state_table_2_rx_req_fsm.empty()) v.ctrlValid = tb.state_table_2_rx_req_fsm.read().valid;
        if (!tb.msn_table_2_rx_rsp_fsm.empty())    v.msn = tb.msn_table_2_rx_rsp_fsm.read();
        if (!tb.mr_table_2_rx_rsp_parse_reth.empty())     v.mr = tb.mr_table_2_rx_rsp_parse_reth.read();
        if (!tb.lmr_table_2_tx_req_wqe.empty())  v.lmr = tb.lmr_table_2_tx_req_wqe.read();
        return v;
    }

    std::vector<std::pair<std::string, std::string> > viewFields(const QpView& v)
    {
        const stateTableEntry& e = v.st;
        return {
            {"st.resp_epsn", e.resp_epsn.to_string(16)},
            {"st.resp_old_outstanding", e.resp_old_outstanding.to_string(16)},
            {"st.resp_bitmap", e.resp_bitmap.to_string(16)},
            {"st.resp_lastmap", e.resp_lastmap.to_string(16)},
            {"st.resp_immmap", e.resp_immmap.to_string(16)},
            {"st.resp_prev_ar", std::to_string(e.resp_prev_ar)},
            {"st.resp_max_rcv_psn", e.resp_max_rcv_psn.to_string(16)},
            {"st.resp_lowest_unsacked_psn", e.resp_lowest_unsacked_psn.to_string(16)},
            {"st.resp_rcvd_bytes", e.resp_rcvd_bytes.to_string(16)},
            {"st.resp_sack_trigger_cnt", e.resp_sack_trigger_cnt.to_string(16)},
            {"st.resp_rqmsn", e.resp_rqmsn.to_string(16)},
            {"st.resp_recvs_posted", e.resp_recvs_posted.to_string(16)},
            {"st.resp_recvs_used", e.resp_recvs_used.to_string(16)},
            {"st.req_next_psn", e.req_next_psn.to_string(16)},
            {"st.req_old_unack", e.req_old_unack.to_string(16)},
            {"st.req_old_valid", e.req_old_valid.to_string(16)},
            {"st.retryCounter", e.retryCounter.to_string(16)},
            {"st.req_retries", e.req_retries.to_string(16)},
            {"st.dyn_mpr", std::to_string(e.dyn_mpr)},
            {"st.state", std::to_string((int) e.state)},
            {"rx valid", std::to_string(v.rxValid)},
            {"ctrl valid", std::to_string(v.ctrlValid)},
            {"msn.msn", v.msn.msn.to_string(16)},
            {"msn.vaddr", v.msn.vaddr.to_string(16)},
            {"msn.dma_length", v.msn.dma_length.to_string(16)},
            {"msn.r_key", v.msn.r_key.to_string(16)},
            {"msn.lst", v.msn.lst.to_string(16)},
            {"mr.valid", std::to_string(v.mr.valid)},
            {"mr.key", v.mr.key.to_string(16)},
            {"mr.base", v.mr.base.to_string(16)},
            {"mr.len", v.mr.len.to_string(16)},
            {"lmr.valid", std::to_string(v.lmr.valid)},
            {"lmr.key", v.lmr.key.to_string(16)},
            {"lmr.base", v.lmr.base.to_string(16)},
            {"lmr.len", v.lmr.len.to_string(16)},
        };
    }

    void expectView(const std::function<void(const std::string&)>& fail, const std::string& label, const QpView& got, const QpView& exp)
    {
        if (!got.answered) fail(label + ": a table did not answer the read");
        const auto g = viewFields(got);
        const auto e = viewFields(exp);
        for (size_t i = 0; i < g.size(); ++i)
            if (g[i].second != e[i].second) fail(label + " " + g[i].first + " " + g[i].second + " != " + e[i].second);
    }

    // exactly these events, in this order, on both event streams; then drained
    void expectEvents(const std::function<void(const std::string&)>& fail, QpConfigTestBench& tb, const std::vector<qpStateEvent>& exp)
    {
        for (int t = 0; t < 2; ++t) {
            hls::stream<qpStateEvent>& s = t == 0 ? tb.state_table_2_tx_req_wqe : tb.m_axis_qp_state;
            const std::string p = t == 0 ? "state_table_2_tx_req_wqe" : "m_axis_qp_state";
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

    // nothing left anywhere: every request consumed, every answer read
    void expectQuiet(const std::function<void(const std::string&)>& fail, QpConfigTestBench& tb)
    {
        if (!tb.s_axis_qp_interface.empty())              fail("host command not consumed");
        if (!tb.state_table_2_qp_ctrl.empty())     fail("stray state answer to qp_ctrl");
        if (!tb.qp_ctrl_2_state_table.empty()) fail("qp_ctrl request not consumed");
        if (!tb.qp_ctrl_2_msn_table.empty())       fail("msn request not consumed");
        if (!tb.qp_ctrl_2_mr_table.empty())         fail("mr request not consumed");
        if (!tb.qp_ctrl_2_lmr_table.empty())        fail("lmr request not consumed");
        if (!tb.state_table_2_rx_rsp_check.empty() || !tb.state_table_2_rx_req_fsm.empty() || !tb.state_table_2_tx_hdr_bth.empty()) fail("stray state response");
        if (!tb.msn_table_2_rx_rsp_fsm.empty() || !tb.msn_table_2_tx_hdr_ext.empty()) fail("stray msn response");
        if (!tb.mr_table_2_rx_rsp_parse_reth.empty() || !tb.lmr_table_2_tx_req_wqe.empty()) fail("stray mr response");
        if (!tb.state_table_2_tx_req_wqe.empty() || !tb.m_axis_qp_state.empty()) fail("stray state event");
        while (!tb.s_axis_qp_interface.empty()) tb.s_axis_qp_interface.read();
        while (!tb.state_table_2_qp_ctrl.empty()) tb.state_table_2_qp_ctrl.read();
        while (!tb.qp_ctrl_2_state_table.empty()) tb.qp_ctrl_2_state_table.read();
        while (!tb.qp_ctrl_2_msn_table.empty()) tb.qp_ctrl_2_msn_table.read();
        while (!tb.qp_ctrl_2_mr_table.empty()) tb.qp_ctrl_2_mr_table.read();
        while (!tb.qp_ctrl_2_lmr_table.empty()) tb.qp_ctrl_2_lmr_table.read();
        while (!tb.state_table_2_rx_rsp_check.empty()) tb.state_table_2_rx_rsp_check.read();
        while (!tb.state_table_2_rx_req_fsm.empty()) tb.state_table_2_rx_req_fsm.read();
        while (!tb.state_table_2_tx_hdr_bth.empty()) tb.state_table_2_tx_hdr_bth.read();
        while (!tb.msn_table_2_rx_rsp_fsm.empty()) tb.msn_table_2_rx_rsp_fsm.read();
        while (!tb.msn_table_2_tx_hdr_ext.empty()) tb.msn_table_2_tx_hdr_ext.read();
        while (!tb.mr_table_2_rx_rsp_parse_reth.empty()) tb.mr_table_2_rx_rsp_parse_reth.read();
        while (!tb.lmr_table_2_tx_req_wqe.empty()) tb.lmr_table_2_tx_req_wqe.read();
        while (!tb.state_table_2_tx_req_wqe.empty()) tb.state_table_2_tx_req_wqe.read();
        while (!tb.m_axis_qp_state.empty()) tb.m_axis_qp_state.read();
    }

    // the state a full setup must leave (state_table, msn_table, MR_CLEAR in both MR tables); fields no one specifies are copied
    QpView expectedAfterSetup(const QpView& before, const QpView& got, uint32_t rpsn, uint32_t lpsn, uint32_t rkey)
    {
        QpView e = before;
        e.answered = true;
        e.st.resp_epsn = lpsn;
        e.st.resp_old_outstanding = lpsn;
        e.st.resp_bitmap = 0;
        e.st.resp_lastmap = 0;
        e.st.resp_immmap = 0;
        e.st.resp_prev_ar = false;
        e.st.resp_max_rcv_psn = (ap_uint<24>) (lpsn - 1);
        e.st.resp_lowest_unsacked_psn = (ap_uint<24>) (lpsn - 1);
        e.st.resp_rcvd_bytes = 0;
        e.st.resp_sack_trigger_cnt = 0;
        e.st.resp_rqmsn = 1;           // the first WriteIMM has RQMSN 1
        e.st.resp_recvs_posted = 0;
        e.st.resp_recvs_used = 0;
        e.st.req_next_psn = rpsn;
        e.st.req_old_unack = rpsn;
        e.st.req_old_valid = rpsn;
        e.st.req_retries = 0;
        e.st.retryCounter = got.st.retryCounter; // 0xF into 3 bits, CURRENT BEHAVIOUR in dut_state_table.cpp: not asserted
        e.st.state = READY_SEND;
        e.rxValid = true;
        e.ctrlValid = true;
        e.msn.msn = 0;
        e.msn.vaddr = 0;
        e.msn.dma_length = 0;
        e.msn.lst = 0;
        e.msn.r_key = rkey;
        e.mr.valid = false;            // MR_CLEAR: checks off, key forgotten. base / len are unspecified
        e.mr.key = 0;
        e.mr.base = got.mr.base;
        e.mr.len = got.mr.len;
        e.lmr.valid = false;
        e.lmr.key = 0;
        e.lmr.base = got.lmr.base;
        e.lmr.len = got.lmr.len;
        return e;
    }

    const uint16_t PIPE_QPS[] = {0, 5, 7, 254, 255};
    const uint16_t QP_X = 7;

    uint32_t setupRpsn(uint16_t q) { return 0x100000 + q * 0x101; }
    uint32_t setupLpsn(uint16_t q) { return 0x200000 + q * 0x103; }

    // dirty every field a client other than qp_ctrl owns, and the MRs, with values that depend on the QP
    void dirtyQp(QpConfigTestBench& tb, uint16_t q)
    {
        rxStateReq rx(q, false);
        rx.write = true;
        rx.epsn = 0x300000 + q;
        rx.retryCounter = 2;
        rx.bitmap = ap_uint<128>(0x1000 + q);
        rx.lastmap = ap_uint<128>(0x2000 + q);
        rx.immmap = ap_uint<128>(0x3000 + q);
        rx.prevAr = true;
        rx.maxRcvPsn = 0x310000 + q;
        rx.lowestUnsackedPsn = 0x320000 + q;
        rx.rcvdBytes = 0x40000000 + q;
        rx.sackTriggerCnt = 0x330000 + q;
        rx.rqmsn = 0x4000 + q;
        rx.recvsUsed = 0x50 + q;
        rx.error = false;
        tb.rx_rsp_check_2_state_table.write(rx);
        tb.rx_req_fsm_2_state_table.write(reqStateReq(q, 0x600000 + q, 5, false));
        tb.tx_hdr_bth_2_state_table.write(txStateReq(q, 0x700000 + q));
        tb.rx_rsp_fsm_2_msn_table.write(rxMsnReq(q, 0x800000 + q, 0x123400000000ULL + q, 0x9000 + q, 1));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, q, 0, 0, 0x60 + q, 0xCAFEBEEF));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, q, 0, 0, 0xC0DE0000 + q, QP_CMD_MR_SET_KEY));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, q, 0x00AB00 + q, 0x00CD00 + q, 0x10000 + q, QP_CMD_MR_SET_REGION));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, q, 0x00EF00 + q, 0x001200 + q, 0x20000 + q, QP_CMD_LMR_SET_REGION));
        tb.settle(40);
    }

    struct PipelineTestCase
    {
        const char* name;
        int (*run)(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail);
    };

    // all QPs set up (one event each) and dirtied in every table
    int pipeSetupAll(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        std::vector<qpStateEvent> exp;
        for (uint16_t q : PIPE_QPS) {
            tb.s_axis_qp_interface.write(qpContext(READY_RECV, q, setupRpsn(q), setupLpsn(q), 0xAA000000 + q, 0x70000 + q));
            exp.push_back(qpStateEvent(q, false));
        }
        tb.settle(40);
        expectEvents(fail, tb, exp);
        for (uint16_t q : PIPE_QPS) {
            dirtyQp(tb, q);
            const QpView v = readView(tb, q);
            if (!v.rxValid) fail("QP " + std::to_string(q) + " not valid after setup");
            if (!v.mr.valid || !v.lmr.valid) fail("QP " + std::to_string(q) + " MR / LMR not registered");
            if (v.st.resp_recvs_posted != 0x60 + q) fail("QP " + std::to_string(q) + " posted " + hex(v.st.resp_recvs_posted.to_uint()));
            if (v.msn.msn != 0x800000 + q) fail("QP " + std::to_string(q) + " msn not dirtied");
        }
        expectEvents(fail, tb, {});
        return 0;
    }

    // a full setup of X resets X in every table and touches no other QP (QP 0 and QP 255 included)
    int pipeSetupResetsOnlyX(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        std::vector<QpView> before;
        for (uint16_t q : PIPE_QPS) before.push_back(readView(tb, q));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0x0F0F0F, 0x0E0E0E, 0xBB000007, 0x123456789ABCULL));
        tb.settle(20);
        expectEvents(fail, tb, {qpStateEvent(QP_X, false)});
        for (size_t i = 0; i < sizeof(PIPE_QPS) / sizeof(PIPE_QPS[0]); ++i) {
            const uint16_t q = PIPE_QPS[i];
            const QpView got = readView(tb, q);
            if (q == QP_X) expectView(fail, "QP X", got, expectedAfterSetup(before[i], got, 0x0F0F0F, 0x0E0E0E, 0xBB000007));
            else           expectView(fail, "QP " + std::to_string(q), got, before[i]);
        }
        return 0;
    }

    // setups of the first and last QP: no wrap from 255 to 0 or 0 to 255, the neighbours are untouched
    int pipeSetupBoundaries(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        for (uint16_t q : {(uint16_t) 255, (uint16_t) 0}) {
            std::vector<QpView> before;
            for (uint16_t o : PIPE_QPS) before.push_back(readView(tb, o));
            tb.s_axis_qp_interface.write(qpContext(READY_RECV, q, 0xFFFFFF, 0, 0xFFFFFFFF, 0));
            tb.settle(20);
            expectEvents(fail, tb, {qpStateEvent(q, false)});
            for (size_t i = 0; i < sizeof(PIPE_QPS) / sizeof(PIPE_QPS[0]); ++i) {
                const uint16_t o = PIPE_QPS[i];
                const QpView got = readView(tb, o);
                const std::string label = "setup " + std::to_string(q) + ", QP " + std::to_string(o);
                if (o == q) expectView(fail, label, got, expectedAfterSetup(before[i], got, 0xFFFFFF, 0, 0xFFFFFFFF));
                else        expectView(fail, label, got, before[i]);
            }
            dirtyQp(tb, q); // back to a dirty state for the next cases
        }
        return 0;
    }

    // posts queued back to back: every post reads the total the post before it wrote (read-modify-write through the same
    // stream), interleaved with posts to other QPs; nothing else changes
    int pipePostsBackToBack(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        std::vector<QpView> before;
        for (uint16_t q : PIPE_QPS) before.push_back(readView(tb, q));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0, 0, 5, 0xCAFEBEEF));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0, 0, 7, 0xCAFEBEEF));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, 0, 0, 0, 3, 0xCAFEBEEF));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0, 0, 1, 0xCAFEBEEF));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, 255, 0, 0, 0xFFFF, 0xCAFEBEEF)); // -1 in 16 bits
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, 0, 0, 0, 4, 0xCAFEBEEF));
        tb.settle(60);
        expectEvents(fail, tb, {});
        for (size_t i = 0; i < sizeof(PIPE_QPS) / sizeof(PIPE_QPS[0]); ++i) {
            const uint16_t q = PIPE_QPS[i];
            QpView exp = before[i];
            if (q == QP_X) exp.st.resp_recvs_posted = (ap_uint<16>) (before[i].st.resp_recvs_posted + 13);
            if (q == 0)    exp.st.resp_recvs_posted = (ap_uint<16>) (before[i].st.resp_recvs_posted + 7);
            if (q == 255)  exp.st.resp_recvs_posted = (ap_uint<16>) (before[i].st.resp_recvs_posted - 1);
            expectView(fail, "QP " + std::to_string(q), readView(tb, q), exp);
        }
        return 0;
    }

    // posts while RX consumes: resp_recvs_used (RX) and resp_recvs_posted (host) have one writer each, a post served between
    // the RX read and the RX write is not lost
    int pipePostDuringRx(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        const QpView before = readView(tb, QP_X);
        tb.rx_rsp_check_2_state_table.write(rxStateReq(QP_X, false)); // RX read
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0, 0, 2, 0xCAFEBEEF));
        tb.settle(10);
        rxStateRsp r;
        if (tb.state_table_2_rx_rsp_check.empty()) fail("no RX answer");
        else r = tb.state_table_2_rx_rsp_check.read();
        // RX writes back what it read with one more receive used
        rxStateReq w(QP_X, r);
        w.retryCounter = r.retryCounter;
        w.recvsUsed = r.recvsUsed + 1;
        tb.rx_rsp_check_2_state_table.write(w);
        tb.settle(4);
        QpView exp = before;
        exp.st.resp_recvs_posted = (ap_uint<16>) (before.st.resp_recvs_posted + 2);
        exp.st.resp_recvs_used = (ap_uint<16>) (before.st.resp_recvs_used + 1);
        expectView(fail, "QP X", readView(tb, QP_X), exp);
        expectEvents(fail, tb, {});
        return 0;
    }

    // remote PSN only: requestor PSNs and retries reset, responder state, receives, MSN, MRs and state kept, no event
    int pipeSelectiveRemotePsn(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        std::vector<QpView> before;
        for (uint16_t q : PIPE_QPS) before.push_back(readView(tb, q));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0x777777, 0x111111, 0x22222222, 0xFEEDBEEF));
        tb.settle(20);
        expectEvents(fail, tb, {});
        for (size_t i = 0; i < sizeof(PIPE_QPS) / sizeof(PIPE_QPS[0]); ++i) {
            const uint16_t q = PIPE_QPS[i];
            QpView exp = before[i];
            if (q == QP_X) {
                exp.st.req_next_psn = 0x777777;
                exp.st.req_old_unack = 0x777777;
                exp.st.req_old_valid = 0x777777;
                exp.st.req_retries = 0;
            }
            expectView(fail, "QP " + std::to_string(q), readView(tb, q), exp);
        }
        return 0;
    }

    // r_key update: only the r_key of the MSN table, the MSN / DMA state of the open message is kept
    int pipeRkeyUpdate(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        std::vector<QpView> before;
        for (uint16_t q : PIPE_QPS) before.push_back(readView(tb, q));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0x777777, 0x111111, 0x5EC0FFEE, 0xDEADBEEF));
        tb.settle(20);
        expectEvents(fail, tb, {});
        for (size_t i = 0; i < sizeof(PIPE_QPS) / sizeof(PIPE_QPS[0]); ++i) {
            const uint16_t q = PIPE_QPS[i];
            QpView exp = before[i];
            if (q == QP_X) exp.msn.r_key = 0x5EC0FFEE;
            expectView(fail, "QP " + std::to_string(q), readView(tb, q), exp);
        }
        // the TX view of the MSN table gets the new r_key too
        tb.tx_hdr_ext_2_msn_table.write(QP_X);
        tb.settle(2);
        if (tb.msn_table_2_tx_hdr_ext.empty()) fail("no TX msn answer");
        else {
            const txMsnRsp r = tb.msn_table_2_tx_hdr_ext.read();
            if (r.r_key != 0x5EC0FFEE) fail("TX r_key " + hex(r.r_key.to_uint()));
            if (r.msn != before[2].msn.msn) fail("TX msn " + hex(r.msn.to_uint()));
        }
        return 0;
    }

    // Dynamic MPR: only the bit of that QP changes (r_key[0]), both readers see it, a full setup turns it off
    int pipeDynamicMpr(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        auto readers = [&](uint16_t q, bool exp, const std::string& label) {
            tb.rx_rsp_check_2_state_table.write(rxStateReq(q, false));
            tb.rx_req_fsm_2_state_table.write(reqStateReq(q));
            tb.settle(4);
            if (tb.state_table_2_rx_rsp_check.empty() || tb.state_table_2_rx_req_fsm.empty()) { fail(label + ": no answer"); return; }
            if (tb.state_table_2_rx_rsp_check.read().dynMpr != exp) fail(label + ": wrong bit for the responder");
            if (tb.state_table_2_rx_req_fsm.read().dynMpr != exp)   fail(label + ": wrong bit for the requestor");
        };
        std::vector<QpView> before;
        for (uint16_t q : PIPE_QPS) before.push_back(readView(tb, q));
        for (uint32_t key : {1u, 0xFFFFFFFEu, 0xFFFFFFFFu}) { // on, off, on: only bit 0 counts
            tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0x123456, 0x654321, key, QP_CMD_SET_DYNAMIC_MPR));
            tb.settle(20);
            for (size_t i = 0; i < sizeof(PIPE_QPS) / sizeof(PIPE_QPS[0]); ++i) {
                const uint16_t q = PIPE_QPS[i];
                QpView exp = before[i];
                if (q == QP_X) exp.st.dyn_mpr = key & 1;
                expectView(fail, "QP " + std::to_string(q) + " r_key " + hex(key), readView(tb, q), exp);
                readers(q, q == QP_X && (key & 1), "QP " + std::to_string(q) + " r_key " + hex(key));
            }
        }
        expectEvents(fail, tb, {});
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0x0F0F0F, 0x0E0E0E, 0xBB000007, 0x70000));
        tb.settle(20);
        expectEvents(fail, tb, {qpStateEvent(QP_X, false)});
        readers(QP_X, false, "QP X after a full setup");
        dirtyQp(tb, QP_X);
        return 0;
    }

    // MR commands: each reaches its own table only, the key alone does not register a region
    int pipeMrCommands(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        std::vector<QpView> before;
        for (uint16_t q : PIPE_QPS) before.push_back(readView(tb, q));
        // a setup first: both MRs cleared
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0x0F0F0F, 0x0E0E0E, 0xBB000007, 0x70000));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0, 0, 0x0000C0DE, QP_CMD_MR_SET_KEY));
        tb.settle(20);
        expectEvents(fail, tb, {qpStateEvent(QP_X, false)});
        QpView v = readView(tb, QP_X);
        if (v.mr.valid)         fail("MR valid with the key only");
        if (v.mr.key != 0xC0DE) fail("MR key " + hex(v.mr.key.to_uint()));
        if (v.lmr.valid)        fail("LMR valid after setup + MR key");
        if (v.lmr.key != 0)     fail("LMR key changed by the MR key");

        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0xFFFFFF, 0xFFFFFF, 0xFFFFFFFF, QP_CMD_MR_SET_REGION));
        tb.settle(20);
        QpView exp = readView(tb, QP_X);
        v = exp;
        if (!v.mr.valid || v.mr.base != 0xFFFFFFFFFFFFULL || v.mr.len != 0xFFFFFFFF || v.mr.key != 0xC0DE)
            fail("MR region max: valid " + std::to_string(v.mr.valid) + " base " + v.mr.base.to_string(16) + " len " + v.mr.len.to_string(16));
        if (v.lmr.valid) fail("LMR valid after an MR region");

        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0x000012, 0x345678, 0, QP_CMD_LMR_SET_REGION));
        tb.settle(20);
        exp.lmr.valid = true;
        exp.lmr.base = 0x000012345678ULL;
        exp.lmr.len = 0;
        expectView(fail, "QP X after LMR", readView(tb, QP_X), exp);
        expectEvents(fail, tb, {});
        for (size_t i = 0; i < sizeof(PIPE_QPS) / sizeof(PIPE_QPS[0]); ++i)
            if (PIPE_QPS[i] != QP_X) expectView(fail, "QP " + std::to_string(PIPE_QPS[i]), readView(tb, PIPE_QPS[i]), before[i]);
        dirtyQp(tb, QP_X);
        return 0;
    }

    // a QP in ERROR is set up again: event (X, false), valid again, the other QPs untouched
    int pipeSetupFromError(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        tb.rx_req_fsm_2_state_table.write(reqStateReq(QP_X, 0x600007, 7, true));
        tb.settle(4);
        expectEvents(fail, tb, {qpStateEvent(QP_X, true)});
        QpView v = readView(tb, QP_X);
        if (v.rxValid || v.ctrlValid) fail("QP X valid in ERROR");
        // the receive WQE post and the MR commands on a QP in ERROR change their field and do not leave ERROR
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0, 0, 1, 0xCAFEBEEF));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0x123123, 0, 0, 0xFEEDBEEF));
        tb.settle(20);
        expectEvents(fail, tb, {});
        v = readView(tb, QP_X);
        if (v.rxValid || v.st.state != ERROR) fail("QP X left ERROR without a full setup");

        std::vector<QpView> before;
        for (uint16_t q : PIPE_QPS) before.push_back(readView(tb, q));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, QP_X, 0x0A0B0C, 0x0D0E0F, 0x77, 0x70000));
        tb.settle(20);
        expectEvents(fail, tb, {qpStateEvent(QP_X, false)});
        for (size_t i = 0; i < sizeof(PIPE_QPS) / sizeof(PIPE_QPS[0]); ++i) {
            const uint16_t q = PIPE_QPS[i];
            const QpView got = readView(tb, q);
            if (q == QP_X) expectView(fail, "QP X", got, expectedAfterSetup(before[i], got, 0x0A0B0C, 0x0D0E0F, 0x77));
            else           expectView(fail, "QP " + std::to_string(q), got, before[i]);
        }
        dirtyQp(tb, QP_X);
        return 0;
    }

    // every QP set up and dirtied with its own values: no two QPs share storage in any table (and the cases with qpn >= MAX_QPS
    // below can see a stray write wherever it lands)
    int pipeAllQps(QpConfigTestBench& tb, const std::function<void(const std::string&)>& fail)
    {
        const std::vector<uint16_t> done(PIPE_QPS, PIPE_QPS + sizeof(PIPE_QPS) / sizeof(PIPE_QPS[0]));
        std::vector<qpStateEvent> exp;
        for (int q = 0; q < MAX_QPS; ++q) {
            if (std::find(done.begin(), done.end(), q) == done.end()) {
                tb.s_axis_qp_interface.write(qpContext(READY_RECV, q, setupRpsn(q), setupLpsn(q), 0xAA000000 + q, 0x70000 + q));
                exp.push_back(qpStateEvent(q, false));
                tb.settle(4);
            }
            dirtyQp(tb, q);
        }
        expectEvents(fail, tb, exp);
        int wrong = 0;
        for (int q = 0; q < MAX_QPS; ++q) {
            const QpView v = readView(tb, q);
            const bool ok = v.answered && v.rxValid &&
                            v.st.resp_epsn == 0x300000 + q && v.st.req_old_unack == 0x600000 + q && v.st.req_next_psn == 0x700000 + q &&
                            v.st.resp_recvs_used == 0x50 + q && v.msn.msn == 0x800000 + q && v.msn.dma_length == 0x9000 + q &&
                            v.mr.valid && v.mr.key == 0xC0DE0000 + q && v.mr.len == 0x10000 + q &&
                            v.lmr.valid && v.lmr.len == 0x20000 + q &&
                            v.lmr.base == ((ap_uint<48>) (0x00EF00 + q) << 24 | (0x001200 + q));
            if (!ok && wrong++ < 4) fail("QP " + std::to_string(q) + " does not hold its own values");
        }
        if (wrong) fail(std::to_string(wrong) + " QP(s) do not hold their own values");
        return 0;
    }

    const PipelineTestCase pipelineTestCases[] = {
        {.name = "QPCFG 01 setup and dirty QPs 0, 5, 7, 254, 255", .run = pipeSetupAll},
        {.name = "QPCFG 02 full setup of X resets only X",         .run = pipeSetupResetsOnlyX},
        {.name = "QPCFG 03 setup QP255 / QP0 boundaries",          .run = pipeSetupBoundaries},
        {.name = "QPCFG 04 posts back to back",                    .run = pipePostsBackToBack},
        {.name = "QPCFG 05 post between RX read and RX write",     .run = pipePostDuringRx},
        {.name = "QPCFG 06 remote psn only",                       .run = pipeSelectiveRemotePsn},
        {.name = "QPCFG 07 r_key update keeps MSN",                .run = pipeRkeyUpdate},
        {.name = "QPCFG 08 MR commands reach one table each",      .run = pipeMrCommands},
        {.name = "QPCFG 09 setup from ERROR",                      .run = pipeSetupFromError},
        {.name = "QPCFG 10 every QP holds its own values",         .run = pipeAllQps},
        {.name = "QPCFG 10b Dynamic MPR",                          .run = pipeDynamicMpr},
    };

    // qpn >= MAX_QPS from the host: no valid QP may change in any table, and no state event (run in a child process)
    struct InvalidQpnTestCase
    {
        const char* name;
        uint32_t    qpn;   // 24 bits, like qpContext.qp_num
        uint16_t    alias; // the QP the low bits select
        uint32_t    r_key;
        uint64_t    vaddr;
    };

    const InvalidQpnTestCase invalidQpnTestCases[] = {
        {.name = "QPCFG 11 qpn 0x105 remote psn",         .qpn = 0x105,    .alias = 5,   .r_key = 3,          .vaddr = 0xFEEDBEEF},
        {.name = "QPCFG 12 qpn 0x105 post",               .qpn = 0x105,    .alias = 5,   .r_key = 3,          .vaddr = 0xCAFEBEEF},
        {.name = "QPCFG 13 qpn 0x105 full setup",         .qpn = 0x105,    .alias = 5,   .r_key = 0x12345678, .vaddr = 0x70000},
        {.name = "QPCFG 14 qpn 0x105 r_key update",       .qpn = 0x105,    .alias = 5,   .r_key = 0x12345678, .vaddr = 0xDEADBEEF},
        {.name = "QPCFG 15 qpn 0x105 MR key",             .qpn = 0x105,    .alias = 5,   .r_key = 0x12345678, .vaddr = QP_CMD_MR_SET_KEY},
        {.name = "QPCFG 16 qpn 0x105 MR region",          .qpn = 0x105,    .alias = 5,   .r_key = 0x1000,     .vaddr = QP_CMD_MR_SET_REGION},
        {.name = "QPCFG 17 qpn 0x105 LMR region",         .qpn = 0x105,    .alias = 5,   .r_key = 0x1000,     .vaddr = QP_CMD_LMR_SET_REGION},
        {.name = "QPCFG 18 qpn 0x100 full setup (QP0)",   .qpn = 0x100,    .alias = 0,   .r_key = 0x12345678, .vaddr = 0x70000},
        {.name = "QPCFG 19 qpn 0xFFFF full setup",        .qpn = 0xFFFF,   .alias = 255, .r_key = 0x12345678, .vaddr = 0x70000},
        {.name = "QPCFG 20 qpn 0x010005 full setup",      .qpn = 0x010005, .alias = 5,   .r_key = 0x12345678, .vaddr = 0x70000},
        {.name = "QPCFG 21 qpn 0x010005 post",            .qpn = 0x010005, .alias = 5,   .r_key = 3,          .vaddr = 0xCAFEBEEF},
        {.name = "QPCFG 22 qpn 0x010005 MR region",       .qpn = 0x010005, .alias = 5,   .r_key = 0x1000,     .vaddr = QP_CMD_MR_SET_REGION},
    };

    int runInvalidQpnCase(QpConfigTestBench& tb, const InvalidQpnTestCase& tc)
    {
        bool ok = true;
        std::function<void(const std::string&)> fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            ok = false;
        };
        std::cout << "\n" << tc.name << "\n" << std::endl;
        // every QP of every table: in C-sim an out-of-bounds write lands wherever the memory after the array is
        std::vector<QpView> before;
        for (int q = 0; q < MAX_QPS; ++q) before.push_back(readView(tb, q));
        tb.s_axis_qp_interface.write(qpContext(READY_RECV, tc.qpn, 0x0ABCDE, 0x012345, tc.r_key, tc.vaddr));
        tb.settle(20);
        // DUT BUG?: msn_table / mr_table index with an unchecked qpn (C-sim: out of bounds, hardware: aliases QP qpn % 256),
        // qp_ctrl cuts a 24-bit qp_num to 16 bits (0x010005 is QP 5)
        expectEvents(fail, tb, {});
        int changed = 0;
        for (int q = 0; q < MAX_QPS; ++q) {
            const QpView got = readView(tb, q);
            bool same = true;
            std::function<void(const std::string&)> diff = [&](const std::string& msg) {
                same = false;
                if (changed < 4) fail(msg); // the first QPs that changed in full, then only how many
            };
            expectView(diff, "QP " + std::to_string(q), got, before[q]);
            changed += !same;
        }
        if (changed > 0) fail(std::to_string(changed) + " QP(s) changed, alias of the request: QP " + std::to_string(tc.alias));
        expectQuiet(fail, tb);
        return ok ? 0 : 1;
    }
}

int runQpCtrlTest()
{
    QpiTestBench tb;
    int failures = 0;

    for (const QpiTestCase& tc : qpiTestCases) failures += runQpiRow(tb, tc);
    failures += runQpiBackToBack(tb);

    // qpn >= MAX_QPS: no write may target a valid QP
    failures += runQpiInvalidQpn(tb, "QP CTRL 38 qpn 0x105 setup",           0x105,    0x70000);
    failures += runQpiInvalidQpn(tb, "QP CTRL 39 qpn 0x105 post",            0x105,    0xCAFEBEEF);
    failures += runQpiInvalidQpn(tb, "QP CTRL 40 qpn 0xFFFF MR region",      0xFFFF,   QP_CMD_MR_SET_REGION);
    failures += runQpiInvalidQpn(tb, "QP CTRL 41 qpn 0x010005 setup",        0x010005, 0x70000);
    failures += runQpiInvalidQpn(tb, "QP CTRL 42 qpn 0x010005 r_key update", 0x010005, 0xDEADBEEF);

    // after all of it the FSM still serves a plain command
    failures += runQpiRow(tb, qpiTestCases[0]);
    return failures;
}

int runQpConfigPipelineTest()
{
    QpConfigTestBench tb;
    int failures = 0;

    for (const PipelineTestCase& tc : pipelineTestCases) {
        std::cout << "\n" << tc.name << "\n" << std::endl;
        bool ok = true;
        std::function<void(const std::string&)> fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            ok = false;
        };
        tc.run(tb, fail);
        expectQuiet(fail, tb);
        failures += !ok;
    }

    for (const InvalidQpnTestCase& tc : invalidQpnTestCases)
        failures += runInChild(tc.name, [&]() { return runInvalidQpnCase(tb, tc); });

    return failures;
}
