#include <algorithm>
#include <cstdint>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "mrc_transport_protocol/state/mr_table.hpp"

// mr_table, what dut_mr_table.cpp does not cover:
// - KIND 0 (remote Writes target) and KIND 1 (local source buffer) keep separate state for the same INSTID, both ways
// - MR_CLEAR: valid and key cleared, idempotent, also on a QP never registered
// - MR_SET_KEY alone: valid stays false; after a region: valid, base and len kept
// - MR_SET_REGION: valid, base (48 bits), len (32 bits, 0 and 0xFFFFFFFF), key kept; overwrite
// - a lookup goes before an update pending in the same call, the update is not lost; lookups queued back to back delay
//   the updates (strict priority); updates are applied in order; an unknown op (3) changes nothing
// - isolation across QPs 0, 1, 254, 255; qpn >= MAX_QPS (updates must not change any valid QP, lookups are answered)

namespace
{
    #define MR_TABLE_EXT_INSTID 33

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

    typedef std::function<void(const std::string&)> FailFn;

    struct MrTableExtTestBench
    {
        // [0]: KIND 0, [1]: KIND 1
        hls::stream<ap_uint<16> > requester_2_mr_table[2];
        hls::stream<mrEntry>      mr_table_2_requester[2];
        hls::stream<ifMrReq>      qp_ctrl_2_mr_table[2];

        void tickOneCycle()
        {
            mr_table<MR_TABLE_EXT_INSTID, 0>(requester_2_mr_table[0], mr_table_2_requester[0], qp_ctrl_2_mr_table[0]);
            mr_table<MR_TABLE_EXT_INSTID, 1>(requester_2_mr_table[1], mr_table_2_requester[1], qp_ctrl_2_mr_table[1]);
        }

        void update(int kind, const ifMrReq& r)
        {
            qp_ctrl_2_mr_table[kind].write(r);
            tickOneCycle();
        }

        bool answered;
        mrEntry lookup(int kind, uint16_t qpn)
        {
            requester_2_mr_table[kind].write(qpn);
            tickOneCycle();
            answered = mr_table_2_requester[kind].size() == 1;
            return mr_table_2_requester[kind].empty() ? mrEntry() : mr_table_2_requester[kind].read();
        }
    };

    void expectMr(const FailFn& fail, const std::string& label, const mrEntry& got, const mrEntry& exp)
    {
        if (got.valid != exp.valid) fail(label + " valid " + std::to_string(got.valid) + " != " + std::to_string(exp.valid));
        if (got.key != exp.key)     fail(label + " key " + got.key.to_string(16) + " != " + exp.key.to_string(16));
        if (exp.valid && got.base != exp.base) fail(label + " base " + got.base.to_string(16) + " != " + exp.base.to_string(16));
        if (exp.valid && got.len != exp.len)   fail(label + " len " + got.len.to_string(16) + " != " + exp.len.to_string(16));
    }

    mrEntry mr(bool valid, uint32_t key, uint64_t base, uint32_t len)
    {
        mrEntry e;
        e.valid = valid;
        e.key = key;
        e.base = base;
        e.len = len;
        return e;
    }

    void expectLookup(const FailFn& fail, MrTableExtTestBench& tb, int kind, uint16_t qpn, const mrEntry& exp, const std::string& label = "")
    {
        const mrEntry got = tb.lookup(kind, qpn);
        const std::string l = (label.empty() ? "" : label + ": ") + "KIND " + std::to_string(kind) + " QP " + std::to_string(qpn);
        if (!tb.answered) fail(l + " lookup not answered once");
        expectMr(fail, l, got, exp);
    }

    const mrEntry NONE = mr(false, 0, 0, 0);


    void caseUnregistered(MrTableExtTestBench& tb, const FailFn& fail)
    {
        for (int kind = 0; kind < 2; ++kind)
            for (uint16_t q : {(uint16_t) 0, (uint16_t) 100, (uint16_t) 255}) expectLookup(fail, tb, kind, q, NONE);
    }

    void caseKeyOnly(MrTableExtTestBench& tb, const FailFn& fail)
    {
        tb.update(0, ifMrReq(10, MR_SET_KEY, 0xFFFFFFFFFFFFULL, 0xFFFFFFFF)); // base of a key request is not a region
        expectLookup(fail, tb, 0, 10, mr(false, 0xFFFFFFFF, 0, 0), "key max");
        tb.update(0, ifMrReq(10, MR_SET_KEY, 0, 0));
        expectLookup(fail, tb, 0, 10, mr(false, 0, 0, 0), "key 0");
        tb.update(0, ifMrReq(10, MR_SET_KEY, 0, 0x12345678));
        expectLookup(fail, tb, 0, 10, mr(false, 0x12345678, 0, 0), "key");
    }

    void caseRegionMaxZero(MrTableExtTestBench& tb, const FailFn& fail)
    {
        tb.update(0, ifMrReq(10, MR_SET_REGION, 0xFFFFFFFFFFFFULL, 0xFFFFFFFF));
        expectLookup(fail, tb, 0, 10, mr(true, 0x12345678, 0xFFFFFFFFFFFFULL, 0xFFFFFFFF), "max");
        tb.update(0, ifMrReq(10, MR_SET_REGION, 0, 0)); // a zero-length region is still a registered region
        expectLookup(fail, tb, 0, 10, mr(true, 0x12345678, 0, 0), "zero");
        tb.update(0, ifMrReq(10, MR_SET_REGION, 0x800000000001ULL, 0x80000000));
        expectLookup(fail, tb, 0, 10, mr(true, 0x12345678, 0x800000000001ULL, 0x80000000), "top bits");
        tb.update(0, ifMrReq(10, MR_SET_KEY, 0, 0xCAFED00D)); // a new key keeps the region
        expectLookup(fail, tb, 0, 10, mr(true, 0xCAFED00D, 0x800000000001ULL, 0x80000000), "key after region");
    }

    void caseClear(MrTableExtTestBench& tb, const FailFn& fail)
    {
        tb.update(0, ifMrReq(10, MR_CLEAR, 0xFFFFFFFFFFFFULL, 0xFFFFFFFF)); // base / value of a clear are ignored
        expectLookup(fail, tb, 0, 10, NONE, "clear");
        tb.update(0, ifMrReq(10, MR_CLEAR));
        expectLookup(fail, tb, 0, 10, NONE, "clear again");
        tb.update(0, ifMrReq(11, MR_CLEAR));
        expectLookup(fail, tb, 0, 11, NONE, "clear never registered");
        // a region set after a clear is valid again with the key it is given afterwards
        tb.update(0, ifMrReq(10, MR_SET_REGION, 0x1000, 0x2000));
        tb.update(0, ifMrReq(10, MR_SET_KEY, 0, 0xAB));
        expectLookup(fail, tb, 0, 10, mr(true, 0xAB, 0x1000, 0x2000), "region after clear");
    }

    void caseKindsSeparate(MrTableExtTestBench& tb, const FailFn& fail)
    {
        // QP 12: only KIND 1
        tb.update(1, ifMrReq(12, MR_SET_KEY, 0, 0x11111111));
        tb.update(1, ifMrReq(12, MR_SET_REGION, 0x123456789ABCULL, 0x4000));
        expectLookup(fail, tb, 1, 12, mr(true, 0x11111111, 0x123456789ABCULL, 0x4000));
        expectLookup(fail, tb, 0, 12, NONE);
        // QP 10: KIND 0 registered above, KIND 1 still empty; clearing KIND 0 does not touch KIND 1 and vice versa
        expectLookup(fail, tb, 1, 10, NONE);
        tb.update(0, ifMrReq(12, MR_SET_REGION, 0x5000, 0x10));
        tb.update(0, ifMrReq(12, MR_CLEAR));
        expectLookup(fail, tb, 1, 12, mr(true, 0x11111111, 0x123456789ABCULL, 0x4000), "after KIND 0 clear");
        tb.update(1, ifMrReq(10, MR_CLEAR));
        expectLookup(fail, tb, 0, 10, mr(true, 0xAB, 0x1000, 0x2000), "after KIND 1 clear");
        // both kinds updated in the same call
        tb.qp_ctrl_2_mr_table[0].write(ifMrReq(13, MR_SET_REGION, 0xA, 0xB));
        tb.qp_ctrl_2_mr_table[1].write(ifMrReq(13, MR_SET_REGION, 0xC, 0xD));
        tb.tickOneCycle();
        expectLookup(fail, tb, 0, 13, mr(true, 0, 0xA, 0xB));
        expectLookup(fail, tb, 1, 13, mr(true, 0, 0xC, 0xD));
    }

    // lookup and update pending together: the lookup is served first with the old entry, the update in the next call
    void caseLookupBeforeUpdate(MrTableExtTestBench& tb, const FailFn& fail)
    {
        tb.requester_2_mr_table[0].write(13);
        tb.qp_ctrl_2_mr_table[0].write(ifMrReq(13, MR_SET_REGION, 0xFEDCBA987654ULL, 0x100));
        tb.tickOneCycle();
        if (tb.mr_table_2_requester[0].size() != 1) fail("call 1: lookup not answered");
        else expectMr(fail, "call 1 lookup (old)", tb.mr_table_2_requester[0].read(), mr(true, 0, 0xA, 0xB));
        if (tb.qp_ctrl_2_mr_table[0].size() != 1) fail("call 1: update served together with the lookup");
        tb.tickOneCycle();
        if (!tb.qp_ctrl_2_mr_table[0].empty()) fail("call 2: update not served");
        expectLookup(fail, tb, 0, 13, mr(true, 0, 0xFEDCBA987654ULL, 0x100), "after update");
    }

    // lookups back to back delay the update (strict priority); updates queued are applied in order, nothing lost
    void caseQueues(MrTableExtTestBench& tb, const FailFn& fail)
    {
        tb.qp_ctrl_2_mr_table[0].write(ifMrReq(14, MR_SET_KEY, 0, 0x1));
        tb.qp_ctrl_2_mr_table[0].write(ifMrReq(14, MR_SET_REGION, 0x2000, 0x30));
        tb.qp_ctrl_2_mr_table[0].write(ifMrReq(14, MR_CLEAR));
        tb.qp_ctrl_2_mr_table[0].write(ifMrReq(14, MR_SET_KEY, 0, 0x2));
        for (int i = 0; i < 3; ++i) tb.requester_2_mr_table[0].write(14);
        for (int i = 0; i < 3; ++i) {
            tb.tickOneCycle();
            if (tb.mr_table_2_requester[0].size() != 1) fail("lookup call " + std::to_string(i) + ": not one answer");
            else expectMr(fail, "lookup call " + std::to_string(i), tb.mr_table_2_requester[0].read(), NONE);
            if (tb.qp_ctrl_2_mr_table[0].size() != 4) fail("lookup call " + std::to_string(i) + ": an update served before the lookups");
        }
        tb.tickOneCycle();
        expectLookup(fail, tb, 0, 14, mr(false, 0x1, 0, 0), "after SET_KEY");
        tb.tickOneCycle();
        expectLookup(fail, tb, 0, 14, mr(true, 0x1, 0x2000, 0x30), "after SET_REGION");
        tb.tickOneCycle();
        tb.tickOneCycle();
        expectLookup(fail, tb, 0, 14, mr(false, 0x2, 0, 0), "after CLEAR + SET_KEY");
    }

    // op 3 is not an operation: nothing changes (and no answer)
    void caseUnknownOp(MrTableExtTestBench& tb, const FailFn& fail)
    {
        ifMrReq r(13, MR_CLEAR, 0x1111, 0x2222);
        r.op = 3;
        tb.update(0, r);
        expectLookup(fail, tb, 0, 13, mr(true, 0, 0xFEDCBA987654ULL, 0x100), "op 3");
    }

    // every QP its own entry: the first and last two QPs, both kinds
    void caseIsolation(MrTableExtTestBench& tb, const FailFn& fail)
    {
        const uint16_t qps[] = {0, 1, 254, 255};
        for (int kind = 0; kind < 2; ++kind)
            for (uint16_t q : qps) {
                tb.update(kind, ifMrReq(q, MR_SET_KEY, 0, 0xA0000000 + kind * 0x1000 + q));
                tb.update(kind, ifMrReq(q, MR_SET_REGION, 0x100000000000ULL * (kind + 1) + q, 0x100 * (q + 1)));
            }
        for (int kind = 0; kind < 2; ++kind)
            for (uint16_t q : qps)
                expectLookup(fail, tb, kind, q, mr(true, 0xA0000000 + kind * 0x1000 + q, 0x100000000000ULL * (kind + 1) + q, 0x100 * (q + 1)));
        tb.update(0, ifMrReq(255, MR_CLEAR));
        tb.update(1, ifMrReq(0, MR_CLEAR));
        expectLookup(fail, tb, 0, 255, NONE);
        expectLookup(fail, tb, 0, 0, mr(true, 0xA0000000, 0x100000000000ULL, 0x100));
        expectLookup(fail, tb, 0, 254, mr(true, 0xA0000000 + 254, 0x100000000000ULL + 254, 0x100 * 255));
        expectLookup(fail, tb, 1, 0, NONE);
        expectLookup(fail, tb, 1, 255, mr(true, 0xA0001000 + 255, 0x200000000000ULL + 255, 0x100 * 256));
        expectLookup(fail, tb, 1, 1, mr(true, 0xA0001000 + 1, 0x200000000000ULL + 1, 0x100 * 2));
    }

    struct MrTableExtTestCase
    {
        const char* name;
        void (*run)(MrTableExtTestBench& tb, const FailFn& fail);
    };

    const MrTableExtTestCase mrTableExtTestCases[] = {
        {.name = "MRX 01 unregistered, both kinds",           .run = caseUnregistered},
        {.name = "MRX 02 key alone does not enable",          .run = caseKeyOnly},
        {.name = "MRX 03 region max / zero / top bits",       .run = caseRegionMaxZero},
        {.name = "MRX 04 clear",                              .run = caseClear},
        {.name = "MRX 05 KIND 0 and KIND 1 separate",         .run = caseKindsSeparate},
        {.name = "MRX 06 lookup before update, same call",    .run = caseLookupBeforeUpdate},
        {.name = "MRX 07 queued lookups and updates",         .run = caseQueues},
        {.name = "MRX 08 unknown op",                         .run = caseUnknownOp},
        {.name = "MRX 09 isolation QP 0, 1, 254, 255",        .run = caseIsolation},
    };

    // qpn >= MAX_QPS (run in a child process: C-sim indexes out of bounds). Every QP of both kinds is registered with its
    // own values first, then: an update for 0x105 / 0x100 / 0xFFFF must change no QP; a lookup must be answered once
    struct MrInvalidTestCase
    {
        const char* name;
        int         kind;
        uint16_t    qpn;
        bool        lookup; // false: an update (each op)
    };

    const MrInvalidTestCase mrInvalidTestCases[] = {
        {.name = "MRX 10 KIND 0 update qpn 0x105",  .kind = 0, .qpn = 0x105,  .lookup = false},
        {.name = "MRX 11 KIND 1 update qpn 0x105",  .kind = 1, .qpn = 0x105,  .lookup = false},
        {.name = "MRX 12 KIND 0 update qpn 0x100",  .kind = 0, .qpn = 0x100,  .lookup = false},
        {.name = "MRX 13 KIND 1 update qpn 0xFFFF", .kind = 1, .qpn = 0xFFFF, .lookup = false},
        {.name = "MRX 14 KIND 0 lookup qpn 0x105",  .kind = 0, .qpn = 0x105,  .lookup = true},
        {.name = "MRX 15 KIND 1 lookup qpn 0xFFFF", .kind = 1, .qpn = 0xFFFF, .lookup = true},
    };

    mrEntry ownEntry(int kind, int q) { return mr(true, 0xB0000000 + kind * 0x10000 + q, 0x300000000000ULL * (kind + 1) + q, 0x1000 + q); }

    int runMrInvalid(MrTableExtTestBench& tb, const MrInvalidTestCase& tc)
    {
        bool ok = true;
        FailFn fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            ok = false;
        };
        std::cout << "\n" << tc.name << "\n" << std::endl;
        if (tc.lookup) {
            tb.requester_2_mr_table[tc.kind].write(tc.qpn);
            tb.tickOneCycle();
            // DUT BUG?: the lookup indexes mr_table with an unchecked qpn (state_table reads use qpn % MAX_QPS)
            if (tb.mr_table_2_requester[tc.kind].size() != 1) fail("lookup not answered once");
        } else {
            // DUT BUG?: the update indexes mr_table with an unchecked qpn (C-sim: out of bounds, hardware: QP qpn % 256)
            tb.update(tc.kind, ifMrReq(tc.qpn, MR_SET_KEY, 0, 0xDEAD0000));
            tb.update(tc.kind, ifMrReq(tc.qpn, MR_SET_REGION, 0xDEADDEADDEADULL, 0xDEAD));
            tb.update(tc.kind, ifMrReq(tc.qpn, MR_CLEAR));
            int changed = 0;
            for (int kind = 0; kind < 2; ++kind)
                for (int q = 0; q < MAX_QPS; ++q) {
                    bool same = true;
                    FailFn diff = [&](const std::string& msg) { same = false; if (changed < 4) fail(msg); };
                    const mrEntry got = tb.lookup(kind, q);
                    if (!tb.answered) diff("KIND " + std::to_string(kind) + " QP " + std::to_string(q) + " lookup not answered");
                    expectMr(diff, "KIND " + std::to_string(kind) + " QP " + std::to_string(q), got, ownEntry(kind, q));
                    changed += !same;
                }
            if (changed) fail(std::to_string(changed) + " QP(s) changed");
        }
        for (int k = 0; k < 2; ++k) {
            while (!tb.mr_table_2_requester[k].empty()) tb.mr_table_2_requester[k].read();
            if (!tb.requester_2_mr_table[k].empty() || !tb.qp_ctrl_2_mr_table[k].empty()) fail("requests left");
        }
        return ok ? 0 : 1;
    }
}

int runMrTableExtTest()
{
    MrTableExtTestBench tb;
    int failures = 0;
    for (const MrTableExtTestCase& tc : mrTableExtTestCases) {
        std::cout << "\n" << tc.name << "\n" << std::endl;
        bool ok = true;
        FailFn fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            ok = false;
        };
        tc.run(tb, fail);
        tb.tickOneCycle();
        for (int k = 0; k < 2; ++k) {
            if (!tb.mr_table_2_requester[k].empty()) fail("stray answer on KIND " + std::to_string(k));
            if (!tb.requester_2_mr_table[k].empty() || !tb.qp_ctrl_2_mr_table[k].empty()) fail("requests left on KIND " + std::to_string(k));
            while (!tb.mr_table_2_requester[k].empty()) tb.mr_table_2_requester[k].read();
            while (!tb.requester_2_mr_table[k].empty()) tb.requester_2_mr_table[k].read();
            while (!tb.qp_ctrl_2_mr_table[k].empty()) tb.qp_ctrl_2_mr_table[k].read();
        }
        failures += !ok;
    }

    // every QP of both kinds with its own values, then the cases with qpn >= MAX_QPS
    for (int kind = 0; kind < 2; ++kind)
        for (int q = 0; q < MAX_QPS; ++q) {
            const mrEntry e = ownEntry(kind, q);
            tb.update(kind, ifMrReq(q, MR_SET_KEY, 0, e.key));
            tb.update(kind, ifMrReq(q, MR_SET_REGION, e.base, e.len));
        }
    for (const MrInvalidTestCase& tc : mrInvalidTestCases)
        failures += runInChild(tc.name, [&]() { return runMrInvalid(tb, tc); });
    return failures;
}
