#include <cstdint>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "mrc_transport_protocol/state/imm_table.hpp"

// more imm_table cases, on top of src/unit/rx/dut_imm_table.cpp (same rules, see there). Here several requests are queued at
// once, as rx_rsp_fsm writes them back to back:
// 1. requests are served in order, none is lost, and a request is read only after every completion of the previous one
//    is out (the store of a request must not overwrite a slot that an earlier request still has to emit)
// 2. one completion per call, last = 1 only on the final completion of each request, nodata = noData of the request
//    that released it (not of the request before or after)
// 3. ring of MRC_MAX_WIMM = 32 slots per QP: slot = RQMSN % 32, a request can release all 32 (rx_rsp_check accepts
//    RQMSN head .. head + 31), RQMSN and head are 16-bit and wrap
// 4. an access with qpn >= MAX_QPS must not change any valid QP's ring (in hardware the index truncates: 0x105 -> QP 5)

namespace
{
    #define IMM_TABLE_EXT_INSTID 21 // own static table

    struct ImmReqIn
    {
        uint16_t qpn;
        bool hasImmDt;
        uint16_t rqmsn;
        uint32_t immDt;
        uint16_t head;
        uint8_t immInc;
        bool noData;
        int at; // call in which the request is written (0 = before the first call)
    };

    ImmReqIn store(uint16_t qpn, uint16_t rqmsn, uint32_t imm, int at = 0)
        { return {qpn, true, rqmsn, imm, 0, 0, false, at}; }
    ImmReqIn release(uint16_t qpn, uint16_t head, uint8_t n, bool noData = false, int at = 0)
        { return {qpn, false, 0, 0, head, n, noData, at}; }
    ImmReqIn storeRelease(uint16_t qpn, uint16_t rqmsn, uint32_t imm, uint16_t head, uint8_t n, bool noData = false, int at = 0)
        { return {qpn, true, rqmsn, imm, head, n, noData, at}; }

    struct ExpImm { uint16_t qpn; uint32_t imm; bool last; bool nodata; };

    struct ImmTableExtTestCase
    {
        std::string name;
        std::vector<ImmReqIn> reqs;
        std::vector<ExpImm> exp; // every completion, in order
    };

    struct ImmTableExtTestBench
    {
        hls::stream<rxImmReq> rx_rsp_fsm_2_imm_table;
        hls::stream<immMeta>  m_axis_rx_imm_meta;

        void tickOneCycle()
        {
            imm_table<IMM_TABLE_EXT_INSTID>(rx_rsp_fsm_2_imm_table, m_axis_rx_imm_meta);
        }
    };

    bool runAndCheck(ImmTableExtTestBench& tb, const ImmTableExtTestCase& tc)
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            returnValue = false;
        };
        auto expect = [&](const std::string& field, const ap_uint<32>& got, const ap_uint<32>& exp) {
            if (got != exp) fail(field + " " + got.to_string(16) + " != " + exp.to_string(16));
        };

        int lastAt = 0, total = 0;
        std::vector<int> prefix(1, 0); // prefix[k] = completions of requests 0 .. k-1
        for (const ImmReqIn& r : tc.reqs) {
            lastAt = std::max(lastAt, r.at);
            total += r.immInc;
            prefix.push_back(total);
        }

        std::vector<immMeta> out;
        size_t pushed = 0, consumed = 0;
        const int cycles = lastAt + (int) tc.reqs.size() + total + 6;
        for (int c = 0; c < cycles; ++c) {
            for (const ImmReqIn& r : tc.reqs)
                if (r.at == c) {
                    tb.rx_rsp_fsm_2_imm_table.write(rxImmReq(r.qpn, r.hasImmDt, r.rqmsn, r.immDt, r.head, r.immInc, r.noData));
                    pushed++;
                }
            const size_t emittedBefore = out.size();
            tb.tickOneCycle();
            while (!tb.m_axis_rx_imm_meta.empty()) out.push_back(tb.m_axis_rx_imm_meta.read());
            const size_t nowConsumed = pushed - tb.rx_rsp_fsm_2_imm_table.size();

            if (out.size() > emittedBefore + 1)
                fail("call " + std::to_string(c) + ": " + std::to_string(out.size() - emittedBefore) + " completions in one call");
            if (nowConsumed > consumed + 1)
                fail("call " + std::to_string(c) + ": " + std::to_string(nowConsumed - consumed) + " requests read in one call");
            // request k is read only once the completions of requests 0 .. k-1 are all out
            if (nowConsumed > consumed && (int) emittedBefore < prefix[nowConsumed - 1])
                fail("call " + std::to_string(c) + ": request " + std::to_string(nowConsumed - 1) + " read while " +
                     std::to_string(prefix[nowConsumed - 1] - (int) emittedBefore) + " completion(s) of earlier requests were pending");
            // no completion for a request that has not been read
            if ((int) out.size() > prefix[nowConsumed])
                fail("call " + std::to_string(c) + ": completion before its request was read");
            consumed = nowConsumed;
        }

        if (!tb.rx_rsp_fsm_2_imm_table.empty()) fail(std::to_string(tb.rx_rsp_fsm_2_imm_table.size()) + " request(s) not consumed");
        expect("completion count", out.size(), tc.exp.size());
        for (size_t k = 0; k < out.size() && k < tc.exp.size(); ++k) {
            const std::string i = "completion " + std::to_string(k) + " ";
            expect(i + "qpn",    out[k].qpn,    tc.exp[k].qpn);
            expect(i + "ImmDt",  out[k].imm,    tc.exp[k].imm);
            expect(i + "last",   out[k].last,   tc.exp[k].last);
            expect(i + "nodata", out[k].nodata, tc.exp[k].nodata);
        }
        return returnValue;
    }

    template <typename F>
    bool runInChild(const std::string& name, F body)
    {
        std::cout.flush();
        std::cerr.flush();
        fflush(nullptr);
        const pid_t pid = fork();
        if (pid < 0) {
            std::cerr << "[FAIL " << name << "] fork failed" << std::endl;
            return false;
        }
        if (pid == 0) {
            const bool ok = body();
            std::cout.flush();
            std::cerr.flush();
            _exit(ok ? 0 : 1);
        }
        int status = 0;
        waitpid(pid, &status, 0);
        const bool ok = WIFEXITED(status) && WEXITSTATUS(status) == 0;
        if (!ok)
            std::cerr << "[FAIL " << name << "] child " << (WIFEXITED(status) ? "exited with " + std::to_string(WEXITSTATUS(status))
                                                                              : "killed by signal " + std::to_string(WTERMSIG(status)))
                      << " (qpn >= MAX_QPS: out-of-bounds table access, see the sanitizer report above if any)" << std::endl;
        return ok;
    }

    uint32_t immOf(uint16_t qpn, uint16_t rqmsn, uint32_t tag = 0) { return (tag << 28) | ((uint32_t) (qpn & 0xFFF) << 16) | rqmsn; }

    std::vector<ImmTableExtTestCase> buildCases()
    {
        std::vector<ImmTableExtTestCase> cases;

        // 1. one request releases all 32 slots: 31 held WriteIMMs (arrived in reverse order) and the one that closes the hole
        {
            ImmTableExtTestCase tc{"EXT 01 immInc 32, all slots", {}, {}};
            for (int r = 31; r >= 1; --r) tc.reqs.push_back(store(12, r, immOf(12, r)));
            tc.reqs.push_back(storeRelease(12, 0, immOf(12, 0), 0, 32));
            for (int r = 0; r < 32; ++r) tc.exp.push_back({12, immOf(12, r), r == 31, false});
            cases.push_back(tc);
        }
        // 2. requests queued behind a 32-completion burst store into slots the burst still has to emit:
        //    RQMSN 95 is slot 31 (the burst's last completion, RQMSN 63) and RQMSN 64 is slot 0. Valid in the protocol: once
        //    the burst packet is accepted the head is 64, so 64 .. 95 are in the window
        {
            ImmTableExtTestCase tc{"EXT 02 store into a slot still to be emitted", {}, {}};
            for (int r = 33; r <= 63; ++r) tc.reqs.push_back(store(12, r, immOf(12, r)));
            tc.reqs.push_back(storeRelease(12, 32, immOf(12, 32), 32, 32));      // burst: slots 0 .. 31
            tc.reqs.push_back(store(12, 95, immOf(12, 95, 0xB)));               // slot 31
            tc.reqs.push_back(storeRelease(12, 64, immOf(12, 64, 0xB), 64, 1)); // slot 0, released at once
            for (int r = 65; r <= 94; ++r) tc.reqs.push_back(store(12, r, immOf(12, r, 0xB)));
            tc.reqs.push_back(release(12, 65, 31));                              // 65 .. 95
            for (int r = 32; r <= 63; ++r) tc.exp.push_back({12, immOf(12, r), r == 63, false});
            tc.exp.push_back({12, immOf(12, 64, 0xB), true, false});
            for (int r = 65; r <= 95; ++r) tc.exp.push_back({12, immOf(12, r, 0xB), r == 95, false});
            cases.push_back(tc);
        }
        // 3. 16-bit RQMSN / head wrap inside a 32-completion burst: 0xFFF0 .. 0xFFFF, 0x0000 .. 0x000F
        {
            ImmTableExtTestCase tc{"EXT 03 head 0xFFF0 immInc 32 wraps", {}, {}};
            for (int k = 31; k >= 1; --k) {
                const uint16_t r = (uint16_t) (0xFFF0 + k);
                tc.reqs.push_back(store(13, r, 0xD0000000u | r));
            }
            tc.reqs.push_back(storeRelease(13, 0xFFF0, 0xD000FFF0, 0xFFF0, 32));
            for (int k = 0; k < 32; ++k) {
                const uint16_t r = (uint16_t) (0xFFF0 + k);
                tc.exp.push_back({13, 0xD0000000u | r, k == 31, false});
            }
            cases.push_back(tc);
        }
        // 4. the same slot (3) on three QPs, interleaved in one queue, first and last QP included
        cases.push_back({"EXT 04 same slot, three QPs", {
            store(0, 3, 0x0A000003), store(255, 35, 0x0AFF0023), store(14, 0xFFE3, 0x0A0EFFE3),
            release(255, 35, 1), release(0, 3, 1), release(14, 0xFFE3, 1)},
            {{255, 0x0AFF0023, true, false}, {0, 0x0A000003, true, false}, {14, 0x0A0EFFE3, true, false}}});
        // 5. another QP storing and releasing the same slots in the meantime does not touch the held ImmDt
        cases.push_back({"EXT 05 other QP reuses held slots", {
            store(15, 1, 0x0F000001), store(15, 2, 0x0F000002),
            storeRelease(16, 1, 0x10000001, 1, 1), storeRelease(16, 2, 0x10000002, 2, 1),
            release(15, 1, 2)},
            {{16, 0x10000001, true, false}, {16, 0x10000002, true, false}, {15, 0x0F000001, false, false}, {15, 0x0F000002, true, false}}});
        // 6. nodata and last are per request: a zero-length release followed at once by one with data
        cases.push_back({"EXT 06 noData / last per queued request", {
            store(17, 1, 0x11000001), store(17, 2, 0x11000002), store(17, 3, 0x11000003),
            release(17, 1, 2, true), storeRelease(17, 4, 0x11000004, 3, 2, false), storeRelease(17, 5, 0x11000005, 5, 1, true)},
            {{17, 0x11000001, false, true}, {17, 0x11000002, true, true}, {17, 0x11000003, false, false}, {17, 0x11000004, true, false},
             {17, 0x11000005, true, true}}});
        // 7. a request with neither ImmDt nor completions changes nothing (its rqmsn / immDt are not stored)
        cases.push_back({"EXT 07 empty request", {
            store(18, 1, 0x12000001), {18, false, 1, 0xDEADBEEF, 1, 0, true, 0}, release(18, 1, 1)},
            {{18, 0x12000001, true, false}}});
        // 8. requests arriving one by one while completions are going out
        cases.push_back({"EXT 08 requests during emission", {
            store(19, 1, 0x13000001), store(19, 2, 0x13000002), store(19, 3, 0x13000003),
            release(19, 1, 3, false, 3), store(19, 4, 0x13000004, 4), storeRelease(19, 5, 0x13000005, 4, 2, false, 5),
            storeRelease(19, 6, 0x13000006, 6, 1, true, 6)},
            {{19, 0x13000001, false, false}, {19, 0x13000002, false, false}, {19, 0x13000003, true, false},
             {19, 0x13000004, false, false}, {19, 0x13000005, true, false}, {19, 0x13000006, true, true}}});
        // 9. back-to-back WriteIMMs each completing itself, ImmDt 0 included
        cases.push_back({"EXT 09 back-to-back self completions", {
            storeRelease(20, 0, 0x00000000, 0, 1), storeRelease(20, 1, 0x14000001, 1, 1), storeRelease(20, 2, 0xFFFFFFFF, 2, 1),
            storeRelease(20, 3, 0x14000003, 3, 1), storeRelease(20, 4, 0x14000004, 4, 1)},
            {{20, 0x00000000, true, false}, {20, 0x14000001, true, false}, {20, 0xFFFFFFFF, true, false},
             {20, 0x14000003, true, false}, {20, 0x14000004, true, false}}});
        // 10. QP 5 holds RQMSN 1: target of the qpn 0x105 alias below
        cases.push_back({"EXT 10 QP5 holds slot 1", {store(5, 1, 0x05050505)}, {}});
        return cases;
    }

    // qpn >= MAX_QPS, in a child process. In hardware imm_table[0x105] is QP 5's ring
    bool aliasChild()
    {
        ImmTableExtTestBench tb;
        bool ok = true;
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL EXT 11 qpn >= MAX_QPS] " << msg << std::endl; ok = false; };

        tb.rx_rsp_fsm_2_imm_table.write(rxImmReq(0x105, true, 1, 0xBAD00105, 0, 0, false));
        tb.rx_rsp_fsm_2_imm_table.write(rxImmReq(0x105, false, 0, 0, 1, 1, false));
        tb.rx_rsp_fsm_2_imm_table.write(rxImmReq(5, false, 0, 0, 1, 1, false));
        for (int c = 0; c < 10; ++c) tb.tickOneCycle();

        std::vector<immMeta> out;
        while (!tb.m_axis_rx_imm_meta.empty()) out.push_back(tb.m_axis_rx_imm_meta.read());
        for (const immMeta& m : out)
            // DUT BUG?: imm_table indexes imm_table[qpn] with the unchecked 16-bit qpn: out of bounds in C-sim, QP qpn % 256 in HW
            if (m.imm == 0xBAD00105) fail("ImmDt stored for qpn 0x105 came out on qpn " + m.qpn.to_string(16));
        if (out.empty() || out.back().qpn != 5 || out.back().imm != 0x05050505)
            fail("QP5 slot 1 changed: last completion " + (out.empty() ? std::string("none") : out.back().qpn.to_string(16) + " " + out.back().imm.to_string(16)));
        return ok;
    }
} // namespace

int runImmTableExtTest()
{
    ImmTableExtTestBench tb;

    int failures = 0;
    for (const ImmTableExtTestCase& tc : buildCases()) {
        std::cout << "\n" << tc.name << "\n" << std::endl;
        failures += !runAndCheck(tb, tc);
    }

    std::cout << "\nEXT 11 qpn >= MAX_QPS (child process)\n" << std::endl;
    failures += !runInChild("EXT 11 qpn >= MAX_QPS", aliasChild);

    for (int c = 0; c < 8; ++c)
        tb.tickOneCycle();
    if (!tb.m_axis_rx_imm_meta.empty()) {
        std::cerr << "[FAIL EXT] " << tb.m_axis_rx_imm_meta.size() << " completion(s) after the last row" << std::endl;
        ++failures;
    }

    return failures;
}
