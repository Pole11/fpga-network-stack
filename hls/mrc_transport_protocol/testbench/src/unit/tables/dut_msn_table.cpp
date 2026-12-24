#include <cstdint>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#include <sys/wait.h>
#include <unistd.h>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "mrc_transport_protocol/tables/msn_table.hpp"

// it keeps, per QP, the responder MSN (plus the DMA state written with it) and the r_key of the connection.
// it receives (one request per call, priority rx_exh_fsm > generate_exh > qp_interface):
// 1. rxExh2msnTable_upd_req  rx_exh_fsm: read (write = false) -> one dmaState on msnTable2rxExh_rsp,
//                            or write of msn / vaddr / dma_length / lst (r_key untouched)
// 2. txExh2msnTable_req      generate_exh: read -> one txMsnRsp {msn, r_key} on msnTable2txExh_rsp
// 3. if2msnTable_init        qp_interface: r_key, and with init = true (new connection) MSN and DMA state back to 0.
//                            init = false (r_key update, 0xDEADBEEF) keeps the MSN
// rx_exh_fsm uses the same stream for the read of a packet and the write of the previous one, so a read always sees
// the writes queued before it. An access with qpn >= MAX_QPS (16-bit qpn, the table has MAX_QPS rows) must never
// change a valid QP's entry: in hardware the index truncates (0x105 -> QP 5)

namespace
{
    #define MSN_TABLE_INSTID 20 // own static table

    enum MsnPort { RX = 0, TX = 1, INIT = 2 };
    const char* portName(int p) { return p == RX ? "rx" : p == TX ? "tx" : "init"; }

    struct MsnReqIn
    {
        MsnPort port;
        uint16_t qpn;
        bool write;      // RX only
        uint32_t msn;    // RX write
        uint64_t vaddr;  // RX write
        uint32_t len;    // RX write
        bool lst;        // RX write
        uint32_t r_key;  // INIT
        bool init;       // INIT
        int at;          // call in which the request is written (0 = before the first call)
    };

    MsnReqIn rxRead(uint16_t qpn, int at = 0)                 { return {RX, qpn, false, 0, 0, 0, false, 0, false, at}; }
    MsnReqIn rxWrite(uint16_t qpn, uint32_t msn, int at = 0)  { return {RX, qpn, true, msn, 0, 0, false, 0, false, at}; }
    MsnReqIn rxWriteDma(uint16_t qpn, uint32_t msn, uint64_t va, uint32_t len, bool lst)
                                                              { return {RX, qpn, true, msn, va, len, lst, 0, false, 0}; }
    MsnReqIn txRead(uint16_t qpn, int at = 0)                 { return {TX, qpn, false, 0, 0, 0, false, 0, false, at}; }
    MsnReqIn setup(uint16_t qpn, uint32_t key, int at = 0)    { return {INIT, qpn, false, 0, 0, 0, false, key, true, at}; }
    MsnReqIn keyUpdate(uint16_t qpn, uint32_t key, int at = 0){ return {INIT, qpn, false, 0, 0, 0, false, key, false, at}; }

    struct ExpRx { uint32_t msn; uint64_t vaddr; uint32_t len; bool lst; uint32_t r_key; };
    struct ExpTx { uint32_t msn; uint32_t r_key; };

    struct MsnTableTestCase
    {
        std::string name;
        std::vector<MsnReqIn> reqs; // per port in the order they are written
        // expected responses, in order. The service order (one request per call, rx > tx > init among the pending heads)
        // is computed by the runner from the "at" of the requests
        std::vector<ExpRx> exp_rx;
        std::vector<ExpTx> exp_tx;
    };

    struct MsnTableTestBench
    {
        hls::stream<rxMsnReq>      rxExh2msnTable_upd_req;
        hls::stream<ap_uint<16> >  txExh2msnTable_req;
        hls::stream<ifMsnReq>      if2msnTable_init;
        hls::stream<dmaState>      msnTable2rxExh_rsp;
        hls::stream<txMsnRsp>      msnTable2txExh_rsp;

        void tickOneCycle()
        {
            msn_table<MSN_TABLE_INSTID>(rxExh2msnTable_upd_req, txExh2msnTable_req, if2msnTable_init,
                                        msnTable2rxExh_rsp, msnTable2txExh_rsp);
        }

        size_t inSize(int p)
        {
            return p == RX ? rxExh2msnTable_upd_req.size() : p == TX ? txExh2msnTable_req.size() : if2msnTable_init.size();
        }

        void push(const MsnReqIn& r)
        {
            if (r.port == RX) {
                if (!r.write)                         rxExh2msnTable_upd_req.write(rxMsnReq(r.qpn));
                else if (r.vaddr || r.len || r.lst)   rxExh2msnTable_upd_req.write(rxMsnReq(r.qpn, r.msn, r.vaddr, r.len, r.lst));
                else                                  rxExh2msnTable_upd_req.write(rxMsnReq(r.qpn, r.msn));
            } else if (r.port == TX) {
                txExh2msnTable_req.write(r.qpn);
            } else {
                if2msnTable_init.write(ifMsnReq(r.qpn, r.r_key, r.init));
            }
        }

        void drain()
        {
            while (!rxExh2msnTable_upd_req.empty()) rxExh2msnTable_upd_req.read();
            while (!txExh2msnTable_req.empty()) txExh2msnTable_req.read();
            while (!if2msnTable_init.empty()) if2msnTable_init.read();
            while (!msnTable2rxExh_rsp.empty()) msnTable2rxExh_rsp.read();
            while (!msnTable2txExh_rsp.empty()) msnTable2txExh_rsp.read();
        }
    };

    bool runAndCheck(MsnTableTestBench& tb, const MsnTableTestCase& tc)
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            returnValue = false;
        };
        auto expect = [&](const std::string& field, const ap_uint<64>& got, const ap_uint<64>& exp) {
            if (got != exp) fail(field + " " + got.to_string(16) + " != " + exp.to_string(16));
        };

        // reference arbiter: per call, the head of the highest-priority port among the requests already written
        int lastAt = 0;
        for (const MsnReqIn& r : tc.reqs) lastAt = std::max(lastAt, r.at);
        std::vector<std::vector<size_t> > queue(3);
        std::vector<size_t> refHead(3, 0);
        for (size_t i = 0; i < tc.reqs.size(); ++i) queue[tc.reqs[i].port].push_back(i);

        const int cycles = lastAt + (int) tc.reqs.size() + 4;
        size_t refServed = 0;
        for (int c = 0; c < cycles; ++c) {
            for (const MsnReqIn& r : tc.reqs)
                if (r.at == c) tb.push(r);

            int expPort = -1;
            for (int p = RX; p <= INIT && expPort < 0; ++p)
                if (refHead[p] < queue[p].size() && tc.reqs[queue[p][refHead[p]]].at <= c) expPort = p;

            size_t before[3];
            for (int p = 0; p < 3; ++p) before[p] = tb.inSize(p);
            tb.tickOneCycle();

            int served = 0, gotPort = -1;
            for (int p = 0; p < 3; ++p)
                if (tb.inSize(p) < before[p]) { served += (int) (before[p] - tb.inSize(p)); gotPort = p; }
            if (served > 1)
                fail("call " + std::to_string(c) + ": " + std::to_string(served) + " requests served in one call");
            else if (gotPort != expPort)
                fail("call " + std::to_string(c) + ": served " + (gotPort < 0 ? "nothing" : portName(gotPort)) +
                     ", expected " + (expPort < 0 ? "nothing" : portName(expPort)));
            if (expPort >= 0) { refHead[expPort]++; refServed++; }
        }

        for (int p = 0; p < 3; ++p)
            if (tb.inSize(p) != 0) fail(std::string(portName(p)) + " request(s) not consumed");

        expect("rx response count", tb.msnTable2rxExh_rsp.size(), tc.exp_rx.size());
        for (size_t k = 0; k < tc.exp_rx.size() && !tb.msnTable2rxExh_rsp.empty(); ++k) {
            const dmaState s = tb.msnTable2rxExh_rsp.read();
            const ExpRx& e = tc.exp_rx[k];
            const std::string i = "rx rsp " + std::to_string(k) + " ";
            expect(i + "msn",        s.msn,        e.msn);
            expect(i + "vaddr",      s.vaddr,      e.vaddr);
            expect(i + "dma_length", s.dma_length, e.len);
            expect(i + "lst",        s.lst,        e.lst);
            expect(i + "r_key",      s.r_key,      e.r_key);
        }
        expect("tx response count", tb.msnTable2txExh_rsp.size(), tc.exp_tx.size());
        for (size_t k = 0; k < tc.exp_tx.size() && !tb.msnTable2txExh_rsp.empty(); ++k) {
            const txMsnRsp s = tb.msnTable2txExh_rsp.read();
            const std::string i = "tx rsp " + std::to_string(k) + " ";
            expect(i + "msn",   s.msn,   tc.exp_tx[k].msn);
            expect(i + "r_key", s.r_key, tc.exp_tx[k].r_key);
        }

        tb.drain();
        return returnValue;
    }

    // runs body in a child process: an out-of-bounds access of the DUT (qpn >= MAX_QPS) can neither corrupt the static
    // state of this process nor stop the other tests (with -fsanitize=address the child aborts on the access)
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

    const uint32_t ONES32 = 0xFFFFFFFF;
    const uint64_t ONES64 = 0xFFFFFFFFFFFFFFFFull;

    // rows run in order on the same table: every row starts from the content left by the previous ones
    const std::vector<MsnTableTestCase> msnTableTestCases = {
        // basic read / write, init and r_key update
        {"MSN 01 setup QP1",                     {setup(1, 0xA1A1A1A1)}, {}, {}},
        {"MSN 02 rx read after setup",           {rxRead(1)}, {{0, 0, 0, false, 0xA1A1A1A1}}, {}},
        {"MSN 03 rx write msn",                  {rxWrite(1, 5)}, {}, {}},
        {"MSN 04 rx read sees write",            {rxRead(1)}, {{5, 0, 0, false, 0xA1A1A1A1}}, {}},
        {"MSN 05 tx read msn and r_key",         {txRead(1)}, {}, {{5, 0xA1A1A1A1}}},
        {"MSN 06 rx write all DMA fields max",   {rxWriteDma(1, 6, ONES64, ONES32, true)}, {}, {}},
        {"MSN 07 rx read all DMA fields",        {rxRead(1)}, {{6, ONES64, ONES32, true, 0xA1A1A1A1}}, {}},
        {"MSN 08 r_key update keeps MSN",        {keyUpdate(1, 0xB2B2B2B2), rxRead(1, 1), txRead(1, 1)},
                                                 {{6, ONES64, ONES32, true, 0xB2B2B2B2}}, {{6, 0xB2B2B2B2}}},
        {"MSN 09 init resets MSN and DMA state", {setup(1, 0xC3C3C3C3), rxRead(1, 1), txRead(1, 1)},
                                                 {{0, 0, 0, false, 0xC3C3C3C3}}, {{0, 0xC3C3C3C3}}},
        {"MSN 10 msn 24-bit max",                {rxWrite(1, 0xFFFFFF), rxRead(1)}, {{0xFFFFFF, 0, 0, false, 0xC3C3C3C3}}, {}},
        {"MSN 11 msn wraps to 0",                {rxWrite(1, 0), txRead(1)}, {}, {{0, 0xC3C3C3C3}}},
        {"MSN 12 r_key 0 and all ones",          {keyUpdate(1, 0), txRead(1, 1), keyUpdate(1, ONES32, 2), txRead(1, 3)},
                                                 {}, {{0, 0}, {0, ONES32}}},

        // isolation: first / last QP and their neighbours
        {"MSN 13 setup QP0 QP2 QP254 QP255",     {setup(0, 0x00000F00), setup(2, 0x00000002), setup(254, 0x00000254), setup(255, ONES32)}, {}, {}},
        {"MSN 14 writes QP0 and QP255",          {rxWrite(0, 0x111), rxWrite(255, 0xFFFFFE), txRead(0), txRead(1), txRead(2), txRead(254), txRead(255)},
                                                 {}, {{0x111, 0x00000F00}, {0, ONES32}, {0, 0x00000002}, {0, 0x00000254}, {0xFFFFFE, ONES32}}},
        {"MSN 15 init QP254 only resets QP254",  {rxWrite(254, 0x254), setup(254, 0x00000254), txRead(253), txRead(255), txRead(254, 6)},
                                                 {}, {{0, 0}, {0xFFFFFE, ONES32}, {0, 0x00000254}}},
        {"MSN 16 r_key update QP0 only",         {keyUpdate(0, 0x0000ABCD), txRead(0, 1), txRead(1, 1), txRead(255, 1)},
                                                 {}, {{0x111, 0x0000ABCD}, {0, ONES32}, {0xFFFFFE, ONES32}}},
        {"MSN 17 rx write QP1 only",             {rxWrite(1, 0x777), rxRead(0), rxRead(2), rxRead(1)},
                                                 {{0x111, 0, 0, false, 0x0000ABCD}, {0, 0, 0, false, 0x00000002}, {0x777, 0, 0, false, ONES32}}, {}},

        // ports pending in the same call: one per call, rx > tx > init, nothing lost, reads see the writes served before
        {"MSN 18 all ports: rx write first",     {rxWrite(2, 0x20), txRead(2), setup(2, 0x00000022)}, {}, {{0x20, 0x00000002}}},
        {"MSN 19 init served last",              {txRead(2)}, {}, {{0, 0x00000022}}},
        {"MSN 20 all ports, queues of 4/2/2",    {rxWrite(3, 1), rxRead(3), rxWrite(3, 2), rxRead(3), txRead(3), txRead(3),
                                                  keyUpdate(3, 0x00000033), setup(3, 0x00000034)},
                                                 {{1, 0, 0, false, 0}, {2, 0, 0, false, 0}}, {{2, 0}, {2, 0}}},
        {"MSN 21 after the queues",              {txRead(3)}, {}, {{0, 0x00000034}}},
        {"MSN 22 rx read before init",           {rxWrite(3, 9), setup(3, 0x00000035), rxRead(3, 1)},
                                                 {{9, 0, 0, false, 0x00000034}}, {}},
        {"MSN 23 init after rx read",            {rxRead(3)}, {{0, 0, 0, false, 0x00000035}}, {}},
        // a tx read already served is not affected by rx requests arriving later
        {"MSN 24 tx before later rx",            {txRead(2, 0), rxWrite(2, 0x30, 1), rxRead(2, 1), txRead(2, 1)},
                                                 {{0x30, 0, 0, false, 0x00000022}}, {{0, 0x00000022}, {0x30, 0x00000022}}},
        // init waits while rx keeps a request pending in every call (fixed priority), then it is served
        {"MSN 25 init waits for rx stream",      {setup(4, 0x00000044, 0), rxWrite(4, 1, 0), rxWrite(4, 2, 1), rxWrite(4, 3, 2),
                                                  rxRead(4, 3), rxRead(4, 6)},
                                                 {{3, 0, 0, false, 0}, {0, 0, 0, false, 0x00000044}}, {}},
        // the read of a packet queued behind the write of the previous one (rx_exh_fsm back to back) on two QPs
        {"MSN 26 rx write-read interleaved QPs", {rxRead(5), rxWrite(5, 1), rxRead(6), rxWrite(6, 0x100), rxRead(5), rxWrite(5, 2), rxRead(6), rxRead(5)},
                                                 {{0, 0, 0, false, 0}, {0, 0, 0, false, 0}, {1, 0, 0, false, 0}, {0x100, 0, 0, false, 0}, {2, 0, 0, false, 0}}, {}},
        // QP 5 is the alias target of qpn 0x105 below
        {"MSN 27 setup QP5 for aliasing",        {setup(5, 0x00005555), rxWrite(5, 0x55, 1), txRead(5, 2)}, {}, {{0x55, 0x00005555}}},
    };

    // qpn >= MAX_QPS, in a child process (see runInChild). In hardware the 8-bit index of 0x105 is QP 5 and of 0x100 is QP 0
    bool aliasWritesChild()
    {
        MsnTableTestBench tb;
        bool ok = true;
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL MSN 28 qpn >= MAX_QPS writes] " << msg << std::endl; ok = false; };

        tb.rxExh2msnTable_upd_req.write(rxMsnReq(0x105, 0xABCDE));
        tb.if2msnTable_init.write(ifMsnReq(0x100, 0xBAD00100, true));
        tb.if2msnTable_init.write(ifMsnReq(0x1FF, 0xBAD001FF, false));
        for (int c = 0; c < 4; ++c) tb.tickOneCycle();
        // the write must be dropped: nothing reads it back, not even the same out-of-range qpn
        tb.txExh2msnTable_req.write(0x105);
        // valid QPs keep their entries
        tb.txExh2msnTable_req.write(5);
        tb.txExh2msnTable_req.write(0);
        tb.txExh2msnTable_req.write(255);
        for (int c = 0; c < 6; ++c) tb.tickOneCycle();
        if (tb.msnTable2txExh_rsp.size() != 4) { fail("tx response count " + std::to_string(tb.msnTable2txExh_rsp.size()) + " != 4"); return false; }
        const txMsnRsp r105 = tb.msnTable2txExh_rsp.read();
        // DUT BUG?: msn_table indexes msn_table[qpn] with the unchecked 16-bit qpn: out of bounds in C-sim, aliases QP qpn % 256 in HW
        if (r105.msn == 0xABCDE) fail("rx write for qpn 0x105 was stored (read back msn 0xabcde)");
        const txMsnRsp r5 = tb.msnTable2txExh_rsp.read(), r0 = tb.msnTable2txExh_rsp.read(), r255 = tb.msnTable2txExh_rsp.read();
        if (r5.msn != 0x55 || r5.r_key != 0x5555)              fail("QP5 changed: msn " + r5.msn.to_string(16) + " r_key " + r5.r_key.to_string(16));
        if (r0.msn != 0x111 || r0.r_key != 0xABCD)             fail("QP0 changed: msn " + r0.msn.to_string(16) + " r_key " + r0.r_key.to_string(16));
        if (r255.msn != 0xFFFFFE || r255.r_key != 0xFFFFFFFF)  fail("QP255 changed: msn " + r255.msn.to_string(16) + " r_key " + r255.r_key.to_string(16));
        return ok;
    }
} // namespace

int runMsnTableTest()
{
    MsnTableTestBench tb;

    int failures = 0;
    for (const MsnTableTestCase& tc : msnTableTestCases) {
        std::cout << "\n" << tc.name << "\n" << std::endl;
        failures += !runAndCheck(tb, tc);
    }

    std::cout << "\nMSN 28 qpn >= MAX_QPS writes (child process)\n" << std::endl;
    failures += !runInChild("MSN 28 qpn >= MAX_QPS writes", aliasWritesChild);

    // nothing comes out once every request has been served
    for (int c = 0; c < 8; ++c)
        tb.tickOneCycle();
    if (!tb.msnTable2rxExh_rsp.empty() || !tb.msnTable2txExh_rsp.empty()) {
        std::cerr << "[FAIL MSN] response(s) after the last row" << std::endl;
        ++failures;
    }

    return failures;
}
