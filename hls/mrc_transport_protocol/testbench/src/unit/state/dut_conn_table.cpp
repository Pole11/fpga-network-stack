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

#include "axi_utils.hpp"
#include "mrc_transport_protocol/state/conn_table.hpp"

// conn_table: the connection of every QP (remote QPN, remote IP, remote UDP port), one request per call, priority:
// 1. tx_sched_2_conn_table   lookup, the whole entry on conn_table_2_tx_out_meta
// 2. s_axis_qp_conn_interface     store (host, s_axis_qp_conn_interface): every field overwritten
// 3. tx_hdr_ext_2_conn_table   lookup, only remote_qpn on conn_table_2_tx_hdr_ext (tx_hdr_ext: remote QPN of a SACK)
// No unit test existed. Checks: store / look up on both ports with zero and max values, overwrite, priority and
// read-after-write order when all three are pending, isolation across QPs, qpn >= MAX_QPS

namespace
{
    #define CONN_TABLE_INSTID 34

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

    typedef std::function<void(const std::string&)> FailFn;

    struct ConnTableTestBench
    {
        hls::stream<ap_uint<16> >    tx_sched_2_conn_table;
        hls::stream<ifConnReq>       s_axis_qp_conn_interface;
        hls::stream<connTableEntry>  conn_table_2_tx_out_meta;
        hls::stream<ap_uint<16> >    tx_hdr_ext_2_conn_table;
        hls::stream<ap_uint<24> >    conn_table_2_tx_hdr_ext;

        void tickOneCycle()
        {
            conn_table<CONN_TABLE_INSTID>(tx_sched_2_conn_table, s_axis_qp_conn_interface, conn_table_2_tx_out_meta, tx_hdr_ext_2_conn_table, conn_table_2_tx_hdr_ext);
        }

        void store(uint16_t qpn, uint32_t rqpn, const ap_uint<128>& ip, uint16_t port)
        {
            s_axis_qp_conn_interface.write(ifConnReq(qpn, rqpn, ip, port));
            tickOneCycle();
        }

        bool answered;
        connTableEntry lookupIbh(uint16_t qpn)
        {
            tx_sched_2_conn_table.write(qpn);
            tickOneCycle();
            answered = conn_table_2_tx_out_meta.size() == 1 && conn_table_2_tx_hdr_ext.empty();
            connTableEntry e;
            e.remote_qpn = 0; e.remote_ip_address = 0; e.remote_udp_port = 0;
            return conn_table_2_tx_out_meta.empty() ? e : conn_table_2_tx_out_meta.read();
        }
        uint32_t lookupExh(uint16_t qpn)
        {
            tx_hdr_ext_2_conn_table.write(qpn);
            tickOneCycle();
            answered = conn_table_2_tx_hdr_ext.size() == 1 && conn_table_2_tx_out_meta.empty();
            return conn_table_2_tx_hdr_ext.empty() ? 0 : conn_table_2_tx_hdr_ext.read().to_uint();
        }
    };

    const ap_uint<128> IP_ONES("0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFF");
    const ap_uint<128> IP_A("0x20010DB8000000000000000000000001");
    const ap_uint<128> IP_B("0x8000000000000000000000000000000F");

    // ibh: the whole entry, exh: the remote QPN
    void expectConn(const FailFn& fail, ConnTableTestBench& tb, uint16_t qpn, uint32_t rqpn, const ap_uint<128>& ip, uint16_t port, const std::string& label = "")
    {
        const std::string l = (label.empty() ? "" : label + ": ") + "QP " + std::to_string(qpn);
        const connTableEntry e = tb.lookupIbh(qpn);
        if (!tb.answered) fail(l + " ibh lookup not answered once on its own port");
        if (e.remote_qpn != rqpn)        fail(l + " ibh remote_qpn " + e.remote_qpn.to_string(16) + " != " + ap_uint<24>(rqpn).to_string(16));
        if (e.remote_ip_address != ip)   fail(l + " ibh remote_ip " + e.remote_ip_address.to_string(16) + " != " + ip.to_string(16));
        if (e.remote_udp_port != port)   fail(l + " ibh remote_udp_port " + e.remote_udp_port.to_string(16) + " != " + ap_uint<16>(port).to_string(16));
        const uint32_t r = tb.lookupExh(qpn);
        if (!tb.answered) fail(l + " exh lookup not answered once on its own port");
        if (r != rqpn) fail(l + " exh remote_qpn " + ap_uint<24>(r).to_string(16) + " != " + ap_uint<24>(rqpn).to_string(16));
    }


    void caseStoreLookup(ConnTableTestBench& tb, const FailFn& fail)
    {
        tb.store(3, 0xABCDEF, IP_A, 4791);
        expectConn(fail, tb, 3, 0xABCDEF, IP_A, 4791);
    }

    void caseMaxZero(ConnTableTestBench& tb, const FailFn& fail)
    {
        tb.store(255, 0xFFFFFF, IP_ONES, 0xFFFF);
        tb.store(0, 0, 0, 0);
        expectConn(fail, tb, 255, 0xFFFFFF, IP_ONES, 0xFFFF);
        expectConn(fail, tb, 0, 0, 0, 0);
        // the top and bottom bit of the 128-bit address
        tb.store(1, 0x000001, IP_B, 1);
        expectConn(fail, tb, 1, 0x000001, IP_B, 1);
    }

    void caseOverwrite(ConnTableTestBench& tb, const FailFn& fail)
    {
        tb.store(3, 0x123456, IP_B, 0x1234);
        expectConn(fail, tb, 3, 0x123456, IP_B, 0x1234, "first overwrite");
        tb.store(3, 0, 0, 0);
        expectConn(fail, tb, 3, 0, 0, 0, "overwrite with zeros");
        tb.store(3, 0xABCDEF, IP_A, 4791);
        expectConn(fail, tb, 3, 0xABCDEF, IP_A, 4791, "back");
    }

    // all three pending: ibh lookup (old entry), store, exh lookup (new remote QPN), one per call
    void casePriority(ConnTableTestBench& tb, const FailFn& fail)
    {
        tb.tx_hdr_ext_2_conn_table.write(3);
        tb.s_axis_qp_conn_interface.write(ifConnReq(3, 0x654321, IP_B, 0x5555));
        tb.tx_sched_2_conn_table.write(3);
        tb.tickOneCycle();
        if (tb.conn_table_2_tx_out_meta.size() != 1 || !tb.conn_table_2_tx_hdr_ext.empty()) fail("call 1: not the ibh lookup served");
        else if (tb.conn_table_2_tx_out_meta.read().remote_qpn != 0xABCDEF) fail("call 1: ibh lookup does not see the old entry");
        if (tb.s_axis_qp_conn_interface.size() != 1 || tb.tx_hdr_ext_2_conn_table.size() != 1) fail("call 1: more than one request served");
        tb.tickOneCycle();
        if (!tb.conn_table_2_tx_out_meta.empty() || !tb.conn_table_2_tx_hdr_ext.empty()) fail("call 2: answer instead of the store");
        if (!tb.s_axis_qp_conn_interface.empty() || tb.tx_hdr_ext_2_conn_table.size() != 1) fail("call 2: not the store served");
        tb.tickOneCycle();
        if (tb.conn_table_2_tx_hdr_ext.size() != 1) fail("call 3: exh lookup not answered");
        else if (tb.conn_table_2_tx_hdr_ext.read() != 0x654321) fail("call 3: exh lookup does not see the store");
        expectConn(fail, tb, 3, 0x654321, IP_B, 0x5555);
    }

    // ibh lookups every call: the store and the exh lookup wait (strict priority, by design), then are served, nothing lost
    void caseIbhStarves(ConnTableTestBench& tb, const FailFn& fail)
    {
        tb.s_axis_qp_conn_interface.write(ifConnReq(4, 0x444444, IP_A, 0x4444));
        tb.tx_hdr_ext_2_conn_table.write(4);
        for (int i = 0; i < 32; ++i) {
            tb.tx_sched_2_conn_table.write(3);
            tb.tickOneCycle();
            if (tb.conn_table_2_tx_out_meta.size() != 1 || !tb.conn_table_2_tx_hdr_ext.empty() || tb.s_axis_qp_conn_interface.size() != 1) {
                fail("call " + std::to_string(i) + ": not the ibh lookup served");
                break;
            }
            tb.conn_table_2_tx_out_meta.read();
        }
        tb.tickOneCycle();
        tb.tickOneCycle();
        if (tb.conn_table_2_tx_hdr_ext.size() != 1 || tb.conn_table_2_tx_hdr_ext.read() != 0x444444) fail("store / exh lookup lost after the ibh stream");
    }

    // exh lookups queued: answered in order, one per call
    void caseExhOrder(ConnTableTestBench& tb, const FailFn& fail)
    {
        const uint16_t qps[] = {255, 0, 3, 1, 4};
        const uint32_t exp[] = {0xFFFFFF, 0, 0x654321, 0x000001, 0x444444};
        for (uint16_t q : qps) tb.tx_hdr_ext_2_conn_table.write(q);
        for (size_t i = 0; i < 5; ++i) {
            tb.tickOneCycle();
            if (tb.conn_table_2_tx_hdr_ext.size() != i + 1) fail("call " + std::to_string(i) + ": " + std::to_string(tb.conn_table_2_tx_hdr_ext.size()) + " answers");
        }
        for (size_t i = 0; i < 5 && !tb.conn_table_2_tx_hdr_ext.empty(); ++i) {
            const uint32_t r = tb.conn_table_2_tx_hdr_ext.read().to_uint();
            if (r != exp[i]) fail("answer " + std::to_string(i) + " " + ap_uint<24>(r).to_string(16) + " != " + ap_uint<24>(exp[i]).to_string(16));
        }
    }

    // every QP its own entry
    void caseIsolation(ConnTableTestBench& tb, const FailFn& fail)
    {
        for (int q = 0; q < MAX_QPS; ++q) tb.store(q, 0x100000 + q, (IP_A << 8) | ap_uint<128>(q), 0x8000 + q);
        int wrong = 0;
        for (int q = 0; q < MAX_QPS; ++q) {
            bool same = true;
            FailFn diff = [&](const std::string& m) { same = false; if (wrong < 4) fail(m); };
            expectConn(diff, tb, q, 0x100000 + q, (IP_A << 8) | ap_uint<128>(q), 0x8000 + q);
            wrong += !same;
        }
        if (wrong) fail(std::to_string(wrong) + " QP(s) wrong");
    }

    struct ConnTableTestCase
    {
        const char* name;
        void (*run)(ConnTableTestBench& tb, const FailFn& fail);
    };

    const ConnTableTestCase connTableTestCases[] = {
        {.name = "CONN 01 store and look up",                 .run = caseStoreLookup},
        {.name = "CONN 02 max and zero values, QP 255 / 0",   .run = caseMaxZero},
        {.name = "CONN 03 overwrite",                         .run = caseOverwrite},
        {.name = "CONN 04 all three pending",                 .run = casePriority},
        {.name = "CONN 05 ibh lookups delay the others",      .run = caseIbhStarves},
        {.name = "CONN 06 exh lookups in order",              .run = caseExhOrder},
        {.name = "CONN 07 every QP its own entry",            .run = caseIsolation},
    };

    // qpn >= MAX_QPS, in a child process (C-sim indexes out of bounds): a store must change no QP, a lookup must be answered
    struct ConnInvalidTestCase
    {
        const char* name;
        uint16_t    qpn;
        int         what; // 0 store, 1 ibh lookup, 2 exh lookup
    };

    const ConnInvalidTestCase connInvalidTestCases[] = {
        {.name = "CONN 08 store qpn 0x105",       .qpn = 0x105,  .what = 0},
        {.name = "CONN 09 store qpn 0x100",       .qpn = 0x100,  .what = 0},
        {.name = "CONN 10 store qpn 0xFFFF",      .qpn = 0xFFFF, .what = 0},
        {.name = "CONN 11 ibh lookup qpn 0x105",  .qpn = 0x105,  .what = 1},
        {.name = "CONN 12 exh lookup qpn 0xFFFF", .qpn = 0xFFFF, .what = 2},
    };

    int runConnInvalid(ConnTableTestBench& tb, const ConnInvalidTestCase& tc)
    {
        bool ok = true;
        FailFn fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            ok = false;
        };
        std::cout << "\n" << tc.name << "\n" << std::endl;
        if (tc.what == 0) {
            // DUT BUG?: conn_table indexes with an unchecked qpn (C-sim: out of bounds, hardware: QP qpn % 256)
            tb.store(tc.qpn, 0xDEADDE, IP_ONES, 0xDEAD);
            int wrong = 0;
            for (int q = 0; q < MAX_QPS; ++q) {
                bool same = true;
                FailFn diff = [&](const std::string& m) { same = false; if (wrong < 4) fail(m); };
                expectConn(diff, tb, q, 0x100000 + q, (IP_A << 8) | ap_uint<128>(q), 0x8000 + q);
                wrong += !same;
            }
            if (wrong) fail(std::to_string(wrong) + " QP(s) changed");
        } else {
            // DUT BUG?: the lookup indexes with an unchecked qpn (state_table reads use qpn % MAX_QPS)
            if (tc.what == 1) tb.lookupIbh(tc.qpn);
            else              tb.lookupExh(tc.qpn);
            if (!tb.answered) fail("lookup not answered once on its own port");
        }
        return ok ? 0 : 1;
    }
}

int runConnTableTest()
{
    ConnTableTestBench tb;
    int failures = 0;
    for (const ConnTableTestCase& tc : connTableTestCases) {
        std::cout << "\n" << tc.name << "\n" << std::endl;
        bool ok = true;
        FailFn fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            ok = false;
        };
        tc.run(tb, fail);
        tb.tickOneCycle();
        if (!tb.tx_sched_2_conn_table.empty() || !tb.s_axis_qp_conn_interface.empty() || !tb.tx_hdr_ext_2_conn_table.empty()) fail("requests left");
        if (!tb.conn_table_2_tx_out_meta.empty() || !tb.conn_table_2_tx_hdr_ext.empty()) fail("stray answers");
        while (!tb.tx_sched_2_conn_table.empty()) tb.tx_sched_2_conn_table.read();
        while (!tb.s_axis_qp_conn_interface.empty()) tb.s_axis_qp_conn_interface.read();
        while (!tb.tx_hdr_ext_2_conn_table.empty()) tb.tx_hdr_ext_2_conn_table.read();
        while (!tb.conn_table_2_tx_out_meta.empty()) tb.conn_table_2_tx_out_meta.read();
        while (!tb.conn_table_2_tx_hdr_ext.empty()) tb.conn_table_2_tx_hdr_ext.read();
        failures += !ok;
    }
    // CONN 07 left every QP with its own entry
    for (const ConnInvalidTestCase& tc : connInvalidTestCases)
        failures += runInChild(tc.name, [&]() { return runConnInvalid(tb, tc); });
    return failures;
}
