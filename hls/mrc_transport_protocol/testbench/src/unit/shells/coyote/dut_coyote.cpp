#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/shells/coyote/mrc_coyote.hpp"

// The five processes of the Coyote porting layer, each with a testbench on both sides:
// 1. coyote_work_request         txMeta (Coyote work request)    -> workReq
// 2. coyote_completion        workCpl                         -> ackMeta (Coyote completion)
// 3. coyote_mem_read   memReadCmd                      -> memCmd
// 4. coyote_mem_write  memWriteCmd                     -> memCmd
// 5. coyote_qp_command         qpContext (Coyote QP command)   -> qpCmd
// Each one turns every input into exactly one output, in the same call.
// The user field of coyote_work_request is opaque: it is checked through coyote_completion and coyote_mem_read, which read it back

namespace
{
    std::string hex(uint64_t v) { std::ostringstream s; s << "0x" << std::hex << v; return s.str(); }

    struct Checker
    {
        int failures = 0;
        void expect(const std::string& name, const std::string& field, uint64_t got, uint64_t exp)
        {
            if (got == exp) return;
            std::cerr << "[FAIL " << name << "] " << field << " " << hex(got) << " != " << hex(exp) << std::endl;
            ++failures;
        }
    };

    struct SqTestCase
    {
        const char* name;
        // input: txMeta
        uint8_t  op;
        uint8_t  host, lst, offs;
        uint64_t laddr;
        uint32_t len, imm;
        // expected
        uint8_t  exp_op;
        uint32_t exp_msgLen;
        unsigned exp_cpl_op;
        uint8_t  exp_dst, exp_strm;         // completion: 0 for card memory
        uint8_t  exp_rd_dst, exp_rd_strm;   // memory read
    };

    // laddr: [53:52] strm, [51:48] dst
    const uint64_t LA_DST_A_STRM_3 = (3ull << 52) | (0xAull << 48) | 0x1234;
    const SqTestCase sqTestCases[] = {
        {.name = "COYOTE SQ 01 ONLY, host",       .op = 0x0A, .host = 1, .lst = 1, .offs = 5,  .laddr = LA_DST_A_STRM_3, .len = 64, .imm = 0,
         .exp_op = 0xCA, .exp_msgLen = 64,     .exp_cpl_op = MRC_ACK, .exp_dst = 0xA, .exp_strm = 3, .exp_rd_dst = 0xA, .exp_rd_strm = 3},
        {.name = "COYOTE SQ 02 ONLY, card",       .op = 0x0A, .host = 0, .lst = 0, .offs = 63, .laddr = LA_DST_A_STRM_3, .len = 64, .imm = 0,
         .exp_op = 0xCA, .exp_msgLen = 64,     .exp_cpl_op = MRC_ACK, .exp_dst = 0,   .exp_strm = 0, .exp_rd_dst = 0xA, .exp_rd_strm = 3},
        // a FIRST has the length of the message in imm
        {.name = "COYOTE SQ 03 FIRST",            .op = 0x06, .host = 1, .lst = 0, .offs = 0,  .laddr = 0x1000,          .len = 4096, .imm = 10000,
         .exp_op = 0xC6, .exp_msgLen = 10000,  .exp_cpl_op = MRC_ACK, .exp_dst = 0,   .exp_strm = 0, .exp_rd_dst = 0,   .exp_rd_strm = 0},
        {.name = "COYOTE SQ 04 ONLY with imm",    .op = 0x0B, .host = 1, .lst = 1, .offs = 1,  .laddr = 0x1000,          .len = 8, .imm = 0xCAFE0001,
         .exp_op = 0xCB, .exp_msgLen = 8,      .exp_cpl_op = MRC_ACK, .exp_dst = 0,   .exp_strm = 0, .exp_rd_dst = 0,   .exp_rd_strm = 0},
        // the MRC opcode is accepted too
        {.name = "COYOTE SQ 05 MRC opcode",       .op = 0xCA, .host = 1, .lst = 1, .offs = 0,  .laddr = 0x1000,          .len = 8, .imm = 0,
         .exp_op = 0xCA, .exp_msgLen = 8,      .exp_cpl_op = MRC_ACK, .exp_dst = 0,   .exp_strm = 0, .exp_rd_dst = 0,   .exp_rd_strm = 0},
        {.name = "COYOTE SQ 06 READ",             .op = 0x0C, .host = 1, .lst = 1, .offs = 0,  .laddr = LA_DST_A_STRM_3, .len = 8, .imm = 0,
         .exp_op = 0xCC, .exp_msgLen = 8,      .exp_cpl_op = MRC_READ_CPL, .exp_dst = 0xA, .exp_strm = 3, .exp_rd_dst = 0xA, .exp_rd_strm = 3},
        // boundaries of the laddr fields
        {.name = "COYOTE SQ 07 laddr all ones",   .op = 0x0A, .host = 1, .lst = 1, .offs = 63, .laddr = ~0ull,           .len = 0, .imm = 0,
         .exp_op = 0xCA, .exp_msgLen = 0,      .exp_cpl_op = MRC_ACK, .exp_dst = 0xF, .exp_strm = 3, .exp_rd_dst = 0xF, .exp_rd_strm = 3},
        {.name = "COYOTE SQ 08 bits 54 and 47",   .op = 0x0A, .host = 1, .lst = 1, .offs = 0,  .laddr = (1ull << 54) | (1ull << 47), .len = 1, .imm = 0,
         .exp_op = 0xCA, .exp_msgLen = 1,      .exp_cpl_op = MRC_ACK, .exp_dst = 0,   .exp_strm = 0, .exp_rd_dst = 0,   .exp_rd_strm = 0},
        {.name = "COYOTE SQ 09 dst 8, strm 1",    .op = 0x0A, .host = 1, .lst = 0, .offs = 32, .laddr = (1ull << 52) | (8ull << 48) | 0xFFFF, .len = 1, .imm = 0,
         .exp_op = 0xCA, .exp_msgLen = 1,      .exp_cpl_op = MRC_ACK, .exp_dst = 8,   .exp_strm = 1, .exp_rd_dst = 8,   .exp_rd_strm = 1},
    };

    // a work request, then its completion and its memory reads (first transmission and retransmission)
    void runSq(Checker& c, const SqTestCase& tc)
    {
        hls::stream<txMeta>     sq;
        hls::stream<workReq>    wr;
        hls::stream<workCpl>    cpl;
        hls::stream<ackMeta>    ack;
        hls::stream<memReadCmd> rd;
        hls::stream<memCmd>     cmd;
        const std::string n = tc.name;
        const uint16_t qpn = 0xBEEF;
        const uint64_t raddr = 0xFEDCBA9876543210ull;

        sq.write(txMeta((mrcOpCode) tc.op, qpn, tc.host, tc.lst, tc.offs, tc.laddr, raddr, tc.len, tc.imm));
        coyote_work_request(sq, wr);
        c.expect(n, "work requests", wr.size(), 1);
        const workReq r = wr.read();
        c.expect(n, "op_code", r.op_code, tc.exp_op);
        c.expect(n, "qpn",     r.qpn,     qpn);
        c.expect(n, "lst",     r.lst,     tc.lst);
        c.expect(n, "laddr",   r.laddr,   tc.laddr & 0xFFFFFFFFFFFFull);
        c.expect(n, "raddr",   r.raddr,   raddr);
        c.expect(n, "len",     r.len,     tc.len);
        c.expect(n, "msgLen",  r.msgLen,  tc.exp_msgLen);
        c.expect(n, "imm",     r.imm,     tc.imm);

        for (int err = 0; err < 2; ++err) {
            cpl.write(workCpl(r.qpn, r.lst, err, r.user));
            coyote_completion(cpl, ack);
            c.expect(n, "completions", ack.size(), 1);
            const ackMeta a = ack.read();
            c.expect(n, "cpl op_code", a.op_code, tc.exp_cpl_op);
            c.expect(n, "cpl qpn",     a.qpn,     qpn);
            c.expect(n, "cpl host",    a.host,    tc.host);
            c.expect(n, "cpl dst",     a.dst,     tc.exp_dst);
            c.expect(n, "cpl strm",    a.strm,    tc.exp_strm);
            c.expect(n, "cpl lst",     a.lst,     tc.lst);
            c.expect(n, "cpl err",     a.err,     err);
        }
        for (int retrans = 0; retrans < 2; ++retrans) {
            rd.write(memReadCmd(r.op_code, r.qpn, r.lst, r.laddr, r.len, retrans, r.user));
            coyote_mem_read(rd, cmd);
            c.expect(n, "read commands", cmd.size(), 1);
            const memCmd m = cmd.read();
            c.expect(n, "read op_code", m.op_code, tc.exp_op);
            c.expect(n, "read qpn",     m.qpn,     qpn);
            c.expect(n, "read lst",     m.lst,     tc.lst);
            c.expect(n, "read addr",    m.addr,    tc.laddr & 0xFFFFFFFFFFFFull);
            c.expect(n, "read dst",     m.dst,     tc.exp_rd_dst);
            c.expect(n, "read strm",    m.strm,    tc.exp_rd_strm);
            c.expect(n, "read len",     m.len,     tc.len);
            c.expect(n, "read actv",    m.actv,    !retrans);
            c.expect(n, "read host",    m.host,    0);
            c.expect(n, "read offs",    m.offs,    tc.offs);
        }
    }

    void runMemWrite(Checker& c)
    {
        hls::stream<memWriteCmd> wr;
        hls::stream<memCmd>      cmd;
        const std::string n = "COYOTE WR 01 write command";
        for (int lst = 0; lst < 2; ++lst) {
            wr.write(memWriteCmd(MRC_RDMA_WRITE_LAST, 0x1234, lst, (2ull << 52) | (9ull << 48) | 0x7FFFFFFFF000ull, 4096));
            coyote_mem_write(wr, cmd);
            c.expect(n, "commands", cmd.size(), 1);
            const memCmd m = cmd.read();
            c.expect(n, "op_code", m.op_code, MRC_RDMA_WRITE_LAST);
            c.expect(n, "qpn",     m.qpn,     0x1234);
            c.expect(n, "lst",     m.lst,     lst);
            c.expect(n, "addr",    m.addr,    0x7FFFFFFFF000ull);
            c.expect(n, "dst",     m.dst,     9);
            c.expect(n, "strm",    m.strm,    2);
            c.expect(n, "len",     m.len,     4096);
            c.expect(n, "actv",    m.actv,    1);
            c.expect(n, "host",    m.host,    1);
            c.expect(n, "offs",    m.offs,    0);
        }
    }

    struct QpTestCase
    {
        const char* name;
        uint64_t  vaddr;
        qpCmdType exp;
    };

    const QpTestCase qpTestCases[] = {
        {.name = "COYOTE QP 01 r_key",               .vaddr = 0xDEADBEEFULL,     .exp = QP_SET_RKEY},
        {.name = "COYOTE QP 02 remote psn",          .vaddr = 0xFEEDBEEFULL,     .exp = QP_SET_REMOTE_PSN},
        {.name = "COYOTE QP 03 post receives",       .vaddr = 0xCAFEBEEFULL,     .exp = QP_POST_RECV},
        {.name = "COYOTE QP 04 MR key",              .vaddr = 0xBEEFC0DEULL,     .exp = QP_MR_SET_KEY},
        {.name = "COYOTE QP 05 MR region",           .vaddr = 0xBEEFF00DULL,     .exp = QP_MR_SET_REGION},
        {.name = "COYOTE QP 06 LMR region",          .vaddr = 0xBEEF10CAULL,     .exp = QP_LMR_SET_REGION},
        {.name = "COYOTE QP 07 ack timeout",         .vaddr = 0xBEEF7140ULL,     .exp = QP_SET_ACK_TIMEOUT},
        // only the exact 48-bit value selects a command: neighbours and the same low 32 bits with upper bits set are a setup
        {.name = "COYOTE QP 08 setup 0",             .vaddr = 0,                 .exp = QP_SETUP},
        {.name = "COYOTE QP 09 setup 0x70000",       .vaddr = 0x70000,           .exp = QP_SETUP},
        {.name = "COYOTE QP 10 setup all ones",      .vaddr = 0xFFFFFFFFFFFFULL, .exp = QP_SETUP},
        {.name = "COYOTE QP 11 setup 0xDEADBEEE",    .vaddr = 0xDEADBEEEULL,     .exp = QP_SETUP},
        {.name = "COYOTE QP 12 setup 0x1DEADBEEF",   .vaddr = 0x1DEADBEEFULL,    .exp = QP_SETUP},
        {.name = "COYOTE QP 13 setup 0xFEEDBEF0",    .vaddr = 0xFEEDBEF0ULL,     .exp = QP_SETUP},
        {.name = "COYOTE QP 14 setup 0xCAFEBEEE",    .vaddr = 0xCAFEBEEEULL,     .exp = QP_SETUP},
        {.name = "COYOTE QP 15 setup 0x8000CAFEBEEF", .vaddr = 0x8000CAFEBEEFULL, .exp = QP_SETUP},
        {.name = "COYOTE QP 16 setup 0xBEEFC0DF",    .vaddr = 0xBEEFC0DFULL,     .exp = QP_SETUP},
        {.name = "COYOTE QP 17 setup 0xBEEFF00C",    .vaddr = 0xBEEFF00CULL,     .exp = QP_SETUP},
        {.name = "COYOTE QP 18 setup 0x1BEEF10CA",   .vaddr = 0x1BEEF10CAULL,    .exp = QP_SETUP},
        {.name = "COYOTE QP 19 setup 0xBEEF7141",    .vaddr = 0xBEEF7141ULL,     .exp = QP_SETUP},
        {.name = "COYOTE QP 20 Dynamic MPR",         .vaddr = 0xBEEFD1A9ULL,     .exp = QP_SET_DYNAMIC_MPR},
        {.name = "COYOTE QP 21 setup 0xBEEFD1A8",    .vaddr = 0xBEEFD1A8ULL,     .exp = QP_SETUP},
    };

    void runQp(Checker& c, const QpTestCase& tc, uint32_t r_key = 0x89AB1D6B)
    {
        hls::stream<qpContext> in;
        hls::stream<qpCmd>     out;
        const std::string n = tc.name;
        // the 24-bit QP number is not cut: qp_ctrl drops the ones out of range
        in.write(qpContext(READY_RECV, 0x010005, 0xFEDCBA, 0x987654, r_key, tc.vaddr));
        coyote_qp_command(in, out);
        c.expect(n, "commands", out.size(), 1);
        const qpCmd q = out.read();
        c.expect(n, "type", q.type, tc.exp);
        c.expect(n, "qpn",  q.qpn,  0x010005);
        switch (tc.exp) {
        case QP_SETUP:
            c.expect(n, "remote_psn", q.remote_psn, 0xFEDCBA);
            c.expect(n, "local_psn",  q.local_psn,  0x987654);
            c.expect(n, "key",        q.key,        0x89AB1D6B);
            break;
        case QP_SET_RKEY:
        case QP_MR_SET_KEY:
            c.expect(n, "key", q.key, 0x89AB1D6B);
            break;
        case QP_SET_REMOTE_PSN:
            c.expect(n, "remote_psn", q.remote_psn, 0xFEDCBA);
            break;
        case QP_POST_RECV:
            c.expect(n, "count", q.count, 0x89AB1D6B);
            break;
        case QP_MR_SET_REGION:
        case QP_LMR_SET_REGION:
            c.expect(n, "base", q.base, 0xFEDCBA987654ull);
            c.expect(n, "len",  q.len,  0x89AB1D6B);
            break;
        case QP_SET_ACK_TIMEOUT: // r_key[12:0] = 0x1D6B
            c.expect(n, "ackTimeout",    q.ackTimeout,    0x0B);
            c.expect(n, "linearRetries", q.linearRetries, 3);
            c.expect(n, "expRetries",    q.expRetries,    0x1D);
            break;
        case QP_SET_DYNAMIC_MPR:
            c.expect(n, "dynMpr", q.dynMpr, r_key & 1);
            break;
        }
    }
}

int runCoyoteTest()
{
    Checker c;
    for (const SqTestCase& tc : sqTestCases) { std::cout << "\n" << tc.name << "\n" << std::endl; runSq(c, tc); }
    runMemWrite(c);
    for (const QpTestCase& tc : qpTestCases) { std::cout << "\n" << tc.name << "\n" << std::endl; runQp(c, tc); }
    // only r_key[0] counts for Dynamic MPR
    runQp(c, {.name = "COYOTE QP 22 Dynamic MPR off", .vaddr = 0xBEEFD1A9ULL, .exp = QP_SET_DYNAMIC_MPR}, 0xFFFFFFFE);
    return c.failures;
}
