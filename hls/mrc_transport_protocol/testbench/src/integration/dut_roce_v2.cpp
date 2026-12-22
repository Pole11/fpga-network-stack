#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"
#include "util.hpp"

#include "rocev2/rocev2.hpp"
#include "mrc_transport_protocol/mrc_headers.hpp" // SackExHeader, to read the SACKs sent back

#ifndef __VITIS_HLS__ // uses the g++ rocev2_top (net_axis ports): make run only

// rocev2_top (the IP) with real IPv4/UDP frames: the WriteIMM completions of the transport must reach its
// m_axis_rx_imm_meta port, and the write commands must carry lst only on the packet that completes WriteIMMs.
// The frames get their ICRC from a second crc instance (INSTID 1), the same code the stack uses on TX.
// ECN through the IP layer: the IPv4 TOS of each frame must reach the transport (CE = SACK with m = SKIP), and every
// frame the stack sends back (ACK, SACK) must carry the control TOS (DSCP_CONTROL, not ECN capable, Table 7-8)

void rocev2_top(stream<net_axis<DATA_WIDTH> >& s_axis_rx_data, stream<net_axis<DATA_WIDTH> >& m_axis_tx_data,
                stream<txMeta>& s_axis_sq_meta, stream<ackMeta>& m_axis_rx_ack_meta, stream<immMeta>& m_axis_rx_imm_meta,
                stream<qpStateEvent>& m_axis_qp_state,
                stream<memCmd>& m_axis_mem_write_cmd, stream<memCmd>& m_axis_mem_read_cmd,
                stream<net_axis<DATA_WIDTH> >& m_axis_mem_write_data, stream<net_axis<DATA_WIDTH> >& s_axis_mem_read_data,
                stream<qpContext>& s_axis_qp_interface, stream<ifConnReq>& s_axis_qp_conn_interface, ap_uint<128> local_ip_address,
                ap_uint<16> local_udp_port,
#ifdef DBG_IBV
                stream<psnPkg>& m_axis_dbg_0, stream<psnPkg>& m_axis_dbg_1, stream<psnPkg>& m_axis_dbg_2,
#endif
                ap_uint<32>& regCrcDropPkgCount, ap_uint<32>& regInvalidPsnDropCount, ap_uint<32>& regRetransCount,
                ap_uint<32>& regIbvCountRx, ap_uint<32>& regIbvCountTx);

namespace
{
    const uint16_t QPN       = 3;
    const uint32_t FIRST_PSN = 0x100;

    struct Rocev2TestCase
    {
        const char* name;

        // input: a WRITE ONLY (ImmDt with MRC_RDMA_WRITE_ONLY_IMM), 64 bytes of payload
        uint8_t opcode;
        uint32_t psn;
        uint16_t rqmsn;
        uint32_t immDt;
        uint8_t tos;   // IPv4 TOS: DSCP[7:2] | ECN[1:0], CE = 0b11
        uint32_t dmalen = 64; // RETH DMA length, the payload is always 64 bytes: anything else is a length error (Table 6-14)

        // expected
        bool exp_lst;                  // lst of its write command
        std::vector<uint32_t> exp_imm; // ImmDt on m_axis_rx_imm_meta, in order, last = 1 only on the final one
        uint8_t exp_nak = 0;           // AETH syndrome of the NAK sent back instead of a SACK (nothing written), 0 = accepted
        bool exp_dropped = false;      // dropped silently: nothing written, nothing sent back
    };

    struct Rocev2TestBench
    {
        stream<net_axis<DATA_WIDTH> > rx_data, tx_data, mem_write_data, mem_read_data, frame, frame_icrc;
        stream<txMeta> sq_meta;
        stream<ackMeta> ack_meta;
        stream<immMeta> imm_meta;
        stream<qpStateEvent> qp_state;
        stream<memCmd> mem_write_cmd, mem_read_cmd;
        stream<qpContext> qp_interface;
        stream<ifConnReq> conn_interface;
#ifdef DBG_IBV
        stream<psnPkg> dbg_0, dbg_1, dbg_2;
#endif
        ap_uint<32> crcDrops = 0, icrcDrops = 0, psnDrops = 0, retrans = 0, rxCount = 0, txCount = 0;
        stream<net_axis<DATA_WIDTH> > unused_in, unused_out;

        void tickOneCycle()
        {
            rocev2_top(rx_data, tx_data, sq_meta, ack_meta, imm_meta, qp_state, mem_write_cmd, mem_read_cmd, mem_write_data, mem_read_data,
                       qp_interface, conn_interface, 0x0A000001, RDMA_DEFAULT_PORT,
#ifdef DBG_IBV
                       dbg_0, dbg_1, dbg_2,
#endif
                       crcDrops, psnDrops, retrans, rxCount, txCount);
            crc<DATA_WIDTH, 1>(unused_in, unused_out, frame, frame_icrc, icrcDrops);
            while (!frame_icrc.empty()) rx_data.write(frame_icrc.read());
        }
    };

    // IPv4 + UDP + BTH + METH + RETH [+ ImmDt] + payload, without ICRC (added by the crc instance)
    void sendFrame(Rocev2TestBench& tb, const Rocev2TestCase& tc)
    {
        std::vector<uint8_t> transport;
        appendNetworkOrder8(transport, tc.opcode);
        appendNetworkOrder8(transport, 0);          // se, m, PadCnt = 0 (64 bytes), tver
        appendNetworkOrder16(transport, 0xFFFF);    // P_Key
        appendNetworkOrder8(transport, 0);
        appendNetworkOrder24(transport, QPN);
        appendNetworkOrder8(transport, 1 << 7);     // a = 1
        appendNetworkOrder24(transport, tc.psn);
        appendNetworkOrder16(transport, tc.rqmsn);  // METH
        appendNetworkOrder16(transport, 0);
        appendNetworkOrder64(transport, 0x1000);    // RETH
        appendNetworkOrder32(transport, 0);
        appendNetworkOrder32(transport, tc.dmalen);
        if (tc.opcode == MRC_RDMA_WRITE_ONLY_IMM)
            appendNetworkOrder32(transport, tc.immDt);
        const std::vector<uint8_t> payload = buildWritePayload(64, tc.psn);
        transport.insert(transport.end(), payload.begin(), payload.end());

        const uint16_t udpLength = 8 + transport.size() + 4;
        std::vector<uint8_t> frame;
        appendNetworkOrder8(frame, 0x45);           // IPv4, 20-byte header
        appendNetworkOrder8(frame, tc.tos);
        appendNetworkOrder16(frame, 20 + udpLength);
        appendNetworkOrder32(frame, 0x00004000);    // id, don't fragment
        appendNetworkOrder8(frame, 64);             // TTL
        appendNetworkOrder8(frame, 17);             // UDP
        appendNetworkOrder16(frame, 0);             // checksum, filled below
        appendNetworkOrder32(frame, 0x0A000002);    // source IP
        appendNetworkOrder32(frame, 0x0A000001);    // destination IP
        uint32_t sum = 0;
        for (int i = 0; i < 20; i += 2) sum += (frame[i] << 8) | frame[i + 1];
        sum = (sum & 0xFFFF) + (sum >> 16);
        frame[10] = ~sum >> 8;
        frame[11] = ~sum;
        appendNetworkOrder16(frame, 0xC000);        // UDP source port (entropy)
        appendNetworkOrder16(frame, RDMA_DEFAULT_PORT);
        appendNetworkOrder16(frame, udpLength);
        appendNetworkOrder16(frame, 0);
        frame.insert(frame.end(), transport.begin(), transport.end());

        for (size_t i = 0; i < frame.size(); i += DATA_WIDTH / 8) {
            net_axis<DATA_WIDTH> word;
            word.data = 0;
            word.keep = 0;
            for (size_t b = 0; b < DATA_WIDTH / 8 && i + b < frame.size(); ++b) {
                word.data(b * 8 + 7, b * 8) = frame[i + b];
                word.keep[b] = 1;
            }
            word.last = i + DATA_WIDTH / 8 >= frame.size();
            tb.frame.write(word);
        }
    }

    bool runAndCheck(Rocev2TestBench& tb, const Rocev2TestCase& tc)
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << "] " << msg << std::endl;
            returnValue = false;
        };

        sendFrame(tb, tc);
        for (int c = 0; c < 500; ++c) tb.tickOneCycle();

        const bool accepted = !tc.exp_nak && !tc.exp_dropped;
        if (tb.mem_write_cmd.size() != (accepted ? 1u : 0u)) fail("expected " + std::to_string(accepted) + " write command(s), got " + std::to_string(tb.mem_write_cmd.size()));
        else if (accepted && tb.mem_write_cmd.read().lst != tc.exp_lst) fail(std::string("write command lst != ") + (tc.exp_lst ? "1" : "0"));

        if (tb.imm_meta.size() != tc.exp_imm.size())
            fail("expected " + std::to_string(tc.exp_imm.size()) + " WriteIMM completion(s), got " + std::to_string(tb.imm_meta.size()));
        for (size_t k = 0; k < tc.exp_imm.size() && !tb.imm_meta.empty(); ++k) {
            const immMeta m = tb.imm_meta.read();
            if (m.qpn != QPN || m.imm != tc.exp_imm[k] || m.last != (k + 1 == tc.exp_imm.size()))
                fail("completion " + std::to_string(k) + ": qpn " + std::to_string(m.qpn.to_uint()) + ", ImmDt " +
                     m.imm.to_string(16) + ", last " + std::to_string(m.last.to_uint()));
        }

        // frames sent back: IPv4 + UDP + BTH ... Every row is a Write with a = 1: accepted, exactly one SACK (7.5.2) with m = SKIP if
        // the Write was CE marked; with a length error, one NAK (AETH) with its PSN and no SACK. Everything sent is a control packet: control TOS
        const uint8_t tosControl = DSCP_CONTROL.to_uint() << 2;
        const bool ce = (tc.tos & 0x3) == 0x3;
        size_t frames = 0, sacks = 0, naks = 0;
        std::vector<uint8_t> f;
        while (!tb.tx_data.empty()) {
            const net_axis<DATA_WIDTH> w = tb.tx_data.read();
            for (int b = 0; b < DATA_WIDTH / 8; ++b)
                if (w.keep[b]) f.push_back(w.data(b * 8 + 7, b * 8).to_uint());
            if (!w.last) continue;
            ++frames;
            const std::string tag = "tx frame " + std::to_string(frames) + ": ";
            if (f.size() < 28 + 12 || f[0] != 0x45) fail(tag + "not an IPv4 / UDP / BTH frame");
            else {
                if (f[1] != tosControl)
                    fail(tag + "opcode " + std::to_string(f[28]) + ", TOS " + std::to_string(f[1]) + " != control " + std::to_string(tosControl));
                if (f[28] == MRC_SACK && f.size() >= 40 + SACK_SIZE / 8) {
                    ++sacks;
                    ap_uint<SACK_SIZE> raw = 0;
                    for (int b = 0; b < SACK_SIZE / 8; ++b) raw(8 * b + 7, 8 * b) = f[40 + b];
                    SackExHeader<DATA_WIDTH> h;
                    h.setRawHeader(raw);
                    if (h.getMark() != (ce ? SACK_M_SKIP : SACK_M_NONE))
                        fail(tag + "SACK m " + std::to_string(h.getMark().to_uint()) + ", the Write was " + (ce ? "" : "not ") + "CE marked");
                    if (h.getAckPsn() != tc.psn) fail(tag + "SACK ack_psn " + h.getAckPsn().to_string(16) + " is not the Write");
                }
                if (f[28] == MRC_ACK && f.size() >= 44 && (f[40] >> 5) == 0x3) { // AETH syndrome 011x xxxx: NAK
                    ++naks;
                    const uint32_t psn = (f[37] << 16) | (f[38] << 8) | f[39];
                    if (f[40] != tc.exp_nak) fail(tag + "NAK syndrome " + std::to_string(f[40]) + " != " + std::to_string(tc.exp_nak));
                    if (psn != tc.psn)       fail(tag + "NAK psn " + std::to_string(psn) + " is not the Write");
                }
            }
            f.clear();
        }
        if (sacks != (accepted ? 1u : 0u)) fail("expected " + std::to_string(accepted) + " SACK(s), got " + std::to_string(sacks) + " in " + std::to_string(frames) + " frame(s)");
        if (naks != (tc.exp_nak ? 1u : 0u)) fail("expected " + std::to_string(tc.exp_nak ? 1 : 0) + " NAK(s), got " + std::to_string(naks));
        if (tc.exp_dropped && frames != 0)  fail("dropped silently, but " + std::to_string(frames) + " frame(s) were sent back");

        while (!tb.mem_write_cmd.empty())  tb.mem_write_cmd.read();
        while (!tb.imm_meta.empty())       tb.imm_meta.read();
        while (!tb.mem_write_data.empty()) tb.mem_write_data.read();
        while (!tb.ack_meta.empty())       tb.ack_meta.read();
        return returnValue;
    }

    const Rocev2TestCase rocev2TestCases[] = {
        // TOS 0x02: ECT(0), DSCP 0, what an MRC sender puts on data
        {.name = "ROCEV2 01 WriteIMM",              .opcode = MRC_RDMA_WRITE_ONLY_IMM, .psn = FIRST_PSN,     .rqmsn = 1, .immDt = 0xCAFE0001, .tos = 0x02, .exp_lst = true,  .exp_imm = {0xCAFE0001}},
        {.name = "ROCEV2 02 plain Write",           .opcode = MRC_RDMA_WRITE_ONLY,     .psn = FIRST_PSN + 1, .rqmsn = 0, .immDt = 0,          .tos = 0x02, .exp_lst = false, .exp_imm = {}},
        // out of order: RQMSN 3 is held behind the hole at FIRST_PSN + 2, which then releases both
        {.name = "ROCEV2 03 WriteIMM held",         .opcode = MRC_RDMA_WRITE_ONLY_IMM, .psn = FIRST_PSN + 3, .rqmsn = 3, .immDt = 0xCAFE0003, .tos = 0x02, .exp_lst = false, .exp_imm = {}},
        {.name = "ROCEV2 04 WriteIMM closes hole",  .opcode = MRC_RDMA_WRITE_ONLY_IMM, .psn = FIRST_PSN + 2, .rqmsn = 2, .immDt = 0xCAFE0002, .tos = 0x02, .exp_lst = true,  .exp_imm = {0xCAFE0002, 0xCAFE0003}},
        // ECN marked by a switch on the way: CE (0b11) reaches the transport through IPv4 and UDP, alone or under a DSCP.
        // ECT(1) with the same DSCP is not CE
        {.name = "ROCEV2 05 Write CE",              .opcode = MRC_RDMA_WRITE_ONLY,     .psn = FIRST_PSN + 4, .rqmsn = 0, .immDt = 0,          .tos = 0x03, .exp_lst = false, .exp_imm = {}},
        {.name = "ROCEV2 06 Write DSCP 46 ECT(1)",  .opcode = MRC_RDMA_WRITE_ONLY,     .psn = FIRST_PSN + 5, .rqmsn = 0, .immDt = 0,          .tos = 0xB9, .exp_lst = false, .exp_imm = {}},
        {.name = "ROCEV2 07 WriteIMM DSCP 46 CE",   .opcode = MRC_RDMA_WRITE_ONLY_IMM, .psn = FIRST_PSN + 6, .rqmsn = 4, .immDt = 0xCAFE0004, .tos = 0xBB, .exp_lst = true,  .exp_imm = {0xCAFE0004}},
        // length error (DMA length 100, 64 bytes of payload): NAK Invalid Request with control TOS, no SACK even with CE, QP to ERROR.
        // The next correct Write is dropped silently
        {.name = "ROCEV2 08 Write length error CE", .opcode = MRC_RDMA_WRITE_ONLY,     .psn = FIRST_PSN + 7, .rqmsn = 0, .immDt = 0,          .tos = 0x03, .dmalen = 100,
         .exp_lst = false, .exp_imm = {}, .exp_nak = 0x61},
        {.name = "ROCEV2 09 Write, QP in ERROR",    .opcode = MRC_RDMA_WRITE_ONLY,     .psn = FIRST_PSN + 8, .rqmsn = 0, .immDt = 0,          .tos = 0x02,
         .exp_lst = false, .exp_imm = {}, .exp_dropped = true},
    };
} // namespace

int runRocev2Test()
{
    Rocev2TestBench tb;

    tb.qp_interface.write(qpContext(READY_RECV, QPN, 0x500, FIRST_PSN, 0x1234, 0));
    tb.qp_interface.write(qpContext(READY_RECV, QPN, 0, 0, 16, 0xCAFEBEEF)); // post 16 receives: every WriteIMM completion consumes one
    tb.conn_interface.write(ifConnReq(QPN, 0x22, 0x0A000002, RDMA_DEFAULT_PORT));
    for (int c = 0; c < 50; ++c) tb.tickOneCycle();

    int failures = 0;
    for (const Rocev2TestCase& tc : rocev2TestCases) {
        std::cout << "\n" << tc.name << "\n" << std::endl;
        failures += !runAndCheck(tb, tc);
    }

    // a frame with a bad ICRC would be dropped silently and the rows above would fail for the wrong reason
    if (tb.crcDrops != 0) {
        std::cerr << "[FAIL] " << tb.crcDrops.to_uint() << " frame(s) dropped for a bad ICRC" << std::endl;
        ++failures;
    }
    return failures;
}
#else
int runRocev2Test() { return 0; }
#endif