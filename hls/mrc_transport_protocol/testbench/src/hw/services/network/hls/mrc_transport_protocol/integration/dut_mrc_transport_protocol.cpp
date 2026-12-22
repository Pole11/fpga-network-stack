#include <cstdint>
#include <algorithm>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <fstream>
#include <iomanip>
#include <map>

#include "rocev2_config.hpp"
#include "util.hpp"
#include "tests.hpp"
#include "mrc_transport_protocol_top.hpp"
#include "mrc_transport_protocol_integration_test_cases.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/mrc_transport_protocol.hpp"
#include "mrc_transport_protocol/mrc_headers.hpp"
// todo: also add send queues and receive queues

namespace
{

    struct MrcTransportProtocolTestBench
    {
        hls::stream<ipUdpMeta> rx_meta;
        hls::stream<net_axis<DATA_WIDTH> > rx_data;
        hls::stream<ipUdpMeta> tx_meta;
        hls::stream<net_axis<DATA_WIDTH> > tx_data;
        hls::stream<txMeta> sq_meta;
        hls::stream<ackMeta> rx_ack_meta;
        hls::stream<immMeta> rx_imm_meta;
        hls::stream<qpStateEvent> qp_state;
        std::map<uint16_t, bool> hostQpError; // what the host knows from qp_state: QPN -> in ERROR
        hls::stream<memCmd> mem_write_cmd;
        hls::stream<memCmd> mem_read_cmd;
        hls::stream<net_axis<DATA_WIDTH> > mem_write_data;
        hls::stream<net_axis<DATA_WIDTH> > mem_read_data;
        hls::stream<qpContext> qp_interface;
        hls::stream<ifConnReq> qp_connection_interface;
#ifdef DBG_IBV
        hls::stream<psnPkg> debug_0;
        hls::stream<psnPkg> debug_1;
        hls::stream<psnPkg> debug_2;
#endif
        ap_uint<32> invalid_psn_drop_count = 0;
        ap_uint<32> retransmit_count = 0;
        ap_uint<32> ibv_rx_count = 0;
        ap_uint<32> ibv_tx_count = 0;

        void tickOneCycle();
    };

    void MrcTransportProtocolTestBench::tickOneCycle()
    {
        // local memory for the requestor: every read command is answered right away with cmd.len zero bytes
        while (!mem_read_cmd.empty()) {
            const memCmd cmd = mem_read_cmd.read();
            for (uint32_t byteIndex = 0; byteIndex < cmd.len; byteIndex += DATA_WIDTH / 8) {
                net_axis<DATA_WIDTH> word;
                word.data = 0;
                word.keep = 0;
                for (uint32_t bit = 0; bit < std::min<uint32_t>(DATA_WIDTH / 8, cmd.len - byteIndex); ++bit) word.keep[bit] = 1;
                word.last = byteIndex + DATA_WIDTH / 8 >= cmd.len;
                mem_read_data.write(word);
            }
        }

        mrc_transport_protocol_top(
            rx_meta, rx_data,
            tx_meta, tx_data,
            sq_meta,
            rx_ack_meta,
            rx_imm_meta,
            qp_state,
            mem_write_cmd, mem_read_cmd,
            mem_write_data, mem_read_data,
            qp_interface, qp_connection_interface,
#ifdef DBG_IBV
            debug_0, debug_1, debug_2,
#endif
            invalid_psn_drop_count, retransmit_count, ibv_rx_count, ibv_tx_count
        );
#ifdef DBG_IBV
        psnPkg debug_packet;
        while (!debug_0.empty()) debug_0.read(debug_packet);
        while (!debug_1.empty()) debug_1.read(debug_packet);
        while (!debug_2.empty()) debug_2.read(debug_packet);
#endif
    }

    std::vector<uint8_t> buildWritePacket(const WriteTestCase& testCase)
    {
        std::vector<uint8_t> packet;

        // BTH
        appendNetworkOrder8(packet, testCase.opcode);
        const uint8_t pad = (4 - testCase.payload.size() % 4) % 4;
        appendNetworkOrder8(packet, pad << 4); // se=0, m=0, PadCnt[5:4], tver=0
        appendNetworkOrder16(packet, testCase.p_key);
        appendNetworkOrder8(packet, 0); // var-res
        appendNetworkOrder24(packet, testCase.dqp);
        appendNetworkOrder8(packet, (testCase.a << 7) | (testCase.R << 6) | (testCase.rtx << 5) | (testCase.ts << 4)); // a, R, rtx, ts
        appendNetworkOrder24(packet, testCase.psn);

        // METH
        appendNetworkOrder16(packet, testCase.rqmsn);    // RQMSN
        appendNetworkOrder16(packet, testCase.msn);

        // [TSETH]
        if (testCase.ts) {
            appendNetworkOrder16(packet, testCase.tx_timestamp);
            appendNetworkOrder16(packet, (testCase.tsr << 15) | (testCase.ftype & 0xF));
        }

        // RETH
        appendNetworkOrder64(packet, testCase.va);
        appendNetworkOrder32(packet, testCase.r_key);
        appendNetworkOrder32(packet, testCase.dmalen);

        // ImmDt
        if (testCase.opcode == MRC_RDMA_WRITE_LAST_IMM || testCase.opcode == MRC_RDMA_WRITE_ONLY_IMM)
            appendNetworkOrder32(packet, testCase.immDt);

        // payload
        packet.insert(packet.end(), testCase.payload.begin(), testCase.payload.end());
        packet.insert(packet.end(), pad, 0); // pad bytes because ICRC is 4 byte aligned
        return packet;
    }

    std::vector<uint8_t> buildAckPacket(const AckTestCase& testCase)
    {
        std::vector<uint8_t> packet;

        // BTH
        appendNetworkOrder8(packet, testCase.opcode);
        appendNetworkOrder8(packet, 0); // pad and tver=0
        appendNetworkOrder16(packet, testCase.p_key);
        appendNetworkOrder8(packet, 0); // var-res
        appendNetworkOrder24(packet, testCase.dqp);
        appendNetworkOrder8(packet, (testCase.a << 7) | (testCase.R << 6) | (testCase.rtx << 5) | (testCase.ts << 4)); // a, R, rtx, ts
        appendNetworkOrder24(packet, testCase.psn);

        // AETH
        appendNetworkOrder8(packet, testCase.syndrome);
        appendNetworkOrder24(packet, testCase.msn);
        return packet;
    }

    std::vector<uint8_t> buildSackPacket(const SackTestCase& testCase)
    {
        std::vector<uint8_t> packet;

        // BTH
        appendNetworkOrder8(packet, testCase.opcode);
        appendNetworkOrder8(packet, 0); // pad and tver=0
        appendNetworkOrder16(packet, testCase.p_key);
        appendNetworkOrder8(packet, 0); // var-res
        appendNetworkOrder24(packet, testCase.dqp);
        appendNetworkOrder8(packet, (testCase.a << 7) | (testCase.R << 6) | (testCase.rtx << 5) | (testCase.ts << 4)); // a, R, rtx, ts
        appendNetworkOrder24(packet, testCase.psn);

        // SETH
        appendNetworkOrder16(packet, ((testCase.m & 0x3) << 5) | ((testCase.pr & 0x1) << 1)); // type, nh, m, r, r, r, pr, r
        appendNetworkOrder16(packet, static_cast<uint16_t>(testCase.ack_psn_offset));
        appendNetworkOrder32(packet, testCase.entropy);
        appendNetworkOrder16(packet, testCase.spdcid);
        appendNetworkOrder16(packet, testCase.dpdcid);
        appendNetworkOrder8(packet, 0); // res
        appendNetworkOrder24(packet, testCase.cack_psn);
        appendNetworkOrder8(packet, (testCase.cc_type << 4) | (testCase.cc_fl & 0xF));
        appendNetworkOrder8(packet, testCase.mpr);
        appendNetworkOrder16(packet, static_cast<uint16_t>(testCase.sack_offset));
        appendNetworkOrder64(packet, testCase.sack_bitmap);

        // CC_STATE (cc_type 0)
        appendNetworkOrder16(packet, testCase.tx_timestamp);
        appendNetworkOrder16(packet, testCase.ooo_count & 0x7FFF); // r, ooo_count
        appendNetworkOrder8(packet, (testCase.r_c << 7) | (testCase.rcv_cwnd_pen & 0x7F));
        appendNetworkOrder24(packet, testCase.rcvd_bytes);
        return packet;
    }

    std::vector<uint8_t> buildNackPacket(const NackTestCase& testCase)
    {
        std::vector<uint8_t> packet;

        // BTH
        appendNetworkOrder8(packet, testCase.opcode);
        appendNetworkOrder8(packet, 0); // pad and tver=0
        appendNetworkOrder16(packet, testCase.p_key);
        appendNetworkOrder8(packet, 0); // var-res
        appendNetworkOrder24(packet, testCase.dqp);
        appendNetworkOrder8(packet, (testCase.a << 7) | (testCase.R << 6) | (testCase.rtx << 5) | (testCase.ts << 4)); // a, R, rtx, ts
        appendNetworkOrder24(packet, testCase.psn);

        // NETH
        appendNetworkOrder16(packet, 0); // type, nh, reserved
        appendNetworkOrder8(packet, testCase.nack_reason);
        appendNetworkOrder8(packet, testCase.vendor_info);
        appendNetworkOrder32(packet, testCase.entropy);
        appendNetworkOrder16(packet, testCase.spdcid);
        appendNetworkOrder16(packet, testCase.dpdcid);
        appendNetworkOrder8(packet, 0); // res
        appendNetworkOrder24(packet, testCase.nack_psn);
        appendNetworkOrder8(packet, (testCase.cc_type << 4) | (testCase.cc_fl & 0xF));
        appendNetworkOrder8(packet, 0); // reserved
        appendNetworkOrder16(packet, testCase.tx_timestamp);
        return packet;
    }

    std::vector<uint8_t> buildProbePacket(const ProbeTestCase& testCase)
    {
        std::vector<uint8_t> packet;

        // BTH
        appendNetworkOrder8(packet, testCase.opcode);
        appendNetworkOrder8(packet, 0); // pad and tver=0
        appendNetworkOrder16(packet, testCase.p_key);
        appendNetworkOrder8(packet, 0); // var-res
        appendNetworkOrder24(packet, testCase.dqp);
        appendNetworkOrder8(packet, (testCase.a << 7) | (testCase.R << 6) | (testCase.rtx << 5) | (testCase.ts << 4)); // a, R, rtx, ts
        appendNetworkOrder24(packet, testCase.psn);

        // PETH
        appendNetworkOrder24(packet, 0); // type, nh, reserved, reserved
        appendNetworkOrder8(packet, testCase.vendor_info);
        appendNetworkOrder16(packet, testCase.probe_id);
        appendNetworkOrder16(packet, 0); // reserved
        appendNetworkOrder16(packet, testCase.spdcid);
        appendNetworkOrder16(packet, testCase.dpdcid);
        appendNetworkOrder16(packet, testCase.tx_timestamp);
        appendNetworkOrder16(packet, (testCase.tsr << 15) | (testCase.ftype & 0xF));
        return packet;
    }

    std::vector<uint8_t> buildEndpointReqPacket(const EndpointReqTestCase& testCase)
    {
        std::vector<uint8_t> packet;

        // BTH
        appendNetworkOrder8(packet, testCase.opcode);
        appendNetworkOrder8(packet, 0); // pad and tver=0
        appendNetworkOrder16(packet, testCase.p_key);
        appendNetworkOrder8(packet, 0); // var-res
        appendNetworkOrder24(packet, testCase.dqp);
        appendNetworkOrder8(packet, (testCase.a << 7) | (testCase.R << 6) | (testCase.rtx << 5) | (testCase.ts << 4)); // a, R, rtx, ts
        appendNetworkOrder24(packet, testCase.psn);

        // ERTH
        appendNetworkOrder16(packet, testCase.op & 0x3); // type, nh, reserved, op
        appendNetworkOrder8(packet, 0); // reserved
        appendNetworkOrder8(packet, testCase.vendor_info);
        appendNetworkOrder32(packet, testCase.port_status_mask);
        appendNetworkOrder32(packet, 0); // reserved
        appendNetworkOrder16(packet, testCase.tx_timestamp);
        appendNetworkOrder16(packet, (testCase.tsr << 15) | (testCase.ftype & 0xF));
        return packet;
    }

    std::vector<uint8_t> buildEndpointResPacket(const EndpointResTestCase& testCase)
    {
        std::vector<uint8_t> packet;

        // BTH
        appendNetworkOrder8(packet, testCase.opcode);
        appendNetworkOrder8(packet, 0); // pad and tver=0
        appendNetworkOrder16(packet, testCase.p_key);
        appendNetworkOrder8(packet, 0); // var-res
        appendNetworkOrder24(packet, testCase.dqp);
        appendNetworkOrder8(packet, (testCase.a << 7) | (testCase.R << 6) | (testCase.rtx << 5) | (testCase.ts << 4)); // a, R, rtx, ts
        appendNetworkOrder24(packet, testCase.psn);

        // EETH
        appendNetworkOrder16(packet, (testCase.op & 0x3) << 2); // type, nh, r, op, r
        appendNetworkOrder16(packet, 0); // reserved
        for (int i = 0; i < 6; ++i) appendNetworkOrder32(packet, 0); // reserved
        appendNetworkOrder16(packet, testCase.tx_timestamp);
        appendNetworkOrder16(packet, 0); // reserved
        appendNetworkOrder32(packet, 0); // reserved
        return packet;
    }

    // IP TOS of each transmitted packet (Table 7-8): control packets (ACK, NAK, SACK) in the control class and not ECN capable,
    // data (first transmissions and retransmissions) ECT(0) so that a switch can mark it CE (7.5.5.1). The DSCP values are the
    // DUT's (they must match the switch configuration), the ECN bits and which class each packet gets are what is checked
    const uint8_t TOS_CONTROL = (DSCP_CONTROL.to_uint()        << 2) | 0x0;
    const uint8_t TOS_DATA    = (DSCP_NO_TRIM.to_uint()        << 2) | 0x2;
    const uint8_t TOS_RETX    = (DSCP_TRIMMABLE_RETX.to_uint() << 2) | 0x2;
    // TOS of a received packet: ECT(0) like the DUT sends, CE when a switch marked it
    uint8_t rxTos(bool ce) { return (DSCP_NO_TRIM.to_uint() << 2) | (ce ? 0x3 : 0x2); }
    std::string hexTos(uint8_t t) { std::ostringstream o; o << "0x" << std::hex << (unsigned) t; return o.str(); }

    // every SACK (0xDC) sent during the current group, with its tx_meta: checked by checkGroupSacks at the end of the group
    struct WireSack { std::vector<uint8_t> p; ipUdpMeta meta; };
    std::vector<WireSack> groupSacks;

    // NACK on the wire (7.5.3, Table 7-16): [BTH][NETH], 32 bytes, UDP length 12 + 20 + 4 (ICRC) unless it reports a trimmed packet.
    // BTH.psn = nack_psn = the PSN of the write, BTH.rtx copied from it, NETH reflects its entropy and TSETH tx_timestamp (cc_type 2)
    template <typename Fail>
    void checkNackOnWire(const std::vector<uint8_t>& p, const ipUdpMeta& meta, const WriteTestCase& tc, Fail fail)
    {
        auto hex = [](uint64_t v) { std::ostringstream o; o << "0x" << std::hex << v; return o.str(); };
        if (p.size() != 12 + NETH_SIZE / 8) { fail("NACK length " + std::to_string(p.size()) + " != 32"); return; }
        if (meta.length != 12 + NETH_SIZE / 8 + 4) fail("NACK tx_meta length " + std::to_string(meta.length.to_uint()) + " != 36");
        if (meta.udpLenOverride != 0)              fail("NACK UDP length override " + std::to_string(meta.udpLenOverride.to_uint()) + " on a packet that was not trimmed");

        ap_uint<NETH_SIZE> raw = 0;
        for (int b = 0; b < NETH_SIZE / 8; ++b) raw(8 * b + 7, 8 * b) = p[12 + b];
        NackExHeader<DATA_WIDTH> h;
        h.setRawHeader(raw);

        const uint32_t local  = tc.dqp & 0xFFFF;
        const uint32_t remote = (REMOTE_QPN + local - RSP_QP_0) & 0xFFFF;
        const uint32_t bthDqp = (p[5] << 16) | (p[6] << 8) | p[7];
        const uint32_t bthPsn = (p[9] << 16) | (p[10] << 8) | p[11];
        const bool     bthA   = p[8] >> 7 & 1;
        const bool     bthRtx = p[8] >> 5 & 1;
        if (bthDqp != remote)                        fail("NACK BTH dqp " + hex(bthDqp) + " != remote QPN " + hex(remote));
        if (bthPsn != tc.psn)                        fail("NACK BTH psn " + hex(bthPsn) + " != " + hex(tc.psn));
        if (bthA)                                    fail("NACK BTH a = 1");
        if (bthRtx != (tc.rtx != 0))                 fail("NACK BTH rtx " + std::to_string(bthRtx) + " != " + std::to_string(tc.rtx));
        if (h.getNackReason() != tc.exp_nack)        fail("NACK reason " + hex(h.getNackReason().to_uint()) + " != " + hex(tc.exp_nack));
        if (h.getVendorInfo() != 0)                  fail("NACK vendor_info " + hex(h.getVendorInfo().to_uint()));
        if (h.getEntropy() != REMOTE_UDP_PORT)       fail("NACK entropy " + hex(h.getEntropy().to_uint()) + " != UDP source port");
        if (h.getSpdcid() != remote)                 fail("NACK spdcid " + hex(h.getSpdcid().to_uint()) + " != remote (requestor) QPN " + hex(remote));
        if (h.getDpdcid() != local)                  fail("NACK dpdcid " + hex(h.getDpdcid().to_uint()) + " != local QPN " + hex(local));
        if (h.getNackPsn() != tc.psn)                fail("NACK nack_psn " + hex(h.getNackPsn().to_uint()) + " != " + hex(tc.psn));
        if (h.getCcType() != MRC_CC_TYPE_TS)         fail("NACK cc_type " + hex(h.getCcType().to_uint()));
        if (h.getCcFlags() != 0)                     fail("NACK cc_fl " + hex(h.getCcFlags().to_uint()));
        if (h.getTxTimestamp() != (tc.ts ? tc.tx_timestamp : 0)) fail("NACK tx_timestamp " + hex(h.getTxTimestamp().to_uint()));
    }

    // completions in error of the writes flushed when a requestor QP enters ERROR: the last n of the REQ_WRITES it sent, in posted order
    template <typename Fail>
    void checkFlushed(MrcTransportProtocolTestBench& tb, uint32_t dqp, uint32_t n, Fail fail)
    {
        const uint32_t lastSent = ((dqp == REQ_QP_4 ? REQ_PSN_F : REQ_PSN) + REQ_WRITES - 1) & 0xFFFFFF;
        uint32_t got = 0;
        while (!tb.rx_ack_meta.empty() && got < n) {
            const ackMeta m = tb.rx_ack_meta.read();
            const uint32_t expPsn = (lastSent - n + 1 + got) & 0xFFFFFF;
            ++got;
            if (m.op_code != MRC_ACK)    fail("flushed completion opcode " + std::to_string((unsigned)m.op_code) + " != MRC_ACK");
            if (m.qpn != (dqp & 0xFFFF)) fail("flushed completion qpn " + std::to_string(m.qpn.to_uint()) + " != " + std::to_string(dqp & 0xFFFF));
            if (m.dst != (expPsn & 0xF)) fail("flushed completion of psn[3:0] " + std::to_string(m.dst.to_uint()) + ", expected psn " + std::to_string(expPsn));
            if (m.lst != 1)              fail("flushed completion lst is 0, every posted write has lst = 1");
            if (m.err != 1)              fail("flushed completion without err");
        }
        if (got != n) fail("expected " + std::to_string(n) + " completion(s) in error, got " + std::to_string(got));
    }

    bool checkWriteProcessed(MrcTransportProtocolTestBench& tb, const WriteTestCase& tc)
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << " psn=" << std::hex << tc.psn << "] " << msg << std::endl;            returnValue = false;
        };

        // populate memory commands: an accepted row owns exactly one, a rejected row owns none
        std::vector<memCmd> memoryCommands;
        const size_t maxCmds = (tc.exp_accepted && !tc.payload.empty()) ? 1 : 0;
        while (!tb.mem_write_cmd.empty() && memoryCommands.size() < maxCmds)
            memoryCommands.push_back(tb.mem_write_cmd.read());

        // memory data: an accepted row owns the words up to and including the first last
        std::vector<uint8_t> memBytes;
        bool isLastData = false,
            memLastNotFinal = false;
        while (maxCmds == 1 && !tb.mem_write_data.empty()) {
            net_axis<DATA_WIDTH> word = tb.mem_write_data.read();

            if (isLastData) memLastNotFinal = true;      // data after last word, it should be empty!

            for (size_t bit = 0; bit < DATA_WIDTH / 8; ++bit)
                if (word.keep[bit]) memBytes.push_back(static_cast<uint8_t>(word.data(bit * 8 + 7, bit * 8).to_uint()));

            isLastData |= (word.last == 1);
            if (word.last == 1) break; // rest belongs to the next packet
        }

        // tx packets: a row expecting an ACK (or a NACK) owns everything up to and including that ACK (NACK), e.g. SACKs before it
        const unsigned claim = tc.exp_ack ? MRC_ACK : tc.exp_nack ? MRC_NACK : 0;
        std::vector<std::vector<uint8_t>> txPkts;
        std::vector<ipUdpMeta> txMetas;
        std::vector<uint8_t> cur;
        while (claim && !tb.tx_data.empty()) {
            net_axis<DATA_WIDTH> word = tb.tx_data.read();
            for (size_t bit = 0; bit < DATA_WIDTH / 8; ++bit)
                if (word.keep[bit]) cur.push_back(static_cast<uint8_t>(word.data(bit * 8 + 7, bit * 8).to_uint()));
            if (word.last) {
                const bool claimed = !cur.empty() && cur[0] == claim;
                txPkts.push_back(cur);
                cur.clear();
                if (claimed) break;
            }
        }

        // keep tx_meta aligned with tx_data: one meta per packet consumed
        for (size_t i = 0; i < txPkts.size() && !tb.tx_meta.empty(); ++i) {
            const ipUdpMeta m = tb.tx_meta.read();
            txMetas.push_back(m);
            if (m.tos != TOS_CONTROL) fail("tx opcode " + hexTos(txPkts[i].empty() ? 0 : txPkts[i][0]) + ": TOS " + hexTos(m.tos) + " != control " + hexTos(TOS_CONTROL));
            if (!txPkts[i].empty() && txPkts[i][0] == MRC_SACK) groupSacks.push_back({txPkts[i], m});
        }

        if (tc.exp_accepted) {
            // memory command
            // lst = 1 only on the packet that completes WriteIMMs
            const bool isLast = !tc.exp_imm.empty();
            if (memoryCommands.size() != maxCmds) {
                fail("expected exactly " + std::to_string(maxCmds) + " memCmd, got " + std::to_string(memoryCommands.size()));
            } else if (maxCmds == 1) {
                const memCmd& c = memoryCommands[0];
                if (c.op_code != tc.opcode)                    fail("memCmd opcode " + std::to_string((unsigned)c.op_code) + " != " + std::to_string(tc.opcode));
                if (c.qpn != (tc.dqp & 0xFFFF))                fail("memCmd qpn " + std::to_string(c.qpn.to_uint()) + " != " + std::to_string(tc.dqp & 0xFFFF));
                if (c.addr != (tc.va & 0xFFFFFFFFFFFFULL))     fail("memCmd addr 0x" + [&]{ std::ostringstream s; s << std::hex << c.addr.to_uint64() << " != 0x" << (tc.va & 0xFFFFFFFFFFFFULL); return s.str(); }());
                if (c.len != tc.payload.size())                fail("memCmd len " + std::to_string(c.len.to_uint()) + " != " + std::to_string(tc.payload.size()));
                if ((c.lst == 1) != isLast)                    fail(std::string("memCmd lst=") + std::to_string(c.lst.to_uint()) + " but the packet completes " + std::to_string(tc.exp_imm.size()) + " WriteIMM(s)");
            }

            // payload on the memory data stream
            if (memBytes != tc.payload) {
                fail("memory payload mismatch: got " + std::to_string(memBytes.size()) + " bytes, expected " + std::to_string(tc.payload.size()));
                for (size_t i = 0; i < std::min(memBytes.size(), tc.payload.size()); ++i)
                    if (memBytes[i] != tc.payload[i]) {
                        fail("first differing byte at offset " + std::to_string(i) + ": got " + std::to_string(memBytes[i]) + ", expected " + std::to_string(tc.payload[i]));
                        break;
                    }
            }
            if (!tc.payload.empty() && !isLastData) fail("mem_write_data never asserted last");
            if (memLastNotFinal)                    fail("mem_write_data has words after the last word");
        }


        // WriteIMM completions released by this packet: one per expected ImmDt, in order, last = 1 only on the final one
        for (size_t k = 0; k < tc.exp_imm.size(); ++k) {
            const uint32_t imm = tc.exp_imm[k];
            if (tb.rx_imm_meta.empty()) {
                fail("missing WriteIMM completion with ImmDt 0x" + [&]{ std::ostringstream s; s << std::hex << imm; return s.str(); }());
                break;
            }
            const immMeta m = tb.rx_imm_meta.read();
            if (m.qpn != (tc.dqp & 0xFFFF))           fail("completion qpn " + std::to_string(m.qpn.to_uint()) + " != " + std::to_string(tc.dqp & 0xFFFF));
            if (m.imm != imm)                         fail("completion ImmDt 0x" + [&]{ std::ostringstream s; s << std::hex << m.imm.to_uint() << " != 0x" << imm; return s.str(); }());
            if (m.last != (k + 1 == tc.exp_imm.size())) fail("completion " + std::to_string(k) + " last=" + std::to_string(m.last.to_uint()));
            // a zero-length packet has no memCmd, so no write completion: its ImmDts must tell the shell not to wait for one
            if (m.nodata != tc.payload.empty())         fail("completion " + std::to_string(k) + " nodata=" + std::to_string(m.nodata.to_uint()));
        }

        // ACK / NACK on the network TX side (checked for accepted and rejected rows, e.g. re-ACKed duplicates)
        size_t acks = 0, nacks = 0;
        for (size_t i = 0; i < txPkts.size(); ++i) {
            const std::vector<uint8_t>& p = txPkts[i];
            if (p.size() < 12) { fail("short tx packet"); continue; }
            if (p[0] == MRC_ACK) {
                ++acks;
                if (p.size() == 16) {
                    const uint32_t psn = (p[9] << 16) | (p[10] << 8) | p[11];
                    const uint32_t msn = (p[13] << 16) | (p[14] << 8) | p[15];
                    if (psn != tc.exp_cack_psn) fail("ACK psn " + std::to_string(psn) + " != exp_cack_psn " + std::to_string(tc.exp_cack_psn));

                    const uint8_t expSyndrome = tc.exp_syndrome ? tc.exp_syndrome : 0x1f;
                    if (p[12] != expSyndrome) fail("ACK syndrome 0x" + [&]{ std::ostringstream s; s << std::hex << (unsigned)p[12] << " != 0x" << (unsigned)expSyndrome; return s.str(); }());                    if (msn != tc.exp_ack_msn)  fail("ACK msn " + std::to_string(msn) + " != " + std::to_string(tc.exp_ack_msn));
                } else fail("ACK is not 16 bytes");
            } else if (p[0] == MRC_NACK) {
                ++nacks;
                checkNackOnWire(p, i < txMetas.size() ? txMetas[i] : ipUdpMeta(), tc, fail);
            } else if (p[0] != MRC_SACK) {
                fail("unexpected tx opcode " + std::to_string(p[0]));   // a SACK (0xDC) is allowed in MRC
            }
        }
        if (acks != (tc.exp_ack ? 1u : 0u)) fail("expected " + std::to_string(tc.exp_ack ? 1 : 0) + " ACK(s), got " + std::to_string(acks));
        if (nacks != (tc.exp_nack ? 1u : 0u)) fail("expected " + std::to_string(tc.exp_nack ? 1 : 0) + " NACK(s), got " + std::to_string(nacks));

        // host view of the QP state (qp_state): a NAK that moves the QP to ERROR (Invalid Request, Remote Access, Remote
        // Operational) must have told the host, and a QP that ACKs normally must not be in ERROR for the host (a QP set up again
        // after an error must have been reported as such)
        while (!tb.qp_state.empty()) {
            const qpStateEvent ev = tb.qp_state.read();
            tb.hostQpError[ev.qpn] = ev.error;
        }
        const uint16_t qpn = tc.dqp & 0xFFFF;
        if (tc.exp_ack && tc.exp_syndrome >= 0x61 && tc.exp_syndrome <= 0x63 && !tb.hostQpError[qpn])
            fail("host not told that QPN " + std::to_string(qpn) + " entered ERROR");
        if (tc.exp_ack && tc.exp_syndrome == 0 && tb.hostQpError[qpn])
            fail("host still sees QPN " + std::to_string(qpn) + " in ERROR, but it ACKs");

        return returnValue;
    }

    bool checkAckProcessed(MrcTransportProtocolTestBench& tb, const AckTestCase& tc) 
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << " psn=" << std::hex << tc.psn << "] " << msg << std::endl;
            returnValue = false;
        };

        // the row owns exp_completions completions, in posted order, the last one for BTH.psn (= cack_psn).
        // Every posted write carries psn[3:0] in laddr[51:48], which comes back as ackMeta.dst
        uint32_t completions = 0;
        while (!tb.rx_ack_meta.empty() && completions < tc.exp_completions) {
            const ackMeta m = tb.rx_ack_meta.read();
            const uint32_t expPsn = (tc.psn - tc.exp_completions + 1 + completions) & 0xFFFFFF;
            ++completions;
            if (m.op_code != MRC_ACK)       fail("completion opcode " + std::to_string((unsigned)m.op_code) + " != MRC_ACK");
            if (m.qpn != (tc.dqp & 0xFFFF)) fail("completion qpn " + std::to_string(m.qpn.to_uint()) + " != " + std::to_string(tc.dqp & 0xFFFF));
            if (m.dst != (expPsn & 0xF))    fail("completion of psn[3:0] " + std::to_string(m.dst.to_uint()) + ", expected psn " + std::to_string(expPsn));
            if (m.lst != 1)                 fail("completion lst is 0, every posted write has lst = 1");
            if (m.err != 0)                 fail("completion in error, expected a successful one");
        }
        if (completions != tc.exp_completions) fail("expected " + std::to_string(tc.exp_completions) + " completion(s), got " + std::to_string(completions));
        checkFlushed(tb, tc.dqp, tc.exp_flushed, fail);

        return returnValue;
    }

    bool checkSackProcessed(MrcTransportProtocolTestBench& tb, const SackTestCase& tc) 
    {
        // a SACK never produces output (no completion, no packet, no memory access): it only moves unack_psn,
        // which the NACK rows after it observe. Anything it emits by mistake is reported as leftover at the end of the group
        return true;
    }

    bool checkNackProcessed(MrcTransportProtocolTestBench& tb, const NackTestCase& tc) 
    {
        bool returnValue = true;
        auto fail = [&](const std::string& msg) {
            std::cerr << "[FAIL " << tc.name << " psn=" << std::hex << tc.nack_psn << "] " << msg << std::endl;
            returnValue = false;
        };

        // a NACK that moves the QP to ERROR owns the completions in error of its outstanding writes
        checkFlushed(tb, tc.dqp, tc.exp_flushed, fail);

        // the row owns exactly one tx packet if it expects a retransmission, nothing otherwise
        if (!tc.exp_retransmit) return returnValue;

        std::vector<uint8_t> p;
        while (!tb.tx_data.empty()) {
            net_axis<DATA_WIDTH> word = tb.tx_data.read();
            for (size_t bit = 0; bit < DATA_WIDTH / 8; ++bit)
                if (word.keep[bit]) p.push_back(static_cast<uint8_t>(word.data(bit * 8 + 7, bit * 8).to_uint()));
            if (word.last) break;
        }
        const ipUdpMeta meta = tb.tx_meta.empty() ? ipUdpMeta() : tb.tx_meta.read();
        if (!p.empty() && meta.tos != TOS_RETX) fail("retransmission TOS " + hexTos(meta.tos) + " != " + hexTos(TOS_RETX));

        if (p.size() < 12) {
            fail("expected the retransmission of the NACKed psn, got nothing");
            return returnValue;
        }
        const uint32_t dqp = (p[5] << 16) | (p[6] << 8) | p[7];
        const uint32_t psn = (p[9] << 16) | (p[10] << 8) | p[11];
        if (p[0] != MRC_RDMA_WRITE_ONLY)            fail("retransmission opcode " + std::to_string(p[0]) + " != MRC_RDMA_WRITE_ONLY");
        if (dqp != REMOTE_QPN + tc.dqp - RSP_QP_0)  fail("retransmission dqp " + std::to_string(dqp) + " != " + std::to_string(REMOTE_QPN + tc.dqp - RSP_QP_0));
        if (psn != tc.nack_psn)                     fail("retransmission psn " + std::to_string(psn) + " != nack_psn " + std::to_string(tc.nack_psn));
        //if ((p[8] >> 5 & 1) == 0)                   fail("retransmission rtx is not set");
        
        return returnValue;
    }

    bool checkProbeProcessed(MrcTransportProtocolTestBench& tb, const ProbeTestCase& tc) 
    {
        // answered with a SACK pr = 1 (7.4.6), checked with the other SACKs of the group by checkGroupSacks
        return true;
    }

    bool checkEndpointReqProcessed(MrcTransportProtocolTestBench& tb, const EndpointReqTestCase& tc) 
    {
        // CURRENT BEHAVIOUR: parsed and logged only (the EETH response to an EV probe is a TODO), so it owns no output
        return true;
    }

    bool checkEndpointResProcessed(MrcTransportProtocolTestBench& tb, const EndpointResTestCase& tc) 
    {
        // CURRENT BEHAVIOUR: parsed and logged only (latency measurement is a TODO), so it owns no output
        return true;
    }

    // SACKs on the wire (7.5.2): [BTH][SETH][CC_STATE], 48 bytes, UDP length 12 + 36 + 4 (ICRC).
    // A SACK with pr = 1 answers a probe of the group (ack_psn_offset = probe_id), every other SACK is triggered by a write
    // of the group: ack_psn = cack_psn + ack_psn_offset is its PSN, BTH.rtx and the TSETH timestamp are copied from it
    int checkGroupSacks(const std::vector<size_t>& group, const TestCase* testCases)
    {
        int failures = 0;
        std::vector<size_t> probesAnswered(group.size(), 0); // SACKs matched to each row (probe or write)
        for (size_t n = 0; n < groupSacks.size(); ++n) {
            const std::vector<uint8_t>& p = groupSacks[n].p;
            const std::string tag = "[FAIL SACK " + std::to_string(n) + " of group] ";
            auto fail = [&](const std::string& msg) { std::cerr << tag << msg << std::endl; ++failures; };
            auto hex  = [](uint64_t v) { std::ostringstream o; o << "0x" << std::hex << v; return o.str(); };

            if (p.size() != 12 + SACK_SIZE / 8) { fail("length " + std::to_string(p.size()) + " != 48"); continue; }
            if (groupSacks[n].meta.length != 12 + SACK_SIZE / 8 + 4) fail("tx_meta length " + std::to_string(groupSacks[n].meta.length.to_uint()) + " != 52");

            ap_uint<SACK_SIZE> raw = 0;
            for (int b = 0; b < SACK_SIZE / 8; ++b) raw(8 * b + 7, 8 * b) = p[12 + b];
            SackExHeader<DATA_WIDTH> h;
            h.setRawHeader(raw);

            const uint32_t bthDqp = (p[5] << 16) | (p[6] << 8) | p[7];
            const uint32_t bthPsn = (p[9] << 16) | (p[10] << 8) | p[11];
            const bool     bthA   = p[8] >> 7 & 1;
            const bool     bthRtx = p[8] >> 5 & 1;
            // Table 7-15: spdcid = requestor QP (the remote one, which receives the SACK), dpdcid = responder QP (local)
            const uint32_t local  = h.getDpdcid().to_uint();
            const uint32_t remote = (REMOTE_QPN + local - RSP_QP_0) & 0xFFFF;

            if (bthDqp != remote)                      fail("BTH dqp " + hex(bthDqp) + " != remote QPN " + hex(remote));
            if (h.getSpdcid() != remote)               fail("spdcid " + hex(h.getSpdcid().to_uint()) + " != remote (requestor) QPN " + hex(remote));
            if (bthPsn != h.getCackPsn())              fail("BTH psn " + hex(bthPsn) + " != cack_psn " + hex(h.getCackPsn().to_uint()));
            if (bthA)                                  fail("BTH a = 1 on a SACK");
            if (h.getMpr() != MRC_MPR_FIELD)           fail("mpr " + hex(h.getMpr().to_uint()));
            if (h.getCcType() != MRC_CC_TYPE_DEFAULT)  fail("cc_type " + hex(h.getCcType().to_uint()));
            if (h.getCcFlags() != 0)                   fail("cc_fl " + hex(h.getCcFlags().to_uint()));
            if (h.getEntropy() != REMOTE_UDP_PORT)     fail("entropy " + hex(h.getEntropy().to_uint()) + " != UDP source port");
            if (h.getSackOffset() == 0 && !h.getSackBitmap()[0]) fail("sack_offset 0 but bit 0 (cack_psn) not set");
            if (h.getSackOffset() < 0)                 fail("negative sack_offset " + std::to_string(h.getSackOffset().to_int()));
            if (h.getRestoreCwnd() || h.getRcvCwndPenalty() != 0) fail("restore_cwnd / rcv_cwnd_penalty set");
            if (h.getOooCount() > MRC_MPR)             fail("ooo_count " + std::to_string(h.getOooCount().to_uint()));

            // the triggering row: same QP and PSN (or probe_id), not used by another SACK (one SACK per packet at most, none for
            // a row with exp_sacks = 0), preferring one whose rtx / timestamp / m agree (a retransmission has the PSN of the original).
            // m = SKIP only for a packet marked CE (7.5.2.1), a probe response has m = NONE
            long candidate = -1, consistent = -1;
            for (size_t k = 0; k < group.size(); ++k) {
                const TestCase& c = testCases[group[k]];
                const int cap = (c.kind == TestCaseKind::WRITE && c.write.exp_sacks >= 0) ? c.write.exp_sacks : 1;
                if ((int) probesAnswered[k] >= cap) continue;
                bool sameRow = false, agrees = false;
                if (h.isProbeResponse() && c.kind == TestCaseKind::PROBE)
                {
                    sameRow = (c.probe.dqp & 0xFFFF) == local && c.probe.probe_id == h.getProbeId();
                    agrees  = h.getCcTxTimestamp() == (c.probe.ftype == MRC_FTYPE_TS ? c.probe.tx_timestamp : 0) && !bthRtx
                              && h.getMark() == SACK_M_NONE;
                }
                else if (!h.isProbeResponse() && c.kind == TestCaseKind::WRITE)
                {
                    sameRow = (c.write.dqp & 0xFFFF) == local && c.write.psn == h.getAckPsn();
                    agrees  = h.getCcTxTimestamp() == (c.write.ts ? c.write.tx_timestamp : 0) && bthRtx == (c.write.rtx != 0)
                              && h.getMark() == (c.write.ce ? SACK_M_SKIP : SACK_M_NONE);
                }
                if (sameRow && candidate < 0)  candidate  = k;
                if (sameRow && agrees && consistent < 0) consistent = k;
            }
            if (consistent >= 0) {
                ++probesAnswered[consistent];
            } else if (candidate >= 0) {
                ++probesAnswered[candidate];
                const TestCase& c = testCases[group[candidate]];
                const bool probe = c.kind == TestCaseKind::PROBE;
                const uint16_t ts = probe ? (c.probe.ftype == MRC_FTYPE_TS ? c.probe.tx_timestamp : 0) : (c.write.ts ? c.write.tx_timestamp : 0);
                const unsigned m  = (!probe && c.write.ce) ? SACK_M_SKIP : SACK_M_NONE;
                fail(std::string(probe ? c.probe.name : c.write.name) + ": tx_timestamp " + hex(h.getCcTxTimestamp().to_uint()) + " (exp " + hex(ts)
                     + "), BTH rtx " + std::to_string(bthRtx) + " (exp " + std::to_string(probe ? 0 : c.write.rtx) + ")"
                     + ", m " + std::to_string(h.getMark().to_uint()) + " (exp " + std::to_string(m) + ")");
            } else {
                fail(std::string(h.isProbeResponse() ? "probe response" : "SACK") + " qp " + hex(local) + " ack_psn " + hex(h.getAckPsn().to_uint())
                     + " (offset " + std::to_string(h.getAckPsnOffset().to_int()) + ") matches no unused row of the group");
            }
        }
        for (size_t k = 0; k < group.size(); ++k) {
            const TestCase& c = testCases[group[k]];
            if (c.kind == TestCaseKind::PROBE && probesAnswered[k] != 1) {
                std::cerr << "[FAIL " << c.probe.name << "] expected 1 SACK with pr = 1 and probe_id 0x" << std::hex << c.probe.probe_id << std::dec
                          << ", got " << probesAnswered[k] << std::endl;
                ++failures;
            }
            if (c.kind == TestCaseKind::WRITE && c.write.exp_sacks >= 0 && (int) probesAnswered[k] != c.write.exp_sacks) {
                std::cerr << "[FAIL " << c.write.name << "] expected " << (int) c.write.exp_sacks << " SACK(s) for psn 0x" << std::hex << c.write.psn << std::dec
                          << ", got " << probesAnswered[k] << std::endl;
                ++failures;
            }
        }
        size_t probes = 0;
        for (const WireSack& w : groupSacks) probes += w.p.size() > 12 && (w.p[12 + 1] >> 1 & 1); // SETH byte 1 bit 1 = pr
        std::cout << "checked " << groupSacks.size() << " SACK(s) on the wire, " << probes << " probe response(s)" << std::endl;
        groupSacks.clear();
        return failures;
    }

} // namespace

int runMrcTransportProtocolTest()
{
    MrcTransportProtocolTestBench tb;

    std::ofstream trace("integration_trace.jsonl");
    trace << std::boolalpha;
    qpContext rsp[] = {
        qpContext(READY_RECV, RSP_QP_0, 0x100, FIRST_RX_PSN_0, RKEY, 0x70000),
        qpContext(READY_RECV, RSP_QP_1, 0x200, 0xFFFFFE, RKEY, 0x80000),         // wrap, in order
        qpContext(READY_RECV, RSP_QP_2, 0x300, 0xFFFFFB, RKEY, 0x90000),         // wrap, ahead in window
        qpContext(READY_RECV, RSP_QP_3, 0x400, FIRST_RX_PSN_3, RKEY, 0xA0000),   // fresh QP for the rows 21-23
        qpContext(READY_RECV, RSP_QP_4, 0x500, FIRST_RX_PSN_C, RKEY, 0xB0000),   // concurrency P, Q, R: same epsn
        qpContext(READY_RECV, RSP_QP_5, 0x600, FIRST_RX_PSN_C, RKEY, 0xC0000),
        qpContext(READY_RECV, RSP_QP_6, 0x700, FIRST_RX_PSN_C, RKEY, 0xD0000)
    };
    const uint16_t req[] = { REQ_QP_0, REQ_QP_1, REQ_QP_2, REQ_QP_3, REQ_QP_4, REQ_QP_5, REQ_QP_6 };
    const size_t reqCount = sizeof(req) / sizeof(req[0]);
    // every QP gets RECVS receive WQEs after its setup, through qp_interface (virtual_address 0xCAFEBEEF, r_key = how many)
    for (const qpContext& c : rsp) {
        tb.qp_interface.write(c);
        tb.qp_interface.write(qpContext(READY_RECV, c.qp_num, 0, 0, RECVS, 0xCAFEBEEF));
        tb.qp_connection_interface.write(ifConnReq(c.qp_num, REMOTE_QPN + c.qp_num - RSP_QP_0, REMOTE_IP, REMOTE_UDP_PORT));
        trace << "{\"qp\": " << c.qp_num.to_uint() << ", \"epsn\": " << c.local_psn.to_uint() << "}\n";
    }

    for (uint16_t qpn : req) { // remote_psn = first PSN this QP sends
        tb.qp_interface.write(qpContext(READY_RECV, qpn, qpn == REQ_QP_4 ? REQ_PSN_F : REQ_PSN, 0, RKEY, 0));
        tb.qp_interface.write(qpContext(READY_RECV, qpn, 0, 0, RECVS, 0xCAFEBEEF));
        tb.qp_connection_interface.write(ifConnReq(qpn, REMOTE_QPN + qpn - RSP_QP_0, REMOTE_IP, REMOTE_UDP_PORT));
    }

    for (int i = 0; i < 60; ++i) tb.tickOneCycle();

    // the requestor QPs transmit their writes; the first transmissions are not part of any test case
    // host = 1 and laddr[51:48] = psn[3:0]: the completion of each write comes back with ackMeta.dst = psn[3:0]
    for (uint16_t qpn : req)
        for (uint32_t i = 0; i < REQ_WRITES; ++i) {
            const uint64_t psnTag = ((qpn == REQ_QP_4 ? REQ_PSN_F : REQ_PSN) + i) & 0xF;
            // send 6 writes, do not receive them, SEND them
            tb.sq_meta.write(txMeta(MRC_RDMA_WRITE_ONLY, qpn, 1, 1, 0, psnTag << 48, 0xA00000, 64, 0));
        }
    for (int i = 0; i < 300; ++i) tb.tickOneCycle();
    int failures = 0;
    // first transmissions: data, ECT(0)
    size_t startupWrites = 0;
    while (!tb.tx_meta.empty()) {
        const ipUdpMeta m = tb.tx_meta.read();
        ++startupWrites;
        if (m.tos != TOS_DATA) { std::cerr << "[FAIL start-up write " << startupWrites << "] TOS " << hexTos(m.tos) << " != data " << hexTos(TOS_DATA) << std::endl; ++failures; }
    }
    if (startupWrites != reqCount * REQ_WRITES) {
        std::cerr << "[FAIL] " << startupWrites << " start-up write(s) on tx_meta, expected " << reqCount * REQ_WRITES << std::endl;
        ++failures;
    }
    while (!tb.tx_data.empty()) tb.tx_data.read();

    std::vector<size_t> group; // rows fed but not checked yet
    const size_t testCaseCount = sizeof(testCases) / sizeof(testCases[0]);
    for (size_t tcIndex = 0; tcIndex < testCaseCount; ++tcIndex) {
        const TestCase& tc = testCases[tcIndex];
        const char* name = nullptr;
        int32_t afterCycles = 0;
        std::vector<uint8_t> packet;
        switch (tc.kind) {
            case TestCaseKind::WRITE:        name = tc.write.name;        afterCycles = tc.write.after_cycles;        packet = buildWritePacket(tc.write);              break;
            case TestCaseKind::ACK:          name = tc.ack.name;          afterCycles = tc.ack.after_cycles;          packet = buildAckPacket(tc.ack);                  break;
            case TestCaseKind::SACK:         name = tc.sack.name;         afterCycles = tc.sack.after_cycles;         packet = buildSackPacket(tc.sack);                break;
            case TestCaseKind::NACK:         name = tc.nack.name;         afterCycles = tc.nack.after_cycles;         packet = buildNackPacket(tc.nack);                break;
            case TestCaseKind::PROBE:        name = tc.probe.name;        afterCycles = tc.probe.after_cycles;        packet = buildProbePacket(tc.probe);              break;
            case TestCaseKind::ENDPOINT_REQ: name = tc.endpoint_req.name; afterCycles = tc.endpoint_req.after_cycles; packet = buildEndpointReqPacket(tc.endpoint_req); break;
            case TestCaseKind::ENDPOINT_RES: name = tc.endpoint_res.name; afterCycles = tc.endpoint_res.after_cycles; packet = buildEndpointResPacket(tc.endpoint_res); break;
        }
        std::cout << "\n" << name << "\n" << std::endl;

        if (tc.kind == TestCaseKind::WRITE && (tc.write.reconnect || tc.write.rkey_update)) {
            for (qpContext c : rsp)
                if (c.qp_num == tc.write.dqp) {
                    c.local_psn = tc.write.psn;
                    if (tc.write.rkey_update) {
                        c.r_key = RKEY + 1;
                        c.virtual_address = 0xDEADBEEF;
                    }
                    tb.qp_interface.write(c);
                    if (tc.write.reconnect) // a full setup clears the receives: post them again
                        tb.qp_interface.write(qpContext(READY_RECV, c.qp_num, 0, 0, tc.write.recvs ? tc.write.recvs : RECVS, 0xCAFEBEEF));
                    if (tc.write.mr) { // key, then region = {remote_psn, local_psn}, len = r_key
                        tb.qp_interface.write(qpContext(READY_RECV, c.qp_num, 0, 0, MR_KEY, QPI_MR_SET_KEY));
                        tb.qp_interface.write(qpContext(READY_RECV, c.qp_num, (MR_BASE >> 24) & 0xFFFFFF, MR_BASE & 0xFFFFFF, MR_LEN, QPI_MR_SET_REGION));
                    }
                }
            for (int i = 0; i < 20; ++i) tb.tickOneCycle();
        }

        trace << "{\"name\": \"" << name << "\", \"group_end\": " << (afterCycles == DRAIN || tcIndex + 1 == testCaseCount)
              << ", \"exp_accepted\": " << tc.write.exp_accepted << ", \"exp_ack\": " << tc.write.exp_ack
              << ", \"exp_cack_psn\": " << tc.write.exp_cack_psn << ", \"exp_ack_msn\": " << tc.write.exp_ack_msn
              << ", \"exp_syndrome\": " << (tc.write.exp_syndrome ? (int) tc.write.exp_syndrome : 0x1f) << ", \"packet\": \"" << std::hex;
        for (uint8_t b : packet) trace << std::setw(2) << std::setfill('0') << (int) b;
        trace << std::dec << "\"}\n";

        const uint16_t udp_length = static_cast<uint16_t>(8 + packet.size() + 4);
        tb.rx_meta.write(ipUdpMeta(REMOTE_IP, REMOTE_UDP_PORT, RDMA_DEFAULT_PORT, udp_length, rxTos(tc.kind == TestCaseKind::WRITE && tc.write.ce)));

        const size_t bytesPerWord = DATA_WIDTH / 8;
        for (size_t byteIndex = 0; byteIndex < packet.size(); byteIndex += bytesPerWord) {
            net_axis<DATA_WIDTH> wordToSend;
            wordToSend.data = 0;
            wordToSend.keep = 0;

            const size_t howManyBits = std::min(bytesPerWord, packet.size() - byteIndex);
            for (size_t bit = 0; bit < howManyBits; bit++) {
                wordToSend.data(bit * 8 + 7, bit * 8) = packet[byteIndex + bit];
                wordToSend.keep[bit] = 1;
            }
            wordToSend.last = byteIndex + bytesPerWord >= packet.size();

            tb.rx_data.write(wordToSend);
        }

        group.push_back(tcIndex);
        for (int c = 0; c < afterCycles; ++c) tb.tickOneCycle(); // idle gap only, no check
        if (afterCycles == DRAIN || tcIndex + 1 == testCaseCount) { // drain or last test case
            for (int c = 0; c < VERY_BIG_NUMBER; ++c) tb.tickOneCycle(); // drain
            std::cout << "checking group of " << std::dec << group.size() << " packet(s)" << std::endl;
            for (size_t k : group) {
                const TestCase& c = testCases[k];
                switch (c.kind) {
                    case TestCaseKind::WRITE:        failures += !checkWriteProcessed(tb, c.write);              break;
                    case TestCaseKind::ACK:          failures += !checkAckProcessed(tb, c.ack);                  break;
                    case TestCaseKind::SACK:         failures += !checkSackProcessed(tb, c.sack);                break;
                    case TestCaseKind::NACK:         failures += !checkNackProcessed(tb, c.nack);                break;
                    case TestCaseKind::PROBE:        failures += !checkProbeProcessed(tb, c.probe);              break;
                    case TestCaseKind::ENDPOINT_REQ: failures += !checkEndpointReqProcessed(tb, c.endpoint_req); break;
                    case TestCaseKind::ENDPOINT_RES: failures += !checkEndpointResProcessed(tb, c.endpoint_res); break;
                }
            }

            if (!tb.mem_write_cmd.empty() || !tb.mem_write_data.empty()) {
                std::cerr << "[FAIL] leftover memory output at end of group" << std::endl;
                ++failures;
            }
            if (!tb.rx_ack_meta.empty()) {
                std::cerr << "[FAIL] " << tb.rx_ack_meta.size() << " leftover completion(s) at end of group" << std::endl;
                ++failures;
            }
            if (!tb.rx_imm_meta.empty()) {
                std::cerr << "[FAIL] " << tb.rx_imm_meta.size() << " leftover WriteIMM completion(s) at end of group" << std::endl;
                ++failures;
            }
            while (!tb.mem_write_cmd.empty())  tb.mem_write_cmd.read();
            while (!tb.mem_write_data.empty()) tb.mem_write_data.read();
            while (!tb.rx_ack_meta.empty())    tb.rx_ack_meta.read();
            while (!tb.rx_imm_meta.empty())    tb.rx_imm_meta.read();
            bool packetStart = true;
            std::vector<uint8_t> pkt;
            while (!tb.tx_data.empty()) {   // unclaimed SACKs are fine, anything else (an ACK/NAK no row expects, a retransmission) is not
                const net_axis<DATA_WIDTH> word = tb.tx_data.read();
                const unsigned opcode = word.data(7, 0).to_uint();
                if (packetStart && opcode != MRC_SACK) {
                    std::cerr << "[FAIL] leftover tx packet at end of group, opcode 0x" << std::hex << opcode;
                    if (opcode == MRC_ACK) std::cerr << " syndrome 0x" << word.data(103, 96).to_uint() << " psn 0x" << ((word.data(79, 72).to_uint() << 16) | (word.data(87, 80).to_uint() << 8) | word.data(95, 88).to_uint());
                    std::cerr << std::dec << std::endl;
                    ++failures;
                }
                for (size_t bit = 0; bit < DATA_WIDTH / 8; ++bit)
                    if (word.keep[bit]) pkt.push_back(static_cast<uint8_t>(word.data(bit * 8 + 7, bit * 8).to_uint()));
                if (word.last) {
                    const ipUdpMeta m = tb.tx_meta.empty() ? ipUdpMeta() : tb.tx_meta.read();
                    if (m.tos != TOS_CONTROL) {
                        std::cerr << "[FAIL] tx opcode " << hexTos(pkt.empty() ? 0 : pkt[0]) << " at end of group: TOS " << hexTos(m.tos) << " != control " << hexTos(TOS_CONTROL) << std::endl;
                        ++failures;
                    }
                    if (!pkt.empty() && pkt[0] == MRC_SACK) groupSacks.push_back({pkt, m});
                    pkt.clear();
                }
                packetStart = word.last;
            }
            while (!tb.tx_meta.empty())        tb.tx_meta.read();
            failures += checkGroupSacks(group, testCases);
            
            group.clear();
        }
    }

    // Local Memory Protection Error (Table 6-11): local source buffer [LMR_BASE, LMR_BASE + LMR_LEN) registered on RSP_QP_3 through
    // qp_interface (QPI_LMR_SET_REGION). RSP_QP_3 has sent nothing so far: no retransmission can mix in. A Write from inside the buffer
    // goes out, one that crosses its end is neither read nor sent (the QP goes to ERROR, checked in the rx_req_fsm unit test).
    // Both complete in error: the rejected one at once (local_req_handler), the one already sent when the QP enters ERROR (retransmitter
    // flush). A work request posted afterwards is not sent either, it completes in error at once ("flushed in error", 10.7.2)
    {
        const uint64_t LMR_BASE = 0x300000, LMR_LEN = 0x1000;
        auto countData = [&]() {
            size_t n = 0;
            while (!tb.tx_meta.empty()) if (tb.tx_meta.read().tos == TOS_DATA) ++n;
            while (!tb.tx_data.empty()) tb.tx_data.read();
            return n;
        };
        countData();
        while (!tb.rx_ack_meta.empty()) tb.rx_ack_meta.read();
        // completions in error of RSP_QP_3 on rx_ack_meta: exactly n, nothing else
        auto expectErrCpl = [&](const char* name, size_t n) {
            size_t got = 0;
            while (!tb.rx_ack_meta.empty()) {
                const ackMeta m = tb.rx_ack_meta.read();
                ++got;
                if (m.qpn != RSP_QP_3 || m.err != 1 || m.op_code != MRC_ACK || m.lst != 1) {
                    std::cerr << "[FAIL " << name << "] completion qpn " << m.qpn << " err " << m.err << " opcode " << (unsigned) m.op_code
                              << " lst " << m.lst << ", expected qpn " << RSP_QP_3 << " in error" << std::endl;
                    ++failures;
                }
            }
            if (got != n) { std::cerr << "[FAIL " << name << "] " << got << " completion(s) in error, expected " << n << std::endl; ++failures; }
        };
        tb.qp_interface.write(qpContext(READY_RECV, RSP_QP_3, (LMR_BASE >> 24) & 0xFFFFFF, LMR_BASE & 0xFFFFFF, LMR_LEN, QPI_LMR_SET_REGION));
        for (int i = 0; i < 20; ++i) tb.tickOneCycle();

        tb.sq_meta.write(txMeta(MRC_RDMA_WRITE_ONLY, RSP_QP_3, 1, 1, 0, LMR_BASE + LMR_LEN - 64, 0xA00000, 64, 0));
        for (int i = 0; i < 300; ++i) tb.tickOneCycle();
        const size_t inside = countData();
        if (inside != 1) { std::cerr << "[FAIL LMR inside] " << inside << " data packet(s), expected 1" << std::endl; ++failures; }
        expectErrCpl("LMR inside", 0); // outstanding, not acknowledged: no completion yet

        tb.sq_meta.write(txMeta(MRC_RDMA_WRITE_ONLY, RSP_QP_3, 1, 1, 0, LMR_BASE + LMR_LEN - 32, 0xA00000, 64, 0));
        for (int i = 0; i < 300; ++i) tb.tickOneCycle();
        const size_t outside = countData();
        if (outside != 0) { std::cerr << "[FAIL LMR crosses the end] " << outside << " data packet(s), expected 0" << std::endl; ++failures; }
        expectErrCpl("LMR crosses the end", 2); // itself, and the outstanding one flushed

        tb.sq_meta.write(txMeta(MRC_RDMA_WRITE_ONLY, RSP_QP_3, 1, 1, 0, LMR_BASE, 0xA00000, 64, 0));
        for (int i = 0; i < 300; ++i) tb.tickOneCycle();
        const size_t inError = countData();
        if (inError != 0) { std::cerr << "[FAIL LMR QP in ERROR] " << inError << " data packet(s), expected 0" << std::endl; ++failures; }
        expectErrCpl("LMR QP in ERROR", 1);
    }

    return failures;
}