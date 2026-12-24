// Scenario tests of the RX path of mrc_transport_protocol (instance INSTID = 1, fresh static state):
// concurrency between QPs, isolation, boundary QPNs, host configuration, errors and malformed control packets.
//
// Every scenario sets up its own QPs, feeds its packets (mostly back to back), runs the DUT and collects EVERY output
// into lists. The expectations are then matched by key, so one missing or extra item is reported once and never
// shifts the following ones:
//   tx packets         by opcode + BTH.dqp + PSN (+ syndrome for ACK, ack_psn / probe_id for SACK, reason for NACK)
//   memCmd + payload   per QP, in order
//   ackMeta            per QP, in order (requestor completions)
//   immMeta            per QP, in order (WriteIMM completions)
//   qp_state           multiset of (qpn, error)
// Missing and unexpected items are reported separately. The TX path itself is not a test target: the requestor Writes
// and retransmissions are only matched by key so that they are not reported as unexpected.

#include <cstdint>
#include <algorithm>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <map>

#include "rocev2_config.hpp"
#include "util.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/mrc_transport_protocol.hpp"
#include "mrc_transport_protocol/mrc_headers.hpp"

namespace
{
    const uint32_t SC_REMOTE_IP   = 0x0A000003;
    const uint16_t SC_REMOTE_PORT = 0xC123;
    const uint32_t SC_RKEY        = 0x4321;
    const uint32_t SC_REMOTE_BASE = 0x1000;   // remote QPN of local QP q = SC_REMOTE_BASE + q
    const uint16_t SC_RECVS       = 64;       // receive WQEs posted after every setup (unless the scenario says otherwise)
    const int      SC_DRAIN       = 4000;     // cycles to drain a scenario (< Local ACK timeout of ~2560 cycles after the last ACK only matters if writes are outstanding)

    const uint8_t TOS_CTRL = (DSCP_CONTROL.to_uint() << 2) | 0x0;
    const uint8_t TOS_DAT  = (DSCP_NO_TRIM.to_uint() << 2) | 0x2;

    std::string hx(uint64_t v) { std::ostringstream o; o << "0x" << std::hex << v; return o.str(); }
    uint32_t remoteOf(uint32_t qpn) { return (SC_REMOTE_BASE + qpn) & 0xFFFFFF; }
    uint32_t P24(int64_t v) { return (uint32_t) (v & 0xFFFFFF); }

    // ------------------------------------------------------------------------------------------------
    // packets
    // ------------------------------------------------------------------------------------------------
    struct Wr
    {
        uint8_t  op;
        uint32_t dqp;
        uint32_t psn;
        bool     a;
        uint64_t va;
        uint32_t rkey;
        uint32_t dmalen;
        uint16_t rqmsn;
        uint32_t imm;
        std::vector<uint8_t> payload;
    };

    Wr mkWr(uint8_t op, uint32_t dqp, uint32_t psn, bool a, uint64_t va, uint32_t payLen, uint32_t dmalen, uint8_t seed)
    {
        Wr w;
        w.op = op; w.dqp = dqp; w.psn = P24(psn); w.a = a; w.va = va; w.rkey = SC_RKEY; w.dmalen = dmalen;
        w.rqmsn = 0; w.imm = 0; w.payload = buildWritePayload(payLen, seed);
        return w;
    }
    Wr only(uint32_t dqp, uint32_t psn, bool a, uint64_t va, uint32_t len, uint8_t seed)
    { return mkWr(MRC_RDMA_WRITE_ONLY, dqp, psn, a, va, len, len, seed); }
    Wr onlyImm(uint32_t dqp, uint32_t psn, bool a, uint64_t va, uint32_t len, uint8_t seed, uint16_t rqmsn, uint32_t imm)
    { Wr w = mkWr(MRC_RDMA_WRITE_ONLY_IMM, dqp, psn, a, va, len, len, seed); w.rqmsn = rqmsn; w.imm = imm; return w; }
    Wr first(uint32_t dqp, uint32_t psn, bool a, uint64_t va, uint32_t dmalen, uint8_t seed)
    { return mkWr(MRC_RDMA_WRITE_FIRST, dqp, psn, a, va, PMTU, dmalen, seed); }
    Wr middle(uint32_t dqp, uint32_t psn, bool a, uint64_t va, uint32_t dmalen, uint8_t seed)
    { return mkWr(MRC_RDMA_WRITE_MIDDLE, dqp, psn, a, va, PMTU, dmalen, seed); }
    Wr last(uint32_t dqp, uint32_t psn, bool a, uint64_t va, uint32_t dmalen, uint8_t seed)
    { return mkWr(MRC_RDMA_WRITE_LAST, dqp, psn, a, va, ((dmalen - 1) & (PMTU - 1)) + 1, dmalen, seed); }
    Wr lastImm(uint32_t dqp, uint32_t psn, bool a, uint64_t va, uint32_t dmalen, uint8_t seed, uint16_t rqmsn, uint32_t imm)
    { Wr w = mkWr(MRC_RDMA_WRITE_LAST_IMM, dqp, psn, a, va, ((dmalen - 1) & (PMTU - 1)) + 1, dmalen, seed); w.rqmsn = rqmsn; w.imm = imm; return w; }

    void appendBth(std::vector<uint8_t>& p, uint8_t op, uint8_t pad, uint32_t dqp, bool a, uint32_t psn)
    {
        appendNetworkOrder8(p, op);
        appendNetworkOrder8(p, pad << 4);           // se=0, m=0, PadCnt, tver=0
        appendNetworkOrder16(p, 0xFFFF);            // p_key
        appendNetworkOrder8(p, 0);                  // var-res
        appendNetworkOrder24(p, dqp);
        appendNetworkOrder8(p, (a ? 1 : 0) << 7);   // a, R=0, rtx=0, ts=0
        appendNetworkOrder24(p, psn);
    }

    std::vector<uint8_t> buildWrite(const Wr& w)
    {
        std::vector<uint8_t> p;
        const uint8_t pad = (4 - w.payload.size() % 4) % 4;
        appendBth(p, w.op, pad, w.dqp, w.a, w.psn);
        appendNetworkOrder16(p, w.rqmsn);           // METH RQMSN
        appendNetworkOrder16(p, 0);                 // METH MSN
        appendNetworkOrder64(p, w.va);              // RETH
        appendNetworkOrder32(p, w.rkey);
        appendNetworkOrder32(p, w.dmalen);
        if (w.op == MRC_RDMA_WRITE_LAST_IMM || w.op == MRC_RDMA_WRITE_ONLY_IMM)
            appendNetworkOrder32(p, w.imm);
        p.insert(p.end(), w.payload.begin(), w.payload.end());
        p.insert(p.end(), pad, 0);
        return p;
    }

    std::vector<uint8_t> buildAck(uint32_t dqp, uint32_t psn, uint8_t syndrome = 0x1F, uint32_t msn = 0)
    {
        std::vector<uint8_t> p;
        appendBth(p, MRC_ACK, 0, dqp, false, psn);
        appendNetworkOrder8(p, syndrome);
        appendNetworkOrder24(p, msn);
        return p;
    }

    // SETH + CC_STATE, only cack_psn matters to the requestor
    std::vector<uint8_t> buildSack(uint32_t dqp, uint32_t cack)
    {
        std::vector<uint8_t> p;
        appendBth(p, MRC_SACK, 0, dqp, false, cack);
        appendNetworkOrder16(p, 0);                       // type, nh, m, pr
        appendNetworkOrder16(p, 0);                       // ack_psn_offset
        appendNetworkOrder32(p, 0x1111);                  // entropy
        appendNetworkOrder16(p, dqp & 0xFFFF);            // spdcid (requestor = receiver of the SACK)
        appendNetworkOrder16(p, remoteOf(dqp) & 0xFFFF);  // dpdcid
        appendNetworkOrder8(p, 0);
        appendNetworkOrder24(p, cack);
        appendNetworkOrder8(p, 0);                        // cc_type, cc_fl
        appendNetworkOrder8(p, 1);                        // mpr
        appendNetworkOrder16(p, 0);                       // sack_offset
        appendNetworkOrder64(p, 1);                       // sack_bitmap
        appendNetworkOrder16(p, 0);                       // CC_STATE
        appendNetworkOrder16(p, 0);
        appendNetworkOrder8(p, 0);
        appendNetworkOrder24(p, 0);
        return p;
    }

    std::vector<uint8_t> buildNack(uint32_t dqp, uint32_t nackPsn, uint8_t reason = NACK_TRIMMED)
    {
        std::vector<uint8_t> p;
        appendBth(p, MRC_NACK, 0, dqp, false, nackPsn);
        appendNetworkOrder16(p, 0);
        appendNetworkOrder8(p, reason);
        appendNetworkOrder8(p, 0);
        appendNetworkOrder32(p, 0x2222);
        appendNetworkOrder16(p, dqp & 0xFFFF);
        appendNetworkOrder16(p, remoteOf(dqp) & 0xFFFF);
        appendNetworkOrder8(p, 0);
        appendNetworkOrder24(p, nackPsn);
        appendNetworkOrder8(p, 0x20);                     // cc_type 2
        appendNetworkOrder8(p, 0);
        appendNetworkOrder16(p, 0);
        return p;
    }

    std::vector<uint8_t> buildProbe(uint32_t dqp, uint16_t probeId, uint16_t ts = 0x1234)
    {
        std::vector<uint8_t> p;
        appendBth(p, MRC_PROBE_REQ, 0, dqp, false, 0);
        appendNetworkOrder24(p, 0);
        appendNetworkOrder8(p, 0);                        // vendor_info
        appendNetworkOrder16(p, probeId);
        appendNetworkOrder16(p, 0);
        appendNetworkOrder16(p, remoteOf(dqp) & 0xFFFF);  // spdcid
        appendNetworkOrder16(p, dqp & 0xFFFF);            // dpdcid
        appendNetworkOrder16(p, ts);
        appendNetworkOrder16(p, MRC_FTYPE_TS.to_uint());
        return p;
    }

    std::vector<uint8_t> truncateTo(std::vector<uint8_t> p, size_t bytes) { p.resize(bytes); return p; }

    // ------------------------------------------------------------------------------------------------
    // test bench: DUT instance 1, every output collected each cycle
    // ------------------------------------------------------------------------------------------------
    struct Collected
    {
        std::vector<std::vector<uint8_t> > txBytes;
        std::vector<ipUdpMeta>             txMeta;
        std::vector<memCmd>                cmds;
        std::vector<std::vector<uint8_t> > payloads;
        std::vector<ackMeta>               cpl;
        std::vector<immMeta>               imm;
        std::vector<qpStateEvent>          qps;
    };

    struct Tb
    {
        hls::stream<ipUdpMeta> rx_meta;
        hls::stream<net_axis<DATA_WIDTH> > rx_data;
        hls::stream<ipUdpMeta> tx_meta;
        hls::stream<net_axis<DATA_WIDTH> > tx_data;
        hls::stream<txMeta> sq_meta;
        hls::stream<ackMeta> rx_ack_meta;
        hls::stream<immMeta> rx_imm_meta;
        hls::stream<qpStateEvent> qp_state;
        hls::stream<memCmd> mem_write_cmd;
        hls::stream<memCmd> mem_read_cmd;
        hls::stream<net_axis<DATA_WIDTH> > mem_write_data;
        hls::stream<net_axis<DATA_WIDTH> > mem_read_data;
        hls::stream<qpContext> qp_interface;
        hls::stream<ifConnReq> qp_conn;
#ifdef DBG_IBV
        hls::stream<psnPkg> dbg0, dbg1, dbg2;
#endif
        ap_uint<32> regDrop = 0, regRetrans = 0, regRx = 0, regTx = 0;

        std::vector<uint8_t> curTx, curMem;
        Collected c;

        void tick()
        {
            // local memory of the requestor: every read is answered at once with zeros
            while (!mem_read_cmd.empty()) {
                const memCmd cmd = mem_read_cmd.read();
                for (uint32_t b = 0; b < cmd.len; b += DATA_WIDTH / 8) {
                    net_axis<DATA_WIDTH> w;
                    w.data = 0;
                    w.keep = 0;
                    for (uint32_t k = 0; k < std::min<uint32_t>(DATA_WIDTH / 8, cmd.len - b); ++k) w.keep[k] = 1;
                    w.last = b + DATA_WIDTH / 8 >= cmd.len;
                    mem_read_data.write(w);
                }
            }

            mrc_transport_protocol<DATA_WIDTH, 1>(
                rx_meta, rx_data, tx_meta, tx_data, sq_meta, rx_ack_meta, rx_imm_meta, qp_state,
                mem_write_cmd, mem_read_cmd, mem_write_data, mem_read_data, qp_interface, qp_conn,
#ifdef DBG_IBV
                dbg0, dbg1, dbg2,
#endif
                regDrop, regRetrans, regRx, regTx);

#ifdef DBG_IBV
            while (!dbg0.empty()) dbg0.read();
            while (!dbg1.empty()) dbg1.read();
            while (!dbg2.empty()) dbg2.read();
#endif
            while (!tx_data.empty()) {
                const net_axis<DATA_WIDTH> w = tx_data.read();
                for (int k = 0; k < DATA_WIDTH / 8; ++k)
                    if (w.keep[k]) curTx.push_back((uint8_t) w.data(8 * k + 7, 8 * k).to_uint());
                if (w.last) { c.txBytes.push_back(curTx); curTx.clear(); }
            }
            while (!tx_meta.empty())       c.txMeta.push_back(tx_meta.read());
            while (!mem_write_cmd.empty()) c.cmds.push_back(mem_write_cmd.read());
            while (!mem_write_data.empty()) {
                const net_axis<DATA_WIDTH> w = mem_write_data.read();
                for (int k = 0; k < DATA_WIDTH / 8; ++k)
                    if (w.keep[k]) curMem.push_back((uint8_t) w.data(8 * k + 7, 8 * k).to_uint());
                if (w.last) { c.payloads.push_back(curMem); curMem.clear(); }
            }
            while (!rx_ack_meta.empty()) c.cpl.push_back(rx_ack_meta.read());
            while (!rx_imm_meta.empty()) c.imm.push_back(rx_imm_meta.read());
            while (!qp_state.empty())    c.qps.push_back(qp_state.read());
        }

        void run(int cycles) { for (int i = 0; i < cycles; ++i) tick(); }

        void send(const std::vector<uint8_t>& p)
        {
            const uint16_t udpLen = (uint16_t) (8 + p.size() + 4);
            rx_meta.write(ipUdpMeta(SC_REMOTE_IP, SC_REMOTE_PORT, RDMA_DEFAULT_PORT, udpLen, TOS_DAT));
            const size_t bpw = DATA_WIDTH / 8;
            size_t b = 0;
            do {
                net_axis<DATA_WIDTH> w;
                w.data = 0;
                w.keep = 0;
                for (size_t k = 0; k < bpw && b + k < p.size(); ++k) {
                    w.data(8 * k + 7, 8 * k) = p[b + k];
                    w.keep[k] = 1;
                }
                w.last = b + bpw >= p.size();
                rx_data.write(w);
                b += bpw;
            } while (b < p.size());
        }
        void send(const Wr& w) { send(buildWrite(w)); }

        // requestor Write: laddr[51:48] = tag comes back as ackMeta.dst
        void post(uint16_t qpn, uint8_t tag, uint32_t len = 64)
        {
            sq_meta.write(txMeta(MRC_RDMA_WRITE_ONLY, qpn, 1, 1, 0, ((uint64_t) (tag & 0xF) << 48) | 0x1000, 0x200000 + 0x100 * tag, len, 0));
        }
    };

    // ------------------------------------------------------------------------------------------------
    // expectations
    // ------------------------------------------------------------------------------------------------
    struct ExpTx { std::string key; std::string desc; int64_t msn; std::vector<uint32_t> cacks; uint32_t local; };
    struct ExpMem { uint16_t qpn; uint8_t op; uint64_t addr; uint32_t len; bool lst; std::vector<uint8_t> payload; uint32_t psn; };
    struct ExpCpl { uint16_t qpn; uint8_t tag; bool err; };
    struct ExpImm { uint16_t qpn; uint32_t imm; bool last; bool nodata; };

    std::string ackKey(uint32_t dqp, uint32_t psn, uint8_t syn) { return "ACK dqp=" + hx(dqp) + " psn=" + hx(psn) + " syndrome=" + hx(syn); }
    std::string sackKey(uint32_t dqp, uint32_t cack, uint32_t ackPsn) { return "SACK dqp=" + hx(dqp) + " cack=" + hx(cack) + " ack_psn=" + hx(ackPsn); }
    std::string probeKey(uint32_t dqp, uint16_t id) { return "SACK(pr) dqp=" + hx(dqp) + " probe_id=" + hx(id); }
    std::string dataKey(uint32_t dqp, uint32_t psn) { return "WRITE dqp=" + hx(dqp) + " psn=" + hx(psn); }
    std::string nackKey(uint32_t dqp, uint32_t psn, uint8_t r) { return "NACK dqp=" + hx(dqp) + " psn=" + hx(psn) + " reason=" + hx(r); }

    struct Expect
    {
        std::vector<ExpTx>  tx;
        std::vector<ExpMem> mem;
        std::vector<ExpCpl> cpl;
        std::vector<ExpImm> imm;
        std::vector<std::pair<uint16_t, bool> > qps;

        // Transport ACK of the responder QP local, BTH.psn = cack, AETH.MSN = msn
        void ack(uint16_t local, uint32_t cack, uint32_t msn)
        { tx.push_back({ackKey(remoteOf(local), P24(cack), 0x1F), "ACK of qp " + hx(local), (int64_t) msn, {}, local}); }
        // AETH NAK (Class C), BTH.psn = PSN of the failing packet
        void nak(uint16_t local, uint32_t psn, uint8_t code, uint32_t msn)
        { tx.push_back({ackKey(remoteOf(local), P24(psn), 0x60 | code), "NAK of qp " + hx(local), (int64_t) msn, {}, local}); }
        void sack(uint16_t local, uint32_t cack, uint32_t ackPsn)
        { tx.push_back({sackKey(remoteOf(local), P24(cack), P24(ackPsn)), "SACK of qp " + hx(local), -1, {}, local}); }
        // probe response: the probe races with the Writes of its QP, so its cack may be any of cacks
        void probeRsp(uint16_t local, uint16_t id, std::vector<uint32_t> cacks)
        { for (uint32_t& c : cacks) c = P24(c); tx.push_back({probeKey(remoteOf(local), id), "probe response of qp " + hx(local), -1, cacks, local}); }
        // a Write sent (or sent again) by the requestor QP local
        void data(uint16_t local, uint32_t psn)
        { tx.push_back({dataKey(remoteOf(local), P24(psn)), "Write of requestor qp " + hx(local), -1, {}, local}); }
        // an accepted Write of the responder QP w.dqp, written to memory
        void write(const Wr& w, bool lst)
        { if (!w.payload.empty()) mem.push_back({(uint16_t) w.dqp, w.op, w.va & 0xFFFFFFFFFFFFULL, (uint32_t) w.payload.size(), lst, w.payload, w.psn}); }
        void cplOk(uint16_t qpn, uint8_t tag)  { cpl.push_back({qpn, (uint8_t) (tag & 0xF), false}); }
        void cplErr(uint16_t qpn, uint8_t tag) { cpl.push_back({qpn, (uint8_t) (tag & 0xF), true}); }
        void immd(uint16_t qpn, uint32_t v, bool lastOne, bool nodata = false) { imm.push_back({qpn, v, lastOne, nodata}); }
        void qpState(uint16_t qpn, bool err) { qps.push_back({qpn, err}); }
    };

    struct ActTx
    {
        std::string key;
        uint8_t op;
        uint32_t dqp, psn, msn, cack, spdcid, dpdcid;
        bool hasMeta;
        ipUdpMeta meta;
        size_t len;
        bool used;
    };

    ActTx parseTx(const std::vector<uint8_t>& p)
    {
        ActTx a;
        a.used = false;
        a.len = p.size();
        a.op = p.empty() ? 0 : p[0];
        a.dqp = p.size() >= 8  ? (p[5] << 16) | (p[6] << 8) | p[7] : 0;
        a.psn = p.size() >= 12 ? (p[9] << 16) | (p[10] << 8) | p[11] : 0;
        a.msn = 0; a.cack = 0; a.spdcid = 0; a.dpdcid = 0;
        a.hasMeta = false;
        if (p.size() < 12) { a.key = "SHORT tx packet of " + std::to_string(p.size()) + " bytes"; return a; }
        if (a.op == MRC_ACK && p.size() >= 16) {
            a.msn = (p[13] << 16) | (p[14] << 8) | p[15];
            a.key = ackKey(a.dqp, a.psn, p[12]);
        } else if (a.op == MRC_SACK && p.size() >= 12 + SACK_SIZE / 8) {
            ap_uint<SACK_SIZE> raw = 0;
            for (int b = 0; b < (int) (SACK_SIZE / 8); ++b) raw(8 * b + 7, 8 * b) = p[12 + b];
            SackExHeader<DATA_WIDTH> h;
            h.setRawHeader(raw);
            a.cack = h.getCackPsn().to_uint();
            a.spdcid = h.getSpdcid().to_uint();
            a.dpdcid = h.getDpdcid().to_uint();
            a.key = h.isProbeResponse() ? probeKey(a.dqp, h.getProbeId().to_uint()) : sackKey(a.dqp, a.cack, h.getAckPsn().to_uint());
        } else if (a.op == MRC_NACK && p.size() >= 12 + NETH_SIZE / 8) {
            a.key = nackKey(a.dqp, a.psn, p[12 + 2]);
        } else if (a.op == MRC_RDMA_WRITE_ONLY) {
            a.key = dataKey(a.dqp, a.psn);
        } else {
            a.key = "OPCODE " + hx(a.op) + " dqp=" + hx(a.dqp) + " psn=" + hx(a.psn) + " len=" + std::to_string(p.size());
        }
        return a;
    }

    // match everything collected since the last check against e, report, clear the collected outputs
    int check(const std::string& sc, Tb& tb, const Expect& e)
    {
        int failures = 0;
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << sc << "] " << msg << std::endl; ++failures; };
        Collected& c = tb.c;

        if (!tb.curTx.empty())  fail("a tx packet without its last word");
        if (!tb.curMem.empty()) fail("memory payload without its last word");

        // ---- tx packets ----
        std::vector<ActTx> act;
        for (size_t i = 0; i < c.txBytes.size(); ++i) {
            ActTx a = parseTx(c.txBytes[i]);
            if (i < c.txMeta.size()) { a.hasMeta = true; a.meta = c.txMeta[i]; }
            act.push_back(a);
        }
        if (c.txMeta.size() != c.txBytes.size())
            fail(std::to_string(c.txBytes.size()) + " tx packet(s) but " + std::to_string(c.txMeta.size()) + " tx_meta");

        for (const ExpTx& x : e.tx) {
            ActTx* m = nullptr;
            for (ActTx& a : act) if (!a.used && a.key == x.key) { m = &a; break; }
            if (!m) { fail("missing tx " + x.key + " (" + x.desc + (x.msn >= 0 ? ", msn " + std::to_string(x.msn) : "") + ")"); continue; }
            m->used = true;
            if (x.msn >= 0 && m->msn != (uint32_t) x.msn)
                fail("tx " + x.key + ": AETH msn " + std::to_string(m->msn) + " != " + std::to_string(x.msn));
            if (m->op == MRC_ACK && m->len != 16) fail("tx " + x.key + ": length " + std::to_string(m->len) + " != 16");
            if (m->op == MRC_SACK) {
                if (m->len != 12 + SACK_SIZE / 8) fail("tx " + x.key + ": length " + std::to_string(m->len) + " != 48");
                if (m->spdcid != (remoteOf(x.local) & 0xFFFF)) fail("tx " + x.key + ": spdcid " + hx(m->spdcid) + " != remote qpn");
                if (m->dpdcid != (x.local & 0xFFFF))           fail("tx " + x.key + ": dpdcid " + hx(m->dpdcid) + " != local qpn " + hx(x.local));
                if (!x.cacks.empty() && std::find(x.cacks.begin(), x.cacks.end(), m->cack) == x.cacks.end())
                    fail("tx " + x.key + ": cack_psn " + hx(m->cack) + " not one of the PSNs the QP could have had");
            }
            if (m->hasMeta) {
                const bool ctrl = m->op == MRC_ACK || m->op == MRC_SACK || m->op == MRC_NACK;
                const uint8_t tos = m->meta.tos.to_uint();
                if (ctrl && tos != TOS_CTRL) fail("tx " + x.key + ": TOS " + hx(tos) + " != control " + hx(TOS_CTRL));
                if (!ctrl && tos != TOS_DAT) fail("tx " + x.key + ": TOS " + hx(tos) + " != data " + hx(TOS_DAT));
                if (ctrl && m->meta.length != m->len + 4) fail("tx " + x.key + ": tx_meta length " + std::to_string(m->meta.length.to_uint()) + " != " + std::to_string(m->len + 4));
            }
        }
        for (const ActTx& a : act)
            if (!a.used) fail("unexpected tx " + a.key + (a.op == MRC_ACK ? " msn " + std::to_string(a.msn) : ""));

        // Transport ACKs of a QP never go backwards (cack_psn monotonic in emission order)
        {
            std::map<uint32_t, uint32_t> lastCack;
            for (const ActTx& a : act) {
                if (a.op != MRC_ACK || a.key.find("syndrome=0x1f") == std::string::npos) continue;
                auto it = lastCack.find(a.dqp);
                if (it != lastCack.end() && !mrcPsnLE(it->second, a.psn))
                    fail("ACKs to " + hx(a.dqp) + " go backwards: cack " + hx(a.psn) + " after " + hx(it->second));
                lastCack[a.dqp] = a.psn;
            }
        }

        // ---- memory writes: command i owns payload i (one packet each, global order), compared per QP in order ----
        if (c.cmds.size() != c.payloads.size())
            fail(std::to_string(c.cmds.size()) + " memCmd(s) but " + std::to_string(c.payloads.size()) + " payload(s) on mem_write_data");
        {
            std::map<uint16_t, std::vector<size_t> > actBy;
            std::map<uint16_t, std::vector<const ExpMem*> > expBy;
            for (size_t i = 0; i < c.cmds.size(); ++i) actBy[c.cmds[i].qpn.to_uint()].push_back(i);
            for (const ExpMem& x : e.mem) expBy[x.qpn].push_back(&x);
            std::map<uint16_t, bool> qpns;
            for (auto& kv : actBy) qpns[kv.first] = true;
            for (auto& kv : expBy) qpns[kv.first] = true;
            for (auto& kv : qpns) {
                const uint16_t q = kv.first;
                const std::vector<size_t>& av = actBy[q];
                const std::vector<const ExpMem*>& ev = expBy[q];
                for (size_t k = 0; k < std::max(av.size(), ev.size()); ++k) {
                    if (k >= av.size()) { fail("missing memCmd of qp " + hx(q) + " psn " + hx(ev[k]->psn) + " addr " + hx(ev[k]->addr) + " len " + std::to_string(ev[k]->len)); continue; }
                    const memCmd& m = c.cmds[av[k]];
                    if (k >= ev.size()) { fail("unexpected memCmd of qp " + hx(q) + " addr " + hx(m.addr.to_uint64()) + " len " + std::to_string(m.len.to_uint())); continue; }
                    const ExpMem& x = *ev[k];
                    const std::string tag = "memCmd " + std::to_string(k) + " of qp " + hx(q) + " (psn " + hx(x.psn) + "): ";
                    if ((uint8_t) m.op_code != x.op)        fail(tag + "opcode " + hx((unsigned) m.op_code) + " != " + hx(x.op));
                    if (m.addr.to_uint64() != x.addr)       fail(tag + "addr " + hx(m.addr.to_uint64()) + " != " + hx(x.addr));
                    if (m.len.to_uint() != x.len)           fail(tag + "len " + std::to_string(m.len.to_uint()) + " != " + std::to_string(x.len));
                    if ((m.lst == 1) != x.lst)              fail(tag + "lst " + std::to_string(m.lst.to_uint()) + " != " + std::to_string(x.lst));
                    if (av[k] < c.payloads.size() && c.payloads[av[k]] != x.payload)
                        fail(tag + "payload differs (" + std::to_string(c.payloads[av[k]].size()) + " bytes, expected " + std::to_string(x.payload.size()) + ")");
                }
            }
        }

        // ---- requestor completions, per QP in order ----
        {
            std::map<uint16_t, std::vector<const ackMeta*> > actBy;
            std::map<uint16_t, std::vector<const ExpCpl*> > expBy;
            for (const ackMeta& m : c.cpl) actBy[m.qpn.to_uint()].push_back(&m);
            for (const ExpCpl& x : e.cpl)  expBy[x.qpn].push_back(&x);
            std::map<uint16_t, bool> qpns;
            for (auto& kv : actBy) qpns[kv.first] = true;
            for (auto& kv : expBy) qpns[kv.first] = true;
            for (auto& kv : qpns) {
                const uint16_t q = kv.first;
                auto& av = actBy[q];
                auto& ev = expBy[q];
                for (size_t k = 0; k < std::max(av.size(), ev.size()); ++k) {
                    if (k >= av.size()) { fail("missing completion of qp " + hx(q) + " tag " + std::to_string(ev[k]->tag) + (ev[k]->err ? " (in error)" : "")); continue; }
                    if (k >= ev.size()) { fail("unexpected completion of qp " + hx(q) + " dst " + std::to_string(av[k]->dst.to_uint()) + " err " + std::to_string(av[k]->err.to_uint())); continue; }
                    const ackMeta& m = *av[k];
                    const ExpCpl& x = *ev[k];
                    const std::string tag = "completion " + std::to_string(k) + " of qp " + hx(q) + ": ";
                    if (m.dst.to_uint() != x.tag)  fail(tag + "dst (tag) " + std::to_string(m.dst.to_uint()) + " != " + std::to_string(x.tag));
                    if ((m.err == 1) != x.err)     fail(tag + "err " + std::to_string(m.err.to_uint()) + " != " + std::to_string(x.err));
                    if (m.op_code != MRC_ACK)      fail(tag + "opcode " + hx((unsigned) m.op_code));
                    if (m.lst != 1)                fail(tag + "lst 0");
                }
            }
        }

        // ---- WriteIMM completions, per QP in order ----
        {
            std::map<uint16_t, std::vector<const immMeta*> > actBy;
            std::map<uint16_t, std::vector<const ExpImm*> > expBy;
            for (const immMeta& m : c.imm) actBy[m.qpn.to_uint()].push_back(&m);
            for (const ExpImm& x : e.imm)  expBy[x.qpn].push_back(&x);
            std::map<uint16_t, bool> qpns;
            for (auto& kv : actBy) qpns[kv.first] = true;
            for (auto& kv : expBy) qpns[kv.first] = true;
            for (auto& kv : qpns) {
                const uint16_t q = kv.first;
                auto& av = actBy[q];
                auto& ev = expBy[q];
                for (size_t k = 0; k < std::max(av.size(), ev.size()); ++k) {
                    if (k >= av.size()) { fail("missing ImmDt " + hx(ev[k]->imm) + " of qp " + hx(q)); continue; }
                    if (k >= ev.size()) { fail("unexpected ImmDt " + hx(av[k]->imm.to_uint()) + " of qp " + hx(q)); continue; }
                    const immMeta& m = *av[k];
                    const ExpImm& x = *ev[k];
                    const std::string tag = "ImmDt " + std::to_string(k) + " of qp " + hx(q) + ": ";
                    if (m.imm.to_uint() != x.imm)   fail(tag + "imm " + hx(m.imm.to_uint()) + " != " + hx(x.imm));
                    if ((m.last == 1) != x.last)    fail(tag + "last " + std::to_string(m.last.to_uint()) + " != " + std::to_string(x.last));
                    if ((m.nodata == 1) != x.nodata) fail(tag + "nodata " + std::to_string(m.nodata.to_uint()) + " != " + std::to_string(x.nodata));
                }
            }
        }

        // ---- qp_state (host view): multiset ----
        {
            std::vector<bool> used(c.qps.size(), false);
            for (const auto& x : e.qps) {
                bool found = false;
                for (size_t i = 0; i < c.qps.size() && !found; ++i)
                    if (!used[i] && c.qps[i].qpn.to_uint() == x.first && c.qps[i].error == x.second) { used[i] = true; found = true; }
                if (!found) fail(std::string("missing qp_state ") + (x.second ? "ERROR" : "setup") + " of qp " + hx(x.first));
            }
            for (size_t i = 0; i < c.qps.size(); ++i)
                if (!used[i]) fail(std::string("unexpected qp_state ") + (c.qps[i].error ? "ERROR" : "setup") + " of qp " + hx(c.qps[i].qpn.to_uint()));
        }

        tb.c = Collected();
        std::cout << "[SCENARIO " << sc << "] " << (failures ? "FAIL (" + std::to_string(failures) + ")" : std::string("PASS")) << std::endl;
        std::cerr << "[SCENARIO " << sc << "] " << (failures ? "FAIL (" + std::to_string(failures) + ")" : std::string("PASS")) << std::endl;
        return failures;
    }

    // full setup: responder epsn, requestor first PSN, receives, remote QPN. Also expects its qp_state event
    void setupQp(Tb& tb, Expect& e, uint32_t qpn, uint32_t epsn, uint32_t reqPsn, uint16_t recvs = SC_RECVS)
    {
        tb.qp_interface.write(qpContext(READY_RECV, qpn, reqPsn, epsn, SC_RKEY, 0));
        if (recvs) tb.qp_interface.write(qpContext(READY_RECV, qpn, 0, 0, recvs, 0xCAFEBEEF));
        tb.qp_conn.write(ifConnReq(qpn, remoteOf(qpn), SC_REMOTE_IP, SC_REMOTE_PORT));
        if (qpn < MAX_QPS) e.qpState(qpn, false);
    }
    void setMr(Tb& tb, uint32_t qpn, uint32_t key, uint64_t base, uint32_t len)
    {
        tb.qp_interface.write(qpContext(READY_RECV, qpn, 0, 0, key, QPI_MR_SET_KEY));
        tb.qp_interface.write(qpContext(READY_RECV, qpn, (base >> 24) & 0xFFFFFF, base & 0xFFFFFF, len, QPI_MR_SET_REGION));
    }

    // ================================================================================================
    // 1. one QP is requestor and responder at the same time. Its epsn and its first requestor PSN are the same number,
    //    so any mix-up between the responder state and the requestor state shows
    // ================================================================================================
    int scenarioReqRspSameQp(Tb& tb)
    {
        const char* sc = "S1 requestor+responder on one QP";
        Expect e;
        const uint16_t A = 0x20;
        const uint32_t E = 0x000300, P = 0x000300;
        setupQp(tb, e, A, E, P);
        tb.run(80);

        for (int t = 0; t < 3; ++t) { tb.post(A, t); e.data(A, P + t); }
        tb.run(300);

        // back to back: 3 more Writes posted, the peer's Writes and the ACKs of the first Writes interleaved
        for (int t = 3; t < 6; ++t) { tb.post(A, t); e.data(A, P + t); }
        Wr w1 = only(A, E + 0, true,  0x10000, 64, 0x11);
        Wr w2 = only(A, E + 1, true,  0x10100, 202, 0x12);
        Wr w3 = only(A, E + 2, false, 0x10200, 64, 0x13);
        Wr w4 = onlyImm(A, E + 3, true, 0x10300, 100, 0x14, 1, 0xA1A1A1A1);
        tb.send(w1);
        tb.send(buildAck(A, P + 0));
        tb.send(w2);
        tb.send(w3);
        tb.send(buildAck(A, P + 2));
        tb.send(w4);
        tb.run(500);

        Wr w5 = only(A, E + 4, true, 0x10400, 64, 0x15);
        Wr w2dup = only(A, E + 1, true, 0x10100, 202, 0xEE);
        tb.send(buildAck(A, P + 5));
        tb.send(w5);
        tb.send(w2dup);                      // duplicate: re-ACKed with the current cack, not written
        tb.run(SC_DRAIN);

        e.write(w1, false); e.ack(A, E + 0, 1); e.sack(A, E + 0, E + 0);
        e.write(w2, false); e.ack(A, E + 1, 2); e.sack(A, E + 1, E + 1);
        e.write(w3, false);
        e.write(w4, true);  e.ack(A, E + 3, 4); e.sack(A, E + 3, E + 3); e.immd(A, 0xA1A1A1A1, true);
        e.write(w5, false); e.ack(A, E + 4, 5); e.sack(A, E + 4, E + 4);
        e.ack(A, E + 4, 5); e.sack(A, E + 4, E + 1);
        for (int t = 0; t < 6; ++t) e.cplOk(A, t);
        return check(sc, tb, e);
    }

    // ================================================================================================
    // 2. ACK / SACK / NACK of two requestor QPs interleaved with Writes and a probe of two responder QPs, no drain
    // ================================================================================================
    int scenarioCtrlDataInterleave(Tb& tb)
    {
        const char* sc = "S2 control/data interleave";
        Expect e;
        const uint16_t R1 = 0x30, R2 = 0x31, S1 = 0x32, S2 = 0x33;
        const uint32_t P1 = 0x000010, P2 = 0xFFFFFE;  // R2 crosses the 24-bit wrap
        const uint32_t E = 0x005000;                  // same epsn on S1 and S2
        setupQp(tb, e, R1, 0x0, P1);
        setupQp(tb, e, R2, 0x0, P2);
        setupQp(tb, e, S1, E, 0x0);
        setupQp(tb, e, S2, E, 0x0);
        tb.run(100);
        for (int t = 0; t < 4; ++t) { tb.post(R1, t); tb.post(R2, t); e.data(R1, P1 + t); e.data(R2, P2 + t); }
        tb.run(400);

        Wr s1a = only(S1, E + 0, true,  0x32000, 64, 0x21);
        Wr s2b = only(S2, E + 1, true,  0x33100, 128, 0x22);   // ahead of a hole
        Wr s2a = only(S2, E + 0, false, 0x33000, 64, 0x23);    // closes it
        Wr s1b = only(S1, E + 1, true,  0x32100, 96, 0x24);
        tb.send(buildAck(R1, P1 + 0));                  // R1: completes tag 0
        tb.send(s1a);
        tb.send(buildSack(R2, P24(P2 + 1)));            // R2: unack -> P2+2, no completion
        tb.send(s2b);
        tb.send(buildNack(R1, P1 + 2, NACK_TRIMMED));   // R1: P1+2 sent again
        tb.send(buildProbe(S1, 0x0777));
        tb.send(buildNack(R2, P24(P2 + 1), NACK_TRIMMED)); // R2: SACKed, ignored
        tb.send(s2a);
        tb.send(buildAck(R2, P24(P2 + 3)));             // R2: completes tags 0..3
        tb.send(s1b);
        tb.send(buildAck(R1, P1 + 1));                  // R1: completes tag 1
        tb.run(800);
        tb.send(buildAck(R1, P1 + 3));                  // R1: completes tags 2, 3 (after the retransmission went out)
        tb.run(SC_DRAIN);

        e.data(R1, P1 + 2);                             // the retransmission
        e.write(s1a, false); e.ack(S1, E + 0, 1); e.sack(S1, E + 0, E + 0);
        e.write(s2b, false); e.sack(S2, E - 1, E + 1);
        e.probeRsp(S1, 0x0777, {E - 1, E + 0, E + 1});
        e.write(s2a, false); e.ack(S2, E + 1, 2); e.sack(S2, E + 1, E + 0);
        e.write(s1b, false); e.ack(S1, E + 1, 2); e.sack(S1, E + 1, E + 1);
        for (int t = 0; t < 4; ++t) { e.cplOk(R1, t); e.cplOk(R2, t); }
        return check(sc, tb, e);
    }

    // ================================================================================================
    // 3. QP 0 and QP 255 work as responder and requestor; packets to dqp 0x100, 0x1FF, 0x10000, 0x100FF (which alias QP 0 / 255
    //    in 8 or 16 bits) are dropped silently and change nothing on QP 0 / 255
    // ================================================================================================
    int scenarioBoundaryQpns(Tb& tb)
    {
        const char* sc = "S3 boundary QPNs";
        Expect e;
        const uint16_t Q0 = 0x00, Q255 = MAX_QPS - 1;
        const uint32_t E0 = 0xFFFFFF, E255 = 0x123456;
        const uint32_t P0 = 0x40, P255 = 0x50;
        setupQp(tb, e, Q0, E0, P0);
        setupQp(tb, e, Q255, E255, P255);
        tb.run(80);
        tb.post(Q0, 1);   e.data(Q0, P0);
        tb.post(Q255, 2); e.data(Q255, P255);
        tb.run(300);

        Wr a0 = only(Q0, E0, true, 0x40000, 64, 0x31);
        Wr a255 = only(Q255, E255, true, 0x41000, 64, 0x32);
        Wr b0 = only(Q0, E0 + 1, true, 0x40100, 64, 0x33);
        Wr b255 = only(Q255, E255 + 1, true, 0x41100, 64, 0x34);
        tb.send(a0);
        tb.send(only(0x100,   E0 + 1,   true, 0x50000, 64, 0xEE));   // would be the next PSN of QP 0
        tb.send(a255);
        tb.send(only(0x1FF,   E255 + 1, true, 0x50000, 64, 0xEE));   // next PSN of QP 255
        tb.send(only(0x10000, E0 + 1,   true, 0x50000, 64, 0xEE));
        tb.send(only(0x100FF, E255 + 1, true, 0x50000, 64, 0xEE));
        tb.send(onlyImm(0x100, E0 + 1, true, 0x50000, 64, 0xEE, 1, 0xBAD0BAD0));
        tb.send(buildAck(0x100, P0));                   // would complete QP 0's Write
        tb.send(buildAck(0x1FF, P255));
        tb.send(buildAck(0x10000, P0));
        tb.send(buildNack(0x100, P0));                  // would retransmit
        tb.send(buildNack(0x100FF, P255));
        tb.send(buildSack(0x1FF, P255));
        tb.send(buildProbe(0x100, 0x0001));
        tb.send(buildProbe(0x1FF, 0x0002));
        tb.send(buildProbe(0x10000, 0x0003));
        tb.send(b0);
        tb.send(b255);
        tb.send(buildProbe(Q0, 0x0010));
        tb.send(buildProbe(Q255, 0x0011));
        tb.run(600);
        tb.send(buildAck(Q0, P0));
        tb.send(buildAck(Q255, P255));
        tb.run(SC_DRAIN);

        e.write(a0, false);   e.ack(Q0, E0, 1);          e.sack(Q0, E0, E0);
        e.write(a255, false); e.ack(Q255, E255, 1);      e.sack(Q255, E255, E255);
        e.write(b0, false);   e.ack(Q0, E0 + 1, 2);      e.sack(Q0, E0 + 1, E0 + 1);
        e.write(b255, false); e.ack(Q255, E255 + 1, 2);  e.sack(Q255, E255 + 1, E255 + 1);
        e.probeRsp(Q0, 0x0010, {E0, E0 + 1});
        e.probeRsp(Q255, 0x0011, {E255, E255 + 1});
        e.cplOk(Q0, 1);
        e.cplOk(Q255, 2);
        return check(sc, tb, e);
    }

    // ================================================================================================
    // 4. host configuration of qp_num 0x105 (>= MAX_QPS): full setup, receives, conn, memory region. QP 5 must not change:
    //    same MSN, same memory region (key 0x5555), same receive count (2: the third WriteIMM finds no receive)
    // ================================================================================================
    int scenarioConfigBeyondMaxQps(Tb& tb)
    {
        const char* sc = "S4 host config of qpn >= MAX_QPS";
        Expect e;
        const uint16_t Q = 0x05;
        const uint32_t BAD = 0x105;
        const uint32_t E = 0x007000;
        setupQp(tb, e, Q, E, 0x0, 2);
        setMr(tb, Q, 0x5555, 0x500000, 0x10000);
        tb.run(100);

        Wr w1 = onlyImm(Q, E + 0, true, 0x500000, 64, 0x41, 1, 0x50000001); w1.rkey = 0x5555;
        tb.send(w1);
        tb.run(300);

        // the configuration of 0x105: it aliases QP 5 if the tables keep only 8 bits of the QPN
        tb.qp_interface.write(qpContext(READY_RECV, BAD, 0x0, E + 1, 0x9999, 0));       // full setup, epsn = QP 5's next PSN
        tb.qp_interface.write(qpContext(READY_RECV, BAD, 0, 0, 8, 0xCAFEBEEF));          // 8 receives
        tb.qp_conn.write(ifConnReq(BAD, 0x2222, SC_REMOTE_IP, SC_REMOTE_PORT));
        setMr(tb, BAD, 0xBAD0, 0x900000, 0x100);
        tb.run(200);
        tb.send(only(BAD, E + 1, true, 0x900000, 64, 0xEE));                              // dropped: no such QP

        Wr w2 = onlyImm(Q, E + 1, true, 0x500100, 64, 0x42, 2, 0x50000002); w2.rkey = 0x5555;
        Wr w3 = onlyImm(Q, E + 2, true, 0x500200, 64, 0x43, 3, 0x50000003); w3.rkey = 0x5555;
        tb.send(w2);  // MSN 2 (not 1), key 0x5555 still valid, one receive left
        tb.send(w3);  // no receive left: NAK Remote Operational Error, QP 5 to ERROR
        tb.run(SC_DRAIN);

        e.write(w1, true); e.ack(Q, E + 0, 1); e.sack(Q, E + 0, E + 0); e.immd(Q, 0x50000001, true);
        e.write(w2, true); e.ack(Q, E + 1, 2); e.sack(Q, E + 1, E + 1); e.immd(Q, 0x50000002, true);
        e.nak(Q, E + 2, AETH_NAK_REMOTE_OP_ERR, 2);
        e.qpState(Q, true);
        return check(sc, tb, e);
    }

    // ================================================================================================
    // 5. full setup of QP X while a multi-packet message and ACKs of QP Y are in flight back to back: Y unaffected
    // ================================================================================================
    int scenarioResetupWhileInFlight(Tb& tb)
    {
        const char* sc = "S5 re-setup of X while Y in flight";
        Expect e;
        const uint16_t X = 0x50, Y = 0x51;
        const uint32_t E = 0x008000, EX2 = 0x009000, PY = 0x60;
        setupQp(tb, e, X, E, 0x0);
        setupQp(tb, e, Y, E, PY);
        tb.run(80);
        Wr x0 = only(X, E, true, 0x50000, 64, 0x51);
        Wr y0 = only(Y, E, true, 0x51000, 64, 0x52);
        tb.send(x0);
        tb.send(y0);
        tb.post(Y, 0); tb.post(Y, 1); e.data(Y, PY); e.data(Y, PY + 1);
        tb.run(400);

        const uint32_t DL = 2 * PMTU + 100;
        Wr y1 = first(Y, E + 1, true, 0x60000, DL, 0x53);
        Wr y2 = middle(Y, E + 2, true, 0x60000 + PMTU, DL, 0x54);
        Wr y3 = last(Y, E + 3, true, 0x60000 + 2 * PMTU, DL, 0x55);
        Wr y4 = only(Y, E + 4, false, 0x61000, 300, 0x56);
        Wr y5 = only(Y, E + 5, true, 0x61400, 64, 0x57);
        setupQp(tb, e, X, EX2, 0x0);      // X set up again, in the same cycles as Y's traffic
        tb.send(y1);
        tb.send(buildAck(Y, PY));
        tb.send(y2);
        tb.send(y3);
        tb.send(buildAck(Y, PY + 1));
        tb.send(y4);
        tb.send(y5);
        tb.run(400);

        Wr x1 = only(X, EX2, true, 0x50100, 64, 0x58);  // new connection: MSN starts again
        Wr y6 = only(Y, E + 6, true, 0x61800, 64, 0x59);
        tb.send(x1);
        tb.send(y6);
        tb.run(SC_DRAIN);

        e.write(x0, false); e.ack(X, E, 1); e.sack(X, E, E);
        e.write(y0, false); e.ack(Y, E, 1); e.sack(Y, E, E);
        e.write(y1, false); e.ack(Y, E + 1, 1); e.sack(Y, E + 1, E + 1);
        e.write(y2, false); e.ack(Y, E + 2, 1); e.sack(Y, E + 2, E + 2);
        e.write(y3, false); e.ack(Y, E + 3, 2); e.sack(Y, E + 3, E + 3);
        e.write(y4, false);
        e.write(y5, false); e.ack(Y, E + 5, 4); e.sack(Y, E + 5, E + 5);
        e.write(x1, false); e.ack(X, EX2, 1); e.sack(X, EX2, EX2);
        e.write(y6, false); e.ack(Y, E + 6, 5); e.sack(Y, E + 6, E + 6);
        e.cplOk(Y, 0); e.cplOk(Y, 1);
        return check(sc, tb, e);
    }

    // ================================================================================================
    // 6. R_Key violation on X and length error on Z while Y is in the middle of a multi-packet message
    // ================================================================================================
    int scenarioErrorIsolation(Tb& tb)
    {
        const char* sc = "S6 error on X/Z during Y's message";
        Expect e;
        const uint16_t X = 0x60, Z = 0x61, Y = 0x62, W = 0x63;
        const uint32_t E = 0x00A000;
        setupQp(tb, e, W, E, 0x0);
        setupQp(tb, e, X, E, 0x0);
        setupQp(tb, e, Z, E, 0x0);
        setupQp(tb, e, Y, E, 0x0);
        setMr(tb, X, 0x6666, 0x600000, 0x1000);
        tb.run(120);

        const uint32_t DL = 2 * PMTU + 100;
        Wr y0 = first(Y, E + 0, true, 0x62000, DL, 0x61);
        Wr y1 = middle(Y, E + 1, true, 0x62000 + PMTU, DL, 0x62);
        Wr y2 = last(Y, E + 2, true, 0x62000 + 2 * PMTU, DL, 0x63);
        Wr y3 = only(Y, E + 3, true, 0x64000, 64, 0x64);
        Wr xBad = only(X, E + 0, true, 0x600000, 64, 0xEE);                 // wrong key (SC_RKEY instead of 0x6666)
        Wr xOk  = only(X, E + 1, true, 0x600100, 64, 0xEE); xOk.rkey = 0x6666;
        Wr zBad = mkWr(MRC_RDMA_WRITE_ONLY, Z, E + 0, true, 0x610000, 64, 100, 0xEE); // ONLY with dmalen != payload
        Wr zOk  = only(Z, E + 1, true, 0x610100, 64, 0xEE);
        Wr wOk  = only(W, E + 0, true, 0x630000, PMTU, 0x65);                // accepted, completes message 1
        Wr wBad = mkWr(MRC_RDMA_WRITE_ONLY, W, E + 1, true, 0x631000, 64, 32, 0xEE); // right behind it: length error
        tb.send(wOk);
        tb.send(wBad);
        tb.send(y0);
        tb.send(xBad);
        tb.send(y1);
        tb.send(zBad);
        tb.send(xOk);                     // X in ERROR: dropped
        tb.send(y2);
        tb.send(zOk);                     // Z in ERROR: dropped
        tb.send(buildProbe(X, 0x0060));   // X in ERROR: not answered
        tb.send(y3);
        tb.run(SC_DRAIN);

        e.write(y0, false); e.ack(Y, E + 0, 0); e.sack(Y, E + 0, E + 0);
        e.write(y1, false); e.ack(Y, E + 1, 0); e.sack(Y, E + 1, E + 1);
        e.write(y2, false); e.ack(Y, E + 2, 1); e.sack(Y, E + 2, E + 2);
        e.write(y3, false); e.ack(Y, E + 3, 2); e.sack(Y, E + 3, E + 3);
        e.nak(X, E + 0, AETH_NAK_REMOTE_ACCESS, 0);
        e.nak(Z, E + 0, AETH_NAK_INVALID_REQ, 0);
        // the NAK carries the MSN of the last completed message: wOk's, although wOk's MSN update is still in flight
        e.write(wOk, false); e.ack(W, E + 0, 1); e.sack(W, E + 0, E + 0);
        e.nak(W, E + 1, AETH_NAK_INVALID_REQ, 1);
        e.qpState(W, true);
        e.qpState(X, true);
        e.qpState(Z, true);
        return check(sc, tb, e);
    }

    // ================================================================================================
    // 7. control packets shorter than their extension header (UDP length and bytes both short): dropped, nothing changes,
    //    the next packets of the same QPs are processed normally
    // ================================================================================================
    int scenarioMalformedCtrl(Tb& tb)
    {
        const char* sc = "S7 malformed control packets";
        Expect e;
        const uint16_t R = 0x70, S = 0x71;
        const uint32_t P = 0x20, E = 0x00B000;
        setupQp(tb, e, R, 0x0, P);
        setupQp(tb, e, S, E, 0x0);
        tb.run(80);
        for (int t = 0; t < 4; ++t) { tb.post(R, t); e.data(R, P + t); }
        tb.run(400);

        tb.send(truncateTo(buildAck(R, P + 3), 12 + AETH_SIZE / 8 - 1));     // would complete all four
        tb.send(truncateTo(buildAck(R, P + 3), 12));                         // BTH only
        tb.send(truncateTo(buildSack(R, P + 1), 12 + SACK_SIZE / 8 - 1));    // would move unack to P+2 (then the NACK below is ignored)
        tb.send(truncateTo(buildSack(R, P + 1), 12 + SETH_SIZE / 8));        // SETH without CC_STATE
        tb.send(truncateTo(buildNack(R, P + 2), 12 + NETH_SIZE / 8 - 1));    // would retransmit P+2
        tb.send(truncateTo(buildProbe(S, 0x0099), 12 + PETH_SIZE / 8 - 1));  // would be answered
        tb.send(truncateTo(buildProbe(S, 0x0098), 12));
        Wr s0 = only(S, E, true, 0x71000, 64, 0x71);
        tb.send(buildNack(R, P + 1, NACK_TRIMMED));     // valid: P+1 sent again
        tb.send(buildProbe(S, 0x009A));                 // valid: answered
        tb.send(s0);
        tb.send(buildAck(R, P + 0));                    // valid: completes tag 0
        tb.run(800);
        tb.send(buildAck(R, P + 3));
        tb.run(SC_DRAIN);

        e.data(R, P + 1);
        e.probeRsp(S, 0x009A, {E - 1, E});
        e.write(s0, false); e.ack(S, E, 1); e.sack(S, E, E);
        for (int t = 0; t < 4; ++t) e.cplOk(R, t);
        return check(sc, tb, e);
    }

    // ================================================================================================
    // 8. 16 QPs, single-packet Writes round robin back to back with mixed BTH.a, holes on 5 QPs filled later, and a duplicate
    //    immediately followed by a new Write on the same QP (its ACK must carry the MSN of its cack, not a later one)
    // ================================================================================================
    int scenarioManyQps(Tb& tb)
    {
        const char* sc = "S8 16 QPs round robin";
        Expect e;
        const int N = 16;
        auto qp = [](int i) { return (uint16_t) (0x80 + i); };
        auto ep = [](int i) { return i == N - 1 ? 0xFFFFFEu : 0x00C000u + 0x111u * i; };
        auto hole = [](int i) { return i % 3 == 1; };      // 1, 4, 7, 10, 13
        for (int i = 0; i < N; ++i) setupQp(tb, e, qp(i), ep(i), 0x0);
        tb.run(N * 10 + 100);

        std::vector<std::vector<Wr> > w(N);
        for (int i = 0; i < N; ++i) {
            const uint64_t va = 0x800000 + 0x10000 * i;
            w[i].push_back(only(qp(i), ep(i) + 0, i % 2 == 1, va + 0x000, 64 + 8 * i, 0x10 + i));
            w[i].push_back(only(qp(i), ep(i) + 1, i % 3 == 0, va + 0x100, 32, 0x30 + i));
            if (hole(i)) {
                w[i].push_back(only(qp(i), ep(i) + 3, true,  va + 0x300, 48, 0x50 + i));   // ahead of the hole
                w[i].push_back(only(qp(i), ep(i) + 2, false, va + 0x200, 40, 0x70 + i));   // closes it
            } else {
                w[i].push_back(only(qp(i), ep(i) + 2, true, va + 0x200, 40, 0x70 + i));
            }
        }
        for (int i = 0; i < N; ++i) tb.send(w[i][0]);
        for (int i = 0; i < N; ++i) tb.send(w[i][1]);
        // QP 2: duplicate of +2 right behind +2 itself (its ACK leaves before +2's MSN update is certain to be done)
        Wr dup2 = only(qp(2), ep(2) + 2, false, 0x820200, 40, 0xEE);
        for (int i = 0; i < N; ++i) { tb.send(w[i][2]); if (i == 2) tb.send(dup2); }
        // QP 5: duplicate of +1, right behind it a new Write +3
        Wr dup5 = only(qp(5), ep(5) + 1, false, 0x850100, 32, 0xEE);
        Wr new5 = only(qp(5), ep(5) + 3, true, 0x850300, 64, 0x99);
        tb.send(dup5);
        tb.send(new5);
        for (int i = 0; i < N; ++i) if (hole(i)) tb.send(w[i][3]);
        tb.run(SC_DRAIN + 2000);

        for (int i = 0; i < N; ++i) {
            const uint16_t q = qp(i);
            const uint32_t E = ep(i);
            e.write(w[i][0], false); if (i % 2 == 1) { e.ack(q, E, 1); e.sack(q, E, E); }
            e.write(w[i][1], false); if (i % 3 == 0) { e.ack(q, E + 1, 2); e.sack(q, E + 1, E + 1); }
            if (hole(i)) {
                e.write(w[i][2], false); e.sack(q, E + 1, E + 3);
                e.write(w[i][3], false); e.ack(q, E + 3, 4); e.sack(q, E + 3, E + 2);
            } else {
                e.write(w[i][2], false); e.ack(q, E + 2, 3); e.sack(q, E + 2, E + 2);
            }
        }
        // DUT BUG?: a duplicate's ACK (rx_ibh_fsm, ackEvent without validMsn) takes its MSN from msn_table when generate_exh sends it,
        // not the MSN of its cack: right behind the Write it duplicates it reads a stale MSN (2 for cack +2), and with a new Write
        // right behind it reads a later one (4 for cack +2). Expected: the MSN of the cack_psn it carries, 3 in both cases
        e.ack(qp(2), ep(2) + 2, 3); e.sack(qp(2), ep(2) + 2, ep(2) + 2);   // the duplicate of +2
        e.ack(qp(5), ep(5) + 2, 3); e.sack(qp(5), ep(5) + 2, ep(5) + 1);   // the duplicate of +1
        e.write(new5, false); e.ack(qp(5), ep(5) + 3, 4); e.sack(qp(5), ep(5) + 3, ep(5) + 3);
        return check(sc, tb, e);
    }

    // ================================================================================================
    // 9. WriteIMMs of 4 QPs (same epsn) interleaved, held behind holes and released by the hole-filling packets
    // ================================================================================================
    int scenarioWriteImmInterleaved(Tb& tb)
    {
        const char* sc = "S9 WriteIMM interleaved";
        Expect e;
        const uint16_t Q0 = 0x90, Q1 = 0x91, Q2 = 0x92, Q3 = 0x93;
        const uint32_t E = 0x00D000;
        for (uint16_t q : {Q0, Q1, Q2, Q3}) setupQp(tb, e, q, E, 0x0, 16);
        tb.run(120);

        const uint32_t DL = PMTU + 40;
        Wr a0 = onlyImm(Q0, E + 1, true,  0x900100, 64, 0x01, 1, 0x90000001);   // ahead
        Wr a1 = onlyImm(Q0, E + 2, false, 0x900200, 60, 0x02, 2, 0x90000002);   // ahead
        Wr a2 = only(Q0, E + 0, true, 0x900000, 64, 0x03);                      // fills: releases 2
        Wr b0 = onlyImm(Q1, E + 0, true,  0x910000, 64, 0x11, 1, 0x91000001);   // in order: released at once
        Wr b1 = onlyImm(Q1, E + 2, true,  0x910200, 45, 0x12, 2, 0x91000002);   // ahead, AR
        Wr b2 = only(Q1, E + 1, false, 0x910100, 64, 0x13);                     // fills (a = 0, pending AR answered)
        Wr c0 = lastImm(Q2, E + 1, true, 0x920000 + PMTU, DL, 0x21, 1, 0x92000001); // LAST_IMM ahead of its FIRST
        Wr c1 = first(Q2, E + 0, false, 0x920000, DL, 0x22);                        // fills
        Wr c2 = onlyImm(Q2, E + 2, true, 0x930000, 0, 0x23, 2, 0x92000002);         // zero length, in order
        Wr d0 = onlyImm(Q3, E + 3, true,  0x930300, 64, 0x31, 3, 0x93000003);
        Wr d1 = onlyImm(Q3, E + 1, false, 0x930100, 64, 0x32, 1, 0x93000001);
        Wr d2 = onlyImm(Q3, E + 2, false, 0x930200, 64, 0x33, 2, 0x93000002);
        Wr d3 = only(Q3, E + 0, false, 0x930000, 64, 0x34);                         // fills: releases 3
        for (const Wr* p : {&a0, &b0, &c0, &d0, &a1, &b1, &c1, &d1, &a2, &b2, &c2, &d2, &d3}) tb.send(*p);
        tb.run(SC_DRAIN);

        e.write(a0, false); e.sack(Q0, E - 1, E + 1);
        e.write(a1, false);
        e.write(a2, true);  e.ack(Q0, E + 2, 3); e.sack(Q0, E + 2, E + 0);
        e.immd(Q0, 0x90000001, false); e.immd(Q0, 0x90000002, true);

        e.write(b0, true);  e.ack(Q1, E + 0, 1); e.sack(Q1, E + 0, E + 0); e.immd(Q1, 0x91000001, true);
        e.write(b1, false); e.sack(Q1, E + 0, E + 2);
        e.write(b2, true);  e.ack(Q1, E + 2, 3); e.sack(Q1, E + 2, E + 1); e.immd(Q1, 0x91000002, true);

        e.write(c0, false); e.sack(Q2, E - 1, E + 1);
        e.write(c1, true);  e.ack(Q2, E + 1, 1); e.sack(Q2, E + 1, E + 0); e.immd(Q2, 0x92000001, true);
        /* c2: no data */   e.ack(Q2, E + 2, 2); e.sack(Q2, E + 2, E + 2); e.immd(Q2, 0x92000002, true, true);

        e.write(d0, false); e.sack(Q3, E - 1, E + 3);
        e.write(d1, false);
        e.write(d2, false);
        e.write(d3, true);  e.ack(Q3, E + 3, 4); e.sack(Q3, E + 3, E + 0);
        e.immd(Q3, 0x93000001, false); e.immd(Q3, 0x93000002, false); e.immd(Q3, 0x93000003, true);
        return check(sc, tb, e);
    }

} // namespace

int runMrcScenariosTest()
{
    Tb tb;
    int failures = 0;
    failures += scenarioReqRspSameQp(tb);
    failures += scenarioCtrlDataInterleave(tb);
    failures += scenarioBoundaryQpns(tb);
    failures += scenarioResetupWhileInFlight(tb);
    failures += scenarioErrorIsolation(tb);
    failures += scenarioMalformedCtrl(tb);
    failures += scenarioManyQps(tb);
    failures += scenarioWriteImmInterleaved(tb);
    // last: it writes msn/mr/conn tables at index 0x105 (out of bounds in C simulation)
    failures += scenarioConfigBeyondMaxQps(tb);
    std::cerr << "[MRC SCENARIOS] " << failures << " failed check(s)" << std::endl;
    return failures;
}
