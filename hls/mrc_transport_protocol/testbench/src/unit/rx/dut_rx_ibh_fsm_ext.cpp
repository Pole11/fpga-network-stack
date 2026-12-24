#include <cstdint>
#include <algorithm>
#include <deque>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "rocev2_config.hpp"
#include "util.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/rx/rx_ibh_fsm.hpp"

// Extension of dut_rx_ibh_fsm.cpp: sequences and interleavings instead of one preloaded packet at a time.
//
// The bench is a STATEFUL fake state_table for the responder fields: it applies every rxStateReq write
// (an error write moves the QP to ERROR, its reads say valid = false from then on), answers reads in FIFO
// order with the state at the time the read is served (so a read after a write sees the write, like
// state_table), and can delay each response by 0..N calls. Next to it a small reference model keeps the
// expected per-QP state (6.3.1, 6.3.3, 7.5.2, Tables 6-14 / 6-15): every packet is checked against it
// (read, drop decision, metaOut, ACK/NAK, SACK, state write, drop counter) in the order the module must
// process them, and every output is matched to the packet by the call that produced it.
//
// Not modelled (checked in detail by dut_rx_ibh_fsm.cpp): lowest_unsacked_psn. Here a SACK is only checked
// to be consistent: bitmap bit i = PSN cack + sack_offset + i received, and the window rotates past it
// (lowest_unsacked_psn written = cack + sack_offset + 64).
// Out of the window: only dropped / no metaOut / no ACK / no SACK / no state write are asserted, nackOut
// is not (PSN_OOR_WINDOW NACK still undecided).

namespace
{
    const uint32_t PSN_MASK = 0xFFFFFF;
    const uint32_t PSN_HALF = 0x800000;

    uint32_t psnAdd(uint32_t psn, int64_t delta) { return (uint32_t) (((int64_t) psn + delta) & PSN_MASK); }
    uint32_t psnDist(uint32_t from, uint32_t to) { return (to - from) & PSN_MASK; }
    bool psnLE(uint32_t a, uint32_t b) { return psnDist(a, b) < PSN_HALF; }
    bool psnLT(uint32_t a, uint32_t b) { return a != b && psnLE(a, b); }

    bool isWriteOp(mrcOpCode op) { return op >= MRC_RDMA_WRITE_FIRST && op <= MRC_RDMA_WRITE_ONLY_IMM; }
    bool isImmOp(mrcOpCode op)   { return op == MRC_RDMA_WRITE_LAST_IMM || op == MRC_RDMA_WRITE_ONLY_IMM; }
    bool isLastOp(mrcOpCode op)  { return op == MRC_RDMA_WRITE_LAST || op == MRC_RDMA_WRITE_LAST_IMM || op == MRC_RDMA_WRITE_ONLY || op == MRC_RDMA_WRITE_ONLY_IMM; }
    const char* opName(mrcOpCode op)
    {
        switch (op) {
        case MRC_RDMA_WRITE_FIRST:    return "FIRST";
        case MRC_RDMA_WRITE_MIDDLE:   return "MIDDLE";
        case MRC_RDMA_WRITE_LAST:     return "LAST";
        case MRC_RDMA_WRITE_LAST_IMM: return "LAST_IMM";
        case MRC_RDMA_WRITE_ONLY:     return "ONLY";
        case MRC_RDMA_WRITE_ONLY_IMM: return "ONLY_IMM";
        default:                      return "OP?";
        }
    }

    int popcount(const ap_uint<MRC_MPR>& b) { int n = 0; for (int i = 0; i < MRC_MPR; i++) n += b[i]; return n; }

    rxStateRsp zeroState()
    {
        rxStateRsp s(0, 0, 0, 0);
        s.bitmap = 0; s.lastmap = 0; s.immmap = 0; s.prevAr = false;
        s.maxRcvPsn = 0; s.lowestUnsackedPsn = 0; s.rcvdBytes = 0; s.sackTriggerCnt = 0;
        s.rqmsn = 0; s.recvsPosted = 0; s.recvsUsed = 0; s.valid = false;
        return s;
    }

    // ---------------------------------------------------------------------------------------------
    // packets
    // ---------------------------------------------------------------------------------------------
    struct Pkt
    {
        mrcOpCode op;
        uint32_t qpn;        // 24 bits
        uint32_t psn;        // 24 bits
        uint16_t payload;    // bytes between the headers and the ICRC (no pad)
        bool ar = false, rtx = false, ts = false, ecn = false;
        uint16_t rqmsn = 0;  // METH RQMSN (WriteIMMs)
        int64_t dmaLen = -1; // RETH DMA length, -1 = what a correct requestor sends
        bool keyOk = true;
        int64_t room = -1;   // -1 = no memory region
        uint8_t dscp = 0;
        int lenDelta = 0;    // added to the UDP length: a length error on purpose
        uint32_t entropy = 0;
        uint16_t txTs = 0;

        Pkt(mrcOpCode op, uint32_t qpn, uint32_t psn, uint16_t payload) : op(op), qpn(qpn), psn(psn), payload(payload) {}
        Pkt A() const           { Pkt p = *this; p.ar = true; return p; }
        Pkt Rtx() const         { Pkt p = *this; p.rtx = true; return p; }
        Pkt Ecn() const         { Pkt p = *this; p.ecn = true; return p; }
        Pkt Ts() const          { Pkt p = *this; p.ts = true; return p; }
        Pkt Dma(int64_t d) const{ Pkt p = *this; p.dmaLen = d; return p; }
        Pkt BadKey() const      { Pkt p = *this; p.keyOk = false; return p; }
        Pkt Room(int64_t r) const { Pkt p = *this; p.room = r; return p; }
        Pkt Dscp(uint8_t d) const { Pkt p = *this; p.dscp = d; return p; }
        Pkt Len(int d) const    { Pkt p = *this; p.lenDelta = d; return p; }
        Pkt Psn(uint32_t s) const { Pkt p = *this; p.psn = s & PSN_MASK; return p; }
    };

    Pkt Only(uint32_t qpn, uint32_t psn, uint16_t pay = 1000) { return Pkt(MRC_RDMA_WRITE_ONLY, qpn, psn & PSN_MASK, pay); }
    Pkt OnlyImm(uint32_t qpn, uint32_t psn, uint16_t rqmsn, uint16_t pay = 8) { Pkt p(MRC_RDMA_WRITE_ONLY_IMM, qpn, psn & PSN_MASK, pay); p.rqmsn = rqmsn; return p; }
    Pkt First(uint32_t qpn, uint32_t psn, uint32_t dma) { return Pkt(MRC_RDMA_WRITE_FIRST, qpn, psn & PSN_MASK, PMTU).Dma(dma); }
    Pkt Middle(uint32_t qpn, uint32_t psn, uint32_t dma) { return Pkt(MRC_RDMA_WRITE_MIDDLE, qpn, psn & PSN_MASK, PMTU).Dma(dma); }
    Pkt Last(uint32_t qpn, uint32_t psn, uint16_t pay, uint32_t dma) { return Pkt(MRC_RDMA_WRITE_LAST, qpn, psn & PSN_MASK, pay).Dma(dma); }
    Pkt LastImm(uint32_t qpn, uint32_t psn, uint16_t pay, uint32_t dma, uint16_t rqmsn) { Pkt p(MRC_RDMA_WRITE_LAST_IMM, qpn, psn & PSN_MASK, pay); p.dmaLen = dma; p.rqmsn = rqmsn; return p; }

    // UDP + BTH + METH + [TSETH] + RETH + [ImmDt] + ICRC (Table 6-2)
    int hdrBytes(const Pkt& p) { return 8 + 12 + 4 + (p.ts ? 4 : 0) + 16 + (isImmOp(p.op) ? 4 : 0) + 4; }
    uint16_t udpLen(const Pkt& p) { return (uint16_t) (hdrBytes(p) + p.payload + p.lenDelta); }
    uint32_t dmaLenOf(const Pkt& p)
    {
        if (p.dmaLen >= 0) return (uint32_t) p.dmaLen;
        if (p.op == MRC_RDMA_WRITE_ONLY || p.op == MRC_RDMA_WRITE_ONLY_IMM) return p.payload;
        if (p.op == MRC_RDMA_WRITE_LAST || p.op == MRC_RDMA_WRITE_LAST_IMM) return PMTU + p.payload;
        return 0x100000u;
    }
    // every packet carries its own entropy and timestamp, so a reflected value tells which packet it came from
    void tagAll(std::vector<Pkt>& v, uint32_t tag)
    {
        for (size_t i = 0; i < v.size(); i++) {
            v[i].entropy = 0xE0000000u | ((tag & 0xFF) << 16) | (uint32_t) i;
            v[i].txTs    = (uint16_t) (((tag & 0xFF) << 8) | (i & 0xFF));
        }
    }
    std::string describe(const Pkt& p)
    {
        std::ostringstream o;
        o << opName(p.op) << " qp 0x" << std::hex << p.qpn << " psn 0x" << p.psn;
        return o.str();
    }

    // ---------------------------------------------------------------------------------------------
    // bench: the module, a stateful fake state_table and the outputs logged with the call that produced them
    // ---------------------------------------------------------------------------------------------
    template <typename T> struct Rec { T v; int call; };
    struct DropRec { bool drop; uint32_t reg; int call; };

    struct Lcg
    {
        uint32_t s;
        explicit Lcg(uint32_t seed) : s(seed) {}
        uint32_t next() { s = s * 1664525u + 1013904223u; return s >> 8; }
        uint32_t operator()(uint32_t n) { return n ? next() % n : 0; }
    };

    template <int INSTID>
    struct TestBench
    {
#ifdef DBG_IBV
        hls::stream<psnPkg>         m_axis_dbg;
#endif
        hls::stream<ibhMeta>        metaIn;
        hls::stream<rxUdpInfo>      udpInfoIn;
        hls::stream<exhMeta>        exhMetaFifo;
        hls::stream<probeEvent>     probeIn;
        hls::stream<rxStateRsp>     stateTable_rsp;
        hls::stream<rxStateReq>     stateTable_upd_req;
        hls::stream<ibhMeta>        metaOut;
        hls::stream<ackEvent>       ibhEventFifo;
        hls::stream<sackEvent>      sackOut;
        hls::stream<nackEvent>      nackOut;
        hls::stream<bool>           ibhDropFifo;
        hls::stream<fwdPolicy>      ibhDropMetaFifo;
        ap_uint<32>                 regInvalidPsnDropCount = 0;

        // fake state_table, responder fields: index qpn % MAX_QPS for reads, valid only for qpn < MAX_QPS (like state_table)
        std::map<uint32_t, rxStateRsp> table;
        int latency = 0;           // calls between serving a read and its response being visible
        int maxRandomLatency = -1; // >= 0: random latency 0..max per read, FIFO order kept
        Lcg rng{0xC0FFEE};
        std::deque<std::pair<int, rxStateRsp> > pending;
        int lastRelease = 0;
        int call = 0;
        int ignoredWrites = 0;     // writes to qpn >= MAX_QPS (state_table ignores them, the module should never send one)

        std::deque<Rec<uint32_t> >   reads;
        std::deque<Rec<rxStateReq> > writes;
        std::deque<Rec<ibhMeta> >    metas;
        std::deque<Rec<ackEvent> >   acks;
        std::deque<Rec<sackEvent> >  sacks;
        std::deque<Rec<nackEvent> >  nacks;
        std::deque<DropRec>          drops;
        std::deque<Rec<fwdPolicy> >  policies;

        rxStateRsp& entry(uint32_t qpn)
        {
            auto it = table.find(qpn);
            if (it == table.end()) it = table.insert(std::make_pair(qpn, zeroState())).first;
            return it->second;
        }

        void tickOneCycle()
        {
            rx_ibh_fsm<INSTID>(
#ifdef DBG_IBV
                m_axis_dbg,
#endif
                metaIn, udpInfoIn, exhMetaFifo, probeIn, stateTable_rsp,
                stateTable_upd_req, metaOut, ibhEventFifo, sackOut, nackOut, ibhDropFifo, ibhDropMetaFifo,
                regInvalidPsnDropCount);
            ++call;
#ifdef DBG_IBV
            while (!m_axis_dbg.empty()) m_axis_dbg.read();
#endif
            // state table: requests served in order
            while (!stateTable_upd_req.empty()) {
                const rxStateReq req = stateTable_upd_req.read();
                const uint32_t qpn = req.qpn.to_uint();
                if (req.write) {
                    writes.push_back({req, call});
                    if (qpn >= MAX_QPS) { ++ignoredWrites; continue; }
                    rxStateRsp& e = entry(qpn);
                    e.epsn = req.epsn; e.bitmap = req.bitmap; e.lastmap = req.lastmap; e.immmap = req.immmap; e.prevAr = req.prevAr;
                    e.maxRcvPsn = req.maxRcvPsn; e.lowestUnsackedPsn = req.lowestUnsackedPsn; e.rcvdBytes = req.rcvdBytes;
                    e.sackTriggerCnt = req.sackTriggerCnt; e.rqmsn = req.rqmsn; e.recvsUsed = req.recvsUsed;
                    if (req.error) e.valid = false; // QP to ERROR: its packets are dropped from now on
                } else {
                    reads.push_back({qpn, call});
                    rxStateRsp rsp = entry(qpn % MAX_QPS);
                    rsp.valid = rsp.valid && qpn < MAX_QPS;
                    const int lat = maxRandomLatency >= 0 ? (int) rng((uint32_t) maxRandomLatency + 1) : latency;
                    const int release = std::max(lastRelease, call + lat);
                    lastRelease = release;
                    pending.push_back(std::make_pair(release, rsp));
                }
            }
            while (!pending.empty() && pending.front().first <= call) {
                stateTable_rsp.write(pending.front().second);
                pending.pop_front();
            }
            while (!metaOut.empty())         metas.push_back({metaOut.read(), call});
            while (!ibhEventFifo.empty())    acks.push_back({ibhEventFifo.read(), call});
            while (!sackOut.empty())         sacks.push_back({sackOut.read(), call});
            while (!nackOut.empty())         nacks.push_back({nackOut.read(), call});
            while (!ibhDropFifo.empty())     drops.push_back({ibhDropFifo.read(), regInvalidPsnDropCount.to_uint(), call});
            while (!ibhDropMetaFifo.empty()) policies.push_back({ibhDropMetaFifo.read(), call});
        }
        void tick(int n) { for (int i = 0; i < n; i++) tickOneCycle(); }
        // ticks until `n` drop decisions are logged in total (or maxCalls)
        void tickUntilDrops(size_t n, int maxCalls) { for (int i = 0; i < maxCalls && drops.size() < n; i++) tickOneCycle(); }
        void tickUntilReads(size_t n, int maxCalls) { for (int i = 0; i < maxCalls && reads.size() < n; i++) tickOneCycle(); }

        void pushMeta(const Pkt& p) { metaIn.write(ibhMeta(p.op, 0xFFFF, p.qpn, p.psn, true, p.ar, p.rtx, p.ts)); }
        void pushExh(const Pkt& p)
        {
            exhMeta e(1, p.rqmsn, p.txTs, dmaLenOf(p));
            e.keyOk = p.keyOk;
            if (p.room >= 0) e.room = (uint32_t) p.room;
            exhMetaFifo.write(e);
        }
        void pushUdp(const Pkt& p) { udpInfoIn.write(rxUdpInfo(udpLen(p), p.entropy, p.ecn, p.dscp)); }
        void push(const Pkt& p) { pushMeta(p); pushExh(p); pushUdp(p); }
        void pushAll(const std::vector<Pkt>& v) { for (const Pkt& p : v) push(p); }
    };

    // ---------------------------------------------------------------------------------------------
    // reference: what the responder state of a QP must be (6.3.1, 6.3.3, 7.5.2, Tables 6-14 / 6-15)
    // ---------------------------------------------------------------------------------------------
    struct RefQp
    {
        bool valid = false;
        uint32_t epsn = 0;
        ap_uint<MRC_MPR> bitmap = 0, lastmap = 0, immmap = 0; // bit i = PSN epsn + i
        bool prevAr = false;     // an AR not yet covered by max_rcv_psn
        uint32_t maxRcvPsn = 0;
        uint32_t rcvdBytes = 0;  // nominal bytes (udp length + 40) of every non-trimmed request
        uint32_t cnt = 0;        // sack_trigger_cnt
        uint16_t rqmsn = 1;      // RQMSN ring head
        uint16_t posted = 0, used = 0;
    };
    struct Ref
    {
        std::map<uint32_t, RefQp> qps;
        uint32_t dropCount = 0;
        bool valid(uint32_t qpn) const { auto it = qps.find(qpn); return qpn < MAX_QPS && it != qps.end() && it->second.valid; }
    };

    // a QP setup: like qp_interface -> state_table (lowest_unsacked_psn = max_rcv_psn = epsn - 1, maps empty)
    template <int ID>
    void setupQp(TestBench<ID>& tb, Ref& ref, uint32_t qpn, uint32_t epsn, uint16_t rqmsn = 1, uint16_t posted = 0,
                 uint16_t used = 0, uint32_t cnt = 0, uint32_t rcvd = 0)
    {
        RefQp q;
        q.valid = true; q.epsn = epsn; q.maxRcvPsn = psnAdd(epsn, -1); q.rcvdBytes = rcvd; q.cnt = cnt;
        q.rqmsn = rqmsn; q.posted = posted; q.used = used;
        ref.qps[qpn] = q;
        rxStateRsp s = zeroState();
        s.epsn = epsn; s.oldest_outstanding_psn = epsn; s.max_forward = epsn; s.retryCounter = 0x7;
        s.maxRcvPsn = psnAdd(epsn, -1); s.lowestUnsackedPsn = psnAdd(epsn, -1);
        s.rcvdBytes = rcvd; s.sackTriggerCnt = cnt; s.rqmsn = rqmsn; s.recvsPosted = posted; s.recvsUsed = used; s.valid = true;
        tb.table[qpn] = s;
    }

    enum Kind { ACCEPT, DUP, OOW, SILENT, NAK, TRIM };
    struct Exp
    {
        Kind kind = SILENT;
        uint8_t nakCode = 0;
        uint32_t nakPsn = 0;
        uint32_t msnInc = 0, immInc = 0;
        uint32_t cack = 0;
        bool ackReq = false, sackReq = false;
        uint16_t rqmsnHead = 0;
        bool sack = false;
        bool write = false, writeError = false;
        RefQp after;
    };

    Exp model(Ref& ref, const Pkt& p)
    {
        Exp e;
        if (!ref.valid(p.qpn) || !isWriteOp(p.op)) { e.kind = SILENT; return e; } // no QP / QP in ERROR: silently dropped, nothing counted
        RefQp& q = ref.qps[p.qpn];
        const bool trimmed = p.dscp == DSCP_TRIMMED || p.dscp == DSCP_TRIMMED_LASTHOP;
        const uint32_t d = psnDist(q.epsn, p.psn);
        const bool fresh  = d < MRC_MPR && !q.bitmap[d];
        const bool seen   = d < MRC_MPR && q.bitmap[d];
        const bool behind = d > PSN_HALF; // PSN < ePSN (serial arithmetic): a duplicate
        const uint16_t len = udpLen(p);
        const uint32_t inc = std::max<int>(len - hdrBytes(p), 1024); // max(payload, MIN_ACK_PACKET_SIZE)

        if (fresh && trimmed) { // NACK TRIMMED, bitmap untouched, nothing written (7.5.3)
            e.kind = TRIM; e.after = q; return e;
        }
        if (fresh) {
            const int payLen = p.payload + p.lenDelta;
            const bool badLen = p.lenDelta != 0; // the scenarios only break the length on purpose
            const bool wimm   = isImmOp(p.op) && (uint16_t) (p.rqmsn - q.rqmsn) >= MRC_MAX_WIMM;
            const bool badAcc = dmaLenOf(p) != 0 && (!p.keyOk || (p.room >= 0 && payLen > p.room));
            if (badLen || wimm || badAcc) { // NAK, QP to ERROR, packet dropped (Tables 6-14, 6-15)
                e.kind = NAK; e.nakCode = (badLen || wimm) ? AETH_NAK_INVALID_REQ : AETH_NAK_REMOTE_ACCESS; e.nakPsn = p.psn;
                e.write = true; e.writeError = true; q.valid = false; e.after = q; return e;
            }
            q.rcvdBytes += len + 40;
            q.cnt += inc;
            if (psnLT(q.maxRcvPsn, p.psn)) q.maxRcvPsn = p.psn;
            q.bitmap[d] = 1; q.lastmap[d] = isLastOp(p.op); q.immmap[d] = isImmOp(p.op);
            const uint16_t avail = (uint16_t) (q.posted - q.used);
            uint32_t msn = 0, imm = 0;
            bool noRecv = false;
            while (q.bitmap[0]) { // release everything up to the first hole
                if (q.immmap[0]) {
                    if (imm == avail && !noRecv) { noRecv = true; e.nakPsn = q.epsn; } // first WriteIMM without a receive WQE
                    imm++;
                }
                msn += q.lastmap[0];
                q.bitmap >>= 1; q.lastmap >>= 1; q.immmap >>= 1;
                q.epsn = psnAdd(q.epsn, 1);
            }
            e.msnInc = msn; e.immInc = imm;
            e.cack = psnAdd(q.epsn, -1);
            e.rqmsnHead = q.rqmsn;
            q.rqmsn += imm;
            const bool prev   = q.prevAr || p.ar;
            const bool arDone = prev && e.cack == q.maxRcvPsn;
            q.prevAr = prev && !arDone;
            e.ackReq  = (p.ar && psnLE(p.psn, e.cack)) || arDone;            // 6.3.1 rule 4
            e.sackReq = p.ar || p.rtx || p.ecn || arDone || q.cnt > MRC_SACK_GEN_THRESHOLD; // 7.5.2
            if (noRecv) { // NAK Remote Operational Error, QP to ERROR, no completion released (6.3.3, Table 6-15)
                e.kind = NAK; e.nakCode = AETH_NAK_REMOTE_OP_ERR;
                e.write = true; e.writeError = true; q.valid = false; e.after = q; return e;
            }
            q.used += imm;
            e.kind = ACCEPT; e.write = true;
            if (e.sackReq) { e.sack = true; q.cnt = 0; }
            e.after = q;
            return e;
        }
        if (seen || behind) { // duplicate: ackOnly meta (rx_exh_fsm sends the ACK epsn - 1) + SACK, state written back (6.3.1 rule 5)
            e.kind = DUP; e.cack = psnAdd(q.epsn, -1); e.ackReq = true; e.sackReq = true;
            if (!trimmed) { q.rcvdBytes += len + 40; q.cnt += inc; }
            q.cnt = 0; e.sack = true; e.write = true;
            ref.dropCount++;
            e.after = q;
            return e;
        }
        // PSN >= ePSN + MPR and not behind: out of the window, dropped (6.3.1 rule 6)
        e.kind = OOW; ref.dropCount++; e.after = q;
        return e;
    }

    // PSN psn received according to q: behind epsn, or its bit set
    bool received(const RefQp& q, uint32_t psn)
    {
        const uint32_t d = psnDist(q.epsn, psn);
        if (d > PSN_HALF) return true;
        return d < MRC_MPR && q.bitmap[d];
    }

    // ---------------------------------------------------------------------------------------------
    // checks
    // ---------------------------------------------------------------------------------------------
    struct Ctx
    {
        std::string name;
        bool ok = true;
        explicit Ctx(const std::string& n) : name(n) { std::cout << "\n" << name << "\n" << std::endl; }
        void fail(const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; }
        void eq(const std::string& what, const ap_uint<MRC_MPR>& got, const ap_uint<MRC_MPR>& exp)
        {
            if (got != exp) fail(what + " " + got.to_string(16) + " != " + exp.to_string(16));
        }
        void truth(const std::string& what, bool c) { if (!c) fail(what); }
    };

    void checkSack(Ctx& ctx, const std::string& pn, const sackEvent& s, uint32_t qpn, uint32_t cack, uint16_t ackPsnOffset,
                   uint32_t entropy, uint8_t m, bool pr, bool rtx, uint16_t ts, const RefQp& after)
    {
        ctx.eq(pn + " sack.qpn",          s.qpn,          qpn);
        ctx.eq(pn + " sack.cack",         s.cack,         cack);
        ctx.eq(pn + " sack.ackPsnOffset", s.ackPsnOffset, ackPsnOffset);
        ctx.eq(pn + " sack.entropy",      s.entropy,      entropy);
        ctx.eq(pn + " sack.m",            s.m,            m);
        ctx.eq(pn + " sack.pr",           s.pr,           pr);
        ctx.eq(pn + " sack.rtx",          s.rtx,          rtx);
        ctx.eq(pn + " sack.txTimestamp",  s.txTimestamp,  ts);
        ctx.eq(pn + " sack.oooCount",     s.oooCount,     popcount(after.bitmap));
        ctx.eq(pn + " sack.rcvdBytes",    s.rcvdBytes,    (uint32_t) ((((uint64_t) after.rcvdBytes + 255) >> 8) & 0xFFFFFF));
        // bit i = PSN cack + sack_offset + i received (7.5.2.2)
        const int16_t off = (int16_t) s.sackOffset.to_uint();
        ap_uint<64> exp = 0;
        for (int i = 0; i < 64; i++) exp[i] = received(after, psnAdd(s.cack.to_uint(), off + i));
        ctx.eq(pn + " sack.sackBitmap (offset " + std::to_string(off) + ")", s.sackBitmap, exp);
    }

    // a state write that is not an error: every modelled field
    void checkStateWrite(Ctx& ctx, const std::string& pn, const rxStateReq& w, uint32_t qpn, RefQp& q, const sackEvent* s)
    {
        bool same = true;
        auto f = [&](const std::string& what, const ap_uint<MRC_MPR>& got, const ap_uint<MRC_MPR>& exp) {
            if (got != exp) { ctx.fail(pn + " write." + what + " " + got.to_string(16) + " != " + exp.to_string(16)); same = false; }
        };
        f("qpn",            w.qpn,            qpn & 0xFFFF);
        f("isResponse",     w.isResponse,     false);
        f("error",          w.error,          false);
        f("epsn",           w.epsn,           q.epsn);
        f("bitmap",         w.bitmap,         q.bitmap);
        f("lastmap",        w.lastmap,        q.lastmap);
        f("immmap",         w.immmap,         q.immmap);
        f("prevAr",         w.prevAr,         q.prevAr);
        f("maxRcvPsn",      w.maxRcvPsn,      q.maxRcvPsn);
        f("rcvdBytes",      w.rcvdBytes,      q.rcvdBytes);
        f("sackTriggerCnt", w.sackTriggerCnt, q.cnt);
        f("rqmsn",          w.rqmsn,          q.rqmsn);
        f("recvsUsed",      w.recvsUsed,      q.used);
        if (s) // the window reported by the SACK is now sacked: lowest_unsacked_psn = sack base + 64 (7.5.2)
            f("lowestUnsackedPsn = sack base + 64", w.lowestUnsackedPsn, psnAdd(s->cack.to_uint(), (int16_t) s->sackOffset.to_uint() + 64));
        if (!same) { // resync, so one wrong field does not fail every later packet
            q.epsn = w.epsn.to_uint(); q.bitmap = w.bitmap; q.lastmap = w.lastmap; q.immmap = w.immmap; q.prevAr = w.prevAr;
            q.maxRcvPsn = w.maxRcvPsn.to_uint(); q.rcvdBytes = w.rcvdBytes.to_uint(); q.cnt = w.sackTriggerCnt.to_uint();
            q.rqmsn = w.rqmsn.to_uint(); q.used = w.recvsUsed.to_uint();
        }
    }

    struct Observed
    {
        bool meta = false; ibhMeta m;
        bool sack = false; sackEvent s;
        bool ack = false;  ackEvent a;
        Kind kind = SILENT;
    };

    template <typename T> T popFront(std::deque<T>& d) { T v = d.front(); d.pop_front(); return v; }
    template <typename D> bool atCall(const D& d, int call) { return !d.empty() && d.front().call == call; }

    // the next packet the module processed must be p: one read, one drop decision, and the outputs of that call
    template <int ID>
    Observed checkPkt(Ctx& ctx, TestBench<ID>& tb, Ref& ref, const Pkt& p)
    {
        Observed o;
        const Exp e = model(ref, p);
        o.kind = e.kind;
        const std::string pn = describe(p);

        if (tb.reads.empty()) { ctx.fail(pn + ": no state table read"); return o; }
        ctx.eq(pn + " read qpn", popFront(tb.reads).v, p.qpn & 0xFFFF);
        if (tb.drops.empty() || tb.policies.empty()) { ctx.fail(pn + ": not processed (no drop decision)"); return o; }
        const DropRec dr = popFront(tb.drops);
        const Rec<fwdPolicy> pol = popFront(tb.policies);
        const int c = dr.call;
        ctx.eq(pn + " fwdPolicy call", pol.call, c);
        ctx.eq(pn + " ibhDropFifo",      dr.drop,           e.kind != ACCEPT);
        ctx.eq(pn + " fwdPolicy.isDrop", pol.v.isDrop,      e.kind != ACCEPT && e.kind != DUP);
        ctx.eq(pn + " fwdPolicy.ackOnly", pol.v.ackOnly,    false); // a duplicate's ExHeader and length go on with its meta
        ctx.eq(pn + " regInvalidPsnDropCount", dr.reg,      ref.dropCount);

        // metaOut: accepted packets, and duplicates as an ackOnly meta (rx_exh_fsm sends their ACK with the MSN it reads in order)
        if (e.kind == ACCEPT || e.kind == DUP) {
            if (!atCall(tb.metas, c)) ctx.fail(pn + ": metaOut missing");
            else {
                const ibhMeta m = popFront(tb.metas).v;
                o.meta = true; o.m = m;
                ctx.eq(pn + " metaOut.op_code",   (int) m.op_code, (int) p.op);
                ctx.eq(pn + " metaOut.dest_qp",   m.dest_qp,   p.qpn);
                ctx.eq(pn + " metaOut.psn",       m.psn,       p.psn);
                ctx.eq(pn + " metaOut.partition_key", m.partition_key, 0xFFFF);
                ctx.eq(pn + " metaOut.validPSN",  m.validPSN,  true);
                ctx.eq(pn + " metaOut.numPkg",    m.numPkg,    1);
                ctx.eq(pn + " metaOut.ar",        m.ar,        p.ar);
                ctx.eq(pn + " metaOut.rtx",       m.rtx,       p.rtx);
                ctx.eq(pn + " metaOut.ts",        m.ts,        p.ts);
                ctx.eq(pn + " metaOut.msnInc",    m.msnInc,    e.msnInc);
                ctx.eq(pn + " metaOut.immInc",    m.immInc,    e.immInc);
                ctx.eq(pn + " metaOut.cack",      m.cack,      e.cack);
                ctx.eq(pn + " metaOut.ackReq",    m.ackReq,    e.ackReq);
                ctx.eq(pn + " metaOut.sackReq",   m.sackReq,   e.sackReq);
                ctx.eq(pn + " metaOut.ackOnly",   m.ackOnly,   e.kind == DUP);
                if (e.kind == ACCEPT) ctx.eq(pn + " metaOut.rqmsnHead", m.rqmsnHead, e.rqmsnHead); // a duplicate completes nothing
                if (e.kind == DUP) { o.ack = true; o.a = ackEvent(m.dest_qp, m.cack, false); } // the ACK rx_exh_fsm will send
            }
        } else if (atCall(tb.metas, c)) { ctx.fail(pn + ": unexpected metaOut"); popFront(tb.metas); }

        // ibhEventFifo: NAK for an error (a duplicate's ACK is its ackOnly meta, above)
        if (e.kind == NAK) {
            if (!atCall(tb.acks, c)) ctx.fail(pn + ": ACK/NAK missing");
            else {
                const ackEvent a = popFront(tb.acks).v;
                o.ack = true; o.a = a;
                ctx.eq(pn + " event.qpn",      a.qpn,      p.qpn);
                ctx.eq(pn + " event.validPsn", a.validPsn, true);
                ctx.eq(pn + " event.isNak",    a.isNak,    true);
                ctx.eq(pn + " event.psn",      a.psn,      e.nakPsn);
                ctx.eq(pn + " event.nakCode",  a.nakCode,  e.nakCode);
            }
        } else if (atCall(tb.acks, c)) { ctx.fail(pn + ": unexpected ACK/NAK"); popFront(tb.acks); }

        // nackOut: a trimmed new PSN (7.5.3). Out of the window: not asserted either way
        if (e.kind == TRIM) {
            if (!atCall(tb.nacks, c)) ctx.fail(pn + ": NACK TRIMMED missing");
            else {
                const nackEvent n = popFront(tb.nacks).v;
                ctx.eq(pn + " nack.qpn",    n.qpn,    p.qpn);
                ctx.eq(pn + " nack.psn",    n.psn,    p.psn);
                ctx.eq(pn + " nack.reason", n.reason, p.dscp == DSCP_TRIMMED ? NACK_TRIMMED : NACK_TRIMMED_LASTHOP);
                ctx.eq(pn + " nack.entropy", n.entropy, p.entropy);
                ctx.eq(pn + " nack.udpLen", n.udpLen, udpLen(p));
            }
        } else if (e.kind == OOW) {
            while (atCall(tb.nacks, c)) popFront(tb.nacks);
        } else if (atCall(tb.nacks, c)) { ctx.fail(pn + ": unexpected NACK"); popFront(tb.nacks); }

        // sackOut
        if (e.sack) {
            if (!atCall(tb.sacks, c)) ctx.fail(pn + ": SACK missing");
            else {
                o.sack = true; o.s = popFront(tb.sacks).v;
                checkSack(ctx, pn, o.s, p.qpn, e.cack, (uint16_t) (p.psn - e.cack), p.entropy, p.ecn ? SACK_M_SKIP : SACK_M_NONE,
                          false, p.rtx, p.txTs, e.after);
            }
        } else if (atCall(tb.sacks, c)) { ctx.fail(pn + ": unexpected SACK"); popFront(tb.sacks); }

        // state write
        if (e.write) {
            if (!atCall(tb.writes, c)) ctx.fail(pn + ": state write missing");
            else {
                const rxStateReq w = popFront(tb.writes).v;
                if (e.writeError) {
                    ctx.eq(pn + " write.qpn", w.qpn, p.qpn & 0xFFFF);
                    ctx.eq(pn + " write.error (QP to ERROR)", w.error, true);
                } else {
                    checkStateWrite(ctx, pn, w, p.qpn, ref.qps[p.qpn], o.sack ? &o.s : nullptr);
                }
            }
        } else if (atCall(tb.writes, c)) { ctx.fail(pn + ": unexpected state write"); popFront(tb.writes); }
        return o;
    }

    // the next item the module processed must be the probe pr. Returns the cack of its SACK, -1 if none
    template <int ID>
    int64_t checkProbe(Ctx& ctx, TestBench<ID>& tb, Ref& ref, const probeEvent& pr)
    {
        std::ostringstream os; os << "PROBE qp 0x" << std::hex << pr.qpn << " id 0x" << pr.probeId;
        const std::string pn = os.str();
        const uint32_t qpn = pr.qpn.to_uint();
        if (tb.reads.empty()) { ctx.fail(pn + ": no state table read"); return -1; }
        ctx.eq(pn + " read qpn", popFront(tb.reads).v, qpn & 0xFFFF);
        if (!ref.valid(qpn)) return -1; // no QP / QP in ERROR / qpn >= MAX_QPS: nothing (checked by the idle check at the end)
        RefQp& q = ref.qps[qpn];
        if (tb.sacks.empty()) { ctx.fail(pn + ": SACK missing"); return -1; }
        const Rec<sackEvent> s = popFront(tb.sacks);
        q.cnt = 0; // answering is a SACK: sack_trigger_cnt restarts, a probe consumes no PSN (7.4.6)
        checkSack(ctx, pn, s.v, qpn, psnAdd(q.epsn, -1), pr.probeId, pr.entropy, SACK_M_NONE, true, false, pr.txTimestamp, q);
        if (!atCall(tb.writes, s.call)) ctx.fail(pn + ": state write missing");
        else checkStateWrite(ctx, pn, popFront(tb.writes).v, qpn, q, &s.v);
        if (atCall(tb.drops, s.call)) ctx.fail(pn + ": a probe produced a drop decision");
        if (atCall(tb.acks, s.call))  ctx.fail(pn + ": a probe produced an ACK");
        if (atCall(tb.metas, s.call)) ctx.fail(pn + ": a probe produced a metaOut");
        return s.v.cack.to_uint();
    }

    // everything consumed and every output accounted for
    template <int ID>
    void checkIdle(Ctx& ctx, TestBench<ID>& tb)
    {
        auto n = [&](const std::string& what, size_t size) { if (size) ctx.fail(what + ": " + std::to_string(size) + " left"); };
        n("state reads",   tb.reads.size());
        n("state writes",  tb.writes.size());
        n("metaOut",       tb.metas.size());
        n("ACK/NAK",       tb.acks.size());
        n("SACK",          tb.sacks.size());
        n("NACK",          tb.nacks.size());
        n("ibhDropFifo",   tb.drops.size());
        n("fwdPolicy",     tb.policies.size());
        n("metaIn",        tb.metaIn.size());
        n("exhMetaFifo",   tb.exhMetaFifo.size());
        n("udpInfoIn",     tb.udpInfoIn.size());
        n("probeIn",       tb.probeIn.size());
        n("state rsp pending", tb.pending.size());
        n("stateTable_rsp", tb.stateTable_rsp.size());
        n("writes to qpn >= MAX_QPS", tb.ignoredWrites);
        tb.reads.clear(); tb.writes.clear(); tb.metas.clear(); tb.acks.clear(); tb.sacks.clear(); tb.nacks.clear();
        tb.drops.clear(); tb.policies.clear(); tb.ignoredWrites = 0;
    }

    // the fake state table (written only by the module) must hold what the reference says, for every QP
    template <int ID>
    void checkTable(Ctx& ctx, TestBench<ID>& tb, const Ref& ref)
    {
        for (const auto& kv : ref.qps) {
            const RefQp& q = kv.second;
            const rxStateRsp& t = tb.entry(kv.first);
            const std::string pn = "QP 0x" + ap_uint<24>(kv.first).to_string(16) + " table";
            ctx.eq(pn + ".valid", t.valid, q.valid);
            if (!q.valid) continue;
            ctx.eq(pn + ".epsn",           t.epsn,           q.epsn);
            ctx.eq(pn + ".bitmap",         t.bitmap,         q.bitmap);
            ctx.eq(pn + ".lastmap",        t.lastmap,        q.lastmap);
            ctx.eq(pn + ".immmap",         t.immmap,         q.immmap);
            ctx.eq(pn + ".prevAr",         t.prevAr,         q.prevAr);
            ctx.eq(pn + ".maxRcvPsn",      t.maxRcvPsn,      q.maxRcvPsn);
            ctx.eq(pn + ".rcvdBytes",      t.rcvdBytes,      q.rcvdBytes);
            ctx.eq(pn + ".sackTriggerCnt", t.sackTriggerCnt, q.cnt);
            ctx.eq(pn + ".rqmsn",          t.rqmsn,          q.rqmsn);
            ctx.eq(pn + ".recvsUsed",      t.recvsUsed,      q.used);
            ctx.eq(pn + ".recvsPosted",    t.recvsPosted,    q.posted);
        }
    }

    template <int ID>
    std::vector<Observed> checkAll(Ctx& ctx, TestBench<ID>& tb, Ref& ref, const std::vector<Pkt>& v)
    {
        std::vector<Observed> o;
        for (const Pkt& p : v) o.push_back(checkPkt(ctx, tb, ref, p));
        return o;
    }

    Ref freshRef(uint32_t reg) { Ref r; r.dropCount = reg; return r; }

    // =============================================================================================
    // 1. back to back, 3 QPs interleaved, same QP read-after-write, with a state response latency
    // =============================================================================================
    // A = 1: in order, a 3 packet message, then WriteIMMs and 3 back to back ONLYs on the same QP
    // B = 2: a 3 packet message across the PSN wrap (0xFFFFFE, 0xFFFFFF, 0)
    // C = 3: a hole closed two packets later, then a duplicate
    std::vector<Pkt> interleavedBurst()
    {
        const uint32_t dA = 2 * PMTU + 10, dB = 2 * PMTU + 100;
        std::vector<Pkt> v = {
            Only(1, 0x100, 1000).A(),
            First(2, 0xFFFFFE, dB),
            Only(3, 0x123457, 500),
            First(1, 0x101, dA),
            Middle(2, 0xFFFFFF, dB),
            Middle(1, 0x102, dA),
            Only(3, 0x123456, 700).A(),       // closes C's hole: 2 messages, cack 0x123457, AR covered
            Last(2, 0x000000, 100, dB).A(),   // B's message completes across the wrap
            Last(1, 0x103, 10, dA),
            OnlyImm(1, 0x104, 1).Ts(),
            Only(3, 0x123456, 700),           // duplicate behind ePSN
            Only(2, 0x000001, 64).Rtx(),
            OnlyImm(1, 0x105, 2).Ecn(),
            Only(1, 0x106, 0),                // the same QP three times back to back
            Only(1, 0x107, 4096).A(),
            Only(1, 0x108, 1),
        };
        tagAll(v, 0x10);
        return v;
    }

    template <int ID>
    bool caseInterleaved(TestBench<ID>& tb, const std::string& name, int latency, int maxRandomLatency)
    {
        Ctx ctx(name);
        tb.latency = latency; tb.maxRandomLatency = maxRandomLatency;
        Ref ref = freshRef(tb.regInvalidPsnDropCount.to_uint());
        const uint32_t drop0 = ref.dropCount;
        setupQp(tb, ref, 1, 0x100, 1, 4);
        setupQp(tb, ref, 2, 0xFFFFFE);
        setupQp(tb, ref, 3, 0x123456);
        const std::vector<Pkt> v = interleavedBurst();
        tb.pushAll(v);
        // no idle call between packets: LOAD + PROCESS (+ the response latency) per packet is all it takes
        const int perPkt = 2 + (maxRandomLatency >= 0 ? maxRandomLatency : latency);
        tb.tick((int) v.size() * perPkt);
        ctx.eq("packets processed within " + std::to_string(perPkt) + " calls each", tb.drops.size(), v.size());
        tb.tickUntilDrops(v.size(), 200);
        const std::vector<Observed> o = checkAll(ctx, tb, ref, v);
        tb.tick(5);
        checkIdle(ctx, tb);
        checkTable(ctx, tb, ref);
        // what the sequence must end in, by hand
        ctx.eq("A epsn", ref.qps[1].epsn, 0x109);
        ctx.eq("A rqmsn head", ref.qps[1].rqmsn, 3);
        ctx.eq("A recvs used", ref.qps[1].used, 2);
        ctx.eq("B epsn (wrapped)", ref.qps[2].epsn, 0x000002);
        ctx.eq("C epsn", ref.qps[3].epsn, 0x123458);
        ctx.eq("one duplicate counted", ref.dropCount - drop0, 1);
        if (o.size() == v.size()) {
            ctx.eq("C hole closed: msnInc", o[6].m.msnInc, 2);
            ctx.eq("C hole closed: cack",   o[6].m.cack,   0x123457);
            ctx.eq("B LAST across the wrap: cack", o[7].m.cack, 0x000000);
            ctx.eq("B LAST across the wrap: ackReq", o[7].m.ackReq, true);
            ctx.eq("A FIRST sees the epsn written by A ONLY: cack", o[3].m.cack, 0x101);
            ctx.eq("A 2nd WriteIMM: rqmsnHead", o[12].m.rqmsnHead, 2);
            ctx.eq("C duplicate ACK psn", o[10].a.psn, 0x123457);
        }
        tb.latency = 0; tb.maxRandomLatency = -1;
        return ctx.ok;
    }

    // =============================================================================================
    // 2. holes on one QP while another advances
    // =============================================================================================
    template <int ID>
    bool caseHoles(TestBench<ID>& tb)
    {
        Ctx ctx("IBH EXT H1 hole on A holds A's cack while B advances");
        Ref ref = freshRef(tb.regInvalidPsnDropCount.to_uint());
        setupQp(tb, ref, 5, 0x500);
        setupQp(tb, ref, 6, 0x600);
        std::vector<Pkt> v = {
            Only(5, 0x502).A(),  // A ahead +2 with AR: not covered yet, pending
            Only(6, 0x600).A(),
            Only(5, 0x501),
            Only(6, 0x601),
            Only(5, 0x502),      // duplicate in the window, A still at 0x4FF
            Only(6, 0x602).A(),
            Only(5, 0x500),      // A's hole closed: 3 messages, AR done
            Only(6, 0x605),      // now B has a hole
            Only(5, 0x503).A(),
            Only(6, 0x603),
            Only(6, 0x604),      // B's hole closed
        };
        tagAll(v, 0x20);
        tb.pushAll(v);
        tb.tickUntilDrops(v.size(), 100);
        const std::vector<Observed> o = checkAll(ctx, tb, ref, v);
        tb.tick(3);
        checkIdle(ctx, tb);
        checkTable(ctx, tb, ref);
        if (o.size() == v.size()) {
            for (int i : {0, 2}) ctx.eq("A cack held at 0x4FF (" + std::to_string(i) + ")", o[i].m.cack, 0x4FF);
            ctx.eq("A AR ahead of the hole: no ackReq", o[0].m.ackReq, false);
            ctx.eq("B in order: cack 0x600", o[1].m.cack, 0x600);
            ctx.eq("B in order: cack 0x602", o[5].m.cack, 0x602);
            ctx.eq("A duplicate ACKs 0x4FF", o[4].a.psn, 0x4FF);
            ctx.eq("A hole closed: msnInc", o[6].m.msnInc, 3);
            ctx.eq("A hole closed: cack", o[6].m.cack, 0x502);
            ctx.eq("A hole closed: pending AR acknowledged", o[6].m.ackReq, true);
            ctx.eq("A hole closed: SACK", o[6].m.sackReq, true);
            ctx.eq("B hole closed: msnInc", o[10].m.msnInc, 2);
        }
        ctx.eq("A epsn", ref.qps[5].epsn, 0x504);
        ctx.eq("B epsn", ref.qps[6].epsn, 0x606);
        return ctx.ok;
    }

    // =============================================================================================
    // 3. probes
    // =============================================================================================
    template <int ID>
    int caseProbes(TestBench<ID>& tb)
    {
        int failures = 0;
        Ref ref = freshRef(tb.regInvalidPsnDropCount.to_uint());
        setupQp(tb, ref, 7, 0x700);
        setupQp(tb, ref, 8, 0x000000); // a probe answers cack = epsn - 1 = 0xFFFFFF
        setupQp(tb, ref, 10, 0xA00);
        {
            Ctx ctx("IBH EXT P1 probe and data ready in the same call: data first");
            std::vector<Pkt> v = { Only(7, 0x700) };
            tagAll(v, 0x30);
            const probeEvent pq(8, 0x0011, 0xAAAA0011, 0x1111), pp(7, 0x0012, 0xAAAA0012, 0x1212);
            tb.push(v[0]); tb.probeIn.write(pq); tb.probeIn.write(pp);
            tb.tick(10);
            checkPkt(ctx, tb, ref, v[0]);
            ctx.eq("probe on the wrapped QP: cack", checkProbe(ctx, tb, ref, pq), 0xFFFFFF);
            ctx.eq("probe after the data: cack", checkProbe(ctx, tb, ref, pp), 0x700);
            checkIdle(ctx, tb);
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT P2 probe between two data packets of one QP");
            std::vector<Pkt> v = { Only(7, 0x702), Only(7, 0x701).A() };
            tagAll(v, 0x31);
            const probeEvent pp(7, 0x0021, 0xAAAA0021, 0x2121);
            const size_t r0 = tb.reads.size();
            tb.push(v[0]); tb.probeIn.write(pp);
            tb.tickUntilReads(r0 + 2, 20);  // the probe has been taken
            tb.push(v[1]);
            tb.tick(10);
            checkPkt(ctx, tb, ref, v[0]);
            ctx.eq("probe sees the hole: cack", checkProbe(ctx, tb, ref, pp), 0x700);
            const Observed o = checkPkt(ctx, tb, ref, v[1]);
            ctx.eq("data after the probe closes the hole: cack", o.m.cack, 0x702);
            ctx.eq("data after the probe closes the hole: msnInc", o.m.msnInc, 2);
            checkIdle(ctx, tb);
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT P3 a probe waits for the data already queued");
            std::vector<Pkt> v = { Only(7, 0x703), Only(7, 0x704), Only(7, 0x705) };
            tagAll(v, 0x32);
            const probeEvent pp(7, 0x0031, 0xAAAA0031, 0x3131);
            tb.probeIn.write(pp);
            tb.pushAll(v);
            tb.tick(16);
            checkAll(ctx, tb, ref, v);
            ctx.eq("probe after the 3 packets: cack", checkProbe(ctx, tb, ref, pp), 0x705);
            checkIdle(ctx, tb);
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT P4 probes that get no answer");
            std::vector<Pkt> v = { Only(10, 0xA00).BadKey() }; // QP 10 to ERROR (R_Key)
            tagAll(v, 0x33);
            const probeEvent big(256, 0x41, 1, 1), alias(0x010007, 0x42, 2, 2), unset(9, 0x43, 3, 3), err(10, 0x44, 4, 4);
            tb.push(v[0]);
            tb.tick(3);
            tb.probeIn.write(big); tb.probeIn.write(alias); tb.probeIn.write(unset); tb.probeIn.write(err);
            tb.tick(12);
            checkPkt(ctx, tb, ref, v[0]);
            for (const probeEvent& p : {big, alias, unset, err}) checkProbe(ctx, tb, ref, p);
            checkIdle(ctx, tb);   // no SACK, no state write for any of them
            checkTable(ctx, tb, ref); // QP 7 untouched by the aliasing probe
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT P5 a probe consumes no PSN and restarts the SACK trigger");
            // 3 x 4096 + 3072 = 15360: one more packet of 1025 B would be 16385 > threshold without the probe
            std::vector<Pkt> v = { Only(7, 0x706, 4096), Only(7, 0x707, 4096), Only(7, 0x708, 4096), Only(7, 0x709, 3072) };
            tagAll(v, 0x34);
            const probeEvent pp(7, 0x0051, 0xAAAA0051, 0x5151);
            tb.pushAll(v); tb.probeIn.write(pp);
            tb.tick(14);
            std::vector<Pkt> w = { Only(7, 0x70A, 1025) };
            tagAll(w, 0x35);
            tb.push(w[0]);
            tb.tick(5);
            checkAll(ctx, tb, ref, v);
            ctx.eq("trigger before the probe", ref.qps[7].cnt, 15360);
            ctx.eq("probe cack", checkProbe(ctx, tb, ref, pp), 0x709);
            const Observed o = checkPkt(ctx, tb, ref, w[0]);
            ctx.eq("next PSN in order after the probe: cack", o.m.cack, 0x70A);
            ctx.eq("trigger restarted by the probe: no SACK", o.m.sackReq, false);
            ctx.eq("trigger after", ref.qps[7].cnt, 1025);
            checkIdle(ctx, tb);
            checkTable(ctx, tb, ref);
            failures += !ctx.ok;
        }
        return failures;
    }

    // =============================================================================================
    // 4. input skew
    // =============================================================================================
    template <int ID>
    int caseSkew(TestBench<ID>& tb)
    {
        int failures = 0;
        Ref ref = freshRef(tb.regInvalidPsnDropCount.to_uint());
        setupQp(tb, ref, 11, 0x1000);
        setupQp(tb, ref, 12, 0x2000);
        auto nothingYet = [&](Ctx& ctx, const std::string& when, size_t reads) {
            ctx.eq(when + ": state reads", tb.reads.size(), reads);
            ctx.eq(when + ": drop decisions", tb.drops.size(), 0);
            ctx.eq(when + ": metaOut", tb.metas.size(), 0);
            ctx.eq(when + ": SACK", tb.sacks.size(), 0);
            ctx.eq(when + ": ACK", tb.acks.size(), 0);
            ctx.eq(when + ": state writes", tb.writes.size(), 0);
        };
        {
            Ctx ctx("IBH EXT K1 exhMeta late, then udpInfo late");
            std::vector<Pkt> v = { Only(11, 0x1000).A() };
            tagAll(v, 0x40);
            tb.pushMeta(v[0]);
            tb.tick(12);
            nothingYet(ctx, "no exhMeta", 0);
            ctx.eq("metaIn not consumed alone", tb.metaIn.size(), 1);
            tb.pushExh(v[0]);
            tb.tick(12);
            nothingYet(ctx, "no udpInfo", 1);
            ctx.eq("metaIn consumed once", tb.metaIn.size(), 0);
            ctx.eq("exhMeta consumed once", tb.exhMetaFifo.size(), 0);
            ctx.eq("state response not consumed before udpInfo", tb.stateTable_rsp.size(), 1);
            tb.pushUdp(v[0]);
            tb.tick(4);
            checkPkt(ctx, tb, ref, v[0]);
            checkIdle(ctx, tb);
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT K2 metaIn late");
            std::vector<Pkt> v = { Only(11, 0x1001) };
            tagAll(v, 0x41);
            tb.pushExh(v[0]); tb.pushUdp(v[0]);
            tb.tick(12);
            nothingYet(ctx, "no metaIn", 0);
            ctx.eq("exhMeta not consumed alone", tb.exhMetaFifo.size(), 1);
            tb.pushMeta(v[0]);
            tb.tick(4);
            checkPkt(ctx, tb, ref, v[0]);
            checkIdle(ctx, tb);
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT K3 state response 15 calls late");
            std::vector<Pkt> v = { Only(11, 0x1002), Only(11, 0x1003) };
            tagAll(v, 0x42);
            tb.latency = 15;
            tb.pushAll(v);
            tb.tick(15);
            nothingYet(ctx, "response pending", 1);
            ctx.eq("udpInfo of the 1st not consumed early", tb.udpInfoIn.size(), 2);
            tb.tickUntilDrops(2, 60);
            tb.latency = 0;
            checkAll(ctx, tb, ref, v);
            checkIdle(ctx, tb);
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT K4 a probe is not taken while a packet waits for udpInfo");
            std::vector<Pkt> v = { Only(12, 0x2000) };
            tagAll(v, 0x43);
            const probeEvent ps(11, 0x0061, 0xBBBB0061, 0x6161);
            tb.pushMeta(v[0]); tb.pushExh(v[0]); tb.probeIn.write(ps);
            tb.tick(10);
            nothingYet(ctx, "no udpInfo", 1);
            ctx.eq("probe still waiting", tb.probeIn.size(), 1);
            tb.pushUdp(v[0]);
            tb.tick(6);
            checkPkt(ctx, tb, ref, v[0]);
            ctx.eq("probe cack", checkProbe(ctx, tb, ref, ps), 0x1003);
            checkIdle(ctx, tb);
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT K5 a probe is served while metaIn waits for its exhMeta");
            std::vector<Pkt> v = { Only(12, 0x2001) };
            tagAll(v, 0x44);
            const probeEvent pt(12, 0x0071, 0xBBBB0071, 0x7171);
            tb.pushMeta(v[0]); tb.probeIn.write(pt);
            tb.tick(6);
            ctx.eq("probe answered", tb.sacks.size(), 1);
            ctx.eq("metaIn still waiting", tb.metaIn.size(), 1);
            tb.pushExh(v[0]); tb.pushUdp(v[0]);
            tb.tick(5);
            ctx.eq("probe cack", checkProbe(ctx, tb, ref, pt), 0x2000);
            checkPkt(ctx, tb, ref, v[0]);
            checkIdle(ctx, tb);
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT K6 udpInfo ahead of its packets, then a burst at full rate");
            std::vector<Pkt> v = { Only(11, 0x1004), Only(12, 0x2002), Only(11, 0x1006), Only(12, 0x2003).A(), Only(11, 0x1005).A(), Only(12, 0x2002) };
            tagAll(v, 0x45);
            for (const Pkt& p : v) tb.pushUdp(p);
            tb.tick(5);
            nothingYet(ctx, "udpInfo only", 0);
            for (const Pkt& p : v) { tb.pushMeta(p); tb.pushExh(p); }
            tb.tick(2 * (int) v.size());
            ctx.eq("no stall after the skew: all processed", tb.drops.size(), v.size());
            checkAll(ctx, tb, ref, v);
            checkIdle(ctx, tb);
            checkTable(ctx, tb, ref);
            failures += !ctx.ok;
        }
        {
            Ctx ctx("IBH EXT K7 each stream skewed at random, random state latency");
            Lcg rng(77);
            std::vector<Pkt> v;
            for (int i = 0; i < 12; i++) v.push_back(Only(11 + (i & 1), (i & 1 ? 0x2004 : 0x1007) + i / 2, (uint16_t) (rng(4097))));
            std::swap(v[2], v[4]); // a hole on QP 11 for a while
            v[7] = v[7].A();
            tagAll(v, 0x46);
            tb.maxRandomLatency = 5;
            size_t im = 0, ie = 0, iu = 0;
            while (im < v.size() || ie < v.size() || iu < v.size()) {
                if (im < v.size() && rng(10) < 5) tb.pushMeta(v[im++]);
                if (ie < v.size() && rng(10) < 5) tb.pushExh(v[ie++]);
                if (iu < v.size() && rng(10) < 5) tb.pushUdp(v[iu++]);
                tb.tickOneCycle();
            }
            tb.tickUntilDrops(v.size(), 200);
            tb.maxRandomLatency = -1;
            checkAll(ctx, tb, ref, v);
            tb.tick(10);
            checkIdle(ctx, tb);
            checkTable(ctx, tb, ref);
            failures += !ctx.ok;
        }
        return failures;
    }

    // =============================================================================================
    // 5. window boundaries across the 24-bit wrap
    // =============================================================================================
    template <int ID>
    bool caseWindow(TestBench<ID>& tb)
    {
        Ctx ctx("IBH EXT W1 window boundaries across the PSN wrap");
        Ref ref = freshRef(tb.regInvalidPsnDropCount.to_uint());
        const uint32_t drop0 = ref.dropCount;
        const uint32_t e1 = 0xFFFFF0, e2 = 0x000000, e3 = 0xFFFFFF;
        setupQp(tb, ref, 13, e1);
        setupQp(tb, ref, 14, e2);
        setupQp(tb, ref, 15, e3);
        std::vector<Pkt> v = {
            Only(13, psnAdd(e1, MRC_MPR - 1)),          // d = MPR - 1: accepted (0x00006F)
            Only(14, 0xFFFFFF).A(),                     // d = 0xFFFFFF: duplicate, ACK 0xFFFFFF
            Only(15, 0x000000).A(),                     // d = 1 across the wrap: accepted, AR pending
            Only(13, psnAdd(e1, MRC_MPR)),              // d = MPR: out of window
            Only(14, psnAdd(e2, MRC_MPR - 1)),          // 0x7F accepted
            Only(15, psnAdd(e3, MRC_MPR - 1)),          // 0x7E accepted
            Only(13, psnAdd(e1, 0x7FFFFF)),             // out of window
            Only(14, psnAdd(e2, MRC_MPR)),              // 0x80 out of window
            Only(15, psnAdd(e3, MRC_MPR)),              // 0x7F out of window
            Only(13, psnAdd(e1, 0x800000)),             // out of window (half way, still "ahead")
            Only(14, 0x800000),                         // out of window
            Only(13, psnAdd(e1, 0x800001)).A(),         // duplicate (behind by 2^23 - 1)
            Only(14, 0x800001),                         // duplicate
            Only(13, psnAdd(e1, -1)),                   // duplicate behind by 1
            Only(13, psnAdd(e1, MRC_MPR - 1)),          // duplicate in the window
            Only(14, 0x7FFFFF),                         // out of window
            Only(14, 0x000000).A(),                     // in order: cack 0, AR covered
            Only(15, 0xFFFFFF),                         // closes the hole: epsn 0xFFFFFF -> 1
            Only(15, 0xFFFFFE).Ecn(),                   // duplicate, m = 1
        };
        tagAll(v, 0x50);
        tb.pushAll(v);
        tb.tickUntilDrops(v.size(), 100);
        const std::vector<Observed> o = checkAll(ctx, tb, ref, v);
        tb.tick(3);
        checkIdle(ctx, tb);
        checkTable(ctx, tb, ref);
        // by hand
        const Kind exp[] = { ACCEPT, DUP, ACCEPT, OOW, ACCEPT, ACCEPT, OOW, OOW, OOW, OOW, OOW, DUP, DUP, DUP, DUP, OOW, ACCEPT, ACCEPT, DUP };
        for (size_t i = 0; i < o.size() && i < sizeof(exp) / sizeof(exp[0]); i++)
            ctx.eq("classification of " + describe(v[i]), (int) o[i].kind, (int) exp[i]);
        ctx.eq("7 out of window + 6 duplicates counted", ref.dropCount - drop0, 13);
        ctx.eq("drop counter register", tb.regInvalidPsnDropCount, ref.dropCount);
        if (o.size() == v.size()) {
            ctx.eq("dup of epsn 0: ACK 0xFFFFFF", o[1].a.psn, 0xFFFFFF);
            ctx.eq("dup behind 0xFFFFF0 by 2^23 - 1: ACK 0xFFFFEF", o[11].a.psn, 0xFFFFEF);
            ctx.eq("QP 15 +1 across the wrap: cack 0xFFFFFE", o[2].m.cack, 0xFFFFFE);
            ctx.eq("QP 14 in order at 0: cack", o[16].m.cack, 0);
            ctx.eq("QP 14 in order at 0: ackReq", o[16].m.ackReq, true);
            ctx.eq("QP 15 hole closed: cack", o[17].m.cack, 0x000000);
            ctx.eq("QP 15 hole closed: msnInc", o[17].m.msnInc, 2);
        }
        ctx.eq("QP 13 epsn", ref.qps[13].epsn, e1);
        ctx.eq("QP 13 max_rcv_psn across the wrap", ref.qps[13].maxRcvPsn, 0x00006F);
        ctx.eq("QP 14 epsn", ref.qps[14].epsn, 1);
        ctx.eq("QP 15 epsn", ref.qps[15].epsn, 1);
        return ctx.ok;
    }

    // =============================================================================================
    // 6. max_wimm_inflight, receive WQEs, errors on some QPs while another is mid message
    // =============================================================================================
    template <int ID>
    bool caseWimmRecvErrors(TestBench<ID>& tb)
    {
        Ctx ctx("IBH EXT E1 WriteIMM limit / receive WQEs / errors, one QP mid message");
        Ref ref = freshRef(tb.regInvalidPsnDropCount.to_uint());
        const uint32_t drop0 = ref.dropCount;
        setupQp(tb, ref, 16, 0x3000, 0xFFF0, 0x0005, 0xFFF0); // head near the RQMSN wrap, 21 receives
        setupQp(tb, ref, 17, 0x9000, 1, 1);                   // B: one long message through everything, 1 receive
        setupQp(tb, ref, 18, 0x4000, 0xFFFE, 0x0001, 0xFFFF); // 2 receives, recvs_used wraps
        setupQp(tb, ref, 19, 0x5000, 1, 1, 0);                // 1 receive
        setupQp(tb, ref, 20, 0x6000, 5, 10, 0);               // head 5
        setupQp(tb, ref, 21, 0x7000);                         // length error
        setupQp(tb, ref, 22, 0x8000);                         // R_Key error
        const uint32_t dB = 5 * PMTU + 7; // FIRST + 4 MIDDLE + LAST of 7 B
        std::vector<Pkt> v = {
            First(17, 0x9000, dB),
            OnlyImm(16, 0x3001, 0xFFF0),             // ahead of the hole at 0x3000: the head stays at 0xFFF0
            OnlyImm(18, 0x4001, 0xFFFE),
            Middle(17, 0x9001, dB),
            OnlyImm(16, 0x3002, 0x000F),             // head + 31 across the RQMSN wrap: accepted
            OnlyImm(18, 0x4002, 0xFFFF),
            Only(21, 0x7000, 100).Len(+1),           // UDP length != DMA length: NAK Invalid Request
            Middle(17, 0x9002, dB),
            OnlyImm(16, 0x3003, 0x0010),             // head + 32: NAK Invalid Request, QP 16 to ERROR
            Only(18, 0x4000),                        // releases 2 WriteIMMs, 2 receives: accepted, head wraps to 0
            Only(22, 0x8000, 100).BadKey(),          // NAK Remote Access
            Middle(17, 0x9003, dB),
            OnlyImm(18, 0x4003, 0x0000),             // no receive left: NAK Remote Operational Error with its own PSN
            OnlyImm(19, 0x5001, 1),
            Only(19, 0x5002),
            OnlyImm(19, 0x5003, 2),
            Middle(17, 0x9004, dB),
            Only(19, 0x5000),                        // releases 0x5001 (receive) and 0x5003 (none): NAK with 0x5003
            OnlyImm(20, 0x6000, 4),                  // RQMSN head - 1: NAK Invalid Request
            // the QPs in ERROR: every later packet silently dropped, nothing counted, B untouched
            Only(16, 0x3000),
            Only(21, 0x7000, 100),
            Only(22, 0x6FFF),                        // a duplicate PSN for a QP in ERROR
            Only(18, 0x4100),                        // an out of window PSN for a QP in ERROR
            Only(19, 0x5004).A(),
            Only(20, 0x6000),
            LastImm(17, 0x9005, 7, dB, 1),           // B completes: 1 message, 1 WriteIMM (1 receive posted below)
        };
                tagAll(v, 0x60);
        tb.pushAll(v);
        tb.tickUntilDrops(v.size(), 200);
        const std::vector<Observed> o = checkAll(ctx, tb, ref, v);
        tb.tick(3);
        checkIdle(ctx, tb);
        checkTable(ctx, tb, ref);
        ctx.eq("nothing counted as an invalid PSN", ref.dropCount - drop0, 0);
        if (o.size() == v.size()) {
            ctx.eq("head + 31 across the wrap accepted", (int) o[4].kind, (int) ACCEPT);
            ctx.eq("head + 32: NAK Invalid Request", o[8].a.nakCode, AETH_NAK_INVALID_REQ);
            ctx.eq("immInc == receives: accepted", o[9].m.immInc, 2);
            ctx.eq("immInc == receives: rqmsnHead", o[9].m.rqmsnHead, 0xFFFE);
            ctx.eq("one WriteIMM too many: NAK Remote Op Error", o[12].a.nakCode, AETH_NAK_REMOTE_OP_ERR);
            ctx.eq("one WriteIMM too many: NAK PSN", o[12].a.psn, 0x4003);
            ctx.eq("first WriteIMM left without a receive: NAK PSN", o[17].a.psn, 0x5003);
            ctx.eq("RQMSN behind the head: NAK Invalid Request", o[18].a.nakCode, AETH_NAK_INVALID_REQ);
            ctx.eq("R_Key: NAK Remote Access", o[10].a.nakCode, AETH_NAK_REMOTE_ACCESS);
            ctx.eq("length: NAK Invalid Request", o[6].a.nakCode, AETH_NAK_INVALID_REQ);
            ctx.eq("B LAST_IMM: msnInc", o[25].m.msnInc, 1);
            ctx.eq("B LAST_IMM: immInc", o[25].m.immInc, 1);
            ctx.eq("B LAST_IMM: cack", o[25].m.cack, 0x9005);
        }
        for (uint32_t q : {16u, 18u, 19u, 20u, 21u, 22u}) ctx.eq("QP " + std::to_string(q) + " in ERROR", tb.entry(q).valid, false);
        ctx.eq("B valid", tb.entry(17).valid, true);
        ctx.eq("B epsn", ref.qps[17].epsn, 0x9006);
        // 0xFFFF + 2 = 0x0001; the NAK that follows releases nothing, so it must not consume a receive
        ctx.eq("QP 18 recvs used wrapped", tb.entry(18).recvsUsed, 0x0001);
        return ctx.ok;
    }

    // =============================================================================================
    // 7. SACK trigger
    // =============================================================================================
    template <int ID>
    bool caseSackTrigger(TestBench<ID>& tb)
    {
        Ctx ctx("IBH EXT S1 sack_trigger_cnt around MRC_SACK_GEN_THRESHOLD");
        Ref ref = freshRef(tb.regInvalidPsnDropCount.to_uint());
        setupQp(tb, ref, 23, 0x6000);
        setupQp(tb, ref, 24, 0x7000);
        setupQp(tb, ref, 25, 0x8000);
        setupQp(tb, ref, 26, 0x9000, 1, 0, 0, 0, 0xFFFFFF00); // rcvd_bytes about to wrap
        std::vector<Pkt> v = {
            Only(23, 0x6000, 4096), Only(24, 0x7000, 4096), Only(25, 0x8000, 4096),
            Only(23, 0x6001, 4096), Only(24, 0x7001, 4096), Only(25, 0x8001, 4096),
            Only(23, 0x6002, 4096), Only(24, 0x7002, 4096), Only(25, 0x8002, 4096),
            Only(23, 0x6003, 3071), Only(24, 0x7003, 3072), Only(25, 0x8003, 3072),   // 15359, 15360, 15360
            Only(23, 0x6004, 1025),                                                  // 16384 == threshold: no SACK
            Only(24, 0x7004, 1025),                                                  // 16385 = threshold + 1: SACK
            Only(25, 0x8004, 4096).Dscp(DSCP_TRIMMED),                               // trimmed: NACK, counts nothing
            Only(25, 0x8005, 4096).Dscp(DSCP_TRIMMED_LASTHOP),
            Only(25, 0x8004, 1024),                                                  // 16384: no SACK
            Only(23, 0x6005, 1),                                                     // +1024 = 17408: SACK
            Only(24, 0x7005, 4096),                                                  // restarted at 0: 4096, no SACK
            Only(25, 0x8005, 0),                                                     // +1024 = 17408: SACK
            Only(23, 0x6006, 4096),                                                  // restarted: no SACK
            Only(26, 0x9000, 1036).A(),                                              // rcvd_bytes wraps 2^32
            Only(25, 0x8000, 4096).Dscp(DSCP_TRIMMED),                               // trimmed duplicate: ACK + SACK, delivered no bytes
        };
        tagAll(v, 0x70);
        tb.pushAll(v);
        tb.tickUntilDrops(v.size(), 200);
        const std::vector<Observed> o = checkAll(ctx, tb, ref, v);
        tb.tick(3);
        checkIdle(ctx, tb);
        checkTable(ctx, tb, ref);
        if (o.size() == v.size()) {
            for (int i = 0; i < 12; i++) ctx.eq("below threshold: no SACK (" + std::to_string(i) + ")", o[i].m.sackReq, false);
            ctx.eq("== threshold: no SACK", o[12].m.sackReq, false);
            ctx.eq("threshold + 1: SACK", o[13].m.sackReq, true);
            ctx.eq("trimmed: NACK", (int) o[14].kind, (int) TRIM);
            ctx.eq("trimmed did not count: no SACK", o[16].m.sackReq, false);
            ctx.eq("threshold crossed: SACK", o[17].m.sackReq, true);
            ctx.eq("after a SACK: restarted", o[18].m.sackReq, false);
            ctx.eq("trimmed did not count, crossed now: SACK", o[19].m.sackReq, true);
            ctx.eq("after a SACK: restarted (23)", o[20].m.sackReq, false);
            // 0xFFFFFF00 + 1120 = 2^32 + 864: (864 + 255) >> 8 = 4, the same as (2^32 + 864 + 255) >> 8 mod 2^24
            ctx.eq("rcvd_bytes wrapped: SACK rcvdBytes", o[21].s.rcvdBytes, 4);
            ctx.eq("trimmed duplicate", (int) o[22].kind, (int) DUP);
        }
        ctx.eq("QP 23 trigger", ref.qps[23].cnt, 4096);
        ctx.eq("QP 24 trigger", ref.qps[24].cnt, 4096);
        ctx.eq("QP 25 trigger", ref.qps[25].cnt, 0);
        ctx.eq("QP 25 rcvd_bytes: the trimmed packets add nothing", ref.qps[25].rcvdBytes, 3 * 4180 + 3156 + 1108 + 84); // udp length + 40 of the 6 full packets
        return ctx.ok;
    }

    // =============================================================================================
    // 8. drop counter and QPN isolation, back to back
    // =============================================================================================
    template <int ID>
    bool caseDropCounter(TestBench<ID>& tb)
    {
        Ctx ctx("IBH EXT D1 drop counter across QPs, aliasing QPNs");
        Ref ref = freshRef(tb.regInvalidPsnDropCount.to_uint());
        const uint32_t drop0 = ref.dropCount;
        setupQp(tb, ref, 27, 0x100);
        setupQp(tb, ref, 28, 0x200);
        setupQp(tb, ref, 29, 0x300);
        std::vector<Pkt> v = {
            Only(27, 0x100),
            Only(28, 0x1FF),                 // dup                1
            Only(29, 0x380),                 // out of window      2
            Only(27, 0x100),                 // dup                3
            Only(0x01001B, 0x101),           // QPN 0x01001B aliases QP 27 in 16 bits: silently dropped, QP 27 untouched
            Only(256, 0x000),                // qpn = MAX_QPS: silently dropped
            Only(28, 0x280),                 // out of window      4
            Only(29, 0x300, 100).BadKey(),   // QP 29 to ERROR, not an invalid PSN
            Only(29, 0x2FF),                 // QP in ERROR: not counted
            Only(29, 0x380),                 // QP in ERROR: not counted
            Only(27, 0x101),                 // accepted: the alias did not move QP 27
            Only(28, 0x200),
            Only(28, 0x200),                 // dup                5
            Only(0x01001C, 0x200),           // aliases QP 28: not a duplicate of QP 28, not counted
        };
        tagAll(v, 0x80);
        tb.pushAll(v);
        tb.tickUntilDrops(v.size(), 100);
        const std::vector<Observed> o = checkAll(ctx, tb, ref, v);
        tb.tick(3);
        checkIdle(ctx, tb);
        checkTable(ctx, tb, ref);
        ctx.eq("5 invalid PSN drops", ref.dropCount - drop0, 5);
        ctx.eq("register", tb.regInvalidPsnDropCount, drop0 + 5);
        if (o.size() == v.size()) ctx.eq("QP 27 after the alias: cack", o[10].m.cack, 0x101);
        return ctx.ok;
    }

    // =============================================================================================
    // 9. random traffic of 3 QPs, random input skew and state latency, checked against the reference
    // =============================================================================================
    template <int ID>
    bool caseStress(TestBench<ID>& tb, uint32_t seed, int maxLat, const std::string& name)
    {
        Ctx ctx(name);
        Lcg rng(seed);
        Ref ref = freshRef(tb.regInvalidPsnDropCount.to_uint());
        const uint32_t qpn[3]   = {30, 31, 32};
        const uint32_t start[3] = {0xFFFF80, 0x000010, 0x7FFFC0};
        std::vector<Pkt> lists[3];
        int messages[3] = {0, 0, 0}, imms[3] = {0, 0, 0}, total[3] = {0, 0, 0};
        for (int k = 0; k < 3; k++) {
            setupQp(tb, ref, qpn[k], start[k], 0xFFE0, 0x7FF0, 0xFFF0);
            std::vector<Pkt> inOrder;
            uint32_t psn = start[k];
            uint16_t r = 0xFFE0;
            while (inOrder.size() < 160) {
                const int n = 1 + (int) rng(4);
                const bool imm = rng(4) == 0;
                if (n == 1) {
                    inOrder.push_back(imm ? OnlyImm(qpn[k], psn, r++, (uint16_t) rng(4097)) : Only(qpn[k], psn, (uint16_t) rng(4097)));
                    psn = psnAdd(psn, 1);
                } else {
                    const uint16_t last = (uint16_t) (1 + rng(4096));
                    const uint32_t dma = (n - 1) * PMTU + last;
                    inOrder.push_back(First(qpn[k], psn, dma)); psn = psnAdd(psn, 1);
                    for (int j = 0; j < n - 2; j++) { inOrder.push_back(Middle(qpn[k], psn, dma)); psn = psnAdd(psn, 1); }
                    inOrder.push_back(imm ? LastImm(qpn[k], psn, last, dma, r++) : Last(qpn[k], psn, last, dma)); psn = psnAdd(psn, 1);
                }
                messages[k]++; imms[k] += imm;
            }
            total[k] = (int) inOrder.size();
            for (Pkt& p : inOrder) {
                p.ar = rng(5) == 0; p.rtx = rng(10) == 0; p.ecn = rng(10) == 0;
                if (rng(3) == 0) p = p.Ts();
            }
            // blocks of 16 PSNs in random order, duplicates and out of window PSNs in between
            std::vector<Pkt>& out = lists[k];
            std::vector<Pkt> delivered; // duplicates are copies of real packets only (an old out of window PSN could become new)
            for (size_t b = 0; b < inOrder.size(); b += 16) {
                std::vector<Pkt> blk(inOrder.begin() + b, inOrder.begin() + std::min(inOrder.size(), b + 16));
                for (size_t i = blk.size(); i > 1; i--) std::swap(blk[i - 1], blk[rng((uint32_t) i)]);
                for (const Pkt& p : blk) {
                    if (!delivered.empty() && rng(10) == 0) out.push_back(delivered[rng((uint32_t) delivered.size())]); // duplicate
                    if (rng(30) == 0) out.push_back(Only(qpn[k], psnAdd(inOrder[b].psn, 16 + MRC_MPR + rng(5000)), 100)); // out of window
                    out.push_back(p);
                    delivered.push_back(p);
                }
            }
        }
        std::vector<Pkt> v;
        size_t idx[3] = {0, 0, 0};
        while (idx[0] < lists[0].size() || idx[1] < lists[1].size() || idx[2] < lists[2].size()) {
            const int k = (int) rng(3);
            if (idx[k] < lists[k].size()) v.push_back(lists[k][idx[k]++]);
        }
        tagAll(v, seed);
        for (size_t i = 0; i < v.size(); i++) v[i].entropy = 0xD0000000u | (uint32_t) i;

        tb.maxRandomLatency = maxLat;
        size_t im = 0, ie = 0, iu = 0;
        while (im < v.size() || ie < v.size() || iu < v.size()) {
            if (im < v.size() && rng(10) < 6) tb.pushMeta(v[im++]);
            if (ie < v.size() && rng(10) < 6) tb.pushExh(v[ie++]);
            if (iu < v.size() && rng(10) < 6) tb.pushUdp(v[iu++]);
            tb.tickOneCycle();
        }
        tb.tickUntilDrops(v.size(), (int) v.size() * (maxLat + 3) + 100);
        tb.maxRandomLatency = -1;
        const std::vector<Observed> o = checkAll(ctx, tb, ref, v);
        tb.tick(20);
        checkIdle(ctx, tb);
        checkTable(ctx, tb, ref);
        // by construction: every PSN arrived, every message completed exactly once
        uint32_t msn[3] = {0, 0, 0}, imm[3] = {0, 0, 0};
        for (const Observed& x : o) if (x.meta) for (int k = 0; k < 3; k++) if (x.m.dest_qp == qpn[k]) { msn[k] += x.m.msnInc; imm[k] += x.m.immInc; }
        for (int k = 0; k < 3; k++) {
            const std::string q = "QP " + std::to_string(qpn[k]);
            ctx.eq(q + " messages completed", msn[k], messages[k]);
            ctx.eq(q + " WriteIMMs completed", imm[k], imms[k]);
            ctx.eq(q + " final epsn", tb.entry(qpn[k]).epsn, psnAdd(start[k], total[k]));
            ctx.eq(q + " still valid", tb.entry(qpn[k]).valid, true);
            ctx.eq(q + " RQMSN head", tb.entry(qpn[k]).rqmsn, (uint16_t) (0xFFE0 + imms[k]));
        }
        std::cout << name << ": " << v.size() << " packets" << std::endl;
        return ctx.ok;
    }
} // namespace

int runRxIbhFsmExtTest()
{
    int failures = 0;

    TestBench<40> tb40;
    failures += !caseInterleaved(tb40, "IBH EXT B1 3 QPs back to back, state latency 0", 0, -1);
    TestBench<41> tb41;
    failures += !caseInterleaved(tb41, "IBH EXT B2 3 QPs back to back, state latency 3", 3, -1);
    failures += !caseInterleaved(tb41, "IBH EXT B3 3 QPs back to back, state latency 0..6", 0, 6);
    TestBench<42> tb42;
    failures += !caseHoles(tb42);
    TestBench<43> tb43;
    failures += caseProbes(tb43);
    TestBench<44> tb44;
    failures += caseSkew(tb44);
    TestBench<45> tb45;
    failures += !caseWindow(tb45);
    TestBench<46> tb46;
    failures += !caseWimmRecvErrors(tb46);
    TestBench<47> tb47;
    failures += !caseSackTrigger(tb47);
    TestBench<48> tb48;
    failures += !caseDropCounter(tb48);
    TestBench<49> tb49;
    failures += !caseStress(tb49, 1, 0, "IBH EXT R1 random traffic, latency 0");
    failures += !caseStress(tb49, 2, 4, "IBH EXT R2 random traffic, latency 0..4");
    failures += !caseStress(tb49, 3, 9, "IBH EXT R3 random traffic, latency 0..9");

    std::cout << "\nrx_ibh_fsm ext: " << failures << " failed case(s)" << std::endl;
    return failures;
}
