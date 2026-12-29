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
#include "mrc_transport_protocol/rx/rx_parse_bth.hpp"
#include "mrc_transport_protocol/rx/rx_route_data.hpp"
#include "mrc_transport_protocol/rx/rx_route_meta.hpp"
#include "mrc_transport_protocol/rx/req/rx_req_parse.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_parse_meth.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_parse_probe.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_parse_reth.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_drop.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_length.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_payload_split.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_payload_merge.hpp"

// Extension of the RX unit tests (front end and payload path), what the per-module tests do not exercise:
// 1. concurrency: back-to-back packets of different kinds / QPs with no idle call, all inputs of a module non-empty
//    in the same call, input streams arriving skewed (data long before its meta and the other way around)
// 2. isolation: the routing / drop decision of one packet never leaks into the next one
// 3. corner cases: sizes around the 64-byte word, zero-length bodies, single-word packets, TSETH / ImmDt / pad
// 4. chains: rx_rsp_payload_split -> shifters -> rx_rsp_payload_merge, and the whole RX path from rx_parse_bth to
//    m_axis_mem_write_data, with rx_rsp_check / rx_rsp_fsm / mr_table replaced by the bench, checked byte by byte
//
// Every module is a template with its own static state per INSTID: this file only uses INSTIDs 50-59.

namespace
{
    #define EXT_ID_UNIT   50  // one instance of each module for the unit cases
    #define EXT_ID_CHAIN  52  // rx_rsp_payload_split -> rshiftWordByOffset -> rx_rsp_payload_merge
    #define EXT_ID_N128   53  // rx_rsp_parse_reth on a 128-bit bus
    #define EXT_ID_N64    54  // rx_rsp_parse_reth on a 64-bit bus
    #define EXT_ID_E2E_A  55  // whole RX path, three skews, one instance each
    #define EXT_ID_E2E_B  56
    #define EXT_ID_E2E_C  57

    typedef net_axis<DATA_WIDTH> Word;
    const size_t BPW = DATA_WIDTH / 8;

    // generic helpers

    struct Result
    {
        std::string name;
        bool ok;
        explicit Result(const std::string& n) : name(n), ok(true) { std::cout << "\n" << name << "\n" << std::endl; }
        void fail(const std::string& msg)
        {
            std::cerr << "[FAIL " << name << "] " << msg << std::endl;
            ok = false;
        }
        void expect(const std::string& field, uint64_t got, uint64_t exp)
        {
            if (got != exp) {
                std::ostringstream s;
                s << field << " 0x" << std::hex << got << " != 0x" << exp;
                fail(s.str());
            }
        }
    };

    std::string hex(uint64_t v) { std::ostringstream s; s << "0x" << std::hex << v; return s.str(); }

    // deterministic random numbers
    struct Rng
    {
        uint32_t s;
        explicit Rng(uint32_t seed) : s(seed) {}
        uint32_t next(uint32_t n) { s = s * 1664525u + 1013904223u; return (s >> 8) % n; }
    };

    // payload bytes that do not repeat every 256 bytes (a shift by 256 bytes would go unnoticed with seed + i)
    std::vector<uint8_t> pat(size_t len, uint32_t seed)
    {
        std::vector<uint8_t> v(len);
        uint32_t x = seed * 2654435761u + 0x9E3779B9u;
        for (size_t i = 0; i < len; ++i) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            v[i] = static_cast<uint8_t>(x >> 24);
        }
        return v;
    }

    // bytes -> bus words, keep contiguous from byte 0, last on the final word.
    // An empty packet is one word with keep = 0 and last (what the shifters produce for a header-only packet).
    // garbage: the bytes outside keep are not zero, like on a real AXI stream
    template <int W>
    std::vector<net_axis<W> > toWords(const std::vector<uint8_t>& bytes, bool garbage = false)
    {
        const size_t bpw = W / 8;
        const size_t n = bytes.empty() ? 1 : (bytes.size() + bpw - 1) / bpw;
        std::vector<net_axis<W> > words;
        for (size_t wi = 0; wi < n; ++wi) {
            net_axis<W> w;
            w.data = 0;
            w.keep = 0;
            w.last = (wi + 1 == n);
            for (size_t b = 0; b < bpw; ++b) {
                const size_t i = wi * bpw + b;
                if (i < bytes.size()) {
                    w.data(b * 8 + 7, b * 8) = bytes[i];
                    w.keep[b] = 1;
                } else if (garbage) {
                    w.data(b * 8 + 7, b * 8) = static_cast<uint8_t>(0xA5 ^ b);
                }
            }
            words.push_back(w);
        }
        return words;
    }

    template <int W>
    std::vector<net_axis<W> > drainWords(hls::stream<net_axis<W> >& s)
    {
        std::vector<net_axis<W> > v;
        while (!s.empty()) v.push_back(s.read());
        return v;
    }

    // groups words into packets at every last, a trailing group without last is returned as well (openTail = true)
    template <int W>
    std::vector<std::vector<net_axis<W> > > splitPackets(const std::vector<net_axis<W> >& words, bool& openTail)
    {
        std::vector<std::vector<net_axis<W> > > pkts;
        std::vector<net_axis<W> > cur;
        for (size_t i = 0; i < words.size(); ++i) {
            cur.push_back(words[i]);
            if (words[i].last) { pkts.push_back(cur); cur.clear(); }
        }
        openTail = !cur.empty();
        if (openTail) pkts.push_back(cur);
        return pkts;
    }

    template <int W>
    void appendKeptBytes(const net_axis<W>& w, std::vector<uint8_t>& out)
    {
        for (int b = 0; b < W / 8; ++b)
            if (w.keep[b]) out.push_back(static_cast<uint8_t>(w.data(b * 8 + 7, b * 8).to_uint()));
    }

    // exact word-by-word comparison (data, keep, last): for modules that must forward words unchanged
    template <int W>
    void checkSameWords(Result& r, const std::string& tag, const std::vector<net_axis<W> >& got, const std::vector<net_axis<W> >& exp)
    {
        if (got.size() != exp.size())
            r.fail(tag + ": " + std::to_string(got.size()) + " word(s), expected " + std::to_string(exp.size()));
        for (size_t i = 0; i < std::min(got.size(), exp.size()); ++i)
            if (got[i].data != exp[i].data || got[i].keep != exp[i].keep || got[i].last != exp[i].last) {
                r.fail(tag + ": first differing word is " + std::to_string(i) + " (keep " + hex((uint64_t) got[i].keep) + " vs " +
                       hex((uint64_t) exp[i].keep) + ", last " + std::to_string(got[i].last.to_uint()) + " vs " + std::to_string(exp[i].last.to_uint()) + ")");
                break;
            }
    }

    // one packet of payload: keep contiguous from byte 0, every word but the last one full, last only on the final word,
    // the valid bytes equal to exp. An empty payload is one word with keep = 0 (emptyWords = 1) or no word (emptyWords = 0)
    template <int W>
    void checkPayloadPacket(Result& r, const std::string& tag, const std::vector<net_axis<W> >& words, const std::vector<uint8_t>& exp, size_t emptyWords = 1)
    {
        const size_t bpw = W / 8;
        const size_t expWords = exp.empty() ? emptyWords : (exp.size() + bpw - 1) / bpw;
        if (words.size() != expWords)
            r.fail(tag + ": " + std::to_string(words.size()) + " word(s), expected " + std::to_string(expWords));
        std::vector<uint8_t> got;
        for (size_t i = 0; i < words.size(); ++i) {
            const bool isLast = (i + 1 == words.size());
            if ((bool) words[i].last != isLast) r.fail(tag + ": last " + std::to_string(words[i].last.to_uint()) + " on word " + std::to_string(i));
            const ap_uint<W / 8> k = words[i].keep;
            const ap_uint<W / 8> k1 = k + 1;
            if ((k & k1) != 0) r.fail(tag + ": keep " + hex((uint64_t) k) + " of word " + std::to_string(i) + " is not contiguous from byte 0");
            if (!isLast && k1 != 0) r.fail(tag + ": word " + std::to_string(i) + " is not the last one but not full, keep " + hex((uint64_t) k));
            appendKeptBytes(words[i], got);
        }
        if (got.size() != exp.size()) {
            r.fail(tag + ": " + std::to_string(got.size()) + " byte(s), expected " + std::to_string(exp.size()));
        }
        for (size_t i = 0; i < std::min(got.size(), exp.size()); ++i)
            if (got[i] != exp[i]) {
                r.fail(tag + ": first differing byte at offset " + std::to_string(i) + ": " + hex(got[i]) + " != " + hex(exp[i]));
                break;
            }
    }

    // packets

    // one RX packet. Data: [BTH][METH][TSETH if ts][RETH][ImmDt if *_IMM] payload [pad]. Control: [BTH] payload (the xETH)
    struct RxPkt
    {
        mrcOpCode op;
        uint16_t pkey;
        uint32_t dqp;
        uint32_t psn;
        bool a, rtx, ts;
        uint8_t pad;
        uint16_t rqmsn, msn, txts;
        bool tsr;
        uint64_t va;
        uint32_t rkey, dmalen, imm;
        std::vector<uint8_t> payload;  // data: bytes after RETH [+ ImmDt]; control: the extension header
        int policy;                     // data: rx_rsp_check decision 0 accept, 1 drop, 2 duplicate (ack only)
        ap_uint<128> addr;
        uint16_t port;
        uint8_t tos;
        RxPkt() : op(MRC_RDMA_WRITE_ONLY), pkey(0xFFFF), dqp(0), psn(0), a(false), rtx(false), ts(false), pad(0),
                  rqmsn(0), msn(0), txts(0), tsr(false), va(0), rkey(0), dmalen(0), imm(0), policy(0), addr(0), port(0xC000), tos(0x02) {}
        bool isCtrl() const { return checkIfMrcCtrl(op); }
        rxRoute route() const { return op == MRC_PROBE_REQ ? ROUTE_PROBE : isCtrl() ? ROUTE_REQ : ROUTE_WRITE; }
        bool isReq() const  { return checkIfMrcRequest(op); }
        bool isImm() const  { return checkIfImmDt(op); }
    };

    std::vector<uint8_t> bthBytes(const RxPkt& p)
    {
        std::vector<uint8_t> v;
        appendNetworkOrder8(v, (uint8_t) p.op);
        appendNetworkOrder8(v, 0xC0 | ((p.pad & 3) << 4));  // se = 1, m = 1 on purpose (must not be read as PadCnt), PadCnt[5:4], tver 0
        appendNetworkOrder16(v, p.pkey);
        appendNetworkOrder8(v, 0);
        appendNetworkOrder24(v, p.dqp);
        appendNetworkOrder8(v, (p.a << 7) | ((p.psn & 1) << 6) | (p.rtx << 5) | (p.ts << 4)); // a, R (any), rtx, ts
        appendNetworkOrder24(v, p.psn);
        return v;
    }

    // METH [+ TSETH] (requests only)
    std::vector<uint8_t> ethBytes(const RxPkt& p)
    {
        std::vector<uint8_t> v;
        if (!p.isReq()) return v;
        appendNetworkOrder16(v, p.rqmsn);
        appendNetworkOrder16(v, p.msn);
        if (p.ts) {
            appendNetworkOrder16(v, p.txts);
            appendNetworkOrder16(v, (p.tsr << 15) | MRC_FTYPE_TS);
        }
        return v;
    }

    // RETH [+ ImmDt] (requests only)
    std::vector<uint8_t> rethBytes(const RxPkt& p)
    {
        std::vector<uint8_t> v;
        if (!p.isReq()) return v;
        appendNetworkOrder64(v, p.va);
        appendNetworkOrder32(v, p.rkey);
        appendNetworkOrder32(v, p.dmalen);
        if (p.isImm()) appendNetworkOrder32(v, p.imm);
        return v;
    }

    // payload + pad (pad bytes are 0xEE so that a pad byte reaching the memory is seen)
    std::vector<uint8_t> tailBytes(const RxPkt& p)
    {
        std::vector<uint8_t> v = p.payload;
        if (!p.isCtrl()) v.insert(v.end(), p.pad, 0xEE);
        return v;
    }

    std::vector<uint8_t> concat(std::vector<uint8_t> a, const std::vector<uint8_t>& b) { a.insert(a.end(), b.begin(), b.end()); return a; }

    std::vector<uint8_t> afterStrip(const RxPkt& p) { return concat(rethBytes(p), tailBytes(p)); }
    std::vector<uint8_t> afterBth(const RxPkt& p)   { return concat(ethBytes(p), afterStrip(p)); }
    std::vector<uint8_t> fullPacket(const RxPkt& p) { return concat(bthBytes(p), afterBth(p)); }
    uint16_t udpLength(const RxPkt& p)              { return (uint16_t) (8 + fullPacket(p).size() + 4); } // UDP + packet + ICRC

    // spec sizes of the control headers (mrc_headers.hpp, chapter 7)
    uint16_t ctrlHdrBytes(mrcOpCode op)
    {
        switch (op) {
        case MRC_ACK:       return 4;
        case MRC_SACK:      return 36;
        case MRC_NACK:      return 20;
        case MRC_PROBE_REQ: return 16;
        case MRC_EP_REQ:    return 16;
        case MRC_EP_RSP:    return 36;
        default:            return 0;
        }
    }

    // what rx_rsp_parse_meth sends to rx_rsp_parse_reth for a packet
    exhOpMeta stripMetaOf(const RxPkt& p)
    {
        exhOpMeta m;
        m.op_code = p.op;
        m.qpn     = p.dqp & 0xFFFF;
        if (p.isReq()) {
            m.mrc.hasMeth = true;
            m.mrc.rqmsn   = p.rqmsn;
            m.mrc.msn     = p.msn;
            if (p.ts) {
                m.mrc.hasTseth    = true;
                m.mrc.txTimestamp = p.txts;
                m.mrc.tsr         = p.tsr;
            }
        }
        return m;
    }

    // R_Key check against the QP's region, as described in rx_rsp_parse_reth (no region: keyOk, room all ones)
    void expectedMr(const std::map<uint16_t, mrEntry>& regions, const RxPkt& p, bool& keyOk, uint32_t& room)
    {
        keyOk = true;
        room  = 0xFFFFFFFF;
        std::map<uint16_t, mrEntry>::const_iterator it = regions.find(p.dqp & 0xFFFF);
        if (it == regions.end() || !it->second.valid) return;
        const uint64_t base = (uint64_t) it->second.base;
        const uint64_t end  = base + (uint64_t) it->second.len;
        keyOk = (p.rkey == (uint32_t) it->second.key);
        room  = (p.va >= base && p.va < end) ? (uint32_t) (end - p.va) : 0;
    }

    // exhMeta + ExHeader that rx_rsp_parse_reth must give for packet p
    template <int W>
    void checkExhMetas(Result& r, const std::string& tag, const exhMeta& e, ExHeader<W> h, const RxPkt& p, const std::map<uint16_t, mrEntry>& regions)
    {
        r.expect(tag + " exhMeta.numPkg", e.numPkg, 1);
        if (p.isReq()) {
            bool keyOk; uint32_t room;
            expectedMr(regions, p, keyOk, room);
            r.expect(tag + " exhMeta.rqmsn", e.rqmsn, p.rqmsn);
            r.expect(tag + " exhMeta.txTimestamp", e.txTimestamp, p.ts ? p.txts : 0);
            r.expect(tag + " exhMeta.dmaLen", e.dmaLen, p.dmalen);
            r.expect(tag + " exhMeta.keyOk", e.keyOk, keyOk);
            r.expect(tag + " exhMeta.room", e.room, room);
            RdmaExHeader<W> reth = h.getRdmaHeader();
            r.expect(tag + " RETH.va", reth.getVirtualAddress(), p.va);
            r.expect(tag + " RETH.r_key", reth.getRemoteKey(), p.rkey);
            r.expect(tag + " RETH.dmalen", reth.getLength(), p.dmalen);
            r.expect(tag + " mrc.hasMeth", h.mrc.hasMeth, 1);
            r.expect(tag + " mrc.rqmsn", h.mrc.rqmsn, p.rqmsn);
            r.expect(tag + " mrc.msn", h.mrc.msn, p.msn);
            r.expect(tag + " mrc.hasTseth", h.mrc.hasTseth, p.ts);
            r.expect(tag + " mrc.txTimestamp", h.mrc.txTimestamp, p.ts ? p.txts : 0);
            r.expect(tag + " mrc.tsr", h.mrc.tsr, p.ts ? p.tsr : 0);
            r.expect(tag + " mrc.hasImmDt", h.mrc.hasImmDt, p.isImm());
            r.expect(tag + " mrc.immDt", h.mrc.immDt, p.isImm() ? p.imm : 0);
        } else {
            // no RETH: default exhMeta, empty MRC fields
            r.expect(tag + " exhMeta.rqmsn", e.rqmsn, 0);
            r.expect(tag + " exhMeta.txTimestamp", e.txTimestamp, 0);
            r.expect(tag + " exhMeta.dmaLen", e.dmaLen, 0);
            r.expect(tag + " exhMeta.keyOk", e.keyOk, 1);
            r.expect(tag + " exhMeta.room", e.room, 0xFFFFFFFF);
            r.expect(tag + " mrc.hasMeth", h.mrc.hasMeth, 0);
            r.expect(tag + " mrc.hasTseth", h.mrc.hasTseth, 0);
            r.expect(tag + " mrc.hasImmDt", h.mrc.hasImmDt, 0);
        }
    }

    // the sizes on a 64-byte bus that matter: empty, sub-word, one word -1/0/+1, two words -1/0/+1, PMTU -1/0, and the
    // payloads that make BTH + METH + RETH (32), + TSETH or ImmDt (36), + both (40) end at / around 64 and 128 bytes
    const size_t edgeSizes[] = {0, 1, 2, 3, 4, 23, 24, 25, 27, 28, 29, 31, 32, 33, 44, 47, 48, 49, 56, 59, 60, 62, 63, 64, 65,
                                88, 92, 96, 120, 126, 127, 128, 129, 4095, 4096};
    const size_t edgeSizeCount = sizeof(edgeSizes) / sizeof(edgeSizes[0]);

    const mrcOpCode reqOps[] = {MRC_RDMA_WRITE_ONLY, MRC_RDMA_WRITE_FIRST, MRC_RDMA_WRITE_MIDDLE, MRC_RDMA_WRITE_LAST, MRC_RDMA_WRITE_ONLY_IMM, MRC_RDMA_WRITE_LAST_IMM};
    const mrcOpCode reqPathOps[] = {MRC_ACK, MRC_SACK, MRC_NACK, MRC_EP_REQ, MRC_EP_RSP}; // control packets of rx_req_parse
    const mrcOpCode ctrlOps[] = {MRC_ACK, MRC_SACK, MRC_NACK, MRC_PROBE_REQ, MRC_EP_REQ, MRC_EP_RSP};

    // a data packet with every field derived from idx, so that two packets never share a value
    RxPkt makeReq(size_t idx, mrcOpCode op, size_t payloadLen, bool ts)
    {
        RxPkt p;
        p.op     = op;
        p.pkey   = (uint16_t) (0x8000 | idx);
        p.dqp    = (uint32_t) ((idx * 0x010101 + 0x000100) & 0xFFFFFF);
        p.psn    = (uint32_t) ((0xFFFFF0 + idx * 3) & 0xFFFFFF);      // wraps around 2^24
        p.a      = idx % 2;
        p.rtx    = (idx / 2) % 2;
        p.ts     = ts;
        p.pad    = (uint8_t) ((4 - payloadLen % 4) % 4);              // payload + pad is a multiple of 4
        p.rqmsn  = (uint16_t) (0x1000 + idx);
        p.msn    = (uint16_t) (0x2000 + idx);
        p.txts   = (uint16_t) (0x3000 + idx);
        p.tsr    = idx % 3 == 0;
        p.va     = 0x0000123400000000ULL + idx * 0x10000;
        p.rkey   = 0xA0000000u + (uint32_t) idx;
        p.dmalen = (uint32_t) payloadLen;
        p.imm    = 0xC0DE0000u + (uint32_t) idx;
        p.payload = pat(payloadLen, (uint32_t) idx + 1);
        p.addr   = ap_uint<128>(0x0A000000 + (uint32_t) idx);
        p.port   = (uint16_t) (0xC000 + idx);
        static const uint8_t toss[] = {0x02, 0x03, 0xB8, 0x2A, 0x00, 0xBB};
        p.tos    = toss[idx % 6];
        return p;
    }

    RxPkt makeCtrl(size_t idx, mrcOpCode op, size_t hdrLen)
    {
        RxPkt p = makeReq(idx, op, 0, false);
        p.pad = 0;
        p.payload = pat(hdrLen, 0x5000 + (uint32_t) idx);
        p.tos = 0xB8; // DSCP 46
        return p;
    }

    // rx_parse_bth

    struct IbhBench
    {
#ifdef DBG_IBV
        hls::stream<psnPkg> m_axis_dbg_0;
#endif
        hls::stream<Word> s_axis_rx_data;
        hls::stream<ibhMeta> rx_parse_bth_2_rx_rsp_check;
        hls::stream<mrcEthMeta> rx_parse_bth_2_rx_rsp_parse_meth;
        hls::stream<ap_uint<24> > rx_parse_bth_2_rx_rsp_parse_probe;
        hls::stream<mrcCtrlBthMeta> rx_parse_bth_2_rx_req_parse;
        hls::stream<rxRoute> rx_parse_bth_2_rx_route_data;
        hls::stream<rxRoute> rx_parse_bth_2_rx_route_meta;
        hls::stream<Word> rx_parse_bth_2_rx_shift_bth;
        ap_uint<32> reg;
        IbhBench() : reg(0) {}
        void tick()
        {
            rx_parse_bth<DATA_WIDTH, EXT_ID_UNIT>(
#ifdef DBG_IBV
                m_axis_dbg_0,
#endif
                s_axis_rx_data, rx_parse_bth_2_rx_rsp_check, rx_parse_bth_2_rx_rsp_parse_meth, rx_parse_bth_2_rx_rsp_parse_probe, rx_parse_bth_2_rx_req_parse, rx_parse_bth_2_rx_route_data, rx_parse_bth_2_rx_route_meta, rx_parse_bth_2_rx_shift_bth, reg);
#ifdef DBG_IBV
            while (!m_axis_dbg_0.empty()) m_axis_dbg_0.read();
#endif
        }
    };

    std::vector<RxPkt> ibhPackets()
    {
        std::vector<RxPkt> v;
        // header-only request, 12 bytes in a single word
        RxPkt p = makeReq(1, MRC_RDMA_WRITE_ONLY, 0, false); p.payload.clear(); v.push_back(p);
        v.push_back(makeCtrl(2, MRC_ACK, 4));
        // ends exactly at the word boundary (BTH + METH + TSETH + RETH + 28 = 64), pad 3
        p = makeReq(3, MRC_RDMA_WRITE_FIRST, 25, true); p.dqp = 0xABCDEF; v.push_back(p);
        v.push_back(makeCtrl(4, MRC_SACK, 36));
        // one byte into the second word
        p = makeReq(5, MRC_RDMA_WRITE_MIDDLE, 29, false); p.dqp = 0x00FFFF; v.push_back(p);
        // RC opcode: not MRC control, data path
        p = makeReq(6, (mrcOpCode) 0x0A, 0, false); p.payload = pat(100, 6); p.pad = 2; v.push_back(p);
        v.push_back(makeCtrl(7, MRC_NACK, 20));
        v.push_back(makeCtrl(8, MRC_PROBE_REQ, 16));
        p = makeReq(9, MRC_RDMA_WRITE_LAST_IMM, 62, true); p.dqp = 0x010203; v.push_back(p);
        v.push_back(makeCtrl(10, MRC_EP_REQ, 16));
        v.push_back(makeCtrl(11, MRC_EP_RSP, 36));
        p = makeReq(12, MRC_RDMA_WRITE_ONLY_IMM, 65, false); p.dqp = 0xFFFFFF; v.push_back(p);
        p = makeReq(13, MRC_RDMA_WRITE_LAST, 4096, true); p.dqp = 0x123456; v.push_back(p);
        // control packet with every BTH flag set, then a control packet with only the BTH
        p = makeCtrl(14, MRC_ACK, 4); p.a = p.rtx = p.ts = true; p.pad = 3; v.push_back(p);
        v.push_back(makeCtrl(15, MRC_SACK, 0));
        // unknown opcode 0xFF (data path), one byte after the BTH
        p = makeReq(16, (mrcOpCode) 0xFF, 0, false); p.payload = pat(1, 16); p.pad = 0; v.push_back(p);
        // pad 2 followed by pad 0 on the same QP
        p = makeReq(17, MRC_RDMA_WRITE_ONLY, 2, true); v.push_back(p);
        p = makeReq(18, MRC_RDMA_WRITE_ONLY, 4, false); p.dqp = v.back().dqp; v.push_back(p);
        return v;
    }

    // the packet counter of rx_parse_bth is static (per INSTID) and cumulative: packets given to instance EXT_ID_UNIT so far
    size_t ibhPacketsSoFar = 0;

    // one call per word; gap = idle calls (empty input) after every word
    bool ibhCase(const std::string& name, size_t gap)
    {
        Result r(name);
        IbhBench tb;
        tb.reg = 0xDEAD;
        const std::vector<RxPkt> pkts = ibhPackets();
        std::vector<Word> all;
        for (size_t i = 0; i < pkts.size(); ++i) {
            std::vector<Word> w = toWords<DATA_WIDTH>(fullPacket(pkts[i]), true);
            all.insert(all.end(), w.begin(), w.end());
        }
        if (gap == 0) {
            for (size_t i = 0; i < all.size(); ++i) tb.s_axis_rx_data.write(all[i]);
            for (size_t c = 0; c < all.size() + 4; ++c) tb.tick();
        } else {
            for (size_t i = 0; i < all.size(); ++i) {
                tb.s_axis_rx_data.write(all[i]);
                for (size_t c = 0; c < gap + 1; ++c) tb.tick();
            }
        }

        // every word forwarded unchanged, BTH included
        checkSameWords(r, "rx_parse_bth_2_rx_shift_bth", drainWords(tb.rx_parse_bth_2_rx_shift_bth), all);

        for (size_t i = 0; i < pkts.size(); ++i) {
            const RxPkt& p = pkts[i];
            const std::string tag = "packet " + std::to_string(i);
            // one route per packet on each stream, in order
            if (tb.rx_parse_bth_2_rx_route_data.empty()) { r.fail(tag + ": rx_parse_bth_2_rx_route_data missing"); break; }
            if (tb.rx_parse_bth_2_rx_route_meta.empty())  { r.fail(tag + ": rx_parse_bth_2_rx_route_meta missing"); break; }
            r.expect(tag + " rx_parse_bth_2_rx_route_data", tb.rx_parse_bth_2_rx_route_data.read(), p.route());
            r.expect(tag + " rx_parse_bth_2_rx_route_meta", tb.rx_parse_bth_2_rx_route_meta.read(), p.route());
            if (p.route() == ROUTE_PROBE) {
                if (tb.rx_parse_bth_2_rx_rsp_parse_probe.empty()) { r.fail(tag + ": probe QP missing"); continue; }
                r.expect(tag + " probe dest_qp", tb.rx_parse_bth_2_rx_rsp_parse_probe.read(), p.dqp);
            } else if (p.isCtrl()) {
                if (tb.rx_parse_bth_2_rx_req_parse.empty()) { r.fail(tag + ": mrcCtrlBthMeta missing"); continue; }
                const mrcCtrlBthMeta m = tb.rx_parse_bth_2_rx_req_parse.read();
                r.expect(tag + " ctrl.op_code", m.op_code, p.op);
                r.expect(tag + " ctrl.partition_key", m.partition_key, p.pkey);
                r.expect(tag + " ctrl.dest_qp", m.dest_qp, p.dqp);
                r.expect(tag + " ctrl.psn", m.psn, p.psn);
                r.expect(tag + " ctrl.ackReq", m.ackReq, p.a);
                r.expect(tag + " ctrl.rtx", m.rtx, p.rtx);
            } else {
                if (tb.rx_parse_bth_2_rx_rsp_check.empty() || tb.rx_parse_bth_2_rx_rsp_parse_meth.empty()) { r.fail(tag + ": ibhMeta / mrcEthMeta missing"); continue; }
                const ibhMeta m = tb.rx_parse_bth_2_rx_rsp_check.read();
                r.expect(tag + " ibhMeta.op_code", m.op_code, p.op);
                r.expect(tag + " ibhMeta.partition_key", m.partition_key, p.pkey);
                r.expect(tag + " ibhMeta.dest_qp", m.dest_qp, p.dqp);
                r.expect(tag + " ibhMeta.psn", m.psn, p.psn);
                r.expect(tag + " ibhMeta.validPSN", m.validPSN, 1);
                r.expect(tag + " ibhMeta.numPkg", m.numPkg, 1);
                r.expect(tag + " ibhMeta.ar", m.ar, p.a);
                r.expect(tag + " ibhMeta.rtx", m.rtx, p.rtx);
                r.expect(tag + " ibhMeta.ts", m.ts, p.ts);
                r.expect(tag + " ibhMeta.padCnt", m.padCnt, p.pad);
                const mrcEthMeta e = tb.rx_parse_bth_2_rx_rsp_parse_meth.read();
                r.expect(tag + " mrcEthMeta.op_code", e.op_code, p.op);
                r.expect(tag + " mrcEthMeta.ts", e.ts, p.ts);
                r.expect(tag + " mrcEthMeta.req", e.req, p.isReq());
                r.expect(tag + " mrcEthMeta.qpn", e.qpn, p.dqp & 0xFFFF);
            }
        }
        if (!tb.rx_parse_bth_2_rx_route_data.empty() || !tb.rx_parse_bth_2_rx_route_meta.empty()) r.fail("more routes than packets");
        if (!tb.rx_parse_bth_2_rx_rsp_check.empty() || !tb.rx_parse_bth_2_rx_rsp_parse_meth.empty())       r.fail("more data metas than data packets");
        if (!tb.rx_parse_bth_2_rx_req_parse.empty())                              r.fail("more control metas than control packets");
        if (!tb.rx_parse_bth_2_rx_rsp_parse_probe.empty())                        r.fail("more probe QPs than probes");
        if (!tb.s_axis_rx_data.empty())                               r.fail("input not consumed");
        // the counter counts every packet, control included
        ibhPacketsSoFar += pkts.size();
        r.expect("regIbvCountRx", tb.reg, ibhPacketsSoFar);
        return r.ok;
    }

    // rx_route_data

    struct SplitCtrlBench
    {
        hls::stream<Word> rx_shift_bth_2_rx_route_data;
        hls::stream<rxRoute> rx_parse_bth_2_rx_route_data;
        hls::stream<Word> rx_route_data_2_rx_rsp_parse_meth;
        hls::stream<Word> rx_route_data_2_rx_rsp_parse_probe;
        hls::stream<Word> rx_route_data_2_rx_req_parse;
        void tick() { rx_route_data<DATA_WIDTH, EXT_ID_UNIT>(rx_shift_bth_2_rx_route_data, rx_parse_bth_2_rx_route_data, rx_route_data_2_rx_rsp_parse_meth, rx_route_data_2_rx_rsp_parse_probe, rx_route_data_2_rx_req_parse); }
    };

    // skew 0: everything queued, 1: words queued, one flag every 5 calls, 2: flags queued, words with random gaps
    bool splitCtrlCase(const std::string& name, int skew, uint32_t seed)
    {
        Result r(name);
        SplitCtrlBench tb;
        Rng rng(seed);
        static const size_t sizes[] = {0, 1, 63, 64, 65, 128, 129, 200};
        std::vector<rxRoute> flags;
        std::vector<Word> words, expOut[3];
        for (size_t i = 0; i < 60; ++i) {
            const rxRoute route = (rxRoute) rng.next(3);
            const std::vector<Word> w = toWords<DATA_WIDTH>(pat(sizes[rng.next(8)], seed + i), true);
            flags.push_back(route);
            words.insert(words.end(), w.begin(), w.end());
            expOut[route].insert(expOut[route].end(), w.begin(), w.end());
        }
        size_t f = 0, w = 0;
        if (skew != 2) for (; w < words.size(); ++w) tb.rx_shift_bth_2_rx_route_data.write(words[w]);
        if (skew != 1) for (; f < flags.size(); ++f) tb.rx_parse_bth_2_rx_route_data.write(flags[f]);
        for (size_t c = 0; c < 20 * (words.size() + flags.size()) && (f < flags.size() || w < words.size() || !tb.rx_shift_bth_2_rx_route_data.empty() || !tb.rx_parse_bth_2_rx_route_data.empty()); ++c) {
            if (skew == 1 && f < flags.size() && c % 5 == 0) tb.rx_parse_bth_2_rx_route_data.write(flags[f++]);
            if (skew == 2 && w < words.size() && rng.next(3) == 0) tb.rx_shift_bth_2_rx_route_data.write(words[w++]);
            tb.tick();
        }
        for (size_t c = 0; c < words.size() + 100; ++c) tb.tick();
        checkSameWords(r, "rx_route_data_2_rx_rsp_parse_meth", drainWords(tb.rx_route_data_2_rx_rsp_parse_meth), expOut[ROUTE_WRITE]);
        checkSameWords(r, "rx_route_data_2_rx_rsp_parse_probe", drainWords(tb.rx_route_data_2_rx_rsp_parse_probe), expOut[ROUTE_PROBE]);
        checkSameWords(r, "rx_route_data_2_rx_req_parse", drainWords(tb.rx_route_data_2_rx_req_parse), expOut[ROUTE_REQ]);
        if (!tb.rx_shift_bth_2_rx_route_data.empty() || !tb.rx_parse_bth_2_rx_route_data.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // rx_route_meta

    struct SplitUdpBench
    {
        hls::stream<ipUdpMeta> s_axis_rx_meta;
        hls::stream<rxRoute> rx_parse_bth_2_rx_route_meta;
        hls::stream<ipUdpMeta> rx_route_meta_2_rx_rsp_length;
        hls::stream<rxUdpInfo> rx_route_meta_2_rx_rsp_check;
        hls::stream<ipUdpMeta> rx_route_meta_2_rx_rsp_parse_probe;
        hls::stream<ipUdpMeta> rx_route_meta_2_rx_req_parse;
        void tick() { rx_route_meta<EXT_ID_UNIT>(s_axis_rx_meta, rx_parse_bth_2_rx_route_meta, rx_route_meta_2_rx_rsp_length, rx_route_meta_2_rx_rsp_check, rx_route_meta_2_rx_rsp_parse_probe, rx_route_meta_2_rx_req_parse); }
    };

    // skew 0: metas queued, flags one every 4 calls, 1: flags queued, metas one every 4 calls, 2: both random
    bool splitUdpCase(const std::string& name, int skew, uint32_t seed)
    {
        Result r(name);
        SplitUdpBench tb;
        Rng rng(seed);
        std::vector<ipUdpMeta> metas;
        std::vector<rxRoute> flags;
        for (size_t i = 0; i < 50; ++i) {
            ap_uint<128> addr = 0;
            addr(31, 0) = rng.next(0x7FFFFFFF);
            addr(127, 96) = (uint32_t) i;
            metas.push_back(ipUdpMeta(addr, (uint16_t) (0xC000 + i), 0x12B7, (uint16_t) (28 + i * 37), (uint8_t) rng.next(256)));
            flags.push_back((rxRoute) rng.next(3));
        }
        size_t m = 0, f = 0;
        if (skew == 0) for (; m < metas.size(); ++m) tb.s_axis_rx_meta.write(metas[m]);
        if (skew == 1) for (; f < flags.size(); ++f) tb.rx_parse_bth_2_rx_route_meta.write(flags[f]);
        for (size_t c = 0; c < 1000 && (m < metas.size() || f < flags.size()); ++c) {
            if (skew == 0 && c % 4 == 0 && f < flags.size()) tb.rx_parse_bth_2_rx_route_meta.write(flags[f++]);
            if (skew == 1 && c % 4 == 0 && m < metas.size()) tb.s_axis_rx_meta.write(metas[m++]);
            if (skew == 2) {
                if (m < metas.size() && rng.next(2)) tb.s_axis_rx_meta.write(metas[m++]);
                if (f < flags.size() && rng.next(3) == 0) tb.rx_parse_bth_2_rx_route_meta.write(flags[f++]);
            }
            tb.tick();
        }
        for (size_t c = 0; c < 200; ++c) tb.tick();

        for (size_t i = 0; i < metas.size(); ++i) {
            const std::string tag = "meta " + std::to_string(i);
            const ipUdpMeta& e = metas[i];
            hls::stream<ipUdpMeta>& out = flags[i] == ROUTE_REQ ? tb.rx_route_meta_2_rx_req_parse : flags[i] == ROUTE_PROBE ? tb.rx_route_meta_2_rx_rsp_parse_probe : tb.rx_route_meta_2_rx_rsp_length;
            if (out.empty()) { r.fail(tag + ": missing on the output of route " + std::to_string(flags[i])); break; }
            const ipUdpMeta g = out.read();
            if (g.their_address != e.their_address) r.fail(tag + ": their_address changed");
            r.expect(tag + " their_port", g.their_port, e.their_port);
            r.expect(tag + " my_port", g.my_port, e.my_port);
            r.expect(tag + " length", g.length, e.length);
            r.expect(tag + " tos", g.tos, e.tos);
            if (flags[i] == ROUTE_WRITE) {
                if (tb.rx_route_meta_2_rx_rsp_check.empty()) { r.fail(tag + ": rxUdpInfo missing"); break; }
                const rxUdpInfo u = tb.rx_route_meta_2_rx_rsp_check.read();
                r.expect(tag + " info.length", u.length, e.length);
                r.expect(tag + " info.entropy", u.entropy, e.their_port);  // flow label 0 until ipUdpMeta carries it
                r.expect(tag + " info.ecn", u.ecn, (e.tos & 3) == 3);         // CE
                r.expect(tag + " info.dscp", u.dscp, e.tos >> 2);
            }
        }
        if (!tb.rx_route_meta_2_rx_rsp_length.empty() || !tb.rx_route_meta_2_rx_rsp_parse_probe.empty() || !tb.rx_route_meta_2_rx_req_parse.empty() || !tb.rx_route_meta_2_rx_rsp_check.empty()) r.fail("more outputs than metas");
        if (!tb.s_axis_rx_meta.empty() || !tb.rx_parse_bth_2_rx_route_meta.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // rx_req_parse

    struct ProcCtrlBench
    {
        hls::stream<Word> rx_route_data_2_rx_req_parse;
        hls::stream<mrcCtrlBthMeta> rx_parse_bth_2_rx_req_parse;
        hls::stream<ipUdpMeta> rx_route_meta_2_rx_req_parse;
        hls::stream<mrcCtrlMeta<DATA_WIDTH> > rx_req_parse_2_rx_req_dispatch;
        void tick() { rx_req_parse<DATA_WIDTH, EXT_ID_UNIT>(rx_route_data_2_rx_req_parse, rx_parse_bth_2_rx_req_parse, rx_route_meta_2_rx_req_parse, rx_req_parse_2_rx_req_dispatch); }
    };

    struct CtrlIn
    {
        RxPkt p;
        uint16_t udpLen;
        bool checkLengthOk;
    };

    mrcCtrlBthMeta bthMetaOf(const RxPkt& p) { return mrcCtrlBthMeta(p.op, p.pkey, p.dqp, p.psn, p.a, p.rtx); }

    void checkCtrlMeta(Result& r, const std::string& tag, mrcCtrlMeta<DATA_WIDTH> m, const RxPkt& p, uint16_t udpLen, bool checkLengthOk)
    {
        r.expect(tag + " op_code", m.op_code, p.op);
        r.expect(tag + " partition_key", m.partition_key, p.pkey);
        r.expect(tag + " dest_qp", m.dest_qp, p.dqp);
        r.expect(tag + " psn", m.psn, p.psn);
        r.expect(tag + " ackReq", m.ackReq, p.a);
        r.expect(tag + " rtx", m.rtx, p.rtx);
        r.expect(tag + " udpLength", m.udpLength, udpLen);
        if (m.srcAddress != p.addr) r.fail(tag + " srcAddress changed");
        r.expect(tag + " srcPort", m.srcPort, p.port);
        // UDP 8 + BTH 12 + header + ICRC 4
        if (checkLengthOk) r.expect(tag + " lengthOk (udp " + std::to_string(udpLen) + ")", m.lengthOk, udpLen >= 24 + ctrlHdrBytes(p.op));
        // raw: the first 36 bytes of the packet after the BTH, zero beyond the end of the packet
        ap_uint<MRC_CTRL_HDR_SIZE> expRaw = 0;
        for (size_t b = 0; b < std::min<size_t>(p.payload.size(), MRC_CTRL_HDR_SIZE / 8); ++b) expRaw(b * 8 + 7, b * 8) = p.payload[b];
        if (m.raw != expRaw) r.fail(tag + " raw " + m.raw.to_string(16) + " != " + expRaw.to_string(16));
    }

    // lengthOk of every control opcode at its exact minimum UDP length, minus one, plus one, maximum and 0.
    // All packets back to back, every input queued before the first call; long and short headers alternate so that
    // bytes of a previous header cannot hide in raw
    bool procCtrlLengthCase()
    {
        Result r("CTRL EXT 01 lengthOk at min-1 / min / min+1 / max / 0, back to back");
        ProcCtrlBench tb;
        std::vector<CtrlIn> ins;
        static const mrcOpCode order[] = {MRC_EP_RSP, MRC_ACK, MRC_SACK, MRC_EP_REQ, MRC_NACK};
        static const int deltas[] = {-1, 0, 1, 1000, -10000};
        size_t idx = 0;
        for (size_t d = 0; d < 5; ++d)
            for (size_t o = 0; o < 5; ++o) {
                CtrlIn c;
                c.p = makeCtrl(100 + idx, order[o], ctrlHdrBytes(order[o]));
                const int len = 24 + ctrlHdrBytes(order[o]) + deltas[d];
                c.udpLen = (uint16_t) (deltas[d] == -10000 ? 0 : len);
                c.checkLengthOk = true;
                ins.push_back(c);
                ++idx;
            }
        // UDP length 0xFFFF
        CtrlIn c;
        c.p = makeCtrl(200, MRC_SACK, 36); c.udpLen = 0xFFFF; c.checkLengthOk = true; ins.push_back(c);
        size_t words = 0;
        for (size_t i = 0; i < ins.size(); ++i) {
            tb.rx_parse_bth_2_rx_req_parse.write(bthMetaOf(ins[i].p));
            tb.rx_route_meta_2_rx_req_parse.write(ipUdpMeta(ins[i].p.addr, ins[i].p.port, RDMA_DEFAULT_PORT, ins[i].udpLen));
            const std::vector<Word> w = toWords<DATA_WIDTH>(ins[i].p.payload);
            for (size_t k = 0; k < w.size(); ++k) tb.rx_route_data_2_rx_req_parse.write(w[k]);
            words += w.size();
        }
        for (size_t k = 0; k < words + ins.size() + 4; ++k) tb.tick();
        for (size_t i = 0; i < ins.size(); ++i) {
            if (tb.rx_req_parse_2_rx_req_dispatch.empty()) { r.fail("meta " + std::to_string(i) + " missing"); break; }
            checkCtrlMeta(r, "packet " + std::to_string(i), tb.rx_req_parse_2_rx_req_dispatch.read(), ins[i].p, ins[i].udpLen, ins[i].checkLengthOk);
        }
        if (!tb.rx_req_parse_2_rx_req_dispatch.empty()) r.fail("more metas than packets");
        if (!tb.rx_route_data_2_rx_req_parse.empty() || !tb.rx_parse_bth_2_rx_req_parse.empty() || !tb.rx_route_meta_2_rx_req_parse.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // short / empty / long control packets back to back: a body-less control packet (BTH only, one keep = 0 word),
    // a header longer than the 36-byte buffer (drained) followed by a 4-byte one (raw beyond 4 bytes must be zero)
    bool procCtrlShapesCase()
    {
        Result r("CTRL EXT 02 empty, truncated and long bodies back to back");
        ProcCtrlBench tb;
        std::vector<CtrlIn> ins;
        CtrlIn c;
        c.p = makeCtrl(300, MRC_ACK, 0);         c.udpLen = 24;  c.checkLengthOk = true;  ins.push_back(c);
        c.p = makeCtrl(301, MRC_EP_REQ, 300); c.udpLen = 324; c.checkLengthOk = true;  ins.push_back(c);
        c.p = makeCtrl(302, MRC_ACK, 4);         c.udpLen = 28;  c.checkLengthOk = true;  ins.push_back(c);
        c.p = makeCtrl(303, MRC_EP_RSP, 64);     c.udpLen = 88;  c.checkLengthOk = true;  ins.push_back(c);
        c.p = makeCtrl(304, MRC_NACK, 0);        c.udpLen = 24;  c.checkLengthOk = true;  ins.push_back(c);
        c.p = makeCtrl(305, MRC_SACK, 10);       c.udpLen = 34;  c.checkLengthOk = true;  ins.push_back(c);
        c.p = makeCtrl(306, MRC_EP_REQ, 65);     c.udpLen = 89;  c.checkLengthOk = true;  ins.push_back(c);
        c.p = makeCtrl(307, MRC_ACK, 1);         c.udpLen = 25;  c.checkLengthOk = true;  ins.push_back(c);
        size_t words = 0;
        for (size_t i = 0; i < ins.size(); ++i) {
            tb.rx_parse_bth_2_rx_req_parse.write(bthMetaOf(ins[i].p));
            tb.rx_route_meta_2_rx_req_parse.write(ipUdpMeta(ins[i].p.addr, ins[i].p.port, RDMA_DEFAULT_PORT, ins[i].udpLen));
            const std::vector<Word> w = toWords<DATA_WIDTH>(ins[i].p.payload);
            for (size_t k = 0; k < w.size(); ++k) tb.rx_route_data_2_rx_req_parse.write(w[k]);
            words += w.size();
        }
        for (size_t k = 0; k < words + ins.size() + 4; ++k) tb.tick();
        for (size_t i = 0; i < ins.size(); ++i) {
            if (tb.rx_req_parse_2_rx_req_dispatch.empty()) { r.fail("meta " + std::to_string(i) + " missing"); break; }
            checkCtrlMeta(r, "packet " + std::to_string(i), tb.rx_req_parse_2_rx_req_dispatch.read(), ins[i].p, ins[i].udpLen, ins[i].checkLengthOk);
        }
        if (!tb.rx_req_parse_2_rx_req_dispatch.empty()) r.fail("more metas than packets");
        if (!tb.rx_route_data_2_rx_req_parse.empty() || !tb.rx_parse_bth_2_rx_req_parse.empty() || !tb.rx_route_meta_2_rx_req_parse.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // skew: words and BTH metas queued, the UDP metas arrive much later (the control UDP meta can be late,
    // rx_route_meta needs the flag of rx_parse_bth). Nothing may be consumed or emitted without both metas
    bool procCtrlSkewCase()
    {
        Result r("CTRL EXT 03 UDP meta late / BTH meta late");
        ProcCtrlBench tb;
        std::vector<RxPkt> pkts;
        for (size_t i = 0; i < 5; ++i) pkts.push_back(makeCtrl(400 + i, reqPathOps[i], ctrlHdrBytes(reqPathOps[i]) + (i % 2) * 64));
        size_t words = 0;
        for (size_t i = 0; i < pkts.size(); ++i) {
            tb.rx_parse_bth_2_rx_req_parse.write(bthMetaOf(pkts[i]));
            const std::vector<Word> w = toWords<DATA_WIDTH>(pkts[i].payload);
            for (size_t k = 0; k < w.size(); ++k) tb.rx_route_data_2_rx_req_parse.write(w[k]);
            words += w.size();
        }
        for (size_t k = 0; k < 30; ++k) tb.tick();
        if (!tb.rx_req_parse_2_rx_req_dispatch.empty()) r.fail("meta written without the UDP meta");
        r.expect("words consumed without the UDP meta", words - tb.rx_route_data_2_rx_req_parse.size(), 0);
        r.expect("BTH metas consumed without the UDP meta", pkts.size() - tb.rx_parse_bth_2_rx_req_parse.size(), 0);
        // UDP metas one every 7 calls
        for (size_t i = 0; i < pkts.size(); ++i) {
            tb.rx_route_meta_2_rx_req_parse.write(ipUdpMeta(pkts[i].addr, pkts[i].port, RDMA_DEFAULT_PORT, udpLength(pkts[i])));
            for (size_t k = 0; k < 7; ++k) tb.tick();
            r.expect("metas after UDP meta " + std::to_string(i), tb.rx_req_parse_2_rx_req_dispatch.size(), i + 1);
        }
        for (size_t i = 0; i < pkts.size() && !tb.rx_req_parse_2_rx_req_dispatch.empty(); ++i)
            checkCtrlMeta(r, "packet " + std::to_string(i), tb.rx_req_parse_2_rx_req_dispatch.read(), pkts[i], udpLength(pkts[i]), true);
        if (!tb.rx_route_data_2_rx_req_parse.empty() || !tb.rx_parse_bth_2_rx_req_parse.empty() || !tb.rx_route_meta_2_rx_req_parse.empty()) r.fail("inputs not consumed");

        // the other way around: UDP metas and words queued, BTH metas late
        for (size_t i = 0; i < pkts.size(); ++i) {
            tb.rx_route_meta_2_rx_req_parse.write(ipUdpMeta(pkts[i].addr, pkts[i].port, RDMA_DEFAULT_PORT, udpLength(pkts[i])));
            const std::vector<Word> w = toWords<DATA_WIDTH>(pkts[i].payload);
            for (size_t k = 0; k < w.size(); ++k) tb.rx_route_data_2_rx_req_parse.write(w[k]);
        }
        for (size_t k = 0; k < 30; ++k) tb.tick();
        if (!tb.rx_req_parse_2_rx_req_dispatch.empty()) r.fail("meta written without the BTH meta");
        r.expect("words consumed without the BTH meta", words - tb.rx_route_data_2_rx_req_parse.size(), 0);
        for (size_t i = 0; i < pkts.size(); ++i) {
            tb.rx_parse_bth_2_rx_req_parse.write(bthMetaOf(pkts[i]));
            for (size_t k = 0; k < 7; ++k) tb.tick();
        }
        for (size_t i = 0; i < pkts.size(); ++i) {
            if (tb.rx_req_parse_2_rx_req_dispatch.empty()) { r.fail("second round: meta " + std::to_string(i) + " missing"); break; }
            checkCtrlMeta(r, "second round packet " + std::to_string(i), tb.rx_req_parse_2_rx_req_dispatch.read(), pkts[i], udpLength(pkts[i]), true);
        }
        if (!tb.rx_route_data_2_rx_req_parse.empty() || !tb.rx_parse_bth_2_rx_req_parse.empty() || !tb.rx_route_meta_2_rx_req_parse.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // rx_rsp_parse_meth

    struct StripBench
    {
        hls::stream<Word> rx_route_data_2_rx_rsp_parse_meth;
        hls::stream<mrcEthMeta> rx_parse_bth_2_rx_rsp_parse_meth;
        hls::stream<exhOpMeta> rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta;
        hls::stream<Word> rx_rsp_parse_meth_2_rx_rsp_parse_reth_data;
        void tick() { rx_rsp_parse_meth<DATA_WIDTH, EXT_ID_UNIT>(rx_route_data_2_rx_rsp_parse_meth, rx_parse_bth_2_rx_rsp_parse_meth, rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta, rx_rsp_parse_meth_2_rx_rsp_parse_reth_data); }
    };

    std::vector<RxPkt> stripPackets()
    {
        std::vector<RxPkt> v;
        size_t idx = 500;
        for (size_t ts = 0; ts < 2; ++ts)
            for (size_t s = 0; s < edgeSizeCount; ++s) {
                // strip only sees bytes: here the "payload" is everything after METH [TSETH] (RETH + data in real life)
                RxPkt p = makeReq(idx, reqOps[(s + ts) % 6], 0, ts);
                p.payload = pat(edgeSizes[s], (uint32_t) idx);
                p.pad = 0;
                v.push_back(p);
                ++idx;
                // a non-request (passes through unchanged, ts ignored) after every third request
                if (s % 3 == 2) {
                    static const size_t passSizes[] = {0, 1, 64, 65, 130};
                    RxPkt q = makeReq(idx, (mrcOpCode) 0x0A, 0, true);
                    q.payload = pat(passSizes[(s / 3) % 5], (uint32_t) idx);
                    q.pad = 0;
                    v.push_back(q);
                    ++idx;
                }
            }
        return v;
    }

    // bytes after the BTH, without RETH: what rx_rsp_parse_meth gets for these packets
    std::vector<uint8_t> stripInput(const RxPkt& p) { return concat(ethBytes(p), p.payload); }

    // skew 0: metas and words queued, 1: words queued, a meta every 9 calls, 2: metas queued, words with random gaps
    bool stripCase(const std::string& name, int skew)
    {
        Result r(name);
        StripBench tb;
        Rng rng(77);
        const std::vector<RxPkt> pkts = stripPackets();
        std::vector<Word> words;
        std::vector<std::vector<Word> > perPkt;
        for (size_t i = 0; i < pkts.size(); ++i) {
            perPkt.push_back(toWords<DATA_WIDTH>(stripInput(pkts[i]), true));
            words.insert(words.end(), perPkt.back().begin(), perPkt.back().end());
        }
        size_t m = 0, w = 0;
        if (skew != 1) for (; m < pkts.size(); ++m) tb.rx_parse_bth_2_rx_rsp_parse_meth.write(mrcEthMeta(pkts[m].op, pkts[m].ts, pkts[m].dqp & 0xFFFF));
        if (skew != 2) for (; w < words.size(); ++w) tb.rx_route_data_2_rx_rsp_parse_meth.write(words[w]);
        for (size_t c = 0; c < 50 * (words.size() + pkts.size()) && (m < pkts.size() || w < words.size() || !tb.rx_route_data_2_rx_rsp_parse_meth.empty() || !tb.rx_parse_bth_2_rx_rsp_parse_meth.empty()); ++c) {
            if (skew == 1 && m < pkts.size() && c % 9 == 0) tb.rx_parse_bth_2_rx_rsp_parse_meth.write(mrcEthMeta(pkts[m].op, pkts[m].ts, pkts[m].dqp & 0xFFFF)), ++m;
            if (skew == 2 && w < words.size() && rng.next(3) != 0) tb.rx_route_data_2_rx_rsp_parse_meth.write(words[w++]);
            tb.tick();
        }
        for (size_t c = 0; c < words.size() + 100; ++c) tb.tick();

        bool openTail = false;
        const std::vector<std::vector<Word> > outPkts = splitPackets(drainWords(tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_data), openTail);
        if (openTail) r.fail("output ends without last");
        r.expect("output packets", outPkts.size(), pkts.size());
        for (size_t i = 0; i < pkts.size(); ++i) {
            const RxPkt& p = pkts[i];
            const std::string tag = "packet " + std::to_string(i) + " (" + (p.isReq() ? (p.ts ? "METH+TSETH " : "METH ") : "passthrough ") + std::to_string(p.payload.size()) + " B)";
            if (tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.empty()) { r.fail(tag + ": exhOpMeta missing"); break; }
            const exhOpMeta e = tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.read();
            r.expect(tag + " op_code", e.op_code, p.op);
            r.expect(tag + " mrc.hasMeth", e.mrc.hasMeth, p.isReq());
            r.expect(tag + " mrc.rqmsn", e.mrc.rqmsn, p.isReq() ? p.rqmsn : 0);
            r.expect(tag + " mrc.msn", e.mrc.msn, p.isReq() ? p.msn : 0);
            r.expect(tag + " mrc.hasTseth", e.mrc.hasTseth, p.isReq() && p.ts);
            r.expect(tag + " mrc.txTimestamp", e.mrc.txTimestamp, p.isReq() && p.ts ? p.txts : 0);
            r.expect(tag + " mrc.tsr", e.mrc.tsr, p.isReq() && p.ts ? p.tsr : 0);
            r.expect(tag + " mrc.hasImmDt", e.mrc.hasImmDt, 0);
            if (p.isReq()) r.expect(tag + " qpn", e.qpn, p.dqp & 0xFFFF); // for the memory region lookup
            if (i >= outPkts.size()) continue;
            if (p.isReq()) checkPayloadPacket(r, tag, outPkts[i], p.payload); // METH / TSETH gone, packed from byte 0
            else           checkSameWords(r, tag, outPkts[i], perPkt[i]);    // unchanged
        }
        if (!tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.empty()) r.fail("more metas than packets");
        if (!tb.rx_route_data_2_rx_rsp_parse_meth.empty() || !tb.rx_parse_bth_2_rx_rsp_parse_meth.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // rx_rsp_parse_reth

    template <int W, int ID>
    struct ExhBench
    {
        hls::stream<net_axis<W> > rx_rsp_parse_meth_2_rx_rsp_parse_reth_data;
        hls::stream<exhOpMeta> rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta;
        hls::stream<exhMeta> rx_rsp_parse_reth_2_rx_rsp_check;
        hls::stream<ExHeader<W> > rx_rsp_parse_reth_2_rx_rsp_length;
        hls::stream<net_axis<W> > rx_rsp_parse_reth_2_rx_rsp_drop;
        hls::stream<ap_uint<16> > rx_rsp_parse_reth_2_mr_table;
        hls::stream<mrEntry> mr_table_2_rx_rsp_parse_reth;
        // mr_table: answers every lookup 'delay' calls later
        std::map<uint16_t, mrEntry> regions;
        std::deque<std::pair<uint16_t, size_t> > pending;
        std::vector<uint16_t> lookups;
        size_t delay, now;
        ExhBench() : delay(0), now(0) {}
        void tick()
        {
            rx_rsp_parse_reth<W, ID>(rx_rsp_parse_meth_2_rx_rsp_parse_reth_data, rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta, rx_rsp_parse_reth_2_rx_rsp_check, rx_rsp_parse_reth_2_rx_rsp_length, rx_rsp_parse_reth_2_rx_rsp_drop, rx_rsp_parse_reth_2_mr_table, mr_table_2_rx_rsp_parse_reth);
            while (!rx_rsp_parse_reth_2_mr_table.empty()) {
                const uint16_t q = rx_rsp_parse_reth_2_mr_table.read();
                lookups.push_back(q);
                pending.push_back(std::make_pair(q, now + delay));
            }
            while (!pending.empty() && pending.front().second <= now) {
                std::map<uint16_t, mrEntry>::const_iterator it = regions.find(pending.front().first);
                mr_table_2_rx_rsp_parse_reth.write(it != regions.end() ? it->second : mrEntry());
                pending.pop_front();
            }
            ++now;
        }
    };

    mrEntry region(uint32_t key, uint64_t base, uint32_t len)
    {
        mrEntry e;
        e.valid = true;
        e.key = key;
        e.base = base;
        e.len = len;
        return e;
    }

    // requests of every opcode and edge size (TSETH on / off, ImmDt for *_IMM), non-requests in between,
    // regions: none, matching, wrong key, va below / at the end / one before the end
    std::vector<RxPkt> exhPackets(std::map<uint16_t, mrEntry>& regions)
    {
        std::vector<RxPkt> v;
        size_t idx = 600;
        for (size_t s = 0; s < edgeSizeCount; ++s)
            for (size_t k = 0; k < 2; ++k) {
                RxPkt p = makeReq(idx, reqOps[(2 * s + k) % 6], edgeSizes[s], (s + k) % 2);
                const uint16_t qpn = p.dqp & 0xFFFF;
                switch (idx % 6) {
                case 0: break;                                                                  // no region
                case 1: regions[qpn] = region(p.rkey, p.va - 0x100, 0x10000); break;            // inside
                case 2: regions[qpn] = region(p.rkey ^ 1, p.va, 0x10000); break;                // wrong key
                case 3: regions[qpn] = region(p.rkey, p.va + 1, 0x10000); break;                // va below the base
                case 4: regions[qpn] = region(p.rkey, p.va - 0x10000, 0x10000); break;          // va at the end
                case 5: regions[qpn] = region(p.rkey, p.va - 0xFFFF, 0x10000); break;           // last byte
                }
                v.push_back(p);
                ++idx;
            }
        // non-requests: empty, short, two words
        static const size_t passSizes[] = {0, 1, 65};
        for (size_t i = 0; i < 3; ++i) {
            RxPkt q = makeReq(idx++, i == 1 ? (mrcOpCode) 0xFF : (mrcOpCode) 0x0A, 0, true);
            q.payload = pat(passSizes[i], (uint32_t) idx);
            q.pad = 0;
            v.insert(v.begin() + 5 + 9 * i, q);
        }
        return v;
    }

    // delay: mr_table latency in calls; skew 0: all queued, 1: words queued, metas one every 13 calls, 2: metas queued, words random
    bool exhCase(const std::string& name, size_t delay, int skew)
    {
        Result r(name);
        ExhBench<DATA_WIDTH, EXT_ID_UNIT> tb;
        tb.delay = delay;
        Rng rng(99);
        const std::vector<RxPkt> pkts = exhPackets(tb.regions);
        std::vector<std::vector<Word> > perPkt;
        std::vector<Word> words;
        for (size_t i = 0; i < pkts.size(); ++i) {
            perPkt.push_back(toWords<DATA_WIDTH>(afterStrip(pkts[i]), true));
            words.insert(words.end(), perPkt.back().begin(), perPkt.back().end());
        }
        size_t m = 0, w = 0;
        if (skew != 1) for (; m < pkts.size(); ++m) tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.write(stripMetaOf(pkts[m]));
        if (skew != 2) for (; w < words.size(); ++w) tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.write(words[w]);

        // a late region must hold the first packet back: no word, no meta before the response
        if (delay > 2 && skew == 0) {
            for (size_t c = 0; c < delay; ++c) tb.tick();
            if (!tb.rx_rsp_parse_reth_2_rx_rsp_check.empty() || !tb.rx_rsp_parse_reth_2_rx_rsp_length.empty()) r.fail("meta written before the memory region arrived");
            r.expect("words consumed before the memory region arrived", words.size() - tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.size(), 0);
        }
        for (size_t c = 0; c < 20 * (words.size() + pkts.size() * (delay + 3)) && (m < pkts.size() || w < words.size() || !tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.empty() || !tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.empty()); ++c) {
            if (skew == 1 && m < pkts.size() && c % 13 == 0) tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.write(stripMetaOf(pkts[m++]));
            if (skew == 2 && w < words.size() && rng.next(2)) tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.write(words[w++]);
            tb.tick();
        }
        for (size_t c = 0; c < words.size() + pkts.size() * (delay + 3) + 100; ++c) tb.tick();

        bool openTail = false;
        const std::vector<std::vector<Word> > outPkts = splitPackets(drainWords(tb.rx_rsp_parse_reth_2_rx_rsp_drop), openTail);
        if (openTail) r.fail("output ends without last");
        r.expect("output packets", outPkts.size(), pkts.size());
        std::vector<uint16_t> expLookups;
        for (size_t i = 0; i < pkts.size(); ++i) {
            const RxPkt& p = pkts[i];
            const std::string tag = "packet " + std::to_string(i) + " (op " + hex(p.op) + ", " + std::to_string(p.payload.size()) + " B)";
            if (p.isReq()) expLookups.push_back(p.dqp & 0xFFFF);
            if (tb.rx_rsp_parse_reth_2_rx_rsp_check.empty() || tb.rx_rsp_parse_reth_2_rx_rsp_length.empty()) { r.fail(tag + ": exhMeta / ExHeader missing"); break; }
            checkExhMetas<DATA_WIDTH>(r, tag, tb.rx_rsp_parse_reth_2_rx_rsp_check.read(), tb.rx_rsp_parse_reth_2_rx_rsp_length.read(), p, tb.regions);
            // 512-bit bus: every word goes on, RETH / ImmDt are removed later by the shifters
            if (i < outPkts.size()) checkSameWords(r, tag + " output", outPkts[i], perPkt[i]);
        }
        if (!tb.rx_rsp_parse_reth_2_rx_rsp_check.empty() || !tb.rx_rsp_parse_reth_2_rx_rsp_length.empty()) r.fail("more metas than packets");
        if (tb.lookups != expLookups) r.fail("memory region lookups: " + std::to_string(tb.lookups.size()) + ", expected " + std::to_string(expLookups.size()) + " (one per request, in order, qpn = dqp[15:0])");
        if (!tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.empty() || !tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.empty() || !tb.mr_table_2_rx_rsp_parse_reth.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // narrow buses: the RETH takes 1 (128 bit) or 2 (64 bit) words, rx_rsp_parse_reth does not forward them.
    // A packet that ends before its RETH is complete (trimmed) still needs one meta and one last word (rx_rsp_parse_reth.hpp:112)
    template <int W, int ID>
    bool exhNarrowCase(const std::string& name, const RxPkt& p, const std::vector<uint8_t>& bytes, bool trimmed)
    {
        Result r(name);
        ExhBench<W, ID> tb;
        const std::vector<net_axis<W> > in = toWords<W>(bytes);
        tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.write(stripMetaOf(p));
        for (size_t i = 0; i < in.size(); ++i) tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.write(in[i]);
        for (size_t c = 0; c < in.size() + 6; ++c) tb.tick();

        r.expect("exhMeta count", tb.rx_rsp_parse_reth_2_rx_rsp_check.size(), 1);
        r.expect("ExHeader count", tb.rx_rsp_parse_reth_2_rx_rsp_length.size(), 1);
        if (!tb.rx_rsp_parse_reth_2_rx_rsp_check.empty() && !tb.rx_rsp_parse_reth_2_rx_rsp_length.empty()) {
            if (trimmed) {
                const exhMeta e = tb.rx_rsp_parse_reth_2_rx_rsp_check.read();
                tb.rx_rsp_parse_reth_2_rx_rsp_length.read();
                r.expect("exhMeta.rqmsn", e.rqmsn, p.rqmsn);
                r.expect("exhMeta.txTimestamp", e.txTimestamp, p.ts ? p.txts : 0);
                r.expect("exhMeta.dmaLen", e.dmaLen, 0);
                r.expect("exhMeta.keyOk", e.keyOk, 1);
                r.expect("exhMeta.room", e.room, 0xFFFFFFFF);
            } else {
                checkExhMetas<W>(r, "meta", tb.rx_rsp_parse_reth_2_rx_rsp_check.read(), tb.rx_rsp_parse_reth_2_rx_rsp_length.read(), p, tb.regions);
            }
        }
        const std::vector<net_axis<W> > out = drainWords(tb.rx_rsp_parse_reth_2_rx_rsp_drop);
        const size_t rethWords = RETH_SIZE / W;
        if (trimmed) {
            // the words of a trimmed packet go on as they are, so rx_rsp_drop sees its last
            checkSameWords(r, "output", out, in);
        } else if (in.size() > rethWords) {
            checkSameWords(r, "output", out, std::vector<net_axis<W> >(in.begin() + rethWords, in.end()));
        } else {
            // DUT BUG?: a request that ends with its RETH (zero-length write) forwards no word on a <= 128-bit bus, rx_rsp_drop / rx_rsp_payload_split never see its last
            size_t lasts = 0;
            for (size_t i = 0; i < out.size(); ++i) lasts += out[i].last;
            if (out.empty() || lasts != 1 || !out.back().last)
                r.fail("RETH-only packet: " + std::to_string(out.size()) + " word(s), " + std::to_string(lasts) + " last, expected one packet ending with last");
        }
        if (!tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.empty() || !tb.rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    int exhNarrowCases()
    {
        int failures = 0;
        RxPkt p;
        // 64-bit bus
        p = makeReq(700, MRC_RDMA_WRITE_ONLY, 0, true);
        std::vector<uint8_t> reth = rethBytes(p);
        failures += !exhNarrowCase<64, EXT_ID_N64>("RETH EXT N64 01 trimmed, 8 bytes of RETH", p, std::vector<uint8_t>(reth.begin(), reth.begin() + 8), true);
        p = makeReq(701, MRC_RDMA_WRITE_ONLY, 100, false);
        failures += !exhNarrowCase<64, EXT_ID_N64>("RETH EXT N64 02 WRITE ONLY 100", p, afterStrip(p), false);
        p = makeReq(702, MRC_RDMA_WRITE_ONLY_IMM, 30, true);
        failures += !exhNarrowCase<64, EXT_ID_N64>("RETH EXT N64 03 WRITE ONLY IMM 30", p, afterStrip(p), false);
        p = makeReq(703, MRC_RDMA_WRITE_LAST_IMM, 0, false);
        failures += !exhNarrowCase<64, EXT_ID_N64>("RETH EXT N64 04 RETH + ImmDt only", p, afterStrip(p), false);
        p = makeReq(704, MRC_RDMA_WRITE_LAST, 8, false);
        failures += !exhNarrowCase<64, EXT_ID_N64>("RETH EXT N64 05 WRITE LAST 8", p, afterStrip(p), false);
        p = makeReq(705, MRC_RDMA_WRITE_ONLY, 0, false);
        failures += !exhNarrowCase<64, EXT_ID_N64>("RETH EXT N64 06 RETH only (zero-length write)", p, afterStrip(p), false);
        p = makeReq(706, MRC_RDMA_WRITE_MIDDLE, 64, true);
        failures += !exhNarrowCase<64, EXT_ID_N64>("RETH EXT N64 07 WRITE MIDDLE 64 after RETH only", p, afterStrip(p), false);
        // 128-bit bus
        p = makeReq(710, MRC_RDMA_WRITE_ONLY, 100, true);
        failures += !exhNarrowCase<128, EXT_ID_N128>("RETH EXT N128 01 WRITE ONLY 100", p, afterStrip(p), false);
        p = makeReq(711, MRC_RDMA_WRITE_ONLY_IMM, 12, false);
        failures += !exhNarrowCase<128, EXT_ID_N128>("RETH EXT N128 02 WRITE ONLY IMM 12", p, afterStrip(p), false);
        p = makeReq(712, MRC_RDMA_WRITE_LAST_IMM, 0, false);
        failures += !exhNarrowCase<128, EXT_ID_N128>("RETH EXT N128 03 RETH + ImmDt only", p, afterStrip(p), false);
        p = makeReq(713, MRC_RDMA_WRITE_ONLY, 0, false);
        failures += !exhNarrowCase<128, EXT_ID_N128>("RETH EXT N128 04 RETH only (zero-length write)", p, afterStrip(p), false);
        p = makeReq(714, MRC_RDMA_WRITE_FIRST, 0, true);
        // DUT BUG?: on a 128-bit bus the 8 bytes are parsed as a whole RETH (keep is not looked at) and the only word is not forwarded
        reth = rethBytes(p);
        failures += !exhNarrowCase<128, EXT_ID_N128>("RETH EXT N128 05 trimmed, 8 bytes of RETH", p, std::vector<uint8_t>(reth.begin(), reth.begin() + 8), true);
        return failures;
    }

    // rx_rsp_drop

    struct DropBench
    {
        hls::stream<Word> rx_rsp_parse_reth_2_rx_rsp_drop;
        hls::stream<bool> rx_rsp_check_2_rx_rsp_drop;
        hls::stream<Word> rx_rsp_drop_2_rx_rsp_payload_split;
        void tick() { rx_rsp_drop<DATA_WIDTH, EXT_ID_UNIT>(rx_rsp_parse_reth_2_rx_rsp_drop, rx_rsp_check_2_rx_rsp_drop, rx_rsp_drop_2_rx_rsp_payload_split); }
    };

    // 200 packets, keep / drop in runs; skew 0: all queued, 1: words queued, flags one every 3 calls, 2: random arrival of both
    bool dropCase(const std::string& name, int skew, uint32_t seed)
    {
        Result r(name);
        DropBench tb;
        Rng rng(seed);
        static const size_t sizes[] = {0, 1, 63, 64, 65, 128, 129, 300};
        std::vector<bool> flags;
        std::vector<Word> words, exp;
        bool drop = false;
        for (size_t i = 0; i < 200; ++i) {
            if (rng.next(3) == 0) drop = !drop; // runs of equal decisions
            const std::vector<Word> w = toWords<DATA_WIDTH>(pat(sizes[rng.next(8)], seed * 1000 + (uint32_t) i), true);
            flags.push_back(drop);
            words.insert(words.end(), w.begin(), w.end());
            if (!drop) exp.insert(exp.end(), w.begin(), w.end());
        }
        size_t f = 0, w = 0;
        if (skew != 2) for (; w < words.size(); ++w) tb.rx_rsp_parse_reth_2_rx_rsp_drop.write(words[w]);
        if (skew == 0) for (; f < flags.size(); ++f) tb.rx_rsp_check_2_rx_rsp_drop.write(flags[f]);
        for (size_t c = 0; c < 20 * (words.size() + flags.size()) && (f < flags.size() || w < words.size() || !tb.rx_rsp_parse_reth_2_rx_rsp_drop.empty() || !tb.rx_rsp_check_2_rx_rsp_drop.empty()); ++c) {
            if (skew == 1 && f < flags.size() && c % 3 == 0) tb.rx_rsp_check_2_rx_rsp_drop.write(flags[f++]);
            if (skew == 2) {
                if (f < flags.size() && rng.next(4) == 0) tb.rx_rsp_check_2_rx_rsp_drop.write(flags[f++]);
                if (w < words.size() && rng.next(2)) tb.rx_rsp_parse_reth_2_rx_rsp_drop.write(words[w++]);
            }
            tb.tick();
        }
        for (size_t c = 0; c < words.size() + 100; ++c) tb.tick();
        checkSameWords(r, "output", drainWords(tb.rx_rsp_drop_2_rx_rsp_payload_split), exp);
        if (!tb.rx_rsp_parse_reth_2_rx_rsp_drop.empty() || !tb.rx_rsp_check_2_rx_rsp_drop.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // rx_rsp_length

    struct UdpHandlerBench
    {
        hls::stream<ipUdpMeta> rx_route_meta_2_rx_rsp_length;
        hls::stream<ExHeader<DATA_WIDTH> > rx_rsp_parse_reth_2_rx_rsp_length;
        hls::stream<fwdPolicy> rx_rsp_check_2_rx_rsp_length;
        hls::stream<ap_uint<16> > rx_rsp_length_2_rx_rsp_fsm_len;
        hls::stream<ExHeader<DATA_WIDTH> > rx_rsp_length_2_rx_rsp_fsm_hdr;
        void tick() { rx_rsp_length<DATA_WIDTH, EXT_ID_UNIT>(rx_route_meta_2_rx_rsp_length, rx_rsp_parse_reth_2_rx_rsp_length, rx_rsp_check_2_rx_rsp_length, rx_rsp_length_2_rx_rsp_fsm_len, rx_rsp_length_2_rx_rsp_fsm_hdr); }
    };

    // 300 packets, the four policies at random, the three inputs arrive with independent random skews (one may run
    // far ahead of the others). Only accepted packets come out, in order, length and ExHeader of the same packet
    bool udpHandlerCase(const std::string& name, uint32_t seed, int bias)
    {
        Result r(name);
        UdpHandlerBench tb;
        Rng rng(seed);
        const size_t n = 300;
        std::vector<ipUdpMeta> metas;
        std::vector<ExHeader<DATA_WIDTH> > hdrs;
        std::vector<fwdPolicy> pols;
        std::vector<size_t> accepted;
        for (size_t i = 0; i < n; ++i) {
            metas.push_back(ipUdpMeta(ap_uint<128>(0x0A000002), 0xC000, 0x12B7, (uint16_t) (1000 + i)));
            ExHeader<DATA_WIDTH> h;
            ap_uint<RETH_SIZE> raw = 0;
            raw(31, 0) = (uint32_t) (0xBEEF0000 + i);
            raw(127, 96) = (uint32_t) i;
            h.setRawHeader(raw);
            h.mrc.hasMeth = true;
            h.mrc.rqmsn = (uint16_t) i;
            h.mrc.immDt = (uint32_t) (i * 7);
            hdrs.push_back(h);
            const uint32_t k = rng.next(4);
            pols.push_back(fwdPolicy(k & 1, k & 2));
            if (k == 0) accepted.push_back(i);
        }
        size_t a = 0, b = 0, c = 0;
        // bias: which input is favoured (arrives far earlier)
        const uint32_t pa = bias == 0 ? 6 : 2, pb = bias == 1 ? 6 : 2, pc = bias == 2 ? 6 : 2;
        for (size_t t = 0; t < 20 * n && (a < n || b < n || c < n); ++t) {
            if (a < n && rng.next(8) < pa) tb.rx_route_meta_2_rx_rsp_length.write(metas[a++]);
            if (b < n && rng.next(8) < pb) tb.rx_rsp_parse_reth_2_rx_rsp_length.write(hdrs[b++]);
            if (c < n && rng.next(8) < pc) tb.rx_rsp_check_2_rx_rsp_length.write(pols[c++]);
            tb.tick();
        }
        for (size_t t = 0; t < n + 4; ++t) tb.tick();

        r.expect("lengths out", tb.rx_rsp_length_2_rx_rsp_fsm_len.size(), accepted.size());
        r.expect("ExHeaders out", tb.rx_rsp_length_2_rx_rsp_fsm_hdr.size(), accepted.size());
        for (size_t i = 0; i < accepted.size() && !tb.rx_rsp_length_2_rx_rsp_fsm_len.empty() && !tb.rx_rsp_length_2_rx_rsp_fsm_hdr.empty(); ++i) {
            const size_t k = accepted[i];
            const std::string tag = "accepted " + std::to_string(i) + " (packet " + std::to_string(k) + ")";
            r.expect(tag + " length", tb.rx_rsp_length_2_rx_rsp_fsm_len.read(), metas[k].length);
            ExHeader<DATA_WIDTH> h = tb.rx_rsp_length_2_rx_rsp_fsm_hdr.read();
            if (h.getRawHeader() != hdrs[k].getRawHeader()) r.fail(tag + " RETH of another packet");
            r.expect(tag + " mrc.rqmsn", h.mrc.rqmsn, hdrs[k].mrc.rqmsn);
            r.expect(tag + " mrc.immDt", h.mrc.immDt, hdrs[k].mrc.immDt);
        }
        if (!tb.rx_route_meta_2_rx_rsp_length.empty() || !tb.rx_rsp_parse_reth_2_rx_rsp_length.empty() || !tb.rx_rsp_check_2_rx_rsp_length.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // rx_rsp_payload_split

    struct ExhPayloadBench
    {
        hls::stream<pkgSplit> rx_rsp_fsm_2_rx_rsp_payload_split;
        hls::stream<Word> rx_rsp_drop_2_rx_rsp_payload_split;
        hls::stream<Word> rx_rsp_payload_split_2_rx_shift_reth, rx_rsp_payload_split_2_rx_shift_reth_imm, rx_rsp_payload_split_2_rx_rsp_payload_merge;
        void tick() { rx_rsp_payload_split<DATA_WIDTH, EXT_ID_UNIT>(rx_rsp_fsm_2_rx_rsp_payload_split, rx_rsp_drop_2_rx_rsp_payload_split, rx_rsp_payload_split_2_rx_shift_reth, rx_rsp_payload_split_2_rx_shift_reth_imm, rx_rsp_payload_split_2_rx_rsp_payload_merge); }
    };

    // zero-length writes (pkgSplit.drop) mixed with normal packets of every kind: a dropped packet leaves nothing on
    // any output and the next packet is routed by its own pkgSplit. skew as in dropCase
    bool exhPayloadCase(const std::string& name, int skew, uint32_t seed)
    {
        Result r(name);
        ExhPayloadBench tb;
        Rng rng(seed);
        static const mrcOpCode ops[] = {MRC_RDMA_WRITE_ONLY, MRC_RDMA_WRITE_FIRST, MRC_RDMA_WRITE_MIDDLE, MRC_RDMA_WRITE_LAST,
                                        MRC_RDMA_WRITE_ONLY_IMM, MRC_RDMA_WRITE_LAST_IMM, MRC_ACK, (mrcOpCode) 0xFF};
        static const size_t sizes[] = {1, 16, 20, 63, 64, 65, 128, 300};
        std::vector<pkgSplit> metas;
        std::vector<Word> words, expReth, expImm, expNone;
        for (size_t i = 0; i < 120; ++i) {
            const mrcOpCode op = ops[rng.next(8)];
            // only writes can be zero length (rx_rsp_fsm), their words are just the RETH [+ ImmDt]
            const bool drop = checkIfWrite(op) && rng.next(3) == 0;
            const size_t len = drop ? (checkIfImmDt(op) ? 20 : 16) : sizes[rng.next(8)];
            const std::vector<Word> w = toWords<DATA_WIDTH>(pat(len, seed * 1000 + (uint32_t) i), true);
            metas.push_back(pkgSplit(op, drop));
            words.insert(words.end(), w.begin(), w.end());
            if (drop) continue;
            std::vector<Word>& e = checkIfImmDt(op) ? expImm : checkIfRethHeader(op) ? expReth : expNone;
            e.insert(e.end(), w.begin(), w.end());
        }
        size_t m = 0, w = 0;
        if (skew != 2) for (; w < words.size(); ++w) tb.rx_rsp_drop_2_rx_rsp_payload_split.write(words[w]);
        if (skew == 0) for (; m < metas.size(); ++m) tb.rx_rsp_fsm_2_rx_rsp_payload_split.write(metas[m]);
        for (size_t c = 0; c < 20 * (words.size() + metas.size()) && (m < metas.size() || w < words.size() || !tb.rx_rsp_drop_2_rx_rsp_payload_split.empty() || !tb.rx_rsp_fsm_2_rx_rsp_payload_split.empty()); ++c) {
            if (skew == 1 && m < metas.size() && c % 4 == 0) tb.rx_rsp_fsm_2_rx_rsp_payload_split.write(metas[m++]);
            if (skew == 2) {
                if (m < metas.size() && rng.next(4) == 0) tb.rx_rsp_fsm_2_rx_rsp_payload_split.write(metas[m++]);
                if (w < words.size() && rng.next(2)) tb.rx_rsp_drop_2_rx_rsp_payload_split.write(words[w++]);
            }
            tb.tick();
        }
        for (size_t c = 0; c < words.size() + 100; ++c) tb.tick();
        checkSameWords(r, "RETH output", drainWords(tb.rx_rsp_payload_split_2_rx_shift_reth), expReth);
        checkSameWords(r, "RETH + ImmDt output", drainWords(tb.rx_rsp_payload_split_2_rx_shift_reth_imm), expImm);
        checkSameWords(r, "no shift output", drainWords(tb.rx_rsp_payload_split_2_rx_rsp_payload_merge), expNone);
        if (!tb.rx_rsp_drop_2_rx_rsp_payload_split.empty() || !tb.rx_rsp_fsm_2_rx_rsp_payload_split.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // rx_rsp_payload_merge

    struct MergeBench
    {
        hls::stream<pkgShift> rx_rsp_fsm_2_rx_rsp_payload_merge;
        hls::stream<Word> rx_shift_reth_2_rx_rsp_payload_merge, rx_shift_reth_imm_2_rx_rsp_payload_merge, rx_rsp_payload_split_2_rx_rsp_payload_merge;
        hls::stream<Word> m_axis_mem_write_data;
        void tick() { rx_rsp_payload_merge<DATA_WIDTH, EXT_ID_UNIT>(rx_rsp_fsm_2_rx_rsp_payload_merge, rx_shift_reth_2_rx_rsp_payload_merge, rx_shift_reth_imm_2_rx_rsp_payload_merge, rx_rsp_payload_split_2_rx_rsp_payload_merge, m_axis_mem_write_data); }
    };

    // PadCnt 0..3 on every input: the pad bytes at the end of the last word are removed, nothing else changes.
    // payload + pad is a multiple of 4 (BTH.PadCnt), so the last word always keeps at least one payload byte
    bool mergePadCase()
    {
        Result r("MERGE EXT 01 PadCnt 0..3 on every input, back to back");
        MergeBench tb;
        static const size_t sizes[] = {1, 2, 3, 4, 5, 6, 7, 59, 60, 61, 62, 63, 64, 65, 66, 67, 124, 125, 126, 127, 128, 129, 4093, 4096};
        std::vector<std::vector<uint8_t> > exp;
        size_t words = 0;
        for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); ++i)
            for (int t = 0; t < 3; ++t) {
                const size_t p = sizes[i];
                const uint8_t pad = (uint8_t) ((4 - p % 4) % 4);
                const std::vector<uint8_t> payload = pat(p, (uint32_t) (900 + i * 3 + t));
                std::vector<uint8_t> bytes = payload;
                bytes.insert(bytes.end(), pad, 0xEE);
                const std::vector<Word> w = toWords<DATA_WIDTH>(bytes, true);
                const pkgShiftType type = (pkgShiftType) ((i + t) % 3);
                tb.rx_rsp_fsm_2_rx_rsp_payload_merge.write(pkgShift(type, (uint32_t) i, pad));
                hls::stream<Word>& in = type == SHIFT_RETH ? tb.rx_shift_reth_2_rx_rsp_payload_merge : type == SHIFT_RETH_IMM ? tb.rx_shift_reth_imm_2_rx_rsp_payload_merge : tb.rx_rsp_payload_split_2_rx_rsp_payload_merge;
                for (size_t k = 0; k < w.size(); ++k) in.write(w[k]);
                words += w.size();
                exp.push_back(payload);
            }
        for (size_t c = 0; c < words + exp.size() + 4; ++c) tb.tick();
        bool openTail = false;
        const std::vector<std::vector<Word> > outPkts = splitPackets(drainWords(tb.m_axis_mem_write_data), openTail);
        if (openTail) r.fail("output ends without last");
        r.expect("output packets", outPkts.size(), exp.size());
        for (size_t i = 0; i < std::min(outPkts.size(), exp.size()); ++i)
            checkPayloadPacket(r, "packet " + std::to_string(i) + " (" + std::to_string(exp[i].size()) + " B)", outPkts[i], exp[i]);
        if (!tb.rx_rsp_fsm_2_rx_rsp_payload_merge.empty() || !tb.rx_shift_reth_2_rx_rsp_payload_merge.empty() || !tb.rx_shift_reth_imm_2_rx_rsp_payload_merge.empty() || !tb.rx_rsp_payload_split_2_rx_rsp_payload_merge.empty()) r.fail("inputs not consumed");
        return r.ok;
    }

    // chain: rx_rsp_payload_split -> rshiftWordByOffset (RETH 16 / RETH + ImmDt 20) -> rx_rsp_payload_merge

    struct PayloadChainBench
    {
        hls::stream<pkgSplit> rx_rsp_fsm_2_rx_rsp_payload_split;
        hls::stream<pkgShift> rx_rsp_fsm_2_rx_rsp_payload_merge;
        hls::stream<Word> rx_rsp_drop_2_rx_rsp_payload_split;
        hls::stream<Word> rx_rsp_payload_split_2_rx_shift_reth, rx_rsp_payload_split_2_rx_shift_reth_imm, rx_rsp_payload_split_2_rx_rsp_payload_merge, rx_shift_reth_2_rx_rsp_payload_merge, rx_shift_reth_imm_2_rx_rsp_payload_merge;
        hls::stream<Word> m_axis_mem_write_data;
        void tick()
        {
            rx_rsp_payload_split<DATA_WIDTH, EXT_ID_CHAIN>(rx_rsp_fsm_2_rx_rsp_payload_split, rx_rsp_drop_2_rx_rsp_payload_split, rx_rsp_payload_split_2_rx_shift_reth, rx_rsp_payload_split_2_rx_shift_reth_imm, rx_rsp_payload_split_2_rx_rsp_payload_merge);
            rshiftWordByOffset<Word, DATA_WIDTH, 12, ((RETH_SIZE % DATA_WIDTH) / 8), EXT_ID_CHAIN>(rx_rsp_payload_split_2_rx_shift_reth, rx_shift_reth_2_rx_rsp_payload_merge);
            rshiftWordByOffset<Word, DATA_WIDTH, 14, (((RETH_SIZE + IMMDT_SIZE) % DATA_WIDTH) / 8), EXT_ID_CHAIN>(rx_rsp_payload_split_2_rx_shift_reth_imm, rx_shift_reth_imm_2_rx_rsp_payload_merge);
            rx_rsp_payload_merge<DATA_WIDTH, EXT_ID_CHAIN>(rx_rsp_fsm_2_rx_rsp_payload_merge, rx_shift_reth_2_rx_rsp_payload_merge, rx_shift_reth_imm_2_rx_rsp_payload_merge, rx_rsp_payload_split_2_rx_rsp_payload_merge, m_axis_mem_write_data);
        }
    };

    // the words rx_rsp_drop gives for every edge size, with and without ImmDt, pad from BTH.PadCnt, zero-length writes
    // (no pkgShift) in between. m_axis_mem_write_data must carry exactly the payloads, byte by byte.
    // skew 0: all queued, 1: pkgShift one every 25 calls (rx_rsp_fsm late), 2: words with random gaps
    bool payloadChainCase(const std::string& name, int skew)
    {
        Result r(name);
        PayloadChainBench tb;
        Rng rng(1234);
        std::vector<RxPkt> pkts;
        size_t idx = 800;
        for (size_t s = 0; s < edgeSizeCount; ++s)
            for (size_t k = 0; k < 2; ++k)
                pkts.push_back(makeReq(idx++, k ? (s % 2 ? MRC_RDMA_WRITE_LAST_IMM : MRC_RDMA_WRITE_ONLY_IMM) : reqOps[s % 4], edgeSizes[s], false));
        std::vector<Word> words;
        std::vector<pkgShift> shifts;
        std::vector<std::vector<uint8_t> > exp;
        for (size_t i = 0; i < pkts.size(); ++i) {
            const RxPkt& p = pkts[i];
            const std::vector<Word> w = toWords<DATA_WIDTH>(afterStrip(p), true);
            words.insert(words.end(), w.begin(), w.end());
            tb.rx_rsp_fsm_2_rx_rsp_payload_split.write(pkgSplit(p.op, p.payload.empty()));
            if (!p.payload.empty()) {
                shifts.push_back(pkgShift(p.isImm() ? SHIFT_RETH_IMM : SHIFT_RETH, p.dqp, p.pad));
                exp.push_back(p.payload);
            }
        }
        size_t sh = 0, w = 0;
        if (skew != 2) for (; w < words.size(); ++w) tb.rx_rsp_drop_2_rx_rsp_payload_split.write(words[w]);
        if (skew != 1) for (; sh < shifts.size(); ++sh) tb.rx_rsp_fsm_2_rx_rsp_payload_merge.write(shifts[sh]);
        for (size_t c = 0; c < 40 * (words.size() + pkts.size()) && (sh < shifts.size() || w < words.size() || !tb.rx_rsp_drop_2_rx_rsp_payload_split.empty() || !tb.rx_rsp_fsm_2_rx_rsp_payload_merge.empty()); ++c) {
            if (skew == 1 && sh < shifts.size() && c % 25 == 0) tb.rx_rsp_fsm_2_rx_rsp_payload_merge.write(shifts[sh++]);
            if (skew == 2 && w < words.size() && rng.next(3)) tb.rx_rsp_drop_2_rx_rsp_payload_split.write(words[w++]);
            tb.tick();
        }
        for (size_t c = 0; c < 2 * words.size() + 100; ++c) tb.tick();
        bool openTail = false;
        const std::vector<std::vector<Word> > outPkts = splitPackets(drainWords(tb.m_axis_mem_write_data), openTail);
        if (openTail) r.fail("m_axis_mem_write_data ends without last");
        r.expect("memory writes", outPkts.size(), exp.size());
        for (size_t i = 0; i < std::min(outPkts.size(), exp.size()); ++i)
            checkPayloadPacket(r, "write " + std::to_string(i) + " (" + std::to_string(exp[i].size()) + " B)", outPkts[i], exp[i]);
        if (!tb.rx_rsp_fsm_2_rx_rsp_payload_split.empty() || !tb.rx_rsp_fsm_2_rx_rsp_payload_merge.empty() || !tb.rx_rsp_drop_2_rx_rsp_payload_split.empty()) r.fail("inputs not consumed");
        if (!tb.rx_rsp_payload_split_2_rx_shift_reth.empty() || !tb.rx_rsp_payload_split_2_rx_shift_reth_imm.empty() || !tb.rx_rsp_payload_split_2_rx_rsp_payload_merge.empty() || !tb.rx_shift_reth_2_rx_rsp_payload_merge.empty() || !tb.rx_shift_reth_imm_2_rx_rsp_payload_merge.empty())
            r.fail("words left between the stages");
        return r.ok;
    }

    // whole RX path: rx_parse_bth .. rx_rsp_payload_merge, wired as in mrc_transport_protocol.cpp.
    // rx_rsp_check, rx_rsp_fsm and mr_table are replaced by the bench: they take the metadata the DUT gives, check it
    // against the packet that was sent and answer with the bench's decision (accept / drop / duplicate)

    template <int ID>
    struct RxPathBench
    {
#ifdef DBG_IBV
        hls::stream<psnPkg> m_axis_dbg_0;
#endif
        hls::stream<Word> s_axis_rx_data;
        hls::stream<ipUdpMeta> s_axis_rx_meta;
        ap_uint<32> reg;

        hls::stream<ibhMeta> rx_parse_bth_2_rx_rsp_check;
        hls::stream<mrcEthMeta> rx_parse_bth_2_rx_rsp_parse_meth;
        hls::stream<ap_uint<24> > rx_parse_bth_2_rx_rsp_parse_probe;
        hls::stream<mrcCtrlBthMeta> rx_parse_bth_2_rx_req_parse;
        hls::stream<rxRoute> rx_parse_bth_2_rx_route_data, rx_parse_bth_2_rx_route_meta;
        hls::stream<Word> rx_parse_bth_2_rx_shift_bth, rx_shift_bth_2_rx_route_data, rx_route_data_2_rx_rsp_parse_meth, rx_route_data_2_rx_rsp_parse_probe, rx_route_data_2_rx_req_parse;
        hls::stream<ipUdpMeta> rx_route_meta_2_rx_rsp_length, rx_route_meta_2_rx_rsp_parse_probe, rx_route_meta_2_rx_req_parse;
        hls::stream<probeEvent> rx_rsp_parse_probe_2_rx_rsp_check;
        hls::stream<rxUdpInfo> rx_route_meta_2_rx_rsp_check;
        hls::stream<mrcCtrlMeta<DATA_WIDTH> > rx_req_parse_2_rx_req_dispatch;
        hls::stream<exhOpMeta> rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta;
        hls::stream<Word> rx_rsp_parse_meth_2_rx_rsp_parse_reth_data;
        hls::stream<exhMeta> rx_rsp_parse_reth_2_rx_rsp_check;
        hls::stream<ExHeader<DATA_WIDTH> > rx_rsp_parse_reth_2_rx_rsp_length;
        hls::stream<Word> rx_rsp_parse_reth_2_rx_rsp_drop;
        hls::stream<ap_uint<16> > rx_rsp_parse_reth_2_mr_table;
        hls::stream<mrEntry> mr_table_2_rx_rsp_parse_reth;
        hls::stream<bool> rx_rsp_check_2_rx_rsp_drop;
        hls::stream<fwdPolicy> rx_rsp_check_2_rx_rsp_length;
        hls::stream<Word> rx_rsp_drop_2_rx_rsp_payload_split;
        hls::stream<ap_uint<16> > rx_rsp_length_2_rx_rsp_fsm_len;
        hls::stream<ExHeader<DATA_WIDTH> > rx_rsp_length_2_rx_rsp_fsm_hdr;
        hls::stream<pkgSplit> rx_rsp_fsm_2_rx_rsp_payload_split;
        hls::stream<pkgShift> rx_rsp_fsm_2_rx_rsp_payload_merge;
        hls::stream<Word> rx_rsp_payload_split_2_rx_shift_reth, rx_rsp_payload_split_2_rx_shift_reth_imm, rx_rsp_payload_split_2_rx_rsp_payload_merge, rx_shift_reth_2_rx_rsp_payload_merge, rx_shift_reth_imm_2_rx_rsp_payload_merge, m_axis_mem_write_data;

        std::map<uint16_t, mrEntry> regions;
        std::vector<uint16_t> lookups;
        std::vector<RxPkt> dataPkts;   // in arrival order
        size_t fsmIdx;
        std::deque<std::pair<size_t, ibhMeta> > accepted;
        std::vector<std::string> errors;

        RxPathBench() : reg(0), fsmIdx(0) {}

        void err(const std::string& tag, const std::string& f, uint64_t got, uint64_t exp)
        {
            if (got != exp) errors.push_back(tag + " " + f + " " + hex(got) + " != " + hex(exp));
        }

        void mrTable()
        {
            while (!rx_rsp_parse_reth_2_mr_table.empty()) {
                const uint16_t q = rx_rsp_parse_reth_2_mr_table.read();
                lookups.push_back(q);
                std::map<uint16_t, mrEntry>::const_iterator it = regions.find(q);
                mr_table_2_rx_rsp_parse_reth.write(it != regions.end() ? it->second : mrEntry());
            }
        }

        // rx_rsp_check: one ibhMeta, rxUdpInfo and exhMeta per data packet, then the drop flag and the policy
        void ibhFsm()
        {
            if (rx_parse_bth_2_rx_rsp_check.empty() || rx_route_meta_2_rx_rsp_check.empty() || rx_rsp_parse_reth_2_rx_rsp_check.empty()) return;
            const ibhMeta m = rx_parse_bth_2_rx_rsp_check.read();
            const rxUdpInfo u = rx_route_meta_2_rx_rsp_check.read();
            const exhMeta e = rx_rsp_parse_reth_2_rx_rsp_check.read();
            if (fsmIdx >= dataPkts.size()) { errors.push_back("rx_rsp_check: more data packets than sent"); return; }
            const RxPkt& p = dataPkts[fsmIdx];
            const std::string tag = "rx_rsp_check data packet " + std::to_string(fsmIdx);
            err(tag, "ibhMeta.op_code", m.op_code, p.op);
            err(tag, "ibhMeta.dest_qp", m.dest_qp, p.dqp);
            err(tag, "ibhMeta.psn", m.psn, p.psn);
            err(tag, "ibhMeta.partition_key", m.partition_key, p.pkey);
            err(tag, "ibhMeta.padCnt", m.padCnt, p.pad);
            err(tag, "ibhMeta.ts", m.ts, p.ts);
            err(tag, "ibhMeta.ar", m.ar, p.a);
            err(tag, "ibhMeta.rtx", m.rtx, p.rtx);
            err(tag, "rxUdpInfo.length", u.length, udpLength(p));
            err(tag, "rxUdpInfo.entropy", u.entropy, p.port);
            err(tag, "rxUdpInfo.ecn", u.ecn, (p.tos & 3) == 3);
            err(tag, "rxUdpInfo.dscp", u.dscp, p.tos >> 2);
            bool keyOk; uint32_t room;
            expectedMr(regions, p, keyOk, room);
            err(tag, "exhMeta.rqmsn", e.rqmsn, p.rqmsn);
            err(tag, "exhMeta.txTimestamp", e.txTimestamp, p.ts ? p.txts : 0);
            err(tag, "exhMeta.dmaLen", e.dmaLen, p.dmalen);
            err(tag, "exhMeta.keyOk", e.keyOk, keyOk);
            err(tag, "exhMeta.room", e.room, room);
            rx_rsp_check_2_rx_rsp_drop.write(p.policy != 0);
            rx_rsp_check_2_rx_rsp_length.write(fwdPolicy(p.policy == 1, p.policy == 2));
            if (p.policy == 0) accepted.push_back(std::make_pair(fsmIdx, m));
            ++fsmIdx;
        }

        // rx_rsp_fsm: length and ExHeader of every accepted packet, payload length as rx_rsp_fsm computes it
        void exhFsm()
        {
            if (accepted.empty() || rx_rsp_length_2_rx_rsp_fsm_len.empty() || rx_rsp_length_2_rx_rsp_fsm_hdr.empty()) return;
            const size_t idx = accepted.front().first;
            const ibhMeta m = accepted.front().second;
            accepted.pop_front();
            const ap_uint<16> len = rx_rsp_length_2_rx_rsp_fsm_len.read();
            ExHeader<DATA_WIDTH> h = rx_rsp_length_2_rx_rsp_fsm_hdr.read();
            const RxPkt& p = dataPkts[idx];
            const std::string tag = "rx_rsp_fsm data packet " + std::to_string(idx);
            RdmaExHeader<DATA_WIDTH> reth = h.getRdmaHeader();
            err(tag, "length", len, udpLength(p));
            err(tag, "RETH.va", reth.getVirtualAddress(), p.va);
            err(tag, "RETH.r_key", reth.getRemoteKey(), p.rkey);
            err(tag, "RETH.dmalen", reth.getLength(), p.dmalen);
            err(tag, "mrc.hasMeth", h.mrc.hasMeth, 1);
            err(tag, "mrc.rqmsn", h.mrc.rqmsn, p.rqmsn);
            err(tag, "mrc.msn", h.mrc.msn, p.msn);
            err(tag, "mrc.hasTseth", h.mrc.hasTseth, p.ts);
            err(tag, "mrc.txTimestamp", h.mrc.txTimestamp, p.ts ? p.txts : 0);
            err(tag, "mrc.tsr", h.mrc.tsr, p.ts ? p.tsr : 0);
            err(tag, "mrc.hasImmDt", h.mrc.hasImmDt, p.isImm());
            err(tag, "mrc.immDt", h.mrc.immDt, p.isImm() ? p.imm : 0);
            const ap_uint<32> payLen = (ap_uint<32>) len - (8 + 12 + h.mrc.length() + 16 + 4) - m.padCnt;
            err(tag, "payload length", payLen, p.payload.size());
            rx_rsp_fsm_2_rx_rsp_payload_split.write(pkgSplit(m.op_code, payLen == 0));
            if (payLen != 0) rx_rsp_fsm_2_rx_rsp_payload_merge.write(pkgShift(checkIfImmDt(m.op_code) ? SHIFT_RETH_IMM : SHIFT_RETH, m.dest_qp, m.padCnt));
        }

        void tick()
        {
            rx_parse_bth<DATA_WIDTH, ID>(
#ifdef DBG_IBV
                m_axis_dbg_0,
#endif
                s_axis_rx_data, rx_parse_bth_2_rx_rsp_check, rx_parse_bth_2_rx_rsp_parse_meth, rx_parse_bth_2_rx_rsp_parse_probe, rx_parse_bth_2_rx_req_parse, rx_parse_bth_2_rx_route_data, rx_parse_bth_2_rx_route_meta, rx_parse_bth_2_rx_shift_bth, reg);
#ifdef DBG_IBV
            while (!m_axis_dbg_0.empty()) m_axis_dbg_0.read();
#endif
            rshiftWordByOffset<Word, DATA_WIDTH, 11, ((BTH_SIZE % DATA_WIDTH) / 8), ID>(rx_parse_bth_2_rx_shift_bth, rx_shift_bth_2_rx_route_data);
            rx_route_data<DATA_WIDTH, ID>(rx_shift_bth_2_rx_route_data, rx_parse_bth_2_rx_route_data, rx_route_data_2_rx_rsp_parse_meth, rx_route_data_2_rx_rsp_parse_probe, rx_route_data_2_rx_req_parse);
            rx_route_meta<ID>(s_axis_rx_meta, rx_parse_bth_2_rx_route_meta, rx_route_meta_2_rx_rsp_length, rx_route_meta_2_rx_rsp_check, rx_route_meta_2_rx_rsp_parse_probe, rx_route_meta_2_rx_req_parse);
            rx_req_parse<DATA_WIDTH, ID>(rx_route_data_2_rx_req_parse, rx_parse_bth_2_rx_req_parse, rx_route_meta_2_rx_req_parse, rx_req_parse_2_rx_req_dispatch);
            rx_rsp_parse_probe<DATA_WIDTH, ID>(rx_route_data_2_rx_rsp_parse_probe, rx_parse_bth_2_rx_rsp_parse_probe, rx_route_meta_2_rx_rsp_parse_probe, rx_rsp_parse_probe_2_rx_rsp_check);
            rx_rsp_parse_meth<DATA_WIDTH, ID>(rx_route_data_2_rx_rsp_parse_meth, rx_parse_bth_2_rx_rsp_parse_meth, rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta, rx_rsp_parse_meth_2_rx_rsp_parse_reth_data);
            rx_rsp_parse_reth<DATA_WIDTH, ID>(rx_rsp_parse_meth_2_rx_rsp_parse_reth_data, rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta, rx_rsp_parse_reth_2_rx_rsp_check, rx_rsp_parse_reth_2_rx_rsp_length, rx_rsp_parse_reth_2_rx_rsp_drop, rx_rsp_parse_reth_2_mr_table, mr_table_2_rx_rsp_parse_reth);
            mrTable();
            ibhFsm();
            rx_rsp_drop<DATA_WIDTH, ID>(rx_rsp_parse_reth_2_rx_rsp_drop, rx_rsp_check_2_rx_rsp_drop, rx_rsp_drop_2_rx_rsp_payload_split);
            rx_rsp_length<DATA_WIDTH, ID>(rx_route_meta_2_rx_rsp_length, rx_rsp_parse_reth_2_rx_rsp_length, rx_rsp_check_2_rx_rsp_length, rx_rsp_length_2_rx_rsp_fsm_len, rx_rsp_length_2_rx_rsp_fsm_hdr);
            exhFsm();
            rx_rsp_payload_split<DATA_WIDTH, ID>(rx_rsp_fsm_2_rx_rsp_payload_split, rx_rsp_drop_2_rx_rsp_payload_split, rx_rsp_payload_split_2_rx_shift_reth, rx_rsp_payload_split_2_rx_shift_reth_imm, rx_rsp_payload_split_2_rx_rsp_payload_merge);
            rshiftWordByOffset<Word, DATA_WIDTH, 12, ((RETH_SIZE % DATA_WIDTH) / 8), ID>(rx_rsp_payload_split_2_rx_shift_reth, rx_shift_reth_2_rx_rsp_payload_merge);
            rshiftWordByOffset<Word, DATA_WIDTH, 14, (((RETH_SIZE + IMMDT_SIZE) % DATA_WIDTH) / 8), ID>(rx_rsp_payload_split_2_rx_shift_reth_imm, rx_shift_reth_imm_2_rx_rsp_payload_merge);
            rx_rsp_payload_merge<DATA_WIDTH, ID>(rx_rsp_fsm_2_rx_rsp_payload_merge, rx_shift_reth_2_rx_rsp_payload_merge, rx_shift_reth_imm_2_rx_rsp_payload_merge, rx_rsp_payload_split_2_rx_rsp_payload_merge, m_axis_mem_write_data);
        }

        // name and size of every stream between the modules: all must be empty when the traffic is over
        std::vector<std::pair<std::string, size_t> > leftovers()
        {
            std::vector<std::pair<std::string, size_t> > v;
            v.push_back(std::make_pair("rx data", s_axis_rx_data.size()));
            v.push_back(std::make_pair("rx meta", s_axis_rx_meta.size()));
            v.push_back(std::make_pair("rx_parse_bth_2_rx_rsp_check", rx_parse_bth_2_rx_rsp_check.size()));
            v.push_back(std::make_pair("rx_parse_bth_2_rx_rsp_parse_meth", rx_parse_bth_2_rx_rsp_parse_meth.size()));
            v.push_back(std::make_pair("rx_parse_bth_2_rx_rsp_parse_probe", rx_parse_bth_2_rx_rsp_parse_probe.size()));
            v.push_back(std::make_pair("rx_parse_bth_2_rx_req_parse", rx_parse_bth_2_rx_req_parse.size()));
            v.push_back(std::make_pair("rx_parse_bth_2_rx_route_data", rx_parse_bth_2_rx_route_data.size()));
            v.push_back(std::make_pair("rx_parse_bth_2_rx_route_meta", rx_parse_bth_2_rx_route_meta.size()));
            v.push_back(std::make_pair("rx_parse_bth_2_rx_shift_bth", rx_parse_bth_2_rx_shift_bth.size()));
            v.push_back(std::make_pair("rx_shift_bth_2_rx_route_data", rx_shift_bth_2_rx_route_data.size()));
            v.push_back(std::make_pair("rx_route_data_2_rx_rsp_parse_meth", rx_route_data_2_rx_rsp_parse_meth.size()));
            v.push_back(std::make_pair("rx_route_data_2_rx_rsp_parse_probe", rx_route_data_2_rx_rsp_parse_probe.size()));
            v.push_back(std::make_pair("rx_route_data_2_rx_req_parse", rx_route_data_2_rx_req_parse.size()));
            v.push_back(std::make_pair("rx_route_meta_2_rx_rsp_length", rx_route_meta_2_rx_rsp_length.size()));
            v.push_back(std::make_pair("rx_route_meta_2_rx_rsp_parse_probe", rx_route_meta_2_rx_rsp_parse_probe.size()));
            v.push_back(std::make_pair("rx_route_meta_2_rx_req_parse", rx_route_meta_2_rx_req_parse.size()));
            v.push_back(std::make_pair("rx_route_meta_2_rx_rsp_check", rx_route_meta_2_rx_rsp_check.size()));
            v.push_back(std::make_pair("rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta", rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.size()));
            v.push_back(std::make_pair("rx_rsp_parse_meth_2_rx_rsp_parse_reth_data", rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.size()));
            v.push_back(std::make_pair("rx_rsp_parse_reth_2_rx_rsp_check", rx_rsp_parse_reth_2_rx_rsp_check.size()));
            v.push_back(std::make_pair("rx_rsp_parse_reth_2_rx_rsp_length", rx_rsp_parse_reth_2_rx_rsp_length.size()));
            v.push_back(std::make_pair("rx_rsp_parse_reth_2_rx_rsp_drop", rx_rsp_parse_reth_2_rx_rsp_drop.size()));
            v.push_back(std::make_pair("mr_table_2_rx_rsp_parse_reth", mr_table_2_rx_rsp_parse_reth.size()));
            v.push_back(std::make_pair("rx_rsp_check_2_rx_rsp_drop", rx_rsp_check_2_rx_rsp_drop.size()));
            v.push_back(std::make_pair("rx_rsp_check_2_rx_rsp_length", rx_rsp_check_2_rx_rsp_length.size()));
            v.push_back(std::make_pair("rx_rsp_drop_2_rx_rsp_payload_split", rx_rsp_drop_2_rx_rsp_payload_split.size()));
            v.push_back(std::make_pair("rx_rsp_length_2_rx_rsp_fsm_len", rx_rsp_length_2_rx_rsp_fsm_len.size()));
            v.push_back(std::make_pair("rx_rsp_length_2_rx_rsp_fsm_hdr", rx_rsp_length_2_rx_rsp_fsm_hdr.size()));
            v.push_back(std::make_pair("rx_rsp_fsm_2_rx_rsp_payload_split", rx_rsp_fsm_2_rx_rsp_payload_split.size()));
            v.push_back(std::make_pair("rx_rsp_fsm_2_rx_rsp_payload_merge", rx_rsp_fsm_2_rx_rsp_payload_merge.size()));
            v.push_back(std::make_pair("rx_rsp_payload_split_2_rx_shift_reth", rx_rsp_payload_split_2_rx_shift_reth.size()));
            v.push_back(std::make_pair("rx_rsp_payload_split_2_rx_shift_reth_imm", rx_rsp_payload_split_2_rx_shift_reth_imm.size()));
            v.push_back(std::make_pair("rx_rsp_payload_split_2_rx_rsp_payload_merge", rx_rsp_payload_split_2_rx_rsp_payload_merge.size()));
            v.push_back(std::make_pair("rx_shift_reth_2_rx_rsp_payload_merge", rx_shift_reth_2_rx_rsp_payload_merge.size()));
            v.push_back(std::make_pair("rx_shift_reth_imm_2_rx_rsp_payload_merge", rx_shift_reth_imm_2_rx_rsp_payload_merge.size()));
            return v;
        }
    };

    // data packets of every edge size (TSETH on / off, ImmDt on / off, pad 0..3, accept / drop / duplicate, many QPs and
    // regions) with control packets of every opcode between them, including a body-less one, a truncated one and one
    // longer than the control buffer
    std::vector<RxPkt> rxPathPackets(std::map<uint16_t, mrEntry>& regions)
    {
        std::vector<RxPkt> v;
        static const int policies[] = {0, 0, 1, 0, 2, 0, 0};
        size_t idx = 1000, nData = 0, nCtrl = 0;
        for (size_t s = 0; s < edgeSizeCount; ++s)
            for (size_t k = 0; k < 2; ++k) {
                const bool imm = (s + k) % 2;
                const mrcOpCode op = imm ? (k ? MRC_RDMA_WRITE_LAST_IMM : MRC_RDMA_WRITE_ONLY_IMM) : reqOps[(s + k) % 4];
                RxPkt p = makeReq(idx, op, edgeSizes[s], (s / 2 + k) % 2);
                p.policy = policies[nData % 7];
                const uint16_t qpn = p.dqp & 0xFFFF;
                if (idx % 5 == 1)      regions[qpn] = region(p.rkey, p.va - 0x40, 0x100000);
                else if (idx % 5 == 3) regions[qpn] = region(p.rkey + 1, p.va, 0x100000);
                v.push_back(p);
                ++idx; ++nData;
                if (nData % 2 == 0) {
                    const mrcOpCode cop = ctrlOps[nCtrl % 6];
                    size_t hdr = ctrlHdrBytes(cop);
                    if (nCtrl == 3)  hdr = 0;    // probe, BTH only
                    if (nCtrl == 9)  hdr = 15;   // probe, one byte short
                    if (nCtrl == 21) hdr = 100;  // probe, longer than one word
                    if (nCtrl == 7)  hdr = 0;    // BTH only
                    if (nCtrl == 11) hdr = 10;   // truncated
                    if (nCtrl == 15) hdr = 200;  // longer than the 36-byte buffer
                    v.push_back(makeCtrl(idx++, cop, hdr));
                    ++nCtrl;
                }
            }
        return v;
    }

    // one probeEvent per probe, in order
    void checkProbes(Result& r, hls::stream<probeEvent>& out, const std::vector<RxPkt>& probes)
    {
        r.expect("probe events", out.size(), probes.size());
        for (size_t i = 0; i < probes.size() && !out.empty(); ++i) {
            const RxPkt& p = probes[i];
            const std::string tag = "probe " + std::to_string(i);
            const probeEvent e = out.read();
            r.expect(tag + " qpn", e.qpn, p.dqp);
            r.expect(tag + " probe_id", e.probeId, (p.payload[4] << 8) | p.payload[5]);
            r.expect(tag + " entropy", e.entropy, p.port);
            r.expect(tag + " tx_timestamp", e.txTimestamp, (p.payload[15] & 0xF) == MRC_FTYPE_TS ? (p.payload[12] << 8) | p.payload[13] : 0);
        }
    }

    // skew 0: everything queued, 1: data queued, UDP metas one every 11 calls after 150 calls,
    // 2: UDP metas queued, data words with random idle calls
    template <int ID>
    bool rxPathCase(const std::string& name, int skew)
    {
        Result r(name);
        RxPathBench<ID> tb;
        tb.reg = 0;
        Rng rng(4242);
        const std::vector<RxPkt> pkts = rxPathPackets(tb.regions);
        std::vector<Word> words;
        std::vector<ipUdpMeta> metas;
        std::vector<RxPkt> ctrlPkts, probePkts;
        std::vector<std::vector<uint8_t> > expMem;
        for (size_t i = 0; i < pkts.size(); ++i) {
            const RxPkt& p = pkts[i];
            const std::vector<Word> w = toWords<DATA_WIDTH>(fullPacket(p));
            words.insert(words.end(), w.begin(), w.end());
            metas.push_back(ipUdpMeta(p.addr, p.port, RDMA_DEFAULT_PORT, udpLength(p), p.tos));
            if (p.route() == ROUTE_PROBE) {
                if (p.payload.size() >= 16) probePkts.push_back(p); // the short ones are dropped
            }
            else if (p.isCtrl()) ctrlPkts.push_back(p);
            else {
                tb.dataPkts.push_back(p);
                if (p.policy == 0 && !p.payload.empty()) expMem.push_back(p.payload);
            }
        }
        size_t m = 0, w = 0;
        if (skew != 1) for (; m < metas.size(); ++m) tb.s_axis_rx_meta.write(metas[m]);
        if (skew != 2) for (; w < words.size(); ++w) tb.s_axis_rx_data.write(words[w]);
        const size_t maxCalls = 30 * words.size() + 20 * pkts.size() + 2000;
        for (size_t c = 0; c < maxCalls; ++c) {
            if (skew == 1 && m < metas.size() && c >= 150 && c % 11 == 0) tb.s_axis_rx_meta.write(metas[m++]);
            if (skew == 2 && w < words.size() && rng.next(3)) tb.s_axis_rx_data.write(words[w++]);
            tb.tick();
        }

        for (size_t i = 0; i < tb.errors.size() && i < 40; ++i) r.fail(tb.errors[i]);
        if (tb.errors.size() > 40) r.fail(std::to_string(tb.errors.size() - 40) + " more metadata errors");
        r.expect("data packets seen by rx_rsp_check", tb.fsmIdx, tb.dataPkts.size());
        r.expect("accepted packets not seen by rx_rsp_fsm", tb.accepted.size(), 0);

        // probe path
        checkProbes(r, tb.rx_rsp_parse_probe_2_rx_rsp_check, probePkts);

        // control path
        for (size_t i = 0; i < ctrlPkts.size(); ++i) {
            if (tb.rx_req_parse_2_rx_req_dispatch.empty()) { r.fail("control meta " + std::to_string(i) + " missing"); break; }
            checkCtrlMeta(r, "control packet " + std::to_string(i) + " (op " + hex(ctrlPkts[i].op) + ", " + std::to_string(ctrlPkts[i].payload.size()) + " B)",
                          tb.rx_req_parse_2_rx_req_dispatch.read(), ctrlPkts[i], udpLength(ctrlPkts[i]), true);
        }
        if (!tb.rx_req_parse_2_rx_req_dispatch.empty()) r.fail("more control metas than control packets");

        // one region lookup per data packet, in order
        std::vector<uint16_t> expLookups;
        for (size_t i = 0; i < tb.dataPkts.size(); ++i) expLookups.push_back(tb.dataPkts[i].dqp & 0xFFFF);
        if (tb.lookups != expLookups) r.fail("memory region lookups: " + std::to_string(tb.lookups.size()) + ", expected " + std::to_string(expLookups.size()) + " in packet order");

        // memory: the payload of every accepted non-empty write, byte exact, pad removed
        bool openTail = false;
        const std::vector<std::vector<Word> > outPkts = splitPackets(drainWords(tb.m_axis_mem_write_data), openTail);
        if (openTail) r.fail("m_axis_mem_write_data ends without last");
        r.expect("memory writes", outPkts.size(), expMem.size());
        for (size_t i = 0; i < std::min(outPkts.size(), expMem.size()); ++i)
            checkPayloadPacket(r, "memory write " + std::to_string(i) + " (" + std::to_string(expMem[i].size()) + " B)", outPkts[i], expMem[i]);

        r.expect("regIbvCountRx", tb.reg, pkts.size());
        const std::vector<std::pair<std::string, size_t> > left = tb.leftovers();
        for (size_t i = 0; i < left.size(); ++i)
            if (left[i].second) r.fail("stream " + left[i].first + " not empty at the end: " + std::to_string(left[i].second));
        return r.ok;
    }
} // namespace

int runRxFrontendExtTest()
{
    int failures = 0;

    // rx_parse_bth
    failures += !ibhCase("BTH EXT 01 mixed kinds, QPs and PadCnt back to back", 0);
    failures += !ibhCase("BTH EXT 02 mixed packets, idle calls between words", 2);

    // rx_route_data / rx_route_meta
    failures += !splitCtrlCase("ROUTE DATA EXT 01 60 packets back to back, flags queued", 0, 11);
    failures += !splitCtrlCase("ROUTE DATA EXT 02 words first, flags late", 1, 12);
    failures += !splitCtrlCase("ROUTE DATA EXT 03 flags first, words late", 2, 13);
    failures += !splitUdpCase("ROUTE META EXT 01 metas first, flags late", 0, 21);
    failures += !splitUdpCase("ROUTE META EXT 02 flags first, metas late", 1, 22);
    failures += !splitUdpCase("ROUTE META EXT 03 random arrival", 2, 23);

    // rx_req_parse
    failures += !procCtrlLengthCase();
    failures += !procCtrlShapesCase();
    failures += !procCtrlSkewCase();

    // rx_rsp_parse_meth
    failures += !stripCase("METH EXT 01 edge sizes, METH / TSETH / passthrough back to back", 0);
    failures += !stripCase("METH EXT 02 words first, metas late", 1);
    failures += !stripCase("METH EXT 03 metas first, words with gaps", 2);

    // rx_rsp_parse_reth
    failures += !exhCase("RETH EXT 01 edge sizes, regions, non-requests back to back", 0, 0);
    failures += !exhCase("RETH EXT 02 memory region 12 calls late", 12, 0);
    failures += !exhCase("RETH EXT 03 words first, metas late", 3, 1);
    failures += !exhCase("RETH EXT 04 metas first, words with gaps", 1, 2);
    failures += exhNarrowCases();

    // rx_rsp_drop / rx_rsp_length
    failures += !dropCase("DROP EXT 01 200 packets, flags queued", 0, 31);
    failures += !dropCase("DROP EXT 02 words first, flags late", 1, 32);
    failures += !dropCase("DROP EXT 03 random arrival", 2, 33);
    failures += !udpHandlerCase("LENGTH EXT 01 300 policies, ipUdpMeta early", 41, 0);
    failures += !udpHandlerCase("LENGTH EXT 02 300 policies, ExHeader early", 42, 1);
    failures += !udpHandlerCase("LENGTH EXT 03 300 policies, fwdPolicy early", 43, 2);

    // rx_rsp_payload_split / rx_rsp_payload_merge
    failures += !exhPayloadCase("PAYLOAD SPLIT EXT 01 zero-length writes between packets", 0, 51);
    failures += !exhPayloadCase("PAYLOAD SPLIT EXT 02 words first, pkgSplit late", 1, 52);
    failures += !exhPayloadCase("PAYLOAD SPLIT EXT 03 random arrival", 2, 53);
    failures += !mergePadCase();

    // chains
    failures += !payloadChainCase("CHAIN PAYLOAD 01 edge sizes, ImmDt, pad, zero-length", 0);
    failures += !payloadChainCase("CHAIN PAYLOAD 02 pkgShift late", 1);
    failures += !payloadChainCase("CHAIN PAYLOAD 03 words with gaps", 2);
    failures += !rxPathCase<EXT_ID_E2E_A>("RX PATH 01 everything queued", 0);
    failures += !rxPathCase<EXT_ID_E2E_B>("RX PATH 02 UDP metas late", 1);
    failures += !rxPathCase<EXT_ID_E2E_C>("RX PATH 03 data with idle calls", 2);

    std::cout << "\nrx front end ext: " << failures << " failed case(s)" << std::endl;
    return failures;
}
