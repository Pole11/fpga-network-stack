// Loopback of two MRC endpoints: instance 0 (requestor) and instance 1 (responder) of mrc_transport_protocol, connected by a
// simulated switch. Unlike the other integration tests, the requestor packets are built by the TX path and checked on the wire.
//
// Node 0 writes buffers into node 1:
//   1. a 3-packet WRITE (FIRST, MIDDLE, LAST)
//   2. a single-packet WRITE with immediate (ONLY_IMM)
//   3. a 2-packet WRITE with immediate (FIRST, LAST_IMM)
//   4. a zero-length WRITE with immediate
// Work requests are posted as Coyote's dreq_rdma_parser_wr posts them: one txMeta per packet, laddr and raddr advanced per
// packet, the 5-bit RC opcode, and on a FIRST the length of the whole work request in txMeta.imm.
//
// Each scenario passes when the memory of node 1 holds exactly the bytes of node 0, node 0 gets one completion per work
// request, node 1 gets the ImmDt of each WRITE with immediate in order, and every request packet on the wire carries
// METH + TSETH + RETH (+ ImmDt) with the RETH VA advanced per packet and the DMA length of the whole work request.
// The scenarios with a dropped packet check that the retransmission has the same headers, with BTH.rtx set.
#include <cstdint>
#include <cstring>
#include <map>
#include <vector>
#include <deque>

#include "rocev2_config.hpp"
#include "tests.hpp"
#include "axi_utils.hpp"
#include "mrc_transport_protocol/mrc_transport_protocol.hpp"

using namespace hls;

// RC opcodes as Coyote posts them (mrc_transport_protocol adds the MRC class bits)
enum { RC_WRITE_FIRST = 0x06, RC_WRITE_MIDDLE = 0x07, RC_WRITE_LAST = 0x08, RC_WRITE_LAST_IMM = 0x09,
       RC_WRITE_ONLY = 0x0A, RC_WRITE_ONLY_IMM = 0x0B };

namespace {

int errors = 0;
#define CHECK(cond, msg)                                                                     \
	do {                                                                                     \
		if (!(cond)) { std::cerr << "[FAIL mrc_loopback] " << msg << std::endl; errors++; }      \
	} while (0)

// ------------------------------------------------------------------------------------------------
// One endpoint: the transport plus a byte-addressed memory
// ------------------------------------------------------------------------------------------------
struct Node
{
	stream<ipUdpMeta> rxMeta, txMeta;
	stream<net_axis<DATA_WIDTH> > rxData, txData;
	stream<::txMeta> sq;
	stream<ackMeta> ack;
	stream<immMeta> imm;
	stream<qpStateEvent> qpState;
	stream<memCmd> wrCmd, rdCmd;
	stream<net_axis<DATA_WIDTH> > wrData, rdData;
	stream<qpContext> qpIf;
	stream<ifConnReq> connIf;
	stream<psnPkg> dbg0, dbg1, dbg2;
	ap_uint<32> regDrop, regRetrans, regRx, regTx;

	std::map<uint64_t, uint8_t> mem;
	bool     wrActive = false;
	uint64_t wrAddr = 0;
	int64_t  wrLeft = 0;

	std::vector<ackMeta> acks;
	std::vector<immMeta> imms;

	void memory()
	{
		// writes: one command, then its data words (the last word of the command has last = 1)
		if (!wrActive && !wrCmd.empty())
		{
			memCmd c = wrCmd.read();
			wrAddr   = (uint64_t) c.addr;
			wrLeft   = (int64_t)(uint64_t) c.len;
			wrActive = true;
		}
		if (wrActive && !wrData.empty())
		{
			net_axis<DATA_WIDTH> w = wrData.read();
			for (int i = 0; i < DATA_WIDTH / 8; i++)
				if (w.keep[i])
				{
					mem[wrAddr++] = (uint8_t) w.data(8 * i + 7, 8 * i);
					wrLeft--;
				}
			if (w.last)
			{
				CHECK(wrLeft == 0, "memory write: data length does not match the command (" << wrLeft << " left)");
				wrActive = false;
			}
		}
		// reads: served at once
		if (!rdCmd.empty())
		{
			memCmd c = rdCmd.read();
			uint64_t a = (uint64_t) c.addr;
			uint32_t len = (uint32_t) c.len;
			uint32_t done = 0;
			while (done < len)
			{
				net_axis<DATA_WIDTH> w;
				w.data = 0;
				w.keep = 0;
				for (int i = 0; i < DATA_WIDTH / 8 && done < len; i++, done++)
				{
					w.data(8 * i + 7, 8 * i) = mem.count(a + done) ? mem[a + done] : 0;
					w.keep[i] = 1;
				}
				w.last = (done == len);
				rdData.write(w);
			}
		}
		while (!ack.empty()) acks.push_back(ack.read());
		while (!imm.empty()) imms.push_back(imm.read());
		while (!qpState.empty()) qpState.read();
		while (!dbg0.empty()) dbg0.read();
		while (!dbg1.empty()) dbg1.read();
		while (!dbg2.empty()) dbg2.read();
	}
};

template <int ID>
void run(Node& n)
{
	mrc_transport_protocol<DATA_WIDTH, ID>(n.rxMeta, n.rxData, n.txMeta, n.txData, n.sq, n.ack, n.imm, n.qpState,
	                                       n.wrCmd, n.rdCmd, n.wrData, n.rdData, n.qpIf, n.connIf,
	                                       n.dbg0, n.dbg1, n.dbg2, n.regDrop, n.regRetrans, n.regRx, n.regTx);
}

// ------------------------------------------------------------------------------------------------
// Switch: forwards each packet to the node that owns its destination address, adds the UDP header
// length (the UDP module does that in hardware) and records the request packets it sees
// ------------------------------------------------------------------------------------------------
struct WirePkt
{
	int src;
	ipUdpMeta meta;
	std::vector<net_axis<DATA_WIDTH> > words;
};

struct Switch
{
	ap_uint<128> addr[2];
	int      dropNth = 0;  // drop the dropNth request packet of node 0 (1 = the first), once. 0: drop nothing
	int      reqSeen = 0;
	bool     active[2] = {false, false};
	WirePkt  cur[2];
	std::vector<WirePkt> log;

	void step(Node* nodes)
	{
		for (int s = 0; s < 2; s++)
		{
			Node& src = nodes[s];
			if (!active[s] && !src.txMeta.empty())
			{
				cur[s] = WirePkt();
				cur[s].src = s;
				cur[s].meta = src.txMeta.read();
				active[s] = true;
			}
			if (active[s] && !src.txData.empty())
			{
				net_axis<DATA_WIDTH> w = src.txData.read();
				cur[s].words.push_back(w);
				if (w.last)
				{
					int d = (cur[s].meta.their_address == addr[0]) ? 0 : 1;
					log.push_back(cur[s]);
					active[s] = false;
					if (s == 0 && checkIfMrcRequest((mrcOpCode)(uint8_t) cur[s].words[0].data(7, 0)) && ++reqSeen == dropNth)
					{
						std::cout << "[SWITCH] dropping request packet " << reqSeen << std::endl;
						continue;
					}
					ipUdpMeta m = cur[s].meta;
					m.length += 8;
					nodes[d].rxMeta.write(m);
					for (auto& x : cur[s].words)
						nodes[d].rxData.write(x);
				}
			}
		}
	}
};

// byte b of a packet (b = 0 is the first BTH byte)
static uint8_t pktByte(const WirePkt& p, unsigned b)
{
	const unsigned wb = DATA_WIDTH / 8;
	return (uint8_t) p.words[b / wb].data(8 * (b % wb) + 7, 8 * (b % wb));
}
static uint32_t pktBE(const WirePkt& p, unsigned b, int n)
{
	uint32_t v = 0;
	for (int i = 0; i < n; i++) v = (v << 8) | pktByte(p, b + i);
	return v;
}
static unsigned pktBytes(const WirePkt& p)
{
	unsigned n = 0;
	for (auto& w : p.words)
		for (int i = 0; i < DATA_WIDTH / 8; i++)
			n += w.keep[i];
	return n;
}

// one scenario: QPs set up again (new PSNs), the work requests posted, dropNth-th request packet of node 0 dropped (0: none)
// dynMpr: Dynamic MPR turned on in both nodes, the SACKs carry MRC_MPR / 128 instead of 0 (7.5.4)
int runLoopbackScenario(Node* nodes, int dropNth, ap_uint<24> psn0, ap_uint<24> psn1, bool dynMpr)
{
	errors = 0;
	Switch sw;
	sw.addr[0] = 0x0A000001;
	sw.addr[1] = 0x0A000002;
	sw.dropNth = dropNth;
	const int cycles = dropNth ? 400000 : 20000;
	for (int i = 0; i < 2; i++) { nodes[i].mem.clear(); nodes[i].acks.clear(); nodes[i].imms.clear(); }

	const ap_uint<24> qp0 = 200, qp1 = 201;     // local QP numbers, not used by the other tests
	const ap_uint<32> rkey = 0xA5A5;

	// full setup: qpContext(state, qpn, remote_psn, local_psn, r_key, va): remote_psn = first PSN we send, local_psn = first PSN we expect
	nodes[0].qpIf.write(qpContext(READY_SEND, qp0, psn0, psn1, rkey, 0));
	nodes[1].qpIf.write(qpContext(READY_SEND, qp1, psn1, psn0, rkey, 0));
	nodes[0].connIf.write(ifConnReq(qp0, qp1, sw.addr[1], RDMA_DEFAULT_PORT));
	nodes[1].connIf.write(ifConnReq(qp1, qp0, sw.addr[0], RDMA_DEFAULT_PORT));

	auto runAll = [&](int cycles) {
		for (int c = 0; c < cycles; c++)
		{
			run<0>(nodes[0]);
			run<1>(nodes[1]);
			sw.step(nodes);
			nodes[0].memory();
			nodes[1].memory();
		}
	};
	runAll(50);
	// receive WQEs for the Writes with Immediate (6.3.3): r_key carries how many are posted
	nodes[1].qpIf.write(qpContext(READY_SEND, qp1, 0, 0, 8, 0xCAFEBEEF));
	if (dynMpr)
	{
		nodes[0].qpIf.write(qpContext(READY_SEND, qp0, 0, 0, 1, QP_CMD_SET_DYNAMIC_MPR));
		nodes[1].qpIf.write(qpContext(READY_SEND, qp1, 0, 0, 1, QP_CMD_SET_DYNAMIC_MPR));
	}
	runAll(50);

	// source data in node 0
	const uint64_t SRC = 0x10000, DST = 0x80000;
	for (uint64_t i = 0; i < 64 * 1024; i++)
		nodes[0].mem[SRC + i] = (uint8_t)((i * 7 + 3) ^ (i >> 8));

	// one work request, split as Coyote does
	struct Wr { uint64_t laddr, raddr; uint32_t len; bool imm; uint32_t immDt; };
	auto post = [&](const Wr& wr) {
		uint32_t left = wr.len, off = 0;
		bool first = true;
		do
		{
			bool last = left <= PMTU;
			uint32_t plen = last ? left : PMTU;
			int op = first ? (last ? (wr.imm ? RC_WRITE_ONLY_IMM : RC_WRITE_ONLY) : RC_WRITE_FIRST)
			               : (last ? (wr.imm ? RC_WRITE_LAST_IMM : RC_WRITE_LAST) : RC_WRITE_MIDDLE);
			// imm: ImmDt on the packet that carries it, the whole work request length on a FIRST
			uint32_t imm = (op == RC_WRITE_FIRST) ? wr.len : wr.immDt;
			nodes[0].sq.write(::txMeta((mrcOpCode) op, qp0, 0, last, 0, wr.laddr + off, wr.raddr + off, plen, imm));
			left -= plen;
			off  += plen;
			first = false;
		} while (left > 0);
	};

	std::vector<Wr> wrs = {
		{SRC,          DST,          2 * PMTU + 1000, false, 0},
		{SRC + 0x4000, DST + 0x4000, 300,             true,  0x11223344},
		{SRC + 0x5000, DST + 0x5000, PMTU + 64,       true,  0x55667788},
		{SRC,          DST + 0x9000, 0,               true,  0x99AABBCC},
	};
	for (auto& wr : wrs)
		post(wr);

	runAll(cycles);

	// --------------------------------------------------------------------------------------------
	// checks
	// --------------------------------------------------------------------------------------------
	for (auto& wr : wrs)
		for (uint32_t i = 0; i < wr.len; i++)
		{
			uint8_t exp = nodes[0].mem[wr.laddr + i];
			bool have = nodes[1].mem.count(wr.raddr + i);
			if (!have || nodes[1].mem[wr.raddr + i] != exp)
			{
				CHECK(false, "byte " << std::hex << (wr.raddr + i) << " not written correctly" << std::dec);
				break;
			}
		}
	size_t expectBytes = 0;
	for (auto& wr : wrs) expectBytes += wr.len;
	CHECK(nodes[1].mem.size() == expectBytes, "node 1 memory holds " << nodes[1].mem.size() << " bytes, expected " << expectBytes);

	// completions at the requestor: one per work request (lst = 1), none in error
	int cpl = 0;
	for (auto& a : nodes[0].acks) { CHECK(a.err == 0, "completion in error"); cpl += a.lst; }
	CHECK(cpl == (int) wrs.size(), "node 0 got " << cpl << " completions, expected " << wrs.size());

	// WriteIMM completions at the responder, in order
	std::vector<uint32_t> expImm;
	for (auto& wr : wrs) if (wr.imm) expImm.push_back(wr.immDt);
	CHECK(nodes[1].imms.size() == expImm.size(), "node 1 got " << nodes[1].imms.size() << " ImmDt, expected " << expImm.size());
	for (size_t i = 0; i < expImm.size() && i < nodes[1].imms.size(); i++)
		CHECK((uint32_t) nodes[1].imms[i].imm == expImm[i], "ImmDt " << i << " is " << std::hex << nodes[1].imms[i].imm << std::dec);

	// SACKs of node 1: SETH.mpr (byte 17 after the BTH) only with Dynamic MPR
	int sacks = 0;
	for (auto& p : sw.log)
	{
		if (p.src != 1 || pktByte(p, 0) != MRC_SACK) continue;
		sacks++;
		CHECK(pktByte(p, 12 + 17) == (dynMpr ? MRC_MPR / 128 : 0), "SACK.mpr " << (int) pktByte(p, 12 + 17) << " with Dynamic MPR " << dynMpr);
	}
	CHECK(!sw.dropNth || sacks > 0, "no SACK on the wire: SACK.mpr not checked");

	// wire format of the request packets
	int reqPkts = 0, expPkts = 0;
	for (auto& wr : wrs) expPkts += wr.len == 0 ? 1 : (wr.len + PMTU - 1) / PMTU;
	uint16_t lastMsn = 0, lastRqmsn = 0;
	std::map<uint32_t, std::vector<uint8_t> > firstCopy; // psn -> header bytes of the first transmission
	int rtxPkts = 0;
	for (auto& p : sw.log)
	{
		if (p.src != 0) continue;
		uint8_t op = pktByte(p, 0);
		if (!checkIfMrcRequest((mrcOpCode) op)) continue;
		uint32_t psn = pktBE(p, 9, 3);
		bool rtx = (pktByte(p, 8) >> 5) & 1;
		std::vector<uint8_t> hdr;
		for (unsigned b = 12; b < 12 + MRC_REQ_IMM_HDR_SIZE / 8 && b < pktBytes(p); b++)
			if (!(MRC_TX_TSETH && b >= 16 && b < 20)) hdr.push_back(pktByte(p, b)); // all but the TSETH, whose timestamp is new
		if (firstCopy.count(psn))
		{
			CHECK(rtx, "second copy of psn " << psn << " without BTH.rtx");
			CHECK(firstCopy[psn] == hdr, "retransmission of psn " << std::hex << psn << std::dec << " has other headers");
			std::cout << std::hex << "[WIRE] retransmission of psn " << psn << std::dec << std::endl;
			rtxPkts++;
			continue;
		}
		firstCopy[psn] = hdr;
		reqPkts++;
		bool ts   = (pktByte(p, 8) >> 4) & 1; // BTH byte 8: a[7] r r rtx[5] ts[4]
		bool imm  = checkIfImmDt((mrcOpCode) op);
		unsigned h = 12;
		uint16_t rqmsn = pktBE(p, h, 2), msn = pktBE(p, h + 2, 2);
		h += 4;
		CHECK(ts == (bool) MRC_TX_TSETH, "BTH.ts does not match MRC_TX_TSETH");
		if (ts)
		{
			CHECK((pktByte(p, h + 3) & 0xF) == MRC_FTYPE_TS, "TSETH ftype");
			h += 4;
		}
		uint64_t va = ((uint64_t) pktBE(p, h, 4) << 32) | pktBE(p, h + 4, 4);
		uint32_t key = pktBE(p, h + 8, 4), dmaLen = pktBE(p, h + 12, 4);
		h += 16;
		uint32_t immDt = 0;
		if (imm) { immDt = pktBE(p, h, 4); h += 4; }
		unsigned payload = pktBytes(p) - h;
		CHECK(p.meta.length == pktBytes(p) + 4, "UDP length " << p.meta.length << " for " << pktBytes(p) << " bytes");
		CHECK(key == rkey, "r_key");
		// find the work request this packet belongs to
		const Wr* w = nullptr;
		for (auto& wr : wrs) if (va >= wr.raddr && va <= wr.raddr + wr.len && (wr.len || va == wr.raddr)) { w = &wr; break; }
		CHECK(w != nullptr, "VA " << std::hex << va << std::dec << " not in any work request");
		if (w)
		{
			CHECK(dmaLen == w->len, "DMA length " << dmaLen << ", work request is " << w->len);
			CHECK((va - w->raddr) % PMTU == 0, "VA not advanced by PMTU");
			CHECK(payload == std::min<uint64_t>(PMTU, w->raddr + w->len - va), "payload " << payload);
			if (imm) CHECK(immDt == w->immDt, "ImmDt on the wire");
		}
		std::cout << std::hex << "[WIRE] op 0x" << (int) op << " psn " << pktBE(p, 9, 3) << " msn " << msn << " rqmsn " << rqmsn
		          << " va " << va << " dmalen " << std::dec << dmaLen << " payload " << payload << std::endl;
		CHECK(msn >= lastMsn && msn <= lastMsn + 1, "MSN not in sequence");
		CHECK(rqmsn >= lastRqmsn && rqmsn <= lastRqmsn + 1, "RQMSN not in sequence");
		lastMsn = msn;
		lastRqmsn = rqmsn;
	}
	CHECK(reqPkts == expPkts, reqPkts << " request packets on the wire, expected " << expPkts);
	CHECK(!sw.dropNth || rtxPkts > 0, "a packet was dropped but nothing was retransmitted");
	CHECK(lastMsn == wrs.size(), "last MSN " << lastMsn);
	CHECK(lastRqmsn == expImm.size(), "last RQMSN " << lastRqmsn);

	std::cout << "[mrc_loopback] scenario drop " << dropNth << ": " << errors << " errors" << std::endl;
	return errors;
}

} // namespace

int runMrcLoopbackTest()
{
	static Node nodes[2];
	int failures = 0;
	failures += runLoopbackScenario(nodes, 0, 0x100, 0x200, false) != 0;   // no loss
	failures += runLoopbackScenario(nodes, 2, 0x1000, 0x2000, false) != 0; // MIDDLE of the 3-packet WRITE lost
	failures += runLoopbackScenario(nodes, 6, 0x3000, 0x4000, true) != 0; // LAST_IMM lost, Dynamic MPR on
	failures += runLoopbackScenario(nodes, 2, 0x5000, 0x6000, false) != 0; // set up again without it: off
	return failures;
}
