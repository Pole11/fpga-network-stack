/************************************************
Copyright (c) 2019, Systems Group, ETH Zurich.
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice,
this list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the following disclaimer in the documentation
and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its contributors
may be used to endorse or promote products derived from this software
without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
************************************************/
#pragma once

#include "mrc_interface.hpp"

// Types of the streams between the processes of the engine

// rx_parse_bth -> rx_route_data, rx_route_meta: the path of a packet
typedef enum {ROUTE_WRITE, ROUTE_PROBE, ROUTE_REQ} rxRoute; // responder WRITE path, responder PROBE path, requestor

// Kind of payload a memory read is for, and how the RX payload must be shifted
typedef enum {AETH, RETH, RAW, IMMED} pkgType;
typedef enum {SHIFT_RETH, SHIFT_NONE, SHIFT_RETH_IMM} pkgShiftType; // the order is used by rx_rsp_payload_merge

// rx_rsp_check -> rx_rsp_length: what to do with the payload of a packet
struct fwdPolicy
{
	bool isDrop;
	bool ackOnly;
	fwdPolicy()
		:isDrop(false), ackOnly(false) {}
	fwdPolicy(bool drop, bool ack)
		:isDrop(drop), ackOnly(ack) {}
};

// tx_req_wqe -> tx_req_mem_read: memory read for a WRITE or a retransmission
struct memCmdInternal
{
	mrcOpCode op_code;
	ap_uint<16> qpn;
	ap_uint<64> addr;
	ap_uint<32> len;
	ap_uint<1>  host;
    ap_uint<1>  sync;
    ap_uint<6>  offs;
	memCmdInternal() {}
	memCmdInternal(mrcOpCode op, ap_uint<16> qpn, ap_uint<64> addr, ap_uint<32> len, ap_uint<1> host)
		: op_code(op), qpn(qpn), addr(addr), len(len), host(host), sync(1), offs(0) {}
    memCmdInternal(mrcOpCode op, ap_uint<16> qpn, ap_uint<64> addr, ap_uint<32> len, ap_uint<1> host, ap_uint<1> sync, ap_uint<6> offs)
		: op_code(op), qpn(qpn), addr(addr), len(len), host(host), sync(sync), offs(offs) {}
    memCmdInternal(ap_uint<16> qpn, ap_uint<64> addr, ap_uint<32> len)
        : qpn(qpn), addr(addr), len(len), host(1), sync(1) {}
};

// tx_hdr_ext -> tx_payload_append: what the packet carries after the BTH
struct txPacketInfo
{
	bool isAETH;
	bool isImm;		// WRITE with immediate: its header is MRC_REQ_IMM_HDR_SIZE, its payload comes from tx_shift_reth_imm
	bool hasHeader;
	bool hasPayload;
	txPacketInfo() : isAETH(false), isImm(false), hasHeader(false), hasPayload(false) {}
};

// What a WRITE packet carries besides its address and length (6.2.2.2, 6.2.2.4). Set by tx_req_wqe when the packet is
// first sent, kept by the retransmitter so that a retransmission has the same headers
struct mrcReqInfo
{
	ap_uint<32> dmaLen;	// RETH DMA length: the whole work request
	ap_uint<16> msn;	// METH MSN: number of the message, the first one is 1
	ap_uint<16> rqmsn;	// METH RQMSN: RQMSN of the next WRITE with immediate, in every packet. The first one is 1
	ap_uint<32> immDt;	// ImmDt of a LAST or ONLY with immediate
	mrcReqInfo() : dmaLen(0), msn(0), rqmsn(0), immDt(0) {}
	mrcReqInfo(ap_uint<32> dmaLen, ap_uint<16> msn, ap_uint<16> rqmsn, ap_uint<32> immDt)
		: dmaLen(dmaLen), msn(msn), rqmsn(rqmsn), immDt(immDt) {}
};

// tx_req_wqe -> rx_req_fsm: a work request that is not sent (Table 6-11, Requestor Class B)
struct wqeErr
{
	ap_uint<16> qpn;
	bool        prot; // true: Local Memory Protection Error, false: Local Operation Error - WQE
	wqeErr() {}
	wqeErr(ap_uint<16> qpn, bool prot) : qpn(qpn), prot(prot) {}
};

// Responder -> tx_sched: send a transport ACK (or NAK)
struct ackEvent
{
	ap_uint<24> qpn;
	ap_uint<24>	psn;
	bool		validPsn;
	bool		isNak;
	ap_uint<5>	nakCode; // AETH NAK code (aethNakCode), only when isNak
	bool		validMsn; // msn is the AETH.MSN of psn. Otherwise tx_hdr_ext reads the current MSN of the QP
	ap_uint<24>	msn;

	ackEvent() {}
	ackEvent(ap_uint<24> qpn)
	:qpn(qpn), psn(0), validPsn(false), isNak(false), validMsn(false) {}
	ackEvent(ap_uint<24> qpn, bool nak)
	:qpn(qpn), psn(0), validPsn(false), isNak(nak), nakCode(0), validMsn(false) {}
	ackEvent(ap_uint<24> qp, ap_uint<24> psn, bool nak, ap_uint<5> nakCode = 0)
	:qpn(qp), psn(psn), validPsn(true), isNak(nak), nakCode(nakCode), validMsn(false) {}
	ackEvent(ap_uint<24> qp, ap_uint<24> psn, ap_uint<24> msn)
			:qpn(qp), psn(psn), validPsn(true), isNak(false), nakCode(0), validMsn(true), msn(msn) {}
};

// Packet to send: an ACK, a WRITE or a retransmitted WRITE
struct event
{
	mrcOpCode 	op_code;
	ap_uint<24> qpn;
	ap_uint<64> addr;
	ap_uint<32> length;
	ap_uint<24>	psn;
	bool		validPsn;
	bool		isNak;
	ap_uint<5>	nakCode;
	bool		validMsn; // MRC_ACK only, see ackEvent
	ap_uint<24>	msn;
	mrcReqInfo	req;      // WRITE only: METH, RETH DMA length, ImmDt

	event()
		:op_code(MRC_ACK), validPsn(false), isNak(false), validMsn(false) {}
	event(mrcOpCode op, ap_uint<24> qp)
		:op_code(op), qpn(qp), validPsn(false), isNak(false), validMsn(false) {}
	event(ackEvent& aev)
		:op_code(MRC_ACK), qpn(aev.qpn), psn(aev.psn), validPsn(aev.validPsn), isNak(aev.isNak), nakCode(aev.nakCode),
		 validMsn(aev.validMsn), msn(aev.msn) {}
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<32> len)
		:op_code(op), qpn(qp), addr(0), length(len), psn(0), validPsn(false), isNak(false), validMsn(false) {}
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<64> addr, ap_uint<32> len)
		:op_code(op), qpn(qp), addr(addr), length(len), psn(0), validPsn(false), isNak(false), validMsn(false) {}
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<32> len, ap_uint<24> psn)
		:op_code(op), qpn(qp), addr(0), length(len), psn(psn), validPsn(true), isNak(false), validMsn(false) {}
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<64> addr, ap_uint<32> len, ap_uint<24> psn)
		:op_code(op), qpn(qp), addr(addr), length(len), psn(psn), validPsn(true), isNak(false), validMsn(false) {}
	// WRITE: new (tx_hdr_bth gives the PSN) or retransmitted
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<64> addr, ap_uint<32> len, mrcReqInfo req)
		:op_code(op), qpn(qp), addr(addr), length(len), psn(0), validPsn(false), isNak(false), validMsn(false), req(req) {}
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<64> addr, ap_uint<32> len, ap_uint<24> psn, mrcReqInfo req)
		:op_code(op), qpn(qp), addr(addr), length(len), psn(psn), validPsn(true), isNak(false), validMsn(false), req(req) {}
};

// rx_rsp_fsm -> rx_rsp_payload_split: where the payload of a packet goes
struct pkgSplit
{
	mrcOpCode op_code;
	bool drop; // no payload to write: the words of the packet are dropped
	pkgSplit() {}
	pkgSplit(mrcOpCode op, bool drop = false)
		:op_code(op), drop(drop) {}
};

// rx_rsp_fsm -> rx_rsp_payload_merge: how the payload of a packet is shifted
struct pkgShift
{
	pkgShiftType type;
	ap_uint<24> qpn;
	ap_uint<2> pad; // pad bytes at the end of the payload, removed before the memory
	pkgShift() {}
	pkgShift(pkgShiftType type, ap_uint<24> qpn, ap_uint<2> pad = 0)
		:type(type), qpn(qpn), pad(pad) {}
};

// tx_req_mem_read -> tx_payload_split: kind and length of the data of one memory read
struct pkgInfo
{
	pkgType		type;
	ap_uint<29> words;
	pkgInfo() {}
	pkgInfo(pkgType t, ap_uint<29> words)
		:type(t), words(words) {}
};

// retransmitter -> tx_req_wqe: a WRITE packet to send again
struct retransEvent
{
	mrcOpCode 	op_code;
	ap_uint<24> qpn;
	ap_uint<64> localAddr;
	ap_uint<64> remoteAddr;
	ap_uint<32> length;
	ap_uint<24>	psn;
    ap_uint<1>  lst;
    ap_uint<4>  offs;
	mrcReqInfo	req;
	bool		validPsn;
	bool		isNak;
	retransEvent()
		:op_code(MRC_ACK), validPsn(false), isNak(false) {}
	retransEvent(mrcOpCode op, ap_uint<24> qp, ap_uint<64> laddr, ap_uint<64> raddr, ap_uint<32> len, ap_uint<24> psn, ap_uint<1> lst, ap_uint<4> offs, mrcReqInfo req = mrcReqInfo())
		:op_code(op), qpn(qp), localAddr(laddr), remoteAddr(raddr),length(len), psn(psn), lst(lst), offs(offs), req(req), validPsn(true), isNak(false) {}
};

// rx_parse_bth -> rx_rsp_parse_meth
struct mrcEthMeta
{
	mrcOpCode op_code;
	bool     ts;
	bool     req; // checkIfMrcRequest(op_code), computed by the producer
	ap_uint<16> qpn; // BTH.dqp[15:0], for the memory region lookup in rx_rsp_parse_reth
	mrcEthMeta() {}
	mrcEthMeta(mrcOpCode op, bool ts, ap_uint<16> qpn = 0) : op_code(op), ts(ts), req(checkIfMrcRequest(op)), qpn(qpn) {}
};

// rx_rsp_parse_meth -> rx_rsp_parse_reth
struct exhOpMeta
{
	mrcOpCode op_code;
	mrcExt   mrc;
	ap_uint<16> qpn; // BTH.dqp[15:0], for the memory region lookup
	exhOpMeta() : qpn(0) {}
};

// rx_route_meta -> rx_rsp_check: what the responder needs from the IP/UDP headers of a WRITE
struct rxUdpInfo
{
	ap_uint<16> length;
	ap_uint<32> entropy; // IPv6 flow label[15:0] | UDP source port (9.1)
	bool        ecn;     // IP ECN = CE
	ap_uint<6>  dscp;    // IP DSCP, tells a trimmed packet apart (7.5.3)
	rxUdpInfo() {}
	rxUdpInfo(ap_uint<16> len, ap_uint<32> entropy, bool ecn, ap_uint<6> dscp = 0) :length(len), entropy(entropy), ecn(ecn), dscp(dscp) {}
};

// BTH of a packet: rx_parse_bth -> rx_rsp_check -> rx_rsp_fsm, and tx_sched -> tx_hdr_bth
struct ibhMeta
{
	mrcOpCode op_code;
	ap_uint<16> partition_key;
	ap_uint<24> dest_qp;
	ap_uint<24> psn;
	bool		validPSN;
	ap_uint<22> numPkg;
	bool        ar;       // BTH.a as received
	bool        ackReq;   // rx_rsp_check decision: send a Transport ACK (6.3.1)
	bool        sackReq;  // rx_rsp_check decision: send a Reliability SACK (7.5.2)
	bool        rtx;      // BTH.rtx
	bool        ts;       // BTH.ts
	ap_uint<8>  msnInc;	// messages completed by this packet, 0 to 128
	ap_uint<24> cack;	// the new cack_psn, which is the one the ACK must carry
	ap_uint<2>  padCnt = 0; // BTH.PadCnt, 0 for every constructor that does not set it
	ap_uint<8>  immInc;	// how many of the msnInc messages are WriteIMM
	ap_uint<16> rqmsnHead; // RQMSN ring head before this packet (copy of state_table.resp_rqmsn): the first of the immInc completions (6.3.3)
	bool        ackOnly = false; // duplicate: its payload is dropped, rx_rsp_fsm only sends its Transport ACK (cack, MSN read in order)

	ibhMeta()
		:op_code(MRC_ACK), ar(false), ackReq(false), sackReq(false), rtx(false), ts(false) {}
	ibhMeta(mrcOpCode op, ap_uint<16> key, ap_uint<24> qp)
		:op_code(op), partition_key(key), dest_qp(qp), psn(0), validPSN(false), numPkg(1), ar(false), ackReq(false), sackReq(false), rtx(false), ts(false) {}
	ibhMeta(mrcOpCode op, ap_uint<16> key, ap_uint<24> qp, ap_uint<22> numPkg)
		:op_code(op), partition_key(key), dest_qp(qp), psn(0), validPSN(false), numPkg(numPkg), ar(false), ackReq(false), sackReq(false), rtx(false), ts(false) {}
	ibhMeta(mrcOpCode op, ap_uint<16> key, ap_uint<24> qp, ap_uint<24> psn, bool vp)
		:op_code(op), partition_key(key), dest_qp(qp), psn(psn), validPSN(vp), numPkg(1), ar(false), ackReq(false), sackReq(false), rtx(false), ts(false) {}
	ibhMeta(mrcOpCode op, ap_uint<16> key, ap_uint<24> qp, ap_uint<24> psn, bool vp, bool ar, bool rtx, bool ts)
		:op_code(op), partition_key(key), dest_qp(qp), psn(psn), validPSN(vp), numPkg(1), ar(ar), ackReq(false), sackReq(false), rtx(rtx), ts(ts) {}
};

// rx_rsp_parse_reth -> rx_rsp_check: the RETH checks of a WRITE
struct exhMeta
{
	ap_uint<22> numPkg;
	ap_uint<16> rqmsn;  // METH RQMSN, for the max_wimm_inflight check in rx_rsp_check
	ap_uint<16> txTimestamp; // TSETH tx_timestamp (0 without TSETH), reflected in the SACK (7.5.2.3)
	ap_uint<32> dmaLen;      // RETH DMA length, for the length checks in rx_rsp_check (Table 6-14)
	bool        keyOk;       // RETH.r_key matches the QP's memory region (true if no region is registered)
	ap_uint<32> room;        // bytes of the region from RETH.va to its end, 0 if va is outside (all ones if no region)

	exhMeta() :numPkg(1), rqmsn(0), txTimestamp(0), dmaLen(0), keyOk(true), room(0xFFFFFFFF) {}
	exhMeta(ap_uint<22> numPkg) :numPkg(numPkg), rqmsn(0), txTimestamp(0), dmaLen(0), keyOk(true), room(0xFFFFFFFF) {}
	exhMeta(ap_uint<22> numPkg, ap_uint<16> rqmsn, ap_uint<16> ts = 0, ap_uint<32> dmaLen = 0)
		:numPkg(numPkg), rqmsn(rqmsn), txTimestamp(ts), dmaLen(dmaLen), keyOk(true), room(0xFFFFFFFF) {}
};

// tx_sched -> tx_out_meta: [23:8] UDP length override (0 = none), [7:0] IP TOS
inline ap_uint<24> mrcTxIpInfo(ap_uint<8> tos, ap_uint<16> udpLenOverride = 0) { return (udpLenOverride, tos); }

// rx_rsp_check -> tx_sched -> tx_hdr_ext: one SACK, with its final field values (7.5.2)
struct sackEvent
{
	ap_uint<24> qpn;          // local (responder) QP
	ap_uint<24> cack;         // cack_psn, also BTH.psn (Table 7-6)
	ap_uint<16> ackPsnOffset; // pkt.psn - cack_psn, probe_id when pr
	ap_uint<16> sackOffset;   // sack_base - cack_psn (7.5.2.2)
	ap_uint<64> sackBitmap;   // bit i = PSN sack_base + i
	ap_uint<32> entropy;      // reflected request entropy (7.5.2.1)
	ap_uint<2>  m;            // mrcSackMark
	bool        pr;           // probe response
	bool        rtx;          // BTH.rtx of the triggering packet (7.5.2.3)
	ap_uint<16> txTimestamp;  // reflected TSETH tx_timestamp, 0 if none
	ap_uint<15> oooCount;     // rx_ooo_count
	ap_uint<24> rcvdBytes;    // rx_rcvd_bytes in 256 B units, rounded up
	ap_uint<8>  mpr;          // max_psn_range in units of 128 packets, 0 if Dynamic MPR is not negotiated (7.5.4)
	sackEvent() : entropy(0), m(SACK_M_NONE), pr(false), rtx(false), txTimestamp(0), mpr(0) {}
};

// rx_rsp_check -> tx_sched -> tx_hdr_ext: one NACK, with its final field values (7.5.3)
struct nackEvent
{
	ap_uint<24> qpn;         // local (responder) QP
	ap_uint<24> psn;         // PSN of the packet that caused the NACK: nack_psn and BTH.psn (Table 7-6)
	ap_uint<8>  reason;      // mrcNackReason
	ap_uint<32> entropy;     // reflected request entropy (7.5.2.1)
	bool        rtx;         // BTH.rtx of the triggering packet (7.5.3)
	ap_uint<16> txTimestamp; // reflected TSETH tx_timestamp, 0 if none (Table 7-17)
	ap_uint<16> udpLen;      // UDP length of the trimmed packet, carried in the NACK UDP length (7.5.5.6). 0: NACK's own length
	nackEvent() {}
	nackEvent(ap_uint<24> qpn, ap_uint<24> psn, ap_uint<8> reason, ap_uint<32> entropy, bool rtx, ap_uint<16> ts, ap_uint<16> udpLen = 0)
		: qpn(qpn), psn(psn), reason(reason), entropy(entropy), rtx(rtx), txTimestamp(ts), udpLen(udpLen) {}
};

// rx_rsp_parse_probe -> rx_rsp_check: a PROBE request, answered with a SACK
struct probeEvent
{
	ap_uint<24> qpn;
	ap_uint<16> probeId;
	ap_uint<32> entropy;
	ap_uint<16> txTimestamp;
	probeEvent() {}
	probeEvent(ap_uint<24> qpn, ap_uint<16> id, ap_uint<32> entropy, ap_uint<16> ts)
		: qpn(qpn), probeId(id), entropy(entropy), txTimestamp(ts) {}
};

// rx_parse_bth -> rx_req_parse: BTH fields of a control packet (every one except PROBE)
//
// Meaning of dest_qp / psn depends on the opcode (Table 7-6):
//   ACK       dqp = requestor QP, psn = acked psn (RC, step B) / cack_psn (MRC, step C)
//   SACK      dqp = requestor QP, psn = cack_psn
//   NACK      dqp = requestor QP, psn = psn of the packet that triggered the NACK
//   EP REQ/RSP dqp = 0x2,         psn[15:0] = requestor-private probe id (reflected in the response)
struct mrcCtrlBthMeta
{
	mrcOpCode   op_code;
	ap_uint<16> partition_key;
	ap_uint<24> dest_qp; // column qpn
	ap_uint<24> psn;
	bool        ackReq;
	bool        rtx;
	mrcCtrlBthMeta() : op_code(MRC_SACK), ackReq(false), rtx(false) {}
	mrcCtrlBthMeta(mrcOpCode op, ap_uint<16> key, ap_uint<24> qp, ap_uint<24> psn, bool a, bool rtx)
		: op_code(op), partition_key(key), dest_qp(qp), psn(psn), ackReq(a), rtx(rtx) {}
};

// rx_req_parse -> rx_req_dispatch: one fully parsed control packet
//
// The header is kept raw (like ExHeader does for RETH/AETH) and typed views are built on demand,
// so a single FIFO carries every control header type.
template <int W>
struct mrcCtrlMeta
{
	// BTH
	mrcOpCode    op_code;
	ap_uint<16>  partition_key;
	ap_uint<24>  dest_qp;
	ap_uint<24>  psn;
	bool         ackReq;
	bool         rtx;
	// UDP / IP
	ap_uint<16>  udpLength;
	ap_uint<128> srcAddress; // endpoint operations are not bound to a QP, the reply goes back here
	ap_uint<16>  srcPort;
	// parsing result
	bool         lengthOk;   // UDP length is large enough to hold the header of this opcode
	ap_uint<MRC_CTRL_HDR_SIZE> raw;

	mrcCtrlMeta() : op_code(MRC_SACK), ackReq(false), rtx(false), lengthOk(false) {}
	AckExHeader<W> getAckHeader()
	{
		AckExHeader<W> h;
		h.setRawHeader((ap_uint<AETH_SIZE>) raw(AETH_SIZE-1, 0));
		return h;
	}
	SackExHeader<W> getSackHeader()
	{
		SackExHeader<W> h;
		h.setRawHeader((ap_uint<SACK_SIZE>) raw(SACK_SIZE-1, 0));
		return h;
	}
	NackExHeader<W> getNackHeader()
	{
		NackExHeader<W> h;
		h.setRawHeader((ap_uint<NETH_SIZE>) raw(NETH_SIZE-1, 0));
		return h;
	}
	EpReqExHeader<W> getEpReqHeader()
	{
		EpReqExHeader<W> h;
		h.setRawHeader((ap_uint<ERTH_SIZE>) raw(ERTH_SIZE-1, 0));
		return h;
	}
	EpRspExHeader<W> getEpRspHeader()
	{
		EpRspExHeader<W> h;
		h.setRawHeader((ap_uint<EETH_SIZE>) raw(EETH_SIZE-1, 0));
		return h;
	}
};

// rx_req_fsm -> tx_req_gate: unack_psn advanced by `acked` packets, and/or the QP's max_psn_range is now `mpr` packets
struct mprWindowUpd
{
	ap_uint<16> qpn;
	ap_uint<16> acked;
	ap_uint<16> mpr;
	mprWindowUpd() {}
	mprWindowUpd(ap_uint<16> qpn, ap_uint<16> acked, ap_uint<16> mpr) : qpn(qpn), acked(acked), mpr(mpr) {}
};
