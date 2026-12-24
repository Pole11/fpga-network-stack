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

#include <iostream>
#include "../axi_utils.hpp"
#include "../packet.hpp"
#include "../ipv6/ipv6.hpp"
#include "../udp/udp.hpp"
#include "rocev2_config.hpp"

using namespace hls;

#define DBG_IBV
#define DBG_FULL

// Prints one bus word with the stage name and instance: [STAGE 0] 06 00 ff ff ... keep last
#ifdef DBG_FULL
#define DBG_WORD(stage, w)                                          \
	do {                                                            \
		std::cout << "[" << stage << " " << INSTID << "] ";         \
		print(std::cout, w);                                        \
		std::cout << (w.last ? "  <- last" : "") << std::endl;      \
	} while (0)
#else
#define DBG_WORD(stage, w) do {} while (0)
#endif

#define MRC_MPR 128
#define MRC_MPR_BITS 7
#define MRC_SACK_GEN_THRESHOLD 16384 // is making it configurable something interesting for CC?
#define MRC_MAX_WIMM 32					// max_wimm_inflight
#define MRC_MAX_WIMM_BITS 5
#define MRC_MAX_MSG_SIZE 0x80000000		// largest message the port accepts (IBTA: 2^31 bytes)

// qp_interface commands, selected by qpContext.virtual_address (like 0xDEADBEEF, 0xFEEDBEEF, 0xCAFEBEEF)
#define QPI_MR_SET_KEY    0xBEEFC0DE	// local memory region key = r_key
#define QPI_MR_SET_REGION 0xBEEFF00D	// local memory region base = {remote_psn, local_psn}, len = r_key
#define QPI_LMR_SET_REGION 0xBEEF10CA	// local source buffer base = {remote_psn, local_psn}, len = r_key

const uint32_t BTH_SIZE = 96;
const uint32_t RETH_SIZE = 128;
const uint32_t AETH_SIZE = 32;
const uint32_t METH_SIZE = 32;   // MRC: on every request packet, right after the BTH
const uint32_t TSETH_SIZE = 32;  // MRC: only when BTH.ts = 1, right after the METH
const uint32_t IMMDT_SIZE = 32;

const uint32_t RETRANS_RETRY_CNT = 12;
const uint32_t RETRANS_S1 = 3;
const uint32_t RETRANS_S2 = 3;
const uint32_t RETRANS_S3 = 3;

// not used, useless constant, it is overwritten with set_tx_dst_port() in rocev2.cpp
const ap_uint<16> RDMA_DEFAULT_PORT = 0x12B7; //4791 --> 0x12B7

// QP/EE states, page 473
typedef enum {RESET, INIT, READY_RECV, READY_SEND, SQ_ERROR, ERROR} qpState;

typedef enum {AETH, RETH, RAW, IMMED} pkgType;
typedef enum {SHIFT_RETH, SHIFT_NONE, SHIFT_RETH_IMM} pkgShiftType; // DO NOT REORDER
typedef enum {PKG_SEND, PKG_WRITE} pkgOper;

typedef enum {
	PKG_NF = 0,
	PKG_F = 1
} pkgCtlType;

typedef enum {
	PKG_R = 0,
    PKG_NR = 1
} pkgRetransType;

typedef enum {
	PKG_INT = 0,
	PKG_HOST = 1
} pkgHostType;

typedef enum {
    WR_ACK = 0,
    RD_ACK = 1
} ackType;

typedef enum {
    NO_SYNC = 0,
    SYNC = 1
} syncType;

typedef enum {
	MRC_RDMA_WRITE_FIRST         = 0xC6,
	MRC_RDMA_WRITE_MIDDLE        = 0xC7,
	MRC_RDMA_WRITE_LAST          = 0xC8,
	MRC_RDMA_WRITE_LAST_IMM 	 = 0xC9,
	MRC_RDMA_WRITE_ONLY          = 0xCA,
	MRC_RDMA_WRITE_ONLY_IMM 	= 0xCB,
	MRC_ACK                      = 0xD1,
	MRC_EP_REQ                   = 0xD8, 
	MRC_EP_RSP                   = 0xD9, 
	MRC_SACK                     = 0xDC,
	MRC_NACK                     = 0xDD,
	MRC_PROBE_REQ                = 0xDE, 
	MRC_READ_CPL                 = 0xD0, // never on the wire: ackMeta opcode of a flushed READ, its low 5 bits are RC_RDMA_READ_RESP_ONLY
} mrcOpCode;

bool checkIfResponse(mrcOpCode code);
bool checkIfWrite(mrcOpCode code);
bool checkIfAethHeader(mrcOpCode code);
bool checkIfRethHeader(mrcOpCode code);
bool checkIfMethHeader(mrcOpCode code);
bool checkIfMrcRequest(mrcOpCode code);
bool checkIfMrcCtrl(mrcOpCode code);
bool checkIfImmDt(mrcOpCode code);

// ------------------------------------------------------------------------------------------------
// 24-bit PSN serial-number arithmetic (PSNs wrap at 2^24).
// a is at or before b when b - a (mod 2^24) < 2^23; anything further away counts as "after".
// these are wrap safe comparisons
// ------------------------------------------------------------------------------------------------
inline bool mrcPsnLE(ap_uint<24> a, ap_uint<24> b) 
{
#pragma HLS inline
	ap_uint<24> d = b - a;   // truncation to 24 bits = modular difference
	return d < 0x800000;
}

inline bool mrcPsnLT(ap_uint<24> a, ap_uint<24> b)
{
#pragma HLS inline
	return (a != b) && mrcPsnLE(a, b);
}

/* QP context */
struct qpContext
{
	qpState		newState;
	ap_uint<24> qp_num;
	ap_uint<24> remote_psn;
	ap_uint<24> local_psn;
	ap_uint<32> r_key;
	ap_uint<48> virtual_address;
	qpContext() {}
	qpContext(qpState newState, ap_uint<24> qp_num, ap_uint<24> remote_psn, ap_uint<24> local_psn, ap_uint<32> r_key, ap_uint<48> virtual_address)
				:newState(newState), qp_num(qp_num), remote_psn(remote_psn), local_psn(local_psn), r_key(r_key), virtual_address(virtual_address) {}
};

/* QP connection */
struct ifConnReq
{
	ap_uint<16> qpn;
	ap_uint<24> remote_qpn;
	ap_uint<128> remote_ip_address; //TODO make variable
	ap_uint<16> remote_udp_port; //TODO what is this used for
	ifConnReq() {}
	ifConnReq(ap_uint<16> qpn, ap_uint<24> remote_qpn, ap_uint<128> remote_ip_address, ap_uint<16> remote_udp_port)
				:qpn(qpn), remote_qpn(remote_qpn), remote_ip_address(remote_ip_address), remote_udp_port(remote_udp_port) {}
};

struct fwdPolicy
{
	bool isDrop;
	bool ackOnly;
	fwdPolicy()
		:isDrop(false), ackOnly(false) {}
	fwdPolicy(bool drop, bool ack)
		:isDrop(drop), ackOnly(ack) {}
};

// TODO move to UDP/IP
struct dstTuple
{
	ap_uint<128> their_address;
	ap_uint<16> their_port;
	dstTuple() {}
	dstTuple(ap_uint<128> addr, ap_uint<16> port)
		:their_address(addr), their_port(port) {}
};

/* Internal read */
struct memCmdInternal
{
	mrcOpCode op_code;
	ap_uint<16> qpn; //TODO required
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
    // TODO: need to set some default value?
    memCmdInternal(ap_uint<16> qpn, ap_uint<64> addr, ap_uint<32> len)
        : qpn(qpn), addr(addr), len(len), host(1), sync(1) {}
};

/* Mem command */
struct memCmd
{
	mrcOpCode	op_code;
	ap_uint<16> qpn;
	ap_uint<1>  lst;
	ap_uint<48> addr;
	ap_uint<4>  dst;
	ap_uint<2>  strm;
	ap_uint<28> len;
	ap_uint<1>  actv;
	ap_uint<1>  host;
	ap_uint<6>  offs;

	memCmd() {}
	memCmd(mrcOpCode op_code, ap_uint<16> qpn, ap_uint<1> lst, ap_uint<64> addr, ap_uint<28> len, ap_uint<1> actv, ap_uint<1> host, ap_uint<6> offs)
		:op_code(op_code), qpn(qpn), lst(lst), addr(addr), dst(addr(51,48)), strm(addr(53,52)), len(len), actv(actv), host(host), offs(offs) {}
};

/* TX */
struct txPacketInfo
{
	bool isAETH;
	bool hasHeader;
	bool hasPayload;
};

// local_req_handler -> rx_req_fsm: a work request that is not sent (Table 6-11, Requestor Class B)
struct wqeErr
{
	ap_uint<16> qpn;
	bool        prot; // true: Local Memory Protection Error, false: Local Operation Error - WQE
	wqeErr() {}
	wqeErr(ap_uint<16> qpn, bool prot) : qpn(qpn), prot(prot) {}
};

struct txMeta
{
	mrcOpCode 	 op_code; // 32
	ap_uint<16>  qpn; // vfid, pid
	ap_uint<1>   host;
	ap_uint<1>   lst;
	ap_uint<6>   offs;
    ap_uint<64>  raddr;
    ap_uint<64>  laddr;
    ap_uint<32>  len;
    ap_uint<32>  imm;
	txMeta()
		:op_code(MRC_RDMA_WRITE_ONLY) {}
	txMeta(mrcOpCode op, ap_uint<16> qp, ap_uint<1> host, ap_uint<1> lst, ap_uint<6> offs, 
        ap_uint<64> laddr, ap_uint<64> raddr, ap_uint<32> len, ap_uint<32> imm)
				:op_code(op), qpn(qp), host(host), lst(lst), offs(offs), raddr(raddr), laddr(laddr), len(len), imm(imm) {}
};

/* ACK meta */
struct ackMeta 
{
    mrcOpCode   op_code; // 32
	ap_uint<16> qpn;
    ap_uint<1> host;
    ap_uint<4> dst;
    ap_uint<2> strm;
    ap_uint<1> lst;
    ap_uint<1> err;  // completed in error: the work request failed or was flushed because its QP is in ERROR (bit 56, ack_t.rsrvd[0])

	ackMeta() {}
	ackMeta(mrcOpCode op_code, ap_uint<16> qpn, ap_uint<1> host, ap_uint<4> dst, ap_uint<2> strm, ap_uint<1> lst, ap_uint<1> err = 0)
		: op_code(op_code), qpn(qpn), host(host), dst(dst), strm(strm),  lst(lst), err(err) {}
};

/* QP state event, state_table -> retransmitter and local_req_handler */
struct qpStateEvent
{
	ap_uint<16> qpn;
	bool        error; // true: the QP entered ERROR, flush it. false: full setup (reset), start again
	qpStateEvent() {}
	qpStateEvent(ap_uint<16> qpn, bool error) : qpn(qpn), error(error) {}
};

/* WriteIMM completion (6.3.2): MRC only, kept out of ackMeta so that ackMeta stays identical to ib_transport_protocol */
struct immMeta
{
	ap_uint<16> qpn;
	ap_uint<32> imm;
	ap_uint<1>  last; // last ImmDt released by its packet: it belongs to the memCmd with lst = 1 of that packet
	// last is set when immInc != 0 
	ap_uint<1>  nodata; // the packet that released it is a zero-length Write: no memCmd, so no write completion comes for it

	immMeta() {}
	immMeta(ap_uint<16> qpn, ap_uint<32> imm, ap_uint<1> last, ap_uint<1> nodata = 0)
		: qpn(qpn), imm(imm), last(last), nodata(nodata) {}
};

/* Event */
struct ackEvent
{
	ap_uint<24> qpn;
	ap_uint<24>	psn;
	bool		validPsn;
	bool		isNak;
	ap_uint<5>	nakCode; // AETH NAK code (aethNakCode), only when isNak
	bool		validMsn; // msn is the AETH.MSN that matches psn, otherwise generate_exh reads the current one (a later MSN, and not the one of the packet that generated it)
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

//TODO create readEvent
//TODO event for writes addr + len, no psn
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

	event()
		:op_code(MRC_ACK), validPsn(false), isNak(false), validMsn(false) {}
	event(mrcOpCode op, ap_uint<24> qp)
		:op_code(op), qpn(qp), validPsn(false), isNak(false), validMsn(false) {}
	event(ackEvent& aev)
		:op_code(MRC_ACK), qpn(aev.qpn), psn(aev.psn), validPsn(aev.validPsn), isNak(aev.isNak), nakCode(aev.nakCode),
		 validMsn(aev.validMsn), msn(aev.msn) {}
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<32> len)
		:op_code(op), qpn(qp), addr(0), length(len), psn(0), validPsn(false), isNak(false), validMsn(false) {} // validMsn is not used but always best to initialize things
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<64> addr, ap_uint<32> len)
		:op_code(op), qpn(qp), addr(addr), length(len), psn(0), validPsn(false), isNak(false), validMsn(false) {} // validMsn is not used but always best to initialize things
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<32> len, ap_uint<24> psn)
		:op_code(op), qpn(qp), addr(0), length(len), psn(psn), validPsn(true), isNak(false), validMsn(false) {} // validMsn is not used but always best to initialize things
	event(mrcOpCode op, ap_uint<24> qp, ap_uint<64> addr, ap_uint<32> len, ap_uint<24> psn)
		:op_code(op), qpn(qp), addr(addr), length(len), psn(psn), validPsn(true), isNak(false), validMsn(false) {} // validMsn is not used but always best to initialize things
};

/* Pakage info */
struct pkgSplit
{
	mrcOpCode op_code;
	bool drop; // no payload to write: the words of the packet are discarded
	pkgSplit() {}
	pkgSplit(mrcOpCode op, bool drop = false)
		:op_code(op), drop(drop) {}
};

struct pkgShift
{
	pkgShiftType type;
	ap_uint<24> qpn;
	ap_uint<2> pad; // pad bytes at the end of the payload, removed before the memory
	pkgShift() {}
	pkgShift(pkgShiftType type, ap_uint<24> qpn, ap_uint<2> pad = 0)
		:type(type), qpn(qpn), pad(pad) {}
};

struct pkgInfo
{
	pkgType		type;
	ap_uint<29> words;
	pkgInfo() {}
	pkgInfo(pkgType t, ap_uint<29> words)
		:type(t), words(words) {}
};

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
	bool		validPsn;  //TODO remove?
	bool		isNak; //TODO remove?
	retransEvent()
		:op_code(MRC_ACK), validPsn(false), isNak(false) {}
	retransEvent(mrcOpCode op, ap_uint<24> qp, ap_uint<64> laddr, ap_uint<64> raddr, ap_uint<32> len, ap_uint<24> psn, ap_uint<1> lst, ap_uint<4> offs)
		:op_code(op), qpn(qp), localAddr(laddr), remoteAddr(raddr),length(len), psn(psn), lst(lst), offs(offs), validPsn(true), isNak(false) {}
};

struct memMeta
{
	bool write;
	ap_uint<64> address;
	ap_uint<32> length;
	memMeta() {}
	memMeta(bool w, ap_uint<64> addr, ap_uint<32> len)
		:write(w), address(addr), length(len) {}
};

// Parsed MRC extension headers of one request packet (all zero for non-MRC packets)
// METH and TSETH (stripped by rx_strip_mrc_eth) and ImmDt (parsed by rx_process_exh)
struct mrcExt
{
	bool        hasMeth; // if it is a request
	ap_uint<16> rqmsn;
	ap_uint<16> msn;
	bool        hasTseth;
	ap_uint<16> txTimestamp;
	bool        tsr;
	bool        hasImmDt;  // NEW: *_IMM opcodes
	ap_uint<32> immDt;     // NEW
	mrcExt() : hasMeth(false), rqmsn(0), msn(0), hasTseth(false), txTimestamp(0), tsr(false),
	           hasImmDt(false), immDt(0) {}
	// bytes these headers occupy on the wire, needed for the payload-length computation
	ap_uint<4> length() const { return (hasMeth ? 4 : 0) + (hasTseth ? 4 : 0) + (hasImmDt ? 4 : 0); }
};

// rx_process_ibh -> rx_strip_mrc_eth
struct mrcEthMeta
{
	mrcOpCode op_code;
	bool     ts;
	bool     req; // checkIfMrcRequest(op_code), computed by the producer
	ap_uint<16> qpn; // BTH.dqp[15:0], for the memory region lookup in rx_process_exh
	mrcEthMeta() {}
	mrcEthMeta(mrcOpCode op, bool ts, ap_uint<16> qpn = 0) : op_code(op), ts(ts), req(checkIfMrcRequest(op)), qpn(qpn) {}
};

// rx_strip_mrc_eth -> rx_process_exh (replaces the bare mrcOpCode it used to receive)
struct exhOpMeta
{
	mrcOpCode op_code;
	mrcExt   mrc;
	ap_uint<16> qpn; // BTH.dqp[15:0], for the memory region lookup
	exhOpMeta() : qpn(0) {}
};

// rx_split_udp_meta -> rx_ibh_fsm: what the responder needs from the IP/UDP headers of a request
struct rxUdpInfo
{
	ap_uint<16> length;
	ap_uint<32> entropy; // IPv6 flow label[15:0] | UDP source port (9.1)
	bool        ecn;     // IP ECN = CE
	ap_uint<6>  dscp;    // IP DSCP, tells a trimmed packet apart (7.5.3)
	rxUdpInfo() {}
	rxUdpInfo(ap_uint<16> len, ap_uint<32> entropy, bool ecn, ap_uint<6> dscp = 0) :length(len), entropy(entropy), ecn(ecn), dscp(dscp) {}
};


/**
 * BaseTransportHeader
 * 	header(7, 0) = op_code; // OpCode (8bit), IBA packet type, which extension headers follow
 * header[8] = solicited_event;
 * header[9] = mig_req;
 * header(11,10) = pad_count;
 * header(15, 12) = t_ver;
 * 	header(31, 16) = partition_key;
 * header[32] = fr;
 * header[33] = br;
 * header(39, 34) = reserved_var;
 * 	header(63, 40) = reverse(dest_qp);
 * 	header[71] = ack_req;
 * header(70, 64) = reserved;
 * 	header(95, 72) = reverse(psn);
 */

template <int W>
class BaseTransportHeader : public packetHeader<W, BTH_SIZE> {
	using packetHeader<W, BTH_SIZE>::header;

public:
	BaseTransportHeader() {} //TODO set initialize some fields

	void setOpCode(mrcOpCode opcode)
	{
		header(7, 0) =  (uint8_t) opcode;
	}
	mrcOpCode getOpCode()
	{
		return mrcOpCode((uint16_t) header(7, 0));
	}
	void setPartitionKey(ap_uint<16> key)
	{
		header(31, 16) = reverse(key);
	}
	ap_uint<16> getPartitionKey()
	{
		return reverse((ap_uint<16>) header(31, 16));
	}
	void setPsn(ap_uint<24> psn)
	{
		header(95, 72) = reverse(psn);
	}
	ap_uint<24> getPsn()
	{
		return reverse((ap_uint<24>) header(95, 72));
	}
	void setDstQP(ap_uint<24> qp)
	{
		header(63, 40) = reverse(qp);
	}
	ap_uint<24> getDstQP()
	{
		return reverse((ap_uint<24>) header(63, 40));
	}
	void setAckReq(bool bit)
	{
		header[71] = bit;
	}
	bool getAckReq()       { return header[71]; }
	void setRtx(bool bit)  { header[69] = bit; }
	bool getRtx()          { return header[69]; }
	void setTs(bool bit)   { header[68] = bit; }
	bool getTs()           { return header[68]; }
	ap_uint<2> getPadCnt() { return header(13, 12); } // BTH byte 1 bits [5:4]: pad bytes after the payload
};

// DSCP code points (Table 7-7). The spec gives no numeric values: they must match the switch configuration
const ap_uint<6> DSCP_NO_TRIM        = 0;  // data, trimming not supported (required)
const ap_uint<6> DSCP_TRIMMABLE_RETX = DSCP_NO_TRIM; // retransmitted data (optional class)
const ap_uint<6> DSCP_CONTROL        = 46; // SACK, NACK, Transport ACK (required)
const ap_uint<6> DSCP_TRIMMED         = 10; // written by a switch that trimmed the packet (required)
const ap_uint<6> DSCP_TRIMMED_LASTHOP = 11; // written by the last-hop switch that trimmed the packet (optional)

// IP TOS of a transmitted packet (Table 7-8): data is ECN capable (ECT(0)) so switches can mark it (7.5.5.1)
inline ap_uint<8> mrcTos(ap_uint<6> dscp, bool ect) { return (dscp, ap_uint<2>(ect ? 2 : 0)); }
// tx_tosFifo entry: [23:8] UDP length override (0 = none, ipUdpMeta::udpLenOverride), [7:0] IP TOS
inline ap_uint<24> mrcTxIpInfo(ap_uint<8> tos, ap_uint<16> udpLenOverride = 0) { return (udpLenOverride, tos); }

struct ibhMeta
{
	mrcOpCode op_code;
	ap_uint<16> partition_key;
	ap_uint<24> dest_qp;
	ap_uint<24> psn;
	bool		validPSN;
	ap_uint<22> numPkg;
	bool        ar;       // BTH.a as received
	bool        ackReq;   // rx_ibh_fsm decision: send a Transport ACK (6.3.1)
	bool        sackReq;  // rx_ibh_fsm decision: send a Reliability SACK (7.5.2)
	bool        rtx;      // BTH.rtx
	bool        ts;       // BTH.ts
	ap_uint<8>  msnInc;	// how many packets become complete with this packet, is 0 to 128
	ap_uint<24> cack;	// the new cack_psn, which is the one the ACK must carry
	// change the size of those two below according to the defines
	ap_uint<2>  padCnt = 0; // BTH.PadCnt, 0 for every constructor that does not set it
	ap_uint<8>  immInc;	// how many of the msnInc messages are WriteIMM
	ap_uint<16> rqmsnHead; // RQMSN ring head before this packet (copy of state_table.resp_rqmsn): the first of the immInc completions (6.3.3)
	bool        ackOnly = false; // duplicate: its payload is dropped, rx_exh_fsm only sends its Transport ACK (cack, MSN read in order)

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

struct exhMeta
{
	ap_uint<22> numPkg; //TODO how many bits does this need?
	ap_uint<16> rqmsn;  // METH RQMSN, for the max_wimm_inflight check in rx_ibh_fsm
	ap_uint<16> txTimestamp; // TSETH tx_timestamp (0 without TSETH), reflected in the SACK (7.5.2.3)
	ap_uint<32> dmaLen;      // RETH DMA length, for the length checks in rx_ibh_fsm (Table 6-14)
	bool        keyOk;       // RETH.r_key matches the QP's memory region (true if no region is registered)
	ap_uint<32> room;        // bytes of the region from RETH.va to its end, 0 if va is outside (all ones if no region)

	exhMeta() :numPkg(1), rqmsn(0), txTimestamp(0), dmaLen(0), keyOk(true), room(0xFFFFFFFF) {}
	exhMeta(ap_uint<22> numPkg) :numPkg(numPkg), rqmsn(0), txTimestamp(0), dmaLen(0), keyOk(true), room(0xFFFFFFFF) {}
	exhMeta(ap_uint<22> numPkg, ap_uint<16> rqmsn, ap_uint<16> ts = 0, ap_uint<32> dmaLen = 0)
		:numPkg(numPkg), rqmsn(rqmsn), txTimestamp(ts), dmaLen(dmaLen), keyOk(true), room(0xFFFFFFFF) {}
};

/**
 *  see page 167
 *	ap_uint<64> virtual_address;
 *	ap_uint<32> r_key;
 *	ap_uint<32> dma_len;
 */
template <int W>
class RdmaExHeader : public packetHeader<W, RETH_SIZE>//RETH
{
	using packetHeader<W, RETH_SIZE>::header;

public:
	RdmaExHeader() {}

	void setVirtualAddress(ap_uint<64> addr) //TODO & or not??
	{
		header(63, 0) = reverse(addr); //TODO or reverseByte
	}
	ap_uint<64> getVirtualAddress()
	{
		return reverse((ap_uint<64>) header(63, 0));
	}
	void setRemoteKey(ap_uint<32> key)
	{
		header(95, 64) = reverse(key);
	}
	ap_uint<32> getRemoteKey()
	{
		return reverse((ap_uint<32>) header(95,64));
	}
	void setLength(ap_uint<32> len)
	{
		header(127,96) = reverse(len);
	}
	ap_uint<32> getLength()
	{
		return reverse((ap_uint<32>) header(127,96));
	}
};

// AETH syndrome bits [6:5]. MRC: the credit field of an ACK is always 0x1F (6.4)
typedef enum { AETH_ACK = 0x0, AETH_RNR_NAK = 0x1, AETH_RESERVED = 0x2, AETH_NAK = 0x3 } aethType;
// Syndrome bits [4:0] when the type is AETH_NAK
typedef enum {
	AETH_NAK_PSN_SEQ_ERR    = 0x0, // not applicable in MRC (Table 6-11)
	AETH_NAK_INVALID_REQ    = 0x1, // MRC: inflight WriteIMM limit exceeded (Table 6-15)
	AETH_NAK_REMOTE_ACCESS  = 0x2, // e.g. R_Key violation
	AETH_NAK_REMOTE_OP_ERR  = 0x3, // MRC: resources unavailable (Table 6-15)
	AETH_NAK_INVALID_RD_REQ = 0x4
} aethNakCode;

/**
 * AETH, see page 254, page format on 337, NAK codes page 338
 * [7:0] syndrome, indicates if this is an ACK or NAK
 * [31:8] msn, number of last message completed
 */
template <int W>
class AckExHeader : public packetHeader<W, AETH_SIZE> //AETH
{
	using packetHeader<W, AETH_SIZE>::header;

public:
	AckExHeader() {}

	void setSyndrome(ap_uint<8> syn)
	{
		header(7, 0) = syn;
	}
	ap_uint<8> getSyndrome()
	{
		return ((ap_uint<8>) header(7, 0));
	}
	void setMsn(ap_uint<24> msn)
	{
		header(31, 8) = reverse(msn);
	}
	ap_uint<24> getMsn()
	{
		return reverse((ap_uint<24>) header(31, 8));
	}
	bool isNAK()
	{
		return (header(6,5) == 0x3);
	}
	ap_uint<2> getAckType()  { return header(6, 5); } // aethType
	ap_uint<5> getAckValue() { return header(4, 0); } // credits (ACK), timer (RNR NAK), aethNakCode (NAK)
	bool       isACK()       { return (header(6, 5) == AETH_ACK); }
};

template <int W>
class ExHeader: public packetHeader<W, RETH_SIZE>
{
	using packetHeader<W, RETH_SIZE>::header;

public:

	mrcExt mrc;   // METH/TSETH of MRC requests; zero otherwise

	ExHeader() {}

	ExHeader(RdmaExHeader<W>& h)
	{
		header = h.getRawHeader();
	}
	ExHeader(AckExHeader<W>& h)
	{
		header = h.getRawHeader();
	}
	RdmaExHeader<W> getRdmaHeader()
	{
		RdmaExHeader<W> rethHeader;
		rethHeader.setRawHeader(header);
		return rethHeader;
	}

	AckExHeader<W> getAckHeader()
	{
		AckExHeader<W> aethHeader;
		aethHeader.setRawHeader(header);
		return aethHeader;
	}
};

struct ImmDt
{
	ap_uint<32> immdt;
};

struct InvalidateExHeader //IETH
{
	ap_uint<32> r_key;
};

struct psnPkg
{
    mrcOpCode opcode;
	ap_uint<32> val1;
    ap_uint<32> val2;
	ap_uint<8> ctl;

	psnPkg() {}
	psnPkg(mrcOpCode opcode, ap_uint<32> val1, ap_uint<32> val2, ap_uint<8> ctl) 
		: opcode(opcode), val1(val1), val2(val2), ctl(ctl) {}
};

struct rtrPkg
{
	ap_uint<24> r1;
	ap_uint<24> r2;
	ap_uint<4> ctl;

	rtrPkg(ap_uint<24> r1, ap_uint<24> r2, ap_uint<4> ctl) 
		: r1(r1), r2(r2), ctl(ctl) {}
};

template <int WIDTH, int INSTID>
void mrc_transport_protocol(	
	// RX - net module
	hls::stream<ipUdpMeta>&	s_axis_rx_meta,
	hls::stream<net_axis<WIDTH> >& s_axis_rx_data,

	// TX - net module
	hls::stream<ipUdpMeta>&	m_axis_tx_meta,
	hls::stream<net_axis<WIDTH> >& m_axis_tx_data,

	// S(R)Q
	hls::stream<txMeta>& s_axis_sq_meta,

	// ACKs
	hls::stream<ackMeta>& m_axis_rx_ack_meta,
	hls::stream<immMeta>& m_axis_rx_imm_meta,
	hls::stream<qpStateEvent>& m_axis_qp_state, // QP entered ERROR / was set up again (state_table), for the host
	
	// RDMA
	hls::stream<memCmd>& m_axis_mem_write_cmd,
	hls::stream<memCmd>& m_axis_mem_read_cmd,
	hls::stream<net_axis<WIDTH> >& m_axis_mem_write_data,
	hls::stream<net_axis<WIDTH> >& s_axis_mem_read_data,

	// QP
	hls::stream<qpContext>&	s_axis_qp_interface,
	hls::stream<ifConnReq>&	s_axis_qp_conn_interface,

	// Debug
#ifdef DBG_IBV
	hls::stream<psnPkg>& m_axis_dbg_0, 
    hls::stream<psnPkg>& m_axis_dbg_1, 
    hls::stream<psnPkg>& m_axis_dbg_2, 
#endif
	ap_uint<32>& regInvalidPsnDropCount,
    ap_uint<32>& regRetransCount,
	ap_uint<32>& regIbvCountRx,
    ap_uint<32>& regIbvCountTx
);
