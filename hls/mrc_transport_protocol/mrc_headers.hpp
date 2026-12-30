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

#include "mrc_config.hpp"

// Wire formats of the MRC packets (OCP MRC 1.0).
// Byte b of a header is header(8b+7, 8b). Multi-byte fields are big-endian and are read with reverse().

typedef enum {
	MRC_RDMA_WRITE_FIRST    = 0xC6,
	MRC_RDMA_WRITE_MIDDLE   = 0xC7,
	MRC_RDMA_WRITE_LAST     = 0xC8,
	MRC_RDMA_WRITE_LAST_IMM = 0xC9,
	MRC_RDMA_WRITE_ONLY     = 0xCA,
	MRC_RDMA_WRITE_ONLY_IMM = 0xCB,
	MRC_ACK                 = 0xD1,
	MRC_EP_REQ              = 0xD8,
	MRC_EP_RSP              = 0xD9,
	MRC_SACK                = 0xDC,
	MRC_NACK                = 0xDD,
	MRC_PROBE_REQ           = 0xDE,
	MRC_READ_CPL            = 0xD0, // never on the wire: completion opcode of a flushed READ in Coyote
} mrcOpCode;

// Opcode classes, in mrc_headers.cpp
bool checkIfResponse(mrcOpCode code);   // ACK
bool checkIfWrite(mrcOpCode code);      // any WRITE
bool checkIfRethHeader(mrcOpCode code); // carries a RETH (every WRITE)
bool checkIfMrcRequest(mrcOpCode code); // carries a METH (every WRITE)
bool checkIfMrcCtrl(mrcOpCode code);    // control packet: ACK, SACK, NACK, PROBE, EP_REQ, EP_RSP
bool checkIfImmDt(mrcOpCode code);      // WRITE with immediate

// 24-bit PSN arithmetic, safe across the wrap at 2^24.
// a is at or before b when b - a (mod 2^24) < 2^23
inline bool mrcPsnLE(ap_uint<24> a, ap_uint<24> b)
{
#pragma HLS inline
	ap_uint<24> d = b - a;
	return d < 0x800000;
}

inline bool mrcPsnLT(ap_uint<24> a, ap_uint<24> b)
{
#pragma HLS inline
	return (a != b) && mrcPsnLE(a, b);
}

// BTH, 12 bytes
//   byte 0      opcode
//   byte 1      solicited event, migration, pad count [5:4], transport version
//   bytes 2-3   partition key
//   byte 4      rsvd, rtx [5], ts [4] (MRC)
//   bytes 5-7   destination QP
//   byte 8      ack request [7]
//   bytes 9-11  PSN
template <int W>
class BaseTransportHeader : public packetHeader<W, BTH_SIZE> {
	using packetHeader<W, BTH_SIZE>::header;

public:
	BaseTransportHeader() {}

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

// RETH, 16 bytes: virtual address (8), R_Key (4), DMA length (4)
template <int W>
class RdmaExHeader : public packetHeader<W, RETH_SIZE>
{
	using packetHeader<W, RETH_SIZE>::header;

public:
	RdmaExHeader() {}

	void setVirtualAddress(ap_uint<64> addr)
	{
		header(63, 0) = reverse(addr);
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

// AETH syndrome bits [6:5]. In MRC the credit field of an ACK is always 0x1F (6.4)
typedef enum { AETH_ACK = 0x0, AETH_RNR_NAK = 0x1, AETH_RESERVED = 0x2, AETH_NAK = 0x3 } aethType;

// AETH syndrome bits [4:0] when the type is AETH_NAK
typedef enum {
	AETH_NAK_PSN_SEQ_ERR    = 0x0, // not used by MRC
	AETH_NAK_INVALID_REQ    = 0x1, // too many WriteIMM in flight (Table 6-15)
	AETH_NAK_REMOTE_ACCESS  = 0x2, // R_Key or memory region violation
	AETH_NAK_REMOTE_OP_ERR  = 0x3, // resources unavailable (Table 6-15)
	AETH_NAK_INVALID_RD_REQ = 0x4
} aethNakCode;

// AETH, 4 bytes: syndrome (1), MSN (3)
template <int W>
class AckExHeader : public packetHeader<W, AETH_SIZE>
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

// MRC headers of one WRITE: METH and TSETH (parsed by rx_rsp_parse_meth) and ImmDt (parsed by rx_rsp_parse_reth)
struct mrcExt
{
	bool        hasMeth;
	ap_uint<16> rqmsn;
	ap_uint<16> msn;
	bool        hasTseth;
	ap_uint<16> txTimestamp;
	bool        tsr;
	bool        hasImmDt;
	ap_uint<32> immDt;
	mrcExt() : hasMeth(false), rqmsn(0), msn(0), hasTseth(false), txTimestamp(0), tsr(false),
	           hasImmDt(false), immDt(0) {}
	// bytes these headers take on the wire, used to compute the payload length
	ap_uint<4> length() const { return (hasMeth ? 4 : 0) + (hasTseth ? 4 : 0) + (hasImmDt ? 4 : 0); }
};

// Raw RETH or AETH, plus the parsed MRC headers (METH, TSETH, ImmDt) of a WRITE
template <int W>
class ExHeader: public packetHeader<W, RETH_SIZE>
{
	using packetHeader<W, RETH_SIZE>::header;

public:

	mrcExt mrc;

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

// MRC control headers (chapter 7). All control packets are [BTH][header], without payload

const uint32_t SETH_SIZE         = 224;                       // 28 B, Table 7-14 without CC_STATE
const uint32_t CC_STATE_SIZE     = 64;                        //  8 B, Table 7-12
const uint32_t SACK_SIZE         = SETH_SIZE + CC_STATE_SIZE; // 36 B, SETH is always followed by CC_STATE
const uint32_t NETH_SIZE         = 160;                       // 20 B, Table 7-16
const uint32_t PETH_SIZE         = 128;                       // 16 B, Table 7-18
const uint32_t ERTH_SIZE         = 128;                       // 16 B, Table 7-20
const uint32_t EETH_SIZE         = 288;                       // 36 B, Table 7-22
const uint32_t MRC_CTRL_HDR_SIZE = 288;                       // largest of the above

// The raw control header buffer must hold the largest control header
static_assert(MRC_CTRL_HDR_SIZE >= SACK_SIZE, "MRC_CTRL_HDR_SIZE too small for SETH+CC_STATE");
static_assert(MRC_CTRL_HDR_SIZE >= NETH_SIZE, "MRC_CTRL_HDR_SIZE too small for NETH");
static_assert(MRC_CTRL_HDR_SIZE >= PETH_SIZE, "MRC_CTRL_HDR_SIZE too small for PETH");
static_assert(MRC_CTRL_HDR_SIZE >= ERTH_SIZE, "MRC_CTRL_HDR_SIZE too small for ERTH");
static_assert(MRC_CTRL_HDR_SIZE >= EETH_SIZE, "MRC_CTRL_HDR_SIZE too small for EETH");
static_assert(MRC_CTRL_HDR_SIZE >= AETH_SIZE, "MRC_CTRL_HDR_SIZE too small for AETH");

// SETH.m (Table 7-15)
typedef enum {
	SACK_M_NONE        = 0x0,
	SACK_M_SKIP        = 0x1, // ECN marked, skip this path once
	SACK_M_ALWAYS_SKIP = 0x2  // bad path
} mrcSackMark;

// NETH.nack_reason (Table 7-17)
typedef enum {
	NACK_TRIMMED         = 0x01,
	NACK_TRIMMED_LASTHOP = 0x02,
	NACK_NO_BITMAP       = 0x06,
	NACK_NO_PKT_BUFFER   = 0x07,
	NACK_NO_RESOURCE     = 0x0A,
	NACK_PSN_OOR_WINDOW  = 0x0B,
	NACK_UNEXP_EVENT     = 0x19
} mrcNackReason;

// ERTH.op / EETH.op (Tables 7-21, 7-23)
typedef enum {
	EP_OP_PORT_STATUS = 0x0,
	EP_OP_EV_PROBE    = 0x1
} mrcEpOp;

const ap_uint<4>  MRC_CC_TYPE_DEFAULT = 0x0; // CC_STATE layout of Table 7-12
const ap_uint<4>  MRC_CC_TYPE_TS      = 0x2; // NETH: only tx_timestamp (Table 7-17)
const ap_uint<4>  MRC_FTYPE_TS        = 0x1; // ftype when tx_timestamp is carried
const ap_uint<24> MRC_EV_PROBE_DQP    = 0x2; // BTH.dqp of EV probes (Table 7-6)

// Bytes each control header occupies on the wire (0 = not a control opcode)
inline ap_uint<6> mrcCtrlHeaderBytes(mrcOpCode op)
{
#pragma HLS inline
	switch (op)
	{
    case MRC_ACK:       return AETH_SIZE / 8;
	case MRC_SACK:      return SACK_SIZE / 8;
	case MRC_NACK:      return NETH_SIZE / 8;
	case MRC_PROBE_REQ: return PETH_SIZE / 8;
	case MRC_EP_REQ:    return ERTH_SIZE / 8;
	case MRC_EP_RSP:    return EETH_SIZE / 8;
	default:            return 0;
	}
}

// Byte accessors: b = byte offset inside the header, i = bit inside the byte (7 = MSB)
template <int N> inline ap_uint<8>  mrcGet8 (ap_uint<N>& h, int b) { return h(8*b+7, 8*b); }
template <int N> inline ap_uint<16> mrcGet16(ap_uint<N>& h, int b) { return reverse((ap_uint<16>) h(8*b+15, 8*b)); }
template <int N> inline ap_uint<24> mrcGet24(ap_uint<N>& h, int b) { return reverse((ap_uint<24>) h(8*b+23, 8*b)); }
template <int N> inline ap_uint<32> mrcGet32(ap_uint<N>& h, int b) { return reverse((ap_uint<32>) h(8*b+31, 8*b)); }
template <int N> inline ap_uint<64> mrcGet64(ap_uint<N>& h, int b) { return reverse((ap_uint<64>) h(8*b+63, 8*b)); }
template <int N> inline bool        mrcGetBit(ap_uint<N>& h, int b, int i) { return h[8*b+i]; }
template <int N> inline void mrcSet8 (ap_uint<N>& h, int b, ap_uint<8>  v) { h(8*b+7,  8*b) = v; }
template <int N> inline void mrcSet16(ap_uint<N>& h, int b, ap_uint<16> v) { h(8*b+15, 8*b) = reverse(v); }
template <int N> inline void mrcSet24(ap_uint<N>& h, int b, ap_uint<24> v) { h(8*b+23, 8*b) = reverse(v); }
template <int N> inline void mrcSet32(ap_uint<N>& h, int b, ap_uint<32> v) { h(8*b+31, 8*b) = reverse(v); }
template <int N> inline void mrcSet64(ap_uint<N>& h, int b, ap_uint<64> v) { h(8*b+63, 8*b) = reverse(v); }

// Request headers (6.2.2): everything between the BTH and the payload of a WRITE. SIZE = MRC_REQ_HDR_SIZE or
// MRC_REQ_IMM_HDR_SIZE
//
//  0-1  RQMSN              2-3 MSN                                       METH  (Table 6-9)
//  4-5  tx_timestamp       6 tsr[7] ...   7 ...ftype[3:0]                TSETH (Table 6-7), only with MRC_TX_TSETH
//  r+0  va (8)  r+8 r_key (4)  r+12 dmalen (4)                           RETH  (Table 6-5), r = 4 or 8
//  r+16 ImmDt (4)                                                        only for *_IMM
template <int W, int SIZE>
class MrcReqExHeader : public packetHeader<W, SIZE>
{
	using packetHeader<W, SIZE>::header;
	static const int RETH_B = (METH_SIZE + MRC_TX_TSETH_SIZE) / 8;

public:
	MrcReqExHeader() {}

	// reserved fields are left at 0: call setRawHeader(0) first
	void setMeth(ap_uint<16> rqmsn, ap_uint<16> msn) { mrcSet16(header, 0, rqmsn); mrcSet16(header, 2, msn); }
	void setTseth(ap_uint<16> ts, ap_uint<1> tsr)
	{
#if MRC_TX_TSETH
		mrcSet16(header, 4, ts);
		mrcSet8 (header, 6, (tsr, ap_uint<7>(0)));
		mrcSet8 (header, 7, (ap_uint<4>(0), MRC_FTYPE_TS));
#endif
	}
	void setReth(ap_uint<64> va, ap_uint<32> rkey, ap_uint<32> dmaLen)
	{
		mrcSet64(header, RETH_B, va);
		mrcSet32(header, RETH_B + 8, rkey);
		mrcSet32(header, RETH_B + 12, dmaLen);
	}
	void setImmDt(ap_uint<32> imm)
	{
		if (SIZE >= (int) MRC_REQ_IMM_HDR_SIZE)
			mrcSet32(header, RETH_B + 16, imm);
	}
};

// SETH + CC_STATE (opcode 0xDC), 36 bytes
//
//  0-1  type[15:12] nh[11:7] m[6:5] r r r pr[1] r
//  2-3  ack_psn_offset (signed) / probe_id when pr=1
//  4-7  entropy
//  8-9  spdcid          10-11 dpdcid
//  12   res             13-15 cack_psn
//  16   cc_type[7:4] cc_fl[3:0]
//  17   mpr             18-19 sack_offset (signed)
//  20-27 sack_bitmap[63:0]
//  28-35 CC_STATE: 28-29 tx_timestamp, 30-31 r|ooo_count[14:0], 32 r_c|rcv_cwnd_pen[6:0], 33-35 rcvd_bytes
//
// Table 7-15 lists an extra "res 6" before cc_type that does not fit the 32-bit row of the
// figure (Table 7-14). This layout follows the figure.
template <int W>
class SackExHeader : public packetHeader<W, SACK_SIZE>
{
	using packetHeader<W, SACK_SIZE>::header;

public:
	SackExHeader() {}

	ap_uint<2>  getMark()            { return mrcGet16(header, 0)(6, 5); }
	bool        isProbeResponse()    { return mrcGet16(header, 0)[1]; }
	ap_int<16>  getAckPsnOffset()    { return (ap_int<16>) mrcGet16(header, 2); }
	ap_uint<16> getProbeId()         { return mrcGet16(header, 2); } // same field, valid when pr=1
	ap_uint<32> getEntropy()         { return mrcGet32(header, 4); }
	ap_uint<16> getSpdcid()          { return mrcGet16(header, 8); }
	ap_uint<16> getDpdcid()          { return mrcGet16(header, 10); }
	ap_uint<24> getCackPsn()         { return mrcGet24(header, 13); }
	ap_uint<4>  getCcType()          { return mrcGet8(header, 16)(7, 4); }
	ap_uint<4>  getCcFlags()         { return mrcGet8(header, 16)(3, 0); }
	ap_uint<8>  getMpr()             { return mrcGet8(header, 17); }
	ap_int<16>  getSackOffset()      { return (ap_int<16>) mrcGet16(header, 18); }
	ap_uint<64> getSackBitmap()      { return mrcGet64(header, 20); }

	// ack_psn = cack_psn + ack_psn_offset, sack base = cack_psn + sack_offset (both mod 2^24)
	ap_uint<24> getAckPsn()          { ap_int<24> o = getAckPsnOffset(); return getCackPsn() + (ap_uint<24>) o; }
	ap_uint<24> getSackBasePsn()     { ap_int<24> o = getSackOffset();   return getCackPsn() + (ap_uint<24>) o; }

	// CC_STATE, layout valid for cc_type == MRC_CC_TYPE_DEFAULT
	ap_uint<64> getRawCcState()      { return header(SACK_SIZE-1, SETH_SIZE); }
	ap_uint<16> getCcTxTimestamp()   { return mrcGet16(header, 28); }
	ap_uint<15> getOooCount()        { return mrcGet16(header, 30)(14, 0); }
	bool        getRestoreCwnd()     { return mrcGetBit(header, 32, 7); }
	ap_uint<7>  getRcvCwndPenalty()  { return mrcGet8(header, 32)(6, 0); }
	ap_uint<24> getRcvdBytes()       { return mrcGet24(header, 33); } // 256 B units

	// reserved fields are left at 0: call setRawHeader(0) first
	void setMarkAndPr(ap_uint<2> m, bool pr)  { mrcSet16(header, 0, ((ap_uint<16>) m << 5) | ((ap_uint<16>) pr << 1)); }
	void setAckPsnOffset(ap_uint<16> o)        { mrcSet16(header, 2, o); }
	void setEntropy(ap_uint<32> e)             { mrcSet32(header, 4, e); }
	void setPdcids(ap_uint<16> sp, ap_uint<16> dp) { mrcSet16(header, 8, sp); mrcSet16(header, 10, dp); }
	void setCackPsn(ap_uint<24> psn)           { mrcSet24(header, 13, psn); }
	void setCc(ap_uint<4> type, ap_uint<4> fl) { mrcSet8(header, 16, (type, fl)); }
	void setMpr(ap_uint<8> mpr)                { mrcSet8(header, 17, mpr); }
	void setSackOffset(ap_uint<16> o)          { mrcSet16(header, 18, o); }
	void setSackBitmap(ap_uint<64> b)          { mrcSet64(header, 20, b); }
	// CC_STATE for cc_type == MRC_CC_TYPE_DEFAULT (Table 7-13)
	void setCcState(ap_uint<16> ts, ap_uint<15> ooo, bool restore, ap_uint<7> pen, ap_uint<24> rcvd)
	{
		mrcSet16(header, 28, ts);
		mrcSet16(header, 30, (ap_uint<1>(0), ooo));
		mrcSet8 (header, 32, (ap_uint<1>(restore), pen));
		mrcSet24(header, 33, rcvd);
	}
};

// NETH (opcode 0xDD), 20 bytes
//
//  0-1  type nh reserved     2 nack_reason     3 vendor_info
//  4-7  entropy
//  8-9  spdcid               10-11 dpdcid
//  12   res                  13-15 nack_psn
//  16   cc_type[7:4] cc_fl[3:0]   17 reserved  18-19 tx_timestamp
//
// the UDP length of a NACK carries the length of the trimmed packet (7.5.5.6),
// not the length of the NACK itself.
template <int W>
class NackExHeader : public packetHeader<W, NETH_SIZE>
{
	using packetHeader<W, NETH_SIZE>::header;

public:
	NackExHeader() {}

	ap_uint<8>  getNackReason()  { return mrcGet8(header, 2); }
	ap_uint<8>  getVendorInfo()  { return mrcGet8(header, 3); }
	ap_uint<32> getEntropy()     { return mrcGet32(header, 4); }
	ap_uint<16> getSpdcid()      { return mrcGet16(header, 8); }
	ap_uint<16> getDpdcid()      { return mrcGet16(header, 10); }
	ap_uint<24> getNackPsn()     { return mrcGet24(header, 13); }
	ap_uint<4>  getCcType()      { return mrcGet8(header, 16)(7, 4); }
	ap_uint<4>  getCcFlags()     { return mrcGet8(header, 16)(3, 0); }
	ap_uint<16> getTxTimestamp() { return mrcGet16(header, 18); }

	// reserved fields are left at 0: call setRawHeader(0) first
	void setNackReason(ap_uint<8> r)               { mrcSet8(header, 2, r); }
	void setEntropy(ap_uint<32> e)                 { mrcSet32(header, 4, e); }
	void setPdcids(ap_uint<16> sp, ap_uint<16> dp) { mrcSet16(header, 8, sp); mrcSet16(header, 10, dp); }
	void setNackPsn(ap_uint<24> psn)               { mrcSet24(header, 13, psn); }
	void setCc(ap_uint<4> type, ap_uint<4> fl)     { mrcSet8(header, 16, (type, fl)); }
	void setTxTimestamp(ap_uint<16> ts)            { mrcSet16(header, 18, ts); }
};

// PETH (opcode 0xDE), 16 bytes
//
//  0-1  type nh reserved     2 reserved        3 vendor_info
//  4-5  probe_id             6-7 reserved
//  8-9  spdcid               10-11 dpdcid
//  12-13 tx_timestamp        14 tsr[7] ...     15 ...ftype[3:0]
template <int W>
class ProbeExHeader : public packetHeader<W, PETH_SIZE>
{
	using packetHeader<W, PETH_SIZE>::header;

public:
	ProbeExHeader() {}

	ap_uint<8>  getVendorInfo()  { return mrcGet8(header, 3); }
	ap_uint<16> getProbeId()     { return mrcGet16(header, 4); }
	ap_uint<16> getSpdcid()      { return mrcGet16(header, 8); }
	ap_uint<16> getDpdcid()      { return mrcGet16(header, 10); }
	ap_uint<16> getTxTimestamp() { return mrcGet16(header, 12); }
	bool        getTsr()         { return mrcGetBit(header, 14, 7); }
	ap_uint<4>  getFtype()       { return mrcGet8(header, 15)(3, 0); }
	bool        hasTimestamp()   { return getFtype() == MRC_FTYPE_TS; }
};

// ERTH (opcode 0xD8), 16 bytes
//
//  0-1  type nh reserved op[1:0]   2 reserved   3 vendor_info
//  4-7  port_status_mask
//  8-11 reserved
//  12-13 tx_timestamp        14 tsr[7] ...     15 ...ftype[3:0]
template <int W>
class EpReqExHeader : public packetHeader<W, ERTH_SIZE>
{
	using packetHeader<W, ERTH_SIZE>::header;

public:
	EpReqExHeader() {}

	ap_uint<2>  getOp()             { return mrcGet16(header, 0)(1, 0); }
	ap_uint<8>  getVendorInfo()     { return mrcGet8(header, 3); }
	ap_uint<32> getPortStatusMask() { return mrcGet32(header, 4); } // only for EP_OP_PORT_STATUS
	ap_uint<16> getTxTimestamp()    { return mrcGet16(header, 12); }
	bool        getTsr()            { return mrcGetBit(header, 14, 7); }
	ap_uint<4>  getFtype()          { return mrcGet8(header, 15)(3, 0); }
	bool        hasTimestamp()      { return getFtype() == MRC_FTYPE_TS; }
};

// EETH (opcode 0xD9), 36 bytes
//
//  0-1  type[15:12] nh[11:7] r[6:4] op[3:2] r[1:0]    2-3 reserved
//  4-27 reserved
//  28-29 tx_timestamp        30-31 reserved
//  32-35 reserved
//
// Table 7-23 lists "reserved 3, op 2" and stops there; the figure (Table 7-22) shows an
// extra 2-bit "r" after op, which places op at [3:2]. This layout follows the figure.
template <int W>
class EpRspExHeader : public packetHeader<W, EETH_SIZE>
{
	using packetHeader<W, EETH_SIZE>::header;

public:
	EpRspExHeader() {}

	ap_uint<2>  getOp()          { return mrcGet16(header, 0)(3, 2); }
	ap_uint<16> getTxTimestamp() { return mrcGet16(header, 28); }
};

// sackEvent already contains computed values, so that TX only has to serialize them (didn't want to add another port to state table in the end)

// SETH.mpr is in units of 128 packets (7.5.2). Sent only by a QP with Dynamic MPR, the others send 0 (7.5.4)
const ap_uint<8> MRC_MPR_FIELD = MRC_MPR / 128;
static_assert(MRC_MPR % 128 == 0, "SETH.mpr cannot express MRC_MPR");
