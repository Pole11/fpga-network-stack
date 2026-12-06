/************************************************
 * MRC control-plane extension headers (OCP MRC 1.0, chapter 7)
 *
 *   0xDC  Reliability SACK           SETH + CC_STATE   (7.5.5.4, 7.5.5.5)
 *   0xDD  Reliability NACK           NETH              (7.5.5.6)
 *   0xDE  Reliability PROBE Request  PETH              (7.5.5.7)
 *   0xD8  Endpoint Request           ERTH              (7.5.6.1)
 *   0xD9  Endpoint Response          EETH              (7.5.6.2)
 *
 * All of them are header-only packets: [BTH][xETH] and nothing else (no payload).
 *
 * Wire convention (same as the rest of the stack):
 *   byte b of a header lives in header(8b+7, 8b), bit 7 of a byte is the first bit on the wire,
 *   multi-byte fields are big-endian and are read with reverse().
 *   Sub-byte fields that straddle a byte boundary are extracted from the big-endian 16-bit value
 *   (e.g. the first two bytes: type[15:12] nh[11:7] ...), which matches the spec drawings.
 ************************************************/
#pragma once

#include "mrc_transport_protocol.hpp"

// ------------------------------------------------------------------------------------------------
// Sizes (bits)
// ------------------------------------------------------------------------------------------------
const uint32_t SETH_SIZE         = 224;                       // 28 B, Table 7-14 without CC_STATE
const uint32_t CC_STATE_SIZE     = 64;                        //  8 B, Table 7-12
const uint32_t SACK_SIZE         = SETH_SIZE + CC_STATE_SIZE; // 36 B, SETH is always followed by CC_STATE
const uint32_t NETH_SIZE         = 160;                       // 20 B, Table 7-16
const uint32_t PETH_SIZE         = 128;                       // 16 B, Table 7-18
const uint32_t ERTH_SIZE         = 128;                       // 16 B, Table 7-20
const uint32_t EETH_SIZE         = 288;                       // 36 B, Table 7-22
const uint32_t MRC_CTRL_HDR_SIZE = 288;                       // largest of the above

// thanks claude for this check
static_assert(MRC_CTRL_HDR_SIZE >= SACK_SIZE, "MRC_CTRL_HDR_SIZE too small for SETH+CC_STATE");
static_assert(MRC_CTRL_HDR_SIZE >= NETH_SIZE, "MRC_CTRL_HDR_SIZE too small for NETH");
static_assert(MRC_CTRL_HDR_SIZE >= PETH_SIZE, "MRC_CTRL_HDR_SIZE too small for PETH");
static_assert(MRC_CTRL_HDR_SIZE >= ERTH_SIZE, "MRC_CTRL_HDR_SIZE too small for ERTH");
static_assert(MRC_CTRL_HDR_SIZE >= EETH_SIZE, "MRC_CTRL_HDR_SIZE too small for EETH");
static_assert(MRC_CTRL_HDR_SIZE >= AETH_SIZE, "MRC_CTRL_HDR_SIZE too small for AETH");

// ------------------------------------------------------------------------------------------------
// Field encodings
// ------------------------------------------------------------------------------------------------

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
// Requestor NACK retry limit (Table 7-3: "If max retries reached, QP enters Error state").
// Per QP, reset whenever unack_psn advances.
const ap_uint<3> MRC_REQ_MAX_RETRIES = 7;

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

// ------------------------------------------------------------------------------------------------
// Byte accessors (b = byte offset inside the header, i = bit inside the byte, 7 = MSB)
// ------------------------------------------------------------------------------------------------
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

// ------------------------------------------------------------------------------------------------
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
// NOTE: Table 7-15 lists an extra "res 6" before cc_type that does not fit the 32-bit row of the
// figure (Table 7-14). This layout follows the figure.
// ------------------------------------------------------------------------------------------------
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

// ------------------------------------------------------------------------------------------------
// NETH (opcode 0xDD), 20 bytes
//
//  0-1  type nh reserved     2 nack_reason     3 vendor_info
//  4-7  entropy
//  8-9  spdcid               10-11 dpdcid
//  12   res                  13-15 nack_psn
//  16   cc_type[7:4] cc_fl[3:0]   17 reserved  18-19 tx_timestamp
//
// NOTE: the UDP length of a NACK carries the length of the trimmed packet (7.5.5.6),
// not the length of the NACK itself.
// ------------------------------------------------------------------------------------------------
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

// ------------------------------------------------------------------------------------------------
// PETH (opcode 0xDE), 16 bytes
//
//  0-1  type nh reserved     2 reserved        3 vendor_info
//  4-5  probe_id             6-7 reserved
//  8-9  spdcid               10-11 dpdcid
//  12-13 tx_timestamp        14 tsr[7] ...     15 ...ftype[3:0]
// ------------------------------------------------------------------------------------------------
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

// ------------------------------------------------------------------------------------------------
// ERTH (opcode 0xD8), 16 bytes
//
//  0-1  type nh reserved op[1:0]   2 reserved   3 vendor_info
//  4-7  port_status_mask
//  8-11 reserved
//  12-13 tx_timestamp        14 tsr[7] ...     15 ...ftype[3:0]
// ------------------------------------------------------------------------------------------------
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

// ------------------------------------------------------------------------------------------------
// EETH (opcode 0xD9), 36 bytes
//
//  0-1  type[15:12] nh[11:7] r[6:4] op[3:2] r[1:0]    2-3 reserved
//  4-27 reserved
//  28-29 tx_timestamp        30-31 reserved
//  32-35 reserved
//
// NOTE: Table 7-23 lists "reserved 3, op 2" and stops there; the figure (Table 7-22) shows an
// extra 2-bit "r" after op, which places op at [3:2]. This layout follows the figure.
// ------------------------------------------------------------------------------------------------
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
	sackEvent() : entropy(0), m(SACK_M_NONE), pr(false), rtx(false), txTimestamp(0) {}
};

// one NACK of the responder (7.5.3), fields already final like sackEvent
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

const ap_uint<8> MRC_MPR_FIELD = MRC_MPR / 128; // SETH.mpr, units of 128 packets (7.5.2)
static_assert(MRC_MPR % 128 == 0, "SETH.mpr cannot express MRC_MPR");

// ------------------------------------------------------------------------------------------------
// rx_process_ibh -> rx_process_ctrl: BTH fields of a control packet
//
// Meaning of dest_qp / psn depends on the opcode (Table 7-6):
//   ACK       dqp = requestor QP, psn = acked psn (RC, step B) / cack_psn (MRC, step C)
//   SACK      dqp = requestor QP, psn = cack_psn
//   NACK      dqp = requestor QP, psn = psn of the packet that triggered the NACK
//   PROBE     dqp = peer QP,      psn not consumed
//   EP REQ/RSP dqp = 0x2,         psn[15:0] = requestor-private probe id (reflected in the response)
// ------------------------------------------------------------------------------------------------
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

// ------------------------------------------------------------------------------------------------
// rx_process_ctrl -> rx_ctrl_fsm: one fully parsed control packet
//
// The header is kept raw (like ExHeader does for RETH/AETH) and typed views are built on demand,
// so a single FIFO carries every control header type.
// ------------------------------------------------------------------------------------------------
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
	ProbeExHeader<W> getProbeHeader()
	{
		ProbeExHeader<W> h;
		h.setRawHeader((ap_uint<PETH_SIZE>) raw(PETH_SIZE-1, 0));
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