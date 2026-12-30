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

#include "mrc_headers.hpp"

// Types of the streams between the engine and its porting layer (shells/).
// Nothing here depends on a shell: each porting layer translates its own formats to and from these types.
// ifConnReq, immMeta, qpStateEvent and psnPkg go to Coyote as they are, and their field order is the bit layout
// Coyote reads: do not reorder their fields.
// README.md describes every engine stream.

// QP states (IBTA). MRC uses RESET, READY_SEND (RTS) and ERROR
typedef enum {RESET, INIT, READY_RECV, READY_SEND, SQ_ERROR, ERROR} qpState;

// Bits that belong to the porting layer. The engine never looks at them: it copies them from a work request
// into its completion and into its memory read commands
typedef ap_uint<16> userTag;

// s_axis_sq_meta: one work request, a WRITE packet to send
struct workReq
{
	mrcOpCode   op_code; // MRC_RDMA_WRITE_*
	ap_uint<16> qpn;
	ap_uint<1>  lst;     // copied into the completion
	ap_uint<64> laddr;   // local address of the payload
	ap_uint<64> raddr;   // remote address
	ap_uint<32> len;     // payload bytes of this packet
	ap_uint<32> msgLen;  // bytes of the whole message, read only on a FIRST
	ap_uint<32> imm;     // immediate data, read only on a LAST or ONLY with immediate
	userTag     user;

	workReq() : op_code(MRC_RDMA_WRITE_ONLY) {}
	workReq(mrcOpCode op, ap_uint<16> qpn, ap_uint<1> lst, ap_uint<64> laddr, ap_uint<64> raddr, ap_uint<32> len, ap_uint<32> msgLen, ap_uint<32> imm, userTag user)
		: op_code(op), qpn(qpn), lst(lst), laddr(laddr), raddr(raddr), len(len), msgLen(msgLen), imm(imm), user(user) {}
};

// m_axis_rx_ack_meta: completion of a work request, in posted order
struct workCpl
{
	ap_uint<16> qpn;
	ap_uint<1>  lst;  // from the work request
	ap_uint<1>  err;  // completed in error: the request failed or was flushed because the QP is in ERROR
	userTag     user; // from the work request

	workCpl() {}
	workCpl(ap_uint<16> qpn, ap_uint<1> lst, ap_uint<1> err, userTag user) : qpn(qpn), lst(lst), err(err), user(user) {}
};

// m_axis_rx_imm_meta: a received WRITE with immediate is complete (6.3.2)
struct immMeta
{
	ap_uint<16> qpn;
	ap_uint<32> imm;
	ap_uint<1>  last;   // last ImmDt released by its packet: it belongs to the memWriteCmd with lst = 1 of that packet
	ap_uint<1>  nodata; // released by a zero-length WRITE: there is no memWriteCmd, so no write completion comes for it

	immMeta() {}
	immMeta(ap_uint<16> qpn, ap_uint<32> imm, ap_uint<1> last, ap_uint<1> nodata = 0)
		: qpn(qpn), imm(imm), last(last), nodata(nodata) {}
};

// m_axis_qp_state: a QP entered ERROR, or was set up again
struct qpStateEvent
{
	ap_uint<16> qpn;
	bool        error; // true: the QP entered ERROR. false: the QP was set up again
	qpStateEvent() {}
	qpStateEvent(ap_uint<16> qpn, bool error) : qpn(qpn), error(error) {}
};

// m_axis_mem_read_cmd: read the payload of a packet to send
struct memReadCmd
{
	mrcOpCode   op_code;
	ap_uint<16> qpn;
	ap_uint<1>  lst;     // last packet of the message
	ap_uint<64> addr;
	ap_uint<32> len;
	bool        retrans; // true: the packet is sent again
	userTag     user;    // from the work request

	memReadCmd() {}
	memReadCmd(mrcOpCode op, ap_uint<16> qpn, ap_uint<1> lst, ap_uint<64> addr, ap_uint<32> len, bool retrans, userTag user)
		: op_code(op), qpn(qpn), lst(lst), addr(addr), len(len), retrans(retrans), user(user) {}
};

// m_axis_mem_write_cmd: write the payload of a received packet
struct memWriteCmd
{
	mrcOpCode   op_code;
	ap_uint<16> qpn;
	ap_uint<1>  lst;     // this packet completes WRITEs with immediate, see immMeta.last
	ap_uint<64> addr;
	ap_uint<32> len;

	memWriteCmd() {}
	memWriteCmd(mrcOpCode op, ap_uint<16> qpn, ap_uint<1> lst, ap_uint<64> addr, ap_uint<32> len)
		: op_code(op), qpn(qpn), lst(lst), addr(addr), len(len) {}
};

// s_axis_qp_interface: one QP command. The comment of each command lists the qpCmd fields it uses
typedef enum {
	QP_SETUP,          // new connection: remote_psn, local_psn, key (remote R_Key). Clears both memory regions
	QP_SET_RKEY,       // remote R_Key: key
	QP_SET_REMOTE_PSN, // next PSN sent: remote_psn
	QP_POST_RECV,      // more receive WQEs are posted: count
	QP_MR_SET_KEY,     // key the peer must put in the RETH: key
	QP_MR_SET_REGION,  // memory region for received WRITEs: base, len
	QP_LMR_SET_REGION, // local source buffer for sent WRITEs: base, len
	QP_SET_ACK_TIMEOUT,// Local ACK Timeout (Table 7-1): ackTimeout, linearRetries, expRetries
	QP_SET_DYNAMIC_MPR // Dynamic MPR (7.5.4): dynMpr, true only if both peers support it. Off after QP_SETUP
} qpCmdType;

struct qpCmd
{
	qpCmdType   type;
	ap_uint<24> qpn;
	ap_uint<24> remote_psn;
	ap_uint<24> local_psn;
	ap_uint<32> key;
	ap_uint<32> count;
	ap_uint<48> base;
	ap_uint<32> len;
	ap_uint<5>  ackTimeout;
	ap_uint<3>  linearRetries;
	ap_uint<5>  expRetries;
	bool        dynMpr;

	qpCmd() {}
	qpCmd(qpCmdType type, ap_uint<24> qpn)
		: type(type), qpn(qpn), remote_psn(0), local_psn(0), key(0), count(0), base(0), len(0),
		  ackTimeout(0), linearRetries(0), expRetries(0), dynMpr(false) {}
};

// s_axis_qp_conn_interface: where the replies and requests of a QP go
struct ifConnReq
{
	ap_uint<16> qpn;
	ap_uint<24> remote_qpn;
	ap_uint<128> remote_ip_address;
	ap_uint<16> remote_udp_port;
	ifConnReq() {}
	ifConnReq(ap_uint<16> qpn, ap_uint<24> remote_qpn, ap_uint<128> remote_ip_address, ap_uint<16> remote_udp_port)
				:qpn(qpn), remote_qpn(remote_qpn), remote_ip_address(remote_ip_address), remote_udp_port(remote_udp_port) {}
};

// m_axis_dbg_0/1/2: debug values of the RX path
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
