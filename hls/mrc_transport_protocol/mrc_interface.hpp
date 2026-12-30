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

// Types of the streams between the engine and the outside (Coyote).
// Their field order is the bit layout seen by the Coyote shell: do not reorder the fields.
// README.md describes every engine stream.

// QP states (IBTA). MRC uses RESET, READY_SEND (RTS) and ERROR
typedef enum {RESET, INIT, READY_RECV, READY_SEND, SQ_ERROR, ERROR} qpState;

// s_axis_qp_interface: one QP command.
// virtual_address selects the command, the other fields are its arguments (see the QP_CMD_ values below)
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

// QP commands, selected by qpContext.virtual_address. Any other value is a full QP setup:
// state = newState, PSNs = remote_psn / local_psn, R_Key = r_key, memory regions cleared.
// POST_RECV and the MR commands match the QP_CONTEXT_* defines of the Coyote software (cDefs.hpp)
const uint64_t QP_CMD_SET_RKEY       = 0xDEADBEEF; // R_Key = r_key
const uint64_t QP_CMD_SET_REMOTE_PSN = 0xFEEDBEEF; // remote PSN = remote_psn
const uint64_t QP_CMD_POST_RECV      = 0xCAFEBEEF; // r_key more receive WQEs are posted
const uint64_t QP_CMD_MR_SET_KEY     = 0xBEEFC0DE; // memory region key = r_key
const uint64_t QP_CMD_MR_SET_REGION  = 0xBEEFF00D; // memory region base = {remote_psn, local_psn}, length = r_key
const uint64_t QP_CMD_LMR_SET_REGION = 0xBEEF10CA; // local source buffer base = {remote_psn, local_psn}, length = r_key
const uint64_t QP_CMD_SET_ACK_TIMEOUT = 0xBEEF7140; // Local ACK Timeout (Table 7-1): r_key[4:0] timeout, r_key[7:5] linear, r_key[12:8] exponential retries
const uint64_t QP_CMD_SET_DYNAMIC_MPR = 0xBEEFD1A9; // Dynamic MPR (7.5.4): r_key[0] = 1 if both peers support it, 0 otherwise. Off after a full setup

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

// s_axis_sq_meta: one work request (an RDMA WRITE) posted by the host
struct txMeta
{
	mrcOpCode 	 op_code;
	ap_uint<16>  qpn;   // Coyote: vFPGA id and process id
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

// m_axis_rx_ack_meta: completion of a work request, in posted order
struct ackMeta
{
    mrcOpCode   op_code;
	ap_uint<16> qpn;
    ap_uint<1> host;
    ap_uint<4> dst;
    ap_uint<2> strm;
    ap_uint<1> lst;
    ap_uint<1> err;  // completed in error: the request failed or was flushed because the QP is in ERROR

	ackMeta() {}
	ackMeta(mrcOpCode op_code, ap_uint<16> qpn, ap_uint<1> host, ap_uint<4> dst, ap_uint<2> strm, ap_uint<1> lst, ap_uint<1> err = 0)
		: op_code(op_code), qpn(qpn), host(host), dst(dst), strm(strm),  lst(lst), err(err) {}
};

// m_axis_rx_imm_meta: a received WRITE with immediate is complete (6.3.2)
struct immMeta
{
	ap_uint<16> qpn;
	ap_uint<32> imm;
	ap_uint<1>  last;   // last ImmDt released by its packet: it belongs to the memCmd with lst = 1 of that packet
	ap_uint<1>  nodata; // released by a zero-length WRITE: there is no memCmd, so no write completion comes for it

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

// Values of the memCmd fields lst, actv and host
typedef enum {
	PKG_NF = 0,   // lst: not the last command of the transfer
	PKG_F = 1     // lst: last command of the transfer
} pkgCtlType;

typedef enum {
	PKG_R = 0,    // actv: retransmission
    PKG_NR = 1    // actv: first transmission
} pkgRetransType;

typedef enum {
	PKG_INT = 0,  // host: card memory
	PKG_HOST = 1  // host: host memory
} pkgHostType;

// m_axis_mem_read_cmd and m_axis_mem_write_cmd: one memory transfer.
// dst and strm are Coyote routing fields, taken from address bits [51:48] and [53:52]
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
