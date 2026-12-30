#pragma once

#include "../shell_port.hpp"

// Formats of RecoNIC, which are those of the ERNIC IP the engine takes the place of.
// Taken from lib/rdma_api.h and lib/reconic_reg.h of the RecoNIC repository (commit c8b7849)

// One work request in the send queue in memory: struct rdma_wqe_t, 64 bytes. The first field is at the lowest address
struct reconicWqe
{
	ap_uint<16>  wrid;
	ap_uint<16>  reserved;
	ap_uint<64>  laddr;
	ap_uint<32>  length;        // bytes of the whole message, not of a packet
	ap_uint<32>  opcode;        // only [7:0] is used
	ap_uint<64>  remote_offset; // remote address
	ap_uint<32>  r_key;         // per work request. The engine has one remote R_Key per QP (QP_SET_RKEY)
	ap_uint<128> small_payload; // only for SEND, which the engine does not have
	ap_uint<32>  immdt_data;
	ap_uint<96>  reserved_end;

	reconicWqe() {}
	reconicWqe(ap_uint<512> w)
		: wrid(w(15, 0)), reserved(w(31, 16)), laddr(w(95, 32)), length(w(127, 96)), opcode(w(159, 128)), remote_offset(w(223, 160)),
		  r_key(w(255, 224)), small_payload(w(383, 256)), immdt_data(w(415, 384)), reserved_end(w(511, 416)) {}
};

// One entry of the completion queue in memory is 4 bytes. The library reads only the counter CQHEADi, not the entries:
// their layout is in the ERNIC product guide (PG332)
typedef ap_uint<32> reconicCqe;

// The host rang the doorbell of a send queue: work requests up to sq_pi are ready
struct reconicDoorbell
{
	ap_uint<16> qpn;
	ap_uint<32> sq_pi;
	reconicDoorbell() {}
	reconicDoorbell(ap_uint<16> qpn, ap_uint<32> sq_pi) : qpn(qpn), sq_pi(sq_pi) {}
};

// Where the queues of a QP are in memory
struct reconicQueues
{
	ap_uint<16> qpn;
	ap_uint<64> sq_base;
	ap_uint<64> cq_base;
	ap_uint<32> depth;
	reconicQueues() {}
};

// Registers the layer needs, of the first QP: byte offsets from the ERNIC base address
const uint32_t RECONIC_REG_SQBA     = 0x20210; // send queue address, low half
const uint32_t RECONIC_REG_SQBAMSB  = 0x202C8; // high half
const uint32_t RECONIC_REG_CQBA     = 0x20218; // completion queue address, low half
const uint32_t RECONIC_REG_CQBAMSB  = 0x202D0; // high half
const uint32_t RECONIC_REG_CQHEAD   = 0x20230; // completions written, polled by the library
const uint32_t RECONIC_REG_SQPI     = 0x20238; // send queue doorbell
const uint32_t RECONIC_REG_QDEPTH   = 0x2023C; // queue depths
const uint32_t RECONIC_REG_SQPSN    = 0x20240; // first PSN sent
