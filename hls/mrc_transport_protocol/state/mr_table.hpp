#pragma once

#include "../mrc_transport_protocol.hpp"


// local memory region of a QP, the target of the remote Writes it accepts (Table 6-14 R_Key Violation, 6.2.2.2 MR boundary checks)
// valid = false: no region registered, nothing is checked
struct mrEntry
{
	bool        valid;
	ap_uint<32> key;   // local r_key the peer must put in RETH.r_key
	ap_uint<48> base;  // first byte of the region (virtual address)
	ap_uint<32> len;   // bytes in the region
	mrEntry() : valid(false), key(0), base(0), len(0) {}
};

typedef enum { MR_CLEAR = 0, MR_SET_KEY = 1, MR_SET_REGION = 2 } mrOp;

// qp_ctrl -> mr_table
struct ifMrReq
{
	ap_uint<16> qpn;
	ap_uint<2>  op;    // mrOp
	ap_uint<48> base;  // MR_SET_REGION
	ap_uint<32> value; // MR_SET_KEY: key, MR_SET_REGION: len
	ifMrReq() {}
	ifMrReq(ap_uint<16> qpn, mrOp op, ap_uint<48> base = 0, ap_uint<32> value = 0)
		: qpn(qpn), op(op), base(base), value(value) {}
};

// one lookup per request: the requester is rx_rsp_parse_reth for KIND 0 (mr_table) and tx_req_wqe for KIND 1 (lmr_table).
// Configuration from qp_ctrl
// KIND 0: region remote Writes go to (key + bounds). KIND 1: local source buffer of the QP's Writes (bounds only, key unused)
template <int INSTID = 0, int KIND = 0>
void mr_table(
	hls::stream<ap_uint<16> >& requester_2_mr_table,
	hls::stream<mrEntry>&      mr_table_2_requester,
	hls::stream<ifMrReq>&      qp_ctrl_2_mr_table
) {
#pragma HLS PIPELINE II=1
#pragma HLS INLINE off

	static mrEntry mr_table[MAX_QPS];
#if defined( __VITIS_HLS__)
	#pragma HLS bind_storage variable=mr_table type=RAM_2P impl=BRAM
#else
	#pragma HLS RESOURCE variable=mr_table core=RAM_2P_BRAM
#endif

	ap_uint<16> qpn;
	ifMrReq upd;

	if (!requester_2_mr_table.empty())
	{
		requester_2_mr_table.read(qpn);
		mr_table_2_requester.write(qpn < MAX_QPS ? mr_table[qpn % MAX_QPS] : mrEntry());
	}
	else if (!qp_ctrl_2_mr_table.empty())
	{
		qp_ctrl_2_mr_table.read(upd);
		std::cout << std::hex << "[mr_table " << INSTID << "." << KIND << "]: qpn " << upd.qpn << " op " << upd.op
		          << " base " << upd.base << " value " << upd.value << std::dec << std::endl;
		if (upd.qpn >= MAX_QPS)
		{
			// no such QP: ignored, it must not alias QP qpn % MAX_QPS
		}
		else if (upd.op == MR_CLEAR)
		{
			mr_table[upd.qpn].valid = false;
			mr_table[upd.qpn].key   = 0;
		}
		else if (upd.op == MR_SET_KEY)
		{
			mr_table[upd.qpn].key = upd.value;
		}
		else if (upd.op == MR_SET_REGION)
		{
			mr_table[upd.qpn].base  = upd.base;
			mr_table[upd.qpn].len   = upd.value;
			mr_table[upd.qpn].valid = true;
		}
	}
}
