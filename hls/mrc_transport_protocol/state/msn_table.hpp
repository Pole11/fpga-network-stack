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

#include "../mrc_transport_protocol.hpp"


struct ifMsnReq
{
	ap_uint<16> qpn;
	ap_uint<32> r_key;
	bool        init; // new connection: reset MSN too. false = update r_key only
	ifMsnReq() {}
	ifMsnReq(ap_uint<16> qpn, ap_uint<32> r_key, bool init)
		:qpn(qpn), r_key(r_key), init(init) {}
};

struct rxMsnReq
{
	ap_uint<16> qpn;
	ap_uint<24> msn;
	ap_uint<64> vaddr;
	ap_uint<32> dma_length;
    ap_uint<1>  lst;
	bool		write;
	rxMsnReq()
		:write(false) {}
	rxMsnReq(ap_uint<16> qpn)
		:qpn(qpn), write(false) {}
	rxMsnReq(ap_uint<16> qpn, ap_uint<24> msn)
			:qpn(qpn), msn(msn), vaddr(0), dma_length(0), lst(0), write(true) {}
	rxMsnReq(ap_uint<16> qpn, ap_uint<24> msn, ap_uint<64> vaddr, ap_uint<32> len, ap_uint<1> lst)
		:qpn(qpn), msn(msn), vaddr(vaddr), dma_length(len), lst(lst), write(true) {}
};

struct txMsnRsp
{
	ap_uint<24>	msn;
	ap_uint<32> r_key;
	txMsnRsp() {}
	txMsnRsp(ap_uint<24> msn, ap_uint<32> r_key)
		:msn(msn), r_key(r_key) {}
};

// per QP: MSN, R_Key and the address and length of the message being received
struct dmaState
{
	ap_uint<24> msn;
	ap_uint<64> vaddr;
	ap_uint<32> dma_length;
	ap_uint<32> r_key;
    ap_uint<1>  lst;
};


template <int INSTID>
void msn_table(hls::stream<rxMsnReq>& rx_rsp_fsm_2_msn_table,
					hls::stream<ap_uint<16> >& tx_hdr_ext_2_msn_table,
					hls::stream<ifMsnReq>& qp_ctrl_2_msn_table,
					hls::stream<dmaState>& msn_table_2_rx_rsp_fsm,
					hls::stream<txMsnRsp>& msn_table_2_tx_hdr_ext);

template <int INSTID = 0>
void msn_table(hls::stream<rxMsnReq>&		rx_rsp_fsm_2_msn_table,
					hls::stream<ap_uint<16> >&	tx_hdr_ext_2_msn_table,
					hls::stream<ifMsnReq>&	qp_ctrl_2_msn_table,
					hls::stream<dmaState>&		msn_table_2_rx_rsp_fsm,
					hls::stream<txMsnRsp>&	msn_table_2_tx_hdr_ext)
{
#pragma HLS PIPELINE II=1
#pragma HLS INLINE off

	static dmaState  msn_table[MAX_QPS];
#if defined( __VITIS_HLS__)
	#pragma HLS bind_storage variable=msn_table type=RAM_2P impl=BRAM
#else
	#pragma HLS RESOURCE variable=msn_table core=RAM_2P_BRAM
#endif

	rxMsnReq rxRequest;
	ifMsnReq ifRequest;
	ap_uint<16> qpn;

	if (!rx_rsp_fsm_2_msn_table.empty())
	{
		rx_rsp_fsm_2_msn_table.read(rxRequest);
		if (rxRequest.write && rxRequest.qpn < MAX_QPS)
		{
			msn_table[rxRequest.qpn].msn = rxRequest.msn;
			msn_table[rxRequest.qpn].vaddr = rxRequest.vaddr;
			msn_table[rxRequest.qpn].dma_length= rxRequest.dma_length;
            msn_table[rxRequest.qpn].lst = rxRequest.lst;
		}
		else if (!rxRequest.write)
		{
			msn_table_2_rx_rsp_fsm.write(dmaState(msn_table[rxRequest.qpn % MAX_QPS]));
		}
	}
	else if (!tx_hdr_ext_2_msn_table.empty())
	{
		tx_hdr_ext_2_msn_table.read(qpn);
		msn_table_2_tx_hdr_ext.write(txMsnRsp(msn_table[qpn % MAX_QPS].msn, msn_table[qpn % MAX_QPS].r_key));
	}
	else if (!qp_ctrl_2_msn_table.empty())
	{
		qp_ctrl_2_msn_table.read(ifRequest);
		std::cout << std::hex << "[msn_table " << INSTID << "]: MSN init " << ifRequest.init << " for qpn " << ifRequest.qpn << std::endl;
		if (ifRequest.qpn < MAX_QPS)
			msn_table[ifRequest.qpn].r_key = ifRequest.r_key;
		if (ifRequest.init && ifRequest.qpn < MAX_QPS)
		{
			msn_table[ifRequest.qpn].msn = 0;
			msn_table[ifRequest.qpn].vaddr = 0;
			msn_table[ifRequest.qpn].dma_length = 0;
			msn_table[ifRequest.qpn].lst = 0;
		}
	}
}
