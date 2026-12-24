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

// per QP: where its packets go
struct connTableEntry
{
	ap_uint<24> remote_qpn;
	ap_uint<128> remote_ip_address;
	ap_uint<16> remote_udp_port;
};

template <int INSTID>
void conn_table(	hls::stream<ap_uint<16> >&	txSched_req,
						hls::stream<ifConnReq>&		connIn,
						hls::stream<connTableEntry>&	txOutMeta_rsp,
						hls::stream<ap_uint<16> >&	txExt_req,	// tx_hdr_ext: remote QPN of a SACK
						hls::stream<ap_uint<24> >&	txExt_rsp);


template <int INSTID>
void conn_table(	hls::stream<ap_uint<16> >&	txSched_req,
						hls::stream<ifConnReq>&		connIn,
						hls::stream<connTableEntry>&	txOutMeta_rsp,
						hls::stream<ap_uint<16> >&	txExt_req,
						hls::stream<ap_uint<24> >&	txExt_rsp)
{
#pragma HLS PIPELINE II=1
#pragma HLS INLINE off

	static connTableEntry conn_table[MAX_QPS];

	ap_uint<16> txRequest;
	ifConnReq ifRequest;

	if (!txSched_req.empty())
	{
		txSched_req.read(txRequest);
		txOutMeta_rsp.write(conn_table[txRequest % MAX_QPS]);
	}
	else if (!connIn.empty())
	{
		connIn.read(ifRequest);
		if (ifRequest.qpn < MAX_QPS)
		{
			conn_table[ifRequest.qpn].remote_qpn = ifRequest.remote_qpn;
			conn_table[ifRequest.qpn].remote_ip_address = ifRequest.remote_ip_address;
			conn_table[ifRequest.qpn].remote_udp_port = ifRequest.remote_udp_port;
		}
	}
	else if (!txExt_req.empty())
	{
		txExt_req.read(txRequest);
		txExt_rsp.write(conn_table[txRequest % MAX_QPS].remote_qpn);
	}
}
