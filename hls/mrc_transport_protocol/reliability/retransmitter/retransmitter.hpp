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

#include "../../mrc_transport_protocol.hpp"

#include "retransmitter_types.hpp"
#include "retrans_pointer_table.hpp"
#include "retrans_meta_table.hpp"
#include "process_retransmissions.hpp"
#include "freelist_handler.hpp"

// Keeps the WRITE packets that are sent and not yet acknowledged, per QP.
// Releases them on ACK (and completes their work requests), and sends them again on NACK or timeout
template <int INSTID = 0>
void retransmitter(
	stream<retransUpdate>&	rx_req_fsm_2_retransmitter_upd,
    stream<retransRdInit>&  retransmitter_2_rx_req_out,
	stream<retransmission>& rx_req_fsm_2_retransmitter_req,
	stream<retransmission>& transport_timer_2_retransmitter,
	stream<retransEntry>&	retrans_insert_merge_2_retransmitter,
	stream<retransEvent>&	retransmitter_2_tx_req_wqe,
	stream<qpStateEvent>&	tx_req_wqe_2_retransmitter
) {
#pragma HLS INLINE

	static stream<pointerReq>				process_retransmissions_2_retrans_pointer_table_req("process_retransmissions_2_retrans_pointer_table_req");
	static stream<pointerUpdate>			process_retransmissions_2_retrans_pointer_table_upd("process_retransmissions_2_retrans_pointer_table_upd");
	static stream<retransPointerEntry> 		retrans_pointer_table_2_process_retransmissions("retrans_pointer_table_2_process_retransmissions");
	#pragma HLS STREAM depth=2 variable=process_retransmissions_2_retrans_pointer_table_req
	#pragma HLS STREAM depth=2 variable=process_retransmissions_2_retrans_pointer_table_upd
	#pragma HLS STREAM depth=2 variable=retrans_pointer_table_2_process_retransmissions

	static stream<retransMetaReq>				process_retransmissions_2_retrans_meta_table("process_retransmissions_2_retrans_meta_table");
	static stream<retransMetaEntry>			retrans_meta_table_2_process_retransmissions("retrans_meta_table_2_process_retransmissions");
	#pragma HLS STREAM depth=2 variable=process_retransmissions_2_retrans_meta_table
	#pragma HLS STREAM depth=2 variable=retrans_meta_table_2_process_retransmissions

	static stream<ap_uint<16> > freelist_handler_2_process_retransmissions("freelist_handler_2_process_retransmissions");
	#pragma HLS STREAM depth=META_TABLE_SIZE variable=freelist_handler_2_process_retransmissions
	static stream<ap_uint<16> > process_retransmissions_2_freelist_handler("process_retransmissions_2_freelist_handler");
	#pragma HLS STREAM depth=2 variable=process_retransmissions_2_freelist_handler

	freelist_handler<INSTID>(process_retransmissions_2_freelist_handler, freelist_handler_2_process_retransmissions);

	retrans_pointer_table<INSTID>(process_retransmissions_2_retrans_pointer_table_req, process_retransmissions_2_retrans_pointer_table_upd, retrans_pointer_table_2_process_retransmissions);

	retrans_meta_table<INSTID>( process_retransmissions_2_retrans_meta_table,
						retrans_meta_table_2_process_retransmissions);

	process_retransmissions<INSTID>(
		rx_req_fsm_2_retransmitter_upd,
        retransmitter_2_rx_req_out,
		rx_req_fsm_2_retransmitter_req,
		transport_timer_2_retransmitter,
		retrans_insert_merge_2_retransmitter,
		process_retransmissions_2_retrans_pointer_table_req,
		process_retransmissions_2_retrans_pointer_table_upd,
		retrans_pointer_table_2_process_retransmissions,
		process_retransmissions_2_retrans_meta_table,
		retrans_meta_table_2_process_retransmissions,
		freelist_handler_2_process_retransmissions,
		process_retransmissions_2_freelist_handler,
		retransmitter_2_tx_req_wqe,
		tx_req_wqe_2_retransmitter
	);
}
