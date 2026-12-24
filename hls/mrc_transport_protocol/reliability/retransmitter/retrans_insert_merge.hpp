#pragma once

#include "../../mrc_transport_protocol.hpp"
#include "retransmitter_types.hpp"

void retrans_insert_merge(
	stream<retransMeta>&		tx_hdr_bth_2_retrans_insert_merge,
	stream<retransAddrLen>&		tx_req_wqe_2_retrans_insert_merge,
	stream<retransEntry>&		retrans_insert_merge_2_retransmitter
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	retransMeta meta;
	retransAddrLen addrlen;

	if (!tx_hdr_bth_2_retrans_insert_merge.empty() && !tx_req_wqe_2_retrans_insert_merge.empty())
	{
		tx_hdr_bth_2_retrans_insert_merge.read(meta);
		tx_req_wqe_2_retrans_insert_merge.read(addrlen);
		retrans_insert_merge_2_retransmitter.write(retransEntry(meta, addrlen));
	}
}
