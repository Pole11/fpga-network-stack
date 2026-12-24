#pragma once

#include "../../mrc_transport_protocol.hpp"

// Joins the UDP length and the extension header of each WRITE with the decision of rx_rsp_check.
// Only packets whose payload is written go on to rx_rsp_fsm
template <int WIDTH, int INSTID = 0>
void rx_rsp_length(
	stream<ipUdpMeta>&        rx_route_meta_2_rx_rsp_length,
	stream<ExHeader<WIDTH> >& rx_rsp_parse_reth_2_rx_rsp_length,
	stream<fwdPolicy>&        rx_rsp_check_2_rx_rsp_length,
	stream<ap_uint<16> >&     rx_rsp_length_2_rx_rsp_fsm_len,
	stream<ExHeader<WIDTH> >& rx_rsp_length_2_rx_rsp_fsm_hdr
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	ipUdpMeta meta;
	ExHeader<WIDTH> header;
	fwdPolicy policy;

	if (!rx_route_meta_2_rx_rsp_length.empty() && !rx_rsp_parse_reth_2_rx_rsp_length.empty() && !rx_rsp_check_2_rx_rsp_length.empty())
	{
		rx_route_meta_2_rx_rsp_length.read(meta);
		rx_rsp_parse_reth_2_rx_rsp_length.read(header);
		rx_rsp_check_2_rx_rsp_length.read(policy);
		if (!policy.isDrop && !policy.ackOnly)
		{
			rx_rsp_length_2_rx_rsp_fsm_len.write(meta.length);
			rx_rsp_length_2_rx_rsp_fsm_hdr.write(header);
		}
	}
}
