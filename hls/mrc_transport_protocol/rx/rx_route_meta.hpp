#pragma once

#include "../mrc_transport_protocol.hpp"

// routes the ipUdpMeta of each packet to the WRITE path, the PROBE path or the requestor
// kept separate from rx_route_data so routing data words never waits for UDP metadata
template <int INSTID = 0>
void rx_route_meta(
	stream<ipUdpMeta>&    s_axis_rx_meta,
	stream<rxRoute>&      rx_parse_bth_2_rx_route_meta,
	stream<ipUdpMeta>&    rx_route_meta_2_rx_rsp_length,
	stream<rxUdpInfo>&    rx_route_meta_2_rx_rsp_check,
	stream<ipUdpMeta>&    rx_route_meta_2_rx_rsp_parse_probe,
	stream<ipUdpMeta>&    rx_route_meta_2_rx_req_parse
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	ipUdpMeta meta;
	rxRoute route;

	if (!s_axis_rx_meta.empty() && !rx_parse_bth_2_rx_route_meta.empty())
	{
		s_axis_rx_meta.read(meta);
		rx_parse_bth_2_rx_route_meta.read(route);
		if (route == ROUTE_PROBE)
			rx_route_meta_2_rx_rsp_parse_probe.write(meta);
		else if (route == ROUTE_REQ)
			rx_route_meta_2_rx_req_parse.write(meta);
		else
		{
			rx_route_meta_2_rx_rsp_length.write(meta);
			// TODO: flow label (entropy[31:16]) once ipUdpMeta carries it, 0 until then (7.5.2.1)
			rx_route_meta_2_rx_rsp_check.write(rxUdpInfo(meta.length, meta.their_port, meta.tos(1, 0) == 3, meta.tos(7, 2))); // CE is ECN = 0b11
		}
	}
}
