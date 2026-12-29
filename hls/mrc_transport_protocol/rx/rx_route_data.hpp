#pragma once

#include "../mrc_transport_protocol.hpp"

// routes the words of each packet to the WRITE path, the PROBE path or the requestor
// input starts right after the BTH (output of the BTH shifter)
template <int WIDTH, int INSTID = 0>
void rx_route_data(
	stream<net_axis<WIDTH> >& rx_shift_bth_2_rx_route_data,
	stream<rxRoute>&          rx_parse_bth_2_rx_route_data,
	stream<net_axis<WIDTH> >& rx_route_data_2_rx_rsp_parse_meth,
	stream<net_axis<WIDTH> >& rx_route_data_2_rx_rsp_parse_probe,
	stream<net_axis<WIDTH> >& rx_route_data_2_rx_req_parse
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType {META, FWD};
	static fsmStateType state = META;
	static rxRoute route = ROUTE_WRITE;

	net_axis<WIDTH> currWord;

	switch (state)
	{
	case META:
		if (!rx_parse_bth_2_rx_route_data.empty())
		{
			rx_parse_bth_2_rx_route_data.read(route);
			state = FWD;
		}
		break;
	case FWD:
		if (!rx_shift_bth_2_rx_route_data.empty())
		{
			rx_shift_bth_2_rx_route_data.read(currWord);
			if (route == ROUTE_PROBE)
				rx_route_data_2_rx_rsp_parse_probe.write(currWord);
			else if (route == ROUTE_REQ)
				rx_route_data_2_rx_req_parse.write(currWord);
			else
				rx_route_data_2_rx_rsp_parse_meth.write(currWord);
			if (currWord.last)
				state = META;
		}
		break;
	}
}
