#pragma once

#include "../../mrc_transport_protocol.hpp"

// Parses the PETH of each PROBE and asks rx_rsp_check to answer it with a SACK.
// A PROBE that is too short for its header is dropped
template <int WIDTH, int INSTID = 0>
void rx_rsp_parse_probe(
	stream<net_axis<WIDTH> >& rx_route_data_2_rx_rsp_parse_probe,   // packet without BTH: it starts with the PETH
	stream<ap_uint<24> >&     rx_parse_bth_2_rx_rsp_parse_probe,    // BTH.dqp
	stream<ipUdpMeta>&        rx_route_meta_2_rx_rsp_parse_probe,
	stream<probeEvent>&       rx_rsp_parse_probe_2_rx_rsp_check
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType {META, HEADER, DRAIN};
	static fsmStateType state = META;

	static ProbeExHeader<WIDTH> peth;
	static ap_uint<24> qpn;
	static ipUdpMeta   udp;

	net_axis<WIDTH> currWord;

	switch (state)
	{
	case META:
		if (!rx_parse_bth_2_rx_rsp_parse_probe.empty() && !rx_route_meta_2_rx_rsp_parse_probe.empty())
		{
			rx_parse_bth_2_rx_rsp_parse_probe.read(qpn);
			rx_route_meta_2_rx_rsp_parse_probe.read(udp);
			peth.clear();
			peth.setRawHeader(0); // a packet cut short must not carry the bytes of the previous one
			state = HEADER;
		}
		break;

	case HEADER:
		if (!rx_route_data_2_rx_rsp_parse_probe.empty())
		{
			rx_route_data_2_rx_rsp_parse_probe.read(currWord);
			peth.parseWord(currWord.data);

			if (peth.isReady() || currWord.last)
			{
				// UDP(8) + BTH(12) + PETH + ICRC(4)
				if (udp.length >= 8 + 12 + PETH_SIZE / 8 + 4)
				{
					// TODO: flow label in entropy[31:16] once ipUdpMeta carries it (7.5.2.1)
					rx_rsp_parse_probe_2_rx_rsp_check.write(probeEvent(qpn, peth.getProbeId(), udp.their_port,
					                                                   peth.hasTimestamp() ? peth.getTxTimestamp() : (ap_uint<16>) 0));
				}
				else
				{
					// TODO: count malformed control packets (register) and drop
					std::cout << "[rx_rsp_parse_probe " << INSTID << "]: short probe, udp length " << std::dec << udp.length << ", dropped" << std::endl;
				}
				state = currWord.last ? META : DRAIN;
			}
		}
		break;

	case DRAIN: // anything after the header (there should be nothing) is discarded
		if (!rx_route_data_2_rx_rsp_parse_probe.empty())
		{
			rx_route_data_2_rx_rsp_parse_probe.read(currWord);
			if (currWord.last)
				state = META;
		}
		break;
	}
}
