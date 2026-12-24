#pragma once

#include "../mrc_transport_protocol.hpp"

// routes the ipUdpMeta of each packet to the data path or the control path
// kept separate from rx_route_data so routing data words never waits for UDP metadata
template <int INSTID = 0>
void rx_route_meta(
	stream<ipUdpMeta>&    input,
	stream<bool>&         splitIn,
	stream<ipUdpMeta>&    dataOut,
	stream<rxUdpInfo>&    dataInfoOut,
	stream<ipUdpMeta>&    ctrlOut
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	ipUdpMeta meta;
	bool toCtrl;

	if (!input.empty() && !splitIn.empty())
	{
		input.read(meta);
		splitIn.read(toCtrl);
		if (toCtrl)
			ctrlOut.write(meta);
		else
		{
			dataOut.write(meta);
			// TODO: flow label (entropy[31:16]) once ipUdpMeta carries it, 0 until then (7.5.2.1)
			dataInfoOut.write(rxUdpInfo(meta.length, meta.their_port, meta.tos(1, 0) == 3, meta.tos(7, 2))); // CE is ECN = 0b11
		}
	}
}
