#pragma once

#include "../../mrc_transport_protocol.hpp"

// Joins the UDP length and the extension header of each WRITE with the decision of rx_rsp_check.
// Only packets whose payload is written go on to rx_rsp_fsm
template <int WIDTH, int INSTID = 0>
void rx_rsp_length(
	stream<ipUdpMeta>&        input,
	stream<ExHeader<WIDTH> >& exHeaderInput,
	stream<fwdPolicy>&        dropMetaIn,
	stream<ap_uint<16> >&     exh_lengthFifo,
	stream<ExHeader<WIDTH> >& exHeaderOutput
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	ipUdpMeta meta;
	ExHeader<WIDTH> header;
	fwdPolicy policy;

	if (!input.empty() && !exHeaderInput.empty() && !dropMetaIn.empty())
	{
		input.read(meta);
		exHeaderInput.read(header);
		dropMetaIn.read(policy);
		if (!policy.isDrop && !policy.ackOnly)
		{
			exh_lengthFifo.write(meta.length);
			exHeaderOutput.write(header);
		}
	}
}
