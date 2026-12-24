#pragma once

#include "../../mrc_transport_protocol.hpp"

// Sends the payload words of each WRITE to the shifter that removes its RETH (or RETH + ImmDt),
// or drops them when there is nothing to write
template <int WIDTH, int INSTID = 0>
void rx_rsp_payload_split(
	stream<pkgSplit>& metaIn,
	stream<net_axis<WIDTH> >& input,
	stream<net_axis<WIDTH> >& rethShiftOut,
	stream<net_axis<WIDTH> >& rethImmShiftOut,
	stream<net_axis<WIDTH> >& noShiftOut
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType {META, PKG};
	static fsmStateType rep_state = META;
	static pkgSplit meta;

	net_axis<WIDTH> currWord;

	switch (rep_state)
	{
	case META:
		if (!metaIn.empty())
		{
			metaIn.read(meta);
			rep_state = PKG;
		}
		break;
	case PKG:
		if (!input.empty())
		{
			input.read(currWord);

			if (meta.drop)                           // zero-length Write: nothing goes to memory
			{
			}
			else if (checkIfImmDt(meta.op_code))          // RETH + ImmDt: 20 bytes
			{
				rethImmShiftOut.write(currWord);
			}
			else if (checkIfRethHeader(meta.op_code)) // RETH: 16 bytes
			{
				rethShiftOut.write(currWord);
			}
			else
			{
				noShiftOut.write(currWord);
			}

			if (currWord.last)
			{
				rep_state = META;
			}
		}
		break;
	}
}
