#pragma once

#include "../../mrc_transport_protocol.hpp"

// Joins the tail of lo and the head of hi, dropping the first 4 bytes of lo (METH),
// or 8 bytes (METH + TSETH) when hasTseth. Example with 64-bit words and no TSETH:
//   lo:  M0 M1 M2 M3 R0 R1 R2 R3
//   hi:  R4 R5 R6 R7 R8 R9 Ra Rb
//   out: R0 R1 R2 R3 R4 R5 R6 R7
template <int W>
net_axis<W> mrcJoin(net_axis<W>& lo, net_axis<W>& hi, bool hasTseth)
{
#pragma HLS inline
	net_axis<W> w;
	if (hasTseth)
	{
		w.data = (hi.data(63, 0), lo.data(W-1, 64));
		w.keep = (hi.keep(7, 0),  lo.keep(W/8-1, 8));
	}
	else
	{
		w.data = (hi.data(31, 0), lo.data(W-1, 32));
		w.keep = (hi.keep(3, 0),  lo.keep(W/8-1, 4));
	}
	w.last = 0;
	return w;
}

// Parses the METH (and the TSETH if BTH.ts) of each WRITE and removes those 4 or 8 bytes,
// so that rx_rsp_parse_reth sees the RETH at byte 0. The input starts right after the BTH.
// Requires WIDTH >= 64 (METH + TSETH = 8 bytes)
template <int WIDTH, int INSTID = 0>
void rx_rsp_parse_meth(
	stream<net_axis<WIDTH> >& rx_route_data_2_rx_rsp_parse_meth,
	stream<mrcEthMeta>&       rx_parse_bth_2_rx_rsp_parse_meth,
	stream<exhOpMeta>&        rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta,
	stream<net_axis<WIDTH> >& rx_rsp_parse_meth_2_rx_rsp_parse_reth_data
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType {META, FIRST, BODY, REMAINDER};
	static fsmStateType state = META;
	static mrcOpCode     opCode;
	static bool         hasTseth;
	static ap_uint<4>   offset;      // bytes to strip: 0, 4 or 8
	static ap_uint<16>  qpn;
	static net_axis<WIDTH> prevWord;

	mrcEthMeta      inMeta;
	net_axis<WIDTH> currWord;
	net_axis<WIDTH> sendWord;
	net_axis<WIDTH> emptyWord;
	emptyWord.data = 0;
	emptyWord.keep = 0;
	emptyWord.last = 0;

	switch (state)
	{
	case META: // obtain the correct offest (4 or 8)
		if (!rx_parse_bth_2_rx_rsp_parse_meth.empty())
		{
			rx_parse_bth_2_rx_rsp_parse_meth.read(inMeta);
			opCode   = inMeta.op_code;
			qpn      = inMeta.qpn;
			hasTseth = inMeta.req && inMeta.ts; // ts is only meaningful on requests
			offset   = inMeta.req ? (hasTseth ? 8 : 4) : 0;
			state    = FIRST;

			std::cout << "[rx_rsp_parse_meth " << INSTID << "] offset:" << offset << std::endl;
		}
		break;

	case FIRST:
		if (!rx_route_data_2_rx_rsp_parse_meth.empty())
		{
			rx_route_data_2_rx_rsp_parse_meth.read(currWord);
			DBG_WORD("STRIP MRC headers IN", currWord);

			exhOpMeta out;
			out.op_code = opCode;
			out.qpn     = qpn;
			if (offset != 0)
			{
				// METH: bytes 0-1 RQMSN, bytes 2-3 MSN (big-endian on the wire). Every WRITE carries one
				out.mrc.hasMeth = true;
				out.mrc.rqmsn = reverse((ap_uint<16>) currWord.data(15, 0));
				out.mrc.msn   = reverse((ap_uint<16>) currWord.data(31, 16));
				if (hasTseth)
				{
					// TSETH: bytes 4-5 tx_timestamp, byte 6 bit 7 = tsr
					out.mrc.hasTseth    = true;
					out.mrc.txTimestamp = reverse((ap_uint<16>) currWord.data(47, 32));
					out.mrc.tsr         = currWord.data[55];
				}
			}
			rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.write(out);

			if (offset == 0)                      // not an MRC request: pass through
			{
				rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.write(currWord);
				state = currWord.last ? META : BODY;
				// we just read one word, and we must not remove anything, simply forward the packet
			}
			else if (currWord.last)               // whole packet in one word
			{
				sendWord = mrcJoin(currWord, emptyWord, hasTseth);
				sendWord.last = 1;
				rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.write(sendWord);
				DBG_WORD("STRIP MRC headers OUT", sendWord);
				state = META;
				// we must remove the first 4 bytes of the METH header
				// but there is no following packet to borrow bits from
				// so add an empty word in the end and drop the first
				// "offset" Bytes
				// this should never happen because the bus word is like 512, but can change
			}
			else                                  // hold it, the next word completes the output
			{
				prevWord = currWord;
				state = BODY;
				// the next word to borrow bits from hasn't arrived yet
			}
		}
		break;

	case BODY:
		if (!rx_route_data_2_rx_rsp_parse_meth.empty())
		{
			rx_route_data_2_rx_rsp_parse_meth.read(currWord);
			DBG_WORD("STRIP MRC headers IN", currWord);
			if (offset == 0)
			{
				// propagate word as is
				rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.write(currWord);
				if (currWord.last)
					state = META;
			}
			else
			{
				sendWord = mrcJoin(prevWord, currWord, hasTseth);
				if (currWord.last)
				{
					// bytes of currWord beyond 'offset' don't fit and need one more output word
					// bool remainder = hasTseth
					// 		? (currWord.keep(WIDTH/8-1, 8) != 0)
                    //       	: (currWord.keep(WIDTH/8-1, 4) != 0);
					// you probably don't need to read all keep values, 1 is enough
					bool remainder = hasTseth ? currWord.keep[8] : currWord.keep[4];
					sendWord.last = !remainder;
					state = remainder ? REMAINDER : META;
				}
				DBG_WORD("STRIP MRC headers OUT", sendWord);
				rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.write(sendWord);
				prevWord = currWord;
			}
		}
		break;

	case REMAINDER:
		sendWord = mrcJoin(prevWord, emptyWord, hasTseth);
		sendWord.last = 1;
		rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.write(sendWord);
		DBG_WORD("STRIP MRC headers OUT", sendWord);
		state = META;
		break;
	}
}
