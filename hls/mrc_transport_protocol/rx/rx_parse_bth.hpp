#pragma once

#include "../mrc_transport_protocol.hpp"

// Parses the BTH of every received packet and tells the two routers where the packet goes:
// WRITEs and PROBEs to the responder, every other control packet to the requestor.
// WRITEs: BTH meta to rx_rsp_check and rx_rsp_parse_meth. PROBEs: QP to rx_rsp_parse_probe.
// Other control packets: BTH meta to rx_req_parse
template <int WIDTH, int INSTID = 0>
void rx_parse_bth(
#ifdef DBG_IBV
	stream<psnPkg>& m_axis_dbg_0,
#endif
	stream<net_axis<WIDTH> >& s_axis_rx_data,
	stream<ibhMeta>& rx_parse_bth_2_rx_rsp_check,           // WRITEs only
	stream<mrcEthMeta>& rx_parse_bth_2_rx_rsp_parse_meth,         // WRITEs only: does it carry a TSETH
	stream<ap_uint<24> >& rx_parse_bth_2_rx_rsp_parse_probe,      // PROBEs only: BTH.dqp
	stream<mrcCtrlBthMeta>& rx_parse_bth_2_rx_req_parse,         // control packets except PROBEs
	stream<rxRoute>& rx_parse_bth_2_rx_route_data,             // every packet
	stream<rxRoute>& rx_parse_bth_2_rx_route_meta,              // every packet
	stream<net_axis<WIDTH> >& rx_parse_bth_2_rx_shift_bth,
	ap_uint<32>& regIbvCountRx
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	static BaseTransportHeader<WIDTH> bth;
	static bool metaWritten = false;
	static ap_uint<32> validRx = 0;

	net_axis<WIDTH> currWord;

	if (!s_axis_rx_data.empty()) {
		s_axis_rx_data.read(currWord);
		bth.parseWord(currWord.data);

		if (bth.isReady()) {
			rx_parse_bth_2_rx_shift_bth.write(currWord);

			if (!metaWritten) {
				mrcOpCode opCode = bth.getOpCode();
				rxRoute route = ROUTE_WRITE; // unknown opcodes too, rx_rsp_check drops them
				if (opCode == MRC_PROBE_REQ)
					route = ROUTE_PROBE;
				else if (checkIfMrcCtrl(opCode))
					route = ROUTE_REQ;
				std::cout << "[rx_parse_bth " << INSTID << "]: s_axis_rx_data psn " << std::hex << bth.getPsn() << std::endl;

				rx_parse_bth_2_rx_route_data.write(route);
				rx_parse_bth_2_rx_route_meta.write(route);
				if (route == ROUTE_PROBE)
				{
					rx_parse_bth_2_rx_rsp_parse_probe.write(bth.getDstQP());
				}
				else if (route == ROUTE_REQ)
				{
					// ACK/SACK/NACK/EP: dqp and psn have an opcode-dependent meaning (Table 7-6),
					// these packets never go through the RC PSN checks of rx_rsp_check
					rx_parse_bth_2_rx_req_parse.write(mrcCtrlBthMeta(opCode, bth.getPartitionKey(), bth.getDstQP(), bth.getPsn(),
					                                 bth.getAckReq(), bth.getRtx()));
				}
				else
				{
					ibhMeta m(opCode, bth.getPartitionKey(), bth.getDstQP(), bth.getPsn(), true, bth.getAckReq(), bth.getRtx(), bth.getTs());
					m.padCnt = bth.getPadCnt();
					rx_parse_bth_2_rx_rsp_check.write(m);
					rx_parse_bth_2_rx_rsp_parse_meth.write(mrcEthMeta(opCode, bth.getTs(), bth.getDstQP()(15, 0)));
				}
				metaWritten = true;

				validRx++;
				regIbvCountRx = validRx;

				std::cout << "[rx_parse_bth " << INSTID << "]: process IBH opcode: " << opCode << (route != ROUTE_WRITE ? " (ctrl)" : "") << std::endl;
			}
		}

		if (currWord.last) {
			bth.clear();
			metaWritten = false;

#ifdef DBG_IBV
		m_axis_dbg_0.write(psnPkg(bth.getOpCode(), bth.getPsn(), bth.getDstQP(), currWord.last));
#endif
		}
	}
}
