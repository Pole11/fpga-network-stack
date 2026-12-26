#pragma once

#include "../mrc_transport_protocol.hpp"

// Parses the BTH of every received packet and tells the two routers if it is a control packet.
// WRITEs: BTH meta to rx_rsp_check and rx_rsp_parse_meth. Control packets: BTH meta to rx_ctrl_parse
template <int WIDTH, int INSTID = 0>
void rx_parse_bth(
#ifdef DBG_IBV
	stream<psnPkg>& m_axis_dbg_0,
#endif
	stream<net_axis<WIDTH> >& s_axis_rx_data,
	stream<ibhMeta>& rx_parse_bth_2_rx_rsp_check,           // WRITEs only
	stream<mrcEthMeta>& rx_parse_bth_2_rx_rsp_parse_meth,         // WRITEs only: does it carry a TSETH
	stream<mrcCtrlBthMeta>& rx_parse_bth_2_rx_ctrl_parse,         // control packets only
	stream<bool>& rx_parse_bth_2_rx_route_data,                // every packet, true = control
	stream<bool>& rx_parse_bth_2_rx_route_meta,                 // every packet, true = control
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
				bool isCtrl = checkIfMrcCtrl(opCode);
				std::cout << "[rx_parse_bth " << INSTID << "]: s_axis_rx_data psn " << std::hex << bth.getPsn() << std::endl;

				rx_parse_bth_2_rx_route_data.write(isCtrl);
				rx_parse_bth_2_rx_route_meta.write(isCtrl);
				if (isCtrl)
				{
					// SACK/NACK/PROBE/EP: dqp and psn have an opcode-dependent meaning (Table 7-6),
					// these packets never go through the RC PSN checks of rx_rsp_check
					rx_parse_bth_2_rx_ctrl_parse.write(mrcCtrlBthMeta(opCode, bth.getPartitionKey(), bth.getDstQP(), bth.getPsn(),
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

				std::cout << "[rx_parse_bth " << INSTID << "]: process IBH opcode: " << opCode << (isCtrl ? " (ctrl)" : "") << std::endl;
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
