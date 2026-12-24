#pragma once

#include "../mrc_transport_protocol.hpp"

// Parses the BTH of every received packet and tells the two routers if it is a control packet.
// WRITEs: BTH meta to rx_rsp_check and rx_rsp_parse_meth. Control packets: BTH meta to rx_req_parse
template <int WIDTH, int INSTID = 0>
void rx_parse_bth(
#ifdef DBG_IBV
	stream<psnPkg>& m_axis_dbg,
#endif
	stream<net_axis<WIDTH> >& input,
	stream<ibhMeta>& rspCheckMetaOut,           // WRITEs only
	stream<mrcEthMeta>& rspMethMetaOut,         // WRITEs only: does it carry a TSETH
	stream<mrcCtrlBthMeta>& reqMetaOut,         // control packets only
	stream<bool>& isCtrlDataOut,                // every packet, true = control
	stream<bool>& isCtrlUdpOut,                 // every packet, true = control
	stream<net_axis<WIDTH> >& forwardInputOut,
	ap_uint<32>& regIbvCountRx
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	static BaseTransportHeader<WIDTH> bth;
	static bool metaWritten = false;
	static ap_uint<32> validRx = 0;

	net_axis<WIDTH> currWord;

	if (!input.empty()) {
		input.read(currWord);
		bth.parseWord(currWord.data);

		if (bth.isReady()) {
			forwardInputOut.write(currWord);

			if (!metaWritten) {
				mrcOpCode opCode = bth.getOpCode();
				bool isCtrl = checkIfMrcCtrl(opCode);
				std::cout << "[rx_parse_bth " << INSTID << "]: input psn " << std::hex << bth.getPsn() << std::endl;

				isCtrlDataOut.write(isCtrl);
				isCtrlUdpOut.write(isCtrl);
				if (isCtrl)
				{
					// SACK/NACK/PROBE/EP: dqp and psn have an opcode-dependent meaning (Table 7-6),
					// these packets never go through the RC PSN checks of rx_rsp_check
					reqMetaOut.write(mrcCtrlBthMeta(opCode, bth.getPartitionKey(), bth.getDstQP(), bth.getPsn(),
					                                 bth.getAckReq(), bth.getRtx()));
				}
				else
				{
					ibhMeta m(opCode, bth.getPartitionKey(), bth.getDstQP(), bth.getPsn(), true, bth.getAckReq(), bth.getRtx(), bth.getTs());
					m.padCnt = bth.getPadCnt();
					rspCheckMetaOut.write(m);
					rspMethMetaOut.write(mrcEthMeta(opCode, bth.getTs(), bth.getDstQP()(15, 0)));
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
		m_axis_dbg.write(psnPkg(bth.getOpCode(), bth.getPsn(), bth.getDstQP(), currWord.last));
#endif
		}
	}
}
