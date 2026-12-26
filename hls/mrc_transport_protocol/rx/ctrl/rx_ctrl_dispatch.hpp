#pragma once

#include "../../mrc_transport_protocol.hpp"

// Sends each control packet where it is handled: ACK, SACK and NACK to rx_req_fsm, PROBE to rx_rsp_check.
// EP packets are only printed. It reads rx_ctrl_parse_2_rx_ctrl_dispatch every cycle so that it never stalls RX.
// rx_ctrl_dispatch_2_rx_req_fsm is a blocking write and rx_req_fsm needs a few cycles per packet: its FIFO must absorb ACK bursts
template <int WIDTH, int INSTID = 0>
void rx_ctrl_dispatch(
	stream<mrcCtrlMeta<WIDTH> >& rx_ctrl_parse_2_rx_ctrl_dispatch,
	stream<mrcCtrlMeta<WIDTH> >& rx_ctrl_dispatch_2_rx_req_fsm,    // ACK, SACK, NACK -> rx_req_fsm
	stream<probeEvent>& rx_ctrl_dispatch_2_rx_rsp_check            // PROBE -> rx_rsp_check, which owns the responder state
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	mrcCtrlMeta<WIDTH> m;

	if (!rx_ctrl_parse_2_rx_ctrl_dispatch.empty())
	{
		rx_ctrl_parse_2_rx_ctrl_dispatch.read(m);

		if (!m.lengthOk)
		{
			// TODO: count malformed control packets (register) and drop
			std::cout << "[rx_ctrl_dispatch " << INSTID << "]: short control packet, opcode 0x" << std::hex
			          << m.op_code << " udp length " << std::dec << m.udpLength << ", dropped" << std::endl;
			return;
		}

		switch (m.op_code)
		{
		case MRC_ACK:  // transport ACK / NAK   (6.2.4, Table 7-6)
		case MRC_SACK: // reliability SACK      (7.4, 7.5.5.5)
		case MRC_NACK: // reliability NACK      (7.5.3, 7.5.5.6, Table 7-3)
		{
			// requestor side: rx_req_fsm owns the requestor reliability state
			rx_ctrl_dispatch_2_rx_req_fsm.write(m);
			break;
		}
		case MRC_PROBE_REQ: // responder side (6.5.1)
		{
			ProbeExHeader<WIDTH> h = m.getProbeHeader();
			// TODO: flow label in entropy[31:16] once ipUdpMeta carries it (7.5.2.1)
			rx_ctrl_dispatch_2_rx_rsp_check.write(probeEvent(m.dest_qp, h.getProbeId(), m.srcPort, h.hasTimestamp() ? h.getTxTimestamp() : (ap_uint<16>) 0));
			break;
		}
		case MRC_EP_REQ: // 7.3, 6.5.2, 6.6
		{
			EpReqExHeader<WIDTH> h = m.getEpReqHeader();
			std::cout << std::hex << "[rx_ctrl_dispatch " << INSTID << "]: EP REQ op " << h.getOp()
			          << " id " << (ap_uint<16>) m.psn(15, 0) << " mask " << h.getPortStatusMask() << std::dec << std::endl;
			// TODO: EP_OP_PORT_STATUS, store the peer port reachability from getPortStatusMask()
			// TODO: EP_OP_EV_PROBE, answer with an EETH to m.srcAddress, BTH.psn[15:0] = m.psn[15:0],
			//       tx_timestamp as in Table 7-23
			break;
		}
		case MRC_EP_RSP: // 6.5.2
		{
			EpRspExHeader<WIDTH> h = m.getEpRspHeader();
			std::cout << std::hex << "[rx_ctrl_dispatch " << INSTID << "]: EP RSP op " << h.getOp()
			          << " id " << (ap_uint<16>) m.psn(15, 0) << " ts " << h.getTxTimestamp() << std::dec << std::endl;
			// TODO: match m.psn[15:0] against the outstanding EV probe and compute the round trip latency
			break;
		}
		default:
			break;
		}
	}
}
