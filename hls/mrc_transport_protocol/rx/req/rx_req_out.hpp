#pragma once

#include "../../mrc_transport_protocol.hpp"
#include "../../reliability/retransmitter/retransmitter_types.hpp"

typedef enum {
	REQ_ERR_REMOTE_NAK     = 0, // AETH NAK: Invalid Request / Remote Access / Remote Op Error
	REQ_ERR_REMOTE_OP      = 1, // NACK UNEXP_EVENT ("Remote Operation Error")
	REQ_ERR_RETRY_EXCEEDED = 2, // NACK retries exhausted ("Retry Counter Exceeded")
	REQ_ERR_TIMEOUT        = 3, // Local ACK Timeout retries exhausted ("Transport Retry Counter Exceeded", Table 6-11)
	REQ_ERR_LOCAL_WQE      = 4, // WQE with an opcode MRC does not support ("Local Operation Error - WQE", Table 6-11)
	REQ_ERR_LOCAL_PROT     = 5  // WQE source buffer outside the QP's local region ("Local Memory Protection Error", Table 6-11)
} reqErrType;

struct reqErrEvent
{
	ap_uint<16> qpn;
	ap_uint<24> psn;   // PSN the error refers to
	ap_uint<8>  code;  // AETH syndrome value or NACK reason
	ap_uint<3>  type;  // reqErrType
	reqErrEvent() {}
	reqErrEvent(ap_uint<16> qpn, ap_uint<24> psn, ap_uint<8> code, reqErrType t)
		: qpn(qpn), psn(psn), code(code), type(t) {}
};

// Completions for the host (m_axis_rx_ack_meta).
// Every retransmitter entry released by an ACK becomes one ackMeta, in posted order, with the lst of its packet.
// Completions in error (ackMeta.err): when a QP enters ERROR the retransmitter flushes every outstanding entry,
// and tx_req_wqe completes every later work request without sending it. They still count as completions,
// so the host is never left waiting. A separate process, so that a slow host never stalls rx_req_fsm
template <int INSTID = 0>
void rx_req_out(
#ifdef RETRANS_EN
	stream<retransRdInit>& retransmitter_2_rx_req_out,
#endif
	stream<retransRdInit>& tx_req_wqe_2_rx_req_out,       // from tx_req_wqe
	stream<reqErrEvent>&   rx_req_fsm_2_rx_req_out,
	stream<ackMeta>&       m_axis_rx_ack_meta
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	bool done = false;
	bool have = false;
	bool isRead = false;
	retransRdInit init;

#ifdef RETRANS_EN
	if (!retransmitter_2_rx_req_out.empty())
	{
		retransmitter_2_rx_req_out.read(init);   // released by a transport ACK, or flushed in error (init.err)
		have = true;
	}
	else
#endif
	if (!tx_req_wqe_2_rx_req_out.empty())
	{
		tx_req_wqe_2_rx_req_out.read(init);          // not sent: completed in error by tx_req_wqe
		isRead = init.rd;
		have = true;
	}

	if (have)
	{
		ap_uint<4> dst  = init.host ? (ap_uint<4>) init.laddr(51, 48) : (ap_uint<4>) 0;
		ap_uint<2> strm = init.host ? (ap_uint<2>) init.laddr(53, 52) : (ap_uint<2>) 0;
		m_axis_rx_ack_meta.write(ackMeta(isRead ? MRC_READ_CPL : MRC_ACK, init.qpn, init.host, dst, strm, init.lst, init.err));

		std::cout << std::hex << "[rx_req_out " << INSTID << "]: completion qp " << init.qpn
		          << " psn " << init.psn << " lst " << init.lst << (isRead ? " READ" : "")
		          << (init.err ? " in error" : "") << std::dec << std::endl;
		done = true;
	}

	if (!done && !rx_req_fsm_2_rx_req_out.empty())
	{
		reqErrEvent err;
		rx_req_fsm_2_rx_req_out.read(err);
		std::cout << std::hex << "[rx_req_out " << INSTID << "]: QP " << err.qpn << " in ERROR, type "
		          << err.type << " code " << err.code << " psn " << err.psn << std::dec << std::endl;
		// the reason is only logged: the work requests themselves complete in error through the retransmitter and tx_req_wqe
	}
}
