#pragma once

#include "../mrc_headers.hpp"
#include "../tables/retransmitter/retransmitter_types.hpp"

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

// completions for the host
// every retransmitter entry released by a transport ACK becomes one ackMeta, in posted order, carrying that packet's lst: the same stream the host received before, now driven by cumulative ACKs 
// kept in its own process so a slow host interface never stalls rx_req_fsm
// Completions in error (ackMeta.err): when a QP enters ERROR every outstanding entry is flushed by the retransmitter, and every work
// request posted afterwards is completed by local_req_handler without being sent, as is the one that caused a local error.
// They count as completions (the host is never left waiting, rdma_flow frees their slots): err tells them apart
template <int INSTID = 0>
void rx_ack_cpl(
#ifdef RETRANS_EN
	stream<retransRdInit>& retrans2rx_init,
#endif
	stream<retransRdInit>& lrhErrIn,
	stream<reqErrEvent>&   errIn,
	stream<ackMeta>&       m_axis_rx_ack_meta
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	bool done = false;
	bool have = false;
	bool isRead = false;
	retransRdInit init;

#ifdef RETRANS_EN
	if (!retrans2rx_init.empty())
	{
		retrans2rx_init.read(init);   // released by a transport ACK, or flushed in error (init.err)
		have = true;
	}
	else
#endif
	if (!lrhErrIn.empty())
	{
		lrhErrIn.read(init);          // not sent: completed in error by local_req_handler
		isRead = init.rd;
		have = true;
	}

	if (have)
	{
		ap_uint<4> dst  = init.host ? (ap_uint<4>) init.laddr(51, 48) : (ap_uint<4>) 0;
		ap_uint<2> strm = init.host ? (ap_uint<2>) init.laddr(53, 52) : (ap_uint<2>) 0;
		m_axis_rx_ack_meta.write(ackMeta(isRead ? MRC_READ_CPL : MRC_ACK, init.qpn, init.host, dst, strm, init.lst, init.err));

		std::cout << std::hex << "[RX ACK CPL " << INSTID << "]: completion qp " << init.qpn
		          << " psn " << init.psn << " lst " << init.lst << (isRead ? " READ" : "")
		          << (init.err ? " in error" : "") << std::dec << std::endl;
		done = true;
	}

	if (!done && !errIn.empty())
	{
		reqErrEvent err;
		errIn.read(err);
		std::cout << std::hex << "[RX ACK CPL " << INSTID << "]: QP " << err.qpn << " in ERROR, type "
		          << err.type << " code " << err.code << " psn " << err.psn << std::dec << std::endl;
		// the reason is only logged: the work requests themselves complete in error through the retransmitter and local_req_handler
	}
}
