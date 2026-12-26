#pragma once

#include "../../mrc_transport_protocol.hpp"
#include "../../state/state_table.hpp"
#include "../../reliability/transport_timer.hpp"
#include "../../reliability/retransmitter/retransmitter_types.hpp"
#include "rx_req_out.hpp"

// NACK reasons the requestor retries (Table 7-3); everything else is not retriable
inline bool mrcNackRetriable(ap_uint<8> reason)
{
#pragma HLS inline
	return reason == NACK_TRIMMED   || reason == NACK_TRIMMED_LASTHOP || reason == NACK_NO_BITMAP ||
	       reason == NACK_NO_PKT_BUFFER || reason == NACK_NO_RESOURCE || reason == NACK_PSN_OOR_WINDOW;
}

// Requestor reliability: handles ACK, SACK and NACK of the WRITEs this node sent, the Local ACK timeouts
// and the work requests tx_req_wqe could not send. It is the only writer of the requestor state, of the
// retransmitter requests and of the Local ACK timer.
// LOAD reads the QP state, PROCESS decides and writes it back at most once. The read of the next packet goes
// through the same FIFO as the write of the previous one, so back-to-back packets of a QP see the updated state
template <int WIDTH, int INSTID = 0>
void rx_req_fsm(
	stream<mrcCtrlMeta<WIDTH> >& rx_ctrl_dispatch_2_rx_req_fsm,
	stream<reqStateRsp>&         state_table_2_rx_req_fsm,
	stream<reqStateReq>&         rx_req_fsm_2_state_table,
#ifdef RETRANS_EN
	stream<rxTimerUpdate>&       rx_req_fsm_2_transport_timer,
	stream<retransUpdate>&       rx_req_fsm_2_retransmitter_upd,
	stream<retransmission>&      rx_req_fsm_2_retransmitter_req,
	stream<ap_uint<16> >&        transport_timer_2_rx_req_fsm,        // Local ACK Timeout retry limit exceeded (transport_timer)
#endif
	stream<wqeErr>&              tx_req_wqe_2_rx_req_fsm,         // work request not sent: unsupported opcode or source buffer outside its region (tx_req_wqe)
	stream<reqErrEvent>&         rx_req_fsm_2_rx_req_out
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType {LOAD, PROCESS};
	static fsmStateType state = LOAD;
	static mrcCtrlMeta<WIDTH> m;
	static bool isTimeout = false;
	static bool isWqeErr = false;
	static bool isProtErr = false;

	reqStateRsp qp;

	switch (state)
	{
	case LOAD:
		if (!rx_ctrl_dispatch_2_rx_req_fsm.empty())
		{
			rx_ctrl_dispatch_2_rx_req_fsm.read(m);
			rx_req_fsm_2_state_table.write(reqStateReq(m.dest_qp(15, 0)));
			isTimeout = false;
			isWqeErr = false;
			state = PROCESS;
		}
#ifdef RETRANS_EN
		else if (!transport_timer_2_rx_req_fsm.empty())
		{
			m.dest_qp = transport_timer_2_rx_req_fsm.read();
			rx_req_fsm_2_state_table.write(reqStateReq(m.dest_qp(15, 0)));
			isTimeout = true;
			isWqeErr = false;
			state = PROCESS;
		}
#endif
		else if (!tx_req_wqe_2_rx_req_fsm.empty())
		{
			wqeErr e = tx_req_wqe_2_rx_req_fsm.read();
			m.dest_qp = e.qpn;
			isProtErr = e.prot;
			rx_req_fsm_2_state_table.write(reqStateReq(m.dest_qp(15, 0)));
			isTimeout = false;
			isWqeErr = true;
			state = PROCESS;
		}
		break;

	case PROCESS:
		if (!state_table_2_rx_req_fsm.empty())
		{
			state_table_2_rx_req_fsm.read(qp);

			// QP not set up, out of range or in ERROR (7.4.2, Table 7-3): silently drop, nothing is written or released
			if (!qp.valid || m.dest_qp >= MAX_QPS)
			{
				std::cout << std::hex << "[rx_req_fsm " << INSTID << "]: qp " << m.dest_qp << " invalid or in error, opcode "
				          << m.op_code << " dropped" << std::dec << std::endl;
				state = LOAD;
				break;
			}

			ap_uint<16> qpn      = m.dest_qp(15, 0);
			ap_uint<24> unack    = qp.unack_psn;
			ap_uint<3>  retries  = qp.retries;
			bool        error    = false;
			bool        advanced = false;  // unack_psn moved forward
			bool        dirty    = false;  // requestor state must be written back
			bool        hasCack  = false;  // this packet carries a cumulative ack (ACK or SACK)
			ap_uint<24> cack     = 0;

			// TODO: check spdcid == dest_qp[15:0] on SACK and NACK

			if (isTimeout)
			{
				// Local ACK Timeout, retry limit exceeded: same as RC, Requestor Class B (Table 6-11)
				std::cout << std::hex << "[rx_req_fsm " << INSTID << "]: local ACK timeout retries exceeded on qp "
				          << qpn << " -> QP error" << std::dec << std::endl;
				rx_req_fsm_2_rx_req_out.write(reqErrEvent(qpn, unack, 0, REQ_ERR_TIMEOUT));
				error = true;
				dirty = true;
			}
			else if (isWqeErr)
			{
				// Local Operation Error - WQE or Local Memory Protection Error: same as RC, Requestor Class B (Table 6-11)
				std::cout << std::hex << "[rx_req_fsm " << INSTID << "]: " << (isProtErr ? "local protection error" : "unsupported WQE")
				          << " on qp " << qpn << " -> QP error" << std::dec << std::endl;
				rx_req_fsm_2_rx_req_out.write(reqErrEvent(qpn, unack, 0, isProtErr ? REQ_ERR_LOCAL_PROT : REQ_ERR_LOCAL_WQE));
				error = true;
				dirty = true;
			}
			else switch (m.op_code)
			{
			case MRC_ACK:
			{
				AckExHeader<WIDTH> aeth = m.getAckHeader();
				std::cout << std::hex << "[rx_req_fsm " << INSTID << "]: ACK qp " << m.dest_qp
				          << " psn " << m.psn << " type " << aeth.getAckType() << " value " << aeth.getAckValue()
				          << " msn " << aeth.getMsn() << ", unack " << unack << " max sent " << qp.max_psn_sent
				          << std::dec << std::endl;

				if (aeth.getAckType() == AETH_ACK)
				{
					// BTH.psn of a transport ACK is the responder's cack_psn (Table 7-6).
					// AETH.MSN is only logged: completion is decided by PSN, which does not depend
					// on the peer's MSN bookkeeping. The credit field is always 0x1F in MRC (6.4).
					cack    = m.psn;
					hasCack = true;
				}
				else if (aeth.getAckType() == AETH_NAK && aeth.getAckValue() != AETH_NAK_PSN_SEQ_ERR
				         && aeth.getAckValue() <= AETH_NAK_INVALID_RD_REQ)
				{
					if (!(mrcPsnLE(unack, m.psn) && mrcPsnLE(m.psn, qp.max_psn_sent)))
					{
						// Ghost Acknowledge, same as RC (Table 6-11): the NAKed PSN is not outstanding, silently dropped
						std::cout << "[rx_req_fsm " << INSTID << "]: NAK psn not outstanding, ignored" << std::endl;
					}
					else
					{
						// Class B (Tables 6-11, 6-12): no retransmission, the QP goes to ERROR
						std::cout << std::hex << "[rx_req_fsm " << INSTID << "]: NAK code " << aeth.getAckValue()
						          << " on qp " << m.dest_qp << " -> QP error" << std::dec << std::endl;
						rx_req_fsm_2_rx_req_out.write(reqErrEvent(qpn, m.psn, aeth.getAckValue(), REQ_ERR_REMOTE_NAK));
						error = true;
						dirty = true;
					}
				}
				else
				{
					// RNR NAK, PSN Sequence Error NAK: not applicable in MRC (Table 6-11). Reserved type (0b10) or reserved NAK code
					// (0x05-0x1F): malformed, silently dropped, the Local ACK Timeout recovers (IBTA C9-120, C9-135)
					std::cout << "[rx_req_fsm " << INSTID << "]: RNR/PSN sequence error/reserved AETH, ignored" << std::endl;
				}
				break;
			}
			case MRC_SACK:
			{
				SackExHeader<WIDTH> h = m.getSackHeader();
				std::cout << std::hex << "[rx_req_fsm " << INSTID << "]: SACK qp " << m.dest_qp
				          << " cack_psn " << h.getCackPsn() << " ack_psn " << h.getAckPsn()
				          << " pr " << h.isProbeResponse() << " m " << h.getMark()
				          << " sack_base " << h.getSackBasePsn() << " bitmap " << h.getSackBitmap()
				          << " ooo " << h.getOooCount() << " rcvd_bytes " << h.getRcvdBytes()
				          << ", unack " << unack << " max sent " << qp.max_psn_sent << std::dec << std::endl;

				// SETH.cack_psn (BTH.psn is reserved in probe responses, 7.4.6)
				cack    = h.getCackPsn();
				hasCack = true;

				// TODO: pr == 1, probe response: match getProbeId() against the outstanding probe
				//       (ack_psn_offset is not a PSN offset then)
				// TODO: fast loss detection from sack_bitmap, anchored at getSackBasePsn() (6.2.3, 7.4.5)
				// TODO: getMark(), path skipping for getEntropy() (9.3.1)
				// TODO: getMpr() != 0, max_psn_range = 128 * mpr limits TX (7.4.4)
				// TODO: congestion control OnACK() if getCcType() == MRC_CC_TYPE_DEFAULT (8.4)
				break;
			}
			case MRC_NACK:
			{
				NackExHeader<WIDTH> h = m.getNackHeader();
				ap_uint<24> npsn   = h.getNackPsn();
				ap_uint<8>  reason = h.getNackReason();
				std::cout << std::hex << "[rx_req_fsm " << INSTID << "]: NACK qp " << m.dest_qp
				          << " reason " << reason << " nack_psn " << npsn << " ts " << h.getTxTimestamp()
				          << ", unack " << unack << " max sent " << qp.max_psn_sent
				          << " retries " << retries << std::dec << std::endl;

				// TODO: congestion control OnNACK() with getTxTimestamp() (8.5)
				if (!(mrcPsnLE(unack, npsn) && mrcPsnLE(npsn, qp.max_psn_sent)))
				{
					std::cout << "[rx_req_fsm " << INSTID << "]: NACK psn not outstanding "
					          << "(already acknowledged or never sent), ignored" << std::endl;
				}
				else if (reason == NACK_UNEXP_EVENT)
				{
					rx_req_fsm_2_rx_req_out.write(reqErrEvent(qpn, npsn, reason, REQ_ERR_REMOTE_OP));
					error = true;
					dirty = true;
				}
				else if (mrcNackRetriable(reason))
				{
					// only NACKs of unack_psn count: it is the packet that blocks progress. A NACK of a later PSN is retried for free,
					// otherwise a burst of trims inside one window would exhaust the counter while every packet was retried once
					bool head = npsn == unack;
					if (head && retries == MRC_REQ_MAX_RETRIES)
					{
						rx_req_fsm_2_rx_req_out.write(reqErrEvent(qpn, npsn, reason, REQ_ERR_RETRY_EXCEEDED));
						error = true;
						dirty = true;
					}
					else
					{
						if (head)
						{
							retries++;
							dirty = true;
						}
#ifdef RETRANS_EN
						rx_req_fsm_2_retransmitter_req.write(retransmission(qpn, npsn, true));
#endif
					}
				}
				else
				{
					std::cout << "[rx_req_fsm " << INSTID << "]: unknown NACK reason, ignored" << std::endl;
				}
				break;
			}
			default:
				break;
			}

			if (hasCack)
			{
				if (!mrcPsnLE(cack, qp.max_psn_sent))
				{
					std::cout << std::hex << "[rx_req_fsm " << INSTID << "]: cack_psn " << cack
					          << " acknowledges a PSN never sent, ignored" << std::dec << std::endl;
				}
				else
				{
					if (mrcPsnLE(unack, cack))   // cack_psn + 1 is after unack_psn: progress
					{
						unack    = cack + 1;
						retries  = 0;
						advanced = true;
						dirty    = true;
					}
#ifdef RETRANS_EN
					// Only the transport ACK releases and completes (7.2). Sent even without progress:
					// a SACK may already have moved unack_psn past this cack_psn. A stale ACK releases
					// nothing, the retransmitter compares modulo 2^24.
					if (m.op_code == MRC_ACK)
						rx_req_fsm_2_retransmitter_upd.write(retransUpdate(qpn, cack, MRC_ACK));
#endif
				}
			}

			if (dirty)
				rx_req_fsm_2_state_table.write(reqStateReq(qpn, unack, retries, error));

#ifdef RETRANS_EN
			if (advanced)
			{
				// everything sent is acknowledged -> stop, otherwise restart (7.2)
				bool allAcked = (unack == (ap_uint<24>) (qp.max_psn_sent + 1));
				rx_req_fsm_2_transport_timer.write(rxTimerUpdate(qpn, allAcked));
			}
			else if (error)
			{
				rx_req_fsm_2_transport_timer.write(rxTimerUpdate(qpn, true));   // QP just entered ERROR
			}
#endif
			state = LOAD;
		}
		break;
	}
}
