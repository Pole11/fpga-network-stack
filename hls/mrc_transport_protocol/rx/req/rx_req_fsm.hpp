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

// ------------------------------------------------------------------------------------------------
// SACK based fast loss detection (6.2.3, 7.4.5)
//
// A SACK carries a 64-bit bitmap anchored at sack_base: bit i set = PSN sack_base + i received. A clear bit is a hole.
// A hole is taken as lost, and retransmitted, when all of these hold:
//   - it is outstanding: unack_psn <= psn <= max_psn_sent
//   - it is far enough below the highest PSN known to be received (ack_psn, or the highest set bit):
//     psn <= highest - MRC_SACK_LOSS_THRESH. Spraying reorders packets by about one BDP: a hole closer to the front is
//     probably still in the network, retransmitting it would be spurious
//   - it was not retransmitted yet after a SACK or a NACK: the per-QP rtxmap (bit i = unack_psn + i, MRC_MPR wide)
//     records it, so SACK loss detection retransmits each packet at most once. PSNs MRC_MPR or more past unack_psn are
//     left to later SACKs and the Local ACK Timeout
// Every lost PSN of one SACK goes to the retransmitter as one request (base + 64-bit mask), resent with BTH.rtx set
// ------------------------------------------------------------------------------------------------
struct mrcSackLoss
{
	ap_uint<64>      lost;   // bit i: retransmit PSN base + i
	ap_uint<MRC_MPR> rtxmap; // the QP's rtxmap with the lost PSNs marked
	bool             head;   // unack_psn is among them
};

// unack, rtxmap: the requestor state after this SACK's cumulative ack is applied
inline mrcSackLoss mrcSackLossDetect(ap_uint<24> base, ap_uint<64> bitmap, ap_uint<24> ackPsn, bool ackPsnValid,
                                     ap_uint<24> unack, ap_uint<24> maxSent, ap_uint<MRC_MPR> rtxmap)
{
#pragma HLS inline
	mrcSackLoss r;
	r.lost   = 0;
	r.rtxmap = rtxmap;
	r.head   = false;

	// highest PSN known to be received
	ap_int<8> msb = -1;
	for (int i = 0; i < 64; i++)
	{
#pragma HLS unroll
		if (bitmap[i])
			msb = i;
	}
	bool        haveHi = ackPsnValid || msb >= 0;
	ap_uint<24> hi     = base + (ap_uint<24>) (ap_uint<6>) msb(5, 0);
	if (ackPsnValid && (msb < 0 || mrcPsnLE(hi, ackPsn)))
		hi = ackPsn;

	// highest PSN that may be declared lost
	ap_uint<24> limit = hi - MRC_SACK_LOSS_THRESH;
	if (mrcPsnLE(maxSent, limit))
		limit = maxSent;

	ap_int<24> off   = (ap_int<24>) (ap_uint<24>) (base - unack);   // rtxmap position of bitmap bit 0
	ap_int<24> top   = (ap_int<24>) (ap_uint<24>) (limit - base);   // bitmap position of limit
	if (!haveHi || off >= (ap_int<24>) MRC_MPR || off <= -64 || top < 0)
		return r;

	// bitmap positions [lo, hiPos) are outstanding, within rtxmap and not above limit
	ap_uint<7> lo    = off < 0 ? (ap_uint<7>) (-off) : (ap_uint<7>) 0;
	ap_int<24> winHi = (ap_int<24>) MRC_MPR - off;
	ap_int<24> hiPos = top + 1;
	if (winHi < hiPos) hiPos = winHi;
	if (hiPos > 64)    hiPos = 64;
	if (hiPos <= (ap_int<24>) lo)
		return r;
	ap_uint<64> range = (hiPos == 64 ? ~(ap_uint<64>) 0 : (ap_uint<64>) ((((ap_uint<65>) 1) << hiPos) - 1)) & ~((((ap_uint<64>) 1) << lo) - 1);

	// rtxmap aligned to the bitmap: bit i = rtxmap[off + i]
	ap_uint<MRC_MPR + 64> ext = ((ap_uint<MRC_MPR + 64>) rtxmap) << 64;
	ap_uint<7 + 1 + 1> sh     = (ap_uint<9>) (off + 64);
	ap_uint<64> done          = (ap_uint<64>) (ext >> sh);

	r.lost = ~bitmap & range & ~done;

	// mark them: rtxmap[off + i] |= lost[i]
	ap_uint<MRC_MPR + 128> mark = ((ap_uint<MRC_MPR + 128>) r.lost) << sh;
	r.rtxmap = rtxmap | (ap_uint<MRC_MPR>) mark(MRC_MPR + 63, 64);
	r.head   = off <= 0 && r.lost[lo(5, 0)] == 1;
	return r;
}

// Requestor reliability: handles ACK, SACK and NACK of the WRITEs this node sent, the Local ACK timeouts
// and the work requests tx_req_wqe could not send. It is the only writer of the requestor state, of the
// retransmitter requests and of the Local ACK timer.
// LOAD reads the QP state, PROCESS decides and writes it back at most once. The read of the next packet goes
// through the same FIFO as the write of the previous one, so back-to-back packets of a QP see the updated state
template <int WIDTH, int INSTID = 0>
void rx_req_fsm(
	stream<mrcCtrlMeta<WIDTH> >& rx_req_dispatch_2_rx_req_fsm,
	stream<reqStateRsp>&         state_table_2_rx_req_fsm,
	stream<reqStateReq>&         rx_req_fsm_2_state_table,
#ifdef RETRANS_EN
	stream<rxTimerUpdate>&       rx_req_fsm_2_transport_timer,
	stream<retransUpdate>&       rx_req_fsm_2_retransmitter_upd,
	stream<retransmission>&      rx_req_fsm_2_retransmitter_req,
	stream<ap_uint<16> >&        transport_timer_2_rx_req_fsm,        // Local ACK Timeout retry limit exceeded (transport_timer)
#endif
	stream<wqeErr>&              tx_req_wqe_2_rx_req_fsm,         // work request not sent: unsupported opcode or source buffer outside its region (tx_req_wqe)
	stream<mprWindowUpd>&        rx_req_fsm_2_tx_req_gate,        // unack_psn advanced / max_psn_range changed (tx_req_gate)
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
		if (!rx_req_dispatch_2_rx_req_fsm.empty())
		{
			rx_req_dispatch_2_rx_req_fsm.read(m);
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
			ap_uint<MRC_MPR> rtxmap = qp.rtxmap;
			ap_uint<16> mpr      = qp.mpr;
			bool        rearm    = false;  // the packet at unack_psn was retransmitted: its timer goes back to the default (7.4.4)
			bool        isSack   = false;
			ap_uint<24> sackBase = 0;
			ap_uint<64> sackMap  = 0;
			ap_uint<24> ackPsn   = 0;
			bool        ackPsnValid = false;
			ap_uint<8>  sackMpr  = 0;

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

				// fast loss detection from the bitmap and max_psn_range: after the cumulative ack, below
				isSack      = true;
				sackBase    = h.getSackBasePsn();
				sackMap     = h.getSackBitmap();
				ackPsnValid = !h.isProbeResponse();   // a probe response carries the probe id there, not a PSN (7.4.6)
				ackPsn      = h.getAckPsn();
				sackMpr     = h.getMpr();

				// TODO: pr == 1, probe response: match getProbeId() against the outstanding probe
				// TODO: getMark(), path skipping for getEntropy() (9.3.1)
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
							rearm = true;
						}
						// SACK loss detection must not resend it again (7.4.5)
						ap_uint<24> d = npsn - unack;
						if (d < MRC_MPR)
							rtxmap[d(MRC_MPR_BITS - 1, 0)] = 1;
						dirty = true;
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
						ap_uint<24> delta = cack + 1 - unack;
						rtxmap   = delta >= MRC_MPR ? (ap_uint<MRC_MPR>) 0 : (ap_uint<MRC_MPR>) (rtxmap >> delta);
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

			bool mprChanged = false;
			if (isSack && !error)
			{
				// Dynamic MPR (7.4.4, 7.5.4): a non-zero max_psn_range of a SACK whose cack_psn advances sets the window.
				// Without it (qp.dynMpr = 0) the field MUST NOT be used
				if (qp.dynMpr && advanced && sackMpr != 0 && (ap_uint<16>) (sackMpr * 128) != mpr)
				{
					mpr        = (ap_uint<16>) sackMpr * 128;
					mprChanged = true;
					dirty      = true;
					std::cout << std::dec << "[rx_req_fsm " << INSTID << "]: qp " << qpn << " max_psn_range now " << mpr << std::endl;
				}

				mrcSackLoss loss = mrcSackLossDetect(sackBase, sackMap, ackPsn, ackPsnValid, unack, qp.max_psn_sent, rtxmap);
				if (loss.lost != 0)
				{
					std::cout << std::hex << "[rx_req_fsm " << INSTID << "]: SACK loss detection qp " << qpn << " base " << sackBase
					          << " lost " << loss.lost << std::dec << std::endl;
					rtxmap = loss.rtxmap;
					rearm  = rearm || loss.head;
					dirty  = true;
#ifdef RETRANS_EN
					rx_req_fsm_2_retransmitter_req.write(retransmission(qpn, sackBase, loss.lost));
#endif
				}
			}

			if (dirty)
				rx_req_fsm_2_state_table.write(reqStateReq(qpn, unack, retries, rtxmap, mpr, error));

			if ((advanced || mprChanged) && !error)
			{
				ap_uint<24> acked = unack - qp.unack_psn;
				rx_req_fsm_2_tx_req_gate.write(mprWindowUpd(qpn, acked > 0xFFFF ? (ap_uint<16>) 0xFFFF : (ap_uint<16>) acked, mpr));
			}

#ifdef RETRANS_EN
			// Only a transport ACK of the last packet sent stops the timer: a SACK does not complete the WRITEs (7.2), so if
			// their ACK is lost the timeout must resend the packets to get another one (7.4.1). The ACK often comes after a
			// SACK that already moved unack_psn, so it stops the timer even without progress
			bool lastAcked = m.op_code == MRC_ACK && hasCack && cack == qp.max_psn_sent;
			if (advanced || lastAcked)
			{
				rx_req_fsm_2_transport_timer.write(rxTimerUpdate(qpn, lastAcked));
			}
			else if (error)
			{
				rx_req_fsm_2_transport_timer.write(rxTimerUpdate(qpn, true));   // QP just entered ERROR
			}
			else if (rearm)
			{
				rx_req_fsm_2_transport_timer.write(rxTimerUpdate(qpn, false, true));
			}
#endif
			state = LOAD;
		}
		break;
	}
}
