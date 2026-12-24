#pragma once

#include "../mrc_transport_protocol.hpp"

// Picks the next packet to send, one per cycle, in this priority: ACK, NACK, SACK, WRITE.
// ACK, NACK and SACK come from the responder, WRITEs (new or retransmitted) from tx_req_wqe.
// For each packet it sends the BTH meta to tx_hdr_bth, the header meta to tx_hdr_ext and the
// IP/UDP info to conn_table and tx_out_meta
template <int INSTID = 0>
void tx_sched(
	stream<ackEvent>&     rx_ack_merge_2_tx_sched,
	stream<sackEvent>&    rx_rsp_check_2_tx_sched_sack,
	stream<nackEvent>&    rx_rsp_check_2_tx_sched_nack,
	stream<event>&        tx_req_wqe_2_tx_sched,
	stream<ap_uint<16> >& tx_sched_2_conn_table,
	stream<ap_uint<24> >& tx_sched_2_tx_out_meta,        // IP TOS and UDP length override of each packet (mrcTxIpInfo), in tx_sched_2_conn_table order
	stream<ibhMeta>&      tx_sched_2_tx_hdr_bth,
	stream<event>&        tx_sched_2_tx_hdr_ext_meta,
	stream<sackEvent>&    tx_sched_2_tx_hdr_ext_sack,
	stream<nackEvent>&    tx_sched_2_tx_hdr_ext_nack
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	ackEvent aev;
	sackEvent sev;
	nackEvent nev;
	event ev;
	ap_uint<16> key = 0; // P_Key, tx_hdr_bth sets the real one

	if (!rx_ack_merge_2_tx_sched.empty())
	{
		rx_ack_merge_2_tx_sched.read(aev);

		tx_sched_2_conn_table.write(aev.qpn(15, 0));
		tx_sched_2_tx_out_meta.write(mrcTxIpInfo(mrcTos(DSCP_CONTROL, false)));

		tx_sched_2_tx_hdr_bth.write(ibhMeta(MRC_ACK, key, aev.qpn, aev.psn, aev.validPsn));
		tx_sched_2_tx_hdr_ext_meta.write(event(aev));
		std::cout << "[tx_sched " << INSTID << "]: reading from ack event with qpn " << aev.qpn << ", psn " << aev.psn << std::endl;
	}
	else if (!rx_rsp_check_2_tx_sched_nack.empty())
	{
		rx_rsp_check_2_tx_sched_nack.read(nev);

		tx_sched_2_conn_table.write(nev.qpn(15, 0));
		tx_sched_2_tx_out_meta.write(mrcTxIpInfo(mrcTos(DSCP_CONTROL, false), nev.udpLen)); // UDP length = trimmed packet (7.5.5.6)

		// BTH.psn = nack_psn (Table 7-6), BTH.rtx copied from the triggering packet (7.5.3)
		tx_sched_2_tx_hdr_bth.write(ibhMeta(MRC_NACK, key, nev.qpn, nev.psn, true, false, nev.rtx, false));
		tx_sched_2_tx_hdr_ext_meta.write(event(MRC_NACK, nev.qpn));
		tx_sched_2_tx_hdr_ext_nack.write(nev);
	}
	else if (!rx_rsp_check_2_tx_sched_sack.empty())
	{
		rx_rsp_check_2_tx_sched_sack.read(sev);

		tx_sched_2_conn_table.write(sev.qpn(15, 0));
		tx_sched_2_tx_out_meta.write(mrcTxIpInfo(mrcTos(DSCP_CONTROL, false)));

		// BTH.psn = cack_psn (Table 7-6), BTH.rtx copied from the triggering packet (7.5.2.3)
		tx_sched_2_tx_hdr_bth.write(ibhMeta(MRC_SACK, key, sev.qpn, sev.cack, true, false, sev.rtx, false));
		tx_sched_2_tx_hdr_ext_meta.write(event(MRC_SACK, sev.qpn));
		tx_sched_2_tx_hdr_ext_sack.write(sev);
	}
	else if (!tx_req_wqe_2_tx_sched.empty())
	{
		tx_req_wqe_2_tx_sched.read(ev);

		ap_uint<22> numPkg = 1;

		tx_sched_2_conn_table.write(ev.qpn(15, 0));
		tx_sched_2_tx_out_meta.write(mrcTxIpInfo(mrcTos(ev.validPsn ? DSCP_TRIMMABLE_RETX : DSCP_NO_TRIM, true))); // validPsn: retransmission

		if (ev.validPsn) // retransmission: keeps its PSN
		{
			tx_sched_2_tx_hdr_bth.write(ibhMeta(ev.op_code, key, ev.qpn, ev.psn, true, true, true, false));
		}
		else // new WRITE: tx_hdr_bth gives the PSN
		{
			tx_sched_2_tx_hdr_bth.write(ibhMeta(ev.op_code, key, ev.qpn, numPkg));
		}
		tx_sched_2_tx_hdr_ext_meta.write(ev);
		std::cout << "[tx_sched " << INSTID << "]: reading from app event with qpn " << ev.qpn << ", psn " << ev.psn << std::endl;
	}
}
