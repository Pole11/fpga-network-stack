#pragma once

#include "../mrc_transport_protocol.hpp"

// Picks the next packet to send, one per cycle, in this priority: ACK, NACK, SACK, WRITE.
// ACK, NACK and SACK come from the responder, WRITEs (new or retransmitted) from tx_req_wqe.
// For each packet it sends the BTH meta to tx_hdr_bth, the header meta to tx_hdr_ext and the
// IP/UDP info to conn_table and tx_out_meta
template <int INSTID = 0>
void tx_sched(
	stream<ackEvent>&     ackIn,
	stream<sackEvent>&    sackIn,
	stream<nackEvent>&    nackIn,
	stream<event>&        writeIn,
	stream<ap_uint<16> >& connTable_req,
	stream<ap_uint<24> >& ipInfoOut,        // IP TOS and UDP length override of each packet (mrcTxIpInfo), in connTable_req order
	stream<ibhMeta>&      bthMetaOut,
	stream<event>&        extMetaOut,
	stream<sackEvent>&    sackOut,
	stream<nackEvent>&    nackOut
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	ackEvent aev;
	sackEvent sev;
	nackEvent nev;
	event ev;
	ap_uint<16> key = 0; // P_Key, tx_hdr_bth sets the real one

	if (!ackIn.empty())
	{
		ackIn.read(aev);

		connTable_req.write(aev.qpn(15, 0));
		ipInfoOut.write(mrcTxIpInfo(mrcTos(DSCP_CONTROL, false)));

		bthMetaOut.write(ibhMeta(MRC_ACK, key, aev.qpn, aev.psn, aev.validPsn));
		extMetaOut.write(event(aev));
		std::cout << "[tx_sched " << INSTID << "]: reading from ack event with qpn " << aev.qpn << ", psn " << aev.psn << std::endl;
	}
	else if (!nackIn.empty())
	{
		nackIn.read(nev);

		connTable_req.write(nev.qpn(15, 0));
		ipInfoOut.write(mrcTxIpInfo(mrcTos(DSCP_CONTROL, false), nev.udpLen)); // UDP length = trimmed packet (7.5.5.6)

		// BTH.psn = nack_psn (Table 7-6), BTH.rtx copied from the triggering packet (7.5.3)
		bthMetaOut.write(ibhMeta(MRC_NACK, key, nev.qpn, nev.psn, true, false, nev.rtx, false));
		extMetaOut.write(event(MRC_NACK, nev.qpn));
		nackOut.write(nev);
	}
	else if (!sackIn.empty())
	{
		sackIn.read(sev);

		connTable_req.write(sev.qpn(15, 0));
		ipInfoOut.write(mrcTxIpInfo(mrcTos(DSCP_CONTROL, false)));

		// BTH.psn = cack_psn (Table 7-6), BTH.rtx copied from the triggering packet (7.5.2.3)
		bthMetaOut.write(ibhMeta(MRC_SACK, key, sev.qpn, sev.cack, true, false, sev.rtx, false));
		extMetaOut.write(event(MRC_SACK, sev.qpn));
		sackOut.write(sev);
	}
	else if (!writeIn.empty())
	{
		writeIn.read(ev);

		ap_uint<22> numPkg = 1;

		connTable_req.write(ev.qpn(15, 0));
		ipInfoOut.write(mrcTxIpInfo(mrcTos(ev.validPsn ? DSCP_TRIMMABLE_RETX : DSCP_NO_TRIM, true))); // validPsn: retransmission

		if (ev.validPsn) // retransmission: keeps its PSN
		{
			bthMetaOut.write(ibhMeta(ev.op_code, key, ev.qpn, ev.psn, true, true, true, false));
		}
		else // new WRITE: tx_hdr_bth gives the PSN
		{
			bthMetaOut.write(ibhMeta(ev.op_code, key, ev.qpn, numPkg));
		}
		extMetaOut.write(ev);
		std::cout << "[tx_sched " << INSTID << "]: reading from app event with qpn " << ev.qpn << ", psn " << ev.psn << std::endl;
	}
}
