#pragma once

#include "../mrc_headers.hpp"

// join data (event) and ctrl (ackEvent)  
// counterpart of rx_split_ctrl
// rx_ackEventFifo MRC_ACK from ibh and exh
// tx_appMetaFifo, retransmission events, WRITEs and READ_REQ only
template <int INSTID = 0>
void meta_merger(	 
	stream<ackEvent>&	rx_ackEventFifo,
	stream<sackEvent>& rx_sackEventFifo,
	stream<nackEvent>& rx_nackEventFifo,
	stream<event>&		tx_appMetaFifo,
	//stream<event>&		timer2exhFifo,
	stream<ap_uint<16> >&	tx_connTable_req,
	stream<ap_uint<24> >&	tx_tosFifo,			// IP TOS and UDP length override of each packet (mrcTxIpInfo), in tx_connTable_req order
	stream<ibhMeta>&	tx_ibhMetaFifo,
	stream<event>&		tx_exhMetaFifo,
	stream<sackEvent>& tx_sackMetaFifo,
	stream<nackEvent>& tx_nackMetaFifo
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	ackEvent aev;
	sackEvent sev;
	nackEvent nev;
	event ev;
	ap_uint<16> key = 0; //TODO hack

	if (!rx_ackEventFifo.empty())
	{
		rx_ackEventFifo.read(aev);

		tx_connTable_req.write(aev.qpn(15, 0));
		tx_tosFifo.write(mrcTxIpInfo(mrcTos(DSCP_CONTROL, false)));

		// PSN used for read response
		tx_ibhMetaFifo.write(ibhMeta(MRC_ACK, key, aev.qpn, aev.psn, aev.validPsn));
		tx_exhMetaFifo.write(event(aev));
		std::cout << "[META MERGER " << INSTID << "]: reading from ack event with qpn " << aev.qpn << ", psn " << aev.psn << std::endl;
	}
	else if (!rx_nackEventFifo.empty())
	{
		rx_nackEventFifo.read(nev);

		tx_connTable_req.write(nev.qpn(15, 0));
		tx_tosFifo.write(mrcTxIpInfo(mrcTos(DSCP_CONTROL, false), nev.udpLen)); // UDP length = trimmed packet (7.5.5.6)

		// BTH.psn = nack_psn (Table 7-6), BTH.rtx copied from the triggering packet (7.5.3)
		tx_ibhMetaFifo.write(ibhMeta(MRC_NACK, key, nev.qpn, nev.psn, true, false, nev.rtx, false));
		tx_exhMetaFifo.write(event(MRC_NACK, nev.qpn));
		tx_nackMetaFifo.write(nev);
	}
	else if (!rx_sackEventFifo.empty())
	{
		rx_sackEventFifo.read(sev);

		tx_connTable_req.write(sev.qpn(15, 0));
		tx_tosFifo.write(mrcTxIpInfo(mrcTos(DSCP_CONTROL, false)));

		// BTH.psn = cack_psn (Table 7-6), BTH.rtx copied from the triggering packet (7.5.2.3)
		tx_ibhMetaFifo.write(ibhMeta(MRC_SACK, key, sev.qpn, sev.cack, true, false, sev.rtx, false));
		tx_exhMetaFifo.write(event(MRC_SACK, sev.qpn));
		tx_sackMetaFifo.write(sev);
	}
	else if (!tx_appMetaFifo.empty()) //TODO rename
	{
		tx_appMetaFifo.read(ev);

		ap_uint<22> numPkg = 1;

		tx_connTable_req.write(ev.qpn(15, 0));
		tx_tosFifo.write(mrcTxIpInfo(mrcTos(ev.validPsn ? DSCP_TRIMMABLE_RETX : DSCP_NO_TRIM, true))); // validPsn: retransmission

		if (ev.validPsn) //retransmit
		{
			tx_ibhMetaFifo.write(ibhMeta(ev.op_code, key, ev.qpn, ev.psn, true, true, true, false));		}
		else //local
		{
			tx_ibhMetaFifo.write(ibhMeta(ev.op_code, key, ev.qpn, numPkg));
		}
		tx_exhMetaFifo.write(ev);
		std::cout << "[META MERGER " << INSTID << "]: reading from app event with qpn " << ev.qpn << ", psn " << ev.psn << std::endl;
	}
	/*else if (!timer2exhFifo.empty())
	{
		timer2exhFifo.read(ev);

		tx_connTable_req.write(ev.qpn(15, 0));
		// PSN used for retransmission
		tx_ibhMetaFifo.write(ibhMeta(ev.op_code, key, ev.qpn, ev.psn, ev.validPsn));
		tx_exhMetaFifo.write(ev);
	}*/
}
