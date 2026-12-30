#pragma once

#include "../mrc_transport_protocol.hpp"
#include "../state/state_table.hpp"
#include "../state/msn_table.hpp"
#include "../state/mr_table.hpp"
#include "../reliability/transport_timer.hpp"

// Applies the QP commands of the host (s_axis_qp_interface) to the tables.
// qpCmdType in mrc_interface.hpp lists the commands
template <int INSTID = 0>
void qp_ctrl(
	stream<qpCmd>&           s_axis_qp_interface,
	stream<stateTableEntry>& state_table_2_qp_ctrl,
	stream<ifStateReq>&      qp_ctrl_2_state_table,
	stream<ifMsnReq>&        qp_ctrl_2_msn_table,
	stream<ifMrReq>&         qp_ctrl_2_mr_table,
	stream<ifMrReq>&         qp_ctrl_2_lmr_table
#ifdef RETRANS_EN
	, stream<timerCfgReq>&   qp_ctrl_2_transport_timer   // Local ACK Timeout configuration
#endif
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fstStateType{GET_STATE, UPD_STATE};
	static fstStateType qp_fsmState = GET_STATE;
	static qpCmd cmd;
	stateTableEntry state;

	switch(qp_fsmState)
	{
	case GET_STATE:
		if (!s_axis_qp_interface.empty())
		{
			s_axis_qp_interface.read(cmd);
			// QP numbers out of range are dropped: the requests carry only 16 bits, 0x010005 would become QP 5
			if (cmd.qpn < MAX_QPS)
			{
				qp_ctrl_2_state_table.write(cmd.qpn);
				qp_fsmState = UPD_STATE;
			}
		}
		break;
	case UPD_STATE:
		if (!state_table_2_qp_ctrl.empty())
		{
			state_table_2_qp_ctrl.read(state);

			switch (cmd.type)
			{
			case QP_SETUP:
				// state, PSNs and R_Key. The memory regions of the previous connection are cleared
				qp_ctrl_2_state_table.write(ifStateReq(cmd.qpn, READY_SEND, cmd.remote_psn, cmd.local_psn));
				qp_ctrl_2_msn_table.write(ifMsnReq(cmd.qpn, cmd.key, true));
				qp_ctrl_2_mr_table.write(ifMrReq(cmd.qpn, MR_CLEAR));
				qp_ctrl_2_lmr_table.write(ifMrReq(cmd.qpn, MR_CLEAR));
#ifdef RETRANS_EN
				// default Local ACK Timeout, timer stopped: QP_SET_ACK_TIMEOUT after the setup changes it
				qp_ctrl_2_transport_timer.write(timerCfgReq(cmd.qpn, mrcAckTimeoutCfg(), true));
#endif
				break;
			case QP_SET_RKEY:
				qp_ctrl_2_msn_table.write(ifMsnReq(cmd.qpn, cmd.key, false));
				break;
			case QP_SET_REMOTE_PSN:
				qp_ctrl_2_state_table.write(ifStateReq(cmd.qpn, cmd.remote_psn, true));
				break;
			case QP_POST_RECV:
				qp_ctrl_2_state_table.write(ifStateReq(cmd.qpn, (ap_uint<16>)(state.resp_recvs_posted + cmd.count)));
				break;
			case QP_SET_DYNAMIC_MPR:
				qp_ctrl_2_state_table.write(ifStateReq::dynMpr(cmd.qpn, cmd.dynMpr));
				break;
			case QP_MR_SET_KEY:
				qp_ctrl_2_mr_table.write(ifMrReq(cmd.qpn, MR_SET_KEY, 0, cmd.key));
				break;
			case QP_MR_SET_REGION:
				// a region enables the RETH checks of the incoming WRITEs
				qp_ctrl_2_mr_table.write(ifMrReq(cmd.qpn, MR_SET_REGION, cmd.base, cmd.len));
				break;
			case QP_LMR_SET_REGION:
				// a region enables the source buffer check of the new WRITEs
				qp_ctrl_2_lmr_table.write(ifMrReq(cmd.qpn, MR_SET_REGION, cmd.base, cmd.len));
				break;
			case QP_SET_ACK_TIMEOUT:
#ifdef RETRANS_EN
				qp_ctrl_2_transport_timer.write(timerCfgReq(cmd.qpn, mrcAckTimeoutCfg(cmd.ackTimeout, cmd.linearRetries, cmd.expRetries), false));
#endif
				break;
			}
			qp_fsmState = GET_STATE;
		}
		break;
	}
}
