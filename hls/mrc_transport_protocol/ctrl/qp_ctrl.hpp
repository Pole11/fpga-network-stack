#pragma once

#include "../mrc_transport_protocol.hpp"
#include "../state/state_table.hpp"
#include "../state/msn_table.hpp"
#include "../state/mr_table.hpp"
#include "../reliability/transport_timer.hpp"

// Applies the QP commands of the host (s_axis_qp_interface) to the tables.
// qpContext.virtual_address selects the command (QP_CMD_* in mrc_interface.hpp).
// Any other value is a full QP setup.
template <int INSTID = 0>
void qp_ctrl(
	stream<qpContext>&       s_axis_qp_interface,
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
	static qpContext context;
	stateTableEntry state;

	switch(qp_fsmState)
	{
	case GET_STATE:
		if (!s_axis_qp_interface.empty())
		{
			s_axis_qp_interface.read(context);
			// QP numbers out of range are dropped: the requests carry only 16 bits, 0x010005 would become QP 5
			if (context.qp_num < MAX_QPS)
			{
				qp_ctrl_2_state_table.write(context.qp_num);
				qp_fsmState = UPD_STATE;
			}
		}
		break;
	case UPD_STATE:
		if (!state_table_2_qp_ctrl.empty())
		{
			state_table_2_qp_ctrl.read(state);

			if (context.virtual_address == QP_CMD_SET_RKEY) {
				qp_ctrl_2_msn_table.write(ifMsnReq(context.qp_num, context.r_key, false));
			} else if (context.virtual_address == QP_CMD_SET_REMOTE_PSN) {
				qp_ctrl_2_state_table.write(ifStateReq(context.qp_num, context.remote_psn, true));
			} else if (context.virtual_address == QP_CMD_MR_SET_KEY) {
				qp_ctrl_2_mr_table.write(ifMrReq(context.qp_num, MR_SET_KEY, 0, context.r_key));
			} else if (context.virtual_address == QP_CMD_MR_SET_REGION) {
				// a region enables the RETH checks of the incoming WRITEs
				qp_ctrl_2_mr_table.write(ifMrReq(context.qp_num, MR_SET_REGION, (context.remote_psn, context.local_psn), context.r_key));
			} else if (context.virtual_address == QP_CMD_LMR_SET_REGION) {
				// a region enables the source buffer check of the new WRITEs
				qp_ctrl_2_lmr_table.write(ifMrReq(context.qp_num, MR_SET_REGION, (context.remote_psn, context.local_psn), context.r_key));
			} else if (context.virtual_address == QP_CMD_SET_ACK_TIMEOUT) {
				// Local ACK Timeout (Table 7-1): r_key[4:0] timeout, r_key[7:5] linear, r_key[12:8] exponential retries
#ifdef RETRANS_EN
				qp_ctrl_2_transport_timer.write(timerCfgReq(context.qp_num, mrcAckTimeoutCfg::fromRkey(context.r_key), false));
#endif
			} else if (context.virtual_address == QP_CMD_SET_DYNAMIC_MPR) {
				qp_ctrl_2_state_table.write(ifStateReq::dynMpr(context.qp_num, context.r_key[0]));
			} else if (context.virtual_address == QP_CMD_POST_RECV) {
				qp_ctrl_2_state_table.write(ifStateReq(context.qp_num, (ap_uint<16>)(state.resp_recvs_posted + context.r_key)));
			} else {
				// full setup: state, PSNs and R_Key. The memory regions of the previous connection are cleared
				qp_ctrl_2_state_table.write(ifStateReq(context.qp_num, context.newState, context.remote_psn, context.local_psn));
				qp_ctrl_2_msn_table.write(ifMsnReq(context.qp_num, context.r_key, true));
				qp_ctrl_2_mr_table.write(ifMrReq(context.qp_num, MR_CLEAR));
				qp_ctrl_2_lmr_table.write(ifMrReq(context.qp_num, MR_CLEAR));
#ifdef RETRANS_EN
				// default Local ACK Timeout, timer stopped: QP_CMD_SET_ACK_TIMEOUT after the setup changes it
				qp_ctrl_2_transport_timer.write(timerCfgReq(context.qp_num, mrcAckTimeoutCfg(), true));
#endif
			}
			qp_fsmState = GET_STATE;
		}
		break;
	}
}
