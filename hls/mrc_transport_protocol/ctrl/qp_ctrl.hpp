#pragma once

#include "../mrc_transport_protocol.hpp"
#include "../state/state_table.hpp"
#include "../state/msn_table.hpp"
#include "../state/mr_table.hpp"

// Applies the QP commands of the host (s_axis_qp_interface) to the tables.
// qpContext.virtual_address selects the command (QP_CMD_* in mrc_interface.hpp).
// Any other value is a full QP setup.
template <int INSTID = 0>
void qp_ctrl(
	stream<qpContext>&       contextIn,
	stream<stateTableEntry>& stateTable_rsp,
	stream<ifStateReq>&      stateTable_req,
	stream<ifMsnReq>&        msnTable_init,
	stream<ifMrReq>&         mrTable_upd,
	stream<ifMrReq>&         lmrTable_upd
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
		if (!contextIn.empty())
		{
			contextIn.read(context);
			// QP numbers out of range are dropped: the requests carry only 16 bits, 0x010005 would become QP 5
			if (context.qp_num < MAX_QPS)
			{
				stateTable_req.write(context.qp_num);
				qp_fsmState = UPD_STATE;
			}
		}
		break;
	case UPD_STATE:
		if (!stateTable_rsp.empty())
		{
			stateTable_rsp.read(state);

			if (context.virtual_address == QP_CMD_SET_RKEY) {
				msnTable_init.write(ifMsnReq(context.qp_num, context.r_key, false));
			} else if (context.virtual_address == QP_CMD_SET_REMOTE_PSN) {
				stateTable_req.write(ifStateReq(context.qp_num, context.remote_psn, true));
			} else if (context.virtual_address == QP_CMD_MR_SET_KEY) {
				mrTable_upd.write(ifMrReq(context.qp_num, MR_SET_KEY, 0, context.r_key));
			} else if (context.virtual_address == QP_CMD_MR_SET_REGION) {
				// a region enables the RETH checks of the incoming WRITEs
				mrTable_upd.write(ifMrReq(context.qp_num, MR_SET_REGION, (context.remote_psn, context.local_psn), context.r_key));
			} else if (context.virtual_address == QP_CMD_LMR_SET_REGION) {
				// a region enables the source buffer check of the new WRITEs
				lmrTable_upd.write(ifMrReq(context.qp_num, MR_SET_REGION, (context.remote_psn, context.local_psn), context.r_key));
			} else if (context.virtual_address == QP_CMD_POST_RECV) {
				stateTable_req.write(ifStateReq(context.qp_num, (ap_uint<16>)(state.resp_recvs_posted + context.r_key)));
			} else {
				// full setup: state, PSNs and R_Key. The memory regions of the previous connection are cleared
				stateTable_req.write(ifStateReq(context.qp_num, context.newState, context.remote_psn, context.local_psn));
				msnTable_init.write(ifMsnReq(context.qp_num, context.r_key, true));
				mrTable_upd.write(ifMrReq(context.qp_num, MR_CLEAR));
				lmrTable_upd.write(ifMrReq(context.qp_num, MR_CLEAR));
			}
			qp_fsmState = GET_STATE;
		}
		break;
	}
}
