#pragma once

#include "../mrc_headers.hpp"
#include "state_table.hpp"
#include "msn_table.hpp"
#include "mr_table.hpp"

template <int INSTID = 0>
void qp_interface(	
	stream<qpContext>& 			contextIn,
	stream<stateTableEntry>&	stateTable2qpi_rsp,
	stream<ifStateReq>&			qpi2stateTable_upd_req,
	stream<ifMsnReq>&			if2msnTable_init,
	stream<ifMrReq>&			if2mrTable_upd,
	stream<ifMrReq>&			if2lmrTable_upd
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
			if (context.qp_num < MAX_QPS) // otherwise dropped: the request structs carry 16 bits, 0x010005 would be QP 5
			{
				qpi2stateTable_upd_req.write(context.qp_num);
				qp_fsmState = UPD_STATE;
			}
		}
		break;
	case UPD_STATE:
		if (!stateTable2qpi_rsp.empty())
		{
			stateTable2qpi_rsp.read(state);
			//TODO check if valid transition

			// Diversify this interface: Based on the vaddr, call either one of the following: 
			if(context.virtual_address == 0xDEADBEEF) {
				// Update of the rkey: Just call the if2msnTable_init
				if2msnTable_init.write(ifMsnReq(context.qp_num, context.r_key, false));
			} else if (context.virtual_address == 0xFEEDBEEF) {
				// Update of the remote PSN only: Special call to the qpi2stateTable_upd_req
				qpi2stateTable_upd_req.write(ifStateReq(context.qp_num, context.remote_psn, true));
			} else if (context.virtual_address == QPI_MR_SET_KEY) {
				// local memory region key: r_key
				if2mrTable_upd.write(ifMrReq(context.qp_num, MR_SET_KEY, 0, context.r_key));
			} else if (context.virtual_address == QPI_MR_SET_REGION) {
				// local memory region: base = {remote_psn, local_psn} (48 bits), len = r_key. Enables the checks
				if2mrTable_upd.write(ifMrReq(context.qp_num, MR_SET_REGION, (context.remote_psn, context.local_psn), context.r_key));
			} else if (context.virtual_address == QPI_LMR_SET_REGION) {
				// local source buffer: base = {remote_psn, local_psn} (48 bits), len = r_key. Enables the check of new Writes
				if2lmrTable_upd.write(ifMrReq(context.qp_num, MR_SET_REGION, (context.remote_psn, context.local_psn), context.r_key));
			} else if (context.virtual_address == 0xCAFEBEEF) {
				// Post receive WQEs: r_key carries how many
				qpi2stateTable_upd_req.write(ifStateReq(context.qp_num, (ap_uint<16>)(state.resp_recvs_posted + context.r_key)));
			} else {
				// Default case: Call both, conventional call 
				qpi2stateTable_upd_req.write(ifStateReq(context.qp_num, context.newState, context.remote_psn, context.local_psn));
				if2msnTable_init.write(ifMsnReq(context.qp_num, context.r_key, true)); //TODO store virtual address somewhere??
				// new connection: forget the memory region of the previous one
				if2mrTable_upd.write(ifMrReq(context.qp_num, MR_CLEAR));
				if2lmrTable_upd.write(ifMrReq(context.qp_num, MR_CLEAR));
			}

			// qpi2stateTable_upd_req.write(ifStateReq(context.qp_num, context.newState, context.remote_psn, context.local_psn));
			// if2msnTable_init.write(ifMsnReq(context.qp_num, context.r_key)); //TODO store virtual address somewhere??
			qp_fsmState = GET_STATE;
		}
		break;
	}
}