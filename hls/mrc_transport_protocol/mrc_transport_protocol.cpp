/************************************************
Copyright (c) 2019, Systems Group, ETH Zurich.
All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice,
this list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
this list of conditions and the following disclaimer in the documentation
and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its contributors
may be used to endorse or promote products derived from this software
without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
************************************************/
#include "mrc_transport_protocol.hpp"

#include "ctrl/qp_ctrl.hpp"
#include "state/conn_table.hpp"
#include "state/state_table.hpp"
#include "state/msn_table.hpp"
#include "state/mr_table.hpp"
#include "state/imm_table.hpp"
#include "reliability/transport_timer.hpp"
#include "reliability/retransmitter/retransmitter.hpp"
#include "reliability/retransmitter/retrans_insert_merge.hpp"

#include "rx/rx_parse_bth.hpp"
#include "rx/rx_route_data.hpp"
#include "rx/rx_route_meta.hpp"

#include "rx/rsp/rx_rsp_parse_meth.hpp"
#include "rx/rsp/rx_rsp_parse_reth.hpp"
#include "rx/rsp/rx_rsp_parse_probe.hpp"
#include "rx/rsp/rx_rsp_check.hpp"
#include "rx/rsp/rx_rsp_drop.hpp"
#include "rx/rsp/rx_rsp_length.hpp"
#include "rx/rsp/rx_rsp_fsm.hpp"
#include "rx/rsp/rx_rsp_payload_split.hpp"
#include "rx/rsp/rx_rsp_payload_merge.hpp"

#include "rx/req/rx_req_parse.hpp"
#include "rx/req/rx_req_dispatch.hpp"
#include "rx/req/rx_req_fsm.hpp"
#include "rx/req/rx_req_out.hpp"

#include "tx/tx_req_gate.hpp"
#include "tx/tx_req_wqe.hpp"
#include "tx/tx_req_mem_read.hpp"
#include "tx/tx_payload_split.hpp"
#include "tx/tx_sched.hpp"
#include "tx/tx_hdr_ext.hpp"
#include "tx/tx_payload_append.hpp"
#include "tx/tx_hdr_bth.hpp"
#include "tx/tx_out_data.hpp"
#include "tx/tx_out_meta.hpp"

// Stream names are <producer>_2_<consumer>, plus _<content> only when two streams join the same two processes.
// rx_shift_*, tx_shift_* (shifters), rx_ack_merge (stream_merger) and lmr_table (mr_table<INSTID, 1>) are instance names
template <int WIDTH, int INSTID = 0>
void mrc_transport_protocol(
	// network: UDP payload and its IP/UDP meta
	stream<ipUdpMeta>& s_axis_rx_meta,
	stream<net_axis<WIDTH> >& s_axis_rx_data,
	stream<ipUdpMeta>& m_axis_tx_meta,
	stream<net_axis<WIDTH> >& m_axis_tx_data,

	// host: work requests and completions
	stream<workReq>& s_axis_sq_meta,
	stream<workCpl>& m_axis_rx_ack_meta,
	stream<immMeta>& m_axis_rx_imm_meta,
	stream<qpStateEvent>& m_axis_qp_state,

	// memory
	stream<memWriteCmd>& m_axis_mem_write_cmd,
	stream<memReadCmd>& m_axis_mem_read_cmd,
	stream<net_axis<WIDTH> >& m_axis_mem_write_data,
	stream<net_axis<WIDTH> >& s_axis_mem_read_data,

	// host: QP configuration
	stream<qpCmd>& s_axis_qp_interface,
	stream<ifConnReq>& s_axis_qp_conn_interface,

	// debug
#ifdef DBG_IBV
	stream<psnPkg>& m_axis_dbg_0,
	stream<psnPkg>& m_axis_dbg_1,
	stream<psnPkg>& m_axis_dbg_2,
#endif
	ap_uint<32>& regInvalidPsnDropCount,
	ap_uint<32>& regRetransCount,
	ap_uint<32>& regIbvCountRx,
	ap_uint<32>& regIbvCountTx
) {
#pragma HLS INLINE

	// QP configuration and memory regions

	static stream<ifStateReq>     qp_ctrl_2_state_table("qp_ctrl_2_state_table");
	static stream<stateTableEntry> state_table_2_qp_ctrl("state_table_2_qp_ctrl");
	static stream<ifMsnReq>       qp_ctrl_2_msn_table("qp_ctrl_2_msn_table");
	static stream<ifMrReq>        qp_ctrl_2_mr_table("qp_ctrl_2_mr_table");
	static stream<ifMrReq>        qp_ctrl_2_lmr_table("qp_ctrl_2_lmr_table");
	static stream<ap_uint<16> >   rx_rsp_parse_reth_2_mr_table("rx_rsp_parse_reth_2_mr_table");
	static stream<mrEntry>        mr_table_2_rx_rsp_parse_reth("mr_table_2_rx_rsp_parse_reth");
	static stream<ap_uint<16> >   tx_req_wqe_2_lmr_table("tx_req_wqe_2_lmr_table");
	static stream<mrEntry>        lmr_table_2_tx_req_wqe("lmr_table_2_tx_req_wqe");
	#pragma HLS STREAM depth=2 variable=qp_ctrl_2_state_table
	#pragma HLS STREAM depth=2 variable=state_table_2_qp_ctrl
	#pragma HLS STREAM depth=2 variable=qp_ctrl_2_msn_table
	#pragma HLS STREAM depth=2 variable=qp_ctrl_2_mr_table
	#pragma HLS STREAM depth=2 variable=qp_ctrl_2_lmr_table
	#pragma HLS STREAM depth=2 variable=rx_rsp_parse_reth_2_mr_table
	#pragma HLS STREAM depth=2 variable=mr_table_2_rx_rsp_parse_reth
	#pragma HLS STREAM depth=2 variable=tx_req_wqe_2_lmr_table
	#pragma HLS STREAM depth=2 variable=lmr_table_2_tx_req_wqe
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=qp_ctrl_2_state_table compact=bit
	#pragma HLS aggregate variable=state_table_2_qp_ctrl compact=bit
	#pragma HLS aggregate variable=qp_ctrl_2_msn_table compact=bit
	#pragma HLS aggregate variable=qp_ctrl_2_mr_table compact=bit
	#pragma HLS aggregate variable=qp_ctrl_2_lmr_table compact=bit
	#pragma HLS aggregate variable=mr_table_2_rx_rsp_parse_reth compact=bit
	#pragma HLS aggregate variable=lmr_table_2_tx_req_wqe compact=bit
#else
	#pragma HLS DATA_PACK variable=qp_ctrl_2_state_table
	#pragma HLS DATA_PACK variable=state_table_2_qp_ctrl
	#pragma HLS DATA_PACK variable=qp_ctrl_2_msn_table
	#pragma HLS DATA_PACK variable=qp_ctrl_2_mr_table
	#pragma HLS DATA_PACK variable=qp_ctrl_2_lmr_table
	#pragma HLS DATA_PACK variable=mr_table_2_rx_rsp_parse_reth
	#pragma HLS DATA_PACK variable=lmr_table_2_tx_req_wqe
#endif

#ifdef RETRANS_EN
	static stream<timerCfgReq>         qp_ctrl_2_transport_timer("qp_ctrl_2_transport_timer");
	#pragma HLS STREAM depth=2 variable=qp_ctrl_2_transport_timer
#endif
	qp_ctrl<INSTID>(s_axis_qp_interface, state_table_2_qp_ctrl, qp_ctrl_2_state_table, qp_ctrl_2_msn_table, qp_ctrl_2_mr_table, qp_ctrl_2_lmr_table
#ifdef RETRANS_EN
		, qp_ctrl_2_transport_timer
#endif
	);
	mr_table<INSTID, 0>(rx_rsp_parse_reth_2_mr_table, mr_table_2_rx_rsp_parse_reth, qp_ctrl_2_mr_table);
	mr_table<INSTID, 1>(tx_req_wqe_2_lmr_table, lmr_table_2_tx_req_wqe, qp_ctrl_2_lmr_table);

	// RX: parse the BTH and send each packet to the responder (WRITE, PROBE) or the requestor (ACK, SACK, NACK, EP)

	static stream<net_axis<WIDTH> > rx_parse_bth_2_rx_shift_bth("rx_parse_bth_2_rx_shift_bth");
	static stream<net_axis<WIDTH> > rx_shift_bth_2_rx_route_data("rx_shift_bth_2_rx_route_data");
	static stream<ibhMeta>          rx_parse_bth_2_rx_rsp_check("rx_parse_bth_2_rx_rsp_check");
	static stream<mrcEthMeta>       rx_parse_bth_2_rx_rsp_parse_meth("rx_parse_bth_2_rx_rsp_parse_meth");
	static stream<ap_uint<24> >     rx_parse_bth_2_rx_rsp_parse_probe("rx_parse_bth_2_rx_rsp_parse_probe");
	static stream<mrcCtrlBthMeta>   rx_parse_bth_2_rx_req_parse("rx_parse_bth_2_rx_req_parse");
	static stream<rxRoute>          rx_parse_bth_2_rx_route_data("rx_parse_bth_2_rx_route_data");
	static stream<rxRoute>          rx_parse_bth_2_rx_route_meta("rx_parse_bth_2_rx_route_meta");
	static stream<net_axis<WIDTH> > rx_route_data_2_rx_rsp_parse_meth("rx_route_data_2_rx_rsp_parse_meth");
	static stream<net_axis<WIDTH> > rx_route_data_2_rx_rsp_parse_probe("rx_route_data_2_rx_rsp_parse_probe");
	static stream<net_axis<WIDTH> > rx_route_data_2_rx_req_parse("rx_route_data_2_rx_req_parse");
	static stream<ipUdpMeta>        rx_route_meta_2_rx_rsp_length("rx_route_meta_2_rx_rsp_length");
	static stream<rxUdpInfo>        rx_route_meta_2_rx_rsp_check("rx_route_meta_2_rx_rsp_check");
	static stream<ipUdpMeta>        rx_route_meta_2_rx_rsp_parse_probe("rx_route_meta_2_rx_rsp_parse_probe");
	static stream<ipUdpMeta>        rx_route_meta_2_rx_req_parse("rx_route_meta_2_rx_req_parse");
	#pragma HLS STREAM depth=2 variable=rx_parse_bth_2_rx_shift_bth
	#pragma HLS STREAM depth=2 variable=rx_shift_bth_2_rx_route_data
	#pragma HLS STREAM depth=2 variable=rx_parse_bth_2_rx_rsp_check
	#pragma HLS STREAM depth=2 variable=rx_parse_bth_2_rx_rsp_parse_meth
	#pragma HLS STREAM depth=4 variable=rx_parse_bth_2_rx_rsp_parse_probe
	#pragma HLS STREAM depth=4 variable=rx_parse_bth_2_rx_req_parse
	#pragma HLS STREAM depth=4 variable=rx_parse_bth_2_rx_route_data
	#pragma HLS STREAM depth=4 variable=rx_parse_bth_2_rx_route_meta
	#pragma HLS STREAM depth=2 variable=rx_route_data_2_rx_rsp_parse_meth
	#pragma HLS STREAM depth=8 variable=rx_route_data_2_rx_rsp_parse_probe
	#pragma HLS STREAM depth=8 variable=rx_route_data_2_rx_req_parse
	#pragma HLS STREAM depth=8 variable=rx_route_meta_2_rx_rsp_length
	#pragma HLS STREAM depth=8 variable=rx_route_meta_2_rx_rsp_check
	#pragma HLS STREAM depth=4 variable=rx_route_meta_2_rx_rsp_parse_probe
	#pragma HLS STREAM depth=4 variable=rx_route_meta_2_rx_req_parse
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=rx_parse_bth_2_rx_rsp_check compact=bit
	#pragma HLS aggregate variable=rx_parse_bth_2_rx_rsp_parse_meth compact=bit
	#pragma HLS aggregate variable=rx_parse_bth_2_rx_req_parse compact=bit
	#pragma HLS aggregate variable=rx_route_meta_2_rx_rsp_length compact=bit
	#pragma HLS aggregate variable=rx_route_meta_2_rx_rsp_parse_probe compact=bit
	#pragma HLS aggregate variable=rx_route_meta_2_rx_req_parse compact=bit
#else
	#pragma HLS DATA_PACK variable=rx_parse_bth_2_rx_rsp_check
	#pragma HLS DATA_PACK variable=rx_parse_bth_2_rx_rsp_parse_meth
	#pragma HLS DATA_PACK variable=rx_parse_bth_2_rx_req_parse
	#pragma HLS DATA_PACK variable=rx_route_meta_2_rx_rsp_length
	#pragma HLS DATA_PACK variable=rx_route_meta_2_rx_rsp_parse_probe
	#pragma HLS DATA_PACK variable=rx_route_meta_2_rx_req_parse
#endif

	rx_parse_bth<WIDTH, INSTID>(
#ifdef DBG_IBV
		m_axis_dbg_0,
#endif
		s_axis_rx_data,
		rx_parse_bth_2_rx_rsp_check,
		rx_parse_bth_2_rx_rsp_parse_meth,
		rx_parse_bth_2_rx_rsp_parse_probe,
		rx_parse_bth_2_rx_req_parse,
		rx_parse_bth_2_rx_route_data,
		rx_parse_bth_2_rx_route_meta,
		rx_parse_bth_2_rx_shift_bth,
		regIbvCountRx
	);

	// remove the 12 byte BTH from the payload
	rshiftWordByOffset<net_axis<WIDTH>, WIDTH, 11, ((BTH_SIZE%WIDTH)/8), INSTID>(rx_parse_bth_2_rx_shift_bth, rx_shift_bth_2_rx_route_data);

	rx_route_data<WIDTH, INSTID>(rx_shift_bth_2_rx_route_data, rx_parse_bth_2_rx_route_data, rx_route_data_2_rx_rsp_parse_meth, rx_route_data_2_rx_rsp_parse_probe, rx_route_data_2_rx_req_parse);
	rx_route_meta<INSTID>(s_axis_rx_meta, rx_parse_bth_2_rx_route_meta, rx_route_meta_2_rx_rsp_length, rx_route_meta_2_rx_rsp_check, rx_route_meta_2_rx_rsp_parse_probe, rx_route_meta_2_rx_req_parse);

	// RX requestor: ACK, SACK, NACK and EP packets

	static stream<mrcCtrlMeta<WIDTH> > rx_req_parse_2_rx_req_dispatch("rx_req_parse_2_rx_req_dispatch");
	static stream<mrcCtrlMeta<WIDTH> > rx_req_dispatch_2_rx_req_fsm("rx_req_dispatch_2_rx_req_fsm");
	static stream<reqStateReq>         rx_req_fsm_2_state_table("rx_req_fsm_2_state_table");
	static stream<reqStateRsp>         state_table_2_rx_req_fsm("state_table_2_rx_req_fsm");
	static stream<reqErrEvent>         rx_req_fsm_2_rx_req_out("rx_req_fsm_2_rx_req_out");
	static stream<wqeErr>              tx_req_wqe_2_rx_req_fsm("tx_req_wqe_2_rx_req_fsm");
	static stream<retransRdInit>       tx_req_wqe_2_rx_req_out("tx_req_wqe_2_rx_req_out");
	static stream<qpStateEvent>        state_table_2_tx_req_gate("state_table_2_tx_req_gate");
	static stream<qpStateEvent>        tx_req_gate_2_tx_req_wqe_evt("tx_req_gate_2_tx_req_wqe_evt");
	static stream<workReq>              tx_req_gate_2_tx_req_wqe_meta("tx_req_gate_2_tx_req_wqe_meta");
	static stream<mprWindowUpd>        rx_req_fsm_2_tx_req_gate("rx_req_fsm_2_tx_req_gate");
	#pragma HLS STREAM depth=2 variable=rx_req_parse_2_rx_req_dispatch
	#pragma HLS STREAM depth=8 variable=rx_req_dispatch_2_rx_req_fsm
	#pragma HLS STREAM depth=2 variable=rx_req_fsm_2_state_table
	#pragma HLS STREAM depth=2 variable=state_table_2_rx_req_fsm
	#pragma HLS STREAM depth=4 variable=rx_req_fsm_2_rx_req_out
	#pragma HLS STREAM depth=2 variable=tx_req_wqe_2_rx_req_fsm
	#pragma HLS STREAM depth=4 variable=tx_req_wqe_2_rx_req_out
	#pragma HLS STREAM depth=4 variable=state_table_2_tx_req_gate
	#pragma HLS STREAM depth=4 variable=tx_req_gate_2_tx_req_wqe_evt
	#pragma HLS STREAM depth=2 variable=tx_req_gate_2_tx_req_wqe_meta
	#pragma HLS STREAM depth=4 variable=rx_req_fsm_2_tx_req_gate
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=rx_req_parse_2_rx_req_dispatch compact=bit
	#pragma HLS aggregate variable=rx_req_fsm_2_state_table compact=bit
	#pragma HLS aggregate variable=state_table_2_rx_req_fsm compact=bit
	#pragma HLS aggregate variable=rx_req_fsm_2_rx_req_out compact=bit
#else
	#pragma HLS DATA_PACK variable=rx_req_parse_2_rx_req_dispatch
	#pragma HLS DATA_PACK variable=rx_req_fsm_2_state_table
	#pragma HLS DATA_PACK variable=state_table_2_rx_req_fsm
	#pragma HLS DATA_PACK variable=rx_req_fsm_2_rx_req_out
#endif

#ifdef RETRANS_EN
	static stream<rxTimerUpdate>  rx_req_fsm_2_transport_timer("rx_req_fsm_2_transport_timer");
	static stream<ap_uint<24> >   tx_hdr_ext_2_transport_timer("tx_hdr_ext_2_transport_timer");
	static stream<ap_uint<16> >   transport_timer_2_rx_req_fsm("transport_timer_2_rx_req_fsm");
	static stream<retransmission> transport_timer_2_retransmitter("transport_timer_2_retransmitter");
	static stream<retransUpdate>  rx_req_fsm_2_retransmitter_upd("rx_req_fsm_2_retransmitter_upd");
	static stream<retransmission> rx_req_fsm_2_retransmitter_req("rx_req_fsm_2_retransmitter_req");
	static stream<retransRdInit>  retransmitter_2_rx_req_out("retransmitter_2_rx_req_out");
	static stream<retransEvent>   retransmitter_2_tx_req_wqe("retransmitter_2_tx_req_wqe");
	static stream<qpStateEvent>   tx_req_wqe_2_retransmitter("tx_req_wqe_2_retransmitter");
	static stream<retransAddrLen> tx_req_wqe_2_retrans_insert_merge("tx_req_wqe_2_retrans_insert_merge");
	static stream<retransMeta>    tx_hdr_bth_2_retrans_insert_merge("tx_hdr_bth_2_retrans_insert_merge");
	static stream<retransEntry>   retrans_insert_merge_2_retransmitter("retrans_insert_merge_2_retransmitter");
	#pragma HLS STREAM depth=2 variable=rx_req_fsm_2_transport_timer
	#pragma HLS STREAM depth=2 variable=tx_hdr_ext_2_transport_timer
	#pragma HLS STREAM depth=2 variable=transport_timer_2_rx_req_fsm
	#pragma HLS STREAM depth=2 variable=transport_timer_2_retransmitter
	#pragma HLS STREAM depth=2 variable=rx_req_fsm_2_retransmitter_upd
	#pragma HLS STREAM depth=2 variable=rx_req_fsm_2_retransmitter_req
	#pragma HLS STREAM depth=16 variable=retransmitter_2_rx_req_out
	#pragma HLS STREAM depth=8 variable=retransmitter_2_tx_req_wqe
	#pragma HLS STREAM depth=4 variable=tx_req_wqe_2_retransmitter
	#pragma HLS STREAM depth=8 variable=tx_req_wqe_2_retrans_insert_merge
	#pragma HLS STREAM depth=2 variable=tx_hdr_bth_2_retrans_insert_merge
	#pragma HLS STREAM depth=2 variable=retrans_insert_merge_2_retransmitter
#endif

	rx_req_parse<WIDTH, INSTID>(rx_route_data_2_rx_req_parse, rx_parse_bth_2_rx_req_parse, rx_route_meta_2_rx_req_parse, rx_req_parse_2_rx_req_dispatch);
	rx_req_dispatch<WIDTH, INSTID>(rx_req_parse_2_rx_req_dispatch, rx_req_dispatch_2_rx_req_fsm);

	rx_req_fsm<WIDTH, INSTID>(
		rx_req_dispatch_2_rx_req_fsm,
		state_table_2_rx_req_fsm,
		rx_req_fsm_2_state_table,
#ifdef RETRANS_EN
		rx_req_fsm_2_transport_timer,
		rx_req_fsm_2_retransmitter_upd,
		rx_req_fsm_2_retransmitter_req,
		transport_timer_2_rx_req_fsm,
#endif
		tx_req_wqe_2_rx_req_fsm,
		rx_req_fsm_2_tx_req_gate,
		rx_req_fsm_2_rx_req_out
	);

	rx_req_out<INSTID>(
#ifdef RETRANS_EN
		retransmitter_2_rx_req_out,
#endif
		tx_req_wqe_2_rx_req_out,
		rx_req_fsm_2_rx_req_out,
		m_axis_rx_ack_meta
	);

	// RX responder: WRITE packets, written to memory, and PROBE packets, answered with a SACK

	static stream<exhOpMeta>        rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta("rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta");
	static stream<net_axis<WIDTH> > rx_rsp_parse_meth_2_rx_rsp_parse_reth_data("rx_rsp_parse_meth_2_rx_rsp_parse_reth_data");
	static stream<exhMeta>          rx_rsp_parse_reth_2_rx_rsp_check("rx_rsp_parse_reth_2_rx_rsp_check");
	static stream<probeEvent>       rx_rsp_parse_probe_2_rx_rsp_check("rx_rsp_parse_probe_2_rx_rsp_check");
	static stream<ExHeader<WIDTH> > rx_rsp_parse_reth_2_rx_rsp_length("rx_rsp_parse_reth_2_rx_rsp_length");
	static stream<net_axis<WIDTH> > rx_rsp_parse_reth_2_rx_rsp_drop("rx_rsp_parse_reth_2_rx_rsp_drop");
	static stream<rxStateReq>       rx_rsp_check_2_state_table("rx_rsp_check_2_state_table");
	static stream<rxStateRsp>       state_table_2_rx_rsp_check("state_table_2_rx_rsp_check");
	static stream<ibhMeta>          rx_rsp_check_2_rx_rsp_fsm("rx_rsp_check_2_rx_rsp_fsm");
	static stream<ackEvent>         rx_rsp_check_2_rx_ack_merge("rx_rsp_check_2_rx_ack_merge");
	static stream<sackEvent>        rx_rsp_check_2_tx_sched_sack("rx_rsp_check_2_tx_sched_sack");
	static stream<nackEvent>        rx_rsp_check_2_tx_sched_nack("rx_rsp_check_2_tx_sched_nack");
	static stream<bool>             rx_rsp_check_2_rx_rsp_drop("rx_rsp_check_2_rx_rsp_drop");
	static stream<fwdPolicy>        rx_rsp_check_2_rx_rsp_length("rx_rsp_check_2_rx_rsp_length");
	static stream<net_axis<WIDTH> > rx_rsp_drop_2_rx_rsp_payload_split("rx_rsp_drop_2_rx_rsp_payload_split");
	static stream<ap_uint<16> >     rx_rsp_length_2_rx_rsp_fsm_len("rx_rsp_length_2_rx_rsp_fsm_len");
	static stream<ExHeader<WIDTH> > rx_rsp_length_2_rx_rsp_fsm_hdr("rx_rsp_length_2_rx_rsp_fsm_hdr");
	static stream<dmaState>         msn_table_2_rx_rsp_fsm("msn_table_2_rx_rsp_fsm");
	static stream<rxMsnReq>         rx_rsp_fsm_2_msn_table("rx_rsp_fsm_2_msn_table");
	static stream<rxImmReq>         rx_rsp_fsm_2_imm_table("rx_rsp_fsm_2_imm_table");
	static stream<ackEvent>         rx_rsp_fsm_2_rx_ack_merge("rx_rsp_fsm_2_rx_ack_merge");
	static stream<ackEvent>         rx_ack_merge_2_tx_sched("rx_ack_merge_2_tx_sched");
	static stream<pkgSplit>         rx_rsp_fsm_2_rx_rsp_payload_split("rx_rsp_fsm_2_rx_rsp_payload_split");
	static stream<pkgShift>         rx_rsp_fsm_2_rx_rsp_payload_merge("rx_rsp_fsm_2_rx_rsp_payload_merge");
	static stream<net_axis<WIDTH> > rx_rsp_payload_split_2_rx_shift_reth("rx_rsp_payload_split_2_rx_shift_reth");
	static stream<net_axis<WIDTH> > rx_rsp_payload_split_2_rx_shift_reth_imm("rx_rsp_payload_split_2_rx_shift_reth_imm");
	static stream<net_axis<WIDTH> > rx_rsp_payload_split_2_rx_rsp_payload_merge("rx_rsp_payload_split_2_rx_rsp_payload_merge");
	static stream<net_axis<WIDTH> > rx_shift_reth_2_rx_rsp_payload_merge("rx_shift_reth_2_rx_rsp_payload_merge");
	static stream<net_axis<WIDTH> > rx_shift_reth_imm_2_rx_rsp_payload_merge("rx_shift_reth_imm_2_rx_rsp_payload_merge");
	#pragma HLS STREAM depth=4 variable=rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta
	#pragma HLS STREAM depth=4 variable=rx_rsp_parse_meth_2_rx_rsp_parse_reth_data
	#pragma HLS STREAM depth=2 variable=rx_rsp_parse_reth_2_rx_rsp_check
	#pragma HLS STREAM depth=4 variable=rx_rsp_parse_probe_2_rx_rsp_check
	#pragma HLS STREAM depth=8 variable=rx_rsp_parse_reth_2_rx_rsp_length
	#pragma HLS STREAM depth=32 variable=rx_rsp_parse_reth_2_rx_rsp_drop
	#pragma HLS STREAM depth=2 variable=rx_rsp_check_2_state_table
	#pragma HLS STREAM depth=2 variable=state_table_2_rx_rsp_check
	#pragma HLS STREAM depth=2 variable=rx_rsp_check_2_rx_rsp_fsm
	#pragma HLS STREAM depth=2 variable=rx_rsp_check_2_rx_ack_merge
	#pragma HLS STREAM depth=8 variable=rx_rsp_check_2_tx_sched_sack
	#pragma HLS STREAM depth=8 variable=rx_rsp_check_2_tx_sched_nack
	#pragma HLS STREAM depth=2 variable=rx_rsp_check_2_rx_rsp_drop
	#pragma HLS STREAM depth=2 variable=rx_rsp_check_2_rx_rsp_length
	#pragma HLS STREAM depth=32 variable=rx_rsp_drop_2_rx_rsp_payload_split
	#pragma HLS STREAM depth=4 variable=rx_rsp_length_2_rx_rsp_fsm_len
	#pragma HLS STREAM depth=2 variable=rx_rsp_length_2_rx_rsp_fsm_hdr
	#pragma HLS STREAM depth=2 variable=msn_table_2_rx_rsp_fsm
	#pragma HLS STREAM depth=2 variable=rx_rsp_fsm_2_msn_table
	#pragma HLS STREAM depth=8 variable=rx_rsp_fsm_2_imm_table
	#pragma HLS STREAM depth=2 variable=rx_rsp_fsm_2_rx_ack_merge
	#pragma HLS STREAM depth=32 variable=rx_ack_merge_2_tx_sched
	#pragma HLS STREAM depth=2 variable=rx_rsp_fsm_2_rx_rsp_payload_split
	#pragma HLS STREAM depth=2 variable=rx_rsp_fsm_2_rx_rsp_payload_merge
	#pragma HLS STREAM depth=4 variable=rx_rsp_payload_split_2_rx_shift_reth
	#pragma HLS STREAM depth=4 variable=rx_rsp_payload_split_2_rx_shift_reth_imm
	#pragma HLS STREAM depth=4 variable=rx_rsp_payload_split_2_rx_rsp_payload_merge
	#pragma HLS STREAM depth=4 variable=rx_shift_reth_2_rx_rsp_payload_merge
	#pragma HLS STREAM depth=4 variable=rx_shift_reth_imm_2_rx_rsp_payload_merge
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=rx_rsp_parse_reth_2_rx_rsp_check compact=bit
	#pragma HLS aggregate variable=rx_rsp_parse_probe_2_rx_rsp_check compact=bit
	#pragma HLS aggregate variable=rx_rsp_parse_reth_2_rx_rsp_length compact=bit
	#pragma HLS aggregate variable=rx_rsp_check_2_state_table compact=bit
	#pragma HLS aggregate variable=state_table_2_rx_rsp_check compact=bit
	#pragma HLS aggregate variable=rx_rsp_check_2_rx_rsp_fsm compact=bit
	#pragma HLS aggregate variable=rx_rsp_check_2_rx_ack_merge compact=bit
	#pragma HLS aggregate variable=rx_rsp_check_2_tx_sched_sack compact=bit
	#pragma HLS aggregate variable=rx_rsp_check_2_tx_sched_nack compact=bit
	#pragma HLS aggregate variable=rx_rsp_check_2_rx_rsp_length compact=bit
	#pragma HLS aggregate variable=rx_rsp_length_2_rx_rsp_fsm_hdr compact=bit
	#pragma HLS aggregate variable=msn_table_2_rx_rsp_fsm compact=bit
	#pragma HLS aggregate variable=rx_rsp_fsm_2_msn_table compact=bit
	#pragma HLS aggregate variable=rx_rsp_fsm_2_imm_table compact=bit
	#pragma HLS aggregate variable=rx_rsp_fsm_2_rx_ack_merge compact=bit
	#pragma HLS aggregate variable=rx_ack_merge_2_tx_sched compact=bit
	#pragma HLS bind_storage variable=rx_ack_merge_2_tx_sched type=FIFO impl=LUTRAM
	#pragma HLS aggregate variable=rx_rsp_fsm_2_rx_rsp_payload_split compact=bit
	#pragma HLS aggregate variable=rx_rsp_fsm_2_rx_rsp_payload_merge compact=bit
#else
	#pragma HLS DATA_PACK variable=rx_rsp_parse_reth_2_rx_rsp_check
	#pragma HLS DATA_PACK variable=rx_rsp_parse_probe_2_rx_rsp_check
	#pragma HLS DATA_PACK variable=rx_rsp_parse_reth_2_rx_rsp_length
	#pragma HLS DATA_PACK variable=rx_rsp_check_2_state_table
	#pragma HLS DATA_PACK variable=state_table_2_rx_rsp_check
	#pragma HLS DATA_PACK variable=rx_rsp_check_2_rx_rsp_fsm
	#pragma HLS DATA_PACK variable=rx_rsp_check_2_rx_ack_merge
	#pragma HLS DATA_PACK variable=rx_rsp_check_2_tx_sched_sack
	#pragma HLS DATA_PACK variable=rx_rsp_check_2_tx_sched_nack
	#pragma HLS DATA_PACK variable=rx_rsp_check_2_rx_rsp_length
	#pragma HLS DATA_PACK variable=rx_rsp_length_2_rx_rsp_fsm_hdr
	#pragma HLS DATA_PACK variable=msn_table_2_rx_rsp_fsm
	#pragma HLS DATA_PACK variable=rx_rsp_fsm_2_msn_table
	#pragma HLS DATA_PACK variable=rx_rsp_fsm_2_imm_table
	#pragma HLS DATA_PACK variable=rx_rsp_fsm_2_rx_ack_merge
	#pragma HLS DATA_PACK variable=rx_ack_merge_2_tx_sched
	#pragma HLS DATA_PACK variable=rx_rsp_fsm_2_rx_rsp_payload_split
	#pragma HLS DATA_PACK variable=rx_rsp_fsm_2_rx_rsp_payload_merge
#endif

	rx_rsp_parse_meth<WIDTH, INSTID>(
		rx_route_data_2_rx_rsp_parse_meth,
		rx_parse_bth_2_rx_rsp_parse_meth,
		rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta,
		rx_rsp_parse_meth_2_rx_rsp_parse_reth_data
	);

	rx_rsp_parse_reth<WIDTH, INSTID>(
		rx_rsp_parse_meth_2_rx_rsp_parse_reth_data,
		rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta,
		rx_rsp_parse_reth_2_rx_rsp_check,
		rx_rsp_parse_reth_2_rx_rsp_length,
		rx_rsp_parse_reth_2_rx_rsp_drop,
		rx_rsp_parse_reth_2_mr_table,
		mr_table_2_rx_rsp_parse_reth
	);

	rx_rsp_parse_probe<WIDTH, INSTID>(rx_route_data_2_rx_rsp_parse_probe, rx_parse_bth_2_rx_rsp_parse_probe, rx_route_meta_2_rx_rsp_parse_probe, rx_rsp_parse_probe_2_rx_rsp_check);

	rx_rsp_check<INSTID>(
#ifdef DBG_IBV
		m_axis_dbg_1,
#endif
		rx_parse_bth_2_rx_rsp_check,
		rx_route_meta_2_rx_rsp_check,
		rx_rsp_parse_reth_2_rx_rsp_check,
		rx_rsp_parse_probe_2_rx_rsp_check,
		state_table_2_rx_rsp_check,
		rx_rsp_check_2_state_table,
		rx_rsp_check_2_rx_rsp_fsm,
		rx_rsp_check_2_rx_ack_merge,
		rx_rsp_check_2_tx_sched_sack,
		rx_rsp_check_2_tx_sched_nack,
		rx_rsp_check_2_rx_rsp_drop,
		rx_rsp_check_2_rx_rsp_length,
		regInvalidPsnDropCount
	);

	rx_rsp_drop<WIDTH, INSTID>(rx_rsp_parse_reth_2_rx_rsp_drop, rx_rsp_check_2_rx_rsp_drop, rx_rsp_drop_2_rx_rsp_payload_split);

	rx_rsp_length<WIDTH, INSTID>(rx_route_meta_2_rx_rsp_length, rx_rsp_parse_reth_2_rx_rsp_length, rx_rsp_check_2_rx_rsp_length, rx_rsp_length_2_rx_rsp_fsm_len, rx_rsp_length_2_rx_rsp_fsm_hdr);

	rx_rsp_fsm<WIDTH, INSTID>(
#ifdef DBG_IBV
		m_axis_dbg_2,
#endif
		rx_rsp_check_2_rx_rsp_fsm,
		rx_rsp_length_2_rx_rsp_fsm_len,
		msn_table_2_rx_rsp_fsm,
		rx_rsp_length_2_rx_rsp_fsm_hdr,
		m_axis_mem_write_cmd,
		rx_rsp_fsm_2_msn_table,
		rx_rsp_fsm_2_imm_table,
		rx_rsp_fsm_2_rx_ack_merge,
		rx_rsp_fsm_2_rx_rsp_payload_split,
		rx_rsp_fsm_2_rx_rsp_payload_merge
	);

	rx_rsp_payload_split<WIDTH, INSTID>(
		rx_rsp_fsm_2_rx_rsp_payload_split,
		rx_rsp_drop_2_rx_rsp_payload_split,
		rx_rsp_payload_split_2_rx_shift_reth,
		rx_rsp_payload_split_2_rx_shift_reth_imm,
		rx_rsp_payload_split_2_rx_rsp_payload_merge
	);

	// ACKs from rx_rsp_fsm and from rx_rsp_check go to the same TX queue
	stream_merger<ackEvent>(rx_rsp_fsm_2_rx_ack_merge, rx_rsp_check_2_rx_ack_merge, rx_ack_merge_2_tx_sched);

	// remove the 16 byte RETH, or the 20 byte RETH + ImmDt, from the payload
	rshiftWordByOffset<net_axis<WIDTH>, WIDTH, 12, ((RETH_SIZE%WIDTH)/8), INSTID>(rx_rsp_payload_split_2_rx_shift_reth, rx_shift_reth_2_rx_rsp_payload_merge);
	rshiftWordByOffset<net_axis<WIDTH>, WIDTH, 14, (((RETH_SIZE + IMMDT_SIZE)%WIDTH)/8), INSTID>(rx_rsp_payload_split_2_rx_shift_reth_imm, rx_shift_reth_imm_2_rx_rsp_payload_merge);

	rx_rsp_payload_merge<WIDTH, INSTID>(rx_rsp_fsm_2_rx_rsp_payload_merge, rx_shift_reth_2_rx_rsp_payload_merge, rx_shift_reth_imm_2_rx_rsp_payload_merge, rx_rsp_payload_split_2_rx_rsp_payload_merge, m_axis_mem_write_data);

	// TX: build WRITE, ACK, SACK and NACK packets

	static stream<event>            tx_req_wqe_2_tx_sched("tx_req_wqe_2_tx_sched");
	static stream<memCmdInternal>   tx_req_wqe_2_tx_req_mem_read("tx_req_wqe_2_tx_req_mem_read");
	static stream<pkgInfo>          tx_req_mem_read_2_tx_payload_split("tx_req_mem_read_2_tx_payload_split");
	static stream<net_axis<WIDTH> > tx_payload_split_2_tx_shift_aeth("tx_payload_split_2_tx_shift_aeth");
	static stream<net_axis<WIDTH> > tx_payload_split_2_tx_shift_reth("tx_payload_split_2_tx_shift_reth");
	static stream<net_axis<WIDTH> > tx_payload_split_2_tx_shift_reth_imm("tx_payload_split_2_tx_shift_reth_imm");
	static stream<net_axis<WIDTH> > tx_payload_split_2_tx_payload_append("tx_payload_split_2_tx_payload_append");
	static stream<net_axis<WIDTH> > tx_shift_aeth_2_tx_payload_append("tx_shift_aeth_2_tx_payload_append");
	static stream<net_axis<WIDTH> > tx_shift_reth_2_tx_payload_append("tx_shift_reth_2_tx_payload_append");
	static stream<net_axis<WIDTH> > tx_shift_reth_imm_2_tx_payload_append("tx_shift_reth_imm_2_tx_payload_append");
	static stream<ibhMeta>          tx_sched_2_tx_hdr_bth("tx_sched_2_tx_hdr_bth");
	static stream<event>            tx_sched_2_tx_hdr_ext_meta("tx_sched_2_tx_hdr_ext_meta");
	static stream<sackEvent>        tx_sched_2_tx_hdr_ext_sack("tx_sched_2_tx_hdr_ext_sack");
	static stream<nackEvent>        tx_sched_2_tx_hdr_ext_nack("tx_sched_2_tx_hdr_ext_nack");
	static stream<ap_uint<16> >     tx_sched_2_conn_table("tx_sched_2_conn_table");
	static stream<ap_uint<24> >     tx_sched_2_tx_out_meta("tx_sched_2_tx_out_meta"); // mrcTxIpInfo
	static stream<ap_uint<16> >     tx_hdr_ext_2_msn_table("tx_hdr_ext_2_msn_table");
	static stream<txMsnRsp>         msn_table_2_tx_hdr_ext("msn_table_2_tx_hdr_ext");
	static stream<ap_uint<16> >     tx_hdr_ext_2_conn_table("tx_hdr_ext_2_conn_table");
	static stream<ap_uint<24> >     conn_table_2_tx_hdr_ext("conn_table_2_tx_hdr_ext");
	static stream<ap_uint<16> >     tx_hdr_ext_2_tx_out_meta("tx_hdr_ext_2_tx_out_meta");
	static stream<txPacketInfo>     tx_hdr_ext_2_tx_payload_append_info("tx_hdr_ext_2_tx_payload_append_info");
	static stream<net_axis<WIDTH> > tx_hdr_ext_2_tx_payload_append_data("tx_hdr_ext_2_tx_payload_append_data");
	static stream<net_axis<WIDTH> > tx_payload_append_2_tx_shift_bth("tx_payload_append_2_tx_shift_bth");
	static stream<net_axis<WIDTH> > tx_shift_bth_2_tx_out_data("tx_shift_bth_2_tx_out_data");
	static stream<txStateReq>       tx_hdr_bth_2_state_table("tx_hdr_bth_2_state_table");
	static stream<stateTableEntry>  state_table_2_tx_hdr_bth("state_table_2_tx_hdr_bth");
	static stream<BaseTransportHeader<WIDTH> > tx_hdr_bth_2_tx_out_data("tx_hdr_bth_2_tx_out_data");
	static stream<connTableEntry>   conn_table_2_tx_out_meta("conn_table_2_tx_out_meta");
	static stream<ap_uint<24> >     tx_out_meta_2_tx_hdr_bth("tx_out_meta_2_tx_hdr_bth");
	#pragma HLS STREAM depth=32 variable=tx_req_wqe_2_tx_sched
	#pragma HLS STREAM depth=2 variable=tx_req_wqe_2_tx_req_mem_read
	#pragma HLS STREAM depth=128 variable=tx_req_mem_read_2_tx_payload_split
	#pragma HLS STREAM depth=4 variable=tx_payload_split_2_tx_shift_aeth
	#pragma HLS STREAM depth=4 variable=tx_payload_split_2_tx_shift_reth
	#pragma HLS STREAM depth=4 variable=tx_payload_split_2_tx_shift_reth_imm
	#pragma HLS STREAM depth=4 variable=tx_payload_split_2_tx_payload_append
	#pragma HLS STREAM depth=2 variable=tx_shift_aeth_2_tx_payload_append
	#pragma HLS STREAM depth=2 variable=tx_shift_reth_2_tx_payload_append
	#pragma HLS STREAM depth=2 variable=tx_shift_reth_imm_2_tx_payload_append
	#pragma HLS STREAM depth=8 variable=tx_sched_2_tx_hdr_bth
	#pragma HLS STREAM depth=4 variable=tx_sched_2_tx_hdr_ext_meta
	#pragma HLS STREAM depth=4 variable=tx_sched_2_tx_hdr_ext_sack
	#pragma HLS STREAM depth=4 variable=tx_sched_2_tx_hdr_ext_nack
	#pragma HLS STREAM depth=2 variable=tx_sched_2_conn_table
	#pragma HLS STREAM depth=16 variable=tx_sched_2_tx_out_meta
	#pragma HLS STREAM depth=2 variable=tx_hdr_ext_2_msn_table
	#pragma HLS STREAM depth=2 variable=msn_table_2_tx_hdr_ext
	#pragma HLS STREAM depth=2 variable=tx_hdr_ext_2_conn_table
	#pragma HLS STREAM depth=2 variable=conn_table_2_tx_hdr_ext
	#pragma HLS STREAM depth=4 variable=tx_hdr_ext_2_tx_out_meta
	#pragma HLS STREAM depth=2 variable=tx_hdr_ext_2_tx_payload_append_info
	#pragma HLS STREAM depth=4 variable=tx_hdr_ext_2_tx_payload_append_data
	#pragma HLS STREAM depth=2 variable=tx_payload_append_2_tx_shift_bth
	#pragma HLS STREAM depth=8 variable=tx_shift_bth_2_tx_out_data
	#pragma HLS STREAM depth=2 variable=tx_hdr_bth_2_state_table
	#pragma HLS STREAM depth=2 variable=state_table_2_tx_hdr_bth
	#pragma HLS STREAM depth=2 variable=tx_hdr_bth_2_tx_out_data
	#pragma HLS STREAM depth=8 variable=conn_table_2_tx_out_meta
	#pragma HLS STREAM depth=2 variable=tx_out_meta_2_tx_hdr_bth
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=tx_req_wqe_2_tx_req_mem_read compact=bit
	#pragma HLS aggregate variable=tx_sched_2_tx_hdr_ext_meta compact=bit
	#pragma HLS aggregate variable=tx_sched_2_tx_hdr_ext_sack compact=bit
	#pragma HLS aggregate variable=tx_sched_2_tx_hdr_ext_nack compact=bit
	#pragma HLS aggregate variable=msn_table_2_tx_hdr_ext compact=bit
	#pragma HLS aggregate variable=tx_hdr_ext_2_tx_payload_append_info compact=bit
	#pragma HLS aggregate variable=tx_hdr_bth_2_state_table compact=bit
	#pragma HLS aggregate variable=state_table_2_tx_hdr_bth compact=bit
	#pragma HLS aggregate variable=tx_hdr_bth_2_tx_out_data compact=bit
#else
	#pragma HLS DATA_PACK variable=tx_req_wqe_2_tx_req_mem_read
	#pragma HLS DATA_PACK variable=tx_sched_2_tx_hdr_ext_meta
	#pragma HLS DATA_PACK variable=tx_sched_2_tx_hdr_ext_sack
	#pragma HLS DATA_PACK variable=tx_sched_2_tx_hdr_ext_nack
	#pragma HLS DATA_PACK variable=msn_table_2_tx_hdr_ext
	#pragma HLS DATA_PACK variable=tx_hdr_ext_2_tx_payload_append_info
	#pragma HLS DATA_PACK variable=tx_hdr_bth_2_state_table
	#pragma HLS DATA_PACK variable=state_table_2_tx_hdr_bth
	#pragma HLS DATA_PACK variable=tx_hdr_bth_2_tx_out_data
#endif

	// MPR window (7.4.4): holds new work requests whose PSNs would go past unack_psn + max_psn_range
	tx_req_gate<INSTID>(s_axis_sq_meta, rx_req_fsm_2_tx_req_gate, state_table_2_tx_req_gate, tx_req_gate_2_tx_req_wqe_meta, tx_req_gate_2_tx_req_wqe_evt);

	tx_req_wqe<INSTID>(
		tx_req_gate_2_tx_req_wqe_meta,
#ifdef RETRANS_EN
		retransmitter_2_tx_req_wqe,
		tx_req_wqe_2_retrans_insert_merge,
#endif
		tx_req_wqe_2_tx_req_mem_read,
		tx_req_wqe_2_tx_sched,
		tx_req_wqe_2_rx_req_fsm,
		tx_req_wqe_2_lmr_table,
		lmr_table_2_tx_req_wqe,
		tx_req_gate_2_tx_req_wqe_evt,
#ifdef RETRANS_EN
		tx_req_wqe_2_retransmitter,
#endif
		tx_req_wqe_2_rx_req_out,
		regRetransCount
	);

	tx_payload_split<WIDTH, INSTID>(
		tx_req_mem_read_2_tx_payload_split,
		s_axis_mem_read_data,
		tx_payload_split_2_tx_shift_aeth,
		tx_payload_split_2_tx_shift_reth,
		tx_payload_split_2_tx_shift_reth_imm,
		tx_payload_split_2_tx_payload_append
	);

	// picks the next packet to send: ACK, then NACK, then SACK, then WRITE
	tx_sched<INSTID>(
		rx_ack_merge_2_tx_sched,
		rx_rsp_check_2_tx_sched_sack,
		rx_rsp_check_2_tx_sched_nack,
		tx_req_wqe_2_tx_sched,
		tx_sched_2_conn_table,
		tx_sched_2_tx_out_meta,
		tx_sched_2_tx_hdr_bth,
		tx_sched_2_tx_hdr_ext_meta,
		tx_sched_2_tx_hdr_ext_sack,
		tx_sched_2_tx_hdr_ext_nack
	);

	// make room for the 4 byte AETH, or the 16 byte RETH, in front of the payload
	lshiftWordByOctet<WIDTH, 12, ((AETH_SIZE%WIDTH)/8), INSTID>(tx_payload_split_2_tx_shift_aeth, tx_shift_aeth_2_tx_payload_append);
	// tx_shift_reth and tx_shift_reth_imm: room for METH [TSETH] RETH, and for METH [TSETH] RETH ImmDt
	lshiftWordByOctet<WIDTH, 13, ((MRC_REQ_HDR_SIZE%WIDTH)/8), INSTID>(tx_payload_split_2_tx_shift_reth, tx_shift_reth_2_tx_payload_append);
	lshiftWordByOctet<WIDTH, 15, ((MRC_REQ_IMM_HDR_SIZE%WIDTH)/8), INSTID>(tx_payload_split_2_tx_shift_reth_imm, tx_shift_reth_imm_2_tx_payload_append);

	tx_hdr_ext<WIDTH, INSTID>(
		tx_sched_2_tx_hdr_ext_meta,
		tx_sched_2_tx_hdr_ext_sack,
		tx_sched_2_tx_hdr_ext_nack,
		msn_table_2_tx_hdr_ext,
		tx_hdr_ext_2_msn_table,
		tx_hdr_ext_2_conn_table,
		conn_table_2_tx_hdr_ext,
		tx_hdr_ext_2_tx_out_meta,
		tx_hdr_ext_2_tx_payload_append_info,
#ifdef RETRANS_EN
		tx_hdr_ext_2_transport_timer,
#endif
		tx_hdr_ext_2_tx_payload_append_data
	);

	tx_payload_append<WIDTH, INSTID>(tx_hdr_ext_2_tx_payload_append_info, tx_hdr_ext_2_tx_payload_append_data, tx_shift_aeth_2_tx_payload_append, tx_shift_reth_2_tx_payload_append, tx_shift_reth_imm_2_tx_payload_append, tx_payload_split_2_tx_payload_append, tx_payload_append_2_tx_shift_bth);

	// make room for the 12 byte BTH
	lshiftWordByOctet<WIDTH, 11, ((BTH_SIZE%WIDTH)/8), INSTID>(tx_payload_append_2_tx_shift_bth, tx_shift_bth_2_tx_out_data);

	tx_hdr_bth<WIDTH, INSTID>(
		tx_sched_2_tx_hdr_bth,
		tx_out_meta_2_tx_hdr_bth,
		state_table_2_tx_hdr_bth,
		tx_hdr_bth_2_state_table,
#ifdef RETRANS_EN
		tx_hdr_bth_2_retrans_insert_merge,
#endif
		tx_hdr_bth_2_tx_out_data
	);

	tx_out_data<WIDTH, INSTID>(tx_hdr_bth_2_tx_out_data, tx_shift_bth_2_tx_out_data, m_axis_tx_data, regIbvCountTx);

	tx_out_meta(conn_table_2_tx_out_meta, tx_hdr_ext_2_tx_out_meta, tx_sched_2_tx_out_meta, m_axis_tx_meta, tx_out_meta_2_tx_hdr_bth);

	tx_req_mem_read<WIDTH>(tx_req_wqe_2_tx_req_mem_read, m_axis_mem_read_cmd, tx_req_mem_read_2_tx_payload_split);

	// per QP state

	conn_table<INSTID>(
		tx_sched_2_conn_table,
		s_axis_qp_conn_interface,
		conn_table_2_tx_out_meta,
		tx_hdr_ext_2_conn_table,
		conn_table_2_tx_hdr_ext
	);

	state_table<INSTID>(
		rx_rsp_check_2_state_table,
		rx_req_fsm_2_state_table,
		tx_hdr_bth_2_state_table,
		qp_ctrl_2_state_table,
		state_table_2_rx_rsp_check,
		state_table_2_rx_req_fsm,
		state_table_2_tx_hdr_bth,
		state_table_2_qp_ctrl,
		state_table_2_tx_req_gate,
		m_axis_qp_state
	);

	msn_table<INSTID>(
		rx_rsp_fsm_2_msn_table,
		tx_hdr_ext_2_msn_table,
		qp_ctrl_2_msn_table,
		msn_table_2_rx_rsp_fsm,
		msn_table_2_tx_hdr_ext
	);

	imm_table<INSTID>(rx_rsp_fsm_2_imm_table, m_axis_rx_imm_meta);

	// retransmission of WRITEs that are not acknowledged

#ifdef RETRANS_EN
	retrans_insert_merge(tx_hdr_bth_2_retrans_insert_merge, tx_req_wqe_2_retrans_insert_merge, retrans_insert_merge_2_retransmitter);

	transport_timer<INSTID>(
		rx_req_fsm_2_transport_timer,
		tx_hdr_ext_2_transport_timer,
		qp_ctrl_2_transport_timer,
		transport_timer_2_retransmitter,
		transport_timer_2_rx_req_fsm
	);

	retransmitter<INSTID>(
		rx_req_fsm_2_retransmitter_upd,
		retransmitter_2_rx_req_out,
		rx_req_fsm_2_retransmitter_req,
		transport_timer_2_retransmitter,
		retrans_insert_merge_2_retransmitter,
		retransmitter_2_tx_req_wqe,
		tx_req_wqe_2_retransmitter
	);
#endif
}

#ifdef DBG_IBV
#define mrc_transport_protocol_spec_decla(ninst)                \
template void mrc_transport_protocol<DATA_WIDTH, ninst>(        \
	stream<ipUdpMeta>& s_axis_rx_meta,                          \
	stream<net_axis<DATA_WIDTH> >& s_axis_rx_data,              \
	stream<ipUdpMeta>& m_axis_tx_meta,                          \
	stream<net_axis<DATA_WIDTH> >& m_axis_tx_data,              \
	stream<workReq>& s_axis_sq_meta,                            \
	stream<workCpl>& m_axis_rx_ack_meta,                        \
	stream<immMeta>& m_axis_rx_imm_meta,                        \
	stream<qpStateEvent>& m_axis_qp_state,                      \
	stream<memWriteCmd>& m_axis_mem_write_cmd,                  \
	stream<memReadCmd>& m_axis_mem_read_cmd,                    \
	stream<net_axis<DATA_WIDTH> >& m_axis_mem_write_data,       \
	stream<net_axis<DATA_WIDTH> >& s_axis_mem_read_data,        \
	stream<qpCmd>& s_axis_qp_interface,                         \
	stream<ifConnReq>& s_axis_qp_conn_interface,                \
	stream<psnPkg>& m_axis_dbg_0,                               \
	stream<psnPkg>& m_axis_dbg_1,                               \
	stream<psnPkg>& m_axis_dbg_2,                               \
	ap_uint<32>& regInvalidPsnDropCount,                        \
	ap_uint<32>& regRetransCount,                               \
	ap_uint<32>& regIbvCountRx,                                 \
	ap_uint<32>& regIbvCountTx                                  \
);
#else
#define mrc_transport_protocol_spec_decla(ninst)                \
template void mrc_transport_protocol<DATA_WIDTH, ninst>(        \
	stream<ipUdpMeta>& s_axis_rx_meta,                          \
	stream<net_axis<DATA_WIDTH> >& s_axis_rx_data,              \
	stream<ipUdpMeta>& m_axis_tx_meta,                          \
	stream<net_axis<DATA_WIDTH> >& m_axis_tx_data,              \
	stream<workReq>& s_axis_sq_meta,                            \
	stream<workCpl>& m_axis_rx_ack_meta,                        \
	stream<immMeta>& m_axis_rx_imm_meta,                        \
	stream<qpStateEvent>& m_axis_qp_state,                      \
	stream<memWriteCmd>& m_axis_mem_write_cmd,                  \
	stream<memReadCmd>& m_axis_mem_read_cmd,                    \
	stream<net_axis<DATA_WIDTH> >& m_axis_mem_write_data,       \
	stream<net_axis<DATA_WIDTH> >& s_axis_mem_read_data,        \
	stream<qpCmd>& s_axis_qp_interface,                         \
	stream<ifConnReq>& s_axis_qp_conn_interface,                \
	ap_uint<32>& regInvalidPsnDropCount,                        \
	ap_uint<32>& regRetransCount,                               \
	ap_uint<32>& regIbvCountRx,                                 \
	ap_uint<32>& regIbvCountTx                                  \
);
#endif

mrc_transport_protocol_spec_decla(0);
mrc_transport_protocol_spec_decla(1);
