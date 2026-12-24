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

#include "tx/tx_req_wqe.hpp"
#include "tx/tx_req_mem_read.hpp"
#include "tx/tx_payload_split.hpp"
#include "tx/tx_sched.hpp"
#include "tx/tx_hdr_ext.hpp"
#include "tx/tx_payload_append.hpp"
#include "tx/tx_hdr_bth.hpp"
#include "tx/tx_out_data.hpp"
#include "tx/tx_out_meta.hpp"

// Stream names are <producer>2<consumer>_<content>
template <int WIDTH, int INSTID = 0>
void mrc_transport_protocol(
	// network: UDP payload and its IP/UDP meta
	stream<ipUdpMeta>& s_axis_rx_meta,
	stream<net_axis<WIDTH> >& s_axis_rx_data,
	stream<ipUdpMeta>& m_axis_tx_meta,
	stream<net_axis<WIDTH> >& m_axis_tx_data,

	// host: work requests and completions
	stream<txMeta>& s_axis_sq_meta,
	stream<ackMeta>& m_axis_rx_ack_meta,
	stream<immMeta>& m_axis_rx_imm_meta,
	stream<qpStateEvent>& m_axis_qp_state,

	// memory
	stream<memCmd>& m_axis_mem_write_cmd,
	stream<memCmd>& m_axis_mem_read_cmd,
	stream<net_axis<WIDTH> >& m_axis_mem_write_data,
	stream<net_axis<WIDTH> >& s_axis_mem_read_data,

	// host: QP configuration
	stream<qpContext>& s_axis_qp_interface,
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

	static stream<ifStateReq>     qpCtrl2stateTable_req("qpCtrl2stateTable_req");
	static stream<stateTableEntry> stateTable2qpCtrl_rsp("stateTable2qpCtrl_rsp");
	static stream<ifMsnReq>       qpCtrl2msnTable_init("qpCtrl2msnTable_init");
	static stream<ifMrReq>        qpCtrl2mrTable_upd("qpCtrl2mrTable_upd");
	static stream<ifMrReq>        qpCtrl2lmrTable_upd("qpCtrl2lmrTable_upd");
	static stream<ap_uint<16> >   rxReth2mrTable_req("rxReth2mrTable_req");
	static stream<mrEntry>        mrTable2rxReth_rsp("mrTable2rxReth_rsp");
	static stream<ap_uint<16> >   txWqe2lmrTable_req("txWqe2lmrTable_req");
	static stream<mrEntry>        lmrTable2txWqe_rsp("lmrTable2txWqe_rsp");
	#pragma HLS STREAM depth=2 variable=qpCtrl2stateTable_req
	#pragma HLS STREAM depth=2 variable=stateTable2qpCtrl_rsp
	#pragma HLS STREAM depth=2 variable=qpCtrl2msnTable_init
	#pragma HLS STREAM depth=2 variable=qpCtrl2mrTable_upd
	#pragma HLS STREAM depth=2 variable=qpCtrl2lmrTable_upd
	#pragma HLS STREAM depth=2 variable=rxReth2mrTable_req
	#pragma HLS STREAM depth=2 variable=mrTable2rxReth_rsp
	#pragma HLS STREAM depth=2 variable=txWqe2lmrTable_req
	#pragma HLS STREAM depth=2 variable=lmrTable2txWqe_rsp
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=qpCtrl2stateTable_req compact=bit
	#pragma HLS aggregate variable=stateTable2qpCtrl_rsp compact=bit
	#pragma HLS aggregate variable=qpCtrl2msnTable_init compact=bit
	#pragma HLS aggregate variable=qpCtrl2mrTable_upd compact=bit
	#pragma HLS aggregate variable=qpCtrl2lmrTable_upd compact=bit
	#pragma HLS aggregate variable=mrTable2rxReth_rsp compact=bit
	#pragma HLS aggregate variable=lmrTable2txWqe_rsp compact=bit
#else
	#pragma HLS DATA_PACK variable=qpCtrl2stateTable_req
	#pragma HLS DATA_PACK variable=stateTable2qpCtrl_rsp
	#pragma HLS DATA_PACK variable=qpCtrl2msnTable_init
	#pragma HLS DATA_PACK variable=qpCtrl2mrTable_upd
	#pragma HLS DATA_PACK variable=qpCtrl2lmrTable_upd
	#pragma HLS DATA_PACK variable=mrTable2rxReth_rsp
	#pragma HLS DATA_PACK variable=lmrTable2txWqe_rsp
#endif

	qp_ctrl<INSTID>(s_axis_qp_interface, stateTable2qpCtrl_rsp, qpCtrl2stateTable_req, qpCtrl2msnTable_init, qpCtrl2mrTable_upd, qpCtrl2lmrTable_upd);
	mr_table<INSTID, 0>(rxReth2mrTable_req, mrTable2rxReth_rsp, qpCtrl2mrTable_upd);
	mr_table<INSTID, 1>(txWqe2lmrTable_req, lmrTable2txWqe_rsp, qpCtrl2lmrTable_upd);

	// RX: parse the BTH and send each packet to the responder (WRITE) or the requestor (control) path

	static stream<net_axis<WIDTH> > rxBth2shift_data("rxBth2shift_data");
	static stream<net_axis<WIDTH> > rxShift2route_data("rxShift2route_data");
	static stream<ibhMeta>          rxBth2rxCheck_meta("rxBth2rxCheck_meta");
	static stream<mrcEthMeta>       rxBth2rxMeth_meta("rxBth2rxMeth_meta");
	static stream<mrcCtrlBthMeta>   rxBth2rxReqParse_meta("rxBth2rxReqParse_meta");
	static stream<bool>             rxBth2routeData_isCtrl("rxBth2routeData_isCtrl");
	static stream<bool>             rxBth2routeMeta_isCtrl("rxBth2routeMeta_isCtrl");
	static stream<net_axis<WIDTH> > rxRoute2rsp_data("rxRoute2rsp_data");
	static stream<net_axis<WIDTH> > rxRoute2req_data("rxRoute2req_data");
	static stream<ipUdpMeta>        rxRoute2rxLength_meta("rxRoute2rxLength_meta");
	static stream<rxUdpInfo>        rxRoute2rxCheck_udp("rxRoute2rxCheck_udp");
	static stream<ipUdpMeta>        rxRoute2rxReqParse_meta("rxRoute2rxReqParse_meta");
	#pragma HLS STREAM depth=2 variable=rxBth2shift_data
	#pragma HLS STREAM depth=2 variable=rxShift2route_data
	#pragma HLS STREAM depth=2 variable=rxBth2rxCheck_meta
	#pragma HLS STREAM depth=2 variable=rxBth2rxMeth_meta
	#pragma HLS STREAM depth=4 variable=rxBth2rxReqParse_meta
	#pragma HLS STREAM depth=4 variable=rxBth2routeData_isCtrl
	#pragma HLS STREAM depth=4 variable=rxBth2routeMeta_isCtrl
	#pragma HLS STREAM depth=2 variable=rxRoute2rsp_data
	#pragma HLS STREAM depth=8 variable=rxRoute2req_data
	#pragma HLS STREAM depth=8 variable=rxRoute2rxLength_meta
	#pragma HLS STREAM depth=8 variable=rxRoute2rxCheck_udp
	#pragma HLS STREAM depth=4 variable=rxRoute2rxReqParse_meta
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=rxBth2rxCheck_meta compact=bit
	#pragma HLS aggregate variable=rxBth2rxMeth_meta compact=bit
	#pragma HLS aggregate variable=rxBth2rxReqParse_meta compact=bit
	#pragma HLS aggregate variable=rxRoute2rxLength_meta compact=bit
	#pragma HLS aggregate variable=rxRoute2rxReqParse_meta compact=bit
#else
	#pragma HLS DATA_PACK variable=rxBth2rxCheck_meta
	#pragma HLS DATA_PACK variable=rxBth2rxMeth_meta
	#pragma HLS DATA_PACK variable=rxBth2rxReqParse_meta
	#pragma HLS DATA_PACK variable=rxRoute2rxLength_meta
	#pragma HLS DATA_PACK variable=rxRoute2rxReqParse_meta
#endif

	rx_parse_bth<WIDTH, INSTID>(
#ifdef DBG_IBV
		m_axis_dbg_0,
#endif
		s_axis_rx_data,
		rxBth2rxCheck_meta,
		rxBth2rxMeth_meta,
		rxBth2rxReqParse_meta,
		rxBth2routeData_isCtrl,
		rxBth2routeMeta_isCtrl,
		rxBth2shift_data,
		regIbvCountRx
	);

	// remove the 12 byte BTH from the payload
	rshiftWordByOffset<net_axis<WIDTH>, WIDTH, 11, ((BTH_SIZE%WIDTH)/8), INSTID>(rxBth2shift_data, rxShift2route_data);

	rx_route_data<WIDTH, INSTID>(rxShift2route_data, rxBth2routeData_isCtrl, rxRoute2rsp_data, rxRoute2req_data);
	rx_route_meta<INSTID>(s_axis_rx_meta, rxBth2routeMeta_isCtrl, rxRoute2rxLength_meta, rxRoute2rxCheck_udp, rxRoute2rxReqParse_meta);

	// RX requestor: ACK, SACK, NACK, PROBE and EP packets for the WRITEs this node sent

	static stream<mrcCtrlMeta<WIDTH> > rxReqParse2rxDispatch_meta("rxReqParse2rxDispatch_meta");
	static stream<mrcCtrlMeta<WIDTH> > rxDispatch2rxReqFsm_meta("rxDispatch2rxReqFsm_meta");
	static stream<probeEvent>          rxDispatch2rxCheck_probe("rxDispatch2rxCheck_probe");
	static stream<reqStateReq>         rxReqFsm2stateTable_req("rxReqFsm2stateTable_req");
	static stream<reqStateRsp>         stateTable2rxReqFsm_rsp("stateTable2rxReqFsm_rsp");
	static stream<reqErrEvent>         rxReqFsm2rxReqOut_evt("rxReqFsm2rxReqOut_evt");
	static stream<wqeErr>              txWqe2rxReqFsm_err("txWqe2rxReqFsm_err");
	static stream<retransRdInit>       txWqe2rxReqOut_err("txWqe2rxReqOut_err");
	static stream<qpStateEvent>        stateTable2txWqe_evt("stateTable2txWqe_evt");
	#pragma HLS STREAM depth=2 variable=rxReqParse2rxDispatch_meta
	#pragma HLS STREAM depth=8 variable=rxDispatch2rxReqFsm_meta
	#pragma HLS STREAM depth=4 variable=rxDispatch2rxCheck_probe
	#pragma HLS STREAM depth=2 variable=rxReqFsm2stateTable_req
	#pragma HLS STREAM depth=2 variable=stateTable2rxReqFsm_rsp
	#pragma HLS STREAM depth=4 variable=rxReqFsm2rxReqOut_evt
	#pragma HLS STREAM depth=2 variable=txWqe2rxReqFsm_err
	#pragma HLS STREAM depth=4 variable=txWqe2rxReqOut_err
	#pragma HLS STREAM depth=4 variable=stateTable2txWqe_evt
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=rxReqParse2rxDispatch_meta compact=bit
	#pragma HLS aggregate variable=rxDispatch2rxCheck_probe compact=bit
	#pragma HLS aggregate variable=rxReqFsm2stateTable_req compact=bit
	#pragma HLS aggregate variable=stateTable2rxReqFsm_rsp compact=bit
	#pragma HLS aggregate variable=rxReqFsm2rxReqOut_evt compact=bit
#else
	#pragma HLS DATA_PACK variable=rxReqParse2rxDispatch_meta
	#pragma HLS DATA_PACK variable=rxDispatch2rxCheck_probe
	#pragma HLS DATA_PACK variable=rxReqFsm2stateTable_req
	#pragma HLS DATA_PACK variable=stateTable2rxReqFsm_rsp
	#pragma HLS DATA_PACK variable=rxReqFsm2rxReqOut_evt
#endif

#ifdef RETRANS_EN
	static stream<rxTimerUpdate>  rxReqFsm2timer_clear("rxReqFsm2timer_clear");
	static stream<ap_uint<24> >   txExt2timer_set("txExt2timer_set");
	static stream<ap_uint<16> >   timer2rxReqFsm_err("timer2rxReqFsm_err");
	static stream<retransmission> timer2retrans_req("timer2retrans_req");
	static stream<retransUpdate>  rxReqFsm2retrans_upd("rxReqFsm2retrans_upd");
	static stream<retransmission> rxReqFsm2retrans_req("rxReqFsm2retrans_req");
	static stream<retransRdInit>  retrans2rxReqOut_init("retrans2rxReqOut_init");
	static stream<retransEvent>   retrans2txWqe_evt("retrans2txWqe_evt");
	static stream<qpStateEvent>   txWqe2retrans_evt("txWqe2retrans_evt");
	static stream<retransAddrLen> txWqe2retrans_addrLen("txWqe2retrans_addrLen");
	static stream<retransMeta>    txBth2retrans_meta("txBth2retrans_meta");
	static stream<retransEntry>   retransInsert2retrans_req("retransInsert2retrans_req");
	#pragma HLS STREAM depth=2 variable=rxReqFsm2timer_clear
	#pragma HLS STREAM depth=2 variable=txExt2timer_set
	#pragma HLS STREAM depth=2 variable=timer2rxReqFsm_err
	#pragma HLS STREAM depth=2 variable=timer2retrans_req
	#pragma HLS STREAM depth=2 variable=rxReqFsm2retrans_upd
	#pragma HLS STREAM depth=2 variable=rxReqFsm2retrans_req
	#pragma HLS STREAM depth=16 variable=retrans2rxReqOut_init
	#pragma HLS STREAM depth=8 variable=retrans2txWqe_evt
	#pragma HLS STREAM depth=4 variable=txWqe2retrans_evt
	#pragma HLS STREAM depth=8 variable=txWqe2retrans_addrLen
	#pragma HLS STREAM depth=2 variable=txBth2retrans_meta
	#pragma HLS STREAM depth=2 variable=retransInsert2retrans_req
#endif

	rx_req_parse<WIDTH, INSTID>(rxRoute2req_data, rxBth2rxReqParse_meta, rxRoute2rxReqParse_meta, rxReqParse2rxDispatch_meta);
	rx_req_dispatch<WIDTH, INSTID>(rxReqParse2rxDispatch_meta, rxDispatch2rxReqFsm_meta, rxDispatch2rxCheck_probe);

	rx_req_fsm<WIDTH, INSTID>(
		rxDispatch2rxReqFsm_meta,
		stateTable2rxReqFsm_rsp,
		rxReqFsm2stateTable_req,
#ifdef RETRANS_EN
		rxReqFsm2timer_clear,
		rxReqFsm2retrans_upd,
		rxReqFsm2retrans_req,
		timer2rxReqFsm_err,
#endif
		txWqe2rxReqFsm_err,
		rxReqFsm2rxReqOut_evt
	);

	rx_req_out<INSTID>(
#ifdef RETRANS_EN
		retrans2rxReqOut_init,
#endif
		txWqe2rxReqOut_err,
		rxReqFsm2rxReqOut_evt,
		m_axis_rx_ack_meta
	);

	// RX responder: WRITE packets, written to memory

	static stream<exhOpMeta>        rxMeth2rxReth_meta("rxMeth2rxReth_meta");
	static stream<net_axis<WIDTH> > rxMeth2rxReth_data("rxMeth2rxReth_data");
	static stream<exhMeta>          rxReth2rxCheck_meta("rxReth2rxCheck_meta");
	static stream<ExHeader<WIDTH> > rxReth2rxLength_hdr("rxReth2rxLength_hdr");
	static stream<net_axis<WIDTH> > rxReth2rxDrop_data("rxReth2rxDrop_data");
	static stream<rxStateReq>       rxCheck2stateTable_req("rxCheck2stateTable_req");
	static stream<rxStateRsp>       stateTable2rxCheck_rsp("stateTable2rxCheck_rsp");
	static stream<ibhMeta>          rxCheck2rxRspFsm_meta("rxCheck2rxRspFsm_meta");
	static stream<ackEvent>         rxCheck2ackMerge_ack("rxCheck2ackMerge_ack");
	static stream<sackEvent>        rxCheck2txSched_sack("rxCheck2txSched_sack");
	static stream<nackEvent>        rxCheck2txSched_nack("rxCheck2txSched_nack");
	static stream<bool>             rxCheck2rxDrop_drop("rxCheck2rxDrop_drop");
	static stream<fwdPolicy>        rxCheck2rxLength_policy("rxCheck2rxLength_policy");
	static stream<net_axis<WIDTH> > rxDrop2rxSplit_data("rxDrop2rxSplit_data");
	static stream<ap_uint<16> >     rxLength2rxRspFsm_len("rxLength2rxRspFsm_len");
	static stream<ExHeader<WIDTH> > rxLength2rxRspFsm_hdr("rxLength2rxRspFsm_hdr");
	static stream<dmaState>         msnTable2rxRspFsm_rsp("msnTable2rxRspFsm_rsp");
	static stream<rxMsnReq>         rxRspFsm2msnTable_req("rxRspFsm2msnTable_req");
	static stream<rxImmReq>         rxRspFsm2immTable_req("rxRspFsm2immTable_req");
	static stream<ackEvent>         rxRspFsm2ackMerge_ack("rxRspFsm2ackMerge_ack");
	static stream<ackEvent>         ackMerge2txSched_ack("ackMerge2txSched_ack");
	static stream<pkgSplit>         rxRspFsm2rxSplit_meta("rxRspFsm2rxSplit_meta");
	static stream<pkgShift>         rxRspFsm2rxMerge_meta("rxRspFsm2rxMerge_meta");
	static stream<net_axis<WIDTH> > rxSplit2rethShift_data("rxSplit2rethShift_data");
	static stream<net_axis<WIDTH> > rxSplit2rethImmShift_data("rxSplit2rethImmShift_data");
	static stream<net_axis<WIDTH> > rxSplit2rxMerge_data("rxSplit2rxMerge_data");
	static stream<net_axis<WIDTH> > rethShift2rxMerge_data("rethShift2rxMerge_data");
	static stream<net_axis<WIDTH> > rethImmShift2rxMerge_data("rethImmShift2rxMerge_data");
	#pragma HLS STREAM depth=4 variable=rxMeth2rxReth_meta
	#pragma HLS STREAM depth=4 variable=rxMeth2rxReth_data
	#pragma HLS STREAM depth=2 variable=rxReth2rxCheck_meta
	#pragma HLS STREAM depth=8 variable=rxReth2rxLength_hdr
	#pragma HLS STREAM depth=32 variable=rxReth2rxDrop_data
	#pragma HLS STREAM depth=2 variable=rxCheck2stateTable_req
	#pragma HLS STREAM depth=2 variable=stateTable2rxCheck_rsp
	#pragma HLS STREAM depth=2 variable=rxCheck2rxRspFsm_meta
	#pragma HLS STREAM depth=2 variable=rxCheck2ackMerge_ack
	#pragma HLS STREAM depth=8 variable=rxCheck2txSched_sack
	#pragma HLS STREAM depth=8 variable=rxCheck2txSched_nack
	#pragma HLS STREAM depth=2 variable=rxCheck2rxDrop_drop
	#pragma HLS STREAM depth=2 variable=rxCheck2rxLength_policy
	#pragma HLS STREAM depth=32 variable=rxDrop2rxSplit_data
	#pragma HLS STREAM depth=4 variable=rxLength2rxRspFsm_len
	#pragma HLS STREAM depth=2 variable=rxLength2rxRspFsm_hdr
	#pragma HLS STREAM depth=2 variable=msnTable2rxRspFsm_rsp
	#pragma HLS STREAM depth=2 variable=rxRspFsm2msnTable_req
	#pragma HLS STREAM depth=8 variable=rxRspFsm2immTable_req
	#pragma HLS STREAM depth=2 variable=rxRspFsm2ackMerge_ack
	#pragma HLS STREAM depth=32 variable=ackMerge2txSched_ack
	#pragma HLS STREAM depth=2 variable=rxRspFsm2rxSplit_meta
	#pragma HLS STREAM depth=2 variable=rxRspFsm2rxMerge_meta
	#pragma HLS STREAM depth=4 variable=rxSplit2rethShift_data
	#pragma HLS STREAM depth=4 variable=rxSplit2rethImmShift_data
	#pragma HLS STREAM depth=4 variable=rxSplit2rxMerge_data
	#pragma HLS STREAM depth=4 variable=rethShift2rxMerge_data
	#pragma HLS STREAM depth=4 variable=rethImmShift2rxMerge_data
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=rxReth2rxCheck_meta compact=bit
	#pragma HLS aggregate variable=rxReth2rxLength_hdr compact=bit
	#pragma HLS aggregate variable=rxCheck2stateTable_req compact=bit
	#pragma HLS aggregate variable=stateTable2rxCheck_rsp compact=bit
	#pragma HLS aggregate variable=rxCheck2rxRspFsm_meta compact=bit
	#pragma HLS aggregate variable=rxCheck2ackMerge_ack compact=bit
	#pragma HLS aggregate variable=rxCheck2txSched_sack compact=bit
	#pragma HLS aggregate variable=rxCheck2txSched_nack compact=bit
	#pragma HLS aggregate variable=rxCheck2rxLength_policy compact=bit
	#pragma HLS aggregate variable=rxLength2rxRspFsm_hdr compact=bit
	#pragma HLS aggregate variable=msnTable2rxRspFsm_rsp compact=bit
	#pragma HLS aggregate variable=rxRspFsm2msnTable_req compact=bit
	#pragma HLS aggregate variable=rxRspFsm2immTable_req compact=bit
	#pragma HLS aggregate variable=rxRspFsm2ackMerge_ack compact=bit
	#pragma HLS aggregate variable=ackMerge2txSched_ack compact=bit
	#pragma HLS bind_storage variable=ackMerge2txSched_ack type=FIFO impl=LUTRAM
	#pragma HLS aggregate variable=rxRspFsm2rxSplit_meta compact=bit
	#pragma HLS aggregate variable=rxRspFsm2rxMerge_meta compact=bit
#else
	#pragma HLS DATA_PACK variable=rxReth2rxCheck_meta
	#pragma HLS DATA_PACK variable=rxReth2rxLength_hdr
	#pragma HLS DATA_PACK variable=rxCheck2stateTable_req
	#pragma HLS DATA_PACK variable=stateTable2rxCheck_rsp
	#pragma HLS DATA_PACK variable=rxCheck2rxRspFsm_meta
	#pragma HLS DATA_PACK variable=rxCheck2ackMerge_ack
	#pragma HLS DATA_PACK variable=rxCheck2txSched_sack
	#pragma HLS DATA_PACK variable=rxCheck2txSched_nack
	#pragma HLS DATA_PACK variable=rxCheck2rxLength_policy
	#pragma HLS DATA_PACK variable=rxLength2rxRspFsm_hdr
	#pragma HLS DATA_PACK variable=msnTable2rxRspFsm_rsp
	#pragma HLS DATA_PACK variable=rxRspFsm2msnTable_req
	#pragma HLS DATA_PACK variable=rxRspFsm2immTable_req
	#pragma HLS DATA_PACK variable=rxRspFsm2ackMerge_ack
	#pragma HLS DATA_PACK variable=ackMerge2txSched_ack
	#pragma HLS DATA_PACK variable=rxRspFsm2rxSplit_meta
	#pragma HLS DATA_PACK variable=rxRspFsm2rxMerge_meta
#endif

	rx_rsp_parse_meth<WIDTH, INSTID>(
		rxRoute2rsp_data,
		rxBth2rxMeth_meta,
		rxMeth2rxReth_meta,
		rxMeth2rxReth_data
	);

	rx_rsp_parse_reth<WIDTH, INSTID>(
		rxMeth2rxReth_data,
		rxMeth2rxReth_meta,
		rxReth2rxCheck_meta,
		rxReth2rxLength_hdr,
		rxReth2rxDrop_data,
		rxReth2mrTable_req,
		mrTable2rxReth_rsp
	);

	rx_rsp_check<INSTID>(
#ifdef DBG_IBV
		m_axis_dbg_1,
#endif
		rxBth2rxCheck_meta,
		rxRoute2rxCheck_udp,
		rxReth2rxCheck_meta,
		rxDispatch2rxCheck_probe,
		stateTable2rxCheck_rsp,
		rxCheck2stateTable_req,
		rxCheck2rxRspFsm_meta,
		rxCheck2ackMerge_ack,
		rxCheck2txSched_sack,
		rxCheck2txSched_nack,
		rxCheck2rxDrop_drop,
		rxCheck2rxLength_policy,
		regInvalidPsnDropCount
	);

	rx_rsp_drop<WIDTH, INSTID>(rxReth2rxDrop_data, rxCheck2rxDrop_drop, rxDrop2rxSplit_data);

	rx_rsp_length<WIDTH, INSTID>(rxRoute2rxLength_meta, rxReth2rxLength_hdr, rxCheck2rxLength_policy, rxLength2rxRspFsm_len, rxLength2rxRspFsm_hdr);

	rx_rsp_fsm<WIDTH, INSTID>(
#ifdef DBG_IBV
		m_axis_dbg_2,
#endif
		rxCheck2rxRspFsm_meta,
		rxLength2rxRspFsm_len,
		msnTable2rxRspFsm_rsp,
		rxLength2rxRspFsm_hdr,
		m_axis_mem_write_cmd,
		rxRspFsm2msnTable_req,
		rxRspFsm2immTable_req,
		rxRspFsm2ackMerge_ack,
		rxRspFsm2rxSplit_meta,
		rxRspFsm2rxMerge_meta
	);

	rx_rsp_payload_split<WIDTH, INSTID>(
		rxRspFsm2rxSplit_meta,
		rxDrop2rxSplit_data,
		rxSplit2rethShift_data,
		rxSplit2rethImmShift_data,
		rxSplit2rxMerge_data
	);

	// ACKs from rx_rsp_fsm and from rx_rsp_check go to the same TX queue
	stream_merger<ackEvent>(rxRspFsm2ackMerge_ack, rxCheck2ackMerge_ack, ackMerge2txSched_ack);

	// remove the 16 byte RETH, or the 20 byte RETH + ImmDt, from the payload
	rshiftWordByOffset<net_axis<WIDTH>, WIDTH, 12, ((RETH_SIZE%WIDTH)/8), INSTID>(rxSplit2rethShift_data, rethShift2rxMerge_data);
	rshiftWordByOffset<net_axis<WIDTH>, WIDTH, 14, (((RETH_SIZE + IMMDT_SIZE)%WIDTH)/8), INSTID>(rxSplit2rethImmShift_data, rethImmShift2rxMerge_data);

	rx_rsp_payload_merge<WIDTH, INSTID>(rxRspFsm2rxMerge_meta, rethShift2rxMerge_data, rethImmShift2rxMerge_data, rxSplit2rxMerge_data, m_axis_mem_write_data);

	// TX: build WRITE, ACK, SACK and NACK packets

	static stream<event>            txWqe2txSched_meta("txWqe2txSched_meta");
	static stream<memCmdInternal>   txWqe2memRead_cmd("txWqe2memRead_cmd");
	static stream<pkgInfo>          memRead2txSplit_info("memRead2txSplit_info");
	static stream<net_axis<WIDTH> > txSplit2aethShift_data("txSplit2aethShift_data");
	static stream<net_axis<WIDTH> > txSplit2rethShift_data("txSplit2rethShift_data");
	static stream<net_axis<WIDTH> > txSplit2txAppend_raw("txSplit2txAppend_raw");
	static stream<net_axis<WIDTH> > aethShift2txAppend_data("aethShift2txAppend_data");
	static stream<net_axis<WIDTH> > rethShift2txAppend_data("rethShift2txAppend_data");
	static stream<ibhMeta>          txSched2txBth_meta("txSched2txBth_meta");
	static stream<event>            txSched2txExt_meta("txSched2txExt_meta");
	static stream<sackEvent>        txSched2txExt_sack("txSched2txExt_sack");
	static stream<nackEvent>        txSched2txExt_nack("txSched2txExt_nack");
	static stream<ap_uint<16> >     txSched2connTable_req("txSched2connTable_req");
	static stream<ap_uint<24> >     txSched2txOutMeta_ip("txSched2txOutMeta_ip"); // mrcTxIpInfo
	static stream<ap_uint<16> >     txExt2msnTable_req("txExt2msnTable_req");
	static stream<txMsnRsp>         msnTable2txExt_rsp("msnTable2txExt_rsp");
	static stream<ap_uint<16> >     txExt2connTable_req("txExt2connTable_req");
	static stream<ap_uint<24> >     connTable2txExt_rsp("connTable2txExt_rsp");
	static stream<ap_uint<16> >     txExt2txOutMeta_len("txExt2txOutMeta_len");
	static stream<txPacketInfo>     txExt2txAppend_info("txExt2txAppend_info");
	static stream<net_axis<WIDTH> > txExt2txAppend_data("txExt2txAppend_data");
	static stream<net_axis<WIDTH> > txAppend2bthShift_data("txAppend2bthShift_data");
	static stream<net_axis<WIDTH> > bthShift2txOut_data("bthShift2txOut_data");
	static stream<txStateReq>       txBth2stateTable_req("txBth2stateTable_req");
	static stream<stateTableEntry>  stateTable2txBth_rsp("stateTable2txBth_rsp");
	static stream<BaseTransportHeader<WIDTH> > txBth2txOut_hdr("txBth2txOut_hdr");
	static stream<connTableEntry>   connTable2txOutMeta_rsp("connTable2txOutMeta_rsp");
	static stream<ap_uint<24> >     txOutMeta2txBth_dstQp("txOutMeta2txBth_dstQp");
	#pragma HLS STREAM depth=32 variable=txWqe2txSched_meta
	#pragma HLS STREAM depth=2 variable=txWqe2memRead_cmd
	#pragma HLS STREAM depth=128 variable=memRead2txSplit_info
	#pragma HLS STREAM depth=4 variable=txSplit2aethShift_data
	#pragma HLS STREAM depth=4 variable=txSplit2rethShift_data
	#pragma HLS STREAM depth=4 variable=txSplit2txAppend_raw
	#pragma HLS STREAM depth=2 variable=aethShift2txAppend_data
	#pragma HLS STREAM depth=2 variable=rethShift2txAppend_data
	#pragma HLS STREAM depth=8 variable=txSched2txBth_meta
	#pragma HLS STREAM depth=4 variable=txSched2txExt_meta
	#pragma HLS STREAM depth=4 variable=txSched2txExt_sack
	#pragma HLS STREAM depth=4 variable=txSched2txExt_nack
	#pragma HLS STREAM depth=2 variable=txSched2connTable_req
	#pragma HLS STREAM depth=16 variable=txSched2txOutMeta_ip
	#pragma HLS STREAM depth=2 variable=txExt2msnTable_req
	#pragma HLS STREAM depth=2 variable=msnTable2txExt_rsp
	#pragma HLS STREAM depth=2 variable=txExt2connTable_req
	#pragma HLS STREAM depth=2 variable=connTable2txExt_rsp
	#pragma HLS STREAM depth=4 variable=txExt2txOutMeta_len
	#pragma HLS STREAM depth=2 variable=txExt2txAppend_info
	#pragma HLS STREAM depth=4 variable=txExt2txAppend_data
	#pragma HLS STREAM depth=2 variable=txAppend2bthShift_data
	#pragma HLS STREAM depth=8 variable=bthShift2txOut_data
	#pragma HLS STREAM depth=2 variable=txBth2stateTable_req
	#pragma HLS STREAM depth=2 variable=stateTable2txBth_rsp
	#pragma HLS STREAM depth=2 variable=txBth2txOut_hdr
	#pragma HLS STREAM depth=8 variable=connTable2txOutMeta_rsp
	#pragma HLS STREAM depth=2 variable=txOutMeta2txBth_dstQp
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=txWqe2memRead_cmd compact=bit
	#pragma HLS aggregate variable=txSched2txExt_meta compact=bit
	#pragma HLS aggregate variable=txSched2txExt_sack compact=bit
	#pragma HLS aggregate variable=txSched2txExt_nack compact=bit
	#pragma HLS aggregate variable=msnTable2txExt_rsp compact=bit
	#pragma HLS aggregate variable=txExt2txAppend_info compact=bit
	#pragma HLS aggregate variable=txBth2stateTable_req compact=bit
	#pragma HLS aggregate variable=stateTable2txBth_rsp compact=bit
	#pragma HLS aggregate variable=txBth2txOut_hdr compact=bit
#else
	#pragma HLS DATA_PACK variable=txWqe2memRead_cmd
	#pragma HLS DATA_PACK variable=txSched2txExt_meta
	#pragma HLS DATA_PACK variable=txSched2txExt_sack
	#pragma HLS DATA_PACK variable=txSched2txExt_nack
	#pragma HLS DATA_PACK variable=msnTable2txExt_rsp
	#pragma HLS DATA_PACK variable=txExt2txAppend_info
	#pragma HLS DATA_PACK variable=txBth2stateTable_req
	#pragma HLS DATA_PACK variable=stateTable2txBth_rsp
	#pragma HLS DATA_PACK variable=txBth2txOut_hdr
#endif

	tx_req_wqe<INSTID>(
		s_axis_sq_meta,
#ifdef RETRANS_EN
		retrans2txWqe_evt,
		txWqe2retrans_addrLen,
#endif
		txWqe2memRead_cmd,
		txWqe2txSched_meta,
		txWqe2rxReqFsm_err,
		txWqe2lmrTable_req,
		lmrTable2txWqe_rsp,
		stateTable2txWqe_evt,
#ifdef RETRANS_EN
		txWqe2retrans_evt,
#endif
		txWqe2rxReqOut_err,
		regRetransCount
	);

	tx_payload_split<WIDTH, INSTID>(
		memRead2txSplit_info,
		s_axis_mem_read_data,
		txSplit2aethShift_data,
		txSplit2rethShift_data,
		txSplit2txAppend_raw
	);

	// picks the next packet to send: ACK, then NACK, then SACK, then WRITE
	tx_sched<INSTID>(
		ackMerge2txSched_ack,
		rxCheck2txSched_sack,
		rxCheck2txSched_nack,
		txWqe2txSched_meta,
		txSched2connTable_req,
		txSched2txOutMeta_ip,
		txSched2txBth_meta,
		txSched2txExt_meta,
		txSched2txExt_sack,
		txSched2txExt_nack
	);

	// make room for the 4 byte AETH, or the 16 byte RETH, in front of the payload
	lshiftWordByOctet<WIDTH, 12, ((AETH_SIZE%WIDTH)/8), INSTID>(txSplit2aethShift_data, aethShift2txAppend_data);
	lshiftWordByOctet<WIDTH, 13, ((RETH_SIZE%WIDTH)/8), INSTID>(txSplit2rethShift_data, rethShift2txAppend_data);

	tx_hdr_ext<WIDTH, INSTID>(
		txSched2txExt_meta,
		txSched2txExt_sack,
		txSched2txExt_nack,
		msnTable2txExt_rsp,
		txExt2msnTable_req,
		txExt2connTable_req,
		connTable2txExt_rsp,
		txExt2txOutMeta_len,
		txExt2txAppend_info,
#ifdef RETRANS_EN
		txExt2timer_set,
#endif
		txExt2txAppend_data
	);

	tx_payload_append<WIDTH, INSTID>(txExt2txAppend_info, txExt2txAppend_data, aethShift2txAppend_data, rethShift2txAppend_data, txSplit2txAppend_raw, txAppend2bthShift_data);

	// make room for the 12 byte BTH
	lshiftWordByOctet<WIDTH, 11, ((BTH_SIZE%WIDTH)/8), INSTID>(txAppend2bthShift_data, bthShift2txOut_data);

	tx_hdr_bth<WIDTH, INSTID>(
		txSched2txBth_meta,
		txOutMeta2txBth_dstQp,
		stateTable2txBth_rsp,
		txBth2stateTable_req,
#ifdef RETRANS_EN
		txBth2retrans_meta,
#endif
		txBth2txOut_hdr
	);

	tx_out_data<WIDTH, INSTID>(txBth2txOut_hdr, bthShift2txOut_data, m_axis_tx_data, regIbvCountTx);

	tx_out_meta(connTable2txOutMeta_rsp, txExt2txOutMeta_len, txSched2txOutMeta_ip, m_axis_tx_meta, txOutMeta2txBth_dstQp);

	tx_req_mem_read<WIDTH>(txWqe2memRead_cmd, m_axis_mem_read_cmd, memRead2txSplit_info);

	// per QP state

	conn_table<INSTID>(
		txSched2connTable_req,
		s_axis_qp_conn_interface,
		connTable2txOutMeta_rsp,
		txExt2connTable_req,
		connTable2txExt_rsp
	);

	state_table<INSTID>(
		rxCheck2stateTable_req,
		rxReqFsm2stateTable_req,
		txBth2stateTable_req,
		qpCtrl2stateTable_req,
		stateTable2rxCheck_rsp,
		stateTable2rxReqFsm_rsp,
		stateTable2txBth_rsp,
		stateTable2qpCtrl_rsp,
		stateTable2txWqe_evt,
		m_axis_qp_state
	);

	msn_table<INSTID>(
		rxRspFsm2msnTable_req,
		txExt2msnTable_req,
		qpCtrl2msnTable_init,
		msnTable2rxRspFsm_rsp,
		msnTable2txExt_rsp
	);

	imm_table<INSTID>(rxRspFsm2immTable_req, m_axis_rx_imm_meta);

	// retransmission of WRITEs that are not acknowledged

#ifdef RETRANS_EN
	retrans_insert_merge(txBth2retrans_meta, txWqe2retrans_addrLen, retransInsert2retrans_req);

	transport_timer<INSTID>(
		rxReqFsm2timer_clear,
		txExt2timer_set,
		timer2retrans_req,
		timer2rxReqFsm_err
	);

	retransmitter<INSTID>(
		rxReqFsm2retrans_upd,
		retrans2rxReqOut_init,
		rxReqFsm2retrans_req,
		timer2retrans_req,
		retransInsert2retrans_req,
		retrans2txWqe_evt,
		txWqe2retrans_evt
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
	stream<txMeta>& s_axis_sq_meta,                             \
	stream<ackMeta>& m_axis_rx_ack_meta,                        \
	stream<immMeta>& m_axis_rx_imm_meta,                        \
	stream<qpStateEvent>& m_axis_qp_state,                      \
	stream<memCmd>& m_axis_mem_write_cmd,                       \
	stream<memCmd>& m_axis_mem_read_cmd,                        \
	stream<net_axis<DATA_WIDTH> >& m_axis_mem_write_data,       \
	stream<net_axis<DATA_WIDTH> >& s_axis_mem_read_data,        \
	stream<qpContext>& s_axis_qp_interface,                     \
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
	stream<txMeta>& s_axis_sq_meta,                             \
	stream<ackMeta>& m_axis_rx_ack_meta,                        \
	stream<immMeta>& m_axis_rx_imm_meta,                        \
	stream<qpStateEvent>& m_axis_qp_state,                      \
	stream<memCmd>& m_axis_mem_write_cmd,                       \
	stream<memCmd>& m_axis_mem_read_cmd,                        \
	stream<net_axis<DATA_WIDTH> >& m_axis_mem_write_data,       \
	stream<net_axis<DATA_WIDTH> >& s_axis_mem_read_data,        \
	stream<qpContext>& s_axis_qp_interface,                     \
	stream<ifConnReq>& s_axis_qp_conn_interface,                \
	ap_uint<32>& regInvalidPsnDropCount,                        \
	ap_uint<32>& regRetransCount,                               \
	ap_uint<32>& regIbvCountRx,                                 \
	ap_uint<32>& regIbvCountTx                                  \
);
#endif

mrc_transport_protocol_spec_decla(0);
mrc_transport_protocol_spec_decla(1);
