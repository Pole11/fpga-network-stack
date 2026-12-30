#pragma once

#include "reconic_types.hpp"

// The RecoNIC porting layer: mrc_reconic is the engine with the ports ERNIC has in RecoNIC.
// NOT WORKING YET: the wrapper is complete, the processes are to be written. Building it gives one error per process.
//
//   role (shell_port.hpp)  process                  status
//   work_request           reconic_work_request     to write
//   qp_command             reconic_registers        to write
//   qp_connection          reconic_registers        to write
//   completion             reconic_completion       to write
//   immediate              reconic_immediate        to write
//   qp_event               reconic_qp_event         to write
//   mem_read               reconic_mem_read         to write
//   mem_write              reconic_mem_write        to write

// qp_command and qp_connection: AXI4-Lite register writes -> qpCmd, ifConnReq, doorbells and queue addresses
template <int INSTID>
void reconic_registers(
	hls::stream<shellRegWrite>&   s_axis_reg_write,
	hls::stream<qpCmd>&           reconic_2_mrc_qp_command,
	hls::stream<ifConnReq>&       reconic_2_mrc_qp_connection,
	hls::stream<reconicDoorbell>& registers_2_work_request,
	hls::stream<reconicQueues>&   registers_2_work_request_queues,
	hls::stream<reconicQueues>&   registers_2_completion_queues
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("reconic_registers: collect the registers of a QP, then write one QP_SETUP and one ifConnReq. A write to SQPI is a doorbell");
}

// work_request: doorbell -> read the WQEs from the send queue -> one workReq per packet of at most PMTU bytes
template <int WIDTH, int INSTID>
void reconic_work_request(
	hls::stream<reconicDoorbell>&  registers_2_work_request,
	hls::stream<reconicQueues>&    registers_2_work_request_queues,
	hls::stream<shellAxiCmd>&      m_axis_wqe_read_cmd,
	hls::stream<net_axis<WIDTH> >& s_axis_wqe_read_data,
	hls::stream<workReq>&          reconic_2_mrc_work_request
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("reconic_work_request: fetch reconicWqe, split the message into FIRST/MIDDLE/LAST or ONLY, msgLen = length, user = wrid, lst = 1 on the last packet");
}

// completion: workCpl with lst = 1 -> entry in the completion queue and the CQHEAD counter of the QP
template <int WIDTH, int INSTID>
void reconic_completion(
	hls::stream<workCpl>&          mrc_2_reconic_completion,
	hls::stream<reconicQueues>&    registers_2_completion_queues,
	hls::stream<shellAxiCmd>&      m_axis_cqe_write_cmd,
	hls::stream<net_axis<WIDTH> >& m_axis_cqe_write_data,
	hls::stream<shellRegWrite>&    m_axis_cq_head
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("reconic_completion: at lst = 1 write a reconicCqe, wrid = user, then update CQHEAD. An error in any packet of the message is an error of the message");
}

// mem_read: memReadCmd -> AXI4-MM read of the payload
template <int INSTID>
void reconic_mem_read(
	hls::stream<memReadCmd>&  mrc_2_reconic_mem_read,
	hls::stream<shellAxiCmd>& m_axis_payload_read_cmd
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("reconic_mem_read: write addr and len of every command, in order");
}

// mem_write: memWriteCmd -> AXI4-MM write of the payload. The responses tell reconic_immediate when the data is in memory
template <int INSTID>
void reconic_mem_write(
	hls::stream<memWriteCmd>&    mrc_2_reconic_mem_write,
	hls::stream<shellAxiCmd>&    m_axis_payload_write_cmd,
	hls::stream<shellAxiStatus>& s_axis_payload_write_status,
	hls::stream<ap_uint<1>>&     mem_write_2_immediate
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("reconic_mem_write: write addr and len of every command, in order. When the response of a command with lst = 1 arrives write to mem_write_2_immediate");
}

// immediate: immMeta -> the host is told that a WRITE with immediate arrived, after its data is in memory
template <int INSTID>
void reconic_immediate(
	hls::stream<immMeta>&    mrc_2_reconic_immediate,
	hls::stream<ap_uint<1>>& mem_write_2_immediate,
	hls::stream<immMeta>&    m_axis_recv_immediate
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("reconic_immediate: hold the ImmDts of a packet until mem_write_2_immediate (one per packet, used up at last = 1), do not wait when nodata = 1");
}

// qp_event: qpStateEvent -> status register with the QPs in ERROR
template <int INSTID>
void reconic_qp_event(
	hls::stream<qpStateEvent>&  mrc_2_reconic_qp_event,
	hls::stream<shellRegWrite>& m_axis_qp_status
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("reconic_qp_event: update the status register of the QP");
}

// The engine with the ports of RecoNIC. The m_axi_rdma_* names in the comments are the ports of ERNIC in RecoNIC (rdma_rn_wrapper.sv)
template <int WIDTH, int INSTID>
void mrc_reconic(
	// network, after ipv4 / udp / crc: straight
	hls::stream<ipUdpMeta>& s_axis_rx_meta,
	hls::stream<net_axis<WIDTH> >& s_axis_rx_data,
	hls::stream<ipUdpMeta>& m_axis_tx_meta,
	hls::stream<net_axis<WIDTH> >& m_axis_tx_data,

	// AXI4-Lite: register writes of the host in, status registers out
	hls::stream<shellRegWrite>& s_axis_reg_write,
	hls::stream<shellRegWrite>& m_axis_cq_head,
	hls::stream<shellRegWrite>& m_axis_qp_status,

	// m_axi_rdma_get_wqe: send queue
	hls::stream<shellAxiCmd>& m_axis_wqe_read_cmd,
	hls::stream<net_axis<WIDTH> >& s_axis_wqe_read_data,

	// m_axi_rdma_completion: completion queue
	hls::stream<shellAxiCmd>& m_axis_cqe_write_cmd,
	hls::stream<net_axis<WIDTH> >& m_axis_cqe_write_data,

	// m_axi_rdma_get_payload: payload of the packets to send
	hls::stream<shellAxiCmd>& m_axis_payload_read_cmd,
	hls::stream<net_axis<WIDTH> >& s_axis_payload_read_data,

	// m_axi_rdma_send_write_payload: payload of the received packets
	hls::stream<shellAxiCmd>& m_axis_payload_write_cmd,
	hls::stream<net_axis<WIDTH> >& m_axis_payload_write_data,
	hls::stream<shellAxiStatus>& s_axis_payload_write_status,

	// received immediates. ERNIC reports them through its receive queue, the port has to choose how the library gets them
	hls::stream<immMeta>& m_axis_recv_immediate,

	// debug
#ifdef DBG_IBV
	hls::stream<psnPkg>& m_axis_dbg_0,
	hls::stream<psnPkg>& m_axis_dbg_1,
	hls::stream<psnPkg>& m_axis_dbg_2,
#endif
	ap_uint<32>& regInvalidPsnDropCount,
	ap_uint<32>& regRetransCount,
	ap_uint<32>& regIbvCountRx,
	ap_uint<32>& regIbvCountTx
) {
#pragma HLS INLINE

	static hls::stream<workReq> reconic_2_mrc_work_request("reconic_2_mrc_work_request");
	static hls::stream<qpCmd> reconic_2_mrc_qp_command("reconic_2_mrc_qp_command");
	static hls::stream<ifConnReq> reconic_2_mrc_qp_connection("reconic_2_mrc_qp_connection");
	static hls::stream<workCpl> mrc_2_reconic_completion("mrc_2_reconic_completion");
	static hls::stream<immMeta> mrc_2_reconic_immediate("mrc_2_reconic_immediate");
	static hls::stream<qpStateEvent> mrc_2_reconic_qp_event("mrc_2_reconic_qp_event");
	static hls::stream<memReadCmd> mrc_2_reconic_mem_read("mrc_2_reconic_mem_read");
	static hls::stream<memWriteCmd> mrc_2_reconic_mem_write("mrc_2_reconic_mem_write");
	static hls::stream<reconicDoorbell> registers_2_work_request("registers_2_work_request");
	static hls::stream<reconicQueues> registers_2_work_request_queues("registers_2_work_request_queues");
	static hls::stream<reconicQueues> registers_2_completion_queues("registers_2_completion_queues");
	static hls::stream<ap_uint<1>> mem_write_2_immediate("mem_write_2_immediate");
	#pragma HLS STREAM depth=2 variable=reconic_2_mrc_work_request
	#pragma HLS STREAM depth=2 variable=reconic_2_mrc_qp_command
	#pragma HLS STREAM depth=2 variable=reconic_2_mrc_qp_connection
	#pragma HLS STREAM depth=2 variable=mrc_2_reconic_completion
	#pragma HLS STREAM depth=2 variable=mrc_2_reconic_immediate
	#pragma HLS STREAM depth=2 variable=mrc_2_reconic_qp_event
	#pragma HLS STREAM depth=2 variable=mrc_2_reconic_mem_read
	#pragma HLS STREAM depth=2 variable=mrc_2_reconic_mem_write
	#pragma HLS STREAM depth=2 variable=registers_2_work_request
	#pragma HLS STREAM depth=2 variable=registers_2_work_request_queues
	#pragma HLS STREAM depth=2 variable=registers_2_completion_queues
	#pragma HLS STREAM depth=2 variable=mem_write_2_immediate
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=reconic_2_mrc_work_request compact=bit
	#pragma HLS aggregate variable=reconic_2_mrc_qp_command compact=bit
	#pragma HLS aggregate variable=reconic_2_mrc_qp_connection compact=bit
	#pragma HLS aggregate variable=mrc_2_reconic_completion compact=bit
	#pragma HLS aggregate variable=mrc_2_reconic_immediate compact=bit
	#pragma HLS aggregate variable=mrc_2_reconic_qp_event compact=bit
	#pragma HLS aggregate variable=mrc_2_reconic_mem_read compact=bit
	#pragma HLS aggregate variable=mrc_2_reconic_mem_write compact=bit
	#pragma HLS aggregate variable=registers_2_work_request compact=bit
	#pragma HLS aggregate variable=registers_2_work_request_queues compact=bit
	#pragma HLS aggregate variable=registers_2_completion_queues compact=bit
	#pragma HLS aggregate variable=mem_write_2_immediate compact=bit
#else
	#pragma HLS DATA_PACK variable=reconic_2_mrc_work_request
	#pragma HLS DATA_PACK variable=reconic_2_mrc_qp_command
	#pragma HLS DATA_PACK variable=reconic_2_mrc_qp_connection
	#pragma HLS DATA_PACK variable=mrc_2_reconic_completion
	#pragma HLS DATA_PACK variable=mrc_2_reconic_immediate
	#pragma HLS DATA_PACK variable=mrc_2_reconic_qp_event
	#pragma HLS DATA_PACK variable=mrc_2_reconic_mem_read
	#pragma HLS DATA_PACK variable=mrc_2_reconic_mem_write
	#pragma HLS DATA_PACK variable=registers_2_work_request
	#pragma HLS DATA_PACK variable=registers_2_work_request_queues
	#pragma HLS DATA_PACK variable=registers_2_completion_queues
	#pragma HLS DATA_PACK variable=mem_write_2_immediate
#endif

	// 1. shell -> engine
	reconic_registers<INSTID>(s_axis_reg_write, reconic_2_mrc_qp_command, reconic_2_mrc_qp_connection,
		registers_2_work_request, registers_2_work_request_queues, registers_2_completion_queues);
	reconic_work_request<WIDTH, INSTID>(registers_2_work_request, registers_2_work_request_queues,
		m_axis_wqe_read_cmd, s_axis_wqe_read_data, reconic_2_mrc_work_request);

	// 2. the engine
	mrc_transport_protocol<WIDTH, INSTID>(
		s_axis_rx_meta,
		s_axis_rx_data,
		m_axis_tx_meta,
		m_axis_tx_data,
		reconic_2_mrc_work_request,
		mrc_2_reconic_completion,
		mrc_2_reconic_immediate,
		mrc_2_reconic_qp_event,
		mrc_2_reconic_mem_write,
		mrc_2_reconic_mem_read,
		m_axis_payload_write_data,
		s_axis_payload_read_data,
		reconic_2_mrc_qp_command,
		reconic_2_mrc_qp_connection,
#ifdef DBG_IBV
		m_axis_dbg_0,
		m_axis_dbg_1,
		m_axis_dbg_2,
#endif
		regInvalidPsnDropCount,
		regRetransCount,
		regIbvCountRx,
		regIbvCountTx
	);

	// 3. engine -> shell
	reconic_completion<WIDTH, INSTID>(mrc_2_reconic_completion, registers_2_completion_queues,
		m_axis_cqe_write_cmd, m_axis_cqe_write_data, m_axis_cq_head);
	reconic_mem_read<INSTID>(mrc_2_reconic_mem_read, m_axis_payload_read_cmd);
	reconic_mem_write<INSTID>(mrc_2_reconic_mem_write, m_axis_payload_write_cmd, s_axis_payload_write_status, mem_write_2_immediate);
	reconic_immediate<INSTID>(mrc_2_reconic_immediate, mem_write_2_immediate, m_axis_recv_immediate);
	reconic_qp_event<INSTID>(mrc_2_reconic_qp_event, m_axis_qp_status);
}
