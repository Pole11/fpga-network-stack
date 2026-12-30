#pragma once

#include "corundum_types.hpp"

// The Corundum/Taxi porting layer: mrc_corundum is the engine with the ports of the application block of Corundum (mqnic_app_block).
// NOT WORKING YET: the wrapper is complete, the processes are to be written. Building it gives one error per process.
//
//   role (shell_port.hpp)  process                  status
//   work_request           corundum_work_request    to write
//   qp_command             corundum_registers       to write
//   qp_connection          corundum_registers       to write
//   completion             corundum_completion      to write
//   immediate              corundum_immediate       to write
//   qp_event               corundum_qp_event        to write
//   mem_read               corundum_mem_read        to write
//   mem_write              corundum_mem_write       to write

// qp_command and qp_connection: writes on s_axil_app_ctrl -> qpCmd, ifConnReq and doorbells
template <int INSTID>
void corundum_registers(
	hls::stream<shellRegWrite>& s_axis_reg_write,
	hls::stream<qpCmd>&         corundum_2_mrc_qp_command,
	hls::stream<ifConnReq>&     corundum_2_mrc_qp_connection,
	hls::stream<shellRegWrite>& registers_2_work_request,
	hls::stream<shellRegWrite>& registers_2_completion
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("corundum_registers: define the register map. Pass doorbells and queue addresses to work_request and completion");
}

// work_request: doorbell -> work requests from host memory through the ctrl DMA -> one workReq per packet of at most PMTU bytes
template <int WIDTH, int INSTID>
void corundum_work_request(
	hls::stream<shellRegWrite>&       registers_2_work_request,
	hls::stream<corundumDmaReadDesc>& m_axis_ctrl_dma_read_desc,
	hls::stream<corundumDmaStatus>&   s_axis_ctrl_dma_read_desc_status,
	hls::stream<corundumRamDesc>&     m_axis_ctrl_ram_read_desc,
	hls::stream<net_axis<WIDTH> >&    s_axis_ctrl_ram_read_data,
	hls::stream<workReq>&             corundum_2_mrc_work_request
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("corundum_work_request: define the queue format, fetch the entries, split each message into packets, lst = 1 on the last one");
}

// completion: workCpl with lst = 1 -> completion in host memory through the ctrl DMA
template <int WIDTH, int INSTID>
void corundum_completion(
	hls::stream<workCpl>&              mrc_2_corundum_completion,
	hls::stream<shellRegWrite>&        registers_2_completion,
	hls::stream<corundumRamDesc>&      m_axis_ctrl_ram_write_desc,
	hls::stream<net_axis<WIDTH> >&     m_axis_ctrl_ram_write_data,
	hls::stream<corundumDmaStatus>&    s_axis_ctrl_ram_write_desc_status,
	hls::stream<corundumDmaWriteDesc>& m_axis_ctrl_dma_write_desc,
	hls::stream<corundumDmaStatus>&    s_axis_ctrl_dma_write_desc_status
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("corundum_completion: at lst = 1 write one completion, first to the RAM and then to host memory");
}

// mem_read: memReadCmd -> host memory to RAM (data DMA), then RAM to the payload stream
template <int INSTID>
void corundum_mem_read(
	hls::stream<memReadCmd>&          mrc_2_corundum_mem_read,
	hls::stream<corundumDmaReadDesc>& m_axis_data_dma_read_desc,
	hls::stream<corundumDmaStatus>&   s_axis_data_dma_read_desc_status,
	hls::stream<corundumRamDesc>&     m_axis_data_ram_read_desc,
	hls::stream<corundumDmaStatus>&   s_axis_data_ram_read_desc_status
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("corundum_mem_read: allocate RAM, start the DMA, and read the RAM in the order of the commands even if the DMA ends out of order. Free the RAM at the status");
}

// mem_write: memWriteCmd -> payload stream to RAM, then RAM to host memory (data DMA)
template <int INSTID>
void corundum_mem_write(
	hls::stream<memWriteCmd>&          mrc_2_corundum_mem_write,
	hls::stream<corundumRamDesc>&      m_axis_data_ram_write_desc,
	hls::stream<corundumDmaStatus>&    s_axis_data_ram_write_desc_status,
	hls::stream<corundumDmaWriteDesc>& m_axis_data_dma_write_desc,
	hls::stream<corundumDmaStatus>&    s_axis_data_dma_write_desc_status,
	hls::stream<ap_uint<1>>&           mem_write_2_immediate
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("corundum_mem_write: allocate RAM, store the packet, start the DMA. When a command with lst = 1 and all those before it are done write to mem_write_2_immediate");
}

// immediate: immMeta -> the host is told that a WRITE with immediate arrived, after its data is in memory
template <int INSTID>
void corundum_immediate(
	hls::stream<immMeta>&    mrc_2_corundum_immediate,
	hls::stream<ap_uint<1>>& mem_write_2_immediate,
	hls::stream<immMeta>&    m_axis_recv_immediate
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("corundum_immediate: hold the ImmDts of a packet until mem_write_2_immediate (one per packet, used up at last = 1), do not wait when nodata = 1");
}

// qp_event: qpStateEvent -> status register with the QPs in ERROR
template <int INSTID>
void corundum_qp_event(
	hls::stream<qpStateEvent>&  mrc_2_corundum_qp_event,
	hls::stream<shellRegWrite>& m_axis_qp_status
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	MRC_SHELL_TODO("corundum_qp_event: update the status register of the QP");
}

// The engine with the ports of Corundum. *_dma_* are the ports of mqnic_app_block. *_ram_* go to a dma_client_axis_source or
// dma_client_axis_sink, which own the RAM behind ctrl_dma_ram and data_dma_ram
template <int WIDTH, int INSTID>
void mrc_corundum(
	// network, after ipv4 / udp / crc: straight
	hls::stream<ipUdpMeta>& s_axis_rx_meta,
	hls::stream<net_axis<WIDTH> >& s_axis_rx_data,
	hls::stream<ipUdpMeta>& m_axis_tx_meta,
	hls::stream<net_axis<WIDTH> >& m_axis_tx_data,

	// s_axil_app_ctrl: register writes of the host in, status registers out
	hls::stream<shellRegWrite>& s_axis_reg_write,
	hls::stream<shellRegWrite>& m_axis_qp_status,

	// ctrl DMA: work requests
	hls::stream<corundumDmaReadDesc>& m_axis_ctrl_dma_read_desc,
	hls::stream<corundumDmaStatus>& s_axis_ctrl_dma_read_desc_status,
	hls::stream<corundumRamDesc>& m_axis_ctrl_ram_read_desc,
	hls::stream<net_axis<WIDTH> >& s_axis_ctrl_ram_read_data,

	// ctrl DMA: completions
	hls::stream<corundumRamDesc>& m_axis_ctrl_ram_write_desc,
	hls::stream<net_axis<WIDTH> >& m_axis_ctrl_ram_write_data,
	hls::stream<corundumDmaStatus>& s_axis_ctrl_ram_write_desc_status,
	hls::stream<corundumDmaWriteDesc>& m_axis_ctrl_dma_write_desc,
	hls::stream<corundumDmaStatus>& s_axis_ctrl_dma_write_desc_status,

	// data DMA: payload of the packets to send
	hls::stream<corundumDmaReadDesc>& m_axis_data_dma_read_desc,
	hls::stream<corundumDmaStatus>& s_axis_data_dma_read_desc_status,
	hls::stream<corundumRamDesc>& m_axis_data_ram_read_desc,
	hls::stream<corundumDmaStatus>& s_axis_data_ram_read_desc_status,
	hls::stream<net_axis<WIDTH> >& s_axis_data_ram_read_data,

	// data DMA: payload of the received packets
	hls::stream<corundumRamDesc>& m_axis_data_ram_write_desc,
	hls::stream<corundumDmaStatus>& s_axis_data_ram_write_desc_status,
	hls::stream<net_axis<WIDTH> >& m_axis_data_ram_write_data,
	hls::stream<corundumDmaWriteDesc>& m_axis_data_dma_write_desc,
	hls::stream<corundumDmaStatus>& s_axis_data_dma_write_desc_status,

	// received immediates. The port has to choose how the driver gets them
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

	static hls::stream<workReq> corundum_2_mrc_work_request("corundum_2_mrc_work_request");
	static hls::stream<qpCmd> corundum_2_mrc_qp_command("corundum_2_mrc_qp_command");
	static hls::stream<ifConnReq> corundum_2_mrc_qp_connection("corundum_2_mrc_qp_connection");
	static hls::stream<workCpl> mrc_2_corundum_completion("mrc_2_corundum_completion");
	static hls::stream<immMeta> mrc_2_corundum_immediate("mrc_2_corundum_immediate");
	static hls::stream<qpStateEvent> mrc_2_corundum_qp_event("mrc_2_corundum_qp_event");
	static hls::stream<memReadCmd> mrc_2_corundum_mem_read("mrc_2_corundum_mem_read");
	static hls::stream<memWriteCmd> mrc_2_corundum_mem_write("mrc_2_corundum_mem_write");
	static hls::stream<shellRegWrite> registers_2_work_request("registers_2_work_request");
	static hls::stream<shellRegWrite> registers_2_completion("registers_2_completion");
	static hls::stream<ap_uint<1>> mem_write_2_immediate("mem_write_2_immediate");
	#pragma HLS STREAM depth=2 variable=corundum_2_mrc_work_request
	#pragma HLS STREAM depth=2 variable=corundum_2_mrc_qp_command
	#pragma HLS STREAM depth=2 variable=corundum_2_mrc_qp_connection
	#pragma HLS STREAM depth=2 variable=mrc_2_corundum_completion
	#pragma HLS STREAM depth=2 variable=mrc_2_corundum_immediate
	#pragma HLS STREAM depth=2 variable=mrc_2_corundum_qp_event
	#pragma HLS STREAM depth=2 variable=mrc_2_corundum_mem_read
	#pragma HLS STREAM depth=2 variable=mrc_2_corundum_mem_write
	#pragma HLS STREAM depth=2 variable=registers_2_work_request
	#pragma HLS STREAM depth=2 variable=registers_2_completion
	#pragma HLS STREAM depth=2 variable=mem_write_2_immediate
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=corundum_2_mrc_work_request compact=bit
	#pragma HLS aggregate variable=corundum_2_mrc_qp_command compact=bit
	#pragma HLS aggregate variable=corundum_2_mrc_qp_connection compact=bit
	#pragma HLS aggregate variable=mrc_2_corundum_completion compact=bit
	#pragma HLS aggregate variable=mrc_2_corundum_immediate compact=bit
	#pragma HLS aggregate variable=mrc_2_corundum_qp_event compact=bit
	#pragma HLS aggregate variable=mrc_2_corundum_mem_read compact=bit
	#pragma HLS aggregate variable=mrc_2_corundum_mem_write compact=bit
	#pragma HLS aggregate variable=registers_2_work_request compact=bit
	#pragma HLS aggregate variable=registers_2_completion compact=bit
	#pragma HLS aggregate variable=mem_write_2_immediate compact=bit
#else
	#pragma HLS DATA_PACK variable=corundum_2_mrc_work_request
	#pragma HLS DATA_PACK variable=corundum_2_mrc_qp_command
	#pragma HLS DATA_PACK variable=corundum_2_mrc_qp_connection
	#pragma HLS DATA_PACK variable=mrc_2_corundum_completion
	#pragma HLS DATA_PACK variable=mrc_2_corundum_immediate
	#pragma HLS DATA_PACK variable=mrc_2_corundum_qp_event
	#pragma HLS DATA_PACK variable=mrc_2_corundum_mem_read
	#pragma HLS DATA_PACK variable=mrc_2_corundum_mem_write
	#pragma HLS DATA_PACK variable=registers_2_work_request
	#pragma HLS DATA_PACK variable=registers_2_completion
	#pragma HLS DATA_PACK variable=mem_write_2_immediate
#endif

	// 1. shell -> engine
	corundum_registers<INSTID>(s_axis_reg_write, corundum_2_mrc_qp_command, corundum_2_mrc_qp_connection,
		registers_2_work_request, registers_2_completion);
	corundum_work_request<WIDTH, INSTID>(registers_2_work_request, m_axis_ctrl_dma_read_desc, s_axis_ctrl_dma_read_desc_status,
		m_axis_ctrl_ram_read_desc, s_axis_ctrl_ram_read_data, corundum_2_mrc_work_request);

	// 2. the engine
	mrc_transport_protocol<WIDTH, INSTID>(
		s_axis_rx_meta,
		s_axis_rx_data,
		m_axis_tx_meta,
		m_axis_tx_data,
		corundum_2_mrc_work_request,
		mrc_2_corundum_completion,
		mrc_2_corundum_immediate,
		mrc_2_corundum_qp_event,
		mrc_2_corundum_mem_write,
		mrc_2_corundum_mem_read,
		m_axis_data_ram_write_data,
		s_axis_data_ram_read_data,
		corundum_2_mrc_qp_command,
		corundum_2_mrc_qp_connection,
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
	corundum_completion<WIDTH, INSTID>(mrc_2_corundum_completion, registers_2_completion, m_axis_ctrl_ram_write_desc, m_axis_ctrl_ram_write_data,
		s_axis_ctrl_ram_write_desc_status, m_axis_ctrl_dma_write_desc, s_axis_ctrl_dma_write_desc_status);
	corundum_mem_read<INSTID>(mrc_2_corundum_mem_read, m_axis_data_dma_read_desc, s_axis_data_dma_read_desc_status,
		m_axis_data_ram_read_desc, s_axis_data_ram_read_desc_status);
	corundum_mem_write<INSTID>(mrc_2_corundum_mem_write, m_axis_data_ram_write_desc, s_axis_data_ram_write_desc_status,
		m_axis_data_dma_write_desc, s_axis_data_dma_write_desc_status, mem_write_2_immediate);
	corundum_immediate<INSTID>(mrc_2_corundum_immediate, mem_write_2_immediate, m_axis_recv_immediate);
	corundum_qp_event<INSTID>(mrc_2_corundum_qp_event, m_axis_qp_status);
}
