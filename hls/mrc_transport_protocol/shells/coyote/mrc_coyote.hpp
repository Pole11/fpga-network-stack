#pragma once

#include "../shell_port.hpp"
#include "coyote_types.hpp"

// The Coyote porting layer: mrc_coyote is the engine with the ports of Coyote.
// Everything the engine must not know about Coyote is in this folder. README.md in this folder describes the ports.
//
//   role (shell_port.hpp)  process               Coyote            engine
//   work_request           coyote_work_request   txMeta         -> workReq
//   qp_command             coyote_qp_command     qpContext      -> qpCmd
//   qp_connection          straight              ifConnReq      -> ifConnReq
//   completion             coyote_completion     ackMeta        <- workCpl
//   immediate              straight              immMeta        <- immMeta
//   qp_event               straight              qpStateEvent   <- qpStateEvent
//   mem_read               coyote_mem_read       memCmd         <- memReadCmd
//   mem_write              coyote_mem_write      memCmd         <- memWriteCmd

// What Coyote wants back with a completion or a memory read. The engine carries it in the user field of a work request
struct coyoteTag
{
	ap_uint<1> host; // payload in host memory, otherwise in card memory
	ap_uint<4> dst;  // laddr[51:48]
	ap_uint<2> strm; // laddr[53:52]
	ap_uint<6> offs;
	ap_uint<1> read; // the work request is a READ: MRC never sends it, it completes in error

	coyoteTag(const txMeta& meta)
		: host(meta.host), dst(meta.laddr(51, 48)), strm(meta.laddr(53, 52)), offs(meta.offs), read((meta.op_code & 0x1F) == 0x0C) {}
	coyoteTag(userTag bits)
		: host(bits[0]), dst(bits(4, 1)), strm(bits(6, 5)), offs(bits(12, 7)), read(bits[13]) {}
	userTag pack() const { return (read, offs, strm, dst, host); }
};

// txMeta -> workReq
template <int INSTID = 0>
void coyote_work_request(
	hls::stream<txMeta>&  s_axis_sq_meta,
	hls::stream<workReq>& coyote_2_mrc_work_request
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	if (!s_axis_sq_meta.empty())
	{
		txMeta meta = s_axis_sq_meta.read();
		// Coyote posts the 5-bit RC opcode, as for ib_transport_protocol: add the MRC transport class
		mrcOpCode   op     = (mrcOpCode) (meta.op_code | 0xC0);
		// Coyote puts the length of the whole message in the imm field of a FIRST, which has no immediate data
		ap_uint<32> msgLen = (op == MRC_RDMA_WRITE_FIRST) ? meta.imm : meta.len;
		// laddr[63:48] is Coyote routing, not address
		coyote_2_mrc_work_request.write(workReq(op, meta.qpn, meta.lst, meta.laddr(47, 0), meta.raddr, meta.len, msgLen, meta.imm, coyoteTag(meta).pack()));
	}
}

// workCpl -> ackMeta
template <int INSTID = 0>
void coyote_completion(
	hls::stream<workCpl>& mrc_2_coyote_completion,
	hls::stream<ackMeta>& m_axis_rx_ack_meta
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	if (!mrc_2_coyote_completion.empty())
	{
		workCpl   cpl = mrc_2_coyote_completion.read();
		coyoteTag tag(cpl.user);
		// card memory has no dst and strm
		ap_uint<4> dst  = tag.host ? tag.dst  : (ap_uint<4>) 0;
		ap_uint<2> strm = tag.host ? tag.strm : (ap_uint<2>) 0;
		m_axis_rx_ack_meta.write(ackMeta(tag.read ? MRC_READ_CPL : MRC_ACK, cpl.qpn, tag.host, dst, strm, cpl.lst, cpl.err));
	}
}

// memReadCmd -> memCmd
template <int INSTID = 0>
void coyote_mem_read(
	hls::stream<memReadCmd>& mrc_2_coyote_mem_read,
	hls::stream<memCmd>&     m_axis_mem_read_cmd
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	if (!mrc_2_coyote_mem_read.empty())
	{
		memReadCmd  cmd = mrc_2_coyote_mem_read.read();
		coyoteTag   tag(cmd.user);
		ap_uint<64> addr = cmd.addr;
		addr(51, 48) = tag.dst;
		addr(53, 52) = tag.strm;
		m_axis_mem_read_cmd.write(memCmd(cmd.op_code, cmd.qpn, cmd.lst, addr, cmd.len, cmd.retrans ? PKG_R : PKG_NR, PKG_INT, tag.offs));
	}
}

// memWriteCmd -> memCmd. The peer puts dst and strm in the address bits [53:48] of the RETH
template <int INSTID = 0>
void coyote_mem_write(
	hls::stream<memWriteCmd>& mrc_2_coyote_mem_write,
	hls::stream<memCmd>&      m_axis_mem_write_cmd
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	if (!mrc_2_coyote_mem_write.empty())
	{
		memWriteCmd cmd = mrc_2_coyote_mem_write.read();
		m_axis_mem_write_cmd.write(memCmd(cmd.op_code, cmd.qpn, cmd.lst, cmd.addr, cmd.len, PKG_NR, PKG_HOST, 0));
	}
}

// qpContext -> qpCmd: virtual_address selects the command, r_key and the PSNs are its arguments.
// newState is not used: a setup always moves the QP to READY_SEND
template <int INSTID = 0>
void coyote_qp_command(
	hls::stream<qpContext>& s_axis_qp_interface,
	hls::stream<qpCmd>&     coyote_2_mrc_qp_command
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	if (!s_axis_qp_interface.empty())
	{
		qpContext context = s_axis_qp_interface.read();
		qpCmd     cmd(QP_SETUP, context.qp_num);

		if (context.virtual_address == QP_CMD_SET_RKEY)
			cmd.type = QP_SET_RKEY;
		else if (context.virtual_address == QP_CMD_SET_REMOTE_PSN)
			cmd.type = QP_SET_REMOTE_PSN;
		else if (context.virtual_address == QP_CMD_POST_RECV)
			cmd.type = QP_POST_RECV;
		else if (context.virtual_address == QP_CMD_MR_SET_KEY)
			cmd.type = QP_MR_SET_KEY;
		else if (context.virtual_address == QP_CMD_MR_SET_REGION)
			cmd.type = QP_MR_SET_REGION;
		else if (context.virtual_address == QP_CMD_LMR_SET_REGION)
			cmd.type = QP_LMR_SET_REGION;
		else if (context.virtual_address == QP_CMD_SET_ACK_TIMEOUT)
			cmd.type = QP_SET_ACK_TIMEOUT;
		else if (context.virtual_address == QP_CMD_SET_DYNAMIC_MPR)
			cmd.type = QP_SET_DYNAMIC_MPR;

		// the engine reads only the fields of the command
		cmd.remote_psn    = context.remote_psn;
		cmd.local_psn     = context.local_psn;
		cmd.key           = context.r_key;
		cmd.count         = context.r_key;
		cmd.base          = (context.remote_psn, context.local_psn);
		cmd.len           = context.r_key;
		cmd.ackTimeout    = context.r_key(4, 0);
		cmd.linearRetries = context.r_key(7, 5);
		cmd.expRetries    = context.r_key(12, 8);
		cmd.dynMpr        = context.r_key[0];
		coyote_2_mrc_qp_command.write(cmd);
	}
}

// The engine with the ports of ib_transport_protocol, plus m_axis_rx_imm_meta and m_axis_qp_state. rocev2.cpp instantiates it.
// The ports that are not translated go straight to the engine
template <int WIDTH, int INSTID>
void mrc_coyote(
	// network
	hls::stream<ipUdpMeta>& s_axis_rx_meta,
	hls::stream<net_axis<WIDTH> >& s_axis_rx_data,
	hls::stream<ipUdpMeta>& m_axis_tx_meta,
	hls::stream<net_axis<WIDTH> >& m_axis_tx_data,

	// host: work requests and completions
	hls::stream<txMeta>& s_axis_sq_meta,
	hls::stream<ackMeta>& m_axis_rx_ack_meta,
	hls::stream<immMeta>& m_axis_rx_imm_meta,
	hls::stream<qpStateEvent>& m_axis_qp_state,

	// memory
	hls::stream<memCmd>& m_axis_mem_write_cmd,
	hls::stream<memCmd>& m_axis_mem_read_cmd,
	hls::stream<net_axis<WIDTH> >& m_axis_mem_write_data,
	hls::stream<net_axis<WIDTH> >& s_axis_mem_read_data,

	// host: QP configuration
	hls::stream<qpContext>& s_axis_qp_interface,
	hls::stream<ifConnReq>& s_axis_qp_conn_interface,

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

	static hls::stream<workReq>     coyote_2_mrc_work_request("coyote_2_mrc_work_request");
	static hls::stream<workCpl>     mrc_2_coyote_completion("mrc_2_coyote_completion");
	static hls::stream<memReadCmd>  mrc_2_coyote_mem_read("mrc_2_coyote_mem_read");
	static hls::stream<memWriteCmd> mrc_2_coyote_mem_write("mrc_2_coyote_mem_write");
	static hls::stream<qpCmd>       coyote_2_mrc_qp_command("coyote_2_mrc_qp_command");
	#pragma HLS STREAM depth=2 variable=coyote_2_mrc_work_request
	#pragma HLS STREAM depth=2 variable=mrc_2_coyote_completion
	#pragma HLS STREAM depth=2 variable=mrc_2_coyote_mem_read
	#pragma HLS STREAM depth=2 variable=mrc_2_coyote_mem_write
	#pragma HLS STREAM depth=2 variable=coyote_2_mrc_qp_command
#if defined( __VITIS_HLS__)
	#pragma HLS aggregate variable=coyote_2_mrc_work_request compact=bit
	#pragma HLS aggregate variable=mrc_2_coyote_completion compact=bit
	#pragma HLS aggregate variable=mrc_2_coyote_mem_read compact=bit
	#pragma HLS aggregate variable=mrc_2_coyote_mem_write compact=bit
	#pragma HLS aggregate variable=coyote_2_mrc_qp_command compact=bit
#else
	#pragma HLS DATA_PACK variable=coyote_2_mrc_work_request
	#pragma HLS DATA_PACK variable=mrc_2_coyote_completion
	#pragma HLS DATA_PACK variable=mrc_2_coyote_mem_read
	#pragma HLS DATA_PACK variable=mrc_2_coyote_mem_write
	#pragma HLS DATA_PACK variable=coyote_2_mrc_qp_command
#endif

	// 1. Coyote -> engine
	coyote_work_request<INSTID>(s_axis_sq_meta, coyote_2_mrc_work_request);
	coyote_qp_command<INSTID>(s_axis_qp_interface, coyote_2_mrc_qp_command);

	// 2. the engine. "straight" marks a port of Coyote that needs no translation
	mrc_transport_protocol<WIDTH, INSTID>(
		s_axis_rx_meta,             // network, straight
		s_axis_rx_data,             // network, straight
		m_axis_tx_meta,             // network, straight
		m_axis_tx_data,             // network, straight
		coyote_2_mrc_work_request,
		mrc_2_coyote_completion,
		m_axis_rx_imm_meta,         // immediate, straight
		m_axis_qp_state,            // qp_event, straight
		mrc_2_coyote_mem_write,
		mrc_2_coyote_mem_read,
		m_axis_mem_write_data,      // payload, straight
		s_axis_mem_read_data,       // payload, straight
		coyote_2_mrc_qp_command,
		s_axis_qp_conn_interface,   // qp_connection, straight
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

	// 3. engine -> Coyote
	coyote_completion<INSTID>(mrc_2_coyote_completion, m_axis_rx_ack_meta);
	coyote_mem_read<INSTID>(mrc_2_coyote_mem_read, m_axis_mem_read_cmd);
	coyote_mem_write<INSTID>(mrc_2_coyote_mem_write, m_axis_mem_write_cmd);
}
