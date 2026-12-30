#pragma once

#include "../reconic/mrc_reconic.hpp"

// The OpenNIC porting layer: mrc_opennic is the engine with the ports of a user box of the OpenNIC shell.
// NOT WORKING YET: it uses the processes of shells/reconic, which are to be written.
//
// OpenNIC has no RDMA queues and its boxes cannot reach host memory. RecoNIC is OpenNIC with both added, so this layer has the
// ports and formats of RecoNIC and no process of its own. What is missing is RTL in the shell: AXI4-MM access to host memory
// for the box, behind the streams with shellAxiCmd.
template <int WIDTH, int INSTID>
void mrc_opennic(
	// network, after ipv4 / udp / crc: straight
	hls::stream<ipUdpMeta>& s_axis_rx_meta,
	hls::stream<net_axis<WIDTH> >& s_axis_rx_data,
	hls::stream<ipUdpMeta>& m_axis_tx_meta,
	hls::stream<net_axis<WIDTH> >& m_axis_tx_data,

	// AXI4-Lite: register writes of the host in, status registers out
	hls::stream<shellRegWrite>& s_axis_reg_write,
	hls::stream<shellRegWrite>& m_axis_cq_head,
	hls::stream<shellRegWrite>& m_axis_qp_status,

	// send queue
	hls::stream<shellAxiCmd>& m_axis_wqe_read_cmd,
	hls::stream<net_axis<WIDTH> >& s_axis_wqe_read_data,

	// completion queue
	hls::stream<shellAxiCmd>& m_axis_cqe_write_cmd,
	hls::stream<net_axis<WIDTH> >& m_axis_cqe_write_data,

	// payload of the packets to send
	hls::stream<shellAxiCmd>& m_axis_payload_read_cmd,
	hls::stream<net_axis<WIDTH> >& s_axis_payload_read_data,

	// payload of the received packets
	hls::stream<shellAxiCmd>& m_axis_payload_write_cmd,
	hls::stream<net_axis<WIDTH> >& m_axis_payload_write_data,
	hls::stream<shellAxiStatus>& s_axis_payload_write_status,

	// received immediates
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

	mrc_reconic<WIDTH, INSTID>(
		s_axis_rx_meta,
		s_axis_rx_data,
		m_axis_tx_meta,
		m_axis_tx_data,
		s_axis_reg_write,
		m_axis_cq_head,
		m_axis_qp_status,
		m_axis_wqe_read_cmd,
		s_axis_wqe_read_data,
		m_axis_cqe_write_cmd,
		m_axis_cqe_write_data,
		m_axis_payload_read_cmd,
		s_axis_payload_read_data,
		m_axis_payload_write_cmd,
		m_axis_payload_write_data,
		s_axis_payload_write_status,
		m_axis_recv_immediate,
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
}
