#pragma once

#include "../mrc_transport_protocol.hpp"
#include "../state/conn_table.hpp"

// Builds the IP/UDP meta of each packet (m_axis_tx_meta) from the connection of its QP, its UDP length and its TOS.
// Gives the remote QP to tx_hdr_bth
template <int INSTID = 0>
void tx_out_meta(
	stream<connTableEntry>& conn_table_2_tx_out_meta,
	stream<ap_uint<16> >&   tx_hdr_ext_2_tx_out_meta,
	stream<ap_uint<24> >&   tx_sched_2_tx_out_meta,       // mrcTxIpInfo
	stream<ipUdpMeta>&      m_axis_tx_meta,
	stream<ap_uint<24> >&   tx_out_meta_2_tx_hdr_bth
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	connTableEntry connMeta;
	ap_uint<16> len;
	ap_uint<24> ipInfo;

	if (!conn_table_2_tx_out_meta.empty() && !tx_hdr_ext_2_tx_out_meta.empty() && !tx_sched_2_tx_out_meta.empty())
	{
		conn_table_2_tx_out_meta.read(connMeta);
		tx_hdr_ext_2_tx_out_meta.read(len);
		tx_sched_2_tx_out_meta.read(ipInfo);
		std::cout << "[tx_out_meta " << INSTID << "]: port " << connMeta.remote_udp_port << std::endl;
		m_axis_tx_meta.write(ipUdpMeta(connMeta.remote_ip_address, RDMA_DEFAULT_PORT, connMeta.remote_udp_port, len, ipInfo(7, 0), ipInfo(23, 8)));
		tx_out_meta_2_tx_hdr_bth.write(connMeta.remote_qpn);
	}
}
