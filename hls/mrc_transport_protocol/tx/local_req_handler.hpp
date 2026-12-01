#pragma once

#include "../mrc_headers.hpp"
#include "../tables/retransmitter/retransmitter_types.hpp"
#include "../tables/mr_table.hpp"

template <int INSTID = 0>
void local_req_handler(
	stream<txMeta>& s_axis_sq_meta,
#ifdef RETRANS_EN
	stream<retransEvent>& retransEventFifo,
	stream<retransAddrLen>& tx2retrans_insertAddrLen,
#endif
	stream<memCmdInternal>&	tx_local_memCmdFifo, //TODO rename
	//stream<mqInsertReq<ap_uint<64> > >&	tx_localReadAddrFifo,
	stream<event>&tx_localTxMeta,
	stream<wqeErr>& wqeErrOut,	// work request not sent: Local Operation Error - WQE / Local Memory Protection Error (Table 6-11)
	stream<ap_uint<16> >& lmrReqOut,	// local source buffer lookup, one per new Write work request
	stream<mrEntry>& lmrRspIn,
    ap_uint<32>& regRetransCount)
{
#pragma HLS inline off
#pragma HLS pipeline II=1

	//enum fsmStateType {META, GENERATE};
	//static fsmStateType lrh_state;
	static txMeta meta;

	event ev;
	retransEvent rev;
    static ap_uint<32> retransCount = 0;
	static bool checking = false; // waiting for the local region of meta.qpn

	//switch (lrh_state)
	//{
	//case META:
	if (checking)
	{
		if (!lmrRspIn.empty())
		{
			mrEntry lmr = lmrRspIn.read();
			// laddr[63:48] carries Coyote routing (dst, strm), the address is [47:0]. A zero-length Write reads nothing
			ap_uint<64> start  = meta.laddr(47, 0);
			ap_uint<64> end    = start + meta.len;
			bool        inside = !lmr.valid || meta.len == 0 || (start >= lmr.base && end <= (ap_uint<64>) lmr.base + lmr.len);
			if (inside)
			{
				tx_localTxMeta.write(event(meta.op_code, meta.qpn, meta.raddr, meta.len));
				tx_local_memCmdFifo.write(memCmdInternal(meta.op_code, meta.qpn, meta.laddr, meta.len, meta.host, PKG_NR, meta.offs));
#ifdef RETRANS_EN
				tx2retrans_insertAddrLen.write(retransAddrLen(meta.laddr, meta.raddr, meta.len, meta.lst, meta.offs, meta.host));
#endif
			}
			else // Local Memory Protection Error, Class B (Table 6-11): no read, nothing sent
			{
				std::cout << std::hex << "[LOCAL REQ HANDLER " << INSTID << "]: local buffer " << start << " + " << meta.len
				          << " outside the region of qp " << meta.qpn << " -> QP error" << std::dec << std::endl;
				wqeErrOut.write(wqeErr(meta.qpn, true));
			}
			checking = false;
		}
	}
#ifdef RETRANS_EN
	else if (!retransEventFifo.empty())
	{
		retransEventFifo.read(rev);
		tx_localTxMeta.write(event(rev.op_code, rev.qpn, rev.remoteAddr, rev.length, rev.psn));

        retransCount++;
        regRetransCount = retransCount;        

		std::cout << std::dec << "[LOCAL REQ HANDLER " << INSTID << "]: retransmission: length: " << rev.length << ", local addr: " << std::hex << rev.localAddr << ", remote addres: " << rev.remoteAddr << ", psn: " << rev.psn << ", op code: " << rev.op_code << ", qpn: " << rev.qpn << std::endl;

		std::cout << "[LOCAL REQ HANDLER " << INSTID << "]: retranmission writing into memCmd with lengh " << rev.length << std::endl;
		tx_local_memCmdFifo.write(memCmdInternal(rev.op_code, rev.qpn, rev.localAddr, rev.length, PKG_INT, PKG_R, rev.offs));
		

	}
#endif
	else if (!s_axis_sq_meta.empty())
	{
		s_axis_sq_meta.read(meta); 
		meta.op_code = (mrcOpCode) (meta.op_code | 0xC0); // Coyote posts the 5-bit RC operation code (as for ib_transport_protocol): add the MRC transport class

		std::cout << std::dec << "[LOCAL REQ HANDLER " << INSTID << "]: opcode: " << meta.op_code << 
			", transmission: length: " << std::dec << meta.len << ", local addr: " << std::hex << meta.laddr << ", remote addres: " << meta.raddr << ", last: " << meta.lst << std::endl;

		if(meta.op_code == MRC_RDMA_WRITE_MIDDLE || meta.op_code == MRC_RDMA_WRITE_FIRST ||
			meta.op_code == MRC_RDMA_WRITE_LAST || meta.op_code == MRC_RDMA_WRITE_ONLY)
		{
			// sent once the local source buffer is checked
			lmrReqOut.write(meta.qpn);
			checking = true;
		}
		else if (checkIfWrite(meta.op_code)) // WriteIMM: not implemented on the TX path yet
			std::cout << "[LOCAL REQ HANDLER " << INSTID << "]: WriteIMM not supported by TX yet, dropped" << std::endl;
		else // MRC only supports RDMA Write (6.2.2): READ, SEND, ... are a Local Operation Error - WQE, Class B
		{
			std::cout << "[LOCAL REQ HANDLER " << INSTID << "]: unsupported opcode " << meta.op_code << " -> QP error" << std::endl;
			wqeErrOut.write(wqeErr(meta.qpn, false));
		}
	}
}
