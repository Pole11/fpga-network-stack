#pragma once

#include "../../mrc_transport_protocol.hpp"
#include "../../state/mr_table.hpp"

// Parses the RETH (and the ImmDt of a WRITE with immediate) and checks the R_Key and the bounds
// against the memory region of the QP. The payload words go on to rx_rsp_drop
template <int WIDTH, int INSTID = 0>
void rx_rsp_parse_reth(
	stream<net_axis<WIDTH> >& rx_rsp_parse_meth_2_rx_rsp_parse_reth_data,            // packet without BTH, METH and TSETH: it starts with the RETH
	stream<exhOpMeta>& rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta,
	stream<exhMeta>& rx_rsp_parse_reth_2_rx_rsp_check,               // RETH checks, to rx_rsp_check
	stream<ExHeader<WIDTH> >& rx_rsp_parse_reth_2_rx_rsp_length,          // RETH and MRC headers, to rx_rsp_length
	stream<net_axis<WIDTH> >& rx_rsp_parse_reth_2_rx_rsp_drop,
	stream<ap_uint<16> >& rx_rsp_parse_reth_2_mr_table,             // memory region lookup, one per packet with a RETH
	stream<mrEntry>& mr_table_2_rx_rsp_parse_reth
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmStateType {META, RETH_HEADER, NO_HEADER};

	static fsmStateType state = META;

	static RdmaExHeader<WIDTH> rdmaHeader;
	static packetHeader<WIDTH, RETH_SIZE + IMMDT_SIZE> rethImmHeader; // RETH + ImmDt, *_IMM only

	static bool metaWritten = false;
	static bool rethParsed  = false;
	static bool hasImmDt    = false;
	static bool mrLoaded    = false;
	static mrEntry mr;

	net_axis<WIDTH> currWord;
	// one write per stream per call, so the pipeline keeps II = 1: the branches only fill these
	bool fwd = false;      // currWord goes to output
	bool wrMeta = false;   // emOut to rx_rsp_parse_reth_2_rx_rsp_check and exhOut to rx_rsp_parse_reth_2_rx_rsp_length
	exhMeta emOut;
	ExHeader<WIDTH> exhOut;
	static exhOpMeta opMeta;
	static mrcOpCode opCode;

	switch (state)
	{
	case META:
		if (!rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.empty())
		{
			rx_rsp_parse_meth_2_rx_rsp_parse_reth_meta.read(opMeta);
			opCode = opMeta.op_code;
			metaWritten = false;
			rethParsed  = false;
			hasImmDt    = checkIfImmDt(opCode);
			mrLoaded    = false;
			if (opMeta.mrc.hasMeth)
				rx_rsp_parse_reth_2_mr_table.write(opMeta.qpn);

			state = opMeta.mrc.hasMeth ? RETH_HEADER : NO_HEADER; // every MRC request carries a RETH
			std::cout << "[rx_rsp_parse_reth " << INSTID << "] state:" << state << std::endl;
		}
		break;
	case RETH_HEADER:
		// the region must be known before the meta is written: wait for it (it was requested in META)
		if (!rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.empty() && (mrLoaded || !mr_table_2_rx_rsp_parse_reth.empty()))
		{
			if (!mrLoaded)
			{
				mr_table_2_rx_rsp_parse_reth.read(mr);
				mrLoaded = true;
			}
			rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.read(currWord);
			rdmaHeader.parseWord(currWord.data);
			rethImmHeader.parseWord(currWord.data);

			if (rethParsed && WIDTH <= RETH_SIZE)
			{
				fwd = true;
			}

			if (rdmaHeader.isReady())
			{
				rethParsed = true;
				if (checkIfWrite(opCode) && WIDTH > RETH_SIZE)
				{
					fwd = true;
				}
			}

			// non-IMM: same word as before. IMM: wait for the ImmDt (or the end of a malformed packet)
			if (!metaWritten && rdmaHeader.isReady() && (!hasImmDt || rethImmHeader.isReady() || currWord.last))
			{
				exhMeta em(1, opMeta.mrc.rqmsn, opMeta.mrc.txTimestamp, rdmaHeader.getLength());
				if (mr.valid)
				{
					// [base, end) is the region, end - va <= len fits 32 bits
					ap_uint<64> va  = rdmaHeader.getVirtualAddress();
					ap_uint<64> end = (ap_uint<64>) mr.base + mr.len;
					em.keyOk = rdmaHeader.getRemoteKey() == mr.key;
					em.room  = (va >= mr.base && va < end) ? (ap_uint<32>)(end - va) : (ap_uint<32>) 0;
				}
				emOut = em;
				ExHeader<WIDTH> exh(rdmaHeader);
				exh.mrc = opMeta.mrc;
				if (hasImmDt)
				{
					// ImmDt: the 4 bytes right after the RETH, big-endian
					// on a malformed IMM packet that ends before the ImmDt is complete, the meta is still written
					exh.mrc.hasImmDt = true;
					exh.mrc.immDt    = reverse((ap_uint<IMMDT_SIZE>) rethImmHeader.header(RETH_SIZE + IMMDT_SIZE - 1, RETH_SIZE));
				}
				exhOut = exh;
				wrMeta = true;
				metaWritten = true;
			}
			// packet that ends before its RETH (a trimmed one, 7.5.3): rx_rsp_check still needs one meta and rx_rsp_drop one last word
			if (currWord.last && !metaWritten)
			{
				emOut  = exhMeta(1, opMeta.mrc.rqmsn, opMeta.mrc.txTimestamp);
				exhOut = ExHeader<WIDTH>();
				wrMeta = true;
				fwd = true;
			}
			if (currWord.last)
			{
				// narrow bus (RETH words are not forwarded): a packet that ends with its RETH (zero-length Write) or whose RETH is
				// cut short still has to give rx_rsp_drop / rx_rsp_payload_split one last word, they drop it (pkgSplit.drop)
				if (WIDTH <= RETH_SIZE)
					fwd = true;
				rdmaHeader.clear();
				rethImmHeader.clear();
				state = META;
			}
		}
		break;
	case NO_HEADER:
		if (!rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.empty())
		{
			rx_rsp_parse_meth_2_rx_rsp_parse_reth_data.read(currWord);
#ifdef DBG_FULL
			std::cout << "\t";
			print(std::cout, currWord);
			std::cout << std::endl;
#endif
			fwd = true;
			if (!metaWritten)
			{
				emOut  = exhMeta();
				exhOut = ExHeader<WIDTH>();
				wrMeta = true;
				metaWritten = true;
			}
			if (currWord.last)
			{
				state = META;
			}
		}
		break;
	}

	if (wrMeta)
	{
		rx_rsp_parse_reth_2_rx_rsp_check.write(emOut);
		rx_rsp_parse_reth_2_rx_rsp_length.write(exhOut);
	}
	if (fwd)
		rx_rsp_parse_reth_2_rx_rsp_drop.write(currWord);
}
