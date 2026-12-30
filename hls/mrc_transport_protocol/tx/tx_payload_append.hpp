#pragma once

#include "../mrc_transport_protocol.hpp"

// Puts the header of tx_hdr_ext and the payload together into one packet (still without the BTH)
template <int WIDTH, int INSTID = 0>
void tx_payload_append(
	stream<txPacketInfo>&     tx_hdr_ext_2_tx_payload_append_info,
	stream<net_axis<WIDTH> >& tx_hdr_ext_2_tx_payload_append_data,
	stream<net_axis<WIDTH> >& tx_shift_aeth_2_tx_payload_append,
	stream<net_axis<WIDTH> >& tx_shift_reth_2_tx_payload_append,       // payload shifted by MRC_REQ_HDR_SIZE
	stream<net_axis<WIDTH> >& tx_shift_reth_imm_2_tx_payload_append,   // payload shifted by MRC_REQ_IMM_HDR_SIZE
	stream<net_axis<WIDTH> >& tx_payload_split_2_tx_payload_append,
	stream<net_axis<WIDTH> >& tx_payload_append_2_tx_shift_bth
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmState {INFO, HEADER, AETH_PAYLOAD, RETH_PAYLOAD, RETH_IMM_PAYLOAD, RAW_PAYLOAD};
	// bytes of the last header word that the first payload word keeps (0: the header ends on a word boundary)
	const int REQ_OFF = (MRC_REQ_HDR_SIZE % WIDTH) / 8;
	const int IMM_OFF = (MRC_REQ_IMM_HDR_SIZE % WIDTH) / 8;
	const ap_uint<WIDTH> REQ_MASK = REQ_OFF ? (ap_uint<WIDTH>)((((ap_uint<WIDTH+1>) 1) << (8 * REQ_OFF)) - 1) : (ap_uint<WIDTH>) 0;
	const ap_uint<WIDTH> IMM_MASK = IMM_OFF ? (ap_uint<WIDTH>)((((ap_uint<WIDTH+1>) 1) << (8 * IMM_OFF)) - 1) : (ap_uint<WIDTH>) 0;
	static fsmState state = INFO;
	static net_axis<WIDTH> prevWord;
	net_axis<WIDTH> currWord;
	net_axis<WIDTH> sendWord;
	static bool firstPayload = true;

	static txPacketInfo info;

	switch (state)
	{
	case INFO:
		if (!tx_hdr_ext_2_tx_payload_append_info.empty())
		{
			firstPayload = true;
			tx_hdr_ext_2_tx_payload_append_info.read(info);

			if (info.hasHeader)
			{
				state = HEADER;
				std::cout << "[tx_payload_append " << INSTID << "]: moving to state HEADER" << std::endl;
			}
			else
			{
				state = RAW_PAYLOAD;
				std::cout << "[tx_payload_append " << INSTID << "]: moving to state RAW_PAYLOAD" << std::endl;
			}
		}
		break;
	case HEADER:
		if (!tx_hdr_ext_2_tx_payload_append_data.empty())
		{
			tx_hdr_ext_2_tx_payload_append_data.read(prevWord);
			if (!prevWord.last)
			{
				std::cout << "[tx_payload_append " << INSTID << "]: writing header" << std::endl;
				tx_payload_append_2_tx_shift_bth.write(prevWord);
			}
			else //last
			{
				if (!info.hasPayload)
				{
					state = INFO;
					tx_payload_append_2_tx_shift_bth.write(prevWord);
					std::cout << "[tx_payload_append " << INSTID << "]: moving to state INFO" << std::endl;
				}
				else // hasPayload
				{
					prevWord.last = 0;
					if (info.isAETH)
					{
						state = AETH_PAYLOAD;
						std::cout << "[tx_payload_append " << INSTID << "]: moving to state AETH_PAYLOAD" << std::endl;
					}
					else // WRITE: METH [TSETH] RETH [ImmDt]
					{
						// a header that fills its last word goes out as it is, otherwise the first payload word completes it
						if ((info.isImm ? IMM_OFF : REQ_OFF) == 0)
						{
							tx_payload_append_2_tx_shift_bth.write(prevWord);
						}
						state = info.isImm ? RETH_IMM_PAYLOAD : RETH_PAYLOAD;
						std::cout << "[tx_payload_append " << INSTID << "]: moving to state " << (info.isImm ? "RETH_IMM_PAYLOAD" : "RETH_PAYLOAD") << std::endl;
					}
				}
			}
		}
		break;
	case AETH_PAYLOAD:
		if (!tx_shift_aeth_2_tx_payload_append.empty())
		{
			tx_shift_aeth_2_tx_payload_append.read(currWord);
#ifdef DBG_FULL
			std::cout << "[tx_payload_append" << INSTID << "]: PAYLOAD WORD" << std::endl;
			print(std::cout, currWord);
			std::cout << std::endl;
#endif
			sendWord = currWord;
			if (firstPayload)
			{
				sendWord.data(31, 0) = prevWord.data(31, 0);
				firstPayload = false;
			}
#ifdef DBG_FULL
			std::cout << "[tx_payload_append" << INSTID << "]: AETH PAYLOAD" << std::endl;
			print(std::cout, sendWord);
			std::cout << std::endl;
#endif
			tx_payload_append_2_tx_shift_bth.write(sendWord);
			if (currWord.last)
			{
				state = INFO;
			}
		}
		break;
	case RETH_PAYLOAD:
		if (!tx_shift_reth_2_tx_payload_append.empty())
		{
			std::cout << "[tx_payload_append " << INSTID << "]: reading rethPayloadFifo" << std::endl;
			tx_shift_reth_2_tx_payload_append.read(currWord);
#ifdef DBG_FULL
			std::cout << "[tx_payload_append " << INSTID << "]: PAYLOAD WORD" << std::endl;
			print(std::cout, currWord);
			std::cout << std::endl;
#endif
			sendWord = currWord;
			if (firstPayload)
			{
				sendWord.data = (sendWord.data & ~REQ_MASK) | (prevWord.data & REQ_MASK);
				firstPayload = false;
			}
#ifdef DBG_FULL
			std::cout << "[tx_payload_append" << INSTID << "]: RETH PAYLOAD" << std::endl;
			print(std::cout, sendWord);
			std::cout << std::endl;
#endif
			tx_payload_append_2_tx_shift_bth.write(sendWord);
			if (currWord.last)
			{
				state = INFO;
				std::cout << "[tx_payload_append " << INSTID << "]: moving state INFO" << std::endl;
			}
		}
		break;
	case RETH_IMM_PAYLOAD:
		if (!tx_shift_reth_imm_2_tx_payload_append.empty())
		{
			tx_shift_reth_imm_2_tx_payload_append.read(currWord);
			sendWord = currWord;
			if (firstPayload)
			{
				sendWord.data = (sendWord.data & ~IMM_MASK) | (prevWord.data & IMM_MASK);
				firstPayload = false;
			}
			DBG_WORD("tx_payload_append RETH IMM PAYLOAD", sendWord);
			tx_payload_append_2_tx_shift_bth.write(sendWord);
			if (currWord.last)
			{
				state = INFO;
			}
		}
		break;
	case RAW_PAYLOAD:
		if (!tx_payload_split_2_tx_payload_append.empty())
		{
			tx_payload_split_2_tx_payload_append.read(currWord);
			tx_payload_append_2_tx_shift_bth.write(currWord);
			if (currWord.last)
			{
				state = INFO;
			}
		}
		break;
	}
}
