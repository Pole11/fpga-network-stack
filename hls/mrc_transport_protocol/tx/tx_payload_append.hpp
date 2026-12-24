#pragma once

#include "../mrc_transport_protocol.hpp"

// Puts the header of tx_hdr_ext and the payload together into one packet (still without the BTH)
template <int WIDTH, int INSTID = 0>
void tx_payload_append(
	stream<txPacketInfo>&     tx_hdr_ext_2_tx_payload_append_info,
	stream<net_axis<WIDTH> >& tx_hdr_ext_2_tx_payload_append_data,
	stream<net_axis<WIDTH> >& tx_shift_aeth_2_tx_payload_append,
	stream<net_axis<WIDTH> >& tx_shift_reth_2_tx_payload_append,
	stream<net_axis<WIDTH> >& tx_payload_split_2_tx_payload_append,
	stream<net_axis<WIDTH> >& tx_payload_append_2_tx_shift_bth
) {
#pragma HLS inline off
#pragma HLS pipeline II=1

	enum fsmState {INFO, HEADER, AETH_PAYLOAD, RETH_PAYLOAD, RAW_PAYLOAD};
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
					else //RETH
					{
						if (WIDTH <= RETH_SIZE)
						{
							tx_payload_append_2_tx_shift_bth.write(prevWord);
						}
						state = RETH_PAYLOAD;
						std::cout << "[tx_payload_append " << INSTID << "]: moving to state RETH_PAYLOAD" << std::endl;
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
			if (firstPayload && WIDTH > RETH_SIZE)
			{
				sendWord.data(127, 0) = prevWord.data(127, 0);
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
