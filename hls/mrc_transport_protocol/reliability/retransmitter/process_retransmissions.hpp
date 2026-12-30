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
#pragma once

#include "../../mrc_transport_protocol.hpp"

#include "retransmitter_types.hpp"

template <int INSTID = 0>
void process_retransmissions(
	stream<retransUpdate>&	        rx_req_fsm_2_retransmitter_upd,
    stream<retransRdInit>&          retransmitter_2_rx_req_out,
	stream<retransmission>&         rx_req_fsm_2_retransmitter_req,
	stream<retransmission>&         transport_timer_2_retransmitter,
	stream<retransEntry>&	        retrans_insert_merge_2_retransmitter,
	stream<pointerReq>&				process_retransmissions_2_retrans_pointer_table_req,
	stream<pointerUpdate>&			process_retransmissions_2_retrans_pointer_table_upd,
	stream<retransPointerEntry>& 	retrans_pointer_table_2_process_retransmissions,
	stream<retransMetaReq>&			process_retransmissions_2_retrans_meta_table,
	stream<retransMetaEntry>&		retrans_meta_table_2_process_retransmissions,
	stream<ap_uint<16> >&			freelist_handler_2_process_retransmissions,
	stream<ap_uint<16> >&			process_retransmissions_2_freelist_handler,
	stream<retransEvent>&			retransmitter_2_tx_req_wqe,
	stream<qpStateEvent>&			tx_req_wqe_2_retransmitter  // QP entered ERROR (flush) or was set up again (state_table)
) {
#pragma HLS PIPELINE II=1
#pragma HLS INLINE off

	enum retransStateType {MAIN, INSERT_0, INSERT_1, UPDATE_0, UPDATE_1, UPDATE_2, RETRANS_0, RETRANS_1, RETRANS_2, TIMER_RETRANS_0};
	static retransStateType rt_state = MAIN;
	static retransUpdate update;
	static ap_uint<16> curr;
	static ap_uint<16> newMetaIdx;
	static retransEntry insert;
	static retransmission retrans;
	static retransMetaEntry meta;
	static retransPointerEntry ptrMeta;
	// QPs in ERROR: an entry inserted after the flush (its work request was already past tx_req_wqe) completes in error at once.
	// Cleared by a full setup of the QP
	static ap_uint<1> qpFlushed[MAX_QPS];
	qpStateEvent ev;

	switch (rt_state)
	{
	case MAIN:
		if (!tx_req_wqe_2_retransmitter.empty())
		{
			// ERROR (Table 6-11, 10.7): every outstanding work request completes in error ("flushed in error").
			// Full setup: whatever is still in the list belongs to the old connection, it is flushed too
			tx_req_wqe_2_retransmitter.read(ev);
			qpFlushed[ev.qpn % MAX_QPS] = ev.error;
			update = retransUpdate(ev.qpn);
			process_retransmissions_2_retrans_pointer_table_req.write(pointerReq(ev.qpn, true));
			rt_state = UPDATE_0;
			std::cout << std::hex << "[process_retransmissions " << INSTID << "]: qp " << ev.qpn
			          << (ev.error ? " in ERROR" : " set up again") << ", flushing its entries" << std::dec << std::endl;
		}
		else if (!rx_req_fsm_2_retransmitter_upd.empty())
		{
			rx_req_fsm_2_retransmitter_upd.read(update);
			process_retransmissions_2_retrans_pointer_table_req.write(pointerReq(update.qpn, true)); // enquire whether we have previous req for this qpn
			rt_state = UPDATE_0;
			std::cout << std::hex << "[process_retransmissions " << INSTID << "]: updating " << update.latest_acked_req << std::endl;
		}
		else if (!rx_req_fsm_2_retransmitter_req.empty())
		{
			rx_req_fsm_2_retransmitter_req.read(retrans);
			std::cout << "[process_retransmissions " << INSTID << "]: RX Retransmit triggered!!" << std::endl;
			process_retransmissions_2_retrans_pointer_table_req.write(pointerReq(retrans.qpn)); 		// enquire whether we have previous req for this qpn
			rt_state = RETRANS_0;
		}
		else if (!transport_timer_2_retransmitter.empty())
		{
			std::cout << "[process_retransmissions " << INSTID << "]: TIMER Retransmit triggered!!" << std::endl;
			transport_timer_2_retransmitter.read(retrans);
			// Uses always head psn
			process_retransmissions_2_retrans_pointer_table_req.write(pointerReq(retrans.qpn)); 		// enquire whether we have previous req for this qpn
			rt_state = TIMER_RETRANS_0;
		}
		else if (!retrans_insert_merge_2_retransmitter.empty() && !freelist_handler_2_process_retransmissions.empty())
		{
			newMetaIdx = freelist_handler_2_process_retransmissions.read();					// check whether we still have place to insert into `retrans meta table`
			retrans_insert_merge_2_retransmitter.read(insert);
			if (qpFlushed[insert.qpn % MAX_QPS])
			{
				// the QP went to ERROR while this work request was on its way: complete it in error, never keep it
				retransmitter_2_rx_req_out.write(retransRdInit(insert.qpn, insert.psn, insert.localAddr, insert.lst, insert.host, 1));
				process_retransmissions_2_freelist_handler.write(newMetaIdx);
				std::cout << std::hex << "[process_retransmissions " << INSTID << "]: qp " << insert.qpn << " in ERROR, psn "
				          << insert.psn << " flushed" << std::dec << std::endl;
			}
			else
			{
				process_retransmissions_2_retrans_pointer_table_req.write(pointerReq(insert.qpn, true));	// enquire whether we have previous req for this qpn
				rt_state = INSERT_0;
				std::cout << "[process_retransmissions " << INSTID << "]: inserting new meta, psn " << std::hex << insert.psn << ", occupying pointer " << newMetaIdx << std::endl;
			}
		}
		break;
	case INSERT_0:
		if (!retrans_pointer_table_2_process_retransmissions.empty())
		{
			retrans_pointer_table_2_process_retransmissions.read(ptrMeta);
			if (!ptrMeta.valid)
			{
				// First request for this qpn, write into both `Retrans Pointer Table`, `Retrans Meta Table`
				ptrMeta.valid = true;
				ptrMeta.head = newMetaIdx;
				ptrMeta.tail = newMetaIdx;
				process_retransmissions_2_retrans_meta_table.write(retransMetaReq(newMetaIdx, retransMetaEntry(insert)));
				process_retransmissions_2_retrans_pointer_table_upd.write(pointerUpdate(insert.qpn, ptrMeta));
				rt_state = MAIN;
				std::cout << "[process_retransmissions " << INSTID << "]: inserting new entry at qpn " << insert.qpn << ", last " << insert.lst << std::endl;
			}
			else
			{
				// Update the existing "tail" entry in `Retrans Meta Table` with next=newMetaIdx
				process_retransmissions_2_retrans_meta_table.write(retransMetaReq(ptrMeta.tail, newMetaIdx));
				// Update the tail pointer to the next index in `Retrans Meta Table`
				ptrMeta.tail = newMetaIdx;
				rt_state = INSERT_1;
				std::cout << "[process_retransmissions " << INSTID << "]: appending entry at qpn " << insert.qpn << std::endl;
			}
		}
		break;
	case INSERT_1:
		// Add new entry into `Retrans Meta Table`
		process_retransmissions_2_retrans_meta_table.write(retransMetaReq(newMetaIdx, retransMetaEntry(insert)));
		// updates `Retrans Pointer Table` with new "tail"
		process_retransmissions_2_retrans_pointer_table_upd.write(pointerUpdate(insert.qpn, ptrMeta));
		rt_state = MAIN;
		break;
	case UPDATE_0:
		if (!retrans_pointer_table_2_process_retransmissions.empty())
		{
            std::cout << "[process_retransmissions " << INSTID << "]: state UPDATE_0 init entry" << std::endl;
			retrans_pointer_table_2_process_retransmissions.read(ptrMeta);
			if (ptrMeta.valid)
			{
                std::cout << "[process_retransmissions " << INSTID << "]: state UPDATE_0 valid meta entry" << std::endl;
				// Enquire the first uncleared index (head) in `Retrans Meta Table`
				process_retransmissions_2_retrans_meta_table.write(retransMetaReq(ptrMeta.head));
				curr = ptrMeta.head;
				rt_state = UPDATE_1;
			}
			else
			{
				// this should not happen
				std::cout << "[process_retransmissions " << INSTID << "]: state UPDATE_0 invalid meta entry" << std::endl;
				// Release lock
				process_retransmissions_2_retrans_pointer_table_upd.write(pointerUpdate(update.qpn, ptrMeta));
				rt_state = MAIN;
			}
		}
		break;
	case UPDATE_1:
		if (!retrans_meta_table_2_process_retransmissions.empty())
		{
			retrans_meta_table_2_process_retransmissions.read(meta);
			rt_state = UPDATE_2;
		}
		break;
	case UPDATE_2:
		// Release every entry with psn <= cack_psn (every entry when flushing), reporting each one (posted order) as a completion
		if (meta.valid && (update.flush || mrcPsnLE(meta.psn, update.latest_acked_req)))
		{
			retransmitter_2_rx_req_out.write(retransRdInit(update.qpn, meta.psn, meta.localAddr, meta.lst, meta.host, update.flush));
			std::cout << std::hex << "[process_retransmissions " << INSTID << "]: " << (update.flush ? "flushed" : "released") << " psn " << meta.psn
			          << " (cack " << update.latest_acked_req << "), last " << meta.lst << std::dec << std::endl;

			process_retransmissions_2_freelist_handler.write(curr);
			ptrMeta.head  = meta.next;
			ptrMeta.valid = !meta.isTail;
			curr          = meta.next;

			if (!meta.isTail)
			{
				// next entry may be covered too: keep the lock and request it
				process_retransmissions_2_retrans_meta_table.write(retransMetaReq(meta.next));
				rt_state = UPDATE_1;
				break;
			}
		}
		// first entry beyond cack_psn, end of list, or invalid entry: write back and unlock
		process_retransmissions_2_retrans_pointer_table_upd.write(pointerUpdate(update.qpn, ptrMeta));
		rt_state = MAIN;
		break;
	case RETRANS_0:
		if (!retrans_pointer_table_2_process_retransmissions.empty())
		{
			std::cout << "[process_retransmissions " << INSTID << "]: NAK, retransmitting qpn " << retrans.qpn << std::endl;
			retrans_pointer_table_2_process_retransmissions.read(ptrMeta);
			rt_state = MAIN;
			if (ptrMeta.valid)
			{
				// Enquire the first uncleared index (head) in `Retrans Meta Table`
				process_retransmissions_2_retrans_meta_table.write(retransMetaReq(ptrMeta.head));
				curr = ptrMeta.head;
				rt_state = RETRANS_1;
			}
		}
		break;
	case RETRANS_1:
		// walk the list (oldest first) until the requested psn. Selective (NACK, SACK loss detection): resend every entry
		// whose psn is in the mask, stop once the mask is used up or the list is past psn + 63
		if (!retrans_meta_table_2_process_retransmissions.empty())
		{
			retrans_meta_table_2_process_retransmissions.read(meta);
			rt_state = MAIN;
			if (meta.valid)
			{
				ap_uint<24> rel  = meta.psn - retrans.psn;           // offset from the first requested psn, mod 2^24
				bool        hit  = retrans.single ? (rel < 64 && retrans.mask[rel(5, 0)] == 1) : (rel == 0);
				bool        past = rel < 0x800000 && rel >= 64;      // the list is beyond psn + 63
				if (hit)
				{
					std::cout << std::hex << "[process_retransmissions " << INSTID << "]: retransmitting psn " << meta.psn
					          << (retrans.single ? " (selective)" : "") << std::dec << std::endl;
					retransmitter_2_tx_req_wqe.write(retransEvent(meta.opCode, retrans.qpn, meta.localAddr, meta.remoteAddr, meta.length, meta.psn, meta.lst, meta.offs, meta.req));
					if (retrans.single)
						retrans.mask[rel(5, 0)] = 0;
				}
				if (!retrans.single && hit)
				{
					if (!meta.isTail)
					{
						process_retransmissions_2_retrans_meta_table.write(retransMetaReq(meta.next));
						rt_state = RETRANS_2;   // go-back-N: everything up to the tail
					}
				}
				else if (retrans.single && retrans.mask == 0)
				{
					// every requested psn resent
				}
				else if (!meta.isTail && !(retrans.single && past))
				{
					process_retransmissions_2_retrans_meta_table.write(retransMetaReq(meta.next));
					rt_state = RETRANS_1;
				}
				else
				{
					std::cout << std::hex << "[process_retransmissions " << INSTID << "]: psn " << retrans.psn << " mask " << retrans.mask
					          << " not (all) in the list (already acknowledged), nothing more to retransmit" << std::dec << std::endl;
				}
			}
		}
		break;
	case RETRANS_2:
		// Retransmit everything until reach tail
		if (!retrans_meta_table_2_process_retransmissions.empty())
		{
			retrans_meta_table_2_process_retransmissions.read(meta);
			rt_state = MAIN;
			if (meta.valid)
			{
				if (!meta.isTail)
				{
					// keep retransmitting
					process_retransmissions_2_retrans_meta_table.write(retransMetaReq(meta.next));
					rt_state = RETRANS_2;
				}
				std::cout << std::hex << "[process_retransmissions " << INSTID << "]: retransmitting psn " << meta.psn << std::endl;
				retransmitter_2_tx_req_wqe.write(retransEvent(meta.opCode, retrans.qpn, meta.localAddr, meta.remoteAddr, meta.length, meta.psn, meta.lst, meta.offs, meta.req));
			}
		}
		break;
	case TIMER_RETRANS_0:
		if (!retrans_pointer_table_2_process_retransmissions.empty())
		{
			std::cout << std::hex << "[process_retransmissions " << INSTID << "]: timed out, retransmitting qpn " << retrans.qpn << std::endl;
			retrans_pointer_table_2_process_retransmissions.read(ptrMeta);
			if (ptrMeta.valid)
			{
				// Get continuous stream of meta entries
				process_retransmissions_2_retrans_meta_table.write(retransMetaReq(ptrMeta.head));
				rt_state = RETRANS_2;
			}
			else
			{
				rt_state = MAIN;
			}
		}
		break;
	}
}
