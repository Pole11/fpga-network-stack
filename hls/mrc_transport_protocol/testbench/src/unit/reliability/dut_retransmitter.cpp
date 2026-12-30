#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/reliability/retransmitter/retransmitter.hpp"

// retransmitter: selective retransmission of a PSN mask (SACK loss detection, NACK) and go-back-N (Local ACK Timeout)
// it receives:
// 1. retrans_insert_merge_2_retransmitter  one entry per WRITE packet sent
// 2. rx_req_fsm_2_retransmitter_req        (qpn, base, 64-bit mask): resend every entry with psn = base + i, mask[i] set
// 3. transport_timer_2_retransmitter       go-back-N from the oldest entry
// it outputs:
// 1. retransmitter_2_tx_req_wqe            one retransEvent per packet to resend, oldest first

namespace
{
    #define RETRANSMITTER_INSTID 43

    struct RetransmitterTestBench
    {
        hls::stream<retransUpdate>  rx_req_fsm_2_retransmitter_upd;
        hls::stream<retransRdInit>  retransmitter_2_rx_req_out;
        hls::stream<retransmission> rx_req_fsm_2_retransmitter_req;
        hls::stream<retransmission> transport_timer_2_retransmitter;
        hls::stream<retransEntry>   retrans_insert_merge_2_retransmitter;
        hls::stream<retransEvent>   retransmitter_2_tx_req_wqe;
        hls::stream<qpStateEvent>   tx_req_wqe_2_retransmitter;

        void tickOneCycle()
        {
            retransmitter<RETRANSMITTER_INSTID>(rx_req_fsm_2_retransmitter_upd, retransmitter_2_rx_req_out, rx_req_fsm_2_retransmitter_req,
                                                transport_timer_2_retransmitter, retrans_insert_merge_2_retransmitter,
                                                retransmitter_2_tx_req_wqe, tx_req_wqe_2_retransmitter);
        }
        void run(int n) { for (int i = 0; i < n; i++) tickOneCycle(); }
        std::vector<uint32_t> resent()
        {
            std::vector<uint32_t> v;
            while (!retransmitter_2_tx_req_wqe.empty()) v.push_back((uint32_t) retransmitter_2_tx_req_wqe.read().psn);
            return v;
        }
    };
}

int runRetransmitterTest()
{
    RetransmitterTestBench tb;
    int failures = 0;
    auto check = [&](const std::string& name, bool ok) {
        if (!ok) { std::cerr << "[FAIL " << name << "]" << std::endl; ++failures; }
    };
    const int qpn = 4;
    for (uint32_t p = 0x100; p < 0x128; p++)
    {
        tb.retrans_insert_merge_2_retransmitter.write(retransEntry(qpn, p, MRC_RDMA_WRITE_ONLY, 0x1000 + p, 0x2000 + p, 64, 1, 0, 0, mrcReqInfo()));
        tb.run(6);
    }
    tb.run(50);

    // R1: selective: 0x103, 0x10A and 0x140 (not in the list) from base 0x101
    tb.rx_req_fsm_2_retransmitter_req.write(retransmission(qpn, 0x101, (ap_uint<64>) 1 << 2 | (ap_uint<64>) 1 << 9 | (ap_uint<64>) 1 << 63));
    tb.run(400);
    std::vector<uint32_t> got = tb.resent();
    check("R1 resent 0x103 and 0x10A only (" + std::to_string(got.size()) + ")", got == std::vector<uint32_t>{0x103, 0x10A});

    // R2: a NACK resends one PSN, the tail too
    tb.rx_req_fsm_2_retransmitter_req.write(retransmission(qpn, 0x127, true));
    tb.run(400);
    got = tb.resent();
    check("R2 single retransmission of the tail", got == std::vector<uint32_t>{0x127});

    // R3: base before the head (released PSNs in the mask are skipped)
    tb.rx_req_fsm_2_retransmitter_upd.write(retransUpdate(qpn, 0x104, MRC_ACK));   // 0x100..0x104 acknowledged
    tb.run(200);
    while (!tb.retransmitter_2_rx_req_out.empty()) tb.retransmitter_2_rx_req_out.read();
    tb.rx_req_fsm_2_retransmitter_req.write(retransmission(qpn, 0x102, (ap_uint<64>) 0x1F));   // 0x102..0x106
    tb.run(400);
    got = tb.resent();
    check("R3 acknowledged PSNs are not resent", got == std::vector<uint32_t>{0x105, 0x106});

    // R4: go-back-N from the head still resends everything left
    tb.transport_timer_2_retransmitter.write(retransmission(qpn));
    tb.run(600);
    got = tb.resent();
    check("R4 go-back-N resent " + std::to_string(got.size()), got.size() == 0x128 - 0x105 && got.front() == 0x105 && got.back() == 0x127);
    return failures;
}
