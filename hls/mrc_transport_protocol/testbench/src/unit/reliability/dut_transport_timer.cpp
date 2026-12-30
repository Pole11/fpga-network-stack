#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/reliability/transport_timer.hpp"

// Local ACK Timeout (7.4.1, 7.4.2, Table 7-1)
// it receives:
// 1. qp_ctrl_2_transport_timer      full setup (default configuration, timer stopped) or QP_CMD_SET_ACK_TIMEOUT
// 2. tx_hdr_ext_2_transport_timer   a WRITE was sent: arm the timer if it is not running
// 3. rx_req_fsm_2_transport_timer   unack_psn advanced (restart, retries cleared), all acked (stop) or a NACK / SACK
//                                   retransmission of the head (back to the default timeout, retries kept)
// it outputs:
// 1. transport_timer_2_retransmitter  go-back-N retransmission on every expiry while retries are left
// 2. transport_timer_2_rx_req_fsm     the QP once linear + exponential retries are used up (unless exponential = 25)
// the first transmission and the first `linear` retries wait 1.024 us * 2^timeout, exponential retry i waits
// 2^(i+1) times that, capped at 1.024 us * 2^24

namespace
{
    #define TRANSPORT_TIMER_INSTID 40

    struct TransportTimerTestBench
    {
        hls::stream<rxTimerUpdate>  rx_req_fsm_2_transport_timer;
        hls::stream<ap_uint<24> >   tx_hdr_ext_2_transport_timer;
        hls::stream<timerCfgReq>    qp_ctrl_2_transport_timer;
        hls::stream<retransmission> transport_timer_2_retransmitter;
        hls::stream<ap_uint<16> >   transport_timer_2_rx_req_fsm;

        void tickOneCycle()
        {
            transport_timer<TRANSPORT_TIMER_INSTID>(rx_req_fsm_2_transport_timer, tx_hdr_ext_2_transport_timer, qp_ctrl_2_transport_timer,
                                                    transport_timer_2_retransmitter, transport_timer_2_rx_req_fsm);
        }

        void configure(int qpn, uint32_t rkey, bool setup)
        {
            if (setup) qp_ctrl_2_transport_timer.write(timerCfgReq(qpn, mrcAckTimeoutCfg(), true));
            qp_ctrl_2_transport_timer.write(timerCfgReq(qpn, mrcAckTimeoutCfg::fromRkey(rkey), false));
            for (int i = 0; i < 4; i++) tickOneCycle();
        }

        // arms the timer of qpn, re-arms it after each expiry (as the retransmitted WRITE would) and returns the calls between
        // the arming and each expiry; the last entry is -1 if the QP went to ERROR
        std::vector<long> expiries(int qpn, int maxExpiries, long maxCalls)
        {
            std::vector<long> out;
            tx_hdr_ext_2_transport_timer.write(qpn);
            long since = 0;
            for (long c = 0; c < maxCalls && (int) out.size() < maxExpiries; c++)
            {
                tickOneCycle();
                since++;
                if (!transport_timer_2_retransmitter.empty())
                {
                    transport_timer_2_retransmitter.read();
                    out.push_back(since);
                    since = 0;
                    tx_hdr_ext_2_transport_timer.write(qpn);
                }
                if (!transport_timer_2_rx_req_fsm.empty())
                {
                    transport_timer_2_rx_req_fsm.read();
                    out.push_back(-1);
                    break;
                }
            }
            return out;
        }
    };

    uint32_t rkey(int timeout, int linear, int exponential) { return timeout | (linear << 5) | (exponential << 8); }
}

int runTransportTimerTest()
{
    TransportTimerTestBench tb;
    int failures = 0;
    auto check = [&](const std::string& name, bool ok) {
        if (!ok) { std::cerr << "[FAIL " << name << "]" << std::endl; ++failures; }
    };
    const int qpn = 3;
    const long tick = MAX_QPS; // the table is scanned round robin: one tick of a QP every MAX_QPS calls

    // TT1: timeout 2, 2 linear, 3 exponential retries: 5 retransmissions, the 6th expiry moves the QP to ERROR
    tb.configure(qpn, rkey(2, 2, 3), true);
    std::vector<long> e = tb.expiries(qpn, 20, 1000000);
    check("TT1 5 retries then ERROR, got " + std::to_string(e.size()) + " expiries", e.size() == 6 && e.back() == -1);
    if (e.size() == 6)
    {
        std::cout << "[transport_timer test] waits (calls): " << e[0] << " " << e[1] << " " << e[2] << " " << e[3] << " " << e[4] << std::endl;
        check("TT1 first transmission and 2 linear retries wait the same", std::labs(e[0] - e[1]) <= 2 * tick && std::labs(e[1] - e[2]) <= 2 * tick);
        check("TT1 exponential retries wait longer each time", e[3] > e[2] + tick / 2 && e[4] > e[3] + tick / 2);
    }

    // TT2: progress (unack_psn advanced) gives the whole retry budget back
    tb.configure(qpn, rkey(2, 2, 3), true);
    tb.expiries(qpn, 4, 1000000);
    tb.rx_req_fsm_2_transport_timer.write(rxTimerUpdate(qpn, false));
    std::vector<long> b = tb.expiries(qpn, 6, 1000000);
    check("TT2 after progress 5 retries again, got " + std::to_string(b.size()), b.size() == 6 && b.back() == -1);

    // TT3: a NACK / SACK retransmission of the head re-arms at the default value but keeps the retries
    tb.configure(qpn, rkey(2, 2, 3), true);
    tb.expiries(qpn, 4, 1000000);
    tb.rx_req_fsm_2_transport_timer.write(rxTimerUpdate(qpn, false, true));
    std::vector<long> k = tb.expiries(qpn, 6, 1000000);
    check("TT3 re-arm keeps the retries: 1 retry left then ERROR, got " + std::to_string(k.size()), k.size() == 2 && k.back() == -1);

    // TT4: exponential = 25 is infinite retry mode
    tb.configure(qpn, rkey(0, 1, 25), true);
    std::vector<long> inf = tb.expiries(qpn, 60, 20000000);
    check("TT4 infinite retry mode never goes to ERROR", inf.size() == 60 && inf.back() != -1);

    // TT5: 0 linear + 0 exponential: the first expiry is fatal
    tb.configure(qpn, rkey(0, 0, 0), true);
    std::vector<long> z = tb.expiries(qpn, 3, 1000000);
    check("TT5 no retries", z.size() == 1 && z[0] == -1);

    // TT6: stop clears it, a setup resets a running timer
    tb.configure(qpn, rkey(0, 0, 0), true);
    tb.tx_hdr_ext_2_transport_timer.write(qpn);
    for (int i = 0; i < 4; i++) tb.tickOneCycle();
    tb.rx_req_fsm_2_transport_timer.write(rxTimerUpdate(qpn, true));
    for (int i = 0; i < 100 * tick; i++) tb.tickOneCycle();
    check("TT6 stopped timer never expires", tb.transport_timer_2_retransmitter.empty() && tb.transport_timer_2_rx_req_fsm.empty());
    tb.tx_hdr_ext_2_transport_timer.write(qpn);
    for (int i = 0; i < 4; i++) tb.tickOneCycle();
    tb.qp_ctrl_2_transport_timer.write(timerCfgReq(qpn, mrcAckTimeoutCfg(), true));
    for (int i = 0; i < 100 * tick; i++) tb.tickOneCycle();
    check("TT6 setup stops a running timer", tb.transport_timer_2_retransmitter.empty() && tb.transport_timer_2_rx_req_fsm.empty());

    // TT7: the timeout values (Table 7-1)
    mrcAckTimeoutCfg c(3, 1, 4);
    check("TT7 first transmission", mrcTimerValue(c, 0) == mrcAckTimeoutTicks(3));
    check("TT7 linear retry", mrcTimerValue(c, 1) == mrcAckTimeoutTicks(3));
    check("TT7 exponential i = 0 doubles", mrcTimerValue(c, 2) == mrcAckTimeoutTicks(4));
    check("TT7 exponential i = 3 is x16", mrcTimerValue(c, 5) == mrcAckTimeoutTicks(7));
    check("TT7 capped at 1.024 us * 2^24", mrcTimerValue(mrcAckTimeoutCfg(20, 0, 25), 30) == mrcAckTimeoutTicks(24));
    check("TT7 exponential above 25 is 25", mrcAckTimeoutCfg::fromRkey(rkey(1, 1, 31)).exponential == 25);
    check("TT7 default", mrcAckTimeoutCfg().timeout == MRC_DEFAULT_ACK_TIMEOUT && mrcAckTimeoutCfg().linear == MRC_DEFAULT_LINEAR_RETRIES
                         && mrcAckTimeoutCfg().exponential == MRC_DEFAULT_EXP_RETRIES);
    return failures;
}
