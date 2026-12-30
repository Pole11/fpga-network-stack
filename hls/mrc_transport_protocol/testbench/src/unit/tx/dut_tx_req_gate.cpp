#include <cstdint>
#include <iostream>
#include <string>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/tx/tx_req_gate.hpp"

// MPR window for new WRITEs (7.4.4, 7.5.4)
// it receives:
// 1. s_axis_sq_meta              work requests of the host
// 2. rx_req_fsm_2_tx_req_gate    unack_psn advanced by `acked` packets / max_psn_range is now `mpr` packets
// 3. state_table_2_tx_req_gate   (qpn, false) full setup: window reset; (qpn, true) ERROR: window open
// it outputs:
// 1. tx_req_gate_2_tx_req_wqe_meta  the work requests, in order, once their packets fit in unack_psn + mpr
// 2. tx_req_gate_2_tx_req_wqe_evt   every state_table event, forwarded

namespace
{
    #define TX_REQ_GATE_INSTID 41

    struct TxReqGateTestBench
    {
        hls::stream<txMeta>       s_axis_sq_meta;
        hls::stream<mprWindowUpd> rx_req_fsm_2_tx_req_gate;
        hls::stream<qpStateEvent> state_table_2_tx_req_gate;
        hls::stream<txMeta>       tx_req_gate_2_tx_req_wqe_meta;
        hls::stream<qpStateEvent> tx_req_gate_2_tx_req_wqe_evt;

        void tickOneCycle()
        {
            tx_req_gate<TX_REQ_GATE_INSTID>(s_axis_sq_meta, rx_req_fsm_2_tx_req_gate, state_table_2_tx_req_gate,
                                            tx_req_gate_2_tx_req_wqe_meta, tx_req_gate_2_tx_req_wqe_evt);
        }
        void run(int n) { for (int i = 0; i < n; i++) tickOneCycle(); }
    };

    // 5-bit RC opcode as Coyote posts it: 0x0A WRITE ONLY, 0x0B WRITE ONLY with immediate, 0x04 SEND
    txMeta wr(int qpn, uint32_t len, uint8_t op = 0x0A) { return txMeta((mrcOpCode) op, qpn, 0, 1, 0, 0x1000, 0x2000, len, 0); }
}

int runTxReqGateTest()
{
    TxReqGateTestBench tb;
    int failures = 0;
    auto expect = [&](const std::string& name, uint64_t got, uint64_t exp) {
        if (got != exp) { std::cerr << "[FAIL " << name << "] " << got << " != " << exp << std::endl; ++failures; }
    };
    const int qpn = 6;

    // G1: a full setup is forwarded and opens a window of MRC_MPR packets
    tb.state_table_2_tx_req_gate.write(qpStateEvent(qpn, false));
    tb.run(4);
    expect("G1 setup forwarded", tb.tx_req_gate_2_tx_req_wqe_evt.size(), 1);
    tb.tx_req_gate_2_tx_req_wqe_evt.read();
    for (int i = 0; i < MRC_MPR + 2; i++) tb.s_axis_sq_meta.write(wr(qpn, 1024));
    tb.run(4 * MRC_MPR);
    expect("G1 MRC_MPR packets let through", tb.tx_req_gate_2_tx_req_wqe_meta.size(), MRC_MPR);

    // G2: one packet acknowledged, one more goes
    tb.rx_req_fsm_2_tx_req_gate.write(mprWindowUpd(qpn, 1, MRC_MPR));
    tb.run(20);
    expect("G2 one more after one ACKed", tb.tx_req_gate_2_tx_req_wqe_meta.size(), MRC_MPR + 1);

    // G3: a held work request blocks those behind it, of every QP
    tb.s_axis_sq_meta.write(wr(qpn + 1, 64));
    tb.run(20);
    expect("G3 head of line", tb.tx_req_gate_2_tx_req_wqe_meta.size(), MRC_MPR + 1);

    // G4: a larger max_psn_range from a SACK opens it
    tb.rx_req_fsm_2_tx_req_gate.write(mprWindowUpd(qpn, 0, 2 * MRC_MPR));
    tb.run(20);
    expect("G4 mpr 256 lets the rest through", tb.tx_req_gate_2_tx_req_wqe_meta.size(), MRC_MPR + 3);
    while (!tb.tx_req_gate_2_tx_req_wqe_meta.empty()) tb.tx_req_gate_2_tx_req_wqe_meta.read();

    // G5: a work request counts its packets (3 * PMTU + 1 bytes = 4), a zero-length WRITE is one packet,
    //     a WRITE with immediate counts like a WRITE, a SEND (not sent, tx_req_wqe flushes it) counts nothing
    tb.state_table_2_tx_req_gate.write(qpStateEvent(qpn, false));
    tb.rx_req_fsm_2_tx_req_gate.write(mprWindowUpd(qpn, 0, 6));
    tb.run(10);
    tb.s_axis_sq_meta.write(wr(qpn, 3 * PMTU + 1));
    tb.s_axis_sq_meta.write(wr(qpn, 16, 0x04));
    tb.s_axis_sq_meta.write(wr(qpn, PMTU, 0x0B));
    tb.s_axis_sq_meta.write(wr(qpn, PMTU));
    tb.s_axis_sq_meta.write(wr(qpn, 0));
    tb.run(40);
    expect("G5 4 + 0 + 1 + 1 packets fit in 6, the zero-length WRITE waits", tb.tx_req_gate_2_tx_req_wqe_meta.size(), 4);

    // G6: ERROR opens the window: the held work request reaches tx_req_wqe, which completes it in error
    tb.state_table_2_tx_req_gate.write(qpStateEvent(qpn, true));
    tb.run(10);
    expect("G6 ERROR releases the held work request", tb.tx_req_gate_2_tx_req_wqe_meta.size(), 5);
    expect("G6 ERROR forwarded", tb.tx_req_gate_2_tx_req_wqe_evt.size(), 2);

    // G7: acks never take the count below zero; a QP's updates do not touch another QP
    tb.state_table_2_tx_req_gate.write(qpStateEvent(10, false));
    tb.state_table_2_tx_req_gate.write(qpStateEvent(11, false));
    tb.rx_req_fsm_2_tx_req_gate.write(mprWindowUpd(10, 500, 2));
    tb.rx_req_fsm_2_tx_req_gate.write(mprWindowUpd(11, 0, 1));
    tb.run(10);
    while (!tb.tx_req_gate_2_tx_req_wqe_meta.empty()) tb.tx_req_gate_2_tx_req_wqe_meta.read();
    for (int i = 0; i < 3; i++) tb.s_axis_sq_meta.write(wr(10, 8));
    tb.run(30);
    expect("G7 window of 2 after a large ack", tb.tx_req_gate_2_tx_req_wqe_meta.size(), 2);
    tb.rx_req_fsm_2_tx_req_gate.write(mprWindowUpd(10, 1, 2));
    tb.run(10);
    tb.s_axis_sq_meta.write(wr(11, 8));
    tb.s_axis_sq_meta.write(wr(11, 8));
    tb.run(30);
    expect("G7 QP 11 has its own window of 1", tb.tx_req_gate_2_tx_req_wqe_meta.size(), 4);
    return failures;
}
