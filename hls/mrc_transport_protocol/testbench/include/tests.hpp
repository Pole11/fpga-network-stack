#pragma once

// integration
int runMrcTransportProtocolTest();  // src/integration/dut_mrc_transport_protocol.cpp (DUT instance 0)
int runRocev2Test();                // src/integration/dut_roce_v2.cpp (DUT instance 0, through rocev2_top)
int runMrcLoopbackTest();           // src/integration/dut_mrc_loopback.cpp (DUT instances 0 and 1): two endpoints exchange WRITEs, TX wire format
int runMrcScenariosTest();          // src/integration/dut_mrc_scenarios.cpp (DUT instance 1): concurrency and isolation scenarios

// unit: rx
int runRxParseBthTest();            // src/unit/rx/dut_rx_parse_bth.cpp
int runRxRouteMetaTest();           // src/unit/rx/dut_rx_route_meta.cpp
int runRxRouteDataTest();           // src/unit/rx/dut_rx_route_data.cpp
int runRxFrontendExtTest();         // src/unit/rx/dut_rx_frontend_ext.cpp: back-to-back mixes, word-boundary sizes, skew, chains

// unit: rx responder
int runRxRspParseMethTest();        // src/unit/rx/rsp/dut_rx_rsp_parse_meth.cpp
int runRxRspParseRethTest();        // src/unit/rx/rsp/dut_rx_rsp_parse_reth.cpp
int runRxRspParseProbeTest();       // src/unit/rx/rsp/dut_rx_rsp_parse_probe.cpp
int runRxRspCheckTest();            // src/unit/rx/rsp/dut_rx_rsp_check.cpp
int runRxRspCheckExtTest();         // src/unit/rx/rsp/dut_rx_rsp_check_ext.cpp: sequences, interleaved QPs, probes, skew, window/wimm/recv limits
int runRxRspDropTest();             // src/unit/rx/rsp/dut_rx_rsp_drop.cpp
int runRxRspLengthTest();           // src/unit/rx/rsp/dut_rx_rsp_length.cpp
int runRxRspFsmTest();              // src/unit/rx/rsp/dut_rx_rsp_fsm.cpp
int runRxCompletionPipelineTest();  // src/unit/rx/rsp/dut_rx_rsp_fsm.cpp: rx_rsp_fsm + msn_table + imm_table wired
int runRxRspPayloadSplitTest();     // src/unit/rx/rsp/dut_rx_rsp_payload_split.cpp
int runRxRspPayloadMergeTest();     // src/unit/rx/rsp/dut_rx_rsp_payload_merge.cpp

// unit: rx requestor
int runRxReqParseTest();            // src/unit/rx/req/dut_rx_req_parse.cpp
int runRxReqDispatchTest();         // src/unit/rx/req/dut_rx_req_dispatch.cpp
int runRxReqFsmTest();              // src/unit/rx/req/dut_rx_req_fsm.cpp
int runRxReqFsmExtTest();           // src/unit/rx/req/dut_rx_req_fsm_ext.cpp: sequences with a stateful state table, interleaved QPs
int runRxReqFsmSackTest();         // src/unit/rx/req/dut_rx_req_fsm_sack.cpp: SACK loss detection and max_psn_range, with a real state_table
int runRxReqOutTest();              // src/unit/rx/req/dut_rx_req_out.cpp

// unit: state
int runStateTableTest();            // src/unit/state/dut_state_table.cpp
int runStateTableExtTest();         // src/unit/state/dut_state_table_ext.cpp: port arbitration, field ownership, ERROR lifecycle
int runImmTableTest();              // src/unit/state/dut_imm_table.cpp
int runImmTableExtTest();           // src/unit/state/dut_imm_table_ext.cpp: ring wrap, queued requests, isolation
int runMrTableTest();               // src/unit/state/dut_mr_table.cpp
int runMrTableExtTest();            // src/unit/state/dut_mr_table_ext.cpp
int runMsnTableTest();              // src/unit/state/dut_msn_table.cpp
int runConnTableTest();             // src/unit/state/dut_conn_table.cpp

// unit: ctrl
int runQpCtrlTest();                // src/unit/ctrl/dut_qp_ctrl.cpp
int runQpConfigPipelineTest();      // src/unit/ctrl/dut_qp_ctrl.cpp: qp_ctrl + state/msn/mr tables wired

// unit: tx
int runTxReqWqeTest();              // src/unit/tx/dut_tx_req_wqe.cpp
int runTxReqGateTest();             // src/unit/tx/dut_tx_req_gate.cpp

// unit: reliability
int runTransportTimerTest();        // src/unit/reliability/dut_transport_timer.cpp
int runRetransmitterTest();         // src/unit/reliability/dut_retransmitter.cpp

// unit: shells
int runShellWiringTest();           // src/unit/shells/dut_shell_wiring.cpp: the layers to be written compile
int runCoyoteTest();                // src/unit/shells/coyote/dut_coyote.cpp: the Coyote porting layer
