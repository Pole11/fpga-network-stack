#pragma once

// integration
int runMrcTransportProtocolTest();   // src/integration/dut_mrc_transport_protocol.cpp (DUT instance 0)
int runRocev2Test();                 // src/integration/dut_roce_v2.cpp (DUT instance 0, through rocev2_top)
int runMrcScenariosTest();           // src/integration/dut_mrc_scenarios.cpp (DUT instance 1): concurrency / isolation scenarios

// unit: rx
int runRxProcessIbhTest();          // src/unit/rx/dut_rx_process_ibh.cpp
int runSplitIpUdpMetaTest();        // src/unit/rx/dut_rx_split_udp_meta.cpp
int runSplitCtrlTest();             // src/unit/rx/dut_rx_split_ctrl.cpp
int runStripMrcEthTest();           // src/unit/rx/dut_rx_strip_mrc_eth.cpp
int runRxIbhFsmTest();              // src/unit/rx/dut_rx_ibh_fsm.cpp
int runRxIbhFsmExtTest();           // src/unit/rx/dut_rx_ibh_fsm_ext.cpp: sequences, interleaved QPs, probes, skew, window/wimm/recv limits
int runRxProcessExhTest();          // src/unit/rx/dut_rx_process_exh.cpp
int runRxProcessCtrlTest();         // src/unit/rx/dut_rx_process_ctrl.cpp
int runRxCtrlFsmTest();             // src/unit/rx/dut_rx_ctrl_fsm.cpp
int runIpUdpMetaHandlerTest();      // src/unit/rx/dut_ipUdpMetaHandler.cpp
int runMergeRxPkgsTest();           // src/unit/rx/dut_merge_rx_pkgs.cpp
int runRxExhPayloadTest();          // src/unit/rx/dut_rx_exh_payload.cpp
int runDropOooIbhTest();            // src/unit/rx/dut_drop_ooo_ibh.cpp
int runRxFrontendExtTest();         // src/unit/rx/dut_rx_frontend_ext.cpp: back-to-back mixes, word-boundary sizes, skew, chains
int runRxExhFsmTest();              // src/unit/rx/dut_rx_exh_fsm.cpp
int runRxCompletionPipelineTest();  // src/unit/rx/dut_rx_exh_fsm.cpp: rx_exh_fsm + msn_table + imm_table wired
int runRxReqFsmTest();              // src/unit/rx/dut_rx_req_fsm.cpp
int runRxReqFsmExtTest();           // src/unit/rx/dut_rx_req_fsm_ext.cpp: sequences with a stateful state table, interleaved QPs
int runRxAckCplTest();              // src/unit/rx/dut_rx_ack_cpl.cpp
int runImmTableTest();              // src/unit/rx/dut_imm_table.cpp

// unit: tables
int runStateTableTest();            // src/unit/tables/dut_state_table.cpp
int runStateTableExtTest();         // src/unit/tables/dut_state_table_ext.cpp: port arbitration, field ownership, ERROR lifecycle
int runMrTableTest();               // src/unit/tables/dut_mr_table.cpp
int runMrTableExtTest();            // src/unit/tables/dut_mr_table_ext.cpp
int runMsnTableTest();              // src/unit/tables/dut_msn_table.cpp
int runImmTableExtTest();           // src/unit/tables/dut_imm_table_ext.cpp: ring wrap, queued requests, isolation
int runConnTableTest();             // src/unit/tables/dut_conn_table.cpp
int runQpInterfaceTest();           // src/unit/tables/dut_qp_interface.cpp
int runQpConfigPipelineTest();      // src/unit/tables/dut_qp_interface.cpp: qp_interface + state/msn/mr tables wired

// unit: tx
int runLocalReqHandlerTest();       // src/unit/tx/dut_local_req_handler.cpp
