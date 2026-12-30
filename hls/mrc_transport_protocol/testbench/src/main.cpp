#include <iostream>

#include "tests.hpp"

namespace
{
    struct TestEntry
    {
        const char* name;
        int (*run)();
    };

    // run in this order. mrc_scenarios is last: its qpn >= MAX_QPS scenario writes past the end of the msn/mr/conn tables
    // (they do not check the QPN), which in a build without sanitizers corrupts whatever static data follows them
    const TestEntry tests[] = {
        {"mrc_transport_protocol",  runMrcTransportProtocolTest},
        {"rx_parse_bth",            runRxParseBthTest},
        {"rx_route_meta",           runRxRouteMetaTest},
        {"rx_route_data",           runRxRouteDataTest},
        {"rx_rsp_parse_meth",       runRxRspParseMethTest},
        {"rx_rsp_check",            runRxRspCheckTest},
        {"rx_rsp_check ext",        runRxRspCheckExtTest},
        {"rx_rsp_parse_reth",       runRxRspParseRethTest},
        {"rx_rsp_parse_probe",      runRxRspParseProbeTest},
        {"rx_req_parse",            runRxReqParseTest},
        {"rx_req_dispatch",         runRxReqDispatchTest},
        {"rx_rsp_length",           runRxRspLengthTest},
        {"rx_rsp_payload_merge",    runRxRspPayloadMergeTest},
        {"rx_rsp_payload_split",    runRxRspPayloadSplitTest},
        {"rx_rsp_drop",             runRxRspDropTest},
        {"rx front end ext",        runRxFrontendExtTest},
        {"rx_rsp_fsm",              runRxRspFsmTest},
        {"rx completion pipeline",  runRxCompletionPipelineTest},
        {"rx_req_fsm",              runRxReqFsmTest},
        {"rx_req_fsm ext",          runRxReqFsmExtTest},
        {"rx_req_fsm sack",         runRxReqFsmSackTest},
        {"rx_req_out",              runRxReqOutTest},
        {"state_table",             runStateTableTest},
        {"state_table ext",         runStateTableExtTest},
        {"imm_table",               runImmTableTest},
        {"imm_table ext",           runImmTableExtTest},
        {"mr_table",                runMrTableTest},
        {"mr_table ext",            runMrTableExtTest},
        {"msn_table",               runMsnTableTest},
        {"conn_table",              runConnTableTest},
        {"qp_ctrl",                 runQpCtrlTest},
        {"qp config pipeline",      runQpConfigPipelineTest},
        {"tx_req_wqe",              runTxReqWqeTest},
        {"tx_req_gate",             runTxReqGateTest},
        {"transport_timer",         runTransportTimerTest},
        {"retransmitter",           runRetransmitterTest},
        {"shell coyote",            runCoyoteTest},
        {"shell wiring",            runShellWiringTest},
        {"rocev2",                  runRocev2Test},
        {"mrc_loopback",            runMrcLoopbackTest},
        {"mrc_scenarios",           runMrcScenariosTest},
    };
}

int main()
{
    const size_t count = sizeof(tests) / sizeof(tests[0]);
    int results[count];
    for (size_t i = 0; i < count; ++i)
        results[i] = tests[i].run();

    std::cout << std::dec << std::endl << "-- RECAP --" << std::endl;
    std::cerr << std::dec;
    int failed = 0;
    for (size_t i = 0; i < count; ++i) {
        if (results[i] == 0) {
            std::cout << "[PASS] " << tests[i].name << " test" << std::endl;
        } else {
            std::cerr << "[FAIL] " << tests[i].name << " test (" << results[i] << ")" << std::endl;
            ++failed;
        }
    }
    std::cout << failed << " of " << count << " tests failed" << std::endl;
    return failed != 0;
}
