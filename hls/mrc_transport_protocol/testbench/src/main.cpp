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
        {"rx_process_ibh",          runRxProcessIbhTest},
        {"rx_split_udp_meta",       runSplitIpUdpMetaTest},
        {"rx_split_ctrl",           runSplitCtrlTest},
        {"rx_strip_mrc_eth",        runStripMrcEthTest},
        {"rx_ibh_fsm",              runRxIbhFsmTest},
        {"rx_ibh_fsm ext",          runRxIbhFsmExtTest},
        {"rx_process_exh",          runRxProcessExhTest},
        {"rx_process_ctrl",         runRxProcessCtrlTest},
        {"rx_ctrl_fsm",             runRxCtrlFsmTest},
        {"ipUdpMetaHandler",        runIpUdpMetaHandlerTest},
        {"merge_rx_pkgs",           runMergeRxPkgsTest},
        {"rx_exh_payload",          runRxExhPayloadTest},
        {"drop_ooo_ibh",            runDropOooIbhTest},
        {"rx front end ext",        runRxFrontendExtTest},
        {"rx_exh_fsm",              runRxExhFsmTest},
        {"rx completion pipeline",  runRxCompletionPipelineTest},
        {"rx_req_fsm",              runRxReqFsmTest},
        {"rx_req_fsm ext",          runRxReqFsmExtTest},
        {"rx_ack_cpl",              runRxAckCplTest},
        {"state_table",             runStateTableTest},
        {"state_table ext",         runStateTableExtTest},
        {"imm_table",               runImmTableTest},
        {"imm_table ext",           runImmTableExtTest},
        {"mr_table",                runMrTableTest},
        {"mr_table ext",            runMrTableExtTest},
        {"msn_table",               runMsnTableTest},
        {"conn_table",              runConnTableTest},
        {"qp_interface",            runQpInterfaceTest},
        {"qp config pipeline",      runQpConfigPipelineTest},
        {"local_req_handler",       runLocalReqHandlerTest},
        {"rocev2",                  runRocev2Test},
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
