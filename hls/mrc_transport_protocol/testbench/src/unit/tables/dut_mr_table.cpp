#include <cstdint>
#include <iostream>
#include <string>

#include "rocev2_config.hpp"
#include "tests.hpp"

#include "mrc_transport_protocol/tables/mr_table.hpp"

// this module keeps the local memory region of every QP (Table 6-14 R_Key Violation, 6.2.2.2):
// 1. if2mrTable_upd     MR_SET_KEY sets the key, MR_SET_REGION sets base and len and enables the checks, MR_CLEAR disables them
// 2. rxExh2mrTable_req  a lookup (qpn), answered with the whole entry on mrTable2rxExh_rsp. A lookup goes before an update

namespace
{
    #define MR_TABLE_INSTID 2 // own static table, not shared with the integration test (instances 0 and 1)

    struct MrTableTestBench
    {
        hls::stream<ap_uint<16> > req;
        hls::stream<mrEntry>      rsp;
        hls::stream<ifMrReq>      upd;

        void tickOneCycle()
        {
            mr_table<MR_TABLE_INSTID>(req, rsp, upd);
        }

        mrEntry lookup(uint16_t qpn)
        {
            req.write(qpn);
            tickOneCycle();
            return rsp.empty() ? mrEntry() : rsp.read();
        }
    };
}

int runMrTableTest()
{
    MrTableTestBench tb;
    int failures = 0;
    auto expect = [&](const std::string& name, uint64_t got, uint64_t exp) {
        if (got != exp) { std::cerr << "[FAIL " << name << "] 0x" << std::hex << got << " != 0x" << exp << std::dec << std::endl; ++failures; }
    };
    mrEntry e;

    // MR 01: nothing registered, the checks are off
    e = tb.lookup(3);
    expect("MR 01 unregistered: valid", e.valid, false);

    // MR 02: the key alone does not enable the checks
    tb.upd.write(ifMrReq(3, MR_SET_KEY, 0, 0xAAAA5555));
    tb.tickOneCycle();
    e = tb.lookup(3);
    expect("MR 02 key only: valid", e.valid, false);
    expect("MR 02 key only: key",   e.key,   0xAAAA5555);

    // MR 03: the region enables them, base uses all 48 bits
    tb.upd.write(ifMrReq(3, MR_SET_REGION, 0xFEDCBA987654ULL, 0x00100000));
    tb.tickOneCycle();
    e = tb.lookup(3);
    expect("MR 03 region: valid", e.valid, true);
    expect("MR 03 region: key",   e.key,   0xAAAA5555);
    expect("MR 03 region: base",  e.base,  0xFEDCBA987654ULL);
    expect("MR 03 region: len",   e.len,   0x00100000);

    // MR 04: other QPs are not touched
    e = tb.lookup(4);
    expect("MR 04 other QP: valid", e.valid, false);

    // MR 05: a lookup and an update in the same cycle: the lookup gets the old entry, the update is applied the cycle after
    tb.req.write(3);
    tb.upd.write(ifMrReq(3, MR_CLEAR));
    tb.tickOneCycle();
    e = tb.rsp.empty() ? mrEntry() : tb.rsp.read();
    expect("MR 05 lookup first: valid", e.valid, true);
    tb.tickOneCycle();

    // MR 06: cleared (new connection on the QP): checks off, key forgotten
    e = tb.lookup(3);
    expect("MR 06 cleared: valid", e.valid, false);
    expect("MR 06 cleared: key",   e.key,   0);

    // MR 07: the local source buffer table (KIND 1) is a separate table: setting it leaves the remote one alone
    hls::stream<ap_uint<16> > lreq;
    hls::stream<mrEntry>      lrsp;
    hls::stream<ifMrReq>      lupd;
    lupd.write(ifMrReq(3, MR_SET_REGION, 0x40000, 0x2000));
    mr_table<MR_TABLE_INSTID, 1>(lreq, lrsp, lupd);
    lreq.write(3);
    mr_table<MR_TABLE_INSTID, 1>(lreq, lrsp, lupd);
    e = lrsp.empty() ? mrEntry() : lrsp.read();
    expect("MR 07 local: valid", e.valid, true);
    expect("MR 07 local: base",  e.base,  0x40000);
    expect("MR 07 local: len",   e.len,   0x2000);
    e = tb.lookup(3);
    expect("MR 07 remote untouched: valid", e.valid, false);

    if (!tb.rsp.empty()) { std::cerr << "[FAIL MR] responses left" << std::endl; ++failures; }
    return failures;
}
