#include <cstdint>
#include <algorithm>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "rocev2_config.hpp"
#include "util.hpp"
#include "tests.hpp"

#include "axi_utils.hpp"
#include "mrc_transport_protocol/rx/rsp/rx_rsp_parse_probe.hpp"

// it receives, for each PROBE:
// 1. rx_route_data_2_rx_rsp_parse_probe   the packet after the BTH (PETH, 16 bytes)
// 2. rx_parse_bth_2_rx_rsp_parse_probe    destination QP
// 3. rx_route_meta_2_rx_rsp_parse_probe   source port and UDP length
// it outputs
// 1. rx_rsp_parse_probe_2_rx_rsp_check    probeEvent(dest_qp, PETH.probe_id, entropy = UDP source port,
//                                         PETH.tx_timestamp when ftype says it carries one, 0 otherwise)
// A PROBE with a UDP length too small for the PETH (8 + 12 + 16 + 4 = 40) is dropped.

namespace
{
    #define RX_RSP_PARSE_PROBE_INSTID 2 // it is a static module!

    const uint16_t PROBE_UDP_LENGTH = 40;

    std::string hex(uint64_t v) { std::ostringstream s; s << "0x" << std::hex << v; return s.str(); }

    struct ProbeTestCase
    {
        const char* name;
        uint32_t qpn;       // 24 bits: rx_rsp_check checks it against MAX_QPS, this module must not truncate it
        uint16_t probeId;
        uint16_t srcPort;
        uint16_t ts;        // PETH.tx_timestamp on the wire
        uint8_t  byte15;    // PETH byte 15: ftype in [3:0], other bits are other fields
        uint16_t udpLength;
        size_t   bytes;     // bytes after the BTH, the PETH is cut or followed by 0xEE
        bool     exp_event;
        uint16_t exp_ts;    // tx_timestamp in the probeEvent
    };

    const ProbeTestCase probeTestCases[] = {
        // ftype = 1 (MRC_FTYPE_TS): the timestamp is carried and must be reflected
        {.name = "PROBE 01 with timestamp",               .qpn = 5,        .probeId = 0x1234, .srcPort = 0xC001, .ts = 0xBEEF, .byte15 = 0x01, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0xBEEF},
        // ftype = 0: tx_timestamp holds garbage that must not leak into the event
        {.name = "PROBE 02 without timestamp",            .qpn = 5,        .probeId = 0x1234, .srcPort = 0xC001, .ts = 0xBEEF, .byte15 = 0x00, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0},
        // ftype only in [3:0]: upper bits of byte 15 set must not change the decision
        {.name = "PROBE 03 ftype 1, upper bits set",      .qpn = 7,        .probeId = 0x0001, .srcPort = 0x0001, .ts = 0x0102, .byte15 = 0xF1, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0x0102},
        {.name = "PROBE 04 ftype 0, upper bits set",      .qpn = 7,        .probeId = 0x0001, .srcPort = 0x0001, .ts = 0x0102, .byte15 = 0x10, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0},
        // other ftype values are not "timestamp carried"
        {.name = "PROBE 05 ftype 2",                      .qpn = 9,        .probeId = 0xFFFF, .srcPort = 0xFFFF, .ts = 0xFFFF, .byte15 = 0x02, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0},
        {.name = "PROBE 06 ftype 0xF",                    .qpn = 9,        .probeId = 0xFFFF, .srcPort = 0xFFFF, .ts = 0xFFFF, .byte15 = 0x0F, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0},
        // zero / max values, dest_qp above 16 bits and >= MAX_QPS passed through untouched (validated by rx_rsp_check)
        {.name = "PROBE 07 all zero",                     .qpn = 0,        .probeId = 0,      .srcPort = 0,      .ts = 0,      .byte15 = 0x01, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0},
        {.name = "PROBE 08 dest_qp 0xFFFFFF",             .qpn = 0xFFFFFF, .probeId = 0xFFFF, .srcPort = 0xFFFF, .ts = 0xFFFF, .byte15 = 0x01, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0xFFFF},
        {.name = "PROBE 09 dest_qp 0x010005",             .qpn = 0x010005, .probeId = 0xA5A5, .srcPort = 0x5A5A, .ts = 0x1111, .byte15 = 0x01, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0x1111},
        {.name = "PROBE 10 dest_qp MAX_QPS",              .qpn = MAX_QPS,  .probeId = 0x0002, .srcPort = 0x1000, .ts = 0x2222, .byte15 = 0x01, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0x2222},
        // UDP length: too short is dropped, longer is accepted
        {.name = "PROBE 11 udp length 39",                .qpn = 5,        .probeId = 0x1111, .srcPort = 0xC002, .ts = 0x3333, .byte15 = 0x01, .udpLength = 39, .bytes = 16, .exp_event = false, .exp_ts = 0},
        {.name = "PROBE 12 udp length 0",                 .qpn = 5,        .probeId = 0x1112, .srcPort = 0xC003, .ts = 0x3334, .byte15 = 0x01, .udpLength = 0,  .bytes = 16, .exp_event = false, .exp_ts = 0},
        {.name = "PROBE 13 only the BTH",                 .qpn = 5,        .probeId = 0x1113, .srcPort = 0xC004, .ts = 0x3335, .byte15 = 0x01, .udpLength = 24, .bytes = 0,  .exp_event = false, .exp_ts = 0},
        // more bytes than the PETH: the rest is discarded
        {.name = "PROBE 14 64 bytes",                     .qpn = 6,        .probeId = 0x1114, .srcPort = 0xC005, .ts = 0x3336, .byte15 = 0x01, .udpLength = 88, .bytes = 64, .exp_event = true, .exp_ts = 0x3336},
        {.name = "PROBE 15 200 bytes",                    .qpn = 6,        .probeId = 0x1115, .srcPort = 0xC006, .ts = 0x3337, .byte15 = 0x01, .udpLength = 224, .bytes = 200, .exp_event = true, .exp_ts = 0x3337},
        {.name = "PROBE 16 200 bytes, udp length 39",     .qpn = 6,        .probeId = 0x1116, .srcPort = 0xC007, .ts = 0x3338, .byte15 = 0x01, .udpLength = 39, .bytes = 200, .exp_event = false, .exp_ts = 0},
        {.name = "PROBE 17 after a long one",             .qpn = 8,        .probeId = 0x1117, .srcPort = 0xC008, .ts = 0x3339, .byte15 = 0x01, .udpLength = 40, .bytes = 16, .exp_event = true, .exp_ts = 0x3339},
    };
    const size_t probeTestCaseCount = sizeof(probeTestCases) / sizeof(probeTestCases[0]);

    template <int WIDTH>
    struct ProbeTestBench
    {
        hls::stream<net_axis<WIDTH> > rx_route_data_2_rx_rsp_parse_probe;
        hls::stream<ap_uint<24> >     rx_parse_bth_2_rx_rsp_parse_probe;
        hls::stream<ipUdpMeta>        rx_route_meta_2_rx_rsp_parse_probe;
        hls::stream<probeEvent>       rx_rsp_parse_probe_2_rx_rsp_check;

        void tick(size_t calls)
        {
            for (size_t c = 0; c < calls; ++c)
                rx_rsp_parse_probe<WIDTH, RX_RSP_PARSE_PROBE_INSTID>(rx_route_data_2_rx_rsp_parse_probe, rx_parse_bth_2_rx_rsp_parse_probe, rx_route_meta_2_rx_rsp_parse_probe, rx_rsp_parse_probe_2_rx_rsp_check);
        }

        void sendQp(const ProbeTestCase& tc)  { rx_parse_bth_2_rx_rsp_parse_probe.write(tc.qpn); }
        void sendUdp(const ProbeTestCase& tc) { rx_route_meta_2_rx_rsp_parse_probe.write(ipUdpMeta(ap_uint<128>(0x0A000002), tc.srcPort, RDMA_DEFAULT_PORT, tc.udpLength)); }

        // returns the number of words
        size_t sendData(const ProbeTestCase& tc)
        {
            // PETH (Table 7-18): probe_id bytes 4-5, tx_timestamp bytes 12-13, ftype in byte 15 [3:0]
            std::vector<uint8_t> packet(16, 0xAA);
            packet[4]  = tc.probeId >> 8;  packet[5]  = tc.probeId & 0xFF;
            packet[12] = tc.ts >> 8;       packet[13] = tc.ts & 0xFF;
            packet[15] = tc.byte15;
            packet.resize(tc.bytes, 0xEE);

            const size_t bytesPerWord = WIDTH / 8;
            const size_t words = std::max<size_t>(1, (packet.size() + bytesPerWord - 1) / bytesPerWord); // no bytes: one word with keep = 0
            for (size_t w = 0; w < words; ++w) {
                net_axis<WIDTH> word;
                word.data = 0;
                word.keep = 0;
                for (size_t b = 0; b < bytesPerWord && w * bytesPerWord + b < packet.size(); ++b) {
                    word.data(b * 8 + 7, b * 8) = packet[w * bytesPerWord + b];
                    word.keep[b] = 1;
                }
                word.last = w + 1 == words;
                rx_route_data_2_rx_rsp_parse_probe.write(word);
            }
            return words;
        }

        bool inputsConsumed()
        {
            return rx_route_data_2_rx_rsp_parse_probe.empty() && rx_parse_bth_2_rx_rsp_parse_probe.empty() && rx_route_meta_2_rx_rsp_parse_probe.empty();
        }

        void drain()
        {
            while (!rx_route_data_2_rx_rsp_parse_probe.empty()) rx_route_data_2_rx_rsp_parse_probe.read();
            while (!rx_parse_bth_2_rx_rsp_parse_probe.empty())  rx_parse_bth_2_rx_rsp_parse_probe.read();
            while (!rx_route_meta_2_rx_rsp_parse_probe.empty()) rx_route_meta_2_rx_rsp_parse_probe.read();
            while (!rx_rsp_parse_probe_2_rx_rsp_check.empty())  rx_rsp_parse_probe_2_rx_rsp_check.read();
        }
    };

    bool checkEvent(const std::string& name, const probeEvent& e, const ProbeTestCase& tc)
    {
        bool ok = true;
        auto expect = [&](const std::string& field, uint64_t got, uint64_t exp) {
            if (got != exp) { std::cerr << "[FAIL " << name << "] " << field << " " << hex(got) << " != " << hex(exp) << std::endl; ok = false; }
        };
        expect("qpn", e.qpn, tc.qpn);
        expect("probe_id", e.probeId, tc.probeId);
        // 7.5.2.1: entropy = UDP source port (flow label in [31:16] is a TODO, so [31:16] = 0 today)
        expect("entropy", e.entropy, tc.srcPort);
        expect("tx_timestamp", e.txTimestamp, tc.exp_ts);
        return ok;
    }

    // one probe at a time
    template <int WIDTH>
    int runOneByOne(ProbeTestBench<WIDTH>& tb)
    {
        int failures = 0;
        for (size_t i = 0; i < probeTestCaseCount; ++i) {
            const ProbeTestCase& tc = probeTestCases[i];
            const std::string name = std::string(tc.name) + " (" + std::to_string(WIDTH) + " bit)";
            std::cout << "\n" << name << "\n" << std::endl;
            bool ok = true;
            auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

            tb.sendQp(tc);
            tb.sendUdp(tc);
            const size_t words = tb.sendData(tc);
            tb.tick(words + 1); // both metas, then one word per call

            if (!tb.inputsConsumed()) fail("inputs not consumed");
            if (tb.rx_rsp_parse_probe_2_rx_rsp_check.size() != (tc.exp_event ? 1u : 0u)) fail("probe events " + std::to_string(tb.rx_rsp_parse_probe_2_rx_rsp_check.size()));
            else if (tc.exp_event) ok &= checkEvent(name, tb.rx_rsp_parse_probe_2_rx_rsp_check.read(), tc);
            tb.tick(2);
            if (!tb.rx_rsp_parse_probe_2_rx_rsp_check.empty()) fail("output on an idle call");
            tb.drain();
            failures += !ok;
        }
        return failures;
    }

    // every probe queued before the first call: the events come out in order
    template <int WIDTH>
    bool runBackToBack(ProbeTestBench<WIDTH>& tb)
    {
        const std::string name = "PROBE B01 back to back (" + std::to_string(WIDTH) + " bit)";
        std::cout << "\n" << name << "\n" << std::endl;
        bool ok = true;
        size_t calls = 0;
        for (size_t i = 0; i < probeTestCaseCount; ++i) {
            tb.sendQp(probeTestCases[i]);
            tb.sendUdp(probeTestCases[i]);
            calls += tb.sendData(probeTestCases[i]) + 1;
        }
        tb.tick(calls);
        for (size_t i = 0; i < probeTestCaseCount; ++i) {
            if (!probeTestCases[i].exp_event) continue;
            if (tb.rx_rsp_parse_probe_2_rx_rsp_check.empty()) { std::cerr << "[FAIL " << name << "] event missing: " << probeTestCases[i].name << std::endl; ok = false; break; }
            ok &= checkEvent(name + " " + probeTestCases[i].name, tb.rx_rsp_parse_probe_2_rx_rsp_check.read(), probeTestCases[i]);
        }
        if (!tb.rx_rsp_parse_probe_2_rx_rsp_check.empty() || !tb.inputsConsumed()) { std::cerr << "[FAIL " << name << "] streams not empty at the end" << std::endl; ok = false; }
        tb.drain();
        return ok;
    }

    // nothing is read or written until the QP and the UDP meta are both there
    bool runLateMetas(ProbeTestBench<DATA_WIDTH>& tb)
    {
        const char* name = "PROBE L01 late QP, late UDP meta, late data";
        std::cout << "\n" << name << "\n" << std::endl;
        const ProbeTestCase& tc = probeTestCases[0];
        bool ok = true;
        auto fail = [&](const std::string& msg) { std::cerr << "[FAIL " << name << "] " << msg << std::endl; ok = false; };

        for (int late = 0; late < 3; ++late) {
            if (late != 0) tb.sendQp(tc);
            if (late != 1) tb.sendUdp(tc);
            if (late != 2) tb.sendData(tc);
            tb.tick(10);
            const std::string round = "round " + std::to_string(late) + ": ";
            if (late != 2 && tb.rx_route_data_2_rx_rsp_parse_probe.size() != 1) fail(round + "word read without both metas");
            if (!tb.rx_rsp_parse_probe_2_rx_rsp_check.empty()) fail(round + "event written too early");
            if (late == 0) tb.sendQp(tc);
            if (late == 1) tb.sendUdp(tc);
            if (late == 2) tb.sendData(tc);
            tb.tick(2);
            if (tb.rx_rsp_parse_probe_2_rx_rsp_check.size() != 1) fail(round + "event missing");
            else ok &= checkEvent(name, tb.rx_rsp_parse_probe_2_rx_rsp_check.read(), tc);
            if (!tb.inputsConsumed()) fail(round + "inputs not consumed");
            tb.drain();
        }
        return ok;
    }

    // a PETH cut after 8 bytes with a UDP length that says 40: the missing bytes are 0, not the ones of the previous probe
    template <int WIDTH>
    bool runCutPacket(ProbeTestBench<WIDTH>& tb)
    {
        const std::string name = "PROBE C01 cut packet (" + std::to_string(WIDTH) + " bit)";
        std::cout << "\n" << name << "\n" << std::endl;
        ProbeTestCase cut = probeTestCases[0];
        cut.probeId = 0x7777;
        cut.udpLength = PROBE_UDP_LENGTH;
        cut.bytes = 8;
        cut.exp_ts = 0;
        const ProbeTestCase sent[] = {probeTestCases[0], cut, probeTestCases[0]};
        size_t calls = 0;
        for (int i = 0; i < 3; ++i) {
            tb.sendQp(sent[i]);
            tb.sendUdp(sent[i]);
            calls += tb.sendData(sent[i]) + 1;
        }
        tb.tick(calls);
        bool ok = tb.rx_rsp_parse_probe_2_rx_rsp_check.size() == 3 && tb.inputsConsumed();
        if (!ok) std::cerr << "[FAIL " << name << "] probe events " << tb.rx_rsp_parse_probe_2_rx_rsp_check.size() << " != 3 or inputs not consumed" << std::endl;
        for (int i = 0; i < 3 && !tb.rx_rsp_parse_probe_2_rx_rsp_check.empty(); ++i)
            ok &= checkEvent(name + " probe " + std::to_string(i), tb.rx_rsp_parse_probe_2_rx_rsp_check.read(), sent[i]);
        tb.drain();
        return ok;
    }
} // namespace

int runRxRspParseProbeTest()
{
    int failures = 0;

    ProbeTestBench<DATA_WIDTH> tb;
    failures += runOneByOne(tb);
    failures += !runBackToBack(tb);
    failures += !runLateMetas(tb);
    failures += !runCutPacket(tb);

    // the PETH takes two words on a 64-bit bus
    ProbeTestBench<64> tb64;
    failures += runOneByOne(tb64);
    failures += !runBackToBack(tb64);
    failures += !runCutPacket(tb64);

    return failures;
}
