#pragma once

#include "../mrc_transport_protocol.hpp"

// What every porting layer uses. README.md in this folder has the contract: the processes a layer has, with their types.
// Process names are <shell>_<role>, and the role is the same in every shell:
//
//   shell -> engine   work_request   -> workReq       a WRITE packet to send
//                     qp_command     -> qpCmd         QP setup, keys, memory regions, receives
//                     qp_connection  -> ifConnReq     where the packets of a QP go
//   engine -> shell   completion     <- workCpl       a packet was acknowledged, or failed
//                     immediate      <- immMeta       a WRITE with immediate arrived
//                     qp_event       <- qpStateEvent  a QP entered ERROR, or was set up again
//                     mem_read       <- memReadCmd    fetch the payload of a packet to send
//                     mem_write      <- memWriteCmd   store the payload of a received packet
//
// A role with no process is connected straight to the engine, with a comment in the wrapper that says so.
// The payload streams (net_axis<WIDTH>) are always connected straight.

// MRC_SHELL_TODO("...") is the body of a process that is not written yet. The layer can be read and included, but building
// it stops with one error per missing process. MRC_SHELL_ALLOW_TODO lifts the stop: only to check the wiring of a layer
template <int INSTID>
struct shellPortTodo
{
#ifdef MRC_SHELL_ALLOW_TODO
	static const bool written = true;
#else
	static const bool written = false;
#endif
};
#define MRC_SHELL_TODO(what) static_assert(shellPortTodo<INSTID>::written, "porting layer process to write: " what)

// One write of the host to an AXI4-Lite register. The AXI4-Lite slave is RTL in the shell and gives one of these per write
struct shellRegWrite
{
	ap_uint<32> addr;
	ap_uint<32> data;
	shellRegWrite() {}
	shellRegWrite(ap_uint<32> addr, ap_uint<32> data) : addr(addr), data(data) {}
};

// One transfer on an AXI4-MM port. The bursts are made outside the layer (for example by an AXI DataMover), which gives
// or takes the data as a stream aligned to its first byte
struct shellAxiCmd
{
	ap_uint<64> addr;
	ap_uint<32> len; // bytes
	shellAxiCmd() {}
	shellAxiCmd(ap_uint<64> addr, ap_uint<32> len) : addr(addr), len(len) {}
};

// End of a write transfer, after the AXI4-MM response (B), in the order of the commands
struct shellAxiStatus
{
	ap_uint<1> err;
	shellAxiStatus() {}
	shellAxiStatus(ap_uint<1> err) : err(err) {}
};
