# MRC transport engine

The RDMA transport of the RoCE stack when it is built with `ROCE_TRANSPORT=mrc`.
It implements RDMA WRITE over MRC (OCP MRC 1.0): received WRITEs are written to memory and
acknowledged, WRITEs posted by the host are sent and retransmitted until they are acknowledged.

The engine sits between the UDP layer and a porting layer, and does not know which shell (Coyote, RecoNIC, Corundum, ...)
it runs in. Everything that belongs to one shell is in its own folder in [`shells/`](shells/README.md). Coyote is the only
one that works today. RecoNIC, Corundum / Taxi and OpenNIC have the ports and the wiring, their processes are to be written.

![Porting layers](imgs/shells.png)

`rocev2.cpp` instantiates `mrc_coyote`, the engine inside the Coyote porting layer, in place of `ib_transport_protocol`,
with the same ports plus `m_axis_rx_imm_meta` and `m_axis_qp_state`.

## Folder layout

```
mrc_transport_protocol.hpp   declaration of the engine, includes the four headers below
mrc_transport_protocol.cpp   the engine: every internal stream and every process
mrc_config.hpp               constants and limits (MPR, header sizes, retries, DSCP values)
mrc_headers.hpp / .cpp       wire headers: BTH, RETH, AETH, METH, TSETH, SACK, NACK, PROBE, EP
mrc_interface.hpp            types of the engine ports, the same for every shell
mrc_types.hpp                types of the internal streams

ctrl/                        qp_ctrl: QP commands of the host
state/                       per QP tables: state, conn, msn, mr, imm
rx/                          rx_parse_bth, rx_route_data, rx_route_meta: common RX entry
rx/rsp/                      responder: WRITEs and PROBEs received from the peer
rx/req/                      requestor: ACK, SACK, NACK received for the WRITEs this node sent, and EP packets
tx/                          everything that builds and sends packets
reliability/                 Local ACK timer and retransmitter
shells/                      porting layers, one folder per shell
shells/shell_port.hpp        the roles every porting layer has, and the types they share
shells/coyote/               Coyote: its formats, translated to and from the types of mrc_interface.hpp
shells/reconic/              RecoNIC: wired, processes to write
shells/corundum/             Corundum and Taxi: wired, processes to write
shells/opennic/              OpenNIC: the RecoNIC layer, needs access to host memory in the shell
testbench/                   C simulation tests
```

One process per file, and the file has the name of the process.
Every internal stream is named `<producer>_2_<consumer>` with the exact names of the two processes, for example
`rx_rsp_check_2_state_table`. A `_<content>` suffix is added only when two streams join the same pair of processes
(`rx_rsp_check_2_tx_sched_sack`, `rx_rsp_check_2_tx_sched_nack`). Each process names its stream ports like the stream
connected to them, so a name is the same in `mrc_transport_protocol.cpp`, in the process and in its unit test.
Ports to the outside keep their `s_axis_` / `m_axis_` names.
Instances that have no process name of their own:

| Name | What it is |
|---|---|
| `rx_shift_bth` | `rshiftWordByOffset` that removes the BTH |
| `rx_shift_reth`, `rx_shift_reth_imm` | `rshiftWordByOffset` that remove the RETH, or the RETH and ImmDt |
| `rx_ack_merge` | `stream_merger` of the ACKs from `rx_rsp_fsm` and `rx_rsp_check` |
| `tx_shift_aeth`, `tx_shift_reth`, `tx_shift_reth_imm`, `tx_shift_bth` | `lshiftWordByOctet` that make room for the AETH, the WRITE headers (METH, TSETH, RETH), the WRITE with immediate headers (METH, TSETH, RETH, ImmDt) and the BTH |
| `mr_table`, `lmr_table` | `mr_table<INSTID, 0>` (remote regions, for `rx_rsp_parse_reth`) and `mr_table<INSTID, 1>` (local buffers, for `tx_req_wqe`). The ports of `mr_table` itself are `requester_2_mr_table`, `mr_table_2_requester` and `qp_ctrl_2_mr_table` |

## Where to look

| Question | File |
|---|---|
| Which WRITEs are accepted, PSN window, when an ACK, SACK or NACK is sent | `rx/rsp/rx_rsp_check.hpp` |
| Memory write commands, MSN, WriteIMM completions | `rx/rsp/rx_rsp_fsm.hpp` |
| METH, TSETH, RETH and ImmDt parsing, memory region check | `rx/rsp/rx_rsp_parse_meth.hpp`, `rx/rsp/rx_rsp_parse_reth.hpp` |
| Which path a received packet takes | `rx/rx_parse_bth.hpp` |
| PROBE parsing | `rx/rsp/rx_rsp_parse_probe.hpp` |
| ACK, SACK, NACK and EP parsing | `rx/req/rx_req_parse.hpp`, `rx/req/rx_req_dispatch.hpp` |
| ACK, SACK, NACK handling at the sender, retries, QP to ERROR, SACK loss detection, max_psn_range | `rx/req/rx_req_fsm.hpp` |
| Completions to the host | `rx/req/rx_req_out.hpp` |
| Which packet is sent next (priority) | `tx/tx_sched.hpp` |
| How a header is built | `tx/tx_hdr_bth.hpp`, `tx/tx_hdr_ext.hpp` |
| MPR window: new work requests held past unack_psn + max_psn_range | `tx/tx_req_gate.hpp` |
| Work requests from the host, local buffer check | `tx/tx_req_wqe.hpp` |
| QP commands from the host | `ctrl/qp_ctrl.hpp` |
| Formats of Coyote (`txMeta`, `ackMeta`, `memCmd`, `qpContext`) and how they are translated | `shells/coyote/` |
| How to port the engine to another shell | `shells/README.md` |
| Retransmission and timeouts (Local ACK Timeout, Table 7-1) | `reliability/` |
| IP TOS, DSCP values, limits | `mrc_config.hpp` |

## Data flow

RX: every packet goes through `rx_parse_bth`, which picks its path from the opcode: WRITEs and PROBEs go to
the responder, ACK, SACK, NACK and EP packets to the requestor. `rx_route_data` and `rx_route_meta` follow that choice.

```
s_axis_rx_data -> rx_parse_bth -> remove BTH -> rx_route_data
  WRITE:   rx_rsp_parse_meth -> rx_rsp_parse_reth -> rx_rsp_drop -> rx_rsp_payload_split
           -> remove RETH -> rx_rsp_payload_merge -> m_axis_mem_write_data
           rx_rsp_check decides (accept, drop, ACK, SACK, NACK), rx_rsp_fsm issues m_axis_mem_write_cmd
  PROBE:   rx_rsp_parse_probe -> rx_rsp_check, which answers with a SACK
  ACK, SACK, NACK, EP: rx_req_parse -> rx_req_dispatch -> rx_req_fsm -> rx_req_out -> m_axis_rx_ack_meta
           (EP packets stop at rx_req_dispatch)
```

TX: one packet per cycle is picked by `tx_sched`, its headers are built and joined with the payload.
Every WRITE packet carries `METH, TSETH, RETH` (and `ImmDt` for LAST and ONLY with immediate), Table 6-2:
the RETH VA is the `raddr` of the packet, the DMA length is the one of the whole work request, METH MSN counts the
messages of the QP and METH RQMSN the WRITEs with immediate (both start from 1 at each full setup, kept in `tx_req_wqe`).
`MRC_TX_TSETH` in `mrc_config.hpp` turns the TSETH off. A retransmission has the same headers, with BTH.rtx set.

```
s_axis_sq_meta -> tx_req_gate -> tx_req_wqe -> tx_req_mem_read -> m_axis_mem_read_cmd
s_axis_mem_read_data -> tx_payload_split -> make room for the header

ACK, NACK, SACK (from rx_rsp_check, rx_rsp_fsm) and WRITE (from tx_req_wqe)
  -> tx_sched -> tx_hdr_ext -> tx_payload_append -> make room for the BTH -> tx_out_data -> m_axis_tx_data
              -> tx_hdr_bth --------------------------------------------^
              -> conn_table -> tx_out_meta -> m_axis_tx_meta
```

## Requestor reliability

- **Local ACK Timeout** (`reliability/transport_timer.hpp`, 7.4.1, 7.4.2): one timer per QP. The first transmission and
  the first `linear` retries wait `1.024 us * 2^timeout`, exponential retry `i` waits `2^(i+1)` times that (at most
  `1.024 us * 2^24`). Every expiry resends from the oldest unacknowledged PSN (go-back-N). After `linear + exponential`
  expiries without progress the QP goes to ERROR, unless `exponential = 25`. Progress clears the retries, a NACK or SACK
  retransmission of the oldest PSN puts the timer back to the default value and keeps the retries (7.4.4).
  Only the transport ACK of the last packet sent stops the timer. A SACK restarts it, so a lost ACK is recovered by a timeout.
- **SACK loss detection** (`rx/req/rx_req_fsm.hpp`, 6.2.3, 7.4.5): a clear bit of the SACK bitmap is a lost PSN when it
  is outstanding and at least `MRC_SACK_LOSS_THRESH` (16) PSNs below the highest PSN known to be received; a smaller gap is
  taken as reordering. The per-QP `req_rtxmap` of `state_table` (bit i = `unack_psn + i`) records the PSNs already resent
  after a SACK or a NACK, so a packet is resent at most once by SACK loss detection. The lost PSNs of one SACK go to the
  retransmitter as one request (base PSN and 64-bit mask), resent in one walk of the QP's list with BTH.rtx set.
- **MPR window** (`tx/tx_req_gate.hpp`, 7.4.4, 7.5.4): no new packet with PSN `>= unack_psn + max_psn_range` is sent.
  `max_psn_range` is `MRC_MPR` after a full setup. Dynamic MPR (7.5.4) is a per-QP setting, off after a full setup and
  changed with `QP_SET_DYNAMIC_MPR`. Off: the SACKs of the QP carry `mpr = 0` and a received `SACK.mpr` is ignored.
  On: its SACKs carry `MRC_MPR / 128`, and `128 * SACK.mpr` of a SACK that advances `cack_psn` sets the window (0 = keep).
  The gate sits before `tx_req_wqe`, so ACK, SACK and NACK packets are never held behind a full window. It counts packets
  itself (`ceil(len / PMTU)`, at least 1, for every WRITE) and learns from `rx_req_fsm` how many were acknowledged.
  A full setup resets the window, ERROR opens it so that `tx_req_wqe` flushes what was held.

## Block diagrams

The diagrams are drawn from the wiring in `mrc_transport_protocol.cpp`.

How to read them:

- Each white box is one process: its name in bold, under it what it does.
- Each arrow is one stream, from the process that writes it to the process that reads it.
  On top of the arrow is the name of the stream, under it (in red) the type it carries.
- Thick arrows carry packet data (`net_axis`), thin arrows carry meta.
- Colored arrow-shaped boxes are the ports of the engine: blue to the network (crc / udp),
  green to the host and brown to memory, both through the porting layer.
- Dashed boxes are processes of another diagram, in the color of their part, drawn only to show where a stream goes.
- The `rx_shift_*` and `tx_shift_*` boxes are the shifters of the top file: on RX they remove a header,
  on TX they make room for one. `rx_ack_merge` and `lmr_table` are instance names too (see the table above).
- Registers and debug streams are not drawn, they are listed under [Registers and debug](#registers-and-debug).

Overview: what goes between the parts of the engine and its ports. Each arrow stands for all the streams between
two parts, listed in small gray text under what they carry. A dashed arrow goes to or from the tables, with two heads
when it is a lookup (request and response).

![Overview](imgs/overview.png)

RX: common entry, responder (WRITEs and PROBEs received) and requestor (ACK, SACK, NACK for the WRITEs this node sent,
and EP packets).

![RX](imgs/rx.png)

TX and reliability.

![TX](imgs/tx.png)

QP control and per QP tables.

![QP control and tables](imgs/ctrl_tables.png)

`imgs/gen_diagrams.py` reads the streams and process calls of `mrc_transport_protocol.cpp`, writes the `.dot` file next to each
picture and renders it with Graphviz. After a change in the wiring, run `python3 imgs/gen_diagrams.py`.
A process that is added must also be given a group and a description in the tables at the top of the script.

## Interface streams

These are the ports of `mrc_transport_protocol`, with the types of `mrc_interface.hpp`. A porting layer connects them to
its shell. What Coyote sees is described in [`shells/coyote/README.md`](shells/coyote/README.md).

`W` is the data bus width (`DATA_WIDTH`, 512 bits in Coyote). Every stream is an `hls::stream`, so an AXI4-Stream
with `TVALID` and `TREADY` in hardware. Struct fields are packed in declaration order, the first field in the low bits.

### Network

**`s_axis_rx_data`** (input, `net_axis<W>`)
One received packet: the UDP payload, starting with the BTH, without the ICRC (the CRC block before the
engine removes it). `keep` marks the valid bytes, `last` is set on the last word.
Every packet must have its `s_axis_rx_meta`.

**`s_axis_rx_meta`** (input, `ipUdpMeta`)
One per received packet, in the same order as the data.

| Field | Meaning |
|---|---|
| `their_address` | IP address of the sender |
| `their_port` | UDP source port: used as the entropy of the packet |
| `my_port` | UDP destination port |
| `length` | UDP length: 8 bytes of UDP header + headers + payload + 4 bytes of ICRC |
| `tos` | IP TOS byte: DSCP tells a trimmed packet, ECN = CE marks the SACK |

**`m_axis_tx_data`** (output, `net_axis<W>`)
One packet to send: starts with the BTH, without the ICRC (the CRC block after the engine adds it).

**`m_axis_tx_meta`** (output, `ipUdpMeta`)
One per sent packet, in the same order as the data.

| Field | Meaning |
|---|---|
| `their_address` | remote IP of the QP (from `s_axis_qp_conn_interface`) |
| `their_port` | 4791. `rocev2.cpp` replaces it with `local_udp_port` |
| `my_port` | UDP source port: `remote_udp_port` of the QP |
| `length` | UDP payload length: headers + payload + 4 bytes of ICRC |
| `tos` | DSCP and ECN of the packet (`mrcTos()` in `mrc_config.hpp`) |
| `udpLenOverride` | not 0 only for the NACK of a trimmed packet: the UDP length to write in the header |

### Host: work requests and completions

**`s_axis_sq_meta`** (input, `workReq`)
One WRITE packet to send. Messages must already be split into packets of at most `PMTU` bytes.

| Field | Meaning |
|---|---|
| `op_code` | `MRC_RDMA_WRITE_*`: FIRST, MIDDLE, LAST, ONLY, LAST with immediate or ONLY with immediate |
| `qpn` | local QP |
| `lst` | last packet of the message, copied into its completion |
| `laddr` | local address of the payload |
| `raddr` | remote address, written in the RETH |
| `len` | payload bytes of this packet |
| `msgLen` | length in bytes of the whole message, written in the RETH DMA length of every packet of it. Read only on a FIRST |
| `imm` | the ImmDt. Read only on a LAST or ONLY with immediate |
| `user` | 16 bits of the porting layer, copied into the completion and into the memory read commands |

A work request that MRC does not support (READ, SEND, ...) or whose local buffer is outside the region set
with `QP_LMR_SET_REGION` is not sent: the QP goes to ERROR and the request is completed with `err = 1`.
Work requests of a QP in ERROR are completed with `err = 1` without being sent.

**`m_axis_rx_ack_meta`** (output, `workCpl`)
One completion per packet posted on `s_axis_sq_meta`, in posted order, once a transport ACK covers it or it is
completed in error. A SACK advances the oldest unacknowledged PSN but does not complete work requests.

| Field | Meaning |
|---|---|
| `qpn`, `lst`, `user` | copied from the work request |
| `err` | 1: completed in error (failed, or flushed because the QP is in ERROR) |

**`m_axis_rx_imm_meta`** (output, `immMeta`)
One per received WRITE with immediate that is complete, in order (RQMSN) for each QP. It outputs data if `rx_imm_req` contains `imm_inc != 0`.

| Field | Meaning |
|---|---|
| `qpn` | local QP |
| `imm` | the ImmDt of the WRITE |
| `last` | 1 on the last completion released by a packet: deliver it after the memory write with `lst = 1` of that packet |
| `nodata` | 1 if released by a zero-length WRITE: there is no memory write to wait for |

**`m_axis_qp_state`** (output, `qpStateEvent`)
`qpn` and `error`: `error = 1` when the QP enters ERROR, `error = 0` when it is set up again.

### Memory

**`m_axis_mem_write_cmd`** (output, `memWriteCmd`)
One per accepted WRITE packet that has payload.

| Field | Meaning |
|---|---|
| `op_code`, `qpn` | opcode of the packet, local QP |
| `lst` | 1 when the packet completes WRITEs with immediate |
| `addr` | address from the RETH |
| `len` | payload bytes of this packet |

**`m_axis_mem_write_data`** (output, `net_axis<W>`)
The payload of each write command, in the same order, with every header removed. `last` on the last word of each packet.

**`m_axis_mem_read_cmd`** (output, `memReadCmd`)
One per packet to send, new or retransmitted.

| Field | Meaning |
|---|---|
| `op_code`, `qpn` | opcode of the packet, local QP |
| `lst` | 1 for LAST and ONLY |
| `addr`, `len` | the payload of the packet |
| `retrans` | true when the packet is sent again |
| `user` | copied from the work request |

**`s_axis_mem_read_data`** (input, `net_axis<W>`)
The data of each read command, in the same order, `last` on the last word of each command.

### Host: QP configuration

**`s_axis_qp_interface`** (input, `qpCmd`)
One QP command: `type` selects it, `qpn` is the local QP, the other fields are its arguments (only those listed are read).
QP numbers of `MAX_QPS` or more are dropped. It sets how the QP behaves.

| `type` | Arguments | Effect |
|---|---|---|
| `QP_SETUP` | `remote_psn`, `local_psn`, `key` | QP to READY_SEND, `local_psn` = first PSN expected from the peer, `remote_psn` = first PSN sent, `key` = remote R_Key written in the RETH of every WRITE sent. Clears both memory regions |
| `QP_SET_RKEY` | `key` | remote R_Key |
| `QP_SET_REMOTE_PSN` | `remote_psn` | next PSN sent |
| `QP_POST_RECV` | `count` | `count` more receive WQEs (one is used by every WRITE with immediate) |
| `QP_MR_SET_KEY` | `key` | key the peer must put in the RETH |
| `QP_MR_SET_REGION` | `base`, `len` | memory region for received WRITEs |
| `QP_LMR_SET_REGION` | `base`, `len` | local source buffer for sent WRITEs |
| `QP_SET_ACK_TIMEOUT` | `ackTimeout`, `linearRetries`, `expRetries` | Local ACK Timeout (Table 7-1): 1.024 us * 2^`ackTimeout`, linear retries (0-7), exponential retries (0-25, 25 = infinite). `QP_SETUP` sets the defaults of `mrc_config.hpp` (2^10, 3, 9) |
| `QP_SET_DYNAMIC_MPR` | `dynMpr` | Dynamic MPR (7.5.4): true only if both peers support it. Send it after `QP_SETUP` (which turns it off) and before any traffic |

Without a memory region, nothing is checked.

**`s_axis_qp_conn_interface`** (input, `ifConnReq`)
Where the packets of a QP go: `qpn` (local QP), `remote_qpn` (written in BTH.dqp), `remote_ip_address`,
`remote_udp_port` (UDP source port of the packets sent).

### Registers and debug

| Port | Meaning |
|---|---|
| `regInvalidPsnDropCount` | WRITEs dropped because their PSN is outside the window |
| `regRetransCount` | packets retransmitted |
| `regIbvCountRx` | packets received (parsed by `rx_parse_bth`) |
| `regIbvCountTx` | packets sent (by `tx_out_data`) |
| `m_axis_dbg_0` | only with `DBG_IBV`: one per received packet at its last word (`rx_parse_bth`): opcode, PSN, QP |
| `m_axis_dbg_1` | only with `DBG_IBV`: one per WRITE after the checks (`rx_rsp_check`): opcode, `{qp[7:0], psn}`, ePSN, flags |
| `m_axis_dbg_2` | only with `DBG_IBV`: one per WRITE handled by `rx_rsp_fsm`: opcode, PSN, QP |

The flags of `m_axis_dbg_1` are, from bit 7 to bit 0: QP ok, trimmed, new PSN, not duplicate, invalid request,
access error, accepted, out of window.

## Build options

Set in `rocev2_config.hpp` (generated from `../rocev2/rocev2_config.hpp.in`):
`DATA_WIDTH`, `MAX_QPS`, `PMTU`, `RETRANS_EN` (retransmitter and timer, needed for the completions of WRITEs)
and `DBG_IBV` (debug streams).

## Not implemented yet

- Coyote must put the length of the whole work request in `imm` of a WRITE FIRST (`dreq_rdma_parser_wr.sv`), otherwise
  the RETH DMA length of multi-packet WRITEs is wrong and the responder NAKs them as a length error.
- The TSETH tx_timestamp is taken in `tx_hdr_ext` from a cycle counter, not close to the wire, and is not used for RTT yet.
- Probe responses are not matched, no path skipping (entropy, SACK.m), no reliability or EV probes are sent.
- No congestion control (NSCC, section 8): a full MPR window blocks the new work requests of every QP behind it
  (`tx_req_gate` has one queue), per-QP queues belong to the QP scheduler of the congestion control.
- Retransmissions are not held back when a smaller `max_psn_range` puts them outside the window (7.5.4), and a NACKed
  packet that a later SACK shows as received is still resent (7.4.4 SHOULD).
- Dynamic MPR: the software negotiates it, the engine only applies the result. The responder's range is always `MRC_MPR`, it
  never changes at run time, and a SACK with `mpr = 0` on a QP with Dynamic MPR is not reported to software (7.5.4 SHOULD).
- `QP_SET_REMOTE_PSN` does not reset the MPR window of `tx_req_gate`.
- EP requests and responses are only printed.
- The flow label part of the entropy is 0, the SACK and NACK `spdcid` is not checked.
