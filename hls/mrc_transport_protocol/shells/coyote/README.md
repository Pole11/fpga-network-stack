# Coyote porting layer

`mrc_coyote` is the engine with the ports of Coyote. `rocev2.cpp` instantiates it in place of `ib_transport_protocol`.

| File | Content |
|---|---|
| `coyote_types.hpp` | the formats of Coyote: `txMeta`, `ackMeta`, `memCmd`, `qpContext` and the `QP_CMD_*` values |
| `mrc_coyote.hpp` | one process per translated stream, and the wrapper `mrc_coyote` |

The other half of the port is in the Coyote repository: `hw/hdl/network/rdma/roce_stack.sv` connects these streams to the
shell. It reads the fields by their bit position, so the field order in `coyote_types.hpp` must not change.

| Process | Coyote side | Engine side |
|---|---|---|
| `coyote_work_request` | `s_axis_sq_meta` (`txMeta`) | `workReq` |
| `coyote_completion` | `m_axis_rx_ack_meta` (`ackMeta`) | `workCpl` |
| `coyote_mem_read` | `m_axis_mem_read_cmd` (`memCmd`) | `memReadCmd` |
| `coyote_mem_write` | `m_axis_mem_write_cmd` (`memCmd`) | `memWriteCmd` |
| `coyote_qp_command` | `s_axis_qp_interface` (`qpContext`) | `qpCmd` |

All the other ports go straight to the engine and are described in [the engine README](../../README.md#interface-streams).

## Ports

**`s_axis_sq_meta`** (input, `txMeta`)
One WRITE packet to send. Coyote (`dreq_rdma_parser_wr.sv`) splits each message into packets of at most PMTU bytes.

| Field | Meaning |
|---|---|
| `op_code` | 5-bit RC opcode of the packet. `coyote_work_request` adds the MRC class (`0xC0`) |
| `qpn` | local QP |
| `host` | 1: payload in host memory, 0: card memory |
| `lst` | last packet of the work request, copied into its completion |
| `offs` | Coyote offset, passed to the memory read |
| `raddr` | remote address, written in the RETH |
| `laddr` | local source address: `[47:0]` address, `[51:48]` dst, `[53:52]` strm |
| `len` | payload bytes of this packet |
| `imm` | LAST or ONLY with immediate: the ImmDt. FIRST: the length in bytes of the whole message. Not used otherwise |

`host`, `dst`, `strm` and `offs` mean nothing to the engine: `coyote_work_request` packs them in `user` (`coyoteTag`), and
`coyote_completion` and `coyote_mem_read` take them back from there.

**`m_axis_rx_ack_meta`** (output, `ackMeta`)
One completion per `txMeta`, in posted order.

| Field | Meaning |
|---|---|
| `op_code` | `MRC_ACK`, or `MRC_READ_CPL` for a READ, which MRC does not support and always completes in error |
| `qpn`, `host`, `lst` | copied from the work request |
| `dst`, `strm` | from `laddr` of the work request, 0 when `host = 0` |
| `err` | 1: completed in error (failed, or flushed because the QP is in ERROR) |

**`m_axis_mem_write_cmd`** (output, `memCmd`)
One per accepted WRITE packet that has payload.

| Field | Meaning |
|---|---|
| `op_code`, `qpn` | opcode of the packet, local QP |
| `lst` | 1 when the packet completes WRITEs with immediate |
| `addr` | address from the RETH, `[47:0]` |
| `dst`, `strm` | address bits `[51:48]` and `[53:52]` of the RETH |
| `len` | payload bytes of this packet |
| `actv`, `host`, `offs` | always 1, 1 (host memory), 0 |

**`m_axis_mem_read_cmd`** (output, `memCmd`)
One per packet to send, new or retransmitted.

| Field | Meaning |
|---|---|
| `op_code`, `qpn` | opcode of the packet, local QP |
| `lst` | 1 for LAST and ONLY |
| `addr`, `dst`, `strm`, `offs` | from the work request |
| `len` | payload bytes of this packet |
| `actv` | 1 for a first transmission, 0 for a retransmission |
| `host` | always 0 |

**`s_axis_qp_interface`** (input, `qpContext`)
One QP command. `virtual_address` selects the command, the other fields are its arguments.

| `virtual_address` | Name | Command of the engine | Arguments |
|---|---|---|---|
| any other value | | `QP_SETUP` | `remote_psn` = first PSN sent, `local_psn` = first PSN expected, `r_key` = remote R_Key |
| `0xDEADBEEF` | `QP_CMD_SET_RKEY` | `QP_SET_RKEY` | `r_key` |
| `0xFEEDBEEF` | `QP_CMD_SET_REMOTE_PSN` | `QP_SET_REMOTE_PSN` | `remote_psn` |
| `0xCAFEBEEF` | `QP_CMD_POST_RECV` | `QP_POST_RECV` | `r_key` = number of receive WQEs |
| `0xBEEFC0DE` | `QP_CMD_MR_SET_KEY` | `QP_MR_SET_KEY` | `r_key` |
| `0xBEEFF00D` | `QP_CMD_MR_SET_REGION` | `QP_MR_SET_REGION` | base = `{remote_psn, local_psn}`, length = `r_key` |
| `0xBEEF10CA` | `QP_CMD_LMR_SET_REGION` | `QP_LMR_SET_REGION` | base = `{remote_psn, local_psn}`, length = `r_key` |
| `0xBEEF7140` | `QP_CMD_SET_ACK_TIMEOUT` | `QP_SET_ACK_TIMEOUT` | `r_key[4:0]` timeout, `r_key[7:5]` linear retries, `r_key[12:8]` exponential retries |
| `0xBEEFD1A9` | `QP_CMD_SET_DYNAMIC_MPR` | `QP_SET_DYNAMIC_MPR` | `r_key[0]` = 1 only if both peers support it |

`newState` is not used: a full setup always moves the QP to READY_SEND.

`s_axis_qp_interface` and `s_axis_qp_conn_interface` are two ports because `ib_transport_protocol` of Coyote has them separated.
