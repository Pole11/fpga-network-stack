# RecoNIC porting layer (to be written)

Not working yet. `reconic_types.hpp` has the formats of RecoNIC and `mrc_reconic.hpp` the ports, the processes and their
connections. The bodies of the processes are missing, and building the layer lists them.

RecoNIC is built on the OpenNIC shell and uses the ERNIC IP as RDMA engine. The MRC engine would take the place of ERNIC,
so the port has to offer the interfaces ERNIC has in RecoNIC.

| RecoNIC | Engine stream | To write |
|---|---|---|
| Send queue in host or device memory, doorbell over AXI4-Lite | `s_axis_sq_meta` | On a doorbell fetch the WQEs over AXI4-MM, split them into packets, write one `workReq` per packet. Keep the WQE index in `user` |
| Completion queue in host or device memory | `m_axis_rx_ack_meta`, `m_axis_rx_imm_meta` | At `lst = 1` write a CQE over AXI4-MM and update the completion counter |
| AXI4-MM payload read | `m_axis_mem_read_cmd`, `s_axis_mem_read_data` | Turn each command into bursts (AR), align the data (R) to the first byte and set `last` |
| AXI4-MM payload write | `m_axis_mem_write_cmd`, `m_axis_mem_write_data` | Turn each command into bursts (AW, W) and wait for the response (B) before the completion of a WRITE with immediate |
| AXI4-Lite registers | `s_axis_qp_interface`, `s_axis_qp_conn_interface`, `m_axis_qp_state` | Register map that writes `qpCmd` and `ifConnReq`, and shows the QPs in ERROR |
| AXI4-Stream with RDMA packets, from the packet classifier and to the MAC | `s_axis_rx_*`, `m_axis_tx_*` | Ethernet, IP, UDP and ICRC around the engine |

To check before starting:

- A WQE has its own `r_key`. The engine has one remote R_Key per QP (`QP_SET_RKEY`), so all the WQEs of a QP must use the same.
- The AXI4-MM ports are command and data streams (`shellAxiCmd`): RTL such as an AXI DataMover has to make the bursts.
- `CQHEAD`, the QP status and the received immediates come out as streams: the AXI4-Lite slave has to store them for the host.
- The packet classifier selects RoCEv2 packets for ERNIC. It must let the MRC opcodes (`0xC0` and above) through.
- The register map and the WQE format of ERNIC are used by the RecoNIC library. Either keep them, or change the library.

Sources: [RecoNIC repository](https://github.com/Xilinx/RecoNIC), [RecoNIC primer](https://arxiv.org/abs/2312.06207).
