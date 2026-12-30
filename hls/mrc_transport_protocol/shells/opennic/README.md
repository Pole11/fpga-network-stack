# OpenNIC porting layer (to be written)

Not working yet. `mrc_opennic.hpp` has the ports of the RecoNIC layer and uses its processes, because RecoNIC is OpenNIC with
RDMA queues and access to host memory added. OpenNIC itself needs that access, in RTL, before the layer can work.

The OpenNIC shell gives two user boxes, one at 250 MHz and one at 322 MHz, with AXI4-Stream packets and AXI4-Lite registers.
The engine would go in the 250 MHz box.

| OpenNIC shell, 250 MHz box | Engine stream | To write |
|---|---|---|
| AXI4-Stream from and to the packet adapter (CMAC side) | `s_axis_rx_*`, `m_axis_tx_*` | Take the RDMA packets out of the RX stream and pass the others to the QDMA, merge the TX packets. Ethernet, IP, UDP and ICRC around the engine |
| AXI4-Lite registers | `s_axis_qp_interface`, `s_axis_qp_conn_interface`, `m_axis_qp_state` | Register map for doorbells, QP setup and QPs in ERROR |
| nothing | `m_axis_mem_*`, `s_axis_mem_read_data` | Access to host memory. The box only gets packet streams from the QDMA, so the shell has to be extended, for example with the QDMA slave bridge as RecoNIC does |
| nothing | `s_axis_sq_meta`, `m_axis_rx_ack_meta`, `m_axis_rx_imm_meta` | Work and completion queues, on top of that memory access |

RecoNIC is OpenNIC with this memory access already added, so the [RecoNIC port](../reconic/README.md) is the easier of the two.

Source: [OpenNIC shell repository](https://github.com/Xilinx/open-nic-shell).
