# Corundum and Taxi porting layer (to be written)

Not working yet. `corundum_types.hpp` has the DMA descriptors of Corundum and `mrc_corundum.hpp` the ports, the processes and
their connections. The bodies of the processes are missing, and building the layer lists them.

Taxi is the new home of Corundum, by the same author. Both have the same kind of DMA (descriptors, plus a segmented RAM
on the card), so one folder is used for the two. Only the names and the wiring differ.

In Corundum the engine would go in the application block (`mqnic_app_block`):

| Corundum `mqnic_app_block` | Engine stream | To write |
|---|---|---|
| `s_axis_direct_rx`, `m_axis_direct_tx` or `s_axis_sync_rx`, `m_axis_sync_tx` | `s_axis_rx_*`, `m_axis_tx_*` | Take the RDMA packets out of the RX stream and pass the others on, merge the TX packets of the engine with those of the NIC. Ethernet, IP, UDP and ICRC around the engine |
| `m_axis_data_dma_read_desc`, `s_axis_data_dma_read_desc_status`, `data_dma_ram` | `m_axis_mem_read_cmd`, `s_axis_mem_read_data` | Copy from host memory to the RAM, then from the RAM to an AXI4-Stream, in the order of the commands |
| `m_axis_data_dma_write_desc`, `s_axis_data_dma_write_desc_status`, `data_dma_ram` | `m_axis_mem_write_cmd`, `m_axis_mem_write_data` | Copy the stream to the RAM, then from the RAM to host memory |
| `m_axis_ctrl_dma_read_desc`, `m_axis_ctrl_dma_write_desc`, `ctrl_dma_ram` | `s_axis_sq_meta`, `m_axis_rx_ack_meta`, `m_axis_rx_imm_meta` | Fetch work requests from a queue in host memory, split them into packets, write completions back |
| `s_axil_app_ctrl` | `s_axis_qp_interface`, `s_axis_qp_conn_interface`, `m_axis_qp_state` | Register map for doorbells, QP setup and QPs in ERROR |

In Taxi the same parts are SystemVerilog interfaces:

| Taxi | Same as |
|---|---|
| `taxi_dma_desc_if` | the `*_dma_*_desc` ports and their status |
| `taxi_dma_ram_if` | `data_dma_ram`, `ctrl_dma_ram` |
| `taxi_dma_client_axis_source`, `taxi_dma_client_axis_sink` | the modules that move data between the RAM and an AXI4-Stream (`dma_client_axis_source` and `dma_client_axis_sink` in Corundum) |
| `taxi_axis_if` | the AXI4-Stream ports |

To check before starting:

- Corundum has no RDMA queues: the format of work requests and completions in host memory is to be defined with the driver.
- The descriptor widths are the defaults of `mqnic_app_block`. The length has 16 bits, enough for one packet.
- The DMA copies between host memory and a RAM on the card, so every payload needs buffer space there until it is used.
- The DMA works on addresses the driver has mapped. The application driver must register the memory of the user.
- The data width depends on the board and on the link speed. The engine takes it from `DATA_WIDTH`.
- Taxi is under active development: check the interfaces again. Check also its licence (CERN-OHL-S 2.0 or commercial).

Sources: [Corundum application block](https://docs.corundum.io/en/latest/modules/mqnic_app_block.html),
[Corundum repository](https://github.com/corundum/corundum), [Taxi repository](https://github.com/fpganinja/taxi).
