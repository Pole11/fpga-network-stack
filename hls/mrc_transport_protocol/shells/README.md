# Porting layers

The engine knows no shell. A porting layer sits between the engine and one shell (Coyote, RecoNIC, Corundum, ...) and
translates the formats of that shell to and from the types of `mrc_interface.hpp`. Each shell has its own folder here.

![Porting layers](../imgs/shells.png)

| Folder | Shell | Status |
|---|---|---|
| [`coyote/`](coyote/README.md) | Coyote | **working**, used by `rocev2.cpp` |
| [`reconic/`](reconic/README.md) | RecoNIC | wired, 7 processes to write |
| [`corundum/`](corundum/README.md) | Corundum and Taxi | wired, 7 processes to write |
| [`opennic/`](opennic/README.md) | OpenNIC shell | uses the RecoNIC layer, needs access to host memory in the shell |

In a wired layer the ports, the types of the shell and all the connections are there, and only the bodies of the processes are
missing. Each missing body is an `MRC_SHELL_TODO`, which says what to write. Building the layer stops with one error per
missing process, so it cannot be used by mistake and the compiler lists what is left.

## The roles

Every layer has the same roles, defined in `shell_port.hpp`, and a process is called `<shell>_<role>`.

| Role | Direction | Engine type | Coyote | RecoNIC | Corundum |
|---|---|---|---|---|---|
| `work_request` | shell to engine | `workReq` | `txMeta` | `reconicWqe` in memory, doorbell | queue in host memory, ctrl DMA |
| `qp_command` | shell to engine | `qpCmd` | `qpContext` | registers | registers |
| `qp_connection` | shell to engine | `ifConnReq` | straight | registers | registers |
| `completion` | engine to shell | `workCpl` | `ackMeta` | `reconicCqe` in memory, `CQHEAD` | queue in host memory, ctrl DMA |
| `immediate` | engine to shell | `immMeta` | straight | after the write response | after the DMA status |
| `qp_event` | engine to shell | `qpStateEvent` | straight | status register | status register |
| `mem_read` | engine to shell | `memReadCmd` | `memCmd` | `shellAxiCmd` | `corundumDmaReadDesc`, then `corundumRamDesc` |
| `mem_write` | engine to shell | `memWriteCmd` | `memCmd` | `shellAxiCmd` | `corundumRamDesc`, then `corundumDmaWriteDesc` |

"Straight" means that the shell uses the type of the engine and there is no process. The payload is always straight. In RecoNIC
and Corundum one process, `<shell>_registers`, has both `qp_command` and `qp_connection`.

## What a porting layer must do

The engine streams are described in [the engine README](../README.md#interface-streams).

| Engine stream | What the porting layer must do |
|---|---|
| `s_axis_sq_meta` | Take the work requests of the shell, split each message into packets of at most `PMTU` bytes and write one `workReq` per packet. In Coyote the split is done by the shell |
| `m_axis_rx_ack_meta` | Turn each `workCpl` into a completion of the shell. There is one per packet: the message is complete at the one with `lst = 1` |
| `m_axis_rx_imm_meta` | Tell the host that a WRITE with immediate arrived, after its data is in memory |
| `m_axis_qp_state` | Tell the host that a QP went to ERROR |
| `m_axis_mem_read_cmd`, `s_axis_mem_read_data` | Read the payload and give it back in the order of the commands. A retransmission reads the same address again, so the buffer must keep its data until the completion |
| `m_axis_mem_write_cmd`, `m_axis_mem_write_data` | Write the payload to memory |
| `s_axis_qp_interface`, `s_axis_qp_conn_interface` | Turn the QP configuration of the host into `qpCmd` and `ifConnReq` |
| `s_axis_rx_*`, `m_axis_tx_*` | Connect the network. The engine starts at the BTH: Ethernet, IP, UDP and the ICRC are outside. `../ipv4`, `../udp` and `../crc` can be used as `rocev2.cpp` does |

Anything the shell needs back with a completion or a memory read (a tag, a destination, a WQE index) goes in the 16-bit
`user` field of `workReq`. The engine copies it and never looks at it.

## How to add a port

1. Put the types of the shell in `shells/<shell>/<shell>_types.hpp`.
2. In `shells/<shell>/mrc_<shell>.hpp` write one process per role that needs a translation, and a wrapper `mrc_<shell>` that
   connects them to `mrc_transport_protocol`. `coyote/mrc_coyote.hpp` is the example to follow. Where the wrapper is there
   already, replace each `MRC_SHELL_TODO` with the code.
3. Add a test in `testbench/src/unit/shells/<shell>/`. `dut_shell_wiring.cpp` checks the wiring until then.
4. Do not change the engine. If a port needs something the engine does not give, add it to `mrc_interface.hpp` in a form
   that makes sense for every shell.
