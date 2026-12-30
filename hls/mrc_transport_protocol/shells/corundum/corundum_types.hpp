#pragma once

#include "../shell_port.hpp"

// Formats of the DMA of Corundum. Taken from mqnic_app_block.v and dma_client_axis_source.v (commit 1ca0151), with the default
// widths of mqnic_app_block. Taxi has the same descriptors in taxi_dma_desc_if

// m_axis_{ctrl,data}_dma_read_desc: copy from host memory to the RAM on the card
struct corundumDmaReadDesc
{
	ap_uint<64> dma_addr; // address given by the driver (DMA mapped)
	ap_uint<4>  ram_sel;
	ap_uint<16> ram_addr;
	ap_uint<16> len;
	ap_uint<16> tag;
	corundumDmaReadDesc() {}
};

// m_axis_{ctrl,data}_dma_write_desc: copy from the RAM on the card to host memory
struct corundumDmaWriteDesc
{
	ap_uint<64> dma_addr;
	ap_uint<4>  ram_sel;
	ap_uint<16> ram_addr;
	ap_uint<32> imm;      // written instead of the RAM data when imm_en = 1 (DMA_IMM_ENABLE)
	ap_uint<1>  imm_en;
	ap_uint<16> len;
	ap_uint<16> tag;
	corundumDmaWriteDesc() {}
};

// s_axis_*_desc_status: a descriptor is done
struct corundumDmaStatus
{
	ap_uint<16> tag;   // from the descriptor. The order can differ from that of the descriptors
	ap_uint<4>  error; // 0: no error
	corundumDmaStatus() {}
};

// dma_client_axis_source and dma_client_axis_sink: move data between the RAM and an AXI4-Stream
struct corundumRamDesc
{
	ap_uint<16> ram_addr;
	ap_uint<16> len;
	ap_uint<16> tag;
	corundumRamDesc() {}
};

// Corundum has no RDMA queues: the format of the work requests and completions in host memory is to be defined with the driver
