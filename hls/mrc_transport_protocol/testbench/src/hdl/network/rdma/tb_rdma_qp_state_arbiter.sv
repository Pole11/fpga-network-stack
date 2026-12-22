`timescale 1ns / 1ps

import lynxTypes::*;

// rdma_qp_state_arbiter: the input is always ready (the RoCE stack must never wait on QP state events), every event
// appears unchanged, in the same cycle, on the output of its vfid and on no other output; an event whose vfid has no
// vFPGA (vfid >= N_REGIONS) appears on no output
module tb_rdma_qp_state_arbiter;

localparam integer N_EVENTS = 3000;

logic aclk = 1'b0;
logic aresetn = 1'b0;
always #2 aclk = ~aclk;

metaIntf #(.STYPE(qp_state_t)) s_meta (.aclk(aclk), .aresetn(aresetn));
metaIntf #(.STYPE(qp_state_t)) m_meta [N_REGIONS] (.aclk(aclk), .aresetn(aresetn));

rdma_qp_state_arbiter inst_dut (.s_meta(s_meta), .m_meta(m_meta));

// the testbench drives these, the interfaces only through the assigns
logic src_valid = 1'b0;
qp_state_t src_data = '0;

assign s_meta.valid = src_valid;
assign s_meta.data  = src_data;

logic [N_REGIONS-1:0] out_valid;
qp_state_t out_data [N_REGIONS];

for (genvar i = 0; i < N_REGIONS; i++) begin
    assign m_meta[i].ready = 1'b1;
    assign out_valid[i] = m_meta[i].valid;
    assign out_data[i]  = m_meta[i].data;
end

int sent = 0;
int dropped = 0;
int received [N_REGIONS];
int errors = 0;

// source: an event in about half of the cycles, vfid N_REGIONS and all ones have no vFPGA
always @(posedge aclk) begin
    if (aresetn) begin
        if (sent < N_EVENTS && $urandom_range(0, 1) == 0) begin
            qp_state_t ev;
            int r;
            r = $urandom_range(0, N_REGIONS + 1);
            ev       = '0;
            ev.vfid  = (r == N_REGIONS + 1) ? '1 : r;
            ev.pid   = $urandom;
            ev.error = $urandom;
            src_valid <= 1'b1;
            src_data  <= ev;
            sent++;
        end
        else begin
            src_valid <= 1'b0;
        end
    end
end

// checker: compares the outputs with the input in the same cycle
always @(negedge aclk) begin
    if (aresetn) begin
        if (s_meta.ready !== 1'b1) begin
            $display("[FAIL] input not ready");
            errors++;
        end
        for (int i = 0; i < N_REGIONS; i++) begin
            logic exp;
            exp = src_valid && (src_data.vfid == i);
            if (out_valid[i] !== exp) begin
                $display("[FAIL] vFPGA %0d: valid %0b, expected %0b (vfid %0d)", i, out_valid[i], exp, src_data.vfid);
                errors++;
            end
            if (exp && out_data[i] !== src_data) begin
                $display("[FAIL] vFPGA %0d: got pid %0d error %0b, expected pid %0d error %0b", i,
                         out_data[i].pid, out_data[i].error, src_data.pid, src_data.error);
                errors++;
            end
            if (exp) received[i]++;
        end
        if (src_valid && src_data.vfid >= N_REGIONS) dropped++;
    end
end

initial begin
    repeat (4) @(posedge aclk);
    aresetn <= 1'b1;
    wait (sent == N_EVENTS);
    repeat (4) @(posedge aclk);

    for (int i = 0; i < N_REGIONS; i++) $display("vFPGA %0d: %0d events", i, received[i]);
    $display("without vFPGA (dropped): %0d", dropped);
    if (errors == 0) $display("PASS: %0d QP state events, %0d vFPGAs", sent, N_REGIONS);
    else             $display("FAIL: %0d errors", errors);
    $finish;
end

endmodule
