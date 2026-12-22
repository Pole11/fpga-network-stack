`timescale 1ns / 1ps

import lynxTypes::*;

// qp_state_flags: after reset no QP is in ERROR; an event sets the bit of its pid to its error field (1 entered ERROR,
// 0 set up again) and leaves the other bits alone; the input is always ready, also with an event every cycle; rd_error is
// the bit of rd_pid one cycle later, as it was before an event in that same cycle (like a BRAM read port).
// First a directed sequence (one QP into ERROR and set up again), then random events and reads against a model
module tb_qp_state_flags;

localparam integer N_CYCLES = 20000;
localparam integer N_QPS    = 2**PID_BITS;

logic aclk = 1'b0;
logic aresetn = 1'b0;
always #2 aclk = ~aclk;

metaIntf #(.STYPE(qp_state_t)) s_qp_state (.aclk(aclk), .aresetn(aresetn));
logic [PID_BITS-1:0] rd_pid = '0;
logic rd_error;

qp_state_flags inst_dut (.aclk(aclk), .aresetn(aresetn), .s_qp_state(s_qp_state), .rd_pid(rd_pid), .rd_error(rd_error));

// the testbench drives these, the interface only through the assigns
logic ev_valid = 1'b0;
qp_state_t ev_data = '0;

assign s_qp_state.valid = ev_valid;
assign s_qp_state.data  = ev_data;

// model: the flags as they were at the last clock edge, and the expected rd_error for the read of the previous cycle
logic model [N_QPS];
logic exp_rd;
logic [PID_BITS-1:0] prev_rd_pid;
logic check_rd = 1'b0;
int events = 0;
int set_err = 0;
int errors = 0;

always @(posedge aclk) begin
    if (!aresetn) begin
        for (int i = 0; i < N_QPS; i++) model[i] = 1'b0;
        check_rd <= 1'b0;
    end
    else begin
        exp_rd   <= model[rd_pid];   // read before this cycle's event, like the DUT
        prev_rd_pid <= rd_pid;
        check_rd <= 1'b1;
        if (ev_valid) begin
            model[ev_data.pid] = ev_data.error;
            events++;
            set_err += ev_data.error;
        end
    end
end

always @(negedge aclk) begin
    if (aresetn) begin
        if (s_qp_state.ready !== 1'b1) begin
            $display("[FAIL] input not ready");
            errors++;
        end
        if (check_rd && rd_error !== exp_rd) begin
            $display("[FAIL] pid %0d: rd_error %0b, expected %0b", prev_rd_pid, rd_error, exp_rd);
            errors++;
        end
    end
end

task automatic event_and_read(input logic valid, input logic [PID_BITS-1:0] pid, input logic err, input logic [PID_BITS-1:0] rpid);
    ev_valid      <= valid;
    ev_data       <= '0;
    ev_data.pid   <= pid;
    ev_data.error <= err;
    rd_pid        <= rpid;
    @(posedge aclk);
endtask

initial begin
    repeat (4) @(posedge aclk);
    aresetn <= 1'b1;
    @(posedge aclk);

    // directed: QP 5 enters ERROR (QP 6 untouched), is read, is set up again, is read
    event_and_read(1'b1, 5, 1'b1, 5);
    event_and_read(1'b0, 0, 1'b0, 5);
    event_and_read(1'b0, 0, 1'b0, 6);
    event_and_read(1'b1, 5, 1'b0, 5);
    event_and_read(1'b0, 0, 1'b0, 5);
    event_and_read(1'b0, 0, 1'b0, 5);

    // random: events in most cycles (some back to back on the same pid), reads of any pid every cycle
    for (int c = 0; c < N_CYCLES; c++) begin
        logic [PID_BITS-1:0] pid;
        pid = ($urandom_range(0, 3) == 0) ? ev_data.pid : PID_BITS'($urandom);
        event_and_read($urandom_range(0, 3) != 0, pid, $urandom, PID_BITS'($urandom));
    end
    event_and_read(1'b0, 0, 1'b0, 0);
    repeat (2) @(posedge aclk);

    $display("events: %0d (%0d into ERROR, %0d set up again)", events, set_err, events - set_err);
    if (errors == 0) $display("PASS: %0d cycles, %0d QPs", N_CYCLES, N_QPS);
    else             $display("FAIL: %0d errors", errors);
    $finish;
end

endmodule
