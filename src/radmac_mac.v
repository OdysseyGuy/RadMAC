//////////////////////////////////////////////////////////////////////////////////
// RadMAC  |  iterative_mac  |  file: radmac_mac.v
// Spec refs : RADMAC-RTL-002 Sec. 4, 5.1, 5.3, 5.4, 8.2 (P1,P2,P3)
//             RADMAC-ARCH-001 Sec. 2.1 (Eq.1), 2.2 (wrap semantics)
//
// 8-iteration unsigned shift-and-add MAC with exact 16-bit modulo-2^16
// semantics:   Acc[i+1] = (Acc[i] + (B[i] ? A<<i : 0)) mod 2^16
//
// State owned here (all "working" state, destroyed by every attempt):
//   mcand  [15:0] shifted multiplicand (A << iteration)
//   mult   [7:0]  multiplier shift register (LSB consumed each iteration)
//   acc_q  [15:0] accumulator / result
//   wrap_q        sticky carry-out ("wrap_seen"), shared with CED reference
//
// Register update priority (explicit, RTL-002 Sec. 5.3):
//   reset > load (new START or rollback) > run (iteration) > hold
//
// Fault-injection hooks (RTL-002 Sec. 5.4) are XORed on the D-input path, i.e.
// the injected value is what the register holds AFTER the selected iteration
// edge ("after-sum" convention). An all-zero inj_* bus means "no event".
//////////////////////////////////////////////////////////////////////////////////

`default_nettype none

module iterative_mac (
    input  wire        clk,
    input  wire        rst_n,

    // Attempt (re)initialisation: new START (from cfg regs) or rollback
    // (from checkpoint). The source mux lives in the checkpoint module.
    input  wire        load,
    input  wire [7:0]  init_a,
    input  wire [7:0]  init_b,
    input  wire [15:0] init_acc,

    // Iteration control from recovery_controller
    input  wire        run,
    input  wire [2:0]  iter_idx,

    // Fault-injection XOR events from fault_injector (D-path, registered)
    input  wire [7:0]  inj_a,       // -> mcand[7:0]
    input  wire [7:0]  inj_b,       // -> mult[7:0]
    input  wire [15:0] inj_acc,     // -> acc_q[15:0]  (after the adder)
    input  wire        inj_wrap,    // -> wrap_q

    // Results
    output wire [15:0] acc,
    output wire        iteration_done,   // high during the last (8th) iteration
    output wire        wrap_seen
);

    reg [15:0] mcand;
    reg [7:0]  mult;
    reg [15:0] acc_q;
    reg        wrap_q;

    // 17-bit sum keeps the carry-out explicit (no accidental truncation).
    wire [16:0] sum = {1'b0, acc_q} + (mult[0] ? {1'b0, mcand} : 17'd0);

    always @(posedge clk) begin
        if (!rst_n) begin
            mcand  <= 16'h0000;
            mult   <= 8'h00;
            acc_q  <= 16'h0000;
            wrap_q <= 1'b0;
        end else if (load) begin
            mcand  <= {8'h00, init_a};
            mult   <= init_b;
            acc_q  <= init_acc;
            wrap_q <= 1'b0;
        end else if (run) begin
            acc_q  <= sum[15:0] ^ inj_acc;
            mcand  <= {mcand[14:0], 1'b0} ^ {8'h00, inj_a};
            mult   <= {1'b0, mult[7:1]} ^ inj_b;
            wrap_q <= (wrap_q | sum[16]) ^ inj_wrap;
        end
    end

    assign acc            = acc_q;
    assign wrap_seen      = wrap_q;
    assign iteration_done = run & (iter_idx == 3'd7);

endmodule

`default_nettype wire