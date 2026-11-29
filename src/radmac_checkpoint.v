//////////////////////////////////////////////////////////////////////////////////
// RadMAC  |  checkpoint  |  file: radmac_checkpoint.v
// Spec refs : RADMAC-RTL-002 Sec. 3.3, 4, 5.3, 8.2 (P3,P4)
//             RADMAC-ARCH-001 Sec. 4.1 (Eq. 13), Sec. 3.4 (optional parity)
//
// Owns (a) the staged configuration registers OPERAND_A / OPERAND_B / ACC0 and
//      (b) the immutable protected checkpoint snapshot:
//             A_chk[7:0], B_chk[7:0], Acc0_chk[15:0], Res_chk[1:0]   (34 bits)
//
// The snapshot is written ONLY on an accepted START (and only in Protected /
// Fault-Injection mode; Normal mode bypasses it). It is never written by
// rollback, FI, or configuration writes -> immutable during every attempt.
//
// Restore/initialisation mux (explicit priority, RTL-002 Sec. 5.3):
//     start    : working regs <- staged cfg values     (new START)
//     otherwise: working regs <- snapshot values       (rollback)
// The same select drives the expected-residue init:
//     start    : exp_init <- res_ref  (signature just computed from cfg)
//     otherwise: exp_init <- Res_chk  (STORED signature, not recomputed, so a
//                                      corrupted snapshot cannot silently
//                                      "re-agree" with its own recomputation)
//
// Optional build-time checkpoint parity (A6): CHK_PARITY=1 adds one parity bit
// over the 34-bit snapshot. Default 0 (area is to be evaluated by synthesis).
//////////////////////////////////////////////////////////////////////////////////

`default_nettype none

module checkpoint #(
    parameter CHK_PARITY = 0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Configuration writes (accepted strobes from io_protocol)
    input  wire        we_a,
    input  wire        we_b,
    input  wire        we_acc_lo,
    input  wire        we_acc_hi,
    input  wire [7:0]  wdata,

    // Accepted START and mode
    input  wire        start,
    input  wire [1:0]  mode,

    // Reference signature from mod3_ced (computed from the cfg-side operands)
    input  wire [1:0]  res_ref,

    // Staged configuration values (reference-path source at START)
    output wire [7:0]  a_cfg,
    output wire [7:0]  b_cfg,
    output wire [15:0] acc0_cfg,

    // Immutable snapshot
    output wire [7:0]  a_chk,
    output wire [7:0]  b_chk,
    output wire [15:0] acc0_chk,
    output wire [1:0]  res_chk,
    output wire        chk_valid,
    output wire        chk_parity_ok,

    // Initialisation bus (START or rollback source)
    output wire [7:0]  init_a,
    output wire [7:0]  init_b,
    output wire [15:0] init_acc,
    output wire [1:0]  exp_init
);

    reg [7:0]  a_cfg_q, b_cfg_q;
    reg [15:0] acc0_cfg_q;

    reg [7:0]  a_chk_q, b_chk_q;
    reg [15:0] acc0_chk_q;
    reg [1:0]  res_chk_q;
    reg        valid_q;

    // Checkpoint is captured for Protected (01) and Fault-Injection (10) only.
    wire capture = start & (mode != 2'b00);

    always @(posedge clk) begin
        if (!rst_n) begin
            a_cfg_q    <= 8'h00;
            b_cfg_q    <= 8'h00;
            acc0_cfg_q <= 16'h0000;
        end else begin
            if (we_a)      a_cfg_q            <= wdata;
            if (we_b)      b_cfg_q            <= wdata;
            if (we_acc_lo) acc0_cfg_q[7:0]    <= wdata;
            if (we_acc_hi) acc0_cfg_q[15:8]   <= wdata;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            a_chk_q    <= 8'h00;
            b_chk_q    <= 8'h00;
            acc0_chk_q <= 16'h0000;
            res_chk_q  <= 2'b00;
            valid_q    <= 1'b0;
        end else if (capture) begin
            a_chk_q    <= a_cfg_q;
            b_chk_q    <= b_cfg_q;
            acc0_chk_q <= acc0_cfg_q;
            res_chk_q  <= res_ref;
            valid_q    <= 1'b1;
        end
    end

    ////////////////////////////////////////////////////////////
    // optional parity over the 34-bit snapshot
    ////////////////////////////////////////////////////////////
    generate
        if (CHK_PARITY != 0) begin : g_parity
            reg par_q;
            always @(posedge clk) begin
                if (!rst_n)
                    par_q <= 1'b0;
                else if (capture)
                    par_q <= ^{a_cfg_q, b_cfg_q, acc0_cfg_q, res_ref};
            end
            assign chk_parity_ok = ~((^{a_chk_q, b_chk_q, acc0_chk_q, res_chk_q}) ^ par_q);
        end else begin : g_no_parity
            assign chk_parity_ok = 1'b1;
        end
    endgenerate

    ////////////////////////////////////////////////////////////
    // outputs
    ////////////////////////////////////////////////////////////
    assign a_cfg    = a_cfg_q;
    assign b_cfg    = b_cfg_q;
    assign acc0_cfg = acc0_cfg_q;

    assign a_chk     = a_chk_q;
    assign b_chk     = b_chk_q;
    assign acc0_chk  = acc0_chk_q;
    assign res_chk   = res_chk_q;
    assign chk_valid = valid_q;

    assign init_a   = start ? a_cfg_q    : a_chk_q;
    assign init_b   = start ? b_cfg_q    : b_chk_q;
    assign init_acc = start ? acc0_cfg_q : acc0_chk_q;
    assign exp_init = start ? res_ref    : res_chk_q;

endmodule

`default_nettype wire