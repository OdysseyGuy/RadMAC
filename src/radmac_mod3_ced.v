//////////////////////////////////////////////////////////////////////////////////
// RadMAC  |  mod3_ced  |  file: radmac_mod3_ced.v
// Spec refs : RADMAC-RTL-002 Sec. 4, 5.2, 8.2 (P4,P5,P6)
//             RADMAC-ARCH-001 Sec. 3 (Eq. 8-12), Sec. 2.2 (Eq. 4)
//
// Modulo-3 concurrent error detection.
//
//  * Reference path  : res_ref = (rAcc0 + rA*rB) mod 3, computed ONLY from the
//                      operands being captured/held in the checkpoint path.
//                      It never reads a working (destructively shifted) reg.
//  * Expected reg    : r_exp_q (2b) is the per-attempt working copy of the
//                      stored signature (reloaded on START and on rollback).
//  * Checker         : R_expected = (r_exp - wrap_seen) mod 3
//                      R_actual   = (final 16-bit result) mod 3
//                      CED_MISMATCH = (R_actual != R_expected) | INVALID
//                      Residue encoding 00=0, 01=1, 10=2, 11=INVALID -> mismatch.
//
// Residues use the alternating-bit-weight identity (2^i mod 3 = +1/-1):
//   X mod 3 = (sum of even bits - sum of odd bits) mod 3
// with balanced popcount trees and explicit 0/1/2 lookup tables. No '%', '/'
// or '*' operators are used.
//////////////////////////////////////////////////////////////////////////////////

`default_nettype none

module mod3_ced (
    input  wire        clk,
    input  wire        rst_n,

    //////////////////////////////////////////////////////////////////////
    // Reference path (operands at capture, from checkpoint cfg side)
    //////////////////////////////////////////////////////////////////////
    input  wire [7:0]  ref_a,
    input  wire [7:0]  ref_b,
    input  wire [15:0] ref_acc0,
    output wire [1:0]  res_ref,        // pre-wrap signature -> checkpoint

    //////////////////////////////////////////////////////////////////////
    // Expected-residue working register
    //////////////////////////////////////////////////////////////////////
    input  wire        exp_load,       // START or rollback
    input  wire [1:0]  exp_init,       // START: res_ref, rollback: stored Res_chk
    input  wire [1:0]  fi_exp_d,       // FI XOR on r_exp_q D-path (iterations)

    //////////////////////////////////////////////////////////////////////
    // Final validation (CHECK phase)
    //////////////////////////////////////////////////////////////////////
    input  wire [15:0] result,         // final accumulator
    input  wire        wrap_seen,      // sticky carry-out from iterative_mac
    input  wire        fi_wrap_c,      // FI XOR on wrap bit, CHECK phase
    input  wire [1:0]  fi_exp_c,       // FI XOR on expected residue, CHECK phase
    input  wire [1:0]  fi_act_c,       // FI XOR on actual residue,   CHECK phase

    output wire [1:0]  r_expected,
    output wire [1:0]  r_actual,
    output wire        invalid_residue,
    output wire        ced_mismatch
);

    //////////////////////////////////////////////////////////////////////
    // Residue helper functions (explicitly sized, table based)
    //////////////////////////////////////////////////////////////////////
    // Balanced popcount of 8 bits: 0..8 -> 4 bits.
    function [3:0] pop8;
        input [7:0] v;
        reg [2:0] p0, p1, p2, p3;
        reg [2:0] q0, q1;
        begin
            p0   = {2'b00, v[0]} + {2'b00, v[1]};
            p1   = {2'b00, v[2]} + {2'b00, v[3]};
            p2   = {2'b00, v[4]} + {2'b00, v[5]};
            p3   = {2'b00, v[6]} + {2'b00, v[7]};
            q0   = p0 + p1;
            q1   = p2 + p3;
            pop8 = {1'b0, q0} + {1'b0, q1};
        end
    endfunction

    // count (0..8) mod 3
    function [1:0] cnt_mod3;
        input [3:0] c;
        begin
            case (c)
                4'd0, 4'd3, 4'd6: cnt_mod3 = 2'd0;
                4'd1, 4'd4, 4'd7: cnt_mod3 = 2'd1;
                4'd2, 4'd5, 4'd8: cnt_mod3 = 2'd2;
                default:          cnt_mod3 = 2'd0;
            endcase
        end
    endfunction

    // (a - b) mod 3 for a,b in {0,1,2}
    function [1:0] sub_mod3;
        input [1:0] a;
        input [1:0] b;
        begin
            case ({a, b})
                4'b0000: sub_mod3 = 2'd0;
                4'b0001: sub_mod3 = 2'd2;
                4'b0010: sub_mod3 = 2'd1;
                4'b0100: sub_mod3 = 2'd1;
                4'b0101: sub_mod3 = 2'd0;
                4'b0110: sub_mod3 = 2'd2;
                4'b1000: sub_mod3 = 2'd2;
                4'b1001: sub_mod3 = 2'd1;
                4'b1010: sub_mod3 = 2'd0;
                default: sub_mod3 = 2'd0;
            endcase
        end
    endfunction

    // (a + b) mod 3
    function [1:0] add_mod3;
        input [1:0] a;
        input [1:0] b;
        begin
            case ({a, b})
                4'b0000: add_mod3 = 2'd0;
                4'b0001: add_mod3 = 2'd1;
                4'b0010: add_mod3 = 2'd2;
                4'b0100: add_mod3 = 2'd1;
                4'b0101: add_mod3 = 2'd2;
                4'b0110: add_mod3 = 2'd0;
                4'b1000: add_mod3 = 2'd2;
                4'b1001: add_mod3 = 2'd0;
                4'b1010: add_mod3 = 2'd1;
                default: add_mod3 = 2'd0;
            endcase
        end
    endfunction

    // (a * b) mod 3  (Arch doc Sec. 3.2 truth table)
    function [1:0] mul_mod3;
        input [1:0] a;
        input [1:0] b;
        begin
            case ({a, b})
                4'b0101: mul_mod3 = 2'd1;
                4'b0110: mul_mod3 = 2'd2;
                4'b1001: mul_mod3 = 2'd2;
                4'b1010: mul_mod3 = 2'd1;
                default: mul_mod3 = 2'd0;   // any factor 0 -> 0
            endcase
        end
    endfunction

    // 8-bit residue: even bits 0,2,4,6 ; odd bits 1,3,5,7
    function [1:0] res8;
        input [7:0] x;
        begin
            res8 = sub_mod3(cnt_mod3(pop8({4'b0000, x[6], x[4], x[2], x[0]})),
                            cnt_mod3(pop8({4'b0000, x[7], x[5], x[3], x[1]})));
        end
    endfunction

    // 16-bit residue: even bits 0..14 ; odd bits 1..15
    function [1:0] res16;
        input [15:0] x;
        begin
            res16 = sub_mod3(cnt_mod3(pop8({x[14], x[12], x[10], x[8], x[6], x[4], x[2], x[0]})),
                             cnt_mod3(pop8({x[15], x[13], x[11], x[9], x[7], x[5], x[3], x[1]})));
        end
    endfunction

    //////////////////////////////////////////////////////////////////////
    // Reference signature (independent of the working datapath)
    //////////////////////////////////////////////////////////////////////
    wire [1:0] r_a    = res8(ref_a);
    wire [1:0] r_b    = res8(ref_b);
    wire [1:0] r_acc0 = res16(ref_acc0);

    assign res_ref = add_mod3(r_acc0, mul_mod3(r_a, r_b));

    //////////////////////////////////////////////////////////////////////
    // Expected-residue working register: priority  reset > load > FI/hold
    //////////////////////////////////////////////////////////////////////
    reg [1:0] r_exp_q;

    always @(posedge clk) begin
        if (!rst_n)
            r_exp_q <= 2'b00;
        else if (exp_load)
            r_exp_q <= exp_init;
        else
            r_exp_q <= r_exp_q ^ fi_exp_d;   // fi_exp_d == 0 -> hold
    end

    //////////////////////////////////////////////////////////////////////
    // Final validation (combinational; consumed in the CHECK cycle)
    //////////////////////////////////////////////////////////////////////
    wire [1:0] exp_eff   = r_exp_q ^ fi_exp_c;
    wire       exp_inval = (exp_eff == 2'b11);
    wire       wrap_eff  = wrap_seen ^ fi_wrap_c;
    wire [1:0] exp_val   = sub_mod3(exp_eff, {1'b0, wrap_eff});   // Eq. 4

    wire [1:0] act_eff   = res16(result) ^ fi_act_c;
    wire       act_inval = (act_eff == 2'b11);

    assign r_expected      = exp_inval ? 2'b11 : exp_val;
    assign r_actual        = act_eff;
    assign invalid_residue = exp_inval | act_inval;
    assign ced_mismatch    = invalid_residue | (act_eff != exp_val);   // Eq. 12

endmodule

`default_nettype wire