//////////////////////////////////////////////////////////////////////////////////
// RadMAC  |  recovery_controller  |  file: radmac_recovery_fsm.v
// Spec refs : RADMAC-RTL-002 Sec. 3.2, 4, 6, 6.1, 6.2 (Eq.1), 7, 8.2 (P8)
//             RADMAC-ARCH-001 Sec. 4.2-4.5 (MAX_RETRIES = 3 retries, 4 attempts)
//
// Execution FSM + iteration counter + retry counter + sticky status flags.
//
// RTL-002 Sec. 6 state  ->  implementation (see docs for the timing rationale)
//   IDLE                ->  S_IDLE
//   CAPTURE             ->  the S_IDLE->S_RUN arc taken on the START-accept edge
//                           (checkpoint capture + working-reg init happen on
//                           this same edge E0, per Sec. 6.1 table)
//   RUN_0 .. RUN_7     ->  S_RUN with iter_q = 0..7
//   CHECK               ->  S_CHECK  (one cycle: compare + decide)
//   COMMIT              ->  CHECK->S_IDLE arc (match): DONE set, BUSY cleared;
//                           Normal mode takes this arc from RUN_7 (no CHECK)
//   REC_DECIDE+RESTORE  ->  decided and executed on the CHECK edge: either
//                           (retry_q==MAX_RETRIES or checkpoint invalid) -> S_FATAL
//                           or restore pulse + retry_q+1 -> S_RUN, iter 0.
//                           Folding these removes any extra clock so that
//                           Eq.1 (4 x (8+1) = 36 clocks) holds exactly.
//   FATAL               ->  S_FATAL (sticky until reset)
//   READ_LO/READ_HI/TURNAROUND are owned by io_protocol (pin sequencing).
//
// Timing (E0 = START-accept edge):
//   Protected/FI success : DONE registered at E9   (9 clocks)
//   Normal success       : DONE registered at E8   (8 clocks)
//   Persistent fault     : FATAL registered at E36 (4 attempts x 9 clocks)
//
// Commit is impossible on a mismatch: the only path that sets done_q in
// S_CHECK is guarded by ~ced_mismatch.
//////////////////////////////////////////////////////////////////////////////////

`default_nettype none

module recovery_controller #(
    parameter [1:0] MAX_RETRIES = 2'd3     // retries AFTER the first execution
) (
    input  wire        clk,
    input  wire        rst_n,

    // Commands (accepted strobes from io_protocol)
    input  wire        start,
    input  wire        clear_status,
    input  wire [1:0]  mode,

    // From datapath / CED / checkpoint
    input  wire        mac_done,       // last iteration is executing
    input  wire        ced_mismatch,   // valid in S_CHECK
    input  wire        chk_ok,         // checkpoint valid & parity ok

    // To datapath / injector / checkpoint
    output wire [2:0]  iter_idx,
    output wire        run,
    output wire        chk_phase,
    output wire        restore,        // rollback pulse (reload from checkpoint)

    // Status / handshake
    output wire        core_idle,      // S_IDLE or S_FATAL: no attempt executing
    output wire        core_busy,      // S_RUN or S_CHECK
    output wire        done,
    output wire        err_detected,
    output wire        fatal,
    output wire        retry_active,
    output wire [1:0]  retry_count
);

    localparam [1:0] S_IDLE  = 2'd0;
    localparam [1:0] S_RUN   = 2'd1;
    localparam [1:0] S_CHECK = 2'd2;
    localparam [1:0] S_FATAL = 2'd3;

    reg [1:0] state;
    reg [2:0] iter_q;
    reg [1:0] retry_q;
    reg       done_q;
    reg       err_q;
    reg       fatal_q;
    reg       retry_act_q;

    wire in_check   = (state == S_CHECK);
    wire go_fatal   = (retry_q == MAX_RETRIES) | ~chk_ok;     // REC_DECIDE
    assign restore  = in_check & ced_mismatch & ~go_fatal;    // RESTORE

    always @(posedge clk) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            iter_q      <= 3'd0;
            retry_q     <= 2'd0;
            done_q      <= 1'b0;
            err_q       <= 1'b0;
            fatal_q     <= 1'b0;
            retry_act_q <= 1'b0;
        end else begin
            case (state)
                //////////////////////////////////////////////////////////////////////
                S_IDLE: begin
                    if (start) begin                       // E0: capture + init
                        state       <= S_RUN;
                        iter_q      <= 3'd0;
                        retry_q     <= 2'd0;
                        done_q      <= 1'b0;
                        err_q       <= 1'b0;
                        retry_act_q <= 1'b0;
                    end else if (clear_status) begin
                        done_q      <= 1'b0;
                        err_q       <= 1'b0;
                        retry_q     <= 2'd0;
                    end
                end
                //////////////////////////////////////////////////////////////////////
                S_RUN: begin
                    iter_q <= iter_q + 3'd1;               // wraps 7 -> 0
                    if (mac_done) begin
                        if (mode == 2'b00) begin           // Normal: bypass CED
                            state  <= S_IDLE;
                            done_q <= 1'b1;
                        end else begin
                            state  <= S_CHECK;
                        end
                    end
                end
                //////////////////////////////////////////////////////////////////////
                S_CHECK: begin
                    if (!ced_mismatch) begin               // COMMIT
                        state       <= S_IDLE;
                        done_q      <= 1'b1;
                        retry_act_q <= 1'b0;
                    end else begin                         // block commit
                        err_q <= 1'b1;
                        if (go_fatal) begin                // REC_DECIDE -> FATAL
                            state       <= S_FATAL;
                            fatal_q     <= 1'b1;
                            retry_act_q <= 1'b0;
                        end else begin                     // RESTORE -> retry
                            state       <= S_RUN;
                            iter_q      <= 3'd0;
                            retry_q     <= retry_q + 2'd1;
                            retry_act_q <= 1'b1;
                        end
                    end
                end
                //////////////////////////////////////////////////////////////////////
                default: begin                             // S_FATAL: sticky
                    state <= S_FATAL;
                end
            endcase
        end
    end

    assign iter_idx     = iter_q;
    assign run          = (state == S_RUN);
    assign chk_phase    = in_check;
    assign core_idle    = (state == S_IDLE) | (state == S_FATAL);
    assign core_busy    = (state == S_RUN)  | (state == S_CHECK);
    assign done         = done_q;
    assign err_detected = err_q;
    assign fatal        = fatal_q;
    assign retry_active = retry_act_q;
    assign retry_count  = retry_q;

endmodule

`default_nettype wire