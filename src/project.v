//////////////////////////////////////////////////////////////////////////////////
// RadMAC  |  tt_um_radmac  |  file: project.v   (Tiny Tapeout top wrapper)
// Doc IDs   : RADMAC-ARCH-001 / RADMAC-RTL-002 / RADMAC-DV-003  (Rev A)
//
// Module hierarchy (RTL-002 Sec. 4; file names per DV-003 Sec. 2.1):
//
//   tt_um_radmac                       project.v
//    |- u_io_protocol        io_protocol          radmac_io_protocol.v
//    |- u_checkpoint         checkpoint           radmac_checkpoint.v
//    |- u_iterative_mac      iterative_mac        radmac_mac.v
//    |- u_mod3_ced           mod3_ced             radmac_mod3_ced.v
//    |- u_fault_injector     fault_injector       radmac_fault_injector.v
//    '- u_recovery_controller recovery_controller radmac_recovery_fsm.v
//
// Pin map (RTL-002 Sec. 2):
//   ui_in   = DATA_IN[7:0]            uio_in  = CTRL_IN[7:0] (uio_oe == 00)
//   uo_out  = STATUS[7:0]             uio_out = DATA_OUT[7:0] (uio_oe == FF)
// Status byte (RTL-002 Sec. 3.2):
//   [7] FATAL_FAULT [6] BUSY [5] DONE [4] ERROR_DETECTED
//   [3] RETRY_ACTIVE [2:1] RETRY_COUNT [0] READY
//
// Reset: synchronous, active-low, in every module (single reset architecture).
// 'ena' is intentionally unused (never a clock, never a reset).
//////////////////////////////////////////////////////////////////////////////////

`default_nettype none

module tt_um_radmac (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

    /////////////////////////////////////////////////////////////////////////////////
    // Build-time options (defaults = frozen baseline behaviour)
    /////////////////////////////////////////////////////////////////////////////////
    localparam [1:0] MAX_RETRIES  = 2'd3;  // 3 retries after the first execution (4 attempts)
    localparam       CHK_PARITY   = 0;     // optional 1-bit checkpoint parity (A6)
    localparam       STRICT_CFG   = 0;     // 1: START needs A,B,ACC0 written since reset
    localparam       FI_IN_NORMAL = 0;     // 1: allow FI in Normal mode (un-checked baseline run)
    localparam       REARM        = 1;     // 1: VALID must be seen low before the next command

    /////////////////////////////////////////////////////////////////////////////////
    // Internal nets
    /////////////////////////////////////////////////////////////////////////////////
    // io_protocol -> others
    wire        ready, io_busy;
    wire        we_a, we_b, we_acc_lo, we_acc_hi;
    wire        we_fi_target, we_fi_cycle, we_fi_mask_lo, we_fi_mask_hi, we_fi_ctrl;
    wire [7:0]  wdata;
    wire [1:0]  mode;
    wire        start, clear_status;

    // recovery_controller
    wire [2:0]  iter_idx;
    wire        run, chk_phase, restore;
    wire        core_idle, core_busy;
    wire        done, err_detected, fatal, retry_active;
    wire [1:0]  retry_count;

    // checkpoint
    wire [7:0]  a_cfg, b_cfg, a_chk, b_chk, init_a, init_b;
    wire [15:0] acc0_cfg, acc0_chk, init_acc;
    wire [1:0]  res_chk, exp_init;
    wire        chk_valid, chk_parity_ok;

    // iterative_mac
    wire [15:0] mac_acc;
    wire        iteration_done, wrap_seen;

    // mod3_ced
    wire [1:0]  res_ref, r_expected, r_actual;
    wire        invalid_residue, ced_mismatch;

    // fault_injector
    wire [7:0]  inj_a, inj_b;
    wire [15:0] inj_acc;
    wire        inj_wrap_d, inj_wrap_c, inj_event;
    wire [1:0]  inj_exp_d, inj_exp_c, inj_act_c;

    // Attempt (re)initialisation strobes
    wire        load_mac = start | restore;      // new START or rollback
    wire        chk_ok   = chk_valid & chk_parity_ok;

    /////////////////////////////////////////////////////////////////////////////////
    // io_protocol : pin handshake, config strobes, MODE reg, read-back sequencing
    /////////////////////////////////////////////////////////////////////////////////
    io_protocol #(
        .STRICT_CFG(STRICT_CFG),
        .REARM(REARM)
    ) u_io_protocol (
        .clk          (clk),
        .rst_n        (rst_n),
        .ui_in        (ui_in),
        .uio_in       (uio_in),
        .core_idle    (core_idle),
        .core_done    (done),
        .core_fatal   (fatal),
        .result       (mac_acc),
        .uio_out      (uio_out),
        .uio_oe       (uio_oe),
        .ready        (ready),
        .io_busy      (io_busy),
        .we_a         (we_a),
        .we_b         (we_b),
        .we_acc_lo    (we_acc_lo),
        .we_acc_hi    (we_acc_hi),
        .we_fi_target (we_fi_target),
        .we_fi_cycle  (we_fi_cycle),
        .we_fi_mask_lo(we_fi_mask_lo),
        .we_fi_mask_hi(we_fi_mask_hi),
        .we_fi_ctrl   (we_fi_ctrl),
        .wdata        (wdata),
        .mode         (mode),
        .start        (start),
        .clear_status (clear_status)
    );

    /////////////////////////////////////////////////////////////////////////////////
    // checkpoint : staged cfg regs + immutable snapshot + init/rollback mux
    /////////////////////////////////////////////////////////////////////////////////
    checkpoint #(
        .CHK_PARITY(CHK_PARITY)
    ) u_checkpoint (
        .clk          (clk),
        .rst_n        (rst_n),
        .we_a         (we_a),
        .we_b         (we_b),
        .we_acc_lo    (we_acc_lo),
        .we_acc_hi    (we_acc_hi),
        .wdata        (wdata),
        .start        (start),
        .mode         (mode),
        .res_ref      (res_ref),
        .a_cfg        (a_cfg),
        .b_cfg        (b_cfg),
        .acc0_cfg     (acc0_cfg),
        .a_chk        (a_chk),
        .b_chk        (b_chk),
        .acc0_chk     (acc0_chk),
        .res_chk      (res_chk),
        .chk_valid    (chk_valid),
        .chk_parity_ok(chk_parity_ok),
        .init_a       (init_a),
        .init_b       (init_b),
        .init_acc     (init_acc),
        .exp_init     (exp_init)
    );

    /////////////////////////////////////////////////////////////////////////////////
    // iterative_mac : 8-iteration shift-add datapath
    /////////////////////////////////////////////////////////////////////////////////
    iterative_mac u_iterative_mac (
        .clk           (clk),
        .rst_n         (rst_n),
        .load          (load_mac),
        .init_a        (init_a),
        .init_b        (init_b),
        .init_acc      (init_acc),
        .run           (run),
        .iter_idx      (iter_idx),
        .inj_a         (inj_a),
        .inj_b         (inj_b),
        .inj_acc       (inj_acc),
        .inj_wrap      (inj_wrap_d),
        .acc           (mac_acc),
        .iteration_done(iteration_done),
        .wrap_seen     (wrap_seen)
    );

    /////////////////////////////////////////////////////////////////////////////////
    // mod3_ced : reference residue, expected-residue reg, final compare
    /////////////////////////////////////////////////////////////////////////////////
    mod3_ced u_mod3_ced (
        .clk            (clk),
        .rst_n          (rst_n),
        .ref_a          (a_cfg),
        .ref_b          (b_cfg),
        .ref_acc0       (acc0_cfg),
        .res_ref        (res_ref),
        .exp_load       (load_mac),
        .exp_init       (exp_init),
        .fi_exp_d       (inj_exp_d),
        .result         (mac_acc),
        .wrap_seen      (wrap_seen),
        .fi_wrap_c      (inj_wrap_c),
        .fi_exp_c       (inj_exp_c),
        .fi_act_c       (inj_act_c),
        .r_expected     (r_expected),
        .r_actual       (r_actual),
        .invalid_residue(invalid_residue),
        .ced_mismatch   (ced_mismatch)
    );

    /////////////////////////////////////////////////////////////////////////////////
    // fault_injector : shared target/mask/cycle XOR event generator
    /////////////////////////////////////////////////////////////////////////////////
    fault_injector #(
        .FI_IN_NORMAL(FI_IN_NORMAL)
    ) u_fault_injector (
        .clk        (clk),
        .rst_n      (rst_n),
        .we_target  (we_fi_target),
        .we_cycle   (we_fi_cycle),
        .we_mask_lo (we_fi_mask_lo),
        .we_mask_hi (we_fi_mask_hi),
        .we_ctrl    (we_fi_ctrl),
        .wdata      (wdata),
        .mode       (mode),
        .run        (run),
        .chk_phase  (chk_phase),
        .iter_idx   (iter_idx),
        .attempt_idx(retry_count),
        .inj_a      (inj_a),
        .inj_b      (inj_b),
        .inj_acc    (inj_acc),
        .inj_wrap_d (inj_wrap_d),
        .inj_exp_d  (inj_exp_d),
        .inj_exp_c  (inj_exp_c),
        .inj_act_c  (inj_act_c),
        .inj_wrap_c (inj_wrap_c),
        .inj_event  (inj_event)
    );

    /////////////////////////////////////////////////////////////////////////////////
    // recovery_controller : FSM, iteration/retry counters, sticky status
    /////////////////////////////////////////////////////////////////////////////////
    recovery_controller #(
        .MAX_RETRIES(MAX_RETRIES)
    ) u_recovery_controller (
        .clk         (clk),
        .rst_n       (rst_n),
        .start       (start),
        .clear_status(clear_status),
        .mode        (mode),
        .mac_done    (iteration_done),
        .ced_mismatch(ced_mismatch),
        .chk_ok      (chk_ok),
        .iter_idx    (iter_idx),
        .run         (run),
        .chk_phase   (chk_phase),
        .restore     (restore),
        .core_idle   (core_idle),
        .core_busy   (core_busy),
        .done        (done),
        .err_detected(err_detected),
        .fatal       (fatal),
        .retry_active(retry_active),
        .retry_count (retry_count)
    );

    /////////////////////////////////////////////////////////////////////////////////
    // Status byte (every bit always assigned)
    /////////////////////////////////////////////////////////////////////////////////
    assign uo_out = {fatal,                    // [7] FATAL_FAULT
                     core_busy | io_busy,      // [6] BUSY
                     done,                     // [5] DONE
                     err_detected,             // [4] ERROR_DETECTED
                     retry_active,             // [3] RETRY_ACTIVE
                     retry_count,              // [2:1] RETRY_COUNT
                     ready};                   // [0] READY

    // Intentionally unused (no effect on function; keeps lint quiet)
    wire _unused = &{ena, a_chk, b_chk, acc0_chk, res_chk, r_expected, r_actual,
                     invalid_residue, inj_event, 1'b0};

endmodule

`default_nettype wire