//////////////////////////////////////////////////////////////////////////////////
// RadMAC  |  fault_injector  |  file: radmac_fault_injector.v
// Spec refs : RADMAC-RTL-002 Sec. 3.3 (regs 0x05-0x09), 3.5, 4, 5.4, 8.2 (P7)
//             RADMAC-ARCH-001 Sec. 4.4, 2.2 (wrap_seen must be injectable)
//
// Shared single-XOR fault injector: one target selector, one 16-bit mask, one
// cycle selector, enable and persistence. Deterministic: the event is a pure
// function of registered configuration + registered FSM phase/iteration/attempt.
//
// ----------------------- FROZEN INJECTION CONVENTION -----------------------
// Event time t = FI_CYCLE.  t in 0..7 : the RUN cycle whose iteration index == t
//                           t == 8    : the CHECK (final validation) cycle
//                           t in 9..15: reserved -> no event
// "D-path" = XOR into the value the register loads at the END of that cycle
//            (i.e. register content is faulted AFTER iteration t).
// "comb"   = XOR into a combinational checker signal during the CHECK cycle.
//
//  FI_TARGET  signal faulted                      mask bits used   t in 0..7        t == 8
//  000        mcand[7:0]  (working A, low byte)   mask[7:0]        D-path           none
//  001        mult[7:0]   (working B shift reg)   mask[7:0]        D-path           none
//  010        acc[7:0]    (after the adder)       mask[7:0]        D-path           none
//  011        acc[15:8]   (after the adder)       mask[15:8]       D-path           none
//  100        r_exp_q[1:0] expected-residue reg   mask[1:0]        D-path (reg)     comb on compare input
//  101        {wrap_seen, R_actual[1:0]}          mask[2]->wrap    wrap: D-path     wrap: comb; R_actual: comb
//                                                 mask[1:0]->R_act R_actual: none   (mask[1:0] only live at t==8)
//  110,111    reserved -> never inject
//
// One-shot (FI_CONTROL.persistent=0): event only while attempt_idx == 0 (the
//   original execution); every retry runs clean.  Persistent: every attempt.
// Injection is armed only when FI_CONTROL.enable=1 AND mode==2'b10 (Fault-
// Injection). Build option FI_IN_NORMAL=1 additionally allows it in Normal
// mode, to create an un-checked baseline for activated-fault classification.
//////////////////////////////////////////////////////////////////////////////////

`default_nettype none

module fault_injector #(
    parameter FI_IN_NORMAL = 0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Configuration writes (accepted strobes from io_protocol)
    input  wire        we_target,
    input  wire        we_cycle,
    input  wire        we_mask_lo,
    input  wire        we_mask_hi,
    input  wire        we_ctrl,
    input  wire [7:0]  wdata,

    // Context from the controller
    input  wire [1:0]  mode,
    input  wire        run,          // RUN phase (iterations)
    input  wire        chk_phase,    // CHECK phase
    input  wire [2:0]  iter_idx,
    input  wire [1:0]  attempt_idx,  // retries consumed so far (0 = first attempt)

    // Injection events (all zero == no event)
    output wire [7:0]  inj_a,        // -> iterative_mac mcand[7:0]  (D-path)
    output wire [7:0]  inj_b,        // -> iterative_mac mult[7:0]   (D-path)
    output wire [15:0] inj_acc,      // -> iterative_mac acc[15:0]   (D-path)
    output wire        inj_wrap_d,   // -> iterative_mac wrap_seen   (D-path)
    output wire [1:0]  inj_exp_d,    // -> mod3_ced r_exp_q          (D-path)
    output wire [1:0]  inj_exp_c,    // -> mod3_ced expected residue (CHECK comb)
    output wire [1:0]  inj_act_c,    // -> mod3_ced actual residue   (CHECK comb)
    output wire        inj_wrap_c,   // -> mod3_ced wrap bit         (CHECK comb)
    output wire        inj_event     // an event is being applied this cycle
);

    ////////////////////////////////////////////////////////////
    // configuration registers (reset: disabled, all zero)
    ////////////////////////////////////////////////////////////
    reg [2:0]  fi_target;
    reg [3:0]  fi_cycle;
    reg [15:0] fi_mask;
    reg        fi_enable;
    reg        fi_persist;

    always @(posedge clk) begin
        if (!rst_n) begin
            fi_target  <= 3'd0;
            fi_cycle   <= 4'd0;
            fi_mask    <= 16'h0000;
            fi_enable  <= 1'b0;
            fi_persist <= 1'b0;
        end else begin
            if (we_target)  fi_target        <= wdata[2:0];
            if (we_cycle)   fi_cycle         <= wdata[3:0];
            if (we_mask_lo) fi_mask[7:0]     <= wdata;
            if (we_mask_hi) fi_mask[15:8]    <= wdata;
            if (we_ctrl) begin
                fi_enable  <= wdata[0];
                fi_persist <= wdata[1];
            end
        end
    end

    ////////////////////////////////////////////////////////////
    // event qualification
    ////////////////////////////////////////////////////////////
    wire mode_ok = (mode == 2'b10) | ((FI_IN_NORMAL != 0) & (mode == 2'b00));
    wire tgt_ok  = (fi_target <= 3'd5);                 // 110/111 never inject
    wire cyc_ok  = (fi_cycle  <= 4'd8);                 // 9..15 reserved
    wire arm     = fi_enable & mode_ok & tgt_ok & cyc_ok &
                   (fi_persist | (attempt_idx == 2'd0));

    wire ev_run  = arm & run       & (fi_cycle[3] == 1'b0) & (fi_cycle[2:0] == iter_idx);
    wire ev_chk  = arm & chk_phase & (fi_cycle == 4'd8);

    wire t000 = (fi_target == 3'd0);
    wire t001 = (fi_target == 3'd1);
    wire t010 = (fi_target == 3'd2);
    wire t011 = (fi_target == 3'd3);
    wire t100 = (fi_target == 3'd4);
    wire t101 = (fi_target == 3'd5);

    ////////////////////////////////////////////////////////////
    // D-path events (RUN phase, t = 0..7)
    ////////////////////////////////////////////////////////////
    assign inj_a      = {8{ev_run & t000}} & fi_mask[7:0];
    assign inj_b      = {8{ev_run & t001}} & fi_mask[7:0];
    assign inj_acc    = {{8{ev_run & t011}} & fi_mask[15:8],
                         {8{ev_run & t010}} & fi_mask[7:0]};
    assign inj_exp_d  = {2{ev_run & t100}} & fi_mask[1:0];
    assign inj_wrap_d = ev_run & t101 & fi_mask[2];

    ////////////////////////////////////////////////////////////
    // combinational checker events (CHECK phase, t = 8)
    ////////////////////////////////////////////////////////////
    assign inj_exp_c  = {2{ev_chk & t100}} & fi_mask[1:0];
    assign inj_act_c  = {2{ev_chk & t101}} & fi_mask[1:0];
    assign inj_wrap_c = ev_chk & t101 & fi_mask[2];

    assign inj_event  = ev_run | ev_chk;

endmodule

`default_nettype wire