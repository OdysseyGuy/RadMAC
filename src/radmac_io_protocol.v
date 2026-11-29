//////////////////////////////////////////////////////////////////////////////////
// RadMAC  |  io_protocol  |  file: radmac_io_protocol.v
// Spec refs : RADMAC-RTL-002 Sec. 2, 2.1, 3.1-3.4, 3.6, 4, 7, 8.2 (P9,P10)
//
// Pin-level command interface. Owns:
//   * control-byte decode (VALID / CLASS / CODE) and acceptance rule
//   * configuration write strobes (+ the MODE register)
//   * START / READ_RESULT / CLEAR_STATUS strobes
//   * result read-back sequencing and uio ownership (READ_LO/READ_HI/TURNAROUND)
//
// Acceptance: a command is accepted at a rising edge iff
// VALID=1 AND READY=1.
//
// READY includes the command re-arm condition.
// After acceptance, READY goes low until VALID is sampled low
// while RD_IDLE, at which point the interface re-arms.
//
// Read-back timeline (Ea = READ_RESULT accept edge; cycles are between edges):
//   Ea..E1 : RD_GAP   uio_oe=00  turnaround, host releases the bus
//   E1..E2 : RD_LO    uio_oe=FF  uio_out = result[7:0]
//   E2..E3 : RD_HI    uio_oe=FF  uio_out = result[15:8]
//   E3..E4 : RD_TURN  uio_oe=00  bus returned, still READY=0
//   after E4 : RD_IDLE, READY=0 until VALID is sampled low
//              in RD_IDLE; READY then returns high.
// uio_oe is a single dedicated flop (whole-byte ownership only). uio_out is
// zero whenever uio_oe is 00.
//////////////////////////////////////////////////////////////////////////////////

`default_nettype none

module io_protocol #(
    parameter STRICT_CFG = 0,  // 1: START requires A, B, ACC0_LO, ACC0_HI written since reset
    parameter REARM      = 1   // 1: VALID must be seen low between accepted commands
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [7:0]  ui_in,          // DATA_IN
    input  wire [7:0]  uio_in,         // CTRL_IN (while uio_oe == 0)

    // From recovery_controller / datapath
    input  wire        core_idle,
    input  wire        core_done,
    input  wire        core_fatal,
    input  wire [15:0] result,

    // Pin drive
    output wire [7:0]  uio_out,
    output wire [7:0]  uio_oe,

    // Handshake status
    output wire        ready,
    output wire        io_busy,        // read-back in progress

    // Configuration write strobes (single-cycle, combinational from pads)
    output wire        we_a,
    output wire        we_b,
    output wire        we_acc_lo,
    output wire        we_acc_hi,
    output wire        we_fi_target,
    output wire        we_fi_cycle,
    output wire        we_fi_mask_lo,
    output wire        we_fi_mask_hi,
    output wire        we_fi_ctrl,
    output wire [7:0]  wdata,

    // Mode register
    output wire [1:0]  mode,

    // Control strobes
    output wire        start,
    output wire        clear_status
);
    ////////////////////////////////////////////////////////////
    // encodings (RTL-002 Sec. 3.1, 3.3, 3.4)
    ////////////////////////////////////////////////////////////
    localparam [1:0] CLASS_CFG  = 2'b00;
    localparam [1:0] CLASS_CTRL = 2'b01;

    localparam [4:0] ADDR_OPERAND_A = 5'h00;
    localparam [4:0] ADDR_OPERAND_B = 5'h01;
    localparam [4:0] ADDR_ACC0_LO   = 5'h02;
    localparam [4:0] ADDR_ACC0_HI   = 5'h03;
    localparam [4:0] ADDR_MODE      = 5'h04;
    localparam [4:0] ADDR_FI_TARGET = 5'h05;
    localparam [4:0] ADDR_FI_CYCLE  = 5'h06;
    localparam [4:0] ADDR_FI_MASK_L = 5'h07;
    localparam [4:0] ADDR_FI_MASK_H = 5'h08;
    localparam [4:0] ADDR_FI_CTRL   = 5'h09;

    localparam [4:0] OP_START       = 5'h00;
    localparam [4:0] OP_READ_RESULT = 5'h01;
    localparam [4:0] OP_CLEAR_STAT  = 5'h02;

    localparam [2:0] RD_IDLE = 3'd0;
    localparam [2:0] RD_GAP  = 3'd1;
    localparam [2:0] RD_LO   = 3'd2;
    localparam [2:0] RD_HI   = 3'd3;
    localparam [2:0] RD_TURN = 3'd4;

    ////////////////////////////////////////////////////////////
    // state
    ////////////////////////////////////////////////////////////
    reg [2:0] rd_state;
    reg       oe_q;
    reg [1:0] mode_q;
    reg       a_ld, b_ld, acclo_ld, acchi_ld;   // only used when STRICT_CFG=1
    reg       armed_q;                          // VALID re-arm

    ////////////////////////////////////////////////////////////
    // command decode
    ////////////////////////////////////////////////////////////
    wire       cmd_valid = uio_in[7];
    wire [1:0] cmd_class = uio_in[6:5];
    wire [4:0] cmd_code  = uio_in[4:0];

    wire armed   = (REARM != 0) ? armed_q : 1'b1;
    assign ready = (rd_state == RD_IDLE) & core_idle & armed;
    wire accept  = cmd_valid & ready;
    wire cfg_cmd = accept & (cmd_class == CLASS_CFG);
    wire ctl_cmd = accept & (cmd_class == CLASS_CTRL);   // CLASS 10/11 reserved: ignored

    assign we_a          = cfg_cmd & (cmd_code == ADDR_OPERAND_A);
    assign we_b          = cfg_cmd & (cmd_code == ADDR_OPERAND_B);
    assign we_acc_lo     = cfg_cmd & (cmd_code == ADDR_ACC0_LO);
    assign we_acc_hi     = cfg_cmd & (cmd_code == ADDR_ACC0_HI);
    wire   we_mode       = cfg_cmd & (cmd_code == ADDR_MODE);
    assign we_fi_target  = cfg_cmd & (cmd_code == ADDR_FI_TARGET);
    assign we_fi_cycle   = cfg_cmd & (cmd_code == ADDR_FI_CYCLE);
    assign we_fi_mask_lo = cfg_cmd & (cmd_code == ADDR_FI_MASK_L);
    assign we_fi_mask_hi = cfg_cmd & (cmd_code == ADDR_FI_MASK_H);
    // FI_CONTROL: bits [7:2] "must be zero" -> a write with them set is rejected.
    assign we_fi_ctrl    = cfg_cmd & (cmd_code == ADDR_FI_CTRL) & (ui_in[7:2] == 6'b000000);
    assign wdata         = ui_in;

    wire mode_ok = (mode_q != 2'b11);
    wire cfg_ok  = (STRICT_CFG != 0) ? (a_ld & b_ld & acclo_ld & acchi_ld) : 1'b1;

    assign start        = ctl_cmd & (cmd_code == OP_START) & mode_ok & ~core_fatal & cfg_ok;
    wire   rd_go        = ctl_cmd & (cmd_code == OP_READ_RESULT) & core_done & ~core_fatal;
    assign clear_status = ctl_cmd & (cmd_code == OP_CLEAR_STAT);

    assign mode = mode_q;

    ////////////////////////////////////////////////////////////
    // registers & read-back sequencing
    ////////////////////////////////////////////////////////////
    always @(posedge clk) begin
        if (!rst_n) begin
            rd_state <= RD_IDLE;
            oe_q     <= 1'b0;
            mode_q   <= 2'b00;
            a_ld     <= 1'b0;
            b_ld     <= 1'b0;
            acclo_ld <= 1'b0;
            acchi_ld <= 1'b0;
            armed_q  <= 1'b1;
        end else begin
            if (accept)  armed_q  <= 1'b0;     // consumed: need VALID low to re-arm
            else if (!cmd_valid && rd_state == RD_IDLE) armed_q <= 1'b1;   // host-owned bus only
            if (we_mode) mode_q   <= ui_in[1:0];       // 11 stored; START then rejected
            if (we_a)    a_ld     <= 1'b1;
            if (we_b)    b_ld     <= 1'b1;
            if (we_acc_lo) acclo_ld <= 1'b1;
            if (we_acc_hi) acchi_ld <= 1'b1;

            case (rd_state)
                RD_IDLE: begin
                    if (rd_go) rd_state <= RD_GAP;
                end
                RD_GAP: begin
                    rd_state <= RD_LO;
                    oe_q     <= 1'b1;
                end
                RD_LO: begin
                    rd_state <= RD_HI;
                end
                RD_HI: begin
                    rd_state <= RD_TURN;
                    oe_q     <= 1'b0;
                end
                RD_TURN: begin
                    rd_state <= RD_IDLE;
                end
                default: begin
                    rd_state <= RD_IDLE;
                    oe_q     <= 1'b0;
                end
            endcase
        end
    end

    assign io_busy = (rd_state != RD_IDLE);
    assign uio_oe  = {8{oe_q}};
    assign uio_out = (rd_state == RD_LO) ? result[7:0]  :
                     (rd_state == RD_HI) ? result[15:8] : 8'h00;

endmodule

`default_nettype wire