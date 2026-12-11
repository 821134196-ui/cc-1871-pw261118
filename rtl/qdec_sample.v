`timescale 1ns/1ps
//==============================================================================
// qdec_sample : quadrature (A/B) decoder plus independent Z homing,
//               entirely in the sample clock domain.
//
//   * A/B are sampled by the sample clock through an internal 2-FF synchronizer.
//   * Every legal single-bit transition moves the position by +1 / -1, so a
//     direction reversal at full speed cannot lose the last valid edge.
//   * A double-bit (illegal) transition is reported as an error event and does
//     NOT move the position.
//   * Z is an independent real-index signal with its own 2-FF synchronizer.
//     Its detected edge forces position to zero ("from zero"). If a valid
//     step and Z are captured on the same sample, homing wins: the position
//     starts from zero and a home event (with the final position 0) is
//     reported.
//   * All outputs are pulse / combinational-event outputs consumed in the same
//     sample clock domain by the coalescer / FIFO stage.
//==============================================================================
`default_nettype none
module qdec_sample #(
    parameter POS_W = 16
) (
    input  wire                  s_clk,
    input  wire                  s_rst_n,

    input  wire                  ab_a,      // raw quadrature A
    input  wire                  ab_b,      // raw quadrature B
    input  wire                  z_index,   // raw independent Z zero index

    output reg  signed [POS_W-1:0] position,

    // event outputs: valid in the same sample cycle they pulse
    output wire                  ev_valid,   // a legal edge / home changed position
    output wire signed [POS_W-1:0] ev_position,
    output wire                  ev_home,    // Z captured: position (re)started at zero
    output wire                  ev_err      // illegal double-bit transition
);

    //--------------------------------------------------------------------------
    // input synchronization
    //--------------------------------------------------------------------------
    wire [1:0] ab_sync;
    sync_reg #(.WIDTH(2), .RESET_VAL(2'b00)) u_ab_sync (
        .clk(s_clk), .rst_n(s_rst_n),
        .d({ab_a, ab_b}), .q(ab_sync)
    );

    wire z_sync;
    sync_reg #(.WIDTH(1), .RESET_VAL(1'b0)) u_z_sync (
        .clk(s_clk), .rst_n(s_rst_n),
        .d(z_index), .q(z_sync)
    );

    //--------------------------------------------------------------------------
    // transition decoding (pure combinational, fully specified -> no latch)
    //--------------------------------------------------------------------------
    reg [1:0] ab_q;

    reg       step_pulse;
    reg       step_dir;   // 1 = count up, 0 = count down
    reg       illegal;
    reg [3:0] trans;

    always @(*) begin
        step_pulse = 1'b0;
        step_dir   = 1'b0;
        illegal    = 1'b0;
        trans      = {ab_q, ab_sync};
        case (trans)
            // testbench "forward" sequence 00->01->11->10->00 maps to +1.
            // With {A,B} bit ordering these are the B-leading transitions.
            4'b0001,
            4'b0111,
            4'b1110,
            4'b1000: begin
                step_pulse = 1'b1;
                step_dir   = 1'b1;   // count up
            end
            // testbench "reverse" sequence 00->10->11->01->00 maps to -1.
            4'b0010,
            4'b1101,
            4'b1011,
            4'b0100: begin
                step_pulse = 1'b1;
                step_dir   = 1'b0;   // count down
            end
            // both bits changed at once: illegal, no position update
            4'b0011,
            4'b1100,
            4'b0110,
            4'b1001: begin
                illegal = 1'b1;
            end
            default: begin // no change (0000, 0101, 1111, 1010): nothing
                step_pulse = 1'b0;
                step_dir   = 1'b0;
                illegal    = 1'b0;
            end
        endcase
    end

    //--------------------------------------------------------------------------
    // Z rising edge detection (each independent Z pulse = one home event)
    //--------------------------------------------------------------------------
    reg z_d;
    wire z_edge = z_sync & ~z_d;

    //--------------------------------------------------------------------------
    // next position: homing has priority over the step on the same sample
    //--------------------------------------------------------------------------
    localparam signed [POS_W-1:0] STEP_ONE = { {(POS_W-1){1'b0}}, 1'b1 };
    reg signed [POS_W-1:0] next_pos;
    always @(*) begin
        if (z_edge)
            next_pos = {POS_W{1'b0}};                 // from zero
        else if (step_pulse)
            next_pos = step_dir ? (position + STEP_ONE)
                                : (position - STEP_ONE);
        else
            next_pos = position;
    end

    wire home_pulse = z_edge;
    wire valid_pulse = step_pulse | home_pulse;

    //--------------------------------------------------------------------------
    // state registers
    //--------------------------------------------------------------------------
    always @(posedge s_clk or negedge s_rst_n) begin
        if (!s_rst_n) begin
            ab_q     <= 2'b00;
            z_d      <= 1'b0;
            position <= {POS_W{1'b0}};
        end else begin
            ab_q     <= ab_sync;
            z_d      <= z_sync;
            position <= next_pos;
        end
    end

    assign ev_valid    = valid_pulse;
    assign ev_position = next_pos;
    assign ev_home     = home_pulse;
    assign ev_err      = illegal;

endmodule
`default_nettype wire
