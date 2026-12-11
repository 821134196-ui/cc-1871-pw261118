`timescale 1ns/1ps
//==============================================================================
// pos_cdc_top : position acquisition (sample clock) -> cross-clock-domain
//               reporting (panel/report clock).
//
//   Sample side (s_clk):
//     * qdec_sample produces position-change / home / error events.
//     * A 1-deep coalescing register merges consecutive plain position
//       changes (only the newest position matters), so a panel that stops
//       accepting reports can never overflow the FIFO with motion alone.
//     * Homing and illegal-transition events are NEVER silently merged:
//       they force a flush of the pending position entry before being
//       captured, and keep their own flags. If such an event cannot get
//       room because the FIFO is full, the merged entry is marked with an
//       explicit OVERFLOW flag (no silent loss).
//     * Total pending capacity is 8 FIFO entries + 1 coalescing register.
//
//   Report side (r_clk):
//     * async Gray FIFO, first-word-fall-through style outputs.
//     * panel_rdy may be deasserted for 6 consecutive report clocks while
//       sampling continues; rdy re-assertion drains one entry per report
//       clock. The current absolute position is obtainable from a valid
//       output within 8 report clocks after the panel resumes (the
//       watermark keeps the number of queued entries below that bound).
//==============================================================================
`default_nettype none
module pos_cdc_top #(
    parameter POS_W    = 16,
    parameter FIFO_AW  = 3,                       // FIFO depth = 8
    parameter [FIFO_AW:0] LO_WM = 3'd3            // drain watermark
) (
    input  wire                  rst_n,          // async, active low

    // sample clock domain (A/B/Z acquisition)
    input  wire                  s_clk,
    input  wire                  ab_a,
    input  wire                  ab_b,
    input  wire                  z_index,

    // report clock domain (panel interface)
    input  wire                  r_clk,
    input  wire                  panel_rdy,      // panel accepts one report
    output wire                  r_valid,
    output wire signed [POS_W-1:0] r_position,
    output wire                  r_home,         // homing event entry
    output wire                  r_err,          // illegal transition entry
    output wire                  r_overflow,     // explicit data-loss marker

    output wire                  fifo_full       // sample-domain observability
);

    localparam ENTRY_W = POS_W + 3;               // {ov, err, home, position}

    //--------------------------------------------------------------------------
    // reset synchronizers, one per clock domain
    //--------------------------------------------------------------------------
    reg [2:0] s_rst_sync;
    reg [2:0] r_rst_sync;
    wire s_rst_n = s_rst_sync[0];
    wire r_rst_n = r_rst_sync[0];

    always @(posedge s_clk or negedge rst_n) begin
        if (!rst_n) s_rst_sync <= 3'b000;
        else        s_rst_sync <= {1'b1, s_rst_sync[2:1]};
    end

    always @(posedge r_clk or negedge rst_n) begin
        if (!rst_n) r_rst_sync <= 3'b000;
        else        r_rst_sync <= {1'b1, r_rst_sync[2:1]};
    end

    //--------------------------------------------------------------------------
    // sample-domain decoder
    //--------------------------------------------------------------------------
    wire signed [POS_W-1:0] ev_position;
    wire                    ev_valid;
    wire                    ev_home;
    wire                    ev_err;

    qdec_sample #(.POS_W(POS_W)) u_dec (
        .s_clk      (s_clk),
        .s_rst_n    (s_rst_n),
        .ab_a       (ab_a),
        .ab_b       (ab_b),
        .z_index    (z_index),
        .position   (  /* live sample-domain position, not needed externally */),
        .ev_valid   (ev_valid),
        .ev_position(ev_position),
        .ev_home    (ev_home),
        .ev_err     (ev_err)
    );

    //--------------------------------------------------------------------------
    // sample-domain coalescer
    //--------------------------------------------------------------------------
    reg                    hold_valid;
    reg signed [POS_W-1:0] hold_pos;
    reg                    hold_home;
    reg                    hold_err;
    reg                    ov_pending;   // sticky until attached to an entry

    wire [FIFO_AW:0]      fifo_level;
    wire                  fifo_full_w;
    wire                  new_event  = ev_valid | ev_err;
    wire                  flag_event = ev_home | ev_err;

    // A pending position entry is drained below the watermark while idle;
    // flag events always force a flush so they are never silently merged.
    wire allow_flush = !hold_valid
                       | (fifo_level <= LO_WM)
                       | flag_event;

    wire push_req = hold_valid & (new_event ? allow_flush
                                            : (fifo_level <= LO_WM));

    // The FIFO drops a write when full, so a requested push that the FIFO
    // cannot accept is a real loss and must be flagged, never silent.
    wire push_accepted = push_req & ~fifo_full_w;
    wire push_lost     = push_req &  fifo_full_w;

    // A new event that cannot even start a push (coalescing register busy and
    // flush not allowed) overwrites the pending plain position entry.
    wire overwrite = hold_valid & new_event & !allow_flush;

    wire [ENTRY_W-1:0] push_entry = {ov_pending, hold_err, hold_home, hold_pos};

    always @(posedge s_clk or negedge s_rst_n) begin
        if (!s_rst_n) begin
            hold_valid <= 1'b0;
            hold_pos   <= {POS_W{1'b0}};
            hold_home  <= 1'b0;
            hold_err   <= 1'b0;
            ov_pending <= 1'b0;
        end else begin
            // Sticky overflow: raised on any loss, cleared only once the marker
            // has actually been shipped inside an accepted entry.
            if (push_lost || overwrite)
                ov_pending <= 1'b1;
            else if (push_accepted)
                ov_pending <= 1'b0;

            if (new_event) begin
                hold_valid <= 1'b1;
                if (ev_valid)
                    hold_pos <= ev_position;          // newest position wins
                hold_home <= ev_home;                 // each event carries its
                hold_err  <= ev_err;                  // own flags, never dropped
            end else if (push_accepted) begin
                hold_valid <= 1'b0;                  // idle drain
                hold_home  <= 1'b0;
                hold_err   <= 1'b0;
            end
        end
    end

    //--------------------------------------------------------------------------
    // cross-clock FIFO
    //--------------------------------------------------------------------------
    wire [ENTRY_W-1:0] fifo_rdata;
    wire               fifo_empty;

    async_fifo #(.DW(ENTRY_W), .AW(FIFO_AW)) u_fifo (
        .w_clk    (s_clk),
        .w_rst_n  (s_rst_n),
        .wr_en    (push_req),
        .wr_data  (push_entry),
        .full     (fifo_full_w),
        .wr_count (fifo_level),

        .r_clk    (r_clk),
        .r_rst_n  (r_rst_n),
        .rd_en    (panel_rdy),
        .rd_data  (fifo_rdata),
        .empty    (fifo_empty)
    );

    //--------------------------------------------------------------------------
    // report-side panel interface (first-word-fall-through)
    //--------------------------------------------------------------------------
    assign r_valid    = !fifo_empty;
    assign r_overflow = fifo_rdata[POS_W+2];
    assign r_err      = fifo_rdata[POS_W+1];
    assign r_home     = fifo_rdata[POS_W];
    assign r_position = fifo_rdata[POS_W-1:0];

    assign fifo_full  = fifo_full_w;

endmodule
`default_nettype wire
