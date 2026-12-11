`timescale 1ns/1ps
//==============================================================================
// async_fifo : dual-clock FIFO with Gray-code pointers.
//              Depth = 2**AW. Register-based storage, standard-cell friendly.
//
//  - full and empty are registered outputs, which breaks the combinational
//    loop between the "next pointer" logic and the flag comparison and keeps
//    the design free of zero-delay oscillation in simulation.
//  - write side guards against overflow internally (writes while full are
//    dropped); wr_count is a write-domain watermark for the producer.
//  - reset is asynchronous active low, independently driven per domain by
//    the top-level reset synchronizers.
//==============================================================================
`default_nettype none
module async_fifo #(
    parameter DW = 19,
    parameter AW = 3                 // depth 8
) (
    input  wire             w_clk,
    input  wire             w_rst_n,
    input  wire             wr_en,
    input  wire [DW-1:0]    wr_data,
    output reg              full,
    output wire [AW:0]      wr_count, // valid in w_clk domain

    input  wire             r_clk,
    input  wire             r_rst_n,
    input  wire             rd_en,
    output wire [DW-1:0]    rd_data,
    output reg              empty
);

    localparam DEPTH = (1 << AW);

    //--------------------------------------------------------------------------
    // memory
    //--------------------------------------------------------------------------
    reg [DW-1:0] mem [0:DEPTH-1];

    //--------------------------------------------------------------------------
    // Gray helpers
    //--------------------------------------------------------------------------
    function [AW:0] bin2gray(input [AW:0] b);
        begin
            bin2gray = (b >> 1) ^ b;
        end
    endfunction

    function [AW:0] gray2bin(input [AW:0] g);
        integer k;
        reg [AW:0] b;
        begin
            b[AW] = g[AW];
            for (k = AW-1; k >= 0; k = k-1)
                b[k] = b[k+1] ^ g[k];
            gray2bin = b;
        end
    endfunction

    //==========================================================================
    // WRITE DOMAIN
    //==========================================================================
    reg [AW:0] wbin, wgray;
    reg [AW:0] wq1_rgray, wq2_rgray;

    wire       do_write = wr_en & ~full;
    wire [AW:0] wnext_bin  = wbin + {{AW{1'b0}}, do_write};
    wire [AW:0] wnext_gray = bin2gray(wnext_bin);
    wire [AW:0] rbin_in_w  = gray2bin(wq2_rgray);

    // full condition evaluated against the NEXT gray pointer, then registered
    wire full_next =
        (wnext_gray == {~wq2_rgray[AW:AW-1], wq2_rgray[AW-2:0]});

    assign wr_count = wbin - rbin_in_w;

    always @(posedge w_clk or negedge w_rst_n) begin
        if (!w_rst_n) begin
            wbin  <= 0;
            wgray <= 0;
            full  <= 1'b0;
        end else begin
            wbin  <= wnext_bin;
            wgray <= wnext_gray;
            full  <= full_next;
        end
    end

    always @(posedge w_clk) begin
        if (do_write)
            mem[wbin[AW-1:0]] <= wr_data;
    end

    // read pointer Gray -> write domain (2 FF)
    always @(posedge w_clk or negedge w_rst_n) begin
        if (!w_rst_n) begin
            wq1_rgray <= 0;
            wq2_rgray <= 0;
        end else begin
            wq1_rgray <= rgray;
            wq2_rgray <= wq1_rgray;
        end
    end

    //==========================================================================
    // READ DOMAIN
    //==========================================================================
    reg [AW:0] rbin, rgray;
    reg [AW:0] rq1_wgray, rq2_wgray;

    wire       do_read  = rd_en & ~empty;
    wire [AW:0] rnext_bin  = rbin + {{AW{1'b0}}, do_read};
    wire [AW:0] rnext_gray = bin2gray(rnext_bin);

    // empty condition against the NEXT gray pointer, then registered
    wire empty_next = (rnext_gray == rq2_wgray);

    assign rd_data = mem[rbin[AW-1:0]];

    always @(posedge r_clk or negedge r_rst_n) begin
        if (!r_rst_n) begin
            rbin   <= 0;
            rgray  <= 0;
            empty  <= 1'b1;
        end else begin
            rbin  <= rnext_bin;
            rgray <= rnext_gray;
            empty <= empty_next;
        end
    end

    // write pointer Gray -> read domain (2 FF)
    always @(posedge r_clk or negedge r_rst_n) begin
        if (!r_rst_n) begin
            rq1_wgray <= 0;
            rq2_wgray <= 0;
        end else begin
            rq1_wgray <= wgray;
            rq2_wgray <= rq1_wgray;
        end
    end

endmodule
`default_nettype wire
