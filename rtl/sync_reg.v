`timescale 1ns/1ps
//==============================================================================
// sync_reg : two-flip-flop metastability synchronizer, sample clock domain
//==============================================================================
`default_nettype none
module sync_reg #(
    parameter WIDTH     = 2,
    parameter [WIDTH-1:0] RESET_VAL = 0
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] d,
    output reg  [WIDTH-1:0] q
);
    reg [WIDTH-1:0] meta;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            meta <= RESET_VAL;
            q    <= RESET_VAL;
        end else begin
            meta <= d;
            q    <= meta;
        end
    end
endmodule
`default_nettype wire
