// =========================================================================
// MODULE: one_shoot_f

//  Generates a single clock-period pulse on the falling edge of din."
//
//  Target: Xilinx Spartan-6 (XC6SLX9) / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =========================================================================
`timescale 1ns / 1ps

// 1 period clk pulse from falling edge of din
module one_shoot_f (
    input  wire clk,
    input  wire rst,
    input  wire din,
    output reg  dout
);

    reg din_delay;
    reg din_delay1;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            din_delay  <= 1'b0;
            din_delay1 <= 1'b0;
            dout       <= 1'b0;
        end else begin
            din_delay  <= din;
            din_delay1 <= din_delay;
            dout       <= ~din_delay & din_delay1;
        end
    end
    
endmodule
