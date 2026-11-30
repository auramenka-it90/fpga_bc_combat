// =========================================================================
// MODULE: uart_tx_plus_fifo

//  TX FIFO (fifo_fsm) plus uart_tx wrapper: auto-starts transmission when
//  data is present and reports Empty / Almost-Empty status to the CPU side."
//
//  Target: Xilinx Spartan-6 (XC6SLX9) / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =========================================================================
`timescale 1ns / 1ps

module uart_tx_fifo #(
    parameter B        = 8,     
    parameter STOP     = 2,     
    parameter N        = 16,    
    parameter W        = 4,     
    parameter AE_LEVEL = 4  // Almost Empty threshold
)(
    input  wire         clk,
    input  wire         rst, 
    input  wire         tick,
    input  wire         ena_parity,
    input  wire         odd0_even1,
    input  wire         wr,
    input  wire [B-1:0] din,
    output wire         empty,
    output wire         full,     
    output wire         interrupt,
    input  wire         rst_interrupt,
    output wire         tx
);                          
    
    wire [B-1:0] data_from_fifo;    
    wire         tx_done;
    wire         empty_int;
    wire         almost_empty_int;
    
    assign empty = empty_int;
    
    // --------------------------------------------------------
    // FIFO
    // --------------------------------------------------------
    fifo_fsm #(
        .B(B), .W(W), .AE_LEVEL(AE_LEVEL)
    ) fifo_fsm_inst (
        .clk          (clk),
        .rst          (rst),
        .rd           (tx_done),
        .wr           (wr),
        .w_data       (din),
        .r_data       (data_from_fifo),
        .empty        (empty_int),
        .full         (full),
        .almost_empty (almost_empty_int)
    );
    
    // --------------------------------------------------------
    // UART TX Core
    // --------------------------------------------------------
    uart_tx #(
        .B(B), .STOP(STOP), .N(N)
    ) uart_tx_inst (
        .clk        (clk),
        .rst        (rst),
        .ena_parity (ena_parity),
        .odd0_even1 (odd0_even1),
        .start      (~empty_int), // start TX while FIFO is not empty
        .tick       (tick),
        .din        (data_from_fifo),
        .tx_out     (tx),
        .tx_done    (tx_done)
    );      
    
    // --------------------------------------------------------
    // Status flip-flops (for Empty and Almost Empty)
    // --------------------------------------------------------
    reg  interrupt_int;
    wire empty_edge;
    wire ae_edge;
    
    // Event 1: FIFO became non-empty (start condition)
    one_shoot_r empty_rising_edge (
        .clk(clk), .rst(rst), .din(empty_int), .dout(empty_edge)
    );
    
    // Event 2: FIFO crossed the Almost Empty level
    one_shoot_r ae_rising_edge (
        .clk(clk), .rst(rst), .din(almost_empty_int), .dout(ae_edge)
    );
    
    always @(posedge clk or posedge rst) begin
        if (rst)
            interrupt_int <= 1'b0;  
        else if (empty_edge | ae_edge) // latch on any of the two events
            interrupt_int <= 1'b1;  
        else if (rst_interrupt) 
            interrupt_int <= 1'b0;      
    end
    
    assign interrupt = interrupt_int;
    
endmodule
