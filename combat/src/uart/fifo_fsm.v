// =========================================================================
// MODULE: fifo_fsm

//  Synchronous FIFO controller with parameterized data width and depth
//  (2^W entries). Provides empty / full / almost_empty flags and a word
//  counter for the UART TX path. RAM is inferred for XST mapping."
//
//  Target: Xilinx Spartan-6 (XC6SLX9) / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =========================================================================
`timescale 1ns / 1ps

module fifo_fsm #(
    parameter B        = 8, // data word width
    parameter W        = 4, // address width (depth = 2^W)
    parameter AE_LEVEL = 4  // Almost Empty threshold
)( 
    input  wire         clk,
    input  wire         rst,
    input  wire         rd,
    input  wire         wr,
    input  wire [B-1:0] w_data,
    output wire [B-1:0] r_data,
    output wire         empty,
    output wire         full,
    output wire         almost_empty // fill level below AE_LEVEL
);
    
    localparam D = 2**W; // FIFO depth
    
    reg [B-1:0] array_reg [0:D-1]; 
    
    reg [W-1:0] w_ptr_reg, w_ptr_next;
    reg [W-1:0] r_ptr_reg, r_ptr_next;
    reg         full_reg,  full_next;
    reg         empty_reg, empty_next;
    
    wire [W-1:0] w_ptr_succ;
    wire [W-1:0] r_ptr_succ;
    wire         wr_en;
    
    // --------------------------------------------------------
    // Word counter (fill level)
    // --------------------------------------------------------
    wire [W-1:0] ptr_diff = w_ptr_reg - r_ptr_reg;
    
    wire [W:0] word_count = (full_reg)  ? D :
                            (empty_reg) ? 0 :
                            {1'b0, ptr_diff};
                            
    assign almost_empty = (word_count <= AE_LEVEL);
    
    // --------------------------------------------------------
    // RAM (inferred - maps to LUTRAM/BRAM)
    // --------------------------------------------------------
    assign wr_en = wr & ~full_reg;
    
    always @(posedge clk) begin
        if (wr_en) array_reg[w_ptr_reg] <= w_data;
    end
    
    assign r_data = array_reg[r_ptr_reg];
     
    // --------------------------------------------------------
    // Sequential logic: pointers, word count and flags
    // --------------------------------------------------------
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            w_ptr_reg <= 0;
            r_ptr_reg <= 0;
            full_reg  <= 1'b0;
            empty_reg <= 1'b1;
        end else begin
            w_ptr_reg <= w_ptr_next;
            r_ptr_reg <= r_ptr_next;
            full_reg  <= full_next;
            empty_reg <= empty_next;
        end
    end
            
    assign w_ptr_succ = w_ptr_reg + 1'b1;
    assign r_ptr_succ = r_ptr_reg + 1'b1;  
    
    always @(*) begin
        w_ptr_next = w_ptr_reg;
        r_ptr_next = r_ptr_reg;
        full_next  = full_reg;
        empty_next = empty_reg;      
        
        case ({wr, rd})
            2'b01: begin // Read
                if (!empty_reg) begin
                    r_ptr_next = r_ptr_succ;
                    full_next  = 1'b0;
                    if (r_ptr_succ == w_ptr_reg) empty_next = 1'b1;   
                end 
            end
            2'b10: begin // Write
                if (!full_reg) begin
                    w_ptr_next = w_ptr_succ; 
                    empty_next = 1'b0;
                    if (w_ptr_succ == r_ptr_reg) full_next = 1'b1;
                end
            end 
            2'b11: begin // Read & Write
                w_ptr_next = w_ptr_succ;
                r_ptr_next = r_ptr_succ;
            end
            default: ;
        endcase 
    end
    
    assign full  = full_reg;
    assign empty = empty_reg;
            
endmodule
