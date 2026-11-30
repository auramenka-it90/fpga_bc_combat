// =========================================================================
// MODULE: uart_tx

//  UART transmitter: serializes one byte (configurable data width B and
//  STOP bits) driven by one-clock "tick" pulses supplied at the bit rate."
//
//  Target: Xilinx Spartan-6 (XC6SLX9) / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =========================================================================
`timescale 1ns / 1ps

module uart_tx #(
    parameter B    = 8,     // number of bits
    parameter STOP = 2,     // number of stop bits
    parameter N    = 16     // ticks per bit
)(
    input  wire         clk,
    input  wire         rst,
    input  wire         ena_parity,
    input  wire         odd0_even1,
    input  wire         start,
    input  wire         tick,
    input  wire [B-1:0] din, 
    output wire         tx_out,
    output reg          tx_done
);
    
    // FSM States
    localparam [2:0] S_IDLE   = 3'b000, 
                     S_START  = 3'b001, 
                     S_DATA   = 3'b010, 
                     S_STOP   = 3'b011, 
                     S_PARITY = 3'b100, 
                     S_DONE   = 3'b101;
					 
					 
					 
    reg [2:0]   state_reg,  state_next;
    reg [5:0]   s_reg,      s_next;      // counter tick
    reg [3:0]   n_reg,      n_next;      // counter bit
    reg [B-1:0] b_reg,      b_next;      // shift register
    reg         tx_reg,     tx_next;
    reg         parity_reg, parity_next;
    
    // FSM Registers
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state_reg  <= S_IDLE;
            s_reg      <= 0;
            n_reg      <= 0;
            b_reg      <= 0;
            tx_reg     <= 1'b1;
            parity_reg <= 1'b0;
        end else begin
            state_reg  <= state_next;
            s_reg      <= s_next;
            n_reg      <= n_next;
            b_reg      <= b_next;
            tx_reg     <= tx_next;
            parity_reg <= parity_next;
        end
    end
    
    // FSM Next-State Logic (Combinational)
    always @(*) begin
        // Default assignments to avoid latches (blocking '=')
        state_next  = state_reg;
        s_next      = s_reg;
        n_next      = n_reg;
        b_next      = b_reg;
        tx_next     = tx_reg;
        parity_next = parity_reg;   
        tx_done     = 1'b0;    
        
        case (state_reg)
            S_IDLE: begin
                tx_next = 1'b1;
                if (start) begin
                    state_next = S_START;
                    s_next     = 0;
                    b_next     = din;
                end 
            end  
            
            S_START: begin
                if (tick) begin
                    tx_next = 1'b0;
                    if (s_reg == (N-1)) begin // last tick of the bit (N-1)
                        state_next = S_DATA;      
                        s_next     = 0;
                        n_next     = 0;
                        if (ena_parity) begin
                            if (odd0_even1)  
                                parity_next = ^din;
                            else
                                parity_next = ~^din;
                        end else begin
                            parity_next = 1'b1; 
                        end 
                    end else begin
                        s_next = s_reg + 1'b1; 
                    end 
                end 
            end
            
            S_DATA: begin                                                                    
                if (tick) begin
                    tx_next = b_reg[0];
                    if (s_reg == (N-1)) begin   
                        s_next = 0;
                        b_next = {1'b0, b_reg[B-1:1]};
                        if (n_reg == (B-1)) begin 
                            if (ena_parity)
                                state_next = S_PARITY;
                            else
                                state_next = S_STOP;
                        end else begin
                            n_next = n_reg + 1'b1;
                        end 
                    end else begin
                        s_next = s_reg + 1'b1;
                    end 
                end 
            end   
            
            S_PARITY: begin
                if (tick) begin
                    tx_next = parity_reg;  
                    if (s_reg == (N-1)) begin
                        s_next     = 0;
                        state_next = S_STOP;
                    end else begin
                        s_next = s_reg + 1'b1; 
                    end 
                end 
            end
            
            S_STOP: begin
                if (tick) begin
                    tx_next = 1'b1; 
                    if (s_reg == (STOP*N-1)) begin
                        s_next     = 0;
                        state_next = S_DONE;
                    end else begin
                        s_next = s_reg + 1'b1; 
                    end 
                end     
            end  
            
            S_DONE: begin
                tx_done    = 1'b1;
                state_next = S_IDLE;
            end 
            
            default: state_next = S_IDLE;
        endcase 
    end 
    
    assign tx_out = tx_reg;
    
endmodule
