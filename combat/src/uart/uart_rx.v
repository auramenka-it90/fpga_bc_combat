// =========================================================================
// MODULE: uart_rx

//  UART receiver: bit-level FSM with N-tick oversampling, configurable
//  parity polarity, registered parity/framing error pulses (v2)."
//
//  Target: Xilinx Spartan-6 (XC6SLX9) / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =========================================================================
`timescale 1ns / 1ps

module uart_rx #(
    parameter B    = 8,     // number of bits
    parameter STOP = 2,     // number of stop bits (not strictly used in RX here)
    parameter N    = 16     // ticks per bit
)(
    input  wire         clk,
    input  wire         rst,
    input  wire         ena_parity,
    input  wire         odd0_even1,
    input  wire         tick,
    output wire [B-1:0] dout,   
    input  wire         rx_in,    
    output reg          rx_done,
    output wire         parity_err,
    output wire         framing_err
);     
    
    // FSM States
    localparam [2:0] S_IDLE   = 3'b000, 
                     S_START  = 3'b001, 
                     S_DATA   = 3'b010, 
                     S_STOP   = 3'b011, 
                     S_PARITY = 3'b100, 
                     S_DONE   = 3'b101;
    
    reg [2:0]   state_reg, state_next;
    reg [4:0]   s_reg,     s_next;      // counter tick
    reg [3:0]   n_reg,     n_next;      // counter bit
    reg [B-1:0] b_reg,     b_next;      // shift register
    
    // 2-stage synchronizer for async RX input
    reg rx_in_delay;        
    reg rx;                 
    
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            rx_in_delay <= 1'b1;
            rx          <= 1'b1;
        end else begin
            rx_in_delay <= rx_in;
            rx          <= rx_in_delay;
        end
    end
    
    // FSM Registers
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state_reg <= S_IDLE;
            s_reg     <= 0;
            n_reg     <= 0;
            b_reg     <= 0;
        end else begin
            state_reg <= state_next;
            s_reg     <= s_next;
            n_reg     <= n_next;
            b_reg     <= b_next;
        end
    end
    
    // D3b: registered error pulses - immune to combinational decode glitches
    // (asserted one clock after the event cycle, sampled from settled FF values)
    reg parity_err_r;
    reg framing_err_r;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            parity_err_r  <= 1'b0;
            framing_err_r <= 1'b0;
        end else begin
            parity_err_r  <= (state_reg == S_PARITY) && tick && (s_reg == (N-1)) &&
                             (odd0_even1 ? (rx != ^b_reg) : (rx != ~^b_reg));
            framing_err_r <= (state_reg == S_STOP) && tick && (s_reg == (N-1)) && (rx != 1'b1);
        end
    end
    assign parity_err  = parity_err_r;
    assign framing_err = framing_err_r;
    
    // FSM Next-State Logic (Combinational)
    always @(*) begin
        // Default assignments to avoid latches (blocking '=')
        state_next = state_reg;
        s_next     = s_reg;
        n_next     = n_reg;
        b_next     = b_reg;
        rx_done    = 1'b0;
        
        case (state_reg)
            S_IDLE: begin
                if (rx == 1'b0) begin
                    s_next     = 0;
                    state_next = S_START;   
                end 
            end 
            
            S_START: begin
                if (tick) begin 
                    if (s_reg == (N/2-1)) begin // Sample at the middle of start bit
                        s_next = 0;
                        n_next = 0;
                        if (rx == 1'b0)   
                            state_next = S_DATA;
                        else
                            state_next = S_IDLE;
                    end else begin
                        s_next = s_reg + 1'b1;
                    end 
                end 
            end
            
            S_DATA: begin
                if (tick) begin
                    if (s_reg == (N-1)) begin   
                        s_next = 0;
                        b_next = {rx, b_reg[B-1:1]}; 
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
                    if (s_reg == (N-1)) begin   
                        s_next = 0;
                        if (odd0_even1) begin
                            if (rx == ^b_reg)
                                state_next = S_STOP;
                            else begin
                                state_next = S_IDLE; // Parity error counted by registered pulse below
                            end
                        end else begin
                            if (rx == ~^b_reg)
                                state_next = S_STOP;
                            else begin
                                state_next = S_IDLE; // Parity error counted by registered pulse below
                            end
                        end
                    end else begin
                        s_next = s_reg + 1'b1; 
                    end 
                end
            end                                                                  
            
            S_STOP: begin
                if (tick) begin
                    if (s_reg == (N-1)) begin // Receive - always wait for 1 STOP bit
                        if (rx == 1'b1)
                            state_next = S_DONE;
                        else begin
                            state_next  = S_IDLE; // Framing error counted by registered pulse below
                        end
                    end else begin
                        s_next = s_reg + 1'b1;
                    end 
                end    
            end    
            
            S_DONE: begin
               rx_done    = 1'b1;
               state_next = S_IDLE;
            end
            
            default: state_next = S_IDLE;
        endcase 
    end
    
    assign dout = b_reg;
    
endmodule
