// =========================================================================
// MODULE: uart_half_tx

//  Register-mapped transmit subsystem used by uart_full: DIV divider with
//  16-bit accumulate / tick generator, control register and an instance of
//  uart_tx_plus_fifo behind a CPU read multiplexer."
//
//  Target: Xilinx Spartan-6 (XC6SLX9) / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =========================================================================
`timescale 1ns / 1ps

module uart_half_tx #(
    parameter BUS_W = 16,   // CPU bus data width (FSMC)
    parameter B     = 8,    // UART data word size
    parameter STOP  = 2,    // number of stop bits
    parameter N     = 16,   // divider ratio (ticks per bit)
    parameter W_TX  = 4,    // TX FIFO size (2**W_TX entries)
    parameter AE_TX = 4     // Almost Empty level for TX FIFO
)( 
    input  wire             clk,
    input  wire             rst,
    input  wire [BUS_W-1:0] din,
    output wire [BUS_W-1:0] dout,
    input  wire [5:0]       addr,   // 6-bit register address
    input  wire             wr,
    input  wire             rd,
    output wire             interrupt,
    output wire             tx,
    output wire             ten
);
    
    // ADDRESS REGISTERS (6-bit space)
    localparam _P_ADDR_UART_DIV     = 6'b00_0000; 
    localparam _P_ADDR_UART_FIFO_TX = 6'b00_0001; 
    localparam _P_ADDR_UART_STATUS  = 6'b00_0010; 
    localparam _P_ADDR_UART_CTRL    = 6'b00_0011;
    
    // Local wires for write enable
    wire wr_uart_div     = (addr == _P_ADDR_UART_DIV)     ? wr : 1'b0;      
    wire wr_uart_fifo_tx = (addr == _P_ADDR_UART_FIFO_TX) ? wr : 1'b0; 
    wire wr_uart_ctrl    = (addr == _P_ADDR_UART_CTRL)    ? wr : 1'b0;
    
    // Local wires for read enable
    wire rd_uart_status        = (addr == _P_ADDR_UART_STATUS)  ? rd : 1'b0; 
    wire rd_uart_ctrl          = (addr == _P_ADDR_UART_CTRL)    ? rd : 1'b0;
    wire rst_uart_interrupt_tx = (addr == _P_ADDR_UART_FIFO_TX) ? rd : 1'b0;
    
    // Registers
    reg [15:0]  reg_uart_div;  // divider value (bit rate setting)
    reg [B-1:0] reg_uart_ctrl; // control register (8 bit)
    
    // Control bits
    wire enable_parity       = reg_uart_ctrl[1];    
    wire odd0_even1_parity   = reg_uart_ctrl[2];       
    wire tx_enable           = reg_uart_ctrl[4];
    wire enable_interrupt_tx = reg_uart_ctrl[6];    
    
    wire empty, full, interrupt_int_tx;
    
    // Write Logic
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            reg_uart_div  <= 0;
            reg_uart_ctrl <= 0;   
        end else begin
            if (wr_uart_div)  reg_uart_div  <= din[15:0];
            if (wr_uart_ctrl) reg_uart_ctrl <= din[B-1:0];
        end
    end
        
    // Read Logic (8-bit value widened onto the BUS_W bus)
    assign dout = (rd_uart_status) ? { {(BUS_W-4){1'b0}}, interrupt_int_tx, 1'b0, empty, full } :
                  (rd_uart_ctrl)   ? { {(BUS_W-B){1'b0}}, reg_uart_ctrl } :
                  {BUS_W{1'b0}};
     
    // =========================================================================
    // Clock divider UART (Fractional Phase Accumulator)
    // =========================================================================
    reg [16:0] acc_uart_div; // 17 bits (16-bit register + 1 carry bit)
    
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            acc_uart_div <= 0;  
        end else begin
            // wrap the accumulator into the 16-bit counter field
            acc_uart_div <= {1'b0, acc_uart_div[15:0]} + reg_uart_div;
        end                                      
    end
    
    // Bit tick generator: one-clk pulse on 16-bit accumulator overflow
    wire tick = acc_uart_div[16];
    
    // =========================================================================
    // UART TX + FIFO Inst
    // =========================================================================
    uart_tx_fifo #(
        .B(B), .STOP(STOP), .N(N), .W(W_TX), .AE_LEVEL(AE_TX) // pass geometry down
    ) uart_tx_fifo_inst (   
        .clk           (clk),
        .rst           (rst),
        .tick          (tick),
        .ena_parity    (enable_parity),
        .odd0_even1    (odd0_even1_parity),
        .wr            (wr_uart_fifo_tx),
        .din           (din[B-1:0]),
        .empty         (empty),
        .full          (full), 
        .interrupt     (interrupt_int_tx),
        .rst_interrupt (rst_uart_interrupt_tx),
        .tx            (tx)
    );   
        
    assign ten       = tx_enable;
    assign interrupt = enable_interrupt_tx & interrupt_int_tx;    
    
endmodule
