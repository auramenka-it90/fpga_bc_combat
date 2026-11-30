// =========================================================================
// MODULE: uart_full

//  Full UART co-processor on the CPU bus: register file (DIV, TX FIFO,
//  STATUS, CTRL, START_RX, NBYTE_RX, READ_RAM, PTR_RAM) plus v2 extensions
//  (UART_ID presence stamp, atomic UART_STROB writes, parity/frame/timeout/
//  lost error counters). Wraps uart_rx_plus_ram (RX) and uart_half_tx (TX)."
//
//  Target: Xilinx Spartan-6 (XC6SLX9) / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =========================================================================
`timescale 1ns / 1ps    

module uart_full #(
    parameter BUS_W = 16,   // FSMC data bus width
    parameter B     = 8,    // UART data word size
    parameter STOP  = 2,    // number of stop bits
    parameter N     = 16,   // divider ratio (ticks per bit)
    parameter R_A_L = 4,    // RX RAM size (2^R_A_L)
    parameter W_TX  = 4,    // TX FIFO size (2^W_TX)
    parameter AE_TX = 4     // Almost Empty level for TX FIFO
)( 
    input  wire             clk,
    input  wire             rst,
    input  wire [BUS_W-1:0] din,
    output wire [BUS_W-1:0] dout,
    input  wire [5:0]       addr,   
    input  wire             wr,
    input  wire             rd,
    output wire             interrupt,
    input  wire             rx,
    output wire             tx,
    output wire             ten
);
    
    // Register addresses
    localparam _P_ADDR_UART_DIV      = 6'b00_0000; 
    localparam _P_ADDR_UART_FIFO_TX  = 6'b00_0001; 
    localparam _P_ADDR_UART_STATUS   = 6'b00_0010; 
    localparam _P_ADDR_UART_CTRL     = 6'b00_0011;
    localparam _P_ADDR_UART_START_RX = 6'b00_0100;
    localparam _P_ADDR_UART_NBYTE_RX = 6'b00_0101;  
    localparam _P_ADDR_UART_READ_RAM = 6'b00_0110; 
    localparam _P_ADDR_UART_PTR_RAM  = 6'b00_0111;
    // New v2 registers
    localparam _P_ADDR_UART_STROB      = 6'b00_1000; // write 1: clear RX int, write 2: clear TX int
    localparam _P_ADDR_UART_ID         = 6'b00_1001; // read 16'hD00X = v2 present (low nibble = build stamp), old RTL reads 0
    localparam _P_ADDR_UART_CNT_PARITY = 6'b00_1010; // read & clear
    localparam _P_ADDR_UART_CNT_FRAME  = 6'b00_1011; // read & clear
    localparam _P_ADDR_UART_CNT_TIMEOUT= 6'b00_1100; // read & clear
    localparam _P_ADDR_UART_CNT_LOST   = 6'b00_1101; // read & clear
    
    // Write strobes
    wire wr_uart_div      = (addr == _P_ADDR_UART_DIV)      ? wr : 1'b0; 
    wire wr_uart_fifo_tx  = (addr == _P_ADDR_UART_FIFO_TX)  ? wr : 1'b0; 
    wire wr_uart_ctrl     = (addr == _P_ADDR_UART_CTRL)     ? wr : 1'b0;
    wire wr_uart_nbyte_rx = (addr == _P_ADDR_UART_NBYTE_RX) ? wr : 1'b0;
    wire wr_uart_read_ptr = (addr == _P_ADDR_UART_PTR_RAM)  ? wr : 1'b0;
    wire wr_uart_start_rx = (addr == _P_ADDR_UART_START_RX) ? wr : 1'b0;
    wire wr_uart_strob     = (addr == _P_ADDR_UART_STROB)   ? wr : 1'b0;
    wire strobe_clr_rx_int = wr_uart_strob & din[0];
    wire strobe_clr_tx_int = wr_uart_strob & din[1];
    // D005: atomic CTRL bit modify (no read-modify-write from CPU needed)
    wire strobe_set_rxen   = wr_uart_strob & din[2];
    wire strobe_clr_rxen   = wr_uart_strob & din[3];
    wire strobe_set_txint  = wr_uart_strob & din[4];
    wire strobe_clr_txint  = wr_uart_strob & din[5];
    
    // Read strobes
    wire rd_uart_status        = (addr == _P_ADDR_UART_STATUS)   ? rd : 1'b0; 
    wire rd_uart_ctrl          = (addr == _P_ADDR_UART_CTRL)     ? rd : 1'b0;
    wire rd_uart_read_ram      = (addr == _P_ADDR_UART_READ_RAM) ? rd : 1'b0;
    wire rst_uart_interrupt_tx = (addr == _P_ADDR_UART_FIFO_TX)  ? rd : 1'b0;
    wire rd_uart_id          = (addr == _P_ADDR_UART_ID)          ? rd : 1'b0;
    wire rd_cnt_parity       = (addr == _P_ADDR_UART_CNT_PARITY)  ? rd : 1'b0;
    wire rd_cnt_frame        = (addr == _P_ADDR_UART_CNT_FRAME)   ? rd : 1'b0;
    wire rd_cnt_timeout      = (addr == _P_ADDR_UART_CNT_TIMEOUT) ? rd : 1'b0;
    wire rd_cnt_lost         = (addr == _P_ADDR_UART_CNT_LOST)    ? rd : 1'b0;
    
    wire [15:0] cnt_parity;
    wire [15:0] cnt_frame;
    wire [15:0] cnt_timeout_err;
    wire [15:0] cnt_byte_lost;

    // v2 fix: synchronized read-strobe handling. FSMC rd strobe is asynchronous:
    // 2FF-sync it, generate a single synchronous rising pulse used BOTH for
    // snapshot capture (data seen by CPU) and for the counter clear pulse.
    // The old design cleared the counter with the raw async strobe and
    // re-armed the latch on glitched edges - proven phantom-count source.
    reg [15:0] lat_cnt_parity;
    reg [15:0] lat_cnt_frame;
    reg [15:0] lat_cnt_timeout;
    reg [15:0] lat_cnt_lost;
    reg [2:0] sh_p, sh_f, sh_t, sh_l;
    wire clr_cnt_parity  = sh_p[1] & ~sh_p[2];
    wire clr_cnt_frame   = sh_f[1] & ~sh_f[2];
    wire clr_cnt_timeout = sh_t[1] & ~sh_t[2];
    wire clr_cnt_lost    = sh_l[1] & ~sh_l[2];

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            lat_cnt_parity  <= 16'd0;
            lat_cnt_frame   <= 16'd0;
            lat_cnt_timeout <= 16'd0;
            lat_cnt_lost    <= 16'd0;
            sh_p <= 3'd0;
            sh_f <= 3'd0;
            sh_t <= 3'd0;
            sh_l <= 3'd0;
        end else begin
            sh_p <= {sh_p[1:0], rd_cnt_parity};
            sh_f <= {sh_f[1:0], rd_cnt_frame};
            sh_t <= {sh_t[1:0], rd_cnt_timeout};
            sh_l <= {sh_l[1:0], rd_cnt_lost};
            if (sh_p[1] && !sh_p[2]) lat_cnt_parity  <= cnt_parity;
            if (sh_f[1] && !sh_f[2]) lat_cnt_frame   <= cnt_frame;
            if (sh_t[1] && !sh_t[2]) lat_cnt_timeout <= cnt_timeout_err;
            if (sh_l[1] && !sh_l[2]) lat_cnt_lost    <= cnt_byte_lost;
        end
    end
    
    wire [B-1:0] data_from_rx;
    
    // Registers
    reg [15:0]  reg_uart_div;  // divider for the rate accumulator
    reg [B-1:0] reg_uart_ctrl; // control register
    
    // Control bit decode
    wire rx_enable             = reg_uart_ctrl[0];
    wire enable_parity         = reg_uart_ctrl[1];  
    wire odd0_even1_parity     = reg_uart_ctrl[2];       
    wire xor_sum_without_START = reg_uart_ctrl[3]; 
    wire tx_enable             = reg_uart_ctrl[4];
    wire reset_interrupt_rx    = reg_uart_ctrl[5];  
    wire enable_interrupt_tx   = reg_uart_ctrl[6];  
    wire enable_interrupt_rx   = reg_uart_ctrl[7]; 
    
    wire empty, full;
    wire interrupt_int_rx, interrupt_int_tx;
    
    // Registers and control
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            reg_uart_div  <= 0;
            reg_uart_ctrl <= 0; 
        end else begin
            if (wr_uart_div)  reg_uart_div  <= din[15:0];
            if (wr_uart_ctrl) begin
                reg_uart_ctrl <= din[B-1:0];
            end else begin
                // D005: atomic single-bit modify via STROB (priority-free, one per write)
                if (strobe_set_rxen)  reg_uart_ctrl[0] <= 1'b1;
                if (strobe_clr_rxen)  reg_uart_ctrl[0] <= 1'b0;
                if (strobe_set_txint) reg_uart_ctrl[6] <= 1'b1;
                if (strobe_clr_txint) reg_uart_ctrl[6] <= 1'b0;
            end
        end
    end
    
    // Output multiplexer to the bus (padded to BUS_W)
   /* assign dout = (rd_uart_status)   ? { {(BUS_W-4){1'b0}}, interrupt_int_tx, interrupt_int_rx, empty, full } :
                  (rd_uart_ctrl)     ? { {(BUS_W-B){1'b0}}, reg_uart_ctrl } :
                  (rd_uart_read_ram) ? { {(BUS_W-B){1'b0}}, data_from_rx } :
                  {BUS_W{1'b0}};
    */  
	assign dout = (rd_uart_status) ? { {(BUS_W-4){1'b0}},(interrupt_int_tx & enable_interrupt_tx),
                                   (interrupt_int_rx & enable_interrupt_rx),
                                   empty, full } :
                  (rd_uart_ctrl)     ? { {(BUS_W-B){1'b0}}, reg_uart_ctrl } :
                  (rd_uart_read_ram) ? { {(BUS_W-B){1'b0}}, data_from_rx } :
                   (rd_uart_id)       ? 16'hD009 :
                   (rd_cnt_parity)    ? lat_cnt_parity :
                   (rd_cnt_frame)     ? lat_cnt_frame :
                   (rd_cnt_timeout)   ? lat_cnt_timeout :
                   (rd_cnt_lost)      ? lat_cnt_lost :
                   {BUS_W{1'b0}};
    // -------------------------------------------------------------------------
    // Rate counter (Phase Accumulator)
    // -------------------------------------------------------------------------
    reg [16:0] acc_uart_div; 
    
    always @(posedge clk or posedge rst) begin
        if (rst) acc_uart_div <= 0;  
        else     acc_uart_div <= {1'b0, acc_uart_div[15:0]} + reg_uart_div;
    end
    
    wire tick = acc_uart_div[16]; // pulse for the divider
    
    // -------------------------------------------------------------------------
    // UART TX + FIFO
    // -------------------------------------------------------------------------
    wire rx_internal = (rx_enable) ? rx : 1'b1;
    
    uart_tx_fifo #(
        .B(B), .STOP(STOP), .N(N), .W(W_TX), .AE_LEVEL(AE_TX)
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
        .rst_interrupt (rst_uart_interrupt_tx | strobe_clr_tx_int),
        .tx            (tx)
    );   
    
    // -------------------------------------------------------------------------
    // UART RX + RAM
    // -------------------------------------------------------------------------
    uart_rx_plus_ram #(
        .B(B), .STOP(STOP), .N(N), .R_A_L(R_A_L)
    ) uart_rx_fsm_inst (
        .clk                   (clk),
        .rst                   (rst),
        .tick                  (tick),
        .ena_parity            (enable_parity),
        .odd0_even1            (odd0_even1_parity),
        .xor_sum_without_start (xor_sum_without_START),
        .din                   (din[B-1:0]),
        .dout                  (data_from_rx),
        .wr                    ({wr_uart_read_ptr, wr_uart_start_rx, wr_uart_nbyte_rx}),
        .rd                    (rd_uart_read_ram),
        .interrupt             (interrupt_int_rx),
        .rst_interrupt         (reset_interrupt_rx | strobe_clr_rx_int),
        .cnt_parity            (cnt_parity),
        .cnt_frame             (cnt_frame),
        .cnt_timeout_err       (cnt_timeout_err),
        .cnt_byte_lost         (cnt_byte_lost),
        .rd_cnt_parity         (clr_cnt_parity),
        .rd_cnt_frame          (clr_cnt_frame),
        .rd_cnt_timeout        (clr_cnt_timeout),
        .rd_cnt_lost           (clr_cnt_lost),
        .rx                    (rx_internal)
    );    
        
    assign ten       = tx_enable;
    assign interrupt = (enable_interrupt_rx & interrupt_int_rx) | (enable_interrupt_tx & interrupt_int_tx);    
    
endmodule
