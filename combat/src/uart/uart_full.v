`timescale 1ns / 1ps    

module uart_full #(
    parameter BUS_W = 16,   // Ширина шины FSMC
    parameter B     = 8,    // Ширина данных UART
    parameter STOP  = 2,    // Стоп-биты
    parameter N     = 16,   // Оверсэмплинг
    parameter R_A_L = 4,    // Глубина RX RAM (2^R_A_L)
    parameter W_TX  = 4,    // Глубина TX FIFO (2^W_TX)
    parameter AE_TX = 4     // Порог Almost Empty для TX FIFO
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
    
    // Адреса регистров
    localparam _P_ADDR_UART_DIV      = 6'b00_0000; 
    localparam _P_ADDR_UART_FIFO_TX  = 6'b00_0001; 
    localparam _P_ADDR_UART_STATUS   = 6'b00_0010; 
    localparam _P_ADDR_UART_CTRL     = 6'b00_0011;
    localparam _P_ADDR_UART_START_RX = 6'b00_0100;
    localparam _P_ADDR_UART_NBYTE_RX = 6'b00_0101;  
    localparam _P_ADDR_UART_READ_RAM = 6'b00_0110; 
    localparam _P_ADDR_UART_PTR_RAM  = 6'b00_0111;
    
    // Дешифрация записи
    wire wr_uart_div      = (addr == _P_ADDR_UART_DIV)      ? wr : 1'b0; 
    wire wr_uart_fifo_tx  = (addr == _P_ADDR_UART_FIFO_TX)  ? wr : 1'b0; 
    wire wr_uart_ctrl     = (addr == _P_ADDR_UART_CTRL)     ? wr : 1'b0;
    wire wr_uart_nbyte_rx = (addr == _P_ADDR_UART_NBYTE_RX) ? wr : 1'b0;
    wire wr_uart_read_ptr = (addr == _P_ADDR_UART_PTR_RAM)  ? wr : 1'b0;
    wire wr_uart_start_rx = (addr == _P_ADDR_UART_START_RX) ? wr : 1'b0;
    
    // Дешифрация чтения
    wire rd_uart_status        = (addr == _P_ADDR_UART_STATUS)   ? rd : 1'b0; 
    wire rd_uart_ctrl          = (addr == _P_ADDR_UART_CTRL)     ? rd : 1'b0;
    wire rd_uart_read_ram      = (addr == _P_ADDR_UART_READ_RAM) ? rd : 1'b0;
    wire rst_uart_interrupt_tx = (addr == _P_ADDR_UART_FIFO_TX)  ? rd : 1'b0;
    
    wire [B-1:0] data_from_rx;
    
    // Регистры
    reg [15:0]  reg_uart_div;  // Инкремент для аккумулятора фазы
    reg [B-1:0] reg_uart_ctrl; // Регистр управления
    
    // Биты управления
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
    
    // Запись в регистры
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            reg_uart_div  <= 0;
            reg_uart_ctrl <= 0; 
        end else begin
            if (wr_uart_div)  reg_uart_div  <= din[15:0];
            if (wr_uart_ctrl) reg_uart_ctrl <= din[B-1:0];
        end
    end
    
    // Чтение из регистров (с добивкой нулями до BUS_W)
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
                  {BUS_W{1'b0}};		  
    // -------------------------------------------------------------------------
    // Дробный делитель частоты (Phase Accumulator)
    // -------------------------------------------------------------------------
    reg [16:0] acc_uart_div; 
    
    always @(posedge clk or posedge rst) begin
        if (rst) acc_uart_div <= 0;  
        else     acc_uart_div <= {1'b0, acc_uart_div[15:0]} + reg_uart_div;
    end
    
    wire tick = acc_uart_div[16]; // Импульс при переполнении
    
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
        .rst_interrupt (rst_uart_interrupt_tx),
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
        .rst_interrupt         (reset_interrupt_rx),
        .rx                    (rx_internal)
    );    
        
    assign ten       = tx_enable;
    assign interrupt = (enable_interrupt_rx & interrupt_int_rx) | (enable_interrupt_tx & interrupt_int_tx);    
    
endmodule