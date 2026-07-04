`include "define.v"

module main (
    // --- System Clock ---
    input  wire        clk_25mHz,                
    
    // --- STM32 FSMC Interface (Parallel Bus) ---
    input  wire [`_D_F_ADDR_WIDTH_-1:0] fsmc_addr, 
    inout  wire [`_D_DATA_WIDTH_-1:0]   fsmc_data, 
    input  wire        fsmc_ne_N,                
    input  wire        fsmc_noe_N,               
    input  wire        fsmc_nwe_N,               

    // --- STM32 SPI Interface (Serial Bus) ---
    input  wire        spi_sck,                  
    input  wire        spi_mosi,                 
    input  wire        spi_nss,                  
    output wire        spi_miso,                 
    
    // --- KPA uart ---
    input  wire        gpio_0_ten,
    output wire        uart_kpa_ten0,    
    input  wire        uart_stm32_2_fpga,
    output wire        uart_fpga_2_kpa,
    input  wire        uart_kpa_2_fpga,
    output wire        uart_fpga_2_stm32,
    
    // --- VT100 uart --- 
    output wire        uart_vt100_ten,
    input  wire        uart_stm32_vt100_2_fpga,
    output wire        uart_fpga_2_vt100,
    input  wire        uart_vt100_2_fpga,
    output wire        uart_fpga_2_stm32_vt100,
    
    // --- uarts ----        
    // --- MSB (MPOS) ---
    input  wire        uart_msb_rx,
    output wire        uart_msb_tx,
    output wire        uart_msb_ten,
    // --- PSPM ---
    input  wire        uart_pspm_rx,
    output wire        uart_pspm_tx,
    output wire        uart_pspm_ten,
	
    // --- System & Hardware IO ---	 
	output wire		   adj_permission_N,
    output wire        fpga_2_stm32_interrupt_N, 
    output wire [1:0]  led,   
    output wire        tp2,
    output wire        tp3,                      // Configurable Diagnostic Output
    output wire        tp4                       // Configurable Diagnostic Output
);

    // =========================================================================
    // 1. SYSTEM CLOCKS & RESET
    // =========================================================================
    wire clk, rst, tick;
    
    system_clk_rst sys_inst (
        .ext_clk_25(clk_25mHz),
        .clk_100(clk),         // 100 MHz System Clock
        .rst_sync(rst),        // Synchronized reset
        .tick_1khz(tick)       // 1 kHz system tick
    );
	
	
	 // =========================================================================
    // 1.1 GENERATE 100ms TIMER INTERRUPT FROM 1ms TICK
    // =========================================================================
    reg [6:0] tick_100ms_counter;
    reg       tick_100ms;

    always @(posedge clk) begin
        if (rst) begin
            tick_100ms_counter <= 7'd0;
            tick_100ms         <= 1'b0;
        end else begin
            if (tick) begin
                if (tick_100ms_counter == 7'd99) begin
                    tick_100ms_counter <= 7'd0;
                    tick_100ms         <= 1'b1; // 1 clk cycle duration pulse
                end else begin
                    tick_100ms_counter <= tick_100ms_counter + 1'b1;
                    tick_100ms         <= 1'b0;
                end
            end else begin
                tick_100ms <= 1'b0;
            end
        end
    end

    // =========================================================================
    // 2. FSMC BUS INTERFACE (STM32 Parallel Bus)
    // =========================================================================
    
    // --- 2.1 Synchronization ---
    reg [2:0] ne_s, noe_s, nwe_s;
    
    always @(posedge clk) begin
        if (rst) begin
            ne_s  <= 3'b111;
            noe_s <= 3'b111;
            nwe_s <= 3'b111;
        end else begin
            ne_s  <= {ne_s[1:0],  fsmc_ne_N};
            noe_s <= {noe_s[1:0], fsmc_noe_N};
            nwe_s <= {nwe_s[1:0], fsmc_nwe_N};
        end
    end

    // --- 2.2 Control Strobes ---
    wire fsmc_rd = !ne_s[1] && !noe_s[1];
    wire fsmc_wr = !ne_s[1] && (nwe_s[2] && !nwe_s[1]);		 
	

    // --- 2.3 Address Decoding ---
    wire [`_D_F_DEV_ADDR_WIDTH_-1:0]  addr_dev_f  = fsmc_addr[`_D_F_DEV_HI_:`_D_F_DEV_LO_];
    wire [`_D_F_CHIP_ADDR_WIDTH_-1:0] addr_chip_f = fsmc_addr[`_D_F_CHIP_HI_:`_D_F_CHIP_LO_];
    
    wire wr_dev_f [1:`_D_F_NUM_OF_DEV_];
    wire rd_dev_f [1:`_D_F_NUM_OF_DEV_];
    wire [15:0] data_rd_dev_f [1:`_D_F_NUM_OF_DEV_];

    // --- 2.4 Device Selectors ---
    genvar i;
    generate
        for (i=1; i<=`_D_F_NUM_OF_DEV_; i=i+1) begin: FSMC_GEN
            assign rd_dev_f[i] = (addr_dev_f == i) ? fsmc_rd : 1'b0;
            assign wr_dev_f[i] = (addr_dev_f == i) ? fsmc_wr : 1'b0;
        end
    endgenerate

    // =========================================================================
    // 3. SPI BUS INTERFACE (STM32 Serial Bus)
    // =========================================================================
    
    wire [`_D_S_ADDR_WIDTH_-1:0] spi_addr_raw;
    wire [`_D_DATA_WIDTH_-1:0] spi_data_to_fpga, spi_data_from_fpga;
    wire        spi_wr_strobe, spi_rd_active;
    
    spi_stm32_fpga_bridge spi_bridge_inst (
        .clk(clk),          
        .rst(rst),          
        .spi_in(spi_mosi),  
        .sck_in(spi_sck),   
        .nss_in(spi_nss),   
        .spi_out(spi_miso), 
        .addr(spi_addr_raw),
        .dout(spi_data_to_fpga), 
        .din(spi_data_from_fpga),
        .wr_strobe(spi_wr_strobe),
        .rd(spi_rd_active),      
        .busy() 
    );
    
    wire [`_D_S_DEV_ADDR_WIDTH_-1:0]  addr_dev_s  = spi_addr_raw[`_D_S_DEV_HI_:`_D_S_DEV_LO_];
    wire [`_D_S_CHIP_ADDR_WIDTH_-1:0] addr_chip_s = spi_addr_raw[`_D_S_CHIP_HI_:`_D_S_CHIP_LO_];

    wire wr_dev_s [1:`_D_S_NUM_OF_DEV_];
    wire rd_dev_s [1:`_D_S_NUM_OF_DEV_];
    wire [15:0] data_rd_dev_s [1:`_D_S_NUM_OF_DEV_];

    genvar j;
    generate
        for (j=1; j<=`_D_S_NUM_OF_DEV_; j=j+1) begin: SPI_GEN
            assign rd_dev_s[j] = (addr_dev_s == j) ? spi_rd_active : 1'b0;
            assign wr_dev_s[j] = (addr_dev_s == j) ? spi_wr_strobe : 1'b0;
        end
    endgenerate

    // =========================================================================
    // 4. PERIPHERAL MODULES
    // =========================================================================

    // --- 4.1 FSMC Devices ---
    
    // [ID: 1] Debug Module
    wire [15:0] test_bus_fsmc;
    debug_module #( .ADR_WIDTH(`_D_F_CHIP_ADDR_WIDTH_) ) debug_fsmc_inst (
        .clk(clk), .rst(rst), 
        .cpu_addr(addr_chip_f),
        .cpu_di(fsmc_data),
        .cpu_wr(wr_dev_f[`_D_F_DEBUG_ID_]),
        .cpu_rd(rd_dev_f[`_D_F_DEBUG_ID_]),
        .cpu_do(data_rd_dev_f[`_D_F_DEBUG_ID_]),
        .test_out(test_bus_fsmc)
    );

    // [ID: 2] Interrupt Controller
    wire interrupt_uart0; // MSB
    wire interrupt_uart1; // PSPM
    
    interrupt_controller #( 
        .ADR_WIDTH(`_D_F_CHIP_ADDR_WIDTH_),
        .IRQ_LINES(4) 
    ) ic_inst (
        .clk(clk), .rst(rst), 
        .cpu_addr(addr_chip_f),
        .cpu_di(fsmc_data),
        .cpu_wr(wr_dev_f[`_D_F_INT_CTRL_ID_]),
        .cpu_rd(rd_dev_f[`_D_F_INT_CTRL_ID_]),
        .cpu_do(data_rd_dev_f[`_D_F_INT_CTRL_ID_]),
        .irq_inputs({tick_100ms,interrupt_uart1, interrupt_uart0, tick}), 
        .irq_out_N(fpga_2_stm32_interrupt_N) 
    );

    // [ID: 3] PWM Controller
    reg [13:0] soc_counter;
    reg        soc_pulse;

    always @(posedge clk) begin
        if (rst) begin
            soc_counter <= 14'd0;
            soc_pulse   <= 1'b0;
        end else begin
            if (soc_counter == 14'd9999) begin
                soc_counter <= 14'd0;
                soc_pulse   <= 1'b1; 
            end else begin
                soc_counter <= soc_counter + 1'b1;
                soc_pulse   <= 1'b0;
            end
        end
    end

    wire pwm_signal;
    wire soc_sync = soc_pulse; 
    
    pwm_controller #( .ADR_WIDTH(`_D_F_CHIP_ADDR_WIDTH_) ) pwm_inst (
        .clk(clk), .rst(rst), 
        .cpu_addr(addr_chip_f),
        .cpu_di(fsmc_data),
        .cpu_wr(wr_dev_f[`_D_F_PWM_CTRL_ID_]),
        .cpu_rd(rd_dev_f[`_D_F_PWM_CTRL_ID_]),
        .cpu_do(data_rd_dev_f[`_D_F_PWM_CTRL_ID_]),
        .soc_in(soc_sync),
        .pwm_out(pwm_signal)
    );
    
    // --- 4.2 Test Point Selection Decoding ---
    wire [3:0] sel_tp2 = test_bus_fsmc[3:0]; 
    wire [3:0] sel_tp3 = test_bus_fsmc[7:4]; 	 
    wire [3:0] sel_tp4 = test_bus_fsmc[11:8]; 
    wire led_0_int =	 test_bus_fsmc[15];
	wire led_1_int =	 test_bus_fsmc[14];	 
	
	
    // [ID: 4] Uart MSB (MPOS) Module
    uart_full #(
        .R_A_L(6),
        .W_TX(6),
        .AE_TX(4)
    ) uart_mpos_inst (
        .clk(clk),
        .rst(rst),
        .din(fsmc_data),
        .dout(data_rd_dev_f[`_D_F_UART0_ID_]),
        .addr(addr_chip_f),
        .wr(wr_dev_f[`_D_F_UART0_ID_]),
        .rd(rd_dev_f[`_D_F_UART0_ID_]),
        .interrupt(interrupt_uart0),
        .rx(uart_msb_rx),
        .tx(uart_msb_tx),
        .ten(uart_msb_ten)
    );
    
    // [ID: 5] Uart PSPM Module
    uart_full #(
        .R_A_L(6),
        .W_TX(6),
        .AE_TX(4)
    ) uart_pspm_inst (
        .clk(clk),
        .rst(rst),
        .din(fsmc_data),
        .dout(data_rd_dev_f[`_D_F_UART1_ID_]),
        .addr(addr_chip_f),
        .wr(wr_dev_f[`_D_F_UART1_ID_]),
        .rd(rd_dev_f[`_D_F_UART1_ID_]),
        .interrupt(interrupt_uart1),
        .rx(uart_pspm_rx),
        .tx(uart_pspm_tx),
        .ten(uart_pspm_ten)
    );
    
    // --- 4.3 SPI Devices ---
    
    // [ID: 1] Debug Module (Dedicated to SPI)
    debug_module #( .ADR_WIDTH(`_D_S_CHIP_ADDR_WIDTH_) ) debug_spi_inst (
        .clk(clk), .rst(rst), 
        .cpu_addr(addr_chip_s),
        .cpu_di(spi_data_to_fpga),
        .cpu_wr(wr_dev_s[`_D_S_DEBUG_ID_]),
        .cpu_rd(rd_dev_s[`_D_S_DEBUG_ID_]),
        .cpu_do(data_rd_dev_s[`_D_S_DEBUG_ID_]),
        .test_out() 
    );

    // =========================================================================
    // 5. READ DATA MULTIPLEXING
    // =========================================================================
    
    // --- 5.1 FSMC Data Out ---
    reg [15:0] fsmc_mux;
    
    always @(*) begin
        case (addr_dev_f)
            `_D_F_DEBUG_ID_:    fsmc_mux = data_rd_dev_f[`_D_F_DEBUG_ID_];
            `_D_F_INT_CTRL_ID_: fsmc_mux = data_rd_dev_f[`_D_F_INT_CTRL_ID_];
            `_D_F_PWM_CTRL_ID_: fsmc_mux = data_rd_dev_f[`_D_F_PWM_CTRL_ID_];  
            `_D_F_UART0_ID_:    fsmc_mux = data_rd_dev_f[`_D_F_UART0_ID_]; /* MSB */  
            `_D_F_UART1_ID_:    fsmc_mux = data_rd_dev_f[`_D_F_UART1_ID_]; /* PSPM */
            default:            fsmc_mux = 16'h0000;
        endcase
    end
    
    /* Tristate control: Drive bus only during active read cycle */
    assign fsmc_data = fsmc_rd ? fsmc_mux : 16'hZZZZ;

    // --- 5.2 SPI Data Out ---
    assign spi_data_from_fpga = (addr_dev_s == `_D_S_DEBUG_ID_) ? data_rd_dev_s[`_D_S_DEBUG_ID_] : 16'hBAAD;

    // =========================================================================
    // 6. BOARD I/O & STATUS (DIAGNOSTICS)
    // =========================================================================

    assign led[0] = ~led_0_int;         
    assign led[1] = ~led_1_int; 
	
	assign adj_permission_N= 	~test_bus_fsmc[12];
	
    /* Dynamic diagnostic multiplexer for TP2 */
    assign tp2 = (sel_tp2 == 4'b0000) ? tick :
                 (sel_tp2 == 4'b0001) ? fsmc_ne_N :
                 (sel_tp2 == 4'b0010) ? fsmc_noe_N :
                 (sel_tp2 == 4'b0011) ? fsmc_nwe_N :
                 (sel_tp2 == 4'b0100) ? pwm_signal :
                 (sel_tp2 == 4'b0101) ? fpga_2_stm32_interrupt_N :	
                 (sel_tp2 == 4'b0110) ? uart_msb_rx :	
                 (sel_tp2 == 4'b0111) ? uart_msb_tx :   
				 (sel_tp2 == 4'b1000) ? uart_pspm_rx :                /* Added for PSPM Debug */
                 (sel_tp2 == 4'b1001) ? uart_pspm_tx :                /* Added for PSPM Debug */
                 (sel_tp2 == 4'b1010) ? wr_dev_f[`_D_F_DEBUG_ID_] :	
                 (sel_tp2 == 4'b1011) ? rd_dev_f[`_D_F_DEBUG_ID_] :	 
				 (sel_tp2 == 4'b1100) ? led_0_int:	  
				 (sel_tp2 == 4'b1101) ? uart_stm32_vt100_2_fpga:   	  /* vt100 tx */
				 (sel_tp2 == 4'b1110) ? uart_fpga_2_stm32_vt100:	  /* vt100 rx */
                 1'b1;

    /* Dynamic diagnostic multiplexer for TP3 */
    assign tp3 = (sel_tp3 == 4'b0000) ? tick :
                 (sel_tp3 == 4'b0001) ? fsmc_ne_N :
                 (sel_tp3 == 4'b0010) ? fsmc_noe_N :
                 (sel_tp3 == 4'b0011) ? fsmc_nwe_N :
                 (sel_tp3 == 4'b0100) ? pwm_signal :
                 (sel_tp3 == 4'b0101) ? fpga_2_stm32_interrupt_N :	
                 (sel_tp3 == 4'b0110) ? uart_msb_rx :	
                 (sel_tp3 == 4'b0111) ? uart_msb_tx :   
				 (sel_tp3 == 4'b1000) ? uart_pspm_rx :                /* Added for PSPM Debug */
                 (sel_tp3 == 4'b1001) ? uart_pspm_tx :                /* Added for PSPM Debug */
                 (sel_tp3 == 4'b1010) ? wr_dev_f[`_D_F_DEBUG_ID_] :	
                 (sel_tp3 == 4'b1011) ? rd_dev_f[`_D_F_DEBUG_ID_] :	
				 (sel_tp3 == 4'b1100) ? led_1_int:	 
				 (sel_tp3 == 4'b1101) ? uart_stm32_vt100_2_fpga:   	  /* vt100 tx */
				 (sel_tp3 == 4'b1110) ? uart_fpga_2_stm32_vt100:	  /* vt100 rx */
                 1'b1;	
				
    /* Dynamic diagnostic multiplexer for TP4 */
    assign tp4 = (sel_tp4 == 4'b0000) ? tick :
                 (sel_tp4 == 4'b0001) ? fsmc_ne_N :
                 (sel_tp4 == 4'b0010) ? fsmc_noe_N :
                 (sel_tp4 == 4'b0011) ? fsmc_nwe_N :
                 (sel_tp4 == 4'b0100) ? pwm_signal :
                 (sel_tp4 == 4'b0101) ? fpga_2_stm32_interrupt_N :	
                 (sel_tp4 == 4'b0110) ? uart_msb_rx :	
                 (sel_tp4 == 4'b0111) ? uart_msb_tx :
                 (sel_tp4 == 4'b1010) ? uart_pspm_rx :                /* Added for PSPM Debug */
                 (sel_tp4 == 4'b1011) ? uart_pspm_tx :                /* Added for PSPM Debug */
                 1'b1;			
				
    // =========================================================================
    // 7. UART ROUTING
    // =========================================================================    
    
    // --- 7.1 KPA Routing ---
    assign uart_kpa_ten0     = gpio_0_ten;
    assign uart_fpga_2_kpa   = uart_stm32_2_fpga;
    assign uart_fpga_2_stm32 = uart_kpa_2_fpga;      
    
    // --- 7.2 VT100 Routing ---
    assign uart_fpga_2_vt100       = uart_stm32_vt100_2_fpga;   
    assign uart_fpga_2_stm32_vt100 = ~uart_vt100_2_fpga;    
    assign uart_vt100_ten          = 1'b1;
    
endmodule