`timescale 1ns / 1ps

// =========================================================================
// Module: spi_stm32_fpga_bridge
// Mode: SPI Mode 0 (CPOL=0, CPHA=0) [cite: 196]
// Max Speed: 21 MHz (SPI_HALF = 24 ns at 100 MHz System Clock) [cite: 203]
// Transaction: 40 bits (16 Addr + 8 Dummy + 16 Data) [cite: 263]
// =========================================================================

module spi_stm32_fpga_bridge (
    input  wire        clk,       // System clock (100 MHz)
    input  wire        rst,       // Synchronous reset [cite: 201]
    
    // --- SPI Interface (Mode 0) ---
    input  wire        spi_in,    // MOSI
    input  wire        sck_in,    // SCK
    input  wire        nss_in,    // CS (Active Low)
    output wire        spi_out,   // MISO (Push-Pull, no Z-state) [cite: 431, 440]
    
    // --- Internal Local Bus ---
    output reg  [9:0]  addr,      // 10-bit Address [cite: 210]
    output reg  [15:0] dout,      // Data to FPGA (Write)
    input  wire [15:0] din,       // Data from FPGA (Read)
    output reg         wr_strobe, // Write pulse (1 clk) [cite: 212]
    output reg         rd,        // Read enable level
    output wire        busy       // Bridge status [cite: 212]
);

    // =========================================================================
    // 1. CDC & METASTABILITY AVOIDANCE (2-Stage Shift Registers)
    // Minimizes latency for 21 MHz operation. [cite: 199, 203]
    // =========================================================================
    reg [1:0] sck_s, nss_s, mosi_s;
    
    always @(posedge clk) begin
        if (rst) begin
            sck_s  <= 2'b00;
            nss_s  <= 2'b11; // Active low, reset to 1
            mosi_s <= 2'b00;
        end else begin
            sck_s  <= {sck_s[0],  sck_in};
            nss_s  <= {nss_s[0],  nss_in};
            mosi_s <= {mosi_s[0], spi_in};
        end
    end

    // Edge detectors based on synchronized signals [cite: 200]
    wire sck_rise   = (sck_s == 2'b01);
    wire sck_fall   = (sck_s == 2'b10);
    wire nss_active = ~nss_s[1];
    
    assign busy = nss_active;

    // =========================================================================
    // 2. LINEAR BIT COUNTER & SPI TRANSACTION
    // =========================================================================
    reg [5:0]  bit_cnt;   
    reg [15:0] shift_rx, shift_tx;
    reg        rw_flag;

    always @(posedge clk) begin
        if (rst) begin
            bit_cnt   <= 6'd0;
            addr      <= 10'd0;
            dout      <= 16'd0;
            wr_strobe <= 1'b0;
            rd        <= 1'b0;
            rw_flag   <= 1'b0;
            shift_rx  <= 16'd0;
            shift_tx  <= 16'd0;
        end else begin
            wr_strobe <= 1'b0; // Auto-clear write strobe

            if (!nss_active) begin
                bit_cnt <= 6'd0;
                rd      <= 1'b0;
            end else begin
                // -------------------------------------------------------------
                // SAMPLE PHASE: MOSI Capturing (Rising Edge) [cite: 196]
                // -------------------------------------------------------------
                if (sck_rise) begin
                    shift_rx <= {shift_rx[14:0], mosi_s[0]};
                    bit_cnt  <= bit_cnt + 1'b1;

                    // Bit 16 (Index 15): End of Address Phase
                    if (bit_cnt == 6'd15) begin
                        rw_flag <= shift_rx[14]; // 1 = Write, 0 = Read [cite: 211]
                        addr    <= {shift_rx[8:0], mosi_s[0]};
                        
                        // Address Prefetch: activate 'rd' early [cite: 205]
                        if (~shift_rx[14]) rd <= 1'b1;
                    end
                    
                    // Bit 24 (Index 23): End of Dummy Phase
                    if (bit_cnt == 6'd23 && ~rw_flag) begin
                        // Latch data from local bus into tx register [cite: 424, 438]
                        shift_tx <= din; 
                    end

                    // Bit 40 (Index 39): End of Data Phase
                    if (bit_cnt == 6'd39) begin
                        if (rw_flag) begin
                            dout <= {shift_rx[14:0], mosi_s[0]};
                            wr_strobe <= 1'b1;
                        end
                        rd <= 1'b0; // Terminate read
                    end
                end

                // -------------------------------------------------------------
                // SHIFT PHASE: MISO Output (Falling Edge) [cite: 196]
                // -------------------------------------------------------------
                if (sck_fall) begin
                    // Shift out data only during Data Phase [cite: 428, 439]
                    if (bit_cnt > 6'd24 && ~rw_flag) begin
                        shift_tx <= {shift_tx[14:0], 1'b0};
                    end
                end
            end
        end
    end

    // =========================================================================
    // 3. PHYSICAL OUTPUT (Push-Pull MISO)
    // Combinatorial output eliminates 1-clock delay. [cite: 206, 207]
    // Drives hard '0' when inactive to prevent floating lines. [cite: 431, 440]
    // =========================================================================
    assign spi_out = (nss_active && ~rw_flag && bit_cnt >= 6'd24) ? shift_tx[15] : 1'b0;

endmodule