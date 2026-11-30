// =========================================================================
// MODULE: pwm_controller

//  CPU-mapped PWM generator with software-configurable timing registers
//  and optional phase synchronization via the soc_in pulse."
//
//  Target: Xilinx Spartan-6 (XC6SLX9) / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =========================================================================
`include "define.v"

module pwm_controller #(
    parameter ADR_WIDTH = 6
)(
    // --- System Signals ---
    input  wire                 clk,         // System clock (100 MHz -> 10 ns tick)
    input  wire                 rst,         // Synchronous reset

    // --- CPU Bus Interface ---
    input  wire [ADR_WIDTH-1:0] cpu_addr,    // Internal chip address
    input  wire [15:0]          cpu_di,      // Data from CPU to FPGA
    input  wire                 cpu_wr,      // Write strobe (Active High)
    input  wire                 cpu_rd,      // Read strobe (Active High)
    output wire [15:0]          cpu_do,      // Data from FPGA to CPU

    // --- PWM Hardware Interface ---
    input  wire                 soc_in,      // Start of Conversion / Sync (1 tick pulse to reset phase)
    output wire                 pwm_out      // PWM output signal
);

    // =========================================================================
    // 1. REGISTER OFFSETS
    // =========================================================================
    localparam BASE_ADDR      = 6'h00;
    
    // Offset 0: Control Register (Bit 0: Enable PWM)
    localparam P_OFF_CTRL     = 0; 
    
    // Offset 1: Period Register in 10ns ticks (Default 10000 = 10 kHz)
    localparam P_OFF_PERIOD   = 1; 
    
    // Offset 2: Duty Cycle Register in 10ns ticks
    localparam P_OFF_DUTY     = 2; 

    // Internal Registers
    reg [15:0] ctrl_reg;
    reg [15:0] period_reg;
    reg [15:0] duty_reg;

    // =========================================================================
    // 2. BUS READ DECODING & MULTIPLEXER
    // =========================================================================
    wire rd_ctrl   = (cpu_addr == (BASE_ADDR + P_OFF_CTRL))   && cpu_rd;
    wire rd_period = (cpu_addr == (BASE_ADDR + P_OFF_PERIOD)) && cpu_rd;
    wire rd_duty   = (cpu_addr == (BASE_ADDR + P_OFF_DUTY))   && cpu_rd;

    assign cpu_do = rd_ctrl   ? ctrl_reg   :
                    rd_period ? period_reg :
                    rd_duty   ? duty_reg   :
                    16'h0000;

    // =========================================================================
    // 3. BUS WRITE DECODING & REGISTER LOGIC
    // =========================================================================
    wire wr_ctrl   = (cpu_addr == (BASE_ADDR + P_OFF_CTRL))   && cpu_wr;
    wire wr_period = (cpu_addr == (BASE_ADDR + P_OFF_PERIOD)) && cpu_wr;
    wire wr_duty   = (cpu_addr == (BASE_ADDR + P_OFF_DUTY))   && cpu_wr;

    always @(posedge clk) begin
        if (rst) begin
            ctrl_reg   <= 16'h0000;
            period_reg <= 16'd10000; // Default: 10 kHz at 100 MHz clock
            duty_reg   <= 16'd0;     // Default: 0% duty
        end else begin
            if (wr_ctrl)   ctrl_reg   <= cpu_di;
            if (wr_period) period_reg <= cpu_di;
            if (wr_duty)   duty_reg   <= cpu_di;
        end
    end

    // =========================================================================
    // 4. PWM TIMEBASE COUNTER
    // =========================================================================
    reg [15:0] counter;
    wire pwm_en = ctrl_reg[0];

    always @(posedge clk) begin
        if (rst) begin
            counter <= 16'd0;
        end else if (soc_in) begin
            // External Sync Pulse: Reset the interval to align phase
            counter <= 16'd0;
        end else if (pwm_en) begin
            if (counter >= period_reg - 1) begin
                counter <= 16'd0;
            end else begin
                counter <= counter + 1'b1;
            end
        end else begin
            counter <= 16'd0;
        end
    end

    // =========================================================================
    // 5. CENTER-ALIGNED PWM LOGIC
    // =========================================================================
    // Center of the period = period_reg / 2
    wire [15:0] center    = {1'b0, period_reg[15:1]}; 
    // Half of the duty cycle = duty_reg / 2
    wire [15:0] half_duty = {1'b0, duty_reg[15:1]};   

    // OPTION A: Symmetric Center-Aligned (Standard for motor control)
    // Pulse grows symmetrically left and right from the center.
    wire [15:0] p_start = center - half_duty;
    wire [15:0] p_end   = center + half_duty;

    // OPTION B: Pulse starts exactly at the center and goes right (Phase-shifted)
    // Uncomment these lines if you need strictly "starts from the center":
    // wire [15:0] p_start = center;
    // wire [15:0] p_end   = center + duty_reg;

    reg pwm_out_reg;
    always @(posedge clk) begin
        if (rst) begin
            pwm_out_reg <= 1'b0;
        end else if (pwm_en) begin
            if (duty_reg == 16'd0) begin
                pwm_out_reg <= 1'b0; // 0% Duty
            end else if (duty_reg >= period_reg) begin
                pwm_out_reg <= 1'b1; // 100% Duty
            end else if ((counter >= p_start) && (counter < p_end)) begin
                pwm_out_reg <= 1'b1; // Inside the pulse window
            end else begin
                pwm_out_reg <= 1'b0; // Outside the pulse window
            end
        end else begin
            pwm_out_reg <= 1'b0; // PWM Disabled
        end
    end

    assign pwm_out = pwm_out_reg;

endmodule
