`timescale 1ns / 1ps

module uart_rx_plus_ram #(
	parameter B              = 8,    // number of bits
	parameter STOP           = 2,    // number of stop bits
	parameter N              = 16,   // ticks per bit                
	parameter TIME_OUT_LIMIT = 2000, // timeout delay
	parameter R_A_L          = 4     // number of address bits for RAM RX
	)(
	input  wire             clk,
	input  wire             rst,   
	input  wire             tick,
	input  wire             ena_parity,
	input  wire             odd0_even1,
	input  wire             xor_sum_without_start,
	input  wire [B-1:0]     din,
	output wire [B-1:0]     dout,
	input  wire [2:0]       wr,
	input  wire             rd,
	output wire             interrupt, 
	input  wire             rst_interrupt, 
	input  wire             rx
	);
	
	
	/* Constant function to calculate log2 for parameter widths */
	function integer clog2;
		input integer value;
		begin
			value = value - 1;
			for (clog2 = 0; value > 0; clog2 = clog2 + 1) begin
					value = value >> 1;
				end
		end
	endfunction
	
	
	localparam D_R = 2**R_A_L; // depth of RAM RX                                                 
	
	/* Calculate exact bit width required for TIME_OUT_LIMIT parameter */
	localparam TIMEOUT_WIDTH = clog2(TIME_OUT_LIMIT);
	
	// Interface
	wire wr_uart_nbyte_rx = wr[0];
	wire wr_uart_start_rx = wr[1];
	wire wr_uart_read_ptr = wr[2];
	wire rd_uart_read_ram = rd;
	
	reg [B-1:0]     reg_uart_start_rx;
	reg [R_A_L-1:0] reg_uart_nbyte_rx;
	reg [R_A_L-1:0] reg_uart_read_ptr;
	wire [B-1:0]    reg_uart_read_ram;
	
	// Write Registers
	always @(posedge clk or posedge rst) begin
			if (rst) begin
					reg_uart_start_rx <= 0;
					reg_uart_nbyte_rx <= 0;
					reg_uart_read_ptr <= 0;
			end else begin
					if (wr_uart_start_rx) reg_uart_start_rx <= din[B-1:0];
					if (wr_uart_nbyte_rx) reg_uart_nbyte_rx <= din[R_A_L-1:0];
					if (wr_uart_read_ptr) reg_uart_read_ptr <= din[R_A_L-1:0];
				end
		end
	
	// Read
	assign dout = rd_uart_read_ram ? reg_uart_read_ram : {B{1'b0}};
	
	// UART RX Instance
	wire [B-1:0] data_from_rx;
	wire         rx_done;
	
	uart_rx #(
		.B(B), .STOP(STOP), .N(N)
		) uart_rx_inst (
		.clk        (clk),
		.rst        (rst),
		.ena_parity (ena_parity),
		.odd0_even1 (odd0_even1),
		.tick       (tick),
		.dout       (data_from_rx),
		.rx_in      (rx),
		.rx_done    (rx_done)
		);
	
	// Time-out ERROR	
	reg [TIMEOUT_WIDTH-1:0] cnt_timeout;
	
	wire       tc;                 
	
	always @(posedge clk or posedge rst) begin
			if (rst) begin
					cnt_timeout <= TIME_OUT_LIMIT;
			end else if (rx_done) begin
					cnt_timeout <= TIME_OUT_LIMIT;
			end else if (tick) begin
					if (cnt_timeout != 0)
						cnt_timeout <= cnt_timeout - 1'b1; 
				end
		end
	
	assign tc = (cnt_timeout == 0);
	
	// --------------------------------------------------------
	// Memory (RAM) - ÓÁÐÀÍ ÑÁÐÎÑ ÄËß ÑÈÍÒÅÇÀ Â BRAM!
	// --------------------------------------------------------
	reg [B-1:0] array_reg [0:D_R-1];
	reg         write_fsm;
	
	always @(posedge clk) begin
			if (write_fsm) 
				array_reg[write_ptr_reg] <= data_from_rx;               
		end
	
	assign reg_uart_read_ram = array_reg[reg_uart_read_ptr];
	
	// --------------------------------------------------------
	// FSM Receive Block
	// --------------------------------------------------------
	localparam [2:0] S_IDLE       = 3'b000, 
	S_WAIT_START = 3'b001, 
	S_WAIT_DATA  = 3'b010, 
	S_INC_PTR    = 3'b011, 
	S_LAT0       = 3'b100, 
	S_COMPARE    = 3'b101, 
	S_XOR_SUM    = 3'b110;  
	
	reg [2:0]       state_reg,     state_next;
	reg [R_A_L-1:0] write_ptr_reg, write_ptr_next;  
	reg [B-1:0]     xor_reg,       xor_next;      
	reg             result_rx_okey;
	
	always @(posedge clk or posedge rst) begin
			if (rst) begin
					state_reg     <= S_IDLE;
					xor_reg       <= 0;
					write_ptr_reg <= 0;
			end else begin
					state_reg     <= state_next;
					xor_reg       <= xor_next;
					write_ptr_reg <= write_ptr_next; 
				end    
		end
	
	// Next-state logic (Combinational)
	always @(*) begin    
			// Default assignments (èñïîëüçóåì '=')
			state_next     = state_reg;
			xor_next       = xor_reg;   
			write_ptr_next = write_ptr_reg;
			write_fsm      = 1'b0;
			result_rx_okey = 1'b0;
			
			case(state_reg)  
				S_IDLE: begin
						xor_next       = 0;
						write_ptr_next = 0;
						if (rx_done) begin
								state_next = S_WAIT_START;  
							end
					end     
				
				S_WAIT_START: begin
						if (data_from_rx == reg_uart_start_rx) begin
								state_next = S_WAIT_DATA;
								if (!xor_sum_without_start) begin
										xor_next = data_from_rx;    
									end 
						end else begin
								state_next = S_IDLE; 
							end 
					end
				
				S_WAIT_DATA: begin
						if (rx_done) begin
								xor_next   = xor_reg ^ data_from_rx; 
								write_fsm  = 1'b1; // write to RAM
								state_next = S_INC_PTR;
						end else if (tc) begin
								state_next = S_IDLE;
							end
					end 
				
				S_INC_PTR: begin
						write_ptr_next = write_ptr_reg + 1'b1;
						state_next     = S_LAT0; 
					end 
				
				S_LAT0: begin
						state_next = S_COMPARE;
					end
				
				S_COMPARE: begin
						if (write_ptr_reg == reg_uart_nbyte_rx)
							state_next = S_XOR_SUM;
						else
							state_next = S_WAIT_DATA;
					end 
				
				S_XOR_SUM: begin
						if (rx_done) begin
								if (data_from_rx == xor_reg) begin
										result_rx_okey = 1'b1;   
									end  
								state_next = S_IDLE;     
						end else if (tc) begin
								state_next = S_IDLE; 
							end
					end
				
				default: state_next = S_IDLE;   
			endcase
		end
	
	// Interrupt Logic
	reg interrupt_int;
	
	always @(posedge clk or posedge rst) begin
			if (rst)
				interrupt_int <= 1'b0;  
			else if (result_rx_okey)
				interrupt_int <= 1'b1;  
			else if (rst_interrupt) 
				interrupt_int <= 1'b0;      
		end
	
	assign interrupt = interrupt_int;
	
endmodule