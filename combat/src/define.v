`ifndef __DEFINE_V__
`define __DEFINE_V__

// =============================================================================
// GLOBAL SYSTEM DEFINITIONS
// =============================================================================
`define		_D_CLK_			        100000000	// System Clock: 100 MHz
`define		_D_DIV_1kHz_	        ((`_D_CLK_/1000) - 1)
`define		_D_DATA_WIDTH_		    16	        // Standard Data Bus Width

// =============================================================================
// FSMC BUS CONFIGURATION (Parallel Interface)
// =============================================================================
`define		_D_F_ADDR_WIDTH_	    10          // Total address bits (1024 registers)
`define		_D_F_DEV_ADDR_WIDTH_	4           // 4 bits for Device ID (16 devices max)
`define		_D_F_CHIP_ADDR_WIDTH_   6           // 6 bits for Internal Registers (64 per device)

// Address bit mapping for FSMC: [Device ID (9:6)] [Register Address (5:0)]
`define     _D_F_DEV_HI_            9
`define     _D_F_DEV_LO_            6
`define     _D_F_CHIP_HI_           5
`define     _D_F_CHIP_LO_           0

`define		_D_F_NUM_OF_DEV_	    5           // Number of active FSMC modules

// --- FSMC Device Identifiers (IDs) ---
`define		_D_F_DEBUG_ID_	        1           // ID 1: Debug & Loopback Module
`define     _D_F_INT_CTRL_ID_       2           // ID 2: Interrupt Controller
`define     _D_F_PWM_CTRL_ID_       3           // ID 3: PWM Controller (10 kHz)
`define     _D_F_UART0_ID_          4           // ID 4: UART Co-Processor	  
`define     _D_F_UART1_ID_          5           // ID 4: UART Co-Processor



// =============================================================================
// SPI BUS CONFIGURATION (Serial Interface)
// =============================================================================
`define     _D_S_ADDR_WIDTH_        10          // Total SPI address bits
`define     _D_S_DEV_ADDR_WIDTH_    4           // 4 bits for Device ID
`define     _D_S_CHIP_ADDR_WIDTH_   6           // 6 bits for Internal Registers

// Address bit mapping for SPI: [Device ID (9:6)] [Register Address (5:0)]
`define     _D_S_DEV_HI_            9
`define     _D_S_DEV_LO_            6
`define     _D_S_CHIP_HI_           5
`define     _D_S_CHIP_LO_           0

`define		_D_S_NUM_OF_DEV_	    1           // Number of active SPI modules
`define		_D_S_DEBUG_ID_        	1           // ID 1: SPI Debug Module

`endif // __DEFINE_V__
	