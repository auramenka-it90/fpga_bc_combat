// =========================================================================
// MODULE: uart_define.v (macros)

//  UART default geometry macros: data bits, stop bits, TX/RX FIFO depth
//  (powers of two). Used as uart_full parameter defaults."
//
//  Target: Xilinx Spartan-6 (XC6SLX9) / ISE 14.7 / XST
//  All comments in pure ASCII English.
// =========================================================================

`timescale 1ns / 1ps			 

 //	uart number of bits
 `define	_UART_NUMBER_BIT_		8
 
 //	uart number	stop bit
 `define	_UART_NUMBER_STOP_		2
 
 // uart tx fifo  depth (power 2)
 `define	_UART_TX_FIFO_DEPTH_	16	   
 
 // uart rx fifo  depth (power 2)
 `define	_UART_RX_FIFO_DEPTH_	16
 
 
 
