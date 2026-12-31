## On-board USB-UART, FPGA -> PC (same USB-C connector as JTAG). Used only by ego1_top_v11log.
## T4 = FPGA output: vendor XDC (PC_Uart_txd) and litex-boards ego1.py (serial tx = T4, rx = N5).
## Manual naming trap: net "UART_RX" on T4 is named from the USB bridge's side.
set_property -dict {PACKAGE_PIN T4 IOSTANDARD LVCMOS33 DRIVE 4 SLEW SLOW} [get_ports pc_tx]
set_false_path -to [get_ports pc_tx]
