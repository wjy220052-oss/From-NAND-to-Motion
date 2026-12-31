## Robot link UART pins on the EGo1 J5 expansion header (used with top ego1_top_link only).
##
## Sources (cross-checked 2026-12-16):
##  - EGo1 V2.2 user manual §14 (e-elements readthedocs / NJUPT copy): J5 = 2x18, pins 1-32 IO
##    with over-current/over-voltage protection; schematic figure: pins 35/36 = +3.3V, 33/34 = GND;
##    J5-15 = IO_L4P = B11, J5-16 = IO_L4N = A11.
##  - Vendor master constraint file EGo1.xdc (mirror: github.com/LeiWang1999/FPGA): all exp_io
##    pins incl. B11 / A11 use IOSTANDARD LVCMOS33.
## Still to confirm on the physical board: which end of J5 is pin 1 (square pad / silkscreen).
##
## J5-15 (B11) : FPGA TX  -> Romeo GPIO20 (ESP RX)
## J5-16 (A11) : FPGA RX  <- Romeo GPIO21 (ESP TX)
## J5-33/34    : GND      -- Romeo GND
## Never connect J5-35/36 (+3.3V) or the Romeo 5 V pin between the boards.
set_property -dict {PACKAGE_PIN B11 IOSTANDARD LVCMOS33 DRIVE 8 SLEW SLOW} [get_ports uart_tx]
set_property -dict {PACKAGE_PIN A11 IOSTANDARD LVCMOS33 PULLUP TRUE} [get_ports uart_rx]
set_false_path -to   [get_ports uart_tx]
set_false_path -from [get_ports uart_rx]
