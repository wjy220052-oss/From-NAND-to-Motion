# Pins of the serial link and the display

Checked by `tools/check_pins.py` against the constraints files and the firmware.

- J5-15 = B11, output of the FPGA (`uart_tx`), goes to GPIO20 of the controller
- J5-16 = A11, input of the FPGA (`uart_rx`), comes from GPIO21 of the controller
- J5-17 = E15 (`oled_scl`), J5-18 = E16 (`oled_sda`), only pulled low
- J5-33, J5-34 ground; J5-36 3.3 V for the display

All connections: [WIRING.md](WIRING.md).
