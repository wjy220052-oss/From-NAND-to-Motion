## Configuration flash pins of the XC7A35T-CSG324 (dedicated-function user IO after configuration).
## CCLK (E9) is driven through STARTUPE2. Same pins in litex-boards ego1.py (spiflash).
set_property -dict {PACKAGE_PIN L13 IOSTANDARD LVCMOS33 PULLUP TRUE} [get_ports qspi_cs_n]
set_property -dict {PACKAGE_PIN K17 IOSTANDARD LVCMOS33} [get_ports qspi_mosi]
set_property -dict {PACKAGE_PIN K18 IOSTANDARD LVCMOS33} [get_ports qspi_miso]
set_property -dict {PACKAGE_PIN L14 IOSTANDARD LVCMOS33 PULLUP TRUE} [get_ports qspi_wp_n]
set_property -dict {PACKAGE_PIN M14 IOSTANDARD LVCMOS33 PULLUP TRUE} [get_ports qspi_hold_n]
set_false_path -to   [get_ports {qspi_cs_n qspi_mosi}]
set_false_path -from [get_ports {qspi_miso qspi_wp_n qspi_hold_n}]
