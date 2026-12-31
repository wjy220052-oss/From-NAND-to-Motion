## V1.1 OLED (SSD1312, I2C) on the EGo1 J5 header - used by oled_test_top and ego1_top_v11.
## J5-17 = E15 (IO, bank 15), J5-18 = E16 (IO, bank 15) per the EGo1 V2.2 manual J5 table and the
## vendor EGo1.xdc (same sources as board/ego1_link.xdc); both LVCMOS33 like every J5 IO.
## Open drain: the design only drives LOW or releases (never high). Internal pull-ups are enabled
## only to define the level when no module is connected; the module's own pull-ups (to be
## verified, must go to 3.3 V, not 5 V) set the bus level when it is connected.
## OLED GND -> J5-34, OLED VCC -> J5-36 (+3.3 V) ONLY after the module's supply range is confirmed.
## DRIVE 16 (was 4): FROZEN 2026-12-19 with i2c_master_v2 - the combination that lit the SSD1312
## on hardware (oled_show_v2). Still open drain: the pull-ups limit the current, the pin never drives high.
set_property -dict {PACKAGE_PIN E15 IOSTANDARD LVCMOS33 DRIVE 16 SLEW SLOW PULLUP TRUE} [get_ports oled_scl]
set_property -dict {PACKAGE_PIN E16 IOSTANDARD LVCMOS33 DRIVE 16 SLEW SLOW PULLUP TRUE} [get_ports oled_sda]
set_false_path -to   [get_ports {oled_scl oled_sda}]
set_false_path -from [get_ports {oled_scl oled_sda}]
