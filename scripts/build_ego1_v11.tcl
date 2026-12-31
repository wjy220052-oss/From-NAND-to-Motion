# V1.1 non-project Vivado flow (separate from scripts/build_ego1.tcl, which stays the V1.0 flow).
# vivado -mode batch -source scripts/build_ego1_v11.tcl -tclargs <root> <rom.mem> <out> <top> <addr7hex> <cphex> <flip> [nobit|flash]
#   top: ego1_top_v11 (Hack computer + robot link + OLED) | oled_test_top (OLED standalone test)
#        | oled_diag_top (switch/LED map + automatic I2C address scan)
#        | i2c_scan_top (10/100 kHz full-address scan + pin test)
#        | ego1_top_v11log (ego1_top_v11 + telemetry mirror to the USB-UART) | flash_regs_top (read-only flash registers)
#        | pin_static_top (static open-drain pin levels) | i2c_min_top (independent minimal 0x3C master)
set root [file normalize [lindex $argv 0]]
set rom  [file normalize [lindex $argv 1]]
set out  [file normalize [lindex $argv 2]]
set top  [lindex $argv 3]
set oaddr [lindex $argv 4]
set ocp   [lindex $argv 5]
set oflip [lindex $argv 6]
set opt   [expr {[llength $argv] > 7 ? [lindex $argv 7] : ""}]
set part xc7a35tcsg324-1
file mkdir $out

set v11 [list $root/rtl/v11/i2c_master.v $root/rtl/v11/i2c_master_v2.v $root/rtl/v11/font5x7_rom.v $root/rtl/v11/oled_console.v]
# optional OLED engine generics for oled_test_top (build_bit.py --oled-qdiv / --i2c-v1); defaults = frozen V2 driver
set ogen {}
if {[info exists ::env(FTNM_OLED_QDIV)]} { lappend ogen -generic "OLED_QDIV=$::env(FTNM_OLED_QDIV)" }
if {[info exists ::env(FTNM_I2C_V2)]}    { lappend ogen -generic "I2C_V2=$::env(FTNM_I2C_V2)" }
puts "OLED_GENERICS $ogen"
if {$top in {oled_diag_top i2c_scan_top pin_static_top i2c_min_top}} {
    # minimal switch/LED + I2C address-scan diagnostic (no CPU, no display init)
    read_verilog [list $root/rtl/v11/i2c_master.v $root/board/$top.v]
    read_xdc $root/board/ego1.xdc
    read_xdc $root/board/ego1_oled.xdc
    synth_design -top $top -part $part
} elseif {$top eq "oled_test_top"} {
    read_verilog [concat $v11 [list $root/board/seg7_scan.v $root/board/oled_test_top.v]]
    read_xdc $root/board/ego1.xdc
    read_xdc $root/board/ego1_oled.xdc
    synth_design -top $top -part $part -include_dirs [list $root/rtl $root/board] {*}$ogen
} elseif {$top eq "flash_regs_top"} {
    # read-only flash identity / register snapshot (no CPU, no write opcode)
    read_verilog [list $root/board/seg7_scan.v $root/board/flash_regs_top.v]
    read_xdc $root/board/ego1.xdc
    read_xdc $root/board/flash_regs.xdc
    synth_design -top $top -part $part
} else {
    if {$top eq "ego1_top_v11log"} {
        read_verilog $root/board/ego1_top_v11log.v
        read_xdc $root/board/ego1_pclog.xdc
    }
    read_verilog [concat [list \
        $root/rtl/hack_alu.v $root/rtl/hack_cpu.v $root/rtl/uart_tx.v $root/rtl/uart_rx.v $root/rtl/robot_link.v \
        $root/rtl/hack_memory.v $root/rtl/hack_computer.v \
        $root/board/debounce.v $root/board/seg7_scan.v $root/board/ego1_top.v $root/board/ego1_tops_v11.v] $v11]
    read_xdc $root/board/ego1.xdc
    read_xdc $root/board/ego1_link.xdc
    read_xdc $root/board/ego1_oled.xdc
    synth_design -top $top -part $part -include_dirs [list $root/rtl $root/board] \
        -generic "ROM_FILE=\"$rom\"" -generic "OLED_ADDR=7'h$oaddr" -generic "OLED_CP=8'h$ocp" -generic "OLED_FLIP=1'b$oflip"
}
# optional drive-strength override for the open-drain OLED pins (build_bit.py --oled-drive)
if {[info exists ::env(FTNM_OLED_DRIVE)] && [llength [get_ports -quiet {oled_scl oled_sda}]] == 2} {
    set_property DRIVE $::env(FTNM_OLED_DRIVE) [get_ports {oled_scl oled_sda}]
    puts "OLED_DRIVE $::env(FTNM_OLED_DRIVE) mA"
}
report_utilization -file $out/post_synth_utilization.rpt
opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force $out/routed.dcp   ;# build directory only (not in Git); used by tools/check_rom.py
report_utilization      -file $out/utilization.rpt
report_utilization -hierarchical -file $out/utilization_hier.rpt
report_timing_summary   -max_paths 10 -file $out/timing_summary.rpt
report_drc              -file $out/drc.rpt
report_methodology      -file $out/methodology.rpt
report_io               -file $out/io.rpt
report_ram_utilization  -file $out/ram_utilization.rpt
set wns [get_property SLACK [get_timing_paths -delay_type max -max_paths 1]]
set whs [get_property SLACK [get_timing_paths -delay_type min -max_paths 1]]
set fh [open $out/summary.txt w]
puts $fh "WNS_ns $wns"
puts $fh "WHS_ns $whs"
puts $fh "OLED_GENERICS $ogen"
puts $fh "OLED addr=0x$oaddr cp=0x$ocp flip=$oflip drive=[expr {[info exists ::env(FTNM_OLED_DRIVE)] ? $::env(FTNM_OLED_DRIVE) : 16}]mA"
close $fh
puts "BUILD_SUMMARY WNS=$wns WHS=$whs"
if {$opt eq "nobit"} { puts "BUILD_DONE_NOBIT"; return }
if {$opt eq "flash"} {
    set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
    set_property BITSTREAM.CONFIG.CONFIGRATE 33 [current_design]
    set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 1 [current_design]
}
write_bitstream -force $out/ego1_hack.bit
if {$opt eq "flash"} {
    write_cfgmem -force -format mcs -size 8 -interface SPIx1 -loadbit "up 0x0 $out/ego1_hack.bit" -file $out/ego1_hack_flash.mcs
    write_cfgmem -force -format bin -size 8 -interface SPIx1 -loadbit "up 0x0 $out/ego1_hack.bit" -file $out/ego1_hack_flash.bin
    puts "FLASH_IMAGE $out/ego1_hack_flash.mcs (NOT written to the board)"
}
puts "BUILD_DONE $out/ego1_hack.bit"
