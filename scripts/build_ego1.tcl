# Non-project Vivado batch flow: Hack computer for EGo1 V2.2
# vivado -mode batch -source scripts/build_ego1.tcl -tclargs <repo_root> <rom.mem> <out_dir> [top] [nobit]
#   top   : ego1_top (default, no robot pins) | ego1_top_link (UART pins, evaluation only)
#   nobit : stop after route + reports
set root [file normalize [lindex $argv 0]]
set rom  [file normalize [lindex $argv 1]]
set out  [file normalize [lindex $argv 2]]
set top  [expr {[llength $argv] > 3 ? [lindex $argv 3] : "ego1_top"}]
set nobit [expr {[llength $argv] > 4 && [lindex $argv 4] eq "nobit"}]
#   flash : also produce a compressed bitstream + SPI flash image (.mcs/.bin) for standalone boot
set flash [expr {[llength $argv] > 4 && [lindex $argv 4] eq "flash"}]
set part xc7a35tcsg324-1
file mkdir $out

read_verilog [list \
    $root/rtl/hack_alu.v $root/rtl/hack_cpu.v $root/rtl/uart_tx.v $root/rtl/uart_rx.v $root/rtl/robot_link.v \
    $root/rtl/hack_memory.v $root/rtl/hack_computer.v \
    $root/board/debounce.v $root/board/seg7_scan.v $root/board/ego1_top.v $root/board/ego1_tops.v]
read_xdc $root/board/ego1.xdc
if {$top eq "ego1_top_link"} { read_xdc $root/board/ego1_link.xdc }

synth_design -top $top -part $part -include_dirs $root/rtl -generic "ROM_FILE=\"$rom\""
report_utilization -file $out/post_synth_utilization.rpt
opt_design
place_design
phys_opt_design
route_design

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
close $fh
puts "BUILD_SUMMARY WNS=$wns WHS=$whs"

if {$nobit} {
    puts "BUILD_DONE_NOBIT (top=$top: reports only, no bitstream)"
} else {
    if {$flash} {
        # standalone boot from the on-board SPI flash (chip read 2026-12-25: N25Q064A, 8 MiB; the manual says N25Q32)
        set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
        set_property BITSTREAM.CONFIG.CONFIGRATE 33 [current_design]
        set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 1 [current_design]
    }
    write_bitstream -force $out/ego1_hack.bit
    if {$flash} {
        write_cfgmem -force -format mcs -size 8 -interface SPIx1 -loadbit "up 0x0 $out/ego1_hack.bit" -file $out/ego1_hack_flash.mcs
        write_cfgmem -force -format bin -size 8 -interface SPIx1 -loadbit "up 0x0 $out/ego1_hack.bit" -file $out/ego1_hack_flash.bin
        puts "FLASH_IMAGE $out/ego1_hack_flash.mcs (NOT written to the board)"
    }
    puts "BUILD_DONE $out/ego1_hack.bit"
}
