# Program the EGo1 FPGA over JTAG (VOLATILE: SRAM configuration only; the board's
# configuration flash is never touched; power-cycling restores the original design).
#   D:\Xilinx\2026.1\Vivado\bin\vivado.bat -mode batch -nojournal -nolog -source scripts/program_fpga.tcl -tclargs <bitfile> [times]
# 2026-12-25: a failed load prints the FPGA's own configuration status (why it failed) and is repeated once; the last line is a
# plain verdict. [times] > 1 = stability test: load the same file n times WITHOUT repeating failures.
proc cfg_status {dev} {
    if {[catch {refresh_hw_device -quiet $dev} e]} { puts "CFG_STATUS unreadable: $e"; return }
    set s {}
    foreach {p n} {BIT00_CRC_ERROR CRC_ERROR BIT15_IDCODE_ERROR IDCODE_ERROR BIT29_BAD_PACKET_ERROR BAD_PACKET
                   BIT12_INIT_B_PIN INIT_B BIT14_DONE_PIN DONE_PIN BIT13_DONE_INTERNAL_SIGNAL_STATUS DONE_INTERNAL
                   BIT04_END_OF_STARTUP_(EOS)_STATUS EOS BIT18_CFG_STARTUP_STATE_MACHINE_PHASE STARTUP_PHASE} {
        if {[catch {get_property REGISTER.CONFIG_STATUS.$p $dev} v]} { set v ? }
        lappend s "$n=$v"
    }
    puts "CFG_STATUS [join $s { }]"
}
set bit [file normalize [lindex $argv 0]]
set times [expr {[llength $argv] > 1 ? [lindex $argv 1] : 1}]
if {![file exists $bit]} { error "bitstream not found: $bit" }
open_hw_manager
connect_hw_server -allow_non_jtag
open_hw_target
set dev [lindex [get_hw_devices xc7a35t_0] 0]
if {$dev eq ""} { error "xc7a35t not found on JTAG" }
current_hw_device $dev
set_property PROGRAM.FILE $bit $dev
set good 0
set tries [expr {$times > 1 ? $times : 2}]
for {set i 1} {$i <= $tries} {incr i} {
    if {[catch {program_hw_devices $dev} e]} {
        puts "LOAD_FAILED attempt $i: $e"
        cfg_status $dev
        if {$times == 1} { after 1500 }
    } else {
        incr good
        puts "PROGRAMMED (volatile) $bit"
        if {$times == 1} { break }
    }
}
if {$times > 1} { puts "STABILITY $good/$times" }
catch {close_hw_target}
catch {disconnect_hw_server}
catch {close_hw_manager}
if {$good == 0 || ($times > 1 && $good < $times)} {
    puts "RESULT: LOAD FAILED - the FPGA is NOT running this design. Keep the battery OFF."
    exit 1
}
puts "RESULT: LOAD OK"
