# Dump the initial contents of the program-ROM block RAMs from a ROUTED checkpoint (read-only, no hardware). See tools/check_rom.py
open_checkpoint [lindex $argv 0]
set f [open [lindex $argv 1] w]
foreach c [get_cells -hier -filter {REF_NAME == RAMB36E1 && NAME =~ *u_mem/rom_q*}] {
    set l "CELL $c"
    foreach p {READ_WIDTH_A READ_WIDTH_B bram_addr_begin bram_addr_end bram_slice_begin bram_slice_end ram_addr_begin ram_addr_end ram_slice_begin ram_slice_end ram_offset RAM_EXTENSION_A DOA_REG} {
        if {[catch {get_property $p $c} v]} { set v - }
        append l " $p=[expr {$v eq {} ? {-} : $v}]"
    }
    puts $f $l
    for {set i 0} {$i < 128} {incr i} { puts $f "INIT [get_property [format INIT_%02X $i] $c]" }
}
close $f
