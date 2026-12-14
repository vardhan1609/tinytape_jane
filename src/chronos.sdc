# CHRONOS-PIO Custom Timing Constraints (60 MHz System Clock, Tiny Tapeout IHP CMOS5L)
set clock_port clk
if {[info exists ::env(CLOCK_PORT)]} {
    set clock_port $::env(CLOCK_PORT)
}

set clock_period 16.66
if {[info exists ::env(CLOCK_PERIOD)]} {
    set clock_period $::env(CLOCK_PERIOD)
}

create_clock [get_ports $clock_port] -name clk -period $clock_period

# RP2350 crystal/period tolerance affects setup; post-CTS intra-chip hold uncertainty is 0.03 ns
# (avoids FF-to-FF hold buffer bloat while keeping SRAM hold fixes and recovering +100 ps setup slack)
set_clock_uncertainty -setup 0.15 [get_clocks clk]
set_clock_uncertainty -hold  0.03 [get_clocks clk]
set_clock_transition  0.15 [get_clocks clk]

# Non-clock inputs & outputs (all external protocol pins + SPI pins are 2-FF synchronized internally)
set non_clk_inputs [all_inputs -no_clocks]
set io_delay [expr {$clock_period * 0.20}]

set_input_delay  $io_delay -clock [get_clocks clk] $non_clk_inputs
set_output_delay $io_delay -clock [get_clocks clk] [all_outputs]

set_load 0.03 [all_outputs]
# Fanout limit 32 curbs RepairDesignPostGPL buffer-tree bloat
set_max_fanout 32 [current_design]
