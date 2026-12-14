# CHRONOS-PIO Custom Timing Constraints (60 MHz System Clock, Tiny Tapeout IHP CMOS5L)
set_units -time ns -resistance Kohm -capacitance pF -voltage V -current mA

set clock_port clk
if {[info exists ::env(CLOCK_PORT)]} {
    set clock_port $::env(CLOCK_PORT)
}

set clock_period 16.66
if {[info exists ::env(CLOCK_PERIOD)]} {
    set clock_period $::env(CLOCK_PERIOD)
}

create_clock [get_ports $clock_port] -name clk -period $clock_period

# Margin for RP2350 crystal accuracy/jitter, OCV, and on-chip mux paths
set_clock_uncertainty 0.25 [get_clocks clk]
set_clock_transition  0.15 [get_clocks clk]

# Non-clock inputs & outputs (all external protocol pins + SPI pins are 2-FF synchronized internally)
set non_clk_inputs [remove_from_collection [all_inputs] [get_ports $clock_port]]
set io_delay [expr {$clock_period * 0.20}]

set_input_delay  $io_delay -clock [get_clocks clk] $non_clk_inputs
set_output_delay $io_delay -clock [get_clocks clk] [all_outputs]

set_load 0.03 [all_outputs]
set_max_fanout 16 [current_design]
