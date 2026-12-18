# ============================================================================
# Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# File    : fpga/constraints/syn_soc_relaxed.sdc
# Purpose : Split-Constraint Synthesis SDC (Relaxed 50.0 ns / 20 MHz crystal
#           so on-chip PLLA produces a relaxed ~90 MHz synthesis clock).
#           Gives GowinSynthesis a relaxed timing envelope so it emits a
#           compact, low-LUT, low-power netlist without speculative LUT
#           duplication; PnR then switches to the real 50 MHz crystal
#           (20.000 ns) via fpga/constraints/impl_soc_tight.sdc.
# ============================================================================

create_clock -name i_clk -period 50.000 -waveform {0 25.000} [get_ports {i_clk}]

set_false_path -from [get_ports {i_btn_rst i_btn_rerun i_pmod_btn_n[*] i_pmod_alt_n[*]}]
set_false_path -to   [get_ports {o_led_ready o_led_done o_pmod_led_n[*] o_lcd_cs_n o_lcd_mosi o_lcd_dc o_lcd_sclk o_lcd_rst_n}]
