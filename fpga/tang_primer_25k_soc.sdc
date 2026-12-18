# ============================================================================
# Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# File         : fpga/tang_primer_25k_soc.sdc
# Target Board : Sipeed Tang Primer 25K (GW5A-LV25MG121NES) @ 50 MHz
# ============================================================================

create_clock -name i_clk -period 20.000 -waveform {0 10.000} [get_ports {i_clk}]

set_false_path -from [get_ports {i_btn_rst i_btn_rerun i_pmod_btn_n[*] i_pmod_alt_n[*]}]
set_false_path -to   [get_ports {o_led_ready o_led_done o_pmod_led_n[*] o_lcd_cs_n o_lcd_mosi o_lcd_dc o_lcd_sclk o_lcd_rst_n}]
