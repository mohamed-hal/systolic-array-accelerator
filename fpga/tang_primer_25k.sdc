// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// File         : tang_primer_25k.sdc
// Target Board : Sipeed Tang Primer 25K (GW5A-LV25MG121NES)
// Top Module   : stage15_rom_demo_top
// Clock        : Single 50.0 MHz system clock (20.0 ns period)
// ============================================================================

create_clock -name i_clk -period 20.000 -waveform {0.000 10.000} [get_ports {i_clk}]

// Asynchronous push-buttons (2-FF synchronized and debounced internally)
set_false_path -from [get_ports {i_btn_rst i_btn_rerun i_pmod_btn_n[*] i_pmod_alt_n[*]}]

// Static / slow LED & LCD reset outputs
set_false_path -to [get_ports {o_led_ready o_led_done o_pmod_led_n[*] o_lcd_rst_n}]
