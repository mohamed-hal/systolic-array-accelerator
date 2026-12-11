// ============================================================================
// Project      : 2D Systolic Array AI Accelerator (IEEE CASS Track 8)
// File         : tang_primer_25k.sdc
// Target Board : Sipeed Tang Primer 25K (GW5A-LV25MG121NES)
// Top Module   : stage15_rom_demo_top
// Clock        : Single 50 MHz system clock (20.0 ns period)
// ============================================================================

create_clock -name i_clk -period 20.000 -waveform {0.000 10.000} [get_ports {i_clk}]

// Asynchronous push-buttons (synchronized internally via 2-FF synchronizers)
set_false_path -from [get_ports {i_btn_rst i_btn_rerun}]

// Status LEDs and slow GPIO auxiliary control pins
set_false_path -to [get_ports {o_led_done o_led_pass o_led_fail o_spi_aux_dc o_spi_aux_rst_n}]
