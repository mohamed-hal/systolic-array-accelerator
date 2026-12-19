# ============================================================================
# Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# File    : fpga/constraints/impl_soc_tight.sdc
# Purpose : Split-Constraint Implementation (PnR) SDC:
#             1) Real Tang Primer 25K 50.000 MHz crystal (20.000 ns) feeding
#                on-chip GW5A PLLA (u_pll/u_plla), which automatically derives
#                the exact 50%-duty high-speed internal SoC clock!
#             2) Verified Quasi-Static Config Multicycle Relaxation:
#                Per Spec §2.4, QUANT_CFG (o_quant_shift, o_quant_m0) and
#                PPU_CFG (o_act_mode, o_bias_en, o_out_zp) are HARDWARE-LOCKED
#                while busy==1 and cannot be consumed until >= 2N+1 = 9 cycles
#                after start_pulse. Relaxing them to 4-cycle setup / 3-cycle
#                hold frees PnR to optimize true single-cycle datapaths.
# ============================================================================

create_clock -name i_clk -period 20.000 -waveform {0 10.000} [get_ports {i_clk}]

# Constrain the Glitch-Free DCS Output (50.000 MHz Eco <-> 216.667 MHz Turbo)
# strictly at the worst-case 216.667 MHz Turbo period (4.615 ns, 50% duty),
# plus the hard DCE-gated AI accelerator compute clock tree (w_clk_dp)!
create_clock -name w_clk_soc -period 4.615 -waveform {0 2.308} [get_nets {w_clk_soc}]
create_generated_clock -name w_clk_dp -source [get_nets {w_clk_soc}] -divide_by 1 [get_nets {u_soc/u_accel/w_clk_dp}]

# Asynchronous Board I/O False Paths
set_false_path -from [get_ports {i_btn_rst i_btn_rerun i_pmod_btn_n[*] i_pmod_alt_n[*] i_uart_rx}]
set_false_path -to   [get_ports {o_led_ready o_led_done o_pmod_led_n[*] o_lcd_cs_n o_lcd_mosi o_lcd_dc o_lcd_sclk o_lcd_rst_n o_uart_tx}]

# Verified Quasi-Static Hardware-Locked Config Registers -> PPU / Accumulator
# (Written strictly in ST_IDLE when busy==0 & DCE w_clk_dp is frozen; constant
#  for entire layer run; applies across both w_clk_soc and DCE-gated w_clk_dp.)
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/*quant_shift* u_soc/u_accel/u_reg_file/*quant_m0* u_soc/u_accel/u_reg_file/*act_mode* u_soc/u_accel/u_reg_file/*out_zp* u_soc/u_accel/u_reg_file/*bias_en* u_soc/u_accel/u_reg_file/*cfg_tk* u_soc/u_accel/u_reg_file/*cfg_m_rows* u_soc/u_accel/u_reg_file/*cfg_tm* u_soc/u_accel/u_reg_file/*cfg_tp*}] -setup -end 4
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/*quant_shift* u_soc/u_accel/u_reg_file/*quant_m0* u_soc/u_accel/u_reg_file/*act_mode* u_soc/u_accel/u_reg_file/*out_zp* u_soc/u_accel/u_reg_file/*bias_en* u_soc/u_accel/u_reg_file/*cfg_tk* u_soc/u_accel/u_reg_file/*cfg_m_rows* u_soc/u_accel/u_reg_file/*cfg_tm* u_soc/u_accel/u_reg_file/*cfg_tp*}] -hold -end 3
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/*quant_shift* u_soc/u_accel/u_reg_file/*quant_m0* u_soc/u_accel/u_reg_file/*act_mode* u_soc/u_accel/u_reg_file/*out_zp* u_soc/u_accel/u_reg_file/*bias_en*}] -to [get_clocks {w_clk_dp}] -setup -end 4
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/*quant_shift* u_soc/u_accel/u_reg_file/*quant_m0* u_soc/u_accel/u_reg_file/*act_mode* u_soc/u_accel/u_reg_file/*out_zp* u_soc/u_accel/u_reg_file/*bias_en*}] -to [get_clocks {w_clk_dp}] -hold -end 3
