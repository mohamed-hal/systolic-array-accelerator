# ============================================================================
# Project : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# File    : fpga/constraints/impl_soc_tight.sdc
# Purpose : Split-Constraint Implementation (PnR) SDC:
#             1) Tight over-constrained PnR clock (8.75 ns / 114.3 MHz) so Gowin
#                Place & Route aggressively optimizes real datapath timing while
#                preserving the compact area-synthesized netlist!
#             2) Verified Quasi-Static Config Multicycle Relaxation:
#                Per Spec §2.4, QUANT_CFG (o_quant_shift, o_quant_m0) and
#                PPU_CFG (o_act_mode, o_bias_en, o_out_zp) are HARDWARE-LOCKED
#                while busy==1 and cannot be consumed until >= 2N+1 = 9 cycles
#                after start_pulse. Relaxing them to 4-cycle setup / 3-cycle
#                hold frees PnR to optimize true single-cycle datapaths.
# ============================================================================

create_clock -name i_clk -period 8.750 -waveform {0 4.375} [get_ports {i_clk}]

# Asynchronous Board I/O False Paths
set_false_path -from [get_ports {i_btn_rst i_btn_rerun i_pmod_btn_n[*] i_pmod_alt_n[*]}]
set_false_path -to   [get_ports {o_led_ready o_led_done o_pmod_led_n[*] o_lcd_cs_n o_lcd_mosi o_lcd_dc o_lcd_sclk o_lcd_rst_n}]

# Verified Quasi-Static Hardware-Locked Config Registers -> PPU / Accumulator
# (Written strictly in ST_IDLE when busy==0; constant for entire layer run;
#  wildcards match both original regs and Gowin replicated register clones.)
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/*quant_shift* u_soc/u_accel/u_reg_file/*quant_m0* u_soc/u_accel/u_reg_file/*act_mode* u_soc/u_accel/u_reg_file/*out_zp* u_soc/u_accel/u_reg_file/*bias_en* u_soc/u_accel/u_reg_file/*cfg_tk* u_soc/u_accel/u_reg_file/*cfg_m_rows*}] -setup -end 4
set_multicycle_path -from [get_regs {u_soc/u_accel/u_reg_file/*quant_shift* u_soc/u_accel/u_reg_file/*quant_m0* u_soc/u_accel/u_reg_file/*act_mode* u_soc/u_accel/u_reg_file/*out_zp* u_soc/u_accel/u_reg_file/*bias_en* u_soc/u_accel/u_reg_file/*cfg_tk* u_soc/u_accel/u_reg_file/*cfg_m_rows*}] -hold -end 3
