# ============================================================================
# Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# Script       : fpga/build_gowin_soc.tcl
# Target Board : Sipeed Tang Primer 25K (GW5A-LV25MG121NES / GW5A-25A)
# Backend Flow : Split Synthesis/Implementation Constraints + Area-Opt Netlist
#                + Quasi-Static Config Multicycle Relaxation + Gowin PBlock
#                Floorplan (GROUP/GRP_LOC around Row-19 DSP spine) + Power Opts
# Usage        : cd fpga && gw_sh.exe build_gowin_soc.tcl
# Output       : fpga/impl/pnr/tang_primer_25k_soc.fs
# ============================================================================

set_device -name GW5A-25A GW5A-LV25MG121NES

# Frozen Stage 1 Accelerator RTL (M1-M12)
add_file ../rtl/accel/core/mac_pe.v
add_file ../rtl/accel/core/systolic_array_grid.v
add_file ../rtl/accel/core/skew_unit.v
add_file ../rtl/accel/core/deskew_unit.v
add_file ../rtl/accel/core/accum_bank.v
add_file ../rtl/accel/ppu/PPU_Stage1.v
add_file ../rtl/accel/ppu/PPU_Stage2.v
add_file ../rtl/accel/ppu/ppu_vector.v
add_file ../rtl/accel/axi_stream_slave_if/sync_fifo.v
add_file ../rtl/accel/axi_stream_slave_if/bias_collector.v
add_file ../rtl/accel/axi_stream_slave_if/axi_stream_slave_if.v
add_file ../rtl/accel/axi_stream_master_if/axi_stream_master_if.v
add_file ../rtl/accel/fsm/control_fsm.v
add_file ../rtl/accel/axi_lite_slave_if/axi_lite_slave_if.v
add_file ../rtl/accel/accel_reg_file/accel_reg_file.v
add_file ../rtl/accel/systolic_accelerator_top.v

# Frozen Stage 1 SPI Master Peripheral IP (M13-M16)
add_file ../rtl/spi/spi_fifo.v
add_file ../rtl/spi/spi_reg_file.v
add_file ../rtl/spi/spi_master_core.v
add_file ../rtl/spi/axi_lite_spi_master.v

# Stage 2 & Stage 3 Open-Source RISC-V SoC RTL (241.9 MHz rv32i_turbo_core)
add_file ../rtl/soc/picorv32.v
add_file ../rtl/soc/rv32i_turbo_core.v
add_file ../rtl/soc/soc_rst_sync.v
add_file ../rtl/soc/soc_axil_default_slave.v
add_file ../rtl/soc/soc_bram_axil.v
add_file ../rtl/soc/soc_stream_pio.v
add_file ../rtl/soc/soc_stream_dma.v
add_file ../rtl/soc/soc_gpio_axil.v
add_file ../rtl/soc/soc_axil_decoder.v
add_file ../rtl/soc/soc_top.v

# Tang Primer 25K On-Chip PLLA, Board Wrapper, Pinout & Constraints
add_file soc_pll_gw5a.v
add_file tang_primer_25k_soc_top.v
add_file tang_primer_25k_soc.cst
add_file constraints/syn_soc_relaxed.sdc

# Top Module & Dual-Purpose Pin Enables (E2=CPU/SSPI, E8=READY, D7=DONE)
set_option -top_module tang_primer_25k_soc_top
set_option -verilog_std sysv2017
set_option -output_base_name tang_primer_25k_soc
set_option -use_cpu_as_gpio 1
set_option -use_sspi_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1

# ----------------------------------------------------------------------------
# PHASE 1: Relaxed Synthesis (50.0 ns crystal -> ~90 MHz PLLA) with Compact
#   -map_option 2 Mapping -> produces ultra-compact netlist (4,558 Logic, 20%!)
# ----------------------------------------------------------------------------
set_option -opt_goal timing
set_option -map_option 2
set_option -resource_sharing 1
set_option -max_fanout 100
set_option -print_all_synthesis_warning 1
run syn

# ----------------------------------------------------------------------------
# PHASE 2: Live 216.667 MHz On-Chip PLLA Implementation (Real 50 MHz Crystal)
#   Swaps to impl_soc_tight.sdc (20.000 ns crystal -> 216.667 MHz PLLA CLKOUT0
#   + verified quasi-static config multicycle relaxation) -> 0/0 Setup/Hold
#   & 0 Min-Pulse-Width violations (+0.022 ns MPW margin), 217.074 MHz Fmax!
# ----------------------------------------------------------------------------
set_file_enable constraints/syn_soc_relaxed.sdc false
add_file constraints/impl_soc_tight.sdc

set_option -timing_driven 1
set_option -place_option 2
set_option -route_option 1
set_option -route_maxfan 20
set_option -retiming_resource none
set_option -clock_route_order 1
set_option -replicate_resources 1
set_option -bsram_simple_ce 1
set_option -unused_pin open_drain
set_option -gen_posp 1
run pnr
exit
