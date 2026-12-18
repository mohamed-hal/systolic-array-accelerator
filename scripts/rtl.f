// ============================================================================
// Complete Stage 1 + Stage 1.5 RTL Filelist (Modules M1-M16 + Tang Primer 25K)
// ============================================================================
// Accelerator Core & Datapath (M1-M6)
rtl/accel/core/mac_pe.v
rtl/accel/core/systolic_array_grid.v
rtl/accel/core/skew_unit.v
rtl/accel/core/deskew_unit.v
rtl/accel/core/accum_bank.v
rtl/accel/ppu/PPU_Stage1.v
rtl/accel/ppu/PPU_Stage2.v
rtl/accel/ppu/ppu_vector.v

// Accelerator Interfaces, Control FSM & Top (M7-M12)
rtl/accel/axi_stream_slave_if/sync_fifo.v
rtl/accel/axi_stream_slave_if/bias_collector.v
rtl/accel/axi_stream_slave_if/axi_stream_slave_if.v
rtl/accel/axi_stream_master_if/axi_stream_master_if.v
rtl/accel/fsm/control_fsm.v
rtl/accel/axi_lite_slave_if/axi_lite_slave_if.v
rtl/accel/accel_reg_file/accel_reg_file.v
rtl/accel/systolic_accelerator_top.v

// Standalone AXI4-Lite SPI Master Peripheral IP (M13-M16)
rtl/spi/spi_fifo.v
rtl/spi/spi_reg_file.v
rtl/spi/spi_master_core.v
rtl/spi/axi_lite_spi_master.v

// Stage 1.5 Tang Primer 25K (GW5A-LV25) Interactive 3-PMOD Demo Package
fpga/font5x7_rom.v
fpga/img32x32_rom.v
fpga/st7735_lcd_ctrl.v
fpga/stage15_rom_demo_top.v

// Stage 2 & Stage 3 Open-Source RISC-V SoC + LUT-Only Stream DMA
rtl/soc/picorv32.v
rtl/soc/rv32i_turbo_core.v
rtl/soc/soc_rst_sync.v
rtl/soc/soc_axil_default_slave.v
rtl/soc/soc_bram_axil.v
rtl/soc/soc_stream_pio.v
rtl/soc/soc_stream_dma.v
rtl/soc/soc_gpio_axil.v
rtl/soc/soc_axil_decoder.v
rtl/soc/soc_top.v
fpga/soc_pll_gw5a.v
fpga/tang_primer_25k_soc_top.v
