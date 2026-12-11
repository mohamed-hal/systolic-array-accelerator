// ============================================================================
// Complete Stage 1 + Stage 1.5 RTL Filelist (Modules M1-M16)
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

// Stage 1.5 Tang Primer 25K (GW5A-LV25) Bring-Up Wrapper
fpga/stage15_rom_demo_top.v
