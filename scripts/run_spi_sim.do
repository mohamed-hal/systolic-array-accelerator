# ============================================================================
# ModelSim Intel FPGA Edition Script -- Member 8 SPI Master Verification
# Run from repository root: vsim -c -do scripts/run_spi_sim.do
# ============================================================================

if {[file exists work]} {
    vdel -lib work -all
}
vlib work
vmap work work

# Compile SPI RTL (using Member 7 compatibility adapter for M10)
vlog rtl/spi/spi_fifo.v
vlog rtl/spi/spi_reg_file.v
vlog rtl/spi/spi_master_core.v
vlog tb/sim_compat/axi_lite_slave_if.v
vlog rtl/spi/axi_lite_spi_master.v

# Compile Behavioral SPI Slave BFM & Testbenches
vlog -sv rtl/spi/spi_slave_bfm.sv
vlog -sv tb/tb_spi_master_core_smoke.sv
vlog -sv tb/tb_spi_master.sv

# 1) Run Standalone M13 Smoke Test
echo "=== Running M13 Standalone Smoke Test ==="
vsim -onfinish stop -voptargs="+acc" work.tb_spi_master_core_smoke
run -all
quit -sim

# 2) Run Full S1-S4 System Testbench
echo "=== Running Full S1-S4 SPI Master Verification Suite ==="
vsim -onfinish stop -voptargs="+acc" work.tb_spi_master
run -all
quit -sim

quit -f
