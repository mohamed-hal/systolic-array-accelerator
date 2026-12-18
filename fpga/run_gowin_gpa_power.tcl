# ============================================================================
# Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# Script       : fpga/run_gowin_gpa_power.tcl
# Purpose      : Runs Official Gowin Power Analyzer (GPA) on the placed-and-
#                routed 216.692 MHz (0/0/0) post-synthesis netlist using the
#                ModelSim-verified .gpa switching-activity & BSRAM CE profiles:
#                  - power/soc_peak_compute.gpa  -> 281.08 mW (24.67 GOPS/W)
#                  - power/soc_workload_vcd.gpa  ->  81.32 mW (27.75 C Tj)
# Usage        : First run `gw_sh.exe build_gowin_soc.tcl` to generate
#                impl/gwsynthesis/tang_primer_25k_soc.vg, then:
#                  cd fpga && gw_sh.exe run_gowin_gpa_power.tcl
# ============================================================================

set_device -name GW5A-25A GW5A-LV25MG121NES

add_file -type netlist impl/gwsynthesis/tang_primer_25k_soc.vg
add_file tang_primer_25k_soc.cst
add_file constraints/impl_soc_tight.sdc

# Select GPA corner (switch to power/soc_workload_vcd.gpa for mixed-SoC corner)
add_file -type gpa power/soc_peak_compute.gpa

set_option -top_module tang_primer_25k_soc_top
set_option -use_cpu_as_gpio 1
set_option -use_sspi_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1
set_option -timing_driven 1
set_option -place_option 2
set_option -route_option 2
set_option -route_maxfan 40
set_option -retiming_resource none
set_option -clock_route_order 1
set_option -replicate_resources 0
set_option -bsram_simple_ce 1
set_option -unused_pin open_drain

run pnr
exit
