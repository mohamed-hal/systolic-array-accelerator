# ============================================================================
# Project      : 2D Systolic Array AI Accelerator & RISC-V SoC (IEEE CASS Track 8)
# Script       : fpga/run_gowin_gpa_power.tcl
# Purpose      : Runs Official Gowin Power Analyzer (GPA) on the placed-and-
#                routed 217.253 MHz (0/0/0) DCS+DCE post-synthesis netlist using
#                the ModelSim-verified .gpa switching-activity & BSRAM CE profiles:
#                  - power/soc_peak_compute.gpa    -> 281.75 mW (24.61 GOPS/W)
#                  - power/soc_workload_vcd.gpa    ->  81.58 mW (27.76 C Tj)
#                  - power/soc_eco_standby_50m.gpa ->  80.45 mW (27.72 C Tj; ~72 mW @ 50M)
# Usage        : First run `gw_sh.exe build_gowin_soc.tcl` to generate
#                impl/gwsynthesis/tang_primer_25k_soc.vg, then:
#                  cd fpga && gw_sh.exe run_gowin_gpa_power.tcl
# ============================================================================

set_device -name GW5A-25A GW5A-LV25MG121NES

add_file -type netlist impl/gwsynthesis/tang_primer_25k_soc.vg
add_file tang_primer_25k_soc.cst
add_file constraints/impl_soc_tight.sdc

# Select GPA corner (soc_peak_compute.gpa | soc_workload_vcd.gpa | soc_eco_standby_50m.gpa)
add_file -type gpa power/soc_peak_compute.gpa

set_option -top_module tang_primer_25k_soc_top
set_option -use_cpu_as_gpio 1
set_option -use_sspi_as_gpio 1
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1
set_option -timing_driven 1
set_option -place_option 2
set_option -route_option 1
set_option -route_maxfan 40
set_option -retiming_resource none
set_option -clock_route_order 0
set_option -replicate_resources 1
set_option -bsram_simple_ce 1
set_option -unused_pin open_drain

run pnr
exit
