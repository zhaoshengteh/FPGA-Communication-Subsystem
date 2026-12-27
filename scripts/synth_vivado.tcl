# AMD Vivado Non-Project Synthesis & Timing Script (Artix-7 Arty A7-35T)
# Usage: vivado -mode batch -source scripts/synth_vivado.tcl
set part "xc7a35ticsg324-1L"
set top  "comm_subsystem_top"
file mkdir reports/vivado

read_verilog -sv [glob rtl/*.sv]
read_xdc constraints/arty_a7.xdc

synth_design -top $top -part $part
report_utilization -file reports/vivado/utilization_synth.rpt
report_timing_summary -file reports/vivado/timing_synth.rpt

opt_design
place_design
route_design
report_utilization -file reports/vivado/utilization_impl.rpt
report_timing_summary -file reports/vivado/timing_impl.rpt
