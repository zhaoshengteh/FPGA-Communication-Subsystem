# Quartus Prime Lite 18.1 Synthesis, Place & Route, and Timing Analysis Script
# Target Device: Intel Cyclone IV E EP4CE115F29C7 (Terasic DE2-115)
package require ::quartus::project
package require ::quartus::flow

set proj_name "comm_subsystem"
set top_mod   "comm_subsystem_top"
set build_dir "build_quartus"

file mkdir $build_dir
cd $build_dir

if {[project_exists $proj_name]} {
    project_open -revision $proj_name $proj_name
} else {
    project_new -revision $proj_name $proj_name
}

set_global_assignment -name FAMILY "Cyclone IV E"
set_global_assignment -name DEVICE EP4CE115F29C7
set_global_assignment -name TOP_LEVEL_ENTITY $top_mod
set_global_assignment -name SYSTEMVERILOG_FILE ../rtl/sync_fifo.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../rtl/uart_tx.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../rtl/uart_rx.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../rtl/spi_master.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../rtl/i2c_master.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../rtl/comm_regfile.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../rtl/comm_cmd_bridge.sv
set_global_assignment -name SYSTEMVERILOG_FILE ../rtl/comm_subsystem_top.sv
set_global_assignment -name SDC_FILE ../constraints/cyclone4e.sdc
set_global_assignment -name NUM_PARALLEL_PROCESSORS ALL

# Run Analysis & Synthesis, Fitter, and TimeQuest Timing Analyzer
execute_module -tool map
execute_module -tool fit
execute_module -tool sta

# Copy key summary reports into ../reports/
file mkdir ../reports
foreach f [list "${proj_name}.map.summary" "${proj_name}.fit.summary" "${proj_name}.sta.summary" "${proj_name}.sta.rpt"] {
    if {[file exists $f]} {
        file copy -force $f "../reports/$f"
    }
}

project_close
puts "QUARTUS SYNTHESIS & STA COMPLETE."
