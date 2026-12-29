# A budget check must leave the mixed-pin design unchanged.
source "helpers.tcl"
read_lef sky130hd/sky130hd.tlef
read_lef sky130hd/sky130_fd_sc_hd_merged.lef
read_lef blocked_region.lef

read_def blocked_region.def

define_pin_shape_pattern -layer met5 -x_step 6.8 -y_step 6.8 \
  -region { 50 50 250 250 } -size { 1.6 2.5 }
set_io_pin_constraint -pin_names {clk resp_val req_val resp_rdy reset req_rdy} -region "up:*"

set before [make_result_file budget_before.def]
set after [make_result_file budget_after.def]
write_def $before
check_pin_budget -hor_layers met3 -ver_layers met2
write_def $after
diff_files $before $after
