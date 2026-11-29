set R ../rtl
read_verilog [list $R/ray_march_edt.v $R/addr_gen.v $R/table_mem.v $R/sensor_pe.v $R/cordic_sincos.v $R/cordic_sincos_full.v $R/angle_wrap.v $R/theta_wrap.v $R/direction_gen.v $R/arbiter8.v $R/particle_scorer_dgen_arb.v $R/particle_scorer_dgen_oct_arb.v uart.v echo_board_top.v]
read_xdc board.xdc
synth_design -top echo_board_top -part xc7a100tcsg324-1
opt_design
place_design
phys_opt_design
route_design
report_utilization -file util_board.rpt
report_utilization -hierarchical -file util_board_hier.rpt
report_timing_summary -file timing_board.rpt -max_paths 10
report_drc -file drc_board.rpt
write_checkpoint -force board_routed.dcp
write_bitstream -force echo_board.bit
puts "BOARD BUILD OK"
