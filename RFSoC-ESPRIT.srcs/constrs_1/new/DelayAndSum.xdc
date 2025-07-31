set_property PACKAGE_PIN AP18 [get_ports PL_SYSREF_P]
set_property PACKAGE_PIN AR18 [get_ports PL_SYSREF_N]

set_property IOSTANDARD LVDS [get_ports {PL_SYSREF_P}]
set_property IOSTANDARD LVDS [get_ports {PL_SYSREF_N}]

# P and N are actually swapped! PL_CLK_N --> AP11, PL_CLK_P --> AN11
set_property PACKAGE_PIN AN11 [get_ports PL_CLK_N]
set_property PACKAGE_PIN AP11 [get_ports PL_CLK_P]

set_property IOSTANDARD LVDS [get_ports {PL_CLK_P}]
set_property IOSTANDARD LVDS [get_ports {PL_CLK_N}]

create_clock -period 8.138 -name pl_clk -add [get_ports PL_CLK_P]