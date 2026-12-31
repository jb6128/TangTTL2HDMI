// timing.sdc - only the 27 MHz input clock is declared. The rPLL / CLKDIV output clocks (371.25, 123.75, 74.25 MHz)
// are derived by the tool (see the clock summary of the synthesis report), as in the TangCPC example.
// A manual create_generated_clock on the net 'clk_cap' failed (TA2003) as soon as the net sat inside a wrapper module.
// clk_cap <-> clk_pix crossings are handled by the toggle handshake in top.v.
create_clock -name clk27 -period 37.037 [get_ports {clk27}]
// clk_cap <-> clk_pix: set_false_path on the derived clocks (get_clocks: TA2004) and on registers (get_cells: TA1060 / TA2003 in gw_sh V1.9.11.03) is not accepted;
// the crossings (top.v ctl_a -> ctl_b, sd_fb bd_a -> bd_b, toggle handshakes) stay timed and show up as violations in the report, but work.
// longer setup path list in the .tr.html: the synchronised clk_cap -> clk_pix crossings fill the default 25 and hide the other failing paths
report_timing -setup -max_paths 1000 -max_common_paths 1
