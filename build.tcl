# build.tcl - Gowin synthesis / place&route for Tang Nano 20K (GW2AR-LV18QN88C8/I7, version C)
# Usage (from the project root):   gw_sh build.tcl
#
# top.v = capture front end + PLL + LEDs + HDMI debug screen (bring-up). Buffer, scaler and OSD
# are added to top.v later. NEVER synthesise ttl_front directly as top: it has
# 213 port bits (error PA2024, only 53 pins available).

# run from any directory: all paths below are relative to the project root (the folder of this script)
cd [file dirname [file normalize [info script]]]

set TOP        top
set OUT_NAME   Tang_TTL2HDMI
set DEVICE     GW2AR-LV18QN88C8/I7

set_device $DEVICE -device_version C

# --- sources ---------------------------------------------------------------
foreach f [glob -nocomplain rtl/*.v] {
    add_file -type verilog $f
}
# board constraints: input pins now; add HDMI / clock / button .cst files here
# ONE merged .cst (gw_sh seems to use only the last add_file -type cst; TangCPC has a single .cst)
source tools/merge_cst.tcl
merge_cst build/merged.cst [list constraints/tang20k_inputs.cst constraints/tang20k_board.cst constraints/tang20k_hdmi.cst constraints/tang20k_buttons.cst constraints/tang20k_flash.cst]
add_file -type cst build/merged.cst
add_file -type sdc constraints/timing.sdc

# --- options ---------------------------------------------------------------
set_option -top_module $TOP
set_option -output_base_name $OUT_NAME
set_option -verilog_std v2001
set_option -vhdl_std vhd2008
set_option -print_all_synthesis_warning 1
set_option -gen_text_timing_rpt 1
set_option -gen_sdf 0
# keep dual-purpose config pins usable as GPIO only if a design needs them:
# set_option -use_sspi_as_gpio 1
set_option -use_mspi_as_gpio 1       ;# the SPI flash pins are used for the profiles (pf_flash.v)
# set_option -use_ready_as_gpio 1
# set_option -use_done_as_gpio 1

run all
# result: impl/pnr/$OUT_NAME.fs  -> program with:  openFPGALoader -b tangnano20k impl/pnr/Tang_TTL2HDMI.fs
