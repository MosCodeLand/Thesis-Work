# ---------------------------------------------------------------------------
# gen_aurora_ip.tcl - create the Aurora 64B/66B core used with
# snn_link_bridge (one per link inside snn_node_top). Run inside an open Vivado project:
#     source scripts/gen_aurora_ip.tcl
#
# Settings that MUST match the bridge:
#   * Framing interface (AXI4-Stream with tlast), Duplex, 1 lane
#   * 64-bit user data width (1 lane x 64)
#   * No IP flow control (the bridge does its own credit flow control)
#
# Board-specific settings (edit before running):
#   * part/quad/lane location, reference clock frequency, line rate, init clk
#
# CONFIG.* names differ slightly between Vivado/IP versions. After running,
# check with:  report_property [get_ips aurora_64b66b_snn]
# and compare against the IP customisation GUI (PG074).
# ---------------------------------------------------------------------------
set ip_name aurora_64b66b_snn

set line_rate_gbps 10.3125     ;# 10.3125 G -> user_clk 161.13 MHz
set refclk_mhz     156.25
set init_clk_mhz   100
set start_quad     Quad_X0Y0   ;# <-- board specific
set start_lane     X0Y0        ;# <-- board specific

create_ip -name aurora_64b66b -vendor xilinx.com -library ip -module_name $ip_name

set_property -dict [list \
    CONFIG.C_AURORA_LANES      {1} \
    CONFIG.C_LINE_RATE         $line_rate_gbps \
    CONFIG.C_REFCLK_FREQUENCY  $refclk_mhz \
    CONFIG.C_INIT_CLK          $init_clk_mhz \
    CONFIG.interface_mode      {Framing} \
    CONFIG.dataflow_config     {Duplex} \
    CONFIG.flow_mode           {None} \
    CONFIG.C_START_QUAD        $start_quad \
    CONFIG.C_START_LANE        $start_lane \
    CONFIG.SupportLevel        {1} \
] [get_ips $ip_name]

# Optional: Aurora's CRC detects (does not correct) corrupted frames.
# Recommended ON; wire the core's crc_valid/crc_pass_fail into an error
# counter. Uncomment if your IP version exposes this option:
# set_property CONFIG.crc_mode {true} [get_ips $ip_name]

generate_target all [get_ips $ip_name]
puts "Created $ip_name. Connect one core per link to snn_node_top (x = a or b):"
puts "  user_clk_out      -> link_x_user_clk"
puts "  channel_up        -> link_x_phy_channel_up"
puts "  s_axi_tx_*        <- link_x_phy_tx_*"
puts "  m_axi_rx_*        -> link_x_phy_rx_*"
puts "  reset / pma_init  <- link_x_reset_request (re-initialise the link)"
puts "Check the IP's tdata bit ordering in the .veo template. Both ends use"
puts "the same wrapper, so data arrives as sent either way."
