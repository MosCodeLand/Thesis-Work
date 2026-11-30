## ---------------------------------------------------------------------------
## aup_zu3_pmod.xdc - "Aurora over Pmod" links for snn_node_top_aup_zu3 on the
## RealDigital AUP-ZU3 (XCZU3EG-2SFVC784E). Pins from the AUP-ZU3 Reference
## Manual rev A1, Appendix A.
##
## Expected top-level ports (block design wrapper):
##   inout  [7:0] ja      Pmod JA = link A   (pad = pmod_a_pin_output_enable ? pmod_a_pin_out : 'z)
##   inout  [7:0] jb      Pmod JB = link B
##   input  [1:0] sw      SW0 = swap role of link A, SW1 = swap role of link B
##   output [7:0] led     link_status: LD3..0 link A, LD7..4 link B
##                        {role_conflict, driving, rx_locked, channel_up}
##
## Each Pmod row is {d2, d1, d0, clk}: ja[0]/ja[4] (and jb[0]/jb[4]) carry
## the forwarded clock of whichever end drives that row.
##
## VERIFY before relying on this file:
##  * whether J12/K13/E12/C11 are HDGC (clock-capable) pins in the package
##    file. If they are, the CLOCK_DEDICATED_ROUTE FALSE lines can go.
##  * the Raspberry Pi header is not used here.
## ---------------------------------------------------------------------------

## ---------------- Pmod JA (link A) ----------------
set_property PACKAGE_PIN J12 [get_ports {ja[0]}]   ;# Pmod pin 1  row0 clk
set_property PACKAGE_PIN H12 [get_ports {ja[1]}]   ;# Pmod pin 2  row0 d0
set_property PACKAGE_PIN H11 [get_ports {ja[2]}]   ;# Pmod pin 3  row0 d1
set_property PACKAGE_PIN G10 [get_ports {ja[3]}]   ;# Pmod pin 4  row0 d2
set_property PACKAGE_PIN K13 [get_ports {ja[4]}]   ;# Pmod pin 7  row1 clk
set_property PACKAGE_PIN K12 [get_ports {ja[5]}]   ;# Pmod pin 8  row1 d0
set_property PACKAGE_PIN J11 [get_ports {ja[6]}]   ;# Pmod pin 9  row1 d1
set_property PACKAGE_PIN J10 [get_ports {ja[7]}]   ;# Pmod pin 10 row1 d2

## ---------------- Pmod JB (link B) ----------------
set_property PACKAGE_PIN E12 [get_ports {jb[0]}]
set_property PACKAGE_PIN D11 [get_ports {jb[1]}]
set_property PACKAGE_PIN B11 [get_ports {jb[2]}]
set_property PACKAGE_PIN A10 [get_ports {jb[3]}]
set_property PACKAGE_PIN C11 [get_ports {jb[4]}]
set_property PACKAGE_PIN B10 [get_ports {jb[5]}]
set_property PACKAGE_PIN A12 [get_ports {jb[6]}]
set_property PACKAGE_PIN A11 [get_ports {jb[7]}]

set_property IOSTANDARD LVCMOS33 [get_ports {ja[*] jb[*]}]
set_property DRIVE      8        [get_ports {ja[*] jb[*]}]
set_property SLEW       SLOW     [get_ports {ja[*] jb[*]}]
## undriven wires must read 0 (the drive guard counts toggles)
set_property PULLDOWN   TRUE     [get_ports {ja[*] jb[*]}]
## No IOB packing: the role mux sits between pad and flop (the role is a
## run-time switch). The 10 ns half-period at 50 MHz leaves ample margin.

## ---------------- role switches, status LEDs ----------------
set_property PACKAGE_PIN AB1 [get_ports {sw[0]}]
set_property PACKAGE_PIN AF1 [get_ports {sw[1]}]
set_property IOSTANDARD LVCMOS12 [get_ports {sw[*]}]
set_property PACKAGE_PIN AF5 [get_ports {led[0]}]
set_property PACKAGE_PIN AE7 [get_ports {led[1]}]
set_property PACKAGE_PIN AH2 [get_ports {led[2]}]
set_property PACKAGE_PIN AE5 [get_ports {led[3]}]
set_property PACKAGE_PIN AH1 [get_ports {led[4]}]
set_property PACKAGE_PIN AE4 [get_ports {led[5]}]
set_property PACKAGE_PIN AG1 [get_ports {led[6]}]
set_property PACKAGE_PIN AF2 [get_ports {led[7]}]
set_property IOSTANDARD LVCMOS12 [get_ports {led[*]}]
set_false_path -from [get_ports {sw[*]}]
set_false_path -to   [get_ports {led[*]}]

## ---------------- received (forwarded) clocks, 50 MHz ----------------
## Only one row's clock pin is active per link (chosen by the role); both are
## declared and the pair is physically exclusive through the BUFGMUX.
create_clock -name rxclk_a0 -period 20.000 [get_ports {ja[0]}]
create_clock -name rxclk_a1 -period 20.000 [get_ports {ja[4]}]
create_clock -name rxclk_b0 -period 20.000 [get_ports {jb[0]}]
create_clock -name rxclk_b1 -period 20.000 [get_ports {jb[4]}]
set_clock_groups -physically_exclusive -group rxclk_a0 -group rxclk_a1
set_clock_groups -physically_exclusive -group rxclk_b0 -group rxclk_b1
## the PHY crosses every received clock into link_clk with an async FIFO
set_clock_groups -asynchronous -group {rxclk_a0 rxclk_a1} -group {rxclk_b0 rxclk_b1} \
    -group [get_clocks -of_objects [get_nets -hier -filter {NAME =~ *link_clk*}]]

## non-clock-capable pins into a BUFGMUX: allowed at 50 MHz
set_property CLOCK_DEDICATED_ROUTE FALSE [get_nets -of_objects [get_ports {ja[0] ja[4] jb[0] jb[4]}]]

## Data launches on the sender's rising edge; the forwarded clock is
## inverted, so at this end data changes around the received clock's FALLING
## edge and is captured on its RISING edge (half a period later).
## +-2 ns covers cable skew and the far end's clock-to-out.
## Each row's data wires are timed to that row's clock wire:
##   row 0 = pins 1..3 with clock pin 0 (listened to by a role-1 port)
##   row 1 = pins 5..7 with clock pin 4 (listened to by a role-0 port)
set_input_delay -clock rxclk_a0 -clock_fall -max  2.0 [get_ports {ja[1] ja[2] ja[3]}]
set_input_delay -clock rxclk_a0 -clock_fall -min -2.0 [get_ports {ja[1] ja[2] ja[3]}]
set_input_delay -clock rxclk_a1 -clock_fall -max  2.0 [get_ports {ja[5] ja[6] ja[7]}]
set_input_delay -clock rxclk_a1 -clock_fall -min -2.0 [get_ports {ja[5] ja[6] ja[7]}]
set_input_delay -clock rxclk_b0 -clock_fall -max  2.0 [get_ports {jb[1] jb[2] jb[3]}]
set_input_delay -clock rxclk_b0 -clock_fall -min -2.0 [get_ports {jb[1] jb[2] jb[3]}]
set_input_delay -clock rxclk_b1 -clock_fall -max  2.0 [get_ports {jb[5] jb[6] jb[7]}]
set_input_delay -clock rxclk_b1 -clock_fall -min -2.0 [get_ports {jb[5] jb[6] jb[7]}]

## Outputs: data and the forwarded clock (ODDRE1) come from the same
## link_clk, data on the rising edge and the clock inverted, so the far end
## samples mid-bit with ~10 ns of margin. At 50 MHz no output delay constraint is needed; the drive
## guard's sampling of the pads is asynchronous by design:
set_false_path -to [get_ports {ja[*] jb[*]}]
