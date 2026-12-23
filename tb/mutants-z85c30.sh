#!/usr/bin/env bash
# mutants-z85c30.sh - put SCC defects back; tb_z85c30 must fail on each.
#
# The defects a Z8530 model is known to grow: a baud rate generator one
# count out, a clock mode or stop length wrong, parity sense or bit order
# reversed, the receive FIFO the wrong depth or its overrun flagging the
# wrong character, errors latched that should not be (or not latched),
# the external/status latches showing live values or reopening on an odd
# number of changes, the register pointer surviving an access, the
# vector status in the wrong bits, and the daisy chain ignoring IUS, IEI,
# MIE or DLC. Each is a one-line edit.
#
# Generated list; every edit must match (an edit that matches nothing is
# BROKEN, see tb/mutlib.sh).
#
# SPDX-License-Identifier: GPL-2.0-or-later
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
. tb/mutlib.sh

MUT_TOP=z85c30
MUT_TB=tb/tb_z85c30.cpp
MUT_SRC="common/rc_sync.sv z85c30/z85c30_chan.sv z85c30/z85c30.sv"
MUT_INC="common z85c30"
C=z85c30/z85c30_chan.sv
T=z85c30/z85c30.sv
mut_init

mutate "BRG half period TC+1 (no reload count)" $C '
s = s.replace("""brg_out <= !brg_out;
                brg_rl  <= 1\x27b1;""", """brg_out <= !brg_out;
                brg_cnt <= tc;""", 1)'
mutate "BRG source select inverted" $C '
s = s.replace("""wire brg_src  = wr14[1] ? pclk_en : rtxc_ev;""", """wire brg_src  = wr14[1] ? rtxc_ev : pclk_en;""", 1)'
mutate "BRG enable not synchronised (counts at once)" $C '
s = s.replace("""if (!brg_sync[1]) begin
                brg_sync <= {brg_sync[0], 1\x27b1};
            end else if (brg_rl) begin""", """if (brg_rl) begin""", 1)'
mutate "x16 clock mode divides by 8" $C '
s = s.replace("""2\x27d1: f = 7\x27d16;""", """2\x27d1: f = 7\x27d8;""", 1)'
mutate "TRxC driven although it is the Tx clock" $C '
s = s.replace("""wire trxc_is_in = wr11[6:5] == 2\x27b01 || wr11[4:3] == 2\x27b01 || !wr11[2];""", """wire trxc_is_in = wr11[6:5] == 2\x27b01 || !wr11[2];""", 1)'
mutate "two stop bits sent as one" $C '
s = s.replace("""2\x27d3:    tx_stopm1 = {f[5:0], 1\x27b0} - 7\x27d1;""", """2\x27d3:    tx_stopm1 = f - 7\x27d1;""", 1)'
mutate "one and a half stop bits sent as two" $C '
s = s.replace("""2\x27d2:    tx_stopm1 = f + half - 7\x27d1;""", """2\x27d2:    tx_stopm1 = {f[5:0], 1\x27b0} - 7\x27d1;""", 1)'
mutate "transmit parity sense inverted" $C '
s = s.replace("""wire       tx_par  = wr4[1] ? ^tx_d : !(^tx_d);""", """wire       tx_par  = wr4[1] ? !(^tx_d) : ^tx_d;""", 1)'
mutate "transmitter sends MSB first" $C '
s = s.replace("""wire [8:0] tx_frame = {1\x27b0, tx_d}""", """wire [8:0] tx_frame = {1\x27b0, {<<{tx_d}}}""", 1)'
mutate "five-or-less 1111xxxx sends two bits" $C '
s = s.replace("""!tx_buf[5] ? 4\x27d3 : !tx_buf[4] ? 4\x27d2 : 4\x27d1;""", """!tx_buf[5] ? 4\x27d3 : !tx_buf[4] ? 4\x27d2 : 4\x27d2;""", 1)'
mutate "Tx IP set while the buffer is empty, before any write" $C '
s = s.replace("""else if (tx_load) tx_ipf <= 1\x27b1;""", """else if (tbe) tx_ipf <= 1\x27b1;""", 1)'
mutate "Reset TxINT Pending ignored" $C '
s = s.replace("""if (w8 || c_rsttx || !wr1[1]) tx_ipf <= 1\x27b0;""", """if (w8 || !wr1[1]) tx_ipf <= 1\x27b0;""", 1)'
mutate "All Sent set when the start bit goes" $C '
s = s.replace("""                tx_cnt  <= f - 7\x27d1;
                all_sent <= 1\x27b0;""", """                tx_cnt  <= f - 7\x27d1;
                all_sent <= 1\x27b1;""", 1)'
mutate "auto-enables RTS not held until All Sent" $C '
s = s.replace("""else if (!(auto_en && async) || all_sent) rts_act <= 1\x27b0;""", """else rts_act <= 1\x27b0;""", 1)'
mutate "/DTR polarity inverted" $C '
s = s.replace("""assign dtr_req_n = wr14[2] ? !(tbe && wr5[3]) : !wr5[7];""", """assign dtr_req_n = wr14[2] ? !(tbe && wr5[3]) : wr5[7];""", 1)'
mutate "Send Break ignored" $C '
s = s.replace("""wire loop_d = wr5[4] ? 1\x27b0 : tx_line;""", """wire loop_d = tx_line;""", 1)'
mutate "auto echo not routed" $C '
s = s.replace("""assign txd  = echo ? rxd_now : loop_d;""", """assign txd  = loop_d;""", 1)'
mutate "auto enables ignore /CTS" $C '
s = s.replace("""wire tx_en = async ? wr5[3] && (!auto_en || cts_act || loopback || echo)""", """wire tx_en = async ? wr5[3]""", 1)'
mutate "Tx underrun/EOM not set while disabled" $C '
s = s.replace("""if (crst || !wr5[3]) tx_eom <= 1\x27b1;""", """if (crst) tx_eom <= 1\x27b1;""", 1)'
mutate "tx_char_valid pulsed in auto echo" $C '
s = s.replace("""if (tx_done && !echo && async) begin""", """if (tx_done && async) begin""", 1)'
mutate "local loopback not routed to the receiver" $C '
s = s.replace("""wire rx_in = loopback ? loop_d : rxd_now;""", """wire rx_in = rxd_now;""", 1)'
mutate "auto enables ignore /DCD" $C '
s = s.replace("""wire rx_en = async && wr3[0] && (!auto_en || dcd_act || loopback);""", """wire rx_en = async && wr3[0];""", 1)'
mutate "unused receive bits read 0" $C '
s = s.replace("""d  = (rx_nt >= 4\x27d8) ? v[7:0] : (v[7:0] | (8\x27hff << rx_nt));""", """d  = v[7:0];""", 1)'
mutate "receive parity check inverted" $C '
s = s.replace("""pe = wr4[0] && (wr4[1] ? ^(v & rx_tmsk) : !(^(v & rx_tmsk)));""", """pe = wr4[0] && (wr4[1] ? !(^(v & rx_tmsk)) : ^(v & rx_tmsk));""", 1)'
mutate "receiver assembles MSB first" $C '
s = s.replace("""rx_sh  <= {rx_in, rx_sh[8:1]};""", """rx_sh  <= {rx_sh[7:0], rx_in};""", 1)'
mutate "start bit not validated at mid-bit" $C '
s = s.replace("""else if (rx_in) rx_st <= R_HUNT;   // a glitch""", """else if (1\x27b0) rx_st <= R_HUNT;""", 1)'
mutate "framing error never recorded" $C '
s = s.replace("""push_w[9] = !rx_in && !rx_zero;""", """push_w[9] = 1\x27b0;""", 1)'
mutate "break null character carries a framing error" $C '
s = s.replace("""push_w[9] = !rx_in && !rx_zero;""", """push_w[9] = !rx_in;""", 1)'
mutate "break never ends" $C '
s = s.replace("""R_BREAK: begin
                        if (rx_in) begin""", """R_BREAK: begin
                        if (1\x27b0) begin""", 1)'
mutate "receive FIFO two deep" $C '
s = s.replace("""2\x27d2: begin n2 = push_w; nc = 2\x27d3; end""", """2\x27d2: n1 = {1\x27b1, push_w[9:0]};""", 1)'
mutate "overrun character not flagged" $C '
s = s.replace("""2\x27d3: n2 = {1\x27b1, push_w[9:0]};""", """2\x27d3: n2 = push_w;""", 1)'
mutate "overrun not latched when its character is read" $C '
s = s.replace("""lat_ovr <= lat_ovr | top[10];""", """lat_ovr <= lat_ovr;""", 1)'
mutate "parity error not latched" $C '
s = s.replace("""lat_pe  <= lat_pe  | top[8];""", """lat_pe  <= lat_pe;""", 1)'
mutate "Error Reset leaves the latched errors" $C '
s = s.replace("""lat_ovr <= 1\x27b0;
                lat_pe  <= 1\x27b0;""", """locked  <= locked;""", 1)'
mutate "special condition does not lock the FIFO" $C '
s = s.replace("""wire        do_lock  = rd_pop && lockmode && top_spec && !locked;""", """wire        do_lock  = 1\x27b0;""", 1)'
mutate "interrupt on first character never disarmed" $C '
s = s.replace("""else if (rd_pop && rx_avail && wr1[4:3] == 2\x27b01)
                rx_armed <= 1\x27b0;""", """""", 1)'
mutate "Enable Int on Next Rx Character ignored" $C '
s = s.replace("""if (c_rxnxt || (w1""", """if (1\x27b0 || (w1""", 1)'
mutate "interrupt on all characters only on special conditions" $C '
s = s.replace("""2\x27d2: ip_rx = rx_avail;""", """2\x27d2: ip_rx = top_spec;""", 1)'
mutate "host characters not paced by the line rate" $C '
s = s.replace("""rx_idle >= rx_chartime;""", """1\x27b1;""", 1)'
mutate "host pacing forgets the stop bit" $C '
s = s.replace("""rx_nt + 4\x27d2} << f_log2;""", """rx_nt + 4\x27d1} << f_log2;""", 1)'
mutate "host character without its parity bit" $C '
s = s.replace("""({8\x27d0, h_par & wr4[0]} << rx_nd)""", """({8\x27d0, 1\x27b0} << rx_nd)""", 1)'
mutate "RR0 shows live values while the latches are closed" $C '
s = s.replace("""(es_closed ? es_lat : es_cur)""", """(es_cur)""", 1)'
mutate "Reset Ext/Status always opens the latches" $C '
s = s.replace("""es_closed <= es_again;""", """es_closed <= 1\x27b0;""", 1)'
mutate "break transition while closed forgotten" $C '
s = s.replace("""brk_seen <= 1\x27b1;""", """brk_seen <= 1\x27b0;""", 1)'
mutate "Tx underrun/EOM 1 -> 0 interrupts too" $C '
s = s.replace("""(wr15[6] && tx_eom && !es_lat[3])""", """(wr15[6] && tx_eom != es_lat[3])""", 1)'
mutate "zero count shown with its IE clear" $C '
s = s.replace("""tbe, wr15[1] && brg_zero, rx_avail};""", """tbe, brg_zero, rx_avail};""", 1)'
mutate "zero count never interrupts" $C '
s = s.replace("""wire        zc_rise = wr15[1] && brg_zero && !zc_prev;""", """wire        zc_rise = 1\x27b0;""", 1)'
mutate "CTS reported with the pin polarity" $C '
s = s.replace("""wire cts_act  = !cts_lvl;""", """wire cts_act  = cts_lvl;""", 1)'
mutate "SYNC not forced 0 with the crystal" $C '
s = s.replace("""wire sync_act = async ? !wr11[7] && !sync_lvl : hunt;""", """wire sync_act = async ? !sync_lvl : hunt;""", 1)'
mutate "channel reset leaves WR15" $C '
s = s.replace("""            wr15 <= 7\x27h7c;
        end else if (wr) begin""", """        end else if (wr) begin""", 1)'
mutate "pointer not reset by a control read" $T '
s = s.replace("""                else    ptr <= \x270;""", """                else if (!rw) ptr <= \x270;""", 1)'
mutate "Point High ignored" $T '
s = s.replace("""if (w0) ptr <= {din[5:3] == 3\x27d1, din[2:0]};""", """if (w0) ptr <= {1\x27b0, din[2:0]};""", 1)'
mutate "a data access resets the pointer" $T '
s = s.replace("""if (cs && !dc) begin""", """if (cs) begin""", 1)'
mutate "RR4 is not an image of RR0" $T '
s = s.replace("""4\x27d0, 4\x27d4:   dout = rr0[ab];""", """4\x27d0, 4\x27d4:   dout = reg_sel[2] ? 8\x27h00 : rr0[ab];""", 1)'
mutate "status high ignored" $T '
s = s.replace("""modvec = wr9[4] ? {wr2[7]""", """modvec = 1\x27b0 ? {wr2[7]""", 1)'
mutate "status high not bit-reversed" $T '
s = s.replace("""{wr2[7], k[0], k[1], k[2], wr2[3:0]}""", """{wr2[7], k, wr2[3:0]}""", 1)'
mutate "A Rx available coded as Ext/Status" $T '
s = s.replace("""6\x27b000001: code = rx_spec[1] ? 3\x27b111 : 3\x27b110;""", """6\x27b000001: code = rx_spec[1] ? 3\x27b111 : 3\x27b101;""", 1)'
mutate "channel B outranks channel A" $T '
s = s.replace("""wire [5:0] ip_hi  = first1(ip);""", """wire [5:0] ip_hi  = first1({ip[2:0], ip[5:3]});""", 1)'
mutate "RR3 bits in reverse order" $T '
s = s.replace("""dout = ab ? {2\x27b00, ip[0], ip[1], ip[2],
                                                  ip[3], ip[4], ip[5]} : 8\x27h00;""", """dout = ab ? {2\x27b00, ip} : 8\x27h00;""", 1)'
mutate "RR3 readable in channel B" $T '
s = s.replace("""4\x27d3, 4\x27d7:   dout = ab ?""", """4\x27d3, 4\x27d7:   dout = 1\x27b1 ?""", 1)'
mutate "MIE ignored" $T '
s = s.replace("""wire any_req = mie && iei && |req;""", """wire any_req = iei && |req;""", 1)'
mutate "IEI ignored" $T '
s = s.replace("""wire any_req = mie && iei && |req;""", """wire any_req = mie && |req;""", 1)'
mutate "IUS does not mask lower sources" $T '
s = s.replace("""req[i] = ip[i] && !(|(ius & ((6\x27d2 << i) - 6\x27d1)));""", """req[i] = ip[i];""", 1)'
mutate "Reset Highest IUS does nothing" $T '
s = s.replace("""if (c_rhius) ius_n = ius_n & ~ius_hi;""", """""", 1)'
mutate "IEO ignores DLC" $T '
s = s.replace("""assign ieo = iei && !wr9[2] &&""", """assign ieo = iei &&""", 1)'
mutate "IEO ignores IUS" $T '
s = s.replace("""!wr9[2] && !(|ius) &&""", """!wr9[2] &&""", 1)'
mutate "NV ignored" $T '
s = s.replace("""dout_oe = any_req && !wr9[1];""", """dout_oe = any_req;""", 1)'
mutate "VIS ignored" $T '
s = s.replace("""wire [7:0] ack_vec = wr9[0] ?""", """wire [7:0] ack_vec = 1\x27b0 ?""", 1)'
mutate "software acknowledge not implemented" $T '
s = s.replace("""wire sw_ack  = ctl_rd && ptr == 4\x27d2 && wr9[5];""", """wire sw_ack  = 1\x27b0;""", 1)'
mutate "channel resets A and B swapped" $T '
s = s.replace("""wire [1:0] crst = {hrst || (w9 && din[7:6] == 2\x27b10),
                       hrst || (w9 && din[7:6] == 2\x27b01)};""", """wire [1:0] crst = {hrst || (w9 && din[7:6] == 2\x27b01),
                       hrst || (w9 && din[7:6] == 2\x27b10)};""", 1)'
mutate "hardware reset command clears MIE instead of taking it" $T '
s = s.replace("""if (w9) wr9 <= din[5:0];""", """if (w9) wr9 <= hw_cmd ? 6\x27d0 : din[5:0];""", 1)'

# synchronous modes, the minimum (LocalTalk)
mutate "sync mode: transmitter held off as in async" $C '
s = s.replace("                       : wr5[3];", "                       : 1\x27b0;")'
mutate "sync mode: Tx clock from WR11 (the DPLL stalls it)" $C '
s = s.replace("        if (!async) tx_ev = rtxc_ev && sy_cnt == 8\x27d0;   // synchronous: see tx_en\n", "")'
mutate "sync mode: running dry does not set Tx underrun/EOM" $C '
s = s.replace("        else if (!async && tx_done && !tx_full) tx_eom <= 1\x27b1;\n", "")'
mutate "sync mode: RR0 D4 is the /SYNC pin" $C '
s = s.replace("wire sync_act = async ? !wr11[7] && !sync_lvl : hunt;", "wire sync_act = !wr11[7] && !sync_lvl;")'
mutate "sync mode: characters given to the host" $C '
s = s.replace("if (tx_done && !echo && async) begin", "if (tx_done && !echo) begin")'

mut_done
