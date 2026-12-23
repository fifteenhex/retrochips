// i8259a_tb_top.sv - two 8259A cores, a master (m_) and a slave (s_),
// for tb_i8259a.cpp. A test top only: nothing is wired between them here.
// The bench is the board -- it connects the slave's INT to whichever
// master IR it is testing, the master's CAS outputs to the slave's CAS
// inputs, the one /INTA to both, and the two data buses by their
// dout_oe -- so one build covers a single chip, a slave on IR3 and a
// slave on IR2.
//
// SPDX-License-Identifier: GPL-2.0-or-later

`default_nettype none

module i8259a_tb_top (
    input  var logic       clk,
    input  var logic       rst,

    input  var logic       m_cs, m_a0, m_rd, m_wr,
    input  var logic [7:0] m_din,
    output var logic [7:0] m_dout,
    output var logic       m_dout_oe,
    input  var logic       m_inta,
    input  var logic [7:0] m_ir,
    output var logic       m_intr,
    input  var logic [2:0] m_cas_in,
    output var logic [2:0] m_cas_out,
    output var logic       m_cas_oe,
    input  var logic       m_sp_in,
    output var logic       m_en_out,
    output var logic       m_en_oe,

    input  var logic       s_cs, s_a0, s_rd, s_wr,
    input  var logic [7:0] s_din,
    output var logic [7:0] s_dout,
    output var logic       s_dout_oe,
    input  var logic       s_inta,
    input  var logic [7:0] s_ir,
    output var logic       s_intr,
    input  var logic [2:0] s_cas_in,
    output var logic [2:0] s_cas_out,
    output var logic       s_cas_oe,
    input  var logic       s_sp_in,
    output var logic       s_en_out,
    output var logic       s_en_oe
);
    i8259a u_m (
        .clk, .rst, .cs(m_cs), .a0(m_a0), .rd(m_rd), .wr(m_wr), .din(m_din),
        .dout(m_dout), .dout_oe(m_dout_oe), .inta(m_inta), .ir(m_ir),
        .intr(m_intr), .cas_in(m_cas_in), .cas_out(m_cas_out),
        .cas_oe(m_cas_oe), .sp_in(m_sp_in), .en_out(m_en_out), .en_oe(m_en_oe)
    );
    i8259a u_s (
        .clk, .rst, .cs(s_cs), .a0(s_a0), .rd(s_rd), .wr(s_wr), .din(s_din),
        .dout(s_dout), .dout_oe(s_dout_oe), .inta(s_inta), .ir(s_ir),
        .intr(s_intr), .cas_in(s_cas_in), .cas_out(s_cas_out),
        .cas_oe(s_cas_oe), .sp_in(s_sp_in), .en_out(s_en_out), .en_oe(s_en_oe)
    );
endmodule

`default_nettype wire
