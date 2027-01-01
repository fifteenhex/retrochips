// tb_tms9914a.cpp - the TMS9914A core against its data manual.
//
//     make check-tms9914a
//
// Expectations: "TMS9914A General Purpose Interface Bus (GPIB) Controller
// Data Manual" (TI, Dec 1982): the registers (Tables 2-1, 2-2, p.2-2), the
// interrupt bits and what sets and clears them (p.2-2..2-4), the address
// status and bus status registers (p.2-5, 2-9), the auxiliary commands
// (Table 2-3, p.2-5..2-9), the talker and listener state diagrams (Figures
// 3-4, 3-5: lon and ton unaddress each other, UNL, OTA), the IEEE-488
// handshake; and the HP 9000/340 boot ROM's test of its HP-IB (ROM
// 0x48D2..0x4964), which says what a working part answers to that
// sequence on an empty bus. None was obtained by running the core.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vtms9914a.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>

static Vtms9914a *t;
static int fails, checks;
static void ck(const char *w, long got, long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}
// one clock; the part's own clock every other one
static unsigned ncyc;
static void clk() { t->tick = (ncyc++ & 1); t->clk = 0; t->eval(); t->clk = 1; t->eval(); t->tick = 0; }
static void idle(int n = 1) { t->cs = 0; t->rd = 0; t->wr = 0; for (int i = 0; i < n; i++) clk(); }
static uint8_t rd(int r) { t->cs = 1; t->rd = 1; t->wr = 0; t->rs = r; t->eval(); uint8_t v = t->dout; clk(); idle(); return v; }
static void wr(int r, uint8_t v) { t->cs = 1; t->wr = 1; t->rd = 0; t->rs = r; t->din = v; clk(); idle(); }
static void aux(uint8_t v) { wr(3, v); }
static void ext(int atn, int dav, int ndac, int nrfd, int eoi, int srq, int ifc, int ren) {
    t->ext_atn = atn; t->ext_dav = dav; t->ext_ndac = ndac; t->ext_nrfd = nrfd;
    t->ext_eoi = eoi; t->ext_srq = srq; t->ext_ifc = ifc; t->ext_ren = ren;
}
// bus status register bits (D0 = bit 7)
enum { B_ATN = 0x80, B_DAV = 0x40, B_NDAC = 0x20, B_NRFD = 0x10, B_EOI = 0x08, B_SRQ = 0x04, B_IFC = 0x02, B_REN = 0x01 };
enum { A_REM = 0x80, A_LLO = 0x40, A_ATN = 0x20, A_LPAS = 0x10, A_TPAS = 0x08, A_LADS = 0x04, A_TADS = 0x02 };
enum { I0_INT0 = 0x80, I0_INT1 = 0x40, I0_BI = 0x20, I0_BO = 0x10, I0_END = 0x08, I0_SPAS = 0x04, I0_RLC = 0x02, I0_MAC = 0x01 };
enum { I1_GET = 0x80, I1_ERR = 0x40, I1_UNC = 0x20, I1_APT = 0x10, I1_DCAS = 0x08, I1_MA = 0x04, I1_SRQ = 0x02, I1_IFC = 0x01 };

// an external talker (or controller) sends one byte with the three-wire
// handshake; returns 0 if the part never accepted it
static int send_ext(uint8_t b, bool atn, bool eoi = false, int limit = 2000) {
    t->ext_atn = atn; t->ext_dio = b; t->ext_eoi = eoi;
    idle(4);                    // an acceptor has a moment to answer ATN
    int n = 0;
    while ((t->nrfd_out) && n++ < limit) idle();          // wait for ready
    if (n >= limit) return 0;
    t->ext_dav = 1;
    n = 0;
    while (t->ndac_out && n++ < limit) idle();            // wait for accepted
    t->ext_dav = 0; t->ext_dio = 0; t->ext_eoi = 0;
    idle(2);
    return n < limit;
}
// the same in two halves, for a DAC holdoff: DAV up, and whether the part
// accepted (NDAC false) within `limit` clocks; then DAV down
static int dav_up(uint8_t b, bool atn, int limit = 200) {
    t->ext_atn = atn; t->ext_dio = b; t->ext_eoi = 0;
    idle(4);
    int n = 0;
    while (t->nrfd_out && n++ < 2000) idle();
    t->ext_dav = 1;
    n = 0;
    while (t->ndac_out && n++ < limit) idle();
    return n < limit;
}
static void dav_down() { t->ext_dav = 0; t->ext_dio = 0; idle(2); }
// an external listener takes one byte from the part; returns the byte, or
// -1 if none came
static int take_ext(int limit = 4000) {
    t->ext_nrfd = 0; t->ext_ndac = 1;
    int n = 0;
    while (!t->dav_out && n++ < limit) idle();
    if (n >= limit) { t->ext_ndac = 0; return -1; }
    int b = t->dio_out;
    int e = t->eoi_out;
    t->ext_nrfd = 1; idle(); t->ext_ndac = 0;
    n = 0;
    while (t->dav_out && n++ < limit) idle();
    t->ext_ndac = 1; t->ext_nrfd = 0; idle(2);
    t->ext_ndac = 0;
    return b | (e << 8);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    setvbuf(stdout, nullptr, _IOLBF, 0);
    t = new Vtms9914a;
    ext(0, 0, 0, 0, 0, 0, 0, 0); t->ext_dio = 0;
    t->rst = 1; idle(2); t->rst = 0; idle();

    printf("reset (p.2-6, Table 2-4)\n");
    ck("Int Status 0 held at 0 in swrst", rd(0), 0x00);
    ck("Int Status 1 held at 0", rd(1), 0x00);
    ck("address status: idle", rd(2) & 0xDF, 0x00);
    ck("nothing on the bus", rd(3), 0x00);
    ck("INT not pulled", t->int_pull, 0);
    t->cs = 1; t->rd = 1; t->rs = 4; t->eval();
    ck("register 4 is not driven (an address switch may sit there)", t->dout_oe, 0);
    t->rs = 5; t->eval();
    ck("register 5 is not driven", t->dout_oe, 0);
    t->rs = 3; t->eval();
    ck("register 3 is driven", t->dout_oe, 1);
    idle();

    printf("the HP 340 boot ROM's HP-IB test (ROM 0x4974, 0x48DA..0x4964)\n");
    aux(0x80);                          // swrst
    aux(0x93);                          // dai
    wr(0, 0); wr(1, 0);                 // masks
    wr(4, 21);                          // address 21
    aux(0x00);                          // swrst clear
    aux(0x10);                          // sre clear
    aux(0x8F);                          // sic
    idle(200);
    ck("sic: IFC on the bus", t->ifc_out, 1);
    ck("... the bus status does not show its own IFC (p.2-9)", rd(3) & B_IFC, 0);
    aux(0x0F);                          // sic clear
    aux(0x90);                          // sre
    aux(0x0B);                          // gts
    ck("in charge after sic (CONT)", t->cic, 1);
    ck("bus status & 0xCB = REN only", rd(3) & 0xCB, 0x01);
    ck("address status & 0xE6 = 0", rd(2) & 0xE6, 0x00);
    aux(0x8A);                          // ton
    ck("ton: TADS", rd(2) & 0xE6, A_TADS);
    aux(0x89);                          // lon
    ck("lon: LADS and REM, TADS gone (Figure 3-5)", rd(2) & 0xE6, A_REM | A_LADS);
    aux(0x8A);
    ck("(not the ROM's) ton again: LADS gone", rd(2) & (A_LADS | A_TADS), A_TADS);
    aux(0x89);
    aux(0x09);                          // lon clear
    aux(0x0C);                          // tca
    int n = 0;
    while (!(rd(3) & B_ATN) && n++ < 127) ;
    ck("tca: ATN true within 127 reads", n < 127, 1);
    ck("address status & 0xE6 = REM, ATN", rd(2) & 0xE6, A_REM | A_ATN);
    uint8_t i0 = rd(0), i1 = rd(1);
    ck("Int Status 0: BO and RLC", i0, I0_BO | I0_RLC);
    ck("Int Status 1 but SRQ: nothing (the ROM masks 0xFFFD)", i1 & 0xFD, 0x00);
    ck("INT not pulled: masked, and dai", t->int_pull, 0);
    ck("a read clears Int Status 0", rd(0), 0x00);
    aux(0x0B);                          // gts
    ck("gts: ATN false", rd(3) & B_ATN, 0);

    printf("commands as the controller, accepted by its own acceptor\n");
    aux(0x0C);                          // tca
    idle(4);
    rd(0); rd(1);
    wr(7, 0x3F);                        // UNL
    n = 0;
    while (!(rd(0) & I0_BO) && n++ < 500) ;
    ck("UNL sent: BO again", n < 500, 1);
    wr(7, 0x20 | 21);                   // MLA 21: its own listen address
    n = 0; uint8_t s0 = 0;
    while (!((s0 |= rd(0)) & I0_BO) && n++ < 500) ;
    ck("its own MLA: sent", n < 500, 1);
    ck("... MAC (my address change)", s0 & I0_MAC, I0_MAC);
    ck("... LADS", rd(2) & A_LADS, A_LADS);
    ck("... MA", rd(1) & I1_MA, I1_MA);
    ck("... REM: addressed with REN", rd(2) & A_REM, A_REM);
    wr(7, 0x3F);                        // UNL again
    while (!(rd(0) & I0_BO) && n++ < 500) ;
    ck("UNL: LADS gone", rd(2) & A_LADS, 0);
    ck("an unrecognised universal command (0x1F) is UNC", (wr(7, 0x1F), idle(100), rd(1) & I1_UNC), I1_UNC);
    ck("... and is in the Command Pass Through register", rd(6), 0x1F);

    printf("data with nobody listening: ERR (p.2-4)\n");
    aux(0x8A);                          // ton: talk
    aux(0x0B);                          // gts
    idle(4);
    rd(1);
    aux(0x13); wr(0, I0_BO);            // INT shows BO without reading it
    ck("an active talker with nothing to send: BO", t->int_pull, 1);
    wr(7, 0x55);
    ck("writing Data Out clears BO", t->int_pull, 0);
    idle(100);
    ck("... and no BO without an acceptor", t->int_pull, 0);
    wr(0, 0); aux(0x93);
    ck("ERR", rd(1) & I1_ERR, I1_ERR);
    ck("no DAV (no acceptor)", t->dav_out, 0);

    printf("data to an external listener\n");
    t->ext_ndac = 1; t->ext_nrfd = 1;   // a listener is there, not ready
    idle(60);
    ck("no DAV while NRFD is true", t->dav_out, 0);
    int b = take_ext();
    ck("the byte goes out with the handshake", b & 0xFF, 0x55);
    ck("... without EOI", b >> 8, 0);
    n = 0;
    while (!(rd(0) & I0_BO) && n++ < 200) ;
    ck("BO after it", n < 200, 1);
    aux(0x08);                          // feoi
    wr(7, 0xAA);
    t->ext_ndac = 1;
    b = take_ext();
    ck("feoi: the next byte", b & 0xFF, 0xAA);
    ck("... with EOI", b >> 8, 1);
    wr(7, 0x5A);
    t->ext_ndac = 1;
    b = take_ext();
    ck("the byte after it", b & 0xFF, 0x5A);
    ck("... without EOI: feoi is for one byte", b >> 8, 0);
    t->ext_ndac = 0;
    aux(0x0A);                          // ton clear

    printf("as a device: an external controller\n");
    aux(0x12);                          // rlc: release control
    aux(0x10);                          // sre clear
    ck("rlc: not in charge", t->cic, 0);
    t->ext_ren = 1;
    wr(1, I1_GET | I1_DCAS);            // unmask GET and DCAS
    rd(0); rd(1);
    ck("listen address 21 accepted", send_ext(0x20 | 21, true), 1);
    ck("LADS", rd(2) & A_LADS, A_LADS);
    ck("LPAS", rd(2) & A_LPAS, A_LPAS);
    ck("REM (REN true)", rd(2) & A_REM, A_REM);
    ck("RLC", rd(0) & I0_RLC, I0_RLC);
    aux(0x13);                          // dai clear: INT may be pulled
    ck("GET with GET unmasked: not accepted, a DAC holdoff (p.2-3)", dav_up(0x08, true), 0);
    ck("... NDAC held", t->ndac_out, 1);
    ck("INT pulled: unmasked", t->int_pull, 1);
    aux(0x93);                          // dai
    ck("dai: INT not pulled", t->int_pull, 0);
    aux(0x13);
    ck("dai clear: pulled again", t->int_pull, 1);
    ck("TR high through the holdoff", t->tr, 1);
    ck("GET in Int Status 1", rd(1) & I1_GET, I1_GET);
    ck("the read clears it: INT released", t->int_pull, 0);
    aux(0x01);                          // dacr
    int acc = 0;
    for (int i = 0; i < 20 && !acc; i++) { idle(); acc = !t->ndac_out; }
    ck("dacr releases NDAC: accepted", acc, 1);
    dav_down();
    ck("... TR low again", t->tr, 0);
    ck("DCL with DCAS unmasked: held", dav_up(0x14, true), 0);
    ck("DCAS", rd(1) & I1_DCAS, I1_DCAS);
    aux(0x01);
    idle(20);
    ck("dacr: accepted", t->ndac_out, 0);
    dav_down();
    ck("GET masked: accepted without a holdoff", (wr(1, I1_DCAS), dav_up(0x08, true)), 1);
    dav_down();
    ck("... INT not pulled for it", t->int_pull, 0);
    ck("... still in Int Status 1", rd(1) & I1_GET, I1_GET);
    wr(1, 0);
    ck("LLO", send_ext(0x11, true), 1);
    ck("local lockout", rd(2) & A_LLO, A_LLO);
    aux(0x07);                          // rtl: locked out, still remote
    ck("rtl under LLO: still remote", rd(2) & A_REM, A_REM);
    t->ext_ren = 0; idle(2);
    ck("REN false: local, lockout gone", rd(2) & (A_REM | A_LLO), 0);
    t->ext_ren = 1;

    printf("data from an external talker\n");
    t->ext_atn = 0; idle(4);
    rd(0);
    ck("a data byte", send_ext(0x41, false), 1);
    ck("BI", rd(0) & I0_BI, I0_BI);
    ck("Data In", rd(7), 0x41);
    ck("a second byte waits for the read (RFD holdoff, p.2-3)", send_ext(0x42, false), 1);
    ck("... held until read: NRFD true", (idle(2), (int)t->nrfd_out), 1);
    ck("END with EOI", (rd(7), send_ext(0x43, false, true), rd(0) & I0_END), I0_END);
    ck("... the byte", rd(7), 0x43);
    aux(0x83);                          // hdfa
    send_ext(0x44, false);
    rd(7);
    idle(4);
    ck("hdfa: still held after the read", t->nrfd_out, 1);
    aux(0x02);                          // rhdf
    idle(4);
    ck("rhdf releases it", t->nrfd_out, 0);
    aux(0x03);                          // hdfa clear

    printf("serial poll\n");
    t->ext_atn = 1;
    ck("UNL", send_ext(0x3F, true), 1);
    ck("talk address 21", send_ext(0x40 | 21, true), 1);
    ck("TADS", rd(2) & A_TADS, A_TADS);
    wr(5, 0x40 | 0x05);                 // rsv1 and status 5
    idle(2);
    ck("rsv1: SRQ asserted", t->srq_out, 1);
    ck("SPE", send_ext(0x18, true), 1);
    t->ext_atn = 0; idle(4);
    rd(0);
    t->ext_ndac = 1;
    b = take_ext();
    ck("the status byte, RQS (D7 line 7) set", b & 0xFF, 0x45);
    ck("SRQ released", t->srq_out, 0);
    ck("SPAS", rd(0) & I0_SPAS, I0_SPAS);
    t->ext_ndac = 0;
    t->ext_atn = 1;
    ck("SPD", send_ext(0x19, true), 1);
    ck("UNT", send_ext(0x5F, true), 1);
    ck("UNT: TADS gone", rd(2) & A_TADS, 0);
    wr(5, 0);

    printf("parallel poll\n");
    t->ext_atn = 0;
    aux(0x8F); idle(10); aux(0x0F);     // in charge again
    aux(0x8E);                          // rpp
    t->ext_dio = 0x24;
    idle(4);
    ck("rpp: EOI with ATN", (t->eoi_out << 1) | t->atn_out, 3);
    ck("the response in Command Pass Through", rd(6), 0x24);
    aux(0x0E);
    t->ext_dio = 0;
    idle(2);
    ck("rpp clear: EOI released", t->eoi_out, 0);

    printf("another's IFC\n");
    aux(0x12);                          // rlc
    t->ext_atn = 1;
    send_ext(0x20 | 21, true);
    t->ext_atn = 0;
    rd(1);
    t->ext_ifc = 1; idle(4); t->ext_ifc = 0; idle(2);
    ck("IFC interrupt", rd(1) & I1_IFC, I1_IFC);
    ck("IFC: listener idle", rd(2) & A_LADS, 0);
    ck("IFC shows in the bus status from another", (t->ext_ifc = 1, rd(3) & B_IFC), B_IFC);
    t->ext_ifc = 0;

    printf("the address register\n");
    wr(4, 0x40 | 21);                   // dal
    t->ext_atn = 1;
    send_ext(0x20 | 21, true);
    ck("dal: its listen address ignored", rd(2) & A_LADS, 0);
    wr(4, 21);
    aux(0x80);
    wr(4, 7);
    aux(0x00);
    send_ext(0x20 | 7, true);
    ck("a new address, written in swrst, is used", rd(2) & A_LADS, A_LADS);
    t->ext_atn = 0;

    printf("ACCRQ (p.2-11, section 2.2)\n");
    t->rst = 1; idle(2); t->rst = 0; idle(2);
    ext(0, 0, 0, 0, 0, 0, 0, 0); t->ext_dio = 0;
    t->dma_gr = 0;
    aux(0x00);
    wr(4, 21);
    ck("ACCRQ idle after reset", t->accrq, 0);
    t->ext_atn = 1;
    send_ext(0x20 | 21, true);                  // addressed to listen
    t->ext_atn = 0;
    idle(4);
    ck("ACCRQ not set by an addressing byte (no BI)", t->accrq, 0);
    send_ext(0x55, false);
    idle(4);
    ck("a byte in Data In (BI) requests a DMA cycle", t->accrq, 1);
    rd(0);
    ck("reading Int Status 0 does not clear ACCRQ", t->accrq, 1);
    ck("reading Data In clears ACCRQ", (rd(7), t->accrq), 0);
    send_ext(0x66, false);
    idle(4);
    ck("the next byte requests again", t->accrq, 1);
    t->dma_gr = 1; idle(2);
    ck("ACCGR clears ACCRQ", t->accrq, 0);
    t->dma_gr = 0; idle(2);
    ck("ACCRQ stays clear once ACCGR is released", t->accrq, 0);
    rd(7);
    send_ext(0x77, false);
    idle(4);
    aux(0x80);
    ck("swrst clears ACCRQ", t->accrq, 0);
    aux(0x00);
    // the talker: BO requests a DMA cycle, writing Data Out clears it
    t->rst = 1; idle(2); t->rst = 0; idle(2);
    aux(0x00);
    wr(4, 21);
    ck("a talker not yet active: no ACCRQ", t->accrq, 0);
    aux(0x8A);                                  // ton
    idle(4);
    ck("BO in the talker active state requests a DMA cycle", t->accrq, 1);
    wr(7, 0x41);
    ck("writing Data Out clears ACCRQ", t->accrq, 0);
    // the controller in CACS: BO does not request (BO . /CACS)
    t->rst = 1; idle(2); t->rst = 0; idle(2);
    aux(0x00);
    aux(0x8F);                                  // sic: controller active
    idle(6);
    ck("controller active: the BO interrupt leaves ACCRQ alone", t->accrq, 0);
    ck("... though BO is set", (rd(0) & I0_BO), I0_BO);

    printf("TE and CONT sense (p.2-13, 2-14)\n");
    t->rst = 1; idle(2); t->rst = 0; idle(2);
    ext(0, 0, 0, 0, 0, 0, 0, 0); t->ext_dio = 0;
    ck("TE low in swrst", t->te, 0);
    aux(0x00);
    ck("TE low when idle", t->te, 0);
    ck("CONT sense: not in charge", t->cic, 0);
    aux(0x8A);                                  // ton: a talker with its address
    idle(2);
    ck("TE high in TACS", t->te, 1);
    aux(0x0A);
    idle(2);
    ck("TE low again when the talker is off", t->te, 0);
    t->ext_atn = 1; idle(2);
    ck("TE low with ATN alone (an ordinary command, not in charge)", t->te, 0);
    t->ext_eoi = 1; idle(2);
    ck("TE high in a parallel poll (EOI and ATN, not in charge)", t->te, 1);
    aux(0x80);                                  // swrst while the poll is on the bus
    idle(2);
    ck("swrst drops TE even with EOI and ATN true", t->te, 0);
    aux(0x00);
    t->ext_eoi = 0; t->ext_atn = 0; idle(2);
    aux(0x8F);                                  // sic
    idle(2);
    ck("TE high in CACS", t->te, 1);
    ck("CONT sense: in charge", t->cic, 1);
    aux(0x80);
    ck("swrst drops TE", t->te, 0);
    aux(0x00);

    printf("software reset\n");
    rd(0);
    send_ext(0x55, false);
    aux(0x80);
    ck("swrst clears Int Status 0", rd(0), 0x00);
    ck("... and the addressed states", rd(2) & 0x1F, 0x00);
    aux(0x00);
    t->rst = 1; idle(); t->rst = 0; idle();
    wr(1, 0xFF);
    ck("the RESET pin: nothing pending, INT not pulled", t->int_pull, 0);

    printf("tb_tms9914a: %d checks, %d failed\n", checks, fails);
    delete t;
    return fails ? 1 : 0;
}
