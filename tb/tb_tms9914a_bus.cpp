// tb_tms9914a_bus.cpp - the TMS9914A behind its pins: the CE/WE/DBIN host
// cycle, ACCRQ/ACCGR DMA, RESET, the phi pin as the part's clock, the
// transceiver controls and the GPIB pin directions.
//
//     make check-tms9914a_bus
//
// Expectations from "TMS9914A General Purpose Interface Bus (GPIB)
// Controller Data Manual" (TI, Dec 1982): the read and write cycles
// (Figures 4-2, 4-3, p.4-5: a read is CE low with DBIN high, a write CE,
// WE and DBIN low and taken at the first of WE and CE to end), DMA
// (section 2.2 p.2-11 and Figures 4-4, 4-5 p.4-6: ACCGR low disables CE and
// the address, DBIN low reads Data In, DBIN high with WE low writes Data
// Out, a WE pulse in a DMA read is ignored), the terminal table (pp.2-13,
// 2-14: D0 is the MSB, RESET active low, INT open drain, IEEE-488 lines
// negative logic), TE and CONT (section 2.4 p.2-14), and the example on
// p.2-11 of what a byte written to Data Out looks like on DIO8..DIO1.
// The core's own behaviour is tb_tms9914a's business; this bench asks
// what the pins do. None was obtained by running the design.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vtms9914a_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vtms9914a_bus *t;
static int fails, checks;
static void ck(const char *w, long got, long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}

// what the rest of the cable holds (1 = asserted, i.e. low on the pin)
static struct { int atn, dav, ndac, nrfd, eoi, srq, ren, ifc; uint8_t dio; } ex;
static int phi_run = 1, phi_ph;

// the pins as the board wires them: a push-pull pin that is enabled drives
// its level, and any outside assertion pulls it low (open drain / wired-OR
// through the transceivers)
static void cable() {
    auto lvl = [](int ext, int oe, int o) { return (ext ? 0 : 1) & (oe ? o : 1); };
    t->atn_in  = lvl(ex.atn,  t->atn_oe,  t->atn_o);
    t->dav_in  = lvl(ex.dav,  t->dav_oe,  t->dav_o);
    t->ndac_in = lvl(ex.ndac, t->ndac_oe, t->ndac_o);
    t->nrfd_in = lvl(ex.nrfd, t->nrfd_oe, t->nrfd_o);
    t->eoi_in  = lvl(ex.eoi,  t->eoi_oe,  t->eoi_o);
    t->srq_in  = lvl(ex.srq,  t->srq_oe,  t->srq_o);
    t->ren_in  = (ex.ren ? 0 : 1) & !t->ren_pull;
    t->ifc_in  = (ex.ifc ? 0 : 1) & !t->ifc_pull;
    uint8_t d = 0;
    for (int i = 0; i < 8; i++)
        d |= lvl((ex.dio >> i) & 1, t->dio_oe, (t->dio_o >> i) & 1) << i;
    t->dio_in = d;
}
static void clk() {
    if (phi_run && ++phi_ph >= 2) { phi_ph = 0; t->phi = !t->phi; }
    cable();
    t->clk = 0; t->eval(); t->clk = 1; t->eval();
}
static void run(int n) { for (int i = 0; i < n; i++) clk(); }

// byte <-> the D pins: D0 is the MSB
static uint8_t pins_in(uint8_t v) { uint8_t r = 0; for (int n = 0; n < 8; n++) if (v & (0x80 >> n)) r |= 1 << n; return r; }
static uint8_t pins_out() { uint8_t r = 0; for (int n = 0; n < 8; n++) if (t->d_out & (1 << n)) r |= 0x80 >> n; return r; }

enum { SETTLE = 6 };
// a host read; returns the byte (0xEE if the lines were not driven)
static int rd(int rs) {
    t->rs = rs; t->we_n = 1; t->ce_n = 0; t->dbin = 1; run(SETTLE);
    int v = t->d_oe ? pins_out() : 0xEE;
    t->ce_n = 1; t->dbin = 0; run(SETTLE);
    return v;
}
// a host write ended by WE (the usual order) or by CE first
static void wr(int rs, uint8_t v, bool ce_first = false) {
    t->rs = rs; t->d_in = pins_in(v); t->dbin = 0; t->ce_n = 0; t->we_n = 0; run(SETTLE);
    if (ce_first) { t->ce_n = 1; run(2); t->we_n = 1; }
    else          { t->we_n = 1; run(2); t->ce_n = 1; }
    run(SETTLE);
}
static void aux(uint8_t v) { wr(3, v); }
static void reset() { t->reset_n = 0; run(8); t->reset_n = 1; run(8); }

enum { B_ATN = 0x80, B_DAV = 0x40, B_NDAC = 0x20, B_NRFD = 0x10, B_EOI = 0x08, B_SRQ = 0x04, B_IFC = 0x02, B_REN = 0x01 };
enum { A_LADS = 0x04, A_TADS = 0x02 };
enum { I0_BI = 0x20, I0_BO = 0x10 };

// an outside talker sends one byte through the pins; returns whether the
// part accepted it
static int send_ext(uint8_t b, bool atn, int limit = 4000) {
    ex.atn = atn; ex.dio = b; ex.eoi = 0; run(16);
    int n = 0;
    while (!t->nrfd_o && t->nrfd_oe && n++ < limit) run(1);       // wait for not-ready to end
    if (n >= limit) return 0;
    ex.dav = 1; n = 0;
    while (!t->ndac_o && t->ndac_oe && n++ < limit) run(1);       // wait for accepted
    ex.dav = 0; ex.dio = 0; run(8);
    return n < limit;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    setvbuf(stdout, nullptr, _IOLBF, 0);
    t = new Vtms9914a_bus;
    t->reset_n = 1; t->ce_n = 1; t->we_n = 1; t->dbin = 0; t->accgr_n = 1; t->rs = 0;
    t->d_in = 0; t->phi = 0;
    t->dio_in = 0xFF; t->dav_in = t->ndac_in = t->nrfd_in = t->atn_in = t->eoi_in = t->srq_in = 1;
    t->ren_in = t->ifc_in = 1;
    run(4);
    reset();

    printf("the host read cycle (Figure 4-2)\n");
    ck("the data lines float with CE high", t->d_oe, 0);
    ck("INT not pulled after RESET", t->int_pull, 0);
    ck("ACCRQ high (inactive)", t->accrq_n, 1);
    t->rs = 3; t->ce_n = 0; t->dbin = 1; run(SETTLE);
    ck("CE low with DBIN high drives the lines", t->d_oe, 1);
    t->dbin = 0; run(SETTLE);
    ck("DBIN low: the lines float again", t->d_oe, 0);
    t->dbin = 1; t->ce_n = 1; run(SETTLE);
    ck("DBIN high with CE high: the lines float", t->d_oe, 0);
    t->rs = 3; t->ce_n = 0; run(SETTLE);
    ck("(driven again)", t->d_oe, 1);
    t->ce_n = 1; run(1);
    ck("the drivers turn off as CE ends the read, not clocks later (tz)", t->d_oe, 0);
    t->dbin = 0; run(SETTLE);
    t->rs = 4; t->ce_n = 0; t->dbin = 1; run(SETTLE);
    ck("register 4 is not driven", t->d_oe, 0);
    t->rs = 5; run(SETTLE);
    ck("register 5 is not driven", t->d_oe, 0);
    t->rs = 6; run(SETTLE);
    ck("register 6 (Command Pass Through) is driven", t->d_oe, 1);
    t->ce_n = 1; t->dbin = 0; run(SETTLE);

    printf("INT and the interrupt registers through the pins\n");
    aux(0x00);                                  // clear swrst
    wr(1, 0x01);                                // Int Mask 1: IFC
    ex.ifc = 1; run(16); ex.ifc = 0; run(16);
    ck("an IFC on the pin pulls INT (open drain)", t->int_pull, 1);
    t->rs = 1; t->ce_n = 0; t->dbin = 1; run(SETTLE);
    ck("Int Status 1 reads IFC", pins_out(), 0x01);
    ck("... and it is not cleared while the read lasts", t->int_pull, 1);
    run(20);
    ck("... however long CE stays low", pins_out(), 0x01);
    t->ce_n = 1; t->dbin = 0; run(SETTLE);
    ck("the read cleared it when CE ended the access", t->int_pull, 0);
    ck("Int Status 1 now empty", rd(1), 0x00);
    wr(1, 0x00);
    // a DBIN pulse with CE high is not an access
    wr(1, 0x01);
    ex.ifc = 1; run(16); ex.ifc = 0; run(16);
    t->rs = 1; t->ce_n = 1; t->dbin = 1; run(SETTLE); t->dbin = 0; run(SETTLE);
    ck("DBIN alone (CE high) does not read: the interrupt stays", t->int_pull, 1);
    ck("read it", rd(1), 0x01);
    wr(1, 0x00);

    printf("the host write cycle (Figure 4-3)\n");
    t->rs = 1; t->d_in = pins_in(0x01); t->dbin = 0; t->ce_n = 0; t->we_n = 0; run(SETTLE);
    ck("the data lines are not driven during a write", t->d_oe, 0);
    t->we_n = 1; run(SETTLE); t->ce_n = 1; run(SETTLE);
    rd(1);
    wr(1, 0x00);
    wr(1, 0x01, true);                          // ended by CE first
    ex.ifc = 1; run(16); ex.ifc = 0; run(16);
    ck("a write ended by CE is taken (mask set: INT)", t->int_pull, 1);
    rd(1);
    wr(1, 0x00);                                // ended by WE first
    ex.ifc = 1; run(16); ex.ifc = 0; run(16);
    ck("a write ended by WE is taken (mask clear: no INT)", t->int_pull, 0);
    rd(1);
    // WE pulsing with CE high is not a write
    t->rs = 1; t->d_in = pins_in(0x01); t->dbin = 0; t->ce_n = 1; t->we_n = 0; run(SETTLE); t->we_n = 1; run(SETTLE);
    ex.ifc = 1; run(16); ex.ifc = 0; run(16);
    ck("WE with CE high writes nothing", t->int_pull, 0);
    rd(1);
    // CE and DBIN low with WE high is not a write either
    t->rs = 1; t->d_in = pins_in(0x01); t->dbin = 0; t->ce_n = 0; t->we_n = 1; run(SETTLE); t->ce_n = 1; run(SETTLE);
    ex.ifc = 1; run(16); ex.ifc = 0; run(16);
    ck("CE low, WE high, DBIN low writes nothing", t->int_pull, 0);
    rd(1);
    // the data and the address are those of the last clock of the cycle: they
    // may change as WE ends it (th(DA) and th(AD) are 0, p.4-2)
    t->rs = 1; t->d_in = pins_in(0x01); t->dbin = 0; t->ce_n = 0; t->we_n = 0; run(SETTLE);
    t->we_n = 1; t->d_in = pins_in(0x00); t->rs = 0; run(SETTLE);
    t->ce_n = 1; run(SETTLE);
    ex.ifc = 1; run(16); ex.ifc = 0; run(16);
    ck("data changing as WE ends the cycle: the value before is written", t->int_pull, 1);
    rd(1);
    wr(1, 0x00);

    printf("TR (p.2-14: activated by the fget command)\n");
    ck("TR low at rest", t->tr, 0);
    aux(0x06);                                  // fget
    run(SETTLE);
    ck("fget: TR high (active high)", t->tr, 1);
    run(200);
    ck("... and the pulse ends", t->tr, 0);

    printf("D0 is the MSB: Data Out against DIO8..DIO1 (p.2-11)\n");
    wr(4, 21);                                  // address 21
    aux(0x8A);                                  // ton
    run(16);
    ck("TACS: TE high", t->te, 1);
    wr(7, 0x01);                                // D7 set only
    ck("DIO1 is the LSB: DIO1 true (low), the rest false", t->dio_o, 0xFE);
    ck("the lines are driven (TE high)", t->dio_oe, 1);
    run(400);
    ex.nrfd = 0; ex.ndac = 1; run(100);         // a listener takes it
    ex.ndac = 0; ex.nrfd = 0; run(100);
    aux(0x0A);                                  // ton off
    aux(0x80);
    aux(0x00);

    printf("RESET is active low and clears the masks and status\n");
    wr(1, 0x01);
    ex.ifc = 1; run(16); ex.ifc = 0; run(16);
    ck("INT pulled before the reset", t->int_pull, 1);
    t->reset_n = 0; run(8);
    ck("RESET low: INT released", t->int_pull, 0);
    t->reset_n = 1; run(8);
    ck("after RESET: Int Status 1 empty", rd(1), 0x00);
    ck("... and the part is held in swrst: address status idle", rd(2) & 0x06, 0x00);

    printf("ACCRQ and ACCGR (section 2.2, Figures 4-4, 4-5)\n");
    aux(0x00);
    wr(4, 21);
    t->accgr_n = 1;
    ex.atn = 1;
    send_ext(0x20 | 21, true);                  // MLA
    ex.atn = 0; run(8);
    ck("addressed to listen", rd(2) & A_LADS, A_LADS);
    ck("ACCRQ high before any byte", t->accrq_n, 1);
    send_ext(0xA5, false);
    run(8);
    ck("a byte arrived: ACCRQ low (asserted)", t->accrq_n, 0);
    t->accgr_n = 0; t->dbin = 0; run(SETTLE);
    ck("ACCGR low, DBIN low: Data In is driven", t->d_oe, 1);
    ck("... with the byte, whatever RS2..0 say", (t->rs = 2, run(SETTLE), pins_out()), 0xA5);
    ck("ACCGR low: ACCRQ back high", t->accrq_n, 1);
    t->accgr_n = 1; run(SETTLE);
    ck("ACCGR high again: the lines float", t->d_oe, 0);
    ck("the DMA read took Data In: BI cleared", rd(0) & I0_BI, 0);
    // a DMA write: the talker
    aux(0x09);                                  // lon off
    aux(0x8A);                                  // ton
    run(16);
    ck("talker: BO asks for a DMA cycle", t->accrq_n, 0);
    // ACCGR low disables CE: with DBIN high and no WE it is no access at all
    t->d_in = pins_in(0xA7); t->accgr_n = 0; t->dbin = 1; t->we_n = 1; t->ce_n = 0; t->rs = 0; run(SETTLE);
    ck("ACCGR low: CE no longer enables a cycle, nothing is driven", t->d_oe, 0);
    t->ce_n = 1; t->accgr_n = 1; t->dbin = 0; run(200);
    ck("a DMA cycle with DBIN high and WE high writes nothing: no byte sent", t->dio_o, 0xFF);
    // a WE pulse during a DMA read must not write Data Out: BO stays
    t->accgr_n = 0; t->dbin = 0; run(SETTLE);
    t->we_n = 0; run(SETTLE); t->we_n = 1; run(SETTLE);
    t->accgr_n = 1; t->dbin = 0; run(SETTLE);
    ck("a WE pulse in a DMA read writes nothing: BO still set", rd(0) & I0_BO, I0_BO);
    // the DMA write: ACCGR low, DBIN high, WE low
    t->d_in = pins_in(0x5A); t->accgr_n = 0; t->dbin = 1; t->we_n = 0; run(SETTLE);
    t->we_n = 1; run(2); t->accgr_n = 1; run(SETTLE); t->dbin = 0; run(SETTLE);
    ck("the DMA write took Data Out: BO cleared", rd(0) & I0_BO, 0);
    run(200);
    ck("... and the byte is on the lines: DIO = ~0x5A", t->dio_o, (uint8_t)~0x5A);
    aux(0x0A);
    aux(0x80);
    aux(0x00);

    printf("phi is the part's clock\n");
    aux(0x8A);
    phi_run = 0; run(4);
    wr(7, 0x33);
    run(400);
    ck("phi stopped: DAV never asserted (T1 counts phi)", t->dav_o, 1);
    ex.nrfd = 0; ex.ndac = 1;
    phi_run = 1; run(400);
    ck("phi running: the byte is offered, DAV true (low)", t->dav_o, 0);
    ex.ndac = 0; run(100);
    aux(0x0A); aux(0x80); aux(0x00);
    // the tick is phi's rising edge: stepping phi by hand, the byte is offered
    // while phi is high, not after it falls
    aux(0x8A);
    phi_run = 0; t->phi = 0; run(4);
    ex.nrfd = 0; ex.ndac = 1;
    wr(7, 0x44);
    int phase = 0;
    for (int i = 0; i < 40 && !phase; i++) {
        t->phi = 1; run(8);
        if (!t->dav_o) { phase = 1; break; }
        t->phi = 0; run(8);
        if (!t->dav_o) phase = 2;
    }
    ck("the part's clock ticks on phi's rising edge", phase, 1);
    phi_run = 1; t->phi = 0;
    ex.ndac = 0; run(100);
    aux(0x0A); aux(0x80); aux(0x00);
    // NRFD held by another listener holds the source off
    aux(0x8A);
    ex.nrfd = 1; ex.ndac = 1;
    wr(7, 0x45);
    run(300);
    ck("another device holds NRFD: no DAV", t->dav_o, 1);
    ex.nrfd = 0; run(100);
    ck("NRFD released: the byte is offered", t->dav_o, 0);
    ex.ndac = 0; run(100);
    aux(0x0A); aux(0x80); aux(0x00);

    printf("the transceiver controls and pin directions (section 2.4)\n");
    ex.nrfd = ex.ndac = ex.atn = 0; reset(); aux(0x00);
    ck("idle: TE low", t->te, 0);
    ck("idle: CONT high (not in charge)", t->cont_n, 1);
    ck("idle: DIO not driven", t->dio_oe, 0);
    ck("idle: DAV not driven", t->dav_oe, 0);
    ck("idle: NRFD and NDAC are the part's outputs", (t->nrfd_oe << 1) | t->ndac_oe, 3);
    ck("idle: ATN not driven", t->atn_oe, 0);
    ck("idle: SRQ may be driven", t->srq_oe, 1);
    ck("idle: EOI not driven", t->eoi_oe, 0);
    aux(0x8A); run(16);
    ck("TACS: TE high", t->te, 1);
    ck("TACS: DIO and DAV driven", (t->dio_oe << 1) | t->dav_oe, 3);
    ck("TACS: NRFD and NDAC released", (t->nrfd_oe << 1) | t->ndac_oe, 0);
    ck("TACS, ATN false: EOI follows TE", t->eoi_oe, 1);
    aux(0x0A); aux(0x80); aux(0x00);
    aux(0x8F); run(16);                         // sic: in charge, ATN true
    ck("in charge: CONT low", t->cont_n, 0);
    ck("in charge: ATN driven and true (low)", (t->atn_oe << 1) | t->atn_o, 2);
    ck("in charge: IFC pulled low", t->ifc_pull, 1);
    ck("in charge: SRQ not driven", t->srq_oe, 0);
    ck("CACS: TE high", t->te, 1);
    ck("ATN true: EOI follows CONT (driven)", t->eoi_oe, 1);
    aux(0x0F);
    ck("sic cleared: IFC released", t->ifc_pull, 0);
    aux(0x90); run(16);
    ck("sre: REN pulled low", t->ren_pull, 1);
    aux(0x10);
    ck("sre cleared: REN released", t->ren_pull, 0);
    aux(0x80); aux(0x00);

    printf("lines the others hold\n");
    ex.ifc = 1; ex.ren = 1; ex.srq = 1; run(16);
    ck("IFC, REN and SRQ on the pins show in the bus status", rd(3) & (B_IFC | B_REN | B_SRQ), B_IFC | B_REN | B_SRQ);
    ex.ifc = ex.ren = ex.srq = 0; run(16);
    ck("... and go when released", rd(3) & (B_IFC | B_REN | B_SRQ), 0);
    aux(0x80); aux(0x00);
    aux(0x90); run(16);
    ck("the part's own REN shows (as its own)", rd(3) & B_REN, B_REN);
    aux(0x10);
    ex.atn = 1; ex.eoi = 1; run(16);
    ck("ATN and EOI from the pins show in the bus status", rd(3) & (B_ATN | B_EOI), B_ATN | B_EOI);
    ck("parallel poll (ATN and EOI, not in charge): TE high", t->te, 1);
    ck("... and EOI is an input with ATN true and not in charge", t->eoi_oe, 0);
    ex.atn = ex.eoi = 0; run(16);
    ck("... and low again", t->te, 0);

    printf("tb_tms9914a_bus: %d checks, %d failed\n", checks, fails);
    delete t;
    return fails ? 1 : 0;
}
