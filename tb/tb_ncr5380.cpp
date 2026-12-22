// tb_ncr5380.cpp - the NCR 5380 core alone, with the testbench playing
// every other device on the SCSI bus and the DMA controller.
//
//     make check-ncr5380        (and check-ncr53c80: the same bench, the
//                                 53C80 build, its own expectations)
//
// Every expected value is from the NCR 5380-53C80 Design Manual, SP-1051
// (March 1986); the page is given beside each check. Timings are in core
// clocks with `tick` tied high: BUS_FREE = SETTLE = 32 and DESKEW = 5 are
// the parameters' defaults (400 ns and 60 ns at 77 MHz), and every input
// reaches the chip through two synchronising flops, so a window of a few
// clocks is allowed after each delay, never before it.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vncr5380.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

#ifndef C80
#define C80 0
#endif

static Vncr5380 *top;
static int fails, checks;

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %02x want %02x\n", w, got, want); fails++; }
}
static void ckm(const char *w, unsigned got, unsigned mask, unsigned want) {
    checks++;
    if ((got & mask) == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %02x mask %02x want %02x\n", w, got, mask, want); fails++; }
}

// ---- the bus --------------------------------------------------------------
// Line bits, asserted = 1: DB7..0 at 17..10, then DBP BSY SEL ATN REQ ACK
// C/D I/O MSG RST at 9..0.
enum { L_DBP = 1 << 9, L_BSY = 1 << 8, L_SEL = 1 << 7, L_ATN = 1 << 6,
       L_REQ = 1 << 5, L_ACK = 1 << 4, L_CD = 1 << 3, L_IO = 1 << 2,
       L_MSG = 1 << 1, L_RST = 1 << 0 };
static uint32_t L_DB(uint8_t b) { return (uint32_t)b << 10; }

static uint32_t ext;     // what the other devices assert

static uint32_t chip() {
    return ((uint32_t)top->db_pull << 10) | (top->dbp_pull << 9) | (top->bsy_pull << 8) |
           (top->sel_pull << 7) | (top->atn_pull << 6) | (top->req_pull << 5) |
           (top->ack_pull << 4) | (top->cd_pull << 3) | (top->io_pull << 2) |
           (top->msg_pull << 1) | top->rst_pull;
}
static uint32_t lines() { return chip() | ext; }
static uint8_t  dbus() { return (lines() >> 10) & 0xff; }

static void drive_lines() {
    uint32_t l = lines();
    top->db_n  = ~(l >> 10) & 0xff;
    top->dbp_n = !(l & L_DBP); top->bsy_n = !(l & L_BSY); top->sel_n = !(l & L_SEL);
    top->atn_n = !(l & L_ATN); top->req_n = !(l & L_REQ); top->ack_n = !(l & L_ACK);
    top->cd_n  = !(l & L_CD);  top->io_n  = !(l & L_IO);  top->msg_n = !(l & L_MSG);
    top->rst_n = !(l & L_RST);
}

static void clk1() {
    drive_lines();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->cs = 0; top->dma_rd = 0; top->dma_wr = 0;
    top->eval();
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

// odd parity: the DBP that makes DB7..0 + DBP odd
static uint32_t with_par(uint8_t b) {
    return L_DB(b) | (__builtin_parity(b) ? 0 : L_DBP);
}

// ---- register access --------------------------------------------------------
enum { R_CSD = 0, R_ODR = 0, R_ICR = 1, R_MR = 2, R_TCR = 3, R_CSBS = 4, R_SER = 4,
       R_BSR = 5, R_SDS = 5, R_IDR = 6, R_STR = 6, R_RPI = 7, R_SIR = 7 };
enum { ICR_RST = 0x80, ICR_AIP = 0x40, ICR_TEST = 0x40, ICR_LA = 0x20,
       ICR_ACK = 0x10, ICR_BSY = 0x08, ICR_SEL = 0x04, ICR_ATN = 0x02, ICR_DATA = 0x01 };
enum { MR_BLOCK = 0x80, MR_TARGET = 0x40, MR_PCHK = 0x20, MR_PINT = 0x10,
       MR_EOPINT = 0x08, MR_MONBSY = 0x04, MR_DMA = 0x02, MR_ARB = 0x01 };
enum { SR_RST = 0x80, SR_BSY = 0x40, SR_REQ = 0x20, SR_MSG = 0x10, SR_CD = 0x08,
       SR_IO = 0x04, SR_SEL = 0x02, SR_DBP = 0x01 };
enum { BA_END = 0x80, BA_DRQ = 0x40, BA_PERR = 0x20, BA_IRQ = 0x10, BA_PM = 0x08,
       BA_BERR = 0x04, BA_ATN = 0x02, BA_ACK = 0x01 };

static uint8_t rd(int a) {
    top->cs = 1; top->rd = 1; top->a = a; top->eval();
    uint8_t v = top->dout;
    clk1();
    return v;
}
static void wr(int a, uint8_t v) {
    top->cs = 1; top->rd = 0; top->a = a; top->din = v;
    clk1();
}

// one DMA cycle: /DACK, then the strobe at its end, then /DACK released
static uint8_t dma_read(bool eop = false) {
    top->dack = 1; top->eop = eop; run(2);
    uint8_t v = top->dma_dout;
    top->dma_rd = 1; clk1();
    top->dack = 0; top->eop = 0; clk1();
    return v;
}
static void dma_write(uint8_t v, bool eop = false) {
    top->dack = 1; top->eop = eop; top->dma_din = v; run(2);
    top->dma_wr = 1; clk1();
    top->dack = 0; top->eop = 0; clk1();
}

static bool wait_for(uint32_t mask, bool on, int limit = 200) {
    for (int i = 0; i < limit; i++) {
        if (((lines() & mask) != 0) == on) return true;
        clk1();
    }
    return ((lines() & mask) != 0) == on;
}

static void chip_reset() {
    ext = 0;
    top->rst = 1; run(4); top->rst = 0; run(4);
}

// ---- the tests ---------------------------------------------------------------

static void t_reset_state() {
    printf("reset state (p. 23 9.1: all registers cleared)\n");
    chip_reset();
    ckv("ICR reads 0", rd(R_ICR), 0x00);
    ckv("MR reads 0", rd(R_MR), 0x00);
    ckv("TCR reads 0", rd(R_TCR), 0x00);
    ckv("bus status: nothing asserted", rd(R_CSBS), 0x00);
    // phase lines 000 match TCR 000 (p. 16 PHASE MATCH)
    ckv("BSR: only PHASE MATCH", rd(R_BSR), BA_PM);
    ckv("no line driven", chip(), 0);
    ck("IRQ low", !top->irq);
    ck("DRQ low", !top->drq);
}

static void t_registers() {
    printf("register bits (pp. 10-17, 58)\n");
    chip_reset();
    // ICR (pp. 11-12): read back as written, AIP/LA read in bits 6 and 5
    wr(R_ODR, 0x5a);
    wr(R_ICR, ICR_ACK | ICR_BSY | ICR_SEL | ICR_ATN | ICR_DATA);
    run(4);
    ckv("ICR reads its assert bits", rd(R_ICR), 0x1f);
    ck("ASSERT ACK drives ACK", lines() & L_ACK);
    ck("ASSERT BSY drives BSY", lines() & L_BSY);
    ck("ASSERT SEL drives SEL", lines() & L_SEL);
    ck("ASSERT ATN drives ATN", lines() & L_ATN);
    ckv("ASSERT DATA BUS puts the ODR on DB7-0", dbus(), 0x5a);
    // 0x5a has four ones: DBP asserted makes the count odd (p. 8)
    ck("DBP generated (odd parity, 0x5a)", lines() & L_DBP);
    wr(R_ODR, 0x01); run(2);
    ck("DBP not asserted for 0x01", !(lines() & L_DBP));
    ckm("bus status sees BSY and SEL", rd(R_CSBS), SR_BSY | SR_SEL | SR_REQ, SR_BSY | SR_SEL);
    ckm("BSR sees ATN and ACK", rd(R_BSR), BA_ATN | BA_ACK, BA_ATN | BA_ACK);
    // DIFF ENBL (bit 5) does nothing on the 5380 and reads as LA (p. 12)
    wr(R_ICR, 0x20);
    ckv("DIFF ENBL is not read back (LA)", rd(R_ICR), 0x00);
    // TEST MODE (p. 12): every output driver off
    wr(R_ICR, ICR_TEST | ICR_BSY | ICR_SEL | ICR_DATA);
    run(2);
    ckv("TEST MODE drives nothing", chip(), 0);
    ckv("TEST MODE reads as AIP (0)", rd(R_ICR), 0x0d);
    wr(R_ICR, 0);
    // Mode register (p. 13), DMA MODE only with BSY (p. 14 note)
    wr(R_MR, 0xfc);
    ckv("MR reads back", rd(R_MR), 0xfc);
    wr(R_MR, MR_DMA);
    ckv("DMA MODE refused without BSY", rd(R_MR), 0x00);
    ext = L_BSY; run(3);
    wr(R_MR, MR_DMA);
    ckv("DMA MODE taken with BSY", rd(R_MR), MR_DMA);
    wr(R_MR, 0); ext = 0; run(3);
    // TCR (p. 14): bits 3..0; target lines only in target mode (p. 13)
    wr(R_TCR, 0x0f);
    ckv("TCR reads 0x0f", rd(R_TCR), 0x0f);
    run(2);
    ck("initiator: TCR drives nothing", !(lines() & (L_REQ | L_MSG | L_CD | L_IO)));
    wr(R_MR, MR_TARGET); run(2);
    ckv("target: REQ MSG C/D I/O driven", lines() & (L_REQ | L_MSG | L_CD | L_IO),
        L_REQ | L_MSG | L_CD | L_IO);
    wr(R_ICR, ICR_ATN | ICR_ACK); run(2);
    ck("target: ATN and ACK not driven", !(lines() & (L_ATN | L_ACK)));
    wr(R_TCR, L_IO >> 2 /* ASSERT I/O */); run(2);
    ckv("target: TCR 1 drives I/O only", lines() & (L_REQ | L_MSG | L_CD | L_IO), L_IO);
    wr(R_ICR, 0); wr(R_TCR, 0); wr(R_MR, 0); run(2);
    ckv("all released", chip(), 0);
}

static void t_bus_status() {
    printf("Current SCSI Bus Status and Bus and Status (pp. 15-16, 58)\n");
    chip_reset();
    struct { uint32_t line; uint8_t bit; const char *n; } m[] = {
        {L_BSY, SR_BSY, "BSY"}, {L_REQ, SR_REQ, "REQ"}, {L_MSG, SR_MSG, "MSG"},
        {L_CD, SR_CD, "C/D"}, {L_IO, SR_IO, "I/O"}, {L_SEL, SR_SEL, "SEL"},
        {L_DBP, SR_DBP, "DBP"},
    };
    char b[64];
    for (auto &x : m) {
        ext = x.line; run(3);
        snprintf(b, sizeof b, "%s in bit %02x", x.n, x.bit);
        ckv(b, rd(R_CSBS), x.bit);
    }
    ext = L_ATN; run(3);
    ckm("ATN in BSR bit 1", rd(R_BSR), 0x03, BA_ATN);
    ext = L_ACK; run(3);
    ckm("ACK in BSR bit 0", rd(R_BSR), 0x03, BA_ACK);
    ext = L_DB(0xa5); run(3);
    ckv("Current SCSI Data reads the bus", rd(R_CSD), 0xa5);
    // PHASE MATCH against TCR bits 2..0 = MSG C/D I/O (p. 16, p. 22)
    ext = L_MSG | L_CD | L_IO; run(3);
    ckm("phase 111 vs TCR 000: no match", rd(R_BSR), BA_PM, 0);
    wr(R_TCR, 0x07);
    ckm("phase 111 vs TCR 111: match", rd(R_BSR), BA_PM, BA_PM);
    ext = L_CD; run(3);
    wr(R_TCR, 0x02);
    ckm("C/D vs TCR 010: match", rd(R_BSR), BA_PM, BA_PM);
    wr(R_TCR, 0x01);
    ckm("C/D vs TCR 001: no match", rd(R_BSR), BA_PM, 0);
    ext = L_MSG; run(3);
    wr(R_TCR, 0x04);
    ckm("MSG vs TCR 100: match", rd(R_BSR), BA_PM, BA_PM);
    ext = 0; wr(R_TCR, 0); run(3);
    // the initiator drives DB only with I/O false and the phase matching (p. 12)
    wr(R_ODR, 0x3c); wr(R_ICR, ICR_DATA); run(3);
    ckv("initiator, DATA OUT phase: DB driven", dbus(), 0x3c);
    ext = L_IO; run(4);
    ckv("I/O asserted: DB released", chip() >> 10, 0x00);
    wr(R_TCR, 0x01); run(4);
    ckv("I/O asserted with TCR matching it (DATA IN): still released", chip() >> 10, 0x00);
    wr(R_TCR, 0x00);
    ext = L_CD; run(4);
    ckv("phase mismatch (C/D vs TCR 0): DB released", chip() >> 10, 0x00);
    wr(R_TCR, 0x02); run(4);
    ckv("TCR set to the phase: DB driven again", dbus(), 0x3c);
    wr(R_MR, MR_TARGET); ext = L_IO; run(4);
    ckv("target: DB driven whatever I/O says", chip() >> 10, 0x3c);
    wr(R_ICR, 0); wr(R_MR, 0); wr(R_TCR, 0); ext = 0; run(3);
}

static void t_parity() {
    printf("parity (pp. 10, 16, 21 8.4)\n");
    chip_reset();
    ext = with_par(0x03); run(3);
    wr(R_MR, MR_PCHK);
    rd(R_CSD);
    ckm("good parity: no PARITY ERROR", rd(R_BSR), BA_PERR, 0);
    ext = L_DB(0x03); run(3);      // two ones, DBP false: even
    wr(R_MR, 0);
    rd(R_CSD);
    ckm("checking off: bad parity ignored", rd(R_BSR), BA_PERR, 0);
    wr(R_MR, MR_PCHK);
    rd(R_CSD);
    ckm("bad parity on a CSD read: PARITY ERROR, no IRQ", rd(R_BSR), BA_PERR | BA_IRQ, BA_PERR);
    rd(R_RPI);
    ckm("port 7 read clears it", rd(R_BSR), BA_PERR, 0);
    wr(R_MR, MR_PCHK | MR_PINT);
    rd(R_CSD);
    ckm("with ENABLE PARITY INTERRUPT: IRQ", rd(R_BSR), BA_PERR | BA_IRQ, BA_PERR | BA_IRQ);
    ck("IRQ pin", top->irq);
    rd(R_RPI);
    ck("port 7 read clears IRQ", !top->irq);
    wr(R_MR, MR_PINT);
    rd(R_CSD);
    ck("parity interrupt needs parity checking too (p. 13)", !top->irq);
    wr(R_MR, 0); ext = 0; run(3);
}

static void t_selection() {
    printf("selection and reselection interrupt (p. 19 8.1)\n");
    chip_reset();
    wr(R_SER, 0x04);
    // initiator 7 selects target 2: SEL, DB7 and DB2, BSY false
    ext = L_SEL | with_par(0x84);
    int n = 0;
    while (!top->irq && n < 60) { clk1(); n++; }
    ck("no interrupt before the bus settle delay (32 clocks)", n >= 32);
    ck("interrupt soon after it", n <= 37);
    uint8_t ba = rd(R_BSR), sr = rd(R_CSBS);
    // expected: BSR 0 0 0 1 X 0 X 0; CSBS 0 0 0 X X X 1 X (p. 19)
    ckm("BSR as p. 19", ba, 0xf5, BA_IRQ);
    ckm("bus status as p. 19", sr, 0xe2, SR_SEL);
    ckv("CSD shows both IDs", rd(R_CSD), 0x84);
    rd(R_RPI);
    run(10);
    ck("one interrupt per selection, not repeated while it lasts", !top->irq);
    ext = 0; run(5);
    ext = L_SEL | L_IO | with_par(0x84); run(45);
    ck("reselection (I/O true) interrupts too", top->irq);
    ckm("I/O seen in bus status", rd(R_CSBS), SR_IO | SR_SEL, SR_IO | SR_SEL);
    rd(R_RPI); ext = 0; run(5);
    ext = L_SEL | L_BSY | with_par(0x84); run(45);
    ck("not while BSY is true", !top->irq);
    ext = L_SEL | with_par(0x81); run(45);
    ck("not for an ID outside the Select Enable mask", !top->irq);
    ext = 0; run(5);
    wr(R_SER, 0x00);
    ext = L_SEL | with_par(0x84); run(45);
    ck("disabled by a zero Select Enable", !top->irq);
    ext = 0; run(5);
    // a selection shorter than the settle delay is not one
    wr(R_SER, 0x04);
    ext = L_SEL | with_par(0x84); run(20);
    ext = 0; run(30);
    ck("a 20-clock glitch does not interrupt", !top->irq);
    // parity is checked during selection; PARITY INTERRUPT not needed (p. 19)
    wr(R_MR, MR_PCHK);
    ext = L_SEL | L_DB(0x84); run(45);       // 0x84 with DBP false: even
    ckm("bad parity in selection: IRQ and PARITY ERROR", rd(R_BSR), BA_IRQ | BA_PERR,
        BA_IRQ | BA_PERR);
    rd(R_RPI); ext = 0; wr(R_MR, 0); wr(R_SER, 0); run(5);
}

static void t_bus_reset() {
    printf("SCSI bus reset (pp. 21 8.3, 23 9.2-9.3)\n");
    chip_reset();
    wr(R_ODR, 0x77); wr(R_MR, MR_PCHK | MR_EOPINT); wr(R_TCR, 0x05); wr(R_SER, 0x80);
    wr(R_ICR, ICR_BSY | ICR_DATA | ICR_ATN);
    run(3);
    ext = L_RST; run(4);
    ck("RST received: IRQ (cannot be disabled)", top->irq);
    ckv("every bus signal released", chip(), 0);
    ckm("RST seen in bus status while it lasts", rd(R_CSBS), SR_RST, SR_RST);
    ext = 0; run(4);
    ckv("ICR cleared", rd(R_ICR), 0x00);
    ckv("MR cleared", rd(R_MR), 0x00);
    ckv("TCR cleared", rd(R_TCR), 0x00);
    // BSR as p. 21: 0 0 0 1 X 0 0 0
    ckm("BSR as p. 21", rd(R_BSR), 0xf7, BA_IRQ);
    wr(R_ICR, ICR_DATA); run(3);
    ckv("ODR cleared", dbus(), 0x00);
    wr(R_ICR, 0);
    ext = L_SEL | with_par(0x80); run(45);
    ck("Select Enable cleared", top->irq);    // still the RST interrupt
    rd(R_RPI); run(2);
    ck("port 7 clears the reset interrupt", !top->irq);
    run(45);
    ck("and no selection interrupt follows (SER was cleared)", !top->irq);
    ext = 0; run(5);
    // ASSERT RST (p. 12)
    wr(R_MR, MR_TARGET); wr(R_TCR, 0x07);
    wr(R_ICR, ICR_RST);
    run(4);
    ck("ASSERT RST drives RST", lines() & L_RST);
    ck("and interrupts", top->irq);
    ckv("and resets the rest: MR", rd(R_MR), 0x00);
    ckv("ICR reads ASSERT RST", rd(R_ICR), ICR_RST);
    wr(R_ICR, ICR_RST | ICR_BSY | ICR_SEL);
    run(2);
    ckv("other ICR bits do not stick while reset", rd(R_ICR), ICR_RST);
    rd(R_RPI);
    ck("IRQ cleared while RST still held", !top->irq);
    wr(R_ICR, 0); run(4);
    ck("writing 0 releases RST", !(lines() & L_RST));
    ck("no interrupt as RST goes away", !top->irq);
    // /RESET clears ASSERT RST and the latch (p. 23 9.1)
    wr(R_ICR, ICR_RST); run(4);
    chip_reset();
    ck("/RESET releases RST", !(lines() & L_RST));
    ck("/RESET clears IRQ", !top->irq);
}

static void t_arbitration() {
    printf("arbitration (pp. 12, 14, 18, 33)\n");
    chip_reset();
    wr(R_ODR, 0x80);
    ext = L_BSY | L_DB(0x01);
    wr(R_MR, MR_ARB);
    run(60);
    ckm("bus busy: no AIP", rd(R_ICR), ICR_AIP, 0);
    ckv("and nothing driven", chip(), 0);
    ext = 0;
    int n = 0;
    while (!(rd(R_ICR) & ICR_AIP) && n < 80) n++;
    ck("AIP not before the 400 ns bus free filter", n >= 31);
    ck("AIP soon after it", n <= 37);
    ck("BSY asserted by arbitration", lines() & L_BSY);
    ckv("the ODR's ID on DB", dbus(), 0x80);
    ckm("ICR: AIP, not LA, ASSERT BSY bit clear", rd(R_ICR), 0x78, ICR_AIP);
    // another device's SEL: lost (p. 12), and the chip leaves the bus (p. 33 T1)
    ext = L_SEL; run(4);
    ckm("SEL from elsewhere: LA", rd(R_ICR), ICR_AIP | ICR_LA, ICR_AIP | ICR_LA);
    ck("ID and BSY released", !(chip() & (L_BSY | L_DB(0xff))));
    wr(R_MR, 0);
    ckm("ARBITRATE off: AIP and LA clear", rd(R_ICR), ICR_AIP | ICR_LA, 0);
    ext = 0; run(5);
    // winning: the driver asserts SEL itself (Linux NCR5380_select)
    wr(R_MR, MR_ARB);
    run(45);
    ckm("AIP again", rd(R_ICR), ICR_AIP | ICR_LA, ICR_AIP);
    wr(R_ICR, ICR_SEL | ICR_BSY); run(6);
    ckm("our own SEL is not a lost arbitration", rd(R_ICR), ICR_AIP | ICR_LA, ICR_AIP);
    wr(R_MR, 0); run(2);
    ck("BSY held by ICR after ARBITRATE clears", lines() & L_BSY);
    wr(R_ICR, 0); run(3);
    // SEL held by someone: arbitration does not start (p. 18)
    ext = L_SEL; wr(R_MR, MR_ARB); run(60);
    ckm("SEL true: no AIP", rd(R_ICR), ICR_AIP, 0);
    wr(R_MR, 0); ext = 0; run(3);
}

static void t_loss_of_bsy() {
    printf("loss of BSY (pp. 13, 16, 22 8.6)\n");
    chip_reset();
    ext = L_BSY | L_IO; run(3);
    wr(R_MR, MR_MONBSY | MR_DMA);
    wr(R_ICR, ICR_ATN | ICR_DATA | ICR_ACK);
    ckm("DMA MODE set", rd(R_MR), MR_DMA, MR_DMA);
    ext = 0;
    int n = 0;
    while (!top->irq && n < 80) { clk1(); n++; }
    ck("not before the bus settle delay", n >= 32);
    ck("interrupt soon after", n <= 37);
    run(4);     // the processor answering the interrupt
    uint8_t ba = rd(R_BSR);
    // BSR 0 0 0 1 X 1 0 0, bus status all 0 (p. 22)
    ckm("BSR as p. 22", ba, 0xf7, BA_IRQ | BA_BERR);
    ckv("bus status as p. 22", rd(R_CSBS), 0x00);
    ckv("ICR lower six bits reset", rd(R_ICR) & 0x3f, 0x00);
    ckm("DMA MODE reset", rd(R_MR), MR_DMA | MR_MONBSY, MR_MONBSY);
    wr(R_MR, 0);
    rd(R_RPI);
    ckm("port 7 clears BUSY ERROR", rd(R_BSR), BA_BERR | BA_IRQ, 0);
    // a BSY drop shorter than the settle delay is ignored
    ext = L_BSY; run(3);
    wr(R_MR, MR_MONBSY);
    ext = 0; run(20); ext = L_BSY; run(40);
    ck("a 20-clock gap in BSY is not a loss", !top->irq);
    wr(R_MR, 0); ext = 0; run(45);
    ck("no interrupt with MONITOR BUSY clear", !top->irq);
}

static void t_phase_mismatch() {
    printf("phase mismatch interrupt (p. 22 8.5)\n");
    chip_reset();
    ext = L_BSY | L_IO; run(3);
    wr(R_TCR, 0x01);                       // DATA IN
    wr(R_MR, MR_DMA);
    ext = L_BSY | L_IO | L_REQ | with_par(0x11); run(4);
    ck("REQ in the phase TCR names: no interrupt", !top->irq);
    ext = L_BSY | L_IO; run(4);
    ext = L_BSY | L_CD | L_IO; run(30);    // STATUS
    ck("phase change alone: no interrupt", !top->irq);
    ext |= L_REQ; run(4);
    ck("REQ in another phase: interrupt", top->irq);
    // BSR 0 0 0 1 0 0 X 0; bus status 0 1 1 X X X 0 X (p. 22)
    ckm("BSR as p. 22", rd(R_BSR), 0xfd, BA_IRQ);
    ckm("bus status as p. 22", rd(R_CSBS), 0xe2, SR_BSY | SR_REQ);
    rd(R_RPI);
    run(10);
    ck("on the transition, not the level: no second interrupt", !top->irq);
    wr(R_MR, 0);
    ext = L_BSY | L_IO; run(4);
    ext = L_BSY | L_CD | L_IO | L_REQ; run(4);
    ck("DMA MODE off: no interrupt", !top->irq);
    ext = 0; wr(R_TCR, 0); run(3);
}

static void t_eop() {
    printf("EOP (pp. 6, 16, 20 8.2, 25 10.5.1)\n");
    chip_reset();
    ext = L_BSY; run(3);
    wr(R_MR, MR_DMA | MR_EOPINT);
    top->eop = 1; run(3); top->eop = 0; run(3);
    ck("EOP without /DACK and /IOR: interrupt", top->irq);
    ckm("but END OF DMA not set", rd(R_BSR), BA_END, 0);
    rd(R_RPI);
    dma_read(true);
    ckm("EOP with a DMA cycle: END OF DMA and IRQ", rd(R_BSR), BA_END | BA_IRQ, BA_END | BA_IRQ);
    rd(R_RPI);
    ckm("port 7 does not clear END OF DMA", rd(R_BSR), BA_END, BA_END);
    wr(R_MR, MR_DMA);
    ckm("nor does a Mode write keeping DMA MODE", rd(R_BSR), BA_END, BA_END);
    wr(R_MR, 0);
    ckm("DMA MODE reset clears END OF DMA (p. 15)", rd(R_BSR), BA_END, 0);
    wr(R_MR, MR_DMA);
    dma_read(true);
    ckm("ENABLE EOP INTERRUPT clear: END OF DMA, no IRQ", rd(R_BSR), BA_END | BA_IRQ, BA_END);
    wr(R_MR, MR_EOPINT);
    top->eop = 1; run(3); top->eop = 0; run(3);
    ck("not in DMA mode: EOP ignored", !top->irq);
    wr(R_MR, 0); ext = 0; run(3);
}

// initiator receive, the target played here (p. 30)
static void t_dma_initiator_receive() {
    printf("DMA initiator receive (pp. 11, 16, 30 11.6, 54)\n");
    chip_reset();
    const uint32_t PH = L_BSY | L_IO;          // DATA IN
    ext = PH; run(3);
    wr(R_TCR, 0x01);
    wr(R_MR, MR_DMA | MR_PCHK);
    ck("no DRQ before a start", !top->drq);
    wr(R_SIR, 0);
    run(4);
    ck("no DRQ until REQ", !top->drq);
    ck("no ACK until REQ", !(lines() & L_ACK));
    const uint8_t data[4] = {0x12, 0x34, 0x56, 0x78};
    bool ok_drq = true, ok_ack = true, ok_hold = true, ok_data = true, ok_rel = true;
    for (int i = 0; i < 4; i++) {
        ext = PH | with_par(data[i]); run(2);
        ext |= L_REQ;
        if (!wait_for(L_ACK, true, 20)) ok_ack = false;     // T9: REQ to ACK
        run(1);
        if (!top->drq) ok_drq = false;                      // T7: REQ to DRQ
        if (!(rd(R_BSR) & BA_DRQ)) ok_drq = false;
        ext = PH; run(6);
        if (!(lines() & L_ACK)) ok_hold = false;            // ACK held for the DMA
        if (dma_read() != data[i]) ok_data = false;
        if (!wait_for(L_ACK, false, 10)) ok_rel = false;    // T8: DACK false to ACK false
        if (top->drq) ok_drq = false;
    }
    ck("ACK answers each REQ", ok_ack);
    ck("DRQ for each byte, mirrored in BSR, cleared by the DMA cycle", ok_drq);
    ck("ACK held after REQ goes until the DMA takes the byte", ok_hold);
    ck("Input Data Register latched each byte", ok_data);
    ck("ACK released after the DMA cycle", ok_rel);
    ckm("good parity: no error", rd(R_BSR), BA_PERR, 0);
    // a byte with bad parity sets PARITY ERROR as it is latched (p. 11)
    ext = PH | L_DB(0x03) | L_REQ;
    wait_for(L_ACK, true, 20);
    ckm("bad parity on a DMA receive: PARITY ERROR", rd(R_BSR), BA_PERR, BA_PERR);
    ext = PH; run(3);
    ckv("IDR also readable by the CPU", rd(R_IDR), 0x03);
    ck("a CPU read does not release ACK", lines() & L_ACK);
    dma_read();
    wait_for(L_ACK, false, 10);
    rd(R_RPI);
    // normal mode: the byte ends when /DACK goes, not with /IOR (p. 13, T8)
    ext = PH | with_par(0x5e) | L_REQ;
    wait_for(L_ACK, true, 20);
    ext = PH; run(4);
    top->dack = 1; run(2);
    top->dma_rd = 1; clk1();
    run(10);
    ck("normal mode: ACK held while /DACK stays asserted after /IOR", lines() & L_ACK);
    top->dack = 0;
    ck("and released when /DACK goes", wait_for(L_ACK, false, 10));
    // REQ held over the DMA: ACK stays until REQ goes too (T10)
    ext = PH | with_par(0x9a) | L_REQ;
    wait_for(L_ACK, true, 20);
    dma_read();
    run(6);
    ck("REQ still true: ACK stays after the DMA cycle", lines() & L_ACK);
    ext = PH;
    ck("REQ false: ACK goes", wait_for(L_ACK, false, 10));
    // the last byte with EOP
    ext = PH | with_par(0xbc) | L_REQ;
    wait_for(L_ACK, true, 20);
    ext = PH; run(4);
    ckv("last byte", dma_read(true), 0xbc);
    wait_for(L_ACK, false, 10);
    ckm("END OF DMA", rd(R_BSR), BA_END, BA_END);
    // the target asks for more in the same phase (p. 54)
    ext = PH | with_par(0xde) | L_REQ;
    run(20);
    ck("after EOP: no DRQ", !top->drq);
    if (!C80) {
        ck("5380: ACKs the extra byte anyway (p. 54)", lines() & L_ACK);
        ckv("and latches it", rd(R_IDR), 0xde);
        ckm("phase still matches with ACK on (Linux's overrun test)", rd(R_BSR),
            BA_PM | BA_ACK, BA_PM | BA_ACK);
    } else {
        ck("53C80: no ACK after EOP (p. 54)", !(lines() & L_ACK));
        wr(R_SIR, 0);
        ck("until Start DMA Initiator Receive is written", wait_for(L_ACK, true, 20));
        run(2);
        ckv("which latches it", rd(R_IDR), 0xde);
    }
    wr(R_MR, 0);
    ck("DMA MODE off releases ACK (p. 25 10.5.3)", wait_for(L_ACK, false, 10));
    ext = 0; run(3);
}

// initiator send (p. 28)
static void t_dma_initiator_send() {
    printf("DMA initiator send (pp. 14, 24-25, 28 11.4, 54)\n");
    chip_reset();
    const uint32_t PH = L_BSY;                 // DATA OUT
    ext = PH; run(3);
    wr(R_TCR, 0x00);
    wr(R_MR, MR_DMA);
    wr(R_ICR, ICR_DATA);
    wr(R_SDS, 0);
    run(2);
    ck("Start DMA Send: DRQ at once", top->drq);
    top->dack = 1; run(1);
    ck("DRQ false while /DACK is asserted (T1)", !top->drq);
    top->dack = 0; run(1);
    dma_write(0x21);
    ck("DRQ cleared by the cycle", !top->drq);
    run(3);
    ckv("byte on DB", dbus(), 0x21);
    ck("no ACK before REQ", !(lines() & L_ACK));
    ext = PH | L_REQ;
    ck("ACK on REQ (T8)", wait_for(L_ACK, true, 20));
    ck("no DRQ while REQ is true", !top->drq);
    ext = PH;
    ck("DRQ as REQ goes (T9)", ({ bool g = false; for (int i = 0; i < 10 && !g; i++) { g = top->drq; clk1(); } g; }));
    run(5);
    ck("ACK held until the next byte arrives (p. 25 10.5.2)", lines() & L_ACK);
    dma_write(0x43);
    ck("the next DMA cycle releases ACK (T10)", wait_for(L_ACK, false, 10));
    ckv("and the new byte is on DB", dbus(), 0x43);
    ext = PH | L_REQ;
    wait_for(L_ACK, true, 20);
    ext = PH; run(6);
    // the last byte, with EOP
    dma_write(0x65, true);
    ckm("END OF DMA set by the EOP cycle", rd(R_BSR), BA_END, BA_END);
    if (C80) ckm("53C80: Last Byte Sent not yet", rd(R_TCR), 0x80, 0x00);
    ext = PH | L_REQ;
    wait_for(L_ACK, true, 20);
    ckv("the EOP byte is sent", dbus(), 0x65);
    run(3);
    if (C80) ckm("53C80: not sent while REQ is still true", rd(R_TCR), 0x80, 0x00);
    ext = PH; run(10);
    ck("no DRQ after the EOP byte", !top->drq);
    ck("EOP does not release ACK (p. 24)", lines() & L_ACK);
    if (C80) ckm("53C80: Last Byte Sent (p. 14)", rd(R_TCR), 0x80, 0x80);
    else ckm("5380: TCR bit 7 reads 0", rd(R_TCR), 0x80, 0x00);
    // the target changes phase: REQ in STATUS is not answered, DB released
    ext = PH | L_CD | L_IO; run(4);
    ckv("phase change: DB released", chip() >> 10, 0x00);
    wr(R_MR, 0);
    ck("DMA MODE off releases ACK", wait_for(L_ACK, false, 10));
    ckm("and clears Last Byte Sent", rd(R_TCR), 0x80, 0x00);
    // a phase mismatch at REQ is not ACKed
    ext = PH; run(3);
    wr(R_MR, MR_DMA); wr(R_SDS, 0); dma_write(0x87);
    ext = PH | L_CD | L_REQ; run(20);
    ck("REQ in the wrong phase is not ACKed", !(lines() & L_ACK));
    ck("and interrupts", top->irq);
    ckm("DRQ was not raised (p. 22)", rd(R_BSR), BA_DRQ, 0);
    rd(R_RPI); wr(R_MR, 0); wr(R_ICR, 0); ext = 0; run(3);
}

// target send (p. 27)
static void t_dma_target_send() {
    printf("DMA target send (pp. 13, 27 11.3, 54)\n");
    chip_reset();
    wr(R_ICR, ICR_BSY | ICR_DATA);
    run(3);
    wr(R_MR, MR_TARGET | MR_DMA);
    wr(R_TCR, 0x01);                           // DATA IN: we drive I/O
    run(2);
    ck("target drives I/O", lines() & L_IO);
    wr(R_SDS, 0);
    run(1);
    ck("DRQ at once", top->drq);
    dma_write(0x5a);
    int n = 0;
    while (!(lines() & L_REQ) && n < 30) { clk1(); n++; }
    ck("REQ after the data set-up time (DESKEW 5, T13)", n >= 3 && n <= 8);
    ckv("data on DB before REQ", dbus(), 0x5a);
    ck("no DRQ while waiting for ACK", !top->drq);
    ext = L_ACK; run(1);
    ck("REQ goes on ACK (T8)", wait_for(L_REQ, false, 10));
    ck("DRQ on ACK (T10)", top->drq);
    run(5);
    ck("no REQ until a byte", !(lines() & L_REQ));
    dma_write(0x6b);
    run(10);
    ck("no REQ while ACK is still true (T11)", !(lines() & L_REQ));
    ext = 0;
    ck("REQ once ACK goes", wait_for(L_REQ, true, 20));
    ckv("second byte", dbus(), 0x6b);
    ext = L_ACK; wait_for(L_REQ, false, 10); ext = 0; run(3);
    dma_write(0x7c, true);
    ck("EOP byte: REQ", wait_for(L_REQ, true, 20));
    ext = L_ACK; wait_for(L_REQ, false, 10); run(3);
    ck("no DRQ after the EOP byte", !top->drq);
    if (C80) ckm("53C80: not yet sent while ACK is true", rd(R_TCR), 0x80, 0x00);
    ext = 0; run(5);
    ck("no further REQ", !(lines() & L_REQ));
    if (C80) ckm("53C80: Last Byte Sent once ACK goes", rd(R_TCR), 0x80, 0x80);
    ckm("END OF DMA", rd(R_BSR), BA_END, BA_END);
    wr(R_MR, MR_TARGET);
    wr(R_ICR, 0); wr(R_TCR, 0); wr(R_MR, 0); run(3);
}

// target receive (p. 29)
static void t_dma_target_receive() {
    printf("DMA target receive (pp. 11, 17, 29 11.5)\n");
    chip_reset();
    wr(R_ICR, ICR_BSY); run(3);
    wr(R_MR, MR_TARGET | MR_DMA | MR_PCHK);
    wr(R_TCR, 0x02);                           // COMMAND
    wr(R_STR, 0);
    ck("REQ after Start DMA Target Receive", wait_for(L_REQ, true, 10));
    ck("C/D driven", lines() & L_CD);
    ck("no DRQ before ACK", !top->drq);
    ext = with_par(0x28); run(2);
    ext |= L_ACK;
    ck("REQ goes on ACK (T9)", wait_for(L_REQ, false, 10));
    ck("DRQ on ACK (T7)", top->drq);
    ckv("byte latched in the IDR", dma_read(), 0x28);
    run(10);
    ck("no REQ while ACK is true (T10)", !(lines() & L_REQ));
    ext = 0;
    ck("REQ when ACK goes (T10)", wait_for(L_REQ, true, 10));
    ext = with_par(0x0a) | L_ACK;
    wait_for(L_REQ, false, 10);
    ext = 0; run(10);
    ck("no REQ until the DMA takes the byte (T8)", !(lines() & L_REQ));
    ckv("second byte", dma_read(), 0x0a);
    ck("REQ after the DMA cycle", wait_for(L_REQ, true, 10));
    ext = L_DB(0x0a) | L_ACK;                  // even: a parity error
    wait_for(L_REQ, false, 10);
    ckm("parity checked on a target receive", rd(R_BSR), BA_PERR, BA_PERR);
    ext = 0;
    dma_read(true);
    run(20);
    ck("EOP: no further REQ", !(lines() & L_REQ));
    ckm("END OF DMA", rd(R_BSR), BA_END, BA_END);
    // a start register written without DMA MODE does nothing (p. 14)
    wr(R_MR, MR_TARGET);
    wr(R_STR, 0); run(10);
    ck("no DMA MODE: Start DMA Target Receive ignored", !(lines() & L_REQ));
    wr(R_ICR, 0); wr(R_MR, 0); wr(R_TCR, 0); run(3);
}

static void t_block_mode() {
    printf("block mode and READY (pp. 7, 13, 24, 31 11.7)\n");
    chip_reset();
    wr(R_ICR, ICR_BSY | ICR_DATA); run(3);
    wr(R_MR, MR_BLOCK | MR_TARGET | MR_DMA);
    wr(R_TCR, 0x01);
    wr(R_SDS, 0); run(1);
    ck("DRQ starts the transfer", top->drq);
    ck("READY too", top->ready);
    top->dack = 1; run(2);
    ck("DRQ false with /DACK held", !top->drq);
    ck("READY stays while the byte is not written", top->ready);
    top->dma_din = 0x11; top->dma_wr = 1; clk1();
    ck("READY false after the /IOW pulse (T12)", !top->ready);
    ext = 0;
    wait_for(L_REQ, true, 20);
    ext = L_ACK; run(4);
    ck("READY true on ACK (T10) with /DACK still held", top->ready);
    ck("DRQ still false under /DACK", !top->drq);
    top->dack = 0; ext = 0; run(2);
    wr(R_MR, MR_TARGET | MR_DMA);
    ck("READY only in block mode", !top->ready);
    wr(R_MR, 0);
    ck("DMA MODE off clears DRQ (p. 15)", !top->drq);
    wr(R_ICR, 0); wr(R_TCR, 0); run(3);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vncr5380;
    top->tick = 1;
    top->clk = 0; top->eval();
    t_reset_state();
    t_registers();
    t_bus_status();
    t_parity();
    t_selection();
    t_bus_reset();
    t_arbitration();
    t_loss_of_bsy();
    t_phase_mismatch();
    t_eop();
    t_dma_initiator_receive();
    t_dma_initiator_send();
    t_dma_target_send();
    t_dma_target_receive();
    t_block_mode();
    top->final();
    delete top;
    printf("tb_%s: %d checks, %d failed\n", C80 ? "ncr53c80" : "ncr5380", checks, fails);
    return fails ? 1 : 0;
}
