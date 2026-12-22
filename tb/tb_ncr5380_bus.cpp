// tb_ncr5380_bus.cpp - the 5380 behind its pins (ncr5380_bus.sv): the
// /CS /IOR /IOW register cycle, the /DACK cycle, /EOP and /RESET.
//
//     make check-ncr5380_bus
//
// Expectations from SP-1051: pin functions pp. 6-7, register map p. 10,
// CPU and DMA timing pp. 26-30, reset p. 23. The register behaviour
// itself is tb_ncr5380's business; this bench checks that each pin cycle
// reaches the core once, at the right edge, with the right data.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vncr5380_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>

static Vncr5380_bus *top;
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

enum { L_DBP = 1 << 9, L_BSY = 1 << 8, L_SEL = 1 << 7, L_ATN = 1 << 6,
       L_REQ = 1 << 5, L_ACK = 1 << 4, L_CD = 1 << 3, L_IO = 1 << 2,
       L_MSG = 1 << 1, L_RST = 1 << 0 };
static uint32_t ext;
static uint32_t chip() {
    return ((uint32_t)top->db_pull << 10) | (top->dbp_pull << 9) | (top->bsy_pull << 8) |
           (top->sel_pull << 7) | (top->atn_pull << 6) | (top->req_pull << 5) |
           (top->ack_pull << 4) | (top->cd_pull << 3) | (top->io_pull << 2) |
           (top->msg_pull << 1) | top->rst_pull;
}
static uint32_t lines() { return chip() | ext; }
static uint8_t dbus() { return (lines() >> 10) & 0xff; }

static void clk1() {
    uint32_t l = lines();
    top->db_n  = ~(l >> 10) & 0xff;
    top->dbp_n = !(l & L_DBP); top->bsy_n = !(l & L_BSY); top->sel_n = !(l & L_SEL);
    top->atn_n = !(l & L_ATN); top->req_n = !(l & L_REQ); top->ack_n = !(l & L_ACK);
    top->cd_n  = !(l & L_CD);  top->io_n  = !(l & L_IO);  top->msg_n = !(l & L_MSG);
    top->rst_n = !(l & L_RST);
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

static void idle_pins() {
    top->cs_n = 1; top->ior_n = 1; top->iow_n = 1; top->dack_n = 1; top->eop_n = 1;
}

// a register write: /CS and /IOW low for 6 clocks (78 ns at 77 MHz, over
// the 70 ns of p. 26 T3), address and data steady through it
static void wr(int a, uint8_t v) {
    top->a = a; top->d_in = v; top->cs_n = 0; run(1);
    top->iow_n = 0; run(6);
    top->iow_n = 1; run(1); top->cs_n = 1; run(3);
}
// a register read: the value on D7..D0 late in the strobe (p. 26 T4)
static bool oe_after;   // D7..D0 still driven just after /IOR rose
static uint8_t rd(int a, bool *oe_during = nullptr) {
    top->a = a; top->cs_n = 0; run(1);
    top->ior_n = 0; run(6);
    top->eval();
    uint8_t v = top->d_out;
    if (oe_during) *oe_during = top->d_oe;
    top->ior_n = 1; top->eval(); oe_after = top->d_oe;
    run(1); top->cs_n = 1; run(3);
    return v;
}
// a DMA read in normal mode: /DACK, /IOR inside it, /DACK last (p. 30)
static uint8_t dma_rd(bool eop = false, bool *oe = nullptr) {
    top->dack_n = 0; run(2);
    top->ior_n = 0; if (eop) top->eop_n = 0; run(6);
    top->eval();
    uint8_t v = top->d_out;
    if (oe) *oe = top->d_oe;
    top->ior_n = 1; top->eop_n = 1; run(1); top->dack_n = 1; run(3);
    return v;
}
static void dma_wr(uint8_t v, bool eop = false) {
    top->dack_n = 0; top->d_in = v; run(2);
    top->iow_n = 0; if (eop) top->eop_n = 0; run(6);
    top->iow_n = 1; top->eop_n = 1; run(1); top->dack_n = 1; run(3);
}
static bool wait_for(uint32_t m, bool on, int lim = 60) {
    for (int i = 0; i < lim; i++) {
        if (((lines() & m) != 0) == on) return true;
        clk1();
    }
    return false;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vncr5380_bus;
    top->tick = 1;
    idle_pins();
    top->reset_n = 0; run(6); top->reset_n = 1; run(4);

    printf("register cycles (pp. 10, 26)\n");
    bool oe = false;
    ck("D7..D0 not driven while idle", !top->d_oe);
    wr(0, 0xc3);                                  // Output Data
    wr(1, 0x01);                                  // ASSERT DATA BUS
    run(3);
    ckv("a /CS /IOW cycle writes the ODR", dbus(), 0xc3);
    ckv("Mode reads 0 after /RESET", rd(2, &oe), 0x00);
    ck("D7..D0 driven during the read", oe);
    ck("and released as /IOR rises (p. 26 T5: 20 ns hold)", !oe_after);
    wr(2, 0x20);
    ckv("Mode written", rd(2), 0x20);
    ckv("ICR read back", rd(1), 0x01);
    // data changing during /IOW: the value at its trailing edge counts
    top->a = 3; top->d_in = 0x0f; top->cs_n = 0; run(1);
    top->iow_n = 0; run(3); top->d_in = 0x02; run(3);
    top->iow_n = 1; run(1); top->cs_n = 1; run(3);
    ckv("a write takes the data at the end of /IOW (p. 26 T5)", rd(3), 0x02);
    // the address at the trailing edge too
    top->a = 2; top->d_in = 0x30; top->cs_n = 0; run(1);
    top->iow_n = 0; run(3); top->a = 3; run(3);
    top->iow_n = 1; run(1); top->cs_n = 1; run(3);
    ckv("and the address at the end of /IOW", rd(3), 0x00);
    ckv("so the TCR was written, not the Mode register", rd(2), 0x20);
    // /IOR without /CS and without /DACK selects nothing
    top->ior_n = 0; run(6);
    ck("/IOR alone drives nothing", !top->d_oe);
    top->ior_n = 1; run(2);
    top->iow_n = 0; top->a = 2; top->d_in = 0xff; run(6); top->iow_n = 1; run(3);
    ckv("/IOW alone writes nothing", rd(2), 0x20);
    wr(2, 0x00); wr(1, 0x00);

    printf("one read, one clear: port 7 (pp. 17, 19)\n");
    ext = L_RST; run(6); ext = 0; run(4);
    ck("RST: IRQ", top->irq);
    // a long /IOR holds the value it started with and clears once
    top->a = 5; top->cs_n = 0; run(1); top->ior_n = 0; run(30);
    top->eval();
    ck("BSR read shows IRQ for the whole strobe", top->d_out & 0x10);
    top->ior_n = 1; run(1); top->cs_n = 1; run(3);
    rd(7);
    ck("port 7 read clears IRQ", !top->irq);

    printf("DMA cycles (pp. 6-7, 28, 30)\n");
    ext = L_BSY; run(4);
    wr(3, 0x00); wr(2, 0x02); wr(1, 0x01);         // DATA OUT, DMA MODE, ASSERT DATA BUS
    wr(5, 0x00);                                  // Start DMA Send
    run(2);
    ck("DRQ", top->drq);
    top->dack_n = 0; run(4);
    ck("DRQ false from /DACK (T1)", !top->drq);
    top->dack_n = 1; run(2);
    dma_wr(0x9a);
    run(3);
    ckv("/DACK /IOW writes the ODR without /CS", dbus(), 0x9a);
    ck("DRQ cleared by the cycle", !top->drq);
    ext = L_BSY | L_REQ;
    ck("ACK on REQ", wait_for(L_ACK, true));
    ext = L_BSY;
    ck("DRQ for the next byte", ({ bool g = false; for (int i = 0; i < 20 && !g; i++) { g = top->drq; clk1(); } g; }));
    dma_wr(0xab, true);
    ck("the next /DACK cycle releases ACK", wait_for(L_ACK, false));
    ck("/EOP during /IOW: END OF DMA", rd(5) & 0x80);
    wr(2, 0x00); wr(1, 0x00);
    // initiator receive: /DACK /IOR reads the IDR
    ext = L_BSY | L_IO; run(4);
    wr(3, 0x01); wr(2, 0x02); wr(7, 0x00);
    ext = L_BSY | L_IO | (0x5c << 10) | L_DBP | L_REQ;   // 0x5c: four ones
    ck("ACK on REQ", wait_for(L_ACK, true));
    ext = L_BSY | L_IO; run(6);
    // normal mode: the byte is over when /DACK rises (p. 13)
    top->dack_n = 0; run(2); top->ior_n = 0; run(6);
    top->eval();
    ck("/DACK /IOR drives D7..D0", top->d_oe);
    ckv("with the Input Data Register", top->d_out, 0x5c);
    top->ior_n = 1; run(10);
    ck("D7..D0 released at the end of /IOR", !top->d_oe);
    ck("ACK held while /DACK is still low", lines() & L_ACK);
    top->dack_n = 1;
    ck("ACK released after /DACK (T8)", wait_for(L_ACK, false));
    ck("no END OF DMA without /EOP", !(rd(5) & 0x80));
    // /EOP outside a /DACK cycle: the interrupt but not END OF DMA (p. 25)
    wr(2, 0x0a);                                  // DMA MODE, ENABLE EOP INTERRUPT
    top->eop_n = 0; run(6); top->eop_n = 1; run(4);
    ck("/EOP alone interrupts", top->irq);
    ck("but does not set END OF DMA", !(rd(5) & 0x80));
    rd(7);
    // a short /EOP pulse inside /IOR counts even if gone by its end
    ext = L_BSY | L_IO | (0x11 << 10) | L_REQ;    // 0x11: two ones, DBP false is even; parity not checked
    wait_for(L_ACK, true);
    ext = L_BSY | L_IO; run(4);
    top->dack_n = 0; run(2); top->ior_n = 0; run(2);
    top->eop_n = 0; run(3); top->eop_n = 1; run(3);
    top->ior_n = 1; run(1); top->dack_n = 1; run(4);
    ck("/EOP for part of /IOR: END OF DMA", rd(5) & 0x80);
    ck("and the EOP interrupt", top->irq);
    rd(7); wr(2, 0x00); ext = 0; run(4);

    printf("/RESET (p. 23)\n");
    wr(0, 0x55); wr(1, 0x01); wr(2, 0x20);
    top->reset_n = 0; run(4); top->reset_n = 1; run(4);
    ckv("Mode cleared", rd(2), 0x00);
    ckv("ICR cleared", rd(1), 0x00);
    ckv("nothing on the bus", chip(), 0);

    top->final();
    delete top;
    printf("tb_ncr5380_bus: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
