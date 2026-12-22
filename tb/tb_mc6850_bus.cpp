// tb_mc6850_bus.cpp - the MC6850 behind its pins: the E-clocked bus and
// TX CLK / RX CLK as levels.
//
//     make check-mc6850_bus
//
// From the data sheet (1983 Motorola data book, pages 3-494..3-502):
// select, RS and R/W set up before E rises, data valid while E is high,
// the access completes on E's falling edge (Figure 7 p.3-497; TDR "written
// during the negative transition of the enable", p.3-500); D7..D0 driven
// only on a selected read ("three-state ... except when the MPU performs
// an ACIA read", p.3-499); selected only with CS0 and CS1 high and /CS2
// low (p.3-499); the transmitter changes Tx Data on TX CLK's falling edge
// and the receiver samples on RX CLK's rising edge (p.3-499). Here E is
// eight core clocks long (four low, four high).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vmc6850_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <vector>

static Vmc6850_bus *top;
static int fails, checks;
static bool drove_while_low, drove_unselected;

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, unsigned got, unsigned want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %x want %x\n", w, got, want); fails++; }
}

// Serial clocks: both pins toggle every `half` core clocks when running.
// TX Data can be looped back to RX Data.
static int sc_half = 0, sc_phase = 0;
static bool loopback = false;
static bool rx_runs = true;      // false: RX CLK held high while TX CLK runs
static int rx_level = 1;
// Glitchy RxD: bit idx of rx_bits is on the line only from two clocks
// before an RX CLK rising edge to one after; the complement otherwise.
static std::vector<int> rx_bits;
static size_t rx_idx;
static int since_rise = 100;
struct Samp { uint8_t txc, txd; };
static std::vector<Samp> tl;

static void clk() {
    bool rose = false;
    if (sc_half) {
        if (++sc_phase >= sc_half) {
            sc_phase = 0;
            top->tx_clk = !top->tx_clk;
            if (rx_runs) {
                top->rx_clk = top->tx_clk;
                rose = top->rx_clk;
            }
        }
    }
    since_rise = rose ? 0 : since_rise + 1;
    if (!rx_bits.empty()) {
        if (since_rise == 2 && rx_idx < rx_bits.size()) rx_idx++;
        int b = rx_idx < rx_bits.size() ? rx_bits[rx_idx] : 1;
        bool near = since_rise <= 1 || since_rise >= 2 * sc_half - 2;
        rx_level = near ? b : !b;
    }
    top->rxd = loopback ? top->txd : rx_level;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    tl.push_back({top->tx_clk, top->txd});
}

static void idle(int n) { for (int i = 0; i < n; i++) clk(); }

// One bus cycle. Returns D7..0 at the end of E high (0xee if undriven).
static uint8_t cycle(bool cs0, bool cs1, bool cs2_n, bool rw, int rs, uint8_t d) {
    top->cs0 = cs0; top->cs1 = cs1; top->cs2_n = cs2_n;
    top->rw = rw; top->rs = rs; top->d_in = d;
    top->e = 0;
    for (int i = 0; i < 4; i++) {
        clk();
        if (top->d_oe) drove_while_low = true;
    }
    top->e = 1;
    uint8_t v = 0;
    for (int i = 0; i < 4; i++) {
        clk();
        if (top->d_oe && !(cs0 && cs1 && !cs2_n && rw)) drove_unselected = true;
        v = top->d_oe ? top->d_out : 0xee;
    }
    top->e = 0;          // E falls on the next core clock, whatever follows
    return v;
}
static void wr(int rs, uint8_t d) { cycle(1, 1, 0, 0, rs, d); }
static uint8_t rd(int rs) { return cycle(1, 1, 0, 1, rs, 0); }

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vmc6850_bus;
    top->cts_n = 0; top->dcd_n = 0; top->tx_clk = 1; top->rx_clk = 1;
    top->por = 1;
    idle(8);
    top->por = 0;
    idle(8);
    drove_while_low = drove_unselected = false;

    // master reset, then 8N1 /1, RTS low (p.3-501)
    wr(0, 0x03);
    wr(0, 0x14);
    ckv("status after master reset and release: TDRE", rd(0) & 0x7f, 0x02);

    // selection: a master reset with one select wrong does nothing
    cycle(0, 1, 0, 0, 0, 0x03);
    ckv("CS0 low deselects (master reset ignored)", rd(0) & 0x02, 0x02);
    cycle(1, 0, 0, 0, 0, 0x03);
    ckv("CS1 low deselects", rd(0) & 0x02, 0x02);
    cycle(1, 1, 1, 0, 0, 0x03);
    ckv("/CS2 high deselects", rd(0) & 0x02, 0x02);
    ckv("an unselected read leaves D undriven", cycle(1, 1, 1, 1, 0, 0), 0xee);
    ckv("D never driven while E is low", drove_while_low, 0);
    ckv("D never driven on an unselected cycle or a write", drove_unselected, 0);

    // the access completes on E's falling edge: RTS high (CR6..5 = 10)
    top->cs0 = 1; top->cs1 = 1; top->cs2_n = 0; top->rw = 0; top->rs = 0;
    top->d_in = 0x54;
    top->e = 0; idle(4);
    top->e = 1; idle(12);
    ck("control write: nothing changes while E is high", top->rts_n == 0);
    top->e = 0; idle(4);
    ck("... it takes effect when E falls", top->rts_n == 1);
    top->cs0 = 0;
    // D released as E falls (tDHR): never driven with the raw E low
    wr(0, 0x14);

    // transmitter on TX CLK's falling edge, divide by 1; RX CLK stopped
    sc_half = 6;
    rx_runs = false;
    idle(40);
    tl.clear();
    wr(1, 0x5a);
    idle(12 * 12 * 2);
    // every change of Tx Data follows a falling edge of TX CLK by a few
    // core clocks (the synchroniser), never a rising one
    int changes = 0, after_fall = 0;
    for (size_t i = 1; i < tl.size(); i++) {
        if (tl[i].txd != tl[i - 1].txd) {
            changes++;
            // the most recent TX CLK edge before the change
            size_t j = i;
            while (j > 0 && tl[j].txc == tl[j - 1].txc) j--;
            if (j > 0 && tl[j - 1].txc == 1 && tl[j].txc == 0 && i - j <= 4) after_fall++;
        }
    }
    ck("Tx Data changed while sending 0x5a", changes >= 6);
    ckv("every change follows a TX CLK falling edge within 4 clocks", after_fall, changes);

    // receiver on RX CLK's rising edge: loop Tx Data back. The data
    // changes on the falling edge, so a receiver sampling the rising edge
    // sees each bit in the middle of its period.
    loopback = true;
    rx_runs = true;
    idle(200);
    rd(1);
    wr(1, 0xa7);
    idle(12 * 12 * 2);
    ckv("/1 loopback: RDRF", rd(0) & 0x31, 0x01);
    ckv("/1 loopback: the byte", rd(1), 0xa7);
    // divide by 16 over the same wire
    wr(0, 0x03);
    wr(0, 0x15);
    idle(100);
    wr(1, 0x3c);
    idle(12 * 16 * 12 * 2);
    ckv("/16 loopback: the byte", rd(1), 0x3c);

    // a receiver sampling on the FALLING edge would read the next bit:
    // drive RxD to change a quarter period after each rising edge
    loopback = false;
    wr(0, 0x03);
    wr(0, 0x14);
    rd(1);
    {
        const uint8_t v = 0x96;
        rx_bits = {1, 1, 0};
        for (int k = 0; k < 8; k++) rx_bits.push_back((v >> k) & 1);
        rx_bits.push_back(1);
        rx_bits.push_back(1);
        rx_idx = 0;
        idle(2 * sc_half * 16);
        rx_bits.clear();
        rx_level = 1;
        ckv("RxD valid only around RX CLK's rising edge: read right", rd(1), v);
    }

    // /IRQ: transmit interrupt (CR6..5 = 01) with TDR empty
    wr(0, 0x34);
    idle(4);
    ck("/IRQ pulled low with TIE and TDR empty", top->irq_pull == 1);
    top->cts_n = 1;
    idle(4);
    ckv("/CTS pin high: status CTS, TDRE inhibited", rd(0) & 0x8a, 0x08);
    ck("... and /IRQ released", top->irq_pull == 0);
    top->cts_n = 0;
    // /DCD is seen through RX CLK
    top->dcd_n = 1;
    idle(40);
    ck("/DCD pin high: status DCD", rd(0) & 0x04);
    top->dcd_n = 0;

    // the power-on input puts the part back in its held reset
    top->por = 1; idle(8); top->por = 0; idle(8);
    ck("power-on: /RTS high", top->rts_n == 1);
    ck("power-on: /IRQ released", top->irq_pull == 0);
    wr(0, 0x14);
    ckv("power-on: a control word alone does not release it", rd(0) & 0x02, 0);

    printf("tb_mc6850_bus: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
