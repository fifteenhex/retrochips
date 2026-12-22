// tb_i8042.cpp - the 8042 keyboard controller core, checked against the
// documents, with a PS/2 keyboard and mouse on its clock and data lines.
//
//     make check-i8042
//
// Every expectation is derived from a document and the place is cited
// beside it:
//   PS2  IBM PS/2 Hardware Interface Technical Reference, Common
//        Interfaces, Keyboard/Auxiliary Device Controller section (page
//        numbers are the section's own)
//   AT   IBM PC AT Technical Reference (1986), System Board section
//   UPI  Intel UPI-41A User's Manual (1980)
// None was obtained by running the core and copying what it did. A few
// checks pin down a choice the documents leave open; those say
// "MODEL CHOICE" and the choice is listed in doc/i8042.md as unverified.
//
// The devices are C++ models on the lines, open collector: a line is
// high unless the controller or the device pulls it low (PS2 p. 18,
// "open-collector drivers pulled to 5 V"). They clock at a half period
// of HALF ticks, 30 us at the core's 1.25 us tick (PS2 p. 16-17: 30 to
// 50 us).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi8042.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <deque>
#include <vector>

static Vi8042 *top;
static int fails, checks;
static long ticks;

static const int DIV = 2;     // core clocks per tick
static const int HALF = 24;   // device clock half period, ticks

// Time limits at 1.25 us a tick (the core's defaults).
static const int T_RX = 1600;     // 2 ms   receive (AT p. 1-43)
static const int T_TXS = 12000;   // 15 ms  start clocking (AT p. 1-48)
static const int T_RESP = 20000;  // 25 ms  response (AT p. 1-48)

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

static int parity_odd(uint8_t b) {  // the bit that makes the count odd
    int n = 0;
    for (int i = 0; i < 8; i++) n += (b >> i) & 1;
    return !(n & 1);
}

// ---- a PS/2 device -----------------------------------------------------

struct Dev {
    const char *name;
    bool clk_pull = false, dat_pull = false;
    bool lclk = true, ldat = true;      // the lines as resolved
    int clk_high = 0;                   // ticks the clock line has been high
    std::deque<uint8_t> txq;            // bytes to send to the controller
    std::vector<uint8_t> got;           // bytes the controller sent
    std::vector<int> got_perr;          // and whether their parity was wrong
    std::deque<std::vector<uint8_t>> answers;  // sent back after each byte got
    bool ack = true;                    // line-control bit after a byte
    bool dead = false;                  // never clocks
    bool bad_parity = false;            // next byte sent with even parity
    bool bad_stop = false;              // next byte sent with a 0 stop bit
    int stall_at = -1;                  // stop clocking before this bit
    int aborts = 0;                     // frames abandoned for an inhibit
    int quiet = 0;                      // ticks to stay silent after a stall
    bool glitch = false;                // one clock pulse with data high first
    enum { IDLE, SEND, RECV, GLITCH } st = IDLE;
    int t = 0, bit = 0;
    uint16_t frame = 0;
    uint8_t rbyte = 0;
    int rpar = 0;

    void step() {
        clk_high = lclk ? clk_high + 1 : 0;
        if (dead) return;
        switch (st) {
        case IDLE:
            if (quiet > 0) { quiet--; break; }
            if (lclk && !ldat && clk_high >= 2) {         // request to send
                st = RECV; t = 0; bit = 0; rbyte = 0;
            } else if (lclk && ldat && clk_high >= HALF && glitch) {
                glitch = false; st = GLITCH; t = 0;
            } else if (lclk && ldat && clk_high >= HALF && !txq.empty()) {
                uint8_t b = txq.front();
                int p = parity_odd(b) ^ (bad_parity ? 1 : 0);
                bad_parity = false;
                frame = (uint16_t)(0 | (b << 1) | (p << 9) | ((bad_stop ? 0 : 1) << 10));
                bad_stop = false;
                st = SEND; t = 0; bit = 0;
            }
            break;
        case SEND:
            if (t == 0) {
                if (bit == stall_at) {        // a device that stops mid-frame
                    stall_at = -1; txq.pop_front(); quiet = 3000;
                    dat_pull = false; st = IDLE; break;
                }
                dat_pull = !((frame >> bit) & 1);
            }
            if (t == HALF / 2) {
                if (!lclk && bit < 10) {      // held off: give up the frame
                    aborts++; dat_pull = false; st = IDLE; break;
                }
                clk_pull = true;
            }
            if (t == HALF / 2 + HALF) clk_pull = false;
            if (++t == 2 * HALF) {
                t = 0;
                if (++bit == 11) {
                    txq.pop_front();
                    dat_pull = false; st = IDLE;
                }
            }
            break;
        case GLITCH:                          // a clock pulse, no start bit
            clk_pull = t < HALF;
            if (++t == 2 * HALF) { clk_pull = false; st = IDLE; }
            break;
        case RECV:
            // eleven clocks; data read at each rising edge (PS2 p. 16)
            if (t == 0) clk_pull = true;
            if (t == HALF) {
                clk_pull = false;
                if (bit < 8) rbyte |= (ldat ? 1 : 0) << bit;
                else if (bit == 8) rpar = ldat;
                if (bit == 10) {
                    dat_pull = false;
                    got.push_back(rbyte);
                    got_perr.push_back(parity_odd(rbyte) != rpar);
                    if (!answers.empty()) {
                        for (uint8_t a : answers.front()) txq.push_back(a);
                        answers.pop_front();
                    }
                    st = IDLE; break;
                }
            }
            if (t == HALF + HALF / 2 && bit == 9 && ack) dat_pull = true;
            if (++t == 2 * HALF) { t = 0; bit++; }
            break;
        }
    }
};

static Dev kbd{"kbd"}, aux{"aux"};
// Lines forced by "the board" for the interface tests: -1 free, 0 or 1.
static int force_kclk = -1, force_kdat = -1, force_aclk = -1, force_adat = -1;
static uint8_t straps = 0xfc;   // input port bits 7..2

static int resolve(bool a, bool b, int force) {
    if (force >= 0) return force;
    return !(a || b);
}
static void lines() {
    kbd.lclk = resolve(top->kbd_clk_pull, kbd.clk_pull, force_kclk);
    kbd.ldat = resolve(top->kbd_dat_pull, kbd.dat_pull, force_kdat);
    aux.lclk = resolve(top->aux_clk_pull, aux.clk_pull, force_aclk);
    aux.ldat = resolve(top->aux_dat_pull, aux.dat_pull, force_adat);
    top->kbd_clk_in = kbd.lclk; top->kbd_dat_in = kbd.ldat;
    top->aux_clk_in = aux.lclk; top->aux_dat_in = aux.ldat;
    top->p1_in = straps >> 2;
}
static void clock1(bool t) {
    top->tick = t;
    lines();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->tick = 0;
    top->cs = 0; top->rd = 0; top->wr = 0;
    lines();
    top->eval();
}
// Request to send, PS2 p. 15 steps 5-7: the controller holds 'clock'
// low and THEN puts the start bit on 'data'. Counted per link.
static int rts_k, rts_a, prev_kdp, prev_adp;
static void tick(int n = 1) {
    for (int i = 0; i < n; i++) {
        if (top->kbd_dat_pull && !prev_kdp && top->kbd_clk_pull) rts_k++;
        if (top->aux_dat_pull && !prev_adp && top->aux_clk_pull) rts_a++;
        prev_kdp = top->kbd_dat_pull; prev_adp = top->aux_dat_pull;
        lines();
        kbd.step(); aux.step();
        clock1(true);
        for (int j = 1; j < DIV; j++) clock1(false);
        ticks++;
    }
}

// ---- host accesses (UPI p. 2-15, table 2-4) ------------------------------

static uint8_t peek(int a0) {
    top->cs = 0; top->rd = 0; top->a0 = a0; top->eval();
    return top->dout;
}
static uint8_t rd(int a0) {
    top->cs = 1; top->rd = 1; top->wr = 0; top->a0 = a0; top->eval();
    uint8_t v = top->dout;
    clock1(false);
    return v;
}
static void wr(int a0, uint8_t v) {
    top->cs = 1; top->rd = 0; top->wr = 1; top->a0 = a0; top->din = v;
    clock1(false);
}
static uint8_t status() { return peek(1); }
enum { OBF = 1, IBF = 2, SYS = 4, CMD = 8, INH = 16, AUXB = 32, TO = 64, PERR = 128 };

// "Address 60 and 64 should be written only when IBF is 0" (PS2 p. 14)
static void wait_ibf() { for (int i = 0; i < 100 && (status() & IBF); i++) tick(); }
static void cmd(uint8_t c) { wait_ibf(); wr(1, c); }
static void dat(uint8_t d) { wait_ibf(); wr(0, d); }
// ticks until OBF, or -1 after `lim`
static int wait_obf(int lim) {
    for (int i = 0; i <= lim; i++) {
        if (status() & OBF) return i;
        tick();
    }
    return -1;
}
static int rdo(int lim = 3000) {   // the next output byte, or -1
    if (wait_obf(lim) < 0) return -1;
    return rd(0);
}
static void flush() {
    for (int i = 0; i < 50; i++) { tick(); if (status() & OBF) { rd(0); i = 0; } }
}

// The controller and both devices from power-on.
static void reset() {
    kbd = Dev{"kbd"}; aux = Dev{"aux"};
    force_kclk = force_kdat = force_aclk = force_adat = -1;
    straps = 0xfc;
    top->rst = 1;
    tick(4);
    top->rst = 0;
    tick(4);
}

// ---------------------------------------------------------------------------

static void test_reset() {
    printf("reset and the host interface\n");
    reset();
    uint8_t s = status();
    ckv("system flag 0 after power-on (AT p. 1-50, bit 2)", s & SYS, 0);
    ckv("output buffer empty after reset (UPI p. 2-14: RESET clears the flags)", s & OBF, 0);
    ckv("input buffer empty after reset (UPI p. 2-14)", s & IBF, 0);
    ck("A20 enabled at power-on (PS2 p. 9, bit 1)", top->a20);
    ck("processor not held reset (PS2 p. 9, bit 0)", top->rc_n);
    ck("no interrupt with nothing in the buffer", !top->irq1 && !top->irq12);

    // A write sets IBF and copies A0 into F1 at once, in hardware (UPI
    // p. 2-15, "Command Write"); the firmware clears IBF when it reads.
    wr(1, 0x20);
    s = status();
    ckv("write to 64 sets IBF at once (UPI p. 2-15)", s & IBF, IBF);
    ckv("write to 64 sets command/data (PS2 p. 7, bit 3)", s & CMD, CMD);
    tick(3);
    ckv("the controller takes the byte: IBF clears (PS2 p. 7, bit 1)", status() & IBF, 0);
    ckv("a command produces output: OBF (PS2 p. 7, bit 0)", status() & OBF, OBF);
    ckv("20: the command byte, zero here", rd(0), 0x00);
    ckv("reading 60 clears OBF (PS2 p. 7)", status() & OBF, 0);
    // Reading the STATUS register leaves OBF alone: only a read of the
    // data register clears it (UPI p. 2-14, OBF; table 2-4)
    wr(1, 0x20);
    wait_obf(10);
    rd(1); rd(1);
    ckv("reading 64 leaves OBF set (UPI p. 2-14)", status() & OBF, OBF);
    ckv("and the byte is still there", rd(0), 0x00);
    // A write always latches, IBF or not (UPI p. 2-15, 'Data Write'):
    // a second command before the first was taken replaces it.
    wr(1, 0x20); wr(1, 0xaa);
    ckv("a write over a full input buffer replaces the byte (UPI p. 2-15)", rdo(), 0x55);
    ck("  and only that one runs", wait_obf(20) < 0);
    wr(0, 0x55);
    ckv("write to 60 clears command/data (AT p. 1-50, bit 3)", status() & CMD, 0);
    flush();
}

static void test_command_byte() {
    printf("command byte (20/60) and controller RAM\n");
    reset();
    static const uint8_t vals[] = {0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x5a};
    for (uint8_t v : vals) {
        cmd(0x60); dat(v);
        cmd(0x20);
        char b[80];
        snprintf(b, sizeof b, "command byte %02x reads back (PS2 p. 10)", v);
        ckv(b, rdo(), v);
    }
    cmd(0x60); dat(0x04);
    tick(3);
    ckv("bit 2 of the command byte is the system flag (PS2 p. 11)", status() & SYS, SYS);
    cmd(0x60); dat(0x00);
    tick(3);
    ckv("and clears it", status() & SYS, 0);

    // 20-3F read and 60-7F write RAM address = command bits 5..0
    // (PS2 pp. 10-11). Distinct values at distinct addresses.
    cmd(0x60 + 0x05); dat(0xa5);
    cmd(0x60 + 0x1f); dat(0x3c);
    cmd(0x60 + 0x13); dat(0x77);
    cmd(0x20 + 0x05); ckv("RAM 05 reads back (PS2 p. 10)", rdo(), 0xa5);
    cmd(0x20 + 0x1f); ckv("RAM 1F reads back", rdo(), 0x3c);
    cmd(0x20 + 0x13); ckv("RAM 13 reads back", rdo(), 0x77);
    cmd(0x20); ckv("and the command byte (address 0) is untouched", rdo(), 0x00);
    cmd(0x60 + 0x13); dat(0x00);
}

static void test_selftest_and_flags() {
    printf("self test, interrupts, enable/disable\n");
    reset();
    cmd(0xaa);
    ckv("AA: self test passed is 55 (AT p. 1-52)", rdo(), 0x55);
    ckv("AA: system flag set after a successful self test (AT p. 1-50)", status() & SYS, SYS);
    cmd(0x20);
    ckv("AA: and it is the command byte's bit 2 (PS2 p. 11)", rdo() & 0x04, 0x04);

    // IRQ1 with bit 0; IRQ12 with bit 1 (PS2 p. 11)
    cmd(0x60); dat(0x01);
    cmd(0xaa);
    wait_obf(100);
    ck("bit 0: controller output raises IRQ1 (PS2 p. 11)", top->irq1);
    ck("IRQ12 stays low for controller output", !top->irq12);
    rd(0);
    ck("reading 60 drops IRQ1 (PS2 p. 9, bit 4)", !top->irq1);
    cmd(0x60); dat(0x02);
    cmd(0xaa);
    wait_obf(100);
    ck("bit 1 alone: no IRQ1 for keyboard/command output", !top->irq1 && !top->irq12);
    rd(0);
    cmd(0x60); dat(0x00);
    cmd(0xaa);
    wait_obf(100);
    ck("bits 0, 1 clear: no interrupt at all", !top->irq1 && !top->irq12);
    rd(0);

    // AD/AE: command byte bit 4, and the keyboard clock held low
    // (AT p. 1-53, PS2 p. 12)
    cmd(0x60); dat(0x00);
    cmd(0xad); tick(4);
    cmd(0x20); ckv("AD sets command byte bit 4 (AT p. 1-53)", rdo(), 0x10);
    tick(2);
    ck("AD: the keyboard 'clock' line is driven low (PS2 p. 12)", top->kbd_clk_pull);
    ck("AD: the auxiliary clock is not", !top->aux_clk_pull);
    cmd(0xae); tick(4);
    cmd(0x20); ckv("AE clears bit 4 (AT p. 1-53)", rdo(), 0x00);
    tick(2);
    ck("AE: the keyboard clock is released", !top->kbd_clk_pull);
    cmd(0xa7); tick(4);
    cmd(0x20); ckv("A7 sets command byte bit 5 (PS2 p. 12)", rdo(), 0x20);
    tick(2);
    ck("A7: the auxiliary clock line is driven low (PS2 p. 12)", top->aux_clk_pull);
    ck("A7: the keyboard clock is not", !top->kbd_clk_pull);
    cmd(0xa8); tick(4);
    cmd(0x20); ckv("A8 clears bit 5 (PS2 p. 12)", rdo(), 0x00);
    tick(2);
    ck("A8: the auxiliary clock is released", !top->aux_clk_pull);
}

static void test_ports() {
    printf("input and output ports\n");
    reset();
    // Output port (PS2 p. 9): 7 kbd data, 6 kbd clock, 5 IRQ12, 4 IRQ1,
    // 3 aux clock, 2 aux data, 1 A20 (1 at power-on), 0 reset (1 = run).
    // Idle: every line released, no interrupt: 1100 1111.
    cmd(0xd0);
    ckv("D0 with every line released, A20 on (PS2 p. 9)", rdo(), 0xcf);
    cmd(0xad);
    cmd(0xd0);
    ckv("D0 after AD: bit 6 shows the keyboard clock held low", rdo(), 0x8f);
    cmd(0xae);
    cmd(0xa7);
    cmd(0xd0);
    ckv("D0 after A7: bit 3 shows the aux clock held low", rdo(), 0xc7);
    cmd(0xa8);

    cmd(0xd1); dat(0xfd); tick(3);
    ck("D1 bit 1 = 0: A20 gated off (PS2 p. 9)", !top->a20);
    ck("D1 bit 0 = 1: processor runs", top->rc_n);
    cmd(0xd0);
    ckv("D0 reads A20 back as 0", rdo() & 0x03, 0x01);
    cmd(0xd1); dat(0xfe); tick(3);
    ck("D1 bit 0 = 0: processor held reset (PS2 p. 9)", !top->rc_n);
    ck("D1 bit 1 = 1: A20 on", top->a20);
    cmd(0xd1); dat(0xff); tick(3);
    ck("D1 FF: processor released", top->rc_n);

    // FE: pulse bit 0 low for about 6 us (AT p. 1-54) = 5 ticks of 1.25 us
    cmd(0xfe);
    int low = 0, a20low = 0;
    for (int i = 0; i < 40; i++) { tick(); low += !top->rc_n; a20low += !top->a20; }
    ck("FE pulses reset low for about 6 us (4..6 ticks) (AT p. 1-54)", low >= 4 && low <= 6);
    ck("FE leaves A20 alone (bit 1 of FE is 1)", a20low == 0);
    ck("and reset returns high", top->rc_n);
    cmd(0xfd);
    low = 0; a20low = 0;
    for (int i = 0; i < 40; i++) { tick(); low += !top->rc_n; a20low += !top->a20; }
    ck("FD pulses A20 (bit 1 = 0) and not reset", a20low >= 4 && a20low <= 6 && low == 0);
    cmd(0xff);
    low = 0; a20low = 0;
    for (int i = 0; i < 40; i++) { tick(); low += !top->rc_n; a20low += !top->a20; }
    ck("FF pulses nothing (every bit 1)", low == 0 && a20low == 0);

    // Input port (PS2 p. 8; AT p. 1-55 for bits 7..2): bit 0 is the
    // keyboard data line, bit 1 the auxiliary data line.
    // the devices are quiet while the board forces a line
    kbd.dead = aux.dead = true;
    straps = 0xa4;
    tick(4);
    cmd(0xc0);
    ckv("C0: straps in 7..2, both data lines high in 1..0", rdo(), 0xa7);
    force_kdat = 0;
    tick(4);
    cmd(0xc0);
    ckv("C0: bit 0 follows the keyboard data line", rdo(), 0xa6);
    force_kdat = -1; force_adat = 0;
    tick(4);
    cmd(0xc0);
    ckv("C0: bit 1 follows the auxiliary data line", rdo(), 0xa5);
    force_adat = -1;
    kbd.dead = aux.dead = false;
    // C2: input port 7..4 into status 7..4; C3: 3..0 into 7..4 (PS2 p. 12)
    straps = 0x50;
    tick(4);
    cmd(0xc2); tick(4);
    ckv("C2: status 7..4 = input port 7..4 (PS2 p. 12)", status() & 0xf0, 0x50);
    straps = 0x8c;
    tick(4);
    cmd(0xc3); tick(4);
    ckv("C3: status 7..4 = input port 3..0 (PS2 p. 12)", status() & 0xf0, 0xf0);
    straps = 0xfc;
    // E0: on the Type 1 controller the test-input bits read 0 (PS2 p. 13)
    cmd(0xe0);
    ckv("E0 returns 0 on a Type 1 controller (PS2 p. 13)", rdo(), 0x00);
    // D2/D3: a byte into the output buffer as if from the keyboard or
    // the auxiliary device (PS2 p. 13)
    cmd(0x60); dat(0x03);
    cmd(0xd2); dat(0x9c);
    wait_obf(50);
    ckv("D2: keyboard data, bit 5 clear (PS2 p. 7)", status() & AUXB, 0);
    ck("D2: IRQ1 (PS2 p. 13)", top->irq1 && !top->irq12);
    ckv("D2: the byte written", rd(0), 0x9c);
    cmd(0xd3); dat(0x42);
    wait_obf(50);
    ckv("D3: aux data, bit 5 set (PS2 p. 7)", status() & AUXB, AUXB);
    ck("D3: IRQ12 (PS2 p. 13)", top->irq12 && !top->irq1);
    ckv("D3: the byte written", rd(0), 0x42);
    ck("reading drops IRQ12 (PS2 p. 9, bit 5)", !top->irq12);
    // D0 with aux data waiting: output port bit 5 shows IRQ12, and both
    // clocks are held low while the buffer is full (AT p. 1-43; PS2 p. 16,
    // T5). The answer waits for the aux byte to be read.
    cmd(0xd3); dat(0x42);
    wait_obf(50);
    cmd(0xd0);
    tick(5);
    ckv("aux byte first", rd(0), 0x42);
    ckv("D0 with aux data pending: 1010 0111 (PS2 p. 9)", rdo(), 0xa7);
}

static void test_receive() {
    printf("receiving from the keyboard and the mouse\n");
    reset();
    flush();
    kbd.txq.push_back(0x1c);
    ckv("keyboard byte, translate off: as sent", rdo(), 0x1c);
    ck("no parity error, no time-out (PS2 p. 6)", !(status() & (PERR | TO)));
    // A byte is not lost while the buffer is full: the controller holds
    // the link off until the system reads (AT p. 1-43).
    kbd.txq.push_back(0x22); kbd.txq.push_back(0x33);
    wait_obf(3000);
    tick(1500);
    ck("buffer full: the keyboard clock is held low (AT p. 1-43)", !kbd.lclk);
    ckv("  and the second byte stays in the keyboard", kbd.txq.size(), 1);
    ckv("first byte", rd(0), 0x22);
    ckv("second byte after the first was read", rdo(), 0x33);

    // Bit order and parity: bytes with one bit set each.
    for (int b = 0; b < 8; b++) {
        kbd.txq.push_back((uint8_t)(1 << b));
        char w[80]; snprintf(w, sizeof w, "data bit %d, least significant first (PS2 p. 15)", b);
        ckv(w, rdo(), 1u << b);
    }
    kbd.txq.push_back(0x00);
    ckv("00: odd parity bit 1 accepted", rdo(), 0x00);
    kbd.glitch = true;
    kbd.txq.push_back(0x3b);
    ckv("a clock pulse with data high is not a start bit (PS2 p. 15)", rdo(), 0x3b);
    ck("  without a parity error", !(status() & PERR));

    // Parity error: FF and bit 7 (PS2 p. 6)
    kbd.bad_parity = true;
    kbd.txq.push_back(0x15);
    ckv("even parity: FF in the buffer (PS2 p. 6)", rdo(), 0xff);
    ckv("  status bit 7 set (PS2 p. 6)", status() & (PERR | TO), PERR);
    kbd.txq.push_back(0x16);
    ckv("the next good byte", rdo(), 0x16);
    kbd.bad_stop = true;
    kbd.txq.push_back(0x17);
    ckv("MODEL CHOICE: a 0 stop bit is an error like parity: FF", rdo(), 0xff);
    kbd.txq.push_back(0x18);
    ckv("the next good byte", rdo(), 0x18);
    ckv("  clears bit 7: it describes the last byte (PS2 p. 6)", status() & PERR, 0);

    // Receive time-out: a frame started and not finished in 2 ms gives
    // FF and bit 6 (AT p. 1-43, PS2 p. 6).
    kbd.stall_at = 5;
    kbd.txq.push_back(0x99);
    kbd.txq.push_back(0x2a);
    int n = wait_obf(4000);
    // the frame stops after 5 bits; its start was ~ (HALF + HALF/2) ticks in
    ck("receive time-out after about 2 ms (AT p. 1-43)", n > T_RX && n < T_RX + 400);
    ckv("  FF in the buffer (PS2 p. 6)", rd(0), 0xff);
    ckv("  status bit 6 (PS2 p. 6)", status() & (TO | PERR), TO);
    ckv("the next byte arrives normally", rdo(), 0x2a);

    // The mouse: three bytes of a movement packet, bit 5 set with each
    cmd(0x60); dat(0x03);
    aux.txq.push_back(0x08); aux.txq.push_back(0x01); aux.txq.push_back(0xff);
    static const uint8_t pk[] = {0x08, 0x01, 0xff};
    for (int i = 0; i < 3; i++) {
        wait_obf(3000);
        ckv("aux data: status bit 5 (PS2 p. 7)", status() & AUXB, AUXB);
        ck("aux data: IRQ12, not IRQ1 (PS2 p. 11)", top->irq12 && !top->irq1);
        char w[64]; snprintf(w, sizeof w, "mouse packet byte %d", i);
        ckv(w, rd(0), pk[i]);
    }
    kbd.txq.push_back(0x44);
    wait_obf(3000);
    ckv("keyboard data after it: bit 5 clear (PS2 p. 7)", status() & AUXB, 0);
    ck("  and IRQ1", top->irq1 && !top->irq12);
    rd(0);
    aux.bad_parity = true;
    aux.txq.push_back(0x10);
    ckv("aux parity error: FF (PS2 p. 6)", rdo(), 0xff);
    ckv("  bits 7 and 5", status() & (PERR | TO | AUXB), PERR | AUXB);

    // A7: the mouse cannot send until A8 (PS2 p. 12)
    cmd(0xa7);
    tick(10);
    aux.txq.push_back(0x5d);
    ck("A7: nothing from the mouse", wait_obf(2000) < 0);
    cmd(0xa8);
    ckv("A8: now it arrives", rdo(), 0x5d);
    // AD: nor the keyboard until AE
    cmd(0xad);
    tick(10);
    kbd.txq.push_back(0x6e);
    ck("AD: nothing from the keyboard", wait_obf(2000) < 0);
    cmd(0xae);
    ckv("AE: now it arrives", rdo(), 0x6e);
    cmd(0x60); dat(0x00);
}

// Keyboard (set 2) -> system (set 1): the PC AT Technical Reference's own
// tables, System Board pp. 1-46.1 to 1-46.3 (key by key) and 1-47
// (reserved codes). A different document from the PS/2 figure the RTL
// table was extracted from.
static const uint8_t at_pairs[][2] = {
    // p. 1-46.1
    {0x76,0x01},{0x16,0x02},{0x1e,0x03},{0x26,0x04},{0x25,0x05},{0x2e,0x06},
    {0x36,0x07},{0x3d,0x08},{0x3e,0x09},{0x46,0x0a},{0x45,0x0b},{0x4e,0x0c},
    {0x55,0x0d},{0x66,0x0e},{0x0d,0x0f},{0x15,0x10},{0x1d,0x11},{0x24,0x12},
    {0x2d,0x13},{0x2c,0x14},{0x35,0x15},{0x3c,0x16},{0x43,0x17},{0x44,0x18},
    {0x4d,0x19},{0x54,0x1a},{0x5b,0x1b},{0x5a,0x1c},{0x14,0x1d},{0x1c,0x1e},
    {0x1b,0x1f},{0x23,0x20},{0x2b,0x21},{0x34,0x22},{0x33,0x23},{0x3b,0x24},
    {0x42,0x25},{0x4b,0x26},{0x4c,0x27},{0x52,0x28},{0x0e,0x29},{0x12,0x2a},
    {0x5d,0x2b},{0x1a,0x2c},{0x22,0x2d},{0x21,0x2e},{0x2a,0x2f},
    // p. 1-46.2
    {0x32,0x30},{0x31,0x31},{0x3a,0x32},{0x41,0x33},{0x49,0x34},{0x4a,0x35},
    {0x59,0x36},{0x11,0x38},{0x29,0x39},{0x58,0x3a},{0x05,0x3b},{0x06,0x3c},
    {0x04,0x3d},{0x0c,0x3e},{0x03,0x3f},{0x0b,0x40},{0x02,0x41},{0x83,0x41},
    {0x0a,0x42},{0x01,0x43},{0x09,0x44},{0x77,0x45},{0x7e,0x46},{0x6c,0x47},
    {0x75,0x48},{0x7d,0x49},{0x7b,0x4a},{0x6b,0x4b},{0x73,0x4c},{0x74,0x4d},
    {0x79,0x4e},{0x69,0x4f},{0x72,0x50},{0x7a,0x51},{0x70,0x52},{0x71,0x53},
    {0x7f,0x54},{0x84,0x54},{0x00,0xff},
    // p. 1-47, reserved codes
    {0x60,0x55},{0x61,0x56},{0x78,0x57},{0x07,0x58},{0x0f,0x59},{0x17,0x5a},
    {0x1f,0x5b},{0x27,0x5c},{0x2f,0x5d},{0x37,0x5e},{0x3f,0x5f},{0x47,0x60},
    {0x4f,0x61},{0x56,0x62},{0x5e,0x63},{0x08,0x64},{0x10,0x65},{0x18,0x66},
    {0x20,0x67},{0x28,0x68},{0x30,0x69},{0x38,0x6a},{0x40,0x6b},{0x48,0x6c},
    {0x50,0x6d},{0x57,0x6e},{0x6f,0x6f},{0x13,0x70},{0x19,0x71},{0x39,0x72},
    {0x51,0x73},{0x53,0x74},{0x5c,0x75},{0x5f,0x76},{0x62,0x77},{0x63,0x78},
    {0x64,0x79},{0x65,0x7a},{0x67,0x7b},{0x68,0x7c},{0x6a,0x7d},{0x6d,0x7e},
    {0x6e,0x7f},
};

static void test_translate() {
    printf("scan-code translation (command byte bit 6)\n");
    reset();
    cmd(0x60); dat(0x40);
    int bad = 0, n = 0;
    for (auto &p : at_pairs) {
        kbd.txq.push_back(p[0]);
        int got = rdo();
        n++;
        if (got != p[1]) {
            printf("    %02x -> %02x, AT table says %02x\n", p[0], got & 0xff, p[1]);
            bad++;
        }
    }
    char w[96];
    snprintf(w, sizeof w, "%d codes translate as the AT tables say (AT pp. 1-46.1..1-47)", n);
    ckv(w, bad, 0);

    // The break prefix: F0 then a code is the code's translation with
    // bit 7 set, and F0 itself never reaches the buffer (PS2 p. 4: "F0 47
    // is translated E0", "F0 77 is translated to C5"; AT p. 1-46.2: F0 60
    // -> D5, F0 0F -> D9, F0 17 -> DA).
    static const uint8_t seq[] = {0xf0, 0x47, 0xf0, 0x77, 0xf0, 0x60, 0xf0, 0x0f, 0xf0, 0x17};
    static const uint8_t want[] = {0xe0, 0xc5, 0xd5, 0xd9, 0xda};
    for (uint8_t b : seq) kbd.txq.push_back(b);
    for (int i = 0; i < 5; i++) {
        snprintf(w, sizeof w, "break sequence %d -> %02x (PS2 p. 4, AT p. 1-46.2)", i, want[i]);
        ckv(w, rdo(), want[i]);
    }
    ck("  and nothing more (F0 is never output)", wait_obf(1500) < 0);
    // AT p. 1-46.3: the Pause key, 14 F0 47 77 F0 47 F0 77 F0 14 ->
    // 1D E0 45 E0 C5 9D
    static const uint8_t pause_in[] = {0x14, 0xf0, 0x47, 0x77, 0xf0, 0x47, 0xf0, 0x77, 0xf0, 0x14};
    static const uint8_t pause_out[] = {0x1d, 0xe0, 0x45, 0xe0, 0xc5, 0x9d};
    for (uint8_t b : pause_in) kbd.txq.push_back(b);
    bad = 0;
    for (uint8_t o : pause_out) if (rdo() != o) bad++;
    ckv("Pause: 1D E0 45 E0 C5 9D (AT p. 1-46.3)", bad, 0);
    // With bit 6 clear the codes pass untranslated (PS2 p. 10)
    cmd(0x60); dat(0x00);
    kbd.txq.push_back(0xf0); kbd.txq.push_back(0x1c);
    ckv("bit 6 clear: F0 passes (PS2 p. 10)", rdo(), 0xf0);
    ckv("bit 6 clear: 1C passes", rdo(), 0x1c);
    // Translation is the keyboard's alone: aux data is never translated
    cmd(0x60); dat(0x40);
    aux.txq.push_back(0x1c);
    ckv("aux data is not translated (PS2 p. 10: keyboard scan codes)", rdo(), 0x1c);
    // MODEL CHOICE: a code above 84 other than F0 passes unchanged
    kbd.txq.push_back(0xfa);
    ckv("MODEL CHOICE: FA (acknowledge) passes unchanged", rdo(), 0xfa);
    cmd(0x60); dat(0x00);
}

static void test_send() {
    printf("sending to the keyboard and the mouse\n");
    reset();
    flush();
    kbd.answers.push_back({0xfa});
    rts_k = rts_a = 0;
    dat(0xed);
    ckv("60 write goes to the keyboard; its answer comes back (AT p. 1-48)", rdo(5000), 0xfa);
    ckv("start bit placed while the clock is held low (PS2 p. 15)", rts_k, 1);
    ck("the keyboard got one byte", kbd.got.size() == 1);
    if (!kbd.got.empty()) ckv("  the byte written", kbd.got.back(), 0xed);
    ck("  with odd parity (PS2 p. 15)", !kbd.got_perr.empty() && !kbd.got_perr.back());
    ck("  no error bits", !(status() & (TO | PERR)));
    static const uint8_t bytes[] = {0x00, 0x01, 0x80, 0xff, 0x5a, 0xa5};
    for (uint8_t b : bytes) {
        kbd.answers.push_back({0xfa});
        dat(b);
        rdo(5000);
        char w[64]; snprintf(w, sizeof w, "keyboard receives %02x with odd parity", b);
        ck(w, !kbd.got.empty() && kbd.got.back() == b && !kbd.got_perr.back());
    }
    // the answer bytes go through translation like any keyboard byte;
    // with bit 6 clear an answer of several bytes arrives whole
    kbd.answers.push_back({0xfa, 0xab, 0x83});
    dat(0xf2);
    ckv("multi-byte answer 1", rdo(5000), 0xfa);
    ckv("multi-byte answer 2", rdo(), 0xab);
    ckv("multi-byte answer 3", rdo(), 0x83);

    // D4: the next byte to the auxiliary device (PS2 p. 13); its answer is
    // aux data
    cmd(0x60); dat(0x02);
    aux.answers.push_back({0xfa});
    cmd(0xd4); dat(0xf4);
    wait_obf(5000);
    ckv("D4: the answer is aux data (PS2 p. 7, bit 5)", status() & AUXB, AUXB);
    ck("D4: IRQ12", top->irq12);
    ckv("D4: the answer", rd(0), 0xfa);
    ck("the mouse got F4", aux.got.size() == 1 && aux.got.back() == 0xf4);
    ckv("  after a request to send on the aux link only", rts_a * 16 + rts_k, 0x18);
    ck("the keyboard got nothing more", kbd.got.size() == 8);
    cmd(0x60); dat(0x00);

    // Not clocked out: no device. FE and the time-out bit after 15 ms
    // (AT p. 1-48: "within 15 milliseconds ... hex FE ... transmit
    // time-out"; PS2 p. 6: bit 6).
    kbd.dead = true;
    dat(0xee);
    int n = wait_obf(T_TXS + 2000);
    ck("dead keyboard: FE after 15 ms, not before (AT p. 1-48)", n > T_TXS && n < T_TXS + 300);
    ckv("  FE (AT p. 1-48)", rd(0), 0xfe);
    ckv("  time-out bit only (PS2 p. 6)", status() & (TO | PERR), TO);
    kbd.dead = false;

    // Clocked out but no answer in 25 ms: FE, time-out (AT p. 1-48;
    // PS2 p. 6: "only this bit is set").
    dat(0xee);
    n = wait_obf(T_RESP + 4000);
    ck("no answer: FE after 25 ms (AT p. 1-48)", n > T_RESP && n < T_RESP + 1500);
    ckv("  FE", rd(0), 0xfe);
    ckv("  time-out only (PS2 p. 6)", status() & (TO | PERR), TO);
    ckv("  the keyboard did get the byte", kbd.got.empty() ? 0x100 : kbd.got.back(), 0xee);

    // An answer with a parity error: FE, time-out and parity error
    // (AT p. 1-48, PS2 p. 6).
    kbd.answers.push_back({0xfa});
    kbd.bad_parity = true;
    dat(0xee);
    ckv("bad-parity answer: FE (AT p. 1-48)", rdo(5000), 0xfe);
    ckv("  time-out and parity error (PS2 p. 6)", status() & (TO | PERR), TO | PERR);

    // No line-control bit: the byte was not taken -- a transmit error
    kbd.ack = false;
    dat(0x11);
    ckv("no acknowledge bit: FE (AT p. 1-48)", rdo(5000), 0xfe);
    ckv("  time-out (PS2 p. 6)", status() & (TO | PERR), TO);
    kbd.ack = true;

    // MODEL CHOICE: a byte for a disabled keyboard is not sent (AT p.
    // 1-53: "data will not be sent"), and reported as a transmit time-out
    tick(200);                       // the last frame's end
    cmd(0xad);
    size_t before = kbd.got.size();
    dat(0x22);
    n = wait_obf(T_TXS + 2000);
    ckv("MODEL CHOICE: AD then a write: FE after 15 ms", n > T_TXS ? rd(0) : 0, 0xfe);
    ck("  and the keyboard got nothing (AT p. 1-53)", kbd.got.size() == before);
    cmd(0xae);
    flush();
}

static void test_interface_test() {
    printf("interface tests (AB keyboard, A9 auxiliary)\n");
    reset();
    kbd.dead = aux.dead = true;     // nothing on the lines but the board
    // Results: 00 none, 01 clock stuck low, 02 clock stuck high, 03 data
    // stuck low, 04 data stuck high (AT p. 1-52, PS2 p. 12)
    struct { int *f; int v; uint8_t want; const char *w; } kc[] = {
        {nullptr, 0, 0x00, "AB, lines good: 00 (AT p. 1-52)"},
        {&force_kclk, 0, 0x01, "AB, keyboard clock stuck low: 01"},
        {&force_kclk, 1, 0x02, "AB, keyboard clock stuck high: 02"},
        {&force_kdat, 0, 0x03, "AB, keyboard data stuck low: 03"},
        {&force_kdat, 1, 0x04, "AB, keyboard data stuck high: 04"},
    };
    for (auto &c : kc) {
        if (c.f) *c.f = c.v;
        cmd(0xab);
        ckv(c.w, rdo(), c.want);
        if (c.f) *c.f = -1;
    }
    struct { int *f; int v; uint8_t want; const char *w; } ac[] = {
        {nullptr, 0, 0x00, "A9, lines good: 00 (PS2 p. 12)"},
        {&force_aclk, 0, 0x01, "A9, aux clock stuck low: 01"},
        {&force_aclk, 1, 0x02, "A9, aux clock stuck high: 02"},
        {&force_adat, 0, 0x03, "A9, aux data stuck low: 03"},
        {&force_adat, 1, 0x04, "A9, aux data stuck high: 04"},
        // the other link's faults are not this test's business
        {&force_kclk, 0, 0x00, "A9 ignores the keyboard's lines"},
    };
    for (auto &c : ac) {
        if (c.f) *c.f = c.v;
        cmd(0xa9);
        ckv(c.w, rdo(), c.want);
        if (c.f) *c.f = -1;
    }
    force_aclk = 0;
    cmd(0xab);
    ckv("AB ignores the aux lines", rdo(), 0x00);
    force_aclk = -1;
    cmd(0xab);
    wait_obf(100);
    ckv("a test result is not aux data (bit 5 clear)", status() & AUXB, 0);
    rd(0);
}

static void test_inhibit() {
    printf("keyboard inhibit switch (input port bit 7)\n");
    reset();
    straps = 0x7c;     // bit 7 = 0: inhibited
    kbd.txq.push_back(0x1c);
    ck("inhibited: a scan code is not passed (AT p. 1-48)", wait_obf(2500) < 0);
    kbd.answers.push_back({0xfa});
    dat(0xf4);
    ckv("inhibited: a command response is passed (AT p. 1-48)", rdo(5000), 0xfa);
    ck("  and the keyboard got the command: sends are allowed (AT p. 1-48)",
       !kbd.got.empty() && kbd.got.back() == 0xf4);
    ckv("status bit 4 = 0 while inhibited (AT p. 1-50)", status() & INH, 0);
    cmd(0x60); dat(0x08);
    kbd.txq.push_back(0x1c);
    ckv("inhibit override (bit 3): scan codes pass (AT p. 1-52)", rdo(), 0x1c);
    cmd(0x60); dat(0x00);
    straps = 0xfc;
    kbd.txq.push_back(0x1d);
    rdo();
    ckv("status bit 4 = 1 when not inhibited, updated with the buffer (AT p. 1-50)",
        status() & INH, INH);
}

static void test_password() {
    printf("password (A4, A5, A6)\n");
    reset();
    cmd(0xa4);
    ckv("A4 with none installed: F1 (PS2 p. 11)", rdo(), 0xf1);
    cmd(0xa5); dat(0x1e); dat(0x30); dat(0x00);      // two codes, null
    cmd(0xa4);
    ckv("A4 after A5: FA (PS2 p. 11)", rdo(), 0xfa);
    cmd(0x60 + 0x13); dat(0xd1);                   // security on byte
    cmd(0x60 + 0x14); dat(0xd2);                   // security off byte
    cmd(0x60 + 0x16); dat(0x2a);                   // make 1 (left shift)
    cmd(0xa6);
    ckv("A6: RAM 13 (nonzero) placed in the buffer (PS2 p. 3)", rdo(), 0xd1);
    ckv("A6: status bit 4 = 0, password active (PS2 p. 7)", status() & INH, 0);
    kbd.txq.push_back(0x1c);
    ck("secure: keyboard data is not passed (PS2 p. 2)", wait_obf(2500) < 0);
    aux.txq.push_back(0x08);
    ck("secure: aux data is not passed (PS2 p. 2)", wait_obf(2500) < 0);
    wr(1, 0x20);
    tick(50);
    ck("secure: commands are not accepted, IBF stays (PS2 p. 3)",
       (status() & IBF) && !(status() & OBF));
    // the password: 1E 30, with a make-1 code (2A) between, which the
    // controller discards before comparing (PS2 p. 3)
    kbd.txq.push_back(0x1e); kbd.txq.push_back(0x2a); kbd.txq.push_back(0x30);
    int got = rdo(5000);
    ckv("password matched: RAM 14 placed in the buffer (PS2 p. 3)", got, 0xd2);
    ckv("status bit 4 back to 1 (PS2 p. 7)", status() & INH, INH);
    // the command left in the input buffer now runs
    ckv("and the waiting 20 command runs", rdo(), 0x00);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi8042;
    test_reset();
    test_command_byte();
    test_selftest_and_flags();
    test_ports();
    test_receive();
    test_translate();
    test_send();
    test_interface_test();
    test_inhibit();
    test_password();
    delete top;
    printf("tb_i8042: %d checks, %d failed\n", checks, fails);
    return fails != 0;
}
