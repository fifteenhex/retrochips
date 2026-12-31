// tb_wd33c93_bus.cpp - the WD33C93 behind its host pins (wd33c93_bus.sv):
// /CS, /RE, /WE, A0, /DACK, /DRQ, /MR and CLK driven as levels with the
// data sheet's timings, against a small scripted SCSI target.
//
//     make check-wd33c93_bus
//
// What is tested is the bus cycle, not the chip (tb_wd33c93 does that):
// a read acts once at the start of its strobe and holds its value, a
// write takes the data as the strobe ends (p.39 tDVWH, tWHDI), D7..D0
// are driven only during a read, CLK is counted by its edges, /MR is the
// hardware reset, and a /DACK cycle with /RE or /WE moves a Data byte
// while /DRQ is pulled low (pp.43-44).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vwd33c93_bus.h"
typedef Vwd33c93_bus Top;
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <vector>

static Top *top;
static int fails, checks;
static uint64_t ncyc;
static int oe_late;             // D7..D0 still driven once /RE is high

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

enum { OWN = 0x00, CTRL = 0x01, TMO = 0x02, CDB1 = 0x03, TCH = 0x12, DEST = 0x15,
       STAT = 0x17, CMD = 0x18, DATA = 0x19 };
static const int MY_ID = 7, TGT = 1;

// ---- a target that answers selection and runs one data phase ---------
struct Tgt {
    enum { IDLE, SELDLY, SELREL, SETTLE, TXS, TXA, TXR, RXA, RXR, FREE } st = IDLE;
    int dly = 0, ph = 0, n = 0, i = 0;
    bool bsy = false, req = false, den = false;
    uint8_t db = 0;
    std::vector<uint8_t> in, got;
} T;
static bool L_bsy, L_sel, L_atn, L_ack, L_req, L_io, L_cd, L_msg, L_dbp;
static uint8_t L_db;
static void resolve() {
    L_db = top->db_pull | (T.den ? T.db : 0);
    uint8_t p = 0;
    for (int i = 0; i < 8; i++) p ^= (T.db >> i) & 1;
    L_dbp = top->dbp_pull || (T.den && p == 0);
    L_bsy = top->bsy_pull || T.bsy; L_sel = top->sel_pull; L_atn = top->atn_pull;
    L_ack = top->ack_pull; L_req = T.req;
    L_io = T.bsy && (T.ph & 1); L_cd = T.bsy && (T.ph & 2); L_msg = T.bsy && (T.ph & 4);
    top->db_n = ~L_db; top->dbp_n = !L_dbp; top->bsy_n = !L_bsy; top->sel_n = !L_sel;
    top->atn_n = !L_atn; top->ack_n = !L_ack; top->req_n = !L_req;
    top->io_n = !L_io; top->cd_n = !L_cd; top->msg_n = !L_msg;
}
static void tgt_step() {
    switch (T.st) {
    case Tgt::IDLE: if (L_sel && !L_bsy && (L_db & (1 << TGT))) { T.dly = 4; T.st = Tgt::SELDLY; } break;
    case Tgt::SELDLY: if (--T.dly <= 0) { T.bsy = true; T.st = Tgt::SELREL; } break;
    case Tgt::SELREL: if (!L_sel) { T.i = 0; T.dly = 20; T.st = Tgt::SETTLE; } break;
    case Tgt::SETTLE:
        if (--T.dly <= 0) {
            if (T.ph & 1) { T.db = T.in[T.i]; T.den = true; T.dly = 4; T.st = Tgt::TXS; }
            else { T.req = true; T.st = Tgt::RXA; }
        }
        break;
    case Tgt::TXS: if (--T.dly <= 0) { T.req = true; T.st = Tgt::TXA; } break;
    case Tgt::TXA: if (L_ack) { T.req = false; T.st = Tgt::TXR; } break;
    case Tgt::TXR:
        if (!L_ack) { T.den = false; if (++T.i < T.n) { T.dly = 4; T.st = Tgt::SETTLE; } else { T.dly = 8; T.st = Tgt::FREE; } }
        break;
    case Tgt::RXA: if (L_ack) { T.got.push_back(L_db); T.req = false; T.st = Tgt::RXR; } break;
    case Tgt::RXR:
        if (!L_ack) { if (++T.i < T.n) { T.dly = 4; T.st = Tgt::SETTLE; } else { T.dly = 8; T.st = Tgt::FREE; } }
        break;
    case Tgt::FREE: if (--T.dly <= 0) { T.bsy = false; T.ph = 0; T.st = Tgt::IDLE; } break;
    }
}

// ---- clocking: the core at 80 MHz, CLK at 10 MHz (eight core clocks) ---
static int cph;
static void clk1() {
    top->clk_pin = (cph < 4);
    resolve();
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    resolve();
    tgt_step();
    cph = (cph + 1) % 8;
    ncyc++;
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

// pins idle: every strobe high
static void idle() {
    top->cs_n = 1; top->re_n = 1; top->we_n = 1; top->dack_n = 1; top->ale = 0;
}
// a processor read: /CS and /RE low for `w` core clocks (p.40: 180 ns
// RE pulse, 15 clocks at 80 MHz); the value is sampled at the end
static uint8_t pin_read(int a0, int w = 16, bool *driven_mid = nullptr, uint8_t *mid = nullptr) {
    top->a0 = a0; top->cs_n = 0; top->re_n = 0;
    run(w / 2);
    if (driven_mid) *driven_mid = top->d_oe;
    if (mid) *mid = top->d_out;
    run(w - w / 2);
    uint8_t v = top->d_out;
    bool oe = top->d_oe;
    top->re_n = 1; top->eval();
    if (top->d_oe) oe_late++;
    (void)oe;
    run(1);
    top->cs_n = 1;
    run(10);                                      // 100 ns+ between strobes (p.40)
    return v;
}
// a processor write: data valid through the end of /WE (p.39)
static void pin_write(int a0, uint8_t v, int w = 12, int change_at = -1, uint8_t early = 0) {
    top->a0 = a0; top->cs_n = 0; top->we_n = 0;
    top->d_in = (change_at >= 0) ? early : v;
    for (int i = 0; i < w; i++) {
        if (i == change_at) top->d_in = v;
        clk1();
    }
    top->we_n = 1;
    run(1);
    top->cs_n = 1;
    run(10);
}
#ifdef BUS_ALE
// direct addressing: the address on D7..D0 latched by ALE falling (p.41)
static void sasr(uint8_t r) {
    // something else on D7..D0 as ALE rises: only the falling edge counts
    top->d_in = ~r; top->ale = 1; run(3);
    top->d_in = r; run(4);                        // tAVAL 40 ns before ALE falls
    top->ale = 0; run(1);
    top->d_in = 0xA5;                             // tALAI 0: gone at once
    run(5);
}
#else
static void sasr(uint8_t r) { pin_write(0, r); }
#endif
static uint8_t rr(uint8_t r) { sasr(r); return pin_read(1); }
static void wr(uint8_t r, uint8_t v) { sasr(r); pin_write(1, v); }
static bool wait_int(int max = 4000000) {
    for (int i = 0; i < max; i++) { if (top->intrq) return true; clk1(); }
    return false;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Top;
    idle();
    top->mr_n = 1; top->dp_in = 1; top->d_in = 0;
    top->rst = 1; run(20); top->rst = 0; run(20);

    printf("register cycles on the pins\n");
    ck("INTRQ after reset (p.24)", top->intrq);
    ck("D7..D0 not driven while idle", !top->d_oe);
    bool mid = false;
    uint8_t midv = 0;
    sasr(STAT);
    uint8_t s = pin_read(1, 16, &mid, &midv);
    ckv("SCSI Status through /CS /RE with A0 = 1 (p.8)", s, 0x00);
    ck("D7..D0 driven during the read strobe (p.40)", mid);
    ck("one read strobe, one side effect: INTRQ cleared (p.5)", !top->intrq);
    ck("D7..D0 released after the strobe", !top->d_oe);
    // a long read strobe of Data takes one byte, not one per clock: write
    // the data register (no transfer: it holds the byte), read it twice
    wr(OWN, 0x5C);
    ckv("Own ID written and read back", rr(OWN), 0x5C);
#ifndef BUS_ALE
    // the address auto-increments once per strobe, however long (p.10)
    sasr(CDB1);
    pin_write(1, 0x11); pin_write(1, 0x22, 40); pin_write(1, 0x33);
    sasr(CDB1);
    uint8_t a = pin_read(1), b = pin_read(1, 60), c = pin_read(1);
    ck("one increment per strobe, write and read, long or short (p.10)",
       a == 0x11 && b == 0x22 && c == 0x33);
#else
    // ALE: each register by its own address, A0 ignored (p.8 note 4)
    sasr(CDB1); top->a0 = 0; pin_write(0, 0x11);
    sasr(CDB1 + 1); pin_write(1, 0x22);
    ck("ALE selects the register; A0 is ignored (p.8 note 4)",
       rr(CDB1) == 0x11 && rr(CDB1 + 1) == 0x22);
    ckv("Auxiliary Status at 1F with ALE (p.8)", rr(0x1F), 0x00);
    sasr(CDB1);
    ckv("an A0 = 0 read with ALE is the register (p.8 note 4)", pin_read(0), 0x11);
#endif
    // write data taken at the end of /WE (p.39 tDVWH 70 ns, tWHDI 0)
    sasr(TMO);
    pin_write(1, 0x77, 16, 12, 0x11);
    ckv("the data as /WE ends, not as it begins (p.39)", rr(TMO), 0x77);
    // A0 and the data may change with /WE's rising edge (p.39 tWHAI and
    // tWHDI are 0): the write is what stood while /WE was low
    sasr(TMO);
    top->a0 = 1; top->d_in = 0x3C; top->cs_n = 0; top->we_n = 0;
    run(12);
    top->we_n = 1; top->a0 = 0; top->d_in = 0xC3;
    run(1); top->cs_n = 1; run(10);
    ckv("A0 and D7..D0 changing with /WE rising: the register got 3C (p.39)", rr(TMO), 0x3C);
#ifndef BUS_ALE
    // A0 = 0 read: Auxiliary Status (p.8)
    ckv("A0 = 0 read is Auxiliary Status: nothing pending", pin_read(0), 0x00);
#endif
    ckv("D7..D0 off as soon as /RE goes high (p.40 tRHDI 10-40 ns)", oe_late, 0);

    printf("/MR (p.24, p.38 tMR 1 us)\n");
    top->mr_n = 0; run(100); top->mr_n = 1; run(20);
    ck("INTRQ after /MR", top->intrq);
    ckv("Own ID cleared by /MR (p.24)", rr(OWN), 0x00);
    ckv("Timeout kept through /MR (p.24)", rr(TMO), 0x3C);
    rr(STAT);

    printf("CLK is a clock pin: the Reset command runs on its edges\n");
    wr(OWN, MY_ID);
    wr(CMD, 0x00);
    top->clk_pin = 0;
    for (int i = 0; i < 2000; i++) { top->clk = 0; top->eval(); top->clk = 1; top->eval(); }
    ck("no CLK edges, no progress", !top->intrq);
    ck("Reset completes once CLK runs", wait_int());
    ckv("... 00", rr(STAT), 0x00);

    printf("DMA through /DRQ and /DACK (single-byte mode, pp.43-44)\n");
    T.ph = 0; T.n = 6; T.got.clear();
    wr(DEST, TGT); wr(TMO, 0x20);
    wr(CMD, 0x07);
    // BSY out to SEL out at least 2.2 us (p.48); CLK is 10 MHz and the
    // divisor 2, so Tcyc is 100 ns: 22 CLK periods, 176 core clocks.
    // A CLK counted on both edges would halve it.
    for (int i = 0; i < 100000 && !top->bsy_pull; i++) clk1();
    uint64_t t0 = ncyc;
    for (int i = 0; i < 100000 && !top->sel_pull; i++) clk1();
    char w[100];
    snprintf(w, sizeof w, "BSY to SEL %llu core clocks, at least 176 (p.48)",
             (unsigned long long)(ncyc - t0));
    ck(w, ncyc - t0 >= 176);
    wait_int(); rr(STAT);
    wait_int();
    ckv("DATA OUT asked: 88", rr(STAT), 0x88);
    wr(CTRL, 0x80);
    wr(TCH, 0); wr(TCH + 1, 0); wr(TCH + 2, 6);
    wr(CMD, 0x20);
    uint8_t out[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x80};
    int k = 0, highs = 0;
    for (int i = 0; i < 400000 && k < 6; i++) {
        if (top->drq_pull) {
            // /DACK low, /WE pulse with data, /DACK high (p.43)
            top->dack_n = 0; top->d_in = out[k]; run(2);
            top->we_n = 0; run(8);
            top->we_n = 1; run(2);
            top->dack_n = 1;
            run(3);
            if (!top->drq_pull) highs++;
            k++;
        } else clk1();
    }
    ckv("six bytes by /DACK cycles", k, 6);
    ckv("/DRQ let go after each /DACK cycle (single-byte mode, p.12)", highs, 6);
    wait_int();
    // the count ran out and the target let the bus go without a new
    // phase: 85 (unverified: doc/wd33c93.md)
    ckv("Transfer Info done, then bus free: 85 (unverified)", rr(STAT), 0x85);
    ck("the target got them in order", T.got == std::vector<uint8_t>(out, out + 6));
    ck("D7..D0 not driven after DMA writes", !top->d_oe);

    printf("DMA in: /DACK with /RE (p.44)\n");
    T.ph = 1; T.n = 4; T.in = {0x10, 0x20, 0x30, 0x40}; T.got.clear();
    wr(CMD, 0x07);
    wait_int(); rr(STAT);
    wait_int();
    ckv("DATA IN asked, after a Select without ATN: 88 (as measured)", rr(STAT), 0x88);
    wr(TCH, 0); wr(TCH + 1, 0); wr(TCH + 2, 4);
    wr(CMD, 0x20);
    std::vector<uint8_t> got;
    bool drove = true;
    for (int i = 0; i < 400000 && got.size() < 4; i++) {
        if (top->drq_pull) {
            top->dack_n = 0; run(2);
            top->re_n = 0; run(8);
            drove &= top->d_oe;
            got.push_back(top->d_out);
            top->re_n = 1; run(2);
            top->dack_n = 1;
            run(3);
        } else clk1();
    }
    ck("four bytes read by /DACK with /RE", got == T.in);
    ck("D7..D0 driven during each /DACK read (p.44)", drove);
    wait_int();
    rr(STAT);
    ck("the WD bus mode pins are never driven (a gap)", !top->re_oe && !top->we_oe && !top->rcs_pull);

#ifdef BUS_ALE
    printf("tb_wd33c93_bus_ale: %d checks, %d failed\n", checks, fails);
#else
    printf("tb_wd33c93_bus: %d checks, %d failed\n", checks, fails);
#endif
    delete top;
    return fails ? 1 : 0;
}
