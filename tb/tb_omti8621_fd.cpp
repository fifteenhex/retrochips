// tb_omti8621_fd.cpp - the OMTI 8621's floppy section (rtl/omti8621/
// omti8621_fd.sv): a 765 worked by the host through five registers, with
// a C++ partner playing the image port: two drives of sector-level tracks.
//
//     make check-omti8621_fd
//
// Expectations, written out where used, are from the SMS OMTI 8000 Series
// AT Reference Manual (3001241 rev D, June 1986): the registers (Table 4-3
// and pp. 4-5..4-7), the command list (pp. 6-1..6-5) and the status
// registers ST0..ST3 (pp. 6-6, 6-7); and, for what the SMS manual only
// names, the Intel 8272A data sheet in /workspace/files/retrochips-refs/
// i82072 (Table 7/8 transfer capacity and the ID at the result phase, the
// status register descriptions, Polling, Sense Interrupt Status, Invalid).
// The Apollo side (IRQ6, DMA channel 2, the registers' CPU addresses) is
// from the Domain Engineering Handbook pp. 12-12..12-15, 12-23, 12-26.
// Checks of behaviour only MAME/QEMU-style models give say "(unverified)".
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vomti8621_fd.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

static Vomti8621_fd *top;
static int fails, checks;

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

// ---- the image: tracks of sectors ----------------------------------------------

struct Sec {
    uint8_t c, h, r, n;
    bool del = false, idcrc = false, dcrc = false;
    std::vector<uint8_t> d;
};
typedef std::vector<Sec> Track;
static std::map<int, Track> trk[4];          // per unit, key = cyl * 2 + head
static int rot[4];                           // READ ID rotation

static int size_of(int n) { return 128 << n; }
static uint8_t pat(int u, int c, int h, int r, int i) {
    return (u * 0x55 + c * 31 + h * 17 + r * 7 + i * 3 + (i >> 8)) & 0xff;
}
static void add_sec(int u, int c, int h, int r, int n, int cc = -1, int hh = -1) {
    Sec s;
    s.c = cc < 0 ? c : cc; s.h = hh < 0 ? h : hh; s.r = r; s.n = n;
    s.d.resize(size_of(n));
    for (size_t i = 0; i < s.d.size(); i++) s.d[i] = pat(u, c, h, r, i);
    trk[u][c * 2 + h].push_back(s);
}
static Sec *find(int u, int c, int h, int r) {
    for (auto &s : trk[u][c * 2 + h]) if (s.r == r) return &s;
    return nullptr;
}

struct Partner {
    int ack_delay = 2;
    int stall = 0;           // clocks between bytes
    int stall_n = 0;
    // last request seen
    int op, unit, cyl, head, c, h, r, n, len, first, sc, fill, rate, mf, nreq;
    int nform;               // FORMAT sectors seen
    int nfirst = 0;          // of them, the first of a track
    // state
    bool acked = false;
    int wait = 0;
    bool rsp_pending = false;
    int code = 0; bool del = false, wc = false, bc = false;
    uint8_t rc = 0, rh = 0, rr = 0, rn = 0;
    std::vector<uint8_t> in; size_t in_pos = 0;
    std::vector<uint8_t> out; int out_len = 0;
    Sec *target = nullptr;
    bool streaming_out = false;
    bool drop_ack = false;   // never ack (a dead image)
    bool fail_fmt = false;   // FORMAT answers 'not found'
} P;

// drives
static uint8_t drv_present = 0x3, drv_wp = 0, drv_2s = 0x1, drv_dchg = 0;

static void handle_req() {
    int key = P.cyl * 2 + P.head;
    Track &t = trk[P.unit][key];
    P.code = 0; P.del = false; P.wc = false; P.bc = false;
    P.in.clear(); P.in_pos = 0; P.out.clear(); P.out_len = 0; P.target = nullptr;
    P.streaming_out = false;
    switch (P.op) {
    case 0: case 1: case 2: {
        if (t.empty()) { P.code = 4; break; }
        Sec *m = nullptr; bool other_c = false, ff = false;
        for (auto &s : t) {
            if (s.r == P.r && s.h == P.h && s.n == P.n && s.c == P.c) m = &s;
            else if (s.r == P.r && s.c != P.c) { other_c = true; if (s.c == 0xff) ff = true; }
        }
        if (!m) { P.code = 1; P.wc = other_c; P.bc = ff; break; }
        if (P.op == 0) {
            if (m->idcrc) { P.code = 2; break; }
            if (m->dcrc)  { P.code = 3; break; }
            P.in = m->d; P.del = m->del;
        } else {
            P.target = m; P.out_len = P.len; P.streaming_out = true;
            if (P.op == 2) m->del = true; else m->del = false;
        }
        break;
    }
    case 3: {
        if (t.empty()) { P.code = 4; break; }
        Sec &s = t[rot[P.unit]++ % t.size()];
        P.rc = s.c; P.rh = s.h; P.rr = s.r; P.rn = s.n;
        break;
    }
    case 4: {
        if (P.first) t.clear();
        Sec s; s.c = P.c; s.h = P.h; s.r = P.r; s.n = P.n;
        s.d.assign(P.len, P.fill);
        t.push_back(s);
        if (P.fail_fmt) P.code = 1;
        P.nform++;
        if (P.first) P.nfirst++;
        break;
    }
    }
}

static uint64_t nclk;
enum { TICKDIV = 4 };
static uint8_t tc_next;         // T/C with the next DMA cycle

static void clk1() {
    top->tick = (nclk % TICKDIV) == 0;
    top->drv_present = drv_present; top->drv_wp = drv_wp; top->drv_2s = drv_2s; top->drv_dchg = drv_dchg;
    top->eval();
    bool f_cmd = false;
    top->fd_cmd_ack = 0;
    if (top->fd_cmd_valid && !P.acked && !P.drop_ack) {
        if (P.wait > 0) P.wait--;
        else {
            P.op = top->fd_op; P.unit = top->fd_unit; P.cyl = top->fd_cyl; P.head = top->fd_head;
            P.c = top->fd_c; P.h = top->fd_h; P.r = top->fd_r; P.n = top->fd_n;
            P.len = top->fd_len; P.first = top->fd_first; P.sc = top->fd_sc; P.fill = top->fd_fill;
            P.rate = top->fd_rate; P.mf = top->fd_mf;
            P.nreq++;
            handle_req();
            top->fd_cmd_ack = 1;
            f_cmd = true;
        }
    }
    top->fd_rsp_valid = top->fd_rsp_ready;
    top->fd_rsp_code = P.code; top->fd_rsp_del = P.del; top->fd_rsp_wc = P.wc; top->fd_rsp_bc = P.bc;
    top->fd_rsp_c = P.rc; top->fd_rsp_h = P.rh; top->fd_rsp_r = P.rr; top->fd_rsp_n = P.rn;
    bool f_rsp = top->fd_rsp_valid && top->fd_rsp_ready;
    bool go = P.stall_n == 0;
    top->fd_di_valid = go && P.in_pos < P.in.size();
    top->fd_di_byte = P.in_pos < P.in.size() ? P.in[P.in_pos] : 0;
    top->fd_do_ready = go;
    if (P.stall_n > 0) P.stall_n--;
    top->eval();
    bool f_di = top->fd_di_valid && top->fd_di_ready;
    bool f_do = top->fd_do_valid && top->fd_do_ready;
    uint8_t dob = top->fd_do_byte;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    nclk++;
    if (f_cmd) P.acked = true;
    if (f_rsp) { P.acked = false; P.wait = P.ack_delay; }
    if (f_di) { P.in_pos++; P.stall_n = P.stall; }
    if (f_do) {
        P.stall_n = P.stall;
        P.out.push_back(dob);
        if ((int)P.out.size() == P.out_len && P.target) P.target->d = P.out;
    }
    top->cs = 0; top->rd = 0; top->wr = 0; top->dack = 0; top->tc = 0;
    top->eval();
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

// ---- the bus --------------------------------------------------------------------

static unsigned last_oe;
static void apply() {
    top->drv_present = drv_present; top->drv_wp = drv_wp; top->drv_2s = drv_2s; top->drv_dchg = drv_dchg;
}
static uint8_t rd8(int a) {
    apply();
    top->cs = 1; top->addr = a; top->rd = 1;
    top->eval();
    uint8_t v = top->dout;
    last_oe = top->dout_oe;
    clk1();
    return v;
}
static void wr8(int a, uint8_t v) {
    apply();
    top->cs = 1; top->addr = a; top->wr = 1; top->din = v;
    clk1();
}
static uint8_t dma_rd(bool tc) {
    top->dack = 1; top->rd = 1; top->tc = tc;
    top->eval();
    uint8_t v = top->dout;
    clk1();
    return v;
}
static void dma_wr(uint8_t v, bool tc) {
    top->dack = 1; top->wr = 1; top->din = v; top->tc = tc;
    clk1();
}
enum { DOR = 2, MSR = 4, DATA = 5, ACR = 6, DIR = 7, DCR = 7 };
static uint8_t msr() { return rd8(MSR); }

static bool wait_msr(uint8_t mask, uint8_t want, int max = 4000) {
    for (int i = 0; i < max; i++) if ((msr() & mask) == want) return true;
    return false;
}
static bool wait_drq(int max = 4000) {
    for (int i = 0; i < max; i++) { if (top->drq) return true; clk1(); top->eval(); }
    return top->drq;
}
static bool cmd(std::initializer_list<uint8_t> b) {
    for (uint8_t x : b) {
        if (!wait_msr(0xc0, 0x80)) return false;     // RQM, DIO = 0
        wr8(DATA, x);
    }
    return true;
}
static std::vector<uint8_t> result() {
    std::vector<uint8_t> r;
    while (wait_msr(0xc0, 0xc0, 3000)) {
        r.push_back(rd8(DATA));
        if (r.size() == 8) break;
    }
    return r;
}
static bool idle() { return msr() == 0x80 || (msr() & 0xf0) == 0x80; }

static void power_up(uint8_t dor = 0x1c) {      // motor A, DMA/IRQ on, running, drive A
    top->rst = 1; run(4); top->rst = 0; run(2);
    wr8(DOR, dor);
    run(4);
}
// four poll interrupts after a reset
static void drain_sense() {
    for (int i = 0; i < 6; i++) {
        cmd({0x08});
        auto r = result();
        if (r.size() == 1) break;
    }
}
static void sel_spec(bool nondma) {
    cmd({0x03, 0xaf, (uint8_t)(0x10 | (nondma ? 1 : 0))});
    run(4);
}

// PIO: read n bytes of the execution phase
static std::vector<uint8_t> pio_read(int n, int max = 20000) {
    std::vector<uint8_t> v;
    for (int i = 0; i < n; i++) {
        if (!wait_msr(0x80, 0x80, max)) break;
        v.push_back(rd8(DATA));
    }
    return v;
}
static void pio_write(const std::vector<uint8_t> &v) {
    for (uint8_t b : v) {
        if (!wait_msr(0x80, 0x80, 20000)) break;
        wr8(DATA, b);
    }
}
// DMA: n bytes from the controller, T/C with byte `tc_at` (1-based, 0 = never)
static std::vector<uint8_t> dma_read(int n, int tc_at = 0) {
    std::vector<uint8_t> v;
    for (int i = 0; i < n; i++) {
        if (!wait_drq()) break;
        v.push_back(dma_rd(tc_at && i + 1 == tc_at));
        if (tc_at && i + 1 == tc_at) break;
    }
    return v;
}
static int dma_write(const std::vector<uint8_t> &v, int tc_at = 0) {
    int i;
    for (i = 0; i < (int)v.size(); i++) {
        if (!wait_drq()) break;
        dma_wr(v[i], tc_at && i + 1 == tc_at);
        if (tc_at && i + 1 == tc_at) { i++; break; }
    }
    return i;
}
static bool eq(const std::vector<uint8_t> &a, const std::vector<uint8_t> &b) { return a == b; }
static std::vector<uint8_t> want(int u, int c, int h, int r, int n, size_t cnt = 0) {
    std::vector<uint8_t> v;
    size_t l = cnt ? cnt : size_of(n);
    for (size_t i = 0; i < l; i++) v.push_back(pat(u, c, h, r, i));
    return v;
}
static void resv(const char *w, const std::vector<uint8_t> &r, std::initializer_list<uint8_t> e) {
    std::vector<uint8_t> x(e);
    checks++;
    if (r == x) { printf("  ok   %s\n", w); return; }
    printf("  FAIL %s: got", w);
    for (auto b : r) printf(" %02x", b);
    printf(" want");
    for (auto b : x) printf(" %02x", b);
    printf("\n");
    fails++;
}

static void build_image() {
    for (int u = 0; u < 4; u++) { trk[u].clear(); rot[u] = 0; }
    // drive A: four cylinders, two sides, four 512-byte sectors a track
    for (int c = 0; c < 4; c++)
        for (int h = 0; h < 2; h++) {
            if (c == 3) continue;                   // cyl 3 is blank (unformatted)
            for (int r = 1; r <= 4; r++) add_sec(0, c, h, r, 2);
        }
    // one 128-byte sector track for DTL, one track with faults
    trk[0][2 * 2 + 0].clear();
    add_sec(0, 2, 0, 1, 0);
    add_sec(0, 2, 0, 2, 0);
    // cylinder 1 side 0: a deleted sector (R=2), ID CRC error (R=3), data CRC error (R=4)
    find(0, 1, 0, 2)->del = true;
    find(0, 1, 0, 3)->idcrc = true;
    find(0, 1, 0, 4)->dcrc = true;
    // a sector with another cylinder number and one with C = FF (cylinder 0, side 1)
    trk[0][0 * 2 + 1].clear();
    add_sec(0, 0, 1, 1, 2, 7);                      // ID says C = 7
    add_sec(0, 0, 1, 2, 2, 0xff);                   // ID says C = FF
    // drive B: one-sided, cylinder 0: three 256-byte sectors
    for (int r = 1; r <= 3; r++) add_sec(1, 0, 0, r, 1);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    setvbuf(stdout, nullptr, _IOLBF, 0);
    top = new Vomti8621_fd;
    build_image();
    top->fd_cmd_ack = 0; top->dack = 0; top->tc = 0;

    printf("reset and the registers (Table 4-3, pp. 4-5, 4-6)\n");
    top->rst = 1; run(4); top->rst = 0; run(2);
    ckv("MSR while the 765 is in reset (DOR bit 2 = 0): nothing ready", rd8(MSR), 0x00);
    ckv("MSR drives SD7..0", last_oe, 1);
    ckv("DOR clear on RESET DRV", top->dor, 0x00);
    ckv("ACR clear", top->acr, 0x00);
    ckv("DCR clear", top->dcr, 0x00);
    rd8(0); ckv("A2..A0 = 0 not answered", last_oe, 0);
    rd8(1); ckv("A2..A0 = 1 not answered", last_oe, 0);
    rd8(3); ckv("A2..A0 = 3 not answered", last_oe, 0);
    rd8(DOR); ckv("DOR is write only", last_oe, 0);
    rd8(ACR); ckv("ACR is write only", last_oe, 0);
    wr8(ACR, 0x2d); ckv("ACR holds what was written (precompensation, pins)", top->acr, 0x2d);
    wr8(DCR, 0x02); ckv("DCR holds the data rate (250 Kbit/s)", top->dcr, 0x02);
    ckv("the image port is told the rate", top->fd_rate, 2);
    drv_dchg = 0x2;
    wr8(DOR, 0x00);
    ckv("DIR bit 7 is the selected drive's diskette change: drive A idle", rd8(DIR), 0x00);
    ckv("DIR drives SD7..0", last_oe, 1);
    wr8(DOR, 0x01);
    ckv("DIR bit 7 after selecting drive B", rd8(DIR), 0x80);
    drv_dchg = 0x0;
    ckv("DIR bit 7 clear when the pin is", rd8(DIR), 0x00);
    ck("IRQ6 low in reset", !top->irq);
    ck("no DRQ2", !top->drq);
    ck("busy low", !top->busy);

    printf("out of reset: the polling interrupts (8272A Polling Feature)\n");
    wr8(DOR, 0x04);
    ckv("MSR idle: RQM", rd8(MSR), 0x80);
    ck("no IRQ6 with DOR bit 3 clear", !top->irq);
    wr8(DOR, 0x0c);
    ck("IRQ6 with interrupts enabled: ready lines changed", top->irq);
    for (int u = 0; u < 4; u++) {
        cmd({0x08});
        ck("result phase", wait_msr(0xc0, 0xc0));
        ckv("MSR in the result phase: RQM DIO CB", msr(), 0xd0);
        auto r = result();
        char b[64]; snprintf(b, sizeof b, "SENSE INTERRUPT STATUS unit %d: ST0 = C0|unit, PCN 0", u);
        resv(b, r, {(uint8_t)(0xc0 | u), 0x00});
        ckv("back to idle", rd8(MSR), 0x80);
    }
    ck("IRQ6 low once all four are read", !top->irq);
    cmd({0x08});
    resv("SENSE INTERRUPT STATUS with nothing pending: ST0 = 80 alone (8272A Invalid)", result(), {0x80});
    ck("no interrupt for it", !top->irq);

    printf("command phase\n");
    cmd({0x04});
    ckv("one byte in: CB set, RQM for the next", rd8(MSR), 0x90);
    ck("busy with a command begun", top->busy);
    wr8(DATA, 0x00);
    resv("SENSE DRIVE STATUS, drive A, motor off: two-sided, track 0, no ready", result(), {0x18});
    ck("busy low again", !top->busy);
    cmd({0x00});
    ck("result phase of an invalid command", wait_msr(0xc0, 0xc0));
    ck("no interrupt for an invalid command", !top->irq);
    resv("an invalid command: ST0 = 80 (p. 6-5)", result(), {0x80});
    cmd({0x02, 0x00, 0, 0, 1, 2, 1, 0x1b, 0xff});
    resv("READ A TRACK is not modelled: invalid (and its 8 bytes follow as commands)", result(), {0x80});
    // the following bytes were taken as further invalid commands
    for (int i = 0; i < 8; i++) result();
    ckv("idle again", rd8(MSR), 0x80);

    printf("SENSE DRIVE STATUS (ST3, p. 6-7; 8272A Table 12)\n");
    wr8(DOR, 0x1c);
    cmd({0x04, 0x00});
    resv("A, motor on: RDY, T0, two side, unit 0", result(), {0x38});
    cmd({0x04, 0x04});
    resv("A head 1: HD", result(), {0x3c});
    drv_wp = 1;
    cmd({0x04, 0x00});
    resv("A write protected: WP", result(), {0x78});
    drv_wp = 0;
    cmd({0x04, 0x01});
    resv("B, motor off: no RDY, one side, unit 1", result(), {0x11});
    wr8(DOR, 0x3d);
    cmd({0x04, 0x01});
    resv("B, motor on: RDY, T0, unit 1", result(), {0x31});
    cmd({0x04, 0x02});
    resv("unit 2, no drive: only the unit number", result(), {0x02});
    drv_present = 0x2; run(2);
    cmd({0x04, 0x00});
    resv("A with no disk: not ready, no track 0", result(), {0x08});
    drv_present = 0x3; run(2);
    drain_sense();

    printf("SEEK and RECALIBRATE (pp. 6-5; 8272A Sense Interrupt Status)\n");
    wr8(DOR, 0x3c);
    cmd({0x0f, 0x00, 0x02});
    run(4);
    ckv("seek in progress: MSR drive A bit, no CB", rd8(MSR), 0x81);
    ck("seek takes time", !top->irq);
    ck("it ends with an interrupt", ({ bool ok = false; for (int i = 0; i < 200 && !ok; i++) { run(1); ok = top->irq; } ok; }));
    ckv("MSR: the seek bit is clear", rd8(MSR), 0x80);
    cmd({0x08});
    resv("SENSE INTERRUPT STATUS: seek end ST0 = 20, PCN 2", result(), {0x20, 0x02});
    ck("interrupt cleared", !top->irq);
    cmd({0x0f, 0x04, 0x01});      // head 1
    for (int i = 0; i < 200 && !top->irq; i++) run(1);
    cmd({0x08});
    resv("seek with HD set: ST0 bit 2, PCN 1", result(), {0x24, 0x01});
    cmd({0x07, 0x00});
    run(4);
    ckv("recalibrate in progress", rd8(MSR), 0x81);
    for (int i = 0; i < 200 && !top->irq; i++) run(1);
    cmd({0x08});
    resv("RECALIBRATE: ST0 = 20, PCN 0", result(), {0x20, 0x00});
    cmd({0x0f, 0x00, 0x55});
    for (int i = 0; i < 2000 && !top->irq; i++) run(1);
    cmd({0x08});
    resv("seek to cylinder 85", result(), {0x20, 0x55});
    cmd({0x07, 0x00});
    for (int i = 0; i < 2000 && !top->irq; i++) run(1);
    cmd({0x08});
    resv("RECALIBRATE from 85: 77 steps, no track 0: equipment check ST0 = 70, PCN 8", result(), {0x70, 0x08});
    cmd({0x07, 0x00});
    for (int i = 0; i < 2000 && !top->irq; i++) run(1);
    cmd({0x08});
    resv("RECALIBRATE again reaches track 0", result(), {0x20, 0x00});
    cmd({0x07, 0x02});
    for (int i = 0; i < 400 && !top->irq; i++) run(1);
    cmd({0x08});
    resv("RECALIBRATE of a unit with no drive: abnormal, equipment check", result(), {0x72, 0x00});
    cmd({0x0f, 0x03, 0x05});
    for (int i = 0; i < 400 && !top->irq; i++) run(1);
    cmd({0x08});
    resv("SEEK of a unit with no drive: abnormal termination", result(), {0x63, 0x00});
    cmd({0x0f, 0x00, 0x23});     // two seeks outstanding
    cmd({0x0f, 0x01, 0x11});
    run(2);
    ckv("both drives busy", rd8(MSR) & 0x03, 0x03);
    for (int i = 0; i < 400 && (rd8(MSR) & 3); i++) run(1);
    cmd({0x08});
    resv("lowest unit first: drive A", result(), {0x20, 0x23});
    cmd({0x08});
    resv("then drive B", result(), {0x21, 0x11});
    cmd({0x07, 0x00}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    cmd({0x07, 0x01}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    drv_present = 0x1; run(2);
    ck("a disk removed: IRQ6 (ready changed)", top->irq);
    cmd({0x08});
    resv("its ST0 = C1", result(), {0xc1, 0x00});
    drv_present = 0x3; run(2);
    cmd({0x08}); resv("and the disk back: again", result(), {0xc1, 0x00});

    printf("READ DATA, programmed I/O (SPECIFY non-DMA)\n");
    wr8(DOR, 0x3c);
    sel_spec(true);
    ck("SPECIFY took", !top->busy);
    {
        // one sector, cylinder 0 side 0 sector 1 (EOT 1), N = 2
        cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
        ck("wait for the first byte", wait_msr(0x20, 0x20));
        ckv("execution phase, non-DMA: RQM DIO NDM CB", msr() & 0xf0, 0xf0);
        ck("IRQ6 for each byte in non-DMA mode", top->irq);
        ck("no DRQ2 in non-DMA mode", !top->drq);
        std::vector<uint8_t> d;
        for (int i = 0; i < 512; i++) {        // T/C with a programmed I/O read means nothing
            wait_msr(0x80, 0x80);
            top->tc = 1; top->cs = 1; top->addr = DATA; top->rd = 1; top->eval();
            d.push_back(top->dout);
            clk1();
            (void)i;
        }
        ck("512 bytes of sector 1 in order", eq(d, want(0, 0, 0, 1, 2)));
        ck("image asked: READ", P.op == 0);
        ckv("for drive A", P.unit, 0);
        ckv("cylinder", P.cyl, 0);
        ckv("head", P.head, 0);
        ckv("ID R", P.r, 1);
        ckv("ID N", P.n, 2);
        ckv("length 512", P.len, 512);
        ckv("MFM", P.mf, 1);
        ckv("the rate 250", P.rate, 2);
        ck("result phase reached", wait_msr(0xc0, 0xc0));
        ckv("MSR in the result phase", msr() & 0xf0, 0xd0);
        ck("IRQ6 at the result phase", top->irq);
        auto r = result();
        resv("no T/C: end of cylinder (EN), ST0 = 40, C+1 R = 1 (8272A Table 8)", r, {0x40, 0x80, 0x00, 0x01, 0x00, 0x01, 0x02});
        ck("IRQ6 cleared by the result reads", !top->irq);
    }
    {
        cmd({0x46, 0x00, 0x00, 0x00, 0x02, 0x02, 0x04, 0x1b, 0xff});
        auto d = pio_read(1536);
        std::vector<uint8_t> w = want(0, 0, 0, 2, 2), w3 = want(0, 0, 0, 3, 2), w4 = want(0, 0, 0, 4, 2);
        w.insert(w.end(), w3.begin(), w3.end()); w.insert(w.end(), w4.begin(), w4.end());
        ck("sectors 2, 3, 4 in one command (multi-sector read to EOT)", eq(d, w));
        resv("EOT reached: EN, C+1, R = 1", result(), {0x40, 0x80, 0x00, 0x01, 0x00, 0x01, 0x02});
    }
    {
        // the side 1 sectors with IDs that differ: C = 7 (wrong cylinder), C = FF
        cmd({0x46, 0x00, 0x00, 0x01, 0x09, 0x02, 0x09, 0x1b, 0xff});
        resv("a sector that is not there: ND, ST0 = 40, ST1 = 04, IDs as sent", result(), {0x40, 0x04, 0x00, 0x00, 0x01, 0x09, 0x02});
    }

    printf("READ DATA: error paths (pp. 6-6, 6-7)\n");
    // cylinder 0 side 1 holds IDs with C = 7 and C = FF
    cmd({0x46, 0x04, 0x00, 0x01, 0x01, 0x02, 0x01, 0x1b, 0xff});
    resv("head 1, C = 0 asked, the sector says C = 7: ND with WC", result(), {0x44, 0x04, 0x10, 0x00, 0x01, 0x01, 0x02});
    cmd({0x46, 0x04, 0x00, 0x01, 0x02, 0x02, 0x02, 0x1b, 0xff});
    resv("the sector says C = FF: ND with WC and BC", result(), {0x44, 0x04, 0x12, 0x00, 0x01, 0x02, 0x02});
    // put the head on cylinder 1
    cmd({0x0f, 0x00, 0x01}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    cmd({0x46, 0x00, 0x01, 0x00, 0x03, 0x02, 0x03, 0x1b, 0xff});
    resv("CRC error in the ID field: DE", result(), {0x40, 0x20, 0x00, 0x01, 0x00, 0x03, 0x02});
    cmd({0x46, 0x00, 0x01, 0x00, 0x04, 0x02, 0x04, 0x1b, 0xff});
    resv("CRC error in the data field: DE and DD", result(), {0x40, 0x20, 0x20, 0x01, 0x00, 0x04, 0x02});
    cmd({0x46, 0x00, 0x01, 0x00, 0x02, 0x02, 0x02, 0x1b, 0xff});
    {
        auto d = pio_read(512);
        ck("a deleted sector (SK = 0) is read in full", eq(d, want(0, 1, 0, 2, 2)));
        resv("and ends the command: CM in ST2, normal termination (EOT was 2: C+1, R = 1; unverified for CM)", result(), {0x00, 0x00, 0x40, 0x02, 0x00, 0x01, 0x02});
    }
    cmd({0x66, 0x00, 0x01, 0x00, 0x02, 0x02, 0x02, 0x1b, 0xff});
    resv("SK = 1 skips it and reaches EOT with nothing read: EN", result(), {0x40, 0x80, 0x00, 0x02, 0x00, 0x01, 0x02});
    cmd({0x4c, 0x00, 0x01, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    {
        auto d = pio_read(512);
        ck("READ DELETED DATA on a normal sector reads it", eq(d, want(0, 1, 0, 1, 2)));
        resv("and reports CM", result(), {0x00, 0x00, 0x40, 0x02, 0x00, 0x01, 0x02});
    }
    cmd({0x4c, 0x00, 0x01, 0x00, 0x02, 0x02, 0x02, 0x1b, 0xff});
    {
        auto d = pio_read(512);
        ck("READ DELETED DATA on a deleted sector", eq(d, want(0, 1, 0, 2, 2)));
        resv("is a plain read", result(), {0x40, 0x80, 0x00, 0x02, 0x00, 0x01, 0x02});
    }
    cmd({0x0f, 0x00, 0x03}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    cmd({0x46, 0x00, 0x03, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    resv("a blank track (after a seek to 3): no ID mark: MA", result(), {0x40, 0x01, 0x00, 0x03, 0x00, 0x01, 0x02});
    wr8(DOR, 0x2c);
    cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    {
        int n0 = P.nreq;
        resv("motor off: not ready, ST0 = 48", result(), {0x48, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02});
        ckv("and the image was not asked", P.nreq, n0);
    }
    wr8(DOR, 0x3c);
    cmd({0x46, 0x05, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    resv("side 1 of drive B, a one-sided drive: not ready, ST0 = 4d", result(), {0x4d, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02});
    cmd({0x46, 0x02, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    resv("unit 2, no drive: not ready", result(), {0x4a, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02});
    cmd({0x06, 0x01, 0x00, 0x00, 0x01, 0x01, 0x01, 0x1b, 0x10});
    {
        auto d = pio_read(16);
        ck("drive B (motor on): N = 1, so DTL is ignored and the host gets all 256 bytes", d.size() == 16);
        auto rest = pio_read(240);
        d.insert(d.end(), rest.begin(), rest.end());
        ck("drive B's sector 1", eq(d, want(1, 0, 0, 1, 1)));
        ckv("the image saw unit 1", P.unit, 1);
        ckv("FM: MF = 0", P.mf, 0);
        resv("end of cylinder on B", result(), {0x41, 0x80, 0x00, 0x01, 0x00, 0x01, 0x01});
    }
    // N = 0: DTL
    cmd({0x0f, 0x00, 0x02}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    cmd({0x46, 0x00, 0x02, 0x00, 0x01, 0x00, 0x01, 0x07, 0x10});
    {
        auto d = pio_read(16);
        ck("N = 0: DTL (16) bytes reach the host", eq(d, want(0, 2, 0, 1, 0, 16)));
        ckv("the image port still asked for 128 bytes", P.len, 128);
        ckv("and gets N = 0", P.n, 0);
        resv("the rest of the sector is read internally; C = 2 sent, EOT: C+1", result(), {0x40, 0x80, 0x00, 0x03, 0x00, 0x01, 0x00});
    }

    printf("READ DATA, DMA (DRQ2, -DACK2, T/C)\n");
    sel_spec(false);
    wr8(DOR, 0x3c);
    cmd({0x0f, 0x00, 0x00}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    {
        cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x02, 0x04, 0x1b, 0xff});
        ck("DRQ2 when a byte is ready", wait_drq());
        ckv("MSR: CB only, no RQM and no non-DMA bit", msr() & 0xf0, 0x10);
        ck("no interrupt in the execution phase", !top->irq);
        wr8(DOR, 0x34);
        run(4);
        ck("DRQ2 gated by DOR bit 3", !top->drq);
        wr8(DOR, 0x3c);
        run(4);
        ck("and back", top->drq);
        auto d = dma_read(1024, 1024);       // T/C with the last byte of sector 2
        std::vector<uint8_t> w = want(0, 0, 0, 1, 2), w2 = want(0, 0, 0, 2, 2);
        w.insert(w.end(), w2.begin(), w2.end());
        ck("two sectors by DMA", eq(d, w));
        ck("the command finished on T/C", wait_msr(0xc0, 0xc0));
        ck("IRQ6 at the result phase", top->irq);
        resv("T/C after sector 2: normal, R = 3", result(), {0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x02});
    }
    {
        cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x02, 0x04, 0x1b, 0xff});
        auto d = dma_read(100, 100);
        ck("T/C in the middle of sector 1", d.size() == 100 && eq(d, want(0, 0, 0, 1, 2, 100)));
        resv("the sector is finished internally: R = 2", result(), {0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x02});
        ckv("the image port saw one sector", P.nreq >= 1, 1);
    }
    {
        cmd({0x46, 0x00, 0x00, 0x00, 0x04, 0x02, 0x04, 0x1b, 0xff});
        auto d = dma_read(512, 512);
        ck("T/C with the last byte of the last sector", eq(d, want(0, 0, 0, 4, 2)));
        resv("normal, C+1 and R = 1 (Table 8)", result(), {0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x02});
    }
    {
        cmd({0x46, 0x00, 0x00, 0x00, 0x04, 0x02, 0x04, 0x1b, 0xff});
        auto d = dma_read(512, 0);
        ck("no T/C: the whole sector goes", d.size() == 512);
        resv("then EN", result(), {0x40, 0x80, 0x00, 0x01, 0x00, 0x01, 0x02});
    }
    {
        // multi-track: side 0 sectors 3, 4 then side 1 (cylinder 0 side 1 has odd IDs: use cylinder 2? no)
        // put the head on cylinder 1: side 1 of cylinder 1 is not formatted, cylinder 2 has 128-byte sectors
        cmd({0x0f, 0x00, 0x00}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
        // side 1 of cylinder 0 carries IDs C = 7 and C = FF, so MT stops with ND there
        cmd({0xc6, 0x00, 0x00, 0x00, 0x04, 0x02, 0x04, 0x1b, 0xff});
        auto d = dma_read(512, 0);
        ck("MT: side 0 sector 4 read", d.size() == 512);
        ck("and the command went on to side 1", wait_msr(0xc0, 0xc0));
        ckv("the image saw head 1", P.head, 1);
        auto r = result();
        resv("side 1 sector 1 is not (C = 0, H = 1): ND, head 1 in ST0", r, {0x44, 0x04, 0x10, 0x00, 0x01, 0x01, 0x02});
    }

    {
        // multi-track and T/C at the end of each side (8272A Table 8, MT = 1)
        cmd({0x0f, 0x00, 0x02}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
        cmd({0xc6, 0x00, 0x02, 0x00, 0x02, 0x00, 0x02, 0x07, 0xff});
        auto d = dma_read(128, 128);
        ckv("MT: side 0, sector 2 (128 bytes) with T/C", d.size(), 128);
        resv("T/C at the end of side 0: H toggled, C unchanged, R = 1", result(), {0x00, 0x00, 0x00, 0x02, 0x01, 0x01, 0x00});
        cmd({0xc6, 0x04, 0x02, 0x01, 0x04, 0x02, 0x04, 0x1b, 0xff});
        d = dma_read(512, 512);
        ckv("MT: side 1, sector 4 with T/C", d.size(), 512);
        resv("T/C at the end of side 1: H toggled back, C+1, R = 1", result(), {0x04, 0x00, 0x00, 0x03, 0x00, 0x01, 0x02});
        ckv("the image port was asked for head 1", P.head, 1);
    }

    printf("WRITE DATA\n");
    sel_spec(true);
    wr8(DOR, 0x3c);
    cmd({0x0f, 0x00, 0x01}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    {
        std::vector<uint8_t> nw;
        for (int i = 0; i < 512; i++) nw.push_back(0xa0 ^ i);
        cmd({0x45, 0x00, 0x01, 0x00, 0x02, 0x02, 0x02, 0x1b, 0xff});
        ck("PIO: the controller asks for a byte", wait_msr(0xe0, 0xa0));
        ckv("MSR: RQM, DIO clear, NDM, CB", msr() & 0xf0, 0xb0);
        pio_write(nw);
        ck("the op was WRITE", P.op == 1);
        resv("one sector then EOT: EN", result(), {0x40, 0x80, 0x00, 0x02, 0x00, 0x01, 0x02});
        ck("the image holds the bytes", eq(find(0, 1, 0, 2)->d, nw));
        ck("a normal mark was written", !find(0, 1, 0, 2)->del);
    }
    {
        std::vector<uint8_t> nw(512, 0x5a);
        cmd({0x49, 0x00, 0x01, 0x00, 0x03, 0x02, 0x03, 0x1b, 0xff});
        pio_write(nw);
        result();
        ck("WRITE DELETED DATA writes a deleted mark", find(0, 1, 0, 3)->del);
        ck("op 2", P.op == 2);
    }
    sel_spec(false);
    {
        std::vector<uint8_t> nw;
        for (int i = 0; i < 512; i++) nw.push_back(i * 5);
        cmd({0x45, 0x00, 0x01, 0x00, 0x01, 0x02, 0x04, 0x1b, 0xff});
        int n = dma_write(nw, 100);
        ckv("DMA write: 100 bytes with T/C", n, 100);
        resv("T/C in the middle: the sector is completed, R = 2, normal", result(), {0x00, 0x00, 0x00, 0x01, 0x00, 0x02, 0x02});
        auto &s = find(0, 1, 0, 1)->d;
        bool ok = true;
        for (int i = 0; i < 100; i++) ok &= s[i] == nw[i];
        for (int i = 100; i < 512; i++) ok &= s[i] == 0;
        ck("the rest of the field is filled with zeros (8272A Write Data)", ok);
    }
    {
        std::vector<uint8_t> nw(1024);
        for (int i = 0; i < 1024; i++) nw[i] = 0x30 + (i >> 5);
        cmd({0x45, 0x00, 0x01, 0x00, 0x01, 0x02, 0x04, 0x1b, 0xff});
        int n = dma_write(nw, 1024);
        ckv("two sectors by DMA", n, 1024);
        resv("T/C with the last byte of sector 2", result(), {0x00, 0x00, 0x00, 0x01, 0x00, 0x03, 0x02});
        ck("sector 1", eq(find(0, 1, 0, 1)->d, std::vector<uint8_t>(nw.begin(), nw.begin() + 512)));
        ck("sector 2", eq(find(0, 1, 0, 2)->d, std::vector<uint8_t>(nw.begin() + 512, nw.end())));
    }
    drv_wp = 0x2;
    {
        int n0 = P.nreq;
        cmd({0x45, 0x01, 0x00, 0x00, 0x01, 0x01, 0x01, 0x1b, 0xff});
        resv("write to a write-protected drive: NW", result(), {0x41, 0x02, 0x00, 0x00, 0x00, 0x01, 0x01});
        ckv("the image was not asked", P.nreq, n0);
    }
    drv_wp = 0;
    wr8(DOR, 0x2c);
    cmd({0x45, 0x00, 0x01, 0x00, 0x01, 0x02, 0x04, 0x1b, 0xff});
    resv("write with the motor off: not ready", result(), {0x48, 0x00, 0x00, 0x01, 0x00, 0x01, 0x02});
    wr8(DOR, 0x3c);

    printf("FORMAT A TRACK\n");
    sel_spec(true);
    cmd({0x0f, 0x00, 0x03}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    {
        int nf0 = P.nform;
        cmd({0x4d, 0x00, 0x01, 0x03, 0x2a, 0xe5});
        std::vector<uint8_t> ids = {3, 0, 3, 1,   3, 0, 1, 1,   3, 0, 2, 1};      // C H R N, interleaved
        ck("PIO: it wants the first ID byte", wait_msr(0xe0, 0xa0));
        pio_write(ids);
        resv("normal: R is the last R + 1", result(), {0x00, 0x00, 0x00, 0x03, 0x00, 0x03, 0x01});
        ckv("three sectors formatted", P.nform - nf0, 3);
        Track &t = trk[0][3 * 2 + 0];
        ckv("the track holds three sectors", t.size(), 3);
        if (t.size() < 3) t.resize(3);
        ckv("first is R 3", t[0].r, 3);
        ckv("then R 1", t[1].r, 1);
        ckv("then R 2", t[2].r, 2);
        ck("filled with E5, 256 bytes", t[0].d.size() == 256 && t[0].d[0] == 0xe5 && t[0].d[255] == 0xe5);
        ckv("only the first sector was marked first (erase the track once)", P.nfirst, 1);
        ckv("SC as given", P.sc, 3);
    }
    cmd({0x46, 0x00, 0x03, 0x00, 0x01, 0x01, 0x01, 0x1b, 0xff});
    {
        auto d = pio_read(256);
        ck("and a read gets the filler back", d.size() == 256 && d[100] == 0xe5);
        result();
    }
    sel_spec(false);
    {
        cmd({0x4d, 0x00, 0x02, 0x02, 0x2a, 0x00});
        std::vector<uint8_t> ids = {3, 0, 1, 2,   3, 0, 2, 1};   // the second ID says N = 1
        int n = dma_write(ids);
        ckv("DMA: eight ID bytes", n, 8);
        resv("done: the last ID's N", result(), {0x00, 0x00, 0x00, 0x03, 0x00, 0x03, 0x01});
        ckv("the track was rebuilt: two sectors", trk[0][3 * 2 + 0].size(), 2);
        ckv("512-byte sectors", trk[0][3 * 2 + 0][0].d.size(), 512);
        ckv("the field length is the command's N, not the ID's", trk[0][3 * 2 + 0][1].d.size(), 512);
    }
    drv_wp = 1;
    cmd({0x4d, 0x00, 0x02, 0x02, 0x2a, 0x00});
    resv("FORMAT on a write-protected disk: NW", result(), {0x40, 0x02, 0x00, 0x00, 0x00, 0x00, 0x02});
    drv_wp = 0;

    printf("READ ID\n");
    sel_spec(true);
    cmd({0x4a, 0x00});
    resv("the first ID under the head: the track just formatted", result(), {0x00, 0x00, 0x00, 0x03, 0x00, 0x01, 0x02});
    cmd({0x4a, 0x00});
    resv("the next sector", result(), {0x00, 0x00, 0x00, 0x03, 0x00, 0x02, 0x01});
    cmd({0x0f, 0x00, 0x03}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    trk[0][3 * 2 + 1].clear();
    cmd({0x4a, 0x04});
    resv("no ID mark on the track: MA and ND", result(), {0x44, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00});
    wr8(DOR, 0x2c);
    cmd({0x4a, 0x00});
    resv("motor off: not ready", result(), {0x48, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00});
    wr8(DOR, 0x3c);

    P.fail_fmt = true;
    cmd({0x4d, 0x00, 0x01, 0x01, 0x2a, 0xe5});
    pio_write({3, 0, 1, 1});
    resv("the image refuses a FORMAT sector: abnormal, MA", result(), {0x40, 0x01, 0x00, 0x03, 0x00, 0x01, 0x01});
    P.fail_fmt = false;

    printf("SCAN\n");
    cmd({0x0f, 0x00, 0x00}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    {
        // sector 1 of cylinder 0 side 0 against the same bytes
        cmd({0x51, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0x01});
        pio_write(want(0, 0, 0, 1, 2));
        resv("SCAN EQUAL hit: SH in ST2", result(), {0x00, 0x00, 0x08, 0x01, 0x00, 0x01, 0x02});
        auto w = want(0, 0, 0, 1, 2);
        w[300] ^= 0x10;
        cmd({0x51, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0x01});
        pio_write(w);
        resv("one byte different, EOT reached: SN, end of cylinder", result(), {0x40, 0x80, 0x04, 0x01, 0x00, 0x01, 0x02});
        // the host's byte is above the disk's at byte 300
        w = want(0, 0, 0, 1, 2);
        w[300] += 1;
        cmd({0x59, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0x01});
        pio_write(w);
        resv("SCAN LOW OR EQUAL: the disk is lower: satisfied, SH clear", result(), {0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x02});
        {
            auto w2 = want(0, 0, 0, 1, 2);
            w2[100] += 1; w2[200] -= 1;      // the disk is lower first, higher after
            cmd({0x59, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0x01});
            pio_write(w2);
            resv("SCAN LOW OR EQUAL: the first difference decides", result(), {0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x02});
        }
        cmd({0x5d, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0x01});
        pio_write(w);
        resv("SCAN HIGH OR EQUAL: the disk is lower: not satisfied: SN", result(), {0x40, 0x80, 0x04, 0x01, 0x00, 0x01, 0x02});
        // the second sector matches with STP = 2 starting at sector 1 (1, 3): sector 3 against sector 3's bytes
        cmd({0x51, 0x00, 0x00, 0x00, 0x01, 0x02, 0x04, 0x1b, 0x02});
        pio_write(want(0, 0, 0, 1, 2));          // sector 1 matches at once
        resv("STP = 2 hit on the first", result(), {0x00, 0x00, 0x08, 0x00, 0x00, 0x02, 0x02});
        auto w3 = want(0, 0, 0, 3, 2);
        cmd({0x51, 0x00, 0x00, 0x00, 0x01, 0x02, 0x04, 0x1b, 0x02});
        pio_write(want(0, 0, 0, 2, 2));          // not equal to sector 1; STP=2 goes to sector 3
        pio_write(w3);
        resv("STP = 2: sector 1 fails, sector 3 is compared (alternate sectors)", result(), {0x00, 0x00, 0x08, 0x00, 0x00, 0x04, 0x02});
    }
    sel_spec(false);
    {
        cmd({0x51, 0x00, 0x00, 0x00, 0x01, 0x02, 0x04, 0x1b, 0x01});
        int n = dma_write(want(0, 0, 0, 1, 2), 0);
        ckv("DMA scan: the bytes go by -DACK2", n, 512);
        resv("hit", result(), {0x00, 0x00, 0x08, 0x00, 0x00, 0x02, 0x02});
    }

    sel_spec(true);
    drv_wp = 1;
    cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    {
        auto d = pio_read(512);
        ck("a read from a write-protected disk is fine", d.size() == 512 && eq(d, want(0, 0, 0, 1, 2)));
        result();
    }
    drv_wp = 0;

    printf("a deleted sector ends a scan; controller resets\n");
    cmd({0x0f, 0x00, 0x01}); for (int i = 0; i < 400 && !top->irq; i++) run(1); cmd({0x08}); result();
    sel_spec(true);
    find(0, 1, 0, 2)->del = true;
    {
        cmd({0x51, 0x00, 0x01, 0x00, 0x02, 0x02, 0x04, 0x1b, 0x01});
        pio_write(want(0, 1, 0, 2, 2));
        resv("a deleted mark in a scan: CM set, the command ends", result(), {0x00, 0x00, 0x40, 0x01, 0x00, 0x03, 0x02});
    }
    cmd({0x46, 0x00, 0x01, 0x00, 0x01, 0x02, 0x04, 0x1b, 0xff});
    ck("a transfer starts", wait_msr(0x20, 0x20));
    wr8(DOR, 0x38);              // reset the 765 (bit 2 = 0) in the middle of it
    ckv("in reset: MSR reads 00", rd8(MSR), 0x00);
    ck("busy cleared", !top->busy);
    ck("no request left for the image", !top->fd_cmd_valid);
    wr8(DOR, 0x3c);
    ckv("out of reset: idle", rd8(MSR), 0x80);
    ck("the poll interrupts again", top->irq);
    drain_sense();
    sel_spec(true);
    cmd({0x46, 0x00, 0x01, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    {
        auto d = pio_read(512);
        ck("the drive kept its head position over a 765 reset (cylinder 1)", d.size() == 512 && eq(d, find(0, 1, 0, 1)->d));
        result();
    }
    cmd({0x46, 0x00, 0x01, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    ck("a transfer starts", wait_msr(0x20, 0x20));
    top->rst = 1; run(2); top->rst = 0; run(2);
    ckv("RESET DRV: DOR cleared, 765 in reset", rd8(MSR), 0x00);
    ckv("DOR", top->dor, 0);
    wr8(DOR, 0x1c);
    drain_sense();
    cmd({0x04, 0x00});
    resv("after RESET DRV the head is at track 0", result(), {0x38});

    printf("a 765 reset with a request pending\n");
    P.drop_ack = true; P.acked = false;
    sel_spec(true);
    cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    run(20);
    ck("the request is up (the image is dead)", top->fd_cmd_valid);
    wr8(DOR, 0x18);
    run(2);
    ck("a reset withdraws it", !top->fd_cmd_valid);
    wr8(DOR, 0x1c);
    P.drop_ack = false;
    drain_sense();

    printf("a slow image\n");
    sel_spec(true);
    P.stall = 3;
    cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x1b, 0xff});
    {
        auto d = pio_read(512, 200000);
        ck("PIO read from an image that stalls between bytes", eq(d, want(0, 0, 0, 1, 2)));
        result();
    }
    sel_spec(false);
    {
        cmd({0x46, 0x00, 0x00, 0x00, 0x01, 0x02, 0x04, 0x1b, 0xff});
        auto d = dma_read(512, 512);
        ck("and by DMA", eq(d, want(0, 0, 0, 1, 2)));
        result();
    }
    P.stall = 0;

    printf("\n%d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
