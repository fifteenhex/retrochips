// tb_wd1770.cpp - the core built as the WD1770 (WD1770 = 1).
//
//     make check-wd1770
//
// The one difference the documents give (p. 48 stepping-rate table; p. 71
// "Follow on devices": the WD1772 is the WD1770 "except for increased
// stepping rates"): r1r0 = 00, 01, 10, 11 are 6, 12, 20 and 30 ms. Each
// rate is checked by a three-step seek; then a read sector shows the rest
// of the part is the same core.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vwd1772.h"
#include "verilated.h"
#include "wd1772_drive.h"
#include <cstdio>

static Vwd1772 *top;
static Drive drv;
static int fails, checks;

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void clk() {
    drv.drive_pins(top->mo);
    top->rd_n = drv.rd_n; top->ip_n = drv.ip_n; top->tr00_n = drv.tr00_n; top->wprt_n = drv.wprt_n;
    top->dden_n = 0;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    drv.observe(top->mo, top->step, top->dirc, top->wg, top->wd);
}
static int rreg(int a) {
    top->addr = a; top->rd = 1; top->eval();
    int v = top->dout;
    clk(); top->rd_end = 1; clk(); top->rd_end = 0; top->rd = 0;
    return v;
}
static void wreg(int a, int v) {
    top->addr = a; top->din = v;
    top->wr_begin = 1; clk(); top->wr_begin = 0; clk();
    top->wr_end = 1; clk(); top->wr_end = 0;
}
static void wait_intrq(long limit) {
    for (long i = 0; i < limit && !top->intrq; i++) {
        if (top->drq) rreg(3); else clk();
    }
}
static const long MS = 8000;

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vwd1772;
    top->tick = 1;
    drv.track_bytes = 1200; drv.cyl = 0;
    top->rst = 1; clk(); clk(); top->rst = 0; clk();

    printf("WD1770 stepping rates (p. 48)\n");
    const long ms[4] = {6, 12, 20, 30};
    int target = 3;
    for (int r = 0; r < 4; r++) {
        drv.step_times.clear();
        wreg(3, target);
        wreg(0, 0x18 | r);              // seek, h = 1, V = 0
        wait_intrq(400 * MS);
        rreg(0);
        bool ok = drv.step_times.size() == 3;
        for (size_t i = 1; i < drv.step_times.size(); i++) {
            long d = drv.step_times[i] - drv.step_times[i - 1];
            if (d < ms[r] * MS || d > ms[r] * MS + 8) ok = false;
        }
        char b[80];
        snprintf(b, sizeof b, "r1r0 = %d%d: three pulses %ld ms apart", r >> 1, r & 1, ms[r]);
        ck(b, ok);
        target = target == 3 ? 0 : 3;
    }

    printf("the rest is the WD1772's core\n");
    {
        std::vector<SecSpec> v(1);
        v[0].track = 3; v[0].side = 0; v[0].sector = 1; v[0].len = 0; v[0].data = pattern(128, 3);
        drv.trk[3] = format_track(true, v, 1200);
        wreg(3, 3); wreg(0, 0x18); wait_intrq(400 * MS); rreg(0);
        wreg(2, 1);
        wreg(0, 0x88);
        std::vector<uint8_t> got;
        for (long i = 0; i < 400 * MS && !top->intrq; i++) {
            if (top->drq) got.push_back(rreg(3)); else clk();
        }
        int s = rreg(0);
        ck("read sector", got == v[0].data && (s & 0x1c) == 0);
    }

    printf("tb_wd1770: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
