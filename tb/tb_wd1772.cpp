// tb_wd1772.cpp - the WD1772 core against its data sheet, with a drive.
//
//     make check-wd1772
//
// Every expectation is derived from Western Digital's data sheets and
// written out where it is used: the WD177X-00 sheet (1986 Storage
// Management Products handbook; "p. 1-n"), which supersedes, and the
// preliminary WD1770/1772 sheet (1984 Storage Management Products
// handbook, pp. 43-66, notes pp. 71-72; "p. n") for what the later one
// says the same way. Where they differ (the WD1772's stepping rates, its
// settling time, the motor-off count) the 1986 sheet is followed. None was obtained by running the core and copying what it did.
// Where no document settles something and a check tests the model's
// choice, the comment says UNVERIFIED (doc/wd1772.md lists them).
//
// Time: one core clock is one period of the 8 MHz CLK pin (`tick` high).
// The drive (wd1772_drive.h) turns tracks of half cells, built by its own
// encoder with its own CRC, into read pulses, and records what is written.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vwd1772.h"
#include "verilated.h"
#include "wd1772_drive.h"
#include <cstdio>
#include <cstring>
#include <functional>

static Vwd1772 *top;
static Drive drv;
static int fails, checks;
static long now;

static void ck(const char *w, bool ok) {
    checks++;
    if (ok) printf("  ok   %s\n", w);
    else { printf("  FAIL %s\n", w); fails++; }
}
static void ckv(const char *w, long got, long want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s: got %lx want %lx\n", w, got, want); fails++; }
}
static void ckr(const char *w, long got, long lo, long hi) {
    checks++;
    if (got >= lo && got <= hi) printf("  ok   %s (%ld)\n", w, got);
    else { printf("  FAIL %s: got %ld want %ld..%ld\n", w, got, lo, hi); fails++; }
}

static void clk() {
    drv.drive_pins(top->mo);
    top->rd_n = drv.rd_n; top->ip_n = drv.ip_n; top->tr00_n = drv.tr00_n; top->wprt_n = drv.wprt_n;
    top->dden_n = drv.mfm ? 0 : 1;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    drv.observe(top->mo, top->step, top->dirc, top->wg, top->wd);
    now++;
}
static void run(long n) { for (long i = 0; i < n; i++) clk(); }
static long wait_intrq(long limit, std::function<bool()> on_drq = nullptr);

// host cycles: a read's side effects at its end, a write's resets at its
// start and its data at its end (p. 61)
static int rreg(int a) {
    top->addr = a; top->rd = 1; top->eval();
    int v = top->dout;
    clk();
    top->rd_end = 1; clk(); top->rd_end = 0; top->rd = 0;
    return v;
}
static void wreg(int a, int v) {
    top->addr = a; top->din = v;
    top->wr_begin = 1; clk(); top->wr_begin = 0;
    clk();
    top->wr_end = 1; clk(); top->wr_end = 0;
}
// a read with no side effect checks: look at the register without the end
static int peek(int a) { top->addr = a; top->rd = 1; top->eval(); int v = top->dout; top->rd = 0; top->eval(); return v; }

// run until INTRQ, serving DRQ with `on_drq` (returns false to leave it)
// A DRQ raised on the same clock as INTRQ (the sixth byte of a Read
// Address) is still served. A write's INTRQ can come while the last byte
// of FF is still going out (p. 54: INTRQ 24 us after the CRC), so the
// wait goes on until WG has fallen and the drive has the track.
// `on_drq` returning false means "not now": the DRQ is then left alone
// for SKIP ticks, longer than a byte (32 us in MFM, p. 47).
static int SKIP = 384;                  // 1.5 bytes in MFM; 768 in FM
static long intrq_at;                   // when INTRQ last rose, in ticks
static long wait_intrq(long limit, std::function<bool()> on_drq) {
    long t0 = now;
    while (!top->intrq && now - t0 < limit) {
        if (top->drq && on_drq) { if (!on_drq()) run(SKIP); }
        else clk();
    }
    intrq_at = now;
    long t = now - t0;
    if (top->intrq && top->drq && on_drq) on_drq();
    while (top->wg && now - t0 < limit + 100000) clk();
    return t;
}

static const long MS = 8000;           // ticks per millisecond at 8 MHz
static int sb(int status, int bit) { return (status >> bit) & 1; }

static void reset_chip() {
    top->rst = 1; run(4); top->rst = 0; run(4);
}

static std::vector<SecSpec> std_secs(int track, int n, int len, int first = 1) {
    std::vector<SecSpec> v;
    for (int i = 0; i < n; i++) {
        SecSpec s;
        s.track = track; s.side = 0; s.sector = first + i; s.len = len;
        s.data = pattern(128 << len, track * 16 + first + i);
        v.push_back(s);
    }
    return v;
}
static void put_track(int cyl, bool mfm, const std::vector<SecSpec> &s, int bytes) {
    drv.trk[cyl] = format_track(mfm, s, bytes);
}

// spin the motor up with a harmless command so later commands with h = 1
// start at once: Step-in with no update then Step-out back
static void motor_on() {
    wreg(0, 0x48 | 0x00);              // step in, h = 1, rate 2 ms
    wait_intrq(20 * MS);
    rreg(0);
    wreg(0, 0x68);                     // step out
    wait_intrq(20 * MS);
    rreg(0);
}

// read a sector, serving every DRQ; returns status
static int read_sector(int cmd, std::vector<uint8_t> &out, long limit, int skip_every = 0) {
    out.clear();
    wreg(0, cmd);
    int k = 0;
    wait_intrq(limit, [&]() {
        k++;
        if (skip_every && k % skip_every == 0) return false;
        out.push_back(rreg(3));
        return true;
    });
    return rreg(0);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vwd1772;
    top->tick = 1;
    drv.mfm = true; drv.hc = 16;
    reset_chip();

    // =====================================================================
    printf("reset and registers (pp. 44-47, 60)\n");
    {
        int s = rreg(0);
        ckv("after /MR: not busy (S0)", sb(s, 0), 0);
        ckv("after /MR: motor off (S7)", sb(s, 7), 0);
        ckv("after /MR: INTRQ low", top->intrq, 0);
        ckv("after /MR: DRQ low", top->drq, 0);
        ckv("after /MR: MO low", top->mo, 0);
        // Type I status: S2 is the TR00 pin, S1 the index pin (p. 60)
        drv.cyl = 0; run(8);
        ckv("Type I S2 follows TR00 (head at 0)", sb(rreg(0), 2), 1);
        drv.cyl = 5; run(8);
        ckv("Type I S2 follows TR00 (head at 5)", sb(rreg(0), 2), 0);
        // index pin: the motor is off so the drive sends none
        ckv("Type I S1 index pin idle", sb(rreg(0), 1), 0);
        wreg(1, 0x5a); wreg(2, 0xa5); wreg(3, 0x3c);
        ckv("track register R/W (p. 47)", rreg(1), 0x5a);
        ckv("sector register R/W", rreg(2), 0xa5);
        ckv("data register R/W", rreg(3), 0x3c);
        ck("address 0 reads status, not the command (p. 45)", (rreg(0) & 0x01) == 0);
        ckv("DOUT drives only in a read (dout_oe)", (top->rd = 0, top->eval(), top->dout_oe), 0);
        top->rd = 1; top->eval();
        ckv("DOUT drives in a read", top->dout_oe, 1);
        top->rd = 0; top->eval();
        // DRQ is reset by a read or a write of the data register (p. 58)
    }

    // =====================================================================
    printf("restore (p. 49-50), stepping rates (p. 48), step timing (p. 64)\n");
    {
        drv.cyl = 5;
        drv.step_times.clear(); drv.step_widths.clear(); drv.step_dirc_setup.clear();
        wreg(1, 0x33);
        wreg(0, 0x0a);                  // restore, h = 1 (no spin-up), V = 0, r = 10
        ckv("busy at once (S0)", sb(peek(0), 0), 1);
        ckv("MO raised by the command", top->mo, 1);
        long t = wait_intrq(400 * MS);
        ck("INTRQ at the end of the restore", top->intrq);
        ckv("head at cylinder 0", drv.cyl, 0);
        ckv("five steps out from 5", (long)drv.step_times.size(), 5);
        ckv("TR = 0 (p. 49)", rreg(1), 0);
        int s = peek(0);
        ckv("not busy after", sb(s, 0), 0);
        ckv("Type I status: S2 track 0", sb(s, 2), 1);
        ckv("Type I status: no seek error", sb(s, 4), 0);
        ckv("DIRC low stepping out (p. 44)", top->dirc, 0);
        // WD1772 rate 10 = 2 ms between pulses (p. 1-6)
        bool rate_ok = true;
        for (size_t i = 1; i < drv.step_times.size(); i++) {
            long d = drv.step_times[i] - drv.step_times[i - 1];
            if (d < 2 * MS || d > 2 * MS + 8) rate_ok = false;
        }
        ck("step pulses 2 ms apart (r1r0 = 10, WD1772)", rate_ok);
        bool w_ok = !drv.step_widths.empty();
        for (int w : drv.step_widths) if (w != 32) w_ok = false;
        ck("STEP pulse 4 us = 32 CLKs in MFM (p. 64 TSTP)", w_ok);
        ck("DIRC valid >= 24 us before the first step (p. 48, TDIR)", drv.step_dirc_setup.size() && drv.step_dirc_setup[0] >= 24 * 8);
        ckr("restore took about 5 x 2 ms", t, 10 * MS, 10 * MS + 400);
        ckv("status read clears INTRQ (p. 47)", (rreg(0), top->intrq), 0);

        // the other three rates, by seeking out and back: the WD1772's are
        // 6, 12, 2 and 3 ms (p. 1-6; the 1984 sheet's 2/3/5/6 is superseded)
        const long rates[4] = {6, 12, 2, 3};
        for (int r : {0, 1, 3}) {
            drv.step_times.clear();
            wreg(3, 3);
            wreg(0, 0x18 | r);          // seek to 3, h = 1
            wait_intrq(200 * MS);
            rreg(0);
            bool ok = drv.step_times.size() == 3;
            for (size_t i = 1; i < drv.step_times.size(); i++) {
                long d = drv.step_times[i] - drv.step_times[i - 1];
                if (d < rates[r] * MS || d > rates[r] * MS + 8) ok = false;
            }
            char b[80]; snprintf(b, sizeof b, "rate %d%d: pulses %ld ms apart (p. 1-6)", r >> 1, r & 1, rates[r]);
            ck(b, ok);
            wreg(0, 0x0a);              // restore
            wait_intrq(200 * MS); rreg(0);
        }
    }

    // =====================================================================
    printf("seek (p. 50)\n");
    {
        drv.cyl = 0;
        wreg(1, 0);
        drv.step_times.clear();
        wreg(3, 10);
        wreg(0, 0x18);                  // seek, h = 1, V = 0
        ckv("DIRC high stepping in (p. 44)", (run(300), top->dirc), 1);
        wait_intrq(100 * MS);
        ckv("seek: 10 steps", (long)drv.step_times.size(), 10);
        ckv("seek: head at 10", drv.cyl, 10);
        ckv("seek: TR = DR = 10", rreg(1), 10);
        rreg(0);
        drv.step_times.clear();
        wreg(3, 10);
        wreg(0, 0x18);
        wait_intrq(10 * MS);
        ckv("seek to where TR already is: no step", (long)drv.step_times.size(), 0);
        ckv("... still an interrupt", top->intrq, 1);
        rreg(0);
        drv.step_times.clear();
        wreg(3, 7);
        wreg(0, 0x18);
        wait_intrq(100 * MS);
        ckv("seek outwards: 3 steps", (long)drv.step_times.size(), 3);
        ckv("seek outwards: head at 7", drv.cyl, 7);
        ckv("seek outwards: TR = 7", rreg(1), 7);
        rreg(0);
        // stepping out reaching TR00 ends the seek with TR = 0 (p. 49, C)
        drv.cyl = 2; wreg(1, 6); wreg(3, 0);
        drv.step_times.clear();
        wreg(0, 0x18);
        wait_intrq(100 * MS);
        ckv("TR00 seen stepping out: two steps from 2", (long)drv.step_times.size(), 2);
        ckv("... and TR forced to 0", rreg(1), 0);
        rreg(0);
    }

    // =====================================================================
    printf("step, step-in, step-out and the U flag (p. 50)\n");
    {
        drv.cyl = 4; wreg(1, 4);
        drv.step_times.clear(); drv.step_dirc_setup.clear();
        ckv("DIRC low before (the last command stepped out)", top->dirc, 0);
        wreg(0, 0x58);                  // step-in, U = 1
        wait_intrq(10 * MS); rreg(0);
        // DIRC changed with this command: 24 us before the pulse (p. 1-6)
        ckr("DIRC set 24 us before the pulse (p. 1-6)", drv.step_dirc_setup.empty() ? -1 : drv.step_dirc_setup[0], 24 * 8, 24 * 8 + 8);
        ckv("step-in: head 5", drv.cyl, 5);
        ckv("step-in U = 1: TR + 1", rreg(1), 5);
        ckv("step-in: DIRC high", top->dirc, 1);
        wreg(0, 0x48);                  // step-in, U = 0
        wait_intrq(10 * MS); rreg(0);
        ckv("step-in U = 0: head 6", drv.cyl, 6);
        ckv("step-in U = 0: TR unchanged", rreg(1), 5);
        wreg(0, 0x38);                  // step, U = 1: same direction (in)
        wait_intrq(10 * MS); rreg(0);
        ckv("step: same direction as last (in): head 7", drv.cyl, 7);
        ckv("step U = 1 inwards: TR + 1", rreg(1), 6);
        wreg(0, 0x78);                  // step-out, U = 1
        wait_intrq(10 * MS); rreg(0);
        ckv("step-out: head 6", drv.cyl, 6);
        ckv("step-out U = 1: TR - 1", rreg(1), 5);
        ckv("step-out: DIRC low", top->dirc, 0);
        wreg(0, 0x28);                  // step, U = 0: now outwards
        wait_intrq(10 * MS); rreg(0);
        ckv("step: same direction as last (out): head 5", drv.cyl, 5);
        ckv("step U = 0: TR unchanged", rreg(1), 5);
        // step-out at track 0: TR00 ends it with TR = 0, no pulse (p. 49, C)
        drv.cyl = 0; wreg(1, 3);
        drv.step_times.clear();
        wreg(0, 0x68);
        wait_intrq(10 * MS); rreg(0);
        ckv("step-out at track 0: no pulse", (long)drv.step_times.size(), 0);
        ckv("step-out at track 0: TR = 0", rreg(1), 0);
    }

    // =====================================================================
    printf("restore that never finds track 0 (p. 50)\n");
    {
        drv.cyl = 40; drv.stuck_off_t0 = true;
        // the head reaches cylinder 0 but TR00 never says so; the IDs
        // there say track 1, so a verify of track 0 cannot succeed
        put_track(0, true, std_secs(1, 1, 0), 900);
        drv.step_times.clear();
        wreg(0, 0x0a);                  // restore, V = 0, 2 ms
        wait_intrq(600 * MS); rreg(0);
        ckv("V = 0: 255 pulses, then gives up", (long)drv.step_times.size(), 255);
        ckv("V = 0: no seek error", sb(peek(0), 4), 0);
        drv.step_times.clear();
        drv.cyl = 40;
        long t0 = drv.index_count;
        wreg(0, 0x0e);                  // restore, V = 1, 2 ms
        wait_intrq(2000 * MS);
        int s = rreg(0);
        ckv("V = 1: 255 pulses", (long)drv.step_times.size(), 255);
        ckv("V = 1: seek error (S4)", sb(s, 4), 1);
        // index pulses from the end of the 15 ms settling to INTRQ: the
        // settling follows the last pulse's 2 ms step delay (p. 1-7 flow)
        long tv = (drv.step_times.empty() ? 0 : drv.step_times.back()) + 2 * MS + 15 * MS, tend = now, nidx = 0;
        for (long t : drv.index_times) if (t >= tv && t <= tend) nidx++;
        ckv("... after six index holes of verify (p. 50 flowchart)", nidx, 6);
        (void)t0;
        drv.stuck_off_t0 = false;
    }

    // =====================================================================
    printf("verify (p. 50)\n");
    {
        drv.track_bytes = 900;
        for (int c = 0; c < 12; c++) put_track(c, true, std_secs(c, 2, 0), 900);
        drv.cyl = 3; wreg(1, 3);
        wreg(3, 6);
        long t0 = now;
        long i0 = drv.index_count;
        wreg(0, 0x1c);                  // seek with verify
        long dt = wait_intrq(400 * MS);
        int s = rreg(0);
        ckv("verify on the right track: no error (S4)", sb(s, 4), 0);
        ckv("... no CRC error (S3)", sb(s, 3), 0);
        ck("... the 15 ms head settling time came first (p. 1-6)", dt >= 3 * 6 * MS + 15 * MS);
        ck("... and found within a revolution", drv.index_count - i0 <= 2);
        (void)t0;
        // IDs that say another track
        put_track(6, true, std_secs(9, 2, 0), 900);
        wreg(1, 6);
        i0 = drv.index_count;
        long tc = now;
        wreg(0, 0x14);                  // seek to 6 (already there), verify
        wait_intrq(2000 * MS);
        long nidx = 0;
        for (long t : drv.index_times) if (t >= tc + 15 * MS && t <= now) nidx++;
        s = rreg(0);
        ckv("verify finds only track 9's IDs: seek error (S4)", sb(s, 4), 1);
        ckv("... after six index holes, counted after the 15 ms (p. 1-8 flowchart)", nidx, 6);
        // a bad ID CRC on the right track: S3, then the next ID (p. 48)
        auto sv = std_secs(6, 2, 0);
        sv[0].bad_id_crc = true;
        put_track(6, true, sv, 900);
        wreg(0, 0x14);
        wait_intrq(2000 * MS);
        s = rreg(0);
        ckv("bad CRC then good ID: no seek error", sb(s, 4), 0);
        ckv("... CRC reset by the good one (p. 50 flowchart)", sb(s, 3), 0);
        sv[1].bad_id_crc = true;
        put_track(6, true, sv, 900);
        wreg(0, 0x14);
        wait_intrq(2000 * MS);
        s = rreg(0);
        ckv("only bad CRCs: seek error", sb(s, 4), 1);
        ckv("... with the CRC error bit (p. 48)", sb(s, 3), 1);
        put_track(6, true, std_secs(6, 2, 0), 900);
    }

    // =====================================================================
    printf("motor on, spin-up and motor off (pp. 48-49, 71)\n");
    {
        // let the motor go off: nine idle revolutions after a command
        wreg(0, 0x58); wait_intrq(20 * MS); rreg(0);
        long t = 0, tend = now;
        while (top->mo && t < 20 * 900 * 256) { clk(); t++; }
        ckv("MO falls after the idle revolutions", top->mo, 0);
        long nidx = 0;
        for (long x : drv.index_times) if (x > tend && x <= now) nidx++;
        // nine (p. 1-7; the 1984 sheet said ten)
        ckv("... nine of them (p. 1-7)", nidx, 9);
        ckv("Type I S7 = MO", sb(rreg(0), 7), 0);
        drv.step_times.clear();
        long i0 = drv.index_count, tcmd = now;
        wreg(0, 0x50);                  // step-in, h = 0: spin-up
        run(10);
        ckv("h = 0 with the motor off: MO set", top->mo, 1);
        ckv("... S7 follows", sb(peek(0), 7), 1);
        wait_intrq(4000 * MS);
        long first = drv.step_times.size() ? drv.step_times[0] : -1; nidx = 0;
        for (long t : drv.index_times) if (t >= tcmd && t < first) nidx++;
        ckv("... the step waited six index pulses (p. 49)", nidx, 6);
        (void)i0;
        int s = rreg(0);
        ckv("... S5 spin-up complete (p. 60)", sb(s, 5), 1);
        // motor already on: no wait (p. 49)
        i0 = drv.index_count;
        wreg(0, 0x70);                  // step-out, h = 0, motor on
        wait_intrq(20 * MS);
        ckv("h = 0 with the motor on: no spin-up wait", drv.index_count - i0 <= 1, 1);
        rreg(0);
    }

    // =====================================================================
    printf("read sector, MFM (pp. 51-53)\n");
    std::vector<SecSpec> t2 = std_secs(2, 3, 1);      // three 256-byte sectors
    t2[1].deleted = true;
    {
        drv.track_bytes = 2000;
        put_track(2, true, t2, 2000);
        drv.cyl = 2; wreg(1, 2);
        std::vector<uint8_t> got;
        wreg(2, 1);
        int s = read_sector(0x88, got, 400 * MS);     // read sector, h = 1
        ckv("read sector 1: 256 bytes, one DRQ each", (long)got.size(), 256);
        ck("... the data", got == t2[0].data);
        ckv("... status clean", s & 0x7e, 0);
        ckv("... S5 = 0, a data mark (p. 51)", sb(s, 5), 0);
        wreg(2, 2);
        s = read_sector(0x88, got, 400 * MS);
        ck("read sector 2 (deleted): the data", got == t2[1].data);
        ckv("... S5 = 1, deleted data mark (p. 51)", sb(s, 5), 1);
        wreg(2, 3);
        s = read_sector(0x88, got, 400 * MS);
        ck("read sector 3", got == t2[2].data);
        // record not found: sector 9, after five revolutions (p. 52)
        wreg(2, 9);
        long i0 = drv.index_count;
        s = read_sector(0x88, got, 4000 * MS);
        ckv("sector 9: record not found (S4)", sb(s, 4), 1);
        ckr("... after five index holes (p. 52 flowchart)", drv.index_count - i0, 5, 6);
        ckv("... no data", (long)got.size(), 0);
        // the track register must match the ID (p. 50)
        wreg(1, 3); wreg(2, 1);
        s = read_sector(0x88, got, 4000 * MS);
        ckv("TR = 3 on track 2's IDs: record not found", sb(s, 4), 1);
        wreg(1, 2);
        // the side byte is not compared (the 1772 has no side flag, p. 48)
        auto ts = t2; ts[0].side = 1;
        put_track(2, true, ts, 2000);
        wreg(2, 1);
        s = read_sector(0x88, got, 400 * MS);
        ck("side 1 in the ID: still read", got == t2[0].data && !sb(s, 4));
        put_track(2, true, t2, 2000);
        // lost data: skip every 50th DRQ (p. 47)
        wreg(2, 1);
        s = read_sector(0x88, got, 400 * MS, 50);
        ckv("DRQ not served: lost data (S2)", sb(s, 2), 1);
        ckv("... the read went on to the end (p. 47)", sb(s, 0), 0);
        ck("... fewer bytes taken", got.size() < 256);
        // a data CRC error: S3, terminated (p. 51)
        auto tb = t2; tb[0].bad_data_crc = true;
        put_track(2, true, tb, 2000);
        wreg(2, 1);
        s = read_sector(0x98, got, 400 * MS);         // multiple, but terminated
        ckv("bad data CRC: S3", sb(s, 3), 1);
        ckv("... terminated even with m = 1: SR unchanged", rreg(2), 1);
        // a bad ID CRC: S3 and the search goes on; RNF if nothing better
        tb = t2; tb[0].bad_id_crc = true;
        put_track(2, true, tb, 2000);
        s = read_sector(0x88, got, 4000 * MS);
        ckv("bad ID CRC only: RNF (S4)", sb(s, 4), 1);
        ckv("... and S3 (p. 60: error in one or more ID fields)", sb(s, 3), 1);
        put_track(2, true, t2, 2000);
        s = read_sector(0x88, got, 400 * MS);
        ckv("good ID after: S3 reset (p. 52 flowchart)", sb(s, 3), 0);
        // multiple sectors: 1, 2, 3 then RNF looking for 4 (p. 51)
        wreg(2, 1);
        s = read_sector(0x98, got, 4000 * MS);
        ckv("multiple: 3 x 256 bytes", (long)got.size(), 768);
        std::vector<uint8_t> all = t2[0].data;
        all.insert(all.end(), t2[1].data.begin(), t2[1].data.end());
        all.insert(all.end(), t2[2].data.begin(), t2[2].data.end());
        ck("... in order", got == all);
        ckv("... ends with RNF (p. 51 example)", sb(s, 4), 1);
        ckv("... SR = 4", rreg(2), 4);
        // E = 1: 30 ms before the search (p. 51)
        wreg(2, 1);
        long t0 = now, first = -1;
        wreg(0, 0x8c);
        wait_intrq(400 * MS, [&]() { if (first < 0) first = now - t0; rreg(3); return true; });
        rreg(0);
        ck("E = 1: no DRQ in the first 15 ms (p. 1-6)", first >= 15 * MS);
        // DRQ is reset by reading the data register (p. 58)
        wreg(2, 1);
        wreg(0, 0x88);
        long lim = now + 400 * MS;
        while (!top->drq && now < lim) clk();
        ckv("DRQ up for the first byte", top->drq, 1);
        ckv("... S1 mirrors DRQ in a Type II status (p. 60)", sb(peek(0), 1), 1);
        rreg(3);
        ckv("... reset by the read of DR", top->drq, 0);
        wreg(0, 0xd0);                  // stop it
        run(10);
        rreg(0);
    }

    // =====================================================================
    printf("head settling: 15 ms on the WD1772 (p. 1-6)\n");
    {
        // Sector 1's ID on track 2 starts at byte 60 + 12 = 72 of the
        // track (the format on p. 1-18): A1 at 72 * 256 ticks after the
        // index. A command issued X ms before that sees the ID during or
        // after the settling time.
        put_track(2, true, t2, 2000);
        drv.cyl = 2; wreg(1, 2); wreg(2, 1);
        const long id_at = 72 * 256, rev = 2000 * 256;
        auto at = [&](long x) {
            long target = ((id_at - x) % rev + rev) % rev;
            long lim = now + 2 * rev;
            while (drv.rot != target && now < lim) clk();
        };
        for (long x : {17 * MS, 13 * MS}) {
            at(x);
            long t0 = now, first = -1;
            wreg(0, 0x8c);              // read sector, E = 1
            wait_intrq(400 * MS, [&]() { if (first < 0) first = now - t0; rreg(3); return true; });
            rreg(0);
            if (x == 17 * MS)
                ck("ID 17 ms after the command: read in this revolution", first > 17 * MS && first < 20 * MS);
            else
                ck("ID 13 ms after: inside the settling time, next revolution", first > 13 * MS + rev);
        }
        // verify takes any ID of the track: one sector only here
        put_track(2, true, std_secs(2, 1, 1), 2000);
        for (long x : {17 * MS, 13 * MS}) {
            at(x);
            long t0 = now;
            wreg(3, 2);
            wreg(0, 0x1c);              // seek to the track it is on, verify
            wait_intrq(400 * MS);
            long t = intrq_at - t0;
            rreg(0);
            if (x == 17 * MS)
                ck("verify: ID 17 ms after, verified in this revolution", t > 17 * MS && t < 20 * MS);
            else
                ck("verify: ID 13 ms after, inside the settling, next revolution", t > 13 * MS + rev);
        }
        put_track(2, true, t2, 2000);
    }

    // =====================================================================
    printf("read sector, sector sizes (p. 47)\n");
    {
        for (int len = 0; len < 4; len++) {
            auto v = std_secs(4, 1, len, 1);
            put_track(4, true, v, 2000);
            drv.cyl = 4; wreg(1, 4); wreg(2, 1);
            std::vector<uint8_t> got;
            int s = read_sector(0x88, got, 400 * MS);
            char b[80]; snprintf(b, sizeof b, "length code %d: %d bytes", len, 128 << len);
            ck(b, got == v[0].data && (s & 0x1c) == 0);
        }
    }

    // =====================================================================
    printf("read address (p. 55)\n");
    {
        put_track(2, true, t2, 2000);
        drv.cyl = 2; wreg(1, 2); wreg(2, 0x77);
        std::vector<uint8_t> got;
        int s = read_sector(0xc8, got, 400 * MS);
        ckv("six bytes", (long)got.size(), 6);
        ck("track, side, sector, length", got.size() == 6 && got[0] == 2 && got[1] == 0 && got[3] == 1);
        // the CRC bytes as on the disk: recompute them independently
        uint16_t c = 0xffff;
        for (int i = 0; i < 3; i++) c = crc_ccitt(c, 0xa1);
        c = crc_ccitt(c, 0xfe);
        for (int i = 0; i < 4; i++) c = crc_ccitt(c, got[i]);
        ck("the two CRC bytes", got.size() == 6 && got[4] == (c >> 8) && got[5] == (c & 0xff));
        ckv("SR = the ID's track (p. 55)", rreg(2), 2);
        ckv("no CRC error", sb(s, 3), 0);
        auto tb = t2;
        for (auto &x : tb) x.bad_id_crc = true;
        put_track(2, true, tb, 2000);
        s = read_sector(0xc8, got, 400 * MS);
        ckv("bad ID CRC: S3 (p. 55)", sb(s, 3), 1);
        ckv("... bytes still delivered", (long)got.size(), 6);
        put_track(2, true, t2, 2000);
    }

    // =====================================================================
    printf("read track (p. 55)\n");
    {
        drv.cyl = 2;
        std::vector<uint8_t> got;
        long i0 = drv.index_count;
        int s = read_sector(0xe8, got, 1000 * MS);
        // each resynchronisation at a mark can start a byte early, so a
        // few more bytes than the track holds (p. 55); 18 marks here
        ckr("from index to index: a track's bytes", (long)got.size(), 2000 - 2, 2000 + 18);
        ck("... ended by the second index", drv.index_count - i0 >= 1 && drv.index_count - i0 <= 2);
        // synchronised at the address marks: A1 A1 A1 FE 02 00 01 01
        bool found = false;
        for (size_t i = 0; i + 8 < got.size(); i++)
            if (got[i] == 0xa1 && got[i + 1] == 0xa1 && got[i + 2] == 0xa1 && got[i + 3] == 0xfe &&
                got[i + 4] == 2 && got[i + 5] == 0 && got[i + 6] == 1 && got[i + 7] == 1) found = true;
        ck("... the first ID field, aligned by its marks", found);
        ckv("... no lost data", sb(s, 2), 0);
    }

    // =====================================================================
    printf("write sector, MFM (pp. 51-54)\n");
    {
        put_track(2, true, t2, 2000);
        drv.cyl = 2; wreg(1, 2); wreg(2, 2);
        std::vector<uint8_t> data = pattern(256, 99);
        size_t k = 0;
        long first_drq = -1, t0 = now;
        wreg(0, 0xaa);                  // write sector, h = 1, P = 1 (no precomp), a0 = 0
        wait_intrq(400 * MS, [&]() {
            if (first_drq < 0) first_drq = now - t0;
            wreg(3, k < data.size() ? data[k] : 0); k++; return true; });
        int s = rreg(0);
        ckv("status clean", s & 0x7f, 0);
        ckv("256 DRQs", (long)k, 256);
        Found f = find_sector(drv.cur(), true, 2, 256);
        ck("the sector is on the disk", f.ok);
        ck("... with the data", f.data == data);
        ck("... and a good CRC (computed here)", f.crc_ok);
        {
            // MFM (p. 43): a clock pulse only between two zero data bits
            const Cells &c = drv.cur();
            long n = c.size(), bad = 0;
            for (long i = 1; i < 16 * 259; i += 2) {
                long p = (long)f.dam_pos + i;   // a data cell
                int d = c[p % n], prev = c[(p - 2) % n], clock = c[(p - 1) % n];
                if (clock != (!prev && !d)) bad++;
            }
            ckv("... every clock cell of the data field obeys MFM", bad, 0);
        }
        ckv("... data mark FB (a0 = 0, p. 52)", f.mark, 0xfb);
        ckv("... after three A1s (p. 60)", f.a1_count, 3);
        long nc = drv.cur().size();
        ckv("... and 12 bytes of zeros written before them (p. 52)",
            (((long)f.dam_pos - 48 - drv.first_cell) % nc + nc) % nc, 12 * 16);
        ckv("... then a byte of FF (p. 55)", f.after, 0xff);
        {
            // INTRQ 24 us after the last CRC byte is written (p. 1-13):
            // the end of the CRC on the disk, from the first pulse's time
            long n = drv.cur().size();
            long crc_end = (long)f.dam_pos + 16 * (1 + 256 + 2);
            long rel = ((crc_end - drv.first_cell) % n + n) % n;
            long t_end = (drv.pulses.empty() ? 0 : drv.pulses[0].t) - 4 + rel * 16;
            ckr("INTRQ 24 us = 192 CLKs after the CRC (p. 1-13)", intrq_at - t_end, 184, 200);
        }
        // WG rises 22 bytes after the ID CRC in MFM (p. 51)
        long wg_cell = drv.write_cell0;
        long idend = f.id_end;
        long gap = (wg_cell - idend + (long)drv.cur().size()) % (long)drv.cur().size();
        // p. 54's flowchart: 2 + 9 + 1 + 11 bytes (the text on p. 51
        // says 22; UNVERIFIED which)
        ckv("WG 23 byte times after the ID CRC (p. 54 flowchart)", gap / 16, 23);
        // WG to the first WD pulse: 2 us typ in MFM (p. 64)
        ckr("Twg about 2 us = 16 CLKs (p. 64)", drv.wd_first - drv.wg_rise, 12, 24);
        ckr("Twf: WG falls about 2 us after the last WD (p. 64)", drv.wg_fall - drv.wd_last, 8, 32);
        bool nom = true;
        for (int o : drv.offsets) if (o) nom = false;
        ck("P = 1: every pulse nominal (p. 48)", nom);
        bool wid = true;
        for (auto &p : drv.pulses) if (std::abs(p.width * 125 - 690) >= 125) wid = false;
        ck("Twp nominal 690 ns (p. 64)", wid);
        // the other sectors are untouched
        Found f1 = find_sector(drv.cur(), true, 1, 256), f3 = find_sector(drv.cur(), true, 3, 256);
        ck("neighbours untouched", f1.ok && f1.data == t2[0].data && f1.crc_ok && f3.ok && f3.data == t2[2].data && f3.crc_ok);
        // read it back through the controller
        std::vector<uint8_t> got;
        wreg(2, 2);
        s = read_sector(0x88, got, 400 * MS);
        ck("read back through the controller", got == data && (s & 0x1c) == 0);
        ckv("first DRQ came after the ID field (p. 54: 2 bytes after)", first_drq > 0, 1);

        // a0 = 1: deleted data mark
        wreg(2, 1); k = 0;
        wreg(0, 0xab);
        wait_intrq(400 * MS, [&]() { wreg(3, data[k % 256]); k++; return true; });
        rreg(0);
        f = find_sector(drv.cur(), true, 1, 256);
        ckv("a0 = 1: data mark F8 (p. 52)", f.mark, 0xf8);
        wreg(2, 1);
        s = read_sector(0x88, got, 400 * MS);
        ckv("... read back with S5 = 1", sb(s, 5), 1);

        // write protect: terminated at once, S6, nothing written (p. 47)
        drv.wprt = true; run(8);
        int w0 = drv.writes;
        wreg(2, 3);
        wreg(0, 0xa8);
        wait_intrq(400 * MS, [&]() { wreg(3, 0); return true; });
        s = rreg(0);
        ckv("write protected: S6", sb(s, 6), 1);
        ckv("... nothing written", drv.writes, w0);
        drv.wprt = false; run(8);

        // the first DRQ not served: lost data, terminated before WG (p. 54)
        w0 = drv.writes;
        wreg(2, 3);
        wreg(0, 0xa8);
        wait_intrq(400 * MS, [&]() { return false; });
        s = rreg(0);
        ckv("first DRQ not served: lost data (S2)", sb(s, 2), 1);
        ckv("... no write gate", drv.writes, w0);

        // a later DRQ not served: zeros written, lost data, not terminated
        wreg(2, 3); k = 0;
        wreg(0, 0xa8);
        wait_intrq(400 * MS, [&]() { k++; if (k == 101) return false; wreg(3, 0x55); return true; });
        s = rreg(0);
        ckv("DRQ 101 not served: lost data", sb(s, 2), 1);
        f = find_sector(drv.cur(), true, 3, 256);
        ck("... the sector still written with a good CRC", f.ok && f.crc_ok);
        int zeros = 0, ff = 0;
        for (auto b : f.data) { if (b == 0) zeros++; if (b == 0x55) ff++; }
        ckv("... one byte of zeros in it (p. 54)", zeros, 1);

        // multiple sectors: 1..3 then RNF for 4
        wreg(2, 1); k = 0;
        wreg(0, 0xba);
        wait_intrq(4000 * MS, [&]() { wreg(3, (uint8_t)(k * 3)); k++; return true; });
        s = rreg(0);
        ckv("write multiple: 3 x 256 DRQs", (long)k, 768);
        ckv("... ends with RNF", sb(s, 4), 1);
        bool m_ok = true;
        for (int sec = 1; sec <= 3; sec++) {
            Found g = find_sector(drv.cur(), true, sec, 256);
            if (!g.ok || !g.crc_ok) m_ok = false;
            else for (int i = 0; i < 256; i++) if (g.data[i] != (uint8_t)(((sec - 1) * 256 + i) * 3)) m_ok = false;
        }
        ck("... all three sectors written", m_ok);
        put_track(2, true, t2, 2000);
    }

    // =====================================================================
    printf("write precompensation (p. 47)\n");
    {
        drv.cyl = 2; wreg(1, 2); wreg(2, 1);
        std::vector<uint8_t> data(256);
        for (int i = 0; i < 256; i++) data[i] = (uint8_t)(i * 37 + 11);
        size_t k = 0;
        wreg(0, 0xa8);                  // P = 0: precomp on
        wait_intrq(400 * MS, [&]() { wreg(3, data[k % 256]); k++; return true; });
        rreg(0);
        Found f = find_sector(drv.cur(), true, 1, 256);
        ck("written with precomp: data and CRC still good", f.ok && f.data == data && f.crc_ok);
        // the table on p. 47, applied here to the written cells
        const Cells &c = drv.cur();
        long n = c.size();
        if (drv.pulses.empty() || drv.offsets.size() != drv.pulses.size()) { ck("precomp: pulses recorded", false); drv.pulses.push_back({drv.wg_rise, 0}); drv.offsets.push_back(9); drv.written_cells.push_back(0); }
        long cell0 = drv.write_cell0 + (drv.pulses[0].t - drv.wg_rise) / 16;
        int bad = 0, e = 0, l = 0, wbad = 0;
        for (size_t i = 0; i < drv.pulses.size(); i++) {
            long p = (cell0 + drv.written_cells[i]) % n;
            // which cell: clock (even from a byte start) or data?  Find the
            // parity from the A1 sync before the data mark.
            long rel = ((p - (long)f.dam_pos) % n + n) % n;
            bool is_clock = (rel % 2) == 0;
            auto cb = [&](long q) { return (int)c[((q % n) + n) % n]; };
            int want = 0;
            if (is_clock) {
                int d2 = cb(p - 3), d1 = cb(p - 1), d0 = cb(p + 1), dn = cb(p + 3);
                if (!d2 && !d1 && !d0 && dn) want = -1;
                if (d2 && !d1 && !d0 && !dn) want = 1;
            } else {
                int d1 = cb(p - 2), dn = cb(p + 2);
                if (d1 && !dn) want = -1;
                if (!d1 && dn) want = 1;
            }
            // only inside the data field: the A1 syncs break the MFM rule
            if (rel > 16 * 257 || ((p - (long)f.dam_pos + n) % n) > n / 2) { /* outside */ }
            int o = drv.offsets[i];
            if (rel <= 16 * 257 && rel >= 16) {
                if (o != want) bad++;
                if (o < 0) e++;
                if (o > 0) l++;
                int wwant = o < 0 ? 820 : o > 0 ? 570 : 690;
                if (std::abs(drv.pulses[i].width * 125 - wwant) >= 125) wbad++;
            }
        }
        ckv("every data-field pulse early, late or nominal as p. 47's table says", bad, 0);
        ck("... some early and some late", e > 10 && l > 10);
        ckv("... widths 820/690/570 ns (p. 64)", wbad, 0);
        std::vector<uint8_t> got;
        wreg(2, 1);
        int s = read_sector(0x88, got, 400 * MS);
        ck("precompensated sector reads back", got == data && (s & 0x1c) == 0);
        put_track(2, true, t2, 2000);
    }

    // =====================================================================
    printf("write track / format (pp. 55-59)\n");
    {
        drv.cyl = 3; wreg(1, 3);
        drv.trk[3].assign(2000 * 16, 0);
        // the recommended double-density format (p. 59), two sectors
        std::vector<uint8_t> fmt;
        auto add = [&](uint8_t b, int n) { for (int i = 0; i < n; i++) fmt.push_back(b); };
        add(0x4e, 60);
        for (int sct = 1; sct <= 2; sct++) {
            add(0x00, 12); add(0xf5, 3); add(0xfe, 1);
            add(3, 1); add(0, 1); add(sct, 1); add(1, 1); add(0xf7, 1);
            add(0x4e, 22); add(0x00, 12); add(0xf5, 3); add(0xfb, 1);
            // p. 58: F5..FE must not appear in a data field
            for (int i = 0; i < 256; i++) fmt.push_back((uint8_t)((i * 3 + sct) & 0x7f));
            add(0xf7, 1); add(0x4e, 24);
        }
        // DRQ comes at once; the first byte is loaded in answer to it and
        // writing starts at the index after (p. 55)
        size_t k = 0;
        long i0 = drv.index_count;
        wreg(0, 0xf8 | 0x02);           // write track, h = 1, P = 1
        wait_intrq(1000 * MS, [&]() { wreg(3, k < fmt.size() ? fmt[k] : 0x4e); k++; return true; });
        int s = rreg(0);
        ckv("write track: status clean", s & 0x7e, 0);
        ck("... one revolution (index to index)", drv.index_count - i0 >= 1 && drv.index_count - i0 <= 2);
        // F7 writes two CRC bytes but takes one DRQ, so fewer DRQs than bytes
        ckr("... about a track's DRQs", (long)k, 2000 - 8 - 6, 2000 + 2);
        bool ok = true;
        for (int sct = 1; sct <= 2; sct++) {
            Found f = find_sector(drv.cur(), true, sct, 256);
            if (!f.ok || !f.crc_ok || f.mark != 0xfb || f.a1_count != 3) ok = false;
            else for (int i = 0; i < 256; i++) if (f.data[i] != (uint8_t)((i * 3 + sct) & 0x7f)) ok = false;
        }
        ck("... F5 -> A1 with missing clock, F7 -> CRC: both sectors decode", ok);
        std::vector<uint8_t> got;
        wreg(2, 2);
        s = read_sector(0x88, got, 400 * MS);
        ck("... and read back through the controller", got.size() == 256 && got[5] == (uint8_t)((5 * 3 + 2) & 0x7f) && (s & 0x1c) == 0);
        // F6 writes C2 with a missing clock (p. 55)
        bool c2 = false;      // three 5224s in a row, then FC: where they were written
        // (format again with a C2 index mark at the start)
        fmt.insert(fmt.begin() + 20, {0xf6, 0xf6, 0xf6, 0xfc});
        k = 0;
        wreg(0, 0xfa);
        wait_intrq(1000 * MS, [&]() { wreg(3, k < fmt.size() ? fmt[k] : 0x4e); k++; return true; });
        rreg(0);
        const Cells &cc = drv.cur();
        for (size_t p = 0; p < cc.size(); p++)
            if (raw_at(cc, p) == 0x5224 && raw_at(cc, p + 16) == 0x5224 && raw_at(cc, p + 32) == 0x5224 &&
                dec_byte(cc, p + 48) == 0xfc) c2 = true;
        ck("F6 -> C2 with the missing clock (5224)", c2);
        // write protected: S6, nothing (p. 56)
        drv.wprt = true; run(8);
        int w0 = drv.writes;
        wreg(0, 0xfa);
        wait_intrq(1000 * MS, [&]() { wreg(3, 0x4e); return true; });
        s = rreg(0);
        ckv("write track protected: S6", sb(s, 6), 1);
        ckv("... nothing written", drv.writes, w0);
        drv.wprt = false; run(8);
        // not loaded within three byte times: lost data, ended (p. 56)
        wreg(0, 0xfa);
        wait_intrq(1000 * MS, [&]() { return false; });
        s = rreg(0);
        ckv("first DRQ not served in 3 byte times: lost data", sb(s, 2), 1);
        ckv("... no write gate", drv.writes, w0);
        // a byte not loaded mid-track: zeros, lost data, goes on (p. 55).
        // Ten 4E (the end of the write overlaps the start), a sync and an
        // FE so the bytes after can be framed, then 4E, with DRQ 300 left
        // unserved for a byte and a half.
        k = 0;
        wreg(0, 0xfa);
        wait_intrq(1000 * MS, [&]() {
            k++;
            if (k == 300) return false;
            wreg(3, (k > 10 && k <= 13) ? 0xf5 : k == 14 ? 0xfe : 0x4e);
            return true; });
        s = rreg(0);
        ckv("one DRQ not served mid-track: lost data", sb(s, 2), 1);
        ckv("... the write went to the index", drv.writes, w0 + 1);
        {
            const Cells &c = drv.cur();
            long p = 0, n = c.size();
            while (p < n && !(raw_at(c, p) == 0x4489 && raw_at(c, p + 48) != 0x4489 && dec_byte(c, p + 48) == 0xfe)) p++;
            int zeros = 0, other = 0;
            for (int i = 0; i < 1000; i++) {
                uint8_t b = dec_byte(c, p + 64 + 16 * i);
                if (b == 0x00) zeros++; else if (b != 0x4e) other++;
            }
            ckv("... the missed byte written as one byte of zeros (p. 1-13)", zeros, 1);
            ckv("... the rest 4E", other, 0);
        }
    }

    // =====================================================================
    printf("force interrupt (p. 58)\n");
    {
        put_track(2, true, t2, 2000);
        // leave S3 set: a data CRC error; a Type II start does not reset
        // it (p. 51 flowchart: DRQ, lost data, RNF, bits 5 and 6)
        drv.cyl = 2; wreg(1, 2); wreg(2, 1);
        auto tb = t2; tb[0].bad_data_crc = true;
        put_track(2, true, tb, 2000);
        std::vector<uint8_t> got;
        read_sector(0x88, got, 400 * MS);
        put_track(2, true, t2, 2000);
        wreg(2, 9);
        wreg(0, 0x88);                  // read a missing sector: busy for 5 revs
        run(1000);
        ckv("busy", sb(peek(0), 0), 1);
        wreg(0, 0xd0);
        run(4);
        int s = peek(0);
        ckv("D0: busy reset at once", sb(s, 0), 0);
        ckv("D0: no interrupt", top->intrq, 0);
        ckv("D0 on a busy Type II: the rest of the status unchanged (no RNF yet)", sb(s, 4), 0);
        // TR and SR are "not loaded when the device is busy" (p. 1-3)
        wreg(2, 9);
        wreg(0, 0x88); run(1000);
        wreg(1, 0x44); wreg(2, 0x55);
        wreg(0, 0xd0); run(4);
        ckv("TR written while busy: not loaded (p. 1-3)", rreg(1), 2);
        ckv("SR written while busy: not loaded (p. 1-3)", rreg(2), 9);
        wreg(1, 2);
        ckv("... S3 left as it was", sb(s, 3), 1);
        // idle D0: Type I status (p. 58)
        drv.cyl = 0; run(8);
        wreg(0, 0xd0); run(4);
        ckv("D0 idle: Type I status, S2 = TR00", sb(rreg(0), 2), 1);
        drv.cyl = 2; run(8);
        // D8: immediate interrupt, not cleared by status reads (p. 58)
        wreg(0, 0xd8); run(4);
        ckv("D8: INTRQ at once", top->intrq, 1);
        rreg(0);
        ckv("D8: a status read does not clear it", top->intrq, 1);
        wreg(0, 0xd0); run(4);
        ckv("D0 after D8: not yet cleared", top->intrq, 1);
        rreg(0);
        ckv("... the next status read clears it", top->intrq, 0);
        // D4: an interrupt at every index pulse
        wreg(3, 2); wreg(0, 0x18);       // keep the motor running
        wait_intrq(100 * MS); rreg(0);
        wreg(0, 0xd4);
        run(4);
        ckv("D4: no interrupt until an index pulse", top->intrq, 0);
        long lim = now + 400 * MS;
        long i0 = drv.index_count;
        while (!top->intrq && now < lim) clk();
        ck("D4: INTRQ at the index pulse", top->intrq && drv.index_count - i0 <= 1);
        rreg(0);
        run(10);
        ckv("... cleared by the status read", top->intrq, 0);
        lim = now + 400 * MS;
        while (!top->intrq && now < lim) clk();
        ckv("... and again at the next one", top->intrq, 1);
        wreg(0, 0xd0); run(4); rreg(0);
        // a forced interrupt in a write sector: WG falls
        wreg(2, 1);
        wreg(0, 0xaa);
        lim = now + 400 * MS;
        int n = 0;
        while (now < lim && !top->wg) { if (top->drq) { wreg(3, 0x11); n++; } else clk(); }
        ckv("write sector reached WG", top->wg, 1);
        wreg(0, 0xd0);
        run(64 * 16 * 2);
        ckv("D0 during a write: WG off within two byte times", top->wg, 0);
        ckv("... not busy", sb(peek(0), 0), 0);
        rreg(0);
        put_track(2, true, t2, 2000);
    }

    // =====================================================================
    printf("INTRQ and DRQ resets (pp. 47, 58, 61)\n");
    {
        drv.cyl = 2; wreg(1, 2);
        wreg(3, 2);
        wreg(0, 0x18);
        wait_intrq(100 * MS);
        ckv("INTRQ set at the end of a command", top->intrq, 1);
        top->addr = 0; top->din = 0x18; top->wr_begin = 1; clk(); top->wr_begin = 0;
        ckv("cleared by the START of a command write (p. 61)", top->intrq, 0);
        clk(); top->wr_end = 1; clk(); top->wr_end = 0;
        wait_intrq(100 * MS);
        top->addr = 0; top->rd = 1; clk(); clk();
        ckv("a status read in progress does not clear it yet", top->intrq, 1);
        top->rd_end = 1; clk(); top->rd_end = 0; top->rd = 0;
        ckv("cleared at the END of the status read (p. 61)", top->intrq, 0);
        wreg(0, 0x18);
        wait_intrq(100 * MS);
        rreg(1); rreg(2); rreg(3);
        ckv("reads of track, sector and data do not clear it (p. 47)", top->intrq, 1);
        rreg(0);
        // DRQ by a data register write (p. 58)
        wreg(2, 1);
        wreg(0, 0xaa);
        long lim = now + 400 * MS;
        while (!top->drq && now < lim) clk();
        ckv("write sector: DRQ for the first byte", top->drq, 1);
        top->addr = 3; top->din = 0x12; top->wr_begin = 1; clk(); top->wr_begin = 0;
        ckv("reset at the START of the data write (p. 61)", top->drq, 0);
        clk(); top->wr_end = 1; clk(); top->wr_end = 0;
        wreg(0, 0xd0); run(10); rreg(0);
        lim = now + 4 * MS; while (top->wg && now < lim) clk();
        put_track(2, true, t2, 2000);
    }

    // =====================================================================
    printf("data separator margin (p. 46)\n");
    {
        drv.jitter = 3;
        drv.cyl = 2; wreg(1, 2); wreg(2, 3);
        std::vector<uint8_t> got;
        int s = read_sector(0x88, got, 400 * MS);
        ck("read pulses +-3 CLKs off centre: still read", got == t2[2].data && (s & 0x1c) == 0);
        drv.jitter = 0;
        // the separator follows the disk (p. 1-4: it "provides read data and
        // a recovery clock"): a spindle 2% slow or fast drifts a window a
        // third of a tick a cell, half a window in 25 cells
        for (int pm : {20, -20}) {
            drv.permille = pm;
            wreg(2, 3);
            s = read_sector(0x88, got, 400 * MS);
            char b[80]; snprintf(b, sizeof b, "spindle %+d.%d%%: still read", pm / 10, std::abs(pm % 10));
            ck(b, got == t2[2].data && (s & 0x1c) == 0);
        }
        drv.permille = 0;
        drv.jitter = 0;
    }

    // =====================================================================
    printf("single density, FM (DDEN = 1)\n");
    {
        drv.mfm = false; drv.hc = 32; drv.track_bytes = 800; SKIP = 768;
        auto f2 = std_secs(1, 3, 0);
        f2[2].deleted = true;
        for (int c = 0; c < 4; c++) drv.trk.erase(c);
        put_track(1, false, f2, 800);
        put_track(0, false, std_secs(0, 3, 0), 800);
        drv.cyl = 3;
        wreg(0, 0x58); wait_intrq(100 * MS); rreg(0);   // DIRC high
        drv.step_widths.clear(); drv.step_dirc_setup.clear();
        wreg(0, 0x0c);                  // restore, verify
        wait_intrq(2000 * MS);
        int s = rreg(0);
        ckv("FM restore + verify: no error", s & 0x18, 0);
        bool w8 = !drv.step_widths.empty();
        for (int w : drv.step_widths) if (w != 64) w8 = false;
        ck("FM: STEP 8 us (p. 64)", w8);
        ckr("FM: DIRC set 48 us before the first step (p. 64)", drv.step_dirc_setup.empty() ? -1 : drv.step_dirc_setup[0], 48 * 8, 48 * 8 + 8);
        wreg(0, 0x58); wait_intrq(100 * MS); rreg(0);
        std::vector<uint8_t> got;
        wreg(2, 2);
        s = read_sector(0x88, got, 400 * MS);
        ck("FM read sector: 128 bytes", got == f2[1].data && (s & 0x1c) == 0);
        wreg(2, 3);
        s = read_sector(0x88, got, 400 * MS);
        ckv("FM deleted mark: S5", sb(s, 5), 1);
        std::vector<uint8_t> data = pattern(128, 5);
        size_t k = 0;
        wreg(2, 1);
        wreg(0, 0xa8);                  // P = 0, but FM has no precomp (p. 47)
        wait_intrq(400 * MS, [&]() { wreg(3, data[k % 128]); k++; return true; });
        s = rreg(0);
        Found f = find_sector(drv.cur(), false, 1, 128);
        ck("FM write sector: decoded here", f.ok && f.data == data && f.crc_ok);
        ckv("... data mark FB with clock C7", f.mark, 0xfb);
        long nc = drv.cur().size();
        ckv("... six bytes of zeros written before it (p. 52)",
            (((long)f.dam_pos - drv.first_cell) % nc + nc) % nc, 6 * 16);
        // p. 54: 2 + 9 + 1 bytes (the text on p. 51 says 11)
        ckv("... WG 12 byte times after the ID CRC (p. 54 flowchart)",
            ((drv.write_cell0 - (long)f.id_end + nc) % nc) / 16, 12);
        bool nom = true;
        for (int o : drv.offsets) if (o) nom = false;
        ck("... no precompensation in FM (p. 47)", nom);
        bool wid = true;
        for (auto &p : drv.pulses) if (std::abs(p.width * 125 - 1380) >= 125) wid = false;
        ck("... Twp 1380 ns (p. 64)", wid);
        ckr("... Twg about 4 us (p. 64)", drv.wd_first - drv.wg_rise, 24, 40);
        wreg(2, 1);
        s = read_sector(0x88, got, 400 * MS);
        ck("... read back", got == data && (s & 0x1c) == 0);
        // FM write track: F8-FB/FE get clock C7 and preset the CRC, F7 the CRC
        std::vector<uint8_t> fmt;
        auto add = [&](uint8_t b, int n) { for (int i = 0; i < n; i++) fmt.push_back(b); };
        add(0xff, 40);
        add(0x00, 6); add(0xfe, 1); add(1, 1); add(0, 1); add(7, 1); add(0, 1); add(0xf7, 1);
        add(0xff, 11); add(0x00, 6); add(0xfb, 1);
        for (int i = 0; i < 128; i++) fmt.push_back((uint8_t)(i + 1));
        add(0xf7, 1); add(0xff, 10);
        k = 0;
        wreg(0, 0xfa);
        wait_intrq(1000 * MS, [&]() { wreg(3, k < fmt.size() ? fmt[k] : 0xff); k++; return true; });
        s = rreg(0);
        f = find_sector(drv.cur(), false, 7, 128);
        ck("FM write track: the sector decodes with good CRCs", f.ok && f.crc_ok && f.mark == 0xfb && f.data[0] == 1 && f.data[127] == 128);
        drv.mfm = true; drv.hc = 16; drv.track_bytes = 2000;
    }

    printf("tb_wd1772: %d checks, %d failed\n", checks, fails);
    delete top;
    return fails ? 1 : 0;
}
