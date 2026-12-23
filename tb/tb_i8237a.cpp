// tb_i8237a.cpp - the 8237A core alone, with the testbench playing the
// processor (HLDA), the memory behind the memory port and the devices
// behind DREQ/DACK.
//
//     make check-i8237a
//
// Every expected value is from the 8237A data sheet (Intel 1983
// Microprocessors and Peripherals Handbook, pp. 2-88..2-102); the page is
// given beside each check. One CLK period is one `clk_en`, which the bench
// raises on every DIV-th core clock (3 unless a test says otherwise), so
// the memory port is answered between CLK edges as a board would.
//
// A "trace" is the state and pins as they stand during each CLK period,
// read just before the edge that ends it. The data sheet's states are
// SI, S0, S1, S2, S3, SW, S4, S11..S24 (p. 2-90).
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi8237a.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static Vi8237a *top;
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
static void cks(const char *w, const std::string &got, const std::string &want) {
    checks++;
    if (got == want) printf("  ok   %s\n", w);
    else { printf("  FAIL %s:\n       got  %s\n       want %s\n", w, got.c_str(), want.c_str()); fails++; }
}

// ---- the state names (the core's encoding, i8237a.sv) ------------------------
enum { SI, S0, S1, S2, S3, SW, S4, S11, S12, S13, S14, S21, S22, S23, S24, SC };
static const char *SN[] = {"SI", "S0", "S1", "S2", "S3", "SW", "S4", "S11", "S12",
                           "S13", "S14", "S21", "S22", "S23", "S24", "SC"};

// ---- registers (p. 2-94 Figure 6, p. 2-95 Figure 7) -------------------------
enum { R_STATUS = 8, R_CMD = 8, R_REQ = 9, R_SMASK = 10, R_MODE = 11, R_CLRFF = 12,
       R_TEMP = 13, R_MCLR = 13, R_CLRMASK = 14, R_AMASK = 15 };
// mode register (p. 2-93): bits 7..6 mode, 5 decrement, 4 autoinit, 3..2 type
enum { M_DEMAND = 0x00, M_SINGLE = 0x40, M_BLOCK = 0x80, M_CASCADE = 0xc0,
       M_DEC = 0x20, M_AUTO = 0x10, M_VERIFY = 0x00, M_WRITE = 0x04, M_READ = 0x08 };
// command register (p. 2-93)
enum { C_M2M = 0x01, C_HOLD = 0x02, C_DIS = 0x04, C_COMP = 0x08, C_ROT = 0x10,
       C_EXT = 0x20, C_DREQL = 0x40, C_DACKH = 0x80 };

// ---- the board -----------------------------------------------------------------
static int DIV = 3;              // core clocks per CLK period
static int mem_lat = 0;          // core clocks before the memory answers
static bool auto_hlda = true;    // HLDA follows HRQ one CLK later (p. 2-90)
static bool mem_err_next = false;
static uint8_t mem[65536];
struct Acc { int ch; unsigned addr; bool wr, fly; uint8_t data; int period; };
static std::vector<Acc> accs;
static uint8_t devsrc[4][64];
static int devsrc_pos[4];
static std::vector<std::pair<int, uint8_t>> devsink;   // (ch, byte) per IOW end
static int dev_rd_n[4];                                // IOR ends per channel
static int period_no;
static int lat_left = -1;

static std::string devtc_seq;    // per device strobe: dev_tc with it
struct Snap { int st; bool hrq, aen, adstb, memr, memw, ior, iow, eop, adb_oe;
              unsigned dack, a_lo, adb; };
static std::vector<Snap> tr;

static void clk1(bool en) {
    // the devices: the byte of the channel holding DACK
    unsigned don = top->dack_on;
    top->dev_din = 0;
    for (int c = 0; c < 4; c++)
        if (don & (1u << c)) top->dev_din = devsrc[c][devsrc_pos[c] & 63];
    top->clk_en = en;
    top->eval();
    // the memory port
    top->mem_done = 0; top->mem_err = 0;
    if (top->mem_req) {
        if (lat_left < 0) lat_left = mem_lat;
        if (lat_left == 0) {
            if (mem_err_next) { top->mem_err = 1; mem_err_next = false; }
            else {
                top->mem_done = 1;
                Acc a{top->mem_ch, top->mem_addr, (bool)top->mem_wr, (bool)top->mem_fly,
                      0, period_no};
                if (top->mem_wr) { mem[top->mem_addr] = top->mem_wdata; a.data = top->mem_wdata; }
                else { top->mem_rdata = mem[top->mem_addr]; a.data = mem[top->mem_addr]; }
                accs.push_back(a);
            }
            lat_left = -1;
        } else lat_left--;
    }
    if (en) {
        Snap s{top->st_out, (bool)top->hrq, (bool)top->aen, (bool)top->adstb, (bool)top->memr,
               (bool)top->memw, (bool)top->ior_out, (bool)top->iow_out, (bool)top->eop_pull,
               (bool)top->adb_oe, top->dack_on, top->a_lo, top->adb_out};
        tr.push_back(s);
    }
    top->eval();
    bool rs = top->dev_rd_stb, ws = top->dev_wr_stb;
    if (rs || ws) devtc_seq += top->dev_tc ? '1' : '0';
    unsigned dd = top->dev_dout;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    for (int c = 0; c < 4; c++)
        if (don & (1u << c)) {
            if (rs) { devsrc_pos[c]++; dev_rd_n[c]++; }
            if (ws) devsink.push_back({c, (uint8_t)dd});
        }
    top->cs = 0; top->rd = 0; top->wr = 0; top->mem_done = 0; top->mem_err = 0;
    top->eval();
}
// one CLK period
static void period() {
    for (int i = 1; i < DIV; i++) clk1(false);
    clk1(true);
    period_no++;
    if (auto_hlda) top->hlda = top->hrq;
}
static void run(int n) { for (int i = 0; i < n; i++) period(); }

static uint8_t rdr(int a) {
    top->cs = 1; top->rd = 1; top->a = a; top->eval();
    uint8_t v = top->dout;
    clk1(false);
    return v;
}
static bool rd_oe(int a) {
    top->cs = 1; top->rd = 1; top->a = a; top->eval();
    bool oe = top->dout_oe;
    top->cs = 0; top->rd = 0; top->eval();
    return oe;
}
static void wrr(int a, uint8_t v) {
    top->cs = 1; top->wr = 1; top->a = a; top->din = v;
    clk1(false);
}
static void set_addr(int ch, unsigned v) { wrr(R_CLRFF, 0); wrr(ch * 2, v & 0xff); wrr(ch * 2, v >> 8); }
static void set_cnt(int ch, unsigned v) { wrr(R_CLRFF, 0); wrr(ch * 2 + 1, v & 0xff); wrr(ch * 2 + 1, v >> 8); }
static unsigned get_addr(int ch) { wrr(R_CLRFF, 0); unsigned l = rdr(ch * 2); return l | rdr(ch * 2) << 8; }
static unsigned get_cnt(int ch) { wrr(R_CLRFF, 0); unsigned l = rdr(ch * 2 + 1); return l | rdr(ch * 2 + 1) << 8; }
static void mask(int ch, bool set) { wrr(R_SMASK, (set ? 4 : 0) | ch); }

static void reset() {
    top->rst = 1; top->hlda = 0; top->ready = 1; top->eop_in = 0; top->dreq = 0;
    period(); period();
    top->rst = 0;
    period();
    DIV = 3; mem_lat = 0; auto_hlda = true; mem_err_next = false;
    accs.clear(); devsink.clear(); tr.clear();
    memset(devsrc_pos, 0, sizeof devsrc_pos);
    memset(dev_rd_n, 0, sizeof dev_rd_n);
}
static void begin_trace() { tr.clear(); accs.clear(); devsink.clear(); }

// the states of the trace, from its first non-SI entry to the next SI
static std::string states() {
    std::string s;
    bool on = false;
    for (size_t i = 0; i < tr.size(); i++) {
        if (!on && tr[i].st == SI) continue;
        if (on && tr[i].st == SI) break;
        on = true;
        if (!s.empty()) s += ' ';
        s += SN[tr[i].st];
    }
    return s;
}
// every state from the first that is not SI to the last that is not
static std::string active() {
    size_t a = 0, b = tr.size();
    while (a < b && tr[a].st == SI) a++;
    while (b > a && tr[b - 1].st == SI) b--;
    std::string s;
    for (size_t i = a; i < b; i++) { if (!s.empty()) s += ' '; s += SN[tr[i].st]; }
    return s;
}
// a pin's level in each period of the trace's states() window, as 0/1
template <typename F> static std::string pins(F f) {
    std::string s;
    bool on = false;
    for (auto &t : tr) {
        if (!on && t.st == SI) continue;
        if (on && t.st == SI) break;
        on = true;
        s += f(t) ? '1' : '0';
    }
    return s;
}

static uint8_t pat(int c, int i) { return (uint8_t)(0x40 * c + 0x11 * i + 3); }

// ==== tests =====================================================================

static void t_reset() {
    printf("reset\n");
    reset();
    ckv("status is zero after RESET (p. 2-89: status cleared)", rdr(R_STATUS), 0x00);
    ckv("temporary register is zero after RESET (p. 2-89)", rdr(R_TEMP), 0x00);
    // the mask is set by RESET (p. 2-89): a DREQ is not served
    wrr(R_MODE, M_SINGLE | M_READ | 2);
    top->dreq = 0x4;
    run(4);
    ck("no HRQ: the mask register is set by RESET (p. 2-89)", !top->hrq);
    ckv("status bit 6 shows the DREQ2 request although masked (p. 2-94)", rdr(R_STATUS), 0x40);
    top->dreq = 0;
    // the flip-flop is cleared by RESET: the first byte written is the low one
    reset();
    wrr(0, 0x34); wrr(0, 0x12);
    wrr(R_CLRFF, 0);
    ckv("first byte after RESET was the low byte (p. 2-91, 2-95)", rdr(0), 0x34);
    ckv("then the high byte (p. 2-95)", rdr(0), 0x12);
    ck("HRQ low in the Idle cycle (p. 2-90)", !top->hrq);
    ck("AEN low in the Idle cycle (p. 2-90)", !top->aen);
    ckv("DACK pins high (active low after RESET, p. 2-90)", top->dack, 0xf);
}

static void t_registers() {
    printf("registers through the byte pointer flip-flop\n");
    reset();
    for (int c = 0; c < 4; c++) { set_addr(c, 0x1000 * (c + 1) + 0x23 + c); set_cnt(c, 0x0100 * (c + 5) + 0x42 + c); }
    for (int c = 0; c < 4; c++) {
        char w[96];
        snprintf(w, sizeof w, "channel %d current address reads back (p. 2-95 Figure 7)", c);
        ckv(w, get_addr(c), 0x1000 * (c + 1) + 0x23 + c);
        snprintf(w, sizeof w, "channel %d current word count reads back (p. 2-95 Figure 7)", c);
        ckv(w, get_cnt(c), 0x0100 * (c + 5) + 0x42 + c);
    }
    // the flip-flop alternates over reads and writes of any channel (p. 2-91)
    wrr(R_CLRFF, 0);
    ckv("after Clear Byte Pointer a read gives the low byte (p. 2-94)", rdr(2), 0x24);
    ckv("the next read of another register gives a high byte (p. 2-91)", rdr(4), 0x30);
    wrr(6, 0x77);  // a low byte write: flip-flop was 0 again
    ckv("the flip-flop toggled on that write too: channel 3 address low", get_addr(3), 0x4077);
    // Master Clear clears the flip-flop (p. 2-94)
    wrr(R_CLRFF, 0); rdr(0);
    wrr(R_MCLR, 0);
    ckv("after Master Clear a read gives the low byte (p. 2-94)", rdr(0), 0x23);
    // Master Clear: command cleared, mask set
    wrr(R_CMD, C_DIS);
    wrr(R_CLRMASK, 0);
    wrr(R_MCLR, 0);
    wrr(R_MODE, M_SINGLE | M_VERIFY | 1);
    top->dreq = 0x2;
    run(4);
    ck("Master Clear sets the mask register (p. 2-94)", !top->hrq);
    wrr(R_CLRMASK, 0);
    run(3);
    ck("Clear Mask Register enables the request, and the command's disable was cleared (p. 2-94)", top->hrq);
    top->dreq = 0; run(12);
    // only the registers the data sheet names are driven on a read (p. 2-89)
    ck("a current address read drives the data bus (p. 2-89)", rd_oe(0));
    ck("a word count read drives the data bus (p. 2-89)", rd_oe(7));
    ck("a status read drives the data bus (p. 2-89)", rd_oe(R_STATUS));
    ck("a temporary register read drives the data bus (p. 2-89)", rd_oe(R_TEMP));
    bool any = false;
    for (int a : {9, 10, 11, 12, 14, 15}) any |= rd_oe(a);
    ck("the Illegal read codes do not drive the bus (p. 2-94 Figure 6)", !any);
    top->cs = 1; top->rd = 0; top->wr = 1; top->a = 0; top->eval();
    ck("a write does not drive the bus", !top->dout_oe);
    top->cs = 0; top->wr = 0; top->eval();
}

// single transfer mode, read transfer: memory to device (p. 2-91, p. 2-92)
static void t_single_read() {
    printf("single transfer mode, read transfer, increment\n");
    reset();
    for (int i = 0; i < 3; i++) mem[0x1234 + i] = 0xa0 + i;
    set_addr(2, 0x1234); set_cnt(2, 2);       // count 2: three transfers (p. 2-93)
    wrr(R_MODE, M_SINGLE | M_READ | 2);
    mask(2, false);
    auto_hlda = false;
    begin_trace();
    top->dreq = 0x4;
    top->eval();
    ck("no HRQ before the CLK that samples DREQ (p. 2-91, Figure 11)", !top->hrq);
    period();
    ck("HRQ follows the DREQ sampled in SI (p. 2-91)", top->hrq);
    run(3);
    ck("HRQ holds in S0 until HLDA (p. 2-90)", top->hrq && tr.back().st == S0);
    ckv("no DACK before HLDA (p. 2-90)", top->dack_on, 0);
    // programming is still accepted in S0 while HLDA is low (p. 2-95)
    ckv("registers readable in S0 with HLDA low (p. 2-95)", get_addr(2), 0x1234);
    auto_hlda = true; top->hlda = 1;
    run(40);
    top->dreq = 0;
    cks("three single transfers, back to SI between (p. 2-91, Figure 11)", active(),
        "S0 S0 S0 S0 S1 S2 S3 S4 SI S0 S1 S2 S3 S4 SI S0 S1 S2 S3 S4");
    ckv("three memory accesses (count 2 = 3 transfers, p. 2-93)", accs.size(), 3);
    bool ok = accs.size() == 3;
    for (int i = 0; ok && i < 3; i++)
        ok = accs[i].addr == 0x1234u + i && !accs[i].wr && accs[i].fly && accs[i].ch == 2;
    ck("memory read at 1234h, 1235h, 1236h on channel 2, fly-by (p. 2-92: MEMR + IOW)", ok);
    ok = devsink.size() == 3;
    for (int i = 0; ok && i < 3; i++) ok = devsink[i].first == 2 && devsink[i].second == 0xa0 + i;
    ck("the device on DACK2 took A0h, A1h, A2h at the end of each IOW (p. 2-92)", ok);
    // pins in the first transfer: S0 S1 S2 S3 S4
    size_t f = 0;
    while (f + 6 < tr.size() && tr[f].st != S1) f++;
    if (f == 0 || f + 6 >= tr.size()) { ck("trace has a transfer", false); return; }
    f--;   // the S0
    std::string p;
    for (size_t i = f; i < f + 5; i++) p += tr[i].dack & 4 ? '1' : '0';
    cks("DACK2 active S2..S4, not in S0 or S1 (Figure 11)", p, "00111");
    p = "";
    for (size_t i = f; i < f + 5; i++) p += tr[i].aen ? '1' : '0';
    cks("AEN active S1..S4 (Figure 11)", p, "01111");
    p = "";
    for (size_t i = f; i < f + 5; i++) p += tr[i].adstb ? '1' : '0';
    cks("ADSTB in S1 only (Figure 11)", p, "01000");
    p = "";
    for (size_t i = f; i < f + 5; i++) p += tr[i].memr ? '1' : '0';
    cks("MEMR in S2 and S3: 2 CLK, the normal read width (p. 2-97 note 4)", p, "00110");
    p = "";
    for (size_t i = f; i < f + 5; i++) p += tr[i].iow ? '1' : '0';
    cks("IOW (late write) in S3 only: 1 CLK, the normal write width (p. 2-97 note 4)", p, "00010");
    p = "";
    for (size_t i = f; i < f + 5; i++) p += (tr[i].memw || tr[i].ior) ? '1' : '0';
    cks("no MEMW and no IOR in a read transfer (p. 2-92)", p, "00000");
    ckv("S1 puts A15..A8 = 12h on the data bus (p. 2-92)", tr[f + 1].adb_oe ? tr[f + 1].adb : 0x100, 0x12);
    ckv("A7..A0 = 34h in the first transfer (p. 2-92)", tr[f + 2].a_lo, 0x34);
    p = "";
    for (auto &t : tr) if (t.st == S4) p += t.eop ? '1' : '0';
    cks("EOP out in S4 of the third transfer only, the terminal count (p. 2-89, Figure 11)", p, "001");
    cks("dev_tc with the third device strobe only, the one /EOP follows", devtc_seq.substr(devtc_seq.size() - 3), "001");
    ckv("status: TC on channel 2 (p. 2-94)", rdr(R_STATUS) & 0x0f, 0x4);
    ckv("the status read cleared the TC bit (p. 2-94)", rdr(R_STATUS) & 0x0f, 0x0);
    ckv("current word count is FFFFh after TC without autoinit (p. 2-93)", get_cnt(2), 0xffff);
    ckv("current address advanced to 1237h (p. 2-93)", get_addr(2), 0x1237);
    top->dreq = 0x4;
    run(4);
    ck("the mask bit was set by the TC: DREQ2 is not served again (p. 2-89, 2-94)", !top->hrq);
    top->dreq = 0;
}

// block transfer, write transfer, decrement; S1 only when A15..A8 change
static void t_block_write_dec() {
    printf("block transfer mode, write transfer, decrement\n");
    reset();
    for (int i = 0; i < 4; i++) devsrc[1][i] = pat(1, i);
    set_addr(1, 0x2001); set_cnt(1, 3);
    wrr(R_MODE, M_BLOCK | M_WRITE | M_DEC | 1);
    mask(1, false);
    begin_trace();
    top->dreq = 0x2;
    for (int i = 0; i < 40; i++) {
        period();
        if (top->dack_on & 2) top->dreq = 0;   // DREQ only until DACK (p. 2-91)
    }
    cks("block: S1 at the start and again only when A15..A8 change (2000h to 1FFFh) (p. 2-92)",
        states(), "S0 S1 S2 S3 S4 S2 S3 S4 S1 S2 S3 S4 S2 S3 S4");
    bool ok = accs.size() == 4;
    unsigned want[] = {0x2001, 0x2000, 0x1fff, 0x1ffe};
    for (int i = 0; ok && i < 4; i++)
        ok = accs[i].addr == want[i] && accs[i].wr && accs[i].fly && accs[i].ch == 1 &&
             accs[i].data == pat(1, i);
    ck("memory written at 2001h, 2000h, 1FFFh, 1FFEh with the device's bytes (p. 2-92: IOR + MEMW)", ok);
    ckv("four IOR ends to the device on DACK1", dev_rd_n[1], 4);
    ck("HRQ held through the block (p. 2-91)", pins([](const Snap &t) { return t.hrq; }) == std::string(15, '1'));
    ck("DACK1 held from the first S2 to the last S4 (Figure 11)",
       pins([](const Snap &t) { return t.dack & 2; }) == "00" + std::string(13, '1'));
    // IOR in S2 S3, MEMW (late) in S3, per transfer
    cks("IOR in S2 and S3 of each transfer (p. 2-97 note 4)",
        pins([](const Snap &t) { return t.ior; }), "001101100110110");
    cks("MEMW (late write) in S3 of each transfer",
        pins([](const Snap &t) { return t.memw; }), "000100100010010");
    ckv("current address after four decrements: 1FFDh (p. 2-93)", get_addr(1), 0x1ffd);
}

// demand mode: transfers while DREQ is active; suspended, then resumed
static void t_demand() {
    printf("demand transfer mode\n");
    reset();
    for (int i = 0; i < 6; i++) mem[0x0500 + i] = 0x60 + i;
    set_addr(3, 0x0500); set_cnt(3, 5);
    wrr(R_MODE, M_DEMAND | M_READ | 3);
    mask(3, false);
    begin_trace();
    top->dreq = 0x8;
    int n = 0;
    for (int i = 0; i < 30 && n < 2; i++) {
        period();
        // the device drops DREQ during the second transfer's S3: sampled in S4 (p. 2-98 TQS)
        if (tr.back().st == S3) n++;
        if (n == 2) top->dreq = 0;
    }
    run(6);
    cks("demand: two transfers while DREQ stays, then the service ends (p. 2-91)",
        states(), "S0 S1 S2 S3 S4 S2 S3 S4");
    ck("HRQ dropped with DREQ (p. 2-91)", !top->hrq);
    ckv("no TC: status TC bits clear (p. 2-91)", rdr(R_STATUS) & 0xf, 0);
    ckv("current address kept: 0502h (p. 2-91)", get_addr(3), 0x0502);
    ckv("current count kept: 3 (p. 2-91)", get_cnt(3), 3);
    begin_trace();
    top->dreq = 0x8;
    run(40);
    top->dreq = 0;
    cks("resumed from where it stopped until TC: four more (p. 2-91)",
        states(), "S0 S1 S2 S3 S4 S2 S3 S4 S2 S3 S4 S2 S3 S4");
    bool ok = devsink.size() == 4;
    for (int i = 0; ok && i < 4; i++) ok = devsink[i].second == 0x62 + i;
    if (!ok) for (auto &d : devsink) printf("    dev %d %02x\n", d.first, d.second);
    ck("the device got 62h..65h in the second service", ok);
    ok = accs.size() == 4;
    for (int i = 0; ok && i < 4; i++) ok = accs[i].addr == 0x0502u + i && accs[i].ch == 3;
    ck("read from 0502h..0505h: each transfer at its own address (p. 2-93)", ok);
    ckv("status TC on channel 3 (p. 2-94)", rdr(R_STATUS) & 0xf, 0x8);
}

// verify: addresses and counts, EOP, but no strobes and no memory (p. 2-92)
static void t_verify() {
    printf("verify transfer\n");
    reset();
    set_addr(0, 0x00fe); set_cnt(0, 2);
    wrr(R_MODE, M_BLOCK | M_VERIFY | 0);
    mask(0, false);
    begin_trace();
    top->dreq = 0x1;
    run(30);
    top->dreq = 0;
    cks("verify runs the transfer states (p. 2-92): S1 again at 00FEh to 0100h",
        states(), "S0 S1 S2 S3 S4 S2 S3 S4 S1 S2 S3 S4");
    ckv("no memory accesses (p. 2-92: control lines inactive)", accs.size(), 0);
    ck("no MEMR, MEMW, IOR or IOW (p. 2-92)",
       pins([](const Snap &t) { return t.memr || t.memw || t.ior || t.iow; }) == std::string(12, '0'));
    ck("EOP on the terminal count (p. 2-92: responding to EOP, etc.)",
       pins([](const Snap &t) { return t.eop; }) == "000000000001");
    ckv("address advanced to 0101h", get_addr(0), 0x0101);
    ckv("status TC on channel 0", rdr(R_STATUS) & 0xf, 1);
}

// autoinitialise: base to current after EOP, mask not set (p. 2-92, 2-93)
static void t_autoinit() {
    printf("autoinitialise\n");
    reset();
    for (int i = 0; i < 4; i++) mem[0x8000 + i] = 0x90 + i;
    // an earlier value first, so a byte the base missed would show
    set_addr(2, 0x9955); set_cnt(2, 0x0255);
    set_addr(2, 0x8000); set_cnt(2, 1);
    wrr(R_MODE, M_BLOCK | M_READ | M_AUTO | 2);
    mask(2, false);
    begin_trace();
    top->dreq = 0x4;
    run(3);
    top->dreq = 0;
    run(20);
    ckv("first service: two transfers", accs.size(), 2);
    ckv("autoinit restored the current address from the base (p. 2-92)", get_addr(2), 0x8000);
    ckv("autoinit restored the current count from the base (p. 2-92)", get_cnt(2), 1);
    ckv("status TC on channel 2 all the same (p. 2-94)", rdr(R_STATUS) & 0xf, 4);
    begin_trace();
    top->dreq = 0x4;
    run(3);
    top->dreq = 0;
    run(20);
    ck("mask not set: the channel serves the next DREQ without the CPU (p. 2-92)",
       accs.size() == 2 && accs[0].addr == 0x8000 && accs[1].addr == 0x8001);
    // the base is not changed by a service and cannot be read (p. 2-93)
    set_addr(2, 0x8134);
    begin_trace();
    top->dreq = 0x4; run(3); top->dreq = 0; run(20);
    ckv("a new address written goes to base and current together (p. 2-93)", get_addr(2), 0x8134);
    // a count with a high byte: 257 verify transfers, reloaded at TC
    set_addr(3, 0x1200); set_cnt(3, 0x0100);
    wrr(R_MODE, M_BLOCK | M_VERIFY | M_AUTO | 3);
    mask(3, false);
    begin_trace();
    top->dreq = 0x8; run(3); top->dreq = 0;
    run(257 * 3 + 40);
    ckv("257 transfers, then the count's both bytes restored from the base (p. 2-92)", get_cnt(3), 0x0100);
    ckv("and the address", get_addr(3), 0x1200);
}

// external EOP during a block service (p. 2-89, Figure 11)
static void t_ext_eop() {
    printf("external EOP\n");
    reset();
    set_addr(1, 0x0300); set_cnt(1, 9);
    wrr(R_MODE, M_BLOCK | M_READ | 1);
    mask(1, false);
    begin_trace();
    top->dreq = 0x2;
    bool done = false;
    for (int i = 0; i < 40; i++) {
        period();
        if (top->dack_on) top->dreq = 0;
        // EOP low through the second transfer's S2 (Figure 11: TEPS to CLK low in S2)
        if (tr.back().st == S4 && !done) { top->eop_in = 1; period(); top->eop_in = 0; done = true; }
    }
    cks("the service ends at the S4 of the transfer EOP arrived in (p. 2-89)",
        states(), "S0 S1 S2 S3 S4 S2 S3 S4");
    ckv("two transfers", accs.size(), 2);
    ckv("status: TC bit set by an external EOP (p. 2-94)", rdr(R_STATUS) & 0xf, 2);
    ckv("count left as it was: 9 - 2 = 7 (p. 2-93)", get_cnt(1), 7);
    ck("the chip did not drive EOP itself (no TC)", pins([](const Snap &t) { return t.eop; }).find('1') == std::string::npos);
    top->dreq = 0x2;
    run(4);
    ck("the mask bit was set by the EOP (p. 2-89)", !top->hrq);
    top->dreq = 0;
    // an EOP in the Idle cycle does nothing
    mask(1, false);
    top->eop_in = 1; run(3); top->eop_in = 0;
    begin_trace();
    top->dreq = 0x2; run(3); top->dreq = 0; run(40);
    ckv("an EOP while idle did not end the next service", accs.size(), 8);
}

// status register (p. 2-94)
static void t_status() {
    printf("status register\n");
    reset();
    top->dreq = 0x5;
    period();
    ckv("bits 4-7 show the channels requesting (DREQ0, DREQ2) (p. 2-94)", rdr(R_STATUS), 0x50);
    top->dreq = 0;
    period();
    ckv("and follow DREQ", rdr(R_STATUS), 0x00);
    wrr(R_REQ, 4 | 3);
    ckv("a software request shows too (bit 7)", rdr(R_STATUS) & 0xf0, 0x80);
    wrr(R_REQ, 0 | 3);
    ckv("Reset request bit clears it (p. 2-93)", rdr(R_STATUS) & 0xf0, 0x00);
}

// priority (p. 2-92)
static std::string served_order(int n) {
    std::string s;
    for (auto &a : accs) { if ((int)s.size() >= n) break; s += char('0' + a.ch); }
    return s;
}
static void t_priority() {
    printf("priority: fixed and rotating\n");
    reset();
    for (int c = 0; c < 4; c++) { set_addr(c, 0x100 * c); set_cnt(c, 3); wrr(R_MODE, M_SINGLE | M_READ | c); }
    wrr(R_CLRMASK, 0);
    begin_trace();
    top->dreq = 0xf;
    run(100);
    top->dreq = 0;
    cks("fixed: channel 0 first and until its TC, then 1, then 2 (p. 2-92)",
        served_order(12), "000011112222");
    reset();
    for (int c = 0; c < 4; c++) { set_addr(c, 0x100 * c); set_cnt(c, 3); wrr(R_MODE, M_SINGLE | M_READ | c); }
    wrr(R_CLRMASK, 0);
    wrr(R_CMD, C_ROT);
    begin_trace();
    top->dreq = 0xf;
    run(60);
    top->dreq = 0;
    cks("rotating: the last served becomes the lowest: 0 1 2 3 0 1 2 3 (p. 2-92)",
        served_order(8), "01230123");
    reset();
    for (int c = 1; c < 3; c++) { set_addr(c, 0x100 * c); set_cnt(c, 3); wrr(R_MODE, M_SINGLE | M_READ | c); }
    wrr(R_CLRMASK, 0);
    wrr(R_CMD, C_ROT);
    begin_trace();
    top->dreq = 0x6;
    run(60);
    top->dreq = 0;
    cks("rotating with channels 1 and 2 requesting: they alternate (p. 2-92)",
        served_order(6), "121212");
    // a lower channel arriving during a block service waits for it (p. 2-92)
    reset();
    set_addr(3, 0x300); set_cnt(3, 3); wrr(R_MODE, M_BLOCK | M_READ | 3);
    set_addr(0, 0x000); set_cnt(0, 0); wrr(R_MODE, M_SINGLE | M_READ | 0);
    wrr(R_CLRMASK, 0);
    begin_trace();
    top->dreq = 0x8;
    run(4);
    top->dreq = 0x9;   // DREQ0 while channel 3's block runs
    run(40);
    top->dreq = 0;
    cks("channel 0 waits for channel 3's block to complete (p. 2-92)", served_order(5), "33330");
}

// mask register forms and software requests (p. 2-93, 2-94)
static void t_masks() {
    printf("mask register and software requests\n");
    reset();
    for (int c = 0; c < 4; c++) { set_addr(c, 0x40 * c); set_cnt(c, 0); wrr(R_MODE, M_SINGLE | M_VERIFY | c); }
    wrr(R_AMASK, 0x0b);    // write all mask bits: only channel 2 unmasked
    top->dreq = 0xb;
    run(4);
    ck("all-mask write 1011b: channels 0, 1, 3 masked (p. 2-94)", !top->hrq);
    top->dreq = 0x4;
    run(3);
    ck("channel 2 unmasked by the same write", top->hrq);
    top->dreq = 0; run(12);
    mask(2, true);
    top->dreq = 0x4; run(4);
    ck("single mask set (bit 2 = 1, channel 2) (p. 2-94)", !top->hrq);
    mask(2, false);
    run(3);
    ck("single mask clear lets it through", top->hrq);
    top->dreq = 0; run(12);
    // a software request is not maskable (p. 2-93)
    reset();
    mem[0x0700] = 0x5a; mem[0x0701] = 0x5b;
    set_addr(1, 0x0700); set_cnt(1, 1);
    wrr(R_MODE, M_BLOCK | M_READ | 1);
    begin_trace();
    wrr(R_REQ, 4 | 1);
    run(20);
    ck("a software request is served though the channel is masked (p. 2-93)",
       accs.size() == 2 && accs[0].addr == 0x0700 && accs[1].addr == 0x0701);
    ckv("and the TC cleared the request bit (p. 2-93)", rdr(R_STATUS) & 0xf2, 0x02);
    begin_trace();
    run(10);
    ck("no further service from the cleared request", accs.empty());
    // a request bit reset before the service is not served
    set_addr(1, 0x0700); set_cnt(1, 1);
    wrr(R_CMD, C_DIS);
    wrr(R_REQ, 4 | 1);
    wrr(R_REQ, 0 | 1);
    wrr(R_CMD, 0);
    run(10);
    ck("a request set then reset is not served (p. 2-93)", accs.empty());
}

// controller disable, DREQ/DACK sense (p. 2-93)
static void t_command() {
    printf("command register: disable, DREQ and DACK sense\n");
    reset();
    set_addr(0, 0); set_cnt(0, 0);
    wrr(R_MODE, M_SINGLE | M_VERIFY | 0);
    mask(0, false);
    wrr(R_CMD, C_DIS);
    top->dreq = 1;
    run(4);
    ck("controller disable: no HRQ (p. 2-93, p. 2-95)", !top->hrq);
    wrr(R_CMD, 0);
    run(2);
    ck("controller enable: HRQ", top->hrq);
    top->dreq = 0; run(10);
    reset();
    set_addr(0, 0); set_cnt(0, 0);
    wrr(R_MODE, M_SINGLE | M_VERIFY | 0);
    mask(0, false);
    wrr(R_CMD, C_DREQL | C_DACKH);
    top->dreq = 0xf;
    run(4);
    ck("DREQ active low: DREQ pins high request nothing (p. 2-93)", !top->hrq);
    ckv("DACK active high: all DACK pins low when idle (p. 2-93)", top->dack, 0);
    begin_trace();
    top->dreq = 0xe;
    bool seen = false;
    for (int i = 0; i < 10; i++) { period(); if (top->dack == 1) seen = true; }
    ck("DREQ0 low requests; DACK0 goes high (p. 2-93)", seen);
    top->dreq = 0xf;
    ckv("status shows the active-low DREQ as a request", (rdr(R_STATUS) >> 4) & 1, 0);
}

// memory-to-memory (p. 2-92, Figure 12)
static void t_m2m() {
    printf("memory-to-memory\n");
    reset();
    for (int i = 0; i < 4; i++) { mem[0x3000 + i] = 0xc0 + i; mem[0x4000 + i] = 0; }
    set_addr(0, 0x3000); set_cnt(0, 9);    // channel 1's count decides (p. 2-92)
    set_addr(1, 0x4000); set_cnt(1, 3);
    wrr(R_MODE, M_BLOCK | M_READ | 0);
    wrr(R_MODE, M_BLOCK | M_WRITE | 1);
    wrr(R_CMD, C_M2M);
    begin_trace();
    wrr(R_REQ, 4 | 0);     // the software DREQ for channel 0 starts it (p. 2-92)
    run(50);
    std::string want = "S0";
    for (int i = 0; i < 4; i++) want += " S11 S12 S13 S14 S21 S22 S23 S24";
    cks("eight states per byte: S11..S14 read, S21..S24 write (p. 2-90, Figure 12)", states(), want);
    bool ok = accs.size() == 8;
    for (int i = 0; ok && i < 4; i++)
        ok = accs[2 * i].addr == 0x3000u + i && !accs[2 * i].wr && !accs[2 * i].fly && accs[2 * i].ch == 0 &&
             accs[2 * i + 1].addr == 0x4000u + i && accs[2 * i + 1].wr && !accs[2 * i + 1].fly &&
             accs[2 * i + 1].ch == 1 && accs[2 * i + 1].data == 0xc0 + i;
    ck("read 3000h+i on channel 0, write it to 4000h+i on channel 1 (p. 2-92)", ok);
    ck("AEN with no DACK throughout (p. 2-92)",
       pins([](const Snap &t) { return t.dack; }) == std::string(33, '0') &&
       pins([](const Snap &t) { return t.aen; }) == "0" + std::string(32, '1'));
    cks("MEMR in S12 and S13, MEMW (late) in S23 (Figure 12)",
        pins([](const Snap &t) { return t.memr; }).substr(0, 9), "001100000");
    cks("... MEMW", pins([](const Snap &t) { return t.memw; }).substr(0, 9), "000000010");
    cks("ADSTB in S11 and S21: the upper byte goes out for each half (Figure 12)",
        pins([](const Snap &t) { return t.adstb; }).substr(0, 9), "010001000");
    cks("EOP out in the last S24, from channel 1's TC (p. 2-92)",
        pins([](const Snap &t) { return t.eop; }), std::string(32, '0') + "1");
    ckv("the temporary register holds the last byte (p. 2-94)", rdr(R_TEMP), 0xc3);
    ckv("channel 1's TC in the status (p. 2-92)", rdr(R_STATUS) & 0x2, 0x2);
    ckv("channel 0's address advanced to 3004h (p. 2-92)", get_addr(0), 0x3004);
    ckv("channel 1's address advanced to 4004h (p. 2-92)", get_addr(1), 0x4004);
    ckv("channel 1's count is FFFFh", get_cnt(1), 0xffff);
    // the data bus: the upper address byte in S11/S21, the byte out in S22..S24
    size_t f = 0;
    while (f + 8 < tr.size() && tr[f].st != S11) f++;
    if (f + 8 >= tr.size()) { ck("trace has a memory-to-memory transfer", false); return; }
    ck("S11 drives A15..A8 = 30h on the data bus (Figure 12)", tr[f].adb_oe && tr[f].adb == 0x30);
    ck("S21 drives A15..A8 = 40h (Figure 12)", tr[f + 4].adb_oe && tr[f + 4].adb == 0x40);
    ck("S24 drives the byte out, C0h (Figure 12)", tr[f + 7].adb_oe && tr[f + 7].adb == 0xc0);
    ck("S12/S13 do not drive the bus (data IN, Figure 12)", !tr[f + 1].adb_oe && !tr[f + 2].adb_oe);
    // channel 0 address hold: one byte fills a block (p. 2-92)
    reset();
    mem[0x3000] = 0xe7;
    for (int i = 0; i < 4; i++) mem[0x5000 + i] = 0;
    set_addr(0, 0x3000); set_cnt(0, 3);
    set_addr(1, 0x5000); set_cnt(1, 3);
    wrr(R_MODE, M_BLOCK | M_READ | 0);
    wrr(R_MODE, M_BLOCK | M_WRITE | 1);
    wrr(R_CMD, C_M2M | C_HOLD);
    begin_trace();
    wrr(R_REQ, 4 | 0);
    run(50);
    ok = accs.size() == 8;
    for (int i = 0; ok && i < 4; i++)
        ok = accs[2 * i].addr == 0x3000 && accs[2 * i + 1].addr == 0x5000u + i && accs[2 * i + 1].data == 0xe7;
    ck("address hold: every read from 3000h, E7h written to 5000h..5003h (p. 2-92)", ok);
    ckv("channel 0's address held at 3000h", get_addr(0), 0x3000);
    // external EOP ends a memory-to-memory service (p. 2-92)
    reset();
    set_addr(0, 0x3000); set_cnt(0, 9);
    set_addr(1, 0x6000); set_cnt(1, 9);
    wrr(R_MODE, M_BLOCK | M_READ | 0);
    wrr(R_MODE, M_BLOCK | M_WRITE | 1);
    wrr(R_CMD, C_M2M);
    begin_trace();
    wrr(R_REQ, 4 | 0);
    int s21 = 0;
    for (int i = 0; i < 60; i++) {
        period();
        top->eop_in = (tr.back().st == S21 && ++s21 == 2);
    }
    top->eop_in = 0;
    ckv("an external EOP in the second byte's write half ends it after that byte (p. 2-92)", accs.size(), 4);
    ckv("channel 1's count 9 - 2 = 7", get_cnt(1), 7);
    // extended write in memory-to-memory: MEMW from S22
    reset();
    set_addr(0, 0x3000); set_cnt(0, 0);
    set_addr(1, 0x6000); set_cnt(1, 0);
    wrr(R_MODE, M_BLOCK | M_READ | 0);
    wrr(R_MODE, M_BLOCK | M_WRITE | 1);
    wrr(R_CMD, C_M2M | C_EXT);
    begin_trace();
    wrr(R_REQ, 4 | 0);
    run(20);
    cks("extended write: MEMW in S22 and S23 (p. 2-93)", pins([](const Snap &t) { return t.memw; }), "000000110");
    // compressed timing does not apply to memory-to-memory (p. 2-93: X if
    // bit 0 = 1); READY stretches S13 and S23 (p. 2-90)
    reset();
    mem[0x3000] = 0x4e;
    set_addr(0, 0x3000); set_cnt(0, 0);
    set_addr(1, 0x6000); set_cnt(1, 0);
    wrr(R_MODE, M_BLOCK | M_READ | 0);
    wrr(R_MODE, M_BLOCK | M_WRITE | 1);
    wrr(R_CMD, C_M2M | C_COMP);
    begin_trace();
    wrr(R_REQ, 4 | 0);
    for (int i = 0; i < 20; i++) {
        period();
        int s = tr.back().st;
        top->ready = !(s == S12 || s == S22);
    }
    top->ready = 1;
    cks("compressed bit ignored, READY low in S13 and S23 gives one SW each (p. 2-90, 2-93)",
        states(), "S0 S11 S12 S13 SW S14 S21 S22 S23 SW S24");
    ckv("and the byte arrived", mem[0x6000], 0x4e);
}

// compressed timing and extended write (p. 2-92, 2-93, Figure 14)
static void t_timing() {
    printf("compressed timing and extended write\n");
    reset();
    for (int i = 0; i < 4; i++) mem[0x10fe + i] = 0x20 + i;
    set_addr(2, 0x10fe); set_cnt(2, 3);
    wrr(R_MODE, M_BLOCK | M_READ | 2);
    mask(2, false);
    wrr(R_CMD, C_COMP);
    begin_trace();
    top->dreq = 4;
    run(30);
    top->dreq = 0;
    cks("compressed: S2 S4 per transfer, S1 still when A15..A8 change (10FFh to 1100h) (p. 2-92)",
        states(), "S0 S1 S2 S4 S2 S4 S1 S2 S4 S2 S4");
    cks("compressed: MEMR one CLK, in S2 (p. 2-97 note 4)",
        pins([](const Snap &t) { return t.memr; }), "00101001010");
    cks("compressed: IOW as wide as MEMR, in S2 (p. 2-92)",
        pins([](const Snap &t) { return t.iow; }), "00101001010");
    ckv("four transfers", devsink.size(), 4);
    reset();
    set_addr(2, 0x10fe); set_cnt(2, 0);
    wrr(R_MODE, M_BLOCK | M_READ | 2);
    mask(2, false);
    wrr(R_CMD, C_EXT);
    begin_trace();
    top->dreq = 4; run(10); top->dreq = 0;
    cks("extended write: IOW from S2 with the read (p. 2-93, Figure 11)",
        pins([](const Snap &t) { return t.iow; }), "00110");
    reset();
    for (int i = 0; i < 2; i++) devsrc[2][i] = pat(2, i);
    set_addr(2, 0x0200); set_cnt(2, 1);
    wrr(R_MODE, M_BLOCK | M_WRITE | 2);
    mask(2, false);
    wrr(R_CMD, C_EXT);
    begin_trace();
    top->dreq = 4; run(14); top->dreq = 0;
    cks("extended write: MEMW in S2 and S3 of a write transfer (p. 2-97 note 4: 2 CLK)",
        pins([](const Snap &t) { return t.memw; }), "00110110");
    ck("and the bytes written are the device's", accs.size() == 2 && accs[0].data == pat(2, 0) &&
       accs[1].data == pat(2, 1));
}

// READY and the memory port both make wait states (p. 2-90, Figure 13)
static void t_ready() {
    printf("READY wait states\n");
    reset();
    mem[0x0900] = 0x99;
    set_addr(1, 0x0900); set_cnt(1, 0);
    wrr(R_MODE, M_SINGLE | M_READ | 1);
    mask(1, false);
    begin_trace();
    top->dreq = 2;
    int sws = 0;
    for (int i = 0; i < 20; i++) {
        period();
        if (tr.back().st == S2) top->ready = 0;
        if (tr.back().st == SW && ++sws == 1) top->ready = 1;
    }
    top->dreq = 0;
    cks("READY low at S3 inserts SW states until it is high (p. 2-90, Figure 13)",
        states(), "S0 S1 S2 S3 SW SW S4");
    cks("MEMR held through the wait states (Figure 13)",
        pins([](const Snap &t) { return t.memr; }), "0011110");
    cks("IOW held through them too", pins([](const Snap &t) { return t.iow; }), "0001110");
    ck("the device got 99h once", devsink.size() == 1 && devsink[0].second == 0x99);
    // compressed timing samples READY in S2 (Figure 14)
    reset();
    set_addr(1, 0x0900); set_cnt(1, 0);
    wrr(R_MODE, M_SINGLE | M_READ | 1);
    mask(1, false);
    wrr(R_CMD, C_COMP);
    begin_trace();
    top->dreq = 2;
    for (int i = 0; i < 20; i++) {
        period();
        top->ready = !(tr.back().st == S1);
    }
    top->dreq = 0;
    cks("compressed: READY sampled in S2 (Figure 14)", states(), "S0 S1 S2 SW S4");
    // a slow memory: the port's answer also holds the transfer in SW
    reset();
    mem[0x0a00] = 0x77;
    set_addr(1, 0x0a00); set_cnt(1, 0);
    wrr(R_MODE, M_SINGLE | M_READ | 1);
    mask(1, false);
    mem_lat = 3 * DIV + 1;   // answered in the second CLK after S3
    begin_trace();
    top->dreq = 2; run(14); top->dreq = 0;
    cks("a memory answering late is wait states (the memory port convention)",
        states(), "S0 S1 S2 S3 SW SW S4");
    ck("and its byte reached the device", devsink.size() == 1 && devsink[0].second == 0x77);
    // and with CLK on every core clock and an immediate answer, no wait
    reset();
    DIV = 1;
    for (int i = 0; i < 2; i++) devsrc[3][i] = pat(3, i);
    set_addr(3, 0x0b00); set_cnt(3, 1);
    wrr(R_MODE, M_BLOCK | M_WRITE | 3);
    mask(3, false);
    begin_trace();
    top->dreq = 8; run(14); top->dreq = 0;
    cks("clk_en on every clock: no wait states", states(), "S0 S1 S2 S3 S4 S2 S3 S4");
    ck("and the device's bytes went to memory", accs.size() == 2 && accs[0].data == pat(3, 0) &&
       accs[1].data == pat(3, 1) && accs[1].addr == 0x0b01);
    // memory error: the board's abort
    reset();
    set_addr(1, 0x0c00); set_cnt(1, 5);
    wrr(R_MODE, M_BLOCK | M_READ | 1);
    mask(1, false);
    begin_trace();
    top->dreq = 2;
    mem_err_next = false;
    for (int i = 0; i < 30; i++) {
        period();
        if (accs.size() == 1) mem_err_next = true;
    }
    top->dreq = 0;
    ckv("mem_err ends the service like an external EOP (the port convention)", get_cnt(1), 3);
    ckv("and sets the TC status bit as an EOP does", rdr(R_STATUS) & 0xf, 2);
}

// HLDA and the Program Condition (p. 2-91, 2-95)
static void t_program_condition() {
    printf("program condition and HRQ/HLDA\n");
    reset();
    set_addr(0, 0x1111); set_cnt(0, 7);
    wrr(R_MODE, M_BLOCK | M_VERIFY | 0);
    mask(0, false);
    top->dreq = 1;
    run(3);
    // during the service (HLDA high) a CPU write is not taken
    ck("in service", top->hlda && top->aen);
    top->cs = 1; top->wr = 1; top->a = 0; top->din = 0x55; clk1(false);
    top->cs = 1; top->rd = 1; top->a = R_STATUS; top->eval();
    ck("no register read drives the bus while HLDA is high (p. 2-91)", !top->dout_oe);
    top->cs = 0; top->rd = 0;
    top->dreq = 0;
    run(40);
    ckv("the write during HLDA was ignored (p. 2-91: CS with HLDA low)", get_addr(0), 0x1119);
    // HLDA high while idle (another master has the bus): no Program
    // Condition (p. 2-91: CS low AND HLDA low)
    reset();
    set_addr(0, 0x4444);
    top->hlda = 1; auto_hlda = false;
    wrr(0, 0x99);
    top->cs = 1; top->rd = 1; top->a = 0; top->eval();
    ck("no register read with HLDA high in the Idle cycle (p. 2-91)", !top->dout_oe);
    top->cs = 0; top->rd = 0; top->eval();
    top->hlda = 0; auto_hlda = true;
    ckv("and the write with HLDA high was not taken", get_addr(0), 0x4444);
    // HRQ waits for HLDA indefinitely; S0 programming changes the address
    reset();
    auto_hlda = false;
    set_addr(0, 0x2222); set_cnt(0, 0);
    wrr(R_MODE, M_SINGLE | M_VERIFY | 0);
    mask(0, false);
    begin_trace();
    top->dreq = 1;
    run(10);
    ck("still in S0 after ten CLKs without HLDA (p. 2-90)", tr.back().st == S0 && top->hrq);
    set_addr(0, 0x3333);
    top->hlda = 1; auto_hlda = true;
    run(8);
    top->dreq = 0;
    ckv("a register written in S0 is the one the service uses (p. 2-95)", get_addr(0), 0x3334);
    // HRQ drops if the request goes away before HLDA
    reset();
    auto_hlda = false;
    set_addr(0, 0); set_cnt(0, 0);
    wrr(R_MODE, M_SINGLE | M_VERIFY | 0);
    mask(0, false);
    top->dreq = 1; run(3);
    top->dreq = 0; run(2);
    ck("HRQ withdrawn when the DREQ goes before HLDA (DREQ held until DACK, p. 2-90)", !top->hrq);
    // disabling the controller stops a service not yet begun (p. 2-95)
    reset();
    auto_hlda = false;
    set_addr(0, 0); set_cnt(0, 0);
    wrr(R_MODE, M_SINGLE | M_VERIFY | 0);
    mask(0, false);
    begin_trace();
    top->dreq = 1; run(3);
    wrr(R_CMD, C_DIS);
    run(1);
    top->hlda = 1; run(4); top->hlda = 0;
    top->dreq = 0;
    ck("controller disabled in S0: HRQ withdrawn, no transfer (p. 2-95)", !top->hrq && tr.back().st == SI);
    wrr(R_CMD, 0);
}

// cascade mode on one chip: DACK only, while DREQ (p. 2-91)
static void t_cascade() {
    printf("cascade mode\n");
    reset();
    wrr(R_MODE, M_CASCADE | 1);
    mask(1, false);
    begin_trace();
    top->dreq = 2;
    run(8);
    ck("cascade: HRQ passed up (p. 2-91)", top->hrq);
    ckv("cascade: DACK1 given to the second-level device", top->dack_on, 2);
    ck("cascade: no AEN, ADSTB or strobes of its own (p. 2-91)", !top->aen && !top->adstb && !top->memr &&
       !top->memw && !top->ior_out && !top->iow_out && !top->mem_req);
    // a higher priority request does not interrupt it
    top->dreq = 3;
    run(4);
    ckv("DREQ0 does not take the bus from the cascade (p. 2-92)", top->dack_on, 2);
    top->dreq = 1;
    run(2);
    ck("the cascade ends with its DREQ: DACK1 and the service drop", !(top->dack_on & 2));
    top->dreq = 0;
    run(4);
    ckv("no memory request was made by the cascade channel", accs.size(), 0);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi8237a;
    top->clk = 0; top->eval();
    t_reset();
    t_registers();
    t_single_read();
    t_block_write_dec();
    t_demand();
    t_verify();
    t_autoinit();
    t_ext_eop();
    t_status();
    t_priority();
    t_masks();
    t_command();
    t_m2m();
    t_timing();
    t_ready();
    t_program_condition();
    t_cascade();
    top->final();
    delete top;
    printf("tb_i8237a: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
