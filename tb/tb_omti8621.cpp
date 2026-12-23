// tb_omti8621.cpp - the OMTI 8621's fixed-disk host interface
// (rtl/omti8621/omti8621.sv) with a C++ partner playing the controller
// side: a two-drive disk of 1056-byte sectors.
//
//     make check-omti8621
//
// Expectations, written out where used, from the SMS OMTI 8000 Series AT
// Reference Manual (3001241 rev D, June 1986): ports Table 4-1 (p. 4-2),
// registers Table 4-2 (pp. 4-2..4-3), the protocol (pp. 4-3..4-4), the
// CDB (p. 5-1), the command table (p. 5-2), the status byte (p. 5-4), the
// sense bytes and their word format (p. 5-6), and the Apollo DN3500 boot
// PROM's driver (doc/omti8621.md: the status values it waits for). Checks
// of behaviour only QEMU's port of MAME gives say "(unverified)".
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vomti8621.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static Vomti8621 *top;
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

// ---- the controller side: a disk -------------------------------------------

enum { SECT = 1056, HEADS = 2, SPT = 4, CYLS = 4, NBLK = HEADS * SPT * CYLS };
static uint8_t img[2][NBLK * SECT];      // LUN 0 and 1
static bool present[2] = {true, false};   // LUN 1: no drive
static uint8_t sbuf[8 * SECT];            // the board's sector buffer
static uint8_t sense[2][4];

struct Partner {
    int ack_delay = 3;        // clocks before cmd_ack
    bool slow = false;        // a byte only every other clock, both ways
    int inject = -1;          // a status byte to return instead
    int force_len = -1;       // a length to return instead
    int stall = 0;            // clocks between DATA OUT bytes
    int stall_n = 0;
    // what was seen
    uint8_t cdb[16];
    int len, id, lun, ncmd;
    int resets;
    // the response in progress
    bool acked;
    int wait;
    int dir;
    uint32_t rlen;
    uint8_t status;
    std::vector<uint8_t> in;  // DATA IN bytes
    size_t in_pos;
    std::vector<uint8_t> out; // DATA OUT bytes received
    // where DATA OUT goes when it is done
    int out_kind;             // 0 disk, 1 sector buffer, 2 drop
    int out_lun;
    uint32_t out_lba;
    bool phase;
} P;

static uint32_t lba_of(const uint8_t *c) {
    unsigned head = c[1] & 0x1f, sec = c[2] & 0x3f;
    unsigned cyl = c[3] | ((c[2] & 0xc0) << 2) | ((c[1] & 0x80) << 3);
    return (cyl * HEADS + head) * SPT + sec;
}

static void set_sense(int lun, uint8_t code, const uint8_t *c) {
    sense[lun][0] = code; sense[lun][1] = c[1]; sense[lun][2] = c[2]; sense[lun][3] = c[3];
}

// a command as a disk carries it out (reference section 5.4)
static void execute() {
    const uint8_t *c = P.cdb;
    int lun = (c[1] >> 5) & 1;
    P.dir = 0; P.rlen = 0; P.status = 0x00;
    P.in.clear(); P.in_pos = 0; P.out.clear(); P.out_kind = 2;
    unsigned n = c[4] ? c[4] : 256;
    bool bad = !present[lun] && c[0] != 0x03;
    if (bad) {
        set_sense(lun, 0x04, c);                  // drive not ready (p. A-2)
        P.status = 0x02;
    } else switch (c[0]) {
    case 0x00: case 0x01: case 0x0b:              // TDR, recalibrate, seek
        set_sense(lun, 0x00, c);
        break;
    case 0x03:                                    // REQUEST SENSE: 4 bytes
        P.in.assign(sense[lun], sense[lun] + 4);
        P.dir = 1; P.rlen = 4;
        break;
    case 0x08:                                    // READ
        if (lba_of(c) + n > NBLK) { set_sense(lun, 0x21, c); P.status = 0x02; break; }
        P.in.assign(img[lun] + lba_of(c) * SECT, img[lun] + (lba_of(c) + n) * SECT);
        P.dir = 1; P.rlen = n * SECT;
        break;
    case 0x0a:                                    // WRITE
        P.out_kind = 0; P.out_lun = lun; P.out_lba = lba_of(c);
        P.dir = 2; P.rlen = n * SECT;
        break;
    case 0x0c:                                    // INITIALIZE: 8 bytes out
        P.dir = 2; P.rlen = 8;
        break;
    case 0x0d:                                    // ECC burst length: 1 byte
        P.in.assign(1, 0x05);
        P.dir = 1; P.rlen = 1;
        break;
    case 0x0e:                                    // READ SECTOR BUFFER
        P.in.assign(sbuf, sbuf + c[4] * SECT);
        P.dir = 1; P.rlen = c[4] * SECT;
        break;
    case 0x0f:                                    // WRITE SECTOR BUFFER
        P.out_kind = 1;
        P.dir = 2; P.rlen = c[4] * SECT;
        break;
    case 0x1e:                                    // READ DATA TO BUFFER: no host data
        memcpy(sbuf, img[lun] + lba_of(c) * SECT, c[4] * SECT);
        break;
    case 0x1f:                                    // WRITE DATA FROM BUFFER: no host data
        memcpy(img[lun] + lba_of(c) * SECT, sbuf, c[4] * SECT);
        break;
    case 0x20:                                    // COPY: no host data
        break;
    case 0xec: {                                  // READ CONFIGURATION: 10 bytes
        uint8_t cf[10] = {(CYLS - 1) >> 8, (CYLS - 1) & 0xff, HEADS - 1, SPT - 1,
                          0x02, 0x44, 0, 0, 0, 0};
        P.in.assign(cf, cf + 10);
        P.dir = 1; P.rlen = 10;
        break;
    }
    default:
        set_sense(lun, 0x20, c);                  // invalid command (p. A-2)
        P.status = 0x02;
    }
    if (P.inject >= 0) P.status = P.inject;
    if (P.force_len >= 0) P.rlen = P.force_len;
}

static void finish_out() {
    if (P.out_kind == 0)
        memcpy(img[P.out_lun] + P.out_lba * SECT, P.out.data(), P.out.size());
    else if (P.out_kind == 1)
        memcpy(sbuf, P.out.data(), P.out.size());
}

// ---- the clock --------------------------------------------------------------

static uint64_t nclk;
enum { TICKDIV = 4 };          // tick every fourth clock, so the delays show
// a software reset lasts RESET_TICKS (100, the default) ticks
enum { RESET_TICKS_WAIT = 100 * TICKDIV + 20 };

static void clk1() {
    top->tick = (nclk % TICKDIV) == 0;
    P.phase = !P.phase;
    bool go = !P.slow || P.phase;
    top->eval();
    // the command
    bool f_cmd = false;
    top->cmd_ack = 0;
    if (top->cmd_valid && !P.acked) {
        if (P.wait > 0) P.wait--;
        else {
            for (int i = 0; i < 16; i++)
                P.cdb[i] = (top->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
            P.len = top->cmd_len; P.id = top->cmd_id; P.lun = top->cmd_lun;
            P.ncmd++;
            execute();
            top->cmd_ack = 1;
            f_cmd = true;
        }
    }
    top->rsp_valid = top->rsp_ready;
    top->rsp_dir = P.dir; top->rsp_len = P.rlen; top->rsp_status = P.status;
    bool f_rsp = top->rsp_valid && top->rsp_ready;
    top->di_valid = go && P.dir == 1 && P.in_pos < P.in.size();
    top->di_byte = P.in_pos < P.in.size() ? P.in[P.in_pos] : 0;
    top->do_ready = go && P.stall_n == 0;
    if (P.stall_n > 0) P.stall_n--;
    top->eval();
    bool f_di = top->di_valid && top->di_ready;
    bool f_do = top->do_valid && top->do_ready;
    uint8_t dob = top->do_byte;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    nclk++;
    if (f_cmd) P.acked = true;
    if (f_rsp) { P.acked = false; P.wait = P.ack_delay; }
    if (f_di) P.in_pos++;
    if (f_do) {
        P.stall_n = P.stall;
        P.out.push_back(dob);
        if (P.out.size() == P.rlen) finish_out();
    }
    if (top->bus_reset) { P.resets++; P.acked = false; P.wait = P.ack_delay; }
    top->cs = 0; top->rd = 0; top->wr = 0; top->wide = 0; top->dack = 0;
    top->eval();
}
static void run(int n) { for (int i = 0; i < n; i++) clk1(); }

// ---- the bus: one clock per -IOR / -IOW cycle -----------------------------

static unsigned last_oe;
static uint8_t rd8(int port) {
    top->cs = 1; top->addr = port; top->rd = 1; top->wide = 0;
    top->eval();
    uint8_t v = top->dout & 0xff;
    last_oe = top->dout_oe;
    clk1();
    return v;
}
static uint16_t rd16() {
    top->cs = 1; top->addr = 0; top->rd = 1; top->wide = 1;
    top->eval();
    uint16_t v = top->dout;
    last_oe = top->dout_oe;
    clk1();
    return v;
}
static void wr8(int port, uint8_t v) {
    top->cs = 1; top->addr = port; top->wr = 1; top->wide = 0; top->din = v;
    clk1();
}
static void wr16(uint16_t v) {
    top->cs = 1; top->addr = 0; top->wr = 1; top->wide = 1; top->din = v;
    clk1();
}
static uint16_t dma_rd16() {
    top->dack = 1; top->rd = 1;
    top->eval();
    uint16_t v = top->dout;
    last_oe = top->dout_oe;
    clk1();
    return v;
}
static void dma_wr16(uint16_t v) {
    top->dack = 1; top->wr = 1; top->din = v;
    clk1();
}

static uint8_t st() { return rd8(1); }
// the PROM's poll (DN3500 $2ED2): status bits 3..0 against a value
static bool wait_st(uint8_t want, int max = 4000, uint8_t mask = 0x0f) {
    for (int i = 0; i < max; i++)
        if ((st() & mask) == want) return true;
    return false;
}

// select and send a CDB, each byte when REQ is up in the command phase
static bool command(const uint8_t *c, int n) {
    if (!wait_st(0x00)) return false;           // idle
    wr8(2, 0x00);                                // SELECT
    for (int i = 0; i < n; i++) {
        if (!wait_st(0x0d)) return false;        // BSY C/D REQ
        wr8(0, c[i]);
    }
    return true;
}
static uint8_t status_byte() {
    if (!wait_st(0x0f)) return 0xee;             // BSY C/D I/O REQ
    return rd8(0);
}

static uint8_t pat(int lun, uint32_t lba, int i) { return (lba * 7 + i * 3 + lun * 0x40 + (i >> 8)) & 0xff; }

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vomti8621;
    for (int l = 0; l < 2; l++)
        for (uint32_t b = 0; b < NBLK; b++)
            for (int i = 0; i < SECT; i++) img[l][b * SECT + i] = pat(l, b, i);

    top->jumpers = 0x5a;
    top->rst = 1; run(4); top->rst = 0; run(2);

    printf("ports at reset (Tables 4-1, 4-2)\n");
    ckv("STATUS: bits 7,6 set, nothing else (PROM $7B70 wants $C0)", st(), 0xc0);
    ckv("STATUS drives SD7..0 only", last_oe, 1);
    ckv("CONFIGURATION is the jumpers", rd8(2), 0x5a);
    top->jumpers = 0xf3;
    ckv("CONFIGURATION follows them", rd8(2), 0xf3);
    rd8(3);
    ckv("port 3 read is N/A: not driven", last_oe, 0);
    ckv("reading STATUS changes nothing", st(), 0xc0);
    top->cs = 1; top->addr = 0; top->eval();
    ck("-I/O CS16 for port 0", top->iocs16);
    top->addr = 1; top->eval();
    ck("not for port 1", !top->iocs16);
    top->addr = 2; top->eval();
    ck("nor 2", !top->iocs16);
    top->cs = 0; top->eval();
    ck("nor with the board not addressed", !top->iocs16);
    ckv("port 0 outside a transfer: $FF", rd8(0), 0xff);
    ckv("and STATUS unchanged", st(), 0xc0);
    ck("busy low", !top->busy);

    printf("selection (p. 4-4): BSY, then C/D, then REQ\n");
    {
        wr8(2, 0x00);
        std::vector<uint8_t> seq;
        for (int i = 0; i < 100; i++) {
            uint8_t s = st();
            if (seq.empty() || seq.back() != s) seq.push_back(s);
            if (s == 0xcd) break;
        }
        ckv("three steps", seq.size(), 3);
        if (seq.size() == 3) {
            ckv("BSY", seq[0], 0xc8);
            ckv("BSY C/D", seq[1], 0xcc);
            ckv("BSY C/D REQ (PROM $7BDC wants $CD)", seq[2], 0xcd);
        }
        ck("busy output with BSY", top->busy);
        // a byte written while REQ is off is not taken
        wr8(0, 0x00);
        ckv("REQ drops as a command byte is taken", st(), 0xcc);
        wr8(0, 0x55);                          // REQ off: ignored
        ck("then REQ again", wait_st(0x0d));
        for (int i = 0; i < 5; i++) { wait_st(0x0d); wr8(0, 0x00); }
        ckv("C/D drops after the sixth byte: BSY alone", st(), 0xc8);
        run(20);
        ckv("TEST DRIVE READY reached the controller side", P.cdb[0], 0x00);
        ckv("the byte written with REQ off was not taken", P.cdb[1], 0x00);
        ckv("six bytes", P.len, 6);
        ckv("status byte: success", status_byte(), 0x00);
        ckv("idle after the status byte", st(), 0xc0);
        ck("busy low again", !top->busy);
    }

    printf("READ, the DN3500 PROM's way ($2DD8): one 1056-byte block by words\n");
    {
        P.ack_delay = 20;
        wr8(3, 0x00);                          // mask: polled, no DMA
        uint8_t c[6] = {0x08, 0x00, 0x00, 0x00, 0x01, 0x01};   // C, H, S 0
        c[2] = 0x02; c[1] = 0x01;                               // head 1 sector 2
        ck("CDB taken", command(c, 6));
        ckv("BSY only while the controller works", st(), 0xc8);
        ck("controller side: cmd_valid held", top->cmd_valid);
        uint32_t lba = (0 * HEADS + 1) * SPT + 2;
        ck("data phase BSY I/O REQ (PROM waits for $B)", wait_st(0x0b));
        ckv("STATUS $CB", st(), 0xcb);
        ck("no DREQ, no DRQ without DMA ENABLE", !top->drq);
        dma_rd16();                            // a -DACK cycle: not ours to answer
        ckv("a -DACK cycle without DMA ENABLE takes nothing", st(), 0xcb);
        bool ok = true, req_drop = true, lanes = true;
        for (int w = 0; w < SECT / 2; w++) {
            if (!wait_st(0x0b)) { ok = false; break; }
            uint16_t v = rd16();
            if (last_oe != 3) lanes = false;
            uint16_t want = pat(0, lba, 2 * w) | (pat(0, lba, 2 * w + 1) << 8);
            if (v != want) { if (ok) printf("    word %d: %04x want %04x\n", w, v, want); ok = false; }
            if (w < SECT / 2 - 1 && (st() & 0x01)) req_drop = false;
        }
        ck("528 words, byte 0 in bits 7..0 (p. 4-2)", ok);
        ck("a word read drives both lanes", lanes);
        ck("REQ drops after every word", req_drop);
        ckv("the controller side saw lun 0", P.lun, 0);
        uint8_t s = status_byte();
        ckv("then status phase, the byte: success", s, 0x00);
        ckv("idle", st(), 0xc0);
        ck("no interrupt with INTE clear", !top->irq);
        P.ack_delay = 3;
    }

    printf("WRITE: a slow controller side holds REQ off\n");
    {
        P.slow = true;
        uint8_t c[6] = {0x0a, 0x00, 0x01, 0x00, 0x01, 0x00};   // sector 1
        ck("CDB taken", command(c, 6));
        ck("data out: BSY REQ, I/O clear", wait_st(0x09));
        ckv("STATUS $C9", st(), 0xc9);
        bool ok = true, req_drop = true;
        for (int w = 0; w < SECT / 2; w++) {
            if (!wait_st(0x09)) { ok = false; break; }
            wr16(0xa000 + w);
            if (w < SECT / 2 - 1 && (st() & 0x01)) req_drop = false;
        }
        ck("528 words given", ok);
        ck("REQ drops after every word", req_drop);
        ckv("status byte", status_byte(), 0x00);
        bool same = true;
        for (int w = 0; w < SECT / 2; w++)
            if (img[0][SECT + 2 * w] != ((0xa000 + w) & 0xff) ||
                img[0][SECT + 2 * w + 1] != ((0xa000 + w) >> 8)) same = false;
        ck("bits 7..0 are the first byte of each pair on the disk", same);
        P.slow = false;
    }

    printf("DATA OUT: a stalled controller side\n");
    {
        P.stall = 40;
        uint8_t i8[6] = {0x0c, 0x00, 0, 0, 0x01, 0x01};
        command(i8, 6);
        wait_st(0x09);
        wr16(0x0201);
        run(30);
        ck("REQ stays off until the controller side has the word", !(st() & 0x01));
        bool all = true;
        for (int i = 0; i < 3; i++) { if (!wait_st(0x09)) all = false; wr16(0x0403); }
        ck("and the rest follow", all);
        ckv("status", status_byte(), 0x00);
        P.stall = 0;
    }

    printf("error status and the LUN (p. 5-4), REQUEST SENSE (p. 5-6)\n");
    {
        uint8_t c[6] = {0x00, 0x20, 0, 0, 0, 0};                 // TDR LUN 1
        ck("CDB taken", command(c, 6));
        ckv("status byte: LUN 1, error", status_byte(), 0x22);
        ckv("cmd_lun from CDB byte 1 bit 5", P.lun, 1);
        ckv("cmd_id the same", P.id, 1);
        uint8_t r[6] = {0x03, 0x20, 0, 0, 0, 0};
        ck("REQUEST SENSE taken", command(r, 6));
        ck("data in", wait_st(0x0b));
        uint16_t w0 = rd16();
        wait_st(0x0b);
        uint16_t w1 = rd16();
        ckv("sense word 0: code in 7..0, byte 1 in 15..8", w0, 0x2004);
        ckv("sense word 1", w1, 0x0000);
        ckv("REQUEST SENSE status: LUN 1, no error", status_byte(), 0x20);
        P.inject = 0xec;
        uint8_t t[6] = {0x00, 0x00, 0, 0, 0, 0};
        command(t, 6);
        ckv("bits 7,6,4..0 are the controller side's, bit 5 the LUN", status_byte(), 0xcc);
        P.inject = 0x00;
        uint8_t t1[6] = {0x01, 0x20, 0, 0, 0, 0};
        present[1] = true;
        command(t1, 6);
        ckv("LUN 1 sets bit 5 whatever the controller side says", status_byte(), 0x20);
        present[1] = false;
        P.inject = -1;
    }

    printf("COPY: the ten-byte CDB (p. 5-19)\n");
    {
        uint8_t c[10] = {0x20, 0x00, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00};
        bool ok = true;
        wait_st(0x00);
        wr8(2, 0);
        for (int i = 0; i < 10; i++) {
            if (!wait_st(0x0d)) { ok = false; break; }
            wr8(0, c[i]);
        }
        ck("REQ for all ten bytes", ok);
        run(10);
        ckv("cmd_len 10", P.len, 10);
        ckv("byte 5 (destination)", P.cdb[5], 0x00);
        ckv("byte 6", P.cdb[6], 0x01);
        ckv("status", status_byte(), 0x00);
        uint8_t d[6] = {0x37, 0x00, 0, 0, 0, 0};    // READ ESDI DEFECT LIST
        ck("$37 is six bytes though class 1 (p. 5-2)", command(d, 6));
        ckv("C/D drops after the sixth", st(), 0xc8);
        run(10);
        ckv("cmd_len 6", P.len, 6);
        ckv("invalid here: error", status_byte(), 0x02);
    }

    printf("the buffer commands (pp. 5-13, 5-15, 5-18)\n");
    {
        uint8_t w[6] = {0x0f, 0, 0, 0, 0x01, 0};          // WRITE SECTOR BUFFER
        ck("$0F taken", command(w, 6));
        ck("data out", wait_st(0x09));
        for (int i = 0; i < SECT / 2; i++) { wait_st(0x09); wr16(0x1234 + i); }
        ckv("status", status_byte(), 0x00);
        uint8_t f[6] = {0x1f, 0x00, 0x03, 0x00, 0x01, 0};   // sector 3
        ck("$1F taken", command(f, 6));
        bool no_data = true;
        for (int i = 0; i < 100; i++) {
            uint8_t s = st();
            if ((s & 0x0f) == 0x0f) break;
            if (s & 0x01) no_data = false;
        }
        ck("$1F: no data phase, BSY until the status phase", no_data);
        ckv("status", rd8(0), 0x00);
        ck("block 3 written from the buffer", img[0][3 * SECT] == 0x34 && img[0][3 * SECT + 1] == 0x12);
        uint8_t r[6] = {0x1e, 0x00, 0x02, 0x00, 0x01, 0};   // sector 2
        ck("$1E taken", command(r, 6));
        no_data = true;
        for (int i = 0; i < 100; i++) {
            uint8_t s = st();
            if ((s & 0x0f) == 0x0f) break;
            if (s & 0x01) no_data = false;
        }
        ck("$1E: no data phase either", no_data);
        ckv("status", rd8(0), 0x00);
        uint8_t e[6] = {0x0e, 0, 0, 0, 0x01, 0};          // READ SECTOR BUFFER
        ck("$0E taken", command(e, 6));
        ck("data in", wait_st(0x0b));
        uint16_t v = rd16();
        ckv("the buffer holds block 2", v, pat(0, 2, 0) | (pat(0, 2, 1) << 8));
        for (int i = 1; i < SECT / 2; i++) { wait_st(0x0b); rd16(); }
        ckv("status", status_byte(), 0x00);
    }

    printf("the interrupt (p. 4-2 IREQ, p. 4-3 MASK bit 1, p. 4-4)\n");
    {
        wr8(3, 0x02);
        uint8_t c[6] = {0x00, 0x00, 0, 0, 0, 0};
        command(c, 6);
        ck("status phase", wait_st(0x0f));
        ckv("IREQ with BSY C/D I/O REQ", st(), 0xef);
        ck("IRQ14", top->irq);
        ckv("status byte", rd8(0), 0x00);
        ck("reading it clears IRQ14", !top->irq);
        ckv("and IREQ, C/D, I/O, BSY", st(), 0xc0);
        wr8(3, 0x00);
        command(c, 6);
        ck("status phase", wait_st(0x0f));
        ckv("INTE clear: no IREQ", st(), 0xcf);
        ck("no IRQ14", !top->irq);
        wr8(3, 0x02);
        ckv("INTE set after the status phase began: still none", st(), 0xcf);
        ck("no IRQ14", !top->irq);
        rd8(0);
        command(c, 6);
        wait_st(0x0f);
        ck("IRQ14", top->irq);
        wr8(3, 0x00);
        ck("cleared by clearing INTE (unverified)", !top->irq);
        ckv("and IREQ with it (unverified)", st(), 0xcf);
        rd8(0);
    }

    printf("DMA (p. 4-3 MASK bit 0, p. 4-4)\n");
    {
        wr8(3, 0x01);
        uint8_t c[6] = {0x08, 0x00, 0x00, 0x00, 0x01, 0x00};
        command(c, 6);
        ck("data in", wait_st(0x0b));
        ckv("DREQ with BSY I/O REQ", st(), 0xdb);
        ck("the DRQ line", top->drq);
        bool ok = true, drop = true;
        for (int w = 0; w < SECT / 2; w++) {
            for (int i = 0; i < 100 && !top->drq; i++) run(1);
            uint16_t v = dma_rd16();
            if (v != (pat(0, 0, 2 * w) | (pat(0, 0, 2 * w + 1) << 8))) ok = false;
            if (w < SECT / 2 - 1 && top->drq) drop = false;
        }
        ck("528 words by -DACK cycles", ok);
        ck("each -DACK clears DRQ", drop);
        ck("status phase", wait_st(0x0f));
        ckv("no DREQ in the status phase", st(), 0xcf);
        ck("nor DRQ", !top->drq);
        ckv("status", rd8(0), 0x00);
        uint8_t w[6] = {0x0a, 0x00, 0x00, 0x00, 0x01, 0x00};
        wait_st(0x00);
        wr8(2, 0);
        ck("command phase", wait_st(0x0d));
        ckv("no DREQ in the command phase", st(), 0xcd);
        ck("nor DRQ", !top->drq);
        for (int i = 0; i < 6; i++) { wait_st(0x0d); wr8(0, w[i]); }
        ck("data out", wait_st(0x09));
        ckv("DREQ with BSY REQ", st(), 0xd9);
        dma_wr16(0xbeef);
        for (int i = 0; i < 100 && !top->drq; i++) run(1);
        top->dack = 1; top->wr = 1; top->din = 0x1111;     // DRQ up: taken
        clk1();
        dma_wr16(0x2222);                                   // DRQ down: not
        for (int wd = 3; wd <= SECT / 2; wd++) {
            for (int i = 0; i < 100 && !top->drq; i++) run(1);
            dma_wr16(0x4000 + wd);
        }
        ckv("status", status_byte(), 0x00);
        ck("words land in order", img[0][0] == 0xef && img[0][1] == 0xbe &&
                                  img[0][2] == 0x11 && img[0][3] == 0x11 &&
                                  img[0][4] == 0x03 && img[0][5] == 0x40);
        wr8(3, 0x00);
        for (int i = 0; i < SECT; i++) img[0][i] = pat(0, 0, i);
    }

    printf("software reset (p. 4-3) mid-command\n");
    {
        wr8(3, 0x03);
        uint8_t c[6] = {0x08, 0x00, 0x00, 0x00, 0x01, 0x00};
        command(c, 6);
        wait_st(0x0b);
        for (int i = 0; i < 10; i++) { wait_st(0x0b); rd16(); }
        int r0 = P.resets;
        wr8(1, 0x00);
        ckv("the controller side is told", P.resets - r0, 1);
        ckv("every status bit cleared", st(), 0xc0);
        ck("no DRQ", !top->drq);
        wr8(2, 0x00);                          // SELECT inside the 100 us
        run(40);
        ckv("SELECT during the reset is not answered", st(), 0xc0);
        run(RESET_TICKS_WAIT);
        uint8_t t[6] = {0x00, 0x00, 0, 0, 0, 0};
        ck("after it, a command", command(t, 6));
        ck("status phase", wait_st(0x0f));
        ckv("the mask was cleared: no IREQ", st(), 0xcf);
        ck("no IRQ14", !top->irq);
        ckv("status byte", rd8(0), 0x00);
        // a reset while the controller side has not taken the command
        P.ack_delay = 1000; P.wait = 1000;
        command(t, 6);
        run(5);
        ck("cmd_valid up", top->cmd_valid);
        wr8(1, 0x00);
        ck("dropped by the reset", !top->cmd_valid);
        P.ack_delay = 3;
        run(RESET_TICKS_WAIT);
        ckv("idle", st(), 0xc0);
    }

    printf("SELECT outside the idle state (p. 4-4)\n");
    {
        uint8_t c[6] = {0x08, 0x00, 0x00, 0x00, 0x01, 0x00};
        command(c, 6);
        wait_st(0x0b);
        rd16();
        wr8(2, 0x00);
        ck("ignored in the data phase", wait_st(0x0b));
        bool ok = true;
        for (int w = 1; w < SECT / 2; w++) {
            wait_st(0x0b);
            if (rd16() != (pat(0, 0, 2 * w) | (pat(0, 0, 2 * w + 1) << 8))) ok = false;
        }
        ck("the transfer carries on", ok);
        ckv("status", status_byte(), 0x00);
        // right after a word whose bits 15..8 were not zero
        uint8_t e[6] = {0x0d, 0x00, 0, 0, 0, 0};          // ECC burst length
        command(e, 6);
        wait_st(0x0b);
        ckv("one byte in a word: bits 15..8 zero", rd16(), 0x0005);
        ckv("status phase after it", status_byte(), 0x00);
        uint8_t z[6] = {0x0e, 0, 0, 0, 0x00, 0};          // block count 0
        command(z, 6);
        bool no_data = true;
        for (int i = 0; i < 100; i++) {
            uint8_t s = st();
            if ((s & 0x0f) == 0x0f) break;
            if (s & 0x01) no_data = false;
        }
        ck("a response of no bytes has no data phase, whatever its direction", no_data);
        ckv("status", rd8(0), 0x00);
    }

    printf("byte accesses and odd lengths\n");
    {
        uint8_t c[6] = {0xec, 0x00, 0, 0, 0, 0x01};      // READ CONFIGURATION
        command(c, 6);
        uint8_t want[10] = {0x00, 0x03, 0x01, 0x03, 0x02, 0x44, 0, 0, 0, 0};
        bool ok = true;
        for (int i = 0; i < 10; i++) {
            if (!wait_st(0x0b)) { ok = false; break; }
            if (rd8(0) != want[i]) ok = false;
        }
        ck("a byte read moves one byte, in order (unverified)", ok);
        ckv("status", status_byte(), 0x00);
        // a wide write in the command phase: bits 7..0 only (p. 4-4)
        wait_st(0x00);
        wr8(2, 0);
        uint8_t s[6] = {0x0b, 0x00, 0, 0x02, 0, 0};
        for (int i = 0; i < 6; i++) { wait_st(0x0d); wr16(0xa500 | s[i]); }
        run(10);
        ckv("command byte from bits 7..0", P.cdb[0], 0x0b);
        ckv("cylinder", P.cdb[3], 0x02);
        uint16_t sw = (wait_st(0x0f), rd16());
        ckv("a word read of the status byte: zero above it", sw, 0x0000);
        // INITIALIZE DRIVE CHARACTERISTICS: 8 bytes out, as the PROM sends them
        uint8_t in[6] = {0x0c, 0x00, 0, 0, 0x01, 0x01};
        command(in, 6);
        ck("data out", wait_st(0x09));
        uint16_t prm[4] = {0xc804, 0x000f, 0x0000, 0x0000};   // 1224 cyl, 15 heads
        for (int i = 0; i < 4; i++) { wait_st(0x09); wr16(prm[i]); }
        ckv("status", status_byte(), 0x00);
        ck("the parameter block in byte order (p. 5-11)",
           P.out.size() == 8 && P.out[0] == 0x04 && P.out[1] == 0xc8 && P.out[2] == 0x0f);
        P.force_len = 3;                       // an odd length (unverified)
        command(in, 6);
        wait_st(0x09); wr16(0x2211);
        wait_st(0x09); wr16(0x4433);
        ckv("odd length: status after the third byte", status_byte(), 0x00);
        ck("three bytes, the fourth dropped",
           P.out.size() == 3 && P.out[0] == 0x11 && P.out[1] == 0x22 && P.out[2] == 0x33);
        P.force_len = -1;
    }

    printf("RESET DRV\n");
    {
        uint8_t c[6] = {0x08, 0x00, 0x00, 0x00, 0x01, 0x00};
        wr8(3, 0x03);
        command(c, 6);
        wait_st(0x0b);
        top->rst = 1; run(2); top->rst = 0; run(2);
        ckv("idle", st(), 0xc0);
        wr8(2, 0);
        ck("answers SELECT at once", wait_st(0x0d, 40));
        wr8(1, 0); run(RESET_TICKS_WAIT);
    }

    top->final();
    delete top;
    printf("tb_omti8621: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
