// tb_i8237a_bus.cpp - the 8237A behind its real pins (i8237a_bus.sv),
// with the testbench playing the processor, the system bus with its
// memory and the external A15..A8 latch (an 8282, p. 2-96 Figure 8), and
// the devices on DREQ/DACK.
//
//     make check-i8237a_bus
//
// Every expected value is from the 8237A data sheet (Intel 1983 handbook,
// pp. 2-88..2-102), page beside each check. One CLK is DIV core clocks.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi8237a_bus.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static Vi8237a_bus *top;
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

static const int DIV = 4;
static int phase;
static bool auto_hlda = true;

// the system
static uint8_t mem[65536];
static uint8_t latch;              // the 8282 holding A15..A8
static bool adstb_q, memw_q, iow_q, ior_q, memr_q;
static unsigned last_addr;
static uint8_t last_bus;
static std::vector<unsigned> mem_rd_addr, mem_wr_addr;
static std::vector<uint8_t> dev_got;
static uint8_t dev_byte = 0x00;
static int dev_reads;
static int memr_clks, eop_low_clks;
static std::vector<int> memw_len;   // CLKs of /MEMW low, per write
static bool cpu_drive;
static uint8_t cpu_byte;

static unsigned addr() { return (unsigned)latch << 8 | top->a_out; }

// resolve the data bus as the board would: the chip, memory under /MEMR,
// the device holding DACK under /IOR, or the processor
static uint8_t bus() {
    if (top->d_oe) return top->d_out;
    if (top->ctl_oe && !top->memr_n) return mem[addr()];
    if (top->ctl_oe && !top->ior_n_out && top->dack != 0xf) return dev_byte;
    if (cpu_drive) return cpu_byte;
    return 0xff;
}

static void clk1() {
    bool en = (++phase % DIV) == 0;
    top->clk_en = en;
    top->eval();
    uint8_t b = bus();
    top->d_in = b;
    top->eval();
    b = bus();
    top->d_in = b;
    // the latch loads on ADSTB's falling edge (p. 2-92)
    if (adstb_q && !top->adstb) latch = last_bus;
    if (top->adstb) last_bus = b;
    // memory written as /MEMW rises; the device takes its byte as /IOW
    // rises; the device's byte has been read as /IOR rises
    bool memw = top->ctl_oe && !top->memw_n, iow = top->ctl_oe && !top->iow_n_out;
    bool ior = top->ctl_oe && !top->ior_n_out, memr = top->ctl_oe && !top->memr_n;
    if (memw_q && !memw) { mem[last_addr] = last_bus; mem_wr_addr.push_back(last_addr); }
    if (iow_q && !iow) dev_got.push_back(last_bus);
    if (ior_q && !ior) dev_reads++;
    if (memr_q && !memr) mem_rd_addr.push_back(last_addr);
    if (memw || iow || memr || ior) { last_addr = addr(); last_bus = b; }
    if (memr && en) memr_clks++;
    if (memw && !memw_q) memw_len.push_back(0);
    if (memw && en) memw_len.back()++;
    if (top->eop_pull && en) eop_low_clks++;
    adstb_q = top->adstb; memw_q = memw; iow_q = iow; ior_q = ior; memr_q = memr;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    if (en && auto_hlda) top->hlda = top->hrq;
}
static void run(int clks) { for (int i = 0; i < clks * DIV; i++) clk1(); }

static void cpu_write(int a, uint8_t v) {
    top->cs_n = 0; top->a_in = a; cpu_drive = true; cpu_byte = v;
    top->iow_n_in = 0;
    for (int i = 0; i < 6; i++) clk1();
    top->iow_n_in = 1;
    for (int i = 0; i < 2; i++) clk1();
    top->cs_n = 1; cpu_drive = false;
    for (int i = 0; i < 4; i++) clk1();
}
static uint8_t cpu_read(int a, bool *driven = nullptr) {
    top->cs_n = 0; top->a_in = a;
    top->ior_n_in = 0;
    for (int i = 0; i < 8; i++) clk1();
    top->eval();
    uint8_t v = top->d_out;
    if (driven) *driven = top->d_oe;
    top->ior_n_in = 1;
    clk1();
    bool after = top->d_oe;
    top->cs_n = 1;
    for (int i = 0; i < 4; i++) clk1();
    if (driven) *driven = *driven && !after;
    return v;
}

static void reset() {
    top->reset = 1; top->cs_n = 1; top->ior_n_in = 1; top->iow_n_in = 1;
    top->hlda = 0; top->ready = 1; top->eop_n = 1; top->dreq = 0;
    run(4);
    top->reset = 0;
    run(2);
    mem_rd_addr.clear(); mem_wr_addr.clear(); dev_got.clear(); dev_reads = 0;
    memr_clks = 0; eop_low_clks = 0; memw_len.clear();
}
static void set_ac(int ch, unsigned a, unsigned c) {
    cpu_write(12, 0);
    cpu_write(ch * 2, a & 0xff); cpu_write(ch * 2, a >> 8);
    cpu_write(ch * 2 + 1, c & 0xff); cpu_write(ch * 2 + 1, c >> 8);
}

static void t_registers() {
    printf("registers through the pins\n");
    reset();
    set_ac(3, 0xbeef, 0x1234);
    cpu_write(12, 0);
    bool d1 = false, d2 = false;
    uint8_t lo = cpu_read(6, &d1), hi = cpu_read(6, &d2);
    ckv("A3..A0 = 0110b reads channel 3's address, low then high (p. 2-95)", hi << 8 | lo, 0xbeef);
    ck("D7..D0 driven during /IOR and let go after it (p. 2-89, Figure 10)", d1 && d2);
    lo = cpu_read(7); hi = cpu_read(7);
    ckv("one long /IOR strobe moves the flip-flop once: count 1234h (p. 2-91)", hi << 8 | lo, 0x1234);
    bool d = true;
    cpu_read(9, &d);
    ck("an Illegal read code is not driven (p. 2-94)", !d);
    ckv("status reads 00h", cpu_read(8), 0x00);
    ck("in the Idle cycle /IOR, /IOW, /MEMR, /MEMW are not driven (p. 2-89, 2-90)", !top->ctl_oe);
    ck("in the Idle cycle A7..A0 are not driven (p. 2-89, 2-90)", !top->a_oe);
}

static void t_fly_read() {
    printf("a block read transfer on the pins\n");
    reset();
    for (int i = 0; i < 4; i++) mem[0x12fe + i] = 0xd0 + i;
    set_ac(1, 0x12fe, 3);
    cpu_write(11, 0x80 | 0x08 | 1);    // block, read, channel 1
    cpu_write(10, 1);                  // unmask
    top->dreq = 2;
    bool dack_low = false;
    for (int i = 0; i < 40 * DIV; i++) {
        clk1();
        if (top->dack == 0xd) { dack_low = true; top->dreq = 0; }
    }
    ck("DACK1 went low: active low after RESET (p. 2-90)", dack_low);
    bool ok = mem_rd_addr.size() == 4;
    for (int i = 0; ok && i < 4; i++) ok = mem_rd_addr[i] == 0x12feu + i;
    ck("memory read at 12FEh..1301h through the latched A15..A8: S1 reloads it at 1300h (p. 2-92)", ok);
    ok = dev_got.size() == 4;
    for (int i = 0; ok && i < 4; i++) ok = dev_got[i] == 0xd0 + i;
    ck("the device took each byte from the bus as /IOW rose (p. 2-90: memory to I/O directly)", ok);
    ck("EOP pulled low for one CLK at the terminal count (p. 2-89)", eop_low_clks == 1);
    ckv("status: channel 1 TC (p. 2-94)", cpu_read(8) & 0xf, 2);
}

static void t_fly_write() {
    printf("a write transfer on the pins, with READY\n");
    reset();
    set_ac(2, 0x4000, 1);
    cpu_write(11, 0x40 | 0x04 | 2);    // single, write, channel 2
    cpu_write(10, 2);
    top->dreq = 4;
    dev_byte = 0x6b;
    int k = 0;
    for (int i = 0; i < 60 * DIV; i++) {
        clk1();
        if (top->dack == 0xb) { if (dev_reads == 1) dev_byte = 0x6c; }
        // the second transfer's memory is slow: READY low for 3 CLKs
        if (!top->memw_n && top->ctl_oe && mem_wr_addr.size() == 1 && k == 0) { top->ready = 0; k = 1; }
        if (k > 0 && k < 3 * DIV) { if (++k == 3 * DIV) top->ready = 1; }
    }
    top->dreq = 0;
    ck("two bytes written at 4000h, 4001h (p. 2-92: I/O to memory)",
       mem_wr_addr.size() == 2 && mem_wr_addr[0] == 0x4000 && mem_wr_addr[1] == 0x4001);
    ck("with the device's bytes, taken off the bus at /MEMW (p. 2-90)", mem[0x4000] == 0x6b && mem[0x4001] == 0x6c);
    ckv("two /IOR ends for the device", dev_reads, 2);
    ck("the first /MEMW is one CLK, a late write (p. 2-97 note 4)", memw_len.size() == 2 && memw_len[0] == 1);
    ck("READY low stretched the second by wait states (p. 2-90, Figure 13)",
       memw_len.size() == 2 && memw_len[1] >= 3);
}

static void t_m2m() {
    printf("memory-to-memory on the pins\n");
    reset();
    for (int i = 0; i < 3; i++) { mem[0x2000 + i] = 0x70 + i; mem[0x2100 + i] = 0; }
    set_ac(0, 0x2000, 2);
    set_ac(1, 0x2100, 2);
    cpu_write(11, 0x80 | 0x08 | 0);
    cpu_write(11, 0x80 | 0x04 | 1);
    cpu_write(8, 0x01);
    cpu_write(9, 4 | 0);
    run(60);
    ck("the bytes came IN on the data bus and went OUT to 2100h..2102h (Figure 12)",
       mem[0x2100] == 0x70 && mem[0x2101] == 0x71 && mem[0x2102] == 0x72);
    ck("three reads at 2000h.. and three writes at 2100h..",
       mem_rd_addr.size() == 3 && mem_wr_addr.size() == 3 && mem_rd_addr[2] == 0x2002 &&
       mem_wr_addr[2] == 0x2102);
    ckv("MEMR two CLKs a byte (S12, S13)", memr_clks, 6);
    ckv("the temporary register read through the pins (p. 2-94)", cpu_read(13), 0x72);
}

static void t_ext_eop() {
    printf("external EOP on the pin, and HLDA\n");
    reset();
    set_ac(3, 0x0000, 20);
    cpu_write(11, 0x80 | 0x08 | 3);
    cpu_write(10, 3);
    top->dreq = 8;
    for (int i = 0; i < 12 * DIV; i++) {
        clk1();
        if (top->dack == 7) top->dreq = 0;
    }
    // a processor read while HLDA is high is not a register read (p. 2-91)
    bool d = true;
    top->cs_n = 0; top->a_in = 8; top->ior_n_in = 0;
    for (int i = 0; i < 6; i++) { clk1(); d = d && !top->d_oe; }
    top->ior_n_in = 1; top->cs_n = 1;
    ck("/CS with /IOR during the service: the chip does not answer", d);
    top->eop_n = 0;
    run(3);
    top->eop_n = 1;
    run(10);
    ck("an external /EOP ends the service (p. 2-89)", !top->hrq && mem_rd_addr.size() < 21);
    cpu_write(12, 0);
    unsigned lo = cpu_read(7), hi = cpu_read(7);
    ckv("the count left is what the transfers before it left (p. 2-93)", hi << 8 | lo, 20 - mem_rd_addr.size());
    ckv("and sets channel 3's TC bit (p. 2-94)", cpu_read(8) & 0xf, 8);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi8237a_bus;
    top->clk = 0; top->eval();
    t_registers();
    t_fly_read();
    t_fly_write();
    t_m2m();
    t_ext_eop();
    top->final();
    delete top;
    printf("tb_i8237a_bus: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
