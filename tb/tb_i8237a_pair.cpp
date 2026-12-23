// tb_i8237a_pair.cpp - two 8237A cores cascaded as a PC/AT's are
// (tb/i8237a_pair_tb_top.sv): controller 1's HRQ is controller 2's
// DREQ0 and controller 2's DACK0 is controller 1's HLDA.
//
//     make check-i8237a_pair
//
// Every expected value is from the 8237A data sheet (Intel 1983 handbook,
// pp. 2-88..2-102): cascade mode on p. 2-91 and Figure 4, priority on
// p. 2-92. The bench plays the processor (HLDA follows HOLD one CLK
// later, p. 2-90), the memory behind both memory ports and the devices.
//
// SPDX-License-Identifier: GPL-2.0-or-later
#include "Vi8237a_pair_tb_top.h"
#include "verilated.h"
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

static Vi8237a_pair_tb_top *top;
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

enum { SI, S0, S1, S2, S3, SW, S4 };
enum { R_CMD = 8, R_STATUS = 8, R_REQ = 9, R_SMASK = 10, R_MODE = 11, R_CLRFF = 12, R_MCLR = 13 };
enum { M_DEMAND = 0x00, M_SINGLE = 0x40, M_BLOCK = 0x80, M_CASCADE = 0xc0, M_WRITE = 0x04, M_READ = 0x08 };

static uint8_t mem[65536];
struct Acc { int chip, ch; unsigned addr; bool wr; uint8_t data; };
static std::vector<Acc> accs;
// per CLK: who has the bus. '1' controller 1 in a transfer (AEN), '2'
// controller 2 in a transfer, 'c' controller 2 cascading (DACK0 to
// controller 1) with controller 1 not yet in a transfer, '.' neither
static std::string bus;
static std::string hold;   // HRQ to the processor per CLK
static int devbytes;

static void clk1(bool en) {
    top->clk_en = en;
    top->dev_din = 0x5a;
    top->eval();
    top->mem1_done = 0; top->mem2_done = 0;
    if (top->mem1_req) {
        top->mem1_done = 1;
        if (top->mem1_wr) mem[top->mem1_addr] = top->mem1_wdata;
        else top->mem1_rdata = mem[top->mem1_addr];
        accs.push_back({1, top->mem1_ch, top->mem1_addr, (bool)top->mem1_wr,
                        top->mem1_wr ? (uint8_t)top->mem1_wdata : mem[top->mem1_addr]});
    }
    if (top->mem2_req) {
        top->mem2_done = 1;
        if (top->mem2_wr) mem[top->mem2_addr] = top->mem2_wdata;
        else top->mem2_rdata = mem[top->mem2_addr];
        accs.push_back({2, top->mem2_ch, top->mem2_addr, (bool)top->mem2_wr,
                        top->mem2_wr ? (uint8_t)top->mem2_wdata : mem[top->mem2_addr]});
    }
    if (en) {
        char c = '.';
        if (top->aen1 && top->aen2) c = '!';
        else if (top->aen1) c = '1';
        else if (top->aen2) c = '2';
        else if (top->dack2_on & 1) c = 'c';
        bus += c;
        hold += top->hrq ? '1' : '0';
    }
    top->eval();
    if (top->dev_wr_stb || top->dev_rd_stb) devbytes++;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->cs1 = 0; top->cs2 = 0; top->rd = 0; top->wr = 0;
    top->mem1_done = 0; top->mem2_done = 0;
    top->eval();
}
static void period() {
    clk1(false); clk1(false); clk1(true);
    top->hlda = top->hrq;
}
static void run(int n) { for (int i = 0; i < n; i++) period(); }

// controller 1 at chip select 1, controller 2 at chip select 2; register
// numbers as on one chip (the AT's 16-bit controller takes its registers
// at even byte addresses: that is the board's decode, not the chip's)
static void wrr(int chip, int a, uint8_t v) {
    (chip == 1 ? top->cs1 : top->cs2) = 1;
    top->wr = 1; top->a = a; top->din = v;
    clk1(false);
}
static uint8_t rdr(int chip, int a) {
    (chip == 1 ? top->cs1 : top->cs2) = 1;
    top->rd = 1; top->a = a; top->eval();
    uint8_t v = top->dout;
    clk1(false);
    return v;
}
static void set_ac(int chip, int ch, unsigned addr, unsigned cnt) {
    wrr(chip, R_CLRFF, 0);
    wrr(chip, ch * 2, addr & 0xff); wrr(chip, ch * 2, addr >> 8);
    wrr(chip, ch * 2 + 1, cnt & 0xff); wrr(chip, ch * 2 + 1, cnt >> 8);
}

static void reset() {
    top->rst = 1; top->hlda = 0; top->ready = 1; top->eop_ext = 0;
    top->dreq1 = 0; top->dreq2 = 0;
    run(2);
    top->rst = 0;
    run(1);
    // the AT BIOS's setup: channel 4 in cascade mode and unmasked
    wrr(2, R_MODE, M_CASCADE | 0);
    wrr(2, R_SMASK, 0 | 0);
    accs.clear(); bus.clear(); hold.clear(); devbytes = 0;
}

static std::string squeeze(const std::string &s) {
    std::string o;
    for (char c : s) if (o.empty() || o.back() != c) o += c;
    return o;
}

static void t_cascade_block() {
    printf("controller 1 through controller 2's cascade channel\n");
    reset();
    for (int i = 0; i < 4; i++) mem[0x1000 + i] = 0x30 + i;
    set_ac(1, 2, 0x1000, 3);            // the floppy's channel 2
    wrr(1, R_MODE, M_BLOCK | M_READ | 2);
    wrr(1, R_SMASK, 2);
    top->dreq1 = 4;
    bool hrq1_first = false;
    for (int i = 0; i < 40; i++) {
        period();
        if (i == 0) hrq1_first = top->hrq1 && !top->hrq;
        if (top->dack1_on & 4) top->dreq1 = 0;
    }
    ck("controller 1's HRQ comes first; the processor's HOLD not yet (p. 2-91)", hrq1_first);
    cks("HOLD to the processor through controller 2 (p. 2-91)", squeeze(hold), "010");
    bool held = bus.size() == hold.size();
    for (size_t i = 0; held && i < bus.size(); i++)
        if (bus[i] == 'c' || bus[i] == '1') held = hold[i] == '1';
    ck("HOLD stays up for the whole cascade service (p. 2-91: HRQ is passed on)", held);
    // controller 2 samples its DREQ0 (controller 1's HRQ) every CLK, so
    // its cascade outlasts controller 1's last S4 by the one CLK in which
    // it sees HRQ gone (p. 2-90: DREQ sampled each CLK)
    cks("the bus: controller 2 cascades, controller 1 transfers, controller 2 lets go (p. 2-91)",
        squeeze(bus), ".c1c.");
    ck("controller 2 drives no AEN in cascade mode (p. 2-91)", bus.find('2') == std::string::npos &&
       bus.find('!') == std::string::npos);
    bool ok = accs.size() == 4;
    for (int i = 0; ok && i < 4; i++) ok = accs[i].chip == 1 && accs[i].ch == 2 && accs[i].addr == 0x1000u + i && !accs[i].wr;
    ck("four reads at 1000h..1003h, all from controller 1's port, channel 2", ok);
    ckv("four bytes to the device", devbytes, 4);
    ckv("controller 1 status: TC on channel 2", rdr(1, R_STATUS) & 0xf, 4);
    ckv("controller 2 status: no TC (a cascade channel makes none)", rdr(2, R_STATUS) & 0xf, 0);
    ck("DACK4 dropped with controller 1's HRQ (p. 2-91)", !(top->dack2_on & 1) && !top->hrq);
    // controller 1 is programmable again once DACK4 (its HLDA) is gone
    set_ac(1, 2, 0x2000, 0);
    wrr(1, R_CLRFF, 0);
    ckv("controller 1 accepts programming after the service (p. 2-95)", rdr(1, 4) | rdr(1, 4) << 8, 0x2000);
}

static void t_single_releases() {
    printf("single mode on controller 1: the chain released after every byte\n");
    reset();
    set_ac(1, 1, 0x0400, 2);            // the tape's channel 1, three bytes
    wrr(1, R_MODE, M_SINGLE | M_WRITE | 1);
    wrr(1, R_SMASK, 1);
    top->dreq1 = 2;
    run(60);
    top->dreq1 = 0;
    cks("three cascade services, each one byte, HOLD released between (p. 2-91)",
        squeeze(bus), ".c1c.c1c.c1c.");
    ckv("three bytes written", accs.size(), 3);
    ck("the bytes went to 0400h..0402h, the device's 5Ah",
       accs.size() == 3 && accs[2].addr == 0x0402 && accs[2].wr && accs[2].data == 0x5a);
}

static void t_priority_across() {
    printf("controller 2's own channel against the cascade\n");
    reset();
    set_ac(1, 3, 0x3000, 3);
    wrr(1, R_MODE, M_BLOCK | M_READ | 3);
    wrr(1, R_SMASK, 3);
    set_ac(2, 1, 0x5000, 1);            // channel 5
    wrr(2, R_MODE, M_SINGLE | M_READ | 1);
    wrr(2, R_SMASK, 1);
    top->dreq1 = 8;
    run(4);
    top->dreq2 = 1;                      // DREQ5 (dreq2 is DREQ7..5) while controller 1 transfers
    for (int i = 0; i < 60; i++) {
        period();
        if (top->dack1_on & 8) top->dreq1 = 0;
    }
    top->dreq2 = 0;
    std::string who;
    for (auto &a : accs) who += char('0' + a.chip);
    cks("channel 5 waits for the cascade's block to finish, then is served (p. 2-92)",
        who, "111122");
    cks("the bus: cascade, controller 1, then controller 2's own transfers",
        squeeze(bus).substr(0, 6), ".c1c.2");
    // with rotating priority channel 5 is the highest once channel 4 has
    // been granted, and it still waits for the cascade to end (p. 2-92:
    // the others cannot interfere until the service is completed)
    reset();
    wrr(2, R_CMD, 0x10);
    set_ac(1, 3, 0x3000, 3);
    wrr(1, R_MODE, M_BLOCK | M_READ | 3);
    wrr(1, R_SMASK, 3);
    set_ac(2, 1, 0x5000, 0);
    wrr(2, R_MODE, M_SINGLE | M_READ | 1);
    wrr(2, R_SMASK, 1);
    top->dreq1 = 8;
    run(4);
    top->dreq2 = 1;
    for (int i = 0; i < 60; i++) {
        period();
        if (top->dack1_on & 8) top->dreq1 = 0;
    }
    top->dreq2 = 0;
    who.clear();
    for (auto &a : accs) who += char('0' + a.chip);
    cks("rotating: channel 5 still waits for the cascade's block (p. 2-92)", who, "11112");
    // channel 4 has the higher fixed priority: both asking at once, the
    // cascade wins (p. 2-92: channel 0 highest)
    reset();
    set_ac(1, 0, 0x0100, 0);
    wrr(1, R_MODE, M_SINGLE | M_READ | 0);
    wrr(1, R_SMASK, 0);
    set_ac(2, 2, 0x0200, 0);
    wrr(2, R_MODE, M_SINGLE | M_READ | 2);
    wrr(2, R_SMASK, 2);
    // both asking while controller 2 is disabled, then enabled together
    wrr(2, R_CMD, 0x04);
    top->dreq1 = 1; top->dreq2 = 2;      // DREQ0 and DREQ6
    hold.clear();
    run(6);
    ck("controller 1 asks (its HRQ is DREQ4)", top->hrq1);
    ck("controller 2 disabled: no HOLD at all (p. 2-93)", hold.find('1') == std::string::npos);
    wrr(2, R_CMD, 0x00);
    for (int i = 0; i < 40; i++) {
        period();
        if (top->dack1_on & 1) top->dreq1 = 0;
        if (top->dack2_on & 4) top->dreq2 = 0;
    }
    who.clear();
    for (auto &a : accs) who += char('0' + a.chip);
    cks("channel 4 (the cascade) before channel 6: fixed priority (p. 2-92)", who, "12");

}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vi8237a_pair_tb_top;
    top->clk = 0; top->eval();
    t_cascade_block();
    t_single_releases();
    t_priority_across();
    top->final();
    delete top;
    printf("tb_i8237a_pair: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
