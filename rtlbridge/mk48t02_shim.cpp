/*
 * mk48t02_shim.cpp - retrochips_mk48t02.h over the verilated MK48T02
 * core, built twice: Vmk48t02 (the MK48T02) and Vmk48t08 (ABITS = 13,
 * no kick start, 256-cycle calibration). Plumbing only; the chip is
 * rtl/mk48t02/mk48t02.sv.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_mk48t02.h"
#include "Vmk48t02.h"
#include "Vmk48t08.h"
#include "verilated.h"

namespace {

struct Part {
    virtual ~Part() {}
    virtual void clock(bool osc) = 0;
    virtual void tick(uint64_t n) = 0;
    virtual uint8_t access(bool write, unsigned a, uint8_t d) = 0;
    virtual void power(bool vcc, bool bat) = 0;
};

template <class M> struct PartOf : Part {
    M *m;
    PartOf() {
        m = new M;
        m->vcc_ok = 1; m->bat_ok = 1;
        m->rst = 1;
        for (int i = 0; i < 4; i++) clock(false);
        m->rst = 0;
        clock(false);
    }
    ~PartOf() { delete m; }
    void clock(bool osc) override {
        m->osc_en = osc;
        m->clk = 0; m->eval();
        m->clk = 1; m->eval();
        m->osc_en = 0; m->wr = 0; m->cs = 0; m->we = 0; m->oe = 0;
        m->eval();
    }
    void tick(uint64_t n) override {
        m->osc_en = 1;
        for (uint64_t i = 0; i < n; i++) {
            m->clk = 0; m->eval();
            m->clk = 1; m->eval();
        }
        m->osc_en = 0;
        m->eval();
    }
    uint8_t access(bool write, unsigned a, uint8_t d) override {
        m->addr = a; m->din = d; m->cs = 1;
        if (write) {
            m->we = 1; m->wr = 1;
            clock(false);
            return 0;
        }
        clock(false);                 /* the read is synchronous */
        m->cs = 1; m->oe = 1; m->eval();
        uint8_t v = m->dout_oe ? m->dout : 0xff;
        m->cs = 0; m->oe = 0; m->eval();
        return v;
    }
    void power(bool vcc, bool bat) override {
        m->vcc_ok = vcc; m->bat_ok = bat;
        clock(false);
    }
};

uint8_t bcd(int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
int bin(uint8_t v) { return (v >> 4) * 10 + (v & 15); }

}  // namespace

struct RetrochipsMk48t02 {
    Part *p;
    unsigned size;
    uint64_t ticks;
};

extern "C" {

RetrochipsMk48t02 *retrochips_mk48t02_new(int part) {
    RetrochipsMk48t02 *r = new RetrochipsMk48t02();
    if (part == RETROCHIPS_MK48T08) { r->p = new PartOf<Vmk48t08>; r->size = 8192; }
    else                            { r->p = new PartOf<Vmk48t02>; r->size = 2048; }
    return r;
}
void retrochips_mk48t02_free(RetrochipsMk48t02 *r) {
    delete r->p;
    delete r;
}
unsigned retrochips_mk48t02_size(const RetrochipsMk48t02 *r) { return r->size; }

void retrochips_mk48t02_tick(RetrochipsMk48t02 *r, uint64_t n) {
    r->p->tick(n);
    r->ticks += n;
}
uint64_t retrochips_mk48t02_ticks(const RetrochipsMk48t02 *r) { return r->ticks; }

uint8_t retrochips_mk48t02_read(RetrochipsMk48t02 *r, unsigned addr) {
    return r->p->access(false, addr & (r->size - 1), 0);
}
void retrochips_mk48t02_write(RetrochipsMk48t02 *r, unsigned addr, uint8_t val) {
    r->p->access(true, addr & (r->size - 1), val);
}

void retrochips_mk48t02_set_time(RetrochipsMk48t02 *r, const RetrochipsMk48t02Time *t) {
    unsigned top = r->size - 8;
    uint8_t ctl = retrochips_mk48t02_read(r, top) & 0x3f;   /* keep S and calibration */
    retrochips_mk48t02_write(r, top, 0x80 | ctl);
    retrochips_mk48t02_write(r, top + RETROCHIPS_MK48T02_SEC, bcd(t->sec));
    retrochips_mk48t02_write(r, top + RETROCHIPS_MK48T02_MIN, bcd(t->min));
    retrochips_mk48t02_write(r, top + RETROCHIPS_MK48T02_HOUR, bcd(t->hour));
    retrochips_mk48t02_write(r, top + RETROCHIPS_MK48T02_DAY, bcd(t->day));
    retrochips_mk48t02_write(r, top + RETROCHIPS_MK48T02_DATE, bcd(t->date));
    retrochips_mk48t02_write(r, top + RETROCHIPS_MK48T02_MONTH, bcd(t->month));
    retrochips_mk48t02_write(r, top + RETROCHIPS_MK48T02_YEAR, bcd(t->year));
    retrochips_mk48t02_write(r, top, ctl);
}
void retrochips_mk48t02_get_time(RetrochipsMk48t02 *r, RetrochipsMk48t02Time *t) {
    unsigned top = r->size - 8;
    uint8_t ctl = retrochips_mk48t02_read(r, top);
    retrochips_mk48t02_write(r, top, ctl | 0x40);
    t->sec   = bin(retrochips_mk48t02_read(r, top + RETROCHIPS_MK48T02_SEC) & 0x7f);
    t->min   = bin(retrochips_mk48t02_read(r, top + RETROCHIPS_MK48T02_MIN) & 0x7f);
    t->hour  = bin(retrochips_mk48t02_read(r, top + RETROCHIPS_MK48T02_HOUR) & 0x3f);
    t->day   = bin(retrochips_mk48t02_read(r, top + RETROCHIPS_MK48T02_DAY) & 0x07);
    t->date  = bin(retrochips_mk48t02_read(r, top + RETROCHIPS_MK48T02_DATE) & 0x3f);
    t->month = bin(retrochips_mk48t02_read(r, top + RETROCHIPS_MK48T02_MONTH) & 0x1f);
    t->year  = bin(retrochips_mk48t02_read(r, top + RETROCHIPS_MK48T02_YEAR));
    retrochips_mk48t02_write(r, top, ctl);
}

void retrochips_mk48t02_load(RetrochipsMk48t02 *r, const uint8_t *buf, unsigned len) {
    if (len > r->size - 8) len = r->size - 8;
    for (unsigned i = 0; i < len; i++) retrochips_mk48t02_write(r, i, buf[i]);
}
void retrochips_mk48t02_save(RetrochipsMk48t02 *r, uint8_t *buf, unsigned len) {
    if (len > r->size - 8) len = r->size - 8;
    for (unsigned i = 0; i < len; i++) buf[i] = retrochips_mk48t02_read(r, i);
}

void retrochips_mk48t02_set_power(RetrochipsMk48t02 *r, int vcc_ok, int bat_ok) {
    r->p->power(!!vcc_ok, !!bat_ok);
}

}  /* extern "C" */
