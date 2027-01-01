/*
 * tms9914a_shim.cpp - retrochips_tms9914a.h over the verilated TMS9914A
 * core.
 *
 * Plumbing only; the chip is rtl/tms9914a/tms9914a.sv. One phi tick is two
 * core clocks, `tick` high on the first, as tb_tms9914a runs it. A register
 * access is one core clock with cs and rd or wr and no tick.
 *
 * The cable helpers are the other end of the wires, stepped once per phi
 * tick: a talker (DIO, DAV, and ATN/EOI for the byte) that waits for the
 * part's NRFD to go false and its NDAC to go false, and a listener (NRFD,
 * NDAC) that takes a byte when it sees DAV.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_tms9914a.h"
#include "Vtms9914a.h"
#include "verilated.h"

struct RetrochipsTms9914a {
    Vtms9914a *m;
    uint64_t ticks;
    RetrochipsTms9914aLines host;       // what set_lines() says

    // an outside talker
    uint16_t put_q[256];                // bits 0..7 byte, 8 atn, 9 eoi
    unsigned put_head, put_n;
    int tk_state;                       // 0 idle, 1 ATN settle, 2 wait ready, 3 DAV up, 4 wait done
    unsigned tk_wait;
    RetrochipsTms9914aLines tk;         // what the talker drives
    bool tk_dav;

    // an outside listener
    bool ls_on;
    int ls_state;                       // 0 not ready, 1 ready, 2 latched, 3 wait DAV end
    bool ls_nrfd, ls_ndac;
    uint16_t get_q[256];
    unsigned get_head, get_n;
};

static void drive(RetrochipsTms9914a *a) {
    Vtms9914a *m = a->m;
    const RetrochipsTms9914aLines &h = a->host;
    m->ext_atn  = h.atn  || a->tk.atn;
    m->ext_dav  = h.dav  || a->tk_dav;
    m->ext_ndac = h.ndac || (a->ls_on && a->ls_ndac);
    m->ext_nrfd = h.nrfd || (a->ls_on && a->ls_nrfd);
    m->ext_eoi  = h.eoi  || a->tk.eoi;
    m->ext_srq  = h.srq;
    m->ext_ifc  = h.ifc;
    m->ext_ren  = h.ren;
    m->ext_dio  = h.dio | a->tk.dio;
}

static void clock(RetrochipsTms9914a *a, bool tick) {
    Vtms9914a *m = a->m;
    drive(a);
    m->tick = tick;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    m->tick = 0;
    m->cs = 0; m->rd = 0; m->wr = 0;
    m->eval();
}

static void talker_step(RetrochipsTms9914a *a) {
    Vtms9914a *m = a->m;
    switch (a->tk_state) {
    case 0:
        if (a->put_n) {
            uint16_t it = a->put_q[a->put_head];
            a->tk.atn = (it >> 8) & 1;
            a->tk.eoi = (it >> 9) & 1;
            a->tk.dio = (uint8_t)it;
            a->tk_wait = 4;                 // an acceptor has a moment to answer ATN
            a->tk_state = 1;
        }
        break;
    case 1:
        if (--a->tk_wait == 0) a->tk_state = 2;
        break;
    case 2:
        if (!m->nrfd_out) { a->tk_dav = true; a->tk_state = 3; }
        break;
    case 3:
        if (!m->ndac_out) {
            a->tk_dav = false;
            a->tk.dio = 0; a->tk.eoi = 0;
            a->tk_wait = 2;
            a->tk_state = 4;
        }
        break;
    case 4:
        if (--a->tk_wait == 0) {
            a->put_head = (a->put_head + 1) & 255;
            a->put_n--;
            a->tk.atn = 0;
            a->tk_state = 0;
        }
        break;
    }
}

static void listener_step(RetrochipsTms9914a *a) {
    Vtms9914a *m = a->m;
    if (!a->ls_on) { a->ls_state = 0; a->ls_nrfd = a->ls_ndac = false; return; }
    switch (a->ls_state) {
    case 0:                                 // not ready, nothing accepted
        a->ls_nrfd = true; a->ls_ndac = true;
        a->ls_state = 1;
        break;
    case 1:                                 // ready for data
        a->ls_nrfd = false; a->ls_ndac = true;
        if (m->dav_out) {
            if (a->get_n < 256) {
                unsigned i = (a->get_head + a->get_n) & 255;
                a->get_q[i] = (uint16_t)(m->dio_out | (m->eoi_out << 8));
                a->get_n++;
            }
            a->ls_nrfd = true;              // not ready again
            a->ls_ndac = false;             // accepted
            a->ls_state = 3;
        }
        break;
    case 3:
        if (!m->dav_out) { a->ls_ndac = true; a->ls_state = 1; }
        break;
    }
}

extern "C" {

RetrochipsTms9914a *retrochips_tms9914a_new(void) {
    RetrochipsTms9914a *a = new RetrochipsTms9914a();
    a->m = new Vtms9914a;
    retrochips_tms9914a_reset(a);
    return a;
}

void retrochips_tms9914a_free(RetrochipsTms9914a *a) {
    delete a->m;
    delete a;
}

void retrochips_tms9914a_reset(RetrochipsTms9914a *a) {
    a->m->rst = 1;
    clock(a, false); clock(a, false);
    a->m->rst = 0;
    clock(a, false);
}

void retrochips_tms9914a_tick(RetrochipsTms9914a *a, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) {
        clock(a, true);
        clock(a, false);
        talker_step(a);
        listener_step(a);
        a->ticks++;
    }
}

uint64_t retrochips_tms9914a_ticks(const RetrochipsTms9914a *a) { return a->ticks; }

int retrochips_tms9914a_readable(int rs) { return (rs & 7) != 4 && (rs & 7) != 5; }

uint8_t retrochips_tms9914a_read(RetrochipsTms9914a *a, int rs) {
    Vtms9914a *m = a->m;
    drive(a);
    m->cs = 1; m->rd = 1; m->wr = 0; m->rs = rs & 7;
    m->eval();
    uint8_t v = m->dout;
    clock(a, false);
    return v;
}

void retrochips_tms9914a_write(RetrochipsTms9914a *a, int rs, uint8_t val) {
    Vtms9914a *m = a->m;
    drive(a);
    m->cs = 1; m->rd = 0; m->wr = 1; m->rs = rs & 7; m->din = val;
    clock(a, false);
}

uint8_t retrochips_tms9914a_peek(RetrochipsTms9914a *a, int rs) {
    Vtms9914a *m = a->m;
    drive(a);
    m->cs = 0; m->rd = 0; m->wr = 0; m->rs = rs & 7;
    m->eval();
    return m->dout;
}

uint8_t retrochips_tms9914a_dma_read(RetrochipsTms9914a *a) {
    Vtms9914a *m = a->m;
    drive(a);
    m->dma_gr = 1;
    m->cs = 1; m->rd = 1; m->wr = 0; m->rs = 7;
    m->eval();
    uint8_t v = m->dout;
    clock(a, false);
    m->dma_gr = 0;
    m->eval();
    return v;
}

void retrochips_tms9914a_dma_write(RetrochipsTms9914a *a, uint8_t val) {
    Vtms9914a *m = a->m;
    drive(a);
    m->dma_gr = 1;
    m->cs = 1; m->rd = 0; m->wr = 1; m->rs = 7; m->din = val;
    clock(a, false);
    m->dma_gr = 0;
    m->eval();
}

void retrochips_tms9914a_set_lines(RetrochipsTms9914a *a, const RetrochipsTms9914aLines *l) {
    a->host = *l;
    drive(a);
    a->m->eval();
}

void retrochips_tms9914a_get_pins(RetrochipsTms9914a *a, RetrochipsTms9914aPins *p) {
    Vtms9914a *m = a->m;
    m->eval();
    p->out.atn = m->atn_out; p->out.dav = m->dav_out; p->out.ndac = m->ndac_out;
    p->out.nrfd = m->nrfd_out; p->out.eoi = m->eoi_out; p->out.srq = m->srq_out;
    p->out.ifc = m->ifc_out; p->out.ren = m->ren_out; p->out.dio = m->dio_out;
    p->int_pull = m->int_pull; p->tr = m->tr; p->accrq = m->accrq;
    p->te = m->te; p->cic = m->cic;
}

int retrochips_tms9914a_int(RetrochipsTms9914a *a) {
    a->m->eval();
    return a->m->int_pull;
}

int retrochips_tms9914a_put(RetrochipsTms9914a *a, uint8_t byte, int atn, int eoi) {
    if (a->put_n >= 256) return 0;
    a->put_q[(a->put_head + a->put_n) & 255] =
        (uint16_t)(byte | ((atn != 0) << 8) | ((eoi != 0) << 9));
    a->put_n++;
    return 1;
}

unsigned retrochips_tms9914a_put_pending(const RetrochipsTms9914a *a) { return a->put_n; }

void retrochips_tms9914a_listen(RetrochipsTms9914a *a, int on) { a->ls_on = on != 0; }

int retrochips_tms9914a_get(RetrochipsTms9914a *a, uint8_t *byte, int *eoi) {
    if (!a->get_n) return 0;
    uint16_t v = a->get_q[a->get_head];
    if (byte) *byte = (uint8_t)v;
    if (eoi) *eoi = (v >> 8) & 1;
    a->get_head = (a->get_head + 1) & 255;
    a->get_n--;
    return 1;
}

}  /* extern "C" */
