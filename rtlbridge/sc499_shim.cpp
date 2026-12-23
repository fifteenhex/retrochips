/*
 * sc499_shim.cpp - retrochips_sc499.h over the verilated SC-499 board
 * (rtl/sc499/sc499.sv).
 *
 * Plumbing only: one model clock per microsecond with `tick` high on
 * every one; the drive-side port is served on every clock from a command
 * mailbox, a pending response and two byte queues the host fills and
 * empties with the drive_* calls.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_sc499.h"
#include "Vsc499.h"
#include "verilated.h"

enum { QN = 2048 };

struct RetrochipsSc499 {
    Vsc499 *m;
    uint64_t us;
    bool cmd_full;          // a command taken, not yet handed to the host
    uint8_t cmd;
    int rsp;                // a response queued, -1 for none
    uint8_t di[QN];         // READ bytes for the board
    int di_h, di_n;
    uint8_t dq[QN];         // WRITE bytes from the board
    int dq_h, dq_n;
    bool reset_seen, in_reset;
};

// the drive side's inputs from the queues as they stand now
static void drive_inputs(RetrochipsSc499 *e) {
    Vsc499 *m = e->m;
    m->eval();
    m->cmd_ready = m->cmd_valid && !e->cmd_full;
    m->rsp_valid = m->rsp_ready && e->rsp >= 0;
    m->rsp_code = e->rsp < 0 ? 0 : e->rsp;
    m->di_valid = e->di_n > 0;
    m->di_byte = e->di_n > 0 ? e->di[e->di_h] : 0;
    m->do_ready = e->dq_n < QN;
    m->eval();
}

static void step(RetrochipsSc499 *e) {
    Vsc499 *m = e->m;
    m->tick = 1;
    drive_inputs(e);
    bool f_cmd = m->cmd_valid && m->cmd_ready;
    uint8_t cb = m->cmd_byte;
    bool f_rsp = m->rsp_valid && m->rsp_ready;
    bool f_di = m->di_valid && m->di_ready;
    bool f_do = m->do_valid && m->do_ready;
    uint8_t ob = m->do_byte;
    m->clk = 0; m->eval();
    m->clk = 1; m->eval();
    e->us++;
    if (f_cmd) {
        e->cmd_full = true; e->cmd = cb;
        e->di_n = 0; e->di_h = 0;          // a new command cancels queued data
    }
    if (f_rsp) e->rsp = -1;
    if (f_di) { e->di_h = (e->di_h + 1) % QN; e->di_n--; }
    if (f_do) { e->dq[(e->dq_h + e->dq_n) % QN] = ob; e->dq_n++; }
    if (m->drv_reset) {
        if (!e->in_reset) e->reset_seen = true;
        e->in_reset = true;
        e->cmd_full = false; e->rsp = -1; e->di_n = 0; e->di_h = 0;
    } else e->in_reset = false;
    m->cs = 0; m->rd = 0; m->wr = 0; m->dack = 0; m->tc = 0;
    m->eval();
}

extern "C" {

RetrochipsSc499 *retrochips_sc499_new(void) {
    RetrochipsSc499 *e = new RetrochipsSc499();
    e->m = new Vsc499;
    e->rsp = -1;
    e->m->cart_in = 1;
    retrochips_sc499_reset(e);
    return e;
}
void retrochips_sc499_free(RetrochipsSc499 *e) { delete e->m; delete e; }

void retrochips_sc499_reset(RetrochipsSc499 *e) {
    e->m->rst = 1;
    step(e); step(e);
    e->m->rst = 0;
    step(e);
}

void retrochips_sc499_tick(RetrochipsSc499 *e, uint64_t n) {
    for (uint64_t i = 0; i < n; i++) step(e);
}
uint64_t retrochips_sc499_us(const RetrochipsSc499 *e) { return e->us; }

uint8_t retrochips_sc499_read(RetrochipsSc499 *e, int port) {
    Vsc499 *m = e->m;
    m->cs = 1; m->rd = 1; m->a = port & 3;
    drive_inputs(e);
    uint8_t v = m->dout_oe ? m->dout : 0xff;
    step(e);
    return v;
}
void retrochips_sc499_write(RetrochipsSc499 *e, int port, uint8_t val) {
    Vsc499 *m = e->m;
    m->cs = 1; m->wr = 1; m->a = port & 3; m->din = val;
    step(e);
}

int retrochips_sc499_irq(RetrochipsSc499 *e) { return e->m->irq; }
int retrochips_sc499_irq_oe(RetrochipsSc499 *e) { return e->m->irq_oe; }
int retrochips_sc499_drq(RetrochipsSc499 *e) { drive_inputs(e); return e->m->drq; }

int retrochips_sc499_dack_read(RetrochipsSc499 *e, int tc, uint8_t *byte) {
    Vsc499 *m = e->m;
    drive_inputs(e);
    if (!m->drq) return 0;
    m->dack = 1; m->rd = 1; m->tc = tc ? 1 : 0;
    drive_inputs(e);
    *byte = m->dout;
    step(e);
    return 1;
}
int retrochips_sc499_dack_write(RetrochipsSc499 *e, uint8_t byte, int tc) {
    Vsc499 *m = e->m;
    drive_inputs(e);
    if (!m->drq) return 0;
    m->dack = 1; m->wr = 1; m->din = byte; m->tc = tc ? 1 : 0;
    step(e);
    return 1;
}

int retrochips_sc499_drive_command(RetrochipsSc499 *e, uint8_t *cmd) {
    if (!e->cmd_full) return 0;
    *cmd = e->cmd;
    e->cmd_full = false;
    return 1;
}
int retrochips_sc499_drive_wants_response(RetrochipsSc499 *e) {
    return e->m->rsp_ready && e->rsp < 0;
}
void retrochips_sc499_drive_respond(RetrochipsSc499 *e, int code) { e->rsp = code & 7; }

int retrochips_sc499_drive_put(RetrochipsSc499 *e, const uint8_t *buf, int n) {
    int i;
    for (i = 0; i < n && e->di_n < QN; i++) {
        e->di[(e->di_h + e->di_n) % QN] = buf[i];
        e->di_n++;
    }
    return i;
}
int retrochips_sc499_drive_get(RetrochipsSc499 *e, uint8_t *buf, int max) {
    int i;
    for (i = 0; i < max && e->dq_n > 0; i++) {
        buf[i] = e->dq[e->dq_h];
        e->dq_h = (e->dq_h + 1) % QN;
        e->dq_n--;
    }
    return i;
}
void retrochips_sc499_drive_set(RetrochipsSc499 *e, int cart_in, int wprot, int at_bot) {
    e->m->cart_in = cart_in ? 1 : 0;
    e->m->wprot = wprot ? 1 : 0;
    e->m->at_bot = at_bot ? 1 : 0;
}
int retrochips_sc499_drive_reset(RetrochipsSc499 *e) {
    int r = e->reset_seen;
    e->reset_seen = false;
    return r;
}

}  /* extern "C" */
