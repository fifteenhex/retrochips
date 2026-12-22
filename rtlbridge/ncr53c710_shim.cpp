/*
 * ncr53c710_shim.cpp - retrochips_ncr53c710.h over the verilated 53C710.
 *
 * Plumbing only; the chip is rtl/ncr53c710/ncr53c710.sv. Two models: the
 * chip alone (RAW), and the chip with rtl/scsi/scsi_target.sv on one bus
 * (ncr53c710_scsi_bus, TARGET). Both have the same host-side ports, so one
 * template drives either.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "retrochips_ncr53c710.h"
#include "Vncr53c710.h"
#include "Vncr53c710_scsi_bus.h"
#include "verilated.h"

#include <cstdlib>
#include <cstring>

struct RetrochipsNcr53c710 {
    int variant;
    Vncr53c710 *raw;
    Vncr53c710_scsi_bus *tgt;
    uint64_t ticks;
    int little;
    uint32_t self_base;
    int self_on;
    void *mem_opaque;
    RetrochipsNcr53c710MemRead mrd;
    RetrochipsNcr53c710MemWrite mwr;
    uint32_t others;
    // the target's host
    uint8_t ids;
    void *t_opaque;
    RetrochipsNcr53c710CmdFn cmdfn;
    RetrochipsNcr53c710DoneFn donefn;
    RetrochipsNcr53c710Cmd cmd;
    int acked;
    uint32_t dpos, opos;
    bool f_cmd, f_rsp, f_di, f_do;     // handshakes the next edge completes
};

// the bytes of a `size`-byte number on the data bus lanes (data manual
// p. 2-7: big endian puts A1..A0 = 00 on D31..24)
static int lane_shift(uint32_t a, int size, int little) {
    return little ? 8 * int(a & 3) : 8 * (4 - int(a & 3) - size);
}
static uint32_t mask_of(int size) { return size == 4 ? 0xffffffffu : (1u << (8 * size)) - 1; }

// answer the chip's memory request, if any, before the clock edge
template <typename M> static void memory(RetrochipsNcr53c710 *c, M *m) {
    m->mack = 0; m->merr = 0; m->mself = 0;
    if (!m->mreq) return;
    uint32_t a = m->maddr;
    int size = m->msiz == 1 ? 1 : m->msiz == 2 ? 2 : 4;
    if (c->self_on && (a & ~63u) == c->self_base) {
        m->mself = 1; m->mack = 1;
        return;
    }
    int sh = lane_shift(a, size, c->little);
    if (m->mwr) {
        uint32_t v = (uint32_t(m->mwdata) >> sh) & mask_of(size);
        int err = c->mwr ? c->mwr(c->mem_opaque, a, size, v) : 1;
        if (err) m->merr = 1; else m->mack = 1;
    } else {
        uint32_t v = 0;
        int err = c->mrd ? c->mrd(c->mem_opaque, a, size, &v) : 1;
        if (err) { m->merr = 1; return; }
        m->mrdata = (v & mask_of(size)) << sh;
        m->mack = 1;
    }
}

static void scsi_raw(RetrochipsNcr53c710 *c) {
    Vncr53c710 *m = c->raw;
    uint32_t p = retrochips_ncr53c710_get_pulls(c) | c->others;
    m->db_n = ~(p >> 10) & 0xff;
    m->dbp_n = !((p >> 9) & 1); m->bsy_n = !((p >> 8) & 1); m->sel_n = !((p >> 7) & 1);
    m->atn_n = !((p >> 6) & 1); m->req_n = !((p >> 5) & 1); m->ack_n = !((p >> 4) & 1);
    m->cd_n = !((p >> 3) & 1); m->io_n = !((p >> 2) & 1); m->msg_n = !((p >> 1) & 1);
    m->rst_n = !(p & 1);
}

// the target's host port, before the edge; what the edge completes, after
static void target_pre(RetrochipsNcr53c710 *c) {
    Vncr53c710_scsi_bus *m = c->tgt;
    m->id_mask = c->ids;
    m->ext_pull = c->others & 0x3ffff;
    c->f_cmd = false;
    m->cmd_ack = 0;
    if (m->cmd_valid && !c->acked) {
        RetrochipsNcr53c710Cmd *k = &c->cmd;
        memset(k, 0, sizeof *k);
        k->id = m->cmd_id;
        k->lun = m->cmd_lun;
        k->cdb_len = m->cmd_len;
        for (int i = 0; i < 16; i++)
            k->cdb[i] = (m->cmd_cdb[3 - i / 4] >> (24 - 8 * (i % 4))) & 0xff;
        if (c->cmdfn) c->cmdfn(c->t_opaque, k);
        else k->status = 2;
        if (!k->data) k->len = 0;
        c->dpos = c->opos = 0;
        m->cmd_ack = 1;
        c->f_cmd = true;
    }
    m->rsp_valid = m->rsp_ready;
    m->rsp_dir = c->cmd.dir;
    m->rsp_len = c->cmd.len;
    m->rsp_status = c->cmd.status;
    c->f_rsp = m->rsp_valid && m->rsp_ready;
    m->di_valid = c->cmd.dir == 1 && c->dpos < c->cmd.len;
    m->di_byte = m->di_valid ? c->cmd.data[c->dpos] : 0;
    c->f_di = m->di_valid && m->di_ready;
    m->do_ready = 1;
    c->f_do = m->do_valid && m->do_ready;
}
static void target_post(RetrochipsNcr53c710 *c, uint8_t do_byte) {
    if (c->f_cmd) c->acked = 1;
    if (c->f_rsp) c->acked = 0;
    if (c->f_di) c->dpos++;
    if (c->f_do && c->opos < c->cmd.len) {
        c->cmd.data[c->opos++] = do_byte;
        if (c->opos == c->cmd.len && c->donefn) c->donefn(c->t_opaque, &c->cmd);
    }
}

template <typename M> static void edge(RetrochipsNcr53c710 *c, M *m) {
    m->sclk_en = 1; m->bclk_en = 1;
    m->big_lit = !c->little;
    m->clk = 0; m->eval();
    memory(c, m);
    m->eval();
    m->clk = 1; m->eval();
    c->ticks++;
}
static void step(RetrochipsNcr53c710 *c) {
    if (c->variant == RETROCHIPS_NCR53C710_TARGET) {
        Vncr53c710_scsi_bus *m = c->tgt;
        m->tgt_tick = 1;
        target_pre(c);
        uint8_t dob = m->do_byte;
        edge(c, m);
        target_post(c, dob);
        m->cs = 0;
        m->eval();
    } else {
        scsi_raw(c);
        edge(c, c->raw);
        c->raw->cs = 0;
        c->raw->eval();
    }
}

template <typename M> static uint32_t access(RetrochipsNcr53c710 *c, M *m, int rw, int la,
                                             int be, uint32_t d) {
    m->cs = 1; m->rw = rw; m->a = la & 15; m->be = be; m->din = d;
    m->eval();
    uint32_t r = m->dout;
    step(c);
    return r;
}
template <typename M> static uint8_t peek(M *m, int addr) {
    m->cs = 0; m->a = (addr >> 2) & 15; m->eval();
    return (m->dout >> (8 * (addr & 3))) & 0xff;
}

extern "C" {

RetrochipsNcr53c710 *retrochips_ncr53c710_new(int variant) {
    RetrochipsNcr53c710 *c = new RetrochipsNcr53c710();
    c->variant = variant;
    if (variant == RETROCHIPS_NCR53C710_TARGET) {
        c->tgt = new Vncr53c710_scsi_bus;
        c->tgt->abrt_n = 1;
    } else {
        c->raw = new Vncr53c710;
        c->raw->abrt_n = 1;
    }
    retrochips_ncr53c710_reset(c);
    return c;
}

void retrochips_ncr53c710_free(RetrochipsNcr53c710 *c) {
    delete c->raw;
    delete c->tgt;
    delete c;
}

void retrochips_ncr53c710_reset(RetrochipsNcr53c710 *c) {
    for (int i = 0; i < 4; i++) {
        if (c->tgt) c->tgt->rst = i < 3; else c->raw->rst = i < 3;
        step(c);
    }
}

void retrochips_ncr53c710_set_memory(RetrochipsNcr53c710 *c, void *opaque,
                                     RetrochipsNcr53c710MemRead rd, RetrochipsNcr53c710MemWrite wr) {
    c->mem_opaque = opaque; c->mrd = rd; c->mwr = wr;
}
void retrochips_ncr53c710_set_little_endian(RetrochipsNcr53c710 *c, int little) { c->little = little; }
void retrochips_ncr53c710_set_self_window(RetrochipsNcr53c710 *c, uint32_t base) {
    c->self_base = base & ~63u; c->self_on = 1;
}

void retrochips_ncr53c710_tick(RetrochipsNcr53c710 *c, uint64_t n) {
    while (n--) step(c);
}
uint64_t retrochips_ncr53c710_ticks(const RetrochipsNcr53c710 *c) { return c->ticks; }

uint8_t retrochips_ncr53c710_read8(RetrochipsNcr53c710 *c, int addr) {
    uint32_t v = c->tgt ? access(c, c->tgt, 1, addr >> 2, 1 << (addr & 3), 0)
                        : access(c, c->raw, 1, addr >> 2, 1 << (addr & 3), 0);
    return (v >> (8 * (addr & 3))) & 0xff;
}
void retrochips_ncr53c710_write8(RetrochipsNcr53c710 *c, int addr, uint8_t v) {
    uint32_t d = uint32_t(v) << (8 * (addr & 3));
    if (c->tgt) access(c, c->tgt, 0, addr >> 2, 1 << (addr & 3), d);
    else access(c, c->raw, 0, addr >> 2, 1 << (addr & 3), d);
}
uint32_t retrochips_ncr53c710_read32(RetrochipsNcr53c710 *c, int addr) {
    return c->tgt ? access(c, c->tgt, 1, addr >> 2, 15, 0) : access(c, c->raw, 1, addr >> 2, 15, 0);
}
void retrochips_ncr53c710_write32(RetrochipsNcr53c710 *c, int addr, uint32_t v) {
    if (c->tgt) access(c, c->tgt, 0, addr >> 2, 15, v);
    else access(c, c->raw, 0, addr >> 2, 15, v);
}
uint8_t retrochips_ncr53c710_peek8(RetrochipsNcr53c710 *c, int addr) {
    return c->tgt ? peek(c->tgt, addr) : peek(c->raw, addr);
}

int retrochips_ncr53c710_irq(RetrochipsNcr53c710 *c) {
    return c->tgt ? c->tgt->irq : c->raw->irq;
}

void retrochips_ncr53c710_set_target(RetrochipsNcr53c710 *c, uint8_t target_ids, void *opaque,
                                     RetrochipsNcr53c710CmdFn cmd, RetrochipsNcr53c710DoneFn done) {
    c->ids = target_ids; c->t_opaque = opaque; c->cmdfn = cmd; c->donefn = done;
}
void retrochips_ncr53c710_set_bus(RetrochipsNcr53c710 *c, uint32_t others) { c->others = others; }

uint32_t retrochips_ncr53c710_get_pulls(RetrochipsNcr53c710 *c) {
    if (c->tgt) {
        // the chip's own pulls are inside the bus model; the lines are not
        return 0;
    }
    Vncr53c710 *m = c->raw;
    return (uint32_t(m->db_pull) << 10) | (uint32_t(m->dbp_pull) << 9) | (uint32_t(m->bsy_pull) << 8) |
           (uint32_t(m->sel_pull) << 7) | (uint32_t(m->atn_pull) << 6) | (uint32_t(m->req_pull) << 5) |
           (uint32_t(m->ack_pull) << 4) | (uint32_t(m->cd_pull) << 3) | (uint32_t(m->io_pull) << 2) |
           (uint32_t(m->msg_pull) << 1) | uint32_t(m->rst_pull);
}
uint32_t retrochips_ncr53c710_get_lines(RetrochipsNcr53c710 *c) {
    if (c->tgt) return ~uint32_t(c->tgt->line_n) & 0x3ffff;
    return retrochips_ncr53c710_get_pulls(c) | c->others;
}

}  // extern "C"
