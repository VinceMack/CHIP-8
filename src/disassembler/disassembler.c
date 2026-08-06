/*
 * chip8_disasm.c - Advanced static CHIP-8 disassembler (C99, libc only).
 *
 * Port of tools/chip8_disasm.py. Separates executable code from sprite/data
 * using multi-pass analysis:
 *
 *   Pass 1 (Recursive descent)  - Trace the control-flow graph from the
 *                                 entry point, following jumps, calls and
 *                                 BOTH arms of every conditional skip. A
 *                                 per-address "already decoded" map prevents
 *                                 infinite recursion on spin loops.
 *
 *   Pass 2 (Symbolic execution) - A monotone dataflow fixpoint over abstract
 *                                 register states (bitsets of possible byte
 *                                 values) resolves the dynamic jump
 *                                 "Bnnn" (PC <- nnn + V0). The lattice is
 *                                 finite (16 regs x 256 values, 4 KB memory)
 *                                 so the analysis always terminates. If V0
 *                                 depends on random bytes (Cxkk) or key
 *                                 presses (Fx0A) its state becomes TOP and
 *                                 the jump is flagged UNRESOLVED_DYNAMIC_JUMP.
 *
 *   Pass 3 (Classification)     - Bytes never reached by the CFG are emitted
 *                                 as DATA with DB directives. Addresses fed
 *                                 to the I register become data_XXXX labels.
 *
 * Overlapping code/data is flagged "; WARNING: Overlapping Code/Data Block",
 * misaligned re-decoding as "; WARNING: Overlapping Code Blocks".
 *
 * Usage: chip8_disasm <rom.ch8> [-o out.asm] [--entry 0x200]
 *                             [--bytes-per-line 8] [--no-font-check]
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define MEMORY_SIZE 0x1000
#define ROM_START   0x200
#define MAX_INSTR   4096
#define QUEUE_CAP   8192

/* Abstract register value: 0=empty(BOTTOM), 1=TOP(unknown), 2=concrete set */
#define AV_EMPTY 0
#define AV_TOP   1
#define AV_SET   2

typedef struct {
    uint8_t kind;      /* AV_* */
    uint8_t bits[32];  /* bit v set  => byte value v is possible */
} Set8;

typedef struct {
    uint8_t kind;      /* AV_* */
    uint8_t bits[512]; /* bit a set  => address a is a possible I value */
} SetI;

typedef struct {
    Set8 V[16];
    SetI I;
} State;

typedef struct {
    uint16_t addr;
    uint16_t opcode;
    uint8_t  cat, x, y, n;
    uint8_t  nn;
    uint16_t nnn;
    bool     oor;          /* jump/call target outside the ROM image */
    bool     bresolved;    /* Bnnn got at least one concrete target */
    int      bnt;          /* number of resolved Bnnn targets */
    uint16_t bt[256];      /* resolved Bnnn targets */
} Instr;

/* ------------------------------------------------------------------ */
/* Globals (single ROM at a time, so static arrays are fine)          */
/* ------------------------------------------------------------------ */

static uint8_t  mem[MEMORY_SIZE];
static Instr    instrs[MAX_INSTR];
static int      instr_map[MEMORY_SIZE]; /* addr -> instr index, or -1 */
static int      n_instrs;

static State    states[MEMORY_SIZE];
static bool     state_known[MEMORY_SIZE];

static uint8_t  code_byte[MEMORY_SIZE];      /* byte covered by an instr */
static uint8_t  branch_target[MEMORY_SIZE];  /* jump/call target marker */
static uint8_t  i_ref_flag[MEMORY_SIZE];     /* addr loaded into I */
static uint16_t i_ref_first[MEMORY_SIZE];    /* first referencer instr */
static uint8_t  draw_ref_flag[MEMORY_SIZE];  /* sprite starts at addr */
static uint16_t draw_ref_first[MEMORY_SIZE];
static uint8_t  rom_read_flag[MEMORY_SIZE];  /* bytes read by DRW */
static uint8_t  label_kind[MEMORY_SIZE];     /* 0/1=loc/2=data */
#define LBL_NONE 0
#define LBL_LOC  1
#define LBL_DATA 2

static int base = ROM_START;
static int rom_end;
static int entry_pt = ROM_START;

/* trace worklist for pass 1 (ring buffer) */
static uint16_t trace_q[QUEUE_CAP];
static int trace_q_head, trace_q_len;

/* symbolic worklist (ring buffer of addresses) */
static uint16_t sym_q[QUEUE_CAP];
static int sym_q_head, sym_q_len;

static const uint8_t fontset[80] = {
    0xF0, 0x90, 0x90, 0x90, 0xF0, /* 0 */
    0x20, 0x60, 0x20, 0x20, 0x70, /* 1 */
    0xF0, 0x10, 0xF0, 0x80, 0xF0, /* 2 */
    0xF0, 0x10, 0xF0, 0x10, 0xF0, /* 3 */
    0x90, 0x90, 0xF0, 0x10, 0x10, /* 4 */
    0xF0, 0x80, 0xF0, 0x10, 0xF0, /* 5 */
    0xF0, 0x80, 0xF0, 0x90, 0xF0, /* 6 */
    0xF0, 0x10, 0x20, 0x40, 0x40, /* 7 */
    0xF0, 0x90, 0xF0, 0x90, 0xF0, /* 8 */
    0xF0, 0x90, 0xF0, 0x10, 0xF0, /* 9 */
    0xF0, 0x90, 0xF0, 0x90, 0x90, /* A */
    0xE0, 0x90, 0xE0, 0x90, 0xE0, /* B */
    0xF0, 0x80, 0x80, 0x80, 0xF0, /* C */
    0xE0, 0x90, 0x90, 0x90, 0xE0, /* D */
    0xF0, 0x80, 0xF0, 0x80, 0xF0, /* E */
    0xF0, 0x80, 0xF0, 0x80, 0x80  /* F */
};

/* ------------------------------------------------------------------ */
/* Set8 (byte value sets)                                             */
/* ------------------------------------------------------------------ */

static void set8_singleton(Set8 *s, int v)
{
    s->kind = AV_SET;
    memset(s->bits, 0, sizeof(s->bits));
    s->bits[v >> 3] |= (uint8_t)(1u << (v & 7));
}

static void set8_top(Set8 *s)
{
    s->kind = AV_TOP;
    memset(s->bits, 0, sizeof(s->bits));
}

static bool set8_is_top(const Set8 *s)
{
    return s->kind == AV_TOP;
}

static bool set8_is_empty(const Set8 *s)
{
    if (s->kind == AV_TOP)
        return false;
    for (int i = 0; i < 32; i++)
        if (s->bits[i])
            return false;
    return true;
}

/* next possible value at or after 'from'; -1 when none */
static int set8_next(const Set8 *s, int from)
{
    for (int i = from; i < 256; i++)
        if (s->bits[i >> 3] & (1u << (i & 7)))
            return i;
    return -1;
}

static int set8_count(const Set8 *s)
{
    int n = 0;
    for (int v = set8_next(s, 0); v >= 0; v = set8_next(s, v + 1))
        n++;
    return n;
}

/* dst = dst union src */
static bool set8_merge(Set8 *dst, const Set8 *src)
{
    bool changed = false;
    if (src->kind == AV_EMPTY)
        return false;
    if (src->kind == AV_TOP) {
        if (dst->kind != AV_TOP) {
            set8_top(dst);
            changed = true;
        }
        return changed;
    }
    if (dst->kind == AV_TOP)
        return false;
    for (int i = 0; i < 32; i++) {
        uint8_t add = src->bits[i] & ~dst->bits[i];
        if (add) {
            dst->bits[i] |= add;
            dst->kind = AV_SET;
            changed = true;
        }
    }
    return changed;
}

/* dst = dst INTER src (src must be concrete or TOP) */
static void set8_inter(Set8 *dst, const Set8 *src)
{
    if (dst->kind == AV_TOP) {
        if (src->kind == AV_TOP) {
            /* stays TOP */
        } else {
            *dst = *src;
        }
        return;
    }
    if (src->kind == AV_TOP)
        return;
    for (int i = 0; i < 32; i++)
        dst->bits[i] &= src->bits[i];
}

/* dst = dst MINUS src (no change if either is TOP) */
static void set8_diff(Set8 *dst, const Set8 *src)
{
    if (dst->kind == AV_TOP || src->kind == AV_TOP)
        return;
    for (int i = 0; i < 32; i++)
        dst->bits[i] &= (uint8_t)~src->bits[i];
}

/* dst = { (v + k) & 0xFF : v in src } */
static void set8_add_const(Set8 *dst, const Set8 *src, int k)
{
    if (src->kind == AV_TOP) {
        set8_top(dst);
        return;
    }
    Set8 tmp;
    memset(&tmp, 0, sizeof(tmp));
    for (int v = set8_next(src, 0); v >= 0; v = set8_next(src, v + 1))
        tmp.bits[((v + k) & 0xFF) >> 3] |= (uint8_t)(1u << ((v + k) & 7));
    tmp.kind = AV_SET;
    *dst = tmp;
}

/* dst = { f(a,b) : a in sa, b in sb }; TOP propagates */
typedef uint8_t (*BinFn)(uint16_t a, uint16_t b);

static void set8_binop(Set8 *dst, const Set8 *sa, const Set8 *sb, BinFn fn)
{
    if (sa->kind == AV_TOP || sb->kind == AV_TOP) {
        set8_top(dst);
        return;
    }
    memset(dst, 0, sizeof(*dst));
    dst->kind = AV_SET;
    for (int a = set8_next(sa, 0); a >= 0; a = set8_next(sa, a + 1))
        for (int b = set8_next(sb, 0); b >= 0; b = set8_next(sb, b + 1))
            dst->bits[fn(a, b) >> 3] |= (uint8_t)(1u << (fn(a, b) & 7));
}

static uint8_t fn_or(uint16_t a, uint16_t b)  { return (uint8_t)(a | b); }
static uint8_t fn_and(uint16_t a, uint16_t b) { return (uint8_t)(a & b); }
static uint8_t fn_xor(uint16_t a, uint16_t b) { return (uint8_t)(a ^ b); }
static uint8_t fn_add8(uint16_t a, uint16_t b) { return (uint8_t)((a + b) & 0xFF); }
static uint8_t fn_sub8(uint16_t a, uint16_t b) { return (uint8_t)((a - b) & 0xFF); }
static uint8_t fn_rsub(uint16_t a, uint16_t b) { return (uint8_t)((b - a) & 0xFF); }
static uint8_t fn_carry(uint16_t a, uint16_t b) { return (uint8_t)((a + b) > 0xFF); }
static uint8_t fn_ge(uint16_t a, uint16_t b)     { return (uint8_t)(a >= b); }
static uint8_t fn_rge(uint16_t a, uint16_t b)    { return (uint8_t)(b >= a); }

/* dst = { v >> 1 } or { (v << 1) & 0xFF } */
static void set8_shift(Set8 *dst, const Set8 *src, bool right)
{
    if (src->kind == AV_TOP) {
        set8_top(dst);
        return;
    }
    Set8 tmp;
    memset(&tmp, 0, sizeof(tmp));
    for (int v = set8_next(src, 0); v >= 0; v = set8_next(src, v + 1)) {
        int r = right ? (v >> 1) : ((v << 1) & 0xFF);
        tmp.bits[r >> 3] |= (uint8_t)(1u << (r & 7));
    }
    tmp.kind = AV_SET;
    *dst = tmp;
}

/* dst = { (v >> bit) & 1 } */
static void set8_bit(Set8 *dst, const Set8 *src, int bit)
{
    if (src->kind == AV_TOP) {
        set8_top(dst);
        return;
    }
    Set8 tmp;
    memset(&tmp, 0, sizeof(tmp));
    for (int v = set8_next(src, 0); v >= 0; v = set8_next(src, v + 1)) {
        int r = (v >> bit) & 1;
        tmp.bits[r >> 3] |= (uint8_t)(1u << (r & 7));
    }
    tmp.kind = AV_SET;
    *dst = tmp;
}

/* dst = { v : v in 0..255, v & ~mask == 0 } (Cxkk random AND mask) */
static void set8_submasks(Set8 *dst, int mask)
{
    memset(dst, 0, sizeof(*dst));
    for (int v = 0; v < 256; v++)
        if ((v & ~mask) == 0)
            dst->bits[v >> 3] |= (uint8_t)(1u << (v & 7));
    dst->kind = AV_SET;
}

/* ------------------------------------------------------------------ */
/* SetI (I register: set of possible addresses)                       */
/* ------------------------------------------------------------------ */

static void seti_top(SetI *s)
{
    s->kind = AV_TOP;
    memset(s->bits, 0, sizeof(s->bits));
}

static void seti_singleton(SetI *s, uint16_t a)
{
    s->kind = AV_SET;
    memset(s->bits, 0, sizeof(s->bits));
    s->bits[a >> 3] |= (uint8_t)(1u << (a & 7));
}

static int seti_count(const SetI *s)
{
    int n = 0;
    if (s->kind == AV_TOP)
        return 256; /* treated as "too many" */
    for (int i = 0; i < 512; i++) {
        uint8_t b = s->bits[i];
        while (b) {
            n++;
            b &= (uint8_t)(b - 1);
        }
    }
    return n;
}

static bool seti_merge(SetI *dst, const SetI *src)
{
    bool changed = false;
    if (src->kind == AV_EMPTY)
        return false;
    if (src->kind == AV_TOP) {
        if (dst->kind != AV_TOP) {
            seti_top(dst);
            changed = true;
        }
        return changed;
    }
    if (dst->kind == AV_TOP)
        return false;
    for (int i = 0; i < 512; i++) {
        uint8_t add = src->bits[i] & (uint8_t)~dst->bits[i];
        if (add) {
            dst->bits[i] |= add;
            dst->kind = AV_SET;
            changed = true;
        }
    }
    return changed;
}

/* dst = { a + v : a in si, v in sv }; capped at 256 addresses -> TOP */
static void seti_add_v(SetI *dst, const SetI *si, const Set8 *sv)
{
    if (si->kind == AV_TOP || sv->kind == AV_TOP) {
        seti_top(dst);
        return;
    }
    SetI in;
    memcpy(&in, si, sizeof(in)); /* dst may alias si: snapshot it first */
    memset(dst, 0, sizeof(*dst));
    dst->kind = AV_SET;
    int n = 0;
    for (int a = 0; a < 0x1000; a++) {
        if (!(in.bits[a >> 3] & (1u << (a & 7))))
            continue;
        for (int v = set8_next(sv, 0); v >= 0; v = set8_next(sv, v + 1)) {
            uint16_t r = (uint16_t)((a + v) & 0xFFFF);
            if (r >= 0x1000)
                continue;
            if (!(dst->bits[r >> 3] & (1u << (r & 7)))) {
                dst->bits[r >> 3] |= (uint8_t)(1u << (r & 7));
                if (++n > 256) {
                    seti_top(dst);
                    return;
                }
            }
        }
    }
}

/* dst = { 0x50 + 5*v : v in sv } (Fx29 font sprites) */
static void seti_font(SetI *dst, const Set8 *sv)
{
    if (sv->kind == AV_TOP) {
        seti_top(dst);
        return;
    }
    memset(dst, 0, sizeof(*dst));
    dst->kind = AV_SET;
    int n = 0;
    for (int v = set8_next(sv, 0); v >= 0; v = set8_next(sv, v + 1)) {
        uint16_t r = (uint16_t)(0x050 + 5 * v);
        if (!(dst->bits[r >> 3] & (1u << (r & 7)))) {
            dst->bits[r >> 3] |= (uint8_t)(1u << (r & 7));
            if (++n > 256) {
                seti_top(dst);
                return;
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* State helpers                                                      */
/* ------------------------------------------------------------------ */

static void state_clear(State *s)
{
    memset(s, 0, sizeof(*s));
}

static bool state_equal(const State *a, const State *b)
{
    for (int i = 0; i < 16; i++) {
        if (a->V[i].kind != b->V[i].kind)
            return false;
        if (a->V[i].kind == AV_SET)
            if (memcmp(a->V[i].bits, b->V[i].bits, 32) != 0)
                return false;
    }
    if (a->I.kind != b->I.kind)
        return false;
    if (a->I.kind == AV_SET)
        if (memcmp(a->I.bits, b->I.bits, 512) != 0)
            return false;
    return true;
}

/* merge 'src' into 'dst'; returns true if dst changed */
static bool state_merge(State *dst, const State *src)
{
    bool changed = false;
    for (int i = 0; i < 16; i++)
        changed |= set8_merge(&dst->V[i], &src->V[i]);
    changed |= seti_merge(&dst->I, &src->I);
    return changed;
}

/* ------------------------------------------------------------------ */
/* Pass 1 - recursive descent trace                                   */
/* ------------------------------------------------------------------ */

static void trace_push(uint16_t addr)
{
    if (trace_q_len >= QUEUE_CAP)
        return;
    trace_q[(trace_q_head + trace_q_len) % QUEUE_CAP] = addr;
    trace_q_len++;
}

static void trace_code(void)
{
    while (trace_q_len > 0) {
        uint16_t addr = trace_q[trace_q_head % QUEUE_CAP];
        trace_q_head++;
        trace_q_len--;

        if (addr < base || addr + 1 >= rom_end)
            continue;
        if (instr_map[addr] != -1)
            continue;

        uint16_t op = (uint16_t)((mem[addr] << 8) | mem[addr + 1]);
        Instr *in = &instrs[n_instrs];
        in->addr = addr;
        in->opcode = op;
        in->cat = (uint8_t)((op >> 12) & 0xF);
        in->x = (uint8_t)((op >> 8) & 0xF);
        in->y = (uint8_t)((op >> 4) & 0xF);
        in->n = (uint8_t)(op & 0xF);
        in->nn = (uint8_t)(op & 0xFF);
        in->nnn = (uint16_t)(op & 0xFFF);
        in->oor = false;
        in->bresolved = false;
        in->bnt = 0;
        instr_map[addr] = n_instrs;
        n_instrs++;

        if (in->cat == 0x1) { /* JP nnn */
            branch_target[in->nnn] = 1;
            if (in->nnn >= base && in->nnn < rom_end - 1)
                trace_push(in->nnn);
            else
                in->oor = true;
        } else if (in->cat == 0x2) { /* CALL nnn */
            branch_target[in->nnn] = 1;
            trace_push((uint16_t)(addr + 2));
            if (in->nnn >= base && in->nnn < rom_end - 1)
                trace_push(in->nnn);
            else
                in->oor = true;
        } else if (in->cat == 0x3 || in->cat == 0x4 ||
                   in->cat == 0x5 || in->cat == 0x9) {
            trace_push((uint16_t)(addr + 2));
            trace_push((uint16_t)(addr + 4));
        } else if (in->cat == 0xE &&
                   (in->nn == 0x9E || in->nn == 0xA1)) {
            trace_push((uint16_t)(addr + 2));
            trace_push((uint16_t)(addr + 4));
        } else if (in->cat == 0x0 && op == 0x00EE) {
            /* RET - no static successor */
        } else if (in->cat == 0xB) {
            /* dynamic target resolved by the symbolic pass */
        } else {
            trace_push((uint16_t)(addr + 2));
        }
    }
}

/* ------------------------------------------------------------------ */
/* Pass 2 - symbolic transfer and edges                               */
/* ------------------------------------------------------------------ */

static void transfer(State *next, const Instr *in)
{
    *next = states[in->addr];
    uint8_t cat = in->cat;

    if (cat == 0x6) {
        set8_singleton(&next->V[in->x], in->nn);
    } else if (cat == 0x7) {
        set8_add_const(&next->V[in->x], &next->V[in->x], in->nn);
    } else if (cat == 0x8) {
        Set8 a = next->V[in->x];
        Set8 b = next->V[in->y];
        switch (in->n) {
            case 0x0: next->V[in->x] = b; break;
            case 0x1: set8_binop(&next->V[in->x], &a, &b, fn_or); break;
            case 0x2: set8_binop(&next->V[in->x], &a, &b, fn_and); break;
            case 0x3: set8_binop(&next->V[in->x], &a, &b, fn_xor); break;
            case 0x4:
                set8_binop(&next->V[in->x], &a, &b, fn_add8);
                set8_binop(&next->V[0xF], &a, &b, fn_carry);
                break;
            case 0x5:
                set8_binop(&next->V[in->x], &a, &b, fn_sub8);
                set8_binop(&next->V[0xF], &a, &b, fn_ge);
                break;
            case 0x6:
                set8_shift(&next->V[in->x], &a, true);
                set8_bit(&next->V[0xF], &a, 0);
                break;
            case 0x7:
                set8_binop(&next->V[in->x], &a, &b, fn_rsub);
                set8_binop(&next->V[0xF], &a, &b, fn_rge);
                break;
            case 0xE:
                set8_shift(&next->V[in->x], &a, false);
                set8_bit(&next->V[0xF], &a, 7);
                break;
            default:
                break;
        }
    } else if (cat == 0xA) {
        seti_singleton(&next->I, in->nnn);
    } else if (cat == 0xC) {
        set8_submasks(&next->V[in->x], in->nn);
    } else if (cat == 0xD) {
        /* VF = {0,1}: a collision may or may not occur */
        memset(&next->V[0xF], 0, sizeof(Set8));
        next->V[0xF].kind = AV_SET;
        next->V[0xF].bits[0] |= 1;
        next->V[0xF].bits[0] |= 2;
    } else if (cat == 0xF) {
        if (in->nn == 0x07 || in->nn == 0x0A) {
            set8_top(&next->V[in->x]);
        } else if (in->nn == 0x1E) {
            seti_add_v(&next->I, &next->I, &next->V[in->x]);
        } else if (in->nn == 0x29) {
            seti_font(&next->I, &next->V[in->x]);
        } else if (in->nn == 0x65) {
            for (int i = 0; i <= in->x; i++)
                set8_top(&next->V[i]);
        }
    }
}

static void sym_push(uint16_t addr)
{
    if (sym_q_len >= QUEUE_CAP)
        return;
    sym_q[(sym_q_head + sym_q_len) % QUEUE_CAP] = addr;
    sym_q_len++;
}

/* merge into states[addr]; enqueue if changed */
static void sym_push_state(uint16_t addr, const State *st)
{
    if (!state_known[addr]) {
        states[addr] = *st;
        state_known[addr] = true;
        sym_push(addr);
        return;
    }
    if (state_merge(&states[addr], st))
        sym_push(addr);
}

/* Run the fixpoint. Returns the number of new Bnnn targets discovered. */
static int symbolic_pass(uint16_t entry)
{
    int pops = 0;

    /* every pass restarts from a clean lattice (states are monotone but
     * only recomputed edges re-activate instruction, so restart fresh) */
    memset(states, 0, sizeof(states));
    memset(state_known, 0, sizeof(state_known));

    /* re-seed from the entry point with all-TOP state */
    State init;
    state_clear(&init);
    for (int i = 0; i < 16; i++)
        set8_top(&init.V[i]);
    seti_top(&init.I);

    sym_q_head = sym_q_len = 0;
    sym_push_state(entry, &init);

    while (sym_q_len > 0) {
        if (++pops > 2000000) {
            fprintf(stderr, "[warning] symbolic analysis iteration cap "
                            "reached; some Bnnn jumps may be unresolved\n");
            break;
        }
        uint16_t addr = sym_q[sym_q_head % QUEUE_CAP];
        sym_q_head++;
        sym_q_len--;
        if (instr_map[addr] == -1)
            continue;

        State *st = &states[addr];
        Instr *in = &instrs[instr_map[addr]];

        /* record every address the I register can point at here */
        if (st->I.kind == AV_SET) {
            for (int a = 0; a < 0x1000; a++) {
                if (a < base || a >= rom_end)
                    continue;
                if (st->I.bits[a >> 3] & (1u << (a & 7))) {
                    i_ref_flag[a] = 1;
                    if (addr < i_ref_first[a])
                        i_ref_first[a] = addr;
                }
            }
        }
        if (in->cat == 0xA && in->nnn >= base && in->nnn < rom_end) {
            i_ref_flag[in->nnn] = 1;
            if (addr < i_ref_first[in->nnn])
                i_ref_first[in->nnn] = addr;
        }

        State next;
        uint8_t cat = in->cat;

        if (cat == 0x0 && in->opcode == 0x00EE) {
            /* RET: return address is on the hardware stack - dynamic */
        } else if (cat == 0x1) {
            if (in->nnn >= base && in->nnn < rom_end - 1)
                sym_push_state(in->nnn, st);
        } else if (cat == 0x2) {
            sym_push_state((uint16_t)(addr + 2), st);
            if (in->nnn >= base && in->nnn < rom_end - 1)
                sym_push_state(in->nnn, st);
        } else if (cat == 0x3) { /* SE Vx, nn */
            Set8 exact;
            set8_singleton(&exact, in->nn);
            next = *st;
            set8_singleton(&next.V[in->x], in->nn);
            sym_push_state((uint16_t)(addr + 4), &next);
            next = *st;
            set8_diff(&next.V[in->x], &exact);
            sym_push_state((uint16_t)(addr + 2), &next);
        } else if (cat == 0x4) { /* SNE Vx, nn */
            Set8 exact;
            set8_singleton(&exact, in->nn);
            next = *st;
            set8_diff(&next.V[in->x], &exact);
            sym_push_state((uint16_t)(addr + 4), &next);
            next = *st;
            set8_singleton(&next.V[in->x], in->nn);
            sym_push_state((uint16_t)(addr + 2), &next);
        } else if (cat == 0x5 || cat == 0x9) { /* SE/SNE Vx, Vy */
            next = *st;
            set8_inter(&next.V[in->x], &st->V[in->y]);
            next.V[in->y] = next.V[in->x];
            State neq = *st;
            set8_diff(&neq.V[in->x], &st->V[in->y]);
            if (cat == 0x5) {
                sym_push_state((uint16_t)(addr + 4), &next);
                sym_push_state((uint16_t)(addr + 2), &neq);
            } else {
                sym_push_state((uint16_t)(addr + 4), &neq);
                sym_push_state((uint16_t)(addr + 2), &next);
            }
        } else if (cat == 0xE && (in->nn == 0x9E || in->nn == 0xA1)) {
            Set8 keys;
            set8_submasks(&keys, 0x0F); /* values 0..15 */
            State pr = *st, rel = *st;
            set8_inter(&pr.V[in->x], &keys);
            set8_diff(&rel.V[in->x], &keys);
            if (in->nn == 0x9E) { /* SKP: taken when pressed */
                sym_push_state((uint16_t)(addr + 4), &pr);
                sym_push_state((uint16_t)(addr + 2), &rel);
            } else { /* SKNP */
                sym_push_state((uint16_t)(addr + 4), &rel);
                sym_push_state((uint16_t)(addr + 2), &pr);
            }
        } else if (cat == 0xB) { /* dynamic jump: PC <- nnn + V0 */
            const Set8 *v0 = &st->V[0];
            if (v0->kind == AV_TOP || set8_is_empty(v0)) {
                in->bresolved = false;
                in->bnt = 0;
            } else {
                bool seen[0x1000];
                memset(seen, 0, sizeof(seen));
                in->bnt = 0;
                for (int v = set8_next(v0, 0); v >= 0;
                     v = set8_next(v0, v + 1)) {
                    uint16_t t = (uint16_t)((in->nnn + v) & 0xFFF);
                    if (t < base || t >= rom_end - 1 || seen[t])
                        continue;
                    seen[t] = true;
                    if (in->bnt >= 256)
                        break;
                    in->bt[in->bnt++] = t;
                }
                in->bresolved = true;
                for (int i = 0; i < in->bnt; i++)
                    sym_push_state(in->bt[i], st);
            }
        } else if (cat == 0xD) { /* draw: sprite bytes read through I */
            int nrows = in->n ? in->n : 256;
            if (st->I.kind == AV_SET) {
                for (int s = 0; s < 0x1000; s++) {
                    if (s < base || s >= rom_end)
                        continue;
                    if (!(st->I.bits[s >> 3] & (1u << (s & 7))))
                        continue;
                    if (!draw_ref_flag[s]) {
                        draw_ref_flag[s] = 1;
                        draw_ref_first[s] = addr;
                    } else if (addr < draw_ref_first[s])
                        draw_ref_first[s] = addr;
                    int limit = nrows;
                    if (rom_end - s < limit)
                        limit = rom_end - s;
                    for (int k = 0; k < limit; k++)
                        rom_read_flag[s + k] = 1;
                }
            }
            transfer(&next, in);
            sym_push_state((uint16_t)(addr + 2), &next);
        } else {
            transfer(&next, in);
            sym_push_state((uint16_t)(addr + 2), &next);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Rendering                                                          */
/* ------------------------------------------------------------------ */

#define MAX_NOTES 4

static void addr_operand(char *out, size_t cap, uint16_t a)
{
    if (label_kind[a] == LBL_LOC)
        snprintf(out, cap, "loc_%04X", a);
    else if (label_kind[a] == LBL_DATA)
        snprintf(out, cap, "data_%04X", a);
    else
        snprintf(out, cap, "0x%03X", a);
}

/* Renders one instruction; returns number of notes written. */
static int render_instr(const Instr *in, char *text, size_t tcap,
                        char notes[MAX_NOTES][96])
{
    int nn = 0;
    char opr[64];

    if (in->cat == 0x0) {
        if (in->opcode == 0x00E0) {
            snprintf(text, tcap, "CLS");
        } else if (in->opcode == 0x00EE) {
            snprintf(text, tcap, "RET");
        } else {
            snprintf(text, tcap, "SYS 0x%03X", in->nnn);
            snprintf(notes[nn++], 96, "Legacy SYS call (ignored by most)");
        }
    } else if (in->cat == 0x1) {
        addr_operand(opr, sizeof(opr), in->nnn);
        snprintf(text, tcap, "JP %s", opr);
    } else if (in->cat == 0x2) {
        addr_operand(opr, sizeof(opr), in->nnn);
        snprintf(text, tcap, "CALL %s", opr);
    } else if (in->cat == 0x3) {
        snprintf(text, tcap, "SE V%X, 0x%02X", in->x, in->nn);
    } else if (in->cat == 0x4) {
        snprintf(text, tcap, "SNE V%X, 0x%02X", in->x, in->nn);
    } else if (in->cat == 0x5) {
        snprintf(text, tcap, "SE V%X, V%X", in->x, in->y);
    } else if (in->cat == 0x6) {
        snprintf(text, tcap, "LD V%X, 0x%02X", in->x, in->nn);
    } else if (in->cat == 0x7) {
        snprintf(text, tcap, "ADD V%X, 0x%02X", in->x, in->nn);
    } else if (in->cat == 0x8) {
        static const char *mne[16] = {
            "LD", "OR", "AND", "XOR", "ADD", "SUB", "SHR", "SUBN",
            "?", "?", "?", "?", "?", "?", "SHL", "?" };
        if (in->n <= 0xE && mne[in->n][0] != '?')
            snprintf(text, tcap, "%s V%X, V%X", mne[in->n], in->x, in->y);
        else {
            snprintf(text, tcap, "DC 0x%04X", in->opcode);
            snprintf(notes[nn++], 96, "Undocumented opcode");
        }
    } else if (in->cat == 0x9) {
        snprintf(text, tcap, "SNE V%X, V%X", in->x, in->y);
    } else if (in->cat == 0xA) {
        addr_operand(opr, sizeof(opr), in->nnn);
        snprintf(text, tcap, "LD I, %s", opr);
    } else if (in->cat == 0xB) {
        if (!in->bresolved) {
            snprintf(text, tcap, "JP V0, 0x%03X", in->nnn);
            snprintf(notes[nn++], 96,
                     "WARNING: UNRESOLVED_DYNAMIC_JUMP");
        } else if (in->bnt == 1) {
            addr_operand(opr, sizeof(opr), in->bt[0]);
            snprintf(text, tcap, "JP V0, %s", opr);
        } else {
            snprintf(text, tcap, "JP V0, 0x%03X", in->nnn);
            char buf[256];
            int len = 0;
            len += snprintf(buf + len, sizeof(buf) - (size_t)len, "targets:");
            for (int i = 0; i < in->bnt && i < 8 && len < 220; i++) {
                char nm[32];
                addr_operand(nm, sizeof(nm), in->bt[i]);
                len += snprintf(buf + len, sizeof(buf) - (size_t)len,
                                " %s,", nm);
            }
            if (len > 0)
                buf[len - 1] = '\0'; /* drop trailing comma */
            snprintf(notes[nn++], 96, "%s", buf);
        }
    } else if (in->cat == 0xC) {
        snprintf(text, tcap, "RND V%X, 0x%02X", in->x, in->nn);
    } else if (in->cat == 0xD) {
        snprintf(text, tcap, "DRW V%X, V%X, %X", in->x, in->y, in->n);
    } else if (in->cat == 0xE) {
        if (in->nn == 0x9E)
            snprintf(text, tcap, "SKP V%X", in->x);
        else if (in->nn == 0xA1)
            snprintf(text, tcap, "SKNP V%X", in->x);
        else {
            snprintf(text, tcap, "DC 0x%04X", in->opcode);
            snprintf(notes[nn++], 96, "Undocumented opcode");
        }
    } else if (in->cat == 0xF) {
        switch (in->nn) {
            case 0x07: snprintf(text, tcap, "LD V%X, DT", in->x); break;
            case 0x0A: snprintf(text, tcap, "LD V%X, K", in->x); break;
            case 0x15: snprintf(text, tcap, "LD DT, V%X", in->x); break;
            case 0x18: snprintf(text, tcap, "LD ST, V%X", in->x); break;
            case 0x1E: snprintf(text, tcap, "ADD I, V%X", in->x); break;
            case 0x29: snprintf(text, tcap, "LD F, V%X", in->x); break;
            case 0x33: snprintf(text, tcap, "LD B, V%X", in->x); break;
            case 0x55: snprintf(text, tcap, "LD [I], V%X", in->x); break;
            case 0x65: snprintf(text, tcap, "LD V%X, [I]", in->x); break;
            default:
                snprintf(text, tcap, "DC 0x%04X", in->opcode);
                snprintf(notes[nn++], 96, "Undocumented opcode");
                break;
        }
    } else {
        snprintf(text, tcap, "DC 0x%04X", in->opcode);
        snprintf(notes[nn++], 96, "Undocumented opcode");
    }
    return nn;
}

static int match_font(const uint8_t *five, size_t n)
{
    if (n < 5)
        return -1;
    for (int i = 0; i < 16; i++)
        if (memcmp(five, fontset + i * 5, 5) == 0)
            return i;
    return -1;
}

/* Emits one data block [start, end). */
static void emit_data(FILE *out, int start, int end, int per_line,
                      bool font_check)
{
    if (label_kind[start] == LBL_DATA)
        fprintf(out, "\n    data_%04X:\n", start);

    char comment[128];
    if (draw_ref_flag[start]) {
        int glyph = -1;
        if (font_check && end - start >= 5) {
            int off = start - base;
            if (off >= 0 && off + 5 <= rom_end - base)
                glyph = match_font(&mem[start], 5);
        }
        if (glyph >= 0)
            snprintf(comment, sizeof(comment),
                     "Sprite data (Likely digit '%X')", glyph);
        else
            snprintf(comment, sizeof(comment),
                     "Sprite data (referenced by DRW at 0x%04X)",
                     draw_ref_first[start]);
    } else if (i_ref_flag[start]) {
        snprintf(comment, sizeof(comment),
                 "Data (referenced by LD I at 0x%04X)",
                 i_ref_first[start]);
    } else {
        snprintf(comment, sizeof(comment), "Data");
    }

    int first = 1;
    for (int off = 0; off < end - start; off += per_line) {
        int n = per_line;
        if (end - start - off < n)
            n = end - start - off;
        char line[512];
        int len = snprintf(line, sizeof(line), "        DB ");
        for (int i = 0; i < n; i++) {
            len += snprintf(line + len, sizeof(line) - (size_t)len,
                            "%s0x%02X", i ? ", " : "", mem[start + off + i]);
        }
        if (first) {
            len += snprintf(line + len, sizeof(line) - (size_t)len,
                            "  ; %s", comment);
            first = 0;
        }
        fprintf(out, "%s\n", line);
    }
}

static void render_rom(FILE *out, int per_line, bool font_check)
{
    /* labels: loc_ for jump/call targets, data_ for I-referenced addresses */
    for (int a = base; a < rom_end; a++) {
        if (branch_target[a])
            label_kind[a] = LBL_LOC;
    }
    label_kind[entry_pt] = LBL_LOC; /* entry point */

    /* resolved Bnnn targets */
    for (int i = 0; i < n_instrs; i++) {
        Instr *in = &instrs[i];
        if (in->cat != 0xB || !in->bresolved)
            continue;
        for (int k = 0; k < in->bnt; k++)
            if (in->bt[k] >= base && in->bt[k] < rom_end &&
                instr_map[in->bt[k]] != -1)
                label_kind[in->bt[k]] = LBL_LOC;
    }

    for (int a = base; a < rom_end; a++) {
        if (i_ref_flag[a] && instr_map[a] == -1 && label_kind[a] == LBL_NONE)
            label_kind[a] = LBL_DATA;
    }

    /* mark every code byte */
    for (int i = 0; i < n_instrs; i++) {
        code_byte[instrs[i].addr] = 1;
        code_byte[instrs[i].addr + 1] = 1;
    }

    /* pre-render instructions to align the comment column */
    int pad = 0;
    static char texts[MAX_INSTR][128];
    static char notes[MAX_INSTR][MAX_NOTES][96];
    static int nnotes[MAX_INSTR];
    for (int i = 0; i < n_instrs; i++) {
        nnotes[i] = render_instr(&instrs[i], texts[i],
                                 sizeof(texts[i]), notes[i]);
        int len = (int)strlen(texts[i]);
        if (len > pad)
            pad = len;
    }
    pad += 4;

    int code_bytes = 0;
    for (int a = base; a < rom_end; a++)
        if (code_byte[a])
            code_bytes++;
    int data_bytes = (rom_end - base) - code_bytes;

    fprintf(out, "; CHIP-8 Disassembly Generated by chip8-disasm\n");
    fprintf(out, "; Entry Point: 0x%04X\n", entry_pt);
    fprintf(out, "; ROM: %d bytes  |  Code: %d bytes  |  Data: %d bytes\n",
            rom_end - base, code_bytes, data_bytes);
    fprintf(out, "\n");

    int addr = base;
    while (addr < rom_end) {
        if (instr_map[addr] != -1) {
            Instr *in = &instrs[instr_map[addr]];
            if (label_kind[addr] != LBL_NONE) {
                fprintf(out, "\n    %s%04X:\n",
                        label_kind[addr] == LBL_LOC ? "loc_" : "data_", addr);
            }
            fprintf(out, "        %-*s; %04X", pad, texts[instr_map[addr]],
                    in->opcode);
            for (int k = 0; k < nnotes[instr_map[addr]]; k++)
                fprintf(out, "  ; %s", notes[instr_map[addr]][k]);
            if (in->oor)
                fprintf(out, "  ; target outside ROM image");
            if (addr + 1 < rom_end && instr_map[addr + 1] != -1)
                fprintf(out, "  ; WARNING: Overlapping Code Blocks "
                             "(0x%04X)", addr + 1);
            if (rom_read_flag[addr] || rom_read_flag[addr + 1])
                fprintf(out, "  ; WARNING: Overlapping Code/Data Block");
            fprintf(out, "\n");
            addr += 2;
        } else {
            int seg = addr;
            while (addr < rom_end && instr_map[addr] == -1)
                addr++;
            int cur = seg;
            for (int a = seg + 1; a < addr; a++) {
                if (label_kind[a] == LBL_DATA) {
                    emit_data(out, cur, a, per_line, font_check);
                    cur = a;
                }
            }
            emit_data(out, cur, addr, per_line, font_check);
        }
    }
}

/* ------------------------------------------------------------------ */
/* Main                                                               */
/* ------------------------------------------------------------------ */

static void print_usage(FILE *f)
{
    fprintf(f,
        "Usage: chip8_disasm <rom.ch8> [-o out.asm] [--entry 0x200]\n"
        "                              [--bytes-per-line 8] [--no-font-check]\n");
}

static void make_out_name(const char *rom, char *out, size_t cap)
{
    snprintf(out, cap, "%s", rom);
    const char *slash = strrchr(out, '/');
    const char *bslash = strrchr(out, '\\');
    const char *last = slash > bslash ? slash : bslash;
    const char *dot = strrchr(out, '.');
    if (dot && (!last || dot > last)) {
        size_t n = (size_t)(dot - out);
        if (n + 5 < cap) {
            out[n] = '\0';
        }
    }
    strncat(out, ".asm", cap - strlen(out) - 1);
}

static void reset_analysis(void)
{
    n_instrs = 0;
    for (int i = 0; i < MEMORY_SIZE; i++) {
        instr_map[i] = -1;
        code_byte[i] = 0;
        branch_target[i] = 0;
        i_ref_flag[i] = 0;
        i_ref_first[i] = 0x7FFF;
        draw_ref_flag[i] = 0;
        draw_ref_first[i] = 0x7FFF;
        rom_read_flag[i] = 0;
        label_kind[i] = LBL_NONE;
        state_known[i] = false;
    }
    memset(states, 0, sizeof(states));
    trace_q_head = trace_q_len = 0;
}

int main(int argc, char **argv)
{
    const char *rom_path = NULL;
    const char *out_path = NULL;
    int entry = ROM_START;
    int per_line = 8;
    bool font_check = true;

    for (int i = 1; i < argc; i++) {
        const char *arg = argv[i];
        if (strcmp(arg, "-o") == 0 || strcmp(arg, "--output") == 0) {
            if (++i >= argc) { print_usage(stderr); return 1; }
            out_path = argv[i];
        } else if (strcmp(arg, "--entry") == 0) {
            if (++i >= argc) { print_usage(stderr); return 1; }
            entry = (int)strtoul(argv[i], NULL, 16);
        } else if (strcmp(arg, "--bytes-per-line") == 0) {
            if (++i >= argc) { print_usage(stderr); return 1; }
            per_line = atoi(argv[i]);
            if (per_line < 1) per_line = 1;
            if (per_line > 32) per_line = 32;
        } else if (strcmp(arg, "--no-font-check") == 0) {
            font_check = false;
        } else if (arg[0] == '-' && strlen(arg) > 1) {
            print_usage(stderr);
            return 1;
        } else if (rom_path == NULL) {
            rom_path = arg;
        } else {
            print_usage(stderr);
            return 1;
        }
    }

    if (rom_path == NULL) {
        print_usage(stderr);
        return 1;
    }

    FILE *f = fopen(rom_path, "rb");
    if (f == NULL) {
        fprintf(stderr, "[error] cannot open ROM: %s\n", rom_path);
        return 1;
    }
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    rewind(f);
    if (size <= 0) {
        fprintf(stderr, "[error] ROM is empty\n");
        fclose(f);
        return 1;
    }
    if (size > MEMORY_SIZE) {
        fprintf(stderr, "[error] ROM too large (%ld bytes)\n", size);
        fclose(f);
        return 1;
    }

    base = (entry < ROM_START) ? 0 : ROM_START;
    rom_end = base + (int)size;
    entry_pt = entry;

    memset(mem, 0, sizeof(mem));
    if (fread(&mem[base], 1, (size_t)size, f) != (size_t)size) {
        fprintf(stderr, "[error] failed to read ROM\n");
        fclose(f);
        return 1;
    }
    fclose(f);

    if (entry < base || entry >= rom_end - 1) {
        fprintf(stderr, "[error] entry point 0x%04X is outside the ROM image\n",
                entry);
        return 1;
    }

    reset_analysis();

    /* Outer loop: Pass 1 (trace) and Pass 2 (symbolic) feed each other
     * until no new Bnnn targets are discovered. */
    trace_push((uint16_t)entry);
    for (;;) {
        trace_code();
        symbolic_pass((uint16_t)entry);
        int added = 0;
        for (int i = 0; i < n_instrs; i++) {
            Instr *in = &instrs[i];
            if (in->cat != 0xB || !in->bresolved)
                continue;
            for (int k = 0; k < in->bnt; k++) {
                uint16_t t = in->bt[k];
                if (t >= base && t < rom_end - 1 && instr_map[t] == -1) {
                    trace_push(t);
                    added = 1;
                }
            }
        }
        if (!added && trace_q_len == 0)
            break;
    }

    char out_buf[1024];
    if (out_path == NULL) {
        make_out_name(rom_path, out_buf, sizeof(out_buf));
        out_path = out_buf;
    }

    FILE *out = fopen(out_path, "wb");
    if (out == NULL) {
        fprintf(stderr, "[error] cannot open output: %s\n", out_path);
        return 1;
    }
    render_rom(out, per_line, font_check);
    fclose(out);

    int code_bytes = 0;
    for (int a = base; a < rom_end; a++)
        if (code_byte[a])
            code_bytes++;

    printf("chip8-disasm: %ld bytes analyzed (code=%d, data=%d) -> %s\n",
           size, code_bytes, (int)size - code_bytes, out_path);

    int unresolved = 0;
    for (int i = 0; i < n_instrs; i++) {
        Instr *in = &instrs[i];
        if (in->cat == 0xB && !in->bresolved) {
            fprintf(stderr, "[warning] 0x%04X: UNRESOLVED_DYNAMIC_JUMP "
                            "(V0 not statically known)\n", in->addr);
            unresolved++;
        }
    }
    (void)unresolved;

    int overlapping = 0;
    for (int a = base; a < rom_end; a++)
        if (rom_read_flag[a] && code_byte[a])
            overlapping++;
    if (overlapping > 0)
        fprintf(stderr, "[warning] %d byte(s) decoded as code AND read as "
                        "sprite data (overlapping code/data)\n", overlapping);

    return 0;
}
