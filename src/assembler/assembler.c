/*
 * assembler.c - CHIP-8 assembler (C99, libc only).
 *
 * Two-pass assembler directly compatible with the output of
 * src/disassembler/disassembler.c. Accepts the label ("loc_XXXX:",
 * "data_XXXX:"), instruction, and data ("DB", "DC") syntax emitted by the
 * disassembler, plus hand-written sources with user labels, expressions
 * ("loc_0200 + 0x04"), decimal/hex values, and "; ..." comments.
 *
 *   Pass 1 (Layout) - Strip comments, record labels, and compute the
 *                     address of every instruction/data item so forward
 *                     references resolve correctly.
 *   Pass 2 (Encode) - Resolve label operands and emit the raw ROM image.
 *
 * Usage: chip8_asm <input.asm> [-o out.ch8] [--org 0x200]
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <ctype.h>
#include <stdarg.h>

#define ROM_START   0x200
#define MEMORY_SIZE 0x1000
#define MAX_ITEMS   8192
#define MAX_LABELS  8192

/* ------------------------------------------------------------------ */
/* Globals                                                            */
/* ------------------------------------------------------------------ */

typedef enum { IT_INSTR, IT_DB, IT_DC } ItemKind;

typedef struct {
    ItemKind kind;
    uint16_t addr;            /* absolute address of the item       */
    char     mnem[16];        /* mnemonic or "DB" / "DC"           */
    char     rest[224];       /* operand text after the mnemonic   */
    int      line;            /* 1-based source line               */
} Item;

typedef struct {
    char     name[64];
    uint16_t addr;
} Label;

static Item   items[MAX_ITEMS];
static int    n_items;
static Label  labels[MAX_LABELS];
static int    n_labels;

static uint8_t image[MEMORY_SIZE];
static bool    touched[MEMORY_SIZE];

/* ------------------------------------------------------------------ */
/* Errors                                                            */
/* ------------------------------------------------------------------ */

static void fail(const char *path, int line, const char *fmt, ...)
{
    va_list ap;
    fprintf(stderr, "[error] %s:%d: ", path != NULL ? path : "<input>", line);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fprintf(stderr, "\n");
    exit(1);
}

/* ------------------------------------------------------------------ */
/* Token helpers                                                     */
/* ------------------------------------------------------------------ */

static const char *skip_ws(const char *p)
{
    while (*p == ' ' || *p == '\t' || *p == '\r')
        p++;
    return p;
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    return toupper((unsigned char)c) - 'A' + 10;
}

static bool strieq(const char *a, const char *b)
{
    while (*a && *b) {
        if (toupper((unsigned char)*a) != toupper((unsigned char)*b))
            return false;
        a++;
        b++;
    }
    return *a == *b;
}

static const Label *find_label(const char *name)
{
    for (int i = 0; i < n_labels; i++)
        if (strcmp(labels[i].name, name) == 0)
            return &labels[i];
    return NULL;
}

/* ------------------------------------------------------------------ */
/* Expression evaluation: number | label | label +/- constant         */
/* ------------------------------------------------------------------ */

static long eval_expr(const char *s, const char *path, int line,
                      const char *ctx)
{
    const char *p = skip_ws(s);
    long value = 0;
    bool have = false;

    for (;;) {
        int sign = 1;
        p = skip_ws(p);
        if (*p == '+') {
            p++;
        } else if (*p == '-') {
            sign = -1;
            p++;
        }
        p = skip_ws(p);

        long term = 0;
        bool got = false;

        if (*p == '0' && (p[1] == 'x' || p[1] == 'X')) {
            p += 2;
            if (!isxdigit((unsigned char)*p))
                fail(path, line, "bad hex number in '%s'", ctx);
            long acc = 0;
            for (; isxdigit((unsigned char)*p); p++) {
                acc = acc * 16 + hexval(*p);
                if (acc > 0x0FFFFFFFL)
                    acc = 0x0FFFFFFFL;
            }
            term = acc;
            got = true;
        } else if (isalpha((unsigned char)*p) || *p == '_') {
            char name[64];
            size_t n = 0;
            while (isalnum((unsigned char)*p) || *p == '_') {
                if (n + 1 < sizeof(name))
                    name[n++] = *p;
                p++;
            }
            name[n] = '\0';
            if (n == 0)
                fail(path, line, "malformed operand in '%s'", ctx);
            const Label *lb = find_label(name);
            if (lb == NULL)
                fail(path, line, "unknown symbol '%s' in '%s'", name, ctx);
            term = lb->addr;
            got = true;
        } else if (isdigit((unsigned char)*p)) {
            long acc = 0;
            for (; isdigit((unsigned char)*p); p++) {
                acc = acc * 10 + (*p - '0');
                if (acc > 0x3FFFFFFFL)
                    break;
            }
            term = acc;
            got = true;
        }

        if (!got) {
            if (!have)
                fail(path, line, "cannot parse operand in '%s'", ctx);
            break;
        }

        value += sign * term;
        have = true;

        p = skip_ws(p);
        if (*p != '+' && *p != '-')
            break;
    }

    if (*skip_ws(p) != '\0')
        fail(path, line, "trailing text '%s' in '%s'", p, ctx);
    return value;
}

/* Register "Vx" (0..15) or -1. */
static int parse_vreg(const char *s)
{
    if ((s[0] == 'V' || s[0] == 'v') && s[2] == '\0' &&
        isxdigit((unsigned char)s[1]))
        return hexval(s[1]);
    return -1;
}

/* Split "rest" on commas into trimmed tokens (max 3). */
static int split_ops(const char *rest, char (*out)[64])
{
    int n = 0;
    const char *p = rest;
    while (*p && n < 3) {
        p = skip_ws(p);
        const char *st = p;
        while (*p && *p != ',')
            p++;
        const char *en = p;
        while (en > st && (en[-1] == ' ' || en[-1] == '\t'))
            en--;
        size_t len = (size_t)(en - st);
        if (len == 0)
            break;
        if (len >= 64)
            len = 63;
        memcpy(out[n], st, len);
        out[n][len] = '\0';
        n++;
        if (*p == ',')
            p++;
    }
    return n;
}

static int count_ops(const char *rest)
{
    int n = 0;
    const char *p = rest;
    while (*skip_ws(p) != '\0') {
        p = skip_ws(p);
        n++;
        while (*p && *p != ',')
            p++;
        if (*p == ',')
            p++;
    }
    return n;
}

/* ------------------------------------------------------------------ */
/* ROM emission                                                      */
/* ------------------------------------------------------------------ */

static void place(const char *path, int line, uint16_t org, uint16_t addr,
                  const uint8_t *bytes, int n)
{
    for (int i = 0; i < n; i++) {
        uint16_t a = (uint16_t)(addr + i);
        if (a < org || a >= MEMORY_SIZE)
            fail(path, line, "address 0x%04X outside ROM region "
                 "(org 0x%04X)", a, org);
        if (touched[a])
            fail(path, line, "overlapping write at 0x%04X", a);
        image[a] = bytes[i];
        touched[a] = true;
    }
}

/* ------------------------------------------------------------------ */
/* Instruction encoding                                              */
/* ------------------------------------------------------------------ */

static uint16_t encode_instr(const Item *it, const char *path)
{
    char m[16];
    size_t i;
    for (i = 0; it->mnem[i] && i < sizeof(m) - 1; i++)
        m[i] = (char)toupper((unsigned char)it->mnem[i]);
    m[i] = '\0';

    char ops[3][64];
    int nops = split_ops(it->rest, ops);
    const char *ctx = it->mnem;
    const char *L = it->mnem;
    int x, y;
    long v;

    if (strcmp(m, "CLS") == 0) {
        if (nops != 0) goto arity;
        return 0x00E0;
    }
    if (strcmp(m, "RET") == 0) {
        if (nops != 0) goto arity;
        return 0x00EE;
    }
    if (strcmp(m, "SYS") == 0) {
        L = "SYS";
        if (nops != 1) goto arity;
        v = eval_expr(ops[0], path, it->line, ctx);
        if (v < 0 || v > 0x0FFF) goto range;
        return (uint16_t)v;
    }
    if (strcmp(m, "JP") == 0) {
        L = "JP";
        if (nops == 1) {
            v = eval_expr(ops[0], path, it->line, ctx);
            if (v < 0 || v > 0x0FFF) goto range;
            return (uint16_t)(0x1000 | (v & 0x0FFF));
        }
        if (nops == 2) {
            if (parse_vreg(ops[0]) < 0) goto regerr;
            v = eval_expr(ops[1], path, it->line, ctx);
            if (v < 0 || v > 0x0FFF) goto range;
            return (uint16_t)(0xB000 | (v & 0x0FFF));
        }
        goto arity;
    }
    if (strcmp(m, "CALL") == 0) {
        L = "CALL";
        if (nops != 1) goto arity;
        v = eval_expr(ops[0], path, it->line, ctx);
        if (v < 0 || v > 0x0FFF) goto range;
        return (uint16_t)(0x2000 | (v & 0x0FFF));
    }
    if (strcmp(m, "SE") == 0) {
        L = "SE";
        if (nops != 2) goto arity;
        x = parse_vreg(ops[0]);
        if (x < 0) goto regerr;
        y = parse_vreg(ops[1]);
        if (y >= 0)
            return (uint16_t)(0x5000 | (x << 8) | (y << 4));
        v = eval_expr(ops[1], path, it->line, ctx);
        if (v < 0 || v > 0xFF) goto range;
        return (uint16_t)(0x3000 | (x << 8) | (uint16_t)v);
    }
    if (strcmp(m, "SNE") == 0) {
        L = "SNE";
        if (nops != 2) goto arity;
        x = parse_vreg(ops[0]);
        if (x < 0) goto regerr;
        y = parse_vreg(ops[1]);
        if (y >= 0)
            return (uint16_t)(0x9000 | (x << 8) | (y << 4));
        v = eval_expr(ops[1], path, it->line, ctx);
        if (v < 0 || v > 0xFF) goto range;
        return (uint16_t)(0x4000 | (x << 8) | (uint16_t)v);
    }
    if (strcmp(m, "LD") == 0) {
        L = "LD";
        if (nops != 2) goto arity;
        x = parse_vreg(ops[0]);
        if (x >= 0) {
            y = parse_vreg(ops[1]);
            if (ops[1][0] == '[') { /* LD Vx, [I] */
                if (!strieq(ops[1], "[I]")) goto opferr;
                return (uint16_t)(0xF000 | (x << 8) | 0x65);
            }
            if (strieq(ops[1], "DT")) {
                if (y >= 0) goto opferr;
                return (uint16_t)(0xF000 | (x << 8) | 0x07);
            }
            if (strieq(ops[1], "K")) {
                if (y >= 0) goto opferr;
                return (uint16_t)(0xF000 | (x << 8) | 0x0A);
            }
            if (y >= 0)
                return (uint16_t)(0x8000 | (x << 8) | (y << 4));
            v = eval_expr(ops[1], path, it->line, ctx);
            if (v < 0 || v > 0xFF) goto range;
            return (uint16_t)(0x6000 | (x << 8) | (uint16_t)v);
        }
        if (strieq(ops[0], "I")) {
            v = eval_expr(ops[1], path, it->line, ctx);
            if (v < 0 || v > 0x0FFF) goto range;
            return (uint16_t)(0xA000 | (v & 0x0FFF));
        }
        {
            int nn = -1;
            if (strieq(ops[0], "DT")) nn = 0x15;
            else if (strieq(ops[0], "ST")) nn = 0x18;
            else if (strieq(ops[0], "F"))  nn = 0x29;
            else if (strieq(ops[0], "B"))  nn = 0x33;
            if (nn >= 0) {
                y = parse_vreg(ops[1]);
                if (y < 0) goto regerr;
                return (uint16_t)(0xF000 | (y << 8) | (uint16_t)nn);
            }
            if (strieq(ops[0], "[I]")) {
                y = parse_vreg(ops[1]);
                if (y < 0) goto regerr;
                return (uint16_t)(0xF000 | (y << 8) | 0x55);
            }
        }
        goto opferr;
    }
    if (strcmp(m, "ADD") == 0) {
        L = "ADD";
        if (nops != 2) goto arity;
        x = parse_vreg(ops[0]);
        if (x >= 0) {
            y = parse_vreg(ops[1]);
            if (y >= 0)
                return (uint16_t)(0x8000 | (x << 8) | (y << 4) | 0x4);
            v = eval_expr(ops[1], path, it->line, ctx);
            if (v < 0 || v > 0xFF) goto range;
            return (uint16_t)(0x7000 | (x << 8) | (uint16_t)v);
        }
        if (strieq(ops[0], "I")) {
            y = parse_vreg(ops[1]);
            if (y < 0) goto regerr;
            return (uint16_t)(0xF000 | (y << 8) | 0x1E);
        }
        goto opferr;
    }
    if (strcmp(m, "OR") == 0 || strcmp(m, "AND") == 0 ||
        strcmp(m, "XOR") == 0 || strcmp(m, "SUB") == 0 ||
        strcmp(m, "SHR") == 0 || strcmp(m, "SUBN") == 0 ||
        strcmp(m, "SHL") == 0) {
        L = m;
        if (nops != 2) goto arity;
        x = parse_vreg(ops[0]);
        y = parse_vreg(ops[1]);
        if (x < 0 || y < 0) goto regerr;
        int nn = strcmp(m, "OR") == 0   ? 0x1
               : strcmp(m, "AND") == 0  ? 0x2
               : strcmp(m, "XOR") == 0  ? 0x3
               : strcmp(m, "SUB") == 0  ? 0x5
               : strcmp(m, "SHR") == 0  ? 0x6
               : strcmp(m, "SUBN") == 0 ? 0x7
               : 0xE;
        return (uint16_t)(0x8000 | (x << 8) | (y << 4) | (uint16_t)nn);
    }
    if (strcmp(m, "RND") == 0) {
        L = "RND";
        if (nops != 2) goto arity;
        x = parse_vreg(ops[0]);
        if (x < 0) goto regerr;
        v = eval_expr(ops[1], path, it->line, ctx);
        if (v < 0 || v > 0xFF) goto range;
        return (uint16_t)(0xC000 | (x << 8) | (uint16_t)v);
    }
    if (strcmp(m, "DRW") == 0) {
        L = "DRW";
        if (nops != 3) goto arity;
        x = parse_vreg(ops[0]);
        y = parse_vreg(ops[1]);
        if (x < 0 || y < 0) goto regerr;
        int nib = -1;
        const char *op = skip_ws(ops[2]);
        if (op[0] != '\0' && op[1] == '\0' && isxdigit((unsigned char)op[0]))
            nib = hexval(op[0]);
        else {
            v = eval_expr(ops[2], path, it->line, ctx);
            if (v < 0 || v > 0xF)
                fail(path, it->line, "'%s' height out of range (0-15)", ctx);
            nib = (int)v;
        }
        return (uint16_t)(0xD000 | (x << 8) | (y << 4) | (uint16_t)nib);
    }
    if (strcmp(m, "SKP") == 0) {
        L = "SKP";
        if (nops != 1) goto arity;
        x = parse_vreg(ops[0]);
        if (x < 0) goto regerr;
        return (uint16_t)(0xE000 | (x << 8) | 0x9E);
    }
    if (strcmp(m, "SKNP") == 0) {
        L = "SKNP";
        if (nops != 1) goto arity;
        x = parse_vreg(ops[0]);
        if (x < 0) goto regerr;
        return (uint16_t)(0xE000 | (x << 8) | 0xA1);
    }

    fail(path, it->line, "unknown instruction '%s'", m);
    return 0;

arity:
    fail(path, it->line, "'%s' wrong number of operands", L);
    return 0;
range:
    fail(path, it->line, "'%s' operand out of range", L);
    return 0;
regerr:
    fail(path, it->line, "'%s' expected register (V0-VF)", L);
    return 0;
opferr:
    fail(path, it->line, "'%s' invalid operand", L);
    return 0;
}

/* ------------------------------------------------------------------ */
/* File helpers                                                       */
/* ------------------------------------------------------------------ */

static char *read_file(const char *path, long *len)
{
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        fprintf(stderr, "[error] cannot open input: %s\n", path);
        exit(1);
    }
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    rewind(f);
    if (size <= 0 || size > 4 * 1024 * 1024) {
        fprintf(stderr, "[error] cannot read input: %s\n", path);
        fclose(f);
        exit(1);
    }
    char *buf = (char *)malloc((size_t)size + 1);
    if (buf == NULL) {
        fprintf(stderr, "[error] out of memory\n");
        fclose(f);
        exit(1);
    }
    size_t got = fread(buf, 1, (size_t)size, f);
    fclose(f);
    buf[got] = '\0';
    *len = (long)got;
    return buf;
}

static void make_out_name(const char *in, char *out, size_t cap)
{
    snprintf(out, cap, "%s", in);
    const char *last = strrchr(out, '/');
    const char *bs = strrchr(out, '\\');
    const char *slash = (last > bs) ? last : bs;
    const char *dot = strrchr(out, '.');
    if (dot && (!slash || dot > slash)) {
        size_t n = (size_t)(dot - out);
        if (n + 5 < cap)
            out[n] = '\0';
    }
    strncat(out, ".ch8", cap - strlen(out) - 1);
}

static void print_usage(FILE *f)
{
    fprintf(f,
        "Usage: chip8_asm <input.asm> [-o out.ch8] [--org 0x200]\n");
}

/* ------------------------------------------------------------------ */
/* Main                                                               */
/* ------------------------------------------------------------------ */

int main(int argc, char **argv)
{
    const char *in_path = NULL;
    const char *out_path = NULL;
    uint16_t org = ROM_START;

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (strcmp(a, "-o") == 0 || strcmp(a, "--output") == 0) {
            if (++i >= argc) { print_usage(stderr); return 1; }
            out_path = argv[i];
        } else if (strcmp(a, "--org") == 0) {
            if (++i >= argc) { print_usage(stderr); return 1; }
            org = (uint16_t)strtoul(argv[i], NULL, 16);
        } else if (a[0] == '-' && strlen(a) > 1) {
            print_usage(stderr);
            return 1;
        } else if (in_path == NULL) {
            in_path = a;
        } else {
            print_usage(stderr);
            return 1;
        }
    }

    if (in_path == NULL) {
        print_usage(stderr);
        return 1;
    }
    if (org >= MEMORY_SIZE) {
        fprintf(stderr, "[error] origin 0x%04X out of range\n", org);
        return 1;
    }

    long src_len;
    char *src = read_file(in_path, &src_len);

    /* ----------------------------------------------------------------
     * Pass 1 - labels + layout
     * ---------------------------------------------------------------- */
    uint16_t pc = org;
    char *line = src;
    int lineno = 0;

    while (line < src + src_len) {
        char *nl = strchr(line, '\n');
        if (nl != NULL)
            *nl = '\0';
        lineno++;

        /* strip comments and whitespace */
        char *p = line;
        p = (char *)skip_ws(p);
        char *semi = strchr(p, ';');
        if (semi != NULL)
            *semi = '\0';
        p = (char *)skip_ws(p);

        if (*p != '\0') {
            /* leading labels */
            for (;;) {
                char *name = p;
                char *t = p;
                while (isalnum((unsigned char)*t) || *t == '_')
                    t++;
                if (t == name || *t != ':')
                    break;
                *t = '\0';
                if (!(isalpha((unsigned char)*name) || *name == '_'))
                    fail(in_path, lineno, "label '%s' invalid", name);
                if (find_label(name) != NULL)
                    fail(in_path, lineno, "duplicate label '%s'", name);
                labels[n_labels].addr = pc;
                snprintf(labels[n_labels].name,
                         sizeof(labels[n_labels].name), "%s", name);
                n_labels++;
                p = (char *)skip_ws(t + 1);
                if (*p == '\0')
                    break;
            }
            if (*p == '\0')
                goto next_line;

            /* mnemonic / directive */
            char mnem[16];
            size_t mn = 0;
            while (*p && *p != ' ' && *p != '\t') {
                if (mn + 1 < sizeof(mnem))
                    mnem[mn++] = (char)toupper((unsigned char)*p);
                p++;
            }
            mnem[mn] = '\0';
            const char *rest = skip_ws(p);

            /* instruction size */
            size_t size = 0;
            ItemKind kind;
            if (strieq(mnem, "DB")) {
                kind = IT_DB;
                size = (size_t)count_ops(rest);
                if (size == 0)
                    fail(in_path, lineno, "DB directive has no values");
            } else if (strieq(mnem, "DC")) {
                kind = IT_DC;
                size = 2u * (size_t)count_ops(rest);
                if (size == 0)
                    fail(in_path, lineno, "DC directive has no values");
            } else {
                kind = IT_INSTR;
                size = 2;
            }

            if ((uint32_t)pc + size > MEMORY_SIZE)
                fail(in_path, lineno,
                     "program overflows CHIP-8 memory (0x%04X + %d)",
                     pc, (int)size);

            if (n_items >= MAX_ITEMS)
                fail(in_path, lineno, "too many items");
            items[n_items].kind = kind;
            items[n_items].addr = pc;
            snprintf(items[n_items].mnem,
                     sizeof(items[n_items].mnem), "%s", mnem);
            snprintf(items[n_items].rest,
                     sizeof(items[n_items].rest), "%s", rest);
            items[n_items].line = lineno;
            n_items++;
            pc = (uint16_t)(pc + size);
        }
next_line:
        if (nl != NULL)
            line = nl + 1;
        else
            break;
    }

    /* ----------------------------------------------------------------
     * Pass 2 - encode
     * ---------------------------------------------------------------- */
    uint16_t end = org;
    int n_instructions = 0;
    int n_data_bytes = 0;

    for (int i = 0; i < n_items; i++) {
        const Item *it = &items[i];

        if (it->kind == IT_INSTR) {
            uint16_t op = encode_instr(it, in_path);
            uint8_t bytes[2] = { (uint8_t)(op >> 8), (uint8_t)(op & 0xFF) };
            place(in_path, it->line, org, it->addr, bytes, 2);
            n_instructions++;
            if (it->addr + 2 > end)
                end = it->addr + 2;
        } else {
            uint16_t cur = it->addr;
            const char *q = it->rest;
            while (*q) {
                q = skip_ws(q);
                if (*q == '\0')
                    break;
                const char *st = q;
                while (*q && *q != ',')
                    q++;
                char tmp[128];
                size_t tl = (size_t)(q - st);
                if (tl >= sizeof(tmp))
                    tl = sizeof(tmp) - 1;
                memcpy(tmp, st, tl);
                tmp[tl] = '\0';

                long v = eval_expr(tmp, in_path, it->line, it->mnem);

                if (it->kind == IT_DB) {
                    if (v < 0 || v > 0xFF)
                        fail(in_path, it->line, "DB byte out of range: %ld",
                             v);
                    uint8_t b = (uint8_t)v;
                    place(in_path, it->line, org, cur, &b, 1);
                    cur = (uint16_t)(cur + 1);
                    n_data_bytes++;
                } else {
                    if (v < 0 || v > 0xFFFF)
                        fail(in_path, it->line, "DC word out of range: %ld",
                             v);
                    uint8_t b[2] = { (uint8_t)((unsigned)v >> 8),
                                     (uint8_t)((unsigned)v & 0xFF) };
                    place(in_path, it->line, org, cur, b, 2);
                    cur = (uint16_t)(cur + 2);
                    n_data_bytes += 2;
                }
                if (cur > end)
                    end = cur;
                if (*q == ',')
                    q++;
            }
        }
    }

    if (end <= org || end > MEMORY_SIZE) {
        fprintf(stderr, "[error] no output produced\n");
        free(src);
        return 1;
    }

    char out_buf[1024];
    if (out_path == NULL) {
        make_out_name(in_path, out_buf, sizeof(out_buf));
        out_path = out_buf;
    }

    FILE *out = fopen(out_path, "wb");
    if (out == NULL) {
        fprintf(stderr, "[error] cannot open output: %s\n", out_path);
        free(src);
        return 1;
    }
    size_t out_len = (size_t)end - org;
    if (fwrite(image + org, 1, out_len, out) != out_len) {
        fprintf(stderr, "[error] failed to write output\n");
        fclose(out);
        free(src);
        return 1;
    }
    fclose(out);

    printf("chip8-asm: %zu bytes ('%s', %d-bytes) -> %s\n",
           out_len, in_path, (int)org, out_path);
    free(src);
    return 0;
}