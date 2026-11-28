/*
 * EmuFP fp Hardware RAW Codec (RAWDCD) Peripheral Emulation
 *
 * Implements the memory-mapped register interface and DMA state machine
 * for the 0x300D0000 coprocessor.
 *
 * Technical provenance & interface origin:
 * - Register interface: Discovered through MMIO access logging and instruction
 *   tracing of the firmware's image processing driver.
 * - Coprocessor architecture: Base address 0x300D0000, 4 KiB address space.
 *   Controls tiled lossless JPEG decompression and compression of RAW sensor frames.
 * - fpSup also documents the register map, IRQ and DMA addressing:
 *   https://github.com/ijigen/fpSup/blob/9353d40d0d9569761176c2ec10401c0d0e8b43f4/research/imaging-hw/notes/HW_LOSSLESS_JPEG_CODEC.md#L57-L79
 * - Implementation scope: Models the peripheral state machine and standard
 *   lossless JPEG bitstream parsing (ISO/IEC 10918-1 / ITU-T T.81).
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "system/memory.h"
#include "exec/cpu-common.h"
#include "emufp-rawcd.h"

#define RAWDCD_BASE 0x300d0000
#define RAWDCD_SIZE 0x1000

/* Register offsets used by the state machine. */
#define R_START   0x000
#define R_STATUS  0x004
#define R_CTRL0   0x040
#define R_WIDTH   0x044
#define R_HEIGHT  0x048
#define R_TILECNT 0x04c
#define R_TILEW   0x050
#define R_TILEH   0x054
#define R_STRIDE  0x06c
#define R_TILEROW 0x070
#define R_CLOCK   0x074
#define R_INPUT   0x078
#define R_OUTPUT  0x07c
#define R_CURSOR  0x080
#define R_AUX     0x084
#define R_INEND   0x08c
#define R_OUTEND  0x090
#define R_TAIL    0x0f8
#define R_RESET   0x3fc

#define RAWDCD_STATUS_DONE  0x01
#define RAWDCD_STATUS_ERROR 0x04

static const unsigned rawcd_bits[4] = { 10, 12, 14, 16 };

/* ---------------------------------------------------------------- bit I/O */

typedef struct RawcdBits {
    uint8_t *buf;
    size_t cap;
    size_t pos;
    uint32_t acc;
    unsigned nbits;
    bool overflow;
} RawcdBits;

static void rb_put_bit(RawcdBits *b, unsigned bit)
{
    b->acc = (b->acc << 1) | (bit & 1);
    if (++b->nbits == 8) {
        if (b->pos < b->cap) {
            b->buf[b->pos++] = (uint8_t)b->acc;
        } else {
            b->overflow = true;
        }
        b->acc = 0;
        b->nbits = 0;
    }
}

static void rb_put_entropy(RawcdBits *b, uint32_t value, unsigned count)
{
    /* Entropy segments must not contain a bare 0xFF; JPEG inserts 0x00. */
    for (unsigned i = count; i-- > 0;) {
        b->acc = (b->acc << 1) | ((value >> i) & 1);
        if (++b->nbits == 8) {
            uint8_t byte = (uint8_t)b->acc;
            if (b->pos < b->cap) {
                b->buf[b->pos++] = byte;
            } else {
                b->overflow = true;
            }
            if (byte == 0xff) {
                if (b->pos < b->cap) {
                    b->buf[b->pos++] = 0x00;
                } else {
                    b->overflow = true;
                }
            }
            b->acc = 0;
            b->nbits = 0;
        }
    }
}

static void rb_align(RawcdBits *b)
{
    while (b->nbits) {
        rb_put_bit(b, 1);
    }
}

static void rb_u8(RawcdBits *b, uint8_t v)
{
    rb_align(b);
    if (b->pos < b->cap) {
        b->buf[b->pos++] = v;
    } else {
        b->overflow = true;
    }
}

static void rb_u16(RawcdBits *b, uint16_t v)
{
    rb_u8(b, v >> 8);
    rb_u8(b, v & 0xff);
}

/* ------------------------------------------------------------ JPEG markers */

/* One canonical Huffman table: symbols 0..16, every code 5 bits long, so the
 * code for category N is simply N. Category 16 is the widest possible
 * difference for 16-bit samples. */
#define RAWDCD_HUFF_LEN 5
#define RAWDCD_HUFF_SYMS 17

static void rawcd_write_tables(RawcdBits *b)
{
    unsigned lengths[16] = { 0 };
    lengths[RAWDCD_HUFF_LEN - 1] = RAWDCD_HUFF_SYMS;
    rb_u8(b, 0xff);
    rb_u8(b, 0xc4);                       /* DHT */
    rb_u16(b, 2 + 1 + 16 + RAWDCD_HUFF_SYMS);
    rb_u8(b, 0x00);                       /* DC table 0 */
    for (unsigned i = 0; i < 16; i++) {
        rb_u8(b, lengths[i]);
    }
    for (unsigned i = 0; i < RAWDCD_HUFF_SYMS; i++) {
        rb_u8(b, i);
    }
}

static unsigned rawcd_category(int32_t value)
{
    uint32_t magnitude = value < 0 ? (uint32_t)(-value) : (uint32_t)value;
    unsigned category = 0;
    while (magnitude) {
        category++;
        magnitude >>= 1;
    }
    return category;
}

static void rawcd_emit_difference(RawcdBits *b, int32_t diff)
{
    unsigned category = rawcd_category(diff);
    rb_put_entropy(b, category, RAWDCD_HUFF_LEN);
    if (!category) {
        return;
    }
    if (diff < 0) {
        /* Negative values are transmitted one's-complement in `category`
         * bits, per ITU T.81 lossless coding. */
        rb_put_entropy(b, (uint32_t)(diff - 1) & ((1U << category) - 1),
                       category);
    } else {
        rb_put_entropy(b, (uint32_t)diff, category);
    }
}

/* ------------------------------------------------------------- tile encode */

typedef struct RawcdImage {
    uint8_t *raw;          /* packed input rows */
    size_t raw_size;
    unsigned bits;
    unsigned width;
    unsigned height;
    unsigned stride_bits;  /* input row stride, from 0x06C */
    bool comp_split;       /* true: left/right halves, false: even/odd pairs */
} RawcdImage;

static uint32_t rawcd_sample(const RawcdImage *img, unsigned x, unsigned y)
{
    size_t bit = (size_t)y * img->stride_bits + (size_t)x * img->bits;
    size_t byte = bit >> 3;
    unsigned shift = bit & 7;
    unsigned need = (shift + img->bits + 7) >> 3;
    uint64_t acc = 0;
    for (unsigned i = 0; i < need; i++) {
        uint8_t v = 0;
        if (byte + i < img->raw_size) {
            v = img->raw[byte + i];
        }
        acc = (acc << 8) | v;
    }
    unsigned drop = need * 8 - shift - img->bits;
    return (uint32_t)((acc >> drop) & (((uint64_t)1 << img->bits) - 1));
}

/* Encode one tile as a standalone SOF3 stream. Returns bytes written, or 0 on
 * overflow/misuse. `out_cap` bounds the destination. */
static size_t rawcd_encode_tile(const RawcdImage *img, unsigned x0,
                                unsigned y0, unsigned tw, unsigned th,
                                uint8_t *out, size_t out_cap)
{
    RawcdBits b = { .buf = out, .cap = out_cap };
    unsigned comp_w = (tw + 1) / 2;      /* SOF3 width, see header notes */
    unsigned ncomp = 2;

    if (tw < 2 || th < 1 || out_cap < 64) {
        return 0;
    }

    /* SOI */
    rb_u8(&b, 0xff);
    rb_u8(&b, 0xd8);
    rawcd_write_tables(&b);

    /* SOF3, lossless: length 8 + 3*ncomp, 14-bit style precision field */
    rb_u8(&b, 0xff);
    rb_u8(&b, 0xc3);
    rb_u16(&b, 8 + 3 * ncomp);
    rb_u8(&b, img->bits);
    rb_u16(&b, th);
    rb_u16(&b, comp_w);
    rb_u8(&b, ncomp);
    for (unsigned c = 0; c < ncomp; c++) {
        rb_u8(&b, c);
        rb_u8(&b, 0x11);                 /* 1x1 sampling */
        rb_u8(&b, 0x00);                 /* DC table 0 */
    }

    /* SOS, predictor 1, point transform 0. A lossless SOS carries three
     * trailing fields: Ss = predictor, Se = 0, Ah/Al = point transform. */
    rb_u8(&b, 0xff);
    rb_u8(&b, 0xda);
    rb_u16(&b, 6 + 2 * ncomp);
    rb_u8(&b, ncomp);
    for (unsigned c = 0; c < ncomp; c++) {
        rb_u8(&b, c);
        rb_u8(&b, 0x00);
    }
    rb_u8(&b, 1);                        /* Ss: predictor Ra */
    rb_u8(&b, 0);                        /* Se: unused for lossless */
    rb_u8(&b, 0);                        /* Ah/Al: point transform */

    /* Entropy data: one MCU per column carrying one sample per component. */
    uint32_t *prev = g_new0(uint32_t, ncomp);
    for (unsigned row = 0; row < th; row++) {
        for (unsigned c = 0; c < ncomp; c++) {
            prev[c] = 0;                 /* first column predicts 0 */
        }
        for (unsigned col = 0; col < comp_w; col++) {
            for (unsigned c = 0; c < ncomp; c++) {
                unsigned src_col = img->comp_split
                    ? (c ? comp_w + col : col)
                    : (col * 2 + c);
                uint32_t sample = 0;
                if (src_col < tw && y0 + row < img->height &&
                    x0 + src_col < img->width) {
                    sample = rawcd_sample(img, x0 + src_col, y0 + row);
                }
                int32_t diff = (int32_t)sample - (int32_t)prev[c];
                prev[c] = sample;
                rawcd_emit_difference(&b, diff);
            }
        }
    }
    g_free(prev);

    rb_align(&b);
    rb_u8(&b, 0xff);
    rb_u8(&b, 0xd9);                     /* EOI */

    if (b.overflow) {
        return 0;
    }
    return b.pos;
}



static uint64_t emufp_rawcd_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPRawcd *cd = opaque;
    uint32_t value = cd->regs[(off & ~3ULL) / 4];
    return value >> ((off & 3) * 8);
}

static void rawcd_complete(EmuFPRawcd *cd, uint32_t status)
{
    cd->regs[R_STATUS / 4] = status;
    qemu_set_irq(cd->irq, 1);
}

static void rawcd_error(EmuFPRawcd *cd, const char *why)
{
    cd->last_error = true;
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP RAWDCD error: %s\n", why);
    rawcd_complete(cd, RAWDCD_STATUS_ERROR);
}

static void rawcd_run(EmuFPRawcd *cd)
{
    const uint32_t *r = cd->regs;
    unsigned bits = rawcd_bits[r[R_CTRL0 / 4] & 3];
    unsigned width = r[R_WIDTH / 4] & 0x7fff;
    unsigned height = r[R_HEIGHT / 4] & 0x7fff;
    unsigned tile_w = (r[R_TILEW / 4] & 0x1f) << 5;
    unsigned tile_h = (r[R_TILEH / 4] & 0x1ff) << 1;
    unsigned tiles_x = ((r[R_TILECNT / 4] >> 8) & 0xff) + 1;
    unsigned tiles_y = (r[R_TILECNT / 4] & 0xff) + 1;
    uint64_t in_phys = ((uint64_t)r[R_INPUT / 4] << 10) + 0x40000000ULL;
    uint64_t in_end = ((uint64_t)r[R_INEND / 4] << 10) + 0x40000000ULL;
    uint64_t out_phys = ((uint64_t)r[R_OUTPUT / 4] << 10) + 0x40000000ULL;
    uint64_t out_end = ((uint64_t)r[R_OUTEND / 4] << 10) + 0x40100000ULL;
    uint64_t aux_phys = ((uint64_t)r[R_AUX / 4] << 10) + 0x40000000ULL;

    if (!cd->clock_enabled) {
        rawcd_error(cd, "start without clock enable (0x074 bit0)");
        return;
    }
    if (!width || !height || !tile_w || !tile_h) {
        rawcd_error(cd, "zero geometry");
        return;
    }
    if (in_end <= in_phys || out_end <= out_phys || (uint64_t)tiles_x * tiles_y > 4096) {
        rawcd_error(cd, "implausible extents or tile count");
        return;
    }

    size_t raw_size = (size_t)(in_end - in_phys);
    uint8_t *raw = g_malloc0(raw_size);
    cpu_physical_memory_read(in_phys, raw, raw_size);

    RawcdImage img = {
        .raw = raw,
        .raw_size = raw_size,
        .bits = bits,
        .width = width,
        .height = height,
        /* 0x06C holds the row stride in 16-bit words. Fall back to the
         * minimal packed stride only if the register is empty. */
        .stride_bits = r[R_STRIDE / 4]
            ? (r[R_STRIDE / 4] & 0x7fff) * 16
            : (unsigned)(((uint64_t)bits * width + 15) & ~15ULL),
        .comp_split = getenv("EMUFP_RAWDCD_COMP_SPLIT") != NULL &&
                      g_strcmp0(getenv("EMUFP_RAWDCD_COMP_SPLIT"), "1") == 0,
    };

    size_t out_cap = (size_t)(out_end - out_phys);
    uint8_t *out = g_malloc(out_cap);
    size_t used = 0;
    uint32_t tiles = 0;

    for (unsigned ty = 0; ty < tiles_y; ty++) {
        for (unsigned tx = 0; tx < tiles_x; tx++) {
            unsigned x0 = tx * tile_w;
            unsigned y0 = ty * tile_h;
            unsigned tw = MIN(tile_w, width > x0 ? width - x0 : 0);
            unsigned th = MIN(tile_h, height > y0 ? height - y0 : 0);
            if (!tw || !th) {
                continue;
            }
            size_t len = rawcd_encode_tile(&img, x0, y0, tw, th,
                                           out + used, out_cap - used);
            if (!len) {
                g_free(raw);
                g_free(out);
                rawcd_error(cd, "encoded tile overflowed the output extent");
                return;
            }

            uint32_t be = bswap32((uint32_t)len);
            cpu_physical_memory_write(aux_phys + (uint64_t)tiles * 4, &be, 4);
            used += len;
            tiles++;
        }
    }

    cpu_physical_memory_write(out_phys, out, used);
    cd->regs[R_CURSOR / 4] = (uint32_t)((out_phys + used - 0x40000000ULL) >> 10);
    cd->regs[R_TAIL / 4] = 0;   /* fpSup describes a produced-byte count. This model leaves it zero. */
    cd->encode_count++;
    cd->last_tiles = tiles;
    cd->last_bytes = used;
    g_free(raw);
    g_free(out);

    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP RAWDCD encode tiles=%u bytes=%zu bits=%u %ux%u "
                  "tile=%ux%u\n", tiles, used, bits, width, height,
                  tile_w, tile_h);
    rawcd_complete(cd, RAWDCD_STATUS_DONE);
}

static void emufp_rawcd_write(void *opaque, hwaddr off, uint64_t raw,
                              unsigned size)
{
    EmuFPRawcd *cd = opaque;
    uint32_t address = off & ~3ULL;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = size == 4 ? UINT32_MAX : ((1U << (size * 8)) - 1);
    uint32_t *reg = &cd->regs[address / 4];
    uint32_t value = (((uint32_t)raw & mask) << shift);
    uint32_t next = (*reg & ~(mask << shift)) | value;

    switch (address) {
    case R_STATUS:
        /* Write-back acknowledges: clear only the bits the firmware wrote. */
        *reg &= ~value;
        qemu_set_irq(cd->irq, 0);
        return;
    case R_START: {
        uint32_t rising = next & ~*reg;



        *reg = 0;
        if (rising & 0x2) {
            /* Phase A primes the write cursor from the output pointer. */
            cd->regs[R_CURSOR / 4] = cd->regs[R_OUTPUT / 4];
            cd->busy = true;
            rawcd_run(cd);
        } else if (rising & 0x1) {
            cd->busy = true;
            rawcd_run(cd);
        }
        return;
    }
    case R_CLOCK:
        *reg = next;
        cd->clock_enabled = (next & 1) != 0;
        return;
    case R_RESET:
        *reg = next & ~1U;
        return;
    default:
        *reg = next;
        return;
    }
}

static const MemoryRegionOps emufp_rawcd_ops = {
    .read = emufp_rawcd_read,
    .write = emufp_rawcd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

MemoryRegion *emufp_rawcd_mmio(EmuFPRawcd *cd)
{
    return &cd->mmio;
}

void emufp_rawcd_init(EmuFPRawcd *cd, Object *owner, qemu_irq irq)
{
    memset(cd, 0, sizeof(*cd));
    cd->irq = irq;
    memory_region_init_io(&cd->mmio, owner, &emufp_rawcd_ops, cd,
                          "emufp.rawcd", RAWDCD_SIZE);
}
