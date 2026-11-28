









#include "qemu/osdep.h"
#include "qemu/log.h"
#include "system/memory.h"
#include "system/system.h"
#include "system/reset.h"
#include "exec/cpu-common.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "system/qtest.h"
#include "qemu/timer.h"
#include "emufp-bufef.h"
#include "emufp-memmap.h"
#include <jpeglib.h>
#include <setjmp.h>

#define EMUFP_BUFEF_TRACE_LIMIT 8192

static const hwaddr emufp_bufef_bases[EMUFP_BUFEF_CHANNELS] = {
    0x301B0000, 0x301B1000,
};

static inline uint32_t emufp_bufef_get_pc(void)
{
    if (current_cpu) {
        return ARM_CPU(current_cpu)->env.regs[15];
    }
    return 0;
}







static inline bool emufp_bufef_bus_to_ram(hwaddr bus_addr, hwaddr *ram_addr)
{
    if (bus_addr >= EMUFP_DRAM_SIZE) {
        return false;
    }
    *ram_addr = EMUFP_DRAM_BASE + bus_addr;
    return emufp_is_dram_address(*ram_addr);
}

static bool emufp_bufef_trace(EmuFPBufef *bufef)
{
    if (!getenv("EMUFP_BUFEF_TRACE")) {
        return false;
    }
    if (bufef->trace_access_count < EMUFP_BUFEF_TRACE_LIMIT) {
        bufef->trace_access_count++;
        return true;
    }
    if (bufef->trace_access_count == EMUFP_BUFEF_TRACE_LIMIT) {
        bufef->trace_access_count++;
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP BUFEF trace capped at %u MMIO accesses\n",
                      EMUFP_BUFEF_TRACE_LIMIT);
    }
    return false;
}

typedef struct EmuFPJpegSegment {
    uint8_t marker;
    size_t offset;
    uint16_t length;
} EmuFPJpegSegment;

typedef struct EmuFPJpegAnalysis {
    bool has_soi;
    bool has_sof0;
    bool has_sos;
    bool has_eoi;
    uint16_t width;
    uint16_t height;
    uint8_t precision;
    uint8_t components;
    uint8_t comp_id[4];
    uint8_t comp_sampling[4];
    uint8_t comp_qtable[4];
    size_t soi_offset;
    size_t sof0_offset;
    size_t sos_offset;
    size_t eoi_offset;
    size_t total_length;
    size_t segment_count;
    EmuFPJpegSegment segments[32];
} EmuFPJpegAnalysis;

/* Bounds-checked JPEG marker inspector distinguishing header segments
 * from entropy-coded scan data (including byte-stuffing and restart markers).
 */
static void emufp_bufef_parse_jpeg(const uint8_t *buf, size_t max_len,
                                   EmuFPJpegAnalysis *analysis)
{
    memset(analysis, 0, sizeof(*analysis));
    if (max_len < 4 || buf[0] != 0xFF || buf[1] != 0xD8) {
        return;
    }

    analysis->has_soi = true;
    analysis->soi_offset = 0;
    analysis->segments[analysis->segment_count++] = (EmuFPJpegSegment){
        .marker = 0xD8,
        .offset = 0,
        .length = 0,
    };

    size_t pos = 2;
    while (pos < max_len) {
        if (buf[pos] != 0xFF) {
            pos++;
            continue;
        }
        while (pos < max_len && buf[pos] == 0xFF) {
            pos++;
        }
        if (pos >= max_len) {
            break;
        }
        size_t marker_offset = pos - 1;
        uint8_t marker = buf[pos++];

        if (marker == 0x00) {
            /* Byte stuffing FF 00 */
            continue;
        }

        if (marker == 0xD9) { /* EOI */
            analysis->has_eoi = true;
            analysis->eoi_offset = marker_offset;
            analysis->total_length = pos;
            if (analysis->segment_count < 32) {
                analysis->segments[analysis->segment_count++] = (EmuFPJpegSegment){
                    .marker = 0xD9,
                    .offset = marker_offset,
                    .length = 0,
                };
            }
            break;
        }

        if ((marker >= 0xD0 && marker <= 0xD7) || marker == 0x01) {
            /* Standalone restart or TEM markers */
            if (analysis->segment_count < 32) {
                analysis->segments[analysis->segment_count++] = (EmuFPJpegSegment){
                    .marker = marker,
                    .offset = marker_offset,
                    .length = 0,
                };
            }
            continue;
        }

        /* Marker with 16-bit payload length */
        if (pos + 2 > max_len) {
            break;
        }
        uint16_t seg_len = ((uint16_t)buf[pos] << 8) | buf[pos + 1];
        if (seg_len < 2) {
            break;
        }
        if (analysis->segment_count < 32) {
            analysis->segments[analysis->segment_count++] = (EmuFPJpegSegment){
                .marker = marker,
                .offset = marker_offset,
                .length = seg_len,
            };
        }

        if (marker == 0xC0) { /* SOF0: Baseline DCT */
            analysis->has_sof0 = true;
            analysis->sof0_offset = marker_offset;
            if (pos + 8 <= max_len) {
                analysis->precision = buf[pos + 2];
                analysis->height = ((uint16_t)buf[pos + 3] << 8) | buf[pos + 4];
                analysis->width = ((uint16_t)buf[pos + 5] << 8) | buf[pos + 6];
                analysis->components = buf[pos + 7];
                for (size_t c = 0; c < analysis->components && c < 4; c++) {
                    if (pos + 8 + c * 3 + 2 < max_len) {
                        analysis->comp_id[c] = buf[pos + 8 + c * 3];
                        analysis->comp_sampling[c] = buf[pos + 8 + c * 3 + 1];
                        analysis->comp_qtable[c] = buf[pos + 8 + c * 3 + 2];
                    }
                }
            }
        } else if (marker == 0xDA) { /* SOS: Start of Scan */
            analysis->has_sos = true;
            analysis->sos_offset = marker_offset;
            if (pos + seg_len > max_len) {
                break;
            }
            pos += seg_len;

            /* Parse scan data: look for markers (0xFF followed by non-00) */
            while (pos < max_len) {
                if (buf[pos] != 0xFF) {
                    pos++;
                    continue;
                }
                while (pos < max_len && buf[pos] == 0xFF) {
                    pos++;
                }
                if (pos >= max_len) {
                    break;
                }
                uint8_t scan_marker = buf[pos++];
                if (scan_marker == 0x00) {
                    /* Stuffed byte: literal 0xFF */
                    continue;
                }
                if (scan_marker >= 0xD0 && scan_marker <= 0xD7) {
                    /* Restart marker inside scan */
                    continue;
                }
                if (scan_marker == 0xD9) { /* EOI */
                    analysis->has_eoi = true;
                    analysis->eoi_offset = pos - 2;
                    analysis->total_length = pos;
                    if (analysis->segment_count < 32) {
                        analysis->segments[analysis->segment_count++] = (EmuFPJpegSegment){
                            .marker = 0xD9,
                            .offset = pos - 2,
                            .length = 0,
                        };
                    }
                    return;
                }
                /* Other marker in stream terminates current scan */
                pos -= 2;
                break;
            }
            continue;
        }

        pos += seg_len;
    }
}

/* Safe, bounded read-only inspection of source JPEG buffer in guest memory.
 * Strictly read-only: does NOT write to destination buffer, does NOT raise IRQs,
 * and does NOT assert completion bits.
 */
static void emufp_bufef_inspect_dma(EmuFPBufefChannel *ch)
{
    hwaddr src_ram = 0;
    hwaddr dst_ram = 0;
    bool src_valid = emufp_bufef_bus_to_ram(ch->last_source_bus, &src_ram);
    bool dst_valid = emufp_bufef_bus_to_ram(ch->last_dest_bus, &dst_ram);

    const size_t inspect_len = src_valid ? emufp_clamp_dram_read(src_ram, 65536) : 0;
    uint8_t *buf = g_malloc0(inspect_len ? inspect_len : 1);
    EmuFPJpegAnalysis jpeg;
    memset(&jpeg, 0, sizeof(jpeg));

    if (src_valid && inspect_len > 0) {
        cpu_physical_memory_read(src_ram, buf, inspect_len);
        emufp_bufef_parse_jpeg(buf, inspect_len, &jpeg);
    }

    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP BUFEF ch%u start strobe: src_bus=%08x (RAM %08" HWADDR_PRIx ", valid=%d)"
                  " dst_bus=%08x (RAM %08" HWADDR_PRIx ", valid=%d)"
                  " cfg=%ux%u line_pitch=%u stripe_pitch=%u mode=%08x\n",
                  ch->channel, ch->last_source_bus, src_ram, src_valid,
                  ch->last_dest_bus, dst_ram, dst_valid,
                  ch->width, ch->height, ch->line_pitch_words, ch->stripe_pitch_words, ch->mode);

    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP BUFEF ch%u DMA inspect: SOI=%d (off=%zu) SOF0=%d (off=%zu, %ux%u, %u comp, "
                  "samp=[%02x,%02x,%02x]) SOS=%d (off=%zu) EOI=%d (off=%zu, total_len=%zu) segs=%zu "
                  "[INERT: no write, no IRQ, status bit 16 clear]\n",
                  ch->channel, jpeg.has_soi, jpeg.soi_offset,
                  jpeg.has_sof0, jpeg.sof0_offset, jpeg.width, jpeg.height, jpeg.components,
                  jpeg.comp_sampling[0], jpeg.comp_sampling[1], jpeg.comp_sampling[2],
                  jpeg.has_sos, jpeg.sos_offset, jpeg.has_eoi, jpeg.eoi_offset, jpeg.total_length,
                  jpeg.segment_count);

    g_free(buf);
}

static void emufp_bufef_dump_snapshot(EmuFPBufefChannel *ch, const char *phase)
{
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP BUFEF ch%u %s: [0x00]=%08x [0x04]=%08x [0x08]=%08x [0x0C]=%08x "
                  "[0x20]=%08x [0x24]=%08x [0x30]=%08x [0x40]=%08x [0x44]=%08x [0x70]=%08x "
                  "[0xC4]=%08x [0xE4]=%08x\n",
                  ch->channel, phase,
                  ch->regs[0x00 / 4], ch->regs[0x04 / 4], ch->regs[0x08 / 4], ch->regs[0x0C / 4],
                  ch->regs[0x20 / 4], ch->regs[0x24 / 4], ch->regs[0x30 / 4], ch->regs[0x40 / 4],
                  ch->regs[0x44 / 4], ch->regs[0x70 / 4], ch->regs[0xC4 / 4], ch->regs[0xE4 / 4]);
}

static void emufp_bufef_completion_timer_cb(void *opaque)
{
    EmuFPBufefChannel *ch = opaque;
    /* Set completion bit 16 in status register 0xC4 */
    ch->regs[0xC4 / 4] |= 0x10000;
    /* Assert interrupt for this channel */
    if (ch->bufef->irq[ch->channel]) {
        qemu_set_irq(ch->bufef->irq[ch->channel], 1);
    }
}

static uint64_t emufp_bufef_channel_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPBufefChannel *ch = opaque;
    uint32_t val = ch->regs[(off & 0xFFC) / 4];
    uint32_t pc = emufp_bufef_get_pc();
    uint64_t seq = ch->bufef->access_seq++;

    ch->total_reads++;
    if (emufp_bufef_trace(ch->bufef)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP BUFEF ch%u read seq=%" PRIu64 " pc=%08x addr=%08" HWADDR_PRIx
                      " off=%03" HWADDR_PRIx " size=%u val=%08x\n",
                      ch->channel, seq, pc, ch->base_addr + off, off, size, val);
    }
    return val >> ((off & 3) * 8);
}

static void emufp_bufef_channel_write(void *opaque, hwaddr off, uint64_t raw,
                                      unsigned size)
{
    EmuFPBufefChannel *ch = opaque;
    uint32_t address = ch->base_addr + off;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = (size == 4) ? UINT32_MAX : ((1U << (size * 8)) - 1);
    uint32_t reg_idx = (off & 0xFFC) / 4;
    uint32_t prev = ch->regs[reg_idx];
    uint32_t next = (prev & ~(mask << shift)) | (((uint32_t)raw & mask) << shift);
    uint32_t pc = emufp_bufef_get_pc();
    uint64_t seq = ch->bufef->access_seq++;

    ch->total_writes++;

    if (((off & 0xFFC) == 0x70) && (next & 1)) {
        emufp_bufef_dump_snapshot(ch, "PRE-START");
    }

    ch->regs[reg_idx] = next;

    /* Capture request descriptor fields */
    switch (off & 0xFFC) {
    case 0x00:

        ch->last_dest_bus = (next & 0x1FFFFFFFU) << 2;
        break;
    case 0x04:

        ch->last_source_bus = (next & 0x1FFFFFFFU) << 2;
        break;
    case 0x20:
        ch->width = next & 0xFFFF;
        break;
    case 0x24:
        ch->height = next & 0xFFFF;
        break;
    case 0x30:
        ch->mode = next;
        break;
    case 0x40:
        ch->line_pitch_words = next;
        break;
    case 0x44:
        ch->stripe_pitch_words = next;
        break;
    case 0x10:
    case 0x70:
        ch->start_write_count++;
        ch->last_start_val = next;
        if (next & 1) {
            emufp_bufef_inspect_dma(ch);
            emufp_bufef_dump_snapshot(ch, "POST-START");
        }
        break;
    default:
        break;
    }

    if (emufp_bufef_trace(ch->bufef)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP BUFEF ch%u write seq=%" PRIu64 " pc=%08x addr=%08x off=%03" HWADDR_PRIx
                      " size=%u val=%08" PRIx64 " stored=%08x\n",
                      ch->channel, seq, pc, address, off, size, raw, next);
    }
}

static const MemoryRegionOps emufp_bufef_channel_ops = {
    .read = emufp_bufef_channel_read,
    .write = emufp_bufef_channel_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static uint64_t emufp_bufef_companion_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPBufef *bufef = opaque;
    uint32_t val = bufef->companion_regs[(off & 0x1FFC) / 4];
    uint32_t pc = emufp_bufef_get_pc();
    uint64_t seq = bufef->access_seq++;

    if (emufp_bufef_trace(bufef)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP BUFEF companion read seq=%" PRIu64 " pc=%08x addr=%08" HWADDR_PRIx
                      " off=%04" HWADDR_PRIx " size=%u val=%08x\n",
                      seq, pc, (hwaddr)EMUFP_BUFEF_COMPANION_BASE + off, off, size, val);
    }
    return val >> ((off & 3) * 8);
}

static void emufp_bufef_companion_write(void *opaque, hwaddr off, uint64_t raw,
                                        unsigned size)
{
    EmuFPBufef *bufef = opaque;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = (size == 4) ? UINT32_MAX : ((1U << (size * 8)) - 1);
    uint32_t reg_idx = (off & 0x1FFC) / 4;
    uint32_t prev = bufef->companion_regs[reg_idx];
    uint32_t next = (prev & ~(mask << shift)) | (((uint32_t)raw & mask) << shift);
    uint32_t pc = emufp_bufef_get_pc();
    uint64_t seq = bufef->access_seq++;

    bufef->companion_regs[reg_idx] = next;

    if (emufp_bufef_trace(bufef)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP BUFEF companion write seq=%" PRIu64 " pc=%08x addr=%08" HWADDR_PRIx
                      " off=%04" HWADDR_PRIx " size=%u val=%08" PRIx64 " stored=%08x\n",
                      seq, pc, (hwaddr)EMUFP_BUFEF_COMPANION_BASE + off, off, size, raw, next);
    }
}

static const MemoryRegionOps emufp_bufef_companion_ops = {
    .read = emufp_bufef_companion_read,
    .write = emufp_bufef_companion_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void emufp_bufef_reset(void *opaque)
{
    EmuFPBufef *bufef = opaque;

    for (unsigned ch = 0; ch < EMUFP_BUFEF_CHANNELS; ch++) {
        if (bufef->channels[ch].completion_timer) {
            timer_del(bufef->channels[ch].completion_timer);
        }
        memset(bufef->channels[ch].regs, 0, sizeof(bufef->channels[ch].regs));
        bufef->channels[ch].last_dest_bus = 0;
        bufef->channels[ch].last_source_bus = 0;
        bufef->channels[ch].width = 0;
        bufef->channels[ch].height = 0;
        bufef->channels[ch].mode = 0;
        bufef->channels[ch].line_pitch_words = 0;
        bufef->channels[ch].stripe_pitch_words = 0;
        bufef->channels[ch].start_write_count = 0;
        bufef->channels[ch].last_start_val = 0;
        bufef->channels[ch].total_reads = 0;
        bufef->channels[ch].total_writes = 0;
        if (bufef->irq[ch]) {
            qemu_set_irq(bufef->irq[ch], 0);
        }
    }
    memset(bufef->companion_regs, 0, sizeof(bufef->companion_regs));
    bufef->trace_access_count = 0;
    bufef->access_seq = 0;
    bufef->playback_valid = false;
}

void emufp_bufef_init(EmuFPBufef *bufef, Object *owner,
                      qemu_irq irq_ch0, qemu_irq irq_ch1)
{
    bufef->irq[0] = irq_ch0;
    bufef->irq[1] = irq_ch1;

    bufef->playback_frame = NULL;
    bufef->playback_frame_capacity = 0;
    bufef->playback_valid = false;
    bufef->playback_w = 0;
    bufef->playback_h = 0;
    bufef->playback_pitch = 0;
    bufef->playback_fmt = 0;

    for (unsigned ch = 0; ch < EMUFP_BUFEF_CHANNELS; ch++) {
        char *name = g_strdup_printf("emufp.bufef-channel%u", ch);
        bufef->channels[ch].bufef = bufef;
        bufef->channels[ch].channel = ch;
        bufef->channels[ch].base_addr = emufp_bufef_bases[ch];
        bufef->channels[ch].completion_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                                            emufp_bufef_completion_timer_cb,
                                                            &bufef->channels[ch]);

        memory_region_init_io(&bufef->channel_mmio[ch], owner,
                              &emufp_bufef_channel_ops,
                              &bufef->channels[ch], name,
                              EMUFP_BUFEF_CHANNEL_SIZE);
        g_free(name);
    }

    memory_region_init_io(&bufef->companion_mmio, owner,
                          &emufp_bufef_companion_ops,
                          bufef, "emufp.bufef-companion",
                          EMUFP_BUFEF_COMPANION_SIZE);

    qemu_register_reset(emufp_bufef_reset, bufef);
    emufp_bufef_reset(bufef);
}

MemoryRegion *emufp_bufef_channel_mmio(EmuFPBufef *bufef, unsigned channel)
{
    g_assert(channel < EMUFP_BUFEF_CHANNELS);
    return &bufef->channel_mmio[channel];
}

MemoryRegion *emufp_bufef_companion_mmio(EmuFPBufef *bufef)
{
    return &bufef->companion_mmio;
}
