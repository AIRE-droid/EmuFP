








#ifndef EMUFP_BUFEF_H
#define EMUFP_BUFEF_H

#include "hw/irq.h"
#include "qom/object.h"
#include "system/memory.h"

#define EMUFP_BUFEF_CHANNELS 2
#define EMUFP_BUFEF_CHANNEL_SIZE 0x1000
#define EMUFP_BUFEF_COMPANION_BASE 0x20800000
#define EMUFP_BUFEF_COMPANION_SIZE 0x2000

typedef struct EmuFPBufef EmuFPBufef;

typedef struct EmuFPBufefChannel {
    EmuFPBufef *bufef;
    unsigned channel;               /* 0 = BUFEF1 (IRQ 30), 1 = BUFEF2 (IRQ 44) */
    hwaddr base_addr;
    uint32_t regs[EMUFP_BUFEF_CHANNEL_SIZE / 4];

    /* Decoded descriptor state */
    uint32_t last_dest_bus;         /* from reg +0x00 */
    uint32_t last_source_bus;       /* from reg +0x04 */
    uint32_t width;                 /* from reg +0x20 */
    uint32_t height;                /* from reg +0x24 */
    uint32_t mode;                  /* from reg +0x30 */
    uint32_t line_pitch_words;      /* from reg +0x40 */
    uint32_t stripe_pitch_words;    /* from reg +0x44 */

    /* Start register history and diagnostic counters */
    uint32_t start_write_count;
    uint32_t last_start_val;
    uint64_t total_reads;
    uint64_t total_writes;
    QEMUTimer *completion_timer;
} EmuFPBufefChannel;

struct EmuFPBufef {
    MemoryRegion channel_mmio[EMUFP_BUFEF_CHANNELS];
    MemoryRegion companion_mmio;
    EmuFPBufefChannel channels[EMUFP_BUFEF_CHANNELS];
    uint32_t companion_regs[EMUFP_BUFEF_COMPANION_SIZE / 4];
    qemu_irq irq[EMUFP_BUFEF_CHANNELS];  /* Connected to INTC */
    uint32_t trace_access_count;
    uint64_t access_seq;

    /* Persistent decoded playback frame buffer */
    uint8_t *playback_frame;
    size_t playback_frame_capacity;
    uint32_t playback_w;
    uint32_t playback_h;
    uint32_t playback_pitch;
    uint32_t playback_fmt;
    bool playback_valid;

    /* Overview thumbnail buffer for zoom navigation */
    uint8_t *thumb_frame;
    size_t thumb_frame_capacity;
    uint32_t thumb_w;
    uint32_t thumb_h;
    uint32_t thumb_pitch;
    uint32_t thumb_fmt;
    bool thumb_valid;

    /* High-resolution source frame for zoom magnification */
    uint8_t *hires_frame;
    size_t hires_frame_capacity;
    uint32_t hires_w;
    uint32_t hires_h;
    uint32_t hires_pitch;
    uint32_t hires_fmt;
    bool hires_valid;
};

void emufp_bufef_init(EmuFPBufef *bufef, Object *owner,
                      qemu_irq irq_ch0, qemu_irq irq_ch1);
MemoryRegion *emufp_bufef_channel_mmio(EmuFPBufef *bufef, unsigned channel);
MemoryRegion *emufp_bufef_companion_mmio(EmuFPBufef *bufef);

#endif /* EMUFP_BUFEF_H */

