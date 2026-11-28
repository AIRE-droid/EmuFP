


#ifndef EMUFP_3021_H
#define EMUFP_3021_H

#include "qom/object.h"
#include "system/memory.h"
#include "hw/irq.h"
#include "qemu/timer.h"

#define EMUFP_3021_CHANNELS 2
#define EMUFP_3021_BANK_SIZE 0x30000

typedef struct EmuFP3021Bank EmuFP3021Bank;
typedef void (*EmuFP3021WriteHook)(void *opaque, hwaddr address, uint32_t value);

typedef struct EmuFP3021 {
    MemoryRegion bank_mmio[EMUFP_3021_CHANNELS];
    uint32_t *bank_regs[EMUFP_3021_CHANNELS];
    uint32_t trace_access_count[EMUFP_3021_CHANNELS];
    EmuFP3021Bank *bank_context[EMUFP_3021_CHANNELS];
    qemu_irq irq[EMUFP_3021_CHANNELS];
    QEMUTimer *completion_timer[EMUFP_3021_CHANNELS];
    EmuFP3021WriteHook write_hook;
    void *write_opaque;
} EmuFP3021;

void emufp_3021_init(EmuFP3021 *engine, Object *owner,
                     qemu_irq irq_ch0, qemu_irq irq_ch1);
void emufp_3021_set_write_hook(EmuFP3021 *engine, EmuFP3021WriteHook hook, void *opaque);
MemoryRegion *emufp_3021_bank_mmio(EmuFP3021 *engine, unsigned channel);

static inline uint32_t emufp_3021_read_reg(EmuFP3021 *engine, unsigned channel, uint32_t off)
{
    if (channel < EMUFP_3021_CHANNELS && engine->bank_regs[channel] && off < EMUFP_3021_BANK_SIZE) {
        return engine->bank_regs[channel][off / 4];
    }
    return 0;
}

#endif
