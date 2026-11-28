
#ifndef EMUFP_SIES_H
#define EMUFP_SIES_H

#include "hw/irq.h"
#include "qom/object.h"
#include "system/memory.h"

typedef struct EmuFPSies {
    MemoryRegion mmio;
    uint32_t regs[0x800 / 4];
    qemu_irq irq;
    bool command_armed;
    bool irq_pending;
    uint64_t completed_commands;
    uint32_t trace_access_count;
} EmuFPSies;

void emufp_sies_init(EmuFPSies *sies, Object *owner, qemu_irq irq);
MemoryRegion *emufp_sies_mmio(EmuFPSies *sies);
void emufp_sies_ack(EmuFPSies *sies);

#endif
