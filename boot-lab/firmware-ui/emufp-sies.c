



#include "qemu/osdep.h"
#include "qemu/log.h"
#include "system/reset.h"
#include "emufp-sies.h"

#define EMUFP_SIES_BASE 0x30160000
#define EMUFP_SIES_SIZE 0x800
#define EMUFP_SIES_TRACE_LIMIT 4096

static bool emufp_sies_trace_access(EmuFPSies *sies)
{
    if (!getenv("EMUFP_SIES_TRACE")) {
        return false;
    }
    if (sies->trace_access_count < EMUFP_SIES_TRACE_LIMIT) {
        sies->trace_access_count++;
        return true;
    }
    if (sies->trace_access_count == EMUFP_SIES_TRACE_LIMIT) {
        sies->trace_access_count++;
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP SIES trace capped at %u MMIO accesses\n",
                      EMUFP_SIES_TRACE_LIMIT);
    }
    return false;
}

static bool emufp_sies_has_copy_gates(const EmuFPSies *sies)
{
    return (sies->regs[0x400 / 4] & 0x11) == 0x11 &&
           (sies->regs[0x440 / 4] & 0x11) == 0x11;
}

static bool emufp_sies_command_parameters_valid(const EmuFPSies *sies)
{
    uint32_t geometry = sies->regs[0x00 / 4];
    uint32_t pitch = sies->regs[0x0c / 4];


    return (geometry & 0x1fff) != 0 && ((geometry >> 16) & 0x1fff) != 0 &&
           sies->regs[0x04 / 4] != 0 && sies->regs[0x08 / 4] != 0 &&
           (pitch & 0xffff) != 0 && (pitch >> 16) != 0;
}

static uint64_t emufp_sies_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPSies *sies = opaque;
    uint32_t value = sies->regs[(off & ~3ULL) / 4];
    if (emufp_sies_trace_access(sies)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP SIES read addr=%08" HWADDR_PRIx
                      " size=%u value=%08x\n", EMUFP_SIES_BASE + off,
                      size, value);
    }
    return value >> ((off & 3) * 8);
}

static void emufp_sies_write(void *opaque, hwaddr off, uint64_t raw,
                             unsigned size)
{
    EmuFPSies *sies = opaque;
    uint32_t address = EMUFP_SIES_BASE + off;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = size == 4 ? UINT32_MAX : ((1U << (size * 8)) - 1);
    uint32_t *reg = &sies->regs[(off & ~3ULL) / 4];
    uint32_t next = (*reg & ~(mask << shift)) |
                    (((uint32_t)raw & mask) << shift);

    *reg = next;
    bool trace = emufp_sies_trace_access(sies);
    if (trace) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP SIES write addr=%08x size=%u value=%08" PRIx64
                      " stored=%08x\n",
                      address, size, raw, next);
    }



    if (address == EMUFP_SIES_BASE + 0xa0 && size == 4) {
        if (next == 0) {
            sies->command_armed = false;
        } else if (next == 2 && emufp_sies_has_copy_gates(sies) &&
                   emufp_sies_command_parameters_valid(sies) &&
                   !sies->irq_pending) {
            sies->command_armed = true;
        } else {
            sies->command_armed = false;
        }
    } else if ((address == EMUFP_SIES_BASE + 0x400 ||
                address == EMUFP_SIES_BASE + 0x440) &&
               !emufp_sies_has_copy_gates(sies)) {
        sies->command_armed = false;
    }
}

static const MemoryRegionOps emufp_sies_ops = {
    .read = emufp_sies_read,
    .write = emufp_sies_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void emufp_sies_reset(void *opaque)
{
    EmuFPSies *sies = opaque;
    memset(sies->regs, 0, sizeof(sies->regs));
    sies->command_armed = false;
    sies->irq_pending = false;
    sies->completed_commands = 0;
    sies->trace_access_count = 0;
    qemu_set_irq(sies->irq, 0);
}

void emufp_sies_init(EmuFPSies *sies, Object *owner, qemu_irq irq)
{
    sies->irq = irq;
    memory_region_init_io(&sies->mmio, owner, &emufp_sies_ops, sies,
                         "emufp.sies-copy-rdma", EMUFP_SIES_SIZE);
    qemu_register_reset(emufp_sies_reset, sies);
}

MemoryRegion *emufp_sies_mmio(EmuFPSies *sies)
{
    return &sies->mmio;
}

void emufp_sies_ack(EmuFPSies *sies)
{
    sies->irq_pending = false;
    qemu_set_irq(sies->irq, 0);
}
