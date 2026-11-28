



#include "qemu/osdep.h"
#include "qemu/log.h"
#include "system/system.h"
#include "system/reset.h"
#include "system/qtest.h"
#include "exec/cpu-common.h"
#include "emufp-3021.h"
#include "emufp-memmap.h"

#define EMUFP_3021_TRACE_LIMIT 4096

static const hwaddr emufp_3021_bases[EMUFP_3021_CHANNELS] = {
    0x30210000, 0x30240000,
};

struct EmuFP3021Bank {
    EmuFP3021 *engine;
    unsigned channel;
};

static bool emufp_3021_trace(EmuFP3021Bank *bank)
{
    uint32_t *count = &bank->engine->trace_access_count[bank->channel];

    if (g_strcmp0(getenv("EMUFP_3021_TRACE"), "1") != 0) {
        return false;
    }
    if (*count < EMUFP_3021_TRACE_LIMIT) {
        (*count)++;
        return true;
    }
    if (*count == EMUFP_3021_TRACE_LIMIT) {
        (*count)++;
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP 0x3021 bank%u trace capped at %u accesses\n",
                      bank->channel, EMUFP_3021_TRACE_LIMIT);
    }
    return false;
}

static void emufp_3021_timer_cb(void *opaque)
{
    /* Inert timer callback: no diagnostic completion assertion */
}

static uint64_t emufp_3021_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFP3021Bank *bank = opaque;
    uint32_t value = bank->engine->bank_regs[bank->channel][(off & ~3ULL) / 4];

    if (emufp_3021_trace(bank)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP 0x3021 read channel=%u addr=%08" HWADDR_PRIx
                      " size=%u value=%08x\n", bank->channel,
                      emufp_3021_bases[bank->channel] + off, size, value);
    }
    return value >> ((off & 3) * 8);
}

static void emufp_3021_write(void *opaque, hwaddr off, uint64_t raw,
                             unsigned size)
{
    EmuFP3021Bank *bank = opaque;
    uint32_t address = emufp_3021_bases[bank->channel] + off;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = size == 4 ? UINT32_MAX : ((1U << (size * 8)) - 1);
    uint32_t *reg = &bank->engine->bank_regs[bank->channel][(off & ~3ULL) / 4];
    uint32_t next = (*reg & ~(mask << shift)) |
                    (((uint32_t)raw & mask) << shift);

    *reg = next;
    if (bank->engine->write_hook) {
        bank->engine->write_hook(bank->engine->write_opaque, address, next);
    }
    if (emufp_3021_trace(bank)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP 0x3021 write channel=%u addr=%08x size=%u"
                      " value=%08" PRIx64 " stored=%08x\n",
                      bank->channel, address, size, raw, next);
    }
}

static const MemoryRegionOps emufp_3021_ops = {
    .read = emufp_3021_read,
    .write = emufp_3021_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void emufp_3021_reset(void *opaque)
{
    EmuFP3021 *engine = opaque;
    for (unsigned channel = 0; channel < EMUFP_3021_CHANNELS; channel++) {
        if (engine->completion_timer[channel]) {
            timer_del(engine->completion_timer[channel]);
        }
        if (engine->bank_regs[channel]) {
            memset(engine->bank_regs[channel], 0, EMUFP_3021_BANK_SIZE);
        }
        engine->trace_access_count[channel] = 0;
        if (engine->irq[channel]) {
            qemu_set_irq(engine->irq[channel], 0);
        }
    }
}

void emufp_3021_init(EmuFP3021 *engine, Object *owner,
                     qemu_irq irq_ch0, qemu_irq irq_ch1)
{
    engine->irq[0] = irq_ch0;
    engine->irq[1] = irq_ch1;

    for (unsigned channel = 0; channel < EMUFP_3021_CHANNELS; channel++) {
        char *name = g_strdup_printf("emufp.3021-channel%u", channel);

        engine->bank_regs[channel] = g_new0(uint32_t,
                                             EMUFP_3021_BANK_SIZE / 4);
        engine->bank_context[channel] = g_new0(EmuFP3021Bank, 1);
        *engine->bank_context[channel] = (EmuFP3021Bank) {
            .engine = engine,
            .channel = channel,
        };
        engine->completion_timer[channel] = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                                         emufp_3021_timer_cb,
                                                         engine->bank_context[channel]);
        memory_region_init_io(&engine->bank_mmio[channel], owner,
                               &emufp_3021_ops,
                               engine->bank_context[channel], name,
                               EMUFP_3021_BANK_SIZE);
        g_free(name);
    }
    qemu_register_reset(emufp_3021_reset, engine);
}

MemoryRegion *emufp_3021_bank_mmio(EmuFP3021 *engine, unsigned channel)
{
    g_assert(channel < EMUFP_3021_CHANNELS);
    return &engine->bank_mmio[channel];
}

void emufp_3021_set_write_hook(EmuFP3021 *engine, EmuFP3021WriteHook hook, void *opaque)
{
    engine->write_hook = hook;
    engine->write_opaque = opaque;
}
