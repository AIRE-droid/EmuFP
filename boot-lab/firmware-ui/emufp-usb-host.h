/* EmuFP DWC3/xHCI host layout adapter, GPL-2.0-or-later. */




#include "hw/usb.h"
#include "hw/usb/hcd-xhci.h"

typedef struct EmuFPUSBHost {
    DeviceState parent_obj;
    EmuFPState *board;
    XHCIState *core;
    AddressSpace dma_as;
    MemoryRegion mmio, caps, dma, op, runtime, doorbell, ports[2];
    BlockBackend *disk;
    USBDevice *storage;
    QEMUTimer *attach_timer;
    QEMUTimer *doorbell_timer;
    uint32_t pending_doorbells, doorbell_values[9];
    uint32_t glue[0x10000 / 4];
} EmuFPUSBHost;

static void emufp_usb_doorbell_complete(void *opaque)
{
    EmuFPUSBHost *s = opaque;
    uint32_t pending = s->pending_doorbells;
    s->pending_doorbells = 0;
    for (unsigned i = 0; i < 9; i++) {
        if (pending & (1U << i)) {
            memory_region_dispatch_write(&s->core->mem_doorbell, i * 4,
                s->doorbell_values[i], MO_32, MEMTXATTRS_UNSPECIFIED);
        }
    }
}

static uint64_t emufp_usb_doorbell_read(void *opaque, hwaddr off, unsigned size)
{
    return 0;
}

static void emufp_usb_doorbell_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    EmuFPUSBHost *s = opaque;
    s->doorbell_values[off / 4] = value;
    s->pending_doorbells |= 1U << (off / 4);
    timer_mod(s->doorbell_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
}

static const MemoryRegionOps emufp_usb_doorbell_ops = {
    .read = emufp_usb_doorbell_read, .write = emufp_usb_doorbell_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4, .valid.max_access_size = 4,
};

static void emufp_usb_attach_when_running(void *opaque)
{
    EmuFPUSBHost *s = opaque;
    if (s->core->usbcmd & 1) {
        /* The firmware fills ERST segment sizes after programming ERSTBA.
         * Refresh QEMU's cached table at the first live cable connection. */
        memory_region_dispatch_write(&s->core->mem_runtime, 0x34,
                                     s->core->intr[0].erstba_high, MO_32,
                                     MEMTXATTRS_UNSPECIFIED);
        usb_device_attach(s->storage, &error_fatal);
    } else {
        timer_mod(s->attach_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100000000);
    }
}

static bool emufp_usb_intr(XHCIState *core, int n, bool level)
{
    EmuFPUSBHost *host = (EmuFPUSBHost *)core->hostOpaque;
    EmuFPState *s = host->board;
    /* Native ISR consumes one event per invocation. Retain the interrupt
     * while queued events remain when it reenables IMAN, even if that
     * read/modify/write also acknowledges IP from a newer completion. */
    XHCIInterrupter *intr = &core->intr[0];
    uint64_t dequeue = ((uint64_t)intr->erdp_high << 32) |
                       (intr->erdp_low & ~0xfU);
    if (!level && (core->usbcmd & 4) && (intr->iman & 2) && intr->er_size &&
        dequeue >= intr->er_start &&
        dequeue < intr->er_start + intr->er_size * 16 &&
        (dequeue - intr->er_start) / 16 != intr->er_ep_idx) {
        intr->iman |= 1;
        level = true;
    }
    s->usb_irq_level = level;
    emufp_irq_update(s);
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP USB IRQ52 level=%d interrupter=%d\n", level, n);
    return false;
}

static uint64_t emufp_usb_glue_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPUSBHost *s = opaque;
    uint32_t value = 0;
    switch (off) {
    case 0x00: value = 0x01000020; break; /* HCIVERSION 1.0, CAPLENGTH 0x20 */
    case 0x04: value = 0x02000108; break; /* Two ports, one interrupter, 8 slots */
    case 0x08: value = 0x0000000f; break; /* No scratchpad buffers */
    case 0x10: value = 5; break;
    case 0x14: value = 0x480; break;
    case 0x18: value = 0x440; break;
    default: value = s->glue[off / 4]; break;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP USB glue read %08" HWADDR_PRIx " value=%08x\n", off + 0x21000000, value);
    return value;
}

static void emufp_usb_glue_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    EmuFPUSBHost *s = opaque;
    /* DWC3 core soft reset completes immediately in this provisional glue.
     * PHY analog behavior, Type-C negotiation and USB device mode are absent. */
    if (off == 0xc110) { value &= ~(1U << 11); }
    s->glue[off / 4] = value;
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP USB glue write %08" HWADDR_PRIx " value=%08" PRIx64 "\n", off + 0x21000000, value);
}

static const MemoryRegionOps emufp_usb_glue_ops = {
    .read = emufp_usb_glue_read, .write = emufp_usb_glue_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4, .valid.max_access_size = 4,
};

static bool emufp_usb_phy_get(Object *obj, Error **errp)
{
    return ((EmuFPUSBHost *)obj)->board->usb_phy_ready;
}

static void emufp_usb_phy_set(Object *obj, bool value, Error **errp)
{
    ((EmuFPUSBHost *)obj)->board->usb_phy_ready = value;
}

static void emufp_usb_realize(DeviceState *dev, Error **errp)
{
    EmuFPUSBHost *s = (EmuFPUSBHost *)dev;
    object_property_add_bool(OBJECT(dev), "phy-ready", emufp_usb_phy_get, emufp_usb_phy_set);
    s->core = XHCI(qdev_new(TYPE_XHCI));
    object_property_add_child(OBJECT(dev), "xhci", OBJECT(s->core));
    object_property_set_link(OBJECT(s->core), "host", OBJECT(dev), &error_fatal);
    qdev_prop_set_uint32(DEVICE(s->core), "p2", 1);
    qdev_prop_set_uint32(DEVICE(s->core), "p3", 1);
    qdev_prop_set_bit(DEVICE(s->core), "streams", false);
    qdev_prop_set_uint32(DEVICE(s->core), "context-size", 64);
    s->core->numintrs = 1;
    s->core->numslots = 8;
    s->core->intr_raise = emufp_usb_intr;

    memory_region_init_alias(&s->dma, OBJECT(dev), "emufp.usb-dma", get_system_memory(),
                             0x40000000, 0x40000000);
    address_space_init(&s->dma_as, &s->dma, "emufp-usb-dma");
    s->core->as = &s->dma_as;
    qdev_realize(DEVICE(s->core), NULL, &error_fatal);
    memory_region_init_io(&s->mmio, OBJECT(dev), &emufp_usb_glue_ops, s,
                         "emufp.usb-glue", 0x10000);
    memory_region_init_alias(&s->op, OBJECT(dev), "emufp.usb-oper", &s->core->mem_oper, 0, 0x400);
    memory_region_add_subregion_overlap(&s->mmio, 0x20, &s->op, 1);
    for (unsigned i = 0; i < 2; i++) {
        memory_region_init_alias(&s->ports[i], OBJECT(dev), "emufp.usb-port", &s->core->ports[i].mem, 0, 0x10);
        memory_region_add_subregion_overlap(&s->mmio, 0x420 + i * 0x10, &s->ports[i], 1);
    }
    memory_region_init_alias(&s->runtime, OBJECT(dev), "emufp.usb-runtime", &s->core->mem_runtime, 0, 0x40);
    memory_region_add_subregion_overlap(&s->mmio, 0x440, &s->runtime, 1);
    s->doorbell_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_usb_doorbell_complete, s);
    memory_region_init_io(&s->doorbell, OBJECT(dev), &emufp_usb_doorbell_ops, s, "emufp.usb-doorbell", 9 * 4);
    memory_region_add_subregion_overlap(&s->mmio, 0x480, &s->doorbell, 1);
    memory_region_add_subregion_overlap(get_system_memory(), 0x21000000, &s->mmio, 5);
    QDict *options = qdict_new();
    qdict_put_str(options, "driver", "raw");
    s->disk = blk_new_open(getenv("EMUFP_USB_IMAGE"), NULL, options, BDRV_O_RDWR, &error_fatal);
    blk_set_perm(s->disk, 0, BLK_PERM_ALL, &error_fatal);
    DeviceState *disk = qdev_new("usb-storage");
    qdev_prop_set_drive_err(disk, "drive", s->disk, &error_fatal);
    qdev_prop_set_string(disk, "serial", "EMUFP-USB-SIM-001");
    qdev_prop_set_string(disk, "port", "1");
    s->storage = USB_DEVICE(disk);
    qdev_realize_and_unref(disk, BUS(&s->core->bus), &error_fatal);
    /* Present the simulated cable connection after the native host runs.
     * QEMU drops pre-run port events; hotplug produces a real xHCI event. */
    usb_device_detach(s->storage);
    s->attach_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_usb_attach_when_running, s);
    timer_mod(s->attach_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100000000);
}

static void emufp_usb_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);
    dc->realize = emufp_usb_realize;
    dc->user_creatable = false;
}

static const TypeInfo emufp_usb_info = {
    .name = "emufp-usb-host", .parent = TYPE_DEVICE,
    .instance_size = sizeof(EmuFPUSBHost), .class_init = emufp_usb_class_init,
};
static void emufp_usb_register(void) { type_register_static(&emufp_usb_info); }
type_init(emufp_usb_register)
