/* RAW codec register interface documented by fpSup:
 * https://github.com/ijigen/fpSup/blob/9353d40d0d9569761176c2ec10401c0d0e8b43f4/research/imaging-hw/notes/HW_LOSSLESS_JPEG_CODEC.md#L57-L79
 */
#ifndef EMUFP_RAWDCD_H
#define EMUFP_RAWDCD_H

#include "hw/irq.h"
#include "qom/object.h"
#include "system/memory.h"

typedef struct EmuFPRawcd {
    MemoryRegion mmio;
    uint32_t regs[0x1000 / 4];
    qemu_irq irq;
    bool clock_enabled;
    bool busy;
    uint32_t encode_count;
    uint32_t last_tiles;
    uint32_t last_bytes;
    bool last_error;
} EmuFPRawcd;

void emufp_rawcd_init(EmuFPRawcd *cd, Object *owner, qemu_irq irq);
MemoryRegion *emufp_rawcd_mmio(EmuFPRawcd *cd);

#endif
