/*
 * EmuFP fp Physical Memory Architecture & Hardware Caps
 *
 * Grounded in hardware memory map specification and peripheral DMA contracts.
 */
#ifndef EMUFP_MEMMAP_H
#define EMUFP_MEMMAP_H

#include "qemu/osdep.h"

/* =========================================================================
 * Physical Memory Architecture & Hardware Caps
 * ========================================================================= */


#define EMUFP_DRAM_BASE                 0x40000000ULL


#define EMUFP_DRAM_SIZE                 0x40000000ULL /* 1 GiB */
#define EMUFP_DRAM_LIMIT                (EMUFP_DRAM_BASE + EMUFP_DRAM_SIZE)

/* =========================================================================
 * Kernel Virtual / Physical Startup Boundaries
 * ========================================================================= */


#define EMUFP_KERNEL_VA_BASE            0xC0000000ULL
#define EMUFP_KERNEL_PA_BASE            0x40000000ULL


#define EMUFP_KERNEL_HEAP_START_VA      0xC39EEFC0ULL
#define EMUFP_KERNEL_HEAP_END_VA        0xC42EEFC0ULL
#define EMUFP_KERNEL_HEAP_CAP           (EMUFP_KERNEL_HEAP_END_VA - EMUFP_KERNEL_HEAP_START_VA) /* 0x900000 = 9.0 MiB */

#define EMUFP_KERNEL_HEAP_START_PA      (EMUFP_KERNEL_HEAP_START_VA - EMUFP_KERNEL_VA_BASE + EMUFP_KERNEL_PA_BASE)
#define EMUFP_KERNEL_HEAP_END_PA        (EMUFP_KERNEL_HEAP_END_VA - EMUFP_KERNEL_VA_BASE + EMUFP_KERNEL_PA_BASE)

/* =========================================================================
 * Boot Parameter Block (SoC boot input, NOT NAND content)
 * ========================================================================= */






#define EMUFP_BOOT_PARAMETER_VA         0xFFF10000ULL
#define EMUFP_BOOT_PARAMETER_SIZE       0x10000U     /* needs at least 0x8544 */




#define EMUFP_BOOT_PARAM_VERSION        0x20130704U   /* +0x0000 */
#define EMUFP_BOOT_PARAM_TOTAL_SIZE      0x8544U      /* +0x0004 */
#define EMUFP_BOOT_PARAM_PAGE_SIZE       0x0800U      /* +0x852C, must be <= 0x800 */
#define EMUFP_BOOT_PARAM_DEVICE_TYPE     0x01U        /* +0x852E, must be 1 */
#define EMUFP_BOOT_PARAM_TRAILER         0xFEDC3210U  /* +0x8540 */





#define EMUFP_SAVE_AREA_VA              0xFFFE0000ULL
#define EMUFP_SAVE_AREA_PA              (EMUFP_SAVE_AREA_VA - EMUFP_KERNEL_VA_BASE + EMUFP_KERNEL_PA_BASE)
#define EMUFP_SAVE_AREA_SIZE            0x20000ULL /* 128 KiB */

/* Startup System Stack */
#define EMUFP_SYSTEM_STACK_VA           0xC42F5FC0ULL
#define EMUFP_SYSTEM_STACK_PA           0x442F5FC0ULL


#define EMUFP_TTBR0_PA                  0x44300000ULL
#define EMUFP_TTBR0_SIZE                0x4000ULL /* 16 KiB */

/* =========================================================================
 * Dedicated Hardware DMA Memory Partitions
 * (Non-heap, physically-contiguous pools partitioned by the firmware)
 * ========================================================================= */

/* Layer 4 Display Overlay Plane (1024x683 16bpp YUYV, ~1.4 MiB) */
#define EMUFP_LAYER4_DISPLAY_PA         0x466A9A00ULL
#define EMUFP_LAYER4_DISPLAY_VA         0xC66A9A00ULL

/* ISP Liveview Output Framebuffers (1024x683 16bpp, ~3.5 MiB pool) */
#define EMUFP_ISP_LIVEVIEW_PA           0x49801000ULL
#define EMUFP_ISP_LIVEVIEW_VA           0xC9801000ULL

/* Sensor RAW DMA Capture Buffer (24MP Bayer sensor data) */
#define EMUFP_SENSOR_RAW_PA             0x4A900380ULL
#define EMUFP_SENSOR_RAW_VA             0xCA900380ULL


#define EMUFP_BUFEF_SRC_PA              0x4D901000ULL
#define EMUFP_BUFEF_SRC_BUS             0x0D901000ULL


#define EMUFP_BUFEF_STAGING_PA          0x52E01000ULL
#define EMUFP_BUFEF_STAGING_BUS         0x12E01000ULL

/* =========================================================================
 * Validation Helpers
 * ========================================================================= */

static inline bool emufp_is_dram_address(hwaddr addr)
{
    return (addr >= EMUFP_DRAM_BASE && addr < EMUFP_DRAM_LIMIT);
}

static inline bool emufp_is_dram_range_valid(hwaddr addr, size_t size)
{
    if (addr < EMUFP_DRAM_BASE) {
        return false;
    }
    if ((uint64_t)addr + size > EMUFP_DRAM_LIMIT) {
        return false;
    }
    return true;
}

static inline bool emufp_is_in_kernel_heap(hwaddr pa)
{
    return (pa >= EMUFP_KERNEL_HEAP_START_PA && pa < EMUFP_KERNEL_HEAP_END_PA);
}

static inline size_t emufp_clamp_dram_read(hwaddr addr, size_t requested_size)
{
    if (addr < EMUFP_DRAM_BASE || addr >= EMUFP_DRAM_LIMIT) {
        return 0;
    }
    if ((uint64_t)addr + requested_size > EMUFP_DRAM_LIMIT) {
        return (size_t)(EMUFP_DRAM_LIMIT - addr);
    }
    return requested_size;
}

#endif /* EMUFP_MEMMAP_H */

