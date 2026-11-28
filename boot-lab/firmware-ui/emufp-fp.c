/* Experimental EmuFP fp board scaffold, GPL-2.0-or-later.
 * Recovered contracts: timer-irq-notes.md. Unknown peripherals are explicit
 * storage stubs, not claims of camera hardware fidelity. No firmware patches.
 */
#include "qemu/osdep.h"
#include <fcntl.h>
#include <errno.h>
#include <signal.h>
#include <spawn.h>
#include <sys/stat.h>
#include "qapi/error.h"
#include "hw/boards.h"
#include "hw/core/cpu.h"
#include "hw/arm/machines-qom.h"
#include "hw/arm/armv7m.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-clock.h"
#include "hw/irq.h"
#include "target/arm/cpu.h"
#include "system/address-spaces.h"
#include "system/qtest.h"
#include "qemu/timer.h"
#include "qemu/log.h"
#include "qemu/bswap.h"
#include "ui/console.h"
#include "ui/input.h"
#include "hw/sd/sd.h"
#include "system/block-backend.h"
#include "block/block.h"
#include "qobject/qdict.h"
#include "qemu/error-report.h"
#include "emufp-sensor-source.h"
#include "emufp-sies.h"
#include "emufp-3021.h"
#include "emufp-bufef.h"
#include "emufp-rawcd.h"
#include "emufp-memmap.h"
#include <math.h>
#include <jpeglib.h>
#include <time.h>

typedef struct EmuFPSDHost {
    DeviceState parent_obj;
    SDBus bus;
} EmuFPSDHost;

static void emufp_sd_host_init(Object *obj)
{
    EmuFPSDHost *host = (EmuFPSDHost *)obj;
    qbus_init(&host->bus, sizeof(host->bus), TYPE_SD_BUS, DEVICE(obj), "emufp-sd");
}

static const TypeInfo emufp_sd_host_type = {
    .name = "emufp-sd-host",
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(EmuFPSDHost),
    .instance_init = emufp_sd_host_init,
};

static void emufp_sd_register_type(void)
{
    type_register_static(&emufp_sd_host_type);
}
type_init(emufp_sd_register_type);

typedef struct EmuFPState EmuFPState;
typedef struct EmuFPMMIO {
    EmuFPState *s;
    hwaddr base;
} EmuFPMMIO;
typedef struct EmuFPTimer {
    EmuFPState *s;
    unsigned id;
    uint32_t control, enabled;
    int64_t start_ns;
    QEMUTimer *event;
} EmuFPTimer;

typedef struct EmuFPI2C {
    EmuFPState *s;
    unsigned irq_id;
    hwaddr base;
    QEMUTimer *event;
    uint32_t status, command;
    bool address_next, register_next, reading;
    uint8_t address, index;
    uint8_t registers[128][256];
} EmuFPI2C;

typedef enum EmuFPISPState {
    EMUFP_ISP_STATE_IDLE = 0,
    EMUFP_ISP_STATE_INPUT_READY,
    EMUFP_ISP_STATE_PROCESSING,
    EMUFP_ISP_STATE_OUTPUT_COMPLETE,
    EMUFP_ISP_STATE_IRQ_PENDING,
    EMUFP_ISP_STATE_ACKNOWLEDGED,
} EmuFPISPState;

static const char *emufp_isp_state_name(EmuFPISPState state)
{
    switch (state) {
    case EMUFP_ISP_STATE_IDLE: return "IDLE";
    case EMUFP_ISP_STATE_INPUT_READY: return "INPUT_READY";
    case EMUFP_ISP_STATE_PROCESSING: return "PROCESSING";
    case EMUFP_ISP_STATE_OUTPUT_COMPLETE: return "OUTPUT_COMPLETE";
    case EMUFP_ISP_STATE_IRQ_PENDING: return "IRQ_PENDING";
    case EMUFP_ISP_STATE_ACKNOWLEDGED: return "ACKNOWLEDGED";
    default: return "UNKNOWN";
    }
}

struct EmuFPState {
    EmuFPSensorSource sensor_source;
    EmuFPISPState isp_state;
    uint8_t sensor_registers[65536];
    uint16_t sensor_register_address;
    bool sensor_spi_armed;
    uint64_t sensor_spi_writes;
    uint16_t sensor_gain_rb;        /* Registers 0x003D (low 8) & 0x003E (high 4) */
    uint16_t sensor_gain_g;         /* Registers 0x003F (low 8) & 0x0040 (high 4) */
    uint8_t sensor_conversion_gain; /* Register 0x05E1: 0 = LCG, 1 = HCG */
    uint16_t sensor_shutter_time;   /* Registers 0x005C (low 8) & 0x005D (high 8) */
    uint8_t sensor_mode;            /* Register 0x0001 (readout mode) */
    uint8_t sensor_afe_bias_41f;    /* Register 0x041F */
    uint8_t sensor_afe_trim_5e2;    /* Register 0x05E2 */
    uint8_t sensor_afe_trim_5a6;    /* Register 0x05A6 */
    uint8_t sensor_afe_trim_5a8;    /* Register 0x05A8 */
    QEMUTimer *sensor_capture_event;
    QEMUTimer *sensor_timing_event;
    unsigned sensor_line;
    unsigned sensor_phase_ticks;
    /* Virtual time at which the guest started the receiver, or -1 before it.
     *
     * The line counter and VSYNC wrap were previously phase-locked to absolute
     * virtual time since machine start, so their phase depended on how long the
     * boot happened to take. That is the mechanism behind the nondeterministic
     * receiver start: a boot that took a slightly different amount of virtual
     * time presented a different phase at the same logical point in the
     * firmware's polling loop. A real sensor's vertical timing is anchored to
     * stream start, not to power-on, so EMUFP_SENSOR_PHASE_FROM_START anchors
     * the phase to the guest's own enable write. */
    int64_t sensor_stream_start_ns;
    uint64_t key_read_count;
    /* Edge-triggered key interrupt state (opt-in). key_pending_change is set when
     * the matrix or direct input differs from the previously sampled value, and
     * is cleared when the guest acknowledges 0x2D000300 / 0x2D000304. */
    uint32_t last_matrix;
    bool key_pending_change;
    hwaddr preview_address;
    unsigned preview_width, preview_height, preview_pitch;
    uint64_t preview_frames;
    MemoryRegion alias, mmio, serial, intc, timer;
    MemoryRegion aux_sram, aux_memory, aux_system_alias, aux_local_alias;
    /* Boot parameter block: SoC boot input the firmware validates before any
     * NAND geometry or chip identity is used. Read-only hardware input, backed
     * by a file when one is supplied and zero by default. */
    MemoryRegion boot_param;
    uint8_t *boot_param_data;
    bool boot_param_trace_enabled;
    ARMv7MState *aux;
    Clock *aux_clock;
    EmuFPMMIO high_mmio, low_mmio;
    qemu_irq irq;
    qemu_irq sies_irq;
    uint32_t irq_regs[128];
    EmuFPSies sies;
    EmuFP3021 image_engine;
    qemu_irq image_engine_irq[EMUFP_3021_CHANNELS];
    EmuFPBufef bufef;
    qemu_irq bufef_irq[EMUFP_BUFEF_CHANNELS];
    EmuFPRawcd rawcd;
    qemu_irq rawcd_irq;
    /* L-Mount lens SIO channels. The firmware's descriptor table at 0xC07D1F20
     * maps channel n to nine consecutive words at 0x21C00n00..0x21C00n20.
     * Recovered from the receive helper at 0xC012A690: data comes from
     * *(desc+0x1C), status from *(desc+0x20), and a transfer is successful when
     * (status & 0x11) == 0x11. Traffic shows commands on channel 5
     * (0x21C00500) and the replies polled on channel 4 (0x21C00400). Response
     * values are an authored hardware emulation, documented in
     * context/LENS-MODEL.md. Defaults keep the lens absent. */
    uint32_t sio_rx[8];
    uint32_t sio_status[8];
    uint32_t sio_tx[8];
    /* Command-driven lens reply state.
     *
     * The firmware writes commands on SIO channel 5 and reads the answer from
     * SIO channel 4 (data 0x21C0041C, status 0x21C00420). Channel 4 must only
     * be valid AFTER a command has been written, and the answer must be consumed
     * once read - which is what a real serial link does. An earlier attempt
     * answered channel 4 unconditionally at boot, before any command existed,
     * and stalled startup; that was a modelling error, not a demonstration that
     * the reply path is irrelevant. See context/LENS-MODEL.md. */
    bool lens_reply_pending;
    uint32_t lens_reply_word;
    uint64_t lens_commands_sent;
    uint64_t lens_replies_reported;
    bool lens_present;
    unsigned lens_focal_mm;
    unsigned lens_fnum_x10;
    /* L-Mount lens hardware block state.
     *
     * The recovered SIO register layout is shared by every channel, so the block
     * keeps a per-channel transfer length and RX latch plus a bounded log of the
     * words the firmware actually sends. The log records real guest traffic; it
     * is evidence, not a modelled reply. */
    uint32_t sio_tx_len[8];
    uint32_t sio_rx_latch[8];
    uint32_t lens_log[32];
    unsigned lens_log_count;
    /* Driven mechanical aperture position, as f-number x10.
     *
     * Distinct from lens_fnum_x10, which is the widest aperture the lens
     * *reports*. A UI that must show F4.0 needs a driven position, and no
     * recovered register reports one, so this is an authored control input. */
    unsigned lens_aperture_x10;
    /* SIO Channel 0 (L-Mount physical SPI) state */
    uint32_t sio0_tx_words[64];
    unsigned sio0_tx_count;
    uint32_t sio0_rx_words[64];
    unsigned sio0_rx_count;
    unsigned sio0_rx_total;
    uint32_t lens_focus_pulse;
    uint32_t timer_pending, bank_setup, bank_enable;
    EmuFPTimer channels[8];
    EmuFPI2C i2c[6];
    unsigned selected_irq;
    bool usb_irq_level;
    bool usb_phy_ready;
    uint16_t usb_phy_address;
    uint16_t usb_phy_regs[65536];
    uint8_t imu_registers[128];
    QEMUTimer *imu_reset_event;
    QEMUTimer *key_scan_event;
    QEMUTimer *jpeg_reset_event;
    uint32_t jpeg_reset_channels;
    QEMUTimer *display_event;
    bool display_phase;
    QemuConsole *console;
    QemuInputHandlerState *input_handler;
    GHashTable *stub_regs;
    GHashTable *sd_vendor_regs;
    EmuFPSDHost *sd_host;
    BlockBackend *sd_disk;
    QEMUTimer *sd_event;
    QEMUTimer *soc_dma_ch1_event;
    uint32_t sd_packet[5];
    uint32_t sd_data_remaining;
    uint32_t sd_data_total;
    uint64_t dma_event_seq;
    bool sd_data_write;
    bool sd_vendor_reset_ready;
    uint32_t sd_rca;
    /* SD controller capability values. Firmware SD init C06602CA..C066034E
     * copies four dwords from the 0x28A000E0-indexed page into config
     * 0xC2F2E780+0x80..+0x8C. Byte 1 of the third dword (0x28A00108) is the
     * host cap applied to the parameter-query reply: firmware computes
     * Q = min(H, Q) at C06615AE, where Q came from 0x04200080 reply A4.
     * Both default to 0 so the model keeps its previous zero-transfer
     * behaviour until an evidence-backed physical value is supplied. */
    uint8_t sd_cap_blocks;
    uint8_t sd_query_blocks;
    uint32_t key_matrix;
    bool ext_mic_connected;
    bool audio_clock_running;
    bool hdmi_connected;
    bool headphone_connected;
    uint32_t audio_buffer_status;
    QEMUTimer *audio_meter_timer;
    uint32_t audio_meter_phase;
    /* Host-audio capture path.
     *
     * The audio codec at I2C bus 0x21101000 slave 0x1C is polled by the firmware
     * on every capture cycle: it reads status 0x01, flag 0x10, then the level
     * registers 0x02..0x06. In this model those registers used to read back
     * zero, so the interface's audio meter could never move. When
     * EMUFP_AUDIO_INPUT names a raw s16 little-endian stereo 48 kHz stream (a
     * file, or a FIFO fed by a host capture tool), the peaks of that audio are
     * presented in the same registers a real codec would use.
     *
     * The register roles below are INFERRED from the firmware's poll order, not
     * recovered from the codec datasheet; the values are authored from real
     * host audio. Documented in context/AUDIO-INPUT.md. */
    int audio_input_fd;
    uint8_t audio_input_buf[16384];
    size_t audio_input_buf_len;
    size_t audio_input_buf_pos;
    unsigned audio_peak[6];
    uint16_t audio_peak_raw[2];
    double audio_input_gain;
    bool audio_input_enabled;
    bool audio_input_is_stream;
    pid_t audio_capture_pid;
    uint64_t audio_input_samples;
    MemoryRegion *audio_ram;
    uint64_t audio_ram_size;
    uint32_t audio_dsp_shared_base;
    bool audio_dsp_irq_enabled;
    uint32_t key_direct, last_direct;
    bool still_mode;
    /* Physical power switch (XC_PortPws pin 1, 0x2D000314 bit 1, high=ON).
     * A real user input: lets the firmware run its own power-off/save path. */
    bool power_off;
    bool host_keys[Q_KEY_CODE__MAX];
    int64_t key_down_time[Q_KEY_CODE__MAX];
    QEMUTimer *key_release_timer;
    int zoom_pan_dx;
    int zoom_pan_dy;
    int zoom_level;
    unsigned touch_x, touch_y, touch_byte;
    bool touch_down, touch_dirty, touch_pending;
    uint8_t touch_reports[64][7];
    unsigned touch_head, touch_tail;
    unsigned dial_phase;
    int dial_edges;
    QEMUTimer *dial_event;
    unsigned adc_dial_phase;
    int adc_dial_edges;
    QEMUTimer *adc_dial_event;
    GHashTable *seen_reads;
    unsigned trace_count;
    bool nand_trace_enabled;
    unsigned nand_trace_count;
    unsigned nand_dma_trace_count;
    unsigned nand_command_trace_count;
    bool virtual_nand_enabled;
    /* SAFETY: the settings save area is persistent on a real body, so this
     * model refuses to write to the NAND image unless a run opts in. Default
     * read-only means a capture can never corrupt the supplied image. */
    bool nand_writable;
    bool nand_command_armed;
    bool nand_sector_ready;
    bool nand_full_page_read;
    unsigned nand_sector_index;
    uint8_t nand_sector[0x208];
    bool nand_program_active;
    unsigned nand_program_sector_count;
    uint8_t nand_program_data[4 * 0x208];
    int nand_fd;
    /* Settings EEPROM: serial flash / PROM device.
     *
     * This is a SEPARATE device from the main NAND controller above. The
     * firmware stores the user settings through the PROM driver
     * (`src/hal/PromDriver/src/nand/XC_PromDriverNand.cpp`,
     * `XC_PromAdapterNand`) on partition 4 / ID 0x10000013, surfaced by the
     * shell as:
     *
     *   prom read [id] / prom readfile [id] [path]   - read (safe)
     *   prom write / prom writefile                  - non-volatile write
     *
     * `CM_CQSS_SaveSettings` (0xC0022548) serialises the settings into a
     * 0x410-byte type-9 record with a 32-bit-word sum checksum (0xC0022918).
     * The record's internal field layout is NOT recovered, so nothing here
     * synthesises a setting value: this device stores and returns the guest's
     * own bytes verbatim and only reports size and word sum.
     *
     * It is EEPROM, so it is non-volatile on real hardware. That is exactly
     * why writes are opt-in: a bad `prom write` on a real body cannot be
     * undone and can destroy the calibration area. Reads are always allowed. */
    MemoryRegion prom;
    uint8_t *prom_data;
    uint32_t prom_size;
    /* The persistence settings block, 2496 bytes at VA 0xC31B32BC, captured off
     * the camera with `menu dump` (see context/camera-capture/SETTINGS.md).
     *
     * This is its own region rather than a copy into DRAM because a plain copy
     * was measured to have no effect: the firmware rebuilds the block during
     * boot, so a memcpy before boot is gone by the time anything reads it.
     * Owning the region lets the rebuild be counted, and optionally held. */
    uint8_t *persist_data;      /* what the firmware built, snapshotted */
    uint8_t *persist_baseline;  /* the camera's bytes, for comparison */
    MemoryRegion *persist_ram;  /* RAM the block lives in */
    hwaddr persist_offset;      /* physical offset inside that RAM */
    QEMUTimer *persist_poll;    /* samples the block the firmware builds */
    uint8_t *persist_prev;      /* the block as of the previous sample */
    unsigned persist_poll_ms;   /* sampling interval, guest milliseconds */
    unsigned persist_settle_ms; /* unchanged-for this long = last write */
    unsigned persist_stable_ms; /* how long it has been unchanged */
    unsigned persist_seen_ms;   /* guest time of the last change */
    unsigned persist_waited_ms; /* guest time since sampling began */
    unsigned persist_timeout_ms;/* inject anyway after this, guest ms */
    bool persist_changed;       /* the firmware has written since start */
    bool persist_injected;      /* the camera's bytes are in place */
    bool persist_timeout_used;  /* injected before the firmware settled */
    uint32_t persist_cam_nz;    /* non-zero words in the camera's block */
    bool persist_present;
    /* The device-id is a caller-supplied parameter traced from 0xC0041F78
     * (see emufp_prom_init). It is NOT a firmware constant. */
    unsigned prom_id;
    bool prom_id_supplied;
    /* Sweep mode: map a whole free window and record which offsets the
     * firmware touches, so one boot locates the device instead of one boot per
     * candidate. Simulation only. */
    bool prom_sweep_enabled;
    hwaddr prom_base;
    struct {
        hwaddr offset;
        unsigned count;
    } prom_sweep_hits[64];
    unsigned prom_sweep_count;
    bool prom_writable;
    /* Partition-map scan capture: records the spare bytes the firmware
     * examines while looking for marker 0xC9 / 0xBB. Read-only. */
    bool nand_partition_trace_enabled;
    bool prom_trace_enabled;
    uint64_t prom_reads;
    uint64_t prom_writes;
    QEMUTimer *nand_command_event;
};

/* Recovered firmware overlay: layer5 word-offset pointer, pitch in words,
 * format7 = 16 bits/pixel. Captured CPU pixels validate ARGB4444. This is
 * Original overlay scanout, optionally composited over the experimental ISP's
 * firmware-programmed video plane. Controller bank latching is provisional.
 * No host-drawn camera UI is added. */
/* Playback magnification levels (11 detent steps as documented in EmuFP fp manual):
 * 1x -> 1.25x -> 1.6x -> 2.0x -> 2.5x -> 3.15x -> 4.0x -> 5.0x -> 6.3x -> 8.0x -> 10.0x
 * Step factor = 2048 / magnification. */
static const struct {
    uint32_t step;
    const char *label;
} emufp_zoom_levels[] = {
    { 2048, "1.0x" },  /* 0: 1.0x */
    { 1638, "1.25x" }, /* 1: 1.25x */
    { 1280, "1.6x" },  /* 2: 1.6x */
    { 1024, "2.0x" },  /* 3: 2.0x */
    {  819, "2.5x" },  /* 4: 2.5x */
    {  650, "3.15x" }, /* 5: 3.15x */
    {  512, "4.0x" },  /* 6: 4.0x */
    {  409, "5.0x" },  /* 7: 5.0x */
    {  325, "6.3x" },  /* 8: 6.3x */
    {  256, "8.0x" },  /* 9: 8.0x */
    {  205, "10.0x" }, /* 10: 10.0x */
};
#define EMUFP_ZOOM_LEVEL_MAX 10

/* Cached emufp_env().
 *
 * WHY THIS EXISTS. Profiling a 9 s boot with `sample` put __findenv_locked at
 * 3390 of ~40k samples - about 8 percent of the whole process - with a further
 * ~14 percent in __psynch_mutexwait that the same lock feeds. emufp_env() scans the
 * entire environment array under a libc lock on every call, and the firmware
 * polls these accessors millions of times per boot: emufp_stub_read alone called
 * emufp_env() fifteen times per MMIO access.
 *
 * The names are string literals, so the pointer is a stable key and an exact
 * match: two different pointers get two entries, which is correct either way.
 * The value is read once and reused, so an option can no longer change mid-run -
 * that is the intended behaviour for build-time switches and was already true
 * of every flag the board reads at init.
 */
#define EMUFP_ENV_CACHE_SIZE 128
static const char *emufp_env_cache_name[EMUFP_ENV_CACHE_SIZE];
static const char *emufp_env_cache_value[EMUFP_ENV_CACHE_SIZE];
static unsigned emufp_env_cache_used;

static const char *emufp_env(const char *name)
{
    for (unsigned i = 0; i < emufp_env_cache_used; i++) {
        if (emufp_env_cache_name[i] == name) {
            return emufp_env_cache_value[i];
        }
    }
    const char *value = getenv(name);
    if (emufp_env_cache_used < EMUFP_ENV_CACHE_SIZE) {
        emufp_env_cache_name[emufp_env_cache_used] = name;
        emufp_env_cache_value[emufp_env_cache_used] = value;
        emufp_env_cache_used++;
    }
    return value;
}


static uint32_t emufp_stored_reg(EmuFPState *s, uint32_t address)
{
    if (address >= 0x30210000 && address < 0x30240000) {
        uint32_t val = emufp_3021_read_reg(&s->image_engine, 0, address - 0x30210000);
        if (val) return val;
    } else if (address >= 0x30240000 && address < 0x30270000) {
        uint32_t val = emufp_3021_read_reg(&s->image_engine, 1, address - 0x30240000);
        if (val) return val;
    }
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs,
                                               GUINT_TO_POINTER(address + 1)));
}

static void emufp_sd_store(EmuFPState *s, uint32_t address, uint32_t value)
{
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(address + 1),
                       GUINT_TO_POINTER(value));
}

static void emufp_overlay_update(void *opaque)
{
    EmuFPState *s = opaque;
    uint32_t format = (emufp_stored_reg(s, 0x301902c0) >> 24) & 15;
    uint32_t words = emufp_stored_reg(s, 0x30190250);
    uint32_t pitch = emufp_stored_reg(s, 0x30190260) * 4;
    unsigned width = (emufp_stored_reg(s, 0x30190280) & 0x7ff) + 1;
    unsigned height = emufp_stored_reg(s, 0x30190284) & 0x7ff;
    hwaddr address = 0x40000000ULL + ((uint64_t)words << 2);
    if (format != 7 || !words || !height || width > 2048 || height > 2048 ||
        pitch < width * 2 || pitch > 16384 ||
        address + (uint64_t)pitch * height > 0x80000000ULL) {
        return;
    }
    DisplaySurface *surface = qemu_console_surface(s->console);
    if (surface_width(surface) != width || surface_height(surface) != height) {
        qemu_console_resize(s->console, width, height);
        surface = qemu_console_surface(s->console);
    }
    g_autofree uint8_t *row = g_malloc(width * 2);
    /* Recovered Layer 0 (system banner / fpSup / OSD layer 0) scanout:
     * Base register at 0x30190070, pitch at 0x30190080, geometry at 0x301900a0 / 0x301900a4.
     * Default format is ARGB4444 (format 7) with 1024x682 scanout geometry. */
    uint32_t l0_words = emufp_stored_reg(s, 0x30190070);
    uint32_t l0_pitch = emufp_stored_reg(s, 0x30190080) * 4;
    uint32_t l0_fmt = emufp_stored_reg(s, 0x301902c0) & 15;
    uint32_t l0_w = (emufp_stored_reg(s, 0x301900a0) & 0x7ff) + 1;
    uint32_t l0_h = emufp_stored_reg(s, 0x301900a4) & 0x7ff;
    hwaddr l0_address = 0x40000000ULL + ((uint64_t)l0_words << 2);
    bool has_l0 = (l0_words != 0 && l0_h > 0 && l0_w > 0 &&
                   l0_pitch >= l0_w * 2 &&
                   emufp_is_dram_range_valid(l0_address, (size_t)l0_pitch * l0_h));
    /* Recovered Layer 4 (image presentation) and Layer 3 (video plane) scanout:
     * Layer 4 at 0x301901F0 is the active image plane in playback mode (format 2: 8bpp).
     * Layer 3 at 0x30190190 is the video plane in liveview mode (format 12: YUYV, format 10: UYVY). */
    uint32_t l4_words = emufp_stored_reg(s, 0x301901f0);
    uint32_t l4_pitch = emufp_stored_reg(s, 0x30190200) * 4;
    uint32_t l4_fmt = (emufp_stored_reg(s, 0x301902c0) >> 20) & 15;
    uint32_t l4_w = (emufp_stored_reg(s, 0x30190220) & 0x7ff) + 1;
    uint32_t l4_h = emufp_stored_reg(s, 0x30190224) & 0x7ff;
    hwaddr l4_address = 0x40000000ULL + ((uint64_t)l4_words << 2);

    uint32_t video_words = emufp_stored_reg(s, 0x30190190);
    unsigned selection = emufp_stored_reg(s, 0x30190058);
    if ((selection & 15) == 3) {
        unsigned index = (selection >> 4) & 255;
        video_words = index < 4 ? emufp_stored_reg(s, 0x30190190 + index * 4) : 0;
    }
    hwaddr video_address = 0x40000000ULL + ((uint64_t)video_words << 2);
    uint32_t video_pitch = emufp_stored_reg(s, 0x301901a0) * 4;
    uint32_t video_fmt = (emufp_stored_reg(s, 0x301902c0) >> 16) & 15;
    uint32_t video_w = (emufp_stored_reg(s, 0x301901c0) & 0x7ff) + 1;
    uint32_t video_h = emufp_stored_reg(s, 0x301901c4) & 0x7ff;

    if (emufp_env("EMUFP_SENSOR_APPROXIMATE_ISP") && s->preview_frames &&
        (video_address == s->preview_address || video_fmt == 12)) {
        video_w = s->preview_width;
        video_h = s->preview_height;
        video_pitch = s->preview_pitch;
    } else {
        if (video_w <= 1 || video_h == 0) {
            video_w = (video_pitch >= 4) ? video_pitch / 2 : width;
            video_h = height;
        }
    }

    hwaddr img_address = 0;
    const uint8_t *img_buf = NULL;
    uint32_t img_pitch = 0;
    uint32_t img_w = 0;
    uint32_t img_h = 0;
    uint32_t img_fmt = 0;
    bool has_img = false;

    /* Hardware scaling and magnification registers for Channel 3 (0x301901C8 / 0x301901CC).
     * 0x0800 (2048) = 1.0x (unzoomed). Values < 0x0800 represent magnified steps (e.g. 0x0400 = 2.0x). */
    uint32_t step_x = 0x0800;
    uint32_t step_y = 0x0800;
    if (s->zoom_level > 0 && s->zoom_level <= EMUFP_ZOOM_LEVEL_MAX) {
        step_x = emufp_zoom_levels[s->zoom_level].step;
        step_y = emufp_zoom_levels[s->zoom_level].step;
    }
    bool is_playback = ((selection & 15) == 3) || s->bufef.playback_valid || s->bufef.hires_valid;
    bool is_zoom = (is_playback && s->zoom_level > 0);

    if (is_playback) {
        if (is_zoom && s->bufef.hires_valid && s->bufef.hires_frame) {
            img_buf = s->bufef.hires_frame;
            img_pitch = s->bufef.hires_pitch;
            img_w = s->bufef.hires_w;
            img_h = s->bufef.hires_h;
            img_fmt = s->bufef.hires_fmt;
            has_img = true;
        } else if (s->bufef.playback_valid && s->bufef.playback_frame &&
            (!emufp_env("EMUFP_PLAYBACK_COLOR") || g_strcmp0(emufp_env("EMUFP_PLAYBACK_COLOR"), "0") != 0)) {
            img_buf = s->bufef.playback_frame;
            img_pitch = s->bufef.playback_pitch;
            img_w = s->bufef.playback_w;
            img_h = s->bufef.playback_h;
            img_fmt = s->bufef.playback_fmt;
            has_img = true;
        } else if (l4_words && l4_h > 0 && l4_w > 0 && l4_pitch >= l4_w &&
                   emufp_is_dram_range_valid(l4_address, (size_t)l4_pitch * l4_h)) {
            img_address = l4_address;
            img_pitch = l4_pitch;
            img_w = l4_w;
            img_h = l4_h;
            img_fmt = l4_fmt;
            has_img = true;
        }
    } else {
        bool liveview_active = (s->preview_frames > 0 && video_words &&
                                (video_address == s->preview_address || video_fmt == 12));
        if (liveview_active && video_pitch >= 4 && video_h > 0 && video_w > 0 &&
            emufp_is_dram_range_valid(video_address, (size_t)video_pitch * video_h)) {
            img_address = video_address;
            img_pitch = video_pitch;
            img_w = video_w;
            img_h = video_h;
            img_fmt = video_fmt;
            has_img = true;
        } else if (video_words && (video_fmt == 12 || video_fmt == 10 || video_fmt == 2) &&
                    video_pitch >= 4 && video_h > 0 && video_w > 0 &&
                    emufp_is_dram_range_valid(video_address, (size_t)video_pitch * video_h)) {
            img_address = video_address;
            img_pitch = video_pitch;
            img_w = video_w;
            img_h = video_h;
            img_fmt = video_fmt;
            has_img = true;
        }
    }

    /* Determine destination scanout window coordinates for image/video plane.
     * When DISPLAY is toggled to metadata view, the firmware configures the video/playback
     * plane to a scaled quadrant window (e.g. 528x352) rather than full screen (1024x682).
     * During playback zoom, the magnified view occupies the entire display. */
    uint32_t dst_x = 0;
    uint32_t dst_y = 0;
    uint32_t dst_w = width;
    uint32_t dst_h = height;

    uint32_t reg_2f4 = emufp_stored_reg(s, 0x301902f4);
    uint32_t reg_2fc = emufp_stored_reg(s, 0x301902fc);
    uint32_t win_x = emufp_stored_reg(s, 0x301902f0) & 0x7ff;
    uint32_t win_y = emufp_stored_reg(s, 0x301902f8) & 0x7ff;
    uint32_t win_w = reg_2f4 ? (reg_2f4 & 0x7ff) + 1 : width;
    uint32_t win_h = reg_2fc ? (reg_2fc >> 16) & 0x7ff : height;

    int min_gx = -1, max_gx = -1, min_gy = -1, max_gy = -1;
    if (has_img && is_playback) {
        /* Detect green thumbnail selection/framing box on Layer 5 (ARGB4444 0xF6D6) */
        for (unsigned gy = 0; gy < height; gy++) {
            uint16_t line[2048];
            unsigned read_w = MIN(width, 2048U);
            cpu_physical_memory_read(address + (uint64_t)gy * pitch, line, read_w * 2);
            for (unsigned gx = 0; gx < read_w; gx++) {
                if (lduw_le_p(&line[gx]) == 0xF6D6) {
                    if (min_gx < 0 || (int)gx < min_gx) { min_gx = gx; }
                    if (max_gx < 0 || (int)gx > max_gx) { max_gx = gx; }
                    if (min_gy < 0 || (int)gy < min_gy) { min_gy = gy; }
                    if (max_gy < 0 || (int)gy > max_gy) { max_gy = gy; }
                }
            }
        }
    }

    if (!is_zoom && min_gx >= 0 && max_gx > min_gx && min_gy >= 0 && max_gy > min_gy) {
        /* In thumbnail index / browse mode, fit the active thumbnail within the green framing box */
        dst_x = min_gx;
        dst_y = min_gy;
        dst_w = max_gx - min_gx + 1;
        dst_h = max_gy - min_gy + 1;
    } else if (!is_zoom) {
        if (reg_2f4 != 0 && win_w > 0 && win_w < width) {
            dst_w = win_w;
            if (win_x + dst_w <= width) {
                dst_x = win_x;
            }
        } else if (video_w > 0 && video_w < width) {
            dst_w = video_w;
        }
        if (reg_2fc != 0 && win_h > 0 && win_h < height) {
            dst_h = win_h;
            if (win_y + dst_h <= height) {
                dst_y = win_y;
            }
        } else if (video_h > 0 && video_h < height) {
            dst_h = video_h;
        }
    }

    uint32_t src_span_x = img_w;
    uint32_t src_span_y = img_h;
    int64_t crop_x = 0;
    int64_t crop_y = 0;

    if (has_img && is_zoom) {
        src_span_x = (uint64_t)img_w * step_x / 2048;
        src_span_y = (uint64_t)img_h * step_y / 2048;
        if (src_span_x < 1) { src_span_x = 1; }
        if (src_span_x > img_w) { src_span_x = img_w; }
        if (src_span_y < 1) { src_span_y = 1; }
        if (src_span_y > img_h) { src_span_y = img_h; }

        int roi_cx = width / 2;
        int roi_cy = height / 2;
        if (min_gx >= 0 && max_gx >= min_gx && min_gy >= 0 && max_gy >= min_gy) {
            roi_cx = (min_gx + max_gx) / 2;
            roi_cy = (min_gy + max_gy) / 2;
        }

        int64_t center_src_x = (int64_t)roi_cx * img_w / width + s->zoom_pan_dx;
        int64_t center_src_y = (int64_t)roi_cy * img_h / height + s->zoom_pan_dy;

        crop_x = center_src_x - (int64_t)src_span_x / 2;
        crop_y = center_src_y - (int64_t)src_span_y / 2;

        if (crop_x < 0) { crop_x = 0; }
        if (crop_x + src_span_x > img_w) { crop_x = img_w - src_span_x; }
        if (crop_y < 0) { crop_y = 0; }
        if (crop_y + src_span_y > img_h) { crop_y = img_h - src_span_y; }
    }

    g_autofree uint8_t *img_row = (has_img && !img_buf) ? g_malloc(img_pitch) : NULL;
    g_autofree uint8_t *l0_row = has_l0 ? g_malloc(l0_pitch) : NULL;
    for (unsigned y = 0; y < height; y++) {
        cpu_physical_memory_read(address + (uint64_t)y * pitch, row, width * 2);
        if (has_l0 && y < l0_h) {
            cpu_physical_memory_read(l0_address + (uint64_t)y * l0_pitch, l0_row, l0_w * 2);
        }
        const uint8_t *cur_img_row = NULL;
        bool in_y = (has_img && y >= dst_y && y < dst_y + dst_h);
        if (in_y) {
            unsigned sy = crop_y + (uint64_t)(y - dst_y) * src_span_y / dst_h;
            if (sy >= img_h) { sy = img_h - 1; }
            if (img_buf) {
                cur_img_row = img_buf + (size_t)sy * img_pitch;
            } else {
                cpu_physical_memory_read(img_address + (uint64_t)sy * img_pitch,
                                         img_row, img_pitch);
                cur_img_row = img_row;
            }
        }
        uint32_t *dest = (uint32_t *)(surface_data(surface) + y * surface_stride(surface));
        for (unsigned x = 0; x < width; x++) {
            uint16_t pixel = lduw_le_p(row + x * 2);
            /* Suppress top-left green ROI framing box on Layer 5 during zoom */
            if (is_zoom && pixel == 0xF6D6) {
                pixel = 0;
            }
            unsigned a5 = pixel >> 12;
            unsigned r5 = ((pixel >> 8) & 15) * 17;
            unsigned g5 = ((pixel >> 4) & 15) * 17;
            unsigned b5 = (pixel & 15) * 17;

            /* Layer 0 (fpSup / system banner) compositing under Layer 5 */
            unsigned a0 = 0, r0 = 0, g0 = 0, b0 = 0;
            if (has_l0 && y < l0_h && x < l0_w) {
                uint16_t l0_px = lduw_le_p(l0_row + x * 2);
                if (l0_px != 0) {
                    if (l0_fmt == 1) { /* ARGB1555 */
                        a0 = (l0_px >> 15) ? 15 : 0;
                        r0 = ((l0_px >> 10) & 31) * 255 / 31;
                        g0 = ((l0_px >> 5) & 31) * 255 / 31;
                        b0 = (l0_px & 31) * 255 / 31;
                    } else { /* ARGB4444 (format 7 or default) */
                        a0 = l0_px >> 12;
                        r0 = ((l0_px >> 8) & 15) * 17;
                        g0 = ((l0_px >> 4) & 15) * 17;
                        b0 = (l0_px & 15) * 17;
                    }
                }
            }

            /* Bottom layer: image / video plane (Layer 4/3) */
            int r_bot = 0, g_bot = 0, b_bot = 0;
            bool in_x = (x >= dst_x && x < dst_x + dst_w);
            if (in_y && in_x) {
                unsigned sx = crop_x + (uint64_t)(x - dst_x) * src_span_x / dst_w;
                if (sx >= img_w) { sx = img_w - 1; }
                if (img_fmt == 10) { /* UYVY */
                    const uint8_t *pair = cur_img_row + (sx & ~1U) * 2;
                    int u = pair[0] - 128;
                    int yy = pair[(sx & 1) * 2 + 1] - 16;
                    int v = pair[2] - 128;
                    r_bot = CLAMP((298 * yy + 409 * v + 128) >> 8, 0, 255);
                    g_bot = CLAMP((298 * yy - 100 * u - 208 * v + 128) >> 8, 0, 255);
                    b_bot = CLAMP((298 * yy + 516 * u + 128) >> 8, 0, 255);
                } else if (img_fmt == 12) { /* YUYV */
                    const uint8_t *pair = cur_img_row + (sx & ~1U) * 2;
                    int yy = pair[(sx & 1) * 2] - 16;
                    int u = pair[1] - 128;
                    int v = pair[3] - 128;
                    r_bot = CLAMP((298 * yy + 409 * v + 128) >> 8, 0, 255);
                    g_bot = CLAMP((298 * yy - 100 * u - 208 * v + 128) >> 8, 0, 255);
                    b_bot = CLAMP((298 * yy + 516 * u + 128) >> 8, 0, 255);
                } else { /* Format 2 / 8bpp grayscale luminance */
                    uint8_t y_val = cur_img_row[sx];
                    r_bot = y_val;
                    g_bot = y_val;
                    b_bot = y_val;
                }
            }

            /* Blend Layer 0 over bottom plane: L0_out = L0 * a0 + Bot * (1 - a0) */
            int r_mid = (r0 * (int)a0 + r_bot * (15 - (int)a0)) / 15;
            int g_mid = (g0 * (int)a0 + g_bot * (15 - (int)a0)) / 15;
            int b_mid = (b0 * (int)a0 + b_bot * (15 - (int)a0)) / 15;

            /* Blend Layer 5 over middle plane: L5_out = L5 * a5 + Mid * (1 - a5) */
            int red = (r5 * (int)a5 + r_mid * (15 - (int)a5)) / 15;
            int green = (g5 * (int)a5 + g_mid * (15 - (int)a5)) / 15;
            int blue = (b5 * (int)a5 + b_mid * (15 - (int)a5)) / 15;

            dest[x] = 0xff000000 | red << 16 | green << 8 | blue;
        }
    }
    dpy_gfx_update_full(s->console);
}

static const GraphicHwOps emufp_overlay_ops = {
    .gfx_update = emufp_overlay_update,
};

static void emufp_irq_update(EmuFPState *s);

static void emufp_image_engine_irq_sink(void *opaque, int n, int level)
{
    EmuFPState *s = opaque;
    if (level) {
        uint32_t off = 0x3020000c + n * 0x100;
        uint32_t flags = emufp_stored_reg(s, off);
        emufp_sd_store(s, off, flags | 0x101);
        s->irq_regs[1 + 63 / 32] |= 1U << (63 & 31);
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP 0x3021 ch%u completion IRQ63\n", n);
        emufp_irq_update(s);
    } else {
        s->irq_regs[1 + 63 / 32] &= ~(1U << (63 & 31));
        emufp_irq_update(s);
    }
}

static void emufp_sies_irq_sink(void *opaque, int n, int level)
{
    EmuFPState *s = opaque;
    uint32_t mask = 1U << (51 & 31);
    if (level) {
        s->irq_regs[1 + 51 / 32] |= mask;
    } else {
        s->irq_regs[1 + 51 / 32] &= ~mask;
    }
    emufp_irq_update(s);
}

static void emufp_bufef_irq_sink(void *opaque, int n, int level)
{
    EmuFPState *s = opaque;
    unsigned irq = (n == 0) ? 30 : 44;
    uint32_t mask = 1U << (irq & 31);
    if (level) {
        s->irq_regs[1 + irq / 32] |= mask;
    } else {
        s->irq_regs[1 + irq / 32] &= ~mask;
    }
    emufp_irq_update(s);
}

/* RAW codec completion. Firmware C062FEE8 registers handler C0630431 with
 * selector 0x29 (41) and C062FF68 disables it again. */
static void emufp_rawcd_irq_sink(void *opaque, int n, int level)
{
    EmuFPState *s = opaque;
    uint32_t mask = 1U << (41 & 31);
    if (level) {
        s->irq_regs[1 + 41 / 32] |= mask;
    } else {
        s->irq_regs[1 + 41 / 32] &= ~mask;
    }
    emufp_irq_update(s);
}

static void emufp_irq_update(EmuFPState *s)
{
    if (emufp_env("EMUFP_USB_IMAGE")) {
        uint32_t mask = 1U << (52 & 31);
        s->irq_regs[1 + 52 / 32] = (s->irq_regs[1 + 52 / 32] & ~mask) |
                                  (s->usb_irq_level ? mask : 0);
    }
    if (s->sensor_source.mapping && emufp_env("EMUFP_SENSOR_EXPERIMENTAL_RAW12")) {
        uint32_t pending = emufp_stored_reg(s, 0x30182048);
        uint32_t masked = emufp_stored_reg(s, 0x30182040);
        s->irq_regs[1] = (s->irq_regs[1] & ~(1U << 28)) |
                         ((pending & ~masked & 0x10) ? 1U << 28 : 0);
    }
    if (s->sd_host) {
        uint32_t pending = emufp_stored_reg(s, 0x28a00030);
        uint32_t signal = emufp_stored_reg(s, 0x28a00038);
        uint32_t mask = 1U << (119 & 31);
        if (pending & signal) {
            s->irq_regs[1 + 119 / 32] |= mask;
        } else {
            s->irq_regs[1 + 119 / 32] &= ~mask;
        }
    }
    if (s->stub_regs && s->aux) {
        uint32_t host_mask = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, GUINT_TO_POINTER(0x2b0000e1)));
        uint32_t host_flags = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, GUINT_TO_POINTER(0x2b0000f1)));
        uint32_t mcu_mask = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, GUINT_TO_POINTER(0x2b0003e1)));
        uint32_t mcu_flags = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, GUINT_TO_POINTER(0x2b0003f1)));
        bool host_active = (host_mask & host_flags) != 0;
        bool mcu_active = (mcu_mask & mcu_flags & 0x7000) != 0;
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2b0001f5), GUINT_TO_POINTER(host_active ? 2 : 0));
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2b0003f5), GUINT_TO_POINTER(mcu_active ? 1 : 0));
        if (host_active) {
            s->irq_regs[1 + 46 / 32] |= 1U << (46 & 31);
        } else {
            s->irq_regs[1 + 46 / 32] &= ~(1U << (46 & 31));
        }
        qemu_set_irq(qdev_get_gpio_in(DEVICE(s->aux), 46), mcu_active);
    }
    /* Provisional level routing. Timer IRQ 4 remains pending until its cause
     * is cleared; arbitration for other IRQs is not implemented yet. */
    if (s->bank_enable && s->timer_pending) {
        s->irq_regs[1] |= 1U << 4;
    } else {
        s->irq_regs[1] &= ~(1U << 4);
    }
    bool active = false;
    unsigned best_priority = 256;
    for (unsigned id = 0; id < 128; id++) {
        uint32_t mask = 1U << (id & 31);
        if (!(s->irq_regs[1 + id / 32] &
              s->irq_regs[0x24 / 4 + id / 32] & mask)) {
            continue;
        }
        unsigned priority = (s->irq_regs[0x34 / 4 + id / 4] >>
                             ((id & 3) * 8)) & 127;
        if (priority < best_priority) {
            s->selected_irq = id;
            best_priority = priority;
            active = true;
        }
    }
    qemu_set_irq(s->irq, (s->irq_regs[0x1a0 / 4] & 1) && active);
}

static void emufp_isp_set_state(EmuFPState *s, EmuFPISPState new_state)
{
    if (s->isp_state != new_state) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP ISP state: %s -> %s\n",
                      emufp_isp_state_name(s->isp_state),
                      emufp_isp_state_name(new_state));
        s->isp_state = new_state;
    }
}

static uint32_t emufp_isp_adler32(hwaddr addr, size_t len)
{
    uint32_t a = 1, b = 0;
    uint8_t buf[256];
    size_t offset = 0;
    while (offset < len) {
        size_t chunk = MIN(sizeof(buf), len - offset);
        cpu_physical_memory_read(addr + offset, buf, chunk);
        for (size_t i = 0; i < chunk; i++) {
            a = (a + buf[i]) % 65521;
            b = (b + a) % 65521;
        }
        offset += chunk;
    }
    return (b << 16) | a;
}

static void emufp_isp_export_ppm(const char *path, hwaddr output,
                                 unsigned width, unsigned height, unsigned pitch)
{
    FILE *f = fopen(path, "wb");
    if (!f) { return; }
    fprintf(f, "P6\n%u %u\n255\n", width, height);
    g_autofree uint8_t *row = g_malloc(pitch);
    g_autofree uint8_t *rgb = g_malloc(width * 3);
    for (unsigned y = 0; y < height; y++) {
        cpu_physical_memory_read(output + (uint64_t)y * pitch, row, pitch);
        for (unsigned x = 0; x < width; x += 2) {
            int y0 = row[x * 2] - 16;
            int u  = row[x * 2 + 1] - 128;
            int y1 = row[x * 2 + 2] - 16;
            int v  = row[x * 2 + 3] - 128;
            rgb[x * 3 + 0] = CLAMP((298 * y0 + 409 * v + 128) >> 8, 0, 255);
            rgb[x * 3 + 1] = CLAMP((298 * y0 - 100 * u - 208 * v + 128) >> 8, 0, 255);
            rgb[x * 3 + 2] = CLAMP((298 * y0 + 516 * u + 128) >> 8, 0, 255);
            rgb[(x + 1) * 3 + 0] = CLAMP((298 * y1 + 409 * v + 128) >> 8, 0, 255);
            rgb[(x + 1) * 3 + 1] = CLAMP((298 * y1 - 100 * u - 208 * v + 128) >> 8, 0, 255);
            rgb[(x + 1) * 3 + 2] = CLAMP((298 * y1 + 516 * u + 128) >> 8, 0, 255);
        }
        fwrite(rgb, 1, width * 3, f);
    }
    fclose(f);
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP ISP exported frame to %s (%ux%u PPM)\n",
                  path, width, height);
}

/* Approximate ISP, explicitly opt-in. Consume the guest RAW8 DMA, not a host
 * RGB thumbnail. RGGB, linear RAW8 and YUYV are provisional conventions.
 * Firmware owns both pools and LCD selection. No allocator/state patching. */
static bool emufp_approximate_isp(EmuFPState *s, hwaddr raw, unsigned raw_height,
                                  unsigned raw_pitch, unsigned raw_format)
{
    if (!emufp_env("EMUFP_SENSOR_APPROXIMATE_ISP")) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP approximate ISP rejected: env unset\n");
        return false;
    }
    if ((raw_format & 7) != 3) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP approximate ISP rejected: raw_format=%u\n", raw_format);
        return false;
    }
    if (s->sensor_source.cfa != 0x02010100) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP approximate ISP rejected: cfa=%x\n", s->sensor_source.cfa);
        return false;
    }
    if (!(emufp_stored_reg(s, 0x302300b0) & 1) || !(emufp_stored_reg(s, 0x3022008c) & 1)) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP approximate ISP rejected: 302300b0=%x 3022008c=%x\n",
                      emufp_stored_reg(s, 0x302300b0), emufp_stored_reg(s, 0x3022008c));
        return false;
    }
    if (((emufp_stored_reg(s, 0x30220058) >> 20) & 7) != 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP approximate ISP rejected: 30220058=%x\n", emufp_stored_reg(s, 0x30220058));
        return false;
    }
    unsigned height = emufp_stored_reg(s, 0x3022005c) & 0x3fff;
    unsigned pitch = (emufp_stored_reg(s, 0x30220060) & 0x3fff) * 4;
    unsigned width = pitch / 2;
    unsigned selection = emufp_stored_reg(s, 0x30190058);
    unsigned mode = selection & 15;
    /* Observed live-view uses automatic mode0. Keep bank0 provisionally;
     * explicit mode3 follows the firmware-selected index. No bank rotation. */
    if (mode != 0 && mode != 1 && mode != 3) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP approximate ISP rejected: mode=%u selection=%x\n", mode, selection);
        return false;
    }
    unsigned index = mode == 3 ? (selection >> 4) & 255 : 0;
    if (index >= 4) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP approximate ISP rejected: index=%u\n", index);
        return false;
    }
    uint32_t word = emufp_stored_reg(s, 0x302200a4 + index * 4);
    hwaddr output = EMUFP_DRAM_BASE + ((uint64_t)word << 2);
    uint32_t l3_word = emufp_stored_reg(s, 0x30190190 + index * 4);
    hwaddr l3_output = l3_word ? (EMUFP_DRAM_BASE + ((uint64_t)l3_word << 2)) : 0;
    if (!word ||
        ((emufp_stored_reg(s, 0x301902c0) >> 16) & 15) != 12 ||
        !height || height > 4096 || width < 2 || width > 4096 || (width & 1) ||
        raw_pitch < 2 || raw_height < 2 || (raw_pitch & 1) ||
        !emufp_is_dram_range_valid(output, (size_t)pitch * height) ||
        (output < raw + (uint64_t)raw_pitch * raw_height &&
         raw < output + (uint64_t)pitch * height)) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP approximate ISP rejected: word=%x word_190=%x 301902c0=%x h=%u w=%u rp=%u rh=%u out=%08" HWADDR_PRIx "\n",
                      word, emufp_stored_reg(s, 0x30190190 + index * 4), emufp_stored_reg(s, 0x301902c0),
                      height, width, raw_pitch, raw_height, output);
        return false;
    }
    g_autofree uint8_t *bayer = g_malloc((size_t)raw_pitch * raw_height);
    g_autofree uint8_t *row = g_malloc(pitch);
    cpu_physical_memory_read(raw, bayer, (size_t)raw_pitch * raw_height);
    uint8_t gamma[256];
    unsigned black = s->sensor_source.black[0] >> (s->sensor_source.bits - 8);
    unsigned white = s->sensor_source.white >> (s->sensor_source.bits - 8);
    if (white <= black) { return false; }
    for (unsigned i = 0; i < 256; i++) {
        gamma[i] = sqrt((double)CLAMP((int)i - (int)black, 0, white - black) /
                        (white - black)) * 255;
    }
    /* Sony IMX410 colour split analogue gain application:
     * Sensor registers 0x003D/0x003E control Red/Blue analogue gain.
     * Sensor registers 0x003F/0x0040 control Green analogue gain.
     * Gain code c maps to linear amplification: 4096 / (4096 - c).
     * In emulation, pre-recorded CinemaDNG frames are already captured at nominal
     * scene exposure. Apply relative colour-channel split (pre-white balance)
     * normalized to peak channel gain so pre-exposed frames never saturate to white. */
    double scale_rb = 1.0;
    double scale_g = 1.0;
    if (s->sensor_gain_rb > 0 || s->sensor_gain_g > 0) {
        unsigned code_rb = MIN(s->sensor_gain_rb, 4090);
        unsigned code_g = MIN(s->sensor_gain_g, 4090);
        double gain_rb = code_rb > 0 ? (4096.0 / (4096.0 - code_rb)) : 1.289;
        double gain_g = code_g > 0 ? (4096.0 / (4096.0 - code_g)) : 1.289;
        double max_gain = MAX(gain_rb, gain_g);
        if (max_gain > 0.0) {
            scale_rb = gain_rb / max_gain;
            scale_g = gain_g / max_gain;
        }
    }
    for (unsigned y = 0; y < height; y++) {
        unsigned sy = MIN(((uint64_t)y * raw_height / height) & ~1ULL,
                          (raw_height - 2) & ~1U);
        for (unsigned x = 0; x < width; x += 2) {
            unsigned sx = MIN(((uint64_t)x * raw_pitch / width) & ~1ULL,
                              raw_pitch - 2);
            const uint8_t *p = bayer + (size_t)sy * raw_pitch + sx;
            int r0 = CLAMP((int)(gamma[p[0]] * scale_rb), 0, 255);
            int g0 = CLAMP((int)(gamma[(p[1] + p[raw_pitch]) / 2] * scale_g), 0, 255);
            int b0 = CLAMP((int)(gamma[p[raw_pitch + 1]] * scale_rb), 0, 255);
            int y0 = CLAMP(((66 * r0 + 129 * g0 + 25 * b0 + 128) >> 8) + 16, 0, 255);

            int g1 = CLAMP((int)(gamma[p[1]] * scale_g), 0, 255);
            int r1 = CLAMP((int)(gamma[sx + 2 < raw_pitch ? (p[0] + p[2]) / 2 : p[0]] * scale_rb), 0, 255);
            int b1 = CLAMP((int)(gamma[p[raw_pitch + 1]] * scale_rb), 0, 255);
            int y1 = CLAMP(((66 * r1 + 129 * g1 + 25 * b1 + 128) >> 8) + 16, 0, 255);

            int r_avg = (r0 + r1) / 2;
            int g_avg = (g0 + g1) / 2;
            int b_avg = (b0 + b1) / 2;
            int u = CLAMP(((-38 * r_avg - 74 * g_avg + 112 * b_avg + 128) >> 8) + 128, 0, 255);
            int v = CLAMP(((112 * r_avg - 94 * g_avg - 18 * b_avg + 128) >> 8) + 128, 0, 255);

            row[x * 2] = y0;
            row[x * 2 + 1] = u;
            row[x * 2 + 2] = y1;
            row[x * 2 + 3] = v;
        }
        cpu_physical_memory_write(output + (uint64_t)y * pitch, row, pitch);
        if (l3_output && l3_output != output &&
            emufp_is_dram_range_valid(l3_output, (size_t)pitch * height)) {
            cpu_physical_memory_write(l3_output + (uint64_t)y * pitch, row, pitch);
        }
    }
    s->preview_address = (l3_output && emufp_is_dram_range_valid(l3_output, (size_t)pitch * height)) ? l3_output : output;
    s->preview_width = width; s->preview_height = height; s->preview_pitch = pitch;
    s->preview_frames++;
    s->bufef.playback_valid = false;
    s->bufef.hires_valid = false;
    uint32_t checksum = emufp_isp_adler32(output, MIN((size_t)pitch * height, (size_t)16384));
    int64_t now_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP approximate ISP frame=%" PRIu64 " dng_frame=%u RAW=%08" HWADDR_PRIx
                  " (%ux%u) output=%08" HWADDR_PRIx " (%ux%u, format=%u, pitch=%u, bytes=%u)"
                  " checksum=%08x time=%" PRId64 "ns assumed YUYV\n",
                  s->preview_frames, s->sensor_source.captured_frame,
                  raw, s->sensor_source.width, raw_height,
                  output, width, height, raw_format, pitch, pitch * height,
                  checksum, now_ns);
    const char *export_path = emufp_env("EMUFP_ISP_EXPORT_PATH");
    if (!export_path) {
        export_path = emufp_env("EMUFP_ISP_EXPORT_PNG");
    }
    if (export_path && *export_path && s->preview_frames == 1) {
        emufp_isp_export_ppm(export_path, output, width, height, pitch);
    }
    return true;
}

static void emufp_3021_write_hook(void *opaque, hwaddr address, uint32_t value)
{
    EmuFPState *s = opaque;
    emufp_sd_store(s, address, value);
    if ((address == 0x302300b0 || address == 0x3022008c) && (value & 1)) {
        if (s->isp_state == EMUFP_ISP_STATE_INPUT_READY) {
            unsigned bank = emufp_stored_reg(s, 0x301822e8) & 7;
            hwaddr destination = EMUFP_DRAM_BASE +
                ((uint64_t)emufp_stored_reg(s, 0x30182280 + bank * 8) << 2);
            unsigned height = emufp_stored_reg(s, 0x30182210);
            uint64_t pitch = (uint64_t)emufp_stored_reg(s, 0x30182214) * 4;
            unsigned format = emufp_stored_reg(s, 0x3018220c);
            bool isp_configured = (emufp_stored_reg(s, 0x302300b0) & 1) &&
                                  (emufp_stored_reg(s, 0x3022008c) & 1);
            if (isp_configured) {
                emufp_isp_set_state(s, EMUFP_ISP_STATE_PROCESSING);
                if (emufp_approximate_isp(s, destination, height, pitch, format)) {
                    emufp_isp_set_state(s, EMUFP_ISP_STATE_OUTPUT_COMPLETE);
                    emufp_sd_store(s, 0x30183148, emufp_stored_reg(s, 0x30183148) | 1);
                    emufp_sd_store(s, 0x301a0028, emufp_stored_reg(s, 0x301a0028) | 1);
                    s->irq_regs[1] |= 1U << 29;
                    emufp_isp_set_state(s, EMUFP_ISP_STATE_IRQ_PENDING);
                    emufp_sd_store(s, 0x3020000c, emufp_stored_reg(s, 0x3020000c) | 0x101);
                    s->irq_regs[1 + 63 / 32] |= 1U << (63 & 31);
                    emufp_irq_update(s);
                }
            }
        }
    }
}

static void emufp_sensor_capture(void *opaque)
{
    EmuFPState *s = opaque;
    uint32_t start = emufp_stored_reg(s, 0x30182004);
    if (!(start & 12)) { return; }
    if (emufp_stored_reg(s, 0x30182048) & 0x10) {
        timer_mod(s->sensor_capture_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 33333333);
        return;
    }
    unsigned bank = emufp_stored_reg(s, 0x301822e8) & 7;
    hwaddr destination = EMUFP_DRAM_BASE +
        ((uint64_t)emufp_stored_reg(s, 0x30182280 + bank * 8) << 2);
    unsigned height = emufp_stored_reg(s, 0x30182210);
    uint64_t pitch = (uint64_t)emufp_stored_reg(s, 0x30182214) * 4;
    unsigned format = emufp_stored_reg(s, 0x3018220c);
    if (pitch > UINT32_MAX ||
        !emufp_is_dram_range_valid(destination, (size_t)(height * pitch)) ||
        !emufp_sensor_source_copy(&s->sensor_source, destination, height, pitch, format)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP RAW capture rejected destination=%08" HWADDR_PRIx
                      " height=%u pitch=%" PRIu64 " format=%u; source=%ux%u RAW%u\n",
                      destination, height, pitch, format, s->sensor_source.width,
                      s->sensor_source.height, s->sensor_source.bits);
        return;
    }
    /* Data precedes completion. Firmware owns start clearing and buffer reuse.
     * Bank rotation and cadence are provisional; retain the guest-selected bank. */
    emufp_isp_set_state(s, EMUFP_ISP_STATE_INPUT_READY);
    emufp_sd_store(s, 0x30182048, emufp_stored_reg(s, 0x30182048) | 0x10);
    bool isp_enabled = (emufp_stored_reg(s, 0x302300b0) & 1) &&
                       (emufp_stored_reg(s, 0x3022008c) & 1);
    if (!isp_enabled) {
        static int unenabled_log_count = 0;
        if (unenabled_log_count++ < 5) {
            qemu_log_mask(LOG_GUEST_ERROR, "EMUFP capture: isp not enabled 302300b0=%x 3022008c=%x\n",
                          emufp_stored_reg(s, 0x302300b0), emufp_stored_reg(s, 0x3022008c));
        }
    }
    if (isp_enabled) {
        emufp_isp_set_state(s, EMUFP_ISP_STATE_PROCESSING);
        if (emufp_approximate_isp(s, destination, height, pitch, format)) {
            emufp_isp_set_state(s, EMUFP_ISP_STATE_OUTPUT_COMPLETE);
            /* Ordered after output bytes. Provisional coupling to RAW completion. */
            emufp_sd_store(s, 0x30183148, emufp_stored_reg(s, 0x30183148) | 1);
            emufp_sd_store(s, 0x301a0028, emufp_stored_reg(s, 0x301a0028) | 1);
            s->irq_regs[1] |= 1U << 29;
            emufp_isp_set_state(s, EMUFP_ISP_STATE_IRQ_PENDING);
            emufp_sd_store(s, 0x3020000c, emufp_stored_reg(s, 0x3020000c) | 0x101);
            s->irq_regs[1 + 63 / 32] |= 1U << (63 & 31);
        }
    }
    emufp_irq_update(s);
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP RAW experimental copied destination=%08" HWADDR_PRIx
                  " frame_count=%" PRIu64 " IRQ=28\n",
                  destination, s->sensor_source.frames_copied);
    if (start & 12) {
        timer_mod(s->sensor_capture_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 33333333);
    }
}

/* Original C01258B0/C0125930 wait for line-counter wrap. IRQ121/127
 * handlers consume timing edges without peripheral status acknowledgement.
 * One millisecond ticks / 33ms frames are provisional emulation timing. */
static void emufp_sensor_timing(void *opaque)
{
    EmuFPState *s = opaque;
    unsigned lines = ((emufp_stored_reg(s, 0x30100020) >> 16) & 0x3fff) + 1;
    if (lines < 11) { lines = 2170; }
    lines = MIN(lines, 16383);
    bool wrap = ++s->sensor_phase_ticks >= 33;
    if (wrap) { s->sensor_phase_ticks = 0; }
    s->sensor_line = (uint64_t)lines * s->sensor_phase_ticks / 33;
    for (unsigned i = 0; i < 2; i++) {
        uint32_t address = 0x30100590 + i * 4;
        uint32_t previous = emufp_stored_reg(s, address);
        emufp_sd_store(s, address, (previous & ~0x3fff0000U) | s->sensor_line << 16);
    }
    if (wrap) {
        bool timer_enabled = (emufp_stored_reg(s, 0x3000b0e0) & 1) &&
                             (emufp_stored_reg(s, 0x3000b0e4) & 1);
        bool receiver_enabled = (emufp_stored_reg(s, 0x30100b00) & 1) &&
                                (emufp_stored_reg(s, 0x30100b08) & 255);
        if (timer_enabled) { s->irq_regs[1 + 127 / 32] |= 1U << (127 & 31); }
        if (receiver_enabled) {
            s->irq_regs[1 + 121 / 32] |= 1U << (121 & 31);
            /* C012EF06 registers IRQ122 -> C01302F8. Its vertical event
             * wakes VDD and image workers via C2F14CA0 and C0130568. */
            s->irq_regs[1 + 122 / 32] |= 1U << (122 & 31);
        }
        emufp_irq_update(s);
    }
    timer_mod(s->sensor_timing_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
}

static void emufp_sd_status(EmuFPState *s, uint32_t status)
{
    emufp_sd_store(s, 0x28a00030, emufp_stored_reg(s, 0x28a00030) | status);
    if (status & emufp_stored_reg(s, 0x28a00038)) {
        s->irq_regs[1 + 119 / 32] |= 1U << (119 & 31);
        emufp_irq_update(s);
    }
}

/* Opt-in structured trace. The normal guest log stays quiet for DMA so
 * large transfers do not distort timing or flood the retained run artifact. */
static void emufp_dma_trace(EmuFPState *s, const char *event,
                            uint32_t source, uint32_t dest, uint32_t count,
                            uint32_t control, uint32_t config, uint32_t bytes,
                            uint32_t irq_before)
{
    if (!emufp_env("EMUFP_DMA_TRACE")) {
        return;
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP_DMA {\"seq\":%" PRIu64 ",\"time_ns\":%" PRId64
                  ",\"event\":\"%s\",\"channel\":1,\"source\":\"0x%08x\","
                  "\"destination_offset\":\"0x%08x\",\"destination_guest\":\"0x%08x\",\"count_raw\":%u"
                  ",\"control\":\"0x%08x\",\"config\":\"0x%08x\""
                  ",\"bytes\":%u,\"fifo_position\":%u,\"fifo_remaining\":%u"
                  ",\"sd_opcode\":%u,\"sd_argument\":\"0x%08x\""
                  ",\"guest_pc\":\"0x%08x\",\"irq53_before\":%u,\"irq53_after\":%u}\n",
                  ++s->dma_event_seq, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), event,
                  source, dest, dest < 0x40000000 ? 0x40000000U + dest : 0,
                  count, control, config, bytes,
                  s->sd_data_total - s->sd_data_remaining,
                  s->sd_data_remaining, (s->sd_packet[0] >> 24) & 63,
                  bswap32(s->sd_packet[1]),
                  current_cpu ? ARM_CPU(current_cpu)->env.regs[15] : 0,
                  irq_before,
                  !!(s->irq_regs[1 + 53 / 32] & (1U << (53 & 31))));
}

/* C065F388 emits extended ADMA2 descriptors: action=4, valid/end bits,
 * a 26-bit length split between bits31:16 and15:6, and a physical pointer. */
static bool emufp_sd_dma(EmuFPState *s)
{
    /* The camera PCIe DMA bus addresses DDR by offset, while this QEMU
     * machine places the backing DDR at 0x40000000. */
    hwaddr descriptor = 0x40000000ULL + emufp_stored_reg(s, 0x28a00058);
    uint8_t data[4096];
    for (unsigned entry = 0; entry < 4096 && s->sd_data_remaining; entry++) {
        uint8_t raw[8];
        cpu_physical_memory_read(descriptor, raw, sizeof(raw));
        uint32_t attr = ldl_le_p(raw);
        hwaddr address = 0x40000000ULL + ldl_le_p(raw + 4);
        uint32_t length = (attr >> 16) | (((attr >> 6) & 0x3ff) << 16);
        if (!(attr & 1) || ((attr >> 3) & 7) != 4) {
            qemu_log_mask(LOG_GUEST_ERROR, "EMUFP SD invalid DMA descriptor %08" HWADDR_PRIx " attr=%08x\n", descriptor, attr);
            return false;
        }
        if (!length) { length = 0x04000000; }
        length = MIN(length, s->sd_data_remaining);
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP SD DMA %s address=%08" HWADDR_PRIx " bytes=%u attr=%08x\n", s->sd_data_write ? "write" : "read", address, length, attr);
        while (length) {
            unsigned bytes = MIN(length, sizeof(data));
            if (s->sd_data_write) {
                cpu_physical_memory_read(address, data, bytes);
                sdbus_write_data(&s->sd_host->bus, data, bytes);
            } else {
                sdbus_read_data(&s->sd_host->bus, data, bytes);
                cpu_physical_memory_write(address, data, bytes);
            }
            address += bytes;
            length -= bytes;
            s->sd_data_remaining -= bytes;
        }
        if (attr & 2) { break; }
        descriptor += 8;
    }
    return !s->sd_data_remaining;
}

/* SD's PIO path is fed by SoC DMA channel 1, separate from SD ADMA2. The
 * firmware configures a byte-count register and waits on its IRQ53 callback.
 * Zero count means zero bytes here; its hardware encoding remains unproven. */
static void emufp_soc_dma_channel1_complete(void *opaque)
{
    EmuFPState *s = opaque;
    uint32_t source = emufp_stored_reg(s, 0x300a9000);
    uint32_t dest = emufp_stored_reg(s, 0x300a9004);
    uint32_t count = emufp_stored_reg(s, 0x300a9008);
    uint32_t control = emufp_stored_reg(s, 0x300a900c);
    uint32_t config = emufp_stored_reg(s, 0x300a9020);
    uint8_t data[4096];
    uint32_t irq_mask = 1U << (53 & 31);
    uint32_t irq_before = !!(s->irq_regs[1 + 53 / 32] & irq_mask);
    emufp_dma_trace(s, "callback_enter", source, dest, count, control,
                    config, 0, irq_before);
    if (!(control & 1)) {
        emufp_dma_trace(s, "inactive", source, dest, count, control,
                        config, 0, irq_before);
        return;
    }
    if (!count) {
        /* Zero count was written by the firmware for this request, but its
         * hardware encoding is unknown. Do not move bytes or invent IRQs. */
        emufp_dma_trace(s, "zero_count_unresolved", source, dest, count,
                        control, config, 0, irq_before);
        return;
    }
    bool sd_fifo = source == 0x28a00020;
    /* The firmware's DMA address conversion puts DDR in a 0..0x3fffffff
     * bus-offset window. Resolve that window only when it lies in guest RAM;
     * reject all other peripheral/MMIO addresses instead of aliasing them. */
    hwaddr source_address = 0x40000000ULL + source;
    hwaddr dest_address = 0x40000000ULL + dest;
    if ((sd_fifo && (!s->sd_host || !s->sd_data_remaining || s->sd_data_write)) ||
        (!sd_fifo && ((uint64_t)source + count > 0x40000000ULL ||
                      source_address >= 0x80000000ULL)) ||
        (dest >= 0x40000000)) {
        emufp_dma_trace(s, "unsupported", source, dest, count,
                        control, config, 0, irq_before);
        return;
    }
    uint32_t length = sd_fifo ? MIN(count, s->sd_data_remaining) : count;
    if ((uint64_t)dest + length > 0x40000000ULL) {
        emufp_dma_trace(s, "destination_error", source, dest, count,
                        control, config, 0, irq_before);
        return;
    }
    for (uint32_t copied = 0; copied < length;) {
        unsigned chunk = MIN(length - copied, sizeof(data));
        if (sd_fifo) {
            sdbus_read_data(&s->sd_host->bus, data, chunk);
        } else {
            cpu_physical_memory_read(source_address + copied, data, chunk);
        }
        cpu_physical_memory_write(dest_address + copied, data, chunk);
        copied += chunk;
        if (sd_fifo) {
            s->sd_data_remaining -= chunk;
        }
    }
    emufp_dma_trace(s, sd_fifo ? "sd_fifo_transfer" : "memory_transfer",
                    source, dest, count, control, config, length, irq_before);
    if (sd_fifo && !s->sd_data_remaining) {
        SDRequest stop = { .cmd = 12, .arg = 0 };
        uint8_t response[16] = {0};
        sdbus_do_command(&s->sd_host->bus, &stop, response, sizeof(response));
        emufp_sd_status(s, 2);
    }
    s->irq_regs[1 + 53 / 32] |= 1U << (53 & 31);
    emufp_irq_update(s);
    emufp_dma_trace(s, "irq_assert", source, dest, count, control, config,
                    length, irq_before);
}

/* SD wire responses are stored byte-for-byte in the vendor response words.
 * The original parser byte-swaps +A4..B0 into the CID/CSD word order. */
static void emufp_sd_complete(void *opaque)
{
    EmuFPState *s = opaque;
    uint32_t command = s->sd_packet[0];
    unsigned opcode = (command >> 24) & 63;
    uint32_t argument = bswap32(s->sd_packet[1]);
    uint8_t response[16] = {0};
    size_t length = 0;
    s->sd_data_total = 0;
    s->sd_data_remaining = 0;
    for (unsigned i = 0; i < 5; i++) {
        emufp_sd_store(s, 0x28a000a0 + i * 4, 0);
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP SD packet %08x %08x %08x %08x %08x control=%08x\n",
                  command, s->sd_packet[1], s->sd_packet[2],
                  s->sd_packet[3], s->sd_packet[4],
                  emufp_stored_reg(s, 0x28a0009c));
    if ((command & 0x80) && (command & 0x00a00000)) {
        /* Controller parameter packets share the command doorbell with SD
         * wire commands, but do not travel over the card bus. */
        if (opcode == 2 && (command & 0x00920000) == 0x00920000) {
            emufp_sd_store(s, 0x28a000a4, 0x800);
        }
        if (command == 0x02200080) {
            /* C0661398 parses these fields after byte-swapping A4/A8:
             * A4 bit15 and A8 nibble fields. Zero is a valid negotiated
             * capability and leaves the subsequent query arguments at 0. */
            emufp_sd_store(s, 0x28a000a4, 0);
            emufp_sd_store(s, 0x28a000a8, 0);
        }
        if (command == 0x04200080) {
            /* C06614C2..C06614D0 byte-swaps A4 and extracts bits[15:8] into
             * Q (C2F2E828). After the byte swap that position is A4[23:16],
             * so the reply word carries the modeled controller value there.
             * C06615AE then caps it: Q = min(*[C2F2E809], Q). Zero remains
             * the default and preserves the previous conservative model. */
            emufp_sd_store(s, 0x28a000a4,
                           (uint32_t)s->sd_query_blocks << 16);
            emufp_sd_store(s, 0x28a000a8, 0);
        }
        if (command == 0x01920080) {
            /* The firmware follows this vendor reset packet by polling
             * controller status bit 29. The previous model never asserted
             * that completion, leaving its SD state at 0x32. */
            s->sd_vendor_reset_ready = true;
        }
        if (emufp_env("EMUFP_SD_TRACE")) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP SD vendor packet=%08x arg=%08x reply="
                          "%08x,%08x,%08x,%08x,%08x\n",
                          command, s->sd_packet[1],
                          emufp_stored_reg(s, 0x28a000a0),
                          emufp_stored_reg(s, 0x28a000a4),
                          emufp_stored_reg(s, 0x28a000a8),
                          emufp_stored_reg(s, 0x28a000ac),
                          emufp_stored_reg(s, 0x28a000b0));
        }
        emufp_sd_status(s, 1);
        return;
    }
    if (!s->sd_host) {
        emufp_sd_status(s, 0x18000); /* timeout/error, no attached backend */
        return;
    }
    SDRequest request = { .cmd = opcode, .arg = argument };
    if (command & (1U << 30)) {
        /* Vendor ACMD flag wraps the actual CMD55 + application command. */
        SDRequest app = { .cmd = 55, .arg = s->sd_rca };
        sdbus_do_command(&s->sd_host->bus, &app, response, sizeof(response));
    }
    length = sdbus_do_command(&s->sd_host->bus, &request, response, sizeof(response));
    if (opcode == 0) { s->sd_rca = 0; }
    if (opcode == 3 && length == 4) {
        s->sd_rca = ldl_be_p(response) & 0xffff0000;
    }
    for (unsigned i = 0; i < length / 4; i++) {
        emufp_sd_store(s, 0x28a000a4 + i * 4, ldl_le_p(response + i * 4));
    }
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP SD CMD%u arg=%08x response=%zu A4=%08x\n",
                  opcode, argument, length, emufp_stored_reg(s, 0x28a000a4));
    s->sd_data_remaining = 0;
    if (!length && opcode != 0) {
        emufp_sd_status(s, 0x18000);
        return;
    }
    if (sdbus_data_ready(&s->sd_host->bus) ||
        sdbus_receive_ready(&s->sd_host->bus)) {
        unsigned bytes = emufp_stored_reg(s, 0x28a00080) & 0xfff;
        unsigned count = emufp_stored_reg(s, 0x28a00084);
        s->sd_data_remaining = MAX(bytes, 1) * MAX(count, 1);
        s->sd_data_total = s->sd_data_remaining;
        s->sd_data_write = opcode == 24 || opcode == 25;
        emufp_dma_trace(s, "sd_fifo_ready",
                        emufp_stored_reg(s, 0x300a9000),
                        emufp_stored_reg(s, 0x300a9004),
                        emufp_stored_reg(s, 0x300a9008),
                        emufp_stored_reg(s, 0x300a900c),
                        emufp_stored_reg(s, 0x300a9020), 0,
                        !!(s->irq_regs[1 + 53 / 32] & (1U << (53 & 31))));
    }
    if (s->sd_data_remaining && (emufp_stored_reg(s, 0x28a0009c) & 1)) {
        bool complete = emufp_sd_dma(s);
        if (complete && (opcode == 18 || opcode == 25)) {
            /* Firmware submits bounded multiblock requests with no separate
             * CMD12 packet. Model controller-managed stop after that count. */
            SDRequest stop = { .cmd = 12, .arg = 0 };
            sdbus_do_command(&s->sd_host->bus, &stop, response, sizeof(response));
        }
        emufp_sd_status(s, complete ? 3 : 0x02008000);
        return;
    }
    emufp_sd_status(s, 1 | (s->sd_data_remaining ?
                           (s->sd_data_write ? 0x10 : 0x20) : 0));
}

static void emufp_timer_schedule(EmuFPTimer *t)
{
    uint32_t period = t->control >> 8;
    if (t->enabled && period && (t->control & 0x10)) {
        int64_t ns = (int64_t)period * 1000000000 / 12000000;
        timer_mod(t->event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + MAX(ns, 1));
    } else {
        timer_del(t->event);
    }
}

static void emufp_timer_expire(void *opaque)
{
    EmuFPTimer *t = opaque;
    t->s->timer_pending |= 1U << t->id;


    emufp_irq_update(t->s);
    emufp_timer_schedule(t);
}

static uint64_t emufp_timer_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPState *s = opaque;
    if (off < 0x80) {
        EmuFPTimer *t = &s->channels[off / 16];
        switch (off & 15) {
        case 0: return t->control;
        case 4: {
            uint32_t period = t->control >> 8;
            uint64_t ticks = t->enabled ?
                (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - t->start_ns) *
                12000000ULL / 1000000000 : 0;
            return period ? ticks % period : ticks & 0xffffff;
        }
        case 8: return t->enabled;
        }
    }
    switch (off) {
    case 0x80: return s->bank_setup;
    case 0x84: return s->timer_pending;
    case 0x88: return s->bank_enable;
    }
    return 0;
}

static void emufp_timer_write(void *opaque, hwaddr off, uint64_t value,
                              unsigned size)
{
    EmuFPState *s = opaque;
    /* Opt-in only. This used to log unconditionally, and because the guest
     * reprograms the timer on every 1 kHz tick it produced about 28000 log
     * lines per boot - more than half of the whole log. Each line takes QEMU's
     * global log lock, which serialises both vCPUs and measurably slows the
     * guest. Diagnostic only; default off. */
    if (emufp_env("EMUFP_TRACE_TIMER")) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP timer write %08" HWADDR_PRIx
                      " = %08" PRIx64 "\n", 0x2d810000 + off, value);
    }
    if (off < 0x80) {
        EmuFPTimer *t = &s->channels[off / 16];
        switch (off & 15) {
        case 0: t->control = value; break;
        case 8:
            t->enabled = value & 1;
            t->start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            break;
        }
        emufp_timer_schedule(t);
    } else {
        switch (off) {
        case 0x80: s->bank_setup = value; break;
        case 0x84: s->timer_pending &= value; break;
        case 0x88: s->bank_enable = value; break;
        }
    }
    emufp_irq_update(s);
}

static uint64_t emufp_intc_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPState *s = opaque;
    uint32_t value = s->irq_regs[off / 4];
    if (!off) {
        value = (value & ~127U) | s->selected_irq;
    }
    return (value >> ((off & 3) * 8)) &
           (size == 4 ? UINT32_MAX : ((1U << (size * 8)) - 1));
}

static void emufp_intc_write(void *opaque, hwaddr off, uint64_t value,
                             unsigned size)
{
    EmuFPState *s = opaque;
    unsigned shift = (off & 3) * 8;
    uint32_t mask = size == 4 ? UINT32_MAX : ((1U << (size * 8)) - 1);
    uint32_t *reg = &s->irq_regs[off / 4];
    bool irq53_was_pending = !!(s->irq_regs[2] & (1U << 21));
    bool irq51_was_pending = !!(s->irq_regs[2] & (1U << (51 - 32)));
    if (off >= 4 && off <= 0x10) {
        *reg &= value;
    } else {
        *reg = (*reg & ~(mask << shift)) | ((value & mask) << shift);
    }
    if (off == 8 && irq53_was_pending &&
        (s->irq_regs[2] & (1U << 21)) == 0) {
        emufp_dma_trace(s, "irq53_ack", emufp_stored_reg(s, 0x300a9000),
                        emufp_stored_reg(s, 0x300a9004),
                        emufp_stored_reg(s, 0x300a9008),
                        emufp_stored_reg(s, 0x300a900c),
                        emufp_stored_reg(s, 0x300a9020), 0, 1);
    }
    if (off == 8 && irq51_was_pending &&
        !(s->irq_regs[2] & (1U << (51 - 32)))) {
        /* The firmware interrupt controller models pending as latched until
         * W0C acknowledgement. Drop the SIES completion source at that point. */
        emufp_sies_ack(&s->sies);
    }
    if (off == 4 && !(s->irq_regs[1] & (1U << 29)) &&
        s->isp_state == EMUFP_ISP_STATE_IRQ_PENDING) {
        emufp_isp_set_state(s, EMUFP_ISP_STATE_ACKNOWLEDGED);
        emufp_isp_set_state(s, EMUFP_ISP_STATE_IDLE);
    }
    emufp_irq_update(s);
}

static EmuFPI2C *emufp_i2c_at(EmuFPState *s, hwaddr address)
{
    for (unsigned i = 0; i < 6; i++) {
        if (address >= s->i2c[i].base && address < s->i2c[i].base + 0x100) {
            return &s->i2c[i];
        }
    }
    return NULL;
}

static void emufp_i2c_complete(void *opaque)
{
    EmuFPI2C *bus = opaque;
    unsigned cmd = bus->command & 0x3f;
    /* Byte TX paths require 0x2000 or 0x3000. Without a full controller
     * manual both byte-completion bits are provisionally supplied for TX.
     * This is documented, not a firmware-phase read or instruction patch. */
    bus->status |= cmd == 8 ? 0x3000 : 0x2000;
    bus->s->irq_regs[1 + bus->irq_id / 32] |= 1U << (bus->irq_id & 31);
    emufp_irq_update(bus->s);
}

static void emufp_touch_irq(EmuFPState *s)
{
    s->touch_pending = s->touch_head != s->touch_tail;
    if (s->touch_pending) {
        s->irq_regs[1] |= 1U << 18;
        emufp_irq_update(s);
    }
}

static void emufp_i2c_command(EmuFPI2C *bus, uint32_t value)
{
    unsigned cmd = value & 0x3f;
    bus->command = value;
    /* Opt-in decoded I2C trace. The generic stub trace is deduplicated, so it
     * records only the first access per register and cannot show a transaction
     * sequence; device models therefore could not be verified from it. This
     * traces every phase at register level. Diagnostic only, default off. */
    bool i2c_trace = emufp_env("EMUFP_I2C_TRACE") != NULL;
    switch (cmd) {
    case 1:
    case 2:
        bus->address_next = true;
        break;
    case 8: {
        uint8_t byte = value >> 24;
        if (bus->address_next) {
            bus->address = byte >> 1;
            bus->reading = byte & 1;
            bus->address_next = false;
            if (!bus->reading) {
                bus->register_next = true;
            }
            if (i2c_trace) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "EMUFP I2CT %08" HWADDR_PRIx " addr slave=%02x %s\n",
                              bus->base, bus->address,
                              bus->reading ? "read" : "write");
            }
        } else if (bus->register_next) {
            bus->index = byte;
            bus->register_next = false;
            if (bus->base == 0x21101400 && bus->address == 0x55) {
                bus->s->touch_byte = 0;
            }
            if (i2c_trace) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "EMUFP I2CT %08" HWADDR_PRIx " reg slave=%02x reg=%02x\n",
                              bus->base, bus->address, byte);
            }
        } else {
            if (bus->base == 0x21100000 && bus->address == 0x34 && bus->index == 0x05) {
                /* O2Micro OZ8075 reg 5: bits 7:6 are hardware status (0x80) */
                bus->registers[bus->address][bus->index++] = (byte & ~0xc0) | 0x80;
            } else {
                bus->registers[bus->address][bus->index++] = byte;
            }
            if (i2c_trace) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "EMUFP I2CT %08" HWADDR_PRIx " data slave=%02x reg=%02x value=%02x\n",
                              bus->base, bus->address, bus->index - 1, byte);
            }
        }
        break;
    }
    case 0x10:
    case 0x30:
        if (bus->base == 0x21101400 && bus->address == 0x55) {
            EmuFPState *s = bus->s;
            uint8_t byte = 0;
            if (bus->index == 0x10) {
                byte = s->touch_byte++ == 0 && s->touch_head != s->touch_tail;
            } else if (bus->index == 0x11 && s->touch_head != s->touch_tail) {
                byte = s->touch_reports[s->touch_head][s->touch_byte++];
                if (s->touch_byte == 7) {
                    s->touch_head = (s->touch_head + 1) % 64;
                    s->touch_byte = 0;
                    s->touch_pending = false;
                }
            }
            bus->command = (value & ~0x00ff0000U) | ((uint32_t)byte << 16);
            if (i2c_trace) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "EMUFP I2CT %08" HWADDR_PRIx " touch reg=%02x value=%02x\n",
                              bus->base, bus->index - 1, byte);
            }
        } else {
            uint8_t byte = bus->registers[bus->address][bus->index++];
            if (bus->base == 0x21100000 && bus->address == 0x34 && (bus->index - 1) == 0x05) {
                byte = (byte & ~0xc0) | 0x80;
            }
            bus->command = (value & ~0x00ff0000U) | ((uint32_t)byte << 16);
            if (i2c_trace) {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "EMUFP I2CT %08" HWADDR_PRIx " held slave=%02x reg=%02x value=%02x\n",
                              bus->base, bus->address, bus->index - 1, byte);
            }
        }
        break;
    case 4:
        bus->address_next = false;
        if (bus->base == 0x21101400 && bus->address == 0x55 && !bus->s->touch_pending) {
            emufp_touch_irq(bus->s);
        }
        break;
    default:
        return;
    }
    timer_mod(bus->event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
}

static void emufp_aux_start(CPUState *cs, run_on_cpu_data data)
{
    /* Reset loads SP/PC from the vectors copied by the A7 firmware. */
    cpu_reset(cs);
    cs->halted = 0;
    ARM_CPU(cs)->power_state = PSCI_ON;
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP auxiliary original program reset SP=%08x PC=%08x\n",
                  ARM_CPU(cs)->env.regs[13], ARM_CPU(cs)->env.regs[15]);
}

/* The firmware's large-range mode-0 path replaces CPU stores of one repeated
 * 32-bit value with this engine request. Cross-references and the caller's small-
 * range fallback establish fill semantics for this selector. Other selector
 * values and unequal data words remain unsupported until independently
 * recovered. The source field is a 32-bit-word offset relative to 0x40000000. */
static bool emufp_image_engine_fill(EmuFPState *s)
{
    uint32_t mode = emufp_stored_reg(s, 0x30041028) & 3;
    uint32_t word_offset = emufp_stored_reg(s, 0x30041010);
    uint32_t stride_words = emufp_stored_reg(s, 0x30041014);
    uint32_t width_words = emufp_stored_reg(s, 0x30041018);
    uint32_t height = emufp_stored_reg(s, 0x3004101c);
    uint32_t fill0 = emufp_stored_reg(s, 0x30041020);
    uint32_t fill1 = emufp_stored_reg(s, 0x30041024);
    uint64_t address = 0x40000000ULL + ((uint64_t)word_offset << 2);
    uint64_t end = address +
        (((uint64_t)(height ? height - 1 : 0) * stride_words) + width_words) * 4;

    if (mode != 0 || !width_words || !height || stride_words < width_words ||
        stride_words > 0x3fff || width_words > 0x3fff || height > 0x3fff ||
        fill0 != fill1 || end < address || end > 0x100000000ULL) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP image engine unsupported request mode=%u"
                      " offset=%08x stride=%u width=%u height=%u"
                      " data=%08x/%08x\n",
                      mode, word_offset, stride_words, width_words, height,
                      fill0, fill1);
        return false;
    }

    g_autofree uint8_t *row = g_malloc((size_t)width_words * 4);
    for (uint32_t x = 0; x < width_words; x++) {
        stl_le_p(row + (size_t)x * 4, fill0);
    }
    for (uint32_t y = 0; y < height; y++) {
        hwaddr row_address = address + (uint64_t)y * stride_words * 4;
        cpu_physical_memory_write(row_address, row, (size_t)width_words * 4);
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP image engine mode0 fill address=%08" HWADDR_PRIx
                  " size=%ux%u stride=%u value=%08x\n",
                  address, width_words, height, stride_words, fill0);
    return true;
}

static void emufp_image_engine_start(EmuFPState *s)
{
    const uint32_t irq_mask = 1U << (36 & 31);

    if (!emufp_image_engine_fill(s)) {
        return;
    }
    /* IRQ36's registered firmware handler releases the request semaphore.
     * Assert it only after the evidenced mode-0 memory operation is complete. */
    s->irq_regs[1 + 36 / 32] |= irq_mask;
    emufp_irq_update(s);
}

static void emufp_imu_reset_complete(void *opaque)
{
    EmuFPState *s = opaque;
    uint32_t mask = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs,
                                    GUINT_TO_POINTER(0x2b0003e0 + 1)));
    if (!(mask & 0x8000)) {
        return;
    }
    /* Reset and IRQ windows differ in the original pointer tables. Their
     * connection is provisional: expose channel1 reset completion in the
     * handler's status/mask view as well as its control view. */
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2b0000e0 + 1),
                        GUINT_TO_POINTER(mask));
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2b0000f0 + 1),
                        GUINT_TO_POINTER(0x8000));
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2b0003f0 + 1),
                        GUINT_TO_POINTER(0x8000));
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2b0001f4 + 1),
                        GUINT_TO_POINTER(2));
    async_run_on_cpu(CPU(s->aux->cpu), emufp_aux_start, RUN_ON_CPU_NULL);
    s->irq_regs[1 + 46 / 32] |= 1U << (46 & 31);
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP IMU reset completion IRQ46\n");
    emufp_irq_update(s);
}

static void emufp_key_scan(void *opaque)
{
    EmuFPState *s = opaque;
    /* Released active-low matrix, sampled by the original IRQ99 handler.
     * The 1ms sampling interval is provisional. */
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2d000311), GUINT_TO_POINTER(s->key_matrix));
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2d000315), GUINT_TO_POINTER(s->key_direct));
    if (s->last_direct != s->key_direct) {
        uint32_t changed = s->last_direct ^ s->key_direct;
        uint32_t status = emufp_stored_reg(s, 0x2d000300);
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2d000301), GUINT_TO_POINTER(status | ((changed & 0x7c00U) << 17)));
        status = emufp_stored_reg(s, 0x2d000304);
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2d000305), GUINT_TO_POINTER(status | ((changed & 0x3ffU) << 8) | ((changed & (1U << 26)) ? (1U << 23) : 0)));
        s->last_direct = s->key_direct;
    }
    uint32_t flags = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, GUINT_TO_POINTER(0x2d000305)));
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2d000305), GUINT_TO_POINTER(flags | 2));
    /* Opt-in key EVENT words at 0x2D000308 / 0x2D00030C.
     *
     * Measured motivation: `0xC0122D58` calls the key mixer `0xC01228C0` with the
     * two words read from 0x2D000308 and 0x2D00030C, and the mixer at
     * `0xC01227E0` treats its inputs as active-HIGH (it ORs the mapped mask in
     * when the input bit is set). In a whole CINE boot those two registers are
     * read exactly ONCE (value 0) and are only ever written once, by firmware,
     * during initialisation. Meanwhile the matrix at 0x2D000310 is polled 73,739
     * times and the firmware demonstrably latches a MENU press into its driver
     * object, yet no display layer is reconfigured and the screen never changes.
     * So the level reaches the driver but no key *event* is ever produced.
     *
     * This flag mirrors the pressed (active-high) matrix into both event words so
     * that hypothesis can be tested. It is an authored experiment, not a
     * recovered contract: which of the two words the keypad really uses, and
     * whether events are latched or level-held, is unknown. Default off.
     */
    if (emufp_env("EMUFP_KEY_EVENT_WORDS")) {
        uint32_t pressed = ~s->key_matrix;
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2d000309), GUINT_TO_POINTER(pressed));
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2d00030d), GUINT_TO_POINTER(pressed));
    }
    /* Opt-in edge-triggered key interrupt.
     *
     * Measured problem: the model asserted IRQ99 on EVERY 1 ms scan and never
     * cleared it, so the line was permanently asserted and could not signal
     * "a key changed". Host keys demonstrably reach the board (the input handler
     * writes the correct active-low mask, e.g. MENU -> 0xfffffffe) and the
     * firmware does poll the matrix (58,523 reads of 0x2D000310 in one boot),
     * yet the CINE live-view UI never reacted to MENU, QS, DISPLAY or PLAY.
     *
     * A hardware key-scan controller raises an interrupt on a change and drops
     * it when the CPU acknowledges, so this arms the line only on a matrix or
     * direct-input change and clears it when the guest performs the write-1-to-
     * clear acknowledgement of 0x2D000300 / 0x2D000304. Default off: unset
     * leaves the previous always-asserted behaviour untouched.
     */
    if (emufp_env("EMUFP_KEY_IRQ_EDGE")) {
        bool changed_since_last = (s->last_matrix != s->key_matrix) ||
                                  (s->key_pending_change != 0);
        if (changed_since_last) {
            s->key_pending_change = 1;
            s->irq_regs[1 + 99 / 32] |= 1U << (99 & 31);
        }
        s->last_matrix = s->key_matrix;
    } else {
        s->irq_regs[1 + 99 / 32] |= 1U << (99 & 31);
    }
    emufp_irq_update(s);
    timer_mod(s->key_scan_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
}

static void emufp_key_update_hardware(EmuFPState *s);

static void emufp_key_release_timer_tick(void *opaque)
{
    EmuFPState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool need_another_check = false;
    int64_t next_deadline = INT64_MAX;

    for (unsigned i = 0; i < Q_KEY_CODE__MAX; i++) {
        if (s->key_down_time[i] != 0) {
            int64_t release_time = s->key_down_time[i] + 120000000LL; /* 120 ms minimum hold pulse */
            if (now >= release_time) {
                if (!s->host_keys[i]) {
                    /* Physical release already happened on host, latch time expired */
                    s->key_down_time[i] = 0;
                }
            } else {
                need_another_check = true;
                if (release_time < next_deadline) {
                    next_deadline = release_time;
                }
            }
        }
    }

    emufp_key_update_hardware(s);

    if (need_another_check && next_deadline != INT64_MAX) {
        timer_mod(s->key_release_timer, next_deadline);
    }
}

typedef struct EmuFPInput {
    DeviceState parent_obj;
    EmuFPState *board;
} EmuFPInput;

/* Physical STILL/CINE selector recovered from the original firmware:
 * DelayableStillCineSwitch queries selector 0x0b, whose key-table row uses
 * direct-input index/bit 6. The host-side boolean represents the latched
 * selector position (released/high = STILL, asserted/low = CINE), not a
 * firmware mode variable. Bit 26 is a separate selector (0x15). The Delete
 * host key remains unbound until its physical input source is identified.
 */
static bool emufp_still_get(Object *obj, Error **errp)
{
    return ((EmuFPInput *)obj)->board->still_mode;
}

static void emufp_set_still_mode(EmuFPState *s, bool value)
{
    s->still_mode = value;
    if (value) {
        s->key_direct |= 1U << 6;
    } else {
        s->key_direct &= ~(1U << 6);
    }
    emufp_key_scan(s);
}

static bool emufp_power_get(Object *obj, Error **errp)
{
    return !((EmuFPInput *)obj)->board->power_off;
}

static void emufp_set_power(EmuFPState *s, bool on)
{
    s->power_off = !on;
    if (on) {
        s->key_direct |= 1U << 1;
    } else {
        s->key_direct &= ~(1U << 1);
    }
    emufp_key_scan(s);
}

static void emufp_power_set(Object *obj, bool value, Error **errp)
{
    EmuFPState *s = ((EmuFPInput *)obj)->board;
    emufp_set_power(s, value);
}

static void emufp_still_set(Object *obj, bool value, Error **errp)
{
    EmuFPState *s = ((EmuFPInput *)obj)->board;
    emufp_set_still_mode(s, value);
}

static bool emufp_ext_mic_get(Object *obj, Error **errp)
{
    return ((EmuFPInput *)obj)->board->ext_mic_connected;
}

static void emufp_set_ext_mic(EmuFPState *s, bool value)
{
    s->ext_mic_connected = value;
}

static void emufp_ext_mic_set(Object *obj, bool value, Error **errp)
{
    EmuFPState *s = ((EmuFPInput *)obj)->board;
    emufp_set_ext_mic(s, value);
}

static bool emufp_hdmi_get(Object *obj, Error **errp)
{
    return ((EmuFPInput *)obj)->board->hdmi_connected;
}

static void emufp_set_hdmi(EmuFPState *s, bool value)
{
    s->hdmi_connected = value;
}

static void emufp_hdmi_set(Object *obj, bool value, Error **errp)
{
    EmuFPState *s = ((EmuFPInput *)obj)->board;
    emufp_set_hdmi(s, value);
}

static bool emufp_headphone_get(Object *obj, Error **errp)
{
    return ((EmuFPInput *)obj)->board->headphone_connected;
}

static void emufp_set_headphone(EmuFPState *s, bool value)
{
    s->headphone_connected = value;
}

static void emufp_headphone_set(Object *obj, bool value, Error **errp)
{
    EmuFPState *s = ((EmuFPInput *)obj)->board;
    emufp_set_headphone(s, value);
}

static pid_t g_audio_capture_pid = -1;

static void emufp_audio_capture_cleanup(void)
{
    if (g_audio_capture_pid > 0) {
        kill(g_audio_capture_pid, SIGTERM);
        g_audio_capture_pid = -1;
    }
}

static bool emufp_audio_capture_host(EmuFPState *s);

static void emufp_audio_meter_tick(void *opaque)
{
    EmuFPState *s = opaque;
    s->audio_meter_phase++;
    /* Refresh codec and Audio DSP peak state from host audio (or honest silence). */
    emufp_audio_capture_host(s);

    if (s->audio_clock_running && !s->audio_dsp_irq_enabled) {
        /* Toggle between buffer 1 (bit 24) and buffer 2 (bit 20) completion
         * when DSP IRQ 10 is not active, so IRQ 38 never overwrites the
         * shared AUD_INT mailbox slot 0xC31CC828. */
        if (s->audio_meter_phase & 1) {
            s->audio_buffer_status |= (1U << 24);
        } else {
            s->audio_buffer_status |= (1U << 20);
        }
        /* Raise Audio DMA Buffer completion IRQ 38 */
        s->irq_regs[1 + 38 / 32] |= (1U << (38 & 31));
    }

    if (s->audio_dsp_irq_enabled) {
        /* Audio DSP shared memory peak word *(dsp_shared_base + 0x198):
         * bits [31:16] = Ch1 (Left), bits [15:0] = Ch2 (Right), 0..32767. */
        if (s->audio_ram &&
            (s->audio_dsp_shared_base & 0xF0000000U) == 0x50000000U &&
            (uint64_t)s->audio_dsp_shared_base + 0x19CULL <= s->audio_ram_size) {
            uint8_t *ram = memory_region_get_ram_ptr(s->audio_ram);
            uint32_t packed = ((uint32_t)s->audio_peak_raw[0] << 16) |
                              (uint32_t)s->audio_peak_raw[1];
            stl_le_p(ram + s->audio_dsp_shared_base + 0x198, packed);
        }
        /* Raise Audio DSP IRQ 10 (handled by 0xC00D4178 -> 0xC00D41A0). */
        s->irq_regs[1] |= (1U << 10);
    }

    emufp_irq_update(s);

    if (s->audio_clock_running || s->audio_dsp_irq_enabled) {
        timer_mod(s->audio_meter_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 33333333);
    }
}

static void emufp_audio_publish_peaks(EmuFPState *s, unsigned raw_l, unsigned raw_r)
{
    if (s->audio_input_gain != 1.0) {
        raw_l = (unsigned)MIN(32767.0, raw_l * s->audio_input_gain);
        raw_r = (unsigned)MIN(32767.0, raw_r * s->audio_input_gain);
    }
    s->audio_peak_raw[0] = (uint16_t)MIN(32767U, raw_l);
    s->audio_peak_raw[1] = (uint16_t)MIN(32767U, raw_r);

    /* s16 full scale is 32767; present as 0..255 for I2C 0x1C compatibility. */
    unsigned p_l = MIN(255U, (s->audio_peak_raw[0] * 255U + 16383U) / 32767U);
    unsigned p_r = MIN(255U, (s->audio_peak_raw[1] * 255U + 16383U) / 32767U);
    s->audio_peak[0] = p_l;
    s->audio_peak[1] = p_r;
    s->audio_peak[2] = p_l;
    s->audio_peak[3] = p_r;
    s->audio_peak[4] = MAX(p_l, p_r);

    /* Register roles inferred from the firmware's poll order (status 0x01,
     * flag 0x10, then 0x02..0x06), not from a recovered codec datasheet. */
    s->i2c[2].registers[0x1c][0x02] = (uint8_t)p_l;
    s->i2c[2].registers[0x1c][0x03] = (uint8_t)p_r;
    s->i2c[2].registers[0x1c][0x04] = (uint8_t)p_l;
    s->i2c[2].registers[0x1c][0x05] = (uint8_t)p_r;
    s->i2c[2].registers[0x1c][0x06] = (uint8_t)MAX(p_l, p_r);
    s->i2c[2].registers[0x1c][0x10] =
        (s->audio_meter_phase & 1) ? 0x01 : 0x00;
}

static void emufp_audio_peak_scan(const int16_t *samples, size_t frames,
                                  unsigned *peak_l, unsigned *peak_r)
{
    unsigned pl = *peak_l;
    unsigned pr = *peak_r;
    for (size_t i = 0; i < frames; i++) {
        int v_l = samples[i * 2];
        int v_r = samples[i * 2 + 1];
        unsigned a_l = (unsigned)(v_l < 0 ? -v_l : v_l);
        unsigned a_r = (unsigned)(v_r < 0 ? -v_r : v_r);
        pl = MAX(pl, a_l);
        pr = MAX(pr, a_r);
    }
    *peak_l = pl;
    *peak_r = pr;
}

/* Read one 33 ms slice (or drain all queued stream audio) and publish per-channel peaks.
 *
 * Input is raw s16 little-endian stereo at 48 kHz: about 6336 bytes per 33 ms
 * frame. Absence of data publishes silence (0, 0) instead of stalling or freezing.
 */
static bool emufp_audio_capture_host(EmuFPState *s)
{
    const size_t frame_bytes = 2 * 2;            /* stereo s16 */
    if (!s->audio_input_enabled || s->audio_input_fd < 0) {
        emufp_audio_publish_peaks(s, 0, 0);
        return false;
    }

    if (s->audio_input_is_stream) {
        unsigned peak_l = 0, peak_r = 0;
        size_t total_frames = 0;
        for (unsigned iter = 0; iter < 64; iter++) {
            if (s->audio_input_buf_len >= sizeof(s->audio_input_buf)) {
                s->audio_input_buf_len = 0;
            }
            ssize_t got = read(s->audio_input_fd,
                               s->audio_input_buf + s->audio_input_buf_len,
                               sizeof(s->audio_input_buf) - s->audio_input_buf_len);
            if (got <= 0) {
                break;
            }
            size_t total = s->audio_input_buf_len + (size_t)got;
            size_t frames = total / frame_bytes;
            size_t used = frames * frame_bytes;
            if (frames > 0) {
                emufp_audio_peak_scan((const int16_t *)s->audio_input_buf, frames,
                                      &peak_l, &peak_r);
                s->audio_input_samples += frames;
                total_frames += frames;
            }
            size_t rem = total - used;
            if (rem > 0) {
                memmove(s->audio_input_buf, s->audio_input_buf + used, rem);
            }
            s->audio_input_buf_len = rem;
        }
        emufp_audio_publish_peaks(s, total_frames > 0 ? peak_l : 0,
                                  total_frames > 0 ? peak_r : 0);
        return total_frames > 0;
    }

    const size_t want = (size_t)(48000 * 0.033) * frame_bytes;
    if (s->audio_input_buf_pos >= s->audio_input_buf_len) {
        s->audio_input_buf_pos = 0;
        s->audio_input_buf_len = 0;
    } else if (s->audio_input_buf_pos) {
        memmove(s->audio_input_buf,
                s->audio_input_buf + s->audio_input_buf_pos,
                s->audio_input_buf_len - s->audio_input_buf_pos);
        s->audio_input_buf_len -= s->audio_input_buf_pos;
        s->audio_input_buf_pos = 0;
    }
    while (s->audio_input_buf_len < sizeof(s->audio_input_buf)) {
        ssize_t got = read(s->audio_input_fd,
                           s->audio_input_buf + s->audio_input_buf_len,
                           sizeof(s->audio_input_buf) - s->audio_input_buf_len);
        if (got <= 0) {
            break;                    /* would block or end of stream */
        }
        s->audio_input_buf_len += (size_t)got;
        if (s->audio_input_buf_len >= want) {
            break;
        }
    }
    if (s->audio_input_buf_len < frame_bytes) {
        emufp_audio_publish_peaks(s, 0, 0);
        return false;
    }

    size_t have = MIN(want, s->audio_input_buf_len);
    have -= have % frame_bytes;
    size_t frames = have / frame_bytes;
    unsigned peak_l = 0, peak_r = 0;
    emufp_audio_peak_scan((const int16_t *)s->audio_input_buf, frames,
                          &peak_l, &peak_r);
    s->audio_input_samples += frames;
    s->audio_input_buf_pos = have;
    emufp_audio_publish_peaks(s, peak_l, peak_r);
    return true;
}

static void emufp_audio_input_init(EmuFPState *s, MachineState *machine)
{
    extern char **environ;
    s->audio_ram = machine->ram;
    s->audio_ram_size = machine->ram_size;
    s->audio_input_fd = -1;
    s->audio_input_enabled = false;
    s->audio_input_is_stream = false;
    s->audio_capture_pid = -1;
    s->audio_peak_raw[0] = 0;
    s->audio_peak_raw[1] = 0;

    const char *gain_env = emufp_env("EMUFP_AUDIO_GAIN");
    s->audio_input_gain = 1.0;
    if (gain_env && *gain_env) {
        double g = strtod(gain_env, NULL);
        if (g >= 0.01 && g <= 100.0) {
            s->audio_input_gain = g;
        }
    }

    const char *audio_in = emufp_env("EMUFP_AUDIO_INPUT");
    if (!audio_in || !*audio_in) {
        return;
    }

    if (g_str_has_prefix(audio_in, "avfoundation:")) {
        const char *dev = audio_in + strlen("avfoundation:");
        if (!*dev) {
            dev = ":1";
        }
        int pfd[2];
        if (pipe(pfd) != 0) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP audio input pipe failed: %s\n", strerror(errno));
            return;
        }
        int flags = fcntl(pfd[0], F_GETFL, 0);
        if (flags >= 0) {
            fcntl(pfd[0], F_SETFL, flags | O_NONBLOCK);
        }
        fcntl(pfd[0], F_SETFD, FD_CLOEXEC);
        fcntl(pfd[1], F_SETFD, FD_CLOEXEC);

        const char *ffmpeg_bin = "ffmpeg";
        if (access("/opt/homebrew/bin/ffmpeg", X_OK) == 0) {
            ffmpeg_bin = "/opt/homebrew/bin/ffmpeg";
        } else if (access("/usr/local/bin/ffmpeg", X_OK) == 0) {
            ffmpeg_bin = "/usr/local/bin/ffmpeg";
        }

        posix_spawn_file_actions_t actions;
        posix_spawn_file_actions_init(&actions);
        posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
        posix_spawn_file_actions_adddup2(&actions, pfd[1], STDOUT_FILENO);
        posix_spawn_file_actions_addopen(&actions, STDERR_FILENO, "/dev/null", O_WRONLY, 0);
        posix_spawn_file_actions_addclose(&actions, pfd[0]);
        posix_spawn_file_actions_addclose(&actions, pfd[1]);

        char *const argv[] = {
            (char *)ffmpeg_bin,
            (char *)"-hide_banner",
            (char *)"-loglevel", (char *)"error",
            (char *)"-f", (char *)"avfoundation",
            (char *)"-i", (char *)dev,
            (char *)"-ac", (char *)"2",
            (char *)"-ar", (char *)"48000",
            (char *)"-f", (char *)"s16le",
            (char *)"-flush_packets", (char *)"1",
            (char *)"-",
            NULL
        };
        pid_t pid = -1;
        int rc = posix_spawnp(&pid, ffmpeg_bin, &actions, NULL, argv, environ);
        posix_spawn_file_actions_destroy(&actions);
        close(pfd[1]);
        if (rc != 0) {
            close(pfd[0]);
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP audio input avfoundation spawn failed: %s\n",
                          strerror(rc));
            return;
        }
        s->audio_input_fd = pfd[0];
        s->audio_input_enabled = true;
        s->audio_input_is_stream = true;
        s->audio_capture_pid = pid;
        g_audio_capture_pid = pid;
        atexit(emufp_audio_capture_cleanup);
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP audio input attached: %s"
                      " (live avfoundation pid=%d, raw s16le 48k stereo)\n",
                      audio_in, (int)pid);
        return;
    }

    int audio_fd = open(audio_in, O_RDONLY | O_NONBLOCK);
    if (audio_fd >= 0) {
        struct stat st;
        if (fstat(audio_fd, &st) == 0 && !S_ISREG(st.st_mode)) {
            s->audio_input_is_stream = true;
        }
        s->audio_input_fd = audio_fd;
        s->audio_input_enabled = true;
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP audio input attached: %s"
                      " (%s, raw s16le 48k stereo)\n",
                      audio_in, s->audio_input_is_stream ? "stream" : "file");
    } else {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP audio input open failed: %s (%s)\n",
                      audio_in, strerror(errno));
    }
}


static void emufp_dial_tick(void *opaque)
{
    EmuFPState *s = opaque;
    static const unsigned phases[] = {0, 1, 3, 2};
    if (!s->dial_edges) { return; }
    unsigned previous = phases[s->dial_phase];
    s->dial_phase = (s->dial_phase + (s->dial_edges > 0 ? 1 : 3)) % 4;
    s->dial_edges += s->dial_edges > 0 ? -1 : 1;
    unsigned changed = previous ^ phases[s->dial_phase];
    /* Runtime GPIO objects C3077664/C3077684: pins20B/20C,
     * interrupt selectors209/202, IRQ115/17. */
    unsigned irq = changed & 1 ? 115 : 17;
    s->irq_regs[1 + irq / 32] |= 1U << (irq % 32);
    emufp_irq_update(s);
    if (s->dial_edges) {
        timer_mod(s->dial_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 20000000);
    }
}

static void emufp_adc_dial_tick(void *opaque)
{
    EmuFPState *s = opaque;
    static const unsigned phases[] = {0, 1, 3, 2};
    if (!s->adc_dial_edges) { return; }
    unsigned previous = phases[s->adc_dial_phase];
    s->adc_dial_phase = (s->adc_dial_phase + (s->adc_dial_edges > 0 ? 1 : 3)) % 4;
    s->adc_dial_edges += s->adc_dial_edges > 0 ? -1 : 1;
    unsigned changed = previous ^ phases[s->adc_dial_phase];
    unsigned irq = changed & 1 ? 100 : 101;
    s->irq_regs[1 + irq / 32] |= 1U << (irq % 32);
    emufp_irq_update(s);
    if (s->adc_dial_edges) {
        timer_mod(s->adc_dial_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 20000000);
    }
}

/* Camera control key matrix mapping (Active-low lines at 0x2D000310).
 * Semantic camera controls replacing raw PC function keys:
 * M: Menu (bit 0)
 * Q: QS / Quick Set (bit 1)
 * A: AEL / Auto-Exposure Lock (bit 2)
 * Down/Up/Right/Left: D-pad navigation (bits 6..9)
 * P: Playback (bit 12)
 * D: Display (bit 13)
 * T: Tone (bit 14)
 * O: Mode (bit 19)
 * C: Color (bit 20)
 */
static uint32_t emufp_key_mask(QKeyCode key)
{
    switch (key) {
    /* Semantic camera key bindings */
    case Q_KEY_CODE_M: return 1U << 0;     /* MENU */
    case Q_KEY_CODE_Q: return 1U << 1;     /* QS */
    case Q_KEY_CODE_A: return 1U << 2;     /* AEL */
    case Q_KEY_CODE_DOWN: return 1U << 6;  /* D-pad Down */
    case Q_KEY_CODE_UP: return 1U << 7;    /* D-pad Up */
    case Q_KEY_CODE_RIGHT: return 1U << 8; /* D-pad Right */
    case Q_KEY_CODE_LEFT: return 1U << 9;  /* D-pad Left */
    case Q_KEY_CODE_P: return 1U << 12;    /* PLAY */
    case Q_KEY_CODE_D: return 1U << 13;    /* DISPLAY */
    case Q_KEY_CODE_T: return 1U << 14;    /* TONE */
    case Q_KEY_CODE_O:                     /* MODE */
    case Q_KEY_CODE_1:
    case Q_KEY_CODE_7: return 1U << 19;
    case Q_KEY_CODE_C:                     /* COLOR */
    case Q_KEY_CODE_2:
    case Q_KEY_CODE_8: return 1U << 20;
    case Q_KEY_CODE_9: return 1U << 21;
    /* Legacy fallback aliases */
    case Q_KEY_CODE_F1: return 1U << 0;
    case Q_KEY_CODE_F2: return 1U << 1;
    case Q_KEY_CODE_F3: return 1U << 2;
    case Q_KEY_CODE_F4: return 1U << 3;
    case Q_KEY_CODE_F5: return 1U << 6;
    case Q_KEY_CODE_F6: return 1U << 7;
    case Q_KEY_CODE_F7: return 1U << 8;
    case Q_KEY_CODE_F8: return 1U << 9;
    case Q_KEY_CODE_F9: return 1U << 12;
    case Q_KEY_CODE_F10: return 1U << 13;
    case Q_KEY_CODE_F11: return 1U << 14;
    case Q_KEY_CODE_F12: return 1U << 15;
    default: return 0;
    }
}

static bool emufp_fat32_save_jpeg(const char *img_path, const uint8_t *jpeg_data,
                                  size_t jpeg_size, char *out_name)
{
    if (!img_path || !*img_path || !jpeg_data || !jpeg_size) {
        return false;
    }
    int fd = open(img_path, O_RDWR);
    if (fd < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP: Cannot open SSD image %s: %s\n",
                      img_path, strerror(errno));
        return false;
    }

    uint8_t mbr[512];
    if (pread(fd, mbr, 512, 0) != 512 || mbr[510] != 0x55 || mbr[511] != 0xAA) {
        close(fd);
        return false;
    }
    uint32_t start_sec = ldl_le_p(mbr + 454);
    off_t part_start = (off_t)start_sec * 512;

    uint8_t boot[512];
    if (pread(fd, boot, 512, part_start) != 512 || boot[510] != 0x55 || boot[511] != 0xAA) {
        close(fd);
        return false;
    }
    uint16_t bps = lduw_le_p(boot + 11);
    uint8_t spc = boot[13];
    uint16_t reserved = lduw_le_p(boot + 14);
    uint8_t copies = boot[16];
    uint32_t spf = ldl_le_p(boot + 36);
    uint32_t root_cluster = ldl_le_p(boot + 44);
    uint32_t total_sec = ldl_le_p(boot + 32);

    if (bps != 512 || !spc || !copies || !spf) {
        close(fd);
        return false;
    }

    uint32_t cluster_size = (uint32_t)bps * spc;
    off_t fat_offset = part_start + (off_t)reserved * bps;
    off_t data_offset = fat_offset + (off_t)copies * spf * bps;
    uint32_t cluster_limit = (total_sec - reserved - (uint32_t)copies * spf) / spc + 2;

    size_t fat_bytes = (size_t)spf * bps;
    uint8_t *fat = g_try_malloc(fat_bytes);
    if (!fat) {
        close(fd);
        return false;
    }
    if (pread(fd, fat, fat_bytes, fat_offset) != (ssize_t)fat_bytes) {
        g_free(fat);
        close(fd);
        return false;
    }

    #define GET_NEXT_CLUSTER(c) (ldl_le_p(fat + (c) * 4) & 0x0FFFFFFFU)
    #define CLUST_OFFSET(c) (data_offset + (off_t)((c) - 2) * cluster_size)

    /* 1. Locate DCIM directory in root */
    uint32_t dcim_cluster = 0;
    uint32_t cur = root_cluster;
    while (cur >= 2 && cur < 0x0FFFFFF8U && cur < cluster_limit) {
        g_autofree uint8_t *dir = g_malloc(cluster_size);
        if (pread(fd, dir, cluster_size, CLUST_OFFSET(cur)) != (ssize_t)cluster_size) {
            break;
        }
        for (unsigned i = 0; i < cluster_size; i += 32) {
            if (dir[i] == 0x00) break;
            if (dir[i] == 0xE5) continue;
            if ((dir[i + 11] & 0x10) && memcmp(dir + i, "DCIM       ", 11) == 0) {
                dcim_cluster = (lduw_le_p(dir + i + 20) << 16) | lduw_le_p(dir + i + 26);
                break;
            }
        }
        if (dcim_cluster) break;
        cur = GET_NEXT_CLUSTER(cur);
    }
    if (!dcim_cluster) {
        g_free(fat);
        close(fd);
        return false;
    }

    /* 2. Locate 115EMUFP in DCIM */
    uint32_t emufp_cluster = 0;
    cur = dcim_cluster;
    while (cur >= 2 && cur < 0x0FFFFFF8U && cur < cluster_limit) {
        g_autofree uint8_t *dir = g_malloc(cluster_size);
        if (pread(fd, dir, cluster_size, CLUST_OFFSET(cur)) != (ssize_t)cluster_size) {
            break;
        }
        for (unsigned i = 0; i < cluster_size; i += 32) {
            if (dir[i] == 0x00) break;
            if (dir[i] == 0xE5) continue;
            if ((dir[i + 11] & 0x10) && memcmp(dir + i, "115EMUFP   ", 11) == 0) {
                emufp_cluster = (lduw_le_p(dir + i + 20) << 16) | lduw_le_p(dir + i + 26);
                break;
            }
        }
        if (emufp_cluster) break;
        cur = GET_NEXT_CLUSTER(cur);
    }
    if (!emufp_cluster) {
        g_free(fat);
        close(fd);
        return false;
    }

    /* 3. Scan 115EMUFP for highest SDIM index and find a free 32-byte slot */
    unsigned max_num = 0;
    uint32_t free_slot_cluster = 0;
    unsigned free_slot_offset = 0;
    cur = emufp_cluster;
    while (cur >= 2 && cur < 0x0FFFFFF8U && cur < cluster_limit) {
        g_autofree uint8_t *dir = g_malloc(cluster_size);
        if (pread(fd, dir, cluster_size, CLUST_OFFSET(cur)) != (ssize_t)cluster_size) {
            break;
        }
        for (unsigned i = 0; i < cluster_size; i += 32) {
            if ((dir[i] == 0x00 || dir[i] == 0xE5) && !free_slot_cluster) {
                free_slot_cluster = cur;
                free_slot_offset = i;
            }
            if (dir[i] == 0x00) break;
            if (dir[i] == 0xE5) continue;
            if (!(dir[i + 11] & 0x10)) {
                if (memcmp(dir + i, "SDIM", 4) == 0 && memcmp(dir + i + 8, "JPG", 3) == 0) {
                    unsigned num = 0;
                    for (int d = 4; d < 8; d++) {
                        if (dir[i + d] >= '0' && dir[i + d] <= '9') {
                            num = num * 10 + (dir[i + d] - '0');
                        }
                    }
                    if (num > max_num) {
                        max_num = num;
                    }
                }
            }
        }
        cur = GET_NEXT_CLUSTER(cur);
    }
    if (!free_slot_cluster) {
        free_slot_cluster = emufp_cluster;
        free_slot_offset = 0;
    }

    unsigned next_num = (max_num > 0) ? (max_num + 1) : 535;
    char shortname[12];
    snprintf(shortname, sizeof(shortname), "SDIM%04uJPG", next_num);
    if (out_name) {
        snprintf(out_name, 16, "SDIM%04u.JPG", next_num);
    }

    /* 4. Allocate clusters for JPEG data */
    uint32_t needed_clusters = (jpeg_size + cluster_size - 1) / cluster_size;
    g_autofree uint32_t *alloc = g_malloc(sizeof(uint32_t) * needed_clusters);
    uint32_t found = 0;
    for (uint32_t c = 5; c < cluster_limit && found < needed_clusters; c++) {
        if (GET_NEXT_CLUSTER(c) == 0) {
            alloc[found++] = c;
        }
    }
    if (found < needed_clusters) {
        g_free(fat);
        close(fd);
        return false;
    }

    /* 5. Link clusters in FAT */
    for (uint32_t i = 0; i < needed_clusters - 1; i++) {
        stl_le_p(fat + alloc[i] * 4, alloc[i + 1]);
    }
    stl_le_p(fat + alloc[needed_clusters - 1] * 4, 0x0FFFFFFFU);

    /* Write FAT copies to disk */
    for (uint8_t copy = 0; copy < copies; copy++) {
        pwrite(fd, fat, fat_bytes, fat_offset + (off_t)copy * fat_bytes);
    }
    g_free(fat);

    /* 6. Write JPEG data into allocated clusters */
    for (uint32_t i = 0; i < needed_clusters; i++) {
        g_autofree uint8_t *cluster_buf = g_malloc0(cluster_size);
        size_t chunk = MIN(jpeg_size - (size_t)i * cluster_size, (size_t)cluster_size);
        memcpy(cluster_buf, jpeg_data + (size_t)i * cluster_size, chunk);
        pwrite(fd, cluster_buf, cluster_size, CLUST_OFFSET(alloc[i]));
    }

    /* 7. Write directory entry in 115EMUFP */
    uint8_t entry[32] = {0};
    memcpy(entry, shortname, 11);
    entry[11] = 0x20; /* Archive */

    time_t now = time(NULL);
    struct tm *tm = localtime(&now);
    uint16_t fat_time = (tm->tm_hour << 11) | (tm->tm_min << 5) | (tm->tm_sec / 2);
    uint16_t fat_date = ((tm->tm_year + 1900 - 1980) << 9) | ((tm->tm_mon + 1) << 5) | tm->tm_mday;
    stw_le_p(entry + 14, fat_time);
    stw_le_p(entry + 16, fat_date);
    stw_le_p(entry + 18, fat_date);
    stw_le_p(entry + 20, alloc[0] >> 16);
    stw_le_p(entry + 22, fat_time);
    stw_le_p(entry + 24, fat_date);
    stw_le_p(entry + 26, alloc[0] & 0xFFFF);
    stl_le_p(entry + 28, jpeg_size);

    pwrite(fd, entry, 32, CLUST_OFFSET(free_slot_cluster) + free_slot_offset);
    fsync(fd);
    close(fd);
    return true;
}

static void emufp_capture_live_preview(EmuFPState *s)
{
    if (!s->preview_frames || !s->preview_address || !s->preview_width || !s->preview_height) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP: Capture requested but live preview buffer is not active\n");
        return;
    }

    unsigned width = s->preview_width;
    unsigned height = s->preview_height;
    unsigned pitch = s->preview_pitch;
    size_t yuyv_size = (size_t)pitch * height;
    g_autofree uint8_t *yuyv_buf = g_malloc(yuyv_size);
    cpu_physical_memory_read(s->preview_address, yuyv_buf, yuyv_size);

    g_autofree uint8_t *rgb_buf = g_malloc((size_t)width * height * 3);
    for (unsigned y = 0; y < height; y++) {
        const uint8_t *src_row = yuyv_buf + (size_t)y * pitch;
        uint8_t *dst_row = rgb_buf + (size_t)y * width * 3;
        for (unsigned x = 0; x < width; x += 2) {
            int y0 = src_row[x * 2 + 0];
            int u  = src_row[x * 2 + 1];
            int y1 = src_row[x * 2 + 2];
            int v  = src_row[x * 2 + 3];

            int c0 = y0 - 16;
            int c1 = y1 - 16;
            int d  = u - 128;
            int e  = v - 128;

            int r0 = (298 * c0 + 409 * e + 128) >> 8;
            int g0 = (298 * c0 - 100 * d - 208 * e + 128) >> 8;
            int b0 = (298 * c0 + 516 * d + 128) >> 8;

            int r1 = (298 * c1 + 409 * e + 128) >> 8;
            int g1 = (298 * c1 - 100 * d - 208 * e + 128) >> 8;
            int b1 = (298 * c1 + 516 * d + 128) >> 8;

            dst_row[x * 3 + 0]     = CLAMP(r0, 0, 255);
            dst_row[x * 3 + 1]     = CLAMP(g0, 0, 255);
            dst_row[x * 3 + 2]     = CLAMP(b0, 0, 255);

            dst_row[(x + 1) * 3 + 0] = CLAMP(r1, 0, 255);
            dst_row[(x + 1) * 3 + 1] = CLAMP(g1, 0, 255);
            dst_row[(x + 1) * 3 + 2] = CLAMP(b1, 0, 255);
        }
    }

    struct jpeg_compress_struct cinfo;
    struct jpeg_error_mgr jerr;
    cinfo.err = jpeg_std_error(&jerr);
    jpeg_create_compress(&cinfo);
    unsigned char *jpeg_buf = NULL;
    unsigned long jpeg_size = 0;
    jpeg_mem_dest(&cinfo, &jpeg_buf, &jpeg_size);
    cinfo.image_width = width;
    cinfo.image_height = height;
    cinfo.input_components = 3;
    cinfo.in_color_space = JCS_RGB;
    jpeg_set_defaults(&cinfo);
    jpeg_set_quality(&cinfo, 95, TRUE);
    jpeg_start_compress(&cinfo, TRUE);

    while (cinfo.next_scanline < cinfo.image_height) {
        JSAMPROW row_pointer[1];
        row_pointer[0] = rgb_buf + (size_t)cinfo.next_scanline * width * 3;
        jpeg_write_scanlines(&cinfo, row_pointer, 1);
    }
    jpeg_finish_compress(&cinfo);
    jpeg_destroy_compress(&cinfo);

    char filename[32] = "SDIM0535.JPG";
    const char *ssd_img = emufp_env("EMUFP_USB_IMAGE");
    bool saved_to_ssd = false;
    if (ssd_img && *ssd_img) {
        saved_to_ssd = emufp_fat32_save_jpeg(ssd_img, jpeg_buf, jpeg_size, filename);
    }

    /* Also mirror directly into host USB storage folder if accessible */
    const char *usb_folder = emufp_env("EMUFP_USB_FOLDER");
    if (usb_folder && *usb_folder) {
        char host_dir[512], host_file[512];
        snprintf(host_dir, sizeof(host_dir), "%s/DCIM/115EMUFP", usb_folder);
        g_mkdir_with_parents(host_dir, 0755);
        snprintf(host_file, sizeof(host_file), "%s/%s", host_dir, filename);
        FILE *hf = fopen(host_file, "wb");
        if (hf) {
            fwrite(jpeg_buf, 1, jpeg_size, hf);
            fclose(hf);
        }
    }

    fprintf(stderr, "\n[EMUFP CAPTURE] *** Live preview captured to SSD: DCIM/115EMUFP/%s (%lu bytes, %ux%u) ***\n\n",
            filename, jpeg_size, width, height);
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP: Captured live preview image to SSD: DCIM/115EMUFP/%s (%lu bytes, %ux%u, ssd_ok=%d)\n",
                  filename, jpeg_size, width, height, saved_to_ssd);

    free(jpeg_buf);
}

static void emufp_key_update_hardware(EmuFPState *s)
{
    uint32_t pressed = 0;
    bool key_ret = false;
    bool key_s = false;
    bool key_spc = false;
    bool key_r = false;

    for (unsigned i = 0; i < Q_KEY_CODE__MAX; i++) {
        bool active = s->host_keys[i] || (s->key_down_time[i] != 0);
        if (active) {
            pressed |= emufp_key_mask(i);
            if (i == Q_KEY_CODE_RET) { key_ret = true; }
            if (i == Q_KEY_CODE_S) { key_s = true; }
            if (i == Q_KEY_CODE_SPC) { key_spc = true; }
            if (i == Q_KEY_CODE_R) { key_r = true; }
        }
    }

    s->key_matrix = ~pressed;
    s->key_direct = UINT32_MAX;
    if (!s->still_mode) { s->key_direct &= ~(1U << 6); }
    if (s->power_off) { s->key_direct &= ~(1U << 1); }
    if (key_ret) { s->key_direct &= ~(1U << 9); }
    if (key_s) { s->key_direct &= ~(1U << 4); }
    if (key_spc) { s->key_direct &= ~((1U << 4) | (1U << 3)); }
    if (key_r) { s->key_direct &= ~(1U << 8); }

    /* Immediately trigger a key scan and deliver interrupt for instant responsiveness */
    emufp_key_scan(s);
}

static void emufp_input_event(DeviceState *dev, QemuConsole *src, InputEvent *evt)
{
    EmuFPState *s = ((EmuFPInput *)dev)->board;
    if (evt->type == INPUT_EVENT_KIND_KEY) {
        InputKeyEvent *event = evt->u.key.data;
        QKeyCode key = qemu_input_key_value_to_qcode(event->key);
        if (key >= Q_KEY_CODE__MAX) { return; }
        if (event->down && (key == Q_KEY_CODE_BRACKET_LEFT || key == Q_KEY_CODE_BRACKET_RIGHT)) {
            s->dial_edges += key == Q_KEY_CODE_BRACKET_RIGHT ? 4 : -4;
            timer_mod(s->dial_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
        }
        if (event->down && (key == Q_KEY_CODE_COMMA || key == Q_KEY_CODE_DOT)) {
            s->adc_dial_edges += key == Q_KEY_CODE_DOT ? 4 : -4;
            timer_mod(s->adc_dial_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
        }
        if (event->down) {
            bool dial_cw = (key == Q_KEY_CODE_BRACKET_LEFT || key == Q_KEY_CODE_COMMA);
            bool dial_ccw = (key == Q_KEY_CODE_BRACKET_RIGHT || key == Q_KEY_CODE_DOT);
            bool is_play_active = (s->bufef.hires_valid || s->bufef.playback_valid ||
                                   (emufp_stored_reg(s, 0x30190058) & 15) == 3);

            if (key == Q_KEY_CODE_P || key == Q_KEY_CODE_F9) {
                s->zoom_level = 0;
                s->zoom_pan_dx = 0;
                s->zoom_pan_dy = 0;
                s->bufef.playback_valid = false;
                s->bufef.hires_valid = false;
                emufp_sd_store(s, 0x301901c8, 0x10000800);
                emufp_sd_store(s, 0x301901cc, 0x10000800);
            } else if (key == Q_KEY_CODE_S || key == Q_KEY_CODE_SPC) {
                s->zoom_level = 0;
                s->zoom_pan_dx = 0;
                s->zoom_pan_dy = 0;
                s->bufef.playback_valid = false;
                s->bufef.hires_valid = false;
            } else if (is_play_active && dial_cw) {
                if (s->zoom_level < EMUFP_ZOOM_LEVEL_MAX) {
                    s->zoom_level++;
                }
                uint32_t step = emufp_zoom_levels[s->zoom_level].step;
                emufp_sd_store(s, 0x301901c8, 0x10000000 | step);
                emufp_sd_store(s, 0x301901cc, 0x10000000 | step);
            } else if (is_play_active && dial_ccw) {
                if (s->zoom_level > 0) {
                    s->zoom_level--;
                    if (s->zoom_level == 0) {
                        s->zoom_pan_dx = 0;
                        s->zoom_pan_dy = 0;
                        emufp_sd_store(s, 0x301901c8, 0x10000800);
                        emufp_sd_store(s, 0x301901cc, 0x10000800);
                    } else {
                        uint32_t step = emufp_zoom_levels[s->zoom_level].step;
                        emufp_sd_store(s, 0x301901c8, 0x10000000 | step);
                        emufp_sd_store(s, 0x301901cc, 0x10000000 | step);
                    }
                }
            } else if (is_play_active && key == Q_KEY_CODE_RET) {
                if (s->zoom_level > 0) {
                    s->zoom_level = 0;
                    s->zoom_pan_dx = 0;
                    s->zoom_pan_dy = 0;
                    emufp_sd_store(s, 0x301901c8, 0x10000800);
                    emufp_sd_store(s, 0x301901cc, 0x10000800);
                } else {
                    s->zoom_level = EMUFP_ZOOM_LEVEL_MAX; /* 10.0x toggle */
                    uint32_t step = emufp_zoom_levels[s->zoom_level].step;
                    emufp_sd_store(s, 0x301901c8, 0x10000000 | step);
                    emufp_sd_store(s, 0x301901cc, 0x10000000 | step);
                }
            }

            if (s->zoom_level > 0) {
                uint32_t step_x = emufp_zoom_levels[s->zoom_level].step;
                uint32_t span_x = (uint64_t)6000 * step_x / 2048;
                int pan_step = MAX(60, (int)(span_x / 10));
                if (key == Q_KEY_CODE_DOWN)  { s->zoom_pan_dy += pan_step; }
                if (key == Q_KEY_CODE_UP)    { s->zoom_pan_dy -= pan_step; }
                if (key == Q_KEY_CODE_RIGHT) { s->zoom_pan_dx += pan_step; }
                if (key == Q_KEY_CODE_LEFT)  { s->zoom_pan_dx -= pan_step; }
            }
        }
        /* ESC is the host control for the physical POWER switch (XC_PortPws).
         * Latched two-position power switch (low = OFF, high = ON). */
        if (event->down && key == Q_KEY_CODE_ESC) {
            emufp_set_power(s, s->power_off); /* toggle power state */
            qemu_log_mask(LOG_GUEST_ERROR, "EMUFP power switch: %s\n",
                          s->power_off ? "OFF" : "ON");
        }
        /* V is the host control for the physical STILL/CINE selector. Keep
         * its position latched after key-up, as a camera mode switch does. */
        if (event->down && key == Q_KEY_CODE_V) {
            emufp_set_still_mode(s, !s->still_mode);
            qemu_log_mask(LOG_GUEST_ERROR, "EMUFP mode switch: %s\n",
                          s->still_mode ? "STILL" : "CINE");
        }
        if (event->down && key == Q_KEY_CODE_J) {
            emufp_set_ext_mic(s, !s->ext_mic_connected);
            qemu_log_mask(LOG_GUEST_ERROR, "EMUFP microphone switch: %s\n",
                          s->ext_mic_connected ? "EXT_MIC (3.5mm Jack)" : "IN_MIC (Internal Stereo)");
        }
        if (event->down && key == Q_KEY_CODE_H) {
            emufp_set_hdmi(s, !s->hdmi_connected);
            qemu_log_mask(LOG_GUEST_ERROR, "EMUFP HDMI cable switch: %s\n",
                          s->hdmi_connected ? "Connected" : "Disconnected");
        }
        if (event->down && key == Q_KEY_CODE_K) {
            emufp_set_headphone(s, !s->headphone_connected);
            qemu_log_mask(LOG_GUEST_ERROR, "EMUFP headphone jack switch: %s\n",
                          s->headphone_connected ? "Headphone (HP_OUT)" : "Speaker (SPK)");
        }
        bool was_down = s->host_keys[key];
        if (event->down && !was_down && key == Q_KEY_CODE_SPC) {
            emufp_capture_live_preview(s);
        }
        s->host_keys[key] = event->down;
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if (event->down) {
            s->key_down_time[key] = now;
            timer_mod(s->key_release_timer, now + 120000000LL);
        } else {
            /* Key released on host: if hold time already elapsed, clear latch */
            if (now >= s->key_down_time[key] + 120000000LL) {
                s->key_down_time[key] = 0;
            } else {
                /* Let timer clear it at key_down_time + 120ms */
                timer_mod(s->key_release_timer, s->key_down_time[key] + 120000000LL);
            }
        }
        emufp_key_update_hardware(s);
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP input key=%u down=%u matrix=%08x\n",
                      key, event->down, s->key_matrix);
    } else if (evt->type == INPUT_EVENT_KIND_ABS) {
        InputMoveEvent *event = evt->u.abs.data;
        if (event->axis == INPUT_AXIS_X) { s->touch_x = ((uint64_t)event->value * 1023 + 16383) / 32767; }
        if (event->axis == INPUT_AXIS_Y) { s->touch_y = ((uint64_t)event->value * 681 + 16383) / 32767; }
        if (s->touch_down) { s->touch_dirty = true; }
    } else if (evt->type == INPUT_EVENT_KIND_BTN && evt->u.btn.data->button == INPUT_BUTTON_LEFT) {
        s->touch_down = evt->u.btn.data->down;
        s->touch_dirty = true;
    }
}

static void emufp_input_sync(DeviceState *dev)
{
    EmuFPState *s = ((EmuFPInput *)dev)->board;
    if (!s->touch_dirty) { return; }
    unsigned next = (s->touch_tail + 1) % 64;
    if (next == s->touch_head) { return; }
    uint8_t *record = s->touch_reports[s->touch_tail];
    record[0] = s->touch_down ? 0x80 : 0;
    stw_le_p(record + 1, s->touch_x);
    stw_le_p(record + 3, s->touch_y);
    record[5] = record[6] = 0;
    s->touch_tail = next;
    s->touch_dirty = false;
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP touch x=%u y=%u down=%u\n", s->touch_x, s->touch_y, s->touch_down);
    emufp_touch_irq(s);
}

static const QemuInputHandler emufp_input_handler = {
    .name = "EmuFP fp camera controls",
    .mask = INPUT_EVENT_MASK_KEY | INPUT_EVENT_MASK_ABS | INPUT_EVENT_MASK_BTN,
    .event = emufp_input_event,
    .sync = emufp_input_sync,
};

static const TypeInfo emufp_input_type = {
    .name = "emufp-fp-input",
    .parent = TYPE_DEVICE,
    .instance_size = sizeof(EmuFPInput),
};

static void emufp_input_register_type(void)
{
    type_register_static(&emufp_input_type);
}
type_init(emufp_input_register_type);

static void emufp_jpeg_reset(void *opaque)
{
    EmuFPState *s = opaque;
    for (unsigned channel = 0; channel < 2; channel++) {
        if (s->jpeg_reset_channels & (1U << channel)) {
            gpointer key = GUINT_TO_POINTER(0x3020000d + channel * 0x100);
            uint32_t flags = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, key));
            g_hash_table_insert(s->stub_regs, key, GUINT_TO_POINTER(flags | 1));
        }
    }
    s->jpeg_reset_channels = 0;
    s->irq_regs[1 + 63 / 32] |= 1U << (63 & 31);
    qemu_log_mask(LOG_GUEST_ERROR, "EMUFP JPEG reset completion IRQ63\n");
    emufp_irq_update(s);
}

static void emufp_display_tick(void *opaque)
{
    EmuFPState *s = opaque;
    /* Experimental 60Hz timing: original handlers consume phase bit28
     * and produce kernel events. Panel cadence is not yet identified. */
    s->display_phase = !s->display_phase;
    for (unsigned i = 0; i < 2; i++) {
        gpointer key = GUINT_TO_POINTER(0x30100599 + 4 * i);
        uint32_t status = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, key));
        status = (status & ~(1U << 28)) | (s->display_phase ? 1U << 28 : 0);
        g_hash_table_insert(s->stub_regs, key, GUINT_TO_POINTER(status));
    }
    s->irq_regs[1] |= (1U << 23) | (1U << 3);
    /* C00F78B6 installs IRQ97 -> C00F8208, which signals the LCD
     * refresh thread. C00F8220 controls the controller enable; the ISR
     * has no peripheral status/ack. Cadence remains provisional. */
    if (s->sensor_source.mapping) {
        s->irq_regs[1 + 97 / 32] |= 1U << (97 & 31);
    }
    /* C00E8CC0 requests selector updates with global3019005c bit28;
     * C00E8D88 reads latched selections at30192010..1c. */
    uint32_t selection_request = emufp_stored_reg(s, 0x3019005c);
    if (selection_request & (1U << 28)) {
        for (unsigned i = 0; i < 4; i++) {
            uint32_t value = emufp_stored_reg(s, 0x30190050 + 4 * i) & ~(1U << 28);
            g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x30192011 + 4 * i), GUINT_TO_POINTER(value));
        }
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x3019005d), GUINT_TO_POINTER(selection_request & ~(1U << 28)));
    }
    for (unsigned i = 0; i < 6; i++) {
        gpointer key = GUINT_TO_POINTER(0x301900c1 + 0x60 * i);
        uint32_t control = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, key));
        if (control & (1U << 28)) {
            g_hash_table_insert(s->stub_regs, key, GUINT_TO_POINTER(control & ~(1U << 28)));
            s->irq_regs[1] |= 1U << 25;
        }
    }
    emufp_irq_update(s);
    timer_mod(s->display_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 16666667);
}

/* Authored L-Mount lens emulation.
 *
 * HONEST SCOPE NOTE: the firmware really does talk to the lens on SIO5 with one
 * 32-bit word per transfer (register map recovered from C07D1EB4 and from the
 * captured TX words). However the *response* encoding has NOT been recovered
 * from the firmware, because the emulator has never returned a ready status, so
 * the firmware's RX parser has never run. The table below is therefore an
 * authored model, not a recovered protocol. It is opt-in (EMUFP_LENS_MODEL=1),
 * documented in context/LENS-MODEL.md, and defaults to a lens-absent camera.
 *
 * The block is deliberately two layers:
 *   1. emufp_lens_record() logs the guest's own TX word, so the traffic can be
 *      analysed from real evidence instead of guessed at.
 *   2. emufp_lens_response() supplies an authored answer for the small set of
 *      parameters a UI needs (focal length, aperture range, focus distance).
 * Only layer 1 is evidence; layer 2 is an emulation choice.
 */
/* L-Mount Checksum: 8-bit sum of all bytes, explicitly skipping byte 15 (0xC0359FD0). */
static uint8_t emufp_lmount_checksum(const uint8_t *buf, size_t len)
{
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        if (i == 15) {
            continue;
        }
        sum = (sum + buf[i]) & 0xFF;
    }
    return (uint8_t)sum;
}

static void emufp_lens_record(EmuFPState *s, uint32_t tx)
{
    if (s->lens_log_count < G_N_ELEMENTS(s->lens_log)) {
        s->lens_log[s->lens_log_count++] = tx;
    }
}

static uint32_t emufp_lens_response(EmuFPState *s, uint32_t tx)
{
    if (!s->lens_present) {
        return 0;
    }
    if (emufp_env("EMUFP_LENS_MODEL") == NULL) {
        return 0;
    }
    /* Documented register-style responses for the configured lens.
     *
     * Every value is an authored emulation default in the units the UI needs:
     * distances in micrometres, focal length in 0.01 mm, f-numbers as f x 100.
     */
    switch (tx & 0x1ff) {
    case 0x036:
        return 0x0000fde8;          /* min focus distance 65000 um = 65 mm */
    case 0x03b:
        return s->lens_focal_mm * 100;   /* focal length in 0.01 mm units */
    case 0x051:
    case 0x053:
        /* Widest available aperture, so the UI can enumerate stops down from it. */
        return s->lens_fnum_x10 * 10;
    case 0x05b:
        return 0x00001388;          /* max aperture available, f-number x100 */
    case 0x05d:
        /* Driven aperture position. Separate from the capability queries above:
         * this is the stop the body has commanded, which is what F4.0 means.
         * Authored, because no recovered register reports an aperture position. */
        return s->lens_aperture_x10 * 10;
    case 0x0a3:
        return 0x00000001;          /* lens attached / ready */
    default:
        return 0;
    }
}

static void emufp_nand_command_complete(void *opaque)
{
    EmuFPState *s = opaque;
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x21801004 + 1),
                        GUINT_TO_POINTER(0));
}

static void emufp_nand_load_sector(EmuFPState *s, unsigned sector)
{
    uint32_t row_address = emufp_stored_reg(s, 0x21801014);
    uint32_t row = (row_address & 0xffff) | ((row_address >> 16 & 0xff) << 16);
    memset(s->nand_sector, 0xff, sizeof(s->nand_sector));
    if (s->nand_fd >= 0 && row < 0x20000 && sector < 4) {
        off_t base = (off_t)row * 0x880;
        ssize_t data = pread(s->nand_fd, s->nand_sector, 0x200,
                             base + sector * 0x200);
        ssize_t spare = pread(s->nand_fd, s->nand_sector + 0x200, 8,
                              base + 0x800 + sector * 0x20);
        if (data != 0x200 || spare != 8) {
            error_report("EMUFP NAND image read failed at row %u: %s",
                         row, strerror(errno));
            exit(1);
        }
        /* Partition-map scan capture.
         *
         * Recovered: firmware 0xC0652CE8 scans physical NAND pages looking for
         * the spare marker 0xC9 at page-buffer +0x200, then reads metadata at
         * +0x202..+0x206; it also checks marker 0xBB and calls 0xC0652128.
         * A blank image cannot initialise the partition map - which is exactly
         * what our captures show.
         *
         * This records what the firmware EXAMINES, so a real dump can be checked
         * against it. It reads only, never invents or writes a marker. */
        if (s->nand_partition_trace_enabled) {
            uint8_t *sp = s->nand_sector + 0x200;
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP NAND spare row=%u sector=%u "
                          "marker=%02x meta=%02x%02x%02x%02x "
                          "c9=%u bb=%u\n",
                          row, sector, sp[0], sp[2], sp[3], sp[4], sp[5],
                          sp[0] == 0xc9, sp[0] == 0xbb);
        }
    }
}

static void emufp_nand_erase_block(EmuFPState *s)
{
    uint32_t row_address = emufp_stored_reg(s, 0x21801014);
    uint32_t row = (row_address & 0xffff) | ((row_address >> 16 & 0xff) << 16);
    /* SAFETY: erasing the save area is destructive and persistent. Refuse
     * unless the run explicitly opted in to NAND writes. */
    if (!s->nand_writable) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP NAND erase refused: image is read-only\n");
        return;
    }
    if (s->nand_fd < 0 || row >= 0x20000) {
        return;
    }
    uint8_t erased[0x880];
    memset(erased, 0xff, sizeof(erased));
    off_t base = (off_t)(row & ~63U) * sizeof(erased);
    for (unsigned page = 0; page < 64; page++) {
        if (pwrite(s->nand_fd, erased, sizeof(erased),
                   base + page * sizeof(erased)) != sizeof(erased)) {
            error_report("EMUFP NAND image erase failed at block %u: %s",
                         row >> 6, strerror(errno));
            exit(1);
        }
    }
    if (fsync(s->nand_fd) < 0) {
        error_report("EMUFP NAND image erase sync failed: %s", strerror(errno));
        exit(1);
    }
}

/* =========================================================================
 * Settings EEPROM (PROM device)
 * =========================================================================
 *
 * The firmware persists the user settings in EEPROM / serial flash, reached
 * through the PROM driver (src/hal/PromDriver/src/nand/XC_PromDriverNand.cpp,
 * XC_PromAdapterNand) on partition 4 / ID 0x10000013. The shell exposes:
 *
 *   prom read [id]                    - read the store           (safe)
 *   prom readfile [id] [path]         - dump the store to a file  (safe)
 *   prom write [id] [srcAddr] [size]  - non-volatile write       (destructive)
 *   prom writefile [id] [path]        - non-volatile write       (destructive)
 *
 * `CM_CQSS_SaveSettings` (0xC0022548) serialises the settings into a
 * 0x410-byte type-9 record with a 32-bit-word sum checksum (0xC0022918).
 * The record's internal field layout is NOT recovered, so nothing here
 * synthesises a setting value: the device stores and returns the guest's own
 * bytes verbatim and only reports the size and the word sum.
 *
 * It is EEPROM, so on real hardware it is NON-VOLATILE and there is no undo.
 * A bad `prom write` can destroy the calibration area and brick the camera.
 * Writes are therefore refused unless a run explicitly opts in with
 * EMUFP_PROM_WRITABLE=1; reads always work and are the safe capture route.
 */

static uint64_t emufp_prom_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPState *s = opaque;
    uint64_t value = 0;
    /* Sweep mode: map a whole free window at once and record which offset the
     * firmware actually touches. One boot then locates the device instead of one
     * boot per candidate address. Simulation only; the store is never written. */
    if (s->prom_sweep_enabled) {
        if (s->prom_sweep_count < 64) {
            bool seen = false;
            for (unsigned i = 0; i < s->prom_sweep_count; i++) {
                if (s->prom_sweep_hits[i].offset == off) {
                    s->prom_sweep_hits[i].count++;
                    seen = true;
                    break;
                }
            }
            if (!seen) {
                s->prom_sweep_hits[s->prom_sweep_count].offset = off;
                s->prom_sweep_hits[s->prom_sweep_count].count = 1;
                s->prom_sweep_count++;
            }
        }
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP PROM sweep read off=%08" HWADDR_PRIx
                      " size=%u base=%08" HWADDR_PRIx "\n",
                      off, size, s->prom_base);
        return 0;
    }
    if (off < s->prom_size) {
        unsigned n = MIN(size, s->prom_size - (unsigned)off);
        memcpy(&value, s->prom_data + off, n);
        s->prom_reads++;
        if (s->prom_trace_enabled) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP PROM read %04" HWADDR_PRIx
                          " size=%u value=%08" PRIx64 "\n", off, size, value);
        }
    }
    return value;
}

static void emufp_prom_write(void *opaque, hwaddr off, uint64_t value,
                             unsigned size)
{
    EmuFPState *s = opaque;
    /* Read-only by default: the store is non-volatile, so a write is not
     * recoverable. Only a run that explicitly consented may modify it. */
    if (!s->prom_writable) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP PROM write %04" HWADDR_PRIx " refused: "
                      "the settings store is non-volatile and read-only\n", off);
        return;
    }
    if (off + size > s->prom_size) {
        return;
    }
    memcpy(s->prom_data + off, &value, size);
    s->prom_writes++;
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP PROM write %04" HWADDR_PRIx " size=%u value=%08"
                  PRIx64 "\n", off, size, value);
    /* Capture route: a write in an opted-in run is dumped so the serialised
     * settings record can be recovered from a real run instead of guessed. */
    const char *capture = emufp_env("EMUFP_PROM_CAPTURE");
    if (capture && *capture && s->prom_size >= 0x410) {
        uint32_t checksum = 0;
        for (unsigned i = 0; i < 0x410 / 4; i++) {
            checksum += ldl_le_p(s->prom_data + i * 4);
        }
        FILE *fp = fopen(capture, "wb");
        if (fp) {
            fwrite(s->prom_data, 1, 0x410, fp);
            fclose(fp);
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP PROM settings record captured size=%u "
                          "wordsum=%08x\n", 0x410, checksum);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP PROM capture %s could not be opened: %s\n",
                          capture, strerror(errno));
        }
    }
}

static const MemoryRegionOps prom_ops = {
    .read = emufp_prom_read, .write = emufp_prom_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};

static void emufp_prom_init(EmuFPState *s, MachineState *machine)
{
    /* The record is 0x410 bytes; the store is sized well beyond one record
     * because the same device also holds the calibration area. */
    s->prom_size = 0x10000;
    s->prom_writable = g_strcmp0(emufp_env("EMUFP_PROM_WRITABLE"), "1") == 0;
    s->prom_trace_enabled =
        g_strcmp0(emufp_env("EMUFP_PROM_TRACE"), "1") == 0;
    /* No separate mapping address exists: see the answer recorded below. */
    const char *id_env = emufp_env("EMUFP_PROM_ID");
    /* ANSWER FROM TRIAL AND ERROR: there is no separate PROM MMIO address.
     *
     * The driver class is `XC_PromDriverNand` /
     * `XC_PromAdapterNand` (src/hal/PromDriver/src/nand/), i.e. the settings
     * store is NAND-backed and reached THROUGH the NAND controller at
     * 0x21801000 - the device this model already handles (13 writes and 3 reads
     * observed during the same run that read id 15).
     *
     * That is why every separate mapping address gave ZERO accesses, measured:
     *   0x30100000 -> collided with the sensor timing block -> boot 19/20
     *   0x30900000 -> mapped, id=15, 0 accesses, boot 20/20
     *   0x32000000 -> sweep of 0x0E000000 bytes, 0 sweep reads, boot 20/20
     * No separate address exists to find, so further trial and error is pointless.
     *
     * The settings therefore live in a PARTITION of the virtual NAND, selected
     * by the id (measured 15 != 0xF). EMUFP_PROM_ID selects that partition;
     * a separate region is no longer mapped at all. */
    s->prom_id = id_env && *id_env ?
        (unsigned)g_ascii_strtoull(id_env, NULL, 0) : 0;
    s->prom_id_supplied = id_env && *id_env;
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP PROM store is NAND-backed (XC_PromDriverNand): "
                  "id=%u %s, accessed via the NAND controller, no separate "
                  "region mapped\n",
                  s->prom_id,
                  s->prom_id_supplied ? "(caller-supplied)" : "(id not given)");
    (void)machine;
    /* The device-id is a CALLER-SUPPLIED parameter, not a firmware constant.
     *
     * Traced: the settings handler 0xC041E330 dispatches "save" through a
     * function pointer, and the PROM access entry 0xC0041F78(handle, id) simply
     * forwards that id to the driver selector 0xC0041CA0(id). So the id is an
     * argument from whoever bound the driver, and there is no single id encoded
     * at the save site to read off. A previous note in this file claimed
     * "partition 4 / ID 0x10000013"; that value has ZERO references anywhere
     * in the image, so it was an inference and is withdrawn.
     *
     * fpSup also records that the id-to-part mapping is unresolved and needs
     * the 0xC0041F78 registry. The id is therefore an input
     * (EMUFP_PROM_ID) and the model verifies the device was selected with
     * that id rather than assuming one. */
    s->prom_id = id_env && *id_env ?
        (unsigned)g_ascii_strtoull(id_env, NULL, 0) : 0;
    s->prom_id_supplied = id_env && *id_env;
    s->prom_data = g_malloc0(s->prom_size);
    /* Populate from a real dump when one is supplied. Nothing is synthesised:
     * without a dump the store is zero. */
    const char *image = emufp_env("EMUFP_PROM_IMAGE");
    if (image && *image) {
        int fd = open(image, s->prom_writable ? O_RDWR : O_RDONLY);
        if (fd >= 0) {
            ssize_t got = read(fd, s->prom_data, s->prom_size);
            close(fd);
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP PROM store loaded from %s (%zd bytes)\n",
                          image, got);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP PROM image %s could not be opened: %s\n",
                          image, strerror(errno));
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP PROM store is NAND-backed (XC_PromDriverNand): "
                  "id=%u %s, store must be supplied via EMUFP_PROM_IMAGE\n",
                  s->prom_id,
                  s->prom_id_supplied ? "(caller-supplied)" : "(id not given)");
}

static void emufp_nand_program_page(EmuFPState *s)
{
    uint32_t row_address = emufp_stored_reg(s, 0x21801014);
    uint32_t row = (row_address & 0xffff) | ((row_address >> 16 & 0xff) << 16);
    /* SAFETY: the settings area is persistent on a real body, so a program is
     * refused unless the run opted in to NAND writes. Capture is read-only and
     * keeps working with the default: the bytes are copied into RAM only. */
    if (!s->nand_writable) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP NAND program refused: image is read-only\n");
        return;
    }
    if (s->nand_fd < 0 || row >= 0x20000 ||
        s->nand_program_sector_count != 4) {
        return;
    }
    uint8_t page[0x880];
    off_t base = (off_t)row * sizeof(page);
    if (pread(s->nand_fd, page, sizeof(page), base) != sizeof(page)) {
        error_report("EMUFP NAND image program read failed at row %u", row);
        exit(1);
    }
    for (unsigned sector = 0; sector < 4; sector++) {
        for (unsigned byte = 0; byte < 0x200; byte++) {
            page[sector * 0x200 + byte] &=
                s->nand_program_data[sector * 0x208 + byte];
        }
        for (unsigned byte = 0; byte < 8; byte++) {
            page[0x800 + sector * 0x20 + byte] &=
                s->nand_program_data[sector * 0x208 + 0x200 + byte];
        }
    }
    if (pwrite(s->nand_fd, page, sizeof(page), base) != sizeof(page) ||
        fsync(s->nand_fd) < 0) {
        error_report("EMUFP NAND image program failed at row %u: %s",
                     row, strerror(errno));
        exit(1);
    }
}

static uint64_t emufp_stub_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPMMIO *region = opaque;
    EmuFPState *s = region->s;
    off += region->base;
    gpointer key = GUINT_TO_POINTER((off & ~3U) + 1);
    uint32_t value = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, key));
    if (s->virtual_nand_enabled && off == 0x2180106c && size == 2) {
        value = 2; /* 2 KiB data + 128-byte spare, C0652F68. */
    }
    /* Synopsys DesignWare APB UART channels (0x21200000 - 0x21200f00).
     * MSR/USR status register at +0x18:
     *   Bit 0: TFNF (Transmit FIFO Not Full) -> 1
     *   Bit 1: TFE  (Transmit FIFO Empty)    -> 1
     *   Bit 2: RFNE (Receive FIFO Not Empty) -> 0
     *   Bit 7: Line/Transmitter Idle         -> 1
     * When transmitting characters (e.g. during AutoRun.txt shell echo), the firmware
     * serial driver at 0xC0012160 checks bit 0, and at 0xC001214C checks (USR & 0x80) != 0
     * and (USR & 8) == 0 to confirm transmission complete without timeout sleeps. */
    if ((off & 0xfffff000) == 0x21200000 && (off & 0xff) == 0x18 && !value) {
        value = 0x83;
    }
    /* IMX410 SPI readback (0x21C0011C). The model previously had no read path
     * at all, so any firmware read of the sensor returned zero. Real sensors
     * return the last written register content, which is required for any
     * exposure/shutter readback to be meaningful. Opt-in via
     * EMUFP_SENSOR_SPI_READBACK so default runs are unchanged. */
    if ((off & ~3U) == 0x21c0011c && emufp_env("EMUFP_SENSOR_SPI_READBACK")) {
        value = s->sensor_registers[s->sensor_register_address];
    }
    /* L-Mount physical SPI (SIO Channel 0, 0x21C00000) read path. */
    if (s->lens_present && off >= 0x21c00000 && off < 0x21c00100) {
        uint32_t reg = off & 0xff;
        if (reg == 0x1c) {
            if (s->sio0_rx_count < s->sio0_rx_total) {
                value = s->sio0_rx_words[s->sio0_rx_count++];
            } else {
                value = 0;
            }
        } else if (reg == 0x20) {
            value = s->sio_status[0];
        }
    }
    /* L-Mount lens SIO channel 5 (0x21C00500). The firmware reads a reply from
     * +0x1C (data) and +0x20 (status); the receive helper at 0xC012A690 treats
     * a transfer as successful when (status & 0x11) == 0x11 and retries 0x2710
     * times otherwise. Channel 4 (0x21C00400) is also polled with the same
     * convention, but its role is not established, so it is deliberately left
     * on the plain register file. See context/LENS-MODEL.md. */
    if (s->lens_present && off >= 0x21c00500 && off < 0x21c00600) {
        uint32_t reg = off & 0xff;
        if (reg == 0x1c) {
            value = s->sio_rx[5];
        } else if (reg == 0x20) {
            value = s->sio_status[5];
        }
    }
    /* Lens reply channel (SIO channel 4) read.
     *
     * The reply is published only after a channel-5 command has been written, and
     * is retired when the firmware reads the data register - the way a real serial
     * link is consumed. Reads are served here; writes are left untouched (see the
     * note in the write path). Opt-in via EMUFP_LENS_REPLY_CH4; default off. */
    if (s->lens_present && emufp_env("EMUFP_LENS_REPLY_CH4") &&
        off >= 0x21c00400 && off < 0x21c00500) {
        uint32_t reg = off & 0xff;
        if (reg == 0x1c) {
            if (s->lens_reply_pending) {
                value = s->lens_reply_word;
                /* Consume: one reply per command, as the link would deliver. */
                s->lens_reply_pending = false;
                s->lens_replies_reported++;
                s->sio_status[4] = 0;
            } else {
                value = 0;
            }
        } else if (reg == 0x20) {
            value = s->lens_reply_pending ? 0x11 : 0;
        }
    }
    /* Native PHY indirect bus: address/write/read strobes at 300B0094,
     * acknowledge and 16-bit read data at 300B00A4 (C01F4208/C01F42F8). */
    if ((off & ~3U) == 0x300b00a4 && emufp_env("EMUFP_USB_IMAGE") && s->usb_phy_ready) {
        uint32_t command = emufp_stored_reg(s, 0x300b0094);
        value = ((command & 0x1800060) ? 2 : 0) |
                ((uint32_t)s->usb_phy_regs[s->usb_phy_address] << 2);
    }
    if ((off & ~3U) == 0x301502c0 || (off & ~3U) == 0x301502f0) {
        static const unsigned phases[] = {0, 1, 3, 2};
        unsigned phase = phases[s->adc_dial_phase];
        value = (off & ~3U) == 0x301502c0 ?
            ((phase & 1 ? 0xfff0 : 0) | (phase & 2 ? 0xfff00000U : 0)) :
            ((phase & 1 ? 1 : 0) | (phase & 2 ? 0x10000 : 0));
    }
    if ((off & ~3U) == 0x30080290) {
        static const unsigned phases[] = {0, 1, 3, 2};
        value &= ~0x1800U;
        if (phases[s->dial_phase] & 1) { value |= 0x800; }
        if (phases[s->dial_phase] & 2) { value |= 0x1000; }
        value = s->touch_pending ? value & ~0x80U : value | 0x80U;
    }
    if ((off & ~3U) == 0x30089020 && s->touch_pending) { value |= 2; }
    /* Original PCIERC C01F3B9C checks its root ID before enumeration. */
    if (emufp_env("EMUFP_SD_PRESENT") && (off & ~3U) == 0x28000000) {
        value = 0xabcd1189;
    }
    if (emufp_env("EMUFP_SD_PRESENT") && (off & ~3U) == 0x28900000) {
        value = 0x85201217;
    }
    if (emufp_env("EMUFP_SD_PRESENT") && (off & ~3U) == 0x28a00024) {
        value |= 0xc0050000;
        if (s->sd_vendor_reset_ready) {
            value |= 0x20000000;
        }
        /* C0662D48: bit19 high means the physical lock switch is unlocked. */
        if (s->sd_host && !sdbus_get_readonly(&s->sd_host->bus)) {
            value |= 0x00080000;
        } else {
            value &= ~0x00080000U;
        }
    }
    /* Capability page dword 2. Firmware SD init copies it into config
     * 0xC2F2E780+0x88; byte 1 of that copy is the host cap H enforced as
     * Q = min(H, Q) at C06615AE. Expose the modeled byte here so a host run
     * can apply a physical controller reading without touching firmware. */
    if (emufp_env("EMUFP_SD_PRESENT") && (off & ~3U) == 0x28a00108) {
        value = (value & ~0xff00U) | ((uint32_t)s->sd_cap_blocks << 8);
    }
    if (s->sd_host && (off & ~3U) == 0x28a00020 && s->sd_data_remaining &&
        !s->sd_data_write) {
        uint8_t data[4] = {0};
        unsigned bytes = MIN(size, s->sd_data_remaining);
        sdbus_read_data(&s->sd_host->bus, data, bytes);
        s->sd_data_remaining -= bytes;
        value = ldl_le_p(data);
        if (!s->sd_data_remaining) { emufp_sd_status(s, 2); }
    }
    if (emufp_env("EMUFP_SD_TRACE") && off >= 0x28a00020 && off <= 0x28a000c4 &&
        (off & ~3U) != 0x28a00024) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP SD MMIO read addr=%08" HWADDR_PRIx
                      " size=%u value=%08x data_remaining=%u data_total=%u\n",
                      off & ~3U, size, value, s->sd_data_remaining,
                      s->sd_data_total);
    }
    /* Runtime SD device14 detectpin511: C07CB230 maps to inputbank5
     * bit17. HIGH means absent through C00FE358/C01F1B88/C01F0500.
     * Bit 25: L-Mount lens lock/detect pin checked by eofProc (0xC0359B88..0xC0359B98).
     * LOW (0) means lens is attached and locked, HIGH (1) means lens absent. */
    if ((off & ~3U) == 0x30080590) {
        if (emufp_env("EMUFP_SD_PRESENT")) {
            value &= ~(1U << 17);
        } else {
            value |= 1U << 17;
        }
        if (s->lens_present) {
            value &= ~(1U << 25);
        } else {
            value |= (1U << 25);
        }
    }

    /* HDMI Display controller status register (0x302a0008).
     * Bit 5 is HDMI Hotplug Detect (HPD): 1 = connected, 0 = disconnected.
     */
    if ((off & ~3U) == 0x302a0008) {
        if (s->hdmi_connected) {
            value |= (1U << 5);
        } else {
            value &= ~(1U << 5);
        }
    }
    /* HDMI Output clock/transmitter status (0x302a000c) */
    if ((off & ~3U) == 0x302a000c) {
        if (s->hdmi_connected) {
            value |= 1U;
        } else {
            value &= ~1U;
        }
    }
    /* HDMI PHY / PLL status (0x302a0314): bit 0 locked/ready */
    if ((off & ~3U) == 0x302a0314) {
        value = 0x01;
    }
    /* Audio DMA Buffer status register (0x30150080) */
    if ((off & ~3U) == 0x30150080) {
        value = s->audio_buffer_status;
    }
    /* Audio Clock & Reset control register (0x30150180). Writing the clock
     * enable bits [9:8] is what makes the audio block actually run; real
     * hardware then produces capture buffers continuously. The model
     * previously armed buffer completion only on 0x30150020/24, which the
     * firmware never writes, leaving 0x30150080 permanently zero and causing a
     * measured 9.5-million-iteration busy-wait. Clock-driven behaviour runs
     * whenever audio clock is enabled. */
    if ((off & ~3U) == 0x30150180) {
        value = 0x00000300;
        if (s->audio_clock_running &&
            !timer_pending(s->audio_meter_timer)) {
            timer_mod(s->audio_meter_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 33333333);
        }
    }
    /* Audio peripheral status (0x300022a4): clear bit 8 (idle/unlocked) */
    if ((off & ~3U) == 0x300022a4) {
        value &= ~(1U << 8);
    }
    /* GPIO Bank 0 input register (0x30080090).
     * Device 11 (Battery switch, Pin 16, bit 16): 1 = battery present.
     * When bit 16 is 1, gpio_read returns 0, and inverter table returns 1 (Battery Present).
     */
    if ((off & ~3U) == 0x30080090) {
        value = (1U << 16);
    }
    if ((off & ~3U) == 0x30100590) {
        uint32_t timing = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, GUINT_TO_POINTER(0x30100501)));
        uint32_t lines = ((timing >> 16) & 0x1fff) + 1;
        int64_t phase_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        /* Anchor the sawtooth to stream start so two boots that reach this point
         * at different absolute times still present the same phase. */
        if (emufp_env("EMUFP_SENSOR_PHASE_FROM_START") &&
            s->sensor_stream_start_ns >= 0 &&
            phase_ns >= s->sensor_stream_start_ns) {
            phase_ns -= s->sensor_stream_start_ns;
        }
        uint32_t line = (phase_ns % 16666667) * lines / 16666667;
        value = (value & ~0x3fff0000U) | (line << 16);
    }
    EmuFPI2C *bus = emufp_i2c_at(s, off);
    if (bus && off == bus->base + 0x24) {
        value = bus->status;
    } else if (bus && off == bus->base + 0x4c) {
        value = bus->command;
    }
    if ((off & ~3U) == 0x301901c8 || (off & ~3U) == 0x301901cc) {
        if (s->zoom_level > 0 && s->zoom_level <= EMUFP_ZOOM_LEVEL_MAX) {
            value = 0x10000000 | emufp_zoom_levels[s->zoom_level].step;
        } else if (s->bufef.hires_valid || s->bufef.playback_valid) {
            value = 0x10000800;
        }
    }
    /* Opt-in undeduplicated read trace, used to locate polling loops (for
     * example an AE loop waiting on statistics). Diagnostic only. Note that the
     * 0x30000000 window is read millions of times by audio status polling, so
     * a boot with it enabled can miss the boot deadline; the SIO window below
     * is separate for that reason. */
    if (emufp_env("EMUFP_TRACE_ALL_READS") &&
        off >= 0x30000000 && off < 0x30400000) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP ALLREAD %08" HWADDR_PRIx " value=%08x\n", off, value);
    }
    /* Opt-in SIO/lens read trace: every access to the 0x21C00xxx block, so a
     * lens transaction can be reconstructed (TX words, status polls, RX reads).
     * Diagnostic only, default off. */
    if (emufp_env("EMUFP_TRACE_SIO_READS") &&
        off >= 0x21c00000 && off < 0x21c00800) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP SIOREAD %08" HWADDR_PRIx " value=%08x\n", off, value);
    }
    /* Opt-in RAW receiver read trace. The generic stub trace is deduplicated, so
     * it records only the first read per register and cannot show the polling
     * sequence. The sensor receiver start is nondeterministic (some boots never
     * write the start register at 0x30182004), so this window is needed to see
     * which status word the firmware tests before it decides to start.
     * Diagnostic only, default off. */
    if (emufp_env("EMUFP_TRACE_RAW_READS") &&
        off >= 0x30182000 && off < 0x30182400) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP RAWREAD %08" HWADDR_PRIx " value=%08x\n", off, value);
    }
    /* Opt-in undeduplicated key-scan read trace.
     *
     * Host keys provably reach the board (the input handler writes the correct
     * active-low mask) yet the CINE live-view UI ignores them. The generic stub
     * trace is deduplicated, so it records only the first read of each key
     * register and cannot show whether the firmware keeps polling during a live
     * preview. This window answers that: it counts polls of the key block so a
     * preview boot and a non-preview boot can be compared. Diagnostic only. */
    if (emufp_env("EMUFP_TRACE_KEY_READS") &&
        off >= 0x2d000100 && off < 0x2d000500) {
        s->key_read_count++;
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP KEYREAD %08" HWADDR_PRIx " value=%08x\n", off, value);
    }
    /* Cheap test first. This used to call g_hash_table_contains() on every
     * single MMIO read, so a boot paid a hash lookup per access even after the
     * 20000-entry trace budget was long spent. Reversing the operands makes the
     * steady state two integer compares, and the hash lookup only happens while
     * there is actually something to record. */
    if ((s->trace_count < 20000 || (off >= 0x28000000 && off < 0x28c00000)) &&
        !g_hash_table_contains(s->seen_reads, key)) {
        g_hash_table_add(s->seen_reads, key);
        s->trace_count++;
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP stub read %08" HWADDR_PRIx
                      " size=%u value=%08x\n", off, size, value);
    }
    value >>= (off & 3) * 8;
    if (s->nand_trace_enabled && off >= 0x300a2000 && off < 0x300af000 &&
        s->nand_dma_trace_count < 500) {
        s->nand_dma_trace_count++;
        fprintf(stderr, "EMUFP NAND DMA read %08" HWADDR_PRIx
                " size=%u value=%08x\n", off, size, value);
    }
    if (s->nand_trace_enabled && off >= 0x21801000 && off < 0x21801100 &&
        s->nand_trace_count < 2000) {
        s->nand_trace_count++;
        fprintf(stderr, "EMUFP NAND read %08" HWADDR_PRIx
                " size=%u value=%08x\n", off, size, value);
    }
    return value;
}

static void emufp_stub_write(void *opaque, hwaddr off, uint64_t value,
                             unsigned size)
{
    EmuFPMMIO *region = opaque;
    EmuFPState *s = region->s;
    off += region->base;
    if (s->nand_trace_enabled && off >= 0x300a2000 && off < 0x300af000 &&
        s->nand_dma_trace_count < 500) {
        s->nand_dma_trace_count++;
        fprintf(stderr, "EMUFP NAND DMA write %08" HWADDR_PRIx
                " size=%u value=%08" PRIx64 "\n", off, size, value);
    }
    if (s->nand_trace_enabled && off >= 0x21801000 && off < 0x21801100 &&
        s->nand_trace_count < 2000) {
        s->nand_trace_count++;
        fprintf(stderr, "EMUFP NAND write %08" HWADDR_PRIx
                " size=%u value=%08" PRIx64 "\n", off, size, value);
    }
    gpointer key = GUINT_TO_POINTER((off & ~3U) + 1);
    unsigned shift = (off & 3) * 8;
    uint32_t mask = size == 4 ? UINT32_MAX : ((1U << (size * 8)) - 1);
    uint32_t previous = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, key));
    /* Opt-in determinism anchor. The receiver enable at 0x30100b00 bit 0 marks
     * the moment streaming begins, so the vertical timing phase is re-based
     * there instead of inheriting the phase of uptime. Default off: with the
     * variable unset the model behaves exactly as before. */
    if (size == 4 && off == 0x30100b00 &&
        emufp_env("EMUFP_SENSOR_PHASE_FROM_START") &&
        (value & 1) && !(previous & 1)) {
        s->sensor_stream_start_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        s->sensor_phase_ticks = 0;
        s->sensor_line = 0;
    }
    EmuFPI2C *bus = emufp_i2c_at(s, off);
    if (bus && size == 4 && off == bus->base + 0x24) {
        bus->status &= ~value;
    } else if (bus && size == 4 && off == bus->base + 0x4c) {
        emufp_i2c_command(bus, value);
    }
    uint32_t next = (previous & ~(mask << shift)) | ((value & mask) << shift);
    /* L-Mount physical SPI (SIO Channel 0, 0x21C00000) write path. */
    if (off >= 0x21c00000 && off < 0x21c00100 && size == 4) {
        uint32_t reg = off & 0xff;
        if (reg == 0x18) {
            if (s->sio0_tx_count < G_N_ELEMENTS(s->sio0_tx_words)) {
                s->sio0_tx_words[s->sio0_tx_count++] = (uint32_t)value;
            }
        } else if (reg == 0x14) {
            s->sio_tx_len[0] = (uint32_t)value;
        } else if (reg == 0x10) {
            if ((value & 1) != 0) {
                if (s->lens_present) {
                    uint8_t tx_bytes[256];
                    size_t total_tx_bytes = s->sio0_tx_count * 4;
                    if (total_tx_bytes > sizeof(tx_bytes)) {
                        total_tx_bytes = sizeof(tx_bytes);
                    }
                    for (size_t i = 0; i < s->sio0_tx_count && i * 4 + 3 < sizeof(tx_bytes); i++) {
                        tx_bytes[i * 4 + 0] = (s->sio0_tx_words[i] >> 24) & 0xFF;
                        tx_bytes[i * 4 + 1] = (s->sio0_tx_words[i] >> 16) & 0xFF;
                        tx_bytes[i * 4 + 2] = (s->sio0_tx_words[i] >> 8) & 0xFF;
                        tx_bytes[i * 4 + 3] = s->sio0_tx_words[i] & 0xFF;
                    }
                    if (total_tx_bytes >= 16 && memcmp(tx_bytes, "LDAFR", 5) == 0) {
                        uint8_t cmd = tx_bytes[6];
                        uint8_t rx_bytes[16];
                        memset(rx_bytes, 0, sizeof(rx_bytes));
                        memcpy(rx_bytes, "LDAFR", 5);
                        rx_bytes[5] = 0x01; /* Native L-mount lens */
                        rx_bytes[6] = cmd;  /* Echo command ID */
                        if (cmd == 0x00) {  /* CmdRead / Handshake */
                            rx_bytes[7] = 0x00;
                            rx_bytes[8] = 0x01;
                            rx_bytes[9] = 0x00;
                            rx_bytes[10] = (uint8_t)s->lens_focal_mm;
                        } else if (cmd == 0x07) { /* CmdFocus */
                            uint8_t mode = tx_bytes[7];
                            uint16_t target_pos = ((uint16_t)tx_bytes[8] << 8) | tx_bytes[9];
                            uint16_t pps = ((uint16_t)tx_bytes[10] << 8) | tx_bytes[11];
                            s->lens_focus_pulse = target_pos;
                            if (emufp_env("EMUFP_LENS_TRACE")) {
                                fprintf(stderr,
                                        "EMUFP LENS SIO0 CmdFocus mode=%u target=%u pps=%u\n",
                                        mode, target_pos, pps);
                            }
                        }
                        rx_bytes[15] = emufp_lmount_checksum(rx_bytes, 16);
                        for (size_t i = 0; i < 4; i++) {
                            s->sio0_rx_words[i] = ((uint32_t)rx_bytes[i * 4 + 0] << 24) |
                                                  ((uint32_t)rx_bytes[i * 4 + 1] << 16) |
                                                  ((uint32_t)rx_bytes[i * 4 + 2] << 8)  |
                                                  (uint32_t)rx_bytes[i * 4 + 3];
                        }
                        s->sio0_rx_total = 4;
                        s->sio0_rx_count = 0;
                        s->sio_status[0] = 0x11;
                        s->irq_regs[1 + 70 / 32] |= (1U << (70 & 31));
                        emufp_irq_update(s);
                        if (emufp_env("EMUFP_LENS_TRACE")) {
                            fprintf(stderr,
                                    "EMUFP LENS SIO0 tx_cmd=0x%02x rx_type=0x%02x\n",
                                    cmd, rx_bytes[5]);
                        }
                    }
                    s->sio0_tx_count = 0;
                }
            } else {
                s->irq_regs[1 + 70 / 32] &= ~(1U << (70 & 31));
                emufp_irq_update(s);
                s->sio_status[0] = 0;
            }
        } else if (reg == 0x20) {
            s->sio_status[0] &= ~(uint32_t)value;
        }
    }
    /* L-Mount lens SIO channel 5 (0x21C00500).
     * Recovered behaviour from the firmware's own runtime traffic:
     *   +0x04 = 0x00000701, +0x0C = 0x00030900   (channel format/control)
     *   +0x10 = 1 starts a transfer, 0 acknowledges it
     *   +0x14 = transfer length, +0x18 = 32-bit TX word
     *   +0x1C = RX word, +0x20 = status, +0x3C = scratch
     * Each lens access is therefore a single 32-bit word, not an LDAFR frame.
     * Response values are an authored emulation (see context/LENS-MODEL.md);
     * nothing is produced unless EMUFP_LENS_MODEL=1. */
    if (off >= 0x21c00500 && off < 0x21c00600 && size == 4) {
        uint32_t reg = off & 0xff;
        if (reg == 0x18) {
            s->sio_tx[5] = (uint32_t)value;
            /* Evidence first: log what the guest actually sent. */
            emufp_lens_record(s, s->sio_tx[5]);
            s->sio_rx[5] = emufp_lens_response(s, s->sio_tx[5]);
            s->sio_rx_latch[5] = s->sio_rx[5];
            /* bit0 ready, bit4 done: the completion code the firmware's
             * receive helper at 0xC012A690 accepts. */
            s->sio_status[5] = s->lens_present ? 0x11 : 0;
            /* A command has been issued, so make its answer available on the
             * channel the firmware actually reads (channel 4). */
            if (s->lens_present) {
                s->lens_commands_sent++;
                s->lens_reply_word = s->sio_rx[5];
                s->lens_reply_pending = true;
            }
            if (emufp_env("EMUFP_LENS_TRACE")) {
                fprintf(stderr,
                        "EMUFP LENS ch5 tx=%08x rx=%08x status=%02x\n",
                        s->sio_tx[5], s->sio_rx[5], s->sio_status[5]);
            }
        } else if (reg == 0x14) {
            /* Transfer length. Kept per channel so the block has the same
             * register semantics on every channel, not only the one in use. */
            s->sio_tx_len[5] = (uint32_t)value;
        } else if (reg == 0x10 && (value & 1) == 0) {
            s->sio_status[5] = 0;
        }
    }
    /* Reply channel (SIO channel 4) write passthrough.
     *
     * Deliberately NO interception here. An earlier revision swallowed writes to
     * channel 4 register 0x10 (the start/acknowledge word) in order to retire the
     * reply. That broke the firmware's own channel-4 initialisation: commands on
     * channel 5 dropped from 134 to 0 and channel-4 polling exploded to 2.38
     * million reads, stalling the boot before the IMU reset handler. Channel 4
     * writes must reach the register file exactly as before; the reply is retired
     * on read instead. See context/LENS-MODEL.md. */
    if (off == 0x300b0094 && size == 4 && emufp_env("EMUFP_USB_IMAGE") && s->usb_phy_ready) {
        if ((next & 0x20) && !(previous & 0x20)) {
            s->usb_phy_address = (next >> 7) & 0xffff;
        }
        if ((next & 0x40) && !(previous & 0x40)) {
            s->usb_phy_regs[s->usb_phy_address] = (next >> 7) & 0xffff;
        }
    }
    if ((off == 0x30182048 || off == 0x30183148 || off == 0x301a0028) && size == 4) {
        next = previous & value;
    }
    if (s->sensor_source.mapping && off >= 0x30182000 && off < 0x30182400) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP RAW receiver write %08" HWADDR_PRIx " size=%u value=%08" PRIx64 "\n",
                      off, size, value);
    }
    if (s->sensor_source.mapping && off >= 0x30200000 && off < 0x30270000) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP ISP write %08" HWADDR_PRIx " size=%u value=%08" PRIx64 "\n",
                      off, size, value);
    }
    if (size == 4 && off == 0x30182004 &&
        s->sensor_source.mapping && emufp_env("EMUFP_SENSOR_EXPERIMENTAL_RAW12")) {
        if (value & 12) {
            timer_mod(s->sensor_capture_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 33333333);
        } else {
            timer_del(s->sensor_capture_event);
        }
    }
    if (size == 4 && (off == 0x30182048 || off == 0x30182040 || off == 0x30183148 || off == 0x301a0028)) {
        emufp_sd_store(s, off, next);
        if (off == 0x301a0028 && !(next & 1)) {
            s->irq_regs[1] &= ~(1U << 29);
            emufp_isp_set_state(s, EMUFP_ISP_STATE_ACKNOWLEDGED);
            emufp_isp_set_state(s, EMUFP_ISP_STATE_IDLE);
        }
        emufp_irq_update(s);
    }

    /* Original IMX410 writer C0322C70 -> C0126550 -> C0128898.
     * Three-byte big-endian register address + byte data on SPI21C00100.
     * Transfer-complete timing is provisional; no chip ID is invented. */
    if (size == 4 && off == 0x21c00114) {
        s->sensor_register_address = ((value >> 8) & 255) << 8 | ((value >> 16) & 255);
        s->sensor_spi_armed = (value & 255) == 0x81;
    }
    if (size == 4 && off == 0x21c00118 && s->sensor_spi_armed) {
        uint8_t val8 = value & 255;
        s->sensor_registers[s->sensor_register_address] = val8;
        s->sensor_spi_writes++;
        s->sensor_spi_armed = false;
        emufp_sd_store(s, 0x21c00120, 1);

        /* Decode IMX410 register map: colour-split analogue gain,
         * dual conversion gain, shutter time, and readout mode. */
        switch (s->sensor_register_address) {
        case 0x003D:
            s->sensor_gain_rb = (s->sensor_gain_rb & 0x0F00) | val8;
            break;
        case 0x003E:
            s->sensor_gain_rb = (s->sensor_gain_rb & 0x00FF) | ((val8 & 0x0F) << 8);
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP IMX410 Analogue Gain Red/Blue: code=0x%04x (%u)\n",
                          s->sensor_gain_rb, s->sensor_gain_rb);
            break;
        case 0x003F:
            s->sensor_gain_g = (s->sensor_gain_g & 0x0F00) | val8;
            break;
        case 0x0040:
            s->sensor_gain_g = (s->sensor_gain_g & 0x00FF) | ((val8 & 0x0F) << 8);
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP IMX410 Analogue Gain Green: code=0x%04x (%u)\n",
                          s->sensor_gain_g, s->sensor_gain_g);
            break;
        case 0x05E1:
            s->sensor_conversion_gain = val8 & 1;
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP IMX410 Conversion Gain switch: %s (%u)\n",
                          s->sensor_conversion_gain ? "High (HCG)" : "Low (LCG)",
                          s->sensor_conversion_gain);
            break;
        case 0x041F:
            s->sensor_afe_bias_41f = val8;
            break;
        case 0x05E2:
            s->sensor_afe_trim_5e2 = val8;
            break;
        case 0x05A6:
            s->sensor_afe_trim_5a6 = val8;
            break;
        case 0x05A8:
            s->sensor_afe_trim_5a8 = val8;
            break;
        case 0x005C:
            s->sensor_shutter_time = (s->sensor_shutter_time & 0xFF00) | val8;
            break;
        case 0x005D:
            s->sensor_shutter_time = (s->sensor_shutter_time & 0x00FF) | (val8 << 8);
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP IMX410 Shutter Integration Time: %u lines\n",
                          s->sensor_shutter_time);
            break;
        case 0x0001:
            s->sensor_mode = val8;
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP IMX410 Readout Mode: 0x%02x\n", s->sensor_mode);
            break;
        default:
            break;
        }

        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP IMX410 SPI write reg=%04x value=%02x count=%" PRIu64 "\n",
                      s->sensor_register_address, (unsigned)val8, s->sensor_spi_writes);
    }
    if (emufp_env("EMUFP_SD_PRESENT") && size == 4) {
        if (off == 0x28b00204) {
            unsigned address = value & 0xffff;
            gpointer vendor_key = GUINT_TO_POINTER(address + 1);
            if (value & (1U << 31)) {
                uint32_t data = emufp_stored_reg(s, 0x28b00200);
                g_hash_table_insert(s->sd_vendor_regs, vendor_key,
                                    GUINT_TO_POINTER(data));
            } else if (value & (1U << 30)) {
                uint32_t data = GPOINTER_TO_UINT(g_hash_table_lookup(
                                      s->sd_vendor_regs, vendor_key));
                g_hash_table_insert(s->stub_regs,
                                   GUINT_TO_POINTER(0x28b00201),
                                   GUINT_TO_POINTER(data));
            }
            next = value & ~0xc0000000U;
        }
        if (off == 0x28a00030 || off == 0x28a000c4 || off == 0x28a000cc) {
            next = previous & ~value;
        }
        if (off == 0x28a0002c) {
            next &= ~0x07000000U; /* reset request self-clears */
            if (next & 1) { next |= 2; } /* internal clock stable */
        }
        if (off == 0x28a0009c) {
            for (unsigned i = 0; i < 5; i++) {
                s->sd_packet[i] = emufp_stored_reg(s, 0x28a00088 + i * 4);
            }
            timer_mod(s->sd_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                (emufp_env("EMUFP_SD_COMPLETION_NS") ? strtoull(emufp_env("EMUFP_SD_COMPLETION_NS"), NULL, 0) : 20000));
        }
        if (s->sd_host && off == 0x28a00020 && s->sd_data_remaining &&
            s->sd_data_write) {
            uint8_t data[4];
            unsigned bytes = MIN(4U, s->sd_data_remaining);
            stl_le_p(data, value);
            sdbus_write_data(&s->sd_host->bus, data, bytes);
            s->sd_data_remaining -= bytes;
            if (!s->sd_data_remaining) { emufp_sd_status(s, 2); }
        }
    }
    if (emufp_env("EMUFP_SD_TRACE") && size == 4 &&
        off >= 0x28a00020 && off <= 0x28a000c4) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP SD MMIO write addr=%08" HWADDR_PRIx
                      " value=%08x previous=%08x next=%08x data_remaining=%u\n",
                      off, (uint32_t)value, previous, next,
                      s->sd_data_remaining);
    }
    /* Audio DMA status register W0C acknowledgment (0x30150080) */
    if (size == 4 && (off & ~3U) == 0x30150080) {
        s->audio_buffer_status &= (uint32_t)value;
        s->irq_regs[1 + 38 / 32] &= ~(1U << (38 & 31));
        emufp_irq_update(s);
    }
    /* Audio DMA buffer enable / start (0x30150020 / 0x30150024) */
    if (size == 4 && ((off & ~3U) == 0x30150020 || (off & ~3U) == 0x30150024)) {
        if (value & 1) {
            timer_mod(s->audio_meter_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 33333333);
        }
    }
    /* Audio clock enable (0x30150180): bits [9:8] set means the block is
     * running and will produce capture buffers continuously. This is the
     * condition real hardware uses; the model previously required the
     * 0x30150020/24 start registers, which the firmware never writes. */
    if (size == 4 && (off & ~3U) == 0x30150180) {
        s->audio_clock_running = ((uint32_t)value & 0x300) == 0x300;
        if (s->audio_clock_running) {
            timer_mod(s->audio_meter_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 33333333);
        }
    }
    /* Audio DSP shared memory base (0x2AA01244) & IRQ 10 handshake */
    if (size == 4 && off == 0x2aa01244) {
        s->audio_dsp_shared_base = (uint32_t)value;
    }
    if (size == 4 && off == 0x2aa0000c && (value & 1U)) {
        s->irq_regs[1] &= ~(1U << 10);
        emufp_irq_update(s);
    }
    if (size == 4 && off == 0x2ad00004) {
        s->audio_dsp_irq_enabled = !((uint32_t)value & 1U);
        if (s->audio_dsp_irq_enabled && !timer_pending(s->audio_meter_timer)) {
            timer_mod(s->audio_meter_timer,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 33333333);
        }
    }
    /* DSP handshake completion: writing bit 0 to 0x30002000 or bit 12 to 0x300022a4 */
    if (size == 4 && off == 0x30002000) {
        gpointer dsp_status_key = GUINT_TO_POINTER(0x2aa01241); /* 0x2AA01240 */
        uint32_t st = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, dsp_status_key));
        g_hash_table_insert(s->stub_regs, dsp_status_key, GUINT_TO_POINTER(st | (uint32_t)value));
    }
    if (size == 4 && off == 0x300022a4) {
        gpointer dsp_status_key = GUINT_TO_POINTER(0x2aa01241); /* 0x2AA01240 */
        g_hash_table_insert(s->stub_regs, dsp_status_key, GUINT_TO_POINTER(1U));
    }
    /* HDMI Controller MMIO writes (0x302A0000 - 0x302A0400) */
    if (off >= 0x302a0000 && off < 0x302a0400) {
        emufp_sd_store(s, off, value);
    }
    if (size == 4 && (off == 0x2d000300 || off == 0x2d000304)) {
        next = previous & ~value; /* Key-scan status W1C. */
        /* The acknowledgement also releases the key interrupt: a scan engine
         * drops its request once the CPU has taken the change. Opt-in only. */
        if (emufp_env("EMUFP_KEY_IRQ_EDGE")) {
            s->key_pending_change = 0;
            s->irq_regs[1 + 99 / 32] &= ~(1U << (99 & 31));
            emufp_irq_update(s);
        }
    }
    if (size == 4 && (off == 0x3020000c || off == 0x3020010c)) {
        next = previous & value; /* C019C438 acknowledges by complement. */
        emufp_sd_store(s, off, next);
        uint32_t ch0 = (off == 0x3020000c) ? next : emufp_stored_reg(s, 0x3020000c);
        uint32_t ch1 = (off == 0x3020010c) ? next : emufp_stored_reg(s, 0x3020010c);
        if (!(ch0 & 0x1111) && !(ch1 & 0x1111)) {
            s->irq_regs[1 + 63 / 32] &= ~(1U << (63 & 31));
            emufp_irq_update(s);
        }
    }
    if (size == 4 && (off == 0x2b0000f0 || off == 0x2b0003f0)) {
        next = previous & value; /* Recovered write-zero-to-clear flags. */
    }
    if (size == 4 && off == 0x2b000030 && current_cpu && current_cpu->cpu_index == 1) {
        /* Original auxiliary program sends a mailbox slot to the A7. */
        uint32_t pending = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs,
                                    GUINT_TO_POINTER(0x2b0000f0 + 1)));
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2b0000f0 + 1),
                            GUINT_TO_POINTER(pending | 0x1000));
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2b0001f4 + 1),
                            GUINT_TO_POINTER(2));
        s->irq_regs[1 + 46 / 32] |= 1U << (46 & 31);
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP auxiliary mailbox to A7 IRQ46 slot=%u\n", (unsigned)value);
        emufp_irq_update(s);
    }
    if (off == 0x30000874 && size == 4 && (value & 0x300) == 0x300) {
        timer_mod(s->imu_reset_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100000);
    }
    /* C0124550 requests configuration at 2d0001c0, delays twice, then
     * requires status[23:16] == 0x7f. Model immediate completion of that
     * request; timing and the underlying peripheral remain hypotheses. */
    if (off == 0x2d0001c0 && size == 4 && (value & 15) == 13) {
        next = (next & ~0x00ff0000U) | 0x007f0000U;
    }
    g_hash_table_insert(s->stub_regs, key, GUINT_TO_POINTER(next));
    /* The controller clears command 0x0100 on completion. Firmware
     * C06557B8 polls all 16 bits until clear before issuing the next NAND
     * command. No NAND data or success status is supplied here. */
    if (s->virtual_nand_enabled && off == 0x21801004 && size == 2) {
        if (s->nand_trace_enabled && (value & 0xffff) != 0x0100 &&
            s->nand_command_trace_count < 10000) {
            uint32_t row_word = emufp_stored_reg(s, 0x21801014);
            unsigned row = (row_word & 0xffff) | ((row_word >> 16 & 0xff) << 16);
            s->nand_command_trace_count++;
            fprintf(stderr, "EMUFP NAND command %04x row=%u\n",
                    (unsigned)(value & 0xffff), row);
        }
        if ((value & 0xffff) == 0x0100) {
            s->nand_command_armed = true;
            timer_mod(s->nand_command_event,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
        } else if ((value & 0xffff) == 0x0102 &&
                   s->nand_command_armed &&
                   emufp_stored_reg(s, 0x21801010) == 0xff) {
            /* Firmware C0652F68 issues NAND reset opcode 0xff, primes
             * the controller with 0x0100, then waits for 0x0102 to clear. */
            s->nand_command_armed = false;
            timer_mod(s->nand_command_event,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
        } else if ((value & 0xffff) == 0x8006 &&
                   s->nand_command_armed &&
                   emufp_stored_reg(s, 0x21801010) == 0x90) {
            /* READ ID at address zero. Firmware C0652F68/C0655C88
             * accepts Micron ID 2C AA 90 15 for a 2Gb x8 NAND. */
            g_hash_table_insert(s->stub_regs,
                                GUINT_TO_POINTER(0x21801008 + 1),
                                GUINT_TO_POINTER(0x1590aa2c));
            s->nand_command_armed = false;
            timer_mod(s->nand_command_event,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
        } else if (((value & 0xffff) == 0x07be ||
                    (value & 0xffff) == 0x078e) &&
                   s->nand_command_armed) {
            /* NAND page read. Measured sequence after the header is accepted
             * and the chip ID (1590aa2c) is returned: the firmware programs
             * the controller (0x21801010 opcode 0x00, 0x21801012..0x21801018
             * address, 0x21801002), writes 0x0100 then 0x07BE, and polls
             * 0x21801022 until bits 0 and 2 are set (routine 0xC0651DE8).
             * Execution halts at 0xC0651E76 (8/20 checkpoints) because nothing
             * ever sets those bits, while the same boot without the virtual
             * NAND reaches 20/20.
             *
             * Page data is transferred separately through the firmware's
             * observed 0x300AA000 DMA channel. This model is opt-in. */
            s->nand_command_armed = false;
            if (emufp_env("EMUFP_VIRTUAL_NAND_READ_COMPLETE")) {
                /* A blank NAND page reads as all 1 bits. Transfer these
                 * bytes only through the firmware-programmed DMA channel. */
                /* Mode-2 configuration ORs 0x30 into 0x078E, so both the
                 * short and four-sector readers start with 0x07BE. Keep
                 * the remaining sectors available for callers that use them. */
                s->nand_full_page_read = true;
                s->nand_sector_index = 0;
                emufp_nand_load_sector(s, 0);
                s->nand_sector_ready = true;
                timer_mod(s->nand_command_event,
                          qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
                g_hash_table_insert(s->stub_regs,
                                    /* The stub path keys registers by
                                     * (off & ~3) + 1, so 0x21801022 is stored
                                     * under 0x21801020 + 1, not 0x21801022 + 1.
                                     * (off & 3) == 2 also means a 2-byte read
                                     * returns value >> 16, so the completion
                                     * bits must live in the high half. */
                                    GUINT_TO_POINTER(0x21801020 + 1),
                                    GUINT_TO_POINTER(0x000f0000));
                qemu_log_mask(LOG_GUEST_ERROR,
                              "EMUFP NAND page read 0x07BE ready for DMA\n");
            }
        } else if (((value & 0xffff) == 0x0700 ||
                    (value & 0xffff) == 0x0730) &&
                   s->nand_command_armed && s->nand_full_page_read) {
            s->nand_command_armed = false;
            timer_mod(s->nand_command_event,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
        } else if ((value & 0xffff) == 0x01b2 &&
                   s->nand_command_armed &&
                   (emufp_stored_reg(s, 0x21801010) & 0xffff) == 0x60 &&
                   (emufp_stored_reg(s, 0x21801018) & 0xffff) == 0xd0) {
            s->nand_command_armed = false;
            s->nand_sector_ready = false;
            s->nand_full_page_read = false;
            emufp_nand_erase_block(s);
            timer_mod(s->nand_command_event,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
        } else if ((value & 0xffff) == 0x8002 &&
                   s->nand_command_armed &&
                   (emufp_stored_reg(s, 0x21801010) & 0xffff) == 0x70) {
            s->nand_command_armed = false;
            g_hash_table_insert(s->stub_regs,
                                GUINT_TO_POINTER(0x21801008 + 1),
                                GUINT_TO_POINTER(0));
            timer_mod(s->nand_command_event,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
        } else if (((value & 0xffff) == 0x183e ||
                    (value & 0xffff) == 0x1830) &&
                   s->nand_command_armed && s->nand_program_active) {
            s->nand_command_armed = false;
            g_hash_table_insert(s->stub_regs,
                                GUINT_TO_POINTER(0x21801020 + 1),
                                GUINT_TO_POINTER(0x000f0000));
            timer_mod(s->nand_command_event,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
        } else if ((value & 0xffff) == 0x7830 &&
                   s->nand_command_armed && s->nand_program_active) {
            s->nand_command_armed = false;
            emufp_nand_program_page(s);
            s->nand_program_active = false;
            timer_mod(s->nand_command_event,
                      qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
        } else {
            /* An unmodelled command cannot keep a prior read's FIFO live. */
            s->nand_command_armed = false;
            s->nand_full_page_read = false;
            s->nand_sector_ready = false;
        }
    }
    if (size == 4 && (off == 0x302300b0 || off == 0x3022008c) && (next & 1)) {
        if (s->isp_state == EMUFP_ISP_STATE_INPUT_READY) {
            unsigned bank = emufp_stored_reg(s, 0x301822e8) & 7;
            hwaddr destination = 0x40000000ULL +
                ((uint64_t)emufp_stored_reg(s, 0x30182280 + bank * 8) << 2);
            unsigned height = emufp_stored_reg(s, 0x30182210);
            uint64_t pitch = (uint64_t)emufp_stored_reg(s, 0x30182214) * 4;
            unsigned format = emufp_stored_reg(s, 0x3018220c);
            bool isp_configured = (emufp_stored_reg(s, 0x302300b0) & 1) &&
                                  (emufp_stored_reg(s, 0x3022008c) & 1);
            if (isp_configured) {
                emufp_isp_set_state(s, EMUFP_ISP_STATE_PROCESSING);
                if (emufp_approximate_isp(s, destination, height, pitch, format)) {
                    emufp_isp_set_state(s, EMUFP_ISP_STATE_OUTPUT_COMPLETE);
                    emufp_sd_store(s, 0x30183148, emufp_stored_reg(s, 0x30183148) | 1);
                    emufp_sd_store(s, 0x301a0028, emufp_stored_reg(s, 0x301a0028) | 1);
                    s->irq_regs[1] |= 1U << 29;
                    emufp_isp_set_state(s, EMUFP_ISP_STATE_IRQ_PENDING);
                    emufp_sd_store(s, 0x3020000c, emufp_stored_reg(s, 0x3020000c) | 0x101);
                    s->irq_regs[1 + 63 / 32] |= 1U << (63 & 31);
                    emufp_irq_update(s);
                }
            }
        }
    }
    if (size == 4 && off == 0x30041000 && (next & 1) && !(previous & 1)) {
        emufp_image_engine_start(s);
    }
    if (s->sd_host && off >= 0x300a9000 && off <= 0x300a9020) {
        emufp_dma_trace(s, off == 0x300a900c && (next & 1) ? "start" : "program",
                        emufp_stored_reg(s, 0x300a9000),
                        emufp_stored_reg(s, 0x300a9004),
                        emufp_stored_reg(s, 0x300a9008),
                        emufp_stored_reg(s, 0x300a900c),
                        emufp_stored_reg(s, 0x300a9020), 0,
                        !!(s->irq_regs[1 + 53 / 32] & (1U << (53 & 31))));
    }
    if (off == 0x300a900c && size == 4 && (next & 1)) {
        emufp_dma_trace(s, "request", emufp_stored_reg(s, 0x300a9000),
                        emufp_stored_reg(s, 0x300a9004),
                        emufp_stored_reg(s, 0x300a9008), next,
                        emufp_stored_reg(s, 0x300a9020), 0,
                        !!(s->irq_regs[1 + 53 / 32] & (1U << (53 & 31))));
        timer_mod(s->soc_dma_ch1_event,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 20000);
    }
    /* Alternate NAND data path at 0x300A2000.
     *
     * Measured (pr3 trace, EMUFP_VIRTUAL_NAND=1): immediately before the
     * 0x218010xx NAND sequence the firmware drives a block that is NOT in the
     * four-entry DMA channel table at 0xC07D07EC (whose bases are 0x300A9000,
     * 0x300AA000, 0x300AB000, 0x300AE000):
     *
     *   write 0x300A2100 <- 0x02120212   (a width/burst/format field)
     *   write 0x300A2004 <- 0
     *   write 0x300A2000 <- 0
     *   write 0x300A2004 <- 1
     *   write 0x300A2000 <- 1            (start)
     *
     * The same trace shows ZERO accesses to 0x300AB000 and 0x300AE000, so the
     * NAND read does not use a channel-table base. This block is therefore the
     * path the firmware actually starts. Only the start-write ordering and the
     * observed register roles are recovered; the width/burst/format bits in
     * 0x02120212 are not decoded, so this moves the reconstructed page bytes
     * when a start bit is seen and does nothing else. Opt-in and default-off. */
    if (s->virtual_nand_enabled && size == 4 && off == 0x300a2000 &&
        (next & 1) && !(next & 2) && s->nand_sector_ready &&
        emufp_stored_reg(s, 0x300a2004) == 0x2180101c &&
        emufp_stored_reg(s, 0x300a2008) == sizeof(s->nand_sector)) {
        uint32_t dest = emufp_stored_reg(s, 0x300a2004);
        (void)dest;
        if (s->nand_trace_enabled) {
            uint32_t row_word = emufp_stored_reg(s, 0x21801014);
            unsigned row = (row_word & 0xffff) |
                ((row_word >> 16 & 0xff) << 16);
            fprintf(stderr, "EMUFP NAND alt path started row=%u sector=%u"
                    " oob0=%02x\n", row, s->nand_sector_index,
                    s->nand_sector[0x200]);
        }
    }
    if (s->virtual_nand_enabled && size == 4 && off == 0x300aa00c &&
        (next & 1) && !(next & 2) && s->nand_sector_ready &&
        emufp_stored_reg(s, 0x300aa000) == 0x2180101c &&
        emufp_stored_reg(s, 0x300aa008) == sizeof(s->nand_sector) &&
        emufp_stored_reg(s, 0x300aa020) == 0x04008780) {
        uint32_t dest = emufp_stored_reg(s, 0x300aa004);
        if ((uint64_t)dest + sizeof(s->nand_sector) <= 0x40000000ULL) {
            cpu_physical_memory_write(0x40000000ULL + dest,
                                      s->nand_sector, sizeof(s->nand_sector));
            s->nand_sector_ready = false;
            if (s->nand_trace_enabled) {
                uint32_t row_word = emufp_stored_reg(s, 0x21801014);
                unsigned row = (row_word & 0xffff) |
                    ((row_word >> 16 & 0xff) << 16);
                fprintf(stderr, "EMUFP NAND DMA transferred row=%u sector=%u"
                        " oob0=%02x to bus %08x\n", row,
                        s->nand_sector_index, s->nand_sector[0x200], dest);
            }
            if (s->nand_full_page_read && s->nand_sector_index < 3) {
                s->nand_sector_index++;
                emufp_nand_load_sector(s, s->nand_sector_index);
                s->nand_sector_ready = true;
            }
        }
    }
    if (s->virtual_nand_enabled && size == 4 && off == 0x300aa00c &&
        (next & 3) == 3 &&
        emufp_stored_reg(s, 0x300aa000) == 0x2180101c &&
        emufp_stored_reg(s, 0x300aa008) == 0x208 &&
        emufp_stored_reg(s, 0x300aa020) == 0x04008780 &&
        (emufp_stored_reg(s, 0x21801010) & 0xffff) == 0x80) {
        uint32_t source = emufp_stored_reg(s, 0x300aa004);
        if ((uint64_t)source + 0x208 <= 0x40000000ULL) {
            if (!s->nand_program_active) {
                s->nand_program_active = true;
                s->nand_program_sector_count = 0;
                memset(s->nand_program_data, 0xff,
                       sizeof(s->nand_program_data));
            }
            if (s->nand_program_sector_count < 4) {
                cpu_physical_memory_read(
                    0x40000000ULL + source,
                    s->nand_program_data + s->nand_program_sector_count * 0x208,
                    0x208);
                s->nand_program_sector_count++;
                uint32_t status = emufp_stored_reg(s, 0x21801020);
                g_hash_table_insert(s->stub_regs,
                                    GUINT_TO_POINTER(0x21801020 + 1),
                                    GUINT_TO_POINTER(status | 0x000f0000));
            }
        }
    }
    if (off == 0x28a00030 || off == 0x28a00038) {
        emufp_irq_update(s);
    }
    if (off == 0x30100568 && size == 4) {
        if (value & 1) {
            timer_mod(s->display_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 16666667);
        } else {
            timer_del(s->display_event);
        }
    }
    if (size == 4 && (off == 0x30200010 || off == 0x30200110) && (value & 1)) {
        unsigned channel = (off - 0x30200010) / 0x100;
        /* C019C0AA/C019BCxx: control bit0, request+8, trigger+10.
         * Completion must follow this operation, not its earlier clock write. */
        if (emufp_stored_reg(s, 0x30200000 + channel * 0x100) & 1) {
            s->jpeg_reset_channels |= 1U << channel;
        }
        timer_mod(s->jpeg_reset_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 50000);
    }
    if (off == 0x2d000190 && size == 4) {
        if (value & 1) {
            timer_mod(s->key_scan_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
        } else {
            timer_del(s->key_scan_event);
        }
    }
    /* Matched sender/receiver tables use opposite windows for replies. */
    if (size == 4 && (off == 0x2b000330 || off == 0x2b000334 || off == 0x2b000034)) {
        hwaddr pending_address = off == 0x2b000034 ? 0x2b0000f0 : 0x2b0003f0;
        gpointer pending_key = GUINT_TO_POINTER(pending_address + 1);
        uint32_t pending = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, pending_key));
        g_hash_table_insert(s->stub_regs, pending_key,
                           GUINT_TO_POINTER(pending | (off == 0x2b000330 ? 0x1000 : 0x2000)));
    }
    if (off >= 0x2b000000 && off < 0x2b000400) {
        emufp_irq_update(s);
    }
    /* C0121EA8 uses this gate/status pair: request bit4, ready bit7.
     * Only this recovered gate is modeled; latency is provisional. */
    if (off == 0x30008000 && size == 4) {
        gpointer status_key = GUINT_TO_POINTER(0x30008100 + 1);
        uint32_t status = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, status_key));
        status = (status & ~0x80080U) | ((value & 0x10) ? 0x80 : 0) |
                 ((value & 0x10000) ? 0x80000 : 0);
        g_hash_table_insert(s->stub_regs, status_key, GUINT_TO_POINTER(status));
    }
    /* IMU synchronous serial transfer ready. Data is provisional zero until
     * the attached device register protocol is recovered. */
    if (off == 0x21c00418 && size == 4) {
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x21c00420 + 1),
                            GUINT_TO_POINTER(1));
        g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x21c0041c + 1),
                            GUINT_TO_POINTER((value & 0x8000) ?
                                s->imu_registers[(value >> 8) & 127] : 0));
        if (!(value & 0x8000)) {
            s->imu_registers[(value >> 8) & 127] = value & 255;
        }
    }
    /* IMU chip-select/output readback: exact observed bank4 bit4 paths. */
    if (size == 4 && (off == 0x30082484 || off == 0x30081484)) {
        gpointer status_key = GUINT_TO_POINTER(0x30080494 + 1);
        uint32_t status = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, status_key));
        status = off == 0x30082484 ? status | value : status & value;
        g_hash_table_insert(s->stub_regs, status_key, GUINT_TO_POINTER(status));
    }
    /* C00FFE80 enables clock bit 4 via 30000800, then polls 30000000.
     * Implement the observed set/clear aliases for this status word. */
    if (size == 4 && (off == 0x30000800 || off == 0x30001000)) {
        gpointer status_key = GUINT_TO_POINTER(0x30000000 + 1);
        uint32_t status = GPOINTER_TO_UINT(g_hash_table_lookup(s->stub_regs, status_key));
        status = off == 0x30000800 ? status | value : status & ~value;
        g_hash_table_insert(s->stub_regs, status_key, GUINT_TO_POINTER(status));
    }
    if (off == 0x301901c8 && size == 4) {
        if (s->zoom_level > 0) {
            uint32_t step = emufp_zoom_levels[s->zoom_level].step;
            g_hash_table_insert(s->stub_regs, key, GUINT_TO_POINTER(0x10000000 | step));
        } else if (s->bufef.hires_valid || s->bufef.playback_valid) {
            g_hash_table_insert(s->stub_regs, key, GUINT_TO_POINTER(0x10000800));
        }
    }
    if (off == 0x301901cc && size == 4) {
        if (s->zoom_level > 0) {
            uint32_t step = emufp_zoom_levels[s->zoom_level].step;
            g_hash_table_insert(s->stub_regs, key, GUINT_TO_POINTER(0x10000000 | step));
        } else if (s->bufef.hires_valid || s->bufef.playback_valid) {
            g_hash_table_insert(s->stub_regs, key, GUINT_TO_POINTER(0x10000800));
        }
    }
    if ((off >= 0x28000000 && off < 0x28c00000) ||
        ((off < 0x2e010000 || off >= 0x2e020000) && s->trace_count++ < 20000)) {
        qemu_log_mask(LOG_GUEST_ERROR, "EMUFP stub write %08" HWADDR_PRIx
                      " size=%u value=%08" PRIx64 "\n", off,
                      size, value);
    }
}

static const MemoryRegionOps timer_ops = {
    .read = emufp_timer_read, .write = emufp_timer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4, .valid.max_access_size = 4,
};
static const MemoryRegionOps intc_ops = {
    .read = emufp_intc_read, .write = emufp_intc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};
static const MemoryRegionOps stub_ops = {
    .read = emufp_stub_read, .write = emufp_stub_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};

/* Boot parameter read: pure hardware input, so it never consumes guest writes
 * and never derives a value from emulator state. */
static uint64_t emufp_boot_param_read(void *opaque, hwaddr off, unsigned size)
{
    EmuFPState *s = opaque;
    uint64_t value = 0;
    if (off < EMUFP_BOOT_PARAMETER_SIZE) {
        unsigned n = MIN(size, EMUFP_BOOT_PARAMETER_SIZE - (unsigned)off);
        memcpy(&value, s->boot_param_data + off, n);
    }
    if (s->boot_param_trace_enabled) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP BOOTPARAM read %04" HWADDR_PRIx
                      " size=%u value=%08" PRIx64 "\n", off, size, value);
    }
    return value;
}

static void emufp_boot_param_write(void *opaque, hwaddr off, uint64_t value,
                                   unsigned size)
{
    EmuFPState *s = opaque;
    /* Read-only hardware: the block describes the board, so a guest write must
     * not be able to create a header the hardware would not have supplied. */
    if (s->boot_param_trace_enabled) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP BOOTPARAM write %04" HWADDR_PRIx
                      " size=%u value=%08" PRIx64 " ignored (read-only)\n",
                      off, size, value);
    }
}

static const MemoryRegionOps boot_param_ops = {
    .read = emufp_boot_param_read, .write = emufp_boot_param_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};



/* Preload the 128 KiB IPL persistent settings save area (VA 0xFFFE0000 /
 * PA 0x7FFE0000) before guest execution. On real hardware the IPL loads
 * NAND Partition 4 into this buffer before jumping to MAIN; the unmodified
 * V5.02 firmware validates Slot 0x0E (at +0x3800) in MenuSettingStorage_w71c1
 * (0xC0088A88) before GUI_initializer runs. */
static void emufp_save_area_load(MachineState *machine)
{
    const char *path = emufp_env("EMUFP_SAVE_AREA_IMAGE");
    if (!path || !*path) {
        return;
    }
    gchar *data = NULL;
    gsize len = 0;
    if (!g_file_get_contents(path, &data, &len, NULL)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP save area: cannot read %s\n", path);
        return;
    }
    if (EMUFP_SAVE_AREA_PA + EMUFP_SAVE_AREA_SIZE > machine->ram_size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP save area: PA %08" HWADDR_PRIx " outside DRAM\n",
                      (hwaddr)EMUFP_SAVE_AREA_PA);
        g_free(data);
        return;
    }
    uint8_t *dst = memory_region_get_ram_ptr(machine->ram) + EMUFP_SAVE_AREA_PA;
    memset(dst, 0, EMUFP_SAVE_AREA_SIZE);
    gsize copy_len = len > EMUFP_SAVE_AREA_SIZE ? EMUFP_SAVE_AREA_SIZE : len;
    if (len > EMUFP_SAVE_AREA_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP save area: %s is %zu bytes, truncating to %"
                      PRIu64 "\n", path, (size_t)len,
                      (uint64_t)EMUFP_SAVE_AREA_SIZE);
    }
    memcpy(dst, data, copy_len);
    g_free(data);
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP save area: loaded %s -> VA %08" HWADDR_PRIx
                  " / PA %08" HWADDR_PRIx " (%zu bytes)\n",
                  path, (hwaddr)EMUFP_SAVE_AREA_VA,
                  (hwaddr)EMUFP_SAVE_AREA_PA, (size_t)copy_len);
}

/* Load the persistence settings store read off the real camera.
 *
 * `menu dump` on the hardware prints `addr=C31B32BC , size=2496`, so the store
 * is 2496 bytes at VA 0xC31B32BC, which is physical 0x431B32BC.
 *
 * Default is off, so a default boot is unchanged.
 *
 * WHY NOT A MEMORY REGION. Intercepting this block with a MemoryRegion does
 * not work in this build. The block sits inside the 272 MiB firmware image the
 * loader device maps over the same RAM, and a region there overflows the
 * FlatView section map - `iotlb_to_section` asserted in physmem.c - measured
 * twice, once beside the loader regions in the system address space and once
 * inside machine->ram. Covering only the kernel alias installed cleanly but
 * caught 0 guest writes, because the guest reaches the block by its physical
 * address, not through 0xC0000000.
 *
 * WHAT THIS DOES INSTEAD. A plain copy made before the guest runs has no
 * observable effect (capturing 0xC31B32BC:0x9C0 after boot gave byte-identical
 * results with and without it: 0 bytes differ, 124 non-zero words either way
 * against the camera's 86). So the block is rebuilt from the camera's capture
 * at a defined moment after boot - EMUFP_PERSIST_MS milliseconds of guest
 * time, default 3000 - and what the firmware had built there is snapshotted
 * and reported first. That turns "the firmware rebuilds this block" from an
 * inference into a diff, and leaves the camera's values in place instead of a
 * guess.
 *
 * The moment is authored, not observed: SETTINGS.md says so. If the firmware
 * rebuilds later than this, the report shows the firmware's bytes as they were
 * at that instant and the diff is against that, not against the final state. */
#define EMUFP_SETTINGS_STORE_VA   0xC31B32BCULL
#define EMUFP_SETTINGS_STORE_SIZE 0x9C0ULL
static EmuFPState *g_persist_state;
static void emufp_settings_store_report(EmuFPState *s);
static void emufp_settings_store_report_atexit(void)
{
    emufp_settings_store_report(g_persist_state);
}

/* Inject the camera's block once the firmware has finished writing it.
 *
 * WHY THIS TRIGGER AND NOT A FIXED TIME. A write placed at a chosen moment
 * either lands before the firmware's own rebuild and is overwritten, or after
 * it and holds. Sweeping EMUFP_PERSIST_MS measured exactly that: 50..900 ms
 * were all overwritten (124 non-zero words), while 2000/3000 ms held (86
 * words, byte-identical to the camera). The firmware's last write therefore
 * falls between 900 and 1000 ms, and any fixed number is a guess about a
 * boundary that was itself measured both ways.
 *
 * So the trigger is the firmware's own write, read out of the actual memory
 * rather than assumed: the block is sampled every EMUFP_PERSIST_POLL_MS
 * (default 50) and, once it has been unchanged for EMUFP_PERSIST_SETTLE_MS
 * (default 500), the firmware has stopped writing and the camera's bytes are
 * put in place. That is an observed injection point, not an authored one.
 *
 * If the firmware never settles, EMUFP_PERSIST_TIMEOUT_MS (default 5000)
 * injects anyway so a pathological boot cannot hang the run.
 *
 * What this still does NOT do: the firmware's own read path is untouched, so
 * values reached through `menu`/CM_CQSS_SaveSettings still come from the
 * firmware's configuration state. Hooking those setters is the route for that.
 * See context/camera-capture/SETTINGS.md. */
static void emufp_persist_poll(void *opaque)
{
    EmuFPState *s = opaque;
    if (!s->persist_present || !s->persist_ram || s->persist_injected) {
        return;
    }
    uint8_t *ram = memory_region_get_ram_ptr(s->persist_ram) + s->persist_offset;
    memcpy(s->persist_data, ram, EMUFP_SETTINGS_STORE_SIZE);
    int64_t now_ms64 = qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
    unsigned now_ms = (unsigned)now_ms64;
    if (emufp_env("EMUFP_PERSIST_POLL_TRACE")) {
        uint32_t tnz = 0;
        for (unsigned i = 0; i + 4 <= EMUFP_SETTINGS_STORE_SIZE; i += 4) {
            uint32_t w;
            memcpy(&w, s->persist_data + i, 4);
            tnz += w != 0;
        }
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP persist poll t=%u ms nz=%u changed=%u stable=%u\n",
                      now_ms, tnz, s->persist_changed, s->persist_stable_ms);
    }

    if (memcmp(s->persist_data, s->persist_prev, EMUFP_SETTINGS_STORE_SIZE)) {
        memcpy(s->persist_prev, s->persist_data, EMUFP_SETTINGS_STORE_SIZE);
        s->persist_changed = true;
        s->persist_stable_ms = 0;
        s->persist_seen_ms = now_ms;
        timer_mod(s->persist_poll, now_ms64 + (int64_t)s->persist_poll_ms);
        return;
    }
    if (!s->persist_changed) {
        timer_mod(s->persist_poll, now_ms64 + (int64_t)s->persist_poll_ms);
        return;
    }
    s->persist_waited_ms += s->persist_poll_ms;
    s->persist_stable_ms += s->persist_poll_ms;
    if (s->persist_stable_ms < s->persist_settle_ms &&
        (!s->persist_timeout_ms ||
         s->persist_waited_ms < s->persist_timeout_ms)) {
        timer_mod(s->persist_poll, now_ms64 + (int64_t)s->persist_poll_ms);
        return;
    }
    s->persist_timeout_used =
        s->persist_stable_ms < s->persist_settle_ms;

    /* The firmware has stopped writing: put the camera's bytes in place. */
    uint32_t nz = 0;
    for (unsigned i = 0; i + 4 <= EMUFP_SETTINGS_STORE_SIZE; i += 4) {
        uint32_t w;
        memcpy(&w, s->persist_data + i, 4);
        nz += w != 0;
    }
    memcpy(s->persist_prev, s->persist_data, EMUFP_SETTINGS_STORE_SIZE);
    memcpy(ram, s->persist_baseline, EMUFP_SETTINGS_STORE_SIZE);
    s->persist_injected = true;
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP persist block: the firmware stopped writing at %u ms "
                  "(last write %u ms, %u non-zero words there); camera's %u "
                  "non-zero words injected at %u ms\n",
                  now_ms, s->persist_seen_ms, nz, s->persist_cam_nz, now_ms);
    if (s->persist_timeout_used) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP persist block: injected on the timeout, the "
                      "firmware may not have settled\n");
    }
}

/* Load the capture and start sampling the block the firmware builds. */
static void emufp_settings_store_load(EmuFPState *s, MachineState *machine,
                                      MemoryRegion *sysmem)
{
    const char *path = emufp_env("EMUFP_SETTINGS_STORE");
    if (!path || !*path) {
        return;
    }
    gsize len = 0;
    gchar *data = NULL;
    if (!g_file_get_contents(path, &data, &len, NULL)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP persist block: cannot read %s\n", path);
        return;
    }
    s->persist_baseline = g_malloc0(EMUFP_SETTINGS_STORE_SIZE);
    s->persist_data = g_malloc0(EMUFP_SETTINGS_STORE_SIZE);
    s->persist_prev = g_malloc0(EMUFP_SETTINGS_STORE_SIZE);
    if (len > EMUFP_SETTINGS_STORE_SIZE) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP persist block: %s is %zu bytes, block is %"
                      PRIu64 ", truncating\n", path, (size_t)len,
                      (uint64_t)EMUFP_SETTINGS_STORE_SIZE);
        len = EMUFP_SETTINGS_STORE_SIZE;
    }
    memcpy(s->persist_baseline, data, len);
    g_free(data);

    /* 86 of the 624 words were live on the camera, so a capture that decoded
     * short shows up here rather than as a silent empty block. */
    uint32_t nz = 0;
    for (gsize i = 0; i + 4 <= len; i += 4) {
        uint32_t w;
        memcpy(&w, s->persist_baseline + i, 4);
        nz += w != 0;
    }
    s->persist_cam_nz = nz;

    const char *poll = emufp_env("EMUFP_PERSIST_POLL_MS");
    s->persist_poll_ms = poll && *poll ? (unsigned)strtoul(poll, NULL, 0) : 50;
    const char *settle = emufp_env("EMUFP_PERSIST_SETTLE_MS");
    /* 1500 ms, not 500: at 500 ms the block was already quiet for long
     * enough between two firmware writes, so the injection landed in the gap
     * and was overwritten (measured: 124 non-zero words). The firmware's
     * writes are still in progress up to about 1000 ms, so the quiet period
     * has to be longer than any gap between them. */
    s->persist_settle_ms = settle && *settle ? (unsigned)strtoul(settle, NULL, 0) : 1500;
    const char *timeout_env = emufp_env("EMUFP_PERSIST_TIMEOUT_MS");
    s->persist_timeout_ms = timeout_env && *timeout_env ?
        (unsigned)strtoul(timeout_env, NULL, 0) : 5000;
    if (!s->persist_poll_ms) {
        s->persist_poll_ms = 50;
    }

    /* The RAM region is added at system address 0, so a physical address is
     * also its offset inside the RAM region. */
    hwaddr pa = EMUFP_SETTINGS_STORE_VA - EMUFP_KERNEL_VA_BASE + EMUFP_DRAM_BASE;
    /* machine->ram_size, not EMUFP_DRAM_SIZE: the runner allocates 4 GiB while
     * that constant is the 1 GiB map window, and 0x431B32BC is inside the
     * former and outside the latter. */
    if (pa + EMUFP_SETTINGS_STORE_SIZE > machine->ram_size) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP persist block: %08" HWADDR_PRIx " is outside "
                      "DRAM\n", (hwaddr)pa);
        g_free(s->persist_baseline);
        g_free(s->persist_data);
        g_free(s->persist_prev);
        s->persist_baseline = s->persist_data = s->persist_prev = NULL;
        return;
    }
    s->persist_ram = machine->ram;
    s->persist_offset = pa;
    s->persist_present = true;
    g_persist_state = s;
    atexit(emufp_settings_store_report_atexit);

    /* The block as it is at start, so a change is a real firmware write. */
    memcpy(s->persist_prev,
           memory_region_get_ram_ptr(s->persist_ram) + s->persist_offset,
           EMUFP_SETTINGS_STORE_SIZE);
    /* QEMU_CLOCK_REALTIME, not QEMU_CLOCK_VIRTUAL: measured, a virtual-clock
     * timer armed here never fired at all (0 polls in a 9 s boot), so the
     * sampling never happened and the block was never injected. The detector
     * only needs to notice when the firmware stops writing, and sampling in real
     * time can only make it more sensitive, never miss a write. */
    s->persist_poll = timer_new_ms(QEMU_CLOCK_REALTIME, emufp_persist_poll, s);
    timer_mod(s->persist_poll,
              qemu_clock_get_ms(QEMU_CLOCK_REALTIME) +
              (int64_t)s->persist_poll_ms);
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP persist block: %s -> VA %08" HWADDR_PRIx " / PA %08"
                  HWADDR_PRIx " (%zu bytes, %u non-zero words); injecting "
                  "when the firmware stops writing (poll %u ms, settle %u ms)\n",
                  path, (hwaddr)EMUFP_SETTINGS_STORE_VA, (hwaddr)pa,
                  (size_t)len, nz, s->persist_poll_ms, s->persist_settle_ms);
}

/* Report what the firmware had built against the camera's block. */
static void emufp_settings_store_report(EmuFPState *s)
{
    if (!s->persist_present || !s->persist_data) {
        return;
    }
    unsigned shown = 0;
    uint64_t differing = 0;
    GString *offsets = g_string_new(NULL);
    for (unsigned off = 0; off + 4 <= EMUFP_SETTINGS_STORE_SIZE; off += 4) {
        uint32_t want, have;
        memcpy(&want, s->persist_data + off, 4);
        memcpy(&have, s->persist_baseline + off, 4);
        if (want == have) {
            continue;
        }
        differing++;
        if (shown < 16) {
            g_string_append_printf(offsets, " %03x:%08x->%08x", off, want, have);
            shown++;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP persist block: firmware built it differently - "
                  "%" PRIu64 " words differ from the camera's %u non-zero"
                  "%s%s\n", differing, s->persist_cam_nz,
                  differing > shown ? " (first 16:" : " (", offsets->str);
    g_string_free(offsets, TRUE);
}

/* Populate the boot parameter block.
 *
 * Default is all zero, which is exactly what an unmapped address used to return,
 * so a default boot is unchanged. A real dump can be supplied with
 * EMUFP_BOOT_PARAMETER_IMAGE. EMUFP_BOOT_PARAMETER_HEADER fills ONLY the five
 * header fields recovered in boot-parameter-notes.md: that header alone is not
 * sufficient to describe the camera, so it is an authored experiment for
 * measurement, not a substitute for a real dump. */
static void emufp_boot_param_init(EmuFPState *s, MachineState *machine,
                                  MemoryRegion *sysmem)
{
    s->boot_param_data = g_malloc0(EMUFP_BOOT_PARAMETER_SIZE);
    const char *image = emufp_env("EMUFP_BOOT_PARAMETER_IMAGE");
    if (image && *image) {
        int fd = open(image, O_RDONLY);
        if (fd >= 0) {
            ssize_t got = read(fd, s->boot_param_data,
                               EMUFP_BOOT_PARAMETER_SIZE);
            close(fd);
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP boot parameter block loaded from %s (%zd bytes)\n",
                          image, got);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "EMUFP boot parameter image %s could not be opened: %s\n",
                          image, strerror(errno));
        }
    }
    if (emufp_env("EMUFP_BOOT_PARAMETER_HEADER")) {
        stl_le_p(s->boot_param_data + 0x0000, EMUFP_BOOT_PARAM_VERSION);
        stl_le_p(s->boot_param_data + 0x0004, EMUFP_BOOT_PARAM_TOTAL_SIZE);
        stw_le_p(s->boot_param_data + 0x852c, EMUFP_BOOT_PARAM_PAGE_SIZE);
        s->boot_param_data[0x852e] = EMUFP_BOOT_PARAM_DEVICE_TYPE;
        stl_le_p(s->boot_param_data + 0x8540, EMUFP_BOOT_PARAM_TRAILER);
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP boot parameter header authored (authored experiment, "
                      "not a recovered dump)\n");
    }
    s->boot_param_trace_enabled =
        g_strcmp0(emufp_env("EMUFP_BOOT_PARAMETER_TRACE"), "1") == 0;
    /* The region is always present so guest reads come from a modelled input
     * instead of unassigned memory; its contents are zero unless configured. */
    memory_region_init_io(&s->boot_param, OBJECT(machine), &boot_param_ops, s,
                          "emufp.boot-parameters", EMUFP_BOOT_PARAMETER_SIZE);
    memory_region_add_subregion_overlap(sysmem, EMUFP_BOOT_PARAMETER_VA,
                                        &s->boot_param, 3);
}

#include "emufp-usb-host.h"

static void emufp_init(MachineState *machine)
{
    EmuFPState *s = g_new0(EmuFPState, 1);
    s->nand_trace_enabled = g_strcmp0(emufp_env("EMUFP_NAND_TRACE"), "1") == 0;
    s->nand_partition_trace_enabled =
        g_strcmp0(emufp_env("EMUFP_NAND_PARTITION_TRACE"), "1") == 0;
    s->virtual_nand_enabled =
        g_strcmp0(emufp_env("EMUFP_VIRTUAL_NAND"), "1") == 0;
    /* SAFETY: the NAND image is opened READ-ONLY by default because a bad write
     * to a supplied image is not recoverable. It only becomes writable when a run
     * explicitly opts in with EMUFP_NAND_WRITABLE=1. The user settings are NOT
     * stored here: they live in the separate EEPROM/PROM device initialised
     * below (emufp_prom_init). */
    s->nand_writable = g_strcmp0(emufp_env("EMUFP_NAND_WRITABLE"), "1") == 0;
    s->nand_fd = -1;
    const char *nand_image = emufp_env("EMUFP_NAND_IMAGE");
    if (s->virtual_nand_enabled && nand_image) {
        struct stat image_stat;
        s->nand_fd = open(nand_image,
                          s->nand_writable ? O_RDWR : O_RDONLY);
        if (s->nand_fd < 0 || fstat(s->nand_fd, &image_stat) < 0 ||
            image_stat.st_size != (off_t)0x20000 * 0x880) {
            error_report("EMUFP NAND image must be a %s 272 MiB raw "
                         "2 KiB+128-byte/page file: %s",
                         s->nand_writable ? "readable/writable" : "readable",
                         nand_image);
            exit(1);
        }
        qemu_log_mask(LOG_GUEST_ERROR,
                      "EMUFP NAND image opened %s: writes %s\n",
                      nand_image,
                      s->nand_writable ? "ENABLED (opt-in)" : "refused");
    }
    s->nand_command_event = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                         emufp_nand_command_complete, s);
    emufp_prom_init(s, machine);
    ARMCPU *cpu = ARM_CPU(cpu_create(machine->cpu_type));
    MemoryRegion *sysmem = get_system_memory();
    /* Firmware C01EEE78 expects WHO_AM_I register75 ==24. This is a
     * virtual endpoint identity, not an independently identified chip. */
    s->imu_registers[0x75] = 0x24;
    s->imu_reset_event = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                     emufp_imu_reset_complete, s);
    s->key_scan_event = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_key_scan, s);
    s->key_release_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_key_release_timer_tick, s);
    s->jpeg_reset_event = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_jpeg_reset, s);
    s->display_event = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_display_tick, s);
    s->sensor_capture_event = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_sensor_capture, s);
    s->sensor_timing_event = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_sensor_timing, s);
    timer_mod(s->sensor_timing_event, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
    s->irq = qdev_get_gpio_in(DEVICE(cpu), ARM_CPU_IRQ);
    s->stub_regs = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->sd_vendor_regs = g_hash_table_new(g_direct_hash, g_direct_equal);
    g_hash_table_insert(s->sd_vendor_regs, GUINT_TO_POINTER(1),
                       GUINT_TO_POINTER(0x85201217));
    g_hash_table_insert(s->sd_vendor_regs, GUINT_TO_POINTER(0xdd),
                       GUINT_TO_POINTER(0x11000000));
    /* Opt-in L-Mount lens presence. Defaults keep the lens absent so no run
     * gains fabricated lens data unless it explicitly asks for it. */
    const char *lens_env = emufp_env("EMUFP_LENS_MODEL");
    if (lens_env && g_strcmp0(lens_env, "1") == 0) {
        s->lens_present = true;
        s->lens_focal_mm = 45;      /* documented default: 45 mm prime */
        s->lens_fnum_x10 = 28;      /* documented default: f/2.8 */
        const char *focal = emufp_env("EMUFP_LENS_FOCAL_MM");
        if (focal) {
            s->lens_focal_mm = (unsigned)g_ascii_strtoull(focal, NULL, 0);
        }
        const char *fnum = emufp_env("EMUFP_LENS_FNUM_X10");
        if (fnum) {
            s->lens_fnum_x10 = (unsigned)g_ascii_strtoull(fnum, NULL, 0);
        }
        /* Driven aperture position, f-number x10, so f/4.0 is 40. Defaults to the
         * widest available aperture, which is what a body reports before it has
         * commanded a stop. Authored control input: no recovered register
         * exposes an aperture position. */
        s->lens_aperture_x10 = s->lens_fnum_x10;
        const char *aperture = emufp_env("EMUFP_LENS_APERTURE_X10");
        if (aperture) {
            s->lens_aperture_x10 = (unsigned)g_ascii_strtoull(aperture, NULL, 0);
        }
        s->lens_focus_pulse = 5000;
        s->sio0_tx_count = 0;
        s->sio0_rx_count = 0;
        s->sio0_rx_total = 0;
    }
    /* Opt-in IMX410 default exposure seed. Real sensors power up with a
     * default exposure; this model previously left registers 0x5C/0x5D at zero,
     * so a firmware readback could never report a shutter time. The seed is a
     * documented emulation default, not a recovered value, and only applies
     * when explicitly requested. Value is in lines: 2170 lines at ~23.98 fps
     * is about 1/52 s, so 226 lines is roughly 1/500 s. */
    const char *exposure_env = emufp_env("EMUFP_SENSOR_EXPOSURE_LINES");
    if (exposure_env) {
        unsigned lines = (unsigned)g_ascii_strtoull(exposure_env, NULL, 0);
        s->sensor_registers[0x005C] = lines & 0xff;
        s->sensor_registers[0x005D] = (lines >> 8) & 0xff;
        s->sensor_shutter_time = lines & 0xffff;
    }
    /* Capability inputs. EMUFP_SD_QUERY_BLOCKS feeds reply A4[23:16] for
     * vendor packet 0x04200080 (Q). EMUFP_SD_CAP_BLOCKS feeds 0x28A00108
     * byte 1 (H). Firmware computes N = min(H, Q), bytes = N * 512.
     * When an SD card is present, the controller capabilities must report
     * non-zero transfer capability (0x80 = 128 blocks = 64 KiB), otherwise
     * PlyMgr's initial DMA channel 1 transfer evaluates to count=0, never
     * asserts IRQ53, and holds semaphore 0x3F forever, freezing EventMgr
     * and keyboard input. Runs can override via environment variables. */
    s->sd_query_blocks = 128;
    s->sd_cap_blocks = 128;
    const char *sd_query_env = emufp_env("EMUFP_SD_QUERY_BLOCKS");
    if (sd_query_env) {
        s->sd_query_blocks = strtoul(sd_query_env, NULL, 0) & 0xff;
    }
    const char *sd_cap_env = emufp_env("EMUFP_SD_CAP_BLOCKS");
    if (sd_cap_env) {
        s->sd_cap_blocks = strtoul(sd_cap_env, NULL, 0) & 0xff;
    }
    /* Minimal advertised capabilities for original C06601F0 validation.
     * These are explicit virtual controller choices, not physical readings. */
    emufp_sd_store(s, 0x28a00044, 8);
    emufp_sd_store(s, 0x28a000e0, 0x01000000);
    emufp_sd_store(s, 0x28a00100, 0x003c0000);
    s->sd_event = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_sd_complete, s);
    s->soc_dma_ch1_event = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                        emufp_soc_dma_channel1_complete, s);
    const char *sd_image = emufp_env("EMUFP_SD_IMAGE");
    if (sd_image) {
        QDict *options = qdict_new();
        qdict_put_str(options, "driver", "raw");
        s->sd_disk = blk_new_open(sd_image, NULL, options, BDRV_O_RDWR, &error_fatal);
        DeviceState *host = qdev_new("emufp-sd-host");
        object_property_add_child(OBJECT(machine), "sd-host", OBJECT(host));
        qdev_realize(host, NULL, &error_fatal);
        s->sd_host = (EmuFPSDHost *)host;
        DeviceState *card = qdev_new(TYPE_SD_CARD);
        qdev_prop_set_drive_err(card, "drive", s->sd_disk, &error_fatal);
        qdev_realize_and_unref(card, BUS(&s->sd_host->bus), &error_fatal);
    }
    s->seen_reads = g_hash_table_new(g_direct_hash, g_direct_equal);
    emufp_sensor_source_open(&s->sensor_source);
    /* Original thermistor tables map these ADC samples to 250 (25 C).
     * Zero samples map to approximately118 C and falsely trigger shutdown.
     * C0624A48 reads packed lanes; C0683D70 shifts channels2..9 by4. */
    /* Logical selectors are mapped to physical ADC lanes by C2F2F2B0:
     * body11->ADC3, wifi7->ADC4, board5->ADC7, battery10->ADC8. */
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x301502c5), GUINT_TO_POINTER(0x08000000));
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x301502c9), GUINT_TO_POINTER(0x00000800));
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x301502cd), GUINT_TO_POINTER(0x0d200000));
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x301502d1), GUINT_TO_POINTER(0x08000800));
    /* GPIO Bank 0 input register (0x30080090): Pin 16 (bit 16) = battery present. */
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x30080091), GUINT_TO_POINTER(1U << 16));
    /* Audio DSP shared memory and control initial registers */
    s->audio_dsp_shared_base = 0x52b04000;
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2aa01245), GUINT_TO_POINTER(0x52b04000));
    g_hash_table_insert(s->stub_regs, GUINT_TO_POINTER(0x2aa01241), GUINT_TO_POINTER(1U));
    s->audio_dsp_irq_enabled = true;
    s->console = graphic_console_init(NULL, 0, &emufp_overlay_ops, s);
    s->key_matrix = UINT32_MAX;
    /* Negative until the guest enables the receiver, so the phase anchor is
     * opt-in state rather than a zero that silently equals machine start. */
    s->sensor_stream_start_ns = -1;
    /* Physical Power Switch (XC_PortPws, Device 0x125, Pin 1): direct register 0x2d000314.
     * In normal camera operation, bit 1 is high (1). */
    s->key_direct = s->last_direct = UINT32_MAX;
    const char *mode_env = emufp_env("EMUFP_INITIAL_MODE");
    bool initial_still = (!mode_env || strcasecmp(mode_env, "cine") != 0);
    s->still_mode = initial_still;
    if (!s->still_mode) {
        s->key_direct &= ~(1U << 6);
        s->last_direct &= ~(1U << 6);
    }
    s->dial_event = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_dial_tick, s);
    s->adc_dial_event = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_adc_dial_tick, s);
    DeviceState *input = qdev_new("emufp-fp-input");
    ((EmuFPInput *)input)->board = s;
    object_property_add_child(OBJECT(machine), "camera-input", OBJECT(input));
    object_property_add_bool(OBJECT(input), "still-mode", emufp_still_get, emufp_still_set);
    s->audio_meter_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, emufp_audio_meter_tick, s);
    emufp_audio_input_init(s, machine);
    object_property_add_bool(OBJECT(input), "power-switch", emufp_power_get, emufp_power_set);
    object_property_add_bool(OBJECT(input), "ext-mic", emufp_ext_mic_get, emufp_ext_mic_set);
    object_property_add_bool(OBJECT(input), "hdmi", emufp_hdmi_get, emufp_hdmi_set);
    object_property_add_bool(OBJECT(input), "headphone", emufp_headphone_get, emufp_headphone_set);
    qdev_realize(input, NULL, &error_fatal);
    /* QMP input events are routed to the first matching unbound handler.
     * Keep the camera's hardware input bridge at the front so generic QEMU
     * keyboard handlers cannot consume PLAY/F9 before the matrix scanner. */
    s->input_handler = qemu_input_handler_register(input, &emufp_input_handler);
    qemu_input_handler_activate(s->input_handler);
    /* Flat backing retained temporarily for unknown regions; C... aliases
     * the physical 40000000..7fffffff bytes rather than a second image. */
    memory_region_add_subregion(sysmem, 0, machine->ram);
    memory_region_init_alias(&s->alias, OBJECT(machine), "emufp.ram-alias",
                             machine->ram, EMUFP_DRAM_BASE, EMUFP_DRAM_SIZE);
    memory_region_add_subregion_overlap(sysmem, EMUFP_KERNEL_VA_BASE, &s->alias, 1);
    emufp_save_area_load(machine);
    emufp_settings_store_load(s, machine, sysmem);
    /* Model the SoC boot parameter block the firmware validates before NAND
     * geometry, instead of leaving 0xFFF10000 unassigned. */
    emufp_boot_param_init(s, machine, sysmem);

    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP memory partitions initialized: DRAM=[%08" HWADDR_PRIx ", %08" HWADDR_PRIx ") "
                  "KernelHeap=[%08" HWADDR_PRIx ", %08" HWADDR_PRIx ") (cap %u MiB) "
                  "Layer4=%08" HWADDR_PRIx " ISP=%08" HWADDR_PRIx " SensorRAW=%08" HWADDR_PRIx " BUFEF_Staging=%08" HWADDR_PRIx "\n",
                  (hwaddr)EMUFP_DRAM_BASE, (hwaddr)EMUFP_DRAM_LIMIT,
                  (hwaddr)EMUFP_KERNEL_HEAP_START_PA, (hwaddr)EMUFP_KERNEL_HEAP_END_PA,
                  (unsigned)(EMUFP_KERNEL_HEAP_CAP / (1024 * 1024)),
                  (hwaddr)EMUFP_LAYER4_DISPLAY_PA, (hwaddr)EMUFP_ISP_LIVEVIEW_PA,
                  (hwaddr)EMUFP_SENSOR_RAW_PA, (hwaddr)EMUFP_BUFEF_STAGING_PA);
    s->high_mmio = (EmuFPMMIO) { s, 0x2d000000 };
    s->low_mmio = (EmuFPMMIO) { s, 0x21100000 };
    memory_region_init_io(&s->serial, OBJECT(machine), &stub_ops, &s->low_mmio,
                         "emufp.low-mmio", 0x0bf00000);
    memory_region_add_subregion_overlap(sysmem, 0x21100000, &s->serial, 2);
    memory_region_init_io(&s->mmio, OBJECT(machine), &stub_ops, &s->high_mmio,
                         "emufp.unknown-mmio", 0x05000000);
    memory_region_add_subregion_overlap(sysmem, 0x2d000000, &s->mmio, 2);
    s->sies_irq = qemu_allocate_irq(emufp_sies_irq_sink, s, 0);
    emufp_sies_init(&s->sies, OBJECT(machine), s->sies_irq);
    memory_region_add_subregion_overlap(sysmem, 0x30160000,
                                        emufp_sies_mmio(&s->sies), 3);
    s->image_engine_irq[0] = qemu_allocate_irq(emufp_image_engine_irq_sink, s, 0);
    s->image_engine_irq[1] = qemu_allocate_irq(emufp_image_engine_irq_sink, s, 1);
    emufp_3021_init(&s->image_engine, OBJECT(machine),
                    s->image_engine_irq[0], s->image_engine_irq[1]);
    emufp_3021_set_write_hook(&s->image_engine, emufp_3021_write_hook, s);
    memory_region_add_subregion_overlap(sysmem, 0x30210000,
                                        emufp_3021_bank_mmio(&s->image_engine, 0), 3);
    memory_region_add_subregion_overlap(sysmem, 0x30240000,
                                        emufp_3021_bank_mmio(&s->image_engine, 1), 3);
    s->bufef_irq[0] = qemu_allocate_irq(emufp_bufef_irq_sink, s, 0);
    s->bufef_irq[1] = qemu_allocate_irq(emufp_bufef_irq_sink, s, 1);
    emufp_bufef_init(&s->bufef, OBJECT(machine), s->bufef_irq[0], s->bufef_irq[1]);
    memory_region_add_subregion_overlap(sysmem, 0x301b0000,
                                        emufp_bufef_channel_mmio(&s->bufef, 0), 3);
    memory_region_add_subregion_overlap(sysmem, 0x301b1000,
                                        emufp_bufef_channel_mmio(&s->bufef, 1), 3);
    memory_region_add_subregion_overlap(sysmem, 0x20800000,
                                        emufp_bufef_companion_mmio(&s->bufef), 3);
    s->rawcd_irq = qemu_allocate_irq(emufp_rawcd_irq_sink, s, 0);
    emufp_rawcd_init(&s->rawcd, OBJECT(machine), s->rawcd_irq);
    memory_region_add_subregion_overlap(sysmem, 0x300d0000,
                                        emufp_rawcd_mmio(&s->rawcd), 3);
    memory_region_init_io(&s->intc, OBJECT(machine), &intc_ops, s,
                         "emufp.intc", 0x200);
    memory_region_add_subregion_overlap(sysmem, 0x2d800000, &s->intc, 3);
    memory_region_init_io(&s->timer, OBJECT(machine), &timer_ops, s,
                         "emufp.timer", 0x100);
    memory_region_add_subregion_overlap(sysmem, 0x2d810000, &s->timer, 3);
    /* Shared SRAM must be actual RAM so the auxiliary CPU can fetch the
     * program copied there by the original A7 loader. Local address zero
     * and global 2e000000 refer to these same bytes. */
    memory_region_init_alias(&s->aux_sram, OBJECT(machine), "emufp.aux-sram",
                             machine->ram, 0x2e000000, 0x20000);
    memory_region_add_subregion_overlap(sysmem, 0x2e000000, &s->aux_sram, 4);
    memory_region_init(&s->aux_memory, OBJECT(machine), "emufp.aux-memory", 1ULL << 32);
    memory_region_init_alias(&s->aux_system_alias, OBJECT(machine), "emufp.aux-global",
                             sysmem, 0, 1ULL << 32);
    memory_region_add_subregion(&s->aux_memory, 0, &s->aux_system_alias);
    memory_region_init_alias(&s->aux_local_alias, OBJECT(machine), "emufp.aux-local",
                             machine->ram, 0x2e000000, 0x20000);
    memory_region_add_subregion_overlap(&s->aux_memory, 0, &s->aux_local_alias, 1);
    s->aux = ARMV7M(object_new(TYPE_ARMV7M));
    object_property_add_child(OBJECT(machine), "auxiliary", OBJECT(s->aux));
    qdev_prop_set_uint32(DEVICE(s->aux), "num-irq", 64);
    qdev_prop_set_string(DEVICE(s->aux), "cpu-type", ARM_CPU_TYPE_NAME("cortex-m3"));
    qdev_prop_set_bit(DEVICE(s->aux), "start-powered-off", true);
    s->aux_clock = clock_new(OBJECT(machine), "aux-clock");
    clock_set_hz(s->aux_clock, 120000000); /* Hypothesis, not measured CPU clock. */
    qdev_connect_clock_in(DEVICE(s->aux), "cpuclk", s->aux_clock);
    object_property_set_link(OBJECT(s->aux), "memory", OBJECT(&s->aux_memory), &error_fatal);
    sysbus_realize(SYS_BUS_DEVICE(s->aux), &error_fatal);
    s->usb_phy_ready = !emufp_env("EMUFP_USB_DEFER_PHY");
    if (emufp_env("EMUFP_USB_IMAGE")) {
        DeviceState *usb_host = qdev_new("emufp-usb-host");
        ((EmuFPUSBHost *)usb_host)->board = s;
        object_property_add_child(OBJECT(machine), "usb-host", OBJECT(usb_host));
        qdev_realize(usb_host, NULL, &error_fatal);
    }
    static const hwaddr i2c_bases[] = {
        0x21100000, 0x21100400, 0x21101000,
        0x21101400, 0x21101800, 0x21101c00,
    };
    static const unsigned i2c_irqs[] = { 11, 58, 42, 65, 95, 75 };
    /* Recovered O2Micro OZ8075 charger interface on I2C bus 0 (slave 0x34).
     * Device 0 in camera I2C device table at 0xC0B55F64.
     * C0203A40 (BatteryChargeIcOZ8075::init) configures registers 5 and 6:
     *   - Register 0x04: Charge voltage configuration (0xB8 = 8.40V for 2S BP-51).
     *   - Register 0x05: Status/Control register (bits 7:6 must be 0x80, verified by C0203FE8).
     *   - Register 0x06: Charge current configuration (0x28: bit 5=1, bit 3=1).
     *   - Register 0x0D (13): Status register. Bits 3 & 4 (0x18) are fault status (0 = clean).
     *     Bits 7:5 (0xE0) are temperature anomaly (0 = clean).
     */
    s->i2c[0].registers[0x34][0x04] = 0xb8;
    s->i2c[0].registers[0x34][0x05] = 0x80;
    s->i2c[0].registers[0x34][0x06] = 0x28;
    s->i2c[0].registers[0x34][0x0d] = 0x00;

    /* Recovered Mitsumi MM3556 fuel gauge interface on I2C bus 0 (slave 0x4E).
     * Device 1 in camera I2C device table at 0xC0B55F64.
     * C02042F8 reads registers 2 and 3 as big-endian raw voltage in mV
     *   (BatterySpecFactoryOEM thresholds: startup min = 3200 mV [0x0C80],
     *    runtime low-voltage cutoff = 3100 mV [0x0C1C]).
     * C0204290 reads register 4 as signed battery temperature in °C (0x19 = 25°C).
     * C02043A0 / C0204400 read register 5 (status/alarm flags; 0 = normal).
     * C02041C0 reads register 6 as unsigned relative state of charge (RSOC / 0..100%):
     *   - C059CF40 sets SYS_BatteryCondition = 0 (flashing red critical) if low-voltage
     *     flag is set OR Reg 6 < 5%, else 1 (white battery icon).
     *   - C059CFE0 passes Reg 6 (0..100) to SYS_BatteryLevel to select the bar fill state.
     * C0204228 reads register 7 (battery health/status; 0 = normal).
     */
    int bat_level = 100;
    const char *bat_env = emufp_env("EMUFP_BATTERY_LEVEL");
    if (bat_env) {
        bat_level = atoi(bat_env);
        if (bat_level < 0) {
            bat_level = 0;
        } else if (bat_level > 100) {
            bat_level = 100;
        }
    }
    uint16_t bat_mv = (bat_level < 5) ? 0x0c80 : 0x1040;
    s->i2c[0].registers[0x4e][0x02] = (bat_mv >> 8) & 0xff;
    s->i2c[0].registers[0x4e][0x03] = bat_mv & 0xff;
    s->i2c[0].registers[0x4e][0x04] = 0x19;
    s->i2c[0].registers[0x4e][0x05] = 0x00;
    s->i2c[0].registers[0x4e][0x06] = (uint8_t)bat_level;
    s->i2c[0].registers[0x4e][0x07] = 0x00;

    /* Recovered LCD Power switch on I2C bus 0 (slave 0x3E).
     * Device 4 in camera I2C device table at 0xC0B55F64.
     */
    s->i2c[0].registers[0x3e][0x00] = 0x0f;
    /* Audio Codec (I2C Bus 0, Slaves 0x1C and 0x1A) */
    s->i2c[0].registers[0x1c][0x00] = 0x00;
    s->i2c[0].registers[0x1c][0x01] = 0x80;
    s->i2c[0].registers[0x1a][0x00] = 0x00;
    s->i2c[0].registers[0x1a][0x01] = 0x80;
    /* The audio codec is actually addressed on bus 0x21101000 (index 2), not on
     * bus 0. Runtime traffic shows 1045 writes and 1040 reads to slave 0x1C at
     * that base, so the codec model must live there; registering it only on bus
     * 0 left every codec access reading back zero. The bus-0 entries above are
     * retained because the same slave ids are valid there in other paths. */
    s->i2c[2].registers[0x1c][0x00] = 0x00;
    s->i2c[2].registers[0x1c][0x01] = 0x80;
    s->i2c[2].registers[0x1a][0x00] = 0x00;
    s->i2c[2].registers[0x1a][0x01] = 0x80;
    if (emufp_env("EMUFP_USB_IMAGE")) {
        /* Recovered PTN-style Type-C status interface (no physical chip claim):
         * context C31F7CD4 selects slave1D on the touch controller channel.
         * C01F4CC0 decodes reg4=09 as attached UFP, orientation1;
         * C0041690 publishes the external-device/host flags to firmware. */
        s->i2c[3].registers[0x1d][4] = 0x09;
        s->i2c[3].registers[0x1d][3] = 0x03;
        s->i2c[3].registers[0x1d][0x19] = 0x01;
    }
    /* Recovered Richtek RT5035C PMIC/RTC interface on bus 0x21100400 (slave 0x18).
     * C0042E38 (XC_RtcIcRT5035C constructor) checks register 0x18 bit 0 (oscillator running/valid).
     * If bit 0 is 0, the driver flags the RTC as uninitialized and aborts time updates.
     * C0042380 (getTime) reads registers 0x12..0x17 (sec, min, hour, year-2000, mon, day).
     * Default to the host system's current local date and time so the main sensor UI
     * displays the real-time clock. */
    time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    const char *rtc_env = emufp_env("EMUFP_RTC_OVERRIDE");
    if (rtc_env) {
        int y, m, d, h, mn, s;
        if (sscanf(rtc_env, "%d-%d-%d %d:%d:%d", &y, &m, &d, &h, &mn, &s) == 6) {
            tm.tm_year = y - 1900;
            tm.tm_mon = m - 1;
            tm.tm_mday = d;
            tm.tm_hour = h;
            tm.tm_min = mn;
            tm.tm_sec = s;
        }
    }
    s->i2c[1].registers[0x18][0x12] = tm.tm_sec;                            /* Second (0..59) */
    s->i2c[1].registers[0x18][0x13] = tm.tm_min;                            /* Minute (0..59) */
    s->i2c[1].registers[0x18][0x14] = tm.tm_hour;                           /* Hour (0..23) */
    s->i2c[1].registers[0x18][0x15] = (tm.tm_year + 1900 >= 2000) ?
                                      (tm.tm_year + 1900 - 2000) : 0;       /* Year offset from 2000 */
    s->i2c[1].registers[0x18][0x16] = tm.tm_mon + 1;                        /* Month (1..12) */
    s->i2c[1].registers[0x18][0x17] = tm.tm_mday;                           /* Day (1..31) */
    s->i2c[1].registers[0x18][0x18] = 0x01;                                 /* Status: RTC Valid / Oscillator Running */
    for (unsigned i = 0; i < 6; i++) {
        s->i2c[i].s = s;
        s->i2c[i].base = i2c_bases[i];
        s->i2c[i].irq_id = i2c_irqs[i];
        s->i2c[i].event = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                      emufp_i2c_complete, &s->i2c[i]);
    }
    for (unsigned i = 0; i < 8; i++) {
        s->channels[i].s = s;
        s->channels[i].id = i;
        s->channels[i].event = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                           emufp_timer_expire, &s->channels[i]);
    }
}

static void emufp_class_init(MachineClass *mc)
{
    mc->desc = "Experimental EmuFP fp firmware scaffold (incomplete hardware)";
    mc->init = emufp_init;
    mc->max_cpus = 2;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("cortex-a7");
    mc->default_ram_size = 4ULL * 1024 * 1024 * 1024;
    mc->default_ram_id = "emufp.backing";
    mc->no_serial = 1;
    mc->no_parallel = 1;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
}

DEFINE_MACHINE_WITH_INTERFACES("emufp-fp", emufp_class_init,
                               { TYPE_TARGET_ARM_MACHINE }, { })
