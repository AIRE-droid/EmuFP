/* Experimental raw Bayer source, GPL-2.0-or-later.
 * Host file transport only. No invented sensor chip registers or DMA addresses.
 */
typedef struct EmuFPSensorSource {
    GMappedFile *mapping;
    const uint8_t *bytes;
    uint32_t width, height, bits, count, stride, cfa;
    uint32_t black[4], white, active[4], orientation;
    uint32_t frame;
    uint32_t captured_frame;
    uint64_t frames_copied;
} EmuFPSensorSource;

static void emufp_sensor_source_open(EmuFPSensorSource *source)
{
    const char *path = getenv("EMUFP_SENSOR_STREAM");
    if (!path || !*path) {
        if (g_file_test("emufp-fp-emulation/SENSOR_SIMULATION/.cache/sensor-stream.sraw", G_FILE_TEST_EXISTS)) {
            path = "emufp-fp-emulation/SENSOR_SIMULATION/.cache/sensor-stream.sraw";
        } else if (g_file_test("SENSOR_SIMULATION/.cache/sensor-stream.sraw", G_FILE_TEST_EXISTS)) {
            path = "SENSOR_SIMULATION/.cache/sensor-stream.sraw";
        } else if (g_file_test("../SENSOR_SIMULATION/.cache/sensor-stream.sraw", G_FILE_TEST_EXISTS)) {
            path = "../SENSOR_SIMULATION/.cache/sensor-stream.sraw";
        } else if (g_file_test("../../SENSOR_SIMULATION/.cache/sensor-stream.sraw", G_FILE_TEST_EXISTS)) {
            path = "../../SENSOR_SIMULATION/.cache/sensor-stream.sraw";
        }
    }
    if (!path || !*path) { return; }
    GError *error = NULL;
    source->mapping = g_mapped_file_new(path, false, &error);
    if (!source->mapping) {
        error_report("Cannot open EmuFP raw source: %s", error->message);
        g_error_free(error);
        exit(1);
    }
    size_t length = g_mapped_file_get_length(source->mapping);
    source->bytes = (const uint8_t *)g_mapped_file_get_contents(source->mapping);
    const uint8_t *b = source->bytes;
    if (length < 80 || memcmp(b, "SIGRAW1\0", 8)) {
        error_report("EmuFP raw source requires an 80-byte SIGRAW1 header");
        exit(1);
    }
    source->width = ldl_le_p(b + 8);
    source->height = ldl_le_p(b + 12);
    source->bits = ldl_le_p(b + 16);
    source->count = ldl_le_p(b + 20);
    source->stride = ldl_le_p(b + 24);
    source->cfa = ldl_le_p(b + 28);
    for (unsigned i = 0; i < 4; i++) {
        source->black[i] = ldl_le_p(b + 32 + i * 4);
        source->active[i] = ldl_le_p(b + 52 + i * 4);
    }
    source->white = ldl_le_p(b + 48);
    source->orientation = ldl_le_p(b + 68);
    if (!source->width || !source->height || source->width > 8192 ||
        source->height > 8192 || source->bits < 8 || source->bits > 16 ||
        !source->count || source->stride != (uint64_t)source->width * source->height * 2 ||
        (uint64_t)source->count * source->stride != length - 80 ||
        source->active[0] >= source->active[2] || source->active[1] >= source->active[3] ||
        source->active[2] > source->height || source->active[3] > source->width) {
        error_report("Invalid EmuFP raw source geometry, precision or frame payload");
        exit(1);
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "EMUFP sensor source loaded %ux%u bits=%u frames=%u CFA=%08x; guest DMA required\n",
                  source->width, source->height, source->bits, source->count, source->cfa);
}

/* Experimental MSB-first RAW12 packing. Hardware bit order is not yet proven.
 * Geometry must match exactly; no scaling, cropping or synthetic frame padding. */
static bool emufp_sensor_source_copy(EmuFPSensorSource *source, hwaddr destination,
                                     unsigned height, unsigned pitch, unsigned format)
{
    unsigned code = format & 7;
    const char *adapt_env = getenv("EMUFP_SENSOR_ADAPT_READOUT");
    bool adaptive = (!adapt_env || strcmp(adapt_env, "0") != 0) && code == 3;
    unsigned width = adaptive ? pitch : source->width;
    if (!source->mapping || source->width % 2 || !height || !pitch ||
        width > 8192 || height > 8192 || width % 2 ||
        (!adaptive && ((source->bits != 12 && source->bits != 14) || code != 0 ||
                       height != source->height || pitch != source->width * 3 / 2)) ||
        destination < 0x40000000ULL ||
        destination + (uint64_t)pitch * height > 0x80000000ULL) {
        return false;
    }
    const uint8_t *frame = source->bytes + 80 + (uint64_t)source->frame * source->stride;
    uint8_t *row = g_malloc(pitch);
    unsigned crop_width = source->width, crop_height = source->height;
    if ((uint64_t)crop_width * height > (uint64_t)crop_height * width) {
        crop_width = ((uint64_t)crop_height * width / height) & ~1U;
    } else {
        crop_height = ((uint64_t)crop_width * height / width) & ~1U;
    }
    unsigned left = ((source->width - crop_width) / 2) & ~1U;
    unsigned top = ((source->height - crop_height) / 2) & ~1U;
    for (unsigned y = 0; y < height; y++) {
        if (adaptive) {
            unsigned sy = top + (((uint64_t)(y / 2) * (crop_height / 2) / ((height + 1) / 2)) * 2) + (y & 1);
            for (unsigned x = 0; x < width; x++) {
                unsigned sx = left + (((uint64_t)(x / 2) * (crop_width / 2) / (width / 2)) * 2) + (x & 1);
                unsigned value = lduw_le_p(frame + ((uint64_t)sy * source->width + sx) * 2);
                row[x] = source->bits > 8 ? value >> (source->bits - 8) : value;
            }
        } else {
          for (unsigned x = 0; x < source->width; x += 2) {
            const uint8_t *samples = frame + ((uint64_t)y * source->width + x) * 2;
            unsigned a = lduw_le_p(samples), b = lduw_le_p(samples + 2);
            row[x * 3 / 2] = a >> 4;
            row[x * 3 / 2 + 1] = (a << 4) | (b >> 8);
            row[x * 3 / 2 + 2] = b;
          }
        }
        cpu_physical_memory_write(destination + (uint64_t)y * pitch,
                                  row, pitch);
    }
    g_free(row);
    source->captured_frame = source->frame;
    source->frame = (source->frame + 1) % source->count;
    source->frames_copied++;
    return true;
}
