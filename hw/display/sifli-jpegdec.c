/*
 * SF32LB58X standalone JPEGDEC and pipelined RGB565 postprocessor.
 * Register definitions: SiFli SDK drivers/cmsis/sf32lb58x/jpegdec.h.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "qemu/bswap.h"
#include "trace.h"
#include "qemu/module.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include <turbojpeg.h>

#define TYPE_SIFLI_JPEGDEC "sifli-jpegdec"
OBJECT_DECLARE_SIMPLE_TYPE(SifliJpegDecState, SIFLI_JPEGDEC)

#define DEC_EN       BIT(0)
#define IRQ_DIS      BIT(4)
#define IRQ_PENDING  BIT(8)
#define DEC_READY    BIT(12)
#define DEC_ERROR    BIT(16)
#define PP_PIPELINE  BIT(1)
#define HEADER_LIMIT (128 * 1024)

struct SifliJpegDecState {
    SysBusDevice parent_obj;
    MemoryRegion mmio;
    qemu_irq irq;
    uint32_t reg[101];
};

/**
 * @brief Check the scan offset against a baseline JPEG header.
 *
 * The SDK programs the aligned entropy stream, not the SOI. Only accept
 * contiguous baseline images whose first scan starts at that exact byte.
 * Walking marker lengths also skips thumbnails inside EXIF segments.
 */
static bool header_matches(const uint8_t *p, size_t n)
{
    bool baseline = false;
    size_t i = 2;

    if (n < 4 || p[0] != 0xff || p[1] != 0xd8) {
        return false;
    }
    while (i + 4 <= n && p[i] == 0xff) {
        unsigned marker = p[i + 1];
        unsigned len = lduw_be_p(p + i + 2);

        if (len < 2 || len > n - i - 2) {
            return false;
        }
        i += 2 + len;
        if (marker == 0xc0) {
            baseline = true;
        } else if (marker == 0xda) {
            return baseline && i == n;
        }
    }
    return false;
}

/**
 * @brief Locate the JPEG header without probing device registers.
 *
 * The input buffer has HEADER_LIMIT bytes of headroom before SWREG12.
 * Bound the lookback, including on malformed streams, and never read MMIO.
 */
static bool find_header(uint8_t *buf, uint32_t src, unsigned scan,
                        unsigned *start)
{
    unsigned lo = HEADER_LIMIT, cursor = scan;
    unsigned candidates = 0;
    MemTxAttrs attrs = { .memory = true };

    for (;;) {
        while (cursor > lo) {
            cursor--;
            if (buf[cursor] != 0xff || buf[cursor + 1] != 0xd8) {
                continue;
            }
            if (++candidates > 64) {
                return false;
            }
            if (header_matches(buf + cursor, scan - cursor)) {
                *start = cursor;
                return true;
            }
        }
        if (!src || !lo) {
            return false;
        }
        unsigned n = MIN(lo, ((src - 1) & 4095) + 1);
        src -= n;
        lo -= n;
        if (address_space_read(&address_space_memory, src, attrs,
                               buf + lo, n) != MEMTX_OK) {
            return false;
        }
    }
}

static bool jpegdec_run(SifliJpegDecState *s)
{
    uint32_t *r = s->reg;
    uint32_t len = r[6] & 0xffffff, src = r[12], dst = r[66];
    unsigned bit = r[5] >> 26;
    unsigned w = ((r[85] >> 4) & 2047) | ((r[71] >> 30) << 11);
    unsigned h = ((r[85] >> 15) & 2047) | ((r[70] >> 30) << 11);
    unsigned pitch = r[92] & 0x1fff;
    MemTxAttrs attrs = { .memory = true };
    g_autofree uint8_t *input = NULL;
    g_autofree uint8_t *yuv = NULL;
    uint8_t *planes[3];
    int strides[3];
    unsigned dx, dy;
    hwaddr xlat, avail, span;
    MemoryRegion *mr;
    int a = (r[69] >> 8) & 1023, b = r[70] & 1023;
    int c = (r[70] >> 10) & 1023, d = (r[70] >> 20) & 1023;
    int e = r[71] & 1023;
    int black = (r[79] & BIT(29)) ? 0 : 16;
    g_autofree uint8_t *row = NULL;
    int iw, ih, subsamp, color;
    unsigned start, x, y;
    tjhandle dec;
    bool ok;

    /* No scaling, tiled output or standalone YUV DMA in this model. */
    if ((r[3] >> 28) != 3 || (r[3] & BIT(24)) || (r[85] & BIT(3)) ||
        ((r[85] >> 26) & 7) || ((r[71] >> 18) & 7) ||
        !(r[60] & PP_PIPELINE) || (bit & 7) || len <= bit / 8 ||
        !w || !h || w > 4096 || h > 4096 || pitch < w ||
        r[82] != 0xf800f800 || r[83] != 0x07e007e0 || r[84] != 0x001f001f ||
        (uint64_t)src + len > (1ULL << 32) ||
        (uint64_t)dst + 2 * pitch * h > (1ULL << 32)) {
        return false;
    }
    /* Reject a truncated framebuffer before writing even the first row. */
    span = 2 * ((h - 1) * pitch + w);
    avail = span;
    mr = address_space_translate(&address_space_memory, dst, &xlat, &avail,
                                 true, attrs);
    if (!memory_region_is_ram(mr) || memory_region_is_rom(mr) || avail < span) {
        return false;
    }
    input = g_malloc(HEADER_LIMIT + len);
    if (address_space_read(&address_space_memory, src, attrs,
                           input + HEADER_LIMIT, len) != MEMTX_OK) {
        return false;
    }
    if (!find_header(input, src, HEADER_LIMIT + bit / 8, &start)) {
        return false;
    }
    len = HEADER_LIMIT + len - start;
    dec = tjInitDecompress();
    if (!dec) {
        return false;
    }
    ok = tjDecompressHeader3(dec, input + start, len, &iw, &ih, &subsamp,
                             &color) == 0 && iw > 0 && ih > 0 &&
         (unsigned)iw <= w && (unsigned)ih <= h &&
         w - iw < 16 && h - ih < 16;
    ok = ok && color == TJCS_YCbCr && subsamp >= 0 && subsamp < TJ_NUMSAMP;
    if (ok) {
        size_t luma, chroma;

        dx = tjMCUWidth[subsamp] / 8;
        dy = tjMCUHeight[subsamp] / 8;
        strides[0] = tjPlaneWidth(0, iw, subsamp);
        strides[1] = strides[2] = tjPlaneWidth(1, iw, subsamp);
        luma = strides[0] * tjPlaneHeight(0, ih, subsamp);
        chroma = strides[1] * tjPlaneHeight(1, ih, subsamp);
        yuv = g_malloc(luma + 2 * chroma);
        planes[0] = yuv;
        planes[1] = yuv + luma;
        planes[2] = planes[1] + chroma;
        ok = tjDecompressToYUVPlanes(dec, input + start, len, planes, iw,
                                     strides, ih, TJFLAG_STOPONWARNING) == 0;
    }
    tjDestroy(dec);
    if (!ok) {
        return false;
    }
    row = g_malloc(w * 2);
    for (y = 0; y < h; y++) {
        unsigned sy = MIN(y, (unsigned)ih - 1);

        /*
         * SWREG69..71 contain the PP's Q8 YCbCr matrix. The SDK selects
         * limited range even for JPEG, unlike a host JPEG-to-RGB decode.
         */
        for (x = 0; x < w; x++) {
            unsigned sx = MIN(x, (unsigned)iw - 1);
            unsigned uv = (sy / dy) * strides[1] + sx / dx;
            int u = planes[1][uv] - 128;
            int v = planes[2][uv] - 128;
            int lum = a * MAX(0, planes[0][sy * strides[0] + sx] - black);
            unsigned red = CLAMP((lum + b * v) >> 8, 0, 255);
            unsigned green = CLAMP((lum - c * v - d * u) >> 8, 0, 255);
            unsigned blue = CLAMP((lum + e * u) >> 8, 0, 255);

            stw_le_p(row + 2 * x, ((red & 0xf8) << 8) |
                     ((green & 0xfc) << 3) | (blue >> 3));
        }
        if (address_space_write(&address_space_memory, dst + 2 * pitch * y,
                                attrs, row, w * 2) != MEMTX_OK) {
            return false;
        }
    }
    r[12] = src + (r[6] & 0xffffff);
    return true;
}

static uint64_t jpegdec_read(void *opaque, hwaddr addr, unsigned size)
{
    SifliJpegDecState *s = opaque;
    return addr / 4 < ARRAY_SIZE(s->reg) ? s->reg[addr / 4] : 0;
}

static void jpegdec_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    SifliJpegDecState *s = opaque;
    uint32_t *r = s->reg;
    unsigned i = addr / 4;

    if (i >= ARRAY_SIZE(s->reg)) {
        return;
    }
    if (i != 1) {
        r[i] = val;
        return;
    }
    /* The ISR acknowledges the interrupt before the codec reads status. */
    r[1] = val & ~(DEC_EN | IRQ_PENDING);
    if (val & DEC_EN) {
        uint32_t src = r[12];
        bool ok = jpegdec_run(s);

        trace_sifli_jpegdec_run(src, r[6], r[66], r[85], ok);
        r[1] = (val & IRQ_DIS) | IRQ_PENDING | (ok ? DEC_READY : DEC_ERROR);
        r[60] |= ok ? DEC_READY : BIT(13);
    }
    qemu_set_irq(s->irq, (r[1] & (IRQ_PENDING | IRQ_DIS)) == IRQ_PENDING);
}

static const MemoryRegionOps jpegdec_ops = {
    .read = jpegdec_read,
    .write = jpegdec_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void jpegdec_reset(DeviceState *dev)
{
    SifliJpegDecState *s = SIFLI_JPEGDEC(dev);
    memset(s->reg, 0, sizeof(s->reg));
    qemu_irq_lower(s->irq);
}

static void jpegdec_init(Object *obj)
{
    SifliJpegDecState *s = SIFLI_JPEGDEC(obj);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    memory_region_init_io(&s->mmio, obj, &jpegdec_ops, s,
                          TYPE_SIFLI_JPEGDEC, 0x400);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->mmio);
}

static void jpegdec_class_init(ObjectClass *klass, const void *data)
{
    device_class_set_legacy_reset(DEVICE_CLASS(klass), jpegdec_reset);
}

static const TypeInfo jpegdec_info = {
    .name = TYPE_SIFLI_JPEGDEC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SifliJpegDecState),
    .instance_init = jpegdec_init,
    .class_init = jpegdec_class_init,
};

static void jpegdec_register_types(void)
{
    type_register_static(&jpegdec_info);
}

type_init(jpegdec_register_types)
