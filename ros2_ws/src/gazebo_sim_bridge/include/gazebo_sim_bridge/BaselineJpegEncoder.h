#pragma once

// ITU-T T.81 baseline JPEG encoder for GZ_CAMERA_FRAME (MJPG).
// Uses SIMD-accelerated libjpeg/libjpeg-turbo (4:2:0 JFIF baseline, zero per-frame
// output allocations) when GAZEBO_SIM_HAVE_LIBJPEG is enabled at compile time, and
// preserves a zero-dependency pure-C++ 4:4:4 Annex K fallback otherwise.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#if defined(GAZEBO_SIM_HAVE_LIBJPEG)
#include <csetjmp>
#include <cstdio>
#include <jpeglib.h>
#endif

namespace gazebo_sim_bridge
{

class BaselineJpegEncoder
{
public:
    enum class PixelLayout
    {
        Rgb8,
        Bgr8,
        Rgba8,
        Gray8,
    };

    static bool encodeInto(const uint8_t *pixels, uint32_t width, uint32_t height, std::vector<uint8_t> &out,
                           PixelLayout layout = PixelLayout::Rgb8, int quality = 80, double exposure_gain = 1.0)
    {
        out.clear();
        if (!pixels || width == 0u || height == 0u || width > 8192u || height > 8192u) return false;
        const int    q    = std::clamp(quality, 1, 100);
        const double gain = std::clamp(exposure_gain, 0.05, 8.0);
#if defined(GAZEBO_SIM_HAVE_LIBJPEG)
        return encodeIntoLibjpeg(pixels, width, height, out, layout, q, gain);
#else
        return encodeIntoFallback(pixels, width, height, out, layout, q, gain);
#endif
    }

    static bool encodeIntoFallback(const uint8_t *pixels, uint32_t width, uint32_t height, std::vector<uint8_t> &out,
                                   PixelLayout layout = PixelLayout::Rgb8, int quality = 80,
                                   double exposure_gain = 1.0)
    {
        out.clear();
        if (!pixels || width == 0u || height == 0u || width > 8192u || height > 8192u) return false;
        const int    q    = std::clamp(quality, 1, 100);
        const double gain = std::clamp(exposure_gain, 0.05, 8.0);

        std::array<uint8_t, 64> qy{};
        std::array<uint8_t, 64> qc{};
        std::array<float, 64>   inv_qy{};
        std::array<float, 64>   inv_qc{};
        buildQuantTables(q, qy, qc, inv_qy, inv_qc);

        const std::size_t min_cap = static_cast<std::size_t>(width) * height / 2u + 1024u;
        if (out.capacity() < min_cap) out.reserve(min_cap);

        // SOI + APP0 (JFIF 1.01)
        putMarker(out, 0xD8u);
        putMarker(out, 0xE0u);
        putU16Be(out, 16u);
        out.insert(out.end(), {'J', 'F', 'I', 'F', 0x00u, 1u, 1u, 0u, 0u, 1u, 0u, 1u, 0u, 0u});

        // DQT (luma id=0, chroma id=1)
        writeDqt(out, 0u, qy);
        writeDqt(out, 1u, qc);

        // SOF0: 8-bit precision, 3 components (Y/Cb/Cr), 1x1 sampling (4:4:4)
        putMarker(out, 0xC0u);
        putU16Be(out, 17u);
        out.push_back(8u);
        putU16Be(out, static_cast<uint16_t>(height));
        putU16Be(out, static_cast<uint16_t>(width));
        out.push_back(3u);
        out.insert(out.end(), {1u, 0x11u, 0u});
        out.insert(out.end(), {2u, 0x11u, 1u});
        out.insert(out.end(), {3u, 0x11u, 1u});

        // DHT (standard Annex K DC/AC luma & chroma tables)
        writeDht(out, 0x00u, kDcLumaBits, kDcLumaVals);
        writeDht(out, 0x10u, kAcLumaBits, kAcLumaVals);
        writeDht(out, 0x01u, kDcChromaBits, kDcChromaVals);
        writeDht(out, 0x11u, kAcChromaBits, kAcChromaVals);

        // SOS
        putMarker(out, 0xDAu);
        putU16Be(out, 12u);
        out.push_back(3u);
        out.insert(out.end(), {1u, 0x00u});
        out.insert(out.end(), {2u, 0x11u});
        out.insert(out.end(), {3u, 0x11u});
        out.insert(out.end(), {0u, 63u, 0u});

        const auto &huff = huffTables();

        BitWriter bw{out};
        int       prev_dc_y = 0, prev_dc_cb = 0, prev_dc_cr = 0;

        float by[64], bcb[64], bcr[64];
        const std::size_t stride = static_cast<std::size_t>(width) * bytesPerPixel(layout);

        for (uint32_t mcu_y = 0; mcu_y < height; mcu_y += 8u)
        {
            for (uint32_t mcu_x = 0; mcu_x < width; mcu_x += 8u)
            {
                for (uint32_t r = 0; r < 8u; ++r)
                {
                    const uint32_t sy  = std::min(mcu_y + r, height - 1u);
                    const uint8_t *row = pixels + static_cast<std::size_t>(sy) * stride;
                    for (uint32_t c = 0; c < 8u; ++c)
                    {
                        const uint32_t sx = std::min(mcu_x + c, width - 1u);
                        float          rf = 0.0f, gf = 0.0f, bf = 0.0f;
                        readRgb(row, sx, layout, gain, rf, gf, bf);
                        const std::size_t idx = r * 8u + c;
                        by[idx]  = (0.299f * rf + 0.587f * gf + 0.114f * bf) - 128.0f;
                        bcb[idx] = (-0.168736f * rf - 0.331264f * gf + 0.5f * bf);
                        bcr[idx] = (0.5f * rf - 0.418688f * gf - 0.081312f * bf);
                    }
                }
                prev_dc_y  = encodeBlock(bw, by, inv_qy, huff.dc_luma, huff.ac_luma, prev_dc_y);
                prev_dc_cb = encodeBlock(bw, bcb, inv_qc, huff.dc_chroma, huff.ac_chroma, prev_dc_cb);
                prev_dc_cr = encodeBlock(bw, bcr, inv_qc, huff.dc_chroma, huff.ac_chroma, prev_dc_cr);
            }
        }
        bw.flush();
        putMarker(out, 0xD9u);  // EOI
        return !out.empty();
    }

    static std::vector<uint8_t> encode(const uint8_t *pixels, uint32_t width, uint32_t height,
                                       PixelLayout layout = PixelLayout::Rgb8, int quality = 80,
                                       double exposure_gain = 1.0)
    {
        std::vector<uint8_t> out;
        encodeInto(pixels, width, height, out, layout, quality, exposure_gain);
        return out;
    }

private:
#if defined(GAZEBO_SIM_HAVE_LIBJPEG)
    struct JpegErrorMgr
    {
        jpeg_error_mgr pub{};
        std::jmp_buf   env{};

        static void onError(j_common_ptr cinfo)
        {
            auto *self = reinterpret_cast<JpegErrorMgr *>(cinfo->err);
            std::longjmp(self->env, 1);
        }

        static void suppressMessage(j_common_ptr) {}
    };

    struct VectorDestMgr
    {
        jpeg_destination_mgr  pub{};
        std::vector<uint8_t> *out      = nullptr;
        std::size_t           init_cap = 0u;

        static void initDestination(j_compress_ptr cinfo)
        {
            auto             *self   = reinterpret_cast<VectorDestMgr *>(cinfo->dest);
            const std::size_t target = std::max(self->out->capacity(), self->init_cap);
            self->out->resize(target);
            self->pub.next_output_byte = self->out->data();
            self->pub.free_in_buffer   = self->out->size();
        }

        static boolean emptyOutputBuffer(j_compress_ptr cinfo)
        {
            auto             *self = reinterpret_cast<VectorDestMgr *>(cinfo->dest);
            const std::size_t used = self->out->size();
            const std::size_t next = std::max<std::size_t>(used * 2u, 4096u);
            self->out->resize(next);
            self->pub.next_output_byte = self->out->data() + used;
            self->pub.free_in_buffer   = self->out->size() - used;
            return TRUE;
        }

        static void termDestination(j_compress_ptr cinfo)
        {
            auto             *self    = reinterpret_cast<VectorDestMgr *>(cinfo->dest);
            const std::size_t written = self->out->size() - self->pub.free_in_buffer;
            self->out->resize(written);
        }
    };

    struct LibjpegParams
    {
        const uint8_t           *pixels          = nullptr;
        uint32_t                 width           = 0u;
        uint32_t                 height          = 0u;
        std::size_t              stride          = 0u;
        PixelLayout              layout          = PixelLayout::Rgb8;
        int                      quality         = 80;
        bool                     apply_gain      = false;
        bool                     direct_scanline = false;
        J_COLOR_SPACE            color_space     = JCS_RGB;
        int                      components      = 3;
        std::array<uint8_t, 256> gain_lut{};
        uint8_t                 *row_scratch     = nullptr;
        std::vector<uint8_t>    *out             = nullptr;
        std::size_t              init_cap        = 0u;
    };

    static void convertRowForLibjpeg(const uint8_t *src, uint8_t *dst, uint32_t width, PixelLayout layout,
                                     bool apply_gain, const std::array<uint8_t, 256> &lut)
    {
        switch (layout)
        {
        case PixelLayout::Rgb8:
            for (std::size_t i = 0u, n = static_cast<std::size_t>(width) * 3u; i < n; ++i)
            {
                dst[i] = apply_gain ? lut[src[i]] : src[i];
            }
            break;
        case PixelLayout::Bgr8:
            for (uint32_t x = 0u; x < width; ++x)
            {
                const std::size_t i = static_cast<std::size_t>(x) * 3u;
                const uint8_t     b = src[i + 0u];
                const uint8_t     g = src[i + 1u];
                const uint8_t     r = src[i + 2u];
                dst[i + 0u]         = apply_gain ? lut[r] : r;
                dst[i + 1u]         = apply_gain ? lut[g] : g;
                dst[i + 2u]         = apply_gain ? lut[b] : b;
            }
            break;
        case PixelLayout::Rgba8:
            for (uint32_t x = 0u; x < width; ++x)
            {
                const std::size_t si = static_cast<std::size_t>(x) * 4u;
                const std::size_t di = static_cast<std::size_t>(x) * 3u;
                dst[di + 0u]         = apply_gain ? lut[src[si + 0u]] : src[si + 0u];
                dst[di + 1u]         = apply_gain ? lut[src[si + 1u]] : src[si + 1u];
                dst[di + 2u]         = apply_gain ? lut[src[si + 2u]] : src[si + 2u];
            }
            break;
        case PixelLayout::Gray8:
            for (uint32_t x = 0u; x < width; ++x)
            {
                dst[x] = apply_gain ? lut[src[x]] : src[x];
            }
            break;
        }
    }

    struct LibjpegSession
    {
        jpeg_compress_struct cinfo{};
        JpegErrorMgr         jerr{};
        bool                 initialized = false;

        LibjpegSession() = default;
        ~LibjpegSession() { destroy(); }
        LibjpegSession(const LibjpegSession &)            = delete;
        LibjpegSession &operator=(const LibjpegSession &) = delete;

        void ensureInitialized()
        {
            if (initialized) return;
            cinfo.err               = jpeg_std_error(&jerr.pub);
            jerr.pub.error_exit     = &JpegErrorMgr::onError;
            jerr.pub.output_message = &JpegErrorMgr::suppressMessage;
            jpeg_create_compress(&cinfo);
            initialized = true;
        }

        void destroy()
        {
            if (!initialized) return;
            jpeg_destroy_compress(&cinfo);
            cinfo       = jpeg_compress_struct{};
            initialized = false;
        }
    };

    static bool runLibjpegCompress(const LibjpegParams &p)
    {
        thread_local LibjpegSession session;
        VectorDestMgr               dest{};

        if (setjmp(session.jerr.env) != 0)
        {
            session.destroy();
            p.out->clear();
            return false;
        }

        session.ensureInitialized();
        auto &cinfo = session.cinfo;

        dest.pub.init_destination    = &VectorDestMgr::initDestination;
        dest.pub.empty_output_buffer = &VectorDestMgr::emptyOutputBuffer;
        dest.pub.term_destination    = &VectorDestMgr::termDestination;
        dest.out                     = p.out;
        dest.init_cap                = p.init_cap;
        cinfo.dest                   = &dest.pub;

        cinfo.image_width      = static_cast<JDIMENSION>(p.width);
        cinfo.image_height     = static_cast<JDIMENSION>(p.height);
        cinfo.input_components = p.components;
        cinfo.in_color_space   = p.color_space;
        jpeg_set_defaults(&cinfo);
        cinfo.dct_method = JDCT_ISLOW;
        jpeg_set_quality(&cinfo, p.quality, TRUE);
        jpeg_start_compress(&cinfo, TRUE);

        if (p.direct_scanline)
        {
            JSAMPROW rows[16];
            while (cinfo.next_scanline < cinfo.image_height)
            {
                const JDIMENSION rem   = cinfo.image_height - cinfo.next_scanline;
                const JDIMENSION batch = std::min<JDIMENSION>(rem, 16u);
                for (JDIMENSION i = 0u; i < batch; ++i)
                {
                    const std::size_t y = static_cast<std::size_t>(cinfo.next_scanline + i);
                    rows[i]             = const_cast<JSAMPROW>(p.pixels + y * p.stride);
                }
                jpeg_write_scanlines(&cinfo, rows, batch);
            }
        }
        else
        {
            JSAMPROW row_ptr = p.row_scratch;
            while (cinfo.next_scanline < cinfo.image_height)
            {
                const uint8_t *src_row = p.pixels + static_cast<std::size_t>(cinfo.next_scanline) * p.stride;
                convertRowForLibjpeg(src_row, p.row_scratch, p.width, p.layout, p.apply_gain, p.gain_lut);
                jpeg_write_scanlines(&cinfo, &row_ptr, 1u);
            }
        }

        jpeg_finish_compress(&cinfo);
        cinfo.dest = nullptr;
        return !p.out->empty();
    }

    static bool encodeIntoLibjpeg(const uint8_t *pixels, uint32_t width, uint32_t height, std::vector<uint8_t> &out,
                                  PixelLayout layout, int quality, double gain)
    {
        LibjpegParams p{};
        p.pixels     = pixels;
        p.width      = width;
        p.height     = height;
        p.stride     = static_cast<std::size_t>(width) * bytesPerPixel(layout);
        p.layout     = layout;
        p.quality    = quality;
        p.apply_gain = std::abs(gain - 1.0) > 1e-6;
        p.out        = &out;
        p.init_cap   = std::max<std::size_t>(static_cast<std::size_t>(width) * height / 2u + 4096u, 8192u);

        if (p.apply_gain)
        {
            for (int i = 0; i < 256; ++i)
            {
                const double scaled = std::min(255.0, std::max(0.0, static_cast<double>(i) * gain));
                p.gain_lut[static_cast<std::size_t>(i)] = static_cast<uint8_t>(std::lround(scaled));
            }
        }

        switch (layout)
        {
        case PixelLayout::Rgb8:
            p.color_space     = JCS_RGB;
            p.components      = 3;
            p.direct_scanline = !p.apply_gain;
            break;
        case PixelLayout::Bgr8:
#if defined(JCS_EXTENSIONS)
            if (!p.apply_gain)
            {
                p.color_space     = JCS_EXT_BGR;
                p.components      = 3;
                p.direct_scanline = true;
                break;
            }
#endif
            p.color_space     = JCS_RGB;
            p.components      = 3;
            p.direct_scanline = false;
            break;
        case PixelLayout::Rgba8:
#if defined(JCS_EXTENSIONS)
            if (!p.apply_gain)
            {
                p.color_space     = JCS_EXT_RGBA;
                p.components      = 4;
                p.direct_scanline = true;
                break;
            }
#endif
            p.color_space     = JCS_RGB;
            p.components      = 3;
            p.direct_scanline = false;
            break;
        case PixelLayout::Gray8:
            p.color_space     = JCS_GRAYSCALE;
            p.components      = 1;
            p.direct_scanline = !p.apply_gain;
            break;
        }

        if (!p.direct_scanline)
        {
            thread_local std::vector<uint8_t> row_buf;
            const std::size_t need = static_cast<std::size_t>(width) * static_cast<std::size_t>(p.components);
            if (row_buf.size() < need) row_buf.resize(need);
            p.row_scratch = row_buf.data();
        }
        return runLibjpegCompress(p);
    }
#endif

    struct HuffCode
    {
        uint16_t code = 0;
        uint8_t  len  = 0;
    };

    struct BitWriter
    {
        std::vector<uint8_t> &buf;
        uint32_t              bits  = 0;
        int                   count = 0;

        void putBits(uint32_t val, int nbits)
        {
            bits  = (bits << nbits) | (val & ((1u << nbits) - 1u));
            count += nbits;
            while (count >= 8)
            {
                count -= 8;
                const uint8_t b = static_cast<uint8_t>((bits >> count) & 0xFFu);
                buf.push_back(b);
                if (b == 0xFFu) buf.push_back(0x00u);
            }
        }

        void flush()
        {
            if (count > 0)
            {
                putBits((1u << (8 - count)) - 1u, 8 - count);
            }
        }
    };

    static std::size_t bytesPerPixel(PixelLayout layout)
    {
        switch (layout)
        {
        case PixelLayout::Rgb8:
        case PixelLayout::Bgr8: return 3u;
        case PixelLayout::Rgba8: return 4u;
        case PixelLayout::Gray8: return 1u;
        }
        return 3u;
    }

    static void readRgb(const uint8_t *row, uint32_t x, PixelLayout layout, double gain, float &r, float &g, float &b)
    {
        switch (layout)
        {
        case PixelLayout::Rgb8:
            r = row[x * 3u + 0u];
            g = row[x * 3u + 1u];
            b = row[x * 3u + 2u];
            break;
        case PixelLayout::Bgr8:
            b = row[x * 3u + 0u];
            g = row[x * 3u + 1u];
            r = row[x * 3u + 2u];
            break;
        case PixelLayout::Rgba8:
            r = row[x * 4u + 0u];
            g = row[x * 4u + 1u];
            b = row[x * 4u + 2u];
            break;
        case PixelLayout::Gray8:
            r = g = b = row[x];
            break;
        }
        if (gain != 1.0)
        {
            const float gf = static_cast<float>(gain);
            r              = std::min(255.0f, r * gf);
            g              = std::min(255.0f, g * gf);
            b              = std::min(255.0f, b * gf);
        }
    }

    static void putMarker(std::vector<uint8_t> &out, uint8_t marker)
    {
        out.push_back(0xFFu);
        out.push_back(marker);
    }

    static void putU16Be(std::vector<uint8_t> &out, uint16_t v)
    {
        out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
        out.push_back(static_cast<uint8_t>(v & 0xFFu));
    }

    static void writeDqt(std::vector<uint8_t> &out, uint8_t id, const std::array<uint8_t, 64> &q)
    {
        putMarker(out, 0xDBu);
        putU16Be(out, 67u);
        out.push_back(id);
        for (int i = 0; i < 64; ++i) out.push_back(q[kZigZag[i]]);
    }

    template <std::size_t N>
    static void writeDht(std::vector<uint8_t> &out, uint8_t info, const std::array<uint8_t, 16> &bits,
                         const std::array<uint8_t, N> &vals)
    {
        putMarker(out, 0xC4u);
        putU16Be(out, static_cast<uint16_t>(2u + 1u + 16u + N));
        out.push_back(info);
        out.insert(out.end(), bits.begin(), bits.end());
        out.insert(out.end(), vals.begin(), vals.end());
    }

    template <std::size_t N>
    static std::array<HuffCode, 256> buildHuffTable(const std::array<uint8_t, 16> &bits,
                                                    const std::array<uint8_t, N> &vals)
    {
        std::array<HuffCode, 256> table{};
        uint16_t                  code = 0u;
        std::size_t               idx  = 0u;
        for (int len = 1; len <= 16; ++len)
        {
            const uint8_t count = bits[static_cast<std::size_t>(len - 1)];
            for (uint8_t k = 0; k < count && idx < N; ++k, ++idx)
            {
                table[vals[idx]] = HuffCode{code, static_cast<uint8_t>(len)};
                ++code;
            }
            code <<= 1;
        }
        return table;
    }

    struct HuffTables
    {
        std::array<HuffCode, 256> dc_luma{};
        std::array<HuffCode, 256> ac_luma{};
        std::array<HuffCode, 256> dc_chroma{};
        std::array<HuffCode, 256> ac_chroma{};
    };

    static const HuffTables &huffTables()
    {
        static const HuffTables kTables = []() {
            HuffTables t{};
            t.dc_luma   = buildHuffTable(kDcLumaBits, kDcLumaVals);
            t.ac_luma   = buildHuffTable(kAcLumaBits, kAcLumaVals);
            t.dc_chroma = buildHuffTable(kDcChromaBits, kDcChromaVals);
            t.ac_chroma = buildHuffTable(kAcChromaBits, kAcChromaVals);
            return t;
        }();
        return kTables;
    }

    static void buildQuantTables(int quality, std::array<uint8_t, 64> &qy, std::array<uint8_t, 64> &qc,
                                 std::array<float, 64> &inv_qy, std::array<float, 64> &inv_qc)
    {
        const int scale = (quality < 50) ? (5000 / quality) : (200 - 2 * quality);
        for (std::size_t i = 0; i < 64u; ++i)
        {
            const int vy = std::clamp((static_cast<int>(kBaseQuantY[i]) * scale + 50) / 100, 1, 255);
            const int vc = std::clamp((static_cast<int>(kBaseQuantC[i]) * scale + 50) / 100, 1, 255);
            qy[i]        = static_cast<uint8_t>(vy);
            qc[i]        = static_cast<uint8_t>(vc);
            inv_qy[i]    = 1.0f / static_cast<float>(vy);
            inv_qc[i]    = 1.0f / static_cast<float>(vc);
        }
    }

    static const std::array<std::array<float, 8>, 8> &dctCosTable()
    {
        static const auto kTable = []() {
            std::array<std::array<float, 8>, 8> t{};
            constexpr double                    kPi = 3.14159265358979323846;
            for (int u = 0; u < 8; ++u)
            {
                const double cu = (u == 0) ? (1.0 / std::sqrt(2.0)) : 1.0;
                for (int x = 0; x < 8; ++x)
                {
                    t[u][x] = static_cast<float>(0.5 * cu * std::cos(((2.0 * x + 1.0) * u * kPi) / 16.0));
                }
            }
            return t;
        }();
        return kTable;
    }

    static void fdct8x8(const float in[64], float out[64])
    {
        const auto &c = dctCosTable();
        float       tmp[64];
        for (int r = 0; r < 8; ++r)
        {
            const float *row = in + r * 8;
            for (int u = 0; u < 8; ++u)
            {
                float s = 0.0f;
                for (int x = 0; x < 8; ++x) s += row[x] * c[u][x];
                tmp[r * 8 + u] = s;
            }
        }
        for (int u = 0; u < 8; ++u)
        {
            for (int v = 0; v < 8; ++v)
            {
                float s = 0.0f;
                for (int r = 0; r < 8; ++r) s += tmp[r * 8 + u] * c[v][r];
                out[v * 8 + u] = s;
            }
        }
    }

    static int bitSize(int v)
    {
        int a = v < 0 ? -v : v;
        int n = 0;
        while (a > 0)
        {
            ++n;
            a >>= 1;
        }
        return n;
    }

    static void putSigned(BitWriter &bw, int v, int bits)
    {
        if (bits <= 0) return;
        const uint32_t code = (v >= 0) ? static_cast<uint32_t>(v) : static_cast<uint32_t>(v + (1 << bits) - 1);
        bw.putBits(code, bits);
    }

    static int encodeBlock(BitWriter &bw, const float in[64], const std::array<float, 64> &inv_q,
                           const std::array<HuffCode, 256> &dc_tab, const std::array<HuffCode, 256> &ac_tab,
                           int prev_dc)
    {
        float dct[64];
        fdct8x8(in, dct);
        int zz[64];
        for (int i = 0; i < 64; ++i)
        {
            const int idx = kZigZag[i];
            zz[i]         = static_cast<int>(std::lround(dct[idx] * inv_q[idx]));
        }
        const int diff   = zz[0] - prev_dc;
        const int dc_cat = std::min(11, bitSize(diff));
        bw.putBits(dc_tab[static_cast<std::size_t>(dc_cat)].code, dc_tab[static_cast<std::size_t>(dc_cat)].len);
        putSigned(bw, diff, dc_cat);

        int last_nz = 63;
        while (last_nz > 0 && zz[last_nz] == 0) --last_nz;

        int run = 0;
        for (int i = 1; i <= last_nz; ++i)
        {
            if (zz[i] == 0)
            {
                ++run;
                if (run == 16)
                {
                    bw.putBits(ac_tab[0xF0u].code, ac_tab[0xF0u].len);
                    run = 0;
                }
            }
            else
            {
                const int     cat = std::min(10, bitSize(zz[i]));
                const uint8_t sym = static_cast<uint8_t>((run << 4) | cat);
                bw.putBits(ac_tab[sym].code, ac_tab[sym].len);
                putSigned(bw, zz[i], cat);
                run = 0;
            }
        }
        if (last_nz < 63)
        {
            bw.putBits(ac_tab[0x00u].code, ac_tab[0x00u].len);  // EOB
        }
        return zz[0];
    }

    static constexpr std::array<uint8_t, 64> kZigZag = {
        0,  1,  8,  16, 9,  2,  3,  10, 17, 24, 32, 25, 18, 11, 4,  5,  12, 19, 26, 33, 40, 48,
        41, 34, 27, 20, 13, 6,  7,  14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23,
        30, 37, 44, 51, 58, 59, 52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
    };

    static constexpr std::array<uint8_t, 64> kBaseQuantY = {
        16, 11, 10, 16, 24,  40,  51,  61,  12, 12, 14, 19, 26,  58,  60,  55,
        14, 13, 16, 24, 40,  57,  69,  56,  14, 17, 22, 29, 51,  87,  80,  62,
        18, 22, 37, 56, 68,  109, 103, 77,  24, 35, 55, 64, 81,  104, 113, 92,
        49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
    };

    static constexpr std::array<uint8_t, 64> kBaseQuantC = {
        17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99,
        24, 26, 56, 99, 99, 99, 99, 99, 47, 66, 99, 99, 99, 99, 99, 99,
        99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
        99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    };

    static constexpr std::array<uint8_t, 16> kDcLumaBits   = {0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0};
    static constexpr std::array<uint8_t, 12> kDcLumaVals   = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
    static constexpr std::array<uint8_t, 16> kDcChromaBits = {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0};
    static constexpr std::array<uint8_t, 12> kDcChromaVals = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};

    static constexpr std::array<uint8_t, 16>  kAcLumaBits = {0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7D};
    static constexpr std::array<uint8_t, 162> kAcLumaVals = {
        0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71,
        0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0, 0x24, 0x33, 0x62, 0x72,
        0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x34, 0x35, 0x36, 0x37,
        0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
        0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83,
        0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3,
        0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3,
        0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
        0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA,
    };

    static constexpr std::array<uint8_t, 16>  kAcChromaBits = {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77};
    static constexpr std::array<uint8_t, 162> kAcChromaVals = {
        0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71, 0x13, 0x22,
        0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52, 0xF0, 0x15, 0x62, 0x72, 0xD1,
        0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x35, 0x36,
        0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
        0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A,
        0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A,
        0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA,
        0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA,
        0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA,
    };
};

}  // namespace gazebo_sim_bridge
