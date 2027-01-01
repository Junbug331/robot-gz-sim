// Unit tests for Gzs1CameraCodec wire format and BaselineJpegEncoder output integrity.

#include "gazebo_sim_bridge/BaselineJpegEncoder.h"
#include "gazebo_sim_bridge/Gzs1CameraCodec.h"

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{

using namespace gazebo_sim_bridge;

uint16_t getU16Le(const uint8_t *p)
{
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

uint32_t getU32Le(const uint8_t *p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

TEST(BaselineJpegEncoderTest, ProducesValidJfifMarkersAndDimensions)
{
    constexpr uint32_t   w = 64u;
    constexpr uint32_t   h = 48u;
    std::vector<uint8_t> rgb(w * h * 3u);
    for (uint32_t y = 0; y < h; ++y)
    {
        for (uint32_t x = 0; x < w; ++x)
        {
            const std::size_t idx = (y * w + x) * 3u;
            rgb[idx + 0u]         = static_cast<uint8_t>((x * 4u) & 0xFFu);
            rgb[idx + 1u]         = static_cast<uint8_t>((y * 5u) & 0xFFu);
            rgb[idx + 2u]         = static_cast<uint8_t>(((x + y) * 2u) & 0xFFu);
        }
    }
    const auto jpeg = BaselineJpegEncoder::encode(rgb.data(), w, h, BaselineJpegEncoder::PixelLayout::Rgb8, 80, 1.0);
    ASSERT_GT(jpeg.size(), 100u);
    EXPECT_EQ(jpeg[0], 0xFFu);
    EXPECT_EQ(jpeg[1], 0xD8u);  // SOI
    EXPECT_EQ(jpeg[jpeg.size() - 2u], 0xFFu);
    EXPECT_EQ(jpeg[jpeg.size() - 1u], 0xD9u);  // EOI

    // Locate SOF0 (0xFF 0xC0) and confirm encoded height/width match.
    bool found_sof0 = false;
    for (std::size_t i = 2u; i + 9u < jpeg.size(); ++i)
    {
        if (jpeg[i] == 0xFFu && jpeg[i + 1u] == 0xC0u)
        {
            const uint16_t sof_h = static_cast<uint16_t>((jpeg[i + 5u] << 8) | jpeg[i + 6u]);
            const uint16_t sof_w = static_cast<uint16_t>((jpeg[i + 7u] << 8) | jpeg[i + 8u]);
            EXPECT_EQ(sof_h, h);
            EXPECT_EQ(sof_w, w);
            found_sof0 = true;
            break;
        }
    }
    EXPECT_TRUE(found_sof0);

    // Exposure gain changes the encoded bytes deterministically.
    const auto bright = BaselineJpegEncoder::encode(rgb.data(), w, h, BaselineJpegEncoder::PixelLayout::Rgb8, 80, 2.0);
    ASSERT_GT(bright.size(), 100u);
    EXPECT_NE(jpeg, bright);

    // Reusable encodeInto overload matches encode() byte-for-byte and reuses buffer capacity.
    std::vector<uint8_t> scratch;
    ASSERT_TRUE(BaselineJpegEncoder::encodeInto(rgb.data(), w, h, scratch, BaselineJpegEncoder::PixelLayout::Rgb8, 80, 1.0));
    EXPECT_EQ(scratch, jpeg);
    const std::size_t cap_after_first = scratch.capacity();
    const uint8_t    *ptr_after_first = scratch.data();
    ASSERT_TRUE(BaselineJpegEncoder::encodeInto(rgb.data(), w, h, scratch, BaselineJpegEncoder::PixelLayout::Rgb8, 80, 1.0));
    EXPECT_EQ(scratch, jpeg);
    EXPECT_EQ(scratch.capacity(), cap_after_first);
    EXPECT_EQ(scratch.data(), ptr_after_first);
    EXPECT_FALSE(BaselineJpegEncoder::encodeInto(nullptr, w, h, scratch));
    EXPECT_TRUE(scratch.empty());

    // Pure-C++ fallback remains valid and deterministic alongside libjpeg fast-path.
    std::vector<uint8_t> fb_jpeg;
    ASSERT_TRUE(BaselineJpegEncoder::encodeIntoFallback(rgb.data(), w, h, fb_jpeg,
                                                        BaselineJpegEncoder::PixelLayout::Rgb8, 80, 1.0));
    ASSERT_GT(fb_jpeg.size(), 100u);
    EXPECT_EQ(fb_jpeg[0], 0xFFu);
    EXPECT_EQ(fb_jpeg[1], 0xD8u);
    EXPECT_EQ(fb_jpeg[fb_jpeg.size() - 2u], 0xFFu);
    EXPECT_EQ(fb_jpeg[fb_jpeg.size() - 1u], 0xD9u);

    // Exercise BGR8, RGBA8, and GRAY8 with both nominal (1.0) and non-unit (1.5) exposure gain.
    std::vector<uint8_t> rgba(w * h * 4u, 120u);
    std::vector<uint8_t> gray(w * h, 90u);
    for (const double g : {1.0, 1.5})
    {
        std::vector<uint8_t> out_bgr, out_rgba, out_gray;
        ASSERT_TRUE(BaselineJpegEncoder::encodeInto(rgb.data(), w, h, out_bgr,
                                                    BaselineJpegEncoder::PixelLayout::Bgr8, 80, g));
        ASSERT_TRUE(BaselineJpegEncoder::encodeInto(rgba.data(), w, h, out_rgba,
                                                    BaselineJpegEncoder::PixelLayout::Rgba8, 80, g));
        ASSERT_TRUE(BaselineJpegEncoder::encodeInto(gray.data(), w, h, out_gray,
                                                    BaselineJpegEncoder::PixelLayout::Gray8, 80, g));
        for (const auto &buf : {out_bgr, out_rgba, out_gray})
        {
            ASSERT_GT(buf.size(), 100u);
            EXPECT_EQ(buf[0], 0xFFu);
            EXPECT_EQ(buf[1], 0xD8u);
            EXPECT_EQ(buf[buf.size() - 2u], 0xFFu);
            EXPECT_EQ(buf[buf.size() - 1u], 0xD9u);
        }
    }
}

TEST(Gzs1CameraCodecTest, CameraFrameAndCatalogReplyWireLayoutMatchesClientContract)
{
    const std::vector<uint8_t> fake_jpeg = {0xFFu, 0xD8u, 0x01u, 0x02u, 0xFFu, 0xD9u};
    const auto                 frame     = encodeCameraFrame({1u, 42u, 123456789LL}, 640u, 360u, fake_jpeg);
    ASSERT_EQ(frame.size(), kGzs1HeaderBytes + kGzs1CameraFrameHeaderBytes + fake_jpeg.size());
    EXPECT_EQ(getU32Le(frame.data() + 0), kGzs1Magic);
    EXPECT_EQ(getU16Le(frame.data() + 4), kGzs1Version);
    EXPECT_EQ(getU16Le(frame.data() + 6), kGzs1TypeCameraFrame);
    EXPECT_EQ(getU16Le(frame.data() + 8), 1u);
    EXPECT_EQ(getU32Le(frame.data() + 12), 42u);
    EXPECT_EQ(getU32Le(frame.data() + 24), kGzs1CameraFrameHeaderBytes + fake_jpeg.size());
    const uint8_t *p = frame.data() + kGzs1HeaderBytes;
    EXPECT_EQ(getU32Le(p + 0), 640u);
    EXPECT_EQ(getU32Le(p + 4), 360u);
    EXPECT_EQ(getU32Le(p + 8), kGzs1FourccMjpg);
    EXPECT_EQ(getU32Le(p + 12), fake_jpeg.size());

    CameraRepPayload rep;
    rep.op = CameraOp::Catalog;
    rep.ok = true;
    rep.cameras.push_back(CameraCatalogEntry{0, 0u, 640u, 360u, kGzs1FourccMjpg, 30.0, "tcp://127.0.0.1:26586"});
    rep.cameras.push_back(CameraCatalogEntry{4, 1u, 640u, 360u, kGzs1FourccMjpg, 30.0, "tcp://127.0.0.1:26587"});
    const auto rep_frame = encodeCameraRep({0u, 7u, 987654321LL}, rep);
    ASSERT_GT(rep_frame.size(), kGzs1HeaderBytes + 16u);
    EXPECT_EQ(getU16Le(rep_frame.data() + 6), kGzs1TypeCameraRep);
    EXPECT_EQ(rep_frame[kGzs1HeaderBytes + 0], static_cast<uint8_t>(CameraOp::Catalog));
    EXPECT_EQ(rep_frame[kGzs1HeaderBytes + 1], 1u);
    EXPECT_EQ(getU32Le(rep_frame.data() + kGzs1HeaderBytes + 12), 2u);

    // Round-trip GZ_CAMERA_REQ decode.
    std::vector<uint8_t> req_buf;
    detail::writeExtHeader(req_buf, {4u, 9u, 555LL}, kGzs1TypeCameraReq, kGzs1CameraReqPayloadBytes);
    detail::putExtLe<uint8_t>(req_buf, static_cast<uint8_t>(CameraOp::Set));
    detail::putExtLe<uint8_t>(req_buf, 0u);
    detail::putExtLe<uint16_t>(req_buf, 0u);
    detail::putExtLe<uint32_t>(req_buf, kV4l2CidExposureAbsolute);
    detail::putExtLe<int32_t>(req_buf, 250);
    std::string why;
    const auto  decoded = decodeCameraReq(req_buf.data(), req_buf.size(), why);
    ASSERT_TRUE(decoded.has_value()) << why;
    EXPECT_EQ(decoded->sensor_id, 4u);
    EXPECT_EQ(decoded->op, CameraOp::Set);
    EXPECT_EQ(decoded->cid, kV4l2CidExposureAbsolute);
    EXPECT_EQ(decoded->value, 250);
}

TEST(BaselineJpegEncoderTest, SessionReuseAcrossResolutionsAndLayoutsIsBitIdentical)
{
    auto makeRgb = [](uint32_t w, uint32_t h) {
        std::vector<uint8_t> buf(w * h * 3u);
        for (uint32_t y = 0; y < h; ++y)
        {
            for (uint32_t x = 0; x < w; ++x)
            {
                const std::size_t idx = (y * w + x) * 3u;
                buf[idx + 0u]         = static_cast<uint8_t>((x * 7u + y) & 0xFFu);
                buf[idx + 1u]         = static_cast<uint8_t>((y * 3u + 19u) & 0xFFu);
                buf[idx + 2u]         = static_cast<uint8_t>(((x ^ y) * 5u) & 0xFFu);
            }
        }
        return buf;
    };

    const auto small_rgb = makeRgb(64u, 48u);
    const auto large_rgb = makeRgb(160u, 120u);
    const auto first_small =
        BaselineJpegEncoder::encode(small_rgb.data(), 64u, 48u, BaselineJpegEncoder::PixelLayout::Rgb8, 82, 1.0);
    const auto first_large =
        BaselineJpegEncoder::encode(large_rgb.data(), 160u, 120u, BaselineJpegEncoder::PixelLayout::Rgb8, 75, 1.0);
    ASSERT_GT(first_small.size(), 100u);
    ASSERT_GT(first_large.size(), 200u);

    std::vector<uint8_t> out;
    for (int iter = 0; iter < 5; ++iter)
    {
        ASSERT_TRUE(BaselineJpegEncoder::encodeInto(small_rgb.data(), 64u, 48u, out,
                                                    BaselineJpegEncoder::PixelLayout::Rgb8, 82, 1.0));
        EXPECT_EQ(out, first_small);
        ASSERT_TRUE(BaselineJpegEncoder::encodeInto(large_rgb.data(), 160u, 120u, out,
                                                    BaselineJpegEncoder::PixelLayout::Rgb8, 75, 1.0));
        EXPECT_EQ(out, first_large);
    }
}

}  // namespace
