#pragma once

// Simulator-side GZS1 camera wire codec (GZ_CAMERA_FRAME=6, GZ_CAMERA_REP=7, GZ_CAMERA_REQ=103).
// Wire-identical to cpp/include/gazebo_sim_link/GazeboSimLinkMessages.h & cpp/src/GazeboSimLinkMessages.cpp.

#include "gazebo_sim_bridge/Gzs1Codec.h"
#include "gazebo_sim_bridge/Gzs1ExtCodec.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

namespace gazebo_sim_bridge
{

inline constexpr uint16_t    kGzs1TypeCameraFrame           = 6u;
inline constexpr uint16_t    kGzs1TypeCameraRep             = 7u;
inline constexpr uint16_t    kGzs1TypeCameraReq             = 103u;
inline constexpr uint32_t    kGzs1FourccMjpg                = 0x47504A4Du;  // "MJPG"
inline constexpr uint32_t    kGzs1MaxCameraJpegBytes        = 2u * 1024u * 1024u;
inline constexpr std::size_t kGzs1CameraFrameHeaderBytes    = 16u;
inline constexpr std::size_t kGzs1CameraReqPayloadBytes     = 12u;
inline constexpr uint32_t    kV4l2CidExposureAuto           = 0x009a0901u;
inline constexpr uint32_t    kV4l2CidExposureAbsolute       = 0x009a0902u;
inline constexpr int32_t     kV4l2ExposureManual            = 1;
inline constexpr int32_t     kV4l2ExposureAperturePriority  = 3;

enum class CameraOp : uint8_t
{
    Catalog = 0,
    Get     = 1,
    Set     = 2,
};

struct CameraReqDecoded
{
    uint16_t sensor_id     = 0;
    uint32_t seq           = 0;
    int64_t  stamp_mono_ns = 0;
    CameraOp op            = CameraOp::Catalog;
    uint32_t cid           = 0;
    int32_t  value         = 0;
};

struct CameraCatalogEntry
{
    int32_t     device_id = -1;
    uint16_t    sensor_id = 0;
    uint32_t    width_px  = 0;
    uint32_t    height_px = 0;
    uint32_t    fourcc    = kGzs1FourccMjpg;
    double      rate_hz   = 0.0;
    std::string frame_endpoint;
};

struct CameraRepPayload
{
    CameraOp                        op    = CameraOp::Catalog;
    bool                            ok    = false;
    int32_t                         value = 0;
    std::string                     text;
    std::vector<CameraCatalogEntry> cameras;
};

inline bool encodeCameraFrameInto(const Gzs1Origin &origin, uint32_t width_px, uint32_t height_px,
                                  const std::vector<uint8_t> &jpeg, std::vector<uint8_t> &buf)
{
    if (width_px == 0u || height_px == 0u || jpeg.empty() || jpeg.size() > kGzs1MaxCameraJpegBytes)
    {
        buf.clear();
        return false;
    }
    const uint32_t jpeg_bytes    = static_cast<uint32_t>(jpeg.size());
    const uint32_t payload_bytes = static_cast<uint32_t>(kGzs1CameraFrameHeaderBytes) + jpeg_bytes;
    detail::writeExtHeader(buf, origin, kGzs1TypeCameraFrame, payload_bytes);
    detail::putExtLe<uint32_t>(buf, width_px);
    detail::putExtLe<uint32_t>(buf, height_px);
    detail::putExtLe<uint32_t>(buf, kGzs1FourccMjpg);
    detail::putExtLe<uint32_t>(buf, jpeg_bytes);
    const std::size_t off = buf.size();
    buf.resize(off + jpeg.size());
    std::memcpy(&buf[off], jpeg.data(), jpeg.size());
    return true;
}

inline std::vector<uint8_t> encodeCameraFrame(const Gzs1Origin &origin, uint32_t width_px, uint32_t height_px,
                                              const std::vector<uint8_t> &jpeg)
{
    std::vector<uint8_t> buf;
    encodeCameraFrameInto(origin, width_px, height_px, jpeg, buf);
    return buf;
}

inline std::optional<CameraReqDecoded> decodeCameraReq(const uint8_t *frame, std::size_t size, std::string &refusal)
{
    if (!frame || size != kGzs1HeaderBytes + kGzs1CameraReqPayloadBytes)
    {
        refusal = "GZ_CAMERA_REQ invalid frame size=" + std::to_string(size);
        return std::nullopt;
    }
    uint32_t magic = 0, seq = 0, payload_bytes = 0;
    uint16_t version = 0, type = 0, sensor_id = 0;
    int64_t  stamp_ns = 0;
    std::memcpy(&magic, frame + 0, 4);
    std::memcpy(&version, frame + 4, 2);
    std::memcpy(&type, frame + 6, 2);
    std::memcpy(&sensor_id, frame + 8, 2);
    std::memcpy(&seq, frame + 12, 4);
    std::memcpy(&stamp_ns, frame + 16, 8);
    std::memcpy(&payload_bytes, frame + 24, 4);
    if (magic != kGzs1Magic || version != kGzs1Version || type != kGzs1TypeCameraReq ||
        payload_bytes != kGzs1CameraReqPayloadBytes)
    {
        refusal = "GZ_CAMERA_REQ invalid header";
        return std::nullopt;
    }
    const uint8_t *p = frame + kGzs1HeaderBytes;
    if (p[0] > static_cast<uint8_t>(CameraOp::Set))
    {
        refusal = "GZ_CAMERA_REQ invalid op=" + std::to_string(p[0]);
        return std::nullopt;
    }
    CameraReqDecoded out;
    out.sensor_id     = sensor_id;
    out.seq           = seq;
    out.stamp_mono_ns = stamp_ns;
    out.op            = static_cast<CameraOp>(p[0]);
    std::memcpy(&out.cid, p + 4, 4);
    std::memcpy(&out.value, p + 8, 4);
    return out;
}

inline std::vector<uint8_t> encodeCameraRep(const Gzs1Origin &origin, const CameraRepPayload &rep)
{
    std::vector<uint8_t> body;
    body.reserve(64u + rep.text.size() + rep.cameras.size() * 64u);
    detail::putExtLe<uint8_t>(body, static_cast<uint8_t>(rep.op));
    detail::putExtLe<uint8_t>(body, rep.ok ? 1u : 0u);
    detail::putExtLe<uint16_t>(body, 0u);
    detail::putExtLe<int32_t>(body, rep.value);
    detail::putExtLe<uint32_t>(body, static_cast<uint32_t>(rep.text.size()));
    detail::putExtLe<uint32_t>(body, static_cast<uint32_t>(rep.cameras.size()));
    body.insert(body.end(), rep.text.begin(), rep.text.end());
    for (const CameraCatalogEntry &cam : rep.cameras)
    {
        detail::putExtLe<int32_t>(body, cam.device_id);
        detail::putExtLe<uint16_t>(body, cam.sensor_id);
        detail::putExtLe<uint16_t>(body, 0u);
        detail::putExtLe<uint32_t>(body, cam.width_px);
        detail::putExtLe<uint32_t>(body, cam.height_px);
        detail::putExtLe<uint32_t>(body, cam.fourcc);
        detail::putExtLe<double>(body, cam.rate_hz);
        detail::putExtLe<uint32_t>(body, static_cast<uint32_t>(cam.frame_endpoint.size()));
        body.insert(body.end(), cam.frame_endpoint.begin(), cam.frame_endpoint.end());
    }
    std::vector<uint8_t> out;
    detail::writeExtHeader(out, origin, kGzs1TypeCameraRep, static_cast<uint32_t>(body.size()));
    out.insert(out.end(), body.begin(), body.end());
    return out;
}

}  // namespace gazebo_sim_bridge
