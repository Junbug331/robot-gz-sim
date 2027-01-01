#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/BaselineJpegEncoder.h"
#include "gazebo_sim_bridge/Gzs1CameraCodec.h"

#include <zmq.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <utility>

namespace gazebo_sim_bridge
{

void GazeboSimLinkBridge::onGzCameraImage(uint16_t sensor_id, const gz::msgs::Image &msg)
{
    if (sensor_id >= camera_mailboxes_.size() || shutting_down_.load(std::memory_order_acquire) ||
        msg.width() == 0u || msg.height() == 0u || msg.data().empty())
    {
        return;
    }
    const bool unplugged = sensor_id == 0u ? unplug_camera0_.load(std::memory_order_acquire)
                                           : unplug_camera1_.load(std::memory_order_acquire);
    if (unplugged) return;
    const int64_t recv_mono_ns = steadyNowNs();

    auto &box = camera_mailboxes_[sensor_id];
    // Copy raw RGB frame into our dedicated producer slot OUTSIDE box.mtx so lock hold is O(1).
    gz::msgs::Image &dst = box.slots[box.write_idx];
    dst.set_width(msg.width());
    dst.set_height(msg.height());
    dst.set_step(msg.step());
    dst.set_pixel_format_type(msg.pixel_format_type());
    dst.mutable_header()->CopyFrom(msg.header());
    dst.mutable_data()->assign(msg.data().data(), msg.data().size());

    {
        std::lock_guard<std::mutex> lock(box.mtx);
        if (camera_encode_stop_.load(std::memory_order_acquire)) return;
        box.recv_mono_ns = recv_mono_ns;
        std::swap(box.write_idx, box.ready_idx);
        box.has_frame    = true;
        box.frame_gen.fetch_add(1u, std::memory_order_release);
    }
    box.cv.notify_one();
    if (use_sim_time_clock_) sim_clock_step_cv_.notify_all();
}

void GazeboSimLinkBridge::runCameraEncodeLoop(uint16_t sensor_id)
{
    auto                &box = camera_mailboxes_[sensor_id];
    std::vector<uint8_t> jpeg_scratch;
    while (true)
    {
        int64_t  recv_mono_ns = 0;
        uint64_t frame_gen    = 0u;
        {
            std::unique_lock<std::mutex> lock(box.mtx);
            box.cv.wait(lock, [this, &box]() {
                return camera_encode_stop_.load(std::memory_order_acquire) || box.has_frame;
            });
            if (camera_encode_stop_.load(std::memory_order_acquire)) break;
            std::swap(box.read_idx, box.ready_idx);
            recv_mono_ns  = box.recv_mono_ns;
            frame_gen     = box.frame_gen.load(std::memory_order_acquire);
            box.has_frame = false;
        }
        const gz::msgs::Image &msg = box.slots[box.read_idx];
        if (shutting_down_.load(std::memory_order_acquire)) break;
        const bool unplugged = sensor_id == 0u ? unplug_camera0_.load(std::memory_order_acquire)
                                               : unplug_camera1_.load(std::memory_order_acquire);
        if (unplugged) continue;

        BaselineJpegEncoder::PixelLayout layout = BaselineJpegEncoder::PixelLayout::Rgb8;
        std::size_t                      bpp    = 3u;
        switch (msg.pixel_format_type())
        {
        case gz::msgs::PixelFormatType::RGB_INT8:
            layout = BaselineJpegEncoder::PixelLayout::Rgb8;
            bpp    = 3u;
            break;
        case gz::msgs::PixelFormatType::BGR_INT8:
            layout = BaselineJpegEncoder::PixelLayout::Bgr8;
            bpp    = 3u;
            break;
        case gz::msgs::PixelFormatType::RGBA_INT8:
            layout = BaselineJpegEncoder::PixelLayout::Rgba8;
            bpp    = 4u;
            break;
        case gz::msgs::PixelFormatType::L_INT8:
            layout = BaselineJpegEncoder::PixelLayout::Gray8;
            bpp    = 1u;
            break;
        default: continue;
        }
        const std::size_t need = static_cast<std::size_t>(msg.width()) * static_cast<std::size_t>(msg.height()) * bpp;
        if (msg.data().size() < need) continue;

        double gain = 1.0;
        {
            std::lock_guard<std::mutex> lock(camera_ctrl_mtx_);
            for (auto &cfg : camera_streams_)
            {
                if (cfg.sensor_id == sensor_id)
                {
                    cfg.width_px  = msg.width();
                    cfg.height_px = msg.height();
                    if (cfg.exposure_auto == kV4l2ExposureManual)
                    {
                        const double nom = static_cast<double>(std::max<int32_t>(1, cfg.nominal_exposure_absolute));
                        gain             = std::clamp(static_cast<double>(cfg.exposure_absolute) / nom, 0.1, 4.0);
                    }
                    break;
                }
            }
        }

        const int64_t raw_frame_sim_ns =
            static_cast<int64_t>(msg.header().stamp().sec()) * 1000000000LL +
            static_cast<int64_t>(msg.header().stamp().nsec());
        if (!camera_delivery_policy_[sensor_id].shouldAcceptFrame(raw_frame_sim_ns))
        {
            continue;
        }

        const bool encoded = BaselineJpegEncoder::encodeInto(
            reinterpret_cast<const uint8_t *>(msg.data().data()), msg.width(), msg.height(), jpeg_scratch, layout,
            camera_jpeg_quality_, gain);
        if (!encoded || jpeg_scratch.empty() || shutting_down_.load(std::memory_order_acquire)) continue;

        const int64_t frame_sim_ns =
            static_cast<int64_t>(msg.header().stamp().sec()) * 1000000000LL +
            static_cast<int64_t>(msg.header().stamp().nsec());
        int64_t stamp_mono_ns =
            use_sim_time_clock_
                ? (frame_sim_ns > 0 ? frame_sim_ns : latest_sim_ns_.load(std::memory_order_acquire))
                : mapSimStampToMonoNs(frame_sim_ns, recv_mono_ns);
        if (frame_sim_ns > 0 && last_cam_sim_ns_[sensor_id] > 0 && frame_sim_ns < last_cam_sim_ns_[sensor_id])
        {
            last_cam_sim_ns_[sensor_id] = 0;
            if (use_sim_time_clock_) last_cam_stamp_ns_[sensor_id] = 0;
        }
        const bool cam_sim_advanced = (frame_sim_ns == 0) || (frame_sim_ns > last_cam_sim_ns_[sensor_id]);
        if (!use_sim_time_clock_ && cam_sim_advanced && last_cam_stamp_ns_[sensor_id] > 0 &&
            stamp_mono_ns <= last_cam_stamp_ns_[sensor_id])
        {
            stamp_mono_ns = (last_cam_stamp_ns_[sensor_id] < recv_mono_ns)
                                ? (last_cam_stamp_ns_[sensor_id] + 1)
                                : recv_mono_ns;
        }
        if (frame_sim_ns > last_cam_sim_ns_[sensor_id]) last_cam_sim_ns_[sensor_id] = frame_sim_ns;
        if (stamp_mono_ns > last_cam_stamp_ns_[sensor_id]) last_cam_stamp_ns_[sensor_id] = stamp_mono_ns;

        // Enforce optional minimum capture-to-delivery latency floor matching physical camera
        // readout + USB transfer without adding delay on top of slower hosts or holding any lock
        // needed by safety, physics, or other sensors.
        const int64_t target_delay_ns =
            camera_delivery_policy_[sensor_id].sampleTotalLatencyNs(camera_delivery_latency_ns_[sensor_id]);
        if (target_delay_ns > 0 && !world_paused_.load(std::memory_order_acquire))
        {
            if (use_sim_time_clock_)
            {
                // Under simulated time (fast-forward / lockstep), pace directly on /clock ticks
                // so simulated capture-to-delivery age stays invariant across 1x, 2x, 3x, or any RTF.
                if (frame_sim_ns > 0)
                {
                    const int64_t release_sim_ns = frame_sim_ns + target_delay_ns;
                    while (latest_sim_ns_.load(std::memory_order_acquire) < release_sim_ns)
                    {
                        const int64_t before_sim_ns = latest_sim_ns_.load(std::memory_order_acquire);
                        std::unique_lock<std::mutex> slock(sim_clock_step_mtx_);
                        const bool woke = sim_clock_step_cv_.wait_for(
                            slock, std::chrono::milliseconds(50), [this, &box, frame_gen, frame_sim_ns, release_sim_ns]() {
                                if (camera_encode_stop_.load(std::memory_order_acquire) ||
                                    shutting_down_.load(std::memory_order_acquire) ||
                                    world_paused_.load(std::memory_order_acquire) ||
                                    box.frame_gen.load(std::memory_order_acquire) != frame_gen)
                                {
                                    return true;
                                }
                                const int64_t cur = latest_sim_ns_.load(std::memory_order_acquire);
                                return (cur >= release_sim_ns) || (cur > 0 && cur < frame_sim_ns);
                            });
                        if (woke) break;
                        // Guard against a stalled /clock stream: stop waiting if sim time did not move.
                        if (latest_sim_ns_.load(std::memory_order_acquire) <= before_sim_ns) break;
                    }
                }
            }
            else if (stamp_mono_ns > 0)
            {
                const int64_t now_mono_ns = steadyNowNs();
                int64_t       wait_ns     = 0;
                if (now_mono_ns < stamp_mono_ns + target_delay_ns)
                {
                    wait_ns = std::clamp<int64_t>((stamp_mono_ns + target_delay_ns) - now_mono_ns, 0LL, target_delay_ns);
                }
                if (wait_ns > 0)
                {
                    std::unique_lock<std::mutex> wait_lock(box.mtx);
                    box.cv.wait_for(wait_lock, std::chrono::nanoseconds(wait_ns), [this, &box]() {
                        return camera_encode_stop_.load(std::memory_order_acquire) ||
                               shutting_down_.load(std::memory_order_acquire) ||
                               box.has_frame ||
                               world_paused_.load(std::memory_order_acquire);
                    });
                }
            }
            if (camera_encode_stop_.load(std::memory_order_acquire) || shutting_down_.load(std::memory_order_acquire))
            {
                break;
            }
            const bool unplugged_after_wait = sensor_id == 0u ? unplug_camera0_.load(std::memory_order_acquire)
                                                              : unplug_camera1_.load(std::memory_order_acquire);
            if (unplugged_after_wait) continue;
        }

        if (use_sim_time_clock_ && frame_sim_ns > 0)
        {
            const int64_t expected_ready_sim_ns = frame_sim_ns + std::max<int64_t>(0LL, target_delay_ns);
            std::lock_guard<std::mutex> hlock(health_mtx_);
            run_health_.onCameraFrame(latest_sim_ns_.load(std::memory_order_acquire), expected_ready_sim_ns, true);
        }
        const uint16_t hdr_flags = use_sim_time_clock_ ? kGzs1HeaderFlagSimTime : 0u;

        const Gzs1Origin origin{sensor_id, sensor_id == 0u ? ++camera0_seq_ : ++camera1_seq_, stamp_mono_ns, hdr_flags};
        void           *&pub_sock = sensor_id == 0u ? camera0_pub_ : camera1_pub_;
        std::mutex      &pub_mtx  = sensor_id == 0u ? camera0_pub_mtx_ : camera1_pub_mtx_;
        auto            &send_buf = camera_send_buf_[sensor_id];
        std::lock_guard<std::mutex> lock(pub_mtx);
        if (!pub_sock || shutting_down_.load(std::memory_order_acquire)) continue;
        if (encodeCameraFrameInto(origin, msg.width(), msg.height(), jpeg_scratch, send_buf) && !send_buf.empty())
        {
            zmq_send(pub_sock, send_buf.data(), send_buf.size(), ZMQ_DONTWAIT);
            if (sensor_id == 0u)
                camera0_first_frame_ready_.store(true, std::memory_order_release);
            else
                camera1_first_frame_ready_.store(true, std::memory_order_release);
        }
    }
}

void GazeboSimLinkBridge::runCameraControlLoop()
{
    while (!camera_ctrl_stop_.load(std::memory_order_acquire))
    {
        zmq_pollitem_t item{camera_rep_, 0, ZMQ_POLLIN, 0};
        if (zmq_poll(&item, 1, 50) <= 0 || !(item.revents & ZMQ_POLLIN)) continue;
        zmq_msg_t req;
        zmq_msg_init(&req);
        const int rc = zmq_msg_recv(&req, camera_rep_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&req);
            continue;
        }
        std::string why;
        const auto  decoded =
            decodeCameraReq(static_cast<const uint8_t *>(zmq_msg_data(&req)), zmq_msg_size(&req), why);
        zmq_msg_close(&req);

        CameraRepPayload rep;
        uint16_t         rep_sensor_id = 0u;
        if (!decoded)
        {
            rep.op   = CameraOp::Catalog;
            rep.ok   = false;
            rep.text = why;
        }
        else
        {
            rep.op        = decoded->op;
            rep_sensor_id = decoded->sensor_id;
            std::lock_guard<std::mutex> lock(camera_ctrl_mtx_);
            if (decoded->op == CameraOp::Catalog)
            {
                rep.ok = true;
                for (const auto &cfg : camera_streams_)
                {
                    rep.cameras.push_back(CameraCatalogEntry{cfg.device_id, cfg.sensor_id, cfg.width_px, cfg.height_px,
                                                             kGzs1FourccMjpg, cfg.rate_hz, cfg.frame_endpoint});
                }
            }
            else
            {
                CameraStreamConfig *target = nullptr;
                for (auto &cfg : camera_streams_)
                {
                    if (cfg.device_id == static_cast<int32_t>(decoded->sensor_id))
                    {
                        target = &cfg;
                        break;
                    }
                }
                if (!target)
                {
                    rep.ok   = false;
                    rep.text = "unknown camera device_id=" + std::to_string(decoded->sensor_id);
                }
                else if (target->sensor_id == 0u ? unplug_camera0_.load(std::memory_order_acquire)
                                                 : unplug_camera1_.load(std::memory_order_acquire))
                {
                    rep.ok   = false;
                    rep.text = "camera unplugged: device_id=" + std::to_string(decoded->sensor_id);
                }
                else if (decoded->cid == kV4l2CidExposureAuto)
                {
                    if (decoded->op == CameraOp::Get)
                    {
                        rep.ok    = true;
                        rep.value = target->exposure_auto;
                    }
                    else if (decoded->value == kV4l2ExposureManual || decoded->value == kV4l2ExposureAperturePriority)
                    {
                        target->exposure_auto = decoded->value;
                        rep.ok                = true;
                        rep.value             = target->exposure_auto;
                    }
                    else
                    {
                        rep.ok   = false;
                        rep.text = "unsupported V4L2_CID_EXPOSURE_AUTO value=" + std::to_string(decoded->value);
                    }
                }
                else if (decoded->cid == kV4l2CidExposureAbsolute)
                {
                    if (decoded->op == CameraOp::Get)
                    {
                        rep.ok    = true;
                        rep.value = target->exposure_absolute;
                    }
                    else if (decoded->value >= 1 && decoded->value <= 10000)
                    {
                        target->exposure_absolute = decoded->value;
                        rep.ok                    = true;
                        rep.value                 = target->exposure_absolute;
                    }
                    else
                    {
                        rep.ok   = false;
                        rep.text = "V4L2_CID_EXPOSURE_ABSOLUTE out of range 1..10000: " + std::to_string(decoded->value);
                    }
                }
                else
                {
                    rep.ok   = false;
                    rep.text = "unsupported V4L2 control cid=" + std::to_string(decoded->cid);
                }
            }
        }
        const auto frame = encodeCameraRep({rep_sensor_id, ++camera_rep_seq_, steadyNowNs()}, rep);
        zmq_send(camera_rep_, frame.data(), frame.size(), ZMQ_DONTWAIT);
    }
}

}  // namespace gazebo_sim_bridge
