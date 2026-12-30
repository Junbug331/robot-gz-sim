#include "FisheyeCameraPlugin.h"

#include <gazebo_sim_policy/RngSeedPolicy.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <utility>

#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Pose.hh>
#include <spdlog/spdlog.h>

namespace gazebo_sim
{

FisheyeCameraPlugin::~FisheyeCameraPlugin()
{
    if (!input_topic_.empty())
    {
        node_.Unsubscribe(input_topic_);
    }
    {
        std::lock_guard<std::mutex> lock(work_mtx_);
        shutting_down_ = true;
    }
    work_cv_.notify_all();
    if (worker_.joinable())
    {
        worker_.join();
    }
}

void FisheyeCameraPlugin::Configure(const gz::sim::Entity &entity,
                                    const std::shared_ptr<const sdf::Element> &sdf,
                                    gz::sim::EntityComponentManager &ecm,
                                    gz::sim::EventManager &)
{
        if (!sdf)
        {
            spdlog::error("[Gazebo/FisheyeCamera] missing SDF element");
            return;
        }

        input_topic_      = sdf->Get<std::string>("input_topic", "/camera_fisheye/raw_equidistant").first;
        output_topic_     = sdf->Get<std::string>("output_topic", "/camera_fisheye/image").first;
        info_topic_       = sdf->Get<std::string>("output_camera_info_topic", "/camera_fisheye/camera_info").first;
        frame_id_         = sdf->Get<std::string>("frame_id", "camera_optical_frame").first;

        const std::string lens_model = sdf->Get<std::string>("lens_model", "fisheye").first;
        FisheyeRemapConfig cfg{};
        if (lens_model == "fisheye")
        {
            cfg.lens_kind = CameraLensKind::Fisheye;
        }
        else if (lens_model == "standard")
        {
            cfg.lens_kind = CameraLensKind::Standard;
        }
        else
        {
            spdlog::error("[Gazebo/FisheyeCamera] invalid lens_model '{}' for '{}' (expected fisheye or standard)",
                          lens_model, output_topic_);
            return;
        }

        cfg.output_width              = sdf->Get<unsigned int>("width", 640u).first;
        cfg.output_height             = sdf->Get<unsigned int>("height", 360u).first;
        cfg.calib_width               = sdf->Get<unsigned int>("calib_width", 1920u).first;
        cfg.calib_height              = sdf->Get<unsigned int>("calib_height", 1080u).first;
        cfg.fx                        = sdf->Get<double>("fx", 450.0).first;
        cfg.fy                        = sdf->Get<double>("fy", 450.0).first;
        cfg.cx                        = sdf->Get<double>("cx", 960.0).first;
        cfg.cy                        = sdf->Get<double>("cy", 540.0).first;
        const double k1               = sdf->Get<double>("k1", 0.0).first;
        const double k2               = sdf->Get<double>("k2", 0.0).first;
        const double k3               = sdf->Get<double>("k3", 0.0).first;
        const double k4               = sdf->Get<double>("k4", 0.0).first;
        const double p1               = sdf->Get<double>("p1", 0.0).first;
        const double p2               = sdf->Get<double>("p2", 0.0).first;
        const double k5               = sdf->Get<double>("k5", 0.0).first;
        const double k6               = sdf->Get<double>("k6", 0.0).first;
        cfg.fisheye_k                 = {k1, k2, k3, k4};
        cfg.standard_dist             = {k1, k2, p1, p2, k3, k4, k5, k6};
        const std::string src_proj = sdf->Get<std::string>("src_projection", "equidistant").first;
        if (src_proj == "equidistant")
        {
            cfg.src_projection = SourceProjection::Equidistant;
        }
        else if (src_proj == "rectilinear")
        {
            cfg.src_projection = SourceProjection::Rectilinear;
        }
        else
        {
            spdlog::error("[Gazebo/FisheyeCamera] invalid src_projection '{}' for '{}' (expected equidistant or rectilinear)",
                          src_proj, output_topic_);
            return;
        }
        cfg.src_width                 = sdf->Get<unsigned int>("raw_width", 512u).first;
        cfg.src_height                = sdf->Get<unsigned int>("raw_height", 512u).first;
        cfg.src_cutoff_rad            = sdf->Get<double>("raw_cutoff_rad", 1.56).first;
        cfg.src_f                     = sdf->Get<double>("raw_f", 1.0 / cfg.src_cutoff_rad).first;
        cfg.src_hfov_rad              = sdf->Get<double>("src_hfov_rad", 0.0).first;
        cfg.image_circle_radius_px    = sdf->Get<double>("image_circle_radius_px", 0.0).first;
        cfg.image_circle_cx_px        = sdf->Get<double>("image_circle_cx_px", -1.0).first;
        cfg.image_circle_cy_px        = sdf->Get<double>("image_circle_cy_px", -1.0).first;
        cfg.vignette_feather_px       = sdf->Get<double>("vignette_feather_px", 24.0).first;
        cfg.barrel_rim_outer_px       = sdf->Get<double>("barrel_rim_outer_px", 0.0).first;
        cfg.barrel_rim_feather_px     = sdf->Get<double>("barrel_rim_feather_px", 20.0).first;
        cfg.barrel_rim_gain           = sdf->Get<double>("barrel_rim_gain", 0.0).first;
        cfg.natural_vignette_strength = sdf->Get<double>("natural_vignette_strength", 0.0).first;
        cfg.ir_bandpass_enabled          = sdf->Get<bool>("ir_bandpass", false).first;
        cfg.ir_background_gain           = sdf->Get<double>("ir_background_gain", 0.06).first;
        cfg.ir_highlight_knee            = sdf->Get<double>("ir_highlight_knee", 175.0).first;
        cfg.ir_highlight_gamma           = sdf->Get<double>("ir_highlight_gamma", 0.75).first;
        cfg.ir_chromatic_key_enabled     = sdf->Get<bool>("ir_chromatic_key", false).first;
        cfg.ir_coaxial_led_falloff_power = sdf->Get<double>("ir_coaxial_led_falloff_power", 0.0).first;
        cfg.ir_glare_bloom_strength      = sdf->Get<double>("ir_glare_bloom_strength", 0.0).first;
        cfg.ir_glare_bloom_radius_px     = sdf->Get<double>("ir_glare_bloom_radius_px", 48.0).first;
        const int bloom_thr              = sdf->Get<int>("ir_glare_bloom_threshold", 160).first;
        cfg.ir_glare_bloom_threshold =
            (bloom_thr < 0 || bloom_thr > 254) ? static_cast<uint8_t>(255u) : static_cast<uint8_t>(bloom_thr);
        cfg.noise_stddev              = sdf->Get<double>("noise_stddev", 0.0).first;
        cfg.motion_blur_shutter_s     = sdf->Get<double>("motion_blur_shutter_s", 0.0).first;
        cfg.motion_blur_max_px        = sdf->Get<double>("motion_blur_max_px", 48.0).first;
        const unsigned int sensor_id  = sdf->Get<unsigned int>("sensor_id", 0u).first;
        uint32_t           seed       = static_cast<uint32_t>(sdf->Get<unsigned int>("noise_seed", 0u).first);
        const char        *seed_src   = "sdf";
        if (seed == 0u)
        {
            const std::string env_key = "GAZEBO_SIM_SEED_CAMERA_" + std::to_string(sensor_id);
            if (parseEnvSeed32(env_key.c_str(), seed))
            {
                seed_src = "env";
            }
            else
            {
                seed     = resolveSeed32(0u);
                seed_src = "entropy";
            }
        }
        cfg.noise_seed = seed;

        std::string why;
        if (!remap_.configure(cfg, why))
        {
            spdlog::error("[Gazebo/FisheyeCamera] invalid config for '{}': {}", output_topic_, why);
            return;
        }

        model_entity_        = entity;
        track_link_          = gz::sim::kNullEntity;
        motion_blur_enabled_ = (cfg.motion_blur_shutter_s > 0.0);
        has_prev_yaw_        = false;
        prev_yaw_rad_        = 0.0;
        last_yaw_sim_ns_     = 0;
        latest_yaw_rate_radps_.store(0.0, std::memory_order_relaxed);
        if (motion_blur_enabled_)
        {
            gz::sim::Model model(entity);
            if (model.Valid(ecm))
            {
                track_link_ = model.LinkByName(ecm, "base_link");
                if (track_link_ == gz::sim::kNullEntity)
                {
                    const auto links = model.Links(ecm);
                    if (!links.empty()) track_link_ = links.front();
                }
                if (track_link_ != gz::sim::kNullEntity)
                {
                    gz::sim::Link(track_link_).EnableVelocityChecks(ecm, true);
                }
            }
        }

        const std::string ae_awb_cfg_path = sdf->Get<std::string>("ae_awb_config_file", "").first;
        if (!ae_awb_cfg_path.empty())
        {
            CameraAutoExposureAwbConfig ae_cfg{};
            if (!loadCameraAutoExposureAwbConfigFile(ae_awb_cfg_path, ae_cfg, why) ||
                !ae_awb_.configure(ae_cfg, why))
            {
                spdlog::error("[Gazebo/FisheyeCamera] invalid ae_awb_config_file '{}' for '{}': {}",
                              ae_awb_cfg_path, output_topic_, why);
                return;
            }
        }

        // Pre-populate reusable output Image and CameraInfo envelopes.
        out_img_.set_width(cfg.output_width);
        out_img_.set_height(cfg.output_height);
        out_img_.set_step(cfg.output_width * 3u);
        out_img_.set_pixel_format_type(gz::msgs::PixelFormatType::RGB_INT8);
        out_img_.mutable_data()->resize(
            static_cast<std::size_t>(cfg.output_width) * static_cast<std::size_t>(cfg.output_height) * 3u);

        const auto &sc = remap_.scaledIntrinsics();
        out_info_.set_width(sc.width);
        out_info_.set_height(sc.height);
        auto *dist = out_info_.mutable_distortion();
        if (sc.lens_kind == CameraLensKind::Standard)
        {
            const bool has_rational =
                (sc.standard_dist[5] != 0.0) || (sc.standard_dist[6] != 0.0) || (sc.standard_dist[7] != 0.0);
            if (has_rational)
            {
                dist->set_model(gz::msgs::CameraInfo::Distortion::RATIONAL_POLYNOMIAL);
                for (double k : sc.standard_dist) dist->add_k(k);
            }
            else
            {
                dist->set_model(gz::msgs::CameraInfo::Distortion::PLUMB_BOB);
                for (std::size_t i = 0u; i < 5u; ++i) dist->add_k(sc.standard_dist[i]);
            }
        }
        else
        {
            dist->set_model(gz::msgs::CameraInfo::Distortion::EQUIDISTANT);
            for (double k : sc.fisheye_k) dist->add_k(k);
        }

        auto *intr = out_info_.mutable_intrinsics();
        const std::array<double, 9> K = {
            sc.fx, 0.0, sc.cx,
            0.0, sc.fy, sc.cy,
            0.0, 0.0, 1.0,
        };
        for (double v : K) intr->add_k(v);

        auto *proj = out_info_.mutable_projection();
        const std::array<double, 12> P = {
            sc.fx, 0.0, sc.cx, 0.0,
            0.0, sc.fy, sc.cy, 0.0,
            0.0, 0.0, 1.0, 0.0,
        };
        for (double v : P) proj->add_p(v);

        const std::array<double, 9> R = {
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        };
        for (double v : R) out_info_.add_rectification_matrix(v);

        img_pub_ = node_.Advertise<gz::msgs::Image>(output_topic_);
        if (!info_topic_.empty())
        {
            info_pub_ = node_.Advertise<gz::msgs::CameraInfo>(info_topic_);
        }

        worker_ = std::thread([this]() { runWorkerLoop(); });

        if (!node_.Subscribe(input_topic_, &FisheyeCameraPlugin::onRawImage, this))
        {
            spdlog::error("[Gazebo/FisheyeCamera] failed to subscribe to '{}'", input_topic_);
            {
                std::lock_guard<std::mutex> lock(work_mtx_);
                shutting_down_ = true;
            }
            work_cv_.notify_all();
            if (worker_.joinable()) worker_.join();
            return;
        }

        spdlog::info(
            "[Gazebo/FisheyeCamera] active id={} model={} src_proj={} ir={} ae_awb={} blur_s={:.4f} in='{}' -> out='{}' info='{}' {}x{} "
            "(fx={:.2f} fy={:.2f} cx={:.2f} cy={:.2f}, active_px={}, noise_seed={}({}))",
            sensor_id, lens_model, src_proj, cfg.ir_bandpass_enabled ? "on" : "off",
            ae_awb_.enabled() ? "on" : "off", cfg.motion_blur_shutter_s,
            input_topic_, output_topic_, info_topic_, sc.width, sc.height,
            sc.fx, sc.fy, sc.cx, sc.cy, remap_.activePixelCount(), cfg.noise_seed, seed_src);
}

void FisheyeCameraPlugin::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &)
{
    has_prev_yaw_    = false;
    prev_yaw_rad_    = 0.0;
    last_yaw_sim_ns_ = 0;
    latest_yaw_rate_radps_.store(0.0, std::memory_order_relaxed);
}

void FisheyeCameraPlugin::PostUpdate(const gz::sim::UpdateInfo &info,
                                     const gz::sim::EntityComponentManager &ecm)
{
    if (!motion_blur_enabled_) return;
    if (info.paused)
    {
        has_prev_yaw_ = false;
        latest_yaw_rate_radps_.store(0.0, std::memory_order_relaxed);
        return;
    }

    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (last_yaw_sim_ns_ > 0 && sim_ns < last_yaw_sim_ns_)
    {
        has_prev_yaw_ = false;
        latest_yaw_rate_radps_.store(0.0, std::memory_order_relaxed);
    }

    if (track_link_ != gz::sim::kNullEntity)
    {
        const auto ang_v = gz::sim::Link(track_link_).WorldAngularVelocity(ecm);
        if (ang_v.has_value() && std::isfinite(ang_v->Z()) && std::abs(ang_v->Z()) > 1e-6)
        {
            has_prev_yaw_    = false;
            last_yaw_sim_ns_ = sim_ns;
            latest_yaw_rate_radps_.store(ang_v->Z(), std::memory_order_relaxed);
            return;
        }
    }

    const gz::sim::Entity pose_ent = (track_link_ != gz::sim::kNullEntity) ? track_link_ : model_entity_;
    if (pose_ent != gz::sim::kNullEntity && ecm.EntityHasComponentType(pose_ent, gz::sim::components::Pose::typeId))
    {
        const double yaw = gz::sim::worldPose(pose_ent, ecm).Rot().Yaw();
        if (std::isfinite(yaw))
        {
            double wz = 0.0;
            if (has_prev_yaw_ && sim_ns > last_yaw_sim_ns_)
            {
                const double dt_s = static_cast<double>(sim_ns - last_yaw_sim_ns_) * 1e-9;
                if (dt_s > 1e-6 && dt_s <= 0.5)
                {
                    constexpr double kPi    = 3.14159265358979323846;
                    constexpr double kTwoPi = 6.28318530717958647692;
                    double           dyaw   = std::fmod(yaw - prev_yaw_rad_ + kPi, kTwoPi);
                    if (dyaw < 0.0) dyaw += kTwoPi;
                    dyaw -= kPi;
                    wz = dyaw / dt_s;
                }
            }
            prev_yaw_rad_    = yaw;
            has_prev_yaw_    = true;
            last_yaw_sim_ns_ = sim_ns;
            latest_yaw_rate_radps_.store(std::isfinite(wz) ? wz : 0.0, std::memory_order_relaxed);
            return;
        }
    }

    latest_yaw_rate_radps_.store(0.0, std::memory_order_relaxed);
}

void FisheyeCameraPlugin::onRawImage(const gz::msgs::Image &msg)
{
    if (msg.pixel_format_type() != gz::msgs::PixelFormatType::RGB_INT8) return;
    const std::size_t need =
        static_cast<std::size_t>(msg.width()) * static_cast<std::size_t>(msg.height()) * 3u;
    if (msg.width() < 2u || msg.height() < 2u || msg.data().size() < need) return;

    // Copy into our dedicated producer slot OUTSIDE work_mtx_ so mutex hold time is O(1).
    gz::msgs::Image &dst = frame_slots_[write_idx_];
    dst.set_width(msg.width());
    dst.set_height(msg.height());
    dst.set_step(msg.step());
    dst.set_pixel_format_type(msg.pixel_format_type());
    dst.mutable_header()->CopyFrom(msg.header());
    dst.mutable_data()->assign(msg.data().data(), need);

    {
        std::lock_guard<std::mutex> lock(work_mtx_);
        if (shutting_down_) return;
        std::swap(write_idx_, ready_idx_);
        has_pending_ = true;
    }
    work_cv_.notify_one();
}

void FisheyeCameraPlugin::runWorkerLoop()
{
    while (true)
    {
        {
            std::unique_lock<std::mutex> lock(work_mtx_);
            work_cv_.wait(lock, [this]() { return shutting_down_ || has_pending_; });
            if (shutting_down_) break;
            std::swap(read_idx_, ready_idx_);
            has_pending_ = false;
        }
        if (!remap_.configured()) continue;

        const gz::msgs::Image &msg = frame_slots_[read_idx_];
        auto *dst_bytes = reinterpret_cast<uint8_t *>(out_img_.mutable_data()->data());
        const double yaw_rate = latest_yaw_rate_radps_.load(std::memory_order_relaxed);
        if (!remap_.remapRgb8(reinterpret_cast<const uint8_t *>(msg.data().data()),
                              msg.width(), msg.height(), dst_bytes, yaw_rate))
        {
            continue;
        }
        if (ae_awb_.enabled())
        {
            const auto  &st = msg.header().stamp();
            const double sim_t =
                static_cast<double>(st.sec()) + static_cast<double>(st.nsec()) * 1e-9;
            ae_awb_.processRgb8(dst_bytes, out_img_.width(), out_img_.height(), sim_t);
        }

        // Preserve exact simulation timestamp and stamp frame_id on both Image and CameraInfo.
        out_img_.clear_header();
        out_img_.mutable_header()->mutable_stamp()->CopyFrom(msg.header().stamp());
        if (!frame_id_.empty())
        {
            auto *kv = out_img_.mutable_header()->add_data();
            kv->set_key("frame_id");
            kv->add_value(frame_id_);
        }
        img_pub_.Publish(out_img_);

        if (info_pub_.Valid())
        {
            out_info_.clear_header();
            out_info_.mutable_header()->CopyFrom(out_img_.header());
            info_pub_.Publish(out_info_);
        }
    }
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::FisheyeCameraPlugin,
              gz::sim::System,
              gazebo_sim::FisheyeCameraPlugin::ISystemConfigure,
              gazebo_sim::FisheyeCameraPlugin::ISystemPostUpdate,
              gazebo_sim::FisheyeCameraPlugin::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::FisheyeCameraPlugin, "gazebo_sim::FisheyeCameraPlugin")
