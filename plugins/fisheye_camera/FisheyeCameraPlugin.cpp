#include <gazebo_sim_policy/FisheyeCameraRemap.h>
#include <gazebo_sim_policy/RngSeedPolicy.h>

#include <array>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>
#include <spdlog/spdlog.h>

namespace gazebo_sim
{

class FisheyeCameraPlugin final : public gz::sim::System,
                                  public gz::sim::ISystemConfigure
{
public:
    ~FisheyeCameraPlugin() override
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

    void Configure(const gz::sim::Entity &,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &,
                   gz::sim::EventManager &) override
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
        cfg.src_width                 = sdf->Get<unsigned int>("raw_width", 512u).first;
        cfg.src_height                = sdf->Get<unsigned int>("raw_height", 512u).first;
        cfg.src_cutoff_rad            = sdf->Get<double>("raw_cutoff_rad", 1.56).first;
        cfg.src_f                     = sdf->Get<double>("raw_f", 1.0 / cfg.src_cutoff_rad).first;
        cfg.image_circle_radius_px    = sdf->Get<double>("image_circle_radius_px", 0.0).first;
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
        cfg.noise_stddev              = sdf->Get<double>("noise_stddev", 0.0).first;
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
            dist->set_model(gz::msgs::CameraInfo::Distortion::PLUMB_BOB);
            for (std::size_t i = 0u; i < 5u; ++i) dist->add_k(sc.standard_dist[i]);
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
            "[Gazebo/FisheyeCamera] active id={} model={} ir={} in='{}' -> out='{}' info='{}' {}x{} "
            "(fx={:.2f} fy={:.2f} cx={:.2f} cy={:.2f}, active_px={}, noise_seed={}({}))",
            sensor_id, lens_model, cfg.ir_bandpass_enabled ? "on" : "off",
            input_topic_, output_topic_, info_topic_, sc.width, sc.height,
            sc.fx, sc.fy, sc.cx, sc.cy, remap_.activePixelCount(), cfg.noise_seed, seed_src);
    }

private:
    void onRawImage(const gz::msgs::Image &msg)
    {
        if (msg.pixel_format_type() != gz::msgs::PixelFormatType::RGB_INT8) return;
        const std::size_t need =
            static_cast<std::size_t>(msg.width()) * static_cast<std::size_t>(msg.height()) * 3u;
        if (msg.width() < 2u || msg.height() < 2u || msg.data().size() < need) return;

        {
            std::lock_guard<std::mutex> lock(work_mtx_);
            if (shutting_down_) return;
            // Latest-frame overwrite keeps gz-transport's receive thread non-blocking for wheel_cmd.
            pending_img_ = msg;
            has_pending_ = true;
        }
        work_cv_.notify_one();
    }

    void runWorkerLoop()
    {
        while (true)
        {
            gz::msgs::Image msg;
            {
                std::unique_lock<std::mutex> lock(work_mtx_);
                work_cv_.wait(lock, [this]() { return shutting_down_ || has_pending_; });
                if (shutting_down_) break;
                msg = std::move(pending_img_);
                has_pending_ = false;
            }
            if (!remap_.configured()) continue;

            auto *dst_bytes = reinterpret_cast<uint8_t *>(out_img_.mutable_data()->data());
            if (!remap_.remapRgb8(reinterpret_cast<const uint8_t *>(msg.data().data()),
                                  msg.width(), msg.height(), dst_bytes))
            {
                continue;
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

    gz::transport::Node            node_;
    gz::transport::Node::Publisher img_pub_;
    gz::transport::Node::Publisher info_pub_;
    std::string                    input_topic_;
    std::string                    output_topic_;
    std::string                    info_topic_;
    std::string                    frame_id_;

    std::mutex                     work_mtx_;
    std::condition_variable        work_cv_;
    bool                           shutting_down_ = false;
    bool                           has_pending_   = false;
    gz::msgs::Image                pending_img_;
    std::thread                    worker_;
    FisheyeCameraRemap             remap_;
    gz::msgs::Image                out_img_;
    gz::msgs::CameraInfo           out_info_;
};

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::FisheyeCameraPlugin,
              gz::sim::System,
              gazebo_sim::FisheyeCameraPlugin::ISystemConfigure)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::FisheyeCameraPlugin, "gazebo_sim::FisheyeCameraPlugin")
