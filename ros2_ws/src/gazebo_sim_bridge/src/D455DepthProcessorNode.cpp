#include "gazebo_sim_bridge/D455DepthProcessorNode.h"
#include "gazebo_sim_policy/RngSeedPolicy.h"

#include <cmath>
#include <cstring>
#include <stdexcept>

namespace gazebo_sim_bridge
{
namespace
{

gazebo_sim::StereoPinholeIntrinsics intrinsicsFromCameraInfo(const sensor_msgs::msg::CameraInfo &info)
{
    gazebo_sim::StereoPinholeIntrinsics intr{};
    intr.width  = info.width;
    intr.height = info.height;
    intr.fx     = info.k[0];
    intr.fy     = info.k[4];
    intr.cx     = info.k[2];
    intr.cy     = info.k[5];
    return intr;
}

}  // namespace

D455DepthProcessorNode::D455DepthProcessorNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("d455_depth_processor_node", options)
{
    ns_                  = declare_parameter<std::string>("topic_ns", "/front_d455");
    depth_optical_frame_ = declare_parameter<std::string>("depth_optical_frame", "front_d455_depth_optical_frame");
    color_optical_frame_ = declare_parameter<std::string>("color_optical_frame", "front_d455_color_optical_frame");
    enable_aligned_depth_ = declare_parameter<bool>("enable_aligned_depth", false);
    enable_pointcloud_    = declare_parameter<bool>("enable_pointcloud", false);
    require_depth_info_ = declare_parameter<bool>("require_depth_info", false);
    enable_color_         = declare_parameter<bool>("enable_color", false);

    noise_cfg_.baseline_m             = declare_parameter<double>("baseline_m", 0.095);
    noise_cfg_.focal_length_px        = declare_parameter<double>("focal_length_px", 446.80);
    noise_cfg_.subpixel_rms_px        = declare_parameter<double>("subpixel_rms_px", 0.08);
    noise_cfg_.floor_noise_std_m      = declare_parameter<double>("floor_noise_std_m", 0.0005);
    noise_cfg_.min_depth_m            = declare_parameter<double>("min_depth_m", 0.35);
    noise_cfg_.max_depth_m            = declare_parameter<double>("max_depth_m", 6.0);
    noise_cfg_.edge_jump_m            = declare_parameter<double>("edge_jump_m", 0.15);
    noise_cfg_.edge_flying_pixel_prob = declare_parameter<double>("edge_flying_pixel_prob", 0.0);
    noise_cfg_.edge_dropout_prob      = declare_parameter<double>("edge_dropout_prob", 0.0);
    noise_cfg_.edge_noise_std_m       = declare_parameter<double>("edge_noise_std_m", 0.0);
    noise_cfg_.glare_dropout_prob     = declare_parameter<double>("glare_dropout_prob", 0.0);
    noise_cfg_.far_dropout_prob       = declare_parameter<double>("far_dropout_prob", 0.0);
    const auto t_opt = declare_parameter<std::vector<double>>("t_color_from_depth_opt_m", {-0.059, 0.0, 0.0});
    if (t_opt.size() == 3u) color_opt_t_depth_opt_m_ = {t_opt[0], t_opt[1], t_opt[2]};
    const int64_t raw_seed = declare_parameter<int64_t>("rng_seed", 0LL);
    if (raw_seed < 0LL || raw_seed > 0xFFFFFFFFLL)
    {
        RCLCPP_FATAL(get_logger(), "[D455DepthProcessor] invalid rng_seed=%lld (expected 0..4294967295)",
                     static_cast<long long>(raw_seed));
        throw std::invalid_argument("D455DepthProcessorNode: rng_seed out of uint32 range");
    }
    bool seed_from_entropy = false;
    rng_seed_              = gazebo_sim::resolveSeed32(static_cast<uint32_t>(raw_seed), &seed_from_entropy);
    rng_.seed(rng_seed_);

    std::string why;
    if (!noise_cfg_.validate(why))
    {
        RCLCPP_FATAL(get_logger(), "[D455DepthProcessor] invalid noise config: %s", why.c_str());
        throw std::invalid_argument("D455DepthProcessorNode: " + why);
    }

    // Publish RELIABLE with KeepLast(2) so both BEST_EFFORT (SensorDataQoS) and RELIABLE
    // subscribers match under RxO rules without accumulating a deep multi-megabyte frame backlog.
    const auto pub_qos     = rclcpp::QoS(rclcpp::KeepLast(2)).reliable().durability_volatile();
    const auto img_sub_qos = rclcpp::SensorDataQoS().keep_last(2);

    // Create all publishers before subscriptions so no callback can publish on an uninitialized handle.
    depth_pub_      = create_publisher<sensor_msgs::msg::Image>(ns_ + "/depth/image_rect_raw", pub_qos);
    depth_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(ns_ + "/depth/camera_info", pub_qos);
    if (enable_aligned_depth_)
    {
        aligned_pub_ =
            create_publisher<sensor_msgs::msg::Image>(ns_ + "/aligned_depth_to_color/image_raw", pub_qos);
        aligned_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
            ns_ + "/aligned_depth_to_color/camera_info", pub_qos);
    }
    if (enable_pointcloud_)
    {
        pc_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(ns_ + "/depth/color/points", pub_qos);
    }

    raw_depth_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        ns_ + "/gz_depth_raw/camera_info", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) { onDepthInfo(msg); });
    if (enable_color_ || enable_aligned_depth_)
    {
        color_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
            ns_ + "/color/camera_info", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) { onColorInfo(msg); });
    }
    if (enable_color_)
    {
        color_sub_ = create_subscription<sensor_msgs::msg::Image>(
            ns_ + "/color/image_raw", img_sub_qos,
            [this](const sensor_msgs::msg::Image::SharedPtr msg) { onColorImage(msg); });
    }
    raw_depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        ns_ + "/gz_depth_raw", img_sub_qos,
        [this](const sensor_msgs::msg::Image::SharedPtr msg) { onRawDepth(msg); });

    RCLCPP_INFO(get_logger(),
                "[D455DepthProcessor] ns=%s B=%.3f m sigma_d=%.3f px range=[%.2f, %.2f] m "
                "edge=(drop=%.3f,fly=%.3f,noise=%.4fm,jump=%.2fm) glare=%.3f far=%.3f "
                "aligned=%d pc=%d color=%d rng_seed=%u(%s)",
                ns_.c_str(), noise_cfg_.baseline_m, noise_cfg_.subpixel_rms_px, noise_cfg_.min_depth_m,
                noise_cfg_.max_depth_m, noise_cfg_.edge_dropout_prob, noise_cfg_.edge_flying_pixel_prob,
                noise_cfg_.edge_noise_std_m, noise_cfg_.edge_jump_m, noise_cfg_.glare_dropout_prob,
                noise_cfg_.far_dropout_prob, enable_aligned_depth_ ? 1 : 0, enable_pointcloud_ ? 1 : 0,
                enable_color_ ? 1 : 0, rng_seed_, seed_from_entropy ? "entropy" : "explicit");
}

void D455DepthProcessorNode::onDepthInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
    if (!msg) return;
    std::lock_guard<std::mutex> lock(mtx_);
    depth_info_              = *msg;
    depth_info_.header.frame_id = depth_optical_frame_;
    depth_intr_              = intrinsicsFromCameraInfo(*msg);
    has_depth_info_ = depth_intr_.valid();
    if (has_depth_info_)
    {
        noise_cfg_.focal_length_px = depth_intr_.fx;
    }
}

void D455DepthProcessorNode::onColorInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
    if (!msg) return;
    std::lock_guard<std::mutex> lock(mtx_);
    color_info_                 = *msg;
    color_info_.header.frame_id = color_optical_frame_;
    color_intr_                 = intrinsicsFromCameraInfo(*msg);
    has_color_info_             = color_intr_.valid();
}

void D455DepthProcessorNode::onColorImage(const sensor_msgs::msg::Image::SharedPtr msg)
{
    if (!msg || msg->encoding != "rgb8") return;
    const std::size_t expected = static_cast<std::size_t>(msg->width) * msg->height * 3u;
    if (msg->data.size() < expected) return;
    std::lock_guard<std::mutex> lock(mtx_);
    latest_color_msg_ = msg;
}

void D455DepthProcessorNode::onRawDepth(const sensor_msgs::msg::Image::SharedPtr msg)
{
    if (!msg || msg->encoding != "32FC1") return;
    const std::size_t n_px = static_cast<std::size_t>(msg->width) * msg->height;
    if (n_px == 0u || msg->data.size() < n_px * sizeof(float)) return;

    const bool depth_sub   = depth_pub_ && depth_pub_->get_subscription_count() > 0u;
    const bool d_info_sub  = depth_info_pub_ && depth_info_pub_->get_subscription_count() > 0u;
    const bool aligned_sub = enable_aligned_depth_ && aligned_pub_ && aligned_pub_->get_subscription_count() > 0u;
    const bool a_info_sub  =
        enable_aligned_depth_ && aligned_info_pub_ && aligned_info_pub_->get_subscription_count() > 0u;
    const bool pc_sub = enable_pointcloud_ && pc_pub_ && pc_pub_->get_subscription_count() > 0u;
    if (!depth_sub && !d_info_sub && !aligned_sub && !a_info_sub && !pc_sub) return;

    gazebo_sim::StereoDepthNoiseConfig      cfg_copy;
    gazebo_sim::StereoPinholeIntrinsics     d_intr;
    gazebo_sim::StereoPinholeIntrinsics     c_intr;
    sensor_msgs::msg::CameraInfo            d_info;
    sensor_msgs::msg::CameraInfo            c_info;
    sensor_msgs::msg::Image::ConstSharedPtr color_msg;
    bool                                    have_d_info = false;
    bool                                    have_c_info = false;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        cfg_copy    = noise_cfg_;
        d_intr      = depth_intr_;
        c_intr      = color_intr_;
        d_info      = depth_info_;
        c_info      = color_info_;
        have_d_info = has_depth_info_;
        have_c_info = has_color_info_;
        if (pc_sub && have_c_info)
        {
            color_msg = latest_color_msg_;
        }
    }

    const bool depth_info_matches = have_d_info && d_info.width == msg->width && d_info.height == msg->height;
    if (require_depth_info_ && !depth_info_matches)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for matching depth CameraInfo");
        return;
    }
    if (!depth_info_matches)
    {
        constexpr double kDefaultHfovRad = 87.0 * 3.14159265358979323846 / 180.0;
        const double fx = static_cast<double>(msg->width) / (2.0 * std::tan(0.5 * kDefaultHfovRad));
        d_intr = gazebo_sim::StereoPinholeIntrinsics{
            msg->width, msg->height, fx, fx, 0.5 * msg->width, 0.5 * msg->height};
        cfg_copy.focal_length_px = fx;
        d_info.width             = msg->width;
        d_info.height            = msg->height;
        d_info.distortion_model  = "plumb_bob";
        d_info.d                 = {0.0, 0.0, 0.0, 0.0, 0.0};
        d_info.k                 = {fx, 0.0, d_intr.cx, 0.0, fx, d_intr.cy, 0.0, 0.0, 1.0};
        d_info.r                 = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        d_info.p                 = {fx, 0.0, d_intr.cx, 0.0, 0.0, fx, d_intr.cy, 0.0, 0.0, 0.0, 1.0, 0.0};
    }

    std::string why;
    if (depth_sub || aligned_sub || pc_sub)
    {
        const float *raw_depth_ptr = nullptr;
        if ((reinterpret_cast<std::uintptr_t>(msg->data.data()) % alignof(float)) == 0u)
        {
            raw_depth_ptr = reinterpret_cast<const float *>(msg->data.data());
        }
        else
        {
            raw_floats_buf_.resize(n_px);
            std::memcpy(raw_floats_buf_.data(), msg->data.data(), n_px * sizeof(float));
            raw_depth_ptr = raw_floats_buf_.data();
        }

        if (!gazebo_sim::applyStereoDepthNoise2DToMm(
                raw_depth_ptr, msg->width, msg->height, cfg_copy, &rng_, noisy_mm_buf_, why))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "[D455DepthProcessor] noise failed: %s",
                                 why.c_str());
            return;
        }
    }

    if (d_info_sub)
    {
        d_info.header.stamp    = msg->header.stamp;
        d_info.header.frame_id = depth_optical_frame_;
        depth_info_pub_->publish(d_info);
    }

    if (depth_sub)
    {
        depth_out_msg_.header.stamp    = msg->header.stamp;
        depth_out_msg_.header.frame_id = depth_optical_frame_;
        depth_out_msg_.height          = msg->height;
        depth_out_msg_.width           = msg->width;
        depth_out_msg_.encoding        = "16UC1";
        depth_out_msg_.is_bigendian    = 0u;
        depth_out_msg_.step            = msg->width * static_cast<uint32_t>(sizeof(uint16_t));
        depth_out_msg_.data.resize(noisy_mm_buf_.size() * sizeof(uint16_t));
        std::memcpy(depth_out_msg_.data.data(), noisy_mm_buf_.data(), depth_out_msg_.data.size());
        depth_pub_->publish(depth_out_msg_);
    }

    bool have_aligned_mm = false;
    if (enable_aligned_depth_ && have_c_info)
    {
        if (aligned_sub || pc_sub)
        {
            if (gazebo_sim::alignDepthMmToColor(noisy_mm_buf_, d_intr, c_intr, color_opt_t_depth_opt_m_, aligned_mm_buf_,
                                                why))
            {
                have_aligned_mm = true;
                if (aligned_sub)
                {
                    aligned_out_msg_.header.stamp    = msg->header.stamp;
                    aligned_out_msg_.header.frame_id = color_optical_frame_;
                    aligned_out_msg_.height          = c_intr.height;
                    aligned_out_msg_.width           = c_intr.width;
                    aligned_out_msg_.encoding        = "16UC1";
                    aligned_out_msg_.is_bigendian    = 0u;
                    aligned_out_msg_.step            = c_intr.width * static_cast<uint32_t>(sizeof(uint16_t));
                    aligned_out_msg_.data.resize(aligned_mm_buf_.size() * sizeof(uint16_t));
                    std::memcpy(aligned_out_msg_.data.data(), aligned_mm_buf_.data(), aligned_out_msg_.data.size());
                    aligned_pub_->publish(aligned_out_msg_);
                }
            }
        }
        if (a_info_sub)
        {
            c_info.header.stamp    = msg->header.stamp;
            c_info.header.frame_id = color_optical_frame_;
            aligned_info_pub_->publish(c_info);
        }
    }

    if (pc_sub)
    {
        const std::size_t expected_rgb_bytes =
            static_cast<std::size_t>(c_intr.width) * static_cast<std::size_t>(c_intr.height) * 3u;
        const uint8_t *rgb_ptr =
            (color_msg && have_c_info && expected_rgb_bytes > 0u && color_msg->width == c_intr.width &&
             color_msg->height == c_intr.height && color_msg->data.size() >= expected_rgb_bytes)
                ? color_msg->data.data()
                : nullptr;
        std_msgs::msg::Header pc_hdr;
        pc_hdr.stamp = msg->header.stamp;
        bool ok      = false;
        if (have_aligned_mm)
        {
            pc_hdr.frame_id = color_optical_frame_;
            ok              = gazebo_sim::buildPointCloudFromDepthMm(
                aligned_mm_buf_, c_intr, rgb_ptr, c_intr, {0.0, 0.0, 0.0}, true, pc_pts_buf_, why);
        }
        else
        {
            pc_hdr.frame_id = depth_optical_frame_;
            ok              = gazebo_sim::buildPointCloudFromDepthMm(
                noisy_mm_buf_, d_intr, rgb_ptr, c_intr, color_opt_t_depth_opt_m_, false, pc_pts_buf_, why);
        }
        if (ok) publishPointCloud(pc_hdr, pc_pts_buf_, rgb_ptr != nullptr);
    }
}

void D455DepthProcessorNode::publishPointCloud(const std_msgs::msg::Header &header,
                                               const std::vector<gazebo_sim::StereoPointXYZRGB> &pts,
                                               bool has_rgb)
{
    pc_out_msg_.header       = header;
    pc_out_msg_.height       = 1u;
    pc_out_msg_.width        = static_cast<uint32_t>(pts.size());
    pc_out_msg_.is_bigendian = false;
    pc_out_msg_.is_dense     = true;

    const uint32_t step = has_rgb ? 16u : 12u;
    pc_out_msg_.point_step = step;
    pc_out_msg_.row_step   = step * pc_out_msg_.width;

    const int rgb_flag = has_rgb ? 1 : 0;
    if (cached_pc_has_rgb_ != rgb_flag)
    {
        auto make_field = [](const char *name, uint32_t offset) {
            sensor_msgs::msg::PointField f;
            f.name     = name;
            f.offset   = offset;
            f.datatype = sensor_msgs::msg::PointField::FLOAT32;
            f.count    = 1u;
            return f;
        };
        pc_out_msg_.fields.clear();
        pc_out_msg_.fields.push_back(make_field("x", 0u));
        pc_out_msg_.fields.push_back(make_field("y", 4u));
        pc_out_msg_.fields.push_back(make_field("z", 8u));
        if (has_rgb) pc_out_msg_.fields.push_back(make_field("rgb", 12u));
        cached_pc_has_rgb_ = rgb_flag;
    }

    pc_out_msg_.data.resize(static_cast<std::size_t>(pc_out_msg_.row_step));
    uint8_t *dst = pc_out_msg_.data.data();
    for (const auto &p : pts)
    {
        std::memcpy(dst + 0u, &p.x, 4u);
        std::memcpy(dst + 4u, &p.y, 4u);
        std::memcpy(dst + 8u, &p.z, 4u);
        if (has_rgb)
        {
            const float rgb_f = gazebo_sim::packRgbFloat(p.rgb_packed);
            std::memcpy(dst + 12u, &rgb_f, 4u);
        }
        dst += step;
    }
    pc_pub_->publish(pc_out_msg_);
}

}  // namespace gazebo_sim_bridge
