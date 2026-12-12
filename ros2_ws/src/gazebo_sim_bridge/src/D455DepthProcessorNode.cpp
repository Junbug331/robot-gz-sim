#include "gazebo_sim_bridge/D455DepthProcessorNode.h"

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

    noise_cfg_.baseline_m        = declare_parameter<double>("baseline_m", 0.095);
    noise_cfg_.focal_length_px   = declare_parameter<double>("focal_length_px", 446.80);
    noise_cfg_.subpixel_rms_px   = declare_parameter<double>("subpixel_rms_px", 0.08);
    noise_cfg_.floor_noise_std_m = declare_parameter<double>("floor_noise_std_m", 0.0005);
    noise_cfg_.min_depth_m       = declare_parameter<double>("min_depth_m", 0.35);
    noise_cfg_.max_depth_m       = declare_parameter<double>("max_depth_m", 6.0);
    const auto t_opt = declare_parameter<std::vector<double>>("t_color_from_depth_opt_m", {-0.059, 0.0, 0.0});
    if (t_opt.size() == 3u) t_color_from_depth_opt_m_ = {t_opt[0], t_opt[1], t_opt[2]};
    const int seed = declare_parameter<int>("rng_seed", 0x44343535);
    rng_.seed(static_cast<uint32_t>(seed));

    std::string why;
    if (!noise_cfg_.validate(why))
    {
        RCLCPP_FATAL(get_logger(), "[D455DepthProcessor] invalid noise config: %s", why.c_str());
        throw std::invalid_argument("D455DepthProcessorNode: " + why);
    }

    // Create all publishers before subscriptions so no callback can publish on an uninitialized handle.
    depth_pub_      = create_publisher<sensor_msgs::msg::Image>(ns_ + "/depth/image_rect_raw", rclcpp::QoS(10));
    depth_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(ns_ + "/depth/camera_info", rclcpp::QoS(10));
    if (enable_aligned_depth_)
    {
        aligned_pub_ =
            create_publisher<sensor_msgs::msg::Image>(ns_ + "/aligned_depth_to_color/image_raw", rclcpp::QoS(10));
        aligned_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(
            ns_ + "/aligned_depth_to_color/camera_info", rclcpp::QoS(10));
    }
    if (enable_pointcloud_)
    {
        pc_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(ns_ + "/depth/color/points", rclcpp::QoS(10));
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
            ns_ + "/color/image_raw", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::Image::SharedPtr msg) { onColorImage(msg); });
    }
    raw_depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        ns_ + "/gz_depth_raw", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Image::SharedPtr msg) { onRawDepth(msg); });

    RCLCPP_INFO(get_logger(),
                "[D455DepthProcessor] ns=%s B=%.3f m sigma_d=%.3f px range=[%.2f, %.2f] m aligned=%d pc=%d color=%d",
                ns_.c_str(), noise_cfg_.baseline_m, noise_cfg_.subpixel_rms_px, noise_cfg_.min_depth_m,
                noise_cfg_.max_depth_m, enable_aligned_depth_ ? 1 : 0, enable_pointcloud_ ? 1 : 0,
                enable_color_ ? 1 : 0);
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
    latest_color_rgb8_.assign(msg->data.begin(), msg->data.begin() + static_cast<std::ptrdiff_t>(expected));
    has_color_img_ = true;
}

void D455DepthProcessorNode::onRawDepth(const sensor_msgs::msg::Image::SharedPtr msg)
{
    if (!msg || msg->encoding != "32FC1") return;
    const std::size_t n_px = static_cast<std::size_t>(msg->width) * msg->height;
    if (n_px == 0u || msg->data.size() < n_px * sizeof(float)) return;

    gazebo_sim::StereoDepthNoiseConfig  cfg_copy;
    gazebo_sim::StereoPinholeIntrinsics d_intr;
    gazebo_sim::StereoPinholeIntrinsics c_intr;
    sensor_msgs::msg::CameraInfo        d_info;
    sensor_msgs::msg::CameraInfo        c_info;
    std::vector<uint8_t>                c_rgb;
    bool                                have_d_info = false;
    bool                                have_c_info = false;
    bool                                have_c_img  = false;
    {
        std::lock_guard<std::mutex> lock(mtx_);
        cfg_copy    = noise_cfg_;
        d_intr      = depth_intr_;
        c_intr      = color_intr_;
        d_info      = depth_info_;
        c_info      = color_info_;
        have_d_info = has_depth_info_;
        have_c_info = has_color_info_;
        have_c_img  = has_color_img_;
        if (have_c_img) c_rgb = latest_color_rgb8_;
    }

    if (require_depth_info_ && (!have_d_info || d_info.width != msg->width || d_info.height != msg->height))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for matching depth CameraInfo");
        return;
    }
    if (!have_d_info)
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

    std::vector<float> raw_floats(n_px);
    std::memcpy(raw_floats.data(), msg->data.data(), n_px * sizeof(float));

    std::vector<uint16_t> noisy_mm;
    std::string           why;
    if (!gazebo_sim::applyStereoDepthNoiseToMm(raw_floats.data(), n_px, cfg_copy, &rng_, noisy_mm, why))
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "[D455DepthProcessor] noise failed: %s", why.c_str());
        return;
    }

    sensor_msgs::msg::Image depth_out;
    depth_out.header.stamp    = msg->header.stamp;
    depth_out.header.frame_id = depth_optical_frame_;
    depth_out.height          = msg->height;
    depth_out.width           = msg->width;
    depth_out.encoding        = "16UC1";
    depth_out.is_bigendian    = 0u;
    depth_out.step            = msg->width * static_cast<uint32_t>(sizeof(uint16_t));
    depth_out.data.resize(noisy_mm.size() * sizeof(uint16_t));
    std::memcpy(depth_out.data.data(), noisy_mm.data(), depth_out.data.size());
    depth_pub_->publish(depth_out);

    d_info.header.stamp    = msg->header.stamp;
    d_info.header.frame_id = depth_optical_frame_;
    depth_info_pub_->publish(d_info);

    std::vector<uint16_t> aligned_mm;
    bool                  published_aligned = false;
    if (enable_aligned_depth_ && aligned_pub_ && have_c_info)
    {
        if (gazebo_sim::alignDepthMmToColor(noisy_mm, d_intr, c_intr, t_color_from_depth_opt_m_, aligned_mm, why))
        {
            sensor_msgs::msg::Image al_out;
            al_out.header.stamp    = msg->header.stamp;
            al_out.header.frame_id = color_optical_frame_;
            al_out.height          = c_intr.height;
            al_out.width           = c_intr.width;
            al_out.encoding        = "16UC1";
            al_out.is_bigendian    = 0u;
            al_out.step            = c_intr.width * static_cast<uint32_t>(sizeof(uint16_t));
            al_out.data.resize(aligned_mm.size() * sizeof(uint16_t));
            std::memcpy(al_out.data.data(), aligned_mm.data(), al_out.data.size());
            aligned_pub_->publish(al_out);

            c_info.header.stamp    = msg->header.stamp;
            c_info.header.frame_id = color_optical_frame_;
            aligned_info_pub_->publish(c_info);
            published_aligned = true;
        }
    }

    if (enable_pointcloud_ && pc_pub_)
    {
        std::vector<gazebo_sim::StereoPointXYZRGB> pts;
        const uint8_t *rgb_ptr = (have_c_img && have_c_info) ? c_rgb.data() : nullptr;
        std_msgs::msg::Header pc_hdr;
        pc_hdr.stamp = msg->header.stamp;
        bool ok      = false;
        if (published_aligned)
        {
            pc_hdr.frame_id = color_optical_frame_;
            ok              = gazebo_sim::buildPointCloudFromDepthMm(
                aligned_mm, c_intr, rgb_ptr, c_intr, {0.0, 0.0, 0.0}, true, pts, why);
        }
        else
        {
            pc_hdr.frame_id = depth_optical_frame_;
            ok              = gazebo_sim::buildPointCloudFromDepthMm(
                noisy_mm, d_intr, rgb_ptr, c_intr, t_color_from_depth_opt_m_, false, pts, why);
        }
        if (ok) publishPointCloud(pc_hdr, pts, rgb_ptr != nullptr);
    }
}

void D455DepthProcessorNode::publishPointCloud(const std_msgs::msg::Header &header,
                                               const std::vector<gazebo_sim::StereoPointXYZRGB> &pts,
                                               bool has_rgb)
{
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header       = header;
    cloud.height       = 1u;
    cloud.width        = static_cast<uint32_t>(pts.size());
    cloud.is_bigendian = false;
    cloud.is_dense     = true;

    const uint32_t step = has_rgb ? 16u : 12u;
    cloud.point_step    = step;
    cloud.row_step      = step * cloud.width;

    auto make_field = [](const char *name, uint32_t offset) {
        sensor_msgs::msg::PointField f;
        f.name     = name;
        f.offset   = offset;
        f.datatype = sensor_msgs::msg::PointField::FLOAT32;
        f.count    = 1u;
        return f;
    };
    cloud.fields.push_back(make_field("x", 0u));
    cloud.fields.push_back(make_field("y", 4u));
    cloud.fields.push_back(make_field("z", 8u));
    if (has_rgb) cloud.fields.push_back(make_field("rgb", 12u));

    cloud.data.resize(static_cast<std::size_t>(cloud.row_step));
    uint8_t *dst = cloud.data.data();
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
    pc_pub_->publish(cloud);
}

}  // namespace gazebo_sim_bridge
