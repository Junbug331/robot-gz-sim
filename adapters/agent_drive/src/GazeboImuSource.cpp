#include "gazebo_sim/GazeboImuSource.h"

#include "imu_driver/ImuSourceConfig.h"
#include "imu_driver/imu_abstract/ImuExtrinsic.h"

#include <spdlog/fmt/fmt.h>
#include <spdlog/spdlog.h>
#include <yaml_read/yaml_read.h>

#include <cmath>
#include <utility>
#include <vector>

namespace agent_drive::gazebo_sim
{

namespace
{

constexpr const char *kTag       = "GazeboIMU";
constexpr const char *kConfigKey = "gazebo";

const char *headingZeroName(sensors::OnchipHeadingZero zero)
{
    switch (zero)
    {
        case sensors::OnchipHeadingZero::Magnetic:
            return "magnetic north";
        case sensors::OnchipHeadingZero::AtStreamStart:
            return "the heading at stream start";
        case sensors::OnchipHeadingZero::Fixed:
            return "a fixed reference heading";
    }
    return "?";
}

int64_t msSince(std::chrono::steady_clock::time_point since)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - since).count();
}

}  // namespace

GazeboImuConfig loadGazeboImuConfigFromYaml(const YAML::Node &cfg)
{
    GazeboImuConfig config;
    config.endpoint = yaml_read::Section(cfg)["imu"][kConfigKey]["endpoint"].get<std::string>(config.endpoint);
    const sensors::ImuMountResolution mount = sensors::resolveImuMountFromYaml(cfg, kConfigKey);
    if (!mount.reject.empty())
        spdlog::error("[GazeboIMU] imu.gazebo.b_T_imu REJECTED ({}) -- emitting with identity default", mount.reject);
    config.b_R_imu = mount.R;
    const yaml_read::Section stamp_node = yaml_read::Section(cfg)["imu"][kConfigKey]["stamp_path"];
    const auto               stamp_read = stamp_node.read<std::string>();
    if (stamp_read.status == yaml_read::ReadStatus::Malformed)
        stamp_node.refuse("must be 'sample_clock' or 'device_clock'");
    if (stamp_read.ok())
    {
        if (stamp_read.value == "device_clock")
            config.stamp_path = sensors::StampPath::DEVICE_CLOCK;
        else if (stamp_read.value != "sample_clock")
            stamp_node.refuse("must be 'sample_clock' or 'device_clock', got '" + stamp_read.value + "'");
    }
    if (!config.b_R_imu.isIdentity(1e-12))
    {
        const Eigen::Matrix3d &R = config.b_R_imu;
        spdlog::info(
            "[GazeboIMU] emission extrinsic b_R_imu = [{:.3f} {:.3f} {:.3f}; {:.3f} {:.3f} {:.3f}; {:.3f} {:.3f} {:.3f}]",
            R(0, 0), R(0, 1), R(0, 2), R(1, 0), R(1, 1), R(1, 2), R(2, 0), R(2, 1), R(2, 2));
    }
    config.onchip = sensors::onchipOrientation(cfg, kConfigKey, config.b_R_imu);
    if (config.onchip)
        spdlog::info("[GazeboIMU] on-chip orientation: world map det {:+.0f}, heading zero {}",
                     config.onchip->world_map.determinant(), headingZeroName(config.onchip->heading_zero));
    else
        spdlog::warn("[GazeboIMU] no on-chip orientation for b_T_imu det {:+.0f}; gyro+accel are unaffected",
                     config.b_R_imu.determinant());
    return config;
}

rovi::imu::ImuSample deviceSampleFromMessage(const gazebo_sim_link::ImuSampleMsg &msg)
{
    rovi::imu::ImuSample sample;
    sample.gx = msg.gyro_rad_s[0];
    sample.gy = msg.gyro_rad_s[1];
    sample.gz = msg.gyro_rad_s[2];
    sample.ax = msg.accel_mps2[0];
    sample.ay = msg.accel_mps2[1];
    sample.az = msg.accel_mps2[2];
    return sample;
}

std::optional<Eigen::Quaterniond> robotOrientationFromMessage(const gazebo_sim_link::ImuSampleMsg &msg,
                                                              const std::optional<sensors::OnchipOrientation> &onchip,
                                                              const Eigen::Matrix3d &b_R_imu)
{
    if (!onchip || (msg.flags & gazebo_sim_link::kImuFlagOrientationValid) == 0) return std::nullopt;
    const auto &q = msg.quat_xyzw;
    // Wire stores [qx, qy, qz, qw]; Eigen::Quaterniond constructor takes (w, x, y, z).
    const Eigen::Quaterniond q_dev(q[3], q[0], q[1], q[2]);
    const double             norm = q_dev.norm();
    if (!std::isfinite(norm) || !(norm > 1e-9)) return std::nullopt;
    Eigen::Quaterniond q_robot;
    if (!sensors::remapOnchipOrientation(onchip->world_map, b_R_imu, q_dev.normalized(), q_robot)) return std::nullopt;
    return q_robot;
}

GazeboImuSource::GazeboImuSource(GazeboImuConfig config) : config_(std::move(config)), subscriber_(config_.endpoint)
{
    spdlog::info("[GazeboIMU] init endpoint='{}' nominal_hz={:.1f}", config_.endpoint, config_.nominal_hz);
}

GazeboImuSource::~GazeboImuSource()
{
    if (!started_.load()) return;
    subscriber_.close();
    spdlog::info("[GazeboIMU] reading_stopped session_ms={} total_packets={} dropped_frames={} stamps_after_arrival={}",
                 msSince(open_time_), emission_.count(), refused_.total(), clamped_.total());
    emission_.logSessionStampTiming(std::chrono::steady_clock::now());
    spdlog::info("[GazeboIMU] close endpoint='{}'", config_.endpoint);
}

bool GazeboImuSource::startAndWaitForData(DataCallback data_cb, std::chrono::milliseconds timeout,
                                          const std::function<bool()> &init_predicate)
{
    if (started_.exchange(true))
    {
        spdlog::error("[GazeboIMU] startAndWaitForData called twice -- refused");
        return false;
    }
    emission_.install(std::move(data_cb));
    emission_.setExtrinsic(config_.b_R_imu);
    emission_.describeStamps(kTag, config_.stamp_path,
                             config_.stamp_path == sensors::StampPath::SAMPLE_CLOCK ? 0.0 : config_.nominal_hz);
    if (config_.stamp_path == sensors::StampPath::SAMPLE_CLOCK)
        spdlog::info("[GazeboIMU] stamps derived from SampleClock arrivals (matching WT901 path)");
    else
        spdlog::info("[GazeboIMU] stamps taken from Gazebo CLOCK_MONOTONIC sample timestamps");
    open_time_ = std::chrono::steady_clock::now();
    health_.noteOpened(open_time_);
    spdlog::info("[GazeboIMU] open_attempt endpoint='{}'", config_.endpoint);
    std::string reason;
    if (!subscriber_.open(reason))
    {
        spdlog::error("[GazeboIMU] open_failed endpoint='{}' reason='{}'", config_.endpoint, reason);
        return false;
    }
    subscriber_.start(
        [this](const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival) {
            onFrame(bytes, size, arrival);
        },
        gazebo_sim_link::Delivery::EveryFrame,
        [this](const std::string &failure) {
            spdlog::error("[GazeboIMU] reading ended endpoint='{}': {}", config_.endpoint, failure);
        });
    spdlog::info("[GazeboIMU] open_success endpoint='{}' (simulator binds it; samples start when it publishes)",
                 config_.endpoint);
    return sensors::waitForInit(kTag, timeout, init_predicate, [this] { return emission_.count(); }, stopCheck());
}

void GazeboImuSource::emitHealthIfDue()
{
    const auto now = std::chrono::steady_clock::now();
    if (health_.emitIfDue(
            now, emission_.count(),
            fmt::format(" dropped_frames={} stamps_after_arrival={}", refused_.total(), clamped_.total())) &&
        emission_.count() > 0)
        emission_.logStampTiming(now);
}

void GazeboImuSource::onFrame(const uint8_t *bytes, std::size_t size, std::chrono::steady_clock::time_point arrival)
{
    std::string refusal;
    const auto  decoded = gazebo_sim_link::decodeImuSample(bytes, size, refusal);
    if (!decoded)
    {
        if (refused_.note())
            spdlog::warn("[GazeboIMU] frame dropped: {} (dropped so far: {})", refusal, refused_.total());
        return;
    }
    auto stamp = gazebo_sim_link::steadyFromMonotonicNs(decoded->header.stamp_mono_ns);
    if (config_.stamp_path == sensors::StampPath::DEVICE_CLOCK && stamp > arrival)
    {
        if (clamped_.note())
            spdlog::warn("[GazeboIMU] sample seq={} stamp is {} us after arrival; clamped to arrival (so far: {})",
                         decoded->header.seq,
                         std::chrono::duration_cast<std::chrono::microseconds>(stamp - arrival).count(),
                         clamped_.total());
        stamp = arrival;
    }
    rovi::imu::ImuSample                    sample      = deviceSampleFromMessage(decoded->payload);
    const std::optional<Eigen::Quaterniond> orientation =
        robotOrientationFromMessage(decoded->payload, config_.onchip, config_.b_R_imu);
    if (orientation)
    {
        sample.q_w             = orientation->w();
        sample.q_x             = orientation->x();
        sample.q_y             = orientation->y();
        sample.q_z             = orientation->z();
        sample.has_orientation = true;
    }
    if (orientation_valid_ != orientation.has_value())
    {
        spdlog::info("[GazeboIMU] on-chip orientation {} from sample seq={} (flags=0x{:X})",
                     orientation ? "streaming" : "absent", decoded->header.seq, decoded->payload.flags);
        orientation_valid_ = orientation.has_value();
    }
    health_.notePacket(arrival);
    if (config_.stamp_path == sensors::StampPath::SAMPLE_CLOCK)
    {
        std::vector<rovi::imu::ImuSample> read{sample};
        emission_.emitRead(read, arrival);
        return;
    }
    emission_.emit(sample, stamp, arrival);
}

}  // namespace agent_drive::gazebo_sim
