#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_bridge/Gzs1ExtCodec.h"
#include "gazebo_sim_policy/ContactMonitorPolicy.h"

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <zmq.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <string>

namespace gazebo_sim_bridge
{
namespace
{

constexpr uint32_t kSweptMagic     = 0x54505753u;  // "SWPT" from SweptLidarPlugin
constexpr uint32_t kClockSyncMagic = 0x53435A47u;  // "GZCS" Cristian clock-sync probe

template <typename T>
bool readLe(const std::string &buf, std::size_t &off, T &out)
{
    if (off + sizeof(T) > buf.size()) return false;
    std::memcpy(&out, &buf[off], sizeof(T));
    off += sizeof(T);
    return true;
}

}  // namespace

void GazeboSimLinkBridge::onGzSweptLidar(uint16_t sensor_id, const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire)) return;
    const bool unplugged = sensor_id == 0u ? unplug_lidar0_.load(std::memory_order_acquire)
                                           : unplug_lidar1_.load(std::memory_order_acquire);
    if (unplugged) return;
    const int64_t      recv_mono_ns = steadyNowNs();
    const std::string &d            = msg.data();
    std::size_t        off          = 0u;
    uint32_t           magic        = 0u;
    uint16_t           pkt_id       = 0u;
    uint16_t           pkt_flags    = 0u;
    int64_t            sim_start_ns = 0;
    int64_t            sim_end_ns   = 0;
    float              angle_min    = 0.0f;
    float              angle_inc    = 0.0f;
    float              range_min    = 0.0f;
    float              range_max    = 0.0f;
    int32_t            sweep_dir    = 1;
    uint32_t           n            = 0u;
    if (!readLe(d, off, magic) || magic != kSweptMagic || !readLe(d, off, pkt_id) || !readLe(d, off, pkt_flags) ||
        !readLe(d, off, sim_start_ns) || !readLe(d, off, sim_end_ns) || !readLe(d, off, angle_min) ||
        !readLe(d, off, angle_inc) || !readLe(d, off, range_min) || !readLe(d, off, range_max) ||
        !readLe(d, off, sweep_dir) || !readLe(d, off, n) || n == 0u || n > kGzs1MaxScanBeams)
    {
        return;
    }

    const std::size_t need = static_cast<std::size_t>(n) * (2u * sizeof(float) + sizeof(int32_t));
    if (off + need > d.size()) return;

    bool        has_acq_trailer      = false;
    int64_t     acq_start_mono_ns    = 0;
    int64_t     acq_end_mono_ns      = 0;
    bool        has_range_bias       = false;
    double      applied_range_bias_m = 0.0;
    std::size_t trailer_off          = off + need;
    if ((pkt_flags & gazebo_sim::kSweptPktFlagHasAcqMonoNs) != 0u)
    {
        if (readLe(d, trailer_off, acq_start_mono_ns) && readLe(d, trailer_off, acq_end_mono_ns))
        {
            has_acq_trailer = true;
        }
    }
    if ((pkt_flags & gazebo_sim::kSweptPktFlagHasRangeBiasM) != 0u &&
        ((pkt_flags & gazebo_sim::kSweptPktFlagHasAcqMonoNs) == 0u || has_acq_trailer))
    {
        double bias_val = 0.0;
        if (readLe(d, trailer_off, bias_val) && std::isfinite(bias_val))
        {
            has_range_bias       = true;
            applied_range_bias_m = bias_val;
        }
    }

    const std::size_t slot = sensor_id == 0u ? 0u : 1u;
    if (has_range_bias)
    {
        std::lock_guard<std::mutex> bias_lock(lidar_bias_mtx_);
        has_lidar_range_bias_[slot]      = true;
        cached_lidar_range_bias_m_[slot] = applied_range_bias_m;
        cached_lidar_bias_sim_ns_[slot]  = sim_end_ns;
        has_any_lidar_bias_.store(true, std::memory_order_release);
    }

    const bool sim_clock_mode = use_sim_time_clock_;
    const double sim_rate = sim_clock_mode ? 1.0 : current_sim_rate_.load(std::memory_order_acquire);
    gazebo_sim::RelayLidarTiming timing{};
    if (sim_clock_mode)
    {
        timing.valid         = (sim_start_ns > 0 && sim_end_ns >= sim_start_ns);
        timing.header_flags  = static_cast<uint16_t>(
            (timing.valid ? kGzs1HeaderFlagAcquisitionTimeValid : 0u) | kGzs1HeaderFlagSimTime);
        timing.scan_start_ns = sim_start_ns;
        timing.scan_end_ns   = sim_end_ns;
        timing.stamp_mono_ns = sim_end_ns;
    }
    else
    {
        timing = gazebo_sim::resolveRelayLidarAcquisitionTiming(
            has_acq_trailer, acq_start_mono_ns, acq_end_mono_ns, recv_mono_ns, sim_start_ns, sim_end_ns, sim_rate);
    }

    const int64_t eff_lidar_ns = timing.scan_end_ns > 0 ? timing.scan_end_ns : timing.stamp_mono_ns;
    if (eff_lidar_ns > 0)
    {
        std::lock_guard<std::mutex> hlock(health_mtx_);
        run_health_.onLidarScan(sensor_id, eff_lidar_ns, lidar_nominal_period_s_);
    }

    void            *&pub_sock     = sensor_id == 0u ? lidar0_pub_ : lidar1_pub_;
    void            *&ipc_pub_sock = sensor_id == 0u ? lidar0_ipc_pub_ : lidar1_ipc_pub_;
    std::mutex       &pub_mtx      = sensor_id == 0u ? lidar0_pub_mtx_ : lidar1_pub_mtx_;

    std::lock_guard<std::mutex> lock(pub_mtx);
    if ((!pub_sock && !ipc_pub_sock) || shutting_down_.load(std::memory_order_acquire)) return;

    LidarScanPayload &p = lidar_payload_scratch_[slot];
    p.angle_min_rad       = angle_min;
    p.angle_increment_rad = angle_inc;
    p.range_min_m         = range_min;
    p.range_max_m         = range_max;
    p.sweep_direction     = sweep_dir;
    p.ranges_m.resize(n);
    p.intensities.resize(n);
    p.beam_time_offset_us.resize(n);
    std::memcpy(p.ranges_m.data(), &d[off], static_cast<std::size_t>(n) * sizeof(float));
    off += static_cast<std::size_t>(n) * sizeof(float);
    std::memcpy(p.intensities.data(), &d[off], static_cast<std::size_t>(n) * sizeof(float));
    off += static_cast<std::size_t>(n) * sizeof(float);
    std::memcpy(p.beam_time_offset_us.data(), &d[off], static_cast<std::size_t>(n) * sizeof(int32_t));

    if (!sim_clock_mode)
    {
        if (timing.valid)
        {
            gazebo_sim::scaleBeamOffsetsUsToAcqSpan(
                p.beam_time_offset_us, sim_start_ns, sim_end_ns, timing.scan_start_ns, timing.scan_end_ns);
        }
        else
        {
            gazebo_sim::scaleBeamTimeOffsetsUsForHostClock(p.beam_time_offset_us, sim_rate);
        }
    }
    p.scan_start_ns = timing.scan_start_ns;
    p.scan_end_ns   = timing.scan_end_ns;

    Gzs1Origin origin;
    origin.sensor_id     = sensor_id;
    origin.seq           = sensor_id == 0u ? ++lidar0_seq_ : ++lidar1_seq_;
    origin.stamp_mono_ns = timing.stamp_mono_ns;
    origin.flags         = timing.header_flags;

    auto &send_buf = lidar_send_buf_[slot];
    encodeLidarScanInto(origin, p, send_buf);
    if (!send_buf.empty())
    {
        if (pub_sock) zmq_send(pub_sock, send_buf.data(), send_buf.size(), ZMQ_DONTWAIT);
        if (ipc_pub_sock) zmq_send(ipc_pub_sock, send_buf.data(), send_buf.size(), ZMQ_DONTWAIT);
        if (sensor_id == 0u)
            lidar0_first_frame_ready_.store(true, std::memory_order_release);
        else
            lidar1_first_frame_ready_.store(true, std::memory_order_release);
    }
}

void GazeboSimLinkBridge::onGzContacts(const gz::msgs::StringMsg &msg)
{
    if (shutting_down_.load(std::memory_order_acquire)) return;
    gazebo_sim::ParsedContactsEnvelope parsed{};
    if (!gazebo_sim::parseContactsJsonEnvelope(msg.data(), parsed)) return;
    std::lock_guard<std::mutex> lock(contacts_mtx_);
    cached_contacts_sim_ns_ = parsed.sim_ns;
    if (parsed.monitor_hb_seq > 0u)
    {
        cached_contacts_hb_seq_    = parsed.monitor_hb_seq;
        cached_contacts_hb_sim_ns_ = parsed.sim_ns;
    }
    cached_contacts_gt_suffix_.swap(parsed.gt_suffix);
}

void GazeboSimLinkBridge::onGzWheelCasterContacts(const gz::msgs::StringMsg &msg)
{
    if (shutting_down_.load(std::memory_order_acquire)) return;
    gazebo_sim::ParsedContactsEnvelope parsed{};
    if (!gazebo_sim::parseWheelCasterContactsJsonEnvelope(msg.data(), parsed)) return;
    std::lock_guard<std::mutex> lock(wc_contacts_mtx_);
    cached_wc_contacts_sim_ns_ = parsed.sim_ns;
    if (parsed.monitor_hb_seq > 0u)
    {
        cached_wc_contacts_hb_seq_    = parsed.monitor_hb_seq;
        cached_wc_contacts_hb_sim_ns_ = parsed.sim_ns;
    }
    cached_wc_contacts_gt_suffix_.swap(parsed.gt_suffix);
}

bool GazeboSimLinkBridge::isSimReady(int64_t gt_sim_ns) const noexcept
{
    // Wait for >= 100 ms sim time so OGRE2's frame-1 shader/cubemap warmup has finished
    // and every enabled sensor stream has emitted at least one frame.
    if (gt_sim_ns < 100000000LL) return false;
    if (!wheel_first_frame_ready_.load(std::memory_order_acquire)) return false;
    if (expect_lidar0_ && !lidar0_first_frame_ready_.load(std::memory_order_acquire)) return false;
    if (expect_lidar1_ && !lidar1_first_frame_ready_.load(std::memory_order_acquire)) return false;
    if (expect_camera0_ && !camera0_first_frame_ready_.load(std::memory_order_acquire)) return false;
    if (expect_camera1_ && !camera1_first_frame_ready_.load(std::memory_order_acquire)) return false;
    return true;
}

void GazeboSimLinkBridge::onGzPersonTruth(const gz::msgs::StringMsg &msg)
{
    gazebo_sim::ParsedPersonTruth parsed{};
    if (!gazebo_sim::parsePersonTruthJson(msg.data(), parsed)) return;
    std::lock_guard<std::mutex> lock(people_truth_mtx_);
    cached_people_truth_[parsed.id] = std::move(parsed);
    has_any_people_truth_.store(true, std::memory_order_release);
}

void GazeboSimLinkBridge::onGzGroundTruth(const gz::msgs::StringMsg &msg)
{
    const std::string &js = msg.data();
    if (js.empty()) return;
    int64_t gt_sim_ns = 0;
    const bool has_gt_sim = gazebo_sim::extractJsonInt64Field(js, "sim_time_ns", gt_sim_ns);

    std::lock_guard<std::mutex> build_lock(gt_build_mtx_);
    uint64_t    body_hb_seq    = 0u;
    int64_t     body_hb_sim_ns = 0;
    {
        std::lock_guard<std::mutex> lock(contacts_mtx_);
        if (has_gt_sim && cached_contacts_sim_ns_ > 0 && gt_sim_ns < cached_contacts_sim_ns_)
        {
            cached_contacts_sim_ns_    = 0;
            cached_contacts_hb_seq_    = 0u;
            cached_contacts_hb_sim_ns_ = 0;
            cached_contacts_gt_suffix_ = gazebo_sim::emptyContactsGtSuffix();
        }
        gt_contacts_suffix_scratch_ = cached_contacts_gt_suffix_;
        body_hb_seq                 = cached_contacts_hb_seq_;
        body_hb_sim_ns              = cached_contacts_hb_sim_ns_;
    }
    std::array<bool, 2>   has_bias_copy{false, false};
    std::array<double, 2> bias_copy{0.0, 0.0};
    if (has_any_lidar_bias_.load(std::memory_order_acquire))
    {
        std::lock_guard<std::mutex> lock(lidar_bias_mtx_);
        bool any_left = false;
        for (std::size_t i = 0u; i < has_lidar_range_bias_.size(); ++i)
        {
            if (has_gt_sim && cached_lidar_bias_sim_ns_[i] > 0 && gt_sim_ns < cached_lidar_bias_sim_ns_[i])
            {
                has_lidar_range_bias_[i]      = false;
                cached_lidar_range_bias_m_[i] = 0.0;
                cached_lidar_bias_sim_ns_[i]  = 0;
            }
            any_left = any_left || has_lidar_range_bias_[i];
        }
        has_bias_copy = has_lidar_range_bias_;
        bias_copy     = cached_lidar_range_bias_m_;
        if (!any_left) has_any_lidar_bias_.store(false, std::memory_order_release);
    }
    gt_people_scratch_.clear();
    if (has_any_people_truth_.load(std::memory_order_acquire))
    {
        std::lock_guard<std::mutex> lock(people_truth_mtx_);
        if (has_gt_sim)
        {
            for (auto it = cached_people_truth_.begin(); it != cached_people_truth_.end();)
            {
                if (it->second.sim_ns > gt_sim_ns + 500000000LL)
                    it = cached_people_truth_.erase(it);
                else
                    ++it;
            }
        }
        gt_people_scratch_.reserve(cached_people_truth_.size());
        for (const auto &kv : cached_people_truth_) gt_people_scratch_.push_back(kv.second);
        if (cached_people_truth_.empty()) has_any_people_truth_.store(false, std::memory_order_release);
    }
    uint64_t wc_hb_seq    = 0u;
    int64_t  wc_hb_sim_ns = 0;
    {
        std::lock_guard<std::mutex> lock(wc_contacts_mtx_);
        if (has_gt_sim && cached_wc_contacts_sim_ns_ > 0 && gt_sim_ns < cached_wc_contacts_sim_ns_)
        {
            cached_wc_contacts_sim_ns_    = 0;
            cached_wc_contacts_hb_seq_    = 0u;
            cached_wc_contacts_hb_sim_ns_ = 0;
            cached_wc_contacts_gt_suffix_ = gazebo_sim::emptyWheelCasterContactsGtSuffix();
        }
        gt_wc_suffix_scratch_ = cached_wc_contacts_gt_suffix_;
        wc_hb_seq             = cached_wc_contacts_hb_seq_;
        wc_hb_sim_ns          = cached_wc_contacts_hb_sim_ns_;
    }
    const bool ready_now = has_gt_sim && isSimReady(gt_sim_ns);
    if (ready_now) sim_ready_latched_.store(true, std::memory_order_release);
    gazebo_sim::WallClockPauseSummary pause_sum{};
    {
        std::lock_guard<std::mutex> rlock(sim_rate_mtx_);
        pause_sum = wall_pause_tracker_.summary();
    }
    gt_extra_suffix_scratch_.clear();
    gazebo_sim::appendLidarRangeBiasGtSuffix(gt_extra_suffix_scratch_, has_bias_copy, bias_copy);
    if (!gt_wc_suffix_scratch_.empty()) gt_extra_suffix_scratch_.append(gt_wc_suffix_scratch_);
    gazebo_sim::appendContactMonitorHeartbeatGtSuffix(
        gt_extra_suffix_scratch_, body_hb_seq, body_hb_sim_ns, wc_hb_seq, wc_hb_sim_ns);
    gazebo_sim::appendSimReadyGtSuffix(gt_extra_suffix_scratch_, ready_now);
    gazebo_sim::appendWallClockPauseGtSuffix(gt_extra_suffix_scratch_, pause_sum.count, pause_sum.max_pause_s);
    if (!gt_people_scratch_.empty())
    {
        gazebo_sim::appendPeopleTruthGtSuffix(gt_extra_suffix_scratch_, gt_people_scratch_);
    }
    gazebo_sim::mergeGroundTruthJsonSuffixesInto(
        js, gt_contacts_suffix_scratch_, gt_extra_suffix_scratch_, gt_merged_scratch_);
    sendBytes(gt_pub_, gt_pub_mtx_, gt_merged_scratch_.data(), gt_merged_scratch_.size());
}

int64_t GazeboSimLinkBridge::mapSimStampToMonoNs(int64_t frame_sim_ns, int64_t now_mono_ns)
{
    if (frame_sim_ns <= 0 || !has_sim_clock_offset_.load(std::memory_order_acquire)) return now_mono_ns;
    int64_t clock_sim_ns  = 0;
    int64_t clock_mono_ns = 0;
    {
        std::lock_guard<std::mutex> rlock(sim_rate_mtx_);
        clock_sim_ns  = anchor_clock_sim_ns_;
        clock_mono_ns = anchor_clock_mono_ns_;
    }
    const double sim_rate = current_sim_rate_.load(std::memory_order_acquire);
    return mapSimTimeToHostMonoNs(frame_sim_ns, clock_sim_ns, clock_mono_ns, now_mono_ns, sim_rate);
}

void GazeboSimLinkBridge::onGzWorldStats(const gz::msgs::WorldStatistics &msg)
{
    if (shutting_down_.load(std::memory_order_acquire)) return;
    const bool prev = world_paused_.exchange(msg.paused(), std::memory_order_acq_rel);
    if (msg.paused() && !prev) sim_clock_step_cv_.notify_all();
}

void GazeboSimLinkBridge::onGzClock(const gz::msgs::Clock &msg)
{
    if (shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t sim_ns = static_cast<int64_t>(msg.sim().sec()) * 1000000000LL +
                           static_cast<int64_t>(msg.sim().nsec());
    const int64_t rx_mono_ns = steadyNowNs();
    {
        std::lock_guard<std::mutex> slock(sim_clock_step_mtx_);
        if (sim_ns >= 0) latest_sim_ns_.store(sim_ns, std::memory_order_release);
        if (sim_ns > 0 && sim_ns != last_gz_clock_rx_sim_ns_)
        {
            if (!lockstep_enabled_ && last_gz_clock_rx_sim_ns_ > 0 && sim_ns > last_gz_clock_rx_sim_ns_)
            {
                world_paused_.store(false, std::memory_order_release);
            }
            last_gz_clock_rx_sim_ns_ = sim_ns;
            last_clock_advance_mono_ns_.store(rx_mono_ns, std::memory_order_release);
        }
    }
    if (sim_ns > 0)
    {
        std::lock_guard<std::mutex> hlock(health_mtx_);
        run_health_.onClockTick(sim_ns, rx_mono_ns);
    }
    sim_clock_step_cv_.notify_all();

    if (use_sim_time_clock_)
    {
        current_sim_rate_.store(1.0, std::memory_order_release);
        std::function<void(int64_t)> imu_clk_cb;
        {
            std::lock_guard<std::mutex> lock(direct_imu_clock_mtx_);
            imu_clk_cb = direct_imu_clock_cb_;
        }
        if (imu_clk_cb && sim_ns > 0) imu_clk_cb(sim_ns);

        if (!clock_pub_enabled_.load(std::memory_order_acquire)) return;
        std::lock_guard<std::mutex> lock(clock_pub_mtx_);
        if (!clock_pub_ || shutting_down_.load(std::memory_order_acquire)) return;
        if (!lockstep_enabled_ && sim_clock_period_ns_ > 0 && last_sim_clock_sim_ns_ >= 0 &&
            sim_ns >= last_sim_clock_sim_ns_ && (sim_ns - last_sim_clock_sim_ns_) < sim_clock_period_ns_)
        {
            return;
        }
        last_sim_clock_sim_ns_ = sim_ns;
        if (encodeSimClockExtInto({0u, ++clock_seq_, sim_ns, kGzs1HeaderFlagSimTime}, sim_ns, false, clock_send_buf_) &&
            !clock_send_buf_.empty())
        {
            zmq_send(clock_pub_, clock_send_buf_.data(), clock_send_buf_.size(), ZMQ_DONTWAIT);
        }
        return;
    }

    const int64_t now_mono_ns = steadyNowNs();
    gazebo_sim::SimRateUpdate      rate_u;
    gazebo_sim::WallClockPauseEvent pause_ev;
    const bool ready_for_pause = sim_ready_latched_.load(std::memory_order_acquire) || isSimReady(sim_ns);
    if (ready_for_pause) sim_ready_latched_.store(true, std::memory_order_release);
    {
        std::lock_guard<std::mutex> rlock(sim_rate_mtx_);
        if (sim_ns > 0)
        {
            anchor_clock_sim_ns_  = sim_ns;
            anchor_clock_mono_ns_ = now_mono_ns;
            has_sim_clock_offset_.store(true, std::memory_order_release);
        }
        rate_u   = sim_rate_estimator_.update(sim_ns, now_mono_ns);
        pause_ev = wall_pause_tracker_.update(sim_ns, now_mono_ns, ready_for_pause);
    }
    current_sim_rate_.store(rate_u.rate, std::memory_order_release);
    if (rate_u.should_log)
    {
        RCLCPP_WARN(get_logger(), "[GazeboSimLinkBridge] sim rate clock notice: %s", rate_u.log_message.c_str());
    }
    if (pause_ev.detected)
    {
        RCLCPP_WARN(get_logger(),
                    "[GazeboSimLinkBridge] wall clock paused %.3fs at sim %.3fs (count=%" PRIu64 ", max=%.3fs)",
                    pause_ev.pause_s, pause_ev.at_sim_s, pause_ev.count, pause_ev.max_pause_s);
    }
    if (!clock_pub_enabled_.load(std::memory_order_acquire)) return;
    std::lock_guard<std::mutex> lock(clock_pub_mtx_);
    if (!clock_pub_ || shutting_down_.load(std::memory_order_acquire)) return;
    if (sim_clock_period_ns_ > 0 && last_sim_clock_sim_ns_ >= 0 && sim_ns >= last_sim_clock_sim_ns_ &&
        (sim_ns - last_sim_clock_sim_ns_) < sim_clock_period_ns_)
    {
        return;
    }
    last_sim_clock_sim_ns_ = sim_ns;
    if (encodeSimClockExtInto({0u, ++clock_seq_, now_mono_ns}, sim_ns, false, clock_send_buf_) &&
        !clock_send_buf_.empty())
    {
        zmq_send(clock_pub_, clock_send_buf_.data(), clock_send_buf_.size(), ZMQ_DONTWAIT);
    }
}

void GazeboSimLinkBridge::onRosImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    if (!msg) return;
    handleImuSample(*msg);
}

void GazeboSimLinkBridge::onDirectImu(const sensor_msgs::msg::Imu &msg)
{
    handleImuSample(msg);
}

void GazeboSimLinkBridge::handleImuSample(const sensor_msgs::msg::Imu &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || unplug_imu_.load(std::memory_order_acquire)) return;
    ImuSamplePayload p;
    p.accel_mps2 = {msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z};
    p.gyro_rad_s = {msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z};
    p.quat_xyzw  = {msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w};
    const double qn = p.quat_xyzw[0] * p.quat_xyzw[0] + p.quat_xyzw[1] * p.quat_xyzw[1] +
                      p.quat_xyzw[2] * p.quat_xyzw[2] + p.quat_xyzw[3] * p.quat_xyzw[3];
    p.flags = (std::isfinite(qn) && qn > 0.5) ? kImuFlagOrientationValid : 0u;

    const int64_t stamped_ns    = static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL +
                                  static_cast<int64_t>(msg.header.stamp.nanosec);
    const int64_t now_mono_ns   = steadyNowNs();
    int64_t       stamp_mono_ns = now_mono_ns;
    uint16_t      hdr_flags     = 0u;
    if (use_sim_time_clock_)
    {
        stamp_mono_ns = stamped_ns > 0 ? stamped_ns : latest_sim_ns_.load(std::memory_order_acquire);
        hdr_flags     = kGzs1HeaderFlagSimTime;
    }
    else if (imu_uses_sim_time_stamp_)
    {
        stamp_mono_ns = mapSimStampToMonoNs(stamped_ns, now_mono_ns);
    }
    else
    {
        stamp_mono_ns = stamped_ns > 0 ? stamped_ns : now_mono_ns;
    }

    Gzs1Origin origin;
    origin.sensor_id = 0u;
    origin.seq       = ++imu_seq_;
    origin.flags     = hdr_flags;

    bool    sent_imu          = false;
    int64_t recorded_stamp_ns = 0;
    {
        std::lock_guard<std::mutex> lock(imu_pub_mtx_);
        if (!imu_pub_ || shutting_down_.load(std::memory_order_acquire)) return;
        if (stamped_ns > 0 && last_imu_sim_ns_ > 0 && stamped_ns < last_imu_sim_ns_)
        {
            last_imu_sim_ns_ = 0;
            imu_ref_gravity_state_.reset();
        }
        if (!use_sim_time_clock_ && !imu_rate_scaled_upstream_)
        {
            const bool                  ori_ok         = (p.flags & kImuFlagOrientationValid) != 0u;
            const int64_t               sample_time_ns = (stamped_ns > 0) ? stamped_ns : now_mono_ns;
            const std::array<double, 3> ref_g_vec      = gazebo_sim::resolveRefGravityForRateScale(
                p.accel_mps2, p.gyro_rad_s, p.quat_xyzw, ori_ok, sample_time_ns, imu_ref_gravity_state_);
            const double sim_rate = current_sim_rate_.load(std::memory_order_acquire);
            if (sim_rate != 1.0)
            {
                p.gyro_rad_s = gazebo_sim::scaleGyroForHostClock(p.gyro_rad_s, sim_rate);
                p.accel_mps2 = gazebo_sim::scaleAccelForHostClockWithRefGravity(
                    p.accel_mps2, p.quat_xyzw, ori_ok, sim_rate, ref_g_vec);
            }
        }
        if (!use_sim_time_clock_ && imu_uses_sim_time_stamp_)
        {
            const bool sim_advanced = (stamped_ns <= 0) || (stamped_ns > last_imu_sim_ns_);
            if (sim_advanced && last_imu_mono_ns_ > 0 && stamp_mono_ns <= last_imu_mono_ns_)
            {
                stamp_mono_ns = (last_imu_mono_ns_ < now_mono_ns) ? (last_imu_mono_ns_ + 1) : now_mono_ns;
            }
            if (stamped_ns > last_imu_sim_ns_) last_imu_sim_ns_ = stamped_ns;
            if (stamp_mono_ns > last_imu_mono_ns_) last_imu_mono_ns_ = stamp_mono_ns;
        }
        else if (stamped_ns > last_imu_sim_ns_)
        {
            last_imu_sim_ns_ = stamped_ns;
        }
        origin.stamp_mono_ns = stamp_mono_ns;
        recorded_stamp_ns    = stamp_mono_ns;
        encodeImuSampleInto(origin, p, imu_send_buf_);
        if (!imu_send_buf_.empty())
        {
            zmq_send(imu_pub_, imu_send_buf_.data(), imu_send_buf_.size(), ZMQ_DONTWAIT);
            sent_imu = true;
        }
    }
    if (sent_imu && recorded_stamp_ns > 0)
    {
        const int64_t eff_imu_recv_ns =
            use_sim_time_clock_ ? latest_sim_ns_.load(std::memory_order_acquire) : now_mono_ns;
        if (eff_imu_recv_ns > 0)
        {
            std::lock_guard<std::mutex> hlock(health_mtx_);
            run_health_.onImuSample(recorded_stamp_ns, eff_imu_recv_ns);
        }
    }
}

gazebo_sim::SimStepReply GazeboSimLinkBridge::buildSimStepReply(uint32_t step_seq,
                                                                gazebo_sim::SimStepStatus status,
                                                                uint32_t steps_executed,
                                                                int64_t sim_time_ns,
                                                                uint64_t wall_step_us) const
{
    gazebo_sim::SimStepReply rep{};
    rep.version        = gazebo_sim::kSimStepVersion;
    rep.status         = status;
    rep.step_seq       = step_seq;
    rep.steps_executed = steps_executed;
    rep.sim_time_ns    = sim_time_ns;
    rep.wheel_seq      = wheel_forwarder_.currentSeq();
    rep.lidar0_seq     = lidar0_seq_.load(std::memory_order_acquire);
    rep.lidar1_seq     = lidar1_seq_.load(std::memory_order_acquire);
    rep.imu_seq        = imu_seq_.load(std::memory_order_acquire);
    rep.arm_seq        = arm_seq_.load(std::memory_order_acquire);
    rep.gripper_seq    = gripper_seq_.load(std::memory_order_acquire);
    rep.depth0_seq     = depth0_seq_.load(std::memory_order_acquire);
    rep.depth1_seq     = depth1_seq_.load(std::memory_order_acquire);
    rep.camera0_seq    = camera0_seq_.load(std::memory_order_acquire);
    rep.camera1_seq    = camera1_seq_.load(std::memory_order_acquire);
    rep.wall_step_us   = wall_step_us;
    return rep;
}

void GazeboSimLinkBridge::drainPendingCommandsSync(uint32_t timeout_ms)
{
    if (!cmd_wake_tx_ || !cmd_poll_thread_.joinable()) return;
    uint64_t target_seq = 0u;
    {
        std::lock_guard<std::mutex> lock(cmd_drain_mtx_);
        target_seq = ++cmd_drain_req_seq_;
    }
    const uint8_t wake_byte = 1u;
    zmq_send(cmd_wake_tx_, &wake_byte, 1u, ZMQ_DONTWAIT);
    std::unique_lock<std::mutex> lock(cmd_drain_mtx_);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(std::min<uint32_t>(timeout_ms, 500u));
    cmd_drain_cv_.wait_until(lock, deadline, [this, target_seq]() {
        return cmd_drain_done_seq_ >= target_seq || shutting_down_.load(std::memory_order_acquire) ||
               clock_sync_stop_.load(std::memory_order_acquire);
    });
}

void GazeboSimLinkBridge::handleSimStepRequest(const uint8_t *bytes, std::size_t n)
{
    const auto t_wall0 = std::chrono::steady_clock::now();
    std::string why;
    const auto decoded = gazebo_sim::decodeSimStepRequest(bytes, n, why);
    if (!decoded)
    {
        const auto rep_bytes = gazebo_sim::encodeSimStepReply(
            buildSimStepReply(0u, gazebo_sim::SimStepStatus::InvalidRequest, 0u,
                              latest_sim_ns_.load(std::memory_order_acquire), 0u));
        zmq_send(clock_sync_rep_, rep_bytes.data(), rep_bytes.size(), ZMQ_DONTWAIT);
        return;
    }
    const auto &req = *decoded;
    if (shutting_down_.load(std::memory_order_acquire))
    {
        const auto rep_bytes = gazebo_sim::encodeSimStepReply(
            buildSimStepReply(req.step_seq, gazebo_sim::SimStepStatus::ShuttingDown, 0u,
                              latest_sim_ns_.load(std::memory_order_acquire), 0u));
        zmq_send(clock_sync_rep_, rep_bytes.data(), rep_bytes.size(), ZMQ_DONTWAIT);
        return;
    }
    if (req.op == gazebo_sim::SimStepOp::Query)
    {
        const auto rep_bytes = gazebo_sim::encodeSimStepReply(
            buildSimStepReply(req.step_seq, gazebo_sim::SimStepStatus::Ok, 0u,
                              latest_sim_ns_.load(std::memory_order_acquire), 0u));
        zmq_send(clock_sync_rep_, rep_bytes.data(), rep_bytes.size(), ZMQ_DONTWAIT);
        return;
    }
    const bool is_pause_op = (req.op == gazebo_sim::SimStepOp::Pause || req.op == gazebo_sim::SimStepOp::Unpause);
    const bool op_allowed  = is_pause_op ? (lockstep_enabled_ || wait_for_unpause_) : lockstep_enabled_;
    if (!op_allowed || !gz_node_.has_value())
    {
        const auto rep_bytes = gazebo_sim::encodeSimStepReply(
            buildSimStepReply(req.step_seq, gazebo_sim::SimStepStatus::NotEnabled, 0u,
                              latest_sim_ns_.load(std::memory_order_acquire), 0u));
        zmq_send(clock_sync_rep_, rep_bytes.data(), rep_bytes.size(), ZMQ_DONTWAIT);
        return;
    }

    const uint32_t timeout_ms = gazebo_sim::resolveSimStepTimeoutMs(req.timeout_ms);
    const std::string ctrl_svc = "/world/" + (world_name_.empty() ? std::string("default") : world_name_) + "/control";

    if (req.op == gazebo_sim::SimStepOp::Pause || req.op == gazebo_sim::SimStepOp::Unpause)
    {
        gz::msgs::WorldControl wc;
        wc.set_pause(req.op == gazebo_sim::SimStepOp::Pause);
        gz::msgs::Boolean wc_rep;
        bool              result = false;
        const bool        ok     = gz_node_->Request(ctrl_svc, wc, timeout_ms, wc_rep, result);
        const auto        st     = (ok && result && wc_rep.data()) ? gazebo_sim::SimStepStatus::Ok
                                                                   : gazebo_sim::SimStepStatus::GazeboCallFailed;
        if (st == gazebo_sim::SimStepStatus::Ok)
        {
            world_paused_.store(req.op == gazebo_sim::SimStepOp::Pause, std::memory_order_release);
        }
        const uint64_t    wall_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t_wall0).count());
        const auto rep_bytes = gazebo_sim::encodeSimStepReply(
            buildSimStepReply(req.step_seq, st, 0u, latest_sim_ns_.load(std::memory_order_acquire), wall_us));
        zmq_send(clock_sync_rep_, rep_bytes.data(), rep_bytes.size(), ZMQ_DONTWAIT);
        return;
    }

    // Op::Step(N): drain client commands first so they take effect on tick 1 of this slice.
    if ((req.flags & gazebo_sim::kSimStepReqFlagDrainCmds) != 0u)
    {
        drainPendingCommandsSync(timeout_ms);
    }

    const int64_t start_sim_ns  = latest_sim_ns_.load(std::memory_order_acquire);
    const int64_t target_sim_ns = start_sim_ns + static_cast<int64_t>(req.steps) * step_dt_ns_;

    gz::msgs::WorldControl wc;
    wc.set_pause(true);
    wc.set_multi_step(req.steps);
    gz::msgs::Boolean wc_rep;
    bool              result = false;
    const bool        ok     = gz_node_->Request(ctrl_svc, wc, timeout_ms, wc_rep, result);
    if (!ok || !result || !wc_rep.data())
    {
        const uint64_t wall_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t_wall0).count());
        const auto rep_bytes = gazebo_sim::encodeSimStepReply(
            buildSimStepReply(req.step_seq, gazebo_sim::SimStepStatus::GazeboCallFailed, 0u,
                              latest_sim_ns_.load(std::memory_order_acquire), wall_us));
        zmq_send(clock_sync_rep_, rep_bytes.data(), rep_bytes.size(), ZMQ_DONTWAIT);
        return;
    }

    bool reached = false;
    {
        std::unique_lock<std::mutex> slock(sim_clock_step_mtx_);
        const auto deadline = t_wall0 + std::chrono::milliseconds(timeout_ms);
        reached = sim_clock_step_cv_.wait_until(slock, deadline, [this, target_sim_ns]() {
            return latest_sim_ns_.load(std::memory_order_acquire) >= target_sim_ns ||
                   shutting_down_.load(std::memory_order_acquire) ||
                   clock_sync_stop_.load(std::memory_order_acquire);
        });
    }
    const int64_t final_sim_ns = latest_sim_ns_.load(std::memory_order_acquire);
    world_paused_.store(true, std::memory_order_release);
    // Flush any delayed simulated-time IMU samples due at or before final_sim_ns.
    {
        std::function<void(int64_t)> imu_clk_cb;
        {
            std::lock_guard<std::mutex> lock(direct_imu_clock_mtx_);
            imu_clk_cb = direct_imu_clock_cb_;
        }
        if (imu_clk_cb && final_sim_ns > 0) imu_clk_cb(final_sim_ns);
    }

    const gazebo_sim::SimStepStatus st = shutting_down_.load(std::memory_order_acquire)
                                             ? gazebo_sim::SimStepStatus::ShuttingDown
                                             : ((reached && final_sim_ns >= target_sim_ns)
                                                    ? gazebo_sim::SimStepStatus::Ok
                                                    : gazebo_sim::SimStepStatus::Timeout);
    const uint64_t wall_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t_wall0).count());
    const auto rep_bytes = gazebo_sim::encodeSimStepReply(
        buildSimStepReply(req.step_seq, st, st == gazebo_sim::SimStepStatus::Ok ? req.steps : 0u,
                          final_sim_ns, wall_us));
    zmq_send(clock_sync_rep_, rep_bytes.data(), rep_bytes.size(), ZMQ_DONTWAIT);
}

void GazeboSimLinkBridge::runClockSyncLoop()
{
    const int64_t loop_start_mono_ns   = steadyNowNs();
    int64_t       last_paused_hb_mono_ns = 0;
    while (!clock_sync_stop_.load(std::memory_order_acquire))
    {
        zmq_pollitem_t item{clock_sync_rep_, 0, ZMQ_POLLIN, 0};
        const int      poll_rc = zmq_poll(&item, 1, 50);
        if (clock_pub_enabled_.load(std::memory_order_acquire) && !shutting_down_.load(std::memory_order_acquire))
        {
            const int64_t now_mono_ns = steadyNowNs();
            const int64_t last_adv_ns = last_clock_advance_mono_ns_.load(std::memory_order_acquire);
            const bool    world_paused = world_paused_.load(std::memory_order_acquire);
            const bool    paused_at_zero =
                world_paused && (last_adv_ns == 0) && (use_sim_time_clock_ || wait_for_unpause_) &&
                (now_mono_ns - loop_start_mono_ns) >= 100000000LL;
            const bool paused_mid_run =
                world_paused && (last_adv_ns > 0) && (now_mono_ns - last_adv_ns) >= 100000000LL;
            if ((paused_at_zero || paused_mid_run) && (now_mono_ns - last_paused_hb_mono_ns) >= 45000000LL)
            {
                {
                    std::lock_guard<std::mutex> hlock(health_mtx_);
                    run_health_.onPaused(now_mono_ns);
                }
                std::lock_guard<std::mutex> lock(clock_pub_mtx_);
                if (clock_pub_ && !shutting_down_.load(std::memory_order_acquire))
                {
                    const int64_t  hb_sim_ns = std::max<int64_t>(0LL, last_sim_clock_sim_ns_);
                    const uint16_t flags     = use_sim_time_clock_ ? kGzs1HeaderFlagSimTime : 0u;
                    const int64_t  stamp     = use_sim_time_clock_ ? hb_sim_ns : now_mono_ns;
                    if (encodeSimClockExtInto({0u, ++clock_seq_, stamp, flags}, hb_sim_ns, true,
                                              clock_send_buf_) &&
                        !clock_send_buf_.empty())
                    {
                        zmq_send(clock_pub_, clock_send_buf_.data(), clock_send_buf_.size(), ZMQ_DONTWAIT);
                        last_paused_hb_mono_ns = now_mono_ns;
                    }
                }
            }
        }
        if (poll_rc <= 0 || !(item.revents & ZMQ_POLLIN)) continue;
        zmq_msg_t req;
        zmq_msg_init(&req);
        const int rc = zmq_msg_recv(&req, clock_sync_rep_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&req);
            continue;
        }
        const int64_t     t2_ns = steadyNowNs();
        uint32_t          magic = 0u;
        const auto       *bytes = static_cast<const uint8_t *>(zmq_msg_data(&req));
        const std::size_t n     = zmq_msg_size(&req);
        if (n >= 4u)
        {
            std::memcpy(&magic, bytes, 4u);
        }
        if (magic == gazebo_sim::kSimStepMagic)
        {
            std::vector<uint8_t> req_copy(bytes, bytes + n);
            zmq_msg_close(&req);
            handleSimStepRequest(req_copy.data(), req_copy.size());
            continue;
        }
        int64_t t1_ns = 0;
        if (n == 12u)
        {
            std::memcpy(&t1_ns, bytes + 4u, 8u);
        }
        zmq_msg_close(&req);
        uint8_t        reply[28]{};
        const uint32_t out_magic = (magic == kClockSyncMagic) ? kClockSyncMagic : 0u;
        const int64_t  t3_ns     = steadyNowNs();
        std::memcpy(reply, &out_magic, 4u);
        std::memcpy(reply + 4u, &t1_ns, 8u);
        std::memcpy(reply + 12u, &t2_ns, 8u);
        std::memcpy(reply + 20u, &t3_ns, 8u);
        zmq_send(clock_sync_rep_, reply, sizeof(reply), ZMQ_DONTWAIT);
    }
}

}  // namespace gazebo_sim_bridge
