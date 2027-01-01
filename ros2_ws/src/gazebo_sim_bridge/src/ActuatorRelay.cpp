#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_policy/ArmTrajectoryController.h"
#include "gazebo_sim_policy/GripperForceController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

#include <zmq.h>

#include <cerrno>
#include <fstream>
#include <string>

namespace gazebo_sim_bridge
{
namespace
{

constexpr int kMaxWheelCmdDrainBatch = 4096;

}  // namespace

void GazeboSimLinkBridge::onGzWheelState(const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || unplug_wheels_.load(std::memory_order_acquire)) return;
    gazebo_sim::PluginWheelStatePacket raw;
    if (!gazebo_sim::decodePluginWheelState(msg.data(), raw)) return;

    bool    sent              = false;
    int64_t recorded_stamp_ns = 0;
    int64_t eff_recv_ns       = 0;
    {
        std::lock_guard<std::mutex> lock(wheel_pub_mtx_);
        if (!wheel_pub_ || shutting_down_.load(std::memory_order_acquire)) return;
        if (use_sim_time_clock_)
        {
            const int64_t latest_sim = latest_sim_ns_.load(std::memory_order_acquire);
            recorded_stamp_ns        = raw.sim_ns > 0 ? raw.sim_ns : latest_sim;
            eff_recv_ns              = latest_sim > 0 ? latest_sim : recorded_stamp_ns;
            wheel_forwarder_.forwardInto(raw, recorded_stamp_ns, wheel_send_buf_, 1.0, kGzs1HeaderFlagSimTime);
        }
        else
        {
            const double  sim_rate = current_sim_rate_.load(std::memory_order_acquire);
            const int64_t now_ns   = steadyNowNs();
            recorded_stamp_ns      = now_ns;
            eff_recv_ns            = now_ns;
            wheel_forwarder_.forwardInto(raw, now_ns, wheel_send_buf_, sim_rate);
        }
        if (!wheel_send_buf_.empty())
        {
            zmq_send(wheel_pub_, wheel_send_buf_.data(), wheel_send_buf_.size(), ZMQ_DONTWAIT);
            wheel_first_frame_ready_.store(true, std::memory_order_release);
            sent = true;
        }
    }
    if (sent)
    {
        std::lock_guard<std::mutex> hlock(health_mtx_);
        run_health_.onWheelSample(recorded_stamp_ns, eff_recv_ns);
    }
}

void GazeboSimLinkBridge::onGzArmState(const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || unplug_arm_.load(std::memory_order_acquire)) return;
    gazebo_sim::PluginArmStatePacket raw;
    if (!gazebo_sim::decodePluginArmState(msg.data(), raw)) return;
    ArmStatePayload p;
    p.status_bits      = raw.status_bits;
    p.model_id         = raw.model_id;
    p.digital_in_bits  = raw.digital_in_bits;
    p.digital_out_bits = raw.digital_out_bits;
    p.pos_rad          = raw.pos_rad;
    p.vel_rad_s        = raw.vel_rad_s;
    p.effort_nm        = raw.effort_nm;

    std::lock_guard<std::mutex> lock(arm_pub_mtx_);
    if (!arm_pub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t  stamp_ns = use_sim_time_clock_
                                  ? (raw.sim_ns > 0 ? raw.sim_ns : latest_sim_ns_.load(std::memory_order_acquire))
                                  : steadyNowNs();
    const uint16_t flags    = use_sim_time_clock_ ? kGzs1HeaderFlagSimTime : 0u;
    encodeArmStateInto({0u, ++arm_seq_, stamp_ns, flags}, p, arm_send_buf_);
    if (!arm_send_buf_.empty()) zmq_send(arm_pub_, arm_send_buf_.data(), arm_send_buf_.size(), ZMQ_DONTWAIT);
}

void GazeboSimLinkBridge::onGzGripperState(const gz::msgs::Bytes &msg)
{
    if (shutting_down_.load(std::memory_order_acquire) || unplug_gripper_.load(std::memory_order_acquire)) return;
    gazebo_sim::PluginGripperStatePacket raw;
    if (!gazebo_sim::decodePluginGripperState(msg.data(), raw)) return;
    GripperStatePayload p;
    p.status_bits   = raw.status_bits;
    p.kind          = (raw.kind == gazebo_sim::kPluginGripperKindRevoluteJaw) ? GripperKind::RevoluteJaw
                                                                              : GripperKind::PrismaticParallel;
    p.position_norm = raw.position_norm;
    p.position_phys = raw.position_phys;
    p.velocity_phys = raw.velocity_phys;
    p.effort_phys   = raw.effort_phys;
    p.min_phys      = raw.min_phys;
    p.max_phys      = raw.max_phys;

    std::lock_guard<std::mutex> lock(gripper_pub_mtx_);
    if (!gripper_pub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t  stamp_ns = use_sim_time_clock_
                                  ? (raw.sim_ns > 0 ? raw.sim_ns : latest_sim_ns_.load(std::memory_order_acquire))
                                  : steadyNowNs();
    const uint16_t flags    = use_sim_time_clock_ ? kGzs1HeaderFlagSimTime : 0u;
    encodeGripperStateInto({0u, ++gripper_seq_, stamp_ns, flags}, p, gripper_send_buf_);
    if (!gripper_send_buf_.empty())
    {
        zmq_send(gripper_pub_, gripper_send_buf_.data(), gripper_send_buf_.size(), ZMQ_DONTWAIT);
    }
}

void GazeboSimLinkBridge::runCommandPollLoop()
{
    zmq_pollitem_t items[4]{};
    int            kind[4]{};  // 0 = wheel, 1 = arm, 2 = gripper, 3 = lockstep wake
    int            n_items = 0;
    if (wheel_cmd_sub_)
    {
        items[n_items] = {wheel_cmd_sub_, 0, ZMQ_POLLIN, 0};
        kind[n_items++] = 0;
    }
    if (arm_cmd_sub_)
    {
        items[n_items] = {arm_cmd_sub_, 0, ZMQ_POLLIN, 0};
        kind[n_items++] = 1;
    }
    if (gripper_cmd_sub_)
    {
        items[n_items] = {gripper_cmd_sub_, 0, ZMQ_POLLIN, 0};
        kind[n_items++] = 2;
    }
    if (cmd_wake_rx_)
    {
        items[n_items] = {cmd_wake_rx_, 0, ZMQ_POLLIN, 0};
        kind[n_items++] = 3;
    }
    if (n_items == 0) return;

    while (!cmd_poll_stop_.load(std::memory_order_acquire) &&
           !shutting_down_.load(std::memory_order_acquire))
    {
        for (int i = 0; i < n_items; ++i) items[i].revents = 0;
        const int rc = zmq_poll(items, n_items, 20);
        if (rc < 0)
        {
            if (zmq_errno() == EINTR) continue;
            break;
        }
        if (cmd_poll_stop_.load(std::memory_order_acquire) ||
            shutting_down_.load(std::memory_order_acquire))
        {
            break;
        }
        bool woke_for_drain = false;
        if (rc > 0)
        {
            for (int i = 0; i < n_items; ++i)
            {
                if (!(items[i].revents & ZMQ_POLLIN)) continue;
                if (kind[i] == 0)
                    pollWheelCommands();
                else if (kind[i] == 1)
                    pollArmCommands();
                else if (kind[i] == 2)
                    pollGripperCommands();
                else if (kind[i] == 3)
                {
                    uint8_t sink[16];
                    while (zmq_recv(cmd_wake_rx_, sink, sizeof(sink), ZMQ_DONTWAIT) >= 0) {}
                    woke_for_drain = true;
                }
            }
        }
        if (woke_for_drain)
        {
            if (wheel_cmd_sub_) pollWheelCommands();
            if (arm_cmd_sub_) pollArmCommands();
            if (gripper_cmd_sub_) pollGripperCommands();
            {
                std::lock_guard<std::mutex> dlock(cmd_drain_mtx_);
                cmd_drain_done_seq_ = cmd_drain_req_seq_;
            }
            cmd_drain_cv_.notify_all();
        }
    }
}

void GazeboSimLinkBridge::runWheelCmdTraceWriterLoop()
{
    std::ofstream out(wheel_cmd_trace_path_, std::ios::out | std::ios::trunc);
    std::vector<gazebo_sim::WheelCmdTraceRecord> batch;
    while (true)
    {
        {
            std::unique_lock<std::mutex> lock(wheel_cmd_trace_mtx_);
            wheel_cmd_trace_cv_.wait(lock, [this]() {
                return !wheel_cmd_trace_ring_.empty() || wheel_cmd_trace_stop_.load(std::memory_order_acquire);
            });
            wheel_cmd_trace_ring_.drainTo(batch);
            if (batch.empty() && wheel_cmd_trace_stop_.load(std::memory_order_acquire)) break;
        }
        if (batch.empty()) continue;
        if (!out.is_open() || !out.good())
        {
            std::lock_guard<std::mutex> lock(wheel_cmd_trace_mtx_);
            wheel_cmd_trace_ring_.noteSinkDrop(static_cast<uint64_t>(batch.size()));
            continue;
        }
        for (const auto &rec : batch)
        {
            const std::string line = gazebo_sim::formatWheelCmdTraceJsonLine(rec);
            out.write(line.data(), static_cast<std::streamsize>(line.size()));
        }
        out.flush();
    }
}

void GazeboSimLinkBridge::pollWheelCommands()
{
    if (!wheel_cmd_sub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t         now_mono_ns   = steadyNowNs();
    const int64_t         sim_now_ns    = latest_sim_ns_.load(std::memory_order_acquire);
    const int64_t         fresh_now_ns  = use_sim_time_clock_ ? (sim_now_ns > 0 ? sim_now_ns : 1LL) : now_mono_ns;
    WheelCmdDrainSelector selector(fresh_now_ns, default_watchdog_ms_, last_forwarded_stamp_mono_ns_);
    const bool            trace_on = wheel_cmd_trace_enabled_;
    if (trace_on) wheel_cmd_trace_batch_.clear();
    int selected_trace_idx = -1;
    int drained            = 0;
    for (; drained < kMaxWheelCmdDrainBatch; ++drained)
    {
        zmq_msg_t zmsg;
        zmq_msg_init(&zmsg);
        const int rc = zmq_msg_recv(&zmsg, wheel_cmd_sub_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&zmsg);
            break;
        }
        const int64_t     pkt_recv_mono_ns = trace_on ? steadyNowNs() : now_mono_ns;
        const std::size_t raw_size         = zmq_msg_size(&zmsg);
        std::string       why;
        const auto        decoded = decodeWheelCmd(
            static_cast<const uint8_t *>(zmq_msg_data(&zmsg)), raw_size, why);
        zmq_msg_close(&zmsg);

        gazebo_sim::WheelCmdTraceRecord trec{};
        if (trace_on)
        {
            trec.recv_seq     = ++wheel_cmd_recv_seq_;
            trec.recv_mono_ns = pkt_recv_mono_ns;
            trec.slot         = sim_slot_;
            trec.raw_bytes    = static_cast<uint32_t>(raw_size);
        }
        if (!decoded)
        {
            if (trace_on)
            {
                trec.decoded = false;
                trec.outcome = "rejected_decode";
                trec.reason  = why;
                wheel_cmd_trace_batch_.push_back(std::move(trec));
            }
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused GZ_WHEEL_CMD frame: %s", why.c_str());
            continue;
        }
        if (trace_on)
        {
            trec.decoded            = true;
            trec.wire_seq           = decoded->header.seq;
            trec.wire_sensor_id     = decoded->header.sensor_id;
            trec.wire_stamp_mono_ns = decoded->header.stamp_mono_ns;
            trec.left_vel_rad_s     = decoded->payload.left_vel_rad_s;
            trec.right_vel_rad_s    = decoded->payload.right_vel_rad_s;
            trec.enable             = decoded->payload.enable;
            trec.watchdog_ms        = decoded->payload.watchdog_ms;
        }
        if (!selector.consider(*decoded, why))
        {
            if (trace_on)
            {
                trec.outcome = "rejected_stale";
                trec.reason  = why;
                wheel_cmd_trace_batch_.push_back(std::move(trec));
            }
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused stale GZ_WHEEL_CMD frame: %s", why.c_str());
            continue;
        }
        if (trace_on)
        {
            trec.outcome       = "coalesced";
            selected_trace_idx = static_cast<int>(wheel_cmd_trace_batch_.size());
            wheel_cmd_trace_batch_.push_back(std::move(trec));
        }
    }
    if (drained >= kMaxWheelCmdDrainBatch)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "[GazeboSimLinkBridge] wheel_cmd backlog hit drain cap (%d frames)", drained);
    }

    const bool has_newest = static_cast<bool>(selector.newest());
    const bool unplugged  = unplug_wheels_.load(std::memory_order_acquire);
    if (trace_on && !wheel_cmd_trace_batch_.empty())
    {
        if (selected_trace_idx >= 0 && selected_trace_idx < static_cast<int>(wheel_cmd_trace_batch_.size()))
        {
            wheel_cmd_trace_batch_[static_cast<std::size_t>(selected_trace_idx)].outcome =
                (has_newest && !unplugged) ? "forwarded" : "dropped_unplugged";
        }
        {
            std::lock_guard<std::mutex> lock(wheel_cmd_trace_mtx_);
            for (auto &rec : wheel_cmd_trace_batch_)
            {
                wheel_cmd_trace_ring_.push(std::move(rec));
            }
        }
        wheel_cmd_trace_cv_.notify_one();
    }
    if (!has_newest) return;
    if (unplugged) return;

    const auto &newest            = *selector.newest();
    last_forwarded_stamp_mono_ns_ = newest.header.stamp_mono_ns;

    gazebo_sim::PluginWheelCmdPacket pkt;
    pkt.enable_byte        = newest.payload.enable ? 1u : 0u;
    pkt.watchdog_ms        = newest.payload.watchdog_ms;
    pkt.left_vel_rad_s     = newest.payload.left_vel_rad_s;
    pkt.right_vel_rad_s    = newest.payload.right_vel_rad_s;
    pkt.accel_limit_rad_s2 = newest.payload.accel_limit_rad_s2;
    pkt.decel_limit_rad_s2 = newest.payload.decel_limit_rad_s2;
    pkt.stamp_mono_ns      = newest.header.stamp_mono_ns;

    gz::msgs::Bytes out;
    out.set_data(gazebo_sim::encodePluginWheelCmd(pkt));
    gz_wheel_cmd_pub_.Publish(out);
}

void GazeboSimLinkBridge::pollArmCommands()
{
    if (!arm_cmd_sub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t sim_now_ns   = latest_sim_ns_.load(std::memory_order_acquire);
    const int64_t now_mono_ns  = use_sim_time_clock_ ? (sim_now_ns > 0 ? sim_now_ns : 1LL) : steadyNowNs();
    for (int drained = 0; drained < 64; ++drained)
    {
        zmq_msg_t zmsg;
        zmq_msg_init(&zmsg);
        const int rc = zmq_msg_recv(&zmsg, arm_cmd_sub_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&zmsg);
            break;
        }
        std::string why;
        const auto  decoded = decodeArmCmd(
            static_cast<const uint8_t *>(zmq_msg_data(&zmsg)), zmq_msg_size(&zmsg), why);
        zmq_msg_close(&zmsg);
        if (!decoded)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused GZ_ARM_CMD frame: %s", why.c_str());
            continue;
        }
        if (!gazebo_sim::checkArmCmdFreshness(decoded->header.stamp_mono_ns, now_mono_ns, why))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] dropped GZ_ARM_CMD frame: %s", why.c_str());
            continue;
        }
        if (unplug_arm_.load(std::memory_order_acquire)) continue;
        gazebo_sim::PluginArmCmdPacket pkt;
        pkt.kind          = static_cast<uint32_t>(decoded->payload.kind);
        pkt.scalar        = decoded->payload.scalar;
        pkt.stamp_mono_ns = decoded->header.stamp_mono_ns;
        pkt.target_rad    = decoded->payload.target_rad;
        gz::msgs::Bytes out;
        out.set_data(gazebo_sim::encodePluginArmCmd(pkt));
        gz_arm_cmd_pub_.Publish(out);
    }
}

void GazeboSimLinkBridge::pollGripperCommands()
{
    if (!gripper_cmd_sub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t sim_now_ns  = latest_sim_ns_.load(std::memory_order_acquire);
    const int64_t now_mono_ns = use_sim_time_clock_ ? (sim_now_ns > 0 ? sim_now_ns : 1LL) : steadyNowNs();
    for (int drained = 0; drained < 64; ++drained)
    {
        zmq_msg_t zmsg;
        zmq_msg_init(&zmsg);
        const int rc = zmq_msg_recv(&zmsg, gripper_cmd_sub_, ZMQ_DONTWAIT);
        if (rc < 0)
        {
            zmq_msg_close(&zmsg);
            break;
        }
        std::string why;
        const auto  decoded = decodeGripperCmd(
            static_cast<const uint8_t *>(zmq_msg_data(&zmsg)), zmq_msg_size(&zmsg), why);
        zmq_msg_close(&zmsg);
        if (!decoded)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused GZ_GRIPPER_CMD frame: %s", why.c_str());
            continue;
        }
        if (!gazebo_sim::checkGripperCmdFreshness(decoded->header.stamp_mono_ns, now_mono_ns, why))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] dropped GZ_GRIPPER_CMD frame: %s", why.c_str());
            continue;
        }
        if (unplug_gripper_.load(std::memory_order_acquire)) continue;
        gazebo_sim::PluginGripperCmdPacket pkt;
        pkt.kind            = static_cast<uint32_t>(decoded->payload.kind);
        pkt.target          = decoded->payload.target;
        pkt.speed_fraction  = decoded->payload.speed_fraction;
        pkt.effort_fraction = decoded->payload.effort_fraction;
        pkt.stamp_mono_ns   = decoded->header.stamp_mono_ns;
        gz::msgs::Bytes out;
        out.set_data(gazebo_sim::encodePluginGripperCmd(pkt));
        gz_gripper_cmd_pub_.Publish(out);
    }
}

}  // namespace gazebo_sim_bridge
