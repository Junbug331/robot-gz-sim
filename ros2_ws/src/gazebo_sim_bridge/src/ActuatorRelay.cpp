#include "gazebo_sim_bridge/GazeboSimLinkBridge.h"
#include "gazebo_sim_policy/ArmTrajectoryController.h"
#include "gazebo_sim_policy/GripperForceController.h"
#include "gazebo_sim_policy/PluginWireCodec.h"

#include <zmq.h>

#include <cerrno>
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

    std::lock_guard<std::mutex> lock(wheel_pub_mtx_);
    if (!wheel_pub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const double sim_rate = current_sim_rate_.load(std::memory_order_acquire);
    wheel_forwarder_.forwardInto(raw, steadyNowNs(), wheel_send_buf_, sim_rate);
    if (!wheel_send_buf_.empty())
    {
        zmq_send(wheel_pub_, wheel_send_buf_.data(), wheel_send_buf_.size(), ZMQ_DONTWAIT);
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
    encodeArmStateInto({0u, ++arm_seq_, steadyNowNs()}, p, arm_send_buf_);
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
    encodeGripperStateInto({0u, ++gripper_seq_, steadyNowNs()}, p, gripper_send_buf_);
    if (!gripper_send_buf_.empty())
    {
        zmq_send(gripper_pub_, gripper_send_buf_.data(), gripper_send_buf_.size(), ZMQ_DONTWAIT);
    }
}

void GazeboSimLinkBridge::runCommandPollLoop()
{
    zmq_pollitem_t items[3]{};
    int            kind[3]{};  // 0 = wheel, 1 = arm, 2 = gripper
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
        if (rc == 0) continue;
        if (cmd_poll_stop_.load(std::memory_order_acquire) ||
            shutting_down_.load(std::memory_order_acquire))
        {
            break;
        }
        for (int i = 0; i < n_items; ++i)
        {
            if (!(items[i].revents & ZMQ_POLLIN)) continue;
            if (kind[i] == 0)
                pollWheelCommands();
            else if (kind[i] == 1)
                pollArmCommands();
            else if (kind[i] == 2)
                pollGripperCommands();
        }
    }
}

void GazeboSimLinkBridge::pollWheelCommands()
{
    if (!wheel_cmd_sub_ || shutting_down_.load(std::memory_order_acquire)) return;
    const int64_t         now_mono_ns = steadyNowNs();
    WheelCmdDrainSelector selector(now_mono_ns, default_watchdog_ms_, last_forwarded_stamp_mono_ns_);
    int                   drained = 0;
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
        std::string why;
        const auto  decoded = decodeWheelCmd(
            static_cast<const uint8_t *>(zmq_msg_data(&zmsg)), zmq_msg_size(&zmsg), why);
        zmq_msg_close(&zmsg);
        if (!decoded)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused GZ_WHEEL_CMD frame: %s", why.c_str());
            continue;
        }
        if (!selector.consider(*decoded, why))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "[GazeboSimLinkBridge] refused stale GZ_WHEEL_CMD frame: %s", why.c_str());
            continue;
        }
    }
    if (drained >= kMaxWheelCmdDrainBatch)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "[GazeboSimLinkBridge] wheel_cmd backlog hit drain cap (%d frames)", drained);
    }
    if (!selector.newest()) return;
    if (unplug_wheels_.load(std::memory_order_acquire)) return;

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
    const int64_t now_mono_ns = steadyNowNs();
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
    const int64_t now_mono_ns = steadyNowNs();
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
