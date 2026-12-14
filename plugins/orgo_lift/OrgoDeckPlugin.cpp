#include "OrgoDeckController.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <linux/can/raw.h>
#include <net/if.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <sdf/Element.hh>
#include <spdlog/spdlog.h>

namespace gazebo_sim
{
namespace comp = gz::sim::components;

class OrgoDeckPlugin final : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate, public gz::sim::ISystemReset
{
public:
    ~OrgoDeckPlugin() override
    {
        if (socket_ >= 0) close(socket_);
    }

    void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override
    {
        joint_ = gz::sim::Model(entity).JointByName(ecm, "lift_deck_joint");
        if (joint_ == gz::sim::kNullEntity)
        {
            spdlog::error("[Gazebo/OrgoDeck] lift_deck_joint is missing");
            return;
        }
        if (!ecm.Component<comp::JointPosition>(joint_)) ecm.CreateComponent(joint_, comp::JointPosition());
        ecm.SetComponentData<comp::JointVelocityCmd>(joint_, {0.0});
        const auto alarm = sdf->Get<unsigned int>("initial_alarm_code", 0).first;
        if (alarm > 255)
        {
            spdlog::error("[Gazebo/OrgoDeck] initial_alarm_code {} exceeds one byte", alarm);
            return;
        }
        iface_ = sdf->Get<std::string>("can_interface", "can2").first;
        if (iface_.empty() || iface_.size() >= IFNAMSIZ)
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid can_interface '{}' (length {})", iface_, iface_.size());
            return;
        }
        const double up_speed_mps =
            sdf->Get<double>("up_speed_mps", OrgoDeckController::kDefaultUpSpeedMps).first;
        const double down_speed_mps =
            sdf->Get<double>("down_speed_mps", OrgoDeckController::kDefaultDownSpeedMps).first;
        if (!std::isfinite(up_speed_mps) || up_speed_mps <= 0.0)
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid up_speed_mps {}", up_speed_mps);
            return;
        }
        if (!std::isfinite(down_speed_mps) || down_speed_mps <= 0.0)
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid down_speed_mps {}", down_speed_mps);
            return;
        }
        const double load_speed_drop_per_100kg = sdf->Get<double>("load_speed_drop_per_100kg", 0.0).first;
        if (!std::isfinite(load_speed_drop_per_100kg) || load_speed_drop_per_100kg < 0.0 ||
            load_speed_drop_per_100kg > 0.8)
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid load_speed_drop_per_100kg {}", load_speed_drop_per_100kg);
            return;
        }
        const double payload_mass_kg = sdf->Get<double>("payload_mass_kg", 0.0).first;
        if (!std::isfinite(payload_mass_kg) || payload_mass_kg < 0.0)
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid payload_mass_kg {}", payload_mass_kg);
            return;
        }
        const double overload_mass_kg = sdf->Get<double>("overload_mass_kg", 0.0).first;
        if (!std::isfinite(overload_mass_kg) || overload_mass_kg < 0.0)
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid overload_mass_kg {}", overload_mass_kg);
            return;
        }
        const double channel2_skew_mm = sdf->Get<double>("channel2_skew_mm", 0.0).first;
        if (!std::isfinite(channel2_skew_mm))
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid channel2_skew_mm {}", channel2_skew_mm);
            return;
        }
        const double channel2_speed_scale = sdf->Get<double>("channel2_speed_scale", 1.0).first;
        if (!std::isfinite(channel2_speed_scale) || channel2_speed_scale <= 0.0)
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid channel2_speed_scale {}", channel2_speed_scale);
            return;
        }
        const double diff_alarm_threshold_mm = sdf->Get<double>("diff_alarm_threshold_mm", 0.0).first;
        if (!std::isfinite(diff_alarm_threshold_mm) || diff_alarm_threshold_mm < 0.0)
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid diff_alarm_threshold_mm {}", diff_alarm_threshold_mm);
            return;
        }
        const double post_lower_settle_s = sdf->Get<double>("post_lower_settle_s", 0.0).first;
        if (!std::isfinite(post_lower_settle_s) || post_lower_settle_s < 0.0)
        {
            spdlog::error("[Gazebo/OrgoDeck] invalid post_lower_settle_s {}", post_lower_settle_s);
            return;
        }

        config_                           = OrgoDeckController::Config{};
        config_.alarm                     = static_cast<uint8_t>(alarm);
        config_.up_speed_mps              = up_speed_mps;
        config_.down_speed_mps            = down_speed_mps;
        config_.load_speed_drop_per_100kg = load_speed_drop_per_100kg;
        config_.payload_mass_kg           = payload_mass_kg;
        config_.overload_mass_kg          = overload_mass_kg;
        config_.channel2_skew_mm          = channel2_skew_mm;
        config_.channel2_speed_scale      = channel2_speed_scale;
        config_.diff_alarm_threshold_mm   = diff_alarm_threshold_mm;
        config_.post_lower_settle_s       = post_lower_settle_s;
        controller_                       = OrgoDeckController(config_);

        socket_ = socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, CAN_RAW);
        if (socket_ < 0)
        {
            fail("socket");
            return;
        }
        const can_filter filter{0x607, CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG};
        if (setsockopt(socket_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0)
        {
            fail("filter");
            return;
        }
        sockaddr_can address{};
        address.can_family  = AF_CAN;
        address.can_ifindex = if_nametoindex(iface_.c_str());
        if (!address.can_ifindex)
        {
            fail("interface index");
            return;
        }
        if (bind(socket_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0)
        {
            fail("bind");
            return;
        }
        spdlog::info("[Gazebo/OrgoDeck] listening on {} for lift_deck_joint "
                     "(up={:.6f} m/s, down={:.6f} m/s, load_drop={:.3f}/100kg, payload={:.1f} kg, "
                     "ch2_skew={:.2f} mm, ch2_scale={:.3f}, settle={:.2f} s)",
                     iface_, config_.up_speed_mps, config_.down_speed_mps, config_.load_speed_drop_per_100kg,
                     config_.payload_mass_kg, config_.channel2_skew_mm, config_.channel2_speed_scale,
                     config_.post_lower_settle_s);
    }

    void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &ecm) override
    {
        if (socket_ >= 0)
        {
            for (int i = 0; i < 256; ++i)
            {
                can_frame discard{};
                const auto received = read(socket_, &discard, sizeof(discard));
                if (received < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) break;
                if (received <= 0)
                {
                    if (received < 0) fail("reset_drain");
                    break;
                }
            }
        }
        position_invalid_ = false;
        controller_       = OrgoDeckController(config_);
        if (joint_ != gz::sim::kNullEntity) ecm.SetComponentData<comp::JointVelocityCmd>(joint_, {0.0});
    }

    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override
    {
        if (joint_ == gz::sim::kNullEntity || socket_ < 0) return;
        const auto *position = ecm.Component<comp::JointPosition>(joint_);
        if (!position || position->Data().empty() || !std::isfinite(position->Data()[0]))
        {
            if (!position_invalid_)
            {
                position_invalid_ = true;
                if (!position)
                    spdlog::warn("[Gazebo/OrgoDeck] joint position unavailable: reason=missing_component; halting deck");
                else if (position->Data().empty())
                    spdlog::warn("[Gazebo/OrgoDeck] joint position unavailable: reason=empty_data; halting deck");
                else
                    spdlog::warn("[Gazebo/OrgoDeck] joint position non-finite: value={}; halting deck", position->Data()[0]);
            }
            controller_.halt();
            ecm.SetComponentData<comp::JointVelocityCmd>(joint_, {0.0});
            return;
        }
        if (position_invalid_)
        {
            position_invalid_ = false;
            spdlog::info("[Gazebo/OrgoDeck] joint position recovered: height_m={:.5f}", position->Data()[0]);
        }

        const double height_m = position->Data()[0];
        // Bound the physics callback under bus load. SocketCAN preserves request order.
        for (int i = 0; i < 64; ++i)
        {
            can_frame request{};
            const auto received = read(socket_, &request, sizeof(request));
            if (received < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) break;
            if (received < 0)
            {
                fail("read");
                break;
            }
            if (static_cast<size_t>(received) != sizeof(request))
            {
                failShort("read", received, sizeof(request));
                break;
            }
            auto response = controller_.handle(request, height_m);
            if (!response) continue;
            const auto sent = write(socket_, &*response, sizeof(*response));
            if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS || errno == EINTR))
            {
                spdlog::warn("[Gazebo/OrgoDeck] transient CAN write backpressure on '{}': {}",
                             iface_, std::strerror(errno));
                break;
            }
            if (sent < 0)
            {
                fail("write");
                break;
            }
            if (static_cast<size_t>(sent) != sizeof(*response))
            {
                failShort("write", sent, sizeof(*response));
                break;
            }
        }
        const double dt_s = info.paused ? 0.0 : std::chrono::duration<double>(info.dt).count();
        ecm.SetComponentData<comp::JointVelocityCmd>(joint_, {controller_.velocity(height_m, dt_s)});
    }

private:
    void closeSocketAndHalt()
    {
        if (socket_ >= 0) close(socket_);
        socket_ = -1;
        controller_.halt();
    }

    void fail(const char *operation)
    {
        const int error = errno;
        spdlog::error("[Gazebo/OrgoDeck] {} on {} failed: {} ({})", operation, iface_, std::strerror(error), error);
        closeSocketAndHalt();
    }

    void failShort(const char *operation, ssize_t actual, size_t expected)
    {
        spdlog::error("[Gazebo/OrgoDeck] {} on {} returned short byte count: got={} expected={}", operation, iface_, actual, expected);
        closeSocketAndHalt();
    }

    gz::sim::Entity joint_            = gz::sim::kNullEntity;
    int socket_                       = -1;
    OrgoDeckController::Config config_{};
    bool position_invalid_            = false;
    std::string iface_                = "can2";
    OrgoDeckController controller_;
};
}// namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::OrgoDeckPlugin, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
