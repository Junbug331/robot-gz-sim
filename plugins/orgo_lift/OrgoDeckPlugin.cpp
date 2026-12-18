#include "OrgoDeckController.h"
#include "OrgoDeckLoadEstimator.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <linux/can/raw.h>
#include <net/if.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <unordered_map>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <sdf/Element.hh>
#include <spdlog/spdlog.h>

namespace gazebo_sim
{
namespace comp = gz::sim::components;

class OrgoDeckPlugin final : public gz::sim::System,
                             public gz::sim::ISystemConfigure,
                             public gz::sim::ISystemPreUpdate,
                             public gz::sim::ISystemPostUpdate,
                             public gz::sim::ISystemReset
{
public:
    ~OrgoDeckPlugin() override
    {
        if (socket_ >= 0) close(socket_);
    }

    void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override
    {
        model_entity_ = entity;
        gz::sim::Model model(entity);
        joint_ = model.JointByName(ecm, "lift_deck_joint");
        if (joint_ == gz::sim::kNullEntity)
        {
            spdlog::error("[Gazebo/OrgoDeck] lift_deck_joint is missing");
            return;
        }
        deck_link_ = model.LinkByName(ecm, "lift_deck_link");
        if (deck_link_ != gz::sim::kNullEntity)
        {
            deck_collisions_ = ecm.ChildrenByComponents(deck_link_, comp::Collision());
            for (const gz::sim::Entity col : deck_collisions_)
            {
                if (!ecm.EntityHasComponentType(col, comp::ContactSensorData::typeId))
                {
                    ecm.CreateComponent(col, comp::ContactSensorData());
                }
            }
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
        enable_dynamic_load_sensing_ = sdf->Get<bool>("enable_dynamic_load_sensing", true).first;
        const double load_filter_tau_s = sdf->Get<double>("load_filter_tau_s", 0.08).first;
        const double load_contact_hold_s = sdf->Get<double>("load_contact_hold_s", 0.10).first;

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

        OrgoDeckLoadEstimator::Config load_cfg{};
        load_cfg.static_fallback_mass_kg = payload_mass_kg;
        load_cfg.filter_tau_s            = load_filter_tau_s;
        load_cfg.contact_hold_s          = load_contact_hold_s;
        load_estimator_.reset(load_cfg);
        model_mass_cache_.clear();
        collision_model_cache_.clear();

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
        load_estimator_.reset();
        model_mass_cache_.clear();
        collision_model_cache_.clear();
        if (joint_ != gz::sim::kNullEntity) ecm.SetComponentData<comp::JointVelocityCmd>(joint_, {0.0});
    }

    void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) override
    {
        if (info.paused || !enable_dynamic_load_sensing_ || deck_collisions_.empty()) return;
        const double dt_s = std::chrono::duration<double>(info.dt).count();
        if (!std::isfinite(dt_s) || dt_s <= 0.0) return;

        contacted_models_scratch_.clear();
        for (const gz::sim::Entity col_ent : deck_collisions_)
        {
            const auto *data = ecm.Component<comp::ContactSensorData>(col_ent);
            if (!data) continue;
            const gz::msgs::Contacts &raw = data->Data();
            const int n_contacts          = raw.contact_size();
            for (int i = 0; i < n_contacts; ++i)
            {
                const gz::msgs::Contact &c            = raw.contact(i);
                const gz::sim::Entity    e1           = static_cast<gz::sim::Entity>(c.collision1().id());
                const gz::sim::Entity    e2           = static_cast<gz::sim::Entity>(c.collision2().id());
                const gz::sim::Entity    other_entity = (e1 == col_ent) ? e2 : e1;
                if (other_entity == gz::sim::kNullEntity) continue;

                const gz::sim::Entity other_model = resolveTopLevelModel(other_entity, ecm);
                if (other_model == gz::sim::kNullEntity || other_model == model_entity_) continue;
                const auto *st = ecm.Component<comp::Static>(other_model);
                if (st && st->Data()) continue;

                if (std::find(contacted_models_scratch_.begin(), contacted_models_scratch_.end(), other_model) ==
                    contacted_models_scratch_.end())
                {
                    contacted_models_scratch_.push_back(other_model);
                }
            }
        }

        double sensed_mass_kg = 0.0;
        for (const gz::sim::Entity m_ent : contacted_models_scratch_)
        {
            sensed_mass_kg += lookupModelMassKg(m_ent, ecm);
        }
        const bool   has_contact    = !contacted_models_scratch_.empty() && sensed_mass_kg > 0.0;
        const double sensed_force_n = sensed_mass_kg * OrgoDeckLoadEstimator::kGravityMps2;
        const double filtered_n     = load_estimator_.step(sensed_force_n, has_contact, dt_s);
        controller_.setLoadForceN(filtered_n);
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
        const double dt_s    = info.paused ? 0.0 : std::chrono::duration<double>(info.dt).count();
        const double cmd_vel = controller_.velocity(height_m, dt_s);
        // DART's JointLimitConstraint locks JointVelocityCmd at v=0 whenever a prismatic joint rests
        // infinitesimally past a hard stop (e.g. q = -1e-14 < lower = 0.0). A 10 um (0.2 pulse)
        // inward JointPositionReset releases the active stop without changing quantized pulses.
        constexpr double kLimitEscapeTriggerM = 1e-6;
        constexpr double kLimitEscapeOffsetM  = 1e-5;
        if (cmd_vel > 0.0 && height_m <= kLimitEscapeTriggerM)
        {
            ecm.SetComponentData<comp::JointPositionReset>(joint_, {kLimitEscapeOffsetM});
        }
        else if (cmd_vel < 0.0 && height_m >= OrgoDeckController::kTravelM - kLimitEscapeTriggerM)
        {
            ecm.SetComponentData<comp::JointPositionReset>(joint_, {OrgoDeckController::kTravelM - kLimitEscapeOffsetM});
        }
        ecm.SetComponentData<comp::JointVelocityCmd>(joint_, {cmd_vel});
    }

private:
    gz::sim::Entity resolveTopLevelModel(gz::sim::Entity entity, const gz::sim::EntityComponentManager &ecm)
    {
        const auto it = collision_model_cache_.find(entity);
        if (it != collision_model_cache_.end()) return it->second;
        gz::sim::Entity cur       = entity;
        gz::sim::Entity top_model = gz::sim::kNullEntity;
        for (int depth = 0; depth < 32 && cur != gz::sim::kNullEntity; ++depth)
        {
            if (ecm.EntityHasComponentType(cur, comp::Model::typeId)) top_model = cur;
            const auto *parent = ecm.Component<comp::ParentEntity>(cur);
            if (!parent) break;
            cur = parent->Data();
        }
        if (top_model != gz::sim::kNullEntity) collision_model_cache_.emplace(entity, top_model);
        return top_model;
    }

    double lookupModelMassKg(gz::sim::Entity model_ent, const gz::sim::EntityComponentManager &ecm)
    {
        const auto it = model_mass_cache_.find(model_ent);
        if (it != model_mass_cache_.end()) return it->second;
        double total_kg = 0.0;
        for (const gz::sim::Entity link_ent : ecm.ChildrenByComponents(model_ent, comp::Link()))
        {
            const auto *inertial = ecm.Component<comp::Inertial>(link_ent);
            if (!inertial) continue;
            const double m = inertial->Data().MassMatrix().Mass();
            if (std::isfinite(m) && m > 0.0) total_kg += m;
        }
        model_mass_cache_.emplace(model_ent, total_kg);
        return total_kg;
    }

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

    gz::sim::Entity                           model_entity_                = gz::sim::kNullEntity;
    gz::sim::Entity                           joint_                       = gz::sim::kNullEntity;
    gz::sim::Entity                           deck_link_                   = gz::sim::kNullEntity;
    std::vector<gz::sim::Entity>              deck_collisions_;
    std::vector<gz::sim::Entity>              contacted_models_scratch_;
    std::unordered_map<gz::sim::Entity, gz::sim::Entity> collision_model_cache_;
    std::unordered_map<gz::sim::Entity, double>          model_mass_cache_;
    bool                                      enable_dynamic_load_sensing_ = true;
    int                                       socket_                      = -1;
    OrgoDeckController::Config                config_{};
    bool                                      position_invalid_            = false;
    std::string                               iface_                       = "can2";
    OrgoDeckController                        controller_;
    OrgoDeckLoadEstimator                     load_estimator_;
};
}// namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::OrgoDeckPlugin, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate, gz::sim::ISystemReset)
