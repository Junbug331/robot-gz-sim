#include <gazebo_sim_policy/DepthCameraRaycaster.h>
#include <gazebo_sim_policy/RngSeedPolicy.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/image.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Element.hh>
#include <sdf/Geometry.hh>
#include <sdf/Plane.hh>
#include <sdf/Sphere.hh>
#include <spdlog/spdlog.h>

namespace gazebo_sim
{
namespace
{

gz::sim::Entity owningModelOf(gz::sim::Entity entity, const gz::sim::EntityComponentManager &ecm)
{
    gz::sim::Entity cur = entity;
    while (cur != gz::sim::kNullEntity)
    {
        if (ecm.EntityHasComponentType(cur, gz::sim::components::Model::typeId)) return cur;
        const auto *parent = ecm.Component<gz::sim::components::ParentEntity>(cur);
        if (!parent) return gz::sim::kNullEntity;
        cur = parent->Data();
    }
    return gz::sim::kNullEntity;
}

DepthPose3 toDepthPose3(const gz::math::Pose3d &p)
{
    DepthPose3 out{};
    out.pos = {p.Pos().X(), p.Pos().Y(), p.Pos().Z()};
    const auto &q = p.Rot();
    const double xx = q.X() * q.X(), yy = q.Y() * q.Y(), zz = q.Z() * q.Z();
    const double xy = q.X() * q.Y(), xz = q.X() * q.Z(), yz = q.Y() * q.Z();
    const double wx = q.W() * q.X(), wy = q.W() * q.Y(), wz = q.W() * q.Z();
    out.rot.m[0][0] = 1.0 - 2.0 * (yy + zz);
    out.rot.m[0][1] = 2.0 * (xy - wz);
    out.rot.m[0][2] = 2.0 * (xz + wy);
    out.rot.m[1][0] = 2.0 * (xy + wz);
    out.rot.m[1][1] = 1.0 - 2.0 * (xx + zz);
    out.rot.m[1][2] = 2.0 * (yz - wx);
    out.rot.m[2][0] = 2.0 * (xz - wy);
    out.rot.m[2][1] = 2.0 * (yz + wx);
    out.rot.m[2][2] = 1.0 - 2.0 * (xx + yy);
    return out;
}

}  // namespace

class DepthCameraPlugin final : public gz::sim::System,
                                public gz::sim::ISystemConfigure,
                                public gz::sim::ISystemPostUpdate,
                                public gz::sim::ISystemReset
{
public:
    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &) override
    {
        if (!sdf)
        {
            spdlog::error("[Gazebo/DepthCamera] missing SDF element");
            return;
        }
        model_ = gz::sim::Model(entity);
        if (!model_.Valid(ecm))
        {
            spdlog::error("[Gazebo/DepthCamera] plugin must be attached to a <model>");
            return;
        }

        const std::string link_name = sdf->Get<std::string>("link_name", "front_depth_link").first;
        link_entity_ = model_.LinkByName(ecm, link_name);
        if (link_entity_ == gz::sim::kNullEntity)
        {
            spdlog::error("[Gazebo/DepthCamera] link '{}' not found on model '{}'", link_name, model_.Name(ecm));
            return;
        }

        topic_ = sdf->Get<std::string>("topic", "/depth_0/image").first;
        rate_hz_ = sdf->Get<double>("rate_hz", 30.0).first;
        if (!std::isfinite(rate_hz_) || rate_hz_ <= 0.0)
        {
            spdlog::error("[Gazebo/DepthCamera] invalid rate_hz={}", rate_hz_);
            return;
        }
        period_s_ = 1.0 / rate_hz_;

        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
        DepthCameraConfig cfg{};
        cfg.cols = sdf->Get<unsigned int>("cols", 64u).first;
        cfg.rows = sdf->Get<unsigned int>("rows", 48u).first;
        cfg.fov_h_rad = sdf->Get<double>("fov_h_deg", 75.0).first * kDegToRad;
        cfg.fov_v_rad = sdf->Get<double>("fov_v_deg", 62.0).first * kDegToRad;
        cfg.min_depth_m = sdf->Get<double>("min_depth_m", 0.32).first;
        cfg.max_depth_m = sdf->Get<double>("max_depth_m", 6.0).first;
        cfg.noise_std_m = sdf->Get<double>("noise_std_m", 0.005).first;

        const std::string lens_kind = sdf->Get<std::string>("lens_model", "pinhole").first;
        if (lens_kind == "standard" || lens_kind == "fisheye")
        {
            cfg.use_lens_model = true;
            cfg.lens = CameraLensConfig::fromPinholeFov(cfg.cols, cfg.rows, cfg.fov_h_rad, cfg.fov_v_rad);
            cfg.lens.kind = (lens_kind == "fisheye") ? CameraLensKind::Fisheye : CameraLensKind::Standard;
            if (sdf->HasElement("fx")) cfg.lens.fx = sdf->Get<double>("fx");
            if (sdf->HasElement("fy")) cfg.lens.fy = sdf->Get<double>("fy");
            if (sdf->HasElement("cx")) cfg.lens.cx = sdf->Get<double>("cx");
            if (sdf->HasElement("cy")) cfg.lens.cy = sdf->Get<double>("cy");
            if (sdf->HasElement("dist_coeffs"))
            {
                std::istringstream iss(sdf->Get<std::string>("dist_coeffs"));
                double val = 0.0;
                std::size_t idx = 0u;
                while (iss >> val)
                {
                    if (cfg.lens.kind == CameraLensKind::Fisheye)
                    {
                        if (idx < cfg.lens.fisheye_k.size()) cfg.lens.fisheye_k[idx] = val;
                    }
                    else if (idx < cfg.lens.standard_dist.size())
                    {
                        cfg.lens.standard_dist[idx] = val;
                    }
                    ++idx;
                }
            }
        }
        else if (lens_kind != "pinhole")
        {
            spdlog::error("[Gazebo/DepthCamera] unsupported lens_model='{}' (expected pinhole|standard|fisheye)",
                          lens_kind);
            return;
        }

        std::string err;
        if (!raycaster_.configure(cfg, err))
        {
            spdlog::error("[Gazebo/DepthCamera] invalid config for '{}': {}", topic_, err);
            return;
        }
        if (!cfg.use_lens_model)
        {
            pinhole_valid_ = true;
            pinhole_fx_    = 0.5 * static_cast<double>(cfg.cols) / std::tan(0.5 * cfg.fov_h_rad);
            pinhole_fy_    = 0.5 * static_cast<double>(cfg.rows) / std::tan(0.5 * cfg.fov_v_rad);
            pinhole_cx_    = 0.5 * static_cast<double>(cfg.cols) - 0.5;
            pinhole_cy_    = 0.5 * static_cast<double>(cfg.rows) - 0.5;
        }

        pub_ = node_.Advertise<gz::msgs::Image>(topic_);
        const uint32_t requested_seed = static_cast<uint32_t>(sdf->Get<unsigned int>("rng_seed", 0u).first);
        bool           from_entropy   = false;
        rng_seed_                     = resolveSeed32(requested_seed, &from_entropy);
        rng_.seed(rng_seed_);
        accum_s_ = period_s_;
        configured_ = true;
        spdlog::info("[Gazebo/DepthCamera] configured link={} topic={} {}x{} @ {:.1f} Hz range=[{:.2f}, {:.2f}] m "
                     "rng_seed={}({})",
                     link_name, topic_, cfg.cols, cfg.rows, rate_hz_, cfg.min_depth_m, cfg.max_depth_m,
                     rng_seed_, from_entropy ? "entropy" : "explicit");
    }

    void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
    {
        accum_s_ = period_s_;
        rng_.seed(rng_seed_);
        depth_mm_.clear();
    }

    void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &ecm) override
    {
        if (!configured_ || info.paused) return;
        const double dt_s = std::chrono::duration<double>(info.dt).count();
        if (std::isfinite(dt_s) && dt_s > 0.0)
        {
            accum_s_ += dt_s;
        }
        if (accum_s_ + 1e-9 < period_s_) return;
        accum_s_ = std::fmod(accum_s_, period_s_);

        const auto capture_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        collectPrimitives(ecm);
        const DepthPose3 sensor_pose = toDepthPose3(gz::sim::worldPose(link_entity_, ecm));
        raycaster_.renderDepthMm(sensor_pose, primitives_, depth_mm_, &rng_);

        gz::msgs::Image msg;
        const auto sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
        msg.mutable_header()->mutable_stamp()->set_sec(sim_ns / 1000000000LL);
        msg.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(sim_ns % 1000000000LL));
        auto *capture = msg.mutable_header()->add_data();
        capture->set_key("capture_steady_ns");
        capture->add_value(std::to_string(capture_ns));
        if (pinhole_valid_)
        {
            const auto add_num = [&msg](const char *key, double val) {
                std::ostringstream os;
                os.imbue(std::locale::classic());
                os << std::setprecision(17) << val;
                auto *kv = msg.mutable_header()->add_data();
                kv->set_key(key);
                kv->add_value(os.str());
            };
            add_num("pinhole_fx", pinhole_fx_);
            add_num("pinhole_fy", pinhole_fy_);
            add_num("pinhole_cx", pinhole_cx_);
            add_num("pinhole_cy", pinhole_cy_);
        }
        msg.set_width(raycaster_.config().cols);
        msg.set_height(raycaster_.config().rows);
        msg.set_step(raycaster_.config().cols * static_cast<uint32_t>(sizeof(uint16_t)));
        msg.set_pixel_format_type(gz::msgs::PixelFormatType::L_INT16);
        msg.set_data(reinterpret_cast<const char *>(depth_mm_.data()), depth_mm_.size() * sizeof(uint16_t));
        pub_.Publish(msg);
    }

private:
    void collectPrimitives(const gz::sim::EntityComponentManager &ecm)
    {
        primitives_.clear();
        ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
            [&](const gz::sim::Entity &col_ent,
                const gz::sim::components::Collision *,
                const gz::sim::components::Geometry *geom_comp) -> bool {
                if (owningModelOf(col_ent, ecm) == model_.Entity()) return true;
                const sdf::Geometry &g = geom_comp->Data();
                DepthPrimitive prim{};
                if (g.Type() == sdf::GeometryType::BOX && g.BoxShape())
                {
                    prim.kind = DepthPrimitiveKind::Box;
                    const auto s = g.BoxShape()->Size();
                    prim.dims = {0.5 * s.X(), 0.5 * s.Y(), 0.5 * s.Z()};
                }
                else if (g.Type() == sdf::GeometryType::CYLINDER && g.CylinderShape())
                {
                    prim.kind = DepthPrimitiveKind::Cylinder;
                    prim.dims = {g.CylinderShape()->Radius(), 0.5 * g.CylinderShape()->Length(), 0.0};
                }
                else if (g.Type() == sdf::GeometryType::SPHERE && g.SphereShape())
                {
                    prim.kind = DepthPrimitiveKind::Sphere;
                    prim.dims = {g.SphereShape()->Radius(), 0.0, 0.0};
                }
                else if (g.Type() == sdf::GeometryType::PLANE && g.PlaneShape())
                {
                    prim.kind = DepthPrimitiveKind::Plane;
                    const auto s = g.PlaneShape()->Size();
                    prim.dims = {0.5 * s.X(), 0.5 * s.Y(), 0.0};
                }
                else
                {
                    return true;
                }
                prim.pose = toDepthPose3(gz::sim::worldPose(col_ent, ecm));
                primitives_.push_back(prim);
                return true;
            });
    }

    gz::sim::Model model_{gz::sim::kNullEntity};
    gz::sim::Entity link_entity_{gz::sim::kNullEntity};
    gz::transport::Node node_;
    gz::transport::Node::Publisher pub_;
    DepthCameraRaycaster raycaster_;
    std::vector<DepthPrimitive> primitives_;
    std::vector<uint16_t> depth_mm_;
    uint32_t rng_seed_ = 0u;
    std::mt19937 rng_{};
    std::string topic_;
    double rate_hz_ = 30.0;
    double period_s_ = 1.0 / 30.0;
    double accum_s_ = 0.0;
    bool   pinhole_valid_ = false;
    double pinhole_fx_ = 0.0;
    double pinhole_fy_ = 0.0;
    double pinhole_cx_ = 0.0;
    double pinhole_cy_ = 0.0;
    bool configured_ = false;
};

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::DepthCameraPlugin,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPostUpdate,
              gz::sim::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::DepthCameraPlugin, "gazebo_sim::DepthCameraPlugin")
