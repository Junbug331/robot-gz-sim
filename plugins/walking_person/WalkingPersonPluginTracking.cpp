#include "WalkingPersonPlugin.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string_view>
#include <utility>

#include <gz/math/Matrix3.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Static.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Geometry.hh>
#include <sdf/Sphere.hh>

namespace gazebo_sim
{

void WalkingPersonPlugin::scanModelColliders(gz::sim::Entity model_ent,
                                             const gz::sim::EntityComponentManager &ecm,
                                             std::vector<BodyPrimitive> &out) const
{
    out.clear();
    if (model_ent == gz::sim::kNullEntity) return;
    auto owningModelOf = [&ecm](gz::sim::Entity ent) -> gz::sim::Entity {
        gz::sim::Entity cur = ent;
        for (int depth = 0; depth < 16; ++depth)
        {
            if (ecm.EntityHasComponentType(cur, gz::sim::components::Model::typeId)) return cur;
            const auto *parent_comp = ecm.Component<gz::sim::components::ParentEntity>(cur);
            if (!parent_comp) return gz::sim::kNullEntity;
            cur = parent_comp->Data();
        }
        return gz::sim::kNullEntity;
    };
    auto owningLinkOf = [&ecm](gz::sim::Entity ent) -> gz::sim::Entity {
        gz::sim::Entity cur = ent;
        for (int depth = 0; depth < 8; ++depth)
        {
            if (ecm.EntityHasComponentType(cur, gz::sim::components::Link::typeId)) return cur;
            const auto *parent_comp = ecm.Component<gz::sim::components::ParentEntity>(cur);
            if (!parent_comp) return gz::sim::kNullEntity;
            cur = parent_comp->Data();
        }
        return gz::sim::kNullEntity;
    };

    ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
        [&](const gz::sim::Entity &col_ent, const gz::sim::components::Collision *,
            const gz::sim::components::Geometry *geom_comp) -> bool {
            if (!geom_comp || owningModelOf(col_ent) != model_ent) return true;
            const gz::sim::Entity link_ent = owningLinkOf(col_ent);
            if (link_ent == gz::sim::kNullEntity) return true;

            BodyPrimitive prim{};
            prim.link_ent = link_ent;
            const auto *lname = ecm.Component<gz::sim::components::Name>(link_ent);
            const auto *cname = ecm.Component<gz::sim::components::Name>(col_ent);
            prim.part = classifyWalkingBodyPart(
                lname ? std::string_view(lname->Data()) : std::string_view{},
                cname ? std::string_view(cname->Data()) : std::string_view{});
            if (const auto *pose_comp = ecm.Component<gz::sim::components::Pose>(col_ent))
                prim.link_T_col = pose_comp->Data();

            const sdf::Geometry &geom = geom_comp->Data();
            if (geom.Type() == sdf::GeometryType::BOX && geom.BoxShape())
            {
                const gz::math::Vector3d he = geom.BoxShape()->Size() * 0.5;
                if (he.X() <= 0.0 || he.Y() <= 0.0 || he.Z() <= 0.0) return true;
                prim.kind = BodyPrimitive::Kind::Box;
                prim.dim0 = he.X();
                prim.dim1 = he.Y();
                prim.dim2 = he.Z();
                out.push_back(prim);
            }
            else if (geom.Type() == sdf::GeometryType::CYLINDER && geom.CylinderShape())
            {
                const double r  = geom.CylinderShape()->Radius();
                const double hl = geom.CylinderShape()->Length() * 0.5;
                if (r <= 0.0 || hl <= 0.0) return true;
                prim.kind = BodyPrimitive::Kind::Cylinder;
                prim.dim0 = r;
                prim.dim1 = hl;
                out.push_back(prim);
            }
            else if (geom.Type() == sdf::GeometryType::SPHERE && geom.SphereShape())
            {
                const double r = geom.SphereShape()->Radius();
                if (r <= 0.0) return true;
                prim.kind = BodyPrimitive::Kind::Sphere;
                prim.dim0 = r;
                out.push_back(prim);
            }
            return true;
        });
}

void WalkingPersonPlugin::prepareTrackedRobotObbCache(TrackedRobot &tracked,
                                                      const gz::sim::EntityComponentManager &ecm) const
{
    tracked.obb_links.clear();
    tracked.obb_sig_scratch.clear();
    tracked.obb_cache.clear();
    tracked.obb_cache_eligible = false;
    if (tracked.entity == gz::sim::kNullEntity || tracked.colliders.empty()) return;

    for (const auto &prim : tracked.colliders)
    {
        const auto *parent_comp = ecm.Component<gz::sim::components::ParentEntity>(prim.link_ent);
        if (!parent_comp || parent_comp->Data() != tracked.entity) return;

        auto it = std::find_if(tracked.obb_links.begin(), tracked.obb_links.end(),
                               [&](const CachedObbLink &cl) { return cl.link_ent == prim.link_ent; });
        const bool centered_sym = (prim.link_T_col.Pos().Length() <= 1e-6) &&
                                  (prim.kind == BodyPrimitive::Kind::Cylinder || prim.kind == BodyPrimitive::Kind::Sphere);
        if (it == tracked.obb_links.end())
        {
            CachedObbLink cl{};
            cl.link_ent  = prim.link_ent;
            cl.axis_only = centered_sym;
            cl.col_rot   = prim.link_T_col.Rot();
            cl.is_sphere = (prim.kind == BodyPrimitive::Kind::Sphere);
            tracked.obb_links.push_back(cl);
        }
        else if (it->axis_only)
        {
            // Multiple primitives on one link stay axis_only only if all are centered spheres.
            if (!centered_sym || prim.kind != BodyPrimitive::Kind::Sphere)
            {
                it->axis_only = false;
            }
        }
    }
    tracked.obb_sig_scratch.reserve(tracked.obb_links.size());
    tracked.obb_cache_eligible = !tracked.obb_links.empty();
}

bool WalkingPersonPlugin::resolveTrackedRobotObb2D(TrackedRobot &tracked,
                                                   const gz::math::Pose3d &world_T_model,
                                                   const gz::sim::EntityComponentManager &ecm,
                                                   double &center_x_m,
                                                   double &center_y_m,
                                                   double &half_length_m,
                                                   double &half_width_m) const
{
    if (!tracked.colliders_scanned)
    {
        scanModelColliders(tracked.entity, ecm, tracked.colliders);
        tracked.colliders_scanned = !tracked.colliders.empty();
        if (tracked.colliders_scanned) prepareTrackedRobotObbCache(tracked, ecm);
    }
    if (!tracked.obb_cache_eligible)
    {
        return computeTrueBodyObb2D(tracked.entity, world_T_model, tracked.colliders, ecm,
                                    center_x_m, center_y_m, half_length_m, half_width_m);
    }

    const double roll  = world_T_model.Rot().Roll();
    const double pitch = world_T_model.Rot().Pitch();
    tracked.obb_sig_scratch.clear();
    bool sigs_ok = true;
    for (const auto &cl : tracked.obb_links)
    {
        const auto *pose_comp = ecm.Component<gz::sim::components::Pose>(cl.link_ent);
        if (!pose_comp)
        {
            sigs_ok = false;
            break;
        }
        const gz::math::Pose3d &model_T_link = pose_comp->Data();
        RobotObbLinkSignature   sig{};
        sig.x         = model_T_link.Pos().X();
        sig.y         = model_T_link.Pos().Y();
        sig.z         = model_T_link.Pos().Z();
        sig.axis_only = cl.axis_only;
        if (cl.axis_only)
        {
            if (!cl.is_sphere)
            {
                const gz::math::Vector3d ax =
                    (model_T_link.Rot() * cl.col_rot).RotateVector(gz::math::Vector3d::UnitZ);
                sig.r0 = ax.X();
                sig.r1 = ax.Y();
                sig.r2 = ax.Z();
            }
            sig.r3 = 0.0;
        }
        else
        {
            sig.r0 = model_T_link.Rot().X();
            sig.r1 = model_T_link.Rot().Y();
            sig.r2 = model_T_link.Rot().Z();
            sig.r3 = model_T_link.Rot().W();
        }
        tracked.obb_sig_scratch.push_back(sig);
    }

    if (sigs_ok && tracked.obb_cache.canReuse(roll, pitch, tracked.obb_sig_scratch))
    {
        const RobotObb2D &obb = tracked.obb_cache.cachedObb();
        center_x_m            = obb.center_x_m;
        center_y_m            = obb.center_y_m;
        half_length_m         = obb.half_length_m;
        half_width_m          = obb.half_width_m;
        return true;
    }

    if (!computeTrueBodyObb2D(tracked.entity, world_T_model, tracked.colliders, ecm,
                              center_x_m, center_y_m, half_length_m, half_width_m))
    {
        return false;
    }
    if (sigs_ok)
    {
        tracked.obb_cache.store(roll, pitch, tracked.obb_sig_scratch,
                                RobotObb2D{center_x_m, center_y_m, half_length_m, half_width_m});
    }
    return true;
}

bool WalkingPersonPlugin::computeTrueBodyObb2D(gz::sim::Entity model_ent,
                                               const gz::math::Pose3d &world_T_model,
                                               const std::vector<BodyPrimitive> &prims,
                                               const gz::sim::EntityComponentManager &ecm,
                                               double &center_x_m,
                                               double &center_y_m,
                                               double &half_length_m,
                                               double &half_width_m) const
{
    if (model_ent == gz::sim::kNullEntity || prims.empty()) return false;
    const double yaw = world_T_model.Rot().Yaw();
    if (!std::isfinite(yaw)) return false;
    const gz::math::Pose3d world_T_yaw(world_T_model.Pos().X(), world_T_model.Pos().Y(), 0.0, 0.0, 0.0, yaw);
    const gz::math::Pose3d yaw_T_world = world_T_yaw.Inverse();

    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();

    auto expandPt = [&](const gz::math::Vector3d &p) {
        if (!std::isfinite(p.X()) || !std::isfinite(p.Y())) return;
        min_x = std::min(min_x, p.X());
        max_x = std::max(max_x, p.X());
        min_y = std::min(min_y, p.Y());
        max_y = std::max(max_y, p.Y());
    };

    for (const auto &prim : prims)
    {
        const gz::math::Pose3d world_T_link = gz::sim::worldPose(prim.link_ent, ecm);
        const gz::math::Pose3d yaw_T_col    = yaw_T_world * (world_T_link * prim.link_T_col);
        if (prim.kind == BodyPrimitive::Kind::Box)
        {
            const gz::math::Matrix3d R(yaw_T_col.Rot());
            const double ex = std::abs(R(0, 0)) * prim.dim0 + std::abs(R(0, 1)) * prim.dim1 + std::abs(R(0, 2)) * prim.dim2;
            const double ey = std::abs(R(1, 0)) * prim.dim0 + std::abs(R(1, 1)) * prim.dim1 + std::abs(R(1, 2)) * prim.dim2;
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() - ex, yaw_T_col.Pos().Y() - ey, 0.0));
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() + ex, yaw_T_col.Pos().Y() + ey, 0.0));
        }
        else if (prim.kind == BodyPrimitive::Kind::Cylinder)
        {
            // Cylinder local Z axis in robot yaw frame: exact XY projection half-extents.
            const gz::math::Vector3d axis_z = yaw_T_col.Rot().RotateVector(gz::math::Vector3d::UnitZ);
            const double             ex =
                std::abs(axis_z.X()) * prim.dim1 + prim.dim0 * std::sqrt(std::max(0.0, 1.0 - axis_z.X() * axis_z.X()));
            const double             ey =
                std::abs(axis_z.Y()) * prim.dim1 + prim.dim0 * std::sqrt(std::max(0.0, 1.0 - axis_z.Y() * axis_z.Y()));
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() - ex, yaw_T_col.Pos().Y() - ey, 0.0));
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() + ex, yaw_T_col.Pos().Y() + ey, 0.0));
        }
        else if (prim.kind == BodyPrimitive::Kind::Sphere)
        {
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() - prim.dim0, yaw_T_col.Pos().Y() - prim.dim0, 0.0));
            expandPt(gz::math::Vector3d(yaw_T_col.Pos().X() + prim.dim0, yaw_T_col.Pos().Y() + prim.dim0, 0.0));
        }
    }

    if (!std::isfinite(min_x) || !std::isfinite(max_x) || !std::isfinite(min_y) || !std::isfinite(max_y))
        return false;
    const double hl = 0.5 * (max_x - min_x);
    const double hw = 0.5 * (max_y - min_y);
    if (hl <= 1e-4 || hw <= 1e-4) return false;
    center_x_m    = 0.5 * (min_x + max_x);
    center_y_m    = 0.5 * (min_y + max_y);
    half_length_m = hl;
    half_width_m  = hw;
    return true;
}

void WalkingPersonPlugin::refreshPersonBodyExtents(const gz::sim::EntityComponentManager &ecm)
{
    if (!person_colliders_scanned_)
    {
        scanModelColliders(model_.Entity(), ecm, person_colliders_);
        person_colliders_scanned_ = !person_colliders_.empty();
    }
    if (!cfg_.stop_on_robot_ahead || person_extents_scanned_ || person_colliders_.empty()) return;
    person_extents_scanned_ = true;
    const gz::math::Pose3d world_T_person = gz::sim::worldPose(model_.Entity(), ecm);
    double cx = 0.0, cy = 0.0, hl = 0.0, hw = 0.0;
    if (computeTrueBodyObb2D(model_.Entity(), world_T_person, person_colliders_, ecm, cx, cy, hl, hw))
    {
        const double front_ext = std::max(hl + cx, hl);
        const double half_w    = std::max(hw + std::abs(cy), hw);
        yield_controller_.setPersonBodyExtents(front_ext, half_w);
    }
}

WalkingPersonPlugin::BodyPartClearances WalkingPersonPlugin::computeBodyPartClearances(
    const gz::sim::EntityComponentManager &ecm)
{
    BodyPartClearances out{};
    if (!publish_body_clearance_ || tracked_robot_entities_.empty()) return out;
    if (!person_colliders_scanned_)
    {
        scanModelColliders(model_.Entity(), ecm, person_colliders_);
        person_colliders_scanned_ = !person_colliders_.empty();
    }
    if (person_colliders_.empty()) return out;

    double min_trunk = std::numeric_limits<double>::infinity();
    double min_legs  = std::numeric_limits<double>::infinity();
    double min_arms  = std::numeric_limits<double>::infinity();

    const gz::math::Pose3d world_T_person = gz::sim::worldPose(model_.Entity(), ecm);
    const double           max_range_sq   =
        (body_clearance_max_range_m_ > 0.0) ? (body_clearance_max_range_m_ * body_clearance_max_range_m_) : 0.0;

    for (auto &tracked : tracked_robot_entities_)
    {
        const gz::math::Pose3d world_T_robot = gz::sim::worldPose(tracked.entity, ecm);
        if (max_range_sq > 0.0)
        {
            const double dx = world_T_robot.Pos().X() - world_T_person.Pos().X();
            const double dy = world_T_robot.Pos().Y() - world_T_person.Pos().Y();
            if (dx * dx + dy * dy > max_range_sq) continue;
        }
        RobotObstacle2D        obs{};
        obs.world_t_robot_x_m   = world_T_robot.Pos().X();
        obs.world_t_robot_y_m   = world_T_robot.Pos().Y();
        obs.world_yaw_robot_rad = world_T_robot.Rot().Yaw();
        obs.half_length_m       = cfg_.yield_robot_half_length_m;
        obs.half_width_m        = cfg_.yield_robot_half_width_m;
        double cx = 0.0, cy = 0.0, hl = 0.0, hw = 0.0;
        if (resolveTrackedRobotObb2D(tracked, world_T_robot, ecm, cx, cy, hl, hw))
        {
            obs.body_center_x_m = cx;
            obs.body_center_y_m = cy;
            obs.half_length_m   = hl;
            obs.half_width_m    = hw;
        }
        if (!isRobotObstacleValid(obs)) continue;

        for (const auto &prim : person_colliders_)
        {
            const gz::math::Pose3d world_T_link = gz::sim::worldPose(prim.link_ent, ecm);
            const gz::math::Pose3d world_T_col  = world_T_link * prim.link_T_col;
            double                 d_m          = std::numeric_limits<double>::infinity();
            if (prim.kind == BodyPrimitive::Kind::Cylinder)
            {
                const gz::math::Vector3d axis_z = world_T_col.Rot().RotateVector(gz::math::Vector3d::UnitZ);
                const gz::math::Vector3d p0     = world_T_col.Pos() - axis_z * prim.dim1;
                const gz::math::Vector3d p1     = world_T_col.Pos() + axis_z * prim.dim1;
                d_m = segmentToRobotObbSignedDist2D(p0.X(), p0.Y(), p1.X(), p1.Y(), prim.dim0, obs);
            }
            else if (prim.kind == BodyPrimitive::Kind::Sphere)
            {
                d_m = signedDistanceToRobotObb2D(world_T_col.Pos().X(), world_T_col.Pos().Y(), obs) - prim.dim0;
            }
            else if (prim.kind == BodyPrimitive::Kind::Box)
            {
                const double r_eq = std::hypot(prim.dim0, prim.dim1);
                d_m = signedDistanceToRobotObb2D(world_T_col.Pos().X(), world_T_col.Pos().Y(), obs) - r_eq;
            }
            if (!std::isfinite(d_m)) continue;
            if (prim.part == BodyPrimitive::Part::Legs)
                min_legs = std::min(min_legs, d_m);
            else if (prim.part == BodyPrimitive::Part::Arms)
                min_arms = std::min(min_arms, d_m);
            else
                min_trunk = std::min(min_trunk, d_m);
        }
    }

    return aggregateWalkingBodyClearances(min_trunk, min_legs, min_arms);
}

void WalkingPersonPlugin::tryTrackRobotModel(gz::sim::Entity model_ent,
                                             const std::string &model_name,
                                             const gz::sim::EntityComponentManager &ecm)
{
    if (model_ent == model_.Entity() || model_ent == gz::sim::kNullEntity) return;
    if (const auto *st = ecm.Component<gz::sim::components::Static>(model_ent); st && st->Data()) return;
    bool matches_yield = matchesYieldRobotModelName(model_name, cfg_.yield_robot_models);
    if (!matches_yield && (cfg_.stop_on_robot_ahead || (publish_truth_ && publish_body_clearance_)) &&
        !explicit_yield_models_)
    {
        // General robot detection: any non-static model with drive wheel joints works without name registration.
        const gz::sim::Model cand(model_ent);
        if (cand.JointByName(ecm, "left_wheel_joint") != gz::sim::kNullEntity ||
            cand.JointByName(ecm, "wheel_left_joint") != gz::sim::kNullEntity)
        {
            matches_yield = true;
        }
    }
    const bool matches_trig =
        !cfg_.trigger_robot_models.empty() && matchesYieldRobotModelName(model_name, cfg_.trigger_robot_models);
    if (!matches_yield && !matches_trig) return;
    const bool already = std::any_of(tracked_robot_entities_.begin(), tracked_robot_entities_.end(),
                                     [model_ent](const TrackedRobot &r) { return r.entity == model_ent; });
    if (!already)
    {
        TrackedRobot tr{};
        tr.entity = model_ent;
        tr.name   = model_name;
        if (cfg_.stop_on_robot_ahead || (publish_truth_ && publish_body_clearance_))
        {
            scanModelColliders(model_ent, ecm, tr.colliders);
            tr.colliders_scanned = !tr.colliders.empty();
            if (tr.colliders_scanned) prepareTrackedRobotObbCache(tr, ecm);
        }
        tracked_robot_entities_.push_back(std::move(tr));
    }
}

void WalkingPersonPlugin::syncTrackedRobots(const gz::sim::EntityComponentManager &ecm)
{
    if (!initial_robot_scan_done_)
    {
        initial_robot_scan_done_ = true;
        ecm.Each<gz::sim::components::Model, gz::sim::components::Name>(
            [this, &ecm](const gz::sim::Entity &ent, const gz::sim::components::Model *,
                         const gz::sim::components::Name *name_comp) {
                if (name_comp) tryTrackRobotModel(ent, name_comp->Data(), ecm);
                return true;
            });
    }
    else
    {
        ecm.EachNew<gz::sim::components::Model, gz::sim::components::Name>(
            [this, &ecm](const gz::sim::Entity &ent, const gz::sim::components::Model *,
                         const gz::sim::components::Name *name_comp) {
                if (name_comp) tryTrackRobotModel(ent, name_comp->Data(), ecm);
                return true;
            });
    }

    ecm.EachRemoved<gz::sim::components::Model>(
        [this](const gz::sim::Entity &ent, const gz::sim::components::Model *) {
            tracked_robot_entities_.erase(
                std::remove_if(tracked_robot_entities_.begin(), tracked_robot_entities_.end(),
                               [ent](const TrackedRobot &r) { return r.entity == ent; }),
                tracked_robot_entities_.end());
            prev_robot_poses_.erase(ent);
            return true;
        });
}

void WalkingPersonPlugin::collectRobotObstacles(const gz::sim::EntityComponentManager &ecm)
{
    constexpr double kTwoPi = 6.28318530717958647692;
    refreshPersonBodyExtents(ecm);
    robot_scratch_.clear();
    for (auto &tracked : tracked_robot_entities_)
    {
        const gz::sim::Entity  robot_ent     = tracked.entity;
        const gz::math::Pose3d world_T_robot = gz::sim::worldPose(robot_ent, ecm);
        RobotObstacle2D        obs{};
        obs.world_t_robot_x_m   = world_T_robot.Pos().X();
        obs.world_t_robot_y_m   = world_T_robot.Pos().Y();
        obs.world_yaw_robot_rad = world_T_robot.Rot().Yaw();
        obs.half_length_m       = cfg_.yield_robot_half_length_m;
        obs.half_width_m        = cfg_.yield_robot_half_width_m;
        obs.model_name          = tracked.name;
        if (cfg_.stop_on_robot_ahead)
        {
            double cx = 0.0, cy = 0.0, hl = 0.0, hw = 0.0;
            if (resolveTrackedRobotObb2D(tracked, world_T_robot, ecm, cx, cy, hl, hw))
            {
                obs.body_center_x_m = cx;
                obs.body_center_y_m = cy;
                obs.half_length_m   = hl;
                obs.half_width_m    = hw;
            }
        }
        if (!isRobotObstacleValid(obs)) continue;

        const auto prev_it = prev_robot_poses_.find(robot_ent);
        if (prev_it != prev_robot_poses_.end())
        {
            const double dt_s = sim_time_s_ - prev_it->second.sim_time_s;
            if (dt_s > 1e-4)
            {
                obs.world_vx_mps         = (obs.world_t_robot_x_m - prev_it->second.world_t_robot_x_m) / dt_s;
                obs.world_vy_mps         = (obs.world_t_robot_y_m - prev_it->second.world_t_robot_y_m) / dt_s;
                obs.world_yaw_rate_rad_s =
                    std::remainder(obs.world_yaw_robot_rad - prev_it->second.world_yaw_robot_rad, kTwoPi) / dt_s;
            }
        }
        prev_robot_poses_[robot_ent] =
            PrevRobotPose{obs.world_t_robot_x_m, obs.world_t_robot_y_m, obs.world_yaw_robot_rad, sim_time_s_};
        robot_scratch_.push_back(obs);
    }
}

}  // namespace gazebo_sim
