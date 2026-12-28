#include "ContactMonitorPlugin.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ostream>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <gz/sim/components/World.hh>

namespace gazebo_sim
{

void ContactMonitorPlugin::Configure(const gz::sim::Entity &entity,
                                     const std::shared_ptr<const sdf::Element> &sdf,
                                     gz::sim::EntityComponentManager &ecm,
                                     gz::sim::EventManager &)
{
    if (const auto *name_comp = ecm.Component<gz::sim::components::Name>(entity); name_comp && !name_comp->Data().empty())
    {
        world_name_ = name_comp->Data();
    }
    world_contacts_topic_ = "/world/" + world_name_ + "/physics/contacts";

    if (sdf)
    {
        if (sdf->HasElement("topic"))
        {
            const std::string t = sdf->Get<std::string>("topic");
            if (!t.empty()) json_contacts_topic_ = t;
        }
        if (sdf->HasElement("wheel_caster_json_topic"))
        {
            const std::string t = sdf->Get<std::string>("wheel_caster_json_topic");
            if (!t.empty()) wheel_caster_json_topic_ = t;
        }
        if (sdf->HasElement("world_contacts_topic"))
        {
            const std::string t = sdf->Get<std::string>("world_contacts_topic");
            if (!t.empty()) world_contacts_topic_ = t;
        }
        if (sdf->HasElement("publish_rate_hz"))
        {
            publish_rate_hz_ = sdf->Get<double>("publish_rate_hz");
        }
        if (sdf->HasElement("heartbeat_rate_hz"))
        {
            heartbeat_rate_hz_ = sdf->Get<double>("heartbeat_rate_hz");
        }
        if (sdf->HasElement("max_json_contacts"))
        {
            max_json_contacts_ = std::clamp<std::size_t>(
                static_cast<std::size_t>(sdf->Get<unsigned int>("max_json_contacts")), 1u, 128u);
        }
    }

    if (std::isfinite(publish_rate_hz_) && publish_rate_hz_ > 0.0)
    {
        publish_period_ns_ = static_cast<int64_t>(std::llround(1e9 / std::clamp(publish_rate_hz_, 1.0, 1000.0)));
    }
    else
    {
        publish_period_ns_ = 0LL;
    }
    if (std::isfinite(heartbeat_rate_hz_) && heartbeat_rate_hz_ > 0.0)
    {
        heartbeat_period_ns_ = static_cast<int64_t>(std::llround(1e9 / std::clamp(heartbeat_rate_hz_, 0.2, 50.0)));
    }
    else
    {
        heartbeat_period_ns_ = 0LL;
    }

    world_contacts_pub_    = node_.Advertise<gz::msgs::Contacts>(world_contacts_topic_);
    json_contacts_pub_     = node_.Advertise<gz::msgs::StringMsg>(json_contacts_topic_);
    wheel_caster_json_pub_ = node_.Advertise<gz::msgs::StringMsg>(wheel_caster_json_topic_);

    gzmsg << "[ContactMonitorPlugin] configured world=" << world_name_
          << " contacts_topic=" << world_contacts_topic_
          << " json_topic=" << json_contacts_topic_
          << " wheel_caster_json_topic=" << wheel_caster_json_topic_
          << " publish_rate_hz=" << publish_rate_hz_ << std::endl;
}

gz::sim::Entity ContactMonitorPlugin::findTopLevelModel(gz::sim::Entity entity,
                                                        const gz::sim::EntityComponentManager &ecm)
{
    gz::sim::Entity cur       = entity;
    gz::sim::Entity top_model = gz::sim::kNullEntity;
    for (int depth = 0; depth < 32 && cur != gz::sim::kNullEntity; ++depth)
    {
        if (ecm.EntityHasComponentType(cur, gz::sim::components::Model::typeId))
        {
            top_model = cur;
        }
        const auto *parent = ecm.Component<gz::sim::components::ParentEntity>(cur);
        if (!parent) break;
        cur = parent->Data();
    }
    return top_model;
}

bool ContactMonitorPlugin::isStaticModel(gz::sim::Entity model_entity,
                                         const gz::sim::EntityComponentManager &ecm)
{
    if (model_entity == gz::sim::kNullEntity) return false;
    const auto *st = ecm.Component<gz::sim::components::Static>(model_entity);
    return st != nullptr && st->Data();
}

double ContactMonitorPlugin::extractContactForceN(const gz::msgs::Contact &c, bool is_body1) noexcept
{
    double    fx  = 0.0;
    double    fy  = 0.0;
    double    fz  = 0.0;
    const int n_w = c.wrench_size();
    for (int k = 0; k < n_w; ++k)
    {
        const auto  &jw       = c.wrench(k);
        const auto  &f1       = jw.body_1_wrench().force();
        const auto  &f2       = jw.body_2_wrench().force();
        const auto  &primary  = is_body1 ? f1 : f2;
        const auto  &fallback = is_body1 ? f2 : f1;
        const double pnorm    = std::hypot(primary.x(), primary.y(), primary.z());
        const auto  &f        = (std::isfinite(pnorm) && pnorm > 0.0) ? primary : fallback;
        if (std::isfinite(f.x()) && std::isfinite(f.y()) && std::isfinite(f.z()))
        {
            fx += f.x();
            fy += f.y();
            fz += f.z();
        }
    }
    const double fn = std::hypot(fx, fy, fz);
    return (std::isfinite(fn) && fn >= 0.0) ? fn : 0.0;
}

void ContactMonitorPlugin::tryTrackCollision(gz::sim::Entity col_entity,
                                             gz::sim::EntityComponentManager &ecm)
{
    if (tracked_collisions_.find(col_entity) != tracked_collisions_.end() ||
        tracked_load_collisions_.find(col_entity) != tracked_load_collisions_.end() ||
        tracked_wheel_caster_collisions_.find(col_entity) != tracked_wheel_caster_collisions_.end())
    {
        return;
    }

    const gz::sim::Entity top_model = findTopLevelModel(col_entity, ecm);
    if (isStaticModel(top_model, ecm)) return;

    const std::string scoped = gz::sim::scopedName(col_entity, ecm, "::", false);
    std::string       top_model_name;
    if (top_model != gz::sim::kNullEntity)
    {
        if (const auto *mname = ecm.Component<gz::sim::components::Name>(top_model); mname)
        {
            top_model_name = mname->Data();
        }
    }
    const std::string lower_scoped = toLowerAscii(scoped);
    const bool        excluded_aux =
        isFloorCollisionName(scoped) || lower_scoped.find("_pocket_") != std::string::npos ||
        lower_scoped.find("_shroud_") != std::string::npos;
    const bool is_load =
        !excluded_aux && (!top_model_name.empty() ? isLoadModelName(top_model_name) : isLoadCollisionName(scoped));
    const bool is_body = !is_load && shouldMonitorCollisionName(scoped);
    const bool is_wc   = !is_load && !is_body && isWheelOrCasterCollisionName(scoped);
    if (!is_load && !is_body && !is_wc) return;

    if (is_load)
    {
        if (!ecm.EntityHasComponentType(col_entity, gz::sim::components::ContactSensorData::typeId))
        {
            ecm.CreateComponent(col_entity, gz::sim::components::ContactSensorData());
        }
        tracked_load_collisions_.emplace(col_entity, TrackedCollision{scoped, top_model});
    }
    else if (is_body)
    {
        if (!ecm.EntityHasComponentType(col_entity, gz::sim::components::ContactSensorData::typeId))
        {
            ecm.CreateComponent(col_entity, gz::sim::components::ContactSensorData());
        }
        tracked_collisions_.emplace(col_entity, TrackedCollision{scoped, top_model});
    }
    else
    {
        tracked_wheel_caster_collisions_.emplace(col_entity, TrackedCollision{scoped, top_model});
        if (wc_sensor_data_attached_ &&
            !ecm.EntityHasComponentType(col_entity, gz::sim::components::ContactSensorData::typeId))
        {
            ecm.CreateComponent(col_entity, gz::sim::components::ContactSensorData());
            wc_owned_sensor_data_.insert(col_entity);
        }
    }
    name_cache_[col_entity]      = scoped;
    top_model_cache_[col_entity] = top_model;
}

void ContactMonitorPlugin::syncWheelCasterSensorData(gz::sim::EntityComponentManager &ecm)
{
    const bool want = wheel_caster_json_pub_.HasConnections();
    if (want == wc_sensor_data_attached_) return;
    wc_sensor_data_attached_ = want;
    if (want)
    {
        for (const auto &[col_entity, _tracked] : tracked_wheel_caster_collisions_)
        {
            if (!ecm.EntityHasComponentType(col_entity, gz::sim::components::ContactSensorData::typeId))
            {
                ecm.CreateComponent(col_entity, gz::sim::components::ContactSensorData());
                wc_owned_sensor_data_.insert(col_entity);
            }
        }
    }
    else
    {
        for (gz::sim::Entity col_entity : wc_owned_sensor_data_)
        {
            if (ecm.EntityHasComponentType(col_entity, gz::sim::components::ContactSensorData::typeId))
            {
                ecm.RemoveComponent<gz::sim::components::ContactSensorData>(col_entity);
            }
        }
        wc_owned_sensor_data_.clear();
        wc_had_contacts_    = false;
        wc_last_pub_sim_ns_ = -1;
        wc_last_hb_sim_ns_  = -1;
        wc_prev_active_pairs_.clear();
        wc_cur_active_pairs_.clear();
        wc_records_scratch_.clear();
    }
}

std::string ContactMonitorPlugin::resolveCollisionName(gz::sim::Entity col_entity,
                                                       const std::string &fallback_name,
                                                       const gz::sim::EntityComponentManager &ecm)
{
    if (col_entity == gz::sim::kNullEntity) return fallback_name;
    const auto it = name_cache_.find(col_entity);
    if (it != name_cache_.end()) return it->second;
    std::string scoped = gz::sim::scopedName(col_entity, ecm, "::", false);
    if (scoped.empty()) scoped = fallback_name;
    if (!scoped.empty()) name_cache_.emplace(col_entity, scoped);
    return scoped;
}

void ContactMonitorPlugin::resetTelemetryState()
{
    contact_seq_        = 0u;
    body_hb_seq_        = 0u;
    body_last_hb_sim_ns_ = -1;
    last_sim_ns_        = 0;
    last_pub_sim_ns_    = -1;
    had_contacts_       = false;
    prev_active_pairs_.clear();
    cur_active_pairs_.clear();
    records_scratch_.clear();
    wc_contact_seq_     = 0u;
    wc_hb_seq_          = 0u;
    wc_last_hb_sim_ns_  = -1;
    wc_last_pub_sim_ns_ = -1;
    wc_had_contacts_    = false;
    wc_prev_active_pairs_.clear();
    wc_cur_active_pairs_.clear();
    wc_records_scratch_.clear();
}

void ContactMonitorPlugin::Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &)
{
    resetTelemetryState();
}

void ContactMonitorPlugin::PreUpdate(const gz::sim::UpdateInfo &,
                                     gz::sim::EntityComponentManager &ecm)
{
    if (!initial_scan_done_)
    {
        initial_scan_done_ = true;
        ecm.Each<gz::sim::components::Collision>(
            [this, &ecm](const gz::sim::Entity &entity, const gz::sim::components::Collision *) {
                tryTrackCollision(entity, ecm);
                return true;
            });
    }
    else
    {
        ecm.EachNew<gz::sim::components::Collision>(
            [this, &ecm](const gz::sim::Entity &entity, const gz::sim::components::Collision *) {
                tryTrackCollision(entity, ecm);
                return true;
            });
    }

    ecm.EachRemoved<gz::sim::components::Collision>(
        [this](const gz::sim::Entity &entity, const gz::sim::components::Collision *) {
            tracked_collisions_.erase(entity);
            tracked_load_collisions_.erase(entity);
            tracked_wheel_caster_collisions_.erase(entity);
            wc_owned_sensor_data_.erase(entity);
            name_cache_.erase(entity);
            top_model_cache_.erase(entity);
            return true;
        });

    syncWheelCasterSensorData(ecm);
}

void ContactMonitorPlugin::PostUpdate(const gz::sim::UpdateInfo &info,
                                      const gz::sim::EntityComponentManager &ecm)
{
    if (info.paused ||
        (tracked_collisions_.empty() && tracked_load_collisions_.empty() && tracked_wheel_caster_collisions_.empty()))
    {
        return;
    }
    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (sim_ns <= 0) return;

    if (sim_ns < last_sim_ns_)
    {
        resetTelemetryState();
    }
    last_sim_ns_ = sim_ns;

    records_scratch_.clear();
    for (const auto &[col_entity, tracked] : tracked_collisions_)
    {
        const auto *data = ecm.Component<gz::sim::components::ContactSensorData>(col_entity);
        if (!data) continue;
        const gz::msgs::Contacts &raw = data->Data();
        const int n_contacts = raw.contact_size();
        if (n_contacts <= 0) continue;

        for (int i = 0; i < n_contacts; ++i)
        {
            const gz::msgs::Contact &c = raw.contact(i);
            const gz::sim::Entity e1 = static_cast<gz::sim::Entity>(c.collision1().id());
            const gz::sim::Entity e2 = static_cast<gz::sim::Entity>(c.collision2().id());
            const gz::sim::Entity other_entity = (e1 == col_entity) ? e2 : e1;
            const std::string &other_fallback =
                (e1 == col_entity) ? c.collision2().name() : c.collision1().name();

            // Skip internal same-model contacts (e.g. adjacent links or deck stops).
            gz::sim::Entity other_model = gz::sim::kNullEntity;
            if (other_entity != gz::sim::kNullEntity)
            {
                const auto mit = top_model_cache_.find(other_entity);
                if (mit != top_model_cache_.end())
                {
                    other_model = mit->second;
                }
                else
                {
                    other_model = findTopLevelModel(other_entity, ecm);
                    top_model_cache_.emplace(other_entity, other_model);
                }
            }
            if (tracked.top_model_entity != gz::sim::kNullEntity &&
                other_model == tracked.top_model_entity)
            {
                continue;
            }

            const int n_pos   = c.position_size();
            const int n_norm  = c.normal_size();
            const int n_depth = c.depth_size();
            const int n_pts   = std::max({n_pos, n_norm, n_depth});
            int best_idx = 0;
            double best_depth = -1.0;
            for (int k = 0; k < n_pts; ++k)
            {
                const double d = (k < n_depth && std::isfinite(c.depth(k))) ? c.depth(k) : 0.0;
                if (k == 0 || d > best_depth)
                {
                    best_depth = d;
                    best_idx   = k;
                }
            }

            ContactEventRecord rec{};
            rec.self_entity_id  = static_cast<uint64_t>(col_entity);
            rec.other_entity_id = static_cast<uint64_t>(other_entity);
            rec.self_name       = tracked.scoped_name;
            rec.other_name      = resolveCollisionName(other_entity, other_fallback, ecm);
            if (best_idx < n_pos)
            {
                rec.world_pt_x_m = c.position(best_idx).x();
                rec.world_pt_y_m = c.position(best_idx).y();
                rec.world_pt_z_m = c.position(best_idx).z();
            }
            if (best_idx < n_norm)
            {
                rec.world_normal_x = c.normal(best_idx).x();
                rec.world_normal_y = c.normal(best_idx).y();
                rec.world_normal_z = c.normal(best_idx).z();
            }
            rec.depth_m = (best_idx < n_depth) ? c.depth(best_idx) : 0.0;
            rec.force_n = extractContactForceN(c, e1 == col_entity);
            records_scratch_.push_back(std::move(rec));
        }
    }

    for (const auto &[col_entity, tracked] : tracked_load_collisions_)
    {
        const auto *data = ecm.Component<gz::sim::components::ContactSensorData>(col_entity);
        if (!data) continue;
        const gz::msgs::Contacts &raw        = data->Data();
        const int                 n_contacts = raw.contact_size();
        if (n_contacts <= 0) continue;

        for (int i = 0; i < n_contacts; ++i)
        {
            const gz::msgs::Contact &c            = raw.contact(i);
            const gz::sim::Entity    e1           = static_cast<gz::sim::Entity>(c.collision1().id());
            const gz::sim::Entity    e2           = static_cast<gz::sim::Entity>(c.collision2().id());
            const gz::sim::Entity    other_entity = (e1 == col_entity) ? e2 : e1;
            const std::string       &other_fallback =
                (e1 == col_entity) ? c.collision2().name() : c.collision1().name();

            gz::sim::Entity other_model = gz::sim::kNullEntity;
            if (other_entity != gz::sim::kNullEntity)
            {
                const auto mit = top_model_cache_.find(other_entity);
                if (mit != top_model_cache_.end())
                {
                    other_model = mit->second;
                }
                else
                {
                    other_model = findTopLevelModel(other_entity, ecm);
                    top_model_cache_.emplace(other_entity, other_model);
                }
            }
            if (tracked.top_model_entity != gz::sim::kNullEntity && other_model == tracked.top_model_entity)
            {
                continue;
            }

            const std::string other_name = resolveCollisionName(other_entity, other_fallback, ecm);
            if (isFloorCollisionName(other_name) || isLiftDeckCollisionName(other_name)) continue;

            const int n_pos   = c.position_size();
            const int n_norm  = c.normal_size();
            const int n_depth = c.depth_size();
            const int n_pts   = std::max({n_pos, n_norm, n_depth});
            int       best_idx   = 0;
            double    best_depth = -1.0;
            for (int k = 0; k < n_pts; ++k)
            {
                const double d = (k < n_depth && std::isfinite(c.depth(k))) ? c.depth(k) : 0.0;
                if (k == 0 || d > best_depth)
                {
                    best_depth = d;
                    best_idx   = k;
                }
            }

            ContactEventRecord rec{};
            rec.self_entity_id  = static_cast<uint64_t>(col_entity);
            rec.other_entity_id = static_cast<uint64_t>(other_entity);
            rec.self_name       = formatLoadContactName(tracked.scoped_name);
            rec.other_name      = other_name;
            if (best_idx < n_pos)
            {
                rec.world_pt_x_m = c.position(best_idx).x();
                rec.world_pt_y_m = c.position(best_idx).y();
                rec.world_pt_z_m = c.position(best_idx).z();
            }
            if (best_idx < n_norm)
            {
                rec.world_normal_x = c.normal(best_idx).x();
                rec.world_normal_y = c.normal(best_idx).y();
                rec.world_normal_z = c.normal(best_idx).z();
            }
            rec.depth_m = (best_idx < n_depth) ? c.depth(best_idx) : 0.0;
            rec.force_n = extractContactForceN(c, e1 == col_entity);
            records_scratch_.push_back(std::move(rec));
        }
    }

    deduplicateContacts(records_scratch_);

    cur_active_pairs_.clear();
    cur_active_pairs_.reserve(records_scratch_.size());
    for (const ContactEventRecord &rec : records_scratch_)
    {
        cur_active_pairs_.push_back(makeContactPairKey(rec.self_entity_id, rec.other_entity_id));
    }

    const bool has_contacts = !records_scratch_.empty();
    const bool set_changed  = (cur_active_pairs_ != prev_active_pairs_);
    const bool cleared_now  = had_contacts_ && !has_contacts;
    const bool rate_due =
        has_contacts && (publish_period_ns_ <= 0LL || last_pub_sim_ns_ < 0 ||
                         (sim_ns - last_pub_sim_ns_) >= publish_period_ns_);
    const bool contact_event = set_changed || cleared_now || rate_due;
    const bool hb_due =
        (heartbeat_period_ns_ > 0LL) && json_contacts_pub_.HasConnections() &&
        (body_last_hb_sim_ns_ < 0 || (sim_ns - body_last_hb_sim_ns_) >= heartbeat_period_ns_);

    if (contact_event || hb_due)
    {
        if (contact_event)
        {
            ++contact_seq_;
            last_pub_sim_ns_ = sim_ns;
            had_contacts_    = has_contacts;
            prev_active_pairs_.swap(cur_active_pairs_);
        }
        if (hb_due)
        {
            ++body_hb_seq_;
            body_last_hb_sim_ns_ = sim_ns;
        }

        if (contact_event && world_contacts_pub_.HasConnections())
        {
            gz::msgs::Contacts out_pb;
            out_pb.mutable_header()->mutable_stamp()->set_sec(sim_ns / 1000000000LL);
            out_pb.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(sim_ns % 1000000000LL));
            for (const ContactEventRecord &rec : records_scratch_)
            {
                auto *mc = out_pb.add_contact();
                mc->mutable_header()->mutable_stamp()->set_sec(sim_ns / 1000000000LL);
                mc->mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(sim_ns % 1000000000LL));
                mc->mutable_collision1()->set_id(rec.self_entity_id);
                mc->mutable_collision1()->set_name(rec.self_name);
                mc->mutable_collision2()->set_id(rec.other_entity_id);
                mc->mutable_collision2()->set_name(rec.other_name);
                auto *p = mc->add_position();
                p->set_x(rec.world_pt_x_m);
                p->set_y(rec.world_pt_y_m);
                p->set_z(rec.world_pt_z_m);
                auto *n = mc->add_normal();
                n->set_x(rec.world_normal_x);
                n->set_y(rec.world_normal_y);
                n->set_z(rec.world_normal_z);
                mc->add_depth(rec.depth_m);
                if (rec.force_n > 0.0)
                {
                    auto       *jw = mc->add_wrench();
                    auto       *f  = jw->mutable_body_1_wrench()->mutable_force();
                    const double nlen =
                        std::hypot(rec.world_normal_x, rec.world_normal_y, rec.world_normal_z);
                    if (std::isfinite(nlen) && nlen > 1e-6)
                    {
                        f->set_x(rec.world_normal_x * rec.force_n / nlen);
                        f->set_y(rec.world_normal_y * rec.force_n / nlen);
                        f->set_z(rec.world_normal_z * rec.force_n / nlen);
                    }
                    else
                    {
                        f->set_z(rec.force_n);
                    }
                }
            }
            world_contacts_pub_.Publish(out_pb);
        }

        if (json_contacts_pub_.HasConnections())
        {
            formatContactsJsonInto(
                sim_ns, contact_seq_, records_scratch_, *contacts_json_msg_.mutable_data(),
                max_json_contacts_, body_hb_seq_);
            json_contacts_pub_.Publish(contacts_json_msg_);
        }
    }

    if (!wc_sensor_data_attached_ || !wheel_caster_json_pub_.HasConnections() ||
        tracked_wheel_caster_collisions_.empty())
    {
        return;
    }

    wc_records_scratch_.clear();
    for (const auto &[col_entity, tracked] : tracked_wheel_caster_collisions_)
    {
        const auto *data = ecm.Component<gz::sim::components::ContactSensorData>(col_entity);
        if (!data) continue;
        const gz::msgs::Contacts &raw        = data->Data();
        const int                 n_contacts = raw.contact_size();
        if (n_contacts <= 0) continue;

        for (int i = 0; i < n_contacts; ++i)
        {
            const gz::msgs::Contact &c            = raw.contact(i);
            const gz::sim::Entity    e1           = static_cast<gz::sim::Entity>(c.collision1().id());
            const gz::sim::Entity    e2           = static_cast<gz::sim::Entity>(c.collision2().id());
            const gz::sim::Entity    other_entity = (e1 == col_entity) ? e2 : e1;
            const std::string       &other_fallback =
                (e1 == col_entity) ? c.collision2().name() : c.collision1().name();

            gz::sim::Entity other_model = gz::sim::kNullEntity;
            if (other_entity != gz::sim::kNullEntity)
            {
                const auto mit = top_model_cache_.find(other_entity);
                if (mit != top_model_cache_.end())
                {
                    other_model = mit->second;
                }
                else
                {
                    other_model = findTopLevelModel(other_entity, ecm);
                    top_model_cache_.emplace(other_entity, other_model);
                }
            }
            if (tracked.top_model_entity != gz::sim::kNullEntity && other_model == tracked.top_model_entity)
            {
                continue;
            }

            const std::string other_name = resolveCollisionName(other_entity, other_fallback, ecm);
            if (isFloorCollisionName(other_name)) continue;

            const int n_pos   = c.position_size();
            const int n_norm  = c.normal_size();
            const int n_depth = c.depth_size();
            const int n_pts   = std::max({n_pos, n_norm, n_depth});
            int       best_idx   = 0;
            double    best_depth = -1.0;
            for (int k = 0; k < n_pts; ++k)
            {
                const double d = (k < n_depth && std::isfinite(c.depth(k))) ? c.depth(k) : 0.0;
                if (k == 0 || d > best_depth)
                {
                    best_depth = d;
                    best_idx   = k;
                }
            }

            ContactEventRecord rec{};
            rec.self_entity_id  = static_cast<uint64_t>(col_entity);
            rec.other_entity_id = static_cast<uint64_t>(other_entity);
            rec.self_name       = tracked.scoped_name;
            rec.other_name      = other_name;
            if (best_idx < n_pos)
            {
                rec.world_pt_x_m = c.position(best_idx).x();
                rec.world_pt_y_m = c.position(best_idx).y();
                rec.world_pt_z_m = c.position(best_idx).z();
            }
            if (best_idx < n_norm)
            {
                rec.world_normal_x = c.normal(best_idx).x();
                rec.world_normal_y = c.normal(best_idx).y();
                rec.world_normal_z = c.normal(best_idx).z();
            }
            rec.depth_m = (best_idx < n_depth) ? c.depth(best_idx) : 0.0;
            rec.force_n = extractContactForceN(c, e1 == col_entity);
            wc_records_scratch_.push_back(std::move(rec));
        }
    }

    deduplicateContacts(wc_records_scratch_);

    wc_cur_active_pairs_.clear();
    wc_cur_active_pairs_.reserve(wc_records_scratch_.size());
    for (const ContactEventRecord &rec : wc_records_scratch_)
    {
        wc_cur_active_pairs_.push_back(makeContactPairKey(rec.self_entity_id, rec.other_entity_id));
    }

    const bool wc_has_contacts = !wc_records_scratch_.empty();
    const bool wc_set_changed  = (wc_cur_active_pairs_ != wc_prev_active_pairs_);
    const bool wc_cleared_now  = wc_had_contacts_ && !wc_has_contacts;
    const bool wc_rate_due =
        wc_has_contacts && (publish_period_ns_ <= 0LL || wc_last_pub_sim_ns_ < 0 ||
                            (sim_ns - wc_last_pub_sim_ns_) >= publish_period_ns_);
    const bool wc_event  = wc_set_changed || wc_cleared_now || wc_rate_due;
    const bool wc_hb_due =
        (heartbeat_period_ns_ > 0LL) &&
        (wc_last_hb_sim_ns_ < 0 || (sim_ns - wc_last_hb_sim_ns_) >= heartbeat_period_ns_);
    if (!wc_event && !wc_hb_due) return;

    if (wc_event)
    {
        ++wc_contact_seq_;
        wc_last_pub_sim_ns_ = sim_ns;
        wc_had_contacts_    = wc_has_contacts;
        wc_prev_active_pairs_.swap(wc_cur_active_pairs_);
    }
    if (wc_hb_due)
    {
        ++wc_hb_seq_;
        wc_last_hb_sim_ns_ = sim_ns;
    }

    if (wheel_caster_json_pub_.HasConnections())
    {
        formatWheelCasterContactsJsonInto(
            sim_ns, wc_contact_seq_, wc_records_scratch_, *wc_json_msg_.mutable_data(),
            max_json_contacts_, wc_hb_seq_);
        wheel_caster_json_pub_.Publish(wc_json_msg_);
    }
}

}  // namespace gazebo_sim

GZ_ADD_PLUGIN(gazebo_sim::ContactMonitorPlugin,
              gz::sim::System,
              gazebo_sim::ContactMonitorPlugin::ISystemConfigure,
              gazebo_sim::ContactMonitorPlugin::ISystemPreUpdate,
              gazebo_sim::ContactMonitorPlugin::ISystemPostUpdate,
              gazebo_sim::ContactMonitorPlugin::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gazebo_sim::ContactMonitorPlugin, "gazebo_sim::ContactMonitorPlugin")
