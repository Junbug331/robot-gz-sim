#pragma once

// Gazebo System plugin remapping raw equidistant frames through FisheyeCameraRemap
// and publishing RGB8 Image and CameraInfo envelopes.

#include <gazebo_sim_policy/FisheyeCameraRemap.h>

#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace gazebo_sim
{

class FisheyeCameraPlugin final : public gz::sim::System,
                                  public gz::sim::ISystemConfigure
{
public:
    ~FisheyeCameraPlugin() override;

    void Configure(const gz::sim::Entity &entity,
                   const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm,
                   gz::sim::EventManager &event_mgr) override;

private:
    void onRawImage(const gz::msgs::Image &msg);
    void runWorkerLoop();

    gz::transport::Node            node_;
    gz::transport::Node::Publisher img_pub_;
    gz::transport::Node::Publisher info_pub_;
    std::string                    input_topic_;
    std::string                    output_topic_;
    std::string                    info_topic_;
    std::string                    frame_id_;

    std::mutex                     work_mtx_;
    std::condition_variable        work_cv_;
    bool                           shutting_down_ = false;
    bool                           has_pending_   = false;
    gz::msgs::Image                pending_img_;
    std::thread                    worker_;
    FisheyeCameraRemap             remap_;
    gz::msgs::Image                out_img_;
    gz::msgs::CameraInfo           out_info_;
};

}  // namespace gazebo_sim
