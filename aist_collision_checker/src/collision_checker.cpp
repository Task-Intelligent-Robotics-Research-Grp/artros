// Software License Agreement (BSD License)
//
// Copyright (c) 2021, National Institute of Advanced Industrial Science and Technology (AIST)
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above
//    copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials provided
//    with the distribution.
//  * Neither the name of National Institute of Advanced Industrial
//    Science and Technology (AIST) nor the names of its contributors
//    may be used to endorse or promote products derived from this software
//    without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Author: Toshio Ueshiba (t.ueshiba@aist.go.jp)
//
/*!
 *  \file	collision_checker.cpp
 *  \brief	target frame input modifier for avoiding collision
 */
#include <aist_collision_checker/aist_collision_checker_parameters.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <moveit/planning_scene/planning_scene.hpp>

namespace aist_collision_checker
{
/************************************************************************
*  static functions							*
************************************************************************/
inline rclcpp::SubscriptionOptions
create_subscription_options(rclcpp::CallbackGroup::SharedPtr cbg)
{
    rclcpp::SubscriptionOptions options;
    options.callback_group = cbg;
    return options;
}

/************************************************************************
*  class CollisionChecker						*
************************************************************************/
class ParamListener;

class CollisionChecker : public rclcpp::Node
{
  private:
    template <class MSG>
    using msg_cp        = typename MSG::ConstSharedPtr;
    template <class MSG>
    using msg_p         = typename MSG::UniquePtr;
    template <class MSG>
    using pub_p         = typename rclcpp::Publisher<MSG>::SharedPtr;
    template <class MSG>
    using sub_p         = typename rclcpp::Subscription<MSG>::SharedPtr;
    template <class MSG>
    using rt_pub_t      = realtime_tools::RealtimePublisher<MSG>;
    template <class MSG>
    using rt_pub_p      = std::shared_ptr<rt_pub_t<MSG> >;

    using node_p                   = rclcpp::Node::SharedPtr;
    using pose_t                   = geometry_msgs::msg::PoseStamped;
    using robot_state_t            = moveit::core::RobotState;
    using collision_request_t      = collision_detection::CollisionRequest;
    using collision_result_t       = collision_detection::CollisionResult;
    using planning_scene_monitor_t = planning_scene_monitor
                                        ::PlanningSceneMonitor;
    using planning_scene_monitor_p = planning_scene_monitor
                                        ::PlanningSceneMonitorPtr;

  public:
    CollisionChecker(const rclcpp::NodeOptions& options)                ;

  private:
    planning_scene_monitor_p
                create_planning_scene_monitor()                         ;
    void        target_frame_cb(msg_p<pose_t> target_frame)             ;
    void        compute_collision_velocity_scale()                      ;

  private:
    std::shared_ptr<ParamListener>      param_listener_;
    const planning_scene_monitor_p      planning_scene_monitor_;
    std::atomic<double>                 collision_velocity_scale_;

    const rclcpp::SubscriptionOptions   subscription_options_;
    const sub_p<pose_t>                 target_frame_sub_;
    const pub_p<pose_t>                 target_frame_pub_;
    const rt_pub_p<pose_t>              target_frame_rt_pub_;
};

CollisionChecker::CollisionChecker(const rclcpp::NodeOptions& options)
    :rclcpp::Node("collision_checker", options),
     param_listener_(std::make_shared<ParamListener>(this,
                                                     "collision_checker")),
     planning_scene_monitor_(create_planning_scene_monitor()),
     collision_velocity_scale_(1.0),

     subscription_options_(
         create_subscription_options(
             create_callback_group(
                 rclcpp::CallbackGroupType::MutuallyExclusive))),
     target_frame_sub_(create_subscription<pose_t>(
                           "target_frame_in", 1,
                           std::bind(&CollisionChecker::target_frame_cb,
                                     this, std::placeholders::_1),
                           subscription_options_)),
     target_frame_pub_(create_publisher<pose_t>("target_frame", 1)),
     target_frame_rt_pub_(std::make_unique<rt_pub_t<pose_t> >(
                              target_frame_pub_))
{
    RCLCPP_INFO_STREAM(get_logger(), "collision_checker started");
}

CollisionChecker::planning_scene_monitor_p
CollisionChecker::create_planning_scene_monitor()
{
  // Can set robot_description name from parameters
    std::string robot_description_name = "robot_description";
    get_parameter_or("robot_description_name", robot_description_name,
                     robot_description_name);

  // Set up planning_scene_monitor
    auto planning_scene_monitor
        = std::make_shared<planning_scene_monitor_t>(node_p(this),
                                                     robot_description_name,
                                                     "planning_scene_monitor");
    const auto params = param_listener_->get_params();

    planning_scene_monitor->startStateMonitor(params.joint_topic);
    planning_scene_monitor->startSceneMonitor(
        params.monitored_planning_scene_topic);
    planning_scene_monitor->startWorldGeometryMonitor(
        planning_scene_monitor_t::DEFAULT_COLLISION_OBJECT_TOPIC,
        planning_scene_monitor_t::DEFAULT_PLANNING_SCENE_WORLD_TOPIC,
        params.check_octomap_collisions);

    planning_scene_monitor->requestPlanningSceneState();

    planning_scene_monitor->setPlanningScenePublishingFrequency(
        params.planning_scene_publishing_frequency);
    planning_scene_monitor->getStateMonitor()->enableCopyDynamics(true);
    planning_scene_monitor->startPublishingPlanningScene(
        planning_scene_monitor_t::UPDATE_SCENE,
        std::string(get_fully_qualified_name()) + "/publish_planning_scene");

    RCLCPP_INFO_STREAM(get_logger(), "planning_scene_monitor started");

    return planning_scene_monitor;
}

void
CollisionChecker::target_frame_cb(msg_p<pose_t> target_frame)
{
}

void
CollisionChecker::compute_collision_velocity_scale()
{
    using locked_scene_t = planning_scene_monitor::LockedPlanningSceneRO;

    const auto  params = param_listener_->get_params();
    const auto  log_val = -std::log(0.001);

  // Get a read-only copy of the planning scene.
    locked_scene_t locked_scene(planning_scene_monitor_);

  // Fetch latest robot state using planning scene instead of state
  // monitor due to https://github.com/moveit/moveit2/issues/2748
    auto        robot_state = locked_scene->getCurrentState();
  // This must be called before doing collision checking.
    robot_state.updateCollisionBodyTransforms();

  // Check collision with environment.
    collision_request_t scene_collision_request;
    collision_result_t  scene_collision_result;
    scene_collision_request.distance = true;
    scene_collision_request.group_name = params.move_group_name;
    scene_collision_result.clear();
    locked_scene->getCollisionEnv()->checkRobotCollision(
        scene_collision_request, scene_collision_result,
        robot_state, locked_scene->getAllowedCollisionMatrix());

  // Check robot self collision.
    collision_request_t self_collision_request;
    collision_result_t  self_collision_result;
    self_collision_request.distance = true;
    self_collision_request.group_name = params.move_group_name;
    self_collision_result.clear();
    locked_scene->getCollisionEnvUnpadded()->checkSelfCollision(
        self_collision_request, self_collision_result,
        robot_state, locked_scene->getAllowedCollisionMatrix());

  // If collision detected scale velocity to 0, else start
  // decelerating exponentially.
  // velocity_scale = e ^ k * (collision_distance - threshold)
  // k = - ln(0.001) / collision_proximity_threshold
  // velocity_scale should equal one when collision_distance is
  // at collision_proximity_threshold.
  // velocity_scale should equal 0.001 when collision_distance is
  // at zero.
  //
  // NOTE:
  // collision_velocity_scale_ is shared by the primary servo thread.
  // Be sure to not set any intermediate values in this loop
  // or they can be picked up and throw off scaling while processing
  // joint updates.

    if (self_collision_result.collision || scene_collision_result.collision)
    {
        collision_velocity_scale_ = 0.0;
    }
    else
    {
        double self_collision_scale = 1.0, scene_collision_scale = 1.0;

        if (scene_collision_result.distance <
            params.scene_collision_proximity_threshold)
        {
            const auto scene_velocity_scale_coefficient(
                           log_val/params.scene_collision_proximity_threshold);
            scene_collision_scale =
                std::exp(scene_velocity_scale_coefficient *
                         (scene_collision_result.distance -
                          params.scene_collision_proximity_threshold));
        }

        if (self_collision_result.distance <
            params.self_collision_proximity_threshold)
        {
            const auto self_velocity_scale_coefficient(
                           log_val/params.self_collision_proximity_threshold);
            self_collision_scale
                = std::exp(self_velocity_scale_coefficient *
                           (self_collision_result.distance -
                            params.self_collision_proximity_threshold));
        }

      // Use the scaling factor with lower value,
      // i.e maximum scale down.
        collision_velocity_scale_ = std::min(scene_collision_scale,
                                             self_collision_scale);
    }
}
}

#include <rclcpp_components/register_node_macro.hpp>

RCLCPP_COMPONENTS_REGISTER_NODE(aist_collision_checker::CollisionChecker)
