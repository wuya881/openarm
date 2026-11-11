/*
 * Adapted from MoveIt 2.5.10 moveit_servo servo_node.cpp / servo_node_main.cpp.
 * BSD 3-Clause License
 * Copyright (c) 2019, Los Alamos National Security, LLC
 * Copyright (c) 2021, PickNik Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * * Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 * * Redistributions in binary form must reproduce the above copyright notice,
 *   this list of conditions and the following disclaimer in the documentation
 *   and/or other materials provided with the distribution.
 * * Neither the name of the copyright holder nor the names of its contributors
 *   may be used to endorse or promote products derived from this software
 *   without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit_servo/servo.h>
#include <moveit_servo/servo_parameters.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

class PrivateServoNode
{
public:
  explicit PrivateServoNode(const rclcpp::Node::SharedPtr& node) : node_(node)
  {
    std::string description = "robot_description";
    node_->get_parameter_or("robot_description_name", description, description);
    const auto parameters = moveit_servo::ServoParameters::makeServoParameters(node_);
    if (!parameters)
      throw std::runtime_error("Failed to load Servo parameters");
    if (!parameters->check_collisions || parameters->is_primary_planning_scene_monitor)
      throw std::runtime_error("Private Servo requires collision checks and the existing primary scene monitor");
    const std::string output = std::string(node_->get_fully_qualified_name()) + "/trajectory";
    if (parameters->command_out_topic != output)
      throw std::runtime_error("Private Servo output must use its coordinator relay topic");

    monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(
        node_, description, "planning_scene_monitor");
    monitor_->startStateMonitor(parameters->joint_topic);
    monitor_->startSceneMonitor(parameters->monitored_planning_scene_topic);
    monitor_->startWorldGeometryMonitor();
    monitor_->getStateMonitor()->enableCopyDynamics(true);
    if (!monitor_->requestPlanningSceneState())
      throw std::runtime_error("Initial planning scene request failed; private Servo remains unavailable");

    // Consume the primary scene without starting its unused serialization thread.
    // The installed Servo library still performs its own locked collision checks.
    servo_ = std::make_unique<moveit_servo::Servo>(node_, parameters, monitor_);
    services_.push_back(node_->create_service<Trigger>("~/start_servo",
        [this](const std::shared_ptr<Trigger::Request>&,
               const std::shared_ptr<Trigger::Response>& response) {
          servo_->start();
          response->success = true;
        }));
    addPauseService("~/stop_servo", true);
    addPauseService("~/pause_servo", true);
    addPauseService("~/unpause_servo", false);
    RCLCPP_INFO(node_->get_logger(), "Private Servo ready; maintained-scene publication disabled; awaiting start service");
  }

private:
  using Trigger = std_srvs::srv::Trigger;
  void addPauseService(const std::string& name, bool paused)
  {
    services_.push_back(node_->create_service<Trigger>(name,
        [this, paused](const std::shared_ptr<Trigger::Request>&,
                       const std::shared_ptr<Trigger::Response>& response) {
          servo_->setPaused(paused);
          response->success = true;
        }));
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<planning_scene_monitor::PlanningSceneMonitor> monitor_;
  std::unique_ptr<moveit_servo::Servo> servo_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("servo_node", rclcpp::NodeOptions());
  int result = 0;
  try
  {
    PrivateServoNode runtime(node);
    rclcpp::spin(node);
  }
  catch (const std::exception& error)
  {
    RCLCPP_FATAL(node->get_logger(), "%s", error.what());
    result = 1;
  }
  if (rclcpp::ok())
    rclcpp::shutdown();
  return result;
}
