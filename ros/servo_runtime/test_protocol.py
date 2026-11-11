"""Compile the wrapper against boundary fakes; this is not a ROS build test."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


FAKE = r'''
#pragma once
#include <cassert>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>
namespace std_srvs { namespace srv { struct Trigger {
  struct Request {}; struct Response { bool success=false; std::string message; };
}; }}
namespace fixture {
using Trigger=std_srvs::srv::Trigger;
using Callback=std::function<void(std::shared_ptr<Trigger::Request>,std::shared_ptr<Trigger::Response>)>;
inline std::map<std::string,Callback> services;
inline std::vector<std::string> operations;
inline int starts=0; inline std::vector<bool> paused;
inline bool option(const char* name) { return std::getenv(name)!=nullptr; }
}
namespace rclcpp {
class NodeOptions {};
template<class T> struct Service { using SharedPtr=std::shared_ptr<Service>; };
class Node {
 public:
  using SharedPtr=std::shared_ptr<Node>;
  Node(const std::string&,const NodeOptions&) {}
  const char* get_fully_qualified_name() const { return "/openarm_web_servo_left"; }
  const char* get_name() const { return "openarm_web_servo_left"; }
  int get_logger() const { return 0; }
  template<class T> void get_parameter_or(const std::string&,T& value,const T& fallback) { value=fallback; }
  template<class T,class F> typename Service<T>::SharedPtr create_service(const std::string& name,F callback) {
    fixture::services[name]=callback; return std::make_shared<Service<T>>();
  }
};
inline void init(int,char**) {} inline bool ok() { return true; } inline void shutdown() {}
inline void spin(Node::SharedPtr) {
  assert(fixture::starts==0); // Construction must never start Servo.
  assert(fixture::services.size()==4);
  for(const auto* name:{"~/start_servo","~/stop_servo","~/pause_servo","~/unpause_servo"}) {
    auto response=std::make_shared<fixture::Trigger::Response>();
    fixture::services.at(name)(std::make_shared<fixture::Trigger::Request>(),response);
    assert(response->success);
  }
  assert(fixture::starts==1);
  assert((fixture::paused==std::vector<bool>{true,true,false}));
  assert((fixture::operations==std::vector<std::string>{"state","scene","world","dynamics","request","servo"}));
  std::cout << "PRIVATE_SERVO_PROTOCOL_OK\n";
}
}
#define RCLCPP_INFO(...) ((void)0)
#define RCLCPP_FATAL(logger,format,message) (std::cerr << message << '\n')
namespace planning_scene_monitor {
class PlanningSceneMonitor {
 public:
  struct StateMonitor { void enableCopyDynamics(bool copy) { assert(copy); fixture::operations.push_back("dynamics"); } };
  PlanningSceneMonitor(rclcpp::Node::SharedPtr,const std::string&,const std::string&) {}
  void startStateMonitor(const std::string& topic) { assert(topic=="/joint_states"); fixture::operations.push_back("state"); }
  void startSceneMonitor(const std::string& topic) { assert(topic=="/monitored_planning_scene"); fixture::operations.push_back("scene"); }
  void startWorldGeometryMonitor() { fixture::operations.push_back("world"); }
  StateMonitor* getStateMonitor() { return &state_; }
  bool requestPlanningSceneState() { fixture::operations.push_back("request"); return !fixture::option("SCENE_FAIL"); }
 private: StateMonitor state_;
};
}
namespace moveit_servo {
struct ServoParameters {
  using SharedConstPtr=std::shared_ptr<const ServoParameters>;
  bool check_collisions=true, is_primary_planning_scene_monitor=false;
  std::string joint_topic="/joint_states",monitored_planning_scene_topic="/monitored_planning_scene";
  std::string command_out_topic="/openarm_web_servo_left/trajectory";
  static SharedConstPtr makeServoParameters(rclcpp::Node::SharedPtr) {
    if(fixture::option("PARAM_FAIL")) return nullptr;
    auto p=std::make_shared<ServoParameters>();
    if(fixture::option("COLLISIONS_OFF"))p->check_collisions=false;
    if(fixture::option("PRIMARY"))p->is_primary_planning_scene_monitor=true;
    if(fixture::option("PUBLIC_OUTPUT"))p->command_out_topic="/left_joint_trajectory_controller/joint_trajectory";
    return p;
  }
};
class Servo {
 public:
  Servo(rclcpp::Node::SharedPtr,ServoParameters::SharedConstPtr,std::shared_ptr<planning_scene_monitor::PlanningSceneMonitor>) { fixture::operations.push_back("servo"); }
  void start() { ++fixture::starts; }
  void setPaused(bool value) { fixture::paused.push_back(value); }
};
}
'''


class PrivateServoProtocolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('g++') or shutil.which('clang++')
        if not compiler:
            raise unittest.SkipTest('C++ compiler unavailable; ROS build also remains unverified')
        cls.compiler = compiler
        cls.temp = tempfile.TemporaryDirectory(prefix='servo-protocol-')
        directory = Path(cls.temp.name)
        (directory/'fake.hpp').write_text(FAKE, encoding='utf8')
        for name in ('rclcpp/rclcpp.hpp', 'std_srvs/srv/trigger.hpp',
                     'moveit_servo/servo.h', 'moveit_servo/servo_parameters.h',
                     'moveit/planning_scene_monitor/planning_scene_monitor.h'):
            header = directory/name
            header.parent.mkdir(parents=True, exist_ok=True)
            header.write_text('#include "fake.hpp"\n', encoding='utf8')
        cls.binary = directory/('protocol.exe' if os.name == 'nt' else 'protocol')
        source = Path(__file__).with_name('servo_node.cpp')
        if not source.exists():
            cls.temp.cleanup()
            raise AssertionError('Private Servo wrapper has not been implemented')
        result = subprocess.run([compiler, '-std=c++17', '-I'+str(directory), str(source),
                                 '-o', str(cls.binary)], capture_output=True, text=True)
        if result.returncode:
            cls.temp.cleanup()
            raise AssertionError('Boundary-fake compilation failed:\n'+result.stderr)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def run_case(self, option=None):
        environment=dict(os.environ)
        for name in ('PARAM_FAIL','COLLISIONS_OFF','PRIMARY','PUBLIC_OUTPUT','SCENE_FAIL'):
            environment.pop(name, None)
        if option:environment[option]='1'
        return subprocess.run([str(self.binary)],env=environment,capture_output=True,text=True)

    def test_services_preserve_protocol_and_construction_stays_paused(self):
        result=self.run_case()
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertIn('PRIVATE_SERVO_PROTOCOL_OK',result.stdout)

    def test_invalid_configuration_and_missing_initial_scene_never_spin(self):
        for option in ('PARAM_FAIL','COLLISIONS_OFF','PRIMARY','PUBLIC_OUTPUT','SCENE_FAIL'):
            with self.subTest(option=option):
                result=self.run_case(option)
                self.assertEqual(result.returncode,1,result.stdout+result.stderr)
                self.assertNotIn('PRIVATE_SERVO_PROTOCOL_OK',result.stdout)

    def test_cmake_accepts_humble_namespaced_library_exports(self):
        cmake=shutil.which('cmake')
        if not cmake:self.skipTest('CMake unavailable')
        with tempfile.TemporaryDirectory(prefix='servo-cmake-') as temporary:
            root=Path(temporary)
            for package in ('ament_cmake','moveit_servo','moveit_ros_planning','rclcpp','std_srvs'):
                directory=root/'prefix'/'share'/package/'cmake'
                directory.mkdir(parents=True)
                content=''
                if package=='ament_cmake':content='function(ament_target_dependencies target)\nendfunction()\n'
                if package=='moveit_servo':
                    content=('add_library(moveit_servo::moveit_servo_lib INTERFACE IMPORTED)\n'
                             'add_library(moveit_servo::moveit_servo_lib_parameters INTERFACE IMPORTED)\n')
                    (directory/(package+'ConfigVersion.cmake')).write_text(
                        'set(PACKAGE_VERSION 2.5.10)\nset(PACKAGE_VERSION_EXACT TRUE)\n'
                        'set(PACKAGE_VERSION_COMPATIBLE TRUE)\n',encoding='utf8')
                (directory/(package+'Config.cmake')).write_text(content,encoding='utf8')
            command=[cmake,'-S',str(Path(__file__).parent),'-B',str(root/'build'),
                     '-DCMAKE_PREFIX_PATH='+str(root/'prefix'),'-DCMAKE_CXX_COMPILER='+self.compiler]
            if os.name=='nt':command+=['-G','MinGW Makefiles']
            result=subprocess.run(command,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)


if __name__=='__main__':unittest.main()
