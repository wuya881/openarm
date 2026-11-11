// Independently implemented from the documented full-tree potential derivative.
// OpenArmX (CC-BY-NC-SA) is architectural reference only; no source or motor signs copied.
#include "model.hpp"
#include "safety.hpp"
#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <yaml-cpp/yaml.h>
#include <atomic>
#include <chrono>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace openarm_web_gravity {
using CallbackReturn=controller_interface::CallbackReturn;
class GravityController : public controller_interface::ControllerInterface {
  struct Heartbeat { double stamp=0, receipt=0, scale=0; };
  struct Feedback { double stamp=0, receipt=0; std::vector<double> q; };
  using Status=std_msgs::msg::Float64MultiArray;
  std::vector<std::string> positions_, efforts_;
  std::vector<std::size_t> state_map_, command_map_;
  std::vector<double> q_, gravity_, lower_, upper_;
  std::unique_ptr<openarm_gravity::Model> model_;
  std::string hash_;
  openarm_gravity::Safety safety_;
  realtime_tools::RealtimeBuffer<Heartbeat> heartbeat_;
  realtime_tools::RealtimeBuffer<Feedback> feedback_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr scale_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<Status>::SharedPtr publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Status>> status_;
  std::atomic<bool> active_{false}, violation_{false};
  std::atomic<int> fault_input_{0};
  bool armed_=false;
  double activated_=0, activated_ros_=0, last_status_=0;
  openarm_gravity::StampGate heartbeat_stamps_, feedback_stamps_;
  double last_ros_=0, last_steady_=0;
  std::uint64_t sequence_=0;
  static double steady() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static double stamp(const builtin_interfaces::msg::Time& t) {
    return static_cast<double>(t.sec)+1e-9*t.nanosec;
  }
  void invalid(int reason) {
    if(active_.load()) {
      int expected=0;
      fault_input_.compare_exchange_strong(expected,reason);
      violation_.store(true);
    }
  }
  static void require(bool ok,const char* why) { if(!ok) throw std::invalid_argument(why); }
  static std::vector<std::string> names(const YAML::Node& node) {
    auto result=node.as<std::vector<std::string>>();
    std::set<std::string> seen;
    for(const auto& v:result) require(!v.empty() && seen.insert(v).second,"empty/duplicate name");
    require(!result.empty(),"empty names"); return result;
  }
  template<std::size_t N> static void array(const YAML::Node& node,std::array<double,N>& out) {
    require(node.IsSequence() && node.size()==N,"invalid model array");
    for(std::size_t i=0;i<N;++i) {
      out[i]=node[i].as<double>(); require(std::isfinite(out[i]),"nonfinite model array");
    }
  }
  void publish(double ros_now,double now) {
    if(now-last_status_<.1 || !status_->trylock()) return;
    last_status_=now;
    auto& d=status_->msg_.data;
    d[0]=ros_now; d[1]=static_cast<double>(++sequence_); d[2]=safety_.health();
    d[3]=safety_.applied_scale; d[4]=safety_.target_scale; d[5]=0;
    for(std::size_t i=0;i<14;++i) {d[6+i]=safety_.output[i];d[5]=std::max(d[5],std::abs(d[6+i]));}
    status_->unlockAndPublish();
  }
public:
  CallbackReturn on_init() override {
    try {
      auto_declare<std::string>("model_path","");
      auto_declare<std::string>("expected_model_hash","");
    } catch(const std::exception&) {return CallbackReturn::ERROR;}
    return CallbackReturn::SUCCESS;
  }
  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    controller_interface::InterfaceConfiguration c;
    c.type=controller_interface::interface_configuration_type::INDIVIDUAL;
    for(const auto& name:efforts_) c.names.push_back(name+"/effort");
    return c;
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    // States are shared with the existing position trajectory controllers.
    return {controller_interface::interface_configuration_type::ALL,{}};
  }
  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    try {
      const auto doc=YAML::LoadFile(get_node()->get_parameter("model_path").as_string());
      require(doc["schema"].as<int>()==1,"unsupported model schema");
      require(doc["body_names"].IsSequence() && doc["body_names"].size()>0 &&
        doc["body_names"][0].as<std::string>()=="world","gravity model root must be world");
      hash_=doc["urdf_sha256"].as<std::string>();
      require(hash_.size()==64 && hash_.find_first_not_of("0123456789abcdef")==std::string::npos,
        "invalid model hash");
      require(get_node()->get_parameter("expected_model_hash").as_string()==hash_,"expected_model_hash mismatch");
      positions_=names(doc["position_names"]); efforts_=names(doc["effort_names"]);
      lower_.resize(positions_.size());upper_.resize(positions_.size());
      for(std::size_t i=0;i<positions_.size();++i) {
        const auto limits=doc["position_limits"][positions_[i]];
        lower_[i]=limits["lower"].as<double>();upper_[i]=limits["upper"].as<double>();
        const double velocity=limits["velocity"].as<double>(), effort=limits["effort"].as<double>();
        require(std::isfinite(lower_[i]) && std::isfinite(upper_[i]) && lower_[i]<upper_[i] &&
          std::isfinite(velocity) && velocity>0 && std::isfinite(effort) && effort>0,
          "missing/nonfinite/invalid coordinate limits");
      }
      require(efforts_.size()==14,"expected fourteen efforts");
      auto indices=doc["effort_indices"].as<std::vector<int>>();
      require(indices.size()==14,"expected fourteen effort indices");
      for(std::size_t i=0;i<14;++i) {
        const auto expected=std::string(i<7?"openarm_left_joint":"openarm_right_joint")+std::to_string(i%7+1);
        require(efforts_[i]==expected,"effort name/order mismatch");
        require(indices[i]>=0 && static_cast<std::size_t>(indices[i])<positions_.size(),"effort index out of range");
        require(positions_[indices[i]]==efforts_[i],"effort coordinate mismatch");
        require(doc["position_limits"][efforts_[i]]["effort"].as<double>()>=((i%7)>=4?.5:2.),
          "URDF effort limit below commissioning cap");
      }
      std::vector<openarm_gravity::Body> bodies;
      require(doc["bodies"].IsSequence() && doc["bodies"].size()>0,"missing bodies");
      for(const auto& n:doc["bodies"]) {
        openarm_gravity::Body b;
        b.parent=n["parent"].as<int>(); b.coordinate=n["coordinate"].as<int>();
        b.kind=n["kind"].as<int>(); b.multiplier=n["multiplier"].as<double>();
        b.offset=n["offset"].as<double>(); b.mass=n["mass"].as<double>();
        array(n["origin"],b.origin);array(n["rotation"],b.rotation);
        array(n["axis"],b.axis);array(n["com"],b.com);
        require(std::isfinite(b.mass) && b.mass>=0 && std::isfinite(b.multiplier) && std::isfinite(b.offset),
          "invalid body scalars");
        bodies.push_back(b);
      }
      model_=std::make_unique<openarm_gravity::Model>(std::move(bodies),positions_.size(),indices);
      q_.assign(positions_.size(),0);gravity_.assign(14,0);
      state_map_.resize(positions_.size());command_map_.resize(14);
      heartbeat_.writeFromNonRT(Heartbeat{});feedback_.writeFromNonRT(Feedback{});
      heartbeat_stamps_={};feedback_stamps_={};
      // Callbacks run in the node's mutually exclusive default callback group.
      scale_sub_=get_node()->create_subscription<geometry_msgs::msg::WrenchStamped>("~/scale",rclcpp::QoS(1).reliable(),
        [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr msg) {
          const double t=stamp(msg->header.stamp), now=steady();const auto& w=msg->wrench;
          if(msg->header.frame_id!=hash_ || msg->header.stamp.nanosec>=1000000000u ||
            !std::isfinite(w.force.x) || w.force.x<0 || w.force.x>.25 ||
            w.force.y!=0 || w.force.z!=0 || w.torque.x!=0 || w.torque.y!=0 || w.torque.z!=0 ||
            !heartbeat_stamps_.accept(get_node()->now().seconds(),now,t)) {invalid(1);return;}
          heartbeat_.writeFromNonRT(Heartbeat{t,now,w.force.x});
        });
      joint_sub_=get_node()->create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
          const double t=stamp(msg->header.stamp),now=steady();
          if(msg->header.stamp.nanosec>=1000000000u || msg->name.size()!=msg->position.size() ||
            !feedback_stamps_.accept(get_node()->now().seconds(),now,t)) {invalid(2);return;}
          Feedback f;f.stamp=t;f.receipt=now;f.q.resize(positions_.size());
          std::set<std::string> unique;
          for(const auto& n:msg->name) if(!unique.insert(n).second) {invalid(3);return;}
          for(std::size_t i=0;i<positions_.size();++i) {
            auto it=std::find(msg->name.begin(),msg->name.end(),positions_[i]);
            if(it==msg->name.end()) {invalid(4);return;}
            f.q[i]=msg->position[std::distance(msg->name.begin(),it)];
            if(!std::isfinite(f.q[i]) || f.q[i]<lower_[i] || f.q[i]>upper_[i]) {invalid(5);return;}
          }
          feedback_.writeFromNonRT(f);
        });
      publisher_=get_node()->create_publisher<Status>("~/status",rclcpp::QoS(1).reliable());
      status_=std::make_unique<realtime_tools::RealtimePublisher<Status>>(publisher_);
      status_->msg_.data.resize(20);status_->msg_.layout.dim.resize(1);
      status_->msg_.layout.dim[0].label=hash_;
      status_->msg_.layout.dim[0].size=20;status_->msg_.layout.dim[0].stride=20;
    } catch(const std::exception& e) {
      RCLCPP_ERROR(get_node()->get_logger(),"Gravity configure rejected: %s",e.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    active_.store(false);
    openarm_gravity::zero_interfaces(command_interfaces_);
    if(!model_ || command_interfaces_.size()!=14 || !safety_.zero()) return CallbackReturn::FAILURE;
    for(std::size_t i=0;i<positions_.size();++i) {
      bool found=false;
      for(std::size_t j=0;j<state_interfaces_.size();++j)
        if(state_interfaces_[j].get_name()==positions_[i]+"/position") {state_map_[i]=j;found=true;break;}
      if(!found) return CallbackReturn::FAILURE;
    }
    for(std::size_t i=0;i<14;++i) {
      bool found=false;
      for(std::size_t j=0;j<14;++j)
        if(command_interfaces_[j].get_name()==efforts_[i]+"/effort") {command_map_[i]=j;found=true;break;}
      if(!found) return CallbackReturn::FAILURE;
    }
    safety_.reset();violation_.store(false);fault_input_.store(0);armed_=false;
    activated_=steady();activated_ros_=get_node()->now().seconds();
    last_status_=0;last_ros_=0;last_steady_=activated_;
    for(auto& c:command_interfaces_) c.set_value(0);
    active_.store(true);
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    // Normal sessions ramp zero first. An external CM switch must immediately
    // zero effort and succeed: Humble releases loans regardless of this return.
    active_.store(false);
    openarm_gravity::deactivate_to_zero(safety_,armed_,command_interfaces_);
    return CallbackReturn::SUCCESS;
  }
  controller_interface::return_type update(const rclcpp::Time& /*time*/,const rclcpp::Duration& period) override {
    if(!model_ || !openarm_gravity::interfaces_ready(active_.load(),q_.size(),state_interfaces_.size(),
        command_interfaces_.size(),state_map_,command_map_)) {
      // Also covers an unexpected late update after release_interfaces().
      active_.store(false);
      openarm_gravity::deactivate_to_zero(safety_,armed_,command_interfaces_);
      safety_.fault=true;
      return controller_interface::return_type::OK;
    }
    const auto [h,f,ros_now,now]=openarm_gravity::snapshot_inputs(
      heartbeat_,feedback_,[this]{return get_node()->now().seconds();},[]{return steady();});
    const bool heartbeat_new=h->receipt>activated_ && h->stamp>activated_ros_;
    bool valid=!violation_.load();
    if(heartbeat_new) armed_=true;
    if(armed_) valid=valid && heartbeat_new && f->receipt>activated_ && f->stamp>activated_ros_ &&
      openarm_gravity::fresh(ros_now,now,h->stamp,h->receipt) &&
      openarm_gravity::fresh(ros_now,now,f->stamp,f->receipt) && f->q.size()==q_.size();
    if(last_ros_>0 && (ros_now<last_ros_ || now-last_steady_>.1)) valid=false;
    const double update_gap=now-last_steady_;
    last_ros_=ros_now;last_steady_=now;
    double maximum_feedback_difference=0;
    for(std::size_t i=0;i<q_.size();++i) {
      q_[i]=state_interfaces_[state_map_[i]].get_value();
      if(f->q.size()==q_.size())
        maximum_feedback_difference=std::max(maximum_feedback_difference,std::abs(q_[i]-f->q[i]));
      if(!std::isfinite(q_[i]) || q_[i]<lower_[i] || q_[i]>upper_[i] ||
        (armed_ && f->q.size()==q_.size() && std::abs(q_[i]-f->q[i])>.05)) valid=false;
    }
    std::array<double,14> g{};
    if(armed_ && valid && !safety_.fault) {
      try {model_->compute(q_,gravity_);std::copy(gravity_.begin(),gravity_.end(),g.begin());}
      catch(const std::exception&) {valid=false;}
    }
    const bool previously_faulted=safety_.fault;
    safety_.step(g,armed_?h->scale:0,period.seconds(),valid);
    for(std::size_t i=0;i<14;++i) command_interfaces_[command_map_[i]].set_value(safety_.output[i]);
    if(safety_.fault && !previously_faulted) {
      RCLCPP_ERROR(get_node()->get_logger(),
        "GRAVITY_FAULT input=%d heartbeat_age=%.4f receipt_age=%.4f joint_age=%.4f joint_receipt_age=%.4f update_gap=%.4f period=%.4f state_delta=%.6f. Input codes: 1=heartbeat format/hash/stamp, 2=joint format/stamp, 3=duplicate joint, 4=missing joint, 5=joint value/limit, 0=update freshness/state/model/period",
        fault_input_.load(),ros_now-h->stamp,now-h->receipt,ros_now-f->stamp,now-f->receipt,
        update_gap,period.seconds(),maximum_feedback_difference);
    }
    publish(ros_now,now);
    // Faults ramp effort to zero; never return ERROR and stop the position controllers.
    return controller_interface::return_type::OK;
  }
};
}
PLUGINLIB_EXPORT_CLASS(openarm_web_gravity::GravityController,controller_interface::ControllerInterface)
