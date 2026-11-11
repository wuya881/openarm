#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <tuple>

namespace openarm_gravity {
template<class HeartbeatBuffer, class FeedbackBuffer, class RosClock, class SteadyClock>
auto snapshot_inputs(HeartbeatBuffer& heartbeats, FeedbackBuffer& feedback,
                     RosClock ros_clock, SteadyClock steady_clock) {
  const auto* heartbeat=heartbeats.readFromRT();
  const auto* joints=feedback.readFromRT();
  // Receive callbacks can run after the manager's cycle-start time. Sample
  // both clocks only after fixing the input snapshots for this update.
  const double ros_now=ros_clock();
  const double steady_now=steady_clock();
  return std::make_tuple(heartbeat,joints,ros_now,steady_now);
}

inline bool fresh(double ros_now, double steady_now, double source, double receipt) {
  return std::isfinite(ros_now) && std::isfinite(steady_now) &&
    std::isfinite(source) && std::isfinite(receipt) && source>0 &&
    ros_now>=source && ros_now-source<=.25 &&
    steady_now>=receipt && steady_now-receipt<=.25;
}
struct StampGate {
  double last_source=0;
  bool accept(double ros_now,double steady_now,double source) {
    if(source<=last_source || !fresh(ros_now,steady_now,source,steady_now)) return false;
    last_source=source;return true;
  }
};
struct Safety {
  std::array<double,14> output{};
  bool fault=false;
  double applied_scale=0, target_scale=0;
  bool settled=true;
  static double approach(double x,double target,double step) {
    return x+std::clamp(target-x,-step,step);
  }
  void reset() { output.fill(0); fault=false; applied_scale=target_scale=0; settled=true; }
  bool zero() const { for(double v:output) if(v!=0) return false; return true; }
  int health() const { return fault?3:(zero() && target_scale==0 && applied_scale==0?0:(settled?2:1)); }
  void step(const std::array<double,14>& gravity,double scale,double dt,bool valid) {
    if(!valid || !std::isfinite(scale) || scale<0 || scale>.25 ||
      !std::isfinite(dt) || dt<=0 || dt>.1) fault=true;
    for(double v:gravity) if(!std::isfinite(v)) fault=true;
    // A delayed/broken control period cannot cause a large one-step torque jump.
    dt=std::isfinite(dt) && dt>0 ? std::min(dt,.01) : .001;
    target_scale=fault?0:scale;
    applied_scale=approach(applied_scale,target_scale,.25*dt);
    settled=std::abs(applied_scale-target_scale)<1e-9;
    for(std::size_t i=0;i<14;++i) {
      const bool wrist=(i%7)>=4;
      const double cap=wrist?.5:2.0, slew=wrist?.25:1.0;
      const double desired=fault?0:std::clamp(gravity[i]*applied_scale,-cap,cap);
      output[i]=approach(output[i],desired,slew*dt);
      settled=settled && std::abs(output[i]-desired)<1e-9;
    }
  }
};
// Humble controller_manager releases loans after deactivate even if the callback
// reports failure. Check every saved index before touching an interface.
template<class StateMap,class CommandMap>
bool interfaces_ready(bool active,std::size_t positions,std::size_t states,
    std::size_t commands,const StateMap& state_map,const CommandMap& command_map) {
  if(!active || commands!=14 || state_map.size()!=positions || command_map.size()!=14) return false;
  for(auto index:state_map) if(index>=states) return false;
  for(auto index:command_map) if(index>=commands) return false;
  return true;
}
template<class Commands> void zero_interfaces(Commands& commands) {
  for(auto& command:commands) command.set_value(0);
}
template<class Commands> void deactivate_to_zero(Safety& safety,bool& armed,Commands& commands) {
  zero_interfaces(commands);
  safety.reset();armed=false;
}
}
