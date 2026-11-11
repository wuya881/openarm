#include "safety.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>
using namespace openarm_gravity;
int main() {
  Safety s;
  std::array<double,14> g; g.fill(100.0);
  s.step(g, .25, .01, true);
  assert(std::abs(s.output[0]-.01)<1e-12);
  assert(std::abs(s.output[6]-.0025)<1e-12);
  for(int i=0;i<1000;++i) s.step(g,.25,.01,true);
  assert(s.output[0]==2.0 && s.output[6]==.5 && s.health()==2);
  s.step(g,.25,.01,false);
  assert(s.fault && s.output[0]<2.0 && s.output[0]>0);
  for(int i=0;i<1000;++i) s.step(g,.25,.01,true);
  assert(s.zero() && s.fault && s.health()==3); // fresh input cannot restart
  s.reset();
  g[0]=std::numeric_limits<double>::quiet_NaN();
  s.step(g,.25,.01,true);
  assert(s.fault && s.zero());
  s.reset(); g.fill(1);
  s.step(g,.251,.01,true); assert(s.fault && s.zero());
  s.reset(); s.step(g,.25,-.01,true); assert(s.fault && s.zero());
  assert(fresh(10.0,100.0,9.9,99.9));
  assert(!fresh(10.0,100.0,9.0,99.9));
  assert(!fresh(10.0,100.0,9.9,99.0));
  assert(!fresh(10.0,100.0,10.01,99.9));
  assert(!fresh(10.0,100.0,9.9,100.1));
  // A valid callback arriving after cycle start must not look like future data.
  struct Sample { double stamp,receipt; };
  struct Buffer {
    Sample value;
    double& ros; double& steady;
    const Sample* readFromRT() {
      ros+=.00001;steady+=.00001;
      value={ros,steady};
      return &value;
    }
  };
  double ros_clock=10,steady_clock=100;
  const double cycle_start=ros_clock;
  Buffer heartbeats{{0,0},ros_clock,steady_clock},feedback{{0,0},ros_clock,steady_clock};
  const auto [heartbeat,joints,after_ros,after_steady]=snapshot_inputs(
    heartbeats,feedback,[&]{return ros_clock;},[&]{return steady_clock;});
  assert(!fresh(cycle_start,100,joints->stamp,joints->receipt));
  assert(fresh(after_ros,after_steady,heartbeat->stamp,heartbeat->receipt));
  assert(fresh(after_ros,after_steady,joints->stamp,joints->receipt));
  assert(!fresh(after_ros+.3,after_steady+.3,joints->stamp,joints->receipt));
  assert(!fresh(after_ros,after_steady,after_ros+.01,joints->receipt));
  StampGate stamps;
  assert(stamps.accept(10,100,9.9));
  assert(!stamps.accept(10.1,100.1,9.9)); // retransmission cannot refresh receipt
  assert(!stamps.accept(10.1,100.1,9.8));
  assert(stamps.accept(10.1,100.1,10));
  assert(!stamps.accept(10.1,100.1,11));
  s.reset();g.fill(1);
  s.step(g,.25,.01,true);
  assert(s.health()==1 && s.applied_scale==.0025 && s.output[0]==.0025);
  for(int i=0;i<200;++i) s.step(g,.25,.01,true);
  assert(s.health()==2 && s.output[0]==.25);
  g.fill(-100);
  s.step(g,.25,.01,true);
  assert(std::abs(s.output[0]-.24)<1e-12); // gravity changes also obey slew
  assert(std::abs(s.output[6]-.2475)<1e-12);
  s.step(g,.25,1.,true);
  assert(s.fault && std::abs(s.output[0]-.23)<1e-12); // delay never jumps to zero
  std::vector<std::size_t> states(16),commands(14);
  for(std::size_t i=0;i<states.size();++i) states[i]=i+2;
  for(std::size_t i=0;i<commands.size();++i) commands[i]=13-i;
  assert(interfaces_ready(true,16,18,14,states,commands));
  assert(!interfaces_ready(false,16,18,14,states,commands));
  assert(!interfaces_ready(true,16,0,0,states,commands)); // CM releases even after callback failure
  assert(!interfaces_ready(true,16,17,14,states,commands)); // last state map out of range
  assert(!interfaces_ready(true,16,18,13,states,commands));
  commands[0]=14;
  assert(!interfaces_ready(true,16,18,14,states,commands));
  struct Command { double value=1; void set_value(double v) {value=v;} };
  std::vector<Command> handles(14);
  bool armed=true;
  deactivate_to_zero(s,armed,handles);
  assert(s.zero() && s.applied_scale==0 && s.target_scale==0 && !s.fault && !armed);
  for(const auto& handle:handles) assert(handle.value==0);
  handles.clear(); // late update after release must be harmless
  zero_interfaces(handles);
  assert(!interfaces_ready(false,16,0,handles.size(),states,commands));
  std::cout << "safety limits, slew, loss, latch, freshness and released-interface lifecycle passed\n";
}
