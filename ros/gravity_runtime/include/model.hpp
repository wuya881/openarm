#pragma once

// Independently implemented world-frame dU/dq. SI units; quaternion order xyzw.
// Model construction allocates; successful compute calls never allocate.
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

namespace openarm_gravity {
struct Body {
  int parent, coordinate, kind;
  double multiplier, offset, mass;
  std::array<double, 3> origin, axis, com;
  std::array<double, 4> rotation;
};

class Model {
  using Vec = std::array<double, 3>;
  using Quat = std::array<double, 4>;
  struct Pose { Vec position; Quat rotation; };
  std::vector<Body> bodies_;
  std::size_t coordinate_count_;
  std::vector<int> effort_indices_;
  std::vector<Pose> poses_;
  std::vector<Vec> pivots_, axes_;
  std::vector<double> efforts_;

  template <std::size_t N> static bool finite(const std::array<double, N>& a) {
    for (double v : a) if (!std::isfinite(v)) return false;
    return true;
  }
  static Vec add(const Vec& a, const Vec& b) {
    return {{a[0]+b[0], a[1]+b[1], a[2]+b[2]}};
  }
  static Quat multiply(const Quat& a, const Quat& b) {
    return {{a[3]*b[0]+a[0]*b[3]+a[1]*b[2]-a[2]*b[1],
             a[3]*b[1]-a[0]*b[2]+a[1]*b[3]+a[2]*b[0],
             a[3]*b[2]+a[0]*b[1]-a[1]*b[0]+a[2]*b[3],
             a[3]*b[3]-a[0]*b[0]-a[1]*b[1]-a[2]*b[2]}};
  }
  static Vec rotate(const Quat& q, const Vec& v) {
    const Vec t = {{2*(q[1]*v[2]-q[2]*v[1]), 2*(q[2]*v[0]-q[0]*v[2]),
                    2*(q[0]*v[1]-q[1]*v[0])}};
    return {{v[0]+q[3]*t[0]+q[1]*t[2]-q[2]*t[1],
             v[1]+q[3]*t[1]+q[2]*t[0]-q[0]*t[2],
             v[2]+q[3]*t[2]+q[0]*t[1]-q[1]*t[0]}};
  }

public:
  Model(std::vector<Body> bodies, std::size_t coordinate_count,
        std::vector<int> effort_indices)
      : bodies_(std::move(bodies)), coordinate_count_(coordinate_count),
        effort_indices_(std::move(effort_indices)), poses_(bodies_.size()),
        pivots_(bodies_.size()), axes_(bodies_.size()), efforts_(coordinate_count, 0.) {
    if (bodies_.empty()) throw std::invalid_argument("Empty gravity model");
    std::vector<bool> used(coordinate_count, false), selected(coordinate_count, false);
    for (std::size_t i=0; i<bodies_.size(); ++i) {
      Body& b = bodies_[i];
      if ((i == 0 && (b.parent != -1 || b.kind != 0)) ||
          (i != 0 && (b.parent < 0 || static_cast<std::size_t>(b.parent) >= i)))
        throw std::invalid_argument("Bodies must form a root-first tree");
      if (b.kind < 0 || b.kind > 2 ||
          (b.kind == 0 && b.coordinate != -1) ||
          (b.kind != 0 && (b.coordinate < 0 || static_cast<std::size_t>(b.coordinate) >= coordinate_count)))
        throw std::invalid_argument("Invalid body coordinate or kind");
      if (!std::isfinite(b.multiplier) || !std::isfinite(b.offset) ||
          !std::isfinite(b.mass) || b.mass < 0 || !finite(b.origin) ||
          !finite(b.axis) || !finite(b.com) || !finite(b.rotation))
        throw std::invalid_argument("Nonfinite or negative body parameter");
      const double norm = std::sqrt(b.rotation[0]*b.rotation[0]+b.rotation[1]*b.rotation[1]+
                                    b.rotation[2]*b.rotation[2]+b.rotation[3]*b.rotation[3]);
      if (!std::isfinite(norm) || norm < 1e-12 || std::abs(norm-1.) > 1e-6)
        throw std::invalid_argument("Invalid body quaternion");
      for (double& v : b.rotation) v /= norm;
      if (b.kind != 0) {
        const double length = std::sqrt(b.axis[0]*b.axis[0]+b.axis[1]*b.axis[1]+b.axis[2]*b.axis[2]);
        if (!std::isfinite(length) || length < 1e-12)
          throw std::invalid_argument("Invalid joint axis");
        for (double& v : b.axis) v /= length;
        used[b.coordinate] = true;
      }
    }
    for (bool value : used) if (!value) throw std::invalid_argument("Unused coordinate");
    for (int index : effort_indices_) {
      if (index < 0 || static_cast<std::size_t>(index) >= coordinate_count || selected[index])
        throw std::invalid_argument("Invalid or duplicate effort index");
      selected[index] = true;
    }
  }

  // Caller supplies correctly sized reusable buffers. Output is written only after
  // the entire tree succeeds, so rejected input never exposes a partial result.
  void compute(const std::vector<double>& q, std::vector<double>& output) {
    if (q.size() != coordinate_count_ || output.size() != effort_indices_.size())
      throw std::invalid_argument("Wrong gravity input/output size");
    for (double value : q) if (!std::isfinite(value))
      throw std::invalid_argument("Nonfinite joint position");
    for (double& value : efforts_) value = 0.;
    for (std::size_t i=0; i<bodies_.size(); ++i) {
      const Body& b = bodies_[i];
      Pose pose = {b.origin, b.rotation};
      if (b.parent >= 0) {
        const Pose& parent = poses_[b.parent];
        pose = {add(parent.position, rotate(parent.rotation, b.origin)),
                multiply(parent.rotation, b.rotation)};
      }
      pivots_[i] = pose.position;
      axes_[i] = rotate(pose.rotation, b.axis);
      if (b.kind != 0) {
        const double value = q[b.coordinate]*b.multiplier+b.offset;
        if (!std::isfinite(value)) throw std::runtime_error("Joint transform overflow");
        if (b.kind == 1) {
          const double s = std::sin(value*.5);
          const Quat motion = {{b.axis[0]*s,b.axis[1]*s,b.axis[2]*s,std::cos(value*.5)}};
          pose.rotation = multiply(pose.rotation, motion);
        } else {
          pose.position = add(pose.position, {{axes_[i][0]*value, axes_[i][1]*value, axes_[i][2]*value}});
        }
      }
      if (!finite(pose.position) || !finite(pose.rotation) || !finite(axes_[i]))
        throw std::runtime_error("Body transform overflow");
      poses_[i] = pose;
      const Vec com = add(pose.position, rotate(pose.rotation, b.com));
      if (!finite(com)) throw std::runtime_error("Center of mass overflow");
      for (int ancestor=static_cast<int>(i); ancestor >= 0; ancestor=bodies_[ancestor].parent) {
        const Body& joint = bodies_[ancestor];
        if (joint.kind == 0 || b.mass == 0) continue;
        const Vec& axis = axes_[ancestor];
        const Vec& pivot = pivots_[ancestor];
        const double dz = joint.kind == 2 ? axis[2] :
          axis[0]*(com[1]-pivot[1])-axis[1]*(com[0]-pivot[0]);
        efforts_[joint.coordinate] += 9.81*b.mass*joint.multiplier*dz;
      }
    }
    for (double value : efforts_) if (!std::isfinite(value))
      throw std::runtime_error("Gravity effort overflow");
    for (std::size_t i=0; i<effort_indices_.size(); ++i) output[i] = efforts_[effort_indices_[i]];
  }
};
}  // namespace openarm_gravity
