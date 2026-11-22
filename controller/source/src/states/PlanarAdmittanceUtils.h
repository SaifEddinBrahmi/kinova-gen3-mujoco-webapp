#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace planar_admittance
{

inline bool synchronizedPayloadStamp(std::uint64_t grasp_stamp_ns,
                                     std::uint64_t payload_stamp_ns)
{
  return grasp_stamp_ns != 0 && grasp_stamp_ns == payload_stamp_ns;
}

struct PayloadTransform
{
  Eigen::Vector3d com_tool_m = Eigen::Vector3d::Zero();
  Eigen::Matrix3d inertia_tool_kg_m2 = Eigen::Matrix3d::Zero();
};

inline PayloadTransform transformPayloadTcpToTool(
    const Eigen::Matrix3d & rotation_world_tcp,
    const Eigen::Vector3d & position_world_tcp,
    const Eigen::Matrix3d & rotation_world_tool,
    const Eigen::Vector3d & position_world_tool,
    const Eigen::Vector3d & com_tcp_m,
    const Eigen::Matrix3d & inertia_tcp_kg_m2)
{
  PayloadTransform result;
  const Eigen::Vector3d position_world_com =
      position_world_tcp + rotation_world_tcp * com_tcp_m;
  result.com_tool_m =
      rotation_world_tool.transpose() * (position_world_com - position_world_tool);
  const Eigen::Matrix3d inertia_world =
      rotation_world_tcp * inertia_tcp_kg_m2 * rotation_world_tcp.transpose();
  result.inertia_tool_kg_m2 =
      rotation_world_tool.transpose() * inertia_world * rotation_world_tool;
  result.inertia_tool_kg_m2 =
      0.5 * (result.inertia_tool_kg_m2 + result.inertia_tool_kg_m2.transpose());
  return result;
}

class WrenchStatistics
{
public:
  void reset()
  {
    count_ = 0;
    mean_.setZero();
    m2_.setZero();
  }

  void add(const Eigen::Matrix<double, 6, 1> & sample)
  {
    ++count_;
    const Eigen::Matrix<double, 6, 1> delta = sample - mean_;
    mean_ += delta / static_cast<double>(count_);
    const Eigen::Matrix<double, 6, 1> delta2 = sample - mean_;
    m2_ += delta.cwiseProduct(delta2);
  }

  std::size_t count() const { return count_; }

  const Eigen::Matrix<double, 6, 1> & mean() const { return mean_; }

  Eigen::Matrix<double, 6, 1> standardDeviation() const
  {
    if(count_ < 2) { return Eigen::Matrix<double, 6, 1>::Zero(); }
    return (m2_ / static_cast<double>(count_ - 1)).cwiseMax(0.0).cwiseSqrt();
  }

private:
  std::size_t count_ = 0;
  Eigen::Matrix<double, 6, 1> mean_ = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> m2_ = Eigen::Matrix<double, 6, 1>::Zero();
};

template<typename Derived>
inline typename Derived::PlainObject clampNorm(
    const Eigen::MatrixBase<Derived> & value,
    double maximum)
{
  const double norm = value.norm();
  if(maximum <= 0.0)
  {
    typename Derived::PlainObject zero = value.eval();
    zero.setZero();
    return zero;
  }
  if(norm <= maximum || norm < 1e-12)
  {
    return value.eval();
  }
  return (value * (maximum / norm)).eval();
}

template<typename Derived>
inline typename Derived::PlainObject radialDeadband(
    const Eigen::MatrixBase<Derived> & force,
    double deadband)
{
  const double norm = force.norm();
  if(deadband <= 0.0) { return force.eval(); }
  if(norm <= deadband || norm < 1e-12)
  {
    typename Derived::PlainObject zero = force.eval();
    zero.setZero();
    return zero;
  }
  return (force * ((norm - deadband) / norm)).eval();
}

template<typename PreviousDerived, typename InputDerived>
inline typename PreviousDerived::PlainObject lowPass(
    const Eigen::MatrixBase<PreviousDerived> & previous,
    const Eigen::MatrixBase<InputDerived> & input,
    double cutoff_hz,
    double dt)
{
  if(cutoff_hz <= 0.0 || dt <= 0.0) { return input.eval(); }
  const double tau = 1.0 / (2.0 * 3.14159265358979323846 * cutoff_hz);
  const double alpha = dt / (tau + dt);
  return (previous + alpha * (input - previous)).eval();
}

template<typename PreviousDerived, typename DesiredDerived>
inline typename PreviousDerived::PlainObject limitAcceleration(
    const Eigen::MatrixBase<PreviousDerived> & previous_velocity,
    const Eigen::MatrixBase<DesiredDerived> & desired_velocity,
    double max_acceleration,
    double dt)
{
  if(max_acceleration <= 0.0 || dt <= 0.0)
  {
    return desired_velocity.eval();
  }
  return previous_velocity
         + clampNorm(desired_velocity - previous_velocity,
                     max_acceleration * dt);
}

inline Eigen::Vector3d limitTranslationalVelocity(
    const Eigen::Vector3d & previous_velocity,
    const Eigen::Vector3d & desired_velocity,
    double max_speed,
    double max_acceleration,
    double max_z_speed,
    double max_z_acceleration,
    double dt,
    bool enable_z)
{
  Eigen::Vector3d bounded_desired = desired_velocity;
  if(!enable_z)
  {
    bounded_desired.z() = 0.0;
  }

  double speed_scale = 1.0;
  const double desired_norm = bounded_desired.norm();
  if(max_speed > 0.0 && desired_norm > max_speed)
  {
    speed_scale = max_speed / desired_norm;
  }
  if(enable_z && max_z_speed > 0.0
     && std::abs(bounded_desired.z()) > max_z_speed)
  {
    speed_scale = std::min(
        speed_scale, max_z_speed / std::abs(bounded_desired.z()));
  }
  bounded_desired *= speed_scale;

  if(max_acceleration <= 0.0 || dt <= 0.0) { return bounded_desired; }

  const Eigen::Vector3d velocity_delta =
      bounded_desired - previous_velocity;
  double acceleration_scale = 1.0;
  const double max_delta = max_acceleration * dt;
  const double delta_norm = velocity_delta.norm();
  if(delta_norm > max_delta)
  {
    acceleration_scale = max_delta / delta_norm;
  }
  if(enable_z && max_z_acceleration > 0.0)
  {
    const double max_z_delta = max_z_acceleration * dt;
    if(std::abs(velocity_delta.z()) > max_z_delta)
    {
      acceleration_scale = std::min(
          acceleration_scale,
          max_z_delta / std::abs(velocity_delta.z()));
    }
  }
  return previous_velocity + acceleration_scale * velocity_delta;
}

inline Eigen::Vector3d sensorForceToBase(const Eigen::Matrix3d & sensor_rotation_in_base,
                                         const Eigen::Vector3d & sensor_force)
{
  return sensor_rotation_in_base * sensor_force;
}

inline bool sampleFresh(bool have_sample, double age_s, double timeout_s)
{
  return have_sample && (timeout_s <= 0.0 || age_s <= timeout_s);
}

inline bool tareCollectionComplete(
    double elapsed_s,
    std::size_t sample_count,
    double minimum_duration_s,
    std::size_t minimum_samples)
{
  return elapsed_s >= minimum_duration_s
         && sample_count >= minimum_samples;
}

inline bool withinPlanarWorkspace(const Eigen::Vector2d & displacement, double limit_m)
{
  return limit_m <= 0.0 || displacement.norm() <= limit_m;
}

inline bool positiveFinite(double value)
{
  return std::isfinite(value) && value > 0.0;
}

inline bool nonNegativeFinite(double value)
{
  return std::isfinite(value) && value >= 0.0;
}

inline bool validAxisSigns(const Eigen::Vector3d & signs, double tolerance = 1e-9)
{
  if(!signs.allFinite()) { return false; }
  for(Eigen::Index i = 0; i < signs.size(); ++i)
  {
    if(std::abs(std::abs(signs(i)) - 1.0) > tolerance) { return false; }
  }
  return true;
}

} // namespace planar_admittance
