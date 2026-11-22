#include "PlanarAdmittanceUtils.h"

#include <SpaceVecAlg/SpaceVecAlg>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace
{
void require(bool condition, const char * message)
{
  if(condition) { return; }
  std::cerr << "FAILED: " << message << std::endl;
  std::exit(EXIT_FAILURE);
}

bool near(double lhs, double rhs, double tolerance = 1e-9)
{
  return std::abs(lhs - rhs) <= tolerance;
}
} // namespace

int main()
{
  using namespace planar_admittance;

  require(radialDeadband(Eigen::Vector2d(1.0, 0.0), 2.0).isZero(),
          "force below radial deadband must produce zero output");
  const Eigen::Vector2d deadband_result = radialDeadband(Eigen::Vector2d(3.0, 4.0), 2.0);
  require(near(deadband_result.norm(), 3.0), "radial deadband must preserve direction and subtract magnitude");

  const Eigen::Vector2d saturated = clampNorm(Eigen::Vector2d(0.06, 0.08), 0.03);
  require(near(saturated.norm(), 0.03), "speed saturation must be radial");
  require(clampNorm(Eigen::Vector2d::Ones(), 0.0).isZero(),
          "zero speed limit must produce a zero command");

  const Eigen::Vector2d accelerated = limitAcceleration(
      Eigen::Vector2d::Zero(), Eigen::Vector2d(0.03, 0.0), 0.10, 0.01);
  require(near(accelerated.x(), 0.001), "acceleration limit must scale with controller timestep");
  require(near(accelerated.y(), 0.0), "acceleration limit must preserve direction");

  const Eigen::Vector2d filtered = lowPass(Eigen::Vector2d::Zero(), Eigen::Vector2d::Ones(), 5.0, 0.005);
  require(filtered.x() > 0.0 && filtered.x() < 1.0, "low-pass filter must move smoothly toward input");

  require(radialDeadband(Eigen::Vector3d(0.0, 0.0, 1.0), 2.0).isZero(),
          "vertical force below the radial deadband must produce zero output");
  const Eigen::Vector3d vertical_deadband =
      radialDeadband(Eigen::Vector3d(0.0, 0.0, 5.0), 2.0);
  require(near(vertical_deadband.z(), 3.0),
          "vertical force above the deadband must remain available");

  const Eigen::Vector3d saturated_xyz =
      clampNorm(Eigen::Vector3d(0.0, 0.0, 0.04), 0.003);
  require(near(saturated_xyz.norm(), 0.003),
          "3D translational speed saturation must include Z");

  const Eigen::Vector3d accelerated_xyz = limitAcceleration(
      Eigen::Vector3d::Zero(),
      Eigen::Vector3d(0.0, 0.0, 0.03),
      0.10,
      0.01);
  require(near(accelerated_xyz.z(), 0.001),
          "3D acceleration limiting must include Z");

  const Eigen::Vector3d filtered_xyz = lowPass(
      Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Ones(),
      5.0,
      0.005);
  require(filtered_xyz.z() > 0.0 && filtered_xyz.z() < 1.0,
          "3D low-pass filtering must include Z");

  const Eigen::Vector3d bounded_translation =
      limitTranslationalVelocity(
          Eigen::Vector3d::Zero(),
          Eigen::Vector3d(0.02, 0.02, 0.02),
          0.003,
          0.02,
          0.001,
          0.01,
          0.005,
          true);
  require(bounded_translation.norm() <= 0.0001 + 1e-12,
          "XYZ acceleration must respect the global acceleration limit");
  require(std::abs(bounded_translation.z()) <= 0.00005 + 1e-12,
          "Z acceleration must respect its tighter axis limit");
  require(bounded_translation.norm() <= 0.003 + 1e-12,
          "XYZ velocity must respect the global speed limit");
  require(std::abs(bounded_translation.z()) <= 0.001 + 1e-12,
          "Z velocity must respect its tighter axis speed limit");

  const Eigen::Vector3d isotropic_translation =
      limitTranslationalVelocity(
          Eigen::Vector3d::Zero(),
          Eigen::Vector3d::Ones(),
          0.03,
          1.0,
          0.03,
          1.0,
          1.0,
          true);
  const Eigen::Vector3d expected_isotropic =
      Eigen::Vector3d::Ones().normalized() * 0.03;
  require(
      (isotropic_translation - expected_isotropic).norm() < 1e-12,
      "equal XYZ limits must preserve diagonal translation direction");

  const Eigen::Vector3d z_limited_translation =
      limitTranslationalVelocity(
          Eigen::Vector3d::Zero(),
          Eigen::Vector3d::Ones(),
          0.03,
          1.0,
          0.01,
          1.0,
          1.0,
          true);
  require(
      (z_limited_translation.normalized()
       - Eigen::Vector3d::Ones().normalized())
              .norm()
          < 1e-12,
      "a tighter Z limit must preserve the requested XYZ direction");
  require(std::abs(z_limited_translation.z()) <= 0.01 + 1e-12,
          "direction-preserving saturation must respect the Z speed limit");

  Eigen::Vector3d repeated_velocity = Eigen::Vector3d::Zero();
  for(int i = 0; i < 500; ++i)
  {
    const Eigen::Vector3d previous_velocity = repeated_velocity;
    repeated_velocity = limitTranslationalVelocity(
        previous_velocity,
        Eigen::Vector3d(0.02, -0.02, 0.02),
        0.003,
        0.02,
        0.001,
        0.01,
        0.005,
        true);
    require(repeated_velocity.norm() <= 0.003 + 1e-12,
            "repeated XYZ commands must remain inside the speed sphere");
    require(std::abs(repeated_velocity.z()) <= 0.001 + 1e-12,
            "repeated XYZ commands must remain inside the Z speed limit");
    require(
        (repeated_velocity - previous_velocity).norm()
            <= 0.0001 + 1e-12,
        "repeated XYZ commands must remain inside the acceleration sphere");
    require(
        std::abs(repeated_velocity.z() - previous_velocity.z())
            <= 0.00005 + 1e-12,
        "repeated XYZ commands must remain inside the Z acceleration limit");
  }

  const Eigen::Vector3d bounded_planar =
      limitTranslationalVelocity(
          Eigen::Vector3d::Zero(),
          Eigen::Vector3d(0.02, 0.02, 0.02),
          0.003,
          0.02,
          0.001,
          0.01,
          0.005,
          false);
  require(near(bounded_planar.z(), 0.0),
          "disabling Z admittance must force vertical velocity to zero");

  Eigen::Matrix3d sensor_rotation_in_base;
  sensor_rotation_in_base = Eigen::AngleAxisd(0.5 * 3.14159265358979323846, Eigen::Vector3d::UnitZ());
  const Eigen::Vector3d force_base = sensorForceToBase(sensor_rotation_in_base, Eigen::Vector3d::UnitX());
  require((force_base - Eigen::Vector3d::UnitY()).norm() < 1e-9,
          "sensor force must rotate into the robot-base frame");

  const Eigen::Matrix3d rotation_world_tcp =
      Eigen::AngleAxisd(0.5 * 3.14159265358979323846,
                        Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d rotation_world_tool = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d inertia_tcp =
      Eigen::Vector3d(0.001, 0.002, 0.003).asDiagonal();
  const PayloadTransform transformed_payload = transformPayloadTcpToTool(
      rotation_world_tcp,
      Eigen::Vector3d(0.4, 0.1, 0.2),
      rotation_world_tool,
      Eigen::Vector3d(0.3, 0.1, 0.2),
      Eigen::Vector3d(0.02, 0.0, 0.0),
      inertia_tcp);
  const Eigen::Matrix3d expected_tool_inertia =
      Eigen::Vector3d(0.002, 0.001, 0.003).asDiagonal();
  require(
      (transformed_payload.com_tool_m - Eigen::Vector3d(0.1, 0.02, 0.0)).norm()
          < 1e-12,
      "TCP-relative COM must transform into the Kortex tool frame");
  require(
      (transformed_payload.inertia_tool_kg_m2
       - expected_tool_inertia)
              .norm()
          < 1e-12,
      "payload inertia axes must rotate from TCP to tool coordinates");

  require(synchronizedPayloadStamp(123456U, 123456U),
          "matching nonzero grasp and payload timestamps must be accepted");
  require(!synchronizedPayloadStamp(123456U, 123457U),
          "mismatched grasp and payload timestamps must be rejected");
  require(!synchronizedPayloadStamp(0U, 0U),
          "missing grasp and payload timestamps must be rejected");

  WrenchStatistics statistics;
  Eigen::Matrix<double, 6, 1> first = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> second = Eigen::Matrix<double, 6, 1>::Zero();
  first.tail<3>() = Eigen::Vector3d(1.0, 2.0, 3.0);
  second.tail<3>() = Eigen::Vector3d(3.0, 4.0, 5.0);
  statistics.add(first);
  statistics.add(second);
  require((statistics.mean().tail<3>() - Eigen::Vector3d(2.0, 3.0, 4.0)).norm() < 1e-9,
          "tare mean must use all wrench samples");
  require(near(statistics.standardDeviation()(3), std::sqrt(2.0)),
          "tare standard deviation must use the sample estimator");

  const sva::ForceVecd ordered_wrench(Eigen::Vector3d(1.0, 2.0, 3.0),
                                      Eigen::Vector3d(4.0, 5.0, 6.0));
  require((ordered_wrench.couple() - Eigen::Vector3d(1.0, 2.0, 3.0)).norm() < 1e-9,
          "sva wrench ordering must place torque first");
  require((ordered_wrench.force() - Eigen::Vector3d(4.0, 5.0, 6.0)).norm() < 1e-9,
          "sva wrench ordering must place force second");

  require(sampleFresh(true, 0.05, 0.10), "recent wrench data must be accepted");
  require(!sampleFresh(true, 0.11, 0.10), "stale wrench data must be rejected");
  require(!sampleFresh(false, 0.0, 0.10), "missing wrench data must be rejected");
  require(!tareCollectionComplete(1.9, 20, 2.0, 20),
          "tare must run for the full minimum duration");
  require(!tareCollectionComplete(2.0, 19, 2.0, 20),
          "tare must collect the configured minimum sample count");
  require(tareCollectionComplete(2.0, 20, 2.0, 20),
          "tare may complete only after both requirements are met");
  require(withinPlanarWorkspace(Eigen::Vector2d(0.09, 0.12), 0.15),
          "workspace boundary must be accepted");
  require(!withinPlanarWorkspace(Eigen::Vector2d(0.10, 0.12), 0.15),
          "workspace violation must be rejected");

  require(positiveFinite(0.01), "positive finite safety limits must be accepted");
  require(!positiveFinite(0.0), "zero must be rejected for strictly positive safety limits");
  require(!positiveFinite(std::numeric_limits<double>::infinity()),
          "infinite safety limits must be rejected");
  require(nonNegativeFinite(0.0), "zero deadband must be accepted");
  require(!nonNegativeFinite(-0.1), "negative deadband must be rejected");
  require(validAxisSigns(Eigen::Vector3d(1.0, -1.0, 1.0)), "unit axis signs must be accepted");
  require(!validAxisSigns(Eigen::Vector3d(1.0, 0.0, 1.0)), "zero axis sign must be rejected");
  require(!validAxisSigns(Eigen::Vector3d(1.0, 2.0, 1.0)), "scaled axis sign must be rejected");

  std::cout << "Planar admittance utility tests passed" << std::endl;
  return EXIT_SUCCESS;
}
