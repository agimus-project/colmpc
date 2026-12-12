// Build a colmpc free-fwd model without a constraint manager, linking only
// libcolmpc (no Python module):
// - createData must not dereference the null constraint data;
// - the explicit instantiations declared `extern template` must be in
//   libcolmpc, or this test does not link.

#include <coal/shape/geometric_shapes.h>

#include <cmath>
#include <crocoddyl/core/costs/cost-sum.hpp>
#include <crocoddyl/core/costs/residual.hpp>
#include <crocoddyl/multibody/actuations/full.hpp>
#include <iostream>
#include <memory>
#include <pinocchio/multibody/geometry.hpp>
#include <pinocchio/multibody/model.hpp>

#include "colmpc/free-fwddyn.hpp"
#include "colmpc/multibody.hpp"
#include "colmpc/residual-distance-collision-2.hpp"

int main() {
  // One revolute joint carrying a sphere, facing a sphere on the universe.
  auto model = std::make_shared<pinocchio::Model>();
  const pinocchio::JointIndex joint = model->addJoint(
      0, pinocchio::JointModelRZ(), pinocchio::SE3::Identity(), "joint");
  model->appendBodyToJoint(
      joint, pinocchio::Inertia(1., Eigen::Vector3d::Zero(),
                                0.01 * Eigen::Matrix3d::Identity()));

  auto geometry = std::make_shared<pinocchio::GeometryModel>();
  const double radius = 0.1;
  const auto moving = geometry->addGeometryObject(pinocchio::GeometryObject(
      "moving", joint,
      pinocchio::SE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.5, 0, 0)),
      std::make_shared<coal::Sphere>(radius)));
  const auto fixed = geometry->addGeometryObject(pinocchio::GeometryObject(
      "fixed", 0,
      pinocchio::SE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d(-0.5, 0, 0)),
      std::make_shared<coal::Sphere>(radius)));
  geometry->addCollisionPair(pinocchio::CollisionPair(moving, fixed));

  auto state = std::make_shared<colmpc::StateMultibody>(model, geometry);
  auto actuation = std::make_shared<crocoddyl::ActuationModelFull>(state);
  auto costs =
      std::make_shared<crocoddyl::CostModelSum>(state, actuation->get_nu());
  costs->addCost(
      "collision",
      std::make_shared<crocoddyl::CostModelResidual>(
          state, std::make_shared<colmpc::ResidualDistanceCollision2>(
                     state, actuation->get_nu(), 0)),
      1.);

  // No constraint manager.
  auto model_dyn =
      std::make_shared<colmpc::DifferentialActionModelFreeFwdDynamics>(
          state, actuation, costs);
  auto data = model_dyn->createData();
  model_dyn->calc(data, state->zero(),
                  Eigen::VectorXd::Zero(actuation->get_nu()));

  // At q = 0 the spheres are 1 m apart: distance 1 - 2 * radius = 0.8 and
  // cost 0.5 * 0.8^2.
  const double distance = 1. - 2. * radius;
  const double expected = 0.5 * distance * distance;
  if (std::abs(data->cost - expected) > 1e-9) {
    std::cerr << "cost " << data->cost << ", expected " << expected << "\n";
    return 1;
  }
  return 0;
}
