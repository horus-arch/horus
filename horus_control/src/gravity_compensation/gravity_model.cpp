/**
 * @file gravity_model.cpp
 * @brief Implementation of GravityModel: the tree of the description, and its inverse dynamics without movement.
 */

#include "horus_control/gravity_compensation/gravity_model.hpp"

#include <algorithm>

#include "kdl_parser/kdl_parser.hpp"

namespace horus_control
{

bool GravityModel::load(
  const std::string & urdf, const std::vector<std::string> & joints,
  const std::array<double, 3> & gravity, std::string & why)
{
  solver_.reset();
  if (!kdl_parser::treeFromString(urdf, tree_)) {
    why = "the description of the device cannot be read";
    return false;
  }
  positions_.assign(tree_.getNrOfJoints(), "");
  for (const auto & [name, element] : tree_.getSegments()) {
    const auto & joint = element.segment.getJoint();
    if (joint.getType() != KDL::Joint::None) {
      positions_.at(element.q_nr) = joint.getName();
    }
  }
  index_.clear();
  for (const auto & joint : joints) {
    const auto found = std::find(positions_.begin(), positions_.end(), joint);
    if (found == positions_.end()) {
      why = "the joint " + joint + " does not move in the description of the device";
      return false;
    }
    index_.push_back(static_cast<std::size_t>(found - positions_.begin()));
  }
  q_.resize(tree_.getNrOfJoints());
  zero_.resize(tree_.getNrOfJoints());
  torques_.resize(tree_.getNrOfJoints());
  solver_ =
    std::make_unique<KDL::TreeIdSolver_RNE>(tree_, KDL::Vector(gravity[0], gravity[1], gravity[2]));
  return true;
}

bool GravityModel::compute(const std::vector<double> & q, std::vector<double> & tau)
{
  if (!solver_ || q.size() != positions_.size() || tau.size() != index_.size()) {
    return false;
  }
  for (std::size_t i = 0; i < q.size(); ++i) {
    q_(i) = q[i];
  }
  /* without velocity and acceleration, what holds the tree is what gravity asks */
  if (solver_->CartToJnt(q_, zero_, zero_, none_, torques_) < 0) {
    return false;
  }
  for (std::size_t i = 0; i < index_.size(); ++i) {
    tau[i] = torques_(index_[i]);
  }
  return true;
}

}  // namespace horus_control
