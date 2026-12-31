/**
 * @file gravity_model.hpp
 * @brief The joint torques that hold a device against gravity, from the masses in its description (KDL).
 *
 * The whole tree of the description counts, from its root link, which stands still: the weight of a joint depends
 * on every link that it carries and on the angles of the joints in between. Links without `<inertial>` weigh
 * nothing. It is kept apart from the controller, so that it is tested without a robot.
 */

#ifndef HORUS_CONTROL__GRAVITY_COMPENSATION__GRAVITY_MODEL_HPP_
#define HORUS_CONTROL__GRAVITY_COMPENSATION__GRAVITY_MODEL_HPP_

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl/treeidsolver_recursive_newton_euler.hpp>

namespace horus_control
{

/** @brief The torque that holds each joint of a tree against gravity, G(q). */
class GravityModel
{
public:
  /**
   * @brief Build the model.
   * @param urdf     Description of the device (URDF).
   * @param joints   The joints whose torque compute() gives, in that order.
   * @param gravity  Gravity in the frame of the root link [m/s^2], e.g. {0, 0, -9.81}.
   * @param why      Set to the reason when it fails.
   * @return True when the description is read and every joint moves in it.
   */
  bool load(
    const std::string & urdf, const std::vector<std::string> & joints,
    const std::array<double, 3> & gravity, std::string & why);

  /**
   * @brief The joints whose positions compute() takes: every joint that moves in the description.
   * @return Their names, in the order of compute().
   */
  [[nodiscard]] const std::vector<std::string> & positions() const { return positions_; }

  /**
   * @brief The torques at a pose. It allocates nothing after load(), so it may run in the control loop.
   * @param q    Position of each joint of positions(), in that order [rad] or [m].
   * @param tau  Set to the torque of each joint of load(), in that order [Nm] or [N]; it must have their size.
   * @return False when a size is wrong or KDL fails.
   */
  bool compute(const std::vector<double> & q, std::vector<double> & tau);

private:
  KDL::Tree tree_; /**< of the description; the solver keeps a reference */
  std::unique_ptr<KDL::TreeIdSolver_RNE> solver_; /**< inverse dynamics */
  KDL::JntArray q_;                               /**< positions, in the order of the tree */
  KDL::JntArray zero_;                            /**< velocities and accelerations: none */
  KDL::JntArray torques_;                         /**< in the order of the tree */
  const KDL::WrenchMap none_;                     /**< external forces: none */
  std::vector<std::string> positions_; /**< names of the joints, in the order of the tree */
  std::vector<std::size_t> index_;     /**< place in the tree of each joint of load() */
};

}  // namespace horus_control

#endif  // HORUS_CONTROL__GRAVITY_COMPENSATION__GRAVITY_MODEL_HPP_
