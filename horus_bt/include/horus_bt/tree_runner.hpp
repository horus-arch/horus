/**
 * @file tree_runner.hpp
 * @brief Runs one behavior tree at a time, on a thread of its own.
 *
 * start() and halt() never wait: they leave a request, and the thread takes it at once, also between two ticks. A
 * tree that ends by itself calls back once. A tree that is halted or replaced does not.
 */

#ifndef HORUS_BT__TREE_RUNNER_HPP_
#define HORUS_BT__TREE_RUNNER_HPP_

#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "horus_bt/context.hpp"

namespace horus_bt
{

/** @brief The names that the steps of a tree use. */
struct Uses
{
  std::vector<std::string> devices; /**< that it moves, sorted */
  std::vector<std::pair<std::string, std::string>>
    behaviors;                           /**< that it runs: the device, and the behavior */
  std::vector<std::string> calibrations; /**< that it runs, each as `<node>/<calibration>` */
};

/** @brief Loads trees from XML and runs them. */
class TreeRunner
{
public:
  /** @brief Called on the thread of the trees when one ends: whether it succeeded, and why not. */
  using Done = std::function<void(bool, const std::string &)>;

  /**
   * @brief Load the leaves and the trees.
   * @param context  For the leaves.
   * @param plugins  Libraries with more leaves, e.g. "my_study_leaves". Those of HORUS are always there.
   * @param files    XML files with trees.
   * @throws std::exception with the reason when a library or a file is wrong, or when two trees have the same name.
   */
  TreeRunner(
    std::shared_ptr<Context> context, const std::vector<std::string> & plugins,
    const std::vector<std::string> & files);

  /** @brief Halt the tree and end the thread. */
  ~TreeRunner();

  TreeRunner(const TreeRunner &) = delete;
  TreeRunner & operator=(const TreeRunner &) = delete;

  /**
   * @brief Build a tree without running it: this finds what is wrong with it, and the names that it uses.
   *
   * A device of a tree is what a step names in its setting `device`. A step that has that setting and does not
   * write it means the only device. A step that takes it from the blackboard can mean any device, so all count.
   * A behavior or a calibration from the blackboard is left out: its name is known only while the tree runs.
   *
   * @param tree  Its name.
   * @return The names.
   * @throws std::exception with the reason.
   */
  Uses uses(const std::string & tree);

  /**
   * @brief Run a tree from its beginning, in place of the one that runs.
   * @param tree  Its name.
   * @param done  Called when it ends by itself.
   */
  void start(const std::string & tree, Done done);

  /** @brief Halt the tree that runs. Its leaves cancel what they asked for. */
  void halt();

private:
  /** @brief A tree to run. */
  struct Request
  {
    std::string tree; /**< name */
    Done done;        /**< for its end */
  };

  /**
   * @brief Build a tree.
   * @param tree  Its name.
   * @return The tree.
   */
  BT::Tree build(const std::string & tree);

  /** @brief The thread. */
  void loop();

  std::shared_ptr<Context> context_; /**< for the leaves */
  BT::BehaviorTreeFactory factory_;  /**< leaves and trees */

  std::mutex mutex_;                /**< for the requests */
  std::condition_variable changed_; /**< a request arrived */
  std::optional<Request> next_;     /**< tree to run */
  bool halt_{false};                /**< halt the tree that runs */
  bool quit_{false};                /**< end the thread */
  std::thread thread_;              /**< ticks the tree */
};

}  // namespace horus_bt

#endif  // HORUS_BT__TREE_RUNNER_HPP_
