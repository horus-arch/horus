/**
 * @file lifecycle_manager.hpp
 * @brief Brings the lifecycle nodes of a setup up in the order of a list, and down in the reverse order.
 *
 * There is one ordered list: every node is configured, then every node is activated. A setup has sensors that may
 * not be there, so there are two rules:
 *
 * - A node that fails does not stop the others. The rest is brought up, and the report names what failed.
 * - A start brings up only what is not active. So after a failure the operator starts again, or starts one node
 *   by name, and the nodes that work are not touched.
 *
 * A node that dies and is started again by its launch file is brought up again by the manager.
 *
 * Threads: the steps of the nodes are services that take time, so a thread of its own does them, one request
 * after the other. The callbacks of the node only queue a request, read the last known states and report.
 */

#ifndef HORUS_LIFECYCLE_MANAGER__LIFECYCLE_MANAGER_HPP_
#define HORUS_LIFECYCLE_MANAGER__LIFECYCLE_MANAGER_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "horus_lifecycle_manager/lifecycle_manager_parameters.hpp"
#include "horus_msgs/msg/stopped_nodes.hpp"
#include "horus_msgs/srv/manage_lifecycle_nodes.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace horus_lifecycle_manager
{

/** @brief Starts and stops a list of lifecycle nodes in order, watches them, and reports. */
class LifecycleManager : public rclcpp::Node
{
public:
  /**
   * @brief Read the list of nodes and, with `autostart`, begin to bring them up.
   * @param options  Options of the node.
   */
  explicit LifecycleManager(const rclcpp::NodeOptions & options);

  /** @brief End the thread that does the steps. */
  ~LifecycleManager() override;

private:
  using Manage = horus_msgs::srv::ManageLifecycleNodes; /**< the request of the operator */
  using StoppedNodes = horus_msgs::msg::StoppedNodes;   /**< what the operator stopped */
  using ChangeState = lifecycle_msgs::srv::ChangeState; /**< one step of a node */
  using GetState = lifecycle_msgs::srv::GetState;       /**< the state of a node */

  /** @brief The state that the operator asked for. */
  enum class Wanted
  {
    NOTHING,
    ACTIVE,
    INACTIVE,
    UNCONFIGURED,
    FINALIZED
  };

  /** @brief One node of the list. */
  struct Managed
  {
    std::string name;                              /**< its full name */
    rclcpp::Client<ChangeState>::SharedPtr change; /**< does a step */
    rclcpp::Client<GetState>::SharedPtr get;       /**< asks for the state */
    uint8_t state{0};                              /**< last known, 0 when it does not answer */
    Wanted wanted{Wanted::NOTHING};                /**< what the operator asked for */
    std::string problem; /**< why it is not as wanted, empty if not known */
    bool again{
      false}; /**< bring it up when it is found unconfigured: it was active, or did not answer */
    bool asked{false}; /**< the last look at its state was not answered yet */
  };

  /** @brief One request, for the thread that does the steps. */
  struct Job
  {
    uint8_t command{0};                                  /**< of ManageLifecycleNodes */
    std::string node;                                    /**< one node, or empty for all */
    std::function<void(bool, const std::string &)> done; /**< gets the result, may be empty */
  };

  /* -- The steps, on their own thread --------------------------------------------------------- */

  /** @brief Do the requests one after the other, until the node ends. */
  void work();

  /**
   * @brief Do one request.
   * @param job      The request.
   * @param message  Gets what failed, with the name of each node.
   * @return Whether every node that was asked for is in the state that was asked for.
   */
  bool run(const Job & job, std::string & message);

  /**
   * @brief Configure and then activate, in order, the nodes that are not active.
   * @param nodes  Their places in the list, in order.
   * @return Whether all of them are active.
   */
  bool startup(const std::vector<std::size_t> & nodes);

  /**
   * @brief Bring nodes down, in reverse order.
   * @param nodes   Their places in the list, in order.
   * @param wanted  How far: INACTIVE (pause), UNCONFIGURED (reset) or FINALIZED (shutdown).
   * @return Whether all of them got there.
   */
  bool down(const std::vector<std::size_t> & nodes, Wanted wanted);

  using Deadline = std::chrono::steady_clock::time_point; /**< until when a wait may last */

  /**
   * @brief The end of a wait of `service_timeout` that begins now.
   * @return The deadline.
   */
  Deadline deadline() const;

  /**
   * @brief Ask a node for its state, and wait for the answer.
   * @param node  The node.
   * @param end   Until when its service may still appear. One deadline for all the nodes of a command, so
   *              that nodes that are not there do not wait one after the other.
   * @return The state, or 0 when the node does not answer in time.
   */
  uint8_t ask(Managed & node, Deadline end);

  /**
   * @brief Ask a node for a step, and wait until it is done.
   * @param node        The node.
   * @param transition  The step, of lifecycle_msgs/Transition.
   * @param failed      What to say when it was not done, for the operator.
   * @return Empty when the node did it, or `failed`, with the reason when it is known.
   */
  std::string change(Managed & node, uint8_t transition, const std::string & failed);

  /**
   * @brief Note what is known about a node now.
   * @param node     Its place in the list.
   * @param state    Its state, 0 if it does not answer.
   * @param problem  Why it is not as wanted, empty if it is.
   */
  void note(std::size_t node, uint8_t state, const std::string & problem);

  /**
   * @brief Note what the operator wants of some nodes, and tell everybody which nodes are stopped on purpose. To
   *        call before the nodes change, so that nobody takes it for a fault.
   * @param nodes   Their places in the list.
   * @param wanted  The state that is asked for.
   */
  void want(const std::vector<std::size_t> & nodes, Wanted wanted);

  /** @brief Publish which nodes are stopped on purpose. The mutex must be held: the last message is then true. */
  void sayStopped();

  /* -- The callbacks of the node -------------------------------------------------------------- */

  /**
   * @brief Queue a request.
   * @param job  The request.
   */
  void askFor(Job job);

  /** @brief Ask every node for its state, report, and bring up a node that came back. */
  void watch();

  /** @brief Say on `/diagnostics` whether the nodes are as the operator asked, and the state of each. */
  void report();

  /* -- Settings -------------------------------- */
  lifecycle_manager::Params params_; /**< the values */

  /* -- State ----------------------------------- */
  std::mutex mutex_;                /**< for all that follows, which both threads use */
  std::vector<Managed> nodes_;      /**< in the order in which they are brought up */
  std::deque<Job> jobs_;            /**< requests that wait */
  bool busy_{false};                /**< a request is done now */
  std::condition_variable wake_;    /**< a request arrived, or the node ends */
  std::atomic<bool> ending_{false}; /**< the node ends */
  std::thread worker_;              /**< does the steps */

  /* -- ROS ------------------------------------- */
  rclcpp::Service<Manage>::SharedPtr manage_srv_; /**< the requests of the operator */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_;                                      /**< how the nodes are */
  rclcpp::Publisher<StoppedNodes>::SharedPtr stopped_pub_; /**< what the operator stopped */
  rclcpp::TimerBase::SharedPtr watch_timer_;               /**< one look at the nodes each time */
};

}  // namespace horus_lifecycle_manager

#endif  // HORUS_LIFECYCLE_MANAGER__LIFECYCLE_MANAGER_HPP_
