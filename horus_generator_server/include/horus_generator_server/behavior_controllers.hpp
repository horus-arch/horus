/**
 * @file behavior_controllers.hpp
 * @brief The controllers above the safety controller: switches those that a behavior needs, and watches the others.
 *
 * A behavior can need controllers above the safety controller. Of all the controllers that the behaviors name,
 * exactly those that are asked for are active. The controller manager is asked without waiting, one request at a
 * time. A switch restarts the safety controller, to chain it or not, and a restart interrupts a movement that it
 * passes. So no switch is asked until an end of the movement before is surely seen (settle()).
 *
 * Any other controller that writes into the safety controller, directly or through other controllers, would win over
 * a movement. This class keeps a list of the active ones, asked again when refresh() says that something changed.
 *
 * Every callback runs in the default group of the node, one after the other, so nothing is locked.
 */

#ifndef HORUS_GENERATOR_SERVER__BEHAVIOR_CONTROLLERS_HPP_
#define HORUS_GENERATOR_SERVER__BEHAVIOR_CONTROLLERS_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_generator_server
{

/** @brief Name of the controller that every movement goes through. */
constexpr char kSafetyController[] = "safety_controller";

/** @brief Switches and watches the controllers above the safety controller of a device. */
class BehaviorControllers
{
public:
  /** @brief Hears why a request failed, or an empty text. */
  using Done = std::function<void(const std::string & problem)>;

  /**
   * @brief Connect to the controller manager of the device.
   * @param node     The node that owns this object, and outlives it. Its namespace is the one of the device.
   * @param managed  Every controller that a behavior names.
   * @param timeout  Longest time for a request to the controller manager [s].
   * @param listed   Called when a new list of the controllers arrived.
   */
  BehaviorControllers(
    rclcpp_lifecycle::LifecycleNode & node, std::vector<std::string> managed, double timeout,
    std::function<void()> listed);

  /**
   * @brief The controllers that the behaviors name.
   * @return Their names.
   */
  const std::vector<std::string> & managed() const { return managed_; }

  /**
   * @brief Make exactly these controllers active, of those that the behaviors name. A request that waits, or that
   *        was not asked yet, is replaced by a newer one: only the last one matters, and only its owner hears.
   * @param wanted  The ones to be active.
   * @param done    Called when it ended.
   */
  void use(std::vector<std::string> wanted, Done done);

  /** @brief Forget every request, because the hardware is switched now. Their owners hear nothing. */
  void forget();

  /** @brief An end was sent to the safety controller: the next switch waits until it is surely seen. */
  void settle() { ended_at_ = std::chrono::steady_clock::now(); }

  /** @brief Something changed: ask the controller manager which controllers write into the safety controller. */
  void refresh();

  /**
   * @brief Whether the controllers of the device are known.
   * @return False until the first list arrived.
   */
  bool known() const { return writers_.has_value(); }

  /**
   * @brief How often the controller manager was asked for its list.
   * @return The number of the last question.
   */
  std::uint64_t asked() const { return lists_; }

  /**
   * @brief Which question the list answers.
   * @return Its number.
   */
  std::uint64_t answered() const { return writers_from_; }

  /**
   * @brief An active controller that writes into the safety controller and that is not named.
   * @param named  The controllers that may write.
   * @return Its name, or empty.
   */
  std::string unnamedWriter(const std::vector<std::string> & named) const;

  /**
   * @brief Whether a controller can be switched on.
   * @param controller  Its name.
   * @return False while it is not loaded and configured.
   */
  bool loaded(const std::string & controller) const { return loaded_.count(controller) > 0; }

  /**
   * @brief What a controller takes from above.
   * @param controller  Its name.
   * @return `<dof>/<quantity>` for each value, in the order of the controller; empty when it is not loaded.
   */
  std::vector<std::string> takes(const std::string & controller) const;

private:
  using ListControllers = controller_manager_msgs::srv::ListControllers;   /**< their states */
  using SwitchController = controller_manager_msgs::srv::SwitchController; /**< on and off */

  /** @brief A request to make exactly some controllers active. */
  struct Request
  {
    std::uint64_t id{0};                          /**< counts the requests */
    std::vector<std::string> wanted;              /**< the ones to be active */
    Done done;                                    /**< who hears its end */
    std::chrono::steady_clock::time_point queued; /**< since when it waits */
    bool sent{false};                             /**< whether the controller manager has it */
  };

  /** @brief Make the request that waits the one that runs, and ask for it. */
  void run();

  /** @brief Ask the controller manager for the request that runs, once it answers and an end is seen. */
  void ask();

  /** @brief Ask again for a request that could not be asked yet, and end one that takes too long. */
  void check();

  /**
   * @brief End the request that runs, then start the one that waits.
   * @param problem  Why it failed, empty when it worked.
   */
  void finish(const std::string & problem);

  /** @brief Send the question of refresh() when none is on its way, or end one that takes too long. */
  void askList();

  std::vector<std::string> managed_;      /**< every controller that a behavior names */
  std::chrono::duration<double> timeout_; /**< see the constructor */
  std::function<void()> on_list_;         /**< see the constructor */

  std::uint64_t requests_{0};                      /**< to switch controllers, so far */
  std::optional<Request> request_;                 /**< the one that the controller manager has */
  std::optional<Request> next_;                    /**< the one that waits for it */
  std::chrono::steady_clock::time_point ended_at_; /**< when the last end was sent */

  std::optional<std::vector<std::string>>
    writers_; /**< active controllers that write into the safety controller; unknown until listed */
  std::unordered_map<std::string, std::vector<std::string>>
    takes_;                       /**< what each controller takes from above */
  std::set<std::string> loaded_;  /**< the controllers that are loaded and configured */
  std::uint64_t lists_{0};        /**< questions asked so far */
  std::uint64_t writers_from_{0}; /**< the question that writers_ answers */
  bool listing_{false};           /**< a question is on its way */
  bool list_again_{false};        /**< something changed since it was asked */
  std::chrono::steady_clock::time_point listed_; /**< when it was asked */

  rclcpp::Client<ListControllers>::SharedPtr list_client_;    /**< for a switch */
  rclcpp::Client<SwitchController>::SharedPtr switch_client_; /**< to switch */
  rclcpp::Client<ListControllers>::SharedPtr writers_client_; /**< for writers_ */
  rclcpp::TimerBase::SharedPtr timer_;                        /**< calls check() and askList() */
};

}  // namespace horus_generator_server

#endif  // HORUS_GENERATOR_SERVER__BEHAVIOR_CONTROLLERS_HPP_
