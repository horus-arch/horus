/**
 * @file device_hardware.hpp
 * @brief Switches the hardware of the device and its actuators, and starts it again after a failure.
 *
 * When the driver of a device fails, ros2_control stops it and switches its controllers off. The way back is the
 * lifecycle: the driver is activated again, which clears its fault, and then the controllers. This class does that
 * through the services of the controller manager of the device. What an order means is in switching_rules.hpp.
 *
 * The controller manager says when hardware is switched by a request, but nothing when a driver fails by itself. So
 * state() and problem() are what was seen last, and look() asks.
 *
 * Nothing here waits. A request is sent, and its answer continues the work in a later callback. One piece of work at
 * a time: a new one ends the one before, whose owner hears that. A change that the controller manager is carrying out
 * cannot be taken back, so the new work begins when that has ended: actuators that come on late are seen, and go off.
 * Every callback runs in the default group of the node, one after the other, so nothing is locked.
 */

#ifndef HORUS_GENERATOR_SERVER__DEVICE_HARDWARE_HPP_
#define HORUS_GENERATOR_SERVER__DEVICE_HARDWARE_HPP_

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "controller_manager_msgs/msg/controller_manager_activity.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/list_hardware_components.hpp"
#include "controller_manager_msgs/srv/set_hardware_component_state.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "horus_generator_server/switching_rules.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_generator_server
{

/** @brief The hardware of the device, seen through its controller manager. */
class DeviceHardware
{
public:
  /** @brief How an order ended: why it did not work, or empty, and whether it changed something. */
  using Done = std::function<void(const std::string & problem, bool changed)>;

  /**
   * @brief Listen to the controller manager of the device.
   * @param node            The node that owns this object, and outlives it. Its namespace is the one of the device.
   * @param start           The controllers that are active when the actuators are on and no behavior runs.
   * @param power_at_start  Whether Order::ON ends with the actuators on.
   * @param timeout         Longest time for the controllers to change [s].
   * @param changed         Called when the controller manager says that hardware or a controller changed.
   */
  DeviceHardware(
    rclcpp_lifecycle::LifecycleNode & node, std::vector<std::string> start, bool power_at_start,
    double timeout, std::function<void()> changed);

  /** @brief What it does now. */
  enum class Work
  {
    NONE,          /**< nothing */
    START,         /**< it starts something: the actuators may come on */
    ACTUATORS_OFF, /**< it switches the actuators off */
    OFF            /**< it switches everything off */
  };

  /**
   * @brief How far the device is switched on, as it was seen last.
   * @return UNKNOWN until the controller manager answered once.
   */
  [[nodiscard]] SwitchState state() const { return seen_.state; }

  /**
   * @brief What failed, as it was seen last.
   * @return For people; empty when all is as state() says.
   */
  [[nodiscard]] const std::string & problem() const { return seen_.problem; }

  /**
   * @brief What it does now.
   * @return NONE when it waits for nothing.
   */
  [[nodiscard]] Work work() const { return doing_; }

  /** @brief Look at the hardware. The answer is in state() and problem(). It does not disturb a switching. */
  void look();

  /** @brief Notice that the controller manager is gone, or there again. To be called all the time. */
  void watch();

  /**
   * @brief Switch the device. When switching on fails, or is halted, what was started of it goes off again: after ON
   *        everything, else the actuators. A device that failed stays one that failed then.
   * @param order  What to do.
   * @param done   Called when it ended.
   */
  void ask(SwitchOrder order, Done done);

  /**
   * @brief End what is being started.
   * @param reason  Why, for who asked for it.
   */
  void halt(const std::string & reason);

private:
  using Activity = controller_manager_msgs::msg::ControllerManagerActivity;  /**< who is active */
  using ListHardware = controller_manager_msgs::srv::ListHardwareComponents; /**< its states */
  using ListControllers = controller_manager_msgs::srv::ListControllers;     /**< their states */
  using SetState = controller_manager_msgs::srv::SetHardwareComponentState;  /**< change hardware */
  using Switch = controller_manager_msgs::srv::SwitchController; /**< change controllers */
  using Next = std::function<void()>;                            /**< what follows a step */
  using Names = std::vector<std::string>;                        /**< of controllers */

  /**
   * @brief Begin a piece of work, as soon as no change is on its way.
   * @param order  What to do.
   * @param done   Called when it ended.
   * @param undo   True to clean up after a start that failed: how far the device was switched on stays as it was seen.
   */
  void begin(SwitchOrder order, Done done, bool undo);

  /** @brief See where the device is, and decide where it goes. */
  void run();

  /**
   * @brief Bring the device to its target: the links, controllers off, the hardware, controllers on.
   * @param target      Where it goes.
   * @param components  The hardware now.
   */
  void go(SwitchState target, const Components & components);

  /**
   * @brief Bring hardware to other states, one after the other. One that does not go off does not keep the others on.
   * @param steps  Which hardware goes to which state, in order.
   * @param then   What follows the last step. Without any, at once.
   */
  void change(std::vector<SwitchStep> steps, const Next & then);

  /**
   * @brief Activate or deactivate controllers. When one cannot be deactivated the hardware goes off all the same.
   * @param names  The controllers.
   * @param on     True to activate them.
   * @param then   What follows. Without any, at once.
   */
  void switchControllers(const Names & names, bool on, const Next & then);

  /**
   * @brief Ask for the controllers.
   * @param then  Gets them.
   */
  void listControllers(const std::function<void(const Controllers &)> & then);

  /**
   * @brief Ask for a change. While it is on its way no other work begins.
   * @tparam Service  Its type.
   * @param client    To the service.
   * @param request   What to change.
   * @param then      Gets the answer, unless the work ended in the meantime.
   */
  template <typename Service>
  void send(
    rclcpp::Client<Service> & client, const std::shared_ptr<typename Service::Request> & request,
    const std::function<void(const typename Service::Response &)> & then);

  /**
   * @brief The work failed: undo what it started, then say why.
   * @param problem  The reason.
   */
  void fail(const std::string & problem);

  /**
   * @brief End the work.
   * @param problem  What went wrong, empty when nothing did.
   */
  void finish(const std::string & problem);

  /**
   * @brief Why nothing can be asked.
   * @return Text for people, empty when the controller manager is there.
   */
  [[nodiscard]] std::string absent() const;

  rclcpp::Subscription<Activity>::SharedPtr activity_sub_; /**< changes in the controller manager */
  rclcpp::Client<ListHardware>::SharedPtr hardware_client_;       /**< asks the hardware */
  rclcpp::Client<ListControllers>::SharedPtr controllers_client_; /**< asks the controllers */
  rclcpp::Client<SetState>::SharedPtr state_client_;              /**< switches hardware */
  rclcpp::Client<Switch>::SharedPtr switch_client_;               /**< switches controllers */

  rclcpp::Logger logger_;           /**< of the node */
  std::vector<std::string> start_;  /**< see the constructor */
  bool power_at_start_;             /**< see the constructor */
  rclcpp::Duration timeout_;        /**< see the constructor */
  std::function<void()> on_change_; /**< see the constructor */

  SwitchStatus seen_;                   /**< how the device is */
  bool there_{false};                   /**< the controller manager answers */
  bool ended_{false};                   /**< it was there, and is gone */
  Work doing_{Work::NONE};              /**< what is done now */
  SwitchOrder order_{SwitchOrder::OFF}; /**< what was asked last */
  Done done_;                           /**< who hears the end of it */
  bool undo_{false};                    /**< it cleans up after a start that failed */
  std::string stays_on_;                /**< the hardware that could not be switched off */
  bool changed_{false};                 /**< it found something to change */
  std::uint64_t work_{0};     /**< counts the work: an answer to an older one is ignored */
  std::uint64_t changes_{0};  /**< counts the changes that were asked */
  std::uint64_t changing_{0}; /**< the one that is on its way; 0: none */
};

}  // namespace horus_generator_server

#endif  // HORUS_GENERATOR_SERVER__DEVICE_HARDWARE_HPP_
