/**
 * @file sensor_node.hpp
 * @brief What every simulated sensor does as a driver of a sensor must: connect, send only when asked, report.
 *
 * The steps of the lifecycle mean for a sensor:
 *
 * | Step | The driver |
 * |---|---|
 * | configure | connects to the sensor. It fails when the sensor is not there, and can be tried again |
 * | activate | starts to send data |
 * | deactivate | stops sending, and stays connected |
 * | cleanup | disconnects |
 *
 * While it sends, it reports on `/diagnostics` once per second, with the rate that it measured.
 */

#ifndef HORUS_SIM__SENSOR_NODE_HPP_
#define HORUS_SIM__SENSOR_NODE_HPP_

#include <chrono>
#include <cstddef>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace horus_sim
{

/** @brief The lifecycle and the report of a sensor. A sensor fills in what it connects to and what it sends. */
class SensorNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn; /**< of a step */

  /**
   * @brief Connect to the sensor.
   * @return SUCCESS, or FAILURE when the sensor is not there: the node stays unconfigured, for the next try.
   */
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) final;

  /**
   * @brief Start to send data, and to report.
   * @param state  The state before.
   * @return SUCCESS.
   */
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) final;

  /**
   * @brief Stop sending data.
   * @param state  The state before.
   * @return SUCCESS, or ERROR when the sensor is gone: then `on_error` closes what is left.
   */
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) final;

  /**
   * @brief Disconnect from the sensor.
   * @return SUCCESS.
   */
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) final;

  /**
   * @brief Stop and disconnect, from any state.
   * @return SUCCESS.
   */
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) final;

  /**
   * @brief Stop and disconnect after a step that returned ERROR, such as when the sensor was lost.
   * @return SUCCESS: the node is unconfigured, and can be configured when the sensor is there again.
   */
  CallbackReturn on_error(const rclcpp_lifecycle::State &) final;

protected:
  /**
   * @brief Make the node, unconfigured.
   * @param name     Name of the node.
   * @param options  Options of the node.
   */
  SensorNode(const std::string & name, const rclcpp::NodeOptions & options);

  /**
   * @brief Read the settings and make what the sensor publishes with.
   * @return False when the sensor is not there.
   */
  virtual bool connect() = 0;

  /** @brief Start to send. It is called when the node is active, so a message can be published in it. */
  virtual void start() = 0;

  /** @brief Stop sending. It may be called when nothing is sent. */
  virtual void stop() = 0;

  /** @brief Give up what `connect` made. It may be called when nothing was made. */
  virtual void disconnect() = 0;

  /** @brief Note that a message with data was sent, for the rate in the report. */
  void sent() { ++sent_; }

private:
  /**
   * @brief Whether the sensor is there.
   * @return The setting `present`, which every sensor has.
   */
  bool present() const { return get_parameter("present").as_bool(); }

  /** @brief Stop sending, disconnect and stop to report. It may be called in any state. */
  void close();

  /**
   * @brief Say on `/diagnostics` how many messages per second were sent since the last report. When the sensor is
   *        gone it says that, and the node goes to unconfigured through `on_error`.
   */
  void report();

  /* -- State ----------------------------------- */
  std::size_t sent_{0};                               /**< messages since the last report */
  std::chrono::steady_clock::time_point reported_at_; /**< time of the last report */

  /* -- ROS ------------------------------------- */
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    diagnostics_pub_;                         /**< how the sensor is */
  rclcpp::TimerBase::SharedPtr report_timer_; /**< one report each time */
};

}  // namespace horus_sim

#endif  // HORUS_SIM__SENSOR_NODE_HPP_
