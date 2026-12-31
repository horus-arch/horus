/**
 * @file person.cpp
 * @brief The raw sensors of the person in one program: EMG, inertial sensors and insoles.
 */

#include <memory>

#include "horus_common/executor.hpp"
#include "horus_sim/emg_sensor.hpp"
#include "horus_sim/imu_sensor.hpp"
#include "horus_sim/insole_sensor.hpp"
#include "rclcpp/rclcpp.hpp"

/**
 * @brief Run the three nodes until the program is told to end.
 * @param argc  Number of arguments.
 * @param argv  Arguments of ROS, such as the namespace and the file with the parameters.
 * @return 0.
 */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const rclcpp::NodeOptions options;
  const auto emg = std::make_shared<horus_sim::EmgSensor>(options);
  const auto imus = std::make_shared<horus_sim::ImuSensor>(options);
  const auto insoles = std::make_shared<horus_sim::InsoleSensor>(options);
  horus_common::Executor executor;
  executor.add_node(emg->get_node_base_interface());
  executor.add_node(imus->get_node_base_interface());
  executor.add_node(insoles->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
