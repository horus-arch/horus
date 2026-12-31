/**
 * @file calibration_client.cpp
 * @brief Implementation of CalibrationClient.
 */

#include "horus_bt/calibration_client.hpp"

#include "horus_common/shutdown.hpp"

namespace horus_bt
{

CalibrationClient::CalibrationClient(const rclcpp::Node::SharedPtr & node, const std::string & name)
: context_(node->get_node_base_interface()->get_context()),
  group_(node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
  client_(
    rclcpp_action::create_client<horus_msgs::action::Calibrate>(node, name + "/calibrate", group_)),
  name_(name)
{
}

CalibrationClient::~CalibrationClient()
{
  horus_common::awaitShutdown(context_);
}

bool CalibrationClient::ready() const
{
  return client_->action_server_is_ready();
}

std::shared_ptr<CalibrationRun> CalibrationClient::run(
  const std::string & calibration, const std::string & unit)
{
  horus_msgs::action::Calibrate::Goal goal;
  goal.calibration = calibration;
  goal.unit = unit;
  return CalibrationRun::send(client_, goal, name_ + " refused calibration " + calibration);
}

}  // namespace horus_bt
