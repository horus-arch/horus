/**
 * @file offset.hpp
 * @brief A filter that subtracts an offset from a value, for use inside the control loop.
 */

#ifndef HORUS_DEVICE_CALIBRATION__PLUGINS__OFFSET_HPP_
#define HORUS_DEVICE_CALIBRATION__PLUGINS__OFFSET_HPP_

#include <atomic>
#include <string>

#include "filters/filter_base.hpp"

namespace horus_device_calibration
{

/**
 * @brief Subtracts `offset` from every value.
 *
 * It is a filter of the `filters` package, so the stock controller `chained_filter_controller` can run it: that
 * controller reads a raw value of the hardware in every control cycle, passes it through this filter, and gives
 * the corrected value to the controllers that ask for it.
 *
 * `offset` is a parameter of the controller that can be set while it runs: the node that calibrates writes the
 * result there. The control loop reads it without waiting for anything.
 */
class Offset : public filters::FilterBase<double>
{
public:
  /**
   * @brief Correct one value.
   * @param data_in   The raw value.
   * @param data_out  The value without the offset.
   * @return True.
   */
  bool update(const double & data_in, double & data_out) override;

protected:
  /**
   * @brief Read `offset`, and follow its changes.
   * @return False when the parameter cannot be declared.
   */
  bool configure() override;

private:
  std::atomic<double> offset_{0.0}; /**< what is subtracted, in the unit of the value */
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
    on_set_; /**< called when a parameter of the controller is set */
};

}  // namespace horus_device_calibration

#endif  // HORUS_DEVICE_CALIBRATION__PLUGINS__OFFSET_HPP_
