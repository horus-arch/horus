/**
 * @file device_hardware.cpp
 * @brief Implementation of DeviceHardware.
 */

#include "horus_generator_server/device_hardware.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <utility>

namespace horus_generator_server
{

namespace
{

constexpr std::chrono::seconds kForgotten{3}; /**< a look without an answer is given up */

/**
 * @brief Whether a controller can be activated.
 * @param controllers  All of the device.
 * @param name         Its name.
 * @return False when it is not there, or not configured.
 */
bool isLoaded(const Controllers & controllers, const std::string & name)
{
  return std::any_of(controllers.begin(), controllers.end(), [&name](const auto & controller) {
    return controller.name == name &&
           (controller.state == "inactive" || controller.state == "active");
  });
}

}  // namespace

DeviceHardware::DeviceHardware(
  rclcpp_lifecycle::LifecycleNode & node, std::vector<std::string> start, bool power_at_start,
  double timeout, std::function<void()> changed)
: logger_(node.get_logger()),
  start_(std::move(start)),
  power_at_start_(power_at_start),
  timeout_(rclcpp::Duration::from_seconds(timeout)),
  on_change_(std::move(changed))
{
  const std::string manager = "controller_manager/";
  /* the controller manager sends this at every change that was asked, and keeps the last one for who comes later */
  activity_sub_ = node.create_subscription<Activity>(
    manager + "activity", rclcpp::QoS(1).reliable().transient_local(), [this](const Activity &) {
      look();
      on_change_();
    });
  hardware_client_ = node.create_client<ListHardware>(manager + "list_hardware_components");
  controllers_client_ = node.create_client<ListControllers>(manager + "list_controllers");
  state_client_ = node.create_client<SetState>(manager + "set_hardware_component_state");
  switch_client_ = node.create_client<Switch>(manager + "switch_controller");
}

/* -- Looking ----------------------------------------------------------------------------------- */

void DeviceHardware::look()
{
  if (doing_ != Work::NONE || !there_) {
    return;
  }
  hardware_client_->prune_requests_older_than(std::chrono::system_clock::now() - kForgotten);
  hardware_client_->async_send_request(
    std::make_shared<ListHardware::Request>(),
    [this, work = work_](rclcpp::Client<ListHardware>::SharedFuture answer) {
      if (work == work_) {
        seen_ = judge(seen_.state, answer.get()->component);
      }
    });
}

void DeviceHardware::watch()
{
  const bool there = hardware_client_->service_is_ready() &&
                     controllers_client_->service_is_ready() && state_client_->service_is_ready() &&
                     switch_client_->service_is_ready();
  if (there && !there_) {
    there_ = true;
    if (ended_) {
      ended_ = false;
      seen_ = {}; /* another one: what is known is of the one before */
    }
  } else if (!there && there_) {
    there_ = false;
    ended_ = true;
    changing_ = 0; /* its answer does not come any more */
    seen_.problem = absent();
    if (doing_ != Work::NONE) {
      finish(absent());
    }
  }
  if (seen_.state == SwitchState::UNKNOWN) {
    look();
  }
}

std::string DeviceHardware::absent() const
{
  return there_   ? ""
         : ended_ ? "its program (ros2_control_node) ended: start the setup again"
                  : "its controller manager does not answer";
}

/* -- Switching --------------------------------------------------------------------------------- */

void DeviceHardware::ask(SwitchOrder order, Done done)
{
  watch(); /* the services may have been found a moment ago */
  begin(order, std::move(done), false);
}

void DeviceHardware::halt(const std::string & reason)
{
  if (doing_ == Work::START) {
    fail(reason);
  }
}

void DeviceHardware::begin(SwitchOrder order, Done done, bool undo)
{
  if (doing_ != Work::NONE) {
    finish("another request took its place");
  }
  order_ = order;
  done_ = std::move(done);
  undo_ = undo;
  stays_on_.clear();
  doing_ = order == SwitchOrder::OFF             ? Work::OFF
           : order == SwitchOrder::ACTUATORS_OFF ? Work::ACTUATORS_OFF
                                                 : Work::START;
  ++work_;
  changed_ = changing_ != 0; /* what is on its way has to be undone too when this fails */
  if (changing_ == 0) {
    run();
  }
}

void DeviceHardware::run()
{
  if (!there_) {
    finish(absent());
    return;
  }
  hardware_client_->async_send_request(
    std::make_shared<ListHardware::Request>(),
    [this, work = work_](rclcpp::Client<ListHardware>::SharedFuture answer) {
      if (work != work_) {
        return;
      }
      const auto & components = answer.get()->component;
      const auto seen = judge(seen_.state, components);
      if (!undo_) {
        seen_ = seen;
      }
      const auto target = targetOf(order_, seen, power_at_start_);
      if (target == SwitchState::OFF && order_ != SwitchOrder::OFF) {
        finish(order_ == SwitchOrder::ACTUATORS_ON ? "the device is switched off" : "");
        return;
      }
      go(target, components);
    });
}

void DeviceHardware::go(SwitchState target, const Components & components)
{
  listControllers([this, target, components](const Controllers & controllers) {
    if (target == SwitchState::ON) { /* without them nothing goes on */
      for (const auto & name : start_) {
        if (!isLoaded(controllers, name)) {
          fail("its controller " + name + " is not loaded");
          return;
        }
      }
    }
    auto connected = components;
    const auto links = doing_ == Work::START ? openLinks(connected) : std::vector<SwitchStep>{};
    const auto steps = stepsTo(target, connected);
    const auto off = target == SwitchState::ON && links.empty() && steps.empty()
                       ? Names{}
                       : toDeactivate(target, controllers);
    const Next end = [this, target]() {
      if (!stays_on_.empty()) {
        finish(stays_on_ + " cannot be switched off");
        return;
      }
      if (!undo_) {
        seen_ = {target, ""};
      }
      finish("");
    };
    const Next activate = [this, target, end]() {
      if (doing_ != Work::START) {
        end();
        return;
      }
      listControllers([this, target, end](const Controllers & left) {
        switchControllers(toActivate(target, left, start_), true, end);
      });
    };
    /* the link first: ros2_control switches no controller of hardware that is unconfigured */
    change(links, [this, off, steps, activate]() {
      switchControllers(off, false, [this, steps, activate]() { change(steps, activate); });
    });
  });
}

void DeviceHardware::change(std::vector<SwitchStep> steps, const Next & then)
{
  if (steps.empty()) {
    then();
    return;
  }
  const auto name = steps.front().name;
  auto request = std::make_shared<SetState::Request>();
  request->name = name;
  request->target_state.id = steps.front().state;
  steps.erase(steps.begin());
  send<SetState>(
    *state_client_, request, [this, name, steps, then](const SetState::Response & answer) {
      if (!answer.ok && doing_ == Work::START) {
        fail("the hardware '" + name + "' cannot be activated");
        return;
      }
      if (const auto what = "the hardware '" + name + "'";
          !answer.ok && stays_on_.find(what) == std::string::npos) {
        stays_on_ += (stays_on_.empty() ? "" : ", ") + what; /* the others go off all the same */
      }
      change(steps, then);
    });
}

void DeviceHardware::switchControllers(const Names & names, bool on, const Next & then)
{
  if (names.empty()) {
    then();
    return;
  }
  auto request = std::make_shared<Switch::Request>();
  (on ? request->activate_controllers : request->deactivate_controllers) = names;
  request->strictness = on ? Switch::Request::STRICT : Switch::Request::BEST_EFFORT;
  request->activate_asap = true;
  request->timeout = timeout_;
  send<Switch>(*switch_client_, request, [this, on, then](const Switch::Response & answer) {
    const auto problem = std::string("its controllers cannot be ") +
                         (on ? "activated: " : "deactivated: ") + answer.message;
    if (!answer.ok && doing_ == Work::START) {
      fail(problem);
      return;
    }
    if (!answer
           .ok) { /* without its hardware a controller moves nothing: that goes off all the same */
      RCLCPP_WARN(logger_, "%s", problem.c_str());
    }
    then();
  });
}

void DeviceHardware::listControllers(const std::function<void(const Controllers &)> & then)
{
  controllers_client_->async_send_request(
    std::make_shared<ListControllers::Request>(),
    [this, work = work_, then](rclcpp::Client<ListControllers>::SharedFuture answer) {
      if (work == work_) {
        then(answer.get()->controller);
      }
    });
}

template <typename Service>
void DeviceHardware::send(
  rclcpp::Client<Service> & client, const std::shared_ptr<typename Service::Request> & request,
  const std::function<void(const typename Service::Response &)> & then)
{
  changed_ = true;
  changing_ = ++changes_;
  client.async_send_request(
    request, [this, work = work_, change = changing_,
              then](typename rclcpp::Client<Service>::SharedFuture answer) {
      if (change != changing_) {
        return; /* the controller manager was gone in the meantime */
      }
      changing_ = 0;
      if (work == work_) {
        then(*answer.get());
      } else if (doing_ != Work::NONE) {
        run(); /* it waited for this */
      } else {
        look();
      }
    });
}

void DeviceHardware::fail(const std::string & problem)
{
  if (doing_ != Work::START || !changed_) {
    finish(problem);
    return;
  }
  /* the actuators may be on already, or come on in a moment */
  const bool link = order_ == SwitchOrder::ON;
  const auto done = std::exchange(done_, nullptr);
  doing_ = Work::NONE;
  begin(
    link ? SwitchOrder::OFF : SwitchOrder::ACTUATORS_OFF,
    [done, problem](const std::string & again, bool) {
      if (done) {
        done(
          problem + (again.empty() ? "" : ", and switching it off again failed: " + again), true);
      }
    },
    !link);
}

void DeviceHardware::finish(const std::string & problem)
{
  doing_ = Work::NONE;
  ++work_; /* an answer that is still on its way finds nothing to continue */
  const auto done = std::exchange(done_, nullptr);
  if (done) {
    done(problem, changed_);
  }
  look();
}

}  // namespace horus_generator_server
