/**
 * @file behavior_controllers.cpp
 * @brief Implementation of BehaviorControllers.
 */

#include "horus_generator_server/behavior_controllers.hpp"

#include <algorithm>
#include <memory>
#include <utility>

#include "horus_generator_server/controller_chain.hpp"

namespace horus_generator_server
{

namespace
{
constexpr double kPatience = 2.0 / 3.0; /**< share of the longest time that the manager gets */
constexpr std::chrono::milliseconds kSettle{50}; /**< for the safety controller to see an end */
constexpr std::chrono::milliseconds kCheck{10};  /**< between two checks of a request */
}  // namespace

BehaviorControllers::BehaviorControllers(
  rclcpp_lifecycle::LifecycleNode & node, std::vector<std::string> managed, double timeout,
  std::function<void()> listed)
: managed_(std::move(managed)),
  timeout_(timeout),
  on_list_(std::move(listed)),
  list_client_(node.create_client<ListControllers>("controller_manager/list_controllers")),
  switch_client_(node.create_client<SwitchController>("controller_manager/switch_controller")),
  writers_client_(node.create_client<ListControllers>("controller_manager/list_controllers")),
  timer_(node.create_wall_timer(kCheck, [this]() {
    check();
    askList();
  }))
{
}

/* -- Switching --------------------------------------------------------------------------------- */

void BehaviorControllers::use(std::vector<std::string> wanted, Done done)
{
  next_ = Request{++requests_, std::move(wanted), std::move(done), {}, false};
  if (!request_ || !request_->sent) {
    run(); /* a request that was not asked yet is replaced: an end and a start do not switch twice */
  }
}

void BehaviorControllers::forget()
{
  request_.reset();
  next_.reset();
  list_client_->prune_pending_requests();
  switch_client_->prune_pending_requests();
}

void BehaviorControllers::run()
{
  request_ = std::move(next_);
  next_.reset();
  request_->queued = std::chrono::steady_clock::now();
  ask();
}

void BehaviorControllers::ask()
{
  if (std::chrono::steady_clock::now() - ended_at_ < kSettle) {
    return; /* the restart of the safety controller would interrupt a movement that it did not see end */
  }
  if (!list_client_->service_is_ready() || !switch_client_->service_is_ready()) {
    return; /* not found yet, for example just after start */
  }
  request_->sent = true;
  const auto id = request_->id;
  list_client_->async_send_request(
    std::make_shared<ListControllers::Request>(),
    [this, id](rclcpp::Client<ListControllers>::SharedFuture answer) {
      if (!request_ || request_->id != id) {
        return; /* it took too long */
      }
      std::unordered_map<std::string, std::string> states;
      for (const auto & controller : answer.get()->controller) {
        states[controller.name] = controller.state;
      }
      auto request = std::make_shared<SwitchController::Request>();
      for (const auto & name : managed_) {
        const auto & wanted = request_->wanted;
        const bool on = std::find(wanted.begin(), wanted.end(), name) != wanted.end();
        const auto state = states.find(name);
        if (state == states.end()) {
          if (on) {
            finish("the controller " + name + " is not loaded");
            return;
          }
        } else if (on && state->second != "active") {
          request->activate_controllers.push_back(name);
        } else if (!on && state->second == "active") {
          request->deactivate_controllers.push_back(name);
        }
      }
      if (request->activate_controllers.empty() && request->deactivate_controllers.empty()) {
        finish("");
        return;
      }
      request->strictness = SwitchController::Request::STRICT;
      request->activate_asap = true;
      /* a little less than here: so its answer, with the reason, is heard */
      request->timeout = rclcpp::Duration::from_seconds(kPatience * timeout_.count());
      switch_client_->async_send_request(
        request, [this, id](rclcpp::Client<SwitchController>::SharedFuture switched) {
          if (!request_ || request_->id != id) {
            return;
          }
          const auto & response = *switched.get();
          finish(
            response.ok ? ""
                        : "the controllers could not be switched: " +
                            (response.message.empty() ? std::string("refused") : response.message));
        });
    });
}

void BehaviorControllers::check()
{
  if (request_ && !request_->sent) {
    ask();
  }
  if (request_ && std::chrono::steady_clock::now() - request_->queued > timeout_) {
    finish(
      request_->sent ? "the controller manager did not switch the controllers in time"
                     : "the controller manager of the device does not answer");
  }
}

void BehaviorControllers::finish(const std::string & problem)
{
  const auto done = std::move(request_->done);
  const bool last = !next_;
  request_.reset();
  /* an answer that comes late finds nothing to answer */
  list_client_->prune_pending_requests();
  switch_client_->prune_pending_requests();
  if (last && done) {
    done(problem);
  }
  if (next_ && !request_) {
    run();
  }
}

/* -- Watching ---------------------------------------------------------------------------------- */

void BehaviorControllers::refresh()
{
  list_again_ = true;
  askList();
}

void BehaviorControllers::askList()
{
  if (listing_) {
    if (std::chrono::steady_clock::now() - listed_ < timeout_) {
      return;
    }
    /* no answer: ask again */
    writers_client_->prune_pending_requests();
    listing_ = false;
    list_again_ = true;
  }
  if (!list_again_ || !writers_client_->service_is_ready()) {
    return;
  }
  list_again_ = false;
  listing_ = true;
  listed_ = std::chrono::steady_clock::now();
  const auto id = ++lists_;
  writers_client_->async_send_request(
    std::make_shared<ListControllers::Request>(),
    [this, id](rclcpp::Client<ListControllers>::SharedFuture answer) {
      if (!listing_ || id != lists_) {
        return; /* it came too late, and was asked again */
      }
      listing_ = false;
      takes_.clear();
      loaded_.clear();
      for (const auto & controller : answer.get()->controller) {
        takes_[controller.name] = controller.reference_interfaces;
        if (controller.state == "inactive" || controller.state == "active") {
          loaded_.insert(controller.name);
        }
      }
      writers_ = activeWriters(answer.get()->controller, kSafetyController);
      writers_from_ = id;
      on_list_();
      askList(); /* when something changed in the meantime */
    });
}

std::string BehaviorControllers::unnamedWriter(const std::vector<std::string> & named) const
{
  if (!writers_) {
    return "";
  }
  for (const auto & writer : *writers_) {
    if (std::find(named.begin(), named.end(), writer) == named.end()) {
      return writer;
    }
  }
  return "";
}

std::vector<std::string> BehaviorControllers::takes(const std::string & controller) const
{
  const auto found = takes_.find(controller);
  return found == takes_.end() ? std::vector<std::string>{} : found->second;
}

}  // namespace horus_generator_server
