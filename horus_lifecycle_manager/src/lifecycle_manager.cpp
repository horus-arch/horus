/**
 * @file lifecycle_manager.cpp
 * @brief Implementation of LifecycleManager.
 */

#include "horus_lifecycle_manager/lifecycle_manager.hpp"

#include <algorithm>
#include <chrono>
#include <functional>
#include <future>
#include <sstream>
#include <utility>

#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace horus_lifecycle_manager
{

namespace
{

using State = lifecycle_msgs::msg::State;             /**< for its constants */
using Transition = lifecycle_msgs::msg::Transition;   /**< for its constants */
using Level = diagnostic_msgs::msg::DiagnosticStatus; /**< for its constants */

constexpr std::chrono::seconds kWatch{1}; /**< time between two looks at the nodes */
constexpr std::chrono::milliseconds kSlice{
  50}; /**< longest wait before a look at "the node ends" */
constexpr uint8_t kNoAnswer =
  State::PRIMARY_STATE_UNKNOWN; /**< the state of a node that says nothing */
constexpr char kNoRequest[] =
  "it stopped without a request"; /**< the problem of a node such as a driver that lost its sensor */

/**
 * @brief The name of a state, for people.
 * @param state  A state of lifecycle_msgs/State, or 0.
 * @return Its name.
 */
std::string label(uint8_t state)
{
  switch (state) {
    case State::PRIMARY_STATE_UNCONFIGURED:
      return "unconfigured";
    case State::PRIMARY_STATE_INACTIVE:
      return "inactive";
    case State::PRIMARY_STATE_ACTIVE:
      return "active";
    case State::PRIMARY_STATE_FINALIZED:
      return "shut down";
    case kNoAnswer:
      return "no answer";
    default:
      return "changing";
  }
}

/**
 * @brief Wait for the answer of a service.
 * @param future   The answer to come.
 * @param timeout  Longest wait [s].
 * @param in_vain  Says when no answer can come any more: the wait ends then.
 * @return Whether the answer came.
 */
template <typename FutureT>
bool wait(const FutureT & future, double timeout, const std::function<bool()> & in_vain)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
  while (future.wait_for(kSlice) != std::future_status::ready) {
    if (in_vain() || !rclcpp::ok() || std::chrono::steady_clock::now() > end) {
      return false;
    }
  }
  return true;
}

}  // namespace

LifecycleManager::LifecycleManager(const rclcpp::NodeOptions & options)
: rclcpp::Node("lifecycle_manager", options),
  params_(
    lifecycle_manager::ParamListener(get_node_parameters_interface(), get_logger()).get_params())
{
  for (const auto & given : params_.node_names) {
    Managed node;
    node.name = given.front() == '/' ? given : "/" + given;
    node.change = create_client<ChangeState>(node.name + "/change_state");
    node.get = create_client<GetState>(node.name + "/get_state");
    nodes_.push_back(std::move(node));
  }

  diagnostics_pub_ =
    create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
  stopped_pub_ =
    create_publisher<StoppedNodes>("~/stopped", rclcpp::QoS(1).reliable().transient_local());
  /* The answer is sent later, by the thread that does the steps. */
  manage_srv_ = create_service<Manage>(
    "~/manage_nodes",
    [this](
      std::shared_ptr<rclcpp::Service<Manage>> service, std::shared_ptr<rmw_request_id_t> header,
      std::shared_ptr<Manage::Request> request) {
      askFor(
        {request->command, request->node,
         [service, header](bool success, const std::string & message) {
           Manage::Response response;
           response.success = success;
           response.message = message;
           service->send_response(*header, response);
         }});
    });
  watch_timer_ = create_wall_timer(kWatch, [this]() { watch(); });

  worker_ = std::thread([this]() { work(); });
  if (params_.autostart) {
    askFor({Manage::Request::STARTUP, "", nullptr});
  }
}

LifecycleManager::~LifecycleManager()
{
  ending_ = true;
  wake_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
}

/* -- The steps, on their own thread ------------------------------------------------------------ */

void LifecycleManager::work()
{
  while (!ending_ && rclcpp::ok()) {
    Job job;
    {
      std::unique_lock lock(mutex_);
      busy_ = false;
      wake_.wait_for(lock, kSlice, [this]() { return ending_ || !jobs_.empty(); });
      if (ending_ || jobs_.empty()) {
        continue;
      }
      job = std::move(jobs_.front());
      jobs_.pop_front();
      busy_ = true;
    }
    std::string message;
    const bool success = run(job, message);
    if (!success) {
      RCLCPP_ERROR(get_logger(), "%s", message.c_str());
    }
    if (job.done) {
      job.done(success, message);
    }
  }
}

bool LifecycleManager::run(const Job & job, std::string & message)
{
  std::vector<std::size_t> nodes;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    if (job.node.empty() || nodes_[i].name == job.node) {
      nodes.push_back(i);
    }
  }
  if (nodes.empty() && !job.node.empty()) {
    message = job.node + " is not a node of this manager";
    return false;
  }

  bool success = false;
  switch (job.command) {
    case Manage::Request::STARTUP:
    case Manage::Request::RESUME:
      success = startup(nodes);
      break;
    case Manage::Request::PAUSE:
      success = down(nodes, Wanted::INACTIVE);
      break;
    case Manage::Request::RESET:
      success = down(nodes, Wanted::UNCONFIGURED);
      break;
    case Manage::Request::SHUTDOWN:
      success = down(nodes, Wanted::FINALIZED);
      break;
    default:
      message = "there is no command " + std::to_string(job.command);
      return false;
  }
  if (!success) {
    const std::lock_guard lock(mutex_);
    for (const auto i : nodes) {
      if (!nodes_[i].problem.empty()) {
        message += (message.empty() ? "" : "; ") + nodes_[i].name + ": " + nodes_[i].problem;
      }
    }
  }
  return success;
}

bool LifecycleManager::startup(const std::vector<std::size_t> & nodes)
{
  std::vector<std::size_t> connected;
  want(nodes, Wanted::ACTIVE);
  /* First every node connects, then every node starts. A node that fails is left out. */
  const auto end = deadline();
  for (const auto i : nodes) {
    auto & node = nodes_[i];
    const uint8_t state = ask(node, end);
    if (state == kNoAnswer) {
      note(i, state, "it does not answer");
      const std::lock_guard lock(mutex_);
      node.again = true; /* it may only be late: it is brought up when it appears */
    } else if (state == State::PRIMARY_STATE_UNCONFIGURED) {
      const auto problem =
        change(node, Transition::TRANSITION_CONFIGURE, "it cannot be configured");
      if (problem.empty()) {
        note(i, State::PRIMARY_STATE_INACTIVE, "");
        connected.push_back(i);
      } else {
        const bool stopped = node.problem == kNoRequest;
        note(
          i, ask(node, deadline()),
          stopped ? std::string(kNoRequest) + ", and " + problem : problem);
        const std::lock_guard lock(mutex_);
        node.again = false; /* trying again by itself would fail again: the operator decides */
      }
    } else if (state == State::PRIMARY_STATE_FINALIZED) {
      note(i, state, "it was shut down");
    } else {
      note(i, state, "");
      connected.push_back(i);
    }
  }
  bool all = connected.size() == nodes.size();
  for (const auto i : connected) {
    auto & node = nodes_[i];
    uint8_t state = ask(node, deadline());
    std::string problem = "it cannot be activated";
    if (state == State::PRIMARY_STATE_INACTIVE) {
      problem = change(node, Transition::TRANSITION_ACTIVATE, problem);
      state = problem.empty() ? State::PRIMARY_STATE_ACTIVE : ask(node, deadline());
    }
    if (state == State::PRIMARY_STATE_ACTIVE) {
      note(i, state, "");
      const std::lock_guard lock(mutex_);
      node.again = true; /* when it dies and comes back, it is brought up again */
    } else {
      note(i, state, state == kNoAnswer ? "it does not answer" : problem);
      all = false;
    }
  }
  return all;
}

bool LifecycleManager::down(const std::vector<std::size_t> & nodes, Wanted wanted)
{
  bool all = true;
  want(nodes, wanted);
  const auto end = deadline();
  for (auto it = nodes.rbegin(); it != nodes.rend(); ++it) {
    auto & node = nodes_[*it];
    uint8_t state = ask(node, end);
    std::string problem;
    if (state == State::PRIMARY_STATE_ACTIVE) {
      problem = change(node, Transition::TRANSITION_DEACTIVATE, "it cannot be deactivated");
      state = problem.empty() ? State::PRIMARY_STATE_INACTIVE : state;
    }
    if (wanted != Wanted::INACTIVE && state == State::PRIMARY_STATE_INACTIVE) {
      problem = change(node, Transition::TRANSITION_CLEANUP, "it cannot be cleaned up");
      state = problem.empty() ? State::PRIMARY_STATE_UNCONFIGURED : state;
    }
    if (wanted == Wanted::FINALIZED && state == State::PRIMARY_STATE_UNCONFIGURED) {
      problem =
        change(node, Transition::TRANSITION_UNCONFIGURED_SHUTDOWN, "it cannot be shut down");
      state = problem.empty() ? State::PRIMARY_STATE_FINALIZED : state;
    }
    /* A node that does not answer does nothing, which is what was asked for: no problem. */
    note(*it, state, problem);
    all = all && problem.empty();
  }
  return all;
}

LifecycleManager::Deadline LifecycleManager::deadline() const
{
  return std::chrono::steady_clock::now() +
         std::chrono::duration_cast<std::chrono::steady_clock::duration>(
           std::chrono::duration<double>(params_.service_timeout));
}

uint8_t LifecycleManager::ask(Managed & node, Deadline end)
{
  /* a node that is there is found in the first try, also after the deadline */
  while (!node.get->wait_for_service(kSlice)) {
    if (ending_ || !rclcpp::ok() || std::chrono::steady_clock::now() > end) {
      return kNoAnswer;
    }
  }
  auto future = node.get->async_send_request(std::make_shared<GetState::Request>());
  if (!wait(future, params_.service_timeout, [this]() { return ending_.load(); })) {
    node.get->remove_pending_request(future);
    return kNoAnswer;
  }
  return future.get()->current_state.id;
}

std::string LifecycleManager::change(Managed & node, uint8_t transition, const std::string & failed)
{
  /* the node answered for its state, but this service of it can be seen a little later */
  const auto end = deadline();
  while (!node.change->wait_for_service(kSlice)) {
    if (ending_ || !rclcpp::ok() || std::chrono::steady_clock::now() > end) {
      return failed;
    }
  }
  auto request = std::make_shared<ChangeState::Request>();
  request->transition.id = transition;
  auto future = node.change->async_send_request(request);
  /* A program that dies is started again, and the dead one is seen for some seconds more: there are two then. */
  const std::string service = node.change->get_service_name();
  std::size_t fewest = count_services(service);
  bool ended = false;
  const auto in_vain = [&]() {
    const auto count = count_services(service);
    fewest = std::min(fewest, count);
    ended = count == 0 || count > fewest;
    return ended || ending_;
  };
  if (!wait(future, params_.transition_timeout, in_vain)) {
    node.change->remove_pending_request(future);
    if (ended) {
      return failed + ": its program ended";
    }
    std::ostringstream late;
    late << failed << " within " << params_.transition_timeout << " s (transition_timeout)";
    return late.str();
  }
  return future.get()->success ? "" : failed;
}

void LifecycleManager::note(std::size_t node, uint8_t state, const std::string & problem)
{
  const std::lock_guard lock(mutex_);
  nodes_[node].state = state;
  nodes_[node].problem = problem;
}

void LifecycleManager::want(const std::vector<std::size_t> & nodes, Wanted wanted)
{
  const std::lock_guard lock(mutex_);
  for (const auto i : nodes) {
    nodes_[i].wanted = wanted;
    if (wanted != Wanted::ACTIVE) {
      nodes_[i].again = false; /* it stays down until the operator starts it */
    }
  }
  sayStopped();
}

void LifecycleManager::sayStopped()
{
  StoppedNodes msg;
  msg.header.stamp = now();
  for (const auto & node : nodes_) {
    if (node.wanted != Wanted::ACTIVE && node.wanted != Wanted::NOTHING) {
      msg.nodes.push_back(node.name);
    }
  }
  stopped_pub_->publish(msg);
}

/* -- The callbacks of the node ----------------------------------------------------------------- */

void LifecycleManager::askFor(Job job)
{
  {
    const std::lock_guard lock(mutex_);
    jobs_.push_back(std::move(job));
  }
  wake_.notify_all();
}

void LifecycleManager::watch()
{
  std::vector<std::string> back;
  {
    const std::lock_guard lock(mutex_);
    sayStopped();
    const bool idle = !busy_ && jobs_.empty();
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto & node = nodes_[i];
      /* While a request is done, its thread knows the states better than a look from here. */
      if (!idle) {
        continue;
      }
      /* A node that died may look as if it were there for some seconds: what counts is its answer. */
      if (node.asked || !node.get->service_is_ready()) {
        node.get->prune_pending_requests();
        node.state = kNoAnswer;
      }
      if (!node.get->service_is_ready()) {
        node.asked = false;
        continue;
      }
      node.asked = true;
      node.get->async_send_request(
        std::make_shared<GetState::Request>(),
        [this, i](rclcpp::Client<GetState>::SharedFuture future) {
          const std::lock_guard inner(mutex_);
          nodes_[i].asked = false;
          if (!busy_) {
            const uint8_t state = future.get()->current_state.id;
            if (
              state == State::PRIMARY_STATE_UNCONFIGURED && nodes_[i].state != state &&
              nodes_[i].state != kNoAnswer && nodes_[i].wanted == Wanted::ACTIVE) {
              nodes_[i].problem = kNoRequest;
            }
            nodes_[i].state = state;
          }
        });
      if (
        params_.attempt_respawn_reconnection && node.again && node.wanted == Wanted::ACTIVE &&
        node.state == State::PRIMARY_STATE_UNCONFIGURED) {
        node.again = false;
        back.push_back(node.name);
        RCLCPP_WARN(
          get_logger(), "%s: %s: it is brought up", node.name.c_str(),
          node.problem == kNoRequest ? kNoRequest : "it is there again");
      }
    }
  }
  for (const auto & name : back) {
    askFor({Manage::Request::STARTUP, name, nullptr});
  }
  report();
}

void LifecycleManager::report()
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = get_fully_qualified_name();
  std::size_t active = 0;
  std::string wrong;
  bool stopped = false; /* a node is not active because the operator asked for that */
  {
    const std::lock_guard lock(mutex_);
    for (const auto & node : nodes_) {
      auto & value = status.values.emplace_back();
      value.key = node.name;
      value.value = label(node.state);
      const bool is_active = node.state == State::PRIMARY_STATE_ACTIVE;
      active += is_active ? 1 : 0;
      if (node.wanted != Wanted::ACTIVE) {
        stopped = true;
      } else if (!is_active) {
        const std::string why = !node.problem.empty()     ? node.problem
                                : node.state == kNoAnswer ? "it does not answer"
                                                          : "it is " + label(node.state);
        wrong += (wrong.empty() ? "" : "; ") + node.name + ": " + why;
      }
    }
    const std::string count =
      std::to_string(active) + " of " + std::to_string(nodes_.size()) + " nodes are active";
    if (busy_ || !jobs_.empty()) {
      status.level = Level::WARN;
      status.message = "it works on the nodes: " + count;
    } else if (!wrong.empty()) {
      status.level = Level::ERROR;
      status.message = wrong;
    } else if (stopped) {
      status.level = Level::WARN;
      status.message = count + ", as the operator asked";
    } else {
      status.level = Level::OK;
      status.message = count;
    }
  }
  diagnostic_msgs::msg::DiagnosticArray msg;
  msg.header.stamp = now();
  msg.status.push_back(std::move(status));
  diagnostics_pub_->publish(msg);
}

}  // namespace horus_lifecycle_manager

RCLCPP_COMPONENTS_REGISTER_NODE(horus_lifecycle_manager::LifecycleManager)
