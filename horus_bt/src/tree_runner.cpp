/**
 * @file tree_runner.cpp
 * @brief Implementation of TreeRunner.
 */

#include "horus_bt/tree_runner.hpp"

#include <tinyxml2.h>

#include <chrono>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>

namespace horus_bt
{

namespace
{
constexpr std::chrono::milliseconds kPeriod{20}; /**< between two ticks */

/**
 * @brief Halt a tree, so that its leaves cancel what they asked for.
 * @param tree  The tree.
 */
void stop(BT::Tree & tree)
{
  try {
    tree.haltTree();
    /* NOLINTNEXTLINE(bugprone-empty-catch): ROS shuts down, nobody is left to ask */
  } catch (const std::exception &) {
  }
}

/**
 * @brief Refuse two trees of the same name: the later one would take the place of the other in every protocol.
 * @param files  XML files that can be read.
 * @throws std::invalid_argument with the name and both files.
 */
void checkNames(const std::vector<std::string> & files)
{
  std::map<std::string, std::string> file_of;
  for (const auto & file : files) {
    tinyxml2::XMLDocument document;
    document.LoadFile(file.c_str());
    const auto * root = document.RootElement();
    const auto * tree = root != nullptr ? root->FirstChildElement("BehaviorTree") : nullptr;
    for (; tree != nullptr; tree = tree->NextSiblingElement("BehaviorTree")) {
      const char * name = tree->Attribute("ID");
      if (name == nullptr) {
        continue;
      }
      if (const auto [first, added] = file_of.emplace(name, file); !added) {
        throw std::invalid_argument(
          std::string("the tree '") + name + "' is in " + first->second + " and again in " + file);
      }
    }
  }
}
}  // namespace

TreeRunner::TreeRunner(
  std::shared_ptr<Context> context, const std::vector<std::string> & plugins,
  const std::vector<std::string> & files)
: context_(std::move(context))
{
  factory_.registerFromPlugin("libhorus_bt_leaves.so");
  for (const auto & plugin : plugins) {
    factory_.registerFromPlugin("lib" + plugin + ".so");
  }
  for (const auto & file : files) {
    factory_.registerBehaviorTreeFromFile(file);
  }
  checkNames(files);
  thread_ = std::thread([this]() { loop(); });
}

TreeRunner::~TreeRunner()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    quit_ = true;
  }
  changed_.notify_all();
  thread_.join();
}

BT::Tree TreeRunner::build(const std::string & tree)
{
  const auto blackboard = BT::Blackboard::create();
  blackboard->set("context", context_);
  return factory_.createTree(tree, blackboard);
}

Uses TreeRunner::uses(const std::string & tree)
{
  const BT::Tree built = build(tree);
  const auto & known = context_->devices;
  std::set<std::string> names;
  Uses used;
  built.applyVisitor([this, &known, &names, &used](const BT::TreeNode * node) {
    /* what a step writes, empty when it does not or when it takes it from the blackboard */
    const auto written = [node](const char * port) {
      const auto found = node->config().input_ports.find(port);
      const bool given = found != node->config().input_ports.end();
      return given && !BT::TreeNode::isBlackboardPointer(found->second) ? found->second : "";
    };
    if (!written("node").empty() && !written("calibration").empty()) {
      used.calibrations.push_back(written("node") + "/" + written("calibration"));
    }
    if (const auto behavior = written("behavior"); !behavior.empty()) {
      const auto device = known.size() == 1 ? known.begin()->first : written("device");
      if (!device.empty()) {
        used.behaviors.emplace_back(device, behavior);
      }
    }
    const auto manifest = factory_.manifests().find(node->registrationName());
    if (
      manifest == factory_.manifests().end() || manifest->second.ports.count("device") == 0 ||
      manifest->second.type == BT::NodeType::CONDITION) {
      return; /* a step that moves no device: a condition only looks at it */
    }
    const auto & ports = node->config().input_ports;
    const auto port = ports.find("device");
    if (port == ports.end()) {
      if (known.size() != 1) {
        throw std::invalid_argument(
          node->registrationName() + " needs device=\"...\": there is not exactly one");
      }
      names.insert(known.begin()->first);
    } else if (BT::TreeNode::isBlackboardPointer(port->second)) {
      for (const auto & device : known) {
        names.insert(device.first);
      }
    } else if (known.count(port->second) == 0) {
      throw std::invalid_argument("there is no device " + port->second);
    } else {
      names.insert(port->second);
    }
  });
  used.devices.assign(names.begin(), names.end());
  return used;
}

void TreeRunner::start(const std::string & tree, Done done)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    next_ = Request{tree, std::move(done)};
    halt_ = true;
  }
  changed_.notify_all();
}

void TreeRunner::halt()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    next_.reset();
    halt_ = true;
  }
  changed_.notify_all();
}

void TreeRunner::loop()
{
  std::unique_ptr<BT::Tree> tree;
  Done done;
  auto tick = std::chrono::steady_clock::now();
  while (true) {
    std::optional<Request> request;
    bool halt = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      const auto asked = [this]() { return quit_ || halt_; };
      if (tree) {
        changed_.wait_until(lock, tick, asked);
      } else {
        changed_.wait(lock, asked);
      }
      halt = std::exchange(halt_, false) || quit_;
      request = std::exchange(next_, std::nullopt);
      if (quit_) {
        request.reset();
      }
    }
    if (halt && tree) {
      stop(*tree);
      tree.reset();
    }
    if (halt && !request) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (quit_) {
        return;
      }
      continue;
    }

    std::string problem;
    auto status = BT::NodeStatus::FAILURE;
    try {
      if (request) {
        done = std::move(request->done);
        context_->problem.clear();
        tree = std::make_unique<BT::Tree>(build(request->tree));
      }
      /* exactly once: with tickOnce() a step that is retried is asked again and again without a pause, and nothing
       * can halt the tree meanwhile */
      status = tree->tickExactlyOnce();
    } catch (const std::exception & e) {
      problem = e.what();
      status = BT::NodeStatus::FAILURE;
    }
    tick = std::chrono::steady_clock::now() + kPeriod;
    if (status == BT::NodeStatus::RUNNING) {
      continue;
    }
    if (tree) {
      stop(*tree);
      tree.reset();
    }
    const bool succeeded = status == BT::NodeStatus::SUCCESS;
    if (!succeeded && problem.empty()) {
      problem = context_->problem.empty() ? "a step of the tree failed" : context_->problem;
    }
    std::exchange(done, nullptr)(succeeded, problem);
  }
}

}  // namespace horus_bt
