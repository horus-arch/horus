/**
 * @file calibration_host.cpp
 * @brief Implementation of CalibrationHostBase.
 */

#include "horus_calibration_core/calibration_host.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>

#include "horus_calibration_core/calibration_host_parameters.hpp"
#include "horus_common/shutdown.hpp"
#include "lifecycle_msgs/msg/state.hpp"

namespace horus_calibration_core
{

namespace
{

constexpr std::chrono::milliseconds kStep{50}; /**< between two looks while it collects */
constexpr std::chrono::seconds kSayAgain{1};   /**< between two states when nothing changes */
constexpr std::chrono::seconds kSilent{1};     /**< the supervisor is silent after this time */
constexpr std::size_t kSamples{10};            /**< fewer than these are no measurement */

/**
 * @brief The settings of a topic whose last message is kept for who comes later.
 * @return Reliable, and the last message stays.
 */
rclcpp::QoS latched()
{
  return rclcpp::QoS(1).reliable().transient_local();
}

}  // namespace

CalibrationHostBase::CalibrationHostBase(const Node::SharedPtr & node)
: node_(node), logger_(node->get_logger()), context_(node->get_node_base_interface()->get_context())
{
}

CalibrationHostBase::~CalibrationHostBase()
{
  horus_common::awaitShutdown(context_);
}

void CalibrationHostBase::release()
{
  for (auto & entry : entries_) {
    entry.plugin.reset();
  }
}

void CalibrationHostBase::configure()
{
  const auto node = node_.lock();
  const auto params = calibration_host::ParamListener(node).get_params();
  store_ = std::make_unique<CalibrationStorage>(params.data_root);
  max_gap_ = std::chrono::duration<double>(params.max_gap);
  entries_.clear();
  for (const auto & name : params.calibrations) {
    if (!CalibrationStorage::valid(name)) {
      throw std::invalid_argument(
        "calibration '" + name + "': a name has letters, digits, \"_\" and \"-\" only");
    }
    const auto & settings = params.calibrations_map.at(name);
    entries_.push_back(
      {name, settings.type, settings.duration, settings.until_done, false, nullptr, {}});
  }
  rebuild();

  server_ = rclcpp_action::create_server<Calibrate>(
    node, "~/calibrate",
    [this](const auto &, const std::shared_ptr<const Calibrate::Goal> & goal) {
      return accept(*goal);
    },
    [this](const std::shared_ptr<Goal> & goal) {
      /* too late when its results are in use already: it only waits for the node to apply them */
      return kept_ && kept_->goal == goal ? rclcpp_action::CancelResponse::REJECT
                                          : rclcpp_action::CancelResponse::ACCEPT;
    },
    [this](const std::shared_ptr<Goal> & goal) { start(goal); });
  session_sub_ = node->create_subscription<SessionState>(
    "/horus/session/state", latched(), [this](const SessionState & msg) { onSession(msg); });
  supervisor_sub_ = node->create_subscription<SupervisorState>(
    "/horus/supervisor/state", rclcpp::QoS(10),
    [this](const SupervisorState & msg) { onSupervisor(msg); });
  /* Not a publisher of the lifecycle: the state is also said while the node is not active. */
  state_pub_ = rclcpp::create_publisher<CalibrationState>(
    node->get_node_topics_interface(), "/horus/calibrations", latched());
  state_timer_ = node->create_wall_timer(kSayAgain, [this]() { publish(); });
  list_srv_ = node->create_service<ListCalibrations>(
    "~/list_calibrations",
    [this](
      const std::shared_ptr<ListCalibrations::Request> request,
      std::shared_ptr<ListCalibrations::Response> response) { list(*request, *response); });
  load_srv_ = node->create_service<LoadCalibration>(
    "~/load_calibration",
    [this](
      const std::shared_ptr<LoadCalibration::Request> request,
      std::shared_ptr<LoadCalibration::Response> response) { use(*request, *response); });
  finish_srv_ = node->create_service<Trigger>(
    "~/finish",
    [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
      done(*response);
    });
  publish();
}

bool CalibrationHostBase::unit(const std::string & unit)
{
  bool known = true;
  for (std::size_t entry = 0; entry < entries_.size(); ++entry) {
    known = this->unit(unit, entry) && known;
  }
  if (entries_.empty() && named(unit)) { /* nothing to calibrate, but the node still counts it */
    if (std::find(units_.begin(), units_.end(), unit) == units_.end()) {
      units_.push_back(unit);
    }
    return true;
  }
  return !entries_.empty() && known;
}

bool CalibrationHostBase::unit(const std::string & unit, const std::string & calibration)
{
  const std::size_t entry = find(calibration);
  return entry < entries_.size() && this->unit(unit, entry);
}

bool CalibrationHostBase::named(const std::string & unit)
{
  if (CalibrationStorage::valid(unit)) {
    return true;
  }
  if (refused_.insert(unit).second) { /* said once, not with every sample */
    RCLCPP_ERROR(
      logger_, "'%s' cannot be calibrated: a name has letters, digits, \"_\" and \"-\" only",
      unit.c_str());
  }
  return false;
}

bool CalibrationHostBase::unit(const std::string & unit, std::size_t entry)
{
  auto & units = entries_[entry].units;
  if (units.find(unit) != units.end()) {
    return true;
  }
  if (!named(unit)) {
    return false;
  }
  if (std::find(units_.begin(), units_.end(), unit) == units_.end()) {
    units_.push_back(unit);
  }
  units[unit] = Use{};
  load(unit, entry);
  publish();
  return true;
}

void CalibrationHostBase::restarted(const std::string & unit)
{
  starts_.erase(unit);
  if (run_ && run_->seen.count(unit) > 0) {
    stop(unit + ": the sensor started again while it was collected");
  }
  forget(unit);
}

void CalibrationHostBase::started(const std::string & unit, const std::string & start)
{
  auto & known = starts_[unit];
  if (known == start) {
    return;
  }
  const bool other = !known.empty();
  known = start;
  if (other) {
    forget(unit);
  }
  for (std::size_t entry = 0; entry < entries_.size(); ++entry) {
    const auto use = entries_[entry].units.find(unit);
    if (use != entries_[entry].units.end() && !use->second.calibrated) {
      load(unit, entry); /* one that was saved since this start */
    }
  }
  publish();
}

void CalibrationHostBase::forget(const std::string & unit)
{
  for (auto & entry : entries_) {
    const auto use = entry.units.find(unit);
    if (use != entry.units.end() && use->second.calibrated && use->second.until_restart) {
      use->second = Use{};
      changes_.push_back({{entry.name, unit}, YAML::Node()});
      RCLCPP_WARN(
        logger_, "calibration '%s' of '%s' no longer counts: its sensor started again",
        entry.name.c_str(), unit.c_str());
    }
  }
  publish();
}

std::string CalibrationHostBase::against(
  const Entry & entry, const std::string & unit, const YAML::Node & content) const
{
  if (const auto plugin = content["plugin"].as<std::string>(); plugin != entry.type) {
    return "it was made by " + plugin;
  }
  if (!entry.plugin->untilRestart(content["result"])) {
    return "";
  }
  const auto start = starts_.find(unit);
  if (start == starts_.end()) {
    return "it is not known yet whether the sensor started again since then";
  }
  return content["start"].as<std::string>("") == start->second
           ? ""
           : "the sensor started again since then: take the calibration again";
}

std::vector<std::string> CalibrationHostBase::silent(std::chrono::duration<double> longest) const
{
  const auto now = std::chrono::steady_clock::now();
  std::vector<std::string> names;
  for (const auto & [unit, at] : heard_) {
    if (now - at > longest) {
      names.push_back(unit);
    }
  }
  return names;
}

std::size_t CalibrationHostBase::calibrated() const
{
  if (entries_.empty()) {
    return 0;
  }
  return static_cast<std::size_t>(
    std::count_if(units_.begin(), units_.end(), [this](const std::string & unit) {
      return std::all_of(entries_.begin(), entries_.end(), [this, &unit](const Entry & entry) {
        const auto use = entry.units.find(unit);
        /* not one of its units, or one with a result that is applied */
        return use == entry.units.end() ||
               (use->second.calibrated && unapplied_.count({entry.name, unit}) == 0);
      });
    }));
}

std::string CalibrationHostBase::lostLimits() const
{
  std::string text;
  const auto add = [&text](const std::string & what) { text += (text.empty() ? "" : "; ") + what; };
  for (const auto & entry : entries_) {
    for (const auto & [unit, use] : entry.units) {
      if (entry.limits && !use.unusable.empty()) {
        add("the saved limit " + unit + " (" + entry.name + ") cannot be used: " + use.unusable);
      }
    }
  }
  for (const auto & calibration : foreign_) {
    add(subject_ + " has a saved limit that this setup does not use: " + calibration);
  }
  return text;
}

/* -- The action -------------------------------------------------------------------------------- */

std::size_t CalibrationHostBase::find(const std::string & name) const
{
  if (name.empty()) {
    return entries_.size() == 1 ? 0 : entries_.size();
  }
  const auto entry = std::find_if(
    entries_.begin(), entries_.end(), [&name](const Entry & e) { return e.name == name; });
  return static_cast<std::size_t>(entry - entries_.begin());
}

bool CalibrationHostBase::typed(const std::string & name) const
{
  return !fields(name).empty();
}

std::vector<std::string> CalibrationHostBase::fields(const std::string & name) const
{
  const auto entry = find(name);
  return entry < entries_.size() ? entries_[entry].plugin->fields() : std::vector<std::string>{};
}

std::vector<std::string> CalibrationHostBase::numbers(const std::string & name) const
{
  const auto entry = find(name);
  return entry < entries_.size() ? entries_[entry].plugin->numbers() : std::vector<std::string>{};
}

void CalibrationHostBase::limits(const std::string & calibration)
{
  if (const auto entry = find(calibration); entry < entries_.size()) {
    entries_[entry].limits = true;
  }
}

void CalibrationHostBase::unapplied(
  const std::map<Unit, std::string> & units, const std::string & unkept)
{
  if (units != unapplied_ || unkept != unkept_) {
    unapplied_ = units;
    unkept_ = unkept;
    publish();
    reply();
  }
}

rclcpp_action::GoalResponse CalibrationHostBase::accept(const Calibrate::Goal & goal)
{
  const auto node = node_.lock();
  const char * problem = nullptr;
  if (!node || node->get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    problem = "the node is not active";
  } else if (run_ || kept_) {
    problem = "another calibration runs";
  } else if (find(goal.calibration) == entries_.size()) {
    problem = "there is no such calibration";
  } else if (const auto & units = entries_[find(goal.calibration)].units;
             goal.unit.empty() ? units.empty() : units.find(goal.unit) == units.end()) {
    problem = "there is no such unit, or no data arrived yet";
  }
  if (problem != nullptr) {
    RCLCPP_WARN(
      logger_, "calibration '%s' of '%s' refused: %s", goal.calibration.c_str(), goal.unit.c_str(),
      problem);
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void CalibrationHostBase::start(const std::shared_ptr<Goal> & goal)
{
  const auto node = node_.lock();
  const auto & asked = *goal->get_goal();
  auto run = std::make_unique<Run>();
  run->entry = find(asked.calibration);
  run->goal = goal;
  if (!node || run_ || kept_ || run->entry == entries_.size()) {
    /* it changed since the goal was accepted */
    auto result = std::make_shared<Calibrate::Result>();
    result->message = "it could not start";
    goal->abort(result);
    return;
  }
  const auto & entry = entries_[run->entry];
  /* Here and not when the goal is accepted: a goal that is refused there cannot say why. A calibration that a
   * protocol starts as a step waits a moment, for the supervisor to list it. */
  const std::string why = busy(entry.name);
  if (!why.empty() && !entry.plugin->fields().empty()) {
    auto result = std::make_shared<Calibrate::Result>();
    result->message = why;
    RCLCPP_WARN(logger_, "calibration '%s' refused: %s", asked.calibration.c_str(), why.c_str());
    goal->abort(result);
    return;
  }
  if (!entry.plugin->fields().empty()) {
    type(goal, run->entry);
    return;
  }
  if (!asked.values.empty()) {
    auto result = std::make_shared<Calibrate::Result>();
    result->message = "it collects data: it takes no typed values";
    goal->abort(result);
    return;
  }
  run->duration = entry.until_done        ? 0.0
                  : asked.duration > 0.0F ? static_cast<double>(asked.duration)
                                          : entry.duration;
  run->start = std::chrono::steady_clock::now();
  run->waiting = !why.empty();
  if (!run->waiting) {
    begin(*run);
  }
  run_ = std::move(run);
  step_timer_ = node->create_wall_timer(kStep, [this]() { step(); });
}

void CalibrationHostBase::begin(Run & run)
{
  const auto & asked = *run.goal->get_goal();
  const auto & entry = entries_[run.entry];
  for (const auto & unit : asked.unit.empty() ? units_ : std::vector<std::string>{asked.unit}) {
    if (entry.units.find(unit) == entry.units.end()) {
      continue; /* a unit of another calibration of this node */
    }
    entry.plugin->begin(unit);
    run.seen[unit].last = std::chrono::steady_clock::now();
  }
  run.start = std::chrono::steady_clock::now();
  run.waiting = false;
  if (run.duration > 0.0) {
    RCLCPP_INFO(
      logger_, "calibration '%s': collecting for %.1f s", entry.name.c_str(), run.duration);
  } else {
    RCLCPP_INFO(logger_, "calibration '%s': collecting until done", entry.name.c_str());
  }
}

void CalibrationHostBase::step()
{
  if (!run_) {
    step_timer_.reset();
    return;
  }
  if (run_->goal->is_canceling()) {
    auto result = std::make_shared<Calibrate::Result>();
    result->message = "it was cancelled";
    run_->goal->canceled(result);
    run_.reset();
    step_timer_.reset();
    return;
  }
  const double passed =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - run_->start).count();
  if (run_->waiting) {
    const std::string why = busy(entries_[run_->entry].name);
    if (why.empty()) {
      begin(*run_);
    } else if (passed > std::chrono::duration<double>(kSilent).count()) {
      stop(why); /* the protocol did not start it */
    }
    return;
  }
  if (run_->duration <= 0.0 || passed < run_->duration) {
    auto feedback = std::make_shared<Calibrate::Feedback>();
    feedback->progress = run_->duration > 0.0 ? static_cast<float>(passed / run_->duration) : 0.0F;
    horus_common::sendUnlessShutdown(context_, [&]() { run_->goal->publish_feedback(feedback); });
    return;
  }
  finish();
}

void CalibrationHostBase::done(Trigger::Response & response)
{
  if (!run_ || run_->waiting || run_->goal->is_canceling()) { /* step() ends a cancelled one */
    response.message = "no calibration collects";
    return;
  }
  const std::string name = entries_[run_->entry].name;
  finish();
  response.success = true;
  response.message = "calibration '" + name + "' collects no more: its action says how it ended";
}

std::string CalibrationHostBase::Seen::lacks(
  std::chrono::steady_clock::time_point now, std::chrono::duration<double> max_gap) const
{
  if (samples == 0) {
    return "no data arrived";
  }
  const auto gap = std::max(longest, now - last);
  std::ostringstream text;
  if (gap > max_gap) {
    text << "no data for " << std::fixed << std::setprecision(1)
         << std::chrono::duration<double>(gap).count() << " s while it was collected";
  } else if (samples < kSamples) {
    text << "only " << samples << " samples arrived";
  }
  return text.str();
}

void CalibrationHostBase::finish()
{
  const auto run = std::move(run_);
  run_.reset();
  step_timer_.reset();
  auto & entry = entries_[run->entry];
  auto answer = std::make_shared<Calibrate::Result>();

  /* First every result, so that a unit that fails leaves the others as they were. */
  std::map<std::string, Result> results;
  const auto now = std::chrono::steady_clock::now();
  for (const auto & [unit, seen] : run->seen) {
    if (const std::string lacks = seen.lacks(now, max_gap_); !lacks.empty()) {
      answer->message = unit + ": " + lacks;
      break;
    }
    auto result = entry.plugin->finish(unit);
    if (!result.ok) {
      answer->message = unit + ": " + result.summary;
      break;
    }
    results[unit] = std::move(result);
  }
  if (!answer->message.empty()) {
    RCLCPP_WARN(
      logger_, "calibration '%s' failed: %s", entry.name.c_str(), answer->message.c_str());
    run->goal->abort(answer);
    return;
  }

  keep(run->goal, run->entry, results, run->raw);
}

void CalibrationHostBase::type(const std::shared_ptr<Goal> & goal, std::size_t index)
{
  const auto & asked = *goal->get_goal();
  auto & entry = entries_[index];
  const auto fields = entry.plugin->fields();
  std::string problem;
  if (asked.unit.empty()) {
    problem = "typed values are for one unit at a time";
  } else if (asked.values.size() != fields.size()) {
    problem = "it needs one value for each of:";
    for (const auto & field : fields) {
      problem += " " + field;
    }
  } else if (!std::all_of(asked.values.begin(), asked.values.end(), [](double value) {
               return std::isfinite(value);
             })) {
    problem = "a value is not a number";
  }
  Result result;
  if (problem.empty()) {
    result = entry.plugin->type(asked.unit, asked.values);
    if (!result.ok) {
      problem = asked.unit + ": " + result.summary;
    }
  }
  if (!problem.empty()) {
    RCLCPP_WARN(logger_, "calibration '%s' refused: %s", entry.name.c_str(), problem.c_str());
    auto answer = std::make_shared<Calibrate::Result>();
    answer->message = problem;
    goal->abort(answer);
    return;
  }
  keep(goal, index, {{asked.unit, std::move(result)}}, RawMessages());
}

void CalibrationHostBase::keep(
  const std::shared_ptr<Goal> & goal, std::size_t index,
  const std::map<std::string, Result> & results, const RawMessages & raw)
{
  auto & entry = entries_[index];
  auto answer = std::make_shared<Calibrate::Result>();
  std::vector<std::string> units;
  std::vector<std::filesystem::path> raw_files;
  for (const auto & [unit, result] : results) {
    if (!entry.plugin->load(unit, result.data)) {
      answer->message +=
        (answer->message.empty() ? "" : "; ") + unit + ": the result cannot be used";
      continue;
    }
    Use use;
    use.calibrated = true;
    use.until_restart = entry.plugin->untilRestart(result.data);
    if (!subject_.empty()) {
      try {
        const auto node = node_.lock();
        const auto start = starts_.find(unit);
        use.file = store_->save(
          subject_, node ? node->get_fully_qualified_name() : "", entry.name, unit, entry.type,
          result.data, start == starts_.end() ? "" : start->second, entry.limits);
        answer->files.push_back(use.file);
        raw_files.push_back((store_->root() / use.file).replace_extension(".mcap"));
      } catch (const std::exception & e) {
        answer->message += (answer->message.empty() ? "" : "; ") + unit + ": " + e.what();
      }
    }
    entry.units[unit] = use;
    units.push_back(unit);
    changes_.push_back({{entry.name, unit}, result.data});
    answer->summary += (answer->summary.empty() ? "" : "; ") + unit + ": " + result.summary;
  }
  try {
    raw.write(raw_files);
  } catch (const std::exception & e) { /* the result counts all the same */
    RCLCPP_WARN(
      logger_, "calibration '%s': its raw data is not saved: %s", entry.name.c_str(), e.what());
    answer->summary += std::string("; the raw data is not saved: ") + e.what();
  }
  publish();
  kept_ = std::make_unique<Kept>(Kept{goal, answer, entry.name, units});
  reply();
}

void CalibrationHostBase::reply()
{
  if (!kept_) {
    return;
  }
  std::string problem = kept_->answer->message;
  for (const auto & unit : kept_->units) {
    const auto found = unapplied_.find({kept_->calibration, unit});
    if (found == unapplied_.end()) {
      continue;
    }
    if (found->second.empty()) {
      return; /* not known yet */
    }
    problem += (problem.empty() ? "" : "; ") + unit + ": " + found->second;
  }
  const auto kept = std::move(kept_);
  const char * name = kept->calibration.c_str();
  if (!problem.empty()) { /* in use, but not as asked: the operator must know */
    RCLCPP_ERROR(logger_, "calibration '%s': %s", name, problem.c_str());
    kept->answer->message = problem;
    kept->goal->abort(kept->answer);
    return;
  }
  RCLCPP_INFO(
    logger_, "calibration '%s': %s%s", name, kept->answer->summary.c_str(),
    subject_.empty() ? " (not saved: no subject)" : "");
  kept->goal->succeed(kept->answer);
}

void CalibrationHostBase::stop(const std::string & why)
{
  if (kept_) {
    const auto kept = std::move(kept_);
    kept->answer->message = why + " before the result was applied";
    kept->goal->abort(kept->answer);
  }
  if (!run_) {
    return;
  }
  auto result = std::make_shared<Calibrate::Result>();
  result->message = why;
  run_->goal->abort(result);
  run_.reset();
  step_timer_.reset();
}

void CalibrationHostBase::onSupervisor(const SupervisorState & msg)
{
  protocol_ = msg.mode == SupervisorState::MODE_RUN || msg.mode == SupervisorState::MODE_RECOVERY;
  heard_at_ = std::chrono::steady_clock::now();
  started_.clear();
  const auto node = node_.lock();
  const std::string mine = node ? std::string(node->get_fully_qualified_name()) + "/" : "";
  for (const auto & name : msg.calibrating) {
    if (!mine.empty() && name.rfind(mine, 0) == 0) {
      started_.insert(name.substr(mine.size()));
    }
  }
  if (run_ && !run_->waiting) {
    if (const std::string why = busy(entries_[run_->entry].name); !why.empty()) {
      stop(
        why); /* a calibration that collects gives no result during a protocol that did not start it */
    }
  }
  follow();
}

std::string CalibrationHostBase::busy(const std::string & calibration) const
{
  const bool speaks = std::chrono::steady_clock::now() - heard_at_ < kSilent;
  if (!speaks || !protocol_ || (!calibration.empty() && started_.count(calibration) > 0)) {
    return "";
  }
  return "a protocol runs: nothing is calibrated until it ends";
}

/* -- The subject and the files ----------------------------------------------------------------- */

void CalibrationHostBase::onSession(const SessionState & msg)
{
  std::string subject = msg.subject;
  if (!subject.empty() && !CalibrationStorage::valid(subject)) {
    RCLCPP_ERROR_ONCE(logger_, "subject '%s' cannot name a folder: it is ignored", subject.c_str());
    subject.clear();
  }
  if (followed_ && subject != asked_ && subject != subject_ && !busy().empty()) {
    RCLCPP_WARN(
      logger_, "the session says subject '%s' while a protocol runs: it is followed when it ends",
      subject.c_str());
  }
  asked_ = subject;
  follow();
}

void CalibrationHostBase::follow()
{
  if (asked_ == subject_) {
    followed_ = true;
    return;
  }
  if (followed_ && !busy().empty()) {
    return;
  }
  stop("the subject changed");
  subject_ = asked_;
  try {
    rebuild(); /* nothing of the subject before may stay in use */
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "the calibrations could not be made again: %s", e.what());
  }
  for (std::size_t entry = 0; entry < entries_.size(); ++entry) {
    for (const auto & unit : units_) {
      if (entries_[entry].units.find(unit) != entries_[entry].units.end()) {
        load(unit, entry);
      }
    }
  }
  foreign_.clear();
  if (const auto node = node_.lock(); node && !subject_.empty()) {
    for (const auto & name : store_->limits(subject_, node->get_fully_qualified_name())) {
      if (find(name) == entries_.size()) {
        foreign_.push_back(name);
      }
    }
  }
  RCLCPP_INFO(
    logger_, "subject '%s': %zu of %zu units calibrated from files", subject_.c_str(), calibrated(),
    units_.size());
  followed_ = true;
  if (changes_.empty() && listener_) {
    listener_(
      {}); /* before the new name is said: the node may keep more of a subject than results */
  }
  publish();
}

void CalibrationHostBase::rebuild()
{
  const auto node = node_.lock();
  clear();
  for (auto & entry : entries_) {
    entry.plugin = create(entry.type);
    entry.plugin->configure(node, entry.name);
    for (auto & [unit, use] : entry.units) {
      if (use.calibrated) {
        changes_.push_back({{entry.name, unit}, YAML::Node()});
      }
      use = Use{};
    }
  }
}

void CalibrationHostBase::load(const std::string & unit, std::size_t index)
{
  const auto node = node_.lock();
  if (subject_.empty() || !node) {
    return;
  }
  {
    auto & entry = entries_[index];
    const auto file = store_->used(subject_, node->get_fully_qualified_name(), entry.name, unit);
    if (!file) {
      return;
    }
    try {
      const auto content = store_->read(*file);
      const YAML::Node result = content["result"];
      if (const auto why = against(entry, unit, content); !why.empty()) {
        throw std::runtime_error(why);
      }
      if (!entry.plugin->load(unit, result)) {
        throw std::runtime_error("its result cannot be used");
      }
      entry.units[unit] = Use{true, entry.plugin->untilRestart(result), *file, ""};
      changes_.push_back({{entry.name, unit}, result});
    } catch (const std::exception & e) {
      entry.units[unit].unusable = e.what();
      RCLCPP_WARN(logger_, "%s is not used: %s", file->c_str(), e.what());
    }
  }
}

void CalibrationHostBase::list(
  const ListCalibrations::Request & request, ListCalibrations::Response & response)
{
  const auto node = node_.lock();
  const std::size_t entry = find(request.calibration);
  if (!node || entry == entries_.size()) {
    response.message = "there is no such calibration";
    return;
  }
  if (subject_.empty()) {
    response.message = "no subject is selected: nothing is saved";
    return;
  }
  const auto unit = entries_[entry].units.find(request.unit);
  if (unit != entries_[entry].units.end()) {
    response.in_use = unit->second.file;
  }
  for (const auto & file : store_->files(
         subject_, node->get_fully_qualified_name(), entries_[entry].name, request.unit)) {
    try {
      const auto content = store_->read(file);
      YAML::Node result = content["result"];
      result.SetStyle(YAML::EmitterStyle::Flow); /* in one line: the file has one for each value */
      YAML::Emitter text;
      text << result;
      response.files.push_back(file);
      response.times.push_back(content["time"].as<std::string>());
      response.results.push_back(text.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(logger_, "%s is not listed: %s", file.c_str(), e.what());
    }
  }
}

void CalibrationHostBase::use(
  const LoadCalibration::Request & request, LoadCalibration::Response & response)
{
  const auto node = node_.lock();
  const std::size_t index = find(request.calibration);
  if (!node || index == entries_.size()) {
    response.message = "there is no such calibration";
    return;
  }
  auto & entry = entries_[index];
  const auto files =
    store_->files(subject_, node->get_fully_qualified_name(), entry.name, request.unit);
  if (run_ || kept_) {
    response.message = "a calibration runs";
  } else if (subject_.empty()) {
    response.message = "no subject is selected";
  } else if (entry.units.find(request.unit) == entry.units.end()) {
    response.message = "there is no such unit, or no data arrived yet";
  } else if (std::find(files.begin(), files.end(), request.file) == files.end()) {
    response.message = "it is not a file of this unit";
  } else if (const std::string why = busy(); !why.empty()) {
    response.message = why;
  } else {
    try {
      const auto content = store_->read(request.file);
      const YAML::Node result = content["result"];
      if (const auto other = against(entry, request.unit, content); !other.empty()) {
        throw std::runtime_error(other);
      }
      /* First the file: when it cannot be written, nothing changed yet. */
      const auto before =
        store_->used(subject_, node->get_fully_qualified_name(), entry.name, request.unit);
      store_->choose(request.file);
      if (!entry.plugin->load(request.unit, result)) {
        if (before) {
          store_->choose(*before);
        }
        throw std::runtime_error("its result cannot be used");
      }
      entry.units[request.unit] = Use{true, entry.plugin->untilRestart(result), request.file, ""};
      changes_.push_back({{entry.name, request.unit}, result});
      RCLCPP_INFO(
        logger_, "calibration '%s' of '%s': %s is used again", entry.name.c_str(),
        request.unit.c_str(), request.file.c_str());
      publish();
    } catch (const std::exception & e) {
      response.message = e.what();
    }
  }
  response.success = response.message.empty();
}

void CalibrationHostBase::publish()
{
  if (const auto changes = std::exchange(changes_, {}); !changes.empty() && listener_) {
    listener_(changes);
  }
  const auto node = node_.lock();
  if (!node || !state_pub_) {
    return;
  }
  CalibrationState msg;
  msg.header.stamp = node->now();
  msg.node = node->get_fully_qualified_name();
  msg.subject = subject_;
  msg.unkept = unkept_;
  for (const auto & entry : entries_) {
    msg.names.push_back(entry.name);
    for (const auto & unit : units_) {
      const auto found = entry.units.find(unit);
      if (found == entry.units.end()) {
        continue; /* a unit of another calibration of this node */
      }
      const auto & use = found->second;
      horus_msgs::msg::Calibration one;
      one.calibration = entry.name;
      one.unit = unit;
      /* A limit that is not applied is there all the same: it is not one that was never measured. */
      const bool applied = unapplied_.count({entry.name, unit}) == 0 && use.unusable.empty();
      one.limits = entry.limits;
      one.applied = applied || !entry.limits;
      one.calibrated = use.calibrated && (applied || entry.limits);
      one.file = use.file;
      one.until_done = entry.until_done;
      one.fields = entry.plugin->fields();
      if (use.calibrated) {
        one.values = entry.plugin->typed(unit);
      }
      msg.calibrations.push_back(one);
    }
  }
  state_pub_->publish(msg);
}

}  // namespace horus_calibration_core
