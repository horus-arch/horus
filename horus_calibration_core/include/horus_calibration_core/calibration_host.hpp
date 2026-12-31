/**
 * @file calibration_host.hpp
 * @brief What a node needs to run calibrations: it loads them, collects, saves, loads and applies.
 *
 * A node owns one Host. It tells it the units that it sees, gives it every sample, and uses the corrected
 * sample. The host does the rest:
 *
 * - it reads `calibrations` and loads the plugin of each one;
 * - it offers the action `~/calibrate`, which collects for some time, or until the operator says that it is done
 *   (`~/finish`), and then asks the plugin for the result;
 * - for a calibration of typed values, the same action takes the values of the goal and collects nothing;
 * - it follows the subject of the session: a result is saved for the subject, and when the subject changes, the
 *   calibrations are made again and the newest files of the new subject are loaded;
 * - next to a saved result it writes the raw messages that the calibration used, when the node gives them;
 * - it says on `/horus/calibrations` which file each unit uses;
 * - it changes nothing while a protocol runs (`RUN`, `RECOVERY` of the supervisor): no calibration starts, one
 *   that collects ends without a result, and no saved result is used again. A result changes what the data say,
 *   and the data of a trial must not change in its middle. The one exception is a calibration that the protocol
 *   starts itself, as a step: the supervisor lists it in `calibrating` while that step runs.
 *
 * Every callback of the host runs in the default callback group of the node, and the node must call add() and
 * apply() from that group too. So one runs after the other and nothing is locked.
 */

#ifndef HORUS_CALIBRATION_CORE__CALIBRATION_HOST_HPP_
#define HORUS_CALIBRATION_CORE__CALIBRATION_HOST_HPP_

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "horus_calibration_core/calibration.hpp"
#include "horus_calibration_core/calibration_storage.hpp"
#include "horus_calibration_core/raw_messages.hpp"
#include "horus_msgs/action/calibrate.hpp"
#include "horus_msgs/msg/calibration_state.hpp"
#include "horus_msgs/msg/session_state.hpp"
#include "horus_msgs/msg/supervisor_state.hpp"
#include "horus_msgs/srv/list_calibrations.hpp"
#include "horus_msgs/srv/load_calibration.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rosidl_runtime_cpp/traits.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace horus_calibration_core
{

/** @brief The part of the host that does not depend on the kind of sample. */
class CalibrationHostBase
{
public:
  using Node = rclcpp_lifecycle::LifecycleNode; /**< the node that owns a host */

  /**
   * @brief Remember the node. Nothing is read or created yet.
   * @param node  The node that owns this host.
   */
  explicit CalibrationHostBase(const Node::SharedPtr & node);

  /** @brief Wait for a shutdown that has begun, before the action goes (see horus_common/shutdown.hpp). */
  virtual ~CalibrationHostBase();

  /**
   * @brief Read the settings, load every calibration, and offer the action. To call when the node is configured.
   * @throws std::exception with the reason when a setting is wrong or a plugin cannot be loaded.
   */
  void configure();

  /**
   * @brief Make a unit known to every calibration of the node. The newest file of the subject is loaded for
   *        it. To call when the node sees it.
   * @param unit  Its name. It names a folder, so it has letters, digits, "_" and "-" only.
   * @return False when the name cannot be used: the unit is then never calibrated.
   */
  bool unit(const std::string & unit);

  /**
   * @brief Make a unit known to one calibration only. For a node whose calibrations handle different things,
   *        such as the torques of the joints and the force of a sensor.
   * @param unit         Its name, as above.
   * @param calibration  Name of the calibration that handles it.
   * @return False when the name cannot be used, or the node has no such calibration.
   */
  bool unit(const std::string & unit, const std::string & calibration);

  /**
   * @brief End the calibration that collects, without a result. One that waits for its results to be applied fails
   *        with this reason, and they stay in use. To call when the node is deactivated.
   * @param why  For the one who asked for it.
   */
  void stop(const std::string & why);

  /** @brief One unit of one calibration: the names of both. */
  using Unit = std::pair<std::string, std::string>;

  /** @brief The result that a unit uses changed. */
  struct Change
  {
    Unit unit;         /**< the calibration and its unit */
    YAML::Node result; /**< in use from now on; null when the unit has none any more */
  };

  /**
   * @brief Called when results changed, once for all that changed together, such as the units of one calibration, and
   *        when the subject changed.
   * @param changes  In the order in which they happened: for a unit that is there twice the last one counts. Empty for
   *                 another subject whose results are none, as those before.
   */
  using Listener = std::function<void(const std::vector<Change> & changes)>;

  /**
   * @brief Tell the node about every result that comes into use or goes out of it, typed values too. For a
   *        node that applies its results somewhere else than in apply(), or uses a typed value as a limit.
   * @param listener  Called from the callback group of the host.
   */
  void listen(Listener listener) { listener_ = std::move(listener); }

  /**
   * @brief Say that the results of a calibration are limits of the subject, which a controller keeps. To call before
   *        its units are known.
   * @param calibration  Its name.
   */
  void limits(const std::string & calibration);

  /**
   * @brief Say what is not applied where the node applies its results, such as in a controller. The action of a
   *        calibration ends only when each of its results is applied, or cannot be. A unit that is not applied counts
   *        as not calibrated; one of a calibration of limits as not applied, also when it has no result.
   * @param units   Why each one is not applied, for people; empty while the answer is awaited. The others are applied.
   * @param unkept  Why the controller does not have the limits of the body of the subject; empty when it has them, or
   *                when there are none.
   */
  void unapplied(const std::map<Unit, std::string> & units, const std::string & unkept = "");

  /**
   * @brief Give a message of the sensor as it arrived. It is kept only while a calibration collects, and written next
   *        to each result of it that is saved.
   * @tparam MessageT  Its type.
   * @param topic    The topic that it came from.
   * @param message  The message.
   */
  template <class MessageT>
  void raw(const std::string & topic, const MessageT & message)
  {
    const auto node = node_.lock();
    if (!node || !run_ || run_->waiting) {
      return;
    }
    const auto copy = std::make_shared<rclcpp::SerializedMessage>();
    rclcpp::Serialization<MessageT>().serialize_message(&message, copy.get());
    run_->raw.add(topic, rosidl_generator_traits::name<MessageT>(), copy, node->now());
  }

  /**
   * @brief Why nothing may change now.
   * @param calibration  A calibration that would change something, if it is one: the protocol may have started it.
   * @return The reason while a protocol runs, unless the protocol started that calibration, else empty. A
   *         supervisor that is silent forbids nothing.
   */
  [[nodiscard]] std::string busy(const std::string & calibration = "") const;

  /**
   * @brief Whether the node has no calibration at all in its settings.
   * @return True when `calibrations` is empty.
   */
  [[nodiscard]] bool empty() const { return entries_.empty(); }

  /**
   * @brief Note that a unit gave usable data now.
   * @param unit  Its name.
   */
  void heard(const std::string & unit) { heard_[unit] = std::chrono::steady_clock::now(); }

  /**
   * @brief The sensor of a unit started again: another program or another connection sends its data from now on. A
   *        result that counts only until then goes out of use, and a calibration that collects the unit ends.
   * @param unit  Its name.
   */
  void restarted(const std::string & unit);

  /**
   * @brief Say which start of its sensor the data of a unit is from. It is kept with a result, so that a result that
   *        counts only until the next start is found again after the node of the host started again, and not used
   *        after the sensor did.
   * @param unit   Its name.
   * @param start  A name of that start, the same for whoever asks, and never used for another one.
   */
  void started(const std::string & unit, const std::string & start);

  /**
   * @brief The units that gave usable data before, and give none any more: one electrode or one sensor that failed
   *        while the others go on.
   * @param longest  How long a unit may be silent.
   * @return Their names, sorted.
   */
  [[nodiscard]] std::vector<std::string> silent(std::chrono::duration<double> longest) const;

  /**
   * @brief Whether the node knows whose results it uses: the session said the subject, or that there is none.
   * @return False from a start until then.
   */
  [[nodiscard]] bool followed() const { return followed_; }

  /**
   * @brief Whose results are in use.
   * @return The subject, empty for nobody.
   */
  [[nodiscard]] const std::string & subject() const { return subject_; }

  /**
   * @brief How many units are known.
   * @return Their number.
   */
  [[nodiscard]] std::size_t units() const { return units_.size(); }

  /**
   * @brief How many units have a result of every calibration.
   * @return Their number.
   */
  [[nodiscard]] std::size_t calibrated() const;

  /**
   * @brief Say which saved limits of the subject do not count: their file cannot be used, or the settings of this
   *        node do not have their calibration.
   * @return Text for people, empty when all count.
   */
  [[nodiscard]] std::string lostLimits() const;

  /**
   * @brief Whether a calibration takes values that the operator types, and so collects and corrects nothing.
   * @param name  From the settings.
   * @return True when its plugin names the values that it takes.
   */
  [[nodiscard]] bool typed(const std::string & name) const;

  /**
   * @brief The values that the operator types for a calibration.
   * @param name  From the settings.
   * @return Their names; empty for a calibration that collects, or one that does not exist.
   */
  [[nodiscard]] std::vector<std::string> fields(const std::string & name) const;

  /**
   * @brief The numbers of a result of a calibration.
   * @param name  From the settings.
   * @return Their names in the data of a result; empty for one that does not exist.
   */
  [[nodiscard]] std::vector<std::string> numbers(const std::string & name) const;

protected:
  /** @brief Let go of the plugin of every calibration. For the destructor of the host that loaded them. */
  void release();

  /** @brief Drop every calibration that create() made. */
  virtual void clear() = 0;

  /**
   * @brief Load one calibration. They are asked for in the order of the settings.
   * @param type  Name of its plugin.
   * @return The calibration.
   * @throws std::exception when there is no such plugin.
   */
  virtual std::shared_ptr<CalibrationBase> create(const std::string & type) = 0;

  /**
   * @brief Find a calibration by its name.
   * @param name  From the settings. Empty stands for the only one, when the node has one.
   * @return Its place in the order of the settings, or the number of calibrations when there is none.
   */
  [[nodiscard]] std::size_t find(const std::string & name) const;

  /**
   * @brief Whether a unit has a result of a calibration that counts now.
   * @param calibration  Place of the calibration.
   * @param unit         The unit.
   * @return False also for one that went out of use, which its plugin may still have.
   */
  [[nodiscard]] bool inUse(std::size_t calibration, const std::string & unit) const
  {
    const auto & units = entries_[calibration].units;
    const auto use = units.find(unit);
    return use != units.end() && use->second.calibrated;
  }

  /**
   * @brief Whether a sample of this unit is collected now, by this calibration. It counts the sample when it
   *        is.
   * @param calibration  Place of the calibration that the sample is for.
   * @param unit         The unit.
   * @return True when that calibration runs and wants the unit.
   */
  bool collects(std::size_t calibration, const std::string & unit)
  {
    return run_ && run_->entry == calibration && collects(unit);
  }

  /**
   * @brief Whether a sample of this unit is collected now. It counts the sample when it is.
   * @param unit  The unit.
   * @return True when the calibration that runs wants it.
   */
  bool collects(const std::string & unit)
  {
    if (!run_) {
      return false;
    }
    const auto seen = run_->seen.find(unit);
    if (seen == run_->seen.end()) {
      return false;
    }
    seen->second.add(std::chrono::steady_clock::now());
    return true;
  }

  /**
   * @brief Which calibration collects now. Only valid when collects() said yes.
   * @return Its place in the settings.
   */
  [[nodiscard]] std::size_t collecting() const { return run_->entry; }

private:
  using Calibrate = horus_msgs::action::Calibrate;            /**< the action */
  using Goal = rclcpp_action::ServerGoalHandle<Calibrate>;    /**< its goal */
  using CalibrationState = horus_msgs::msg::CalibrationState; /**< what the host says */
  using SessionState = horus_msgs::msg::SessionState;         /**< where the subject comes from */
  using SupervisorState = horus_msgs::msg::SupervisorState;   /**< the mode */
  using ListCalibrations = horus_msgs::srv::ListCalibrations; /**< the saved results of a unit */
  using LoadCalibration = horus_msgs::srv::LoadCalibration;   /**< use one of them again */
  using Trigger = std_srvs::srv::Trigger;                     /**< the operator says done */

  /** @brief What a unit uses of one calibration. */
  struct Use
  {
    bool calibrated{false};    /**< it has a result */
    bool until_restart{false}; /**< the result counts only until the sensor starts again */
    std::string file; /**< where the result is, relative to the data folder; empty when not saved */
    std::string
      unusable; /**< why the saved result is not used, empty when it is or there is none */
  };

  /** @brief One calibration of the settings. */
  struct Entry
  {
    std::string name;                        /**< from the settings */
    std::string type;                        /**< its plugin */
    double duration{0.0};                    /**< how long it collects [s] */
    bool until_done{false};                  /**< it collects until the operator says done */
    bool limits{false};                      /**< its results are limits of the subject */
    std::shared_ptr<CalibrationBase> plugin; /**< calculates */
    std::map<std::string, Use> units;        /**< by unit */
  };

  /** @brief What arrived of one unit while a calibration collects. */
  struct Seen
  {
    std::size_t samples{0};                         /**< how many */
    std::chrono::steady_clock::time_point last;     /**< when the last one came, or it began */
    std::chrono::steady_clock::duration longest{0}; /**< the longest time without one */

    /**
     * @brief Count a sample.
     * @param now  When it came.
     */
    void add(std::chrono::steady_clock::time_point now)
    {
      ++samples;
      longest = std::max(longest, now - last);
      last = now;
    }

    /**
     * @brief Say why what arrived is not enough for a result.
     * @param now      When the calibration ends.
     * @param max_gap  Longest time without data.
     * @return For people, empty when data came from the start to the end.
     */
    [[nodiscard]] std::string lacks(
      std::chrono::steady_clock::time_point now, std::chrono::duration<double> max_gap) const;
  };

  /** @brief The calibration that collects now. */
  struct Run
  {
    std::size_t entry{0};             /**< which one */
    std::map<std::string, Seen> seen; /**< of each of its units */
    RawMessages raw;                  /**< what the sensors sent meanwhile */
    double duration{0.0}; /**< how long it collects [s], 0 until the operator says done */
    std::chrono::steady_clock::time_point start; /**< when it began, or was asked for */
    std::shared_ptr<Goal> goal;                  /**< who asked */
    bool waiting{false}; /**< asked for during a protocol, which does not list it yet */
  };

  /** @brief A calibration that is over. Its goal is answered when the node applied the results. */
  struct Kept
  {
    std::shared_ptr<Goal> goal;                /**< who asked */
    std::shared_ptr<Calibrate::Result> answer; /**< what is known of it so far */
    std::string calibration;                   /**< its name */
    std::vector<std::string> units;            /**< whose results are to be applied */
  };

  /**
   * @brief Answer a goal: accept it only when the node is active, nothing collects, and its names are known.
   * @param goal  What is asked.
   * @return Accept or reject.
   */
  rclcpp_action::GoalResponse accept(const Calibrate::Goal & goal);

  /**
   * @brief Start to collect.
   * @param goal  The accepted goal.
   */
  void start(const std::shared_ptr<Goal> & goal);

  /**
   * @brief Begin to collect for every unit of the goal.
   * @param run  The calibration that is asked for.
   */
  void begin(Run & run);

  /**
   * @brief Look at the calibration that collects: begin it once the protocol lists it, tell its progress, and end
   *        it when its time is over.
   */
  void step();

  /**
   * @brief End the calibration that collects now, with the result of what it collected: the operator says done.
   * @param response  Whether one collected. How it ended, and whether its result is applied, is the answer of the action.
   */
  void done(Trigger::Response & response);

  /** @brief Ask the plugin for the results, and use and save them. All units succeed, or nothing changes. */
  void finish();

  /**
   * @brief Make a result of the values that the operator typed, and use and save it. Nothing is collected.
   * @param goal   The accepted goal, with one unit and one value per field.
   * @param entry  Place of the calibration.
   */
  void type(const std::shared_ptr<Goal> & goal, std::size_t entry);

  /**
   * @brief Use and save results. The goal is answered when the node applied them.
   * @param goal     Who asked.
   * @param entry    Place of the calibration.
   * @param results  By unit, every one good.
   * @param raw      The messages that they were calculated from, empty for typed values.
   */
  void keep(
    const std::shared_ptr<Goal> & goal, std::size_t entry,
    const std::map<std::string, Result> & results, const RawMessages & raw);

  /** @brief Answer the goal of a calibration that is over, once each of its results is applied or cannot be. */
  void reply();

  /**
   * @brief Hear the subject of the session; follow() uses it.
   * @param msg  State of the session.
   */
  void onSession(const SessionState & msg);

  /**
   * @brief Follow the mode: a calibration that collects ends when a protocol starts, and a subject that changed
   *        during it is followed when it ends.
   * @param msg  State of the supervisor.
   */
  void onSupervisor(const SupervisorState & msg);

  /**
   * @brief Take the subject of the session, with its results, unless a protocol runs: the data of a trial must
   *        not change in its middle, also not when the session starts again during it. The first subject after a
   *        start is taken also during a protocol: a node that died in a trial comes back with its results.
   */
  void follow();

  /** @brief Make every calibration again, without results. */
  void rebuild();

  /**
   * @brief Load the file that the subject uses for a unit of one calibration: the one that was chosen, or else
   * the newest.
   * @param unit   The unit.
   * @param entry  Place of the calibration.
   */
  void load(const std::string & unit, std::size_t entry);

  /**
   * @brief Why a saved result cannot be used now.
   * @param entry    Its calibration.
   * @param unit     The unit.
   * @param content  Its file.
   * @return Text for people, empty when it can be used.
   */
  [[nodiscard]] std::string against(
    const Entry & entry, const std::string & unit, const YAML::Node & content) const;

  /**
   * @brief Take the results out of use that count only until the sensor starts again.
   * @param unit  The unit whose sensor did.
   */
  void forget(const std::string & unit);

  /**
   * @brief Make a unit known to one calibration.
   * @param unit   Its name.
   * @param entry  Place of the calibration.
   * @return False when the name cannot be used.
   */
  bool unit(const std::string & unit, std::size_t entry);

  /**
   * @brief Whether a name can be the name of a unit. A name that cannot is reported once.
   * @param unit  The name.
   * @return True when it can name a folder.
   */
  bool named(const std::string & unit);

  /**
   * @brief Answer with the saved results of a calibration of a unit.
   * @param request   The calibration and the unit.
   * @param response  The files, the newest first, with what each holds.
   */
  void list(const ListCalibrations::Request & request, ListCalibrations::Response & response);

  /**
   * @brief Use a saved result again, and keep that choice.
   * @param request   The calibration, the unit and the file.
   * @param response  Whether it is in use now, or why not.
   */
  void use(const LoadCalibration::Request & request, LoadCalibration::Response & response);

  /** @brief Tell the node which results changed, if any did, and say which files are in use. */
  void publish();

  /* -- Settings -------------------------------- */
  Listener listener_;                  /**< told about every result, if the node gave one */
  Node::WeakPtr node_;                 /**< the node that owns the host */
  rclcpp::Logger logger_;              /**< of that node */
  rclcpp::Context::SharedPtr context_; /**< of that node: still there when the node is destroyed */
  std::unique_ptr<CalibrationStorage> store_;  /**< the files */
  std::chrono::duration<double> max_gap_{0.0}; /**< without data while it collects */

  /* -- State ----------------------------------- */
  std::vector<Entry> entries_;            /**< the calibrations, in the order of the settings */
  std::vector<std::string> units_;        /**< the known units, in the order they appeared */
  std::set<std::string> refused_;         /**< units whose name cannot be used */
  std::vector<Change> changes_;           /**< of the results, which the node was not told yet */
  std::map<Unit, std::string> unapplied_; /**< see unapplied() */
  std::string unkept_;                    /**< see unapplied() */
  std::vector<std::string>
    foreign_; /**< calibrations with saved limits that the settings do not have */
  std::map<std::string, std::chrono::steady_clock::time_point>
    heard_; /**< when each unit gave usable data last */
  std::map<std::string, std::string>
    starts_;                   /**< of the sensor of each unit, when the node said it */
  bool followed_{false};       /**< see followed() */
  std::string subject_;        /**< whose results are in use, empty if none */
  std::string asked_;          /**< the subject of the session: followed when no protocol runs */
  std::unique_ptr<Run> run_;   /**< the calibration that collects, if any */
  std::unique_ptr<Kept> kept_; /**< the one that is over and not answered yet, if any */
  bool protocol_{false};       /**< a protocol runs, in what the supervisor said last */
  std::set<std::string>
    started_; /**< calibrations of this node that the protocol runs as a step, by name */
  std::chrono::steady_clock::time_point heard_at_; /**< when the supervisor spoke last */

  /* -- ROS ------------------------------------- */
  rclcpp_action::Server<Calibrate>::SharedPtr server_;              /**< the action */
  rclcpp::Subscription<SessionState>::SharedPtr session_sub_;       /**< the subject */
  rclcpp::Subscription<SupervisorState>::SharedPtr supervisor_sub_; /**< the mode */
  rclcpp::Publisher<CalibrationState>::SharedPtr state_pub_;        /**< the files in use */
  rclcpp::TimerBase::SharedPtr state_timer_;                        /**< says them again */
  rclcpp::TimerBase::SharedPtr step_timer_;                         /**< while something collects */
  rclcpp::Service<ListCalibrations>::SharedPtr list_srv_;           /**< the saved results */
  rclcpp::Service<LoadCalibration>::SharedPtr load_srv_;            /**< use one of them */
  rclcpp::Service<Trigger>::SharedPtr finish_srv_;                  /**< the operator says done */
};

/**
 * @brief The host of a node whose calibrations work on one kind of sample.
 * @tparam SampleT  The kind of sample, as in Calibration.
 */
template <class SampleT>
class CalibrationHost : public CalibrationHostBase
{
public:
  /**
   * @brief Remember the node and the kind of plugin.
   * @param node  The node that owns this host.
   * @param base  Name that the plugins give as their base class, e.g. kScalarCalibration.
   */
  CalibrationHost(const Node::SharedPtr & node, const std::string & base)
  : CalibrationHostBase(node), loader_("horus_calibration_core", base)
  {
  }

  /** @brief Let go of the plugins while their loader is still there, which then can unload their library. */
  ~CalibrationHost() override
  {
    release();
    calibrations_.clear();
  }

  CalibrationHost(const CalibrationHost &) = delete; /**< it owns plugins and a loader */
  CalibrationHost & operator=(const CalibrationHost &) =
    delete; /**< it owns plugins and a loader */

  /**
   * @brief Give a sample to the calibration that collects, if one does.
   * @param unit    The unit.
   * @param sample  The sample, not corrected.
   */
  void add(const std::string & unit, const SampleT & sample)
  {
    if (collects(unit)) {
      calibrations_[collecting()]->add(unit, sample);
    }
  }

  /**
   * @brief Correct a sample with every calibration of the node, in the order of the settings.
   * @param unit    The unit.
   * @param sample  Changed in place.
   * @return False when a calibration has no result for the unit: the sample is then not to be used. True when
   *         the node has no calibration at all; a node that needs one asks empty().
   */
  bool apply(const std::string & unit, SampleT & sample) const
  {
    for (std::size_t index = 0; index < calibrations_.size(); ++index) {
      if (!inUse(index, unit) || !calibrations_[index]->apply(unit, sample)) {
        return false;
      }
    }
    return true;
  }

  /**
   * @brief Give a sample to one calibration, which keeps it only while it collects that unit.
   * @param calibration  Name of the calibration that the sample is for.
   * @param unit         The unit.
   * @param sample       The sample.
   */
  void add(const std::string & calibration, const std::string & unit, const SampleT & sample)
  {
    const std::size_t index = find(calibration);
    if (index < calibrations_.size() && collects(index, unit)) {
      calibrations_[index]->add(unit, sample);
    }
  }

  /**
   * @brief Correct a sample with one calibration only.
   * @param calibration  Name of the calibration.
   * @param unit         The unit.
   * @param sample       The sample: raw in, corrected out.
   * @return False when there is no such calibration, or it has no result for the unit.
   */
  bool apply(const std::string & calibration, const std::string & unit, SampleT & sample) const
  {
    const std::size_t index = find(calibration);
    return index < calibrations_.size() && inUse(index, unit) &&
           calibrations_[index]->apply(unit, sample);
  }

protected:
  /** @brief Drop every calibration. */
  void clear() override { calibrations_.clear(); }

  /**
   * @brief Load one calibration.
   * @param type  Name of its plugin.
   * @return The calibration.
   */
  std::shared_ptr<CalibrationBase> create(const std::string & type) override
  {
    calibrations_.push_back(loader_.createSharedInstance(type));
    return calibrations_.back();
  }

private:
  pluginlib::ClassLoader<Calibration<SampleT>> loader_; /**< loads the plugins */
  std::vector<std::shared_ptr<Calibration<SampleT>>>
    calibrations_; /**< in the order of the settings */
};

}  // namespace horus_calibration_core

#endif  // HORUS_CALIBRATION_CORE__CALIBRATION_HOST_HPP_
