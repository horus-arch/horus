/**
 * @file action_run.hpp
 * @brief One goal of an action that a step of a tree sent: how far it is, and a way to cancel it.
 *
 * Nothing here blocks. The answers arrive on the executor of the node, and the tree reads the state at its ticks.
 */

#ifndef HORUS_BT__ACTION_RUN_HPP_
#define HORUS_BT__ACTION_RUN_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "rclcpp_action/rclcpp_action.hpp"

namespace horus_bt
{

/**
 * @brief Cancel a goal that may already be over.
 * @param client  Its client.
 * @param goal    The goal.
 */
template <typename Client, typename Goal>
void cancelGoal(const std::shared_ptr<Client> & client, const std::shared_ptr<Goal> & goal)
{
  try {
    client->async_cancel_goal(goal);
    /* NOLINTNEXTLINE(bugprone-empty-catch): it ended in the meantime */
  } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
  }
}

/**
 * @brief One goal that was sent. Its result must have a field `message`, the reason when it did not succeed.
 * @tparam ActionT  The action.
 */
template <class ActionT>
class ActionRun
{
public:
  /** @brief How far it is. */
  enum class State
  {
    SENT,      /**< the server has not answered yet */
    RUNNING,   /**< it was accepted */
    SUCCEEDED, /**< it is done */
    CANCELED,  /**< it was cancelled */
    FAILED     /**< it was refused, or it could not go on */
  };

  using Client = rclcpp_action::Client<ActionT>;         /**< the client */
  using Goal = rclcpp_action::ClientGoalHandle<ActionT>; /**< its goal */

  /**
   * @brief Send a goal.
   * @param client   The client.
   * @param goal     What is asked.
   * @param refused  What the run says when the server refuses it.
   * @return The run, to follow and to cancel.
   */
  static std::shared_ptr<ActionRun> send(
    const std::shared_ptr<Client> & client, const typename ActionT::Goal & goal,
    const std::string & refused)
  {
    const auto run = std::make_shared<ActionRun>();
    run->client_ = client;
    typename Client::SendGoalOptions options;
    options.goal_response_callback = [run, refused](const typename Goal::SharedPtr & handle) {
      std::shared_ptr<Client> canceler;
      {
        std::lock_guard<std::mutex> lock(run->mutex_);
        if (!handle) {
          run->state_ = State::FAILED;
          run->message_ = refused;
          return;
        }
        run->goal_ = handle;
        if (run->state_ == State::SENT) {
          run->state_ = State::RUNNING;
        }
        if (run->cancel_) {
          canceler = run->client_.lock();
        }
      }
      if (canceler) {
        cancelGoal(canceler, handle);
      }
    };
    options.result_callback = [run](const typename Goal::WrappedResult & result) {
      std::lock_guard<std::mutex> lock(run->mutex_);
      run->state_ = result.code == rclcpp_action::ResultCode::SUCCEEDED  ? State::SUCCEEDED
                    : result.code == rclcpp_action::ResultCode::CANCELED ? State::CANCELED
                                                                         : State::FAILED;
      if (run->state_ == State::FAILED && result.result) {
        run->message_ = result.result->message;
      }
      run->goal_.reset();
    };
    client->async_send_goal(goal, options);
    return run;
  }

  /**
   * @brief How far it is.
   * @return The state now.
   */
  State state() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
  }

  /**
   * @brief Why it failed.
   * @return Text for people, empty if it did not.
   */
  std::string message() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return message_;
  }

  /** @brief Cancel it, also when the server has not answered yet. */
  void cancel()
  {
    std::shared_ptr<Client> client;
    typename Goal::SharedPtr goal;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cancel_ = true; /* without an answer yet, the answer cancels it */
      if (state_ == State::RUNNING) {
        client = client_.lock();
        goal = goal_;
      }
    }
    if (client && goal) {
      cancelGoal(client, goal);
    }
  }

private:
  mutable std::mutex mutex_;      /**< the callbacks and the tree use it at the same time */
  std::weak_ptr<Client> client_;  /**< to cancel */
  typename Goal::SharedPtr goal_; /**< after the answer */
  State state_{State::SENT};      /**< now */
  std::string message_;           /**< why it failed */
  bool cancel_{false};            /**< somebody asked to cancel */
};

}  // namespace horus_bt

#endif  // HORUS_BT__ACTION_RUN_HPP_
