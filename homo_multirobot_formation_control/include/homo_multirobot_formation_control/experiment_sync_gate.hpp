#pragma once

#include <stdexcept>
#include <string>
#include <utility>

namespace formation_control
{

inline std::pair<std::string, std::string> parse_abort(
    const std::string & payload)
{
  const auto separator = payload.find('\t');
  if (separator == std::string::npos || separator == 0 ||
      separator + 1 >= payload.size()) {
    throw std::invalid_argument(
      "abort payload must be '<trial_id>\\t<reason>'");
  }
  return {payload.substr(0, separator), payload.substr(separator + 1)};
}

class ExperimentSyncGate
{
public:
  ExperimentSyncGate(bool wait_for_start, std::string trial_id)
  : wait_for_start_(wait_for_start), trial_id_(std::move(trial_id)),
    running_(!wait_for_start), start_consumed_(!wait_for_start)
  {
    if (trial_id_.empty()) {
      throw std::invalid_argument("trial_id must not be empty");
    }
  }

  bool running() const { return running_; }

  bool handle_start(const std::string & trial_id)
  {
    if (!wait_for_start_ || start_consumed_ || trial_id != trial_id_) {
      return false;
    }
    start_consumed_ = true;
    running_ = true;
    return true;
  }

  bool handle_stop(const std::string & trial_id)
  {
    if (stop_consumed_ || trial_id != trial_id_) {
      return false;
    }
    stop_consumed_ = true;
    running_ = false;
    return true;
  }

  bool handle_abort(const std::string & payload)
  {
    if (abort_consumed_) {
      return false;
    }
    try {
      if (parse_abort(payload).first != trial_id_) {
        return false;
      }
    } catch (const std::invalid_argument &) {
      return false;
    }
    abort_consumed_ = true;
    running_ = false;
    return true;
  }

  void reset()
  {
    running_ = !wait_for_start_;
    start_consumed_ = !wait_for_start_;
    stop_consumed_ = false;
    abort_consumed_ = false;
  }

private:
  bool wait_for_start_ = false;
  std::string trial_id_;
  bool running_ = true;
  bool start_consumed_ = false;
  bool stop_consumed_ = false;
  bool abort_consumed_ = false;
};

}  // namespace formation_control
