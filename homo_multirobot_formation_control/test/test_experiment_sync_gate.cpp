#include <cassert>
#include <stdexcept>
#include <string>

#include "homo_multirobot_formation_control/experiment_sync_gate.hpp"

int main()
{
  formation_control::ExperimentSyncGate manual(false, "trial_01");
  assert(manual.running());

  formation_control::ExperimentSyncGate gate(true, "trial_01");
  assert(!gate.running());
  assert(!gate.handle_start("trial_02"));
  assert(gate.handle_start("trial_01"));
  assert(gate.running());
  assert(!gate.handle_start("trial_01"));
  assert(!gate.handle_stop("trial_02"));
  assert(gate.handle_stop("trial_01"));
  assert(!gate.running());

  const auto parsed = formation_control::parse_abort(
    "trial_01\tstate timeout");
  assert(parsed.first == "trial_01");
  assert(parsed.second == "state timeout");

  bool threw = false;
  try {
    (void)formation_control::parse_abort("trial_01");
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  assert(threw);

  formation_control::ExperimentSyncGate aborted(true, "trial_01");
  assert(!aborted.handle_abort("trial_02\tbad"));
  assert(aborted.handle_abort("trial_01\tbad"));
  assert(!aborted.running());
  assert(!aborted.handle_abort("trial_01\tbad"));
  return 0;
}
