#pragma once

#include <mc_control/fsm/State.h>

#include <optional>

/**
 * RL state with foot contacts in the QP, detected from the external joint torques of each leg
 * (ported from g1_rl_qp_controller). Variant of HRP5pRLQPController_RLPos (position control, real floating base).
 *
 * Configuration (applied at start, restored at teardown):
 *  - qpContacts (bool, default true): QP foot contacts from the tau_ext estimate
 *  - qpContactOffset (bool, optional): contact force offset F_hat_c in the dynamics
 *  - compensateExtTorques (bool, optional): tau_ext in the dynamics constraint
 */
struct HRP5pRLQPController_RLContacts : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  bool qpContacts_ = true;
  std::optional<bool> qpContactOffset_, compensateExtTorques_;
  bool prevQPContacts_ = false, prevQPContactOffset_ = true, prevCompensateExtTorques_ = true;
};
