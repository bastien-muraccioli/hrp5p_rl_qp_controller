#pragma once

#include <mc_control/fsm/State.h>

#include <optional>

struct HRP5pRLQPController_RLPos : mc_control::fsm::State
{

  void configure(const mc_rtc::Configuration & config) override;

  void start(mc_control::fsm::Controller & ctl) override;

  bool run(mc_control::fsm::Controller & ctl) override;

  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  // Ablation options, unchanged when absent from the state configuration, restored at teardown:
  //   stateFilter: low-pass filter of the integrated QP state, nyquistFraction: its cut-off (fraction of Nyquist)
  std::optional<bool> stateFilter_;
  std::optional<double> nyquistFraction_;
  //   extTorqueCutoff: low-pass cut-off [Hz] of the observed tau_ext fed to the QP dynamics (ExternalForcesObserver
  //   output_cutoff_hz, joint rows only, 0 = off)
  std::optional<double> extTorqueCutoff_;
  double prevExtTorqueCutoff_ = 0.0;
  // Values before the state (restored at teardown)
  bool prevStateFilter_ = true;
  double prevNyquistFraction_ = 0.3;
};
