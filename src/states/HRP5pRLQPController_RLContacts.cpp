#include "HRP5pRLQPController_RLContacts.h"

#include "../HRP5pRLQPController.h"

void HRP5pRLQPController_RLContacts::configure(const mc_rtc::Configuration & config)
{
  config("qpContacts", qpContacts_);
  if(config.has("qpContactOffset"))
  {
    qpContactOffset_ = static_cast<bool>(config("qpContactOffset"));
  }
  if(config.has("compensateExtTorques"))
  {
    compensateExtTorques_ = static_cast<bool>(config("compensateExtTorques"));
  }
}

void HRP5pRLQPController_RLContacts::start(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HRP5pRLQPController &>(ctl_);
  ctl.activateQPControl(true);
  ctl.activateTorqueControl(false);
  ctl.activateFloatingBaseReal(true);
  // The fixed foot contacts are removed, the QP foot contacts follow the tau_ext estimate
  ctl.activateContactConstraints(false);
  ctl.activateExternalTorqueComputation(true);
  ctl.useTorqueJointTask(true);
  if(ctl.postureTask->inSolver()) ctl.solver().removeTask(ctl.postureTask);
  ctl.setHighPDGains(false); // Use RL gains

  prevQPContacts_ = ctl.qpContacts.enabled;
  prevQPContactOffset_ = ctl.qpContacts.useOffset;
  prevCompensateExtTorques_ = ctl.compensateExtTorques();
  ctl.qpContacts.enabled = qpContacts_;
  if(qpContactOffset_) ctl.qpContacts.useOffset = *qpContactOffset_;
  if(compensateExtTorques_) ctl.setCompensateExtTorques(*compensateExtTorques_);
  mc_rtc::log::info("[{}] QP foot contacts {}, contact force offset {}, tau_ext in the dynamics {}", name(),
                    ctl.qpContacts.enabled, ctl.qpContacts.useOffset, ctl.compensateExtTorques());

  ctl.utilsClass.start_rl_state(ctl, "RL_State");
}

bool HRP5pRLQPController_RLContacts::run(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HRP5pRLQPController &>(ctl_);
  ctl.utilsClass.run_rl_state(ctl);
  ctl.torqueJointTask->setPosTarget(ctl.q_rl);
  return false;
}

void HRP5pRLQPController_RLContacts::teardown(mc_control::fsm::Controller & ctl_)
{
  auto & ctl = static_cast<HRP5pRLQPController &>(ctl_);
  // The torque task stays in the solver: the next state takes it out if it does not use it (useTorqueJointTask)
  ctl.activateExternalTorqueComputation(false);
  ctl.activateFloatingBaseReal(false);
  ctl.activateContactConstraints(false);
  // QP contacts still active are removed by the controller at its next iteration
  ctl.qpContacts.enabled = prevQPContacts_;
  ctl.qpContacts.useOffset = prevQPContactOffset_;
  ctl.setCompensateExtTorques(prevCompensateExtTorques_);
}

EXPORT_SINGLE_STATE("HRP5pRLQPController_RLContacts", HRP5pRLQPController_RLContacts)
