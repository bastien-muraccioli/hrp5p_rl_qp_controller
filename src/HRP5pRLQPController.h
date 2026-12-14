#pragma once

#include <mc_control/fsm/Controller.h>
#include <mc_rtc/Configuration.h>
#include <mc_tasks/CompliantPostureTask.h>
#include <mc_tasks/TorqueJointTask.h>
#include <mc_tasks/TorqueTask.h>
#include <SpaceVecAlg/EigenTypedef.h>
#include <SpaceVecAlg/SpaceVecAlg>

#include "api.h"

#include "RLPolicyInterface.h"
#include "utils.h"
#include <Eigen/src/Core/Matrix.h>
#include <array>
#include <string>
#include <vector>

struct HRP5pRLQPController_DLLAPI HRP5pRLQPController : public mc_control::fsm::Controller
{
  HRP5pRLQPController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config);

  bool run() override;
  void reset(const mc_control::ControllerResetData & reset_data) override;
  void activateQPControl(bool activate);
  void activateTorqueControl(bool activate);
  void activateFloatingBaseReal(bool activate);
  void activateContactConstraints(bool activate);
  void activateExternalTorqueComputation(bool activate);
  void initializeRLObservation();

  // Task
  std::shared_ptr<mc_tasks::TorqueJointTask> torqueJointTask;
  std::shared_ptr<mc_tasks::TorqueTask> torqueTask;
  std::shared_ptr<mc_tasks::PostureTask> postureTask;
  std::shared_ptr<mc_tasks::CompliantPostureTask> compliantPostureTask;
  std::map<std::string, std::vector<double>> defaultPostureTarget; // q0

  int nbActuatedJoints = 0;
  std::vector<std::string> jointNames;

  // Public RL related variables
  Eigen::VectorXd q_rl;
  Eigen::VectorXd q_zero; // Reference joint positions

  Eigen::VectorXd currentObservation;
  Eigen::VectorXd currentAction; // Raw output from the policy
  Eigen::VectorXd
      currentActionScaled; // Scaled action after applying actionScale, share the same size as q_rl, for the joints that
                           // are not controlled by the policy the value is 0 in currentActionScaled.

  Eigen::VectorXd actionScale;
  double policyStepSize;
  std::vector<std::string> refJointOrderRLAction;
  std::vector<int> actionToDofMap; // size = actionSize
  std::vector<int> mcRtcToRLFrameworkJointMap; // size = nbActuatedJoints

  size_t currentPolicyIndex = 0;
  std::unique_ptr<RLPolicyInterface> rlPolicy;
  utils utilsClass; // Utility functions for RL controller

  // observation
  static constexpr int HISTORY_SIZE = 5; // Number of past time steps to include in the observation
  std::array<Eigen::Vector3d, HISTORY_SIZE> linVel, angVel, projectedGravity;
  std::array<Eigen::VectorXd, HISTORY_SIZE> jointPos, jointVel, jointAction;
  std::array<Eigen::Vector3d, HISTORY_SIZE> velCmd; // Command vector [vx, vy, yaw_rate]
  std::array<Eigen::Vector6d, HISTORY_SIZE> footContactForces;

  Eigen::Vector3d currentVelCmd; // Current velocity command

  Eigen::VectorXd kp; // Gains set to the robot/simulator = pd_gains_ratio * kp_base
  Eigen::VectorXd kd; // Gains set to the robot/simulator = pd_gains_ratio * kd_base

  void setHighPDGains(bool high);

  /**
   * @brief Put the TorqueJointTask in the solver (true) or take it out (false), no-op if it already is.
   *
   * The states that use the task call useTorqueJointTask(true) in start() and do NOT remove it in teardown(); the
   * states that do not use it call useTorqueJointTask(false) in start(). A transition between two torque task states
   * then keeps the task in the TVM problem: removing and re-adding it (teardown + start in the same iteration) leaves
   * the problem with the tau bounds no longer enforced (floating base torque != 0, torque derivative bounds violated by
   * thousands of Nm/s, see QPConstraint_dynamics_*), which made every RLPos -> RLPos variant switch diverge.
   */
  void useTorqueJointTask(bool use);

  /** @brief Low-pass filter of the integrated QP state (OpenLoopWithRealFloatingBase), "FB filter" in the GUI */
  bool stateFilter() const noexcept
  {
    return openLoopRealFBlowPassFilterActive;
  }
  void setStateFilter(bool active)
  {
    openLoopRealFBlowPassFilterActive = active;
  }
  double nyquistFraction() const noexcept
  {
    return nyquistFraction_;
  }
  void setNyquistFraction(double f)
  {
    nyquistFraction_ = f;
  }

  /**
   * @brief Per-foot contact estimate from the external joint torques of each leg (ported from g1_rl_qp_controller).
   *
   * Wrench exerted by the ground on each foot from the external joint torques of its leg (tau_ext = J^T f):
   *   f = (J J^T + lambda^2 I)^{-1} J tau_ext,leg, J = body Jacobian of the foot over its 6 leg joints.
   * Computed on the real robot (encoders), expressed in the foot frame. Not filtered (no delay on the contact switch).
   */
  struct FootContact
  {
    std::string frame; // foot link
    std::vector<std::string> legJoints; // actuated joints between the floating base and the foot
    sva::ForceVecd wrench = sva::ForceVecd::Zero(); // ground -> foot, foot frame
    double normalForce = 0.0; // >= 0
  };
  std::array<FootContact, 2> footContacts; // [left, right]

  /**
   * @brief Foot contacts in the QP (qp_contacts), switched from footContacts with a hysteresis.
   *
   * Dynamics: M qdd + C - tau_ext - sum J_c^T (F_c - F_hat_c) = tau. F_c is the total contact force (friction cones
   * and CoP in the sole apply to it) and F_hat_c the contact force already in the observed tau_ext (footContacts).
   * Only managed while the fixed contacts of the Initial state are disabled (activateContactConstraints(false)).
   */
  struct QPContacts
  {
    bool enabled = false;
    std::array<std::string, 2> surfaces = {"LeftFootCenter", "RightFootCenter"}; // [left, right]
    std::string envRobot = "ground";
    std::string envSurface = "AllGround";
    double friction = 0.7;
    double addForce = 250.0; // [N] add the contact above this normal force
    double removeForce = 80.0; // [N] remove it below this one
    bool useOffset = true; // contact force offset F_hat_c (false: F_c is the change of the observed contact force)
    // A contact is kept while its estimated wrench is in the contact wrench cone (fz > removeForce, CoP in the sole,
    // |f_t| / fz < friction) and added when fz > addForce, CoP copMargin inside the sole, |f_t| / fz < frictionMargin *
    // friction
    double copMargin = 0.015; // [m]
    double copKeepMargin = 0.002; // [m] (< copMargin)
    double frictionMargin = 0.8;
    std::array<Eigen::Vector2d, 2> copMin, copMax; // sole bounds in the surface frame
    std::array<bool, 2> detected = {false, false}; // contact detected (hysteresis above), whether or not in the QP
    std::array<bool, 2> active = {false, false}; // contact in the QP
    std::array<sva::ForceVecd, 2> estimate = {sva::ForceVecd::Zero(), sva::ForceVecd::Zero()}; // surface frame
    std::array<sva::ForceVecd, 2> offset = {sva::ForceVecd::Zero(), sva::ForceVecd::Zero()}; // surface frame
    std::array<Eigen::Vector2d, 2> cop = {Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()}; // estimate, surface frame
    std::array<double, 2> frictionRatio = {0.0, 0.0}; // estimate |f_t| / fz
  } qpContacts;

  /** @brief Whether the observed external torques tau_ext are in the dynamics constraint (M qdd + C - tau_ext = ...) */
  bool compensateExtTorques() const noexcept
  {
    return compensateExtTorques_;
  }
  /** @brief Add/remove tau_ext from the dynamics constraint (re-creates the constraint if it changes) */
  void setCompensateExtTorques(bool compensate);

private:
  void initializeFootContacts();
  void initializeQPContacts();
  /** @brief Update footContacts from the observed tau_ext of each leg */
  void updateFootContacts();
  /** @brief Add/remove the QP foot contacts and set their force offsets, before the solver runs */
  void updateQPContacts();
  void updateDynamicConstraints();
  bool compensateExtTorques_ = true; // tau_ext in the dynamics constraint (compensate_ext_torques)
  double contactPinvDamping_ = 1e-2; // damping lambda of the leg Jacobian inverse

private:
  mc_rtc::Configuration config_;
  // Add log entries readable by mc_log_ui
  void addLog();
  // Add GUI elements to the mc_rtc GUI through Rviz and mc_mujoco
  void addGui();
  void RLuseJoyStickInputs();

  void initializeRobot();
  void configRL();
  void initializeRLPolicy();

  // Handle switching between Torque and Position control modes. Torque control is better for directly applying the RL
  // torques, while position control is simulating the torque reference in high gains position control which is
  // experimental. Except in simulation avoid switching between control modes during the execution on the real robot to
  // prevent potential issues with the hardware.
  bool manageModeSwitching();
  // Directly use RL output without QP modifications (Torque Control only)
  bool byPassQPControl();
  void computeLimits();
  bool printLimits_ = true;

  Eigen::VectorXd externalTorques_;

  std::string robotName_;

  // Mode switching
  bool useQP_ = true;
  bool isTorqueControl_ = false;
  bool isFloatingBaseReal_ = false;
  bool controlModeChanged_ = false;

  // Constraint configuration
  double velPercent_ = 0.99; // Percentage of the max velocity taking account in the joint velocity constraint.
  double dsPercent_ = 0.01; // Percentage of the max joint range taking account in the joint position limit constraint.
  double diPercent_ = 0.1; // Doesn't matter since di > ds. This variable is not used in the constraint dynamics.

  // CBF Gains More details are explained in the paper cf. Readme.md.
  // Must be tuned depending on the robot.
  double zeta_jointLimit_ = 1.2;
  double lambda_jointLimit_ = 90.0; // Same gain for joint position limits and velocity limits.
  double zeta_selfCollision_ = 1.2;
  double lambda_selfCollision_ = 200.0;

  // Gains
  double pdGainsRatio_ = 1.0;
  Eigen::VectorXd kpBase_; // Base RL PD gains from config
  Eigen::VectorXd kdBase_; // Base RL PD gains from config
  Eigen::VectorXd highKpBase_; // Base High gain PD gains from config
  Eigen::VectorXd highKdBase_; // Base High gain PD gains from config

  // RL
  std::vector<std::string> policyPaths_;
  Eigen::VectorXd tau_rl_;
  Eigen::VectorXd qdot_rl_integrated_;
  Eigen::VectorXd q_rl_integrated_;

  sva::PTransformd control_qfb_;
  sva::PTransformd real_qfb_;
  sva::MotionVecd control_vfb_;
  sva::MotionVecd real_vfb_;
  sva::MotionVecd control_vdotfb_;
  sva::MotionVecd real_vdotfb_;

  std::map<std::string, double> q0_map_; // Used to create the mc_rtc to RL framework joint mapping

  bool contactModeChanged_ = true;
  bool contactConstraintsAreEnabled_ = true;

  double nyquistFraction_ = 0.3;
  bool openLoopRealFBlowPassFilterActive = true;

  double lp = 0.0; // Position gain for low pass filter on the real robot joint position
  double lv = 0.0; // Velocity gain for low pass filter on the real robot joint velocity

  bool useRealRobotStateForRLObservation_ = true;

  // Joystick input handling
  std::vector<bool> directionButtons_ = std::vector<bool>(4, false); // Up, Down, Left, Right
  double joystickDeadZone_ = 0.02; // Dead zone for joystick inputs
  Eigen::Vector2d leftStick_ = Eigen::Vector2d(0.5, 0.5); // x (UP), y (LEFT)
  Eigen::Vector2d rightStick_ = Eigen::Vector2d(0.5, 0.5); // x (UP), y (LEFT)
  double maxVelCmd_ = 0.3;
  // double maxVelCmd_ = 1.5;
  double maxYawCmd_ = 0.5;
  bool useJoystick_ = false;

  Eigen::Vector3d localVelocity_; // x, y, yaw rate in the local frame of the robot
  Eigen::Vector3d
      velocityError_; // Error between the commanded velocity and the actual velocity in the local frame of the robot
  std::vector<std::vector<double>> tauOut_; // Use for the derivative torque limit log
};
