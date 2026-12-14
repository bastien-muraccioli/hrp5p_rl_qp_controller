#include "HRP5pRLQPController.h"
#include <mc_rtc/gui/ArrayInput.h>
#include <mc_rtc/gui/ArrayLabel.h>
#include <mc_rtc/gui/Checkbox.h>
#include <mc_rtc/gui/Force.h>
#include <mc_rtc/gui/Input.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc/gui/NumberInput.h>
#include <mc_rtc/gui/NumberSlider.h>
#include <mc_rtc/gui/Transform.h>

#include <RBDyn/Jacobian.h>
#include <RBDyn/MultiBodyConfig.h>
#include <SpaceVecAlg/EigenTypedef.h>
#include <Eigen/src/Core/Matrix.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <mc_joystick_plugin/joystick_inputs.h>

#include <mc_tvm/Robot.h>

HRP5pRLQPController::HRP5pRLQPController(mc_rbdyn::RobotModulePtr rm, double dt, const mc_rtc::Configuration & config)
: mc_control::fsm::Controller(rm, dt, config, Backend::TVM)
{
  config_ = config;
  currentPolicyIndex = size_t(config_("default_policy_index", 0));

  // Initialize Constraints
  // selfCollisionConstraint->setCollisionsDampers(solver(), {zeta_selfCollision_, lambda_selfCollision_});
  compensateExtTorques_ = config_("compensate_ext_torques", true);
  updateDynamicConstraints();

  // Initialize Tasks
  torqueJointTask = std::make_shared<mc_tasks::TorqueJointTask>(solver(), robot().robotIndex(), 100.0, 1000);
  torqueTask = std::make_shared<mc_tasks::TorqueTask>(solver(), robot().robotIndex(), 100.0, 1000);
  postureTask = getPostureTask(robot().name());
  compliantPostureTask = std::make_shared<mc_tasks::CompliantPostureTask>(solver(), robot().robotIndex(), 100.0, 1);

  initializeRobot();
  initializeRLPolicy();
  initializeFootContacts();
  initializeQPContacts();

  auto & robot = robots()[0];
  auto & real_robot = realRobot(robot.name());
  control_qfb_ = robot.mbc().bodyPosW[robot.mb().bodyIndexByName("Body")];
  real_qfb_ = real_robot.mbc().bodyPosW[real_robot.mb().bodyIndexByName("Body")];

  Eigen::Vector6d control_vfb = Eigen::Map<const Eigen::Vector6d>(robot.mbc().alpha[0].data());
  control_vfb_ = sva::MotionVecd(control_vfb.head<3>(), control_vfb.tail<3>());
  Eigen::Vector6d real_vfb = Eigen::Map<const Eigen::Vector6d>(real_robot.mbc().alpha[0].data());
  real_vfb_ = sva::MotionVecd(real_vfb.head<3>(), real_vfb.tail<3>());
  Eigen::Vector6d control_vdotfb = Eigen::Map<const Eigen::Vector6d>(robot.mbc().alphaD[0].data());
  control_vdotfb_ = sva::MotionVecd(control_vdotfb.head<3>(), control_vdotfb.tail<3>());
  Eigen::Vector6d real_vdotfb = Eigen::Map<const Eigen::Vector6d>(real_robot.mbc().alphaD[0].data());
  real_vdotfb_ = sva::MotionVecd(real_vdotfb.head<3>(), real_vdotfb.tail<3>());

  addGui();
  addLog();
  mc_rtc::log::success("HRP5pRLQPController init done");
}

bool HRP5pRLQPController::run()
{
  auto & robot = robots()[0];
  auto & real_robot = realRobot(robot.name());
  control_qfb_ = robot.mbc().bodyPosW[robot.mb().bodyIndexByName("Body")];
  real_qfb_ = real_robot.mbc().bodyPosW[real_robot.mb().bodyIndexByName("Body")];
  Eigen::Vector6d control_vfb = Eigen::Map<const Eigen::Vector6d>(robot.mbc().alpha[0].data());
  control_vfb_ = sva::MotionVecd(control_vfb.head<3>(), control_vfb.tail<3>());
  Eigen::Vector6d real_vfb = Eigen::Map<const Eigen::Vector6d>(real_robot.mbc().alpha[0].data());
  real_vfb_ = sva::MotionVecd(real_vfb.head<3>(), real_vfb.tail<3>());
  Eigen::Vector6d control_vdotfb = Eigen::Map<const Eigen::Vector6d>(robot.mbc().alphaD[0].data());
  control_vdotfb_ = sva::MotionVecd(control_vdotfb.head<3>(), control_vdotfb.tail<3>());
  Eigen::Vector6d real_vdotfb = Eigen::Map<const Eigen::Vector6d>(real_robot.mbc().alphaD[0].data());
  real_vdotfb_ = sva::MotionVecd(real_vdotfb.head<3>(), real_vdotfb.tail<3>());

  // for(const auto & ft_sensor : robot.forceSensors())
  // {
  //   // Reconstruct the calib file path the same way Robot's constructor does
  //   std::filesystem::path calib_file =
  //       std::filesystem::path(robot.module().calib_dir) / std::string("calib_data." + ft_sensor.name());
  //   mc_rtc::log::info("[HRP5pRLQPController] FT sensor calib file: {}", calib_file.string());
  // }

  // Check if bodysensor "FloatingBase" exists
  if(robot.hasBodySensor("FloatingBase"))
  {
    const auto & bodySensor = robot.bodySensor("FloatingBase");
    const auto & bodySensorLinearVelocity = bodySensor.linearVelocity();
    const auto & bodySensorAngularVelocity = bodySensor.angularVelocity();

    // Convert to Body frame
    Eigen::Vector3d bodySensorLinearVelocityInBodyFrame = robot.bodyPosW("Body").rotation() * bodySensorLinearVelocity;
    Eigen::Vector3d bodySensorAngularVelocityInBodyFrame =
        robot.bodyPosW("Body").rotation() * bodySensorAngularVelocity;

    // x, y and yaw velocity in body frame
    localVelocity_ = Eigen::Vector3d(bodySensorLinearVelocityInBodyFrame.x(), bodySensorLinearVelocityInBodyFrame.y(),
                                     bodySensorAngularVelocityInBodyFrame.z());
    velocityError_ = localVelocity_ - currentVelCmd;
  }

  if(datastore().has("Joystick::connected") && datastore().get<bool>("Joystick::connected"))
  {
    // mc_rtc::log::info("[HRP5pRLQPController] Joystick connected, using joystick inputs for velocity command");
    RLuseJoyStickInputs();
    if(!useJoystick_) useJoystick_ = true;
  }
  else
  {
    // mc_rtc::log::info("[HRP5pRLQPController] Joystick not connected, using default velocity command");
    if(useJoystick_) currentVelCmd = Eigen::Vector3d::Zero();
    useJoystick_ = false;
  }

  if(printLimits_) computeLimits();

  if(contactModeChanged_)
  {
    if(contactConstraintsAreEnabled_)
    {
      Eigen::Vector6d footcontact_dof = Eigen::Vector6d::Ones();
      addContact({robot.name(), "ground", "RightFootCenter", "AllGround", 0.7, footcontact_dof});
      addContact({robot.name(), "ground", "LeftFootCenter", "AllGround", 0.7, footcontact_dof});
    }
    else
    {
      clearContacts();
    }
    contactModeChanged_ = false;
    // The fixed foot contacts replace (or cleared) the QP foot contacts
    qpContacts.active = {false, false};
  }

  updateFootContacts();
  updateQPContacts();

  bool run = manageModeSwitching();
  if(byPassQPControl()) // Run RL without taking the QP into account
  {
    return true;
  }
  return run; // Return false if QP fails
}

void HRP5pRLQPController::reset(const mc_control::ControllerResetData & reset_data)
{
  mc_control::fsm::Controller::reset(reset_data);
}

void HRP5pRLQPController::initializeRobot()
{
  useQP_ = config_("policies")[currentPolicyIndex]("use_QP", true);
  if(isTorqueControl_)
  {
    mc_rtc::log::info("[HRP5pRLQPController] Using Torque Control mode");
    datastore().make<std::string>("ControlMode", "Torque");
  }
  else
  {
    mc_rtc::log::info("[HRP5pRLQPController] Using Position Control mode");
    datastore().make<std::string>("ControlMode", "Position");
  }
  // get the joints order (urdf) depending on the robot used
  robotName_ = robot().name();
  jointNames = robot().refJointOrder(); // Get the joint names in the order used by the robot state
  nbActuatedJoints = jointNames.size();

  q_rl = Eigen::VectorXd::Zero(nbActuatedJoints);
  tau_rl_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  qdot_rl_integrated_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  q_rl_integrated_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  q_zero = Eigen::VectorXd::Zero(nbActuatedJoints);
  actionScale = Eigen::VectorXd::Zero(nbActuatedJoints);
  currentActionScaled = Eigen::VectorXd::Zero(nbActuatedJoints);
  kp = Eigen::VectorXd::Zero(nbActuatedJoints);
  kd = Eigen::VectorXd::Zero(nbActuatedJoints);
  kpBase_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  kdBase_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  highKpBase_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  highKdBase_ = Eigen::VectorXd::Zero(nbActuatedJoints);
  // kdCouple = Eigen::VectorXd::Zero(nbActuatedJoints);

  // passivityDampingMax = Eigen::VectorXd::Zero(nbActuatedJoints);
  // velError_real = Eigen::VectorXd::Zero(nbActuatedJoints);
  // tauCoupling = Eigen::VectorXd::Zero(nbActuatedJoints);
  // extraDamping = Eigen::VectorXd::Zero(nbActuatedJoints);

  localVelocity_ = Eigen::Vector3d::Zero();
  velocityError_ = Eigen::Vector3d::Zero();

  tauOut_ = robot().mbc().jointTorque;

  // Get the gains from the configuration or set default values
  pdGainsRatio_ = config_("policies")[currentPolicyIndex]("pd_gains_ratio", 1.0);
  std::map<std::string, double> actionScale_map = config_("policies")[currentPolicyIndex]("action_scale");
  std::map<std::string, double> kp_map = config_("policies")[currentPolicyIndex]("kp");
  std::map<std::string, double> kd_map = config_("policies")[currentPolicyIndex]("kd");
  std::map<std::string, double> highKp_map = config_("high_kp");
  std::map<std::string, double> highKd_map = config_("high_kd");
  q0_map_ = config_("policies")[currentPolicyIndex]("q0");

  auto updateIfExists = [&](auto & target, const auto & map, const std::string & joint_name)
  {
    if(auto it = map.find(joint_name); it != map.end())
    {
      target = it->second;
    }
  };

  int i = 0;
  for(const auto & joint_name : jointNames)
  {
    kpBase_[i] = kp_map.at(joint_name);
    kdBase_[i] = kd_map.at(joint_name);
    highKpBase_[i] = highKp_map.at(joint_name);
    highKdBase_[i] = highKd_map.at(joint_name);
    q_zero[i] = q0_map_.at(joint_name);
    defaultPostureTarget[joint_name] = {q_zero[i]};
    updateIfExists(actionScale[i], actionScale_map, joint_name);
    i++;
  }

  kp = pdGainsRatio_ * kpBase_;
  kd = sqrt(pdGainsRatio_) * kdBase_;
  torqueJointTask->setStiffness(kp);
  torqueJointTask->setDamping(kd);
}

void HRP5pRLQPController::initializeRLPolicy()
{
  // load policy specific configuration
  policyPaths_ = config_("policy_path", std::vector<std::string>{"walking_better_h1.onnx"});
  configRL();

  currentObservation = Eigen::VectorXd::Zero(rlPolicy->getObservationSize());
  currentAction = Eigen::VectorXd::Zero(rlPolicy->getActionSize());

  initializeRLObservation();

  // Initialize all history slots
  for(int i = 0; i < HISTORY_SIZE; ++i)
  {
    linVel[i] = linVel[0];
    angVel[i] = angVel[0];
    projectedGravity[i] = projectedGravity[0];
    velCmd[i] = velCmd[0];
    jointPos[i] = jointPos[0];
    jointVel[i] = jointVel[0];
    jointAction[i] = jointAction[0];
    footContactForces[i] = footContactForces[0];
  }

  // Run a first inference to reduce memory footprint
  auto & ctl = static_cast<HRP5pRLQPController &>(*this);
  utilsClass.start_rl_state(ctl, "RL_State");
  ctl.utilsClass.run_rl_state(ctl);
}

void HRP5pRLQPController::initializeRLObservation()
{

  // Observation
  // auto & robot = robots()[0];
  auto & robot = realRobot(robots()[0].name());
  auto & real_robot = realRobot(robots()[0].name());

  // ---------------- Joint positions and velocities ---------------------------------------
  auto q_mbc = robot.mbc().q; // MBC order
  auto q_dot_mbc = robot.mbc().alpha; // MBC order
  if(useRealRobotStateForRLObservation_)
  {
    q_mbc = real_robot.mbc().q; // MBC order
    q_dot_mbc = real_robot.mbc().alpha; // MBC order
  }

  Eigen::VectorXd q_rlFrameworkOrdered, q_0_rlFrameworkOrdered, q_dot_rlFrameworkOrdered;

  if(currentPolicyIndex < 2) // Use all joints as observation
  {
    q_rlFrameworkOrdered = Eigen::VectorXd::Zero(nbActuatedJoints);
    q_0_rlFrameworkOrdered = Eigen::VectorXd::Zero(nbActuatedJoints);
    q_dot_rlFrameworkOrdered = Eigen::VectorXd::Zero(nbActuatedJoints);

    for(size_t i = 0; i < jointNames.size(); ++i)
    {
      const auto & joint_name = jointNames[i];

      // Fill mc_rtc ordered vectors
      const double q = q_mbc[robot.jointIndexByName(joint_name)][0];
      const double q_dot = q_dot_mbc[robot.jointIndexByName(joint_name)][0];

      // RL remapping
      int rl_index = mcRtcToRLFrameworkJointMap[i];
      q_rlFrameworkOrdered(rl_index) = q;
      q_0_rlFrameworkOrdered(rl_index) = q_zero(i);
      q_dot_rlFrameworkOrdered(rl_index) = q_dot;
    }
  }
  else // Use only the joints that are in the action space as observation
  {
    const int policyObsJointSize = rlPolicy->getActionSize();
    q_rlFrameworkOrdered = Eigen::VectorXd::Zero(policyObsJointSize);
    q_0_rlFrameworkOrdered = Eigen::VectorXd::Zero(policyObsJointSize);
    q_dot_rlFrameworkOrdered = Eigen::VectorXd::Zero(policyObsJointSize);
    int i = 0;
    for(const auto & joint_name : refJointOrderRLAction)
    {
      q_rlFrameworkOrdered[i] = q_mbc[robot.jointIndexByName(joint_name)][0];
      q_dot_rlFrameworkOrdered[i] = q_dot_mbc[robot.jointIndexByName(joint_name)][0];
      q_0_rlFrameworkOrdered[i] = q0_map_.at(joint_name);
      i++;
    }
  }

  // gravity, fb linear and angular velocity in floating base frame --------------------------------
  const auto & X_0_body = real_robot.mbc().bodyPosW[real_robot.mb().bodyIndexByName("Body")];
  const auto & bodyVel = real_robot.mbc().bodyVelB[real_robot.mb().bodyIndexByName("Body")];
  Eigen::Matrix3d R_world_to_body = X_0_body.rotation();
  Eigen::Vector3d gravity_b = R_world_to_body * Eigen::Vector3d(0.0, 0.0, -1.0);
  Eigen::Vector3d angVel_b = bodyVel.angular();
  Eigen::Vector3d linVel_b = bodyVel.linear();

  // Contact forces -------------------------------------------------
  auto log1p_compress = [](const Eigen::Vector3d & f) -> Eigen::Vector3d
  {
    return Eigen::Vector3d(std::copysign(std::log1p(std::abs(f.x())), f.x()),
                           std::copysign(std::log1p(std::abs(f.y())), f.y()),
                           std::copysign(std::log1p(std::abs(f.z())), f.z()));
  };
  Eigen::Vector6d footContactForces_vector = Eigen::Vector6d::Zero();
  const auto & forceSensorRight = real_robot.forceSensor("RightFootForceSensor");
  const auto & forceSensorLeft = real_robot.forceSensor("LeftFootForceSensor");
  footContactForces_vector.segment(0, 3) = log1p_compress(forceSensorLeft.worldWrench(real_robot).force());
  ;
  footContactForces_vector.segment(3, 3) = log1p_compress(forceSensorRight.worldWrench(real_robot).force());
  ;

  projectedGravity[0] = gravity_b;
  angVel[0] = angVel_b;
  linVel[0] = linVel_b;
  velCmd[0] = currentVelCmd;
  jointPos[0] = q_rlFrameworkOrdered - q_0_rlFrameworkOrdered; // Start with current joint positions
  jointVel[0] = q_dot_rlFrameworkOrdered;
  jointAction[0] = currentAction;
  footContactForces[0] = footContactForces_vector;
}

bool HRP5pRLQPController::byPassQPControl()
{
  if(useQP_) return false;

  robot().forwardKinematics();
  robot().forwardVelocity();
  robot().forwardAcceleration();

  const auto & q_mbc = robot().mbc().q;
  const auto & q_dot_mbc = robot().mbc().alpha;

  if(!isTorqueControl_)
  {
    mc_rtc::log::warning("[HRP5pRLQPController] byPassQP is not possible in position control mode.");
    return false;
  }

  // --- Torque control branch ---
  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    const int mbcIndex = robot().jointIndexInMBC(i);
    if(mbcIndex < 0)
    {
      continue;
    }
    if(q_mbc[mbcIndex].empty())
    {
      continue;
    }

    const double q = q_mbc[mbcIndex][0];
    const double q_dot = q_dot_mbc[mbcIndex][0];
    tau_rl_(i) = kp(i) * (q_rl(i) - q) - kd(i) * q_dot;
    robot().mbc().jointTorque[mbcIndex][0] = tau_rl_(i);
  }
  return true;
}

void HRP5pRLQPController::addLog()
{
  // Robot State variables
  logger().addLogEntry("HRP5pRLQPController_kp_base", [this]() { return kpBase_; });
  logger().addLogEntry("HRP5pRLQPController_kd_base", [this]() { return kdBase_; });
  logger().addLogEntry("HRP5pRLQPController_kp_current", [this]() { return kp; });
  logger().addLogEntry("HRP5pRLQPController_kd_current", [this]() { return kd; });
  logger().addLogEntry("HRP5pRLQPController_pd_gains_ratio", [this]() { return pdGainsRatio_; });

  // RL variables
  logger().addLogEntry("HRP5pRLQPController_RL_q", [this]() { return q_rl; });
  logger().addLogEntry("HRP5pRLQPController_RL_tau", [this]() { return tau_rl_; });
  logger().addLogEntry("HRP5pRLQPController_RL_qZero", [this]() { return q_zero; });
  logger().addLogEntry("HRP5pRLQPController_RL_currentObservation", [this]() { return currentObservation; });
  logger().addLogEntry("HRP5pRLQPController_RL_currentAction", [this]() { return currentAction; });
  logger().addLogEntry("HRP5pRLQPController_RL_currentActionScaled", [this]() { return currentActionScaled; });
  logger().addLogEntry("HRP5pRLQPController_RL_actionScale", [this]() { return actionScale; });

  // Controller state variables
  logger().addLogEntry("HRP5pRLQPController_useQP", [this]() { return useQP_; });
  logger().addLogEntry("HRP5pRLQPController_isTorqueControl", [this]() { return isTorqueControl_; });

  // Log current policy (combined index and path)
  logger().addLogEntry("HRP5pRLQPController_currentPolicy", [this]()
                       { return std::to_string(currentPolicyIndex) + ": " + policyPaths_[currentPolicyIndex]; });

  logger().addLogEntry("HRP5pRLQPController_externalTorques", [this]() { return externalTorques_; });

  // Log observation
  for(int i = 0; i < HISTORY_SIZE; ++i)
  {
    logger().addLogEntry("HRP5pRLQPController_obs_linVel_" + std::to_string(i), [this, i]() { return linVel[i]; });
    logger().addLogEntry("HRP5pRLQPController_obs_angVel_" + std::to_string(i), [this, i]() { return angVel[i]; });
    logger().addLogEntry("HRP5pRLQPController_obs_projectedGravity_" + std::to_string(i),
                         [this, i]() { return projectedGravity[i]; });
    logger().addLogEntry("HRP5pRLQPController_obs_velCmd_" + std::to_string(i), [this, i]() { return velCmd[i]; });
    logger().addLogEntry("HRP5pRLQPController_obs_jointPos_" + std::to_string(i), [this, i]() { return jointPos[i]; });
    logger().addLogEntry("HRP5pRLQPController_obs_jointVel_" + std::to_string(i), [this, i]() { return jointVel[i]; });
    logger().addLogEntry("HRP5pRLQPController_obs_jointAction_" + std::to_string(i),
                         [this, i]() { return jointAction[i]; });
    logger().addLogEntry("HRP5pRLQPController_obs_footContactForces_" + std::to_string(i),
                         [this, i]() { return footContactForces[i]; });
  }

  logger().addLogEntry("HRP5pRLQPController_control_qfb", [this]() { return control_qfb_; });
  logger().addLogEntry("HRP5pRLQPController_real_qfb", [this]() { return real_qfb_; });
  logger().addLogEntry("HRP5pRLQPController_control_vfb", [this]() { return control_vfb_; });
  logger().addLogEntry("HRP5pRLQPController_real_vfb", [this]() { return real_vfb_; });
  logger().addLogEntry("HRP5pRLQPController_control_vdotfb", [this]() { return control_vdotfb_; });
  logger().addLogEntry("HRP5pRLQPController_real_vdotfb", [this]() { return real_vdotfb_; });
  logger().addLogEntry("HRP5pRLQPController_error_vdotfb", [this]() { return (control_vdotfb_ - real_vdotfb_); });
  logger().addLogEntry("HRP5pRLQPController_error_vdotfb_norm",
                       [this]() { return (control_vdotfb_.vector() - real_vdotfb_.vector()).norm(); });
  logger().addLogEntry("HRP5pRLQPController_useRealRobotStateForRLObservation",
                       [this]() { return useRealRobotStateForRLObservation_; });
  logger().addLogEntry("HRP5pRLQPController_localVelocity", [this]() { return localVelocity_; });
  logger().addLogEntry("HRP5pRLQPController_velocityError", [this]() { return velocityError_; });

  // Contact estimation from tau_ext and QP foot contacts
  logger().addLogEntry("HRP5pRLQPController_compensateExtTorques", [this]() { return compensateExtTorques_; });
  logger().addLogEntry("HRP5pRLQPController_stateFilter", [this]() { return openLoopRealFBlowPassFilterActive; });
  logger().addLogEntry("HRP5pRLQPController_nyquistFraction", [this]() { return nyquistFraction_; });
  const std::array<std::string, 2> sides = {"left", "right"};
  for(size_t i = 0; i < footContacts.size(); ++i)
  {
    const auto prefix = "HRP5pRLQPController_contact_" + sides[i];
    logger().addLogEntry(prefix + "_wrench", [this, i]() { return footContacts[i].wrench; });
    logger().addLogEntry(prefix + "_normalForce", [this, i]() { return footContacts[i].normalForce; });
    logger().addLogEntry(prefix + "_detected", [this, i]() { return qpContacts.detected[i]; });
    const auto qpPrefix = "HRP5pRLQPController_qpContact_" + sides[i];
    logger().addLogEntry(qpPrefix + "_active", [this, i]() { return qpContacts.active[i]; });
    logger().addLogEntry(qpPrefix + "_offset", [this, i]() { return qpContacts.offset[i]; });
    logger().addLogEntry(qpPrefix + "_estimate", [this, i]() { return qpContacts.estimate[i]; });
    logger().addLogEntry(qpPrefix + "_cop", [this, i]() -> const Eigen::Vector2d & { return qpContacts.cop[i]; });
    logger().addLogEntry(qpPrefix + "_frictionRatio", [this, i]() { return qpContacts.frictionRatio[i]; });
  }
}

void HRP5pRLQPController::addGui()
{
  gui()->addElement(
      {"HRP5pRLQPController", "Policy"},
      mc_rtc::gui::Label("Current policy",
                         [this]() -> const std::string & { return policyPaths_[currentPolicyIndex]; }),
      mc_rtc::gui::Label("Policy Loaded", [this]() { return rlPolicy->isLoaded() ? "Yes" : "No"; }),
      mc_rtc::gui::Label("Observation Size", [this]() { return std::to_string(rlPolicy->getObservationSize()); }),
      mc_rtc::gui::Label("Action Size", [this]() { return std::to_string(rlPolicy->getActionSize()); }),
      mc_rtc::gui::Checkbox("Use real robot state for RL observation", useRealRobotStateForRLObservation_));

  gui()->addElement({"HRP5pRLQPController", "Visual"},
                    mc_rtc::gui::Transform("Control q fb", [this]() { return control_qfb_; }),
                    mc_rtc::gui::Transform("Real q fb", [this]() { return real_qfb_; }),
                    mc_rtc::gui::ArrayLabel("Control v fb", [this]() { return control_vfb_; }),
                    mc_rtc::gui::ArrayLabel("Real v fb", [this]() { return real_vfb_; }),
                    mc_rtc::gui::ArrayLabel("Control vdot fb", [this]() { return control_vdotfb_; }),
                    mc_rtc::gui::ArrayLabel("Real vdot fb", [this]() { return real_vdotfb_; }));

  // Add PD gains ratio slider
  gui()->addElement({"HRP5pRLQPController", "PD Gains"},
                    mc_rtc::gui::NumberSlider(
                        "PD Gains Ratio", [this]() { return pdGainsRatio_; },
                        [this](double v)
                        {
                          pdGainsRatio_ = v;
                          kp = pdGainsRatio_ * kpBase_;
                          kd = sqrt(pdGainsRatio_) * kdBase_;
                          torqueJointTask->setStiffness(kp);
                          torqueJointTask->setDamping(kd);
                        },
                        0.0, 2.0),
                    mc_rtc::gui::Label("Current kp", kp), mc_rtc::gui::Label("Current kd", kd));

  gui()->addElement(
      {"ControlMode"},
      mc_rtc::gui::Button("Switch Control Mode",
                          [this]()
                          {
                            controlModeChanged_ = true;
                            isTorqueControl_ = !isTorqueControl_;
                          }),
      mc_rtc::gui::Label("Current Control Mode",
                         [this]() { return isTorqueControl_ ? "Torque Control" : "Position Control"; }),
      mc_rtc::gui::Button("Activate real floating base mode",
                          [this]()
                          {
                            controlModeChanged_ = true;
                            isFloatingBaseReal_ = !isFloatingBaseReal_;
                          }),
      mc_rtc::gui::Label("Floating base mode", [this]() { return isFloatingBaseReal_ ? "Real" : "Control"; }),
      mc_rtc::gui::Button("Toggle QP Control", [this]() { useQP_ = !useQP_; }),
      mc_rtc::gui::Label("QP Control", [this]() { return useQP_ ? "Enforced" : "Bypassed"; }),
      mc_rtc::gui::Button("Toggle Contact constraint",
                          [this]()
                          {
                            contactConstraintsAreEnabled_ = !contactConstraintsAreEnabled_;
                            contactModeChanged_ = true;
                          }),
      mc_rtc::gui::Label("Contact constraint",
                         [this]() { return contactConstraintsAreEnabled_ ? "Enabled" : "Disabled"; }),
      mc_rtc::gui::Button("Toggle print joint limits", [this]() { printLimits_ = !printLimits_; }),
      mc_rtc::gui::Label("Print joint limits", [this]() { return printLimits_ ? "Enabled" : "Disabled"; }),
      mc_rtc::gui::NumberSlider("nyquist_fraction", nyquistFraction_, 0.01, 0.99),
      mc_rtc::gui::Button("Toggle FB filter",
                          [this]() { openLoopRealFBlowPassFilterActive = !openLoopRealFBlowPassFilterActive; }),
      mc_rtc::gui::Label("FB filter", [this]() { return openLoopRealFBlowPassFilterActive ? "Enabled" : "Disabled"; }),
      mc_rtc::gui::Input("lp", lp), mc_rtc::gui::Input("lv", lv));

  gui()->addElement({"HRP5pRLQPController", "Velocity Command"},
                    mc_rtc::gui::ArrayInput("Current Velocity Command", {"vx", "vy", "yaw_rate"}, currentVelCmd),
                    mc_rtc::gui::ArrayLabel("Local Velocity", {"vx", "vy", "yaw_rate"}, localVelocity_),
                    mc_rtc::gui::ArrayLabel("Velocity Error", {"vx", "vy", "yaw_rate"}, velocityError_));

  gui()->addElement({"HRP5pRLQPController", "Contacts"},
                    mc_rtc::gui::Label("Left normal force [N]", [this]() { return footContacts[0].normalForce; }),
                    mc_rtc::gui::Label("Right normal force [N]", [this]() { return footContacts[1].normalForce; }),
                    mc_rtc::gui::Checkbox(
                        "QP contacts", [this]() { return qpContacts.enabled; },
                        [this]() { qpContacts.enabled = !qpContacts.enabled; }),
                    mc_rtc::gui::Checkbox(
                        "QP contact force offset", [this]() { return qpContacts.useOffset; },
                        [this]() { qpContacts.useOffset = !qpContacts.useOffset; }),
                    mc_rtc::gui::Checkbox(
                        "External torques in the dynamics (tau_ext)", [this]() { return compensateExtTorques_; },
                        [this]() { setCompensateExtTorques(!compensateExtTorques_); }),
                    mc_rtc::gui::Label("QP contacts [left, right]", [this]()
                                       { return fmt::format("[{}, {}]", qpContacts.active[0], qpContacts.active[1]); }),
                    mc_rtc::gui::NumberInput(
                        "Add force [N]", [this]() { return qpContacts.addForce; },
                        [this](double v) { qpContacts.addForce = std::max(v, qpContacts.removeForce + 1.0); }),
                    mc_rtc::gui::NumberInput(
                        "Remove force [N]", [this]() { return qpContacts.removeForce; },
                        [this](double v) { qpContacts.removeForce = std::min(v, qpContacts.addForce - 1.0); }));

  auto & robot = realRobot(robots()[0].name());
  for(const auto & ft_sensor : robot.forceSensors())
  {
    gui()->addElement({"HRP5pRLQPController", "FT Sensors", ft_sensor.name()},
                      mc_rtc::gui::Force(
                          ft_sensor.name(), [&ft_sensor, &robot]() { return ft_sensor.wrenchWithoutGravity(robot); },
                          [&ft_sensor, &robot]() { return robot.bodyPosW(ft_sensor.parent()); }));
    gui()->addElement({"HRP5pRLQPController", "Uncalibrated FT Sensors", ft_sensor.name()},
                      mc_rtc::gui::Force(
                          ft_sensor.name(), [&ft_sensor, &robot]() { return ft_sensor.wrench(); },
                          [&ft_sensor, &robot]() { return robot.bodyPosW(ft_sensor.parent()); }));
  }
}

void HRP5pRLQPController::configRL()
{
  mc_rtc::log::info("[HRP5pRLQPController] Loading RL policy [{}]: {}", currentPolicyIndex,
                    policyPaths_[currentPolicyIndex]);
  try
  {
    rlPolicy = std::make_unique<RLPolicyInterface>(policyPaths_[currentPolicyIndex]);
    if(rlPolicy)
    {
      mc_rtc::log::success("[HRP5pRLQPController] RL policy loaded successfully");
      // Initialize observation vector with the correct size from the loaded policy
      currentObservation = Eigen::VectorXd::Zero(rlPolicy->getObservationSize());
      mc_rtc::log::info("[HRP5pRLQPController] Initialized observation vector with size: {}",
                        rlPolicy->getObservationSize());
      currentAction = Eigen::VectorXd::Zero(rlPolicy->getActionSize());
      mc_rtc::log::info("[HRP5pRLQPController] Initialized action vector with size: {}", rlPolicy->getActionSize());
    }
    else
    {
      mc_rtc::log::error_and_throw("[HRP5pRLQPController] RL policy creation failed - policy is null");
    }
  }
  catch(const std::exception & e)
  {
    mc_rtc::log::error_and_throw("[HRP5pRLQPController] Failed to load RL policy: {}", e.what());
  }

  policyStepSize = config_("policies")[currentPolicyIndex]("policy_step_size", 1.0);
  const double physicsStepSize = config_("policies")[currentPolicyIndex]("physics_step_size", 1.0);
  if(physicsStepSize - timeStep > 1e-8)
  {
    mc_rtc::log::warning("[HRP5pRLQPController] Physics step size ({:.3f} s) is larger than controller time step "
                         "({:.3f} s). This may cause issues with the policy. Consider fixing the controller time step.",
                         physicsStepSize, timeStep);
  }

  refJointOrderRLAction = config_("policies")[currentPolicyIndex]("ref_joint_order", std::vector<std::string>{});
  if(refJointOrderRLAction.size() != size_t(rlPolicy->getActionSize()))
  {
    mc_rtc::log::error_and_throw("[HRP5pRLQPController] Reference joint order size ({}) does not match policy action "
                                 "size ({}). Please check the configuration.",
                                 refJointOrderRLAction.size(), rlPolicy->getActionSize());
  }

  // Create mapping from action indices to robot joint indices based on the reference joint order
  actionToDofMap.resize(refJointOrderRLAction.size(), -1); // Initialize with -1 to indicate unmapped actions
  for(size_t j = 0; j < refJointOrderRLAction.size(); ++j)
  {
    for(int i = 0; i < nbActuatedJoints; ++i)
    {
      if(jointNames[i] == refJointOrderRLAction[j])
      {
        actionToDofMap[j] = i;
        // mc_rtc::log::info("[HRP5pRLQPController] Mapping action index {} to joint[{}] '{}'", j, i, jointNames[i]);
        break;
      }
    }
  }

  // Create mapping between RL framework joint order and mc_rtc joint indices, this is useful for correctly ordering the
  // observation and action vectors according to the robot's joint order in mc_rtc.
  auto q0_map_cfg = config_("policies")[currentPolicyIndex]("q0");
  std::vector<std::string> keys = q0_map_cfg.keys(); // this preserves order

  if(keys.size() != static_cast<size_t>(nbActuatedJoints))
  {
    mc_rtc::log::error_and_throw("[HRP5pRLQPController] The number of joints in q0 config ({}) does not match the "
                                 "robot's dof number ({}). Please check the configuration.",
                                 keys.size(), nbActuatedJoints);
  }

  // Compare if q0 order matches mc_rtc joint order, just to log it since the mapping will be created anyway.
  bool orderMatches = true;
  for(size_t i = 0; i < keys.size(); ++i)
  {
    if(keys[i] != jointNames[i])
    {
      orderMatches = false;
      break;
    }
  }
  if(orderMatches)
    mc_rtc::log::info(
        "[HRP5pRLQPController] The order of joints in q0 config matches the robot's joint order in mc_rtc.");

  // rlFrameworkToMcRtcJointMap.resize(dofNumber, -1); // Initialize with -1 to indicate unmapped joints
  mcRtcToRLFrameworkJointMap.resize(nbActuatedJoints, -1);
  int j = 0;
  for(const auto & key : keys)
  {
    for(int i = 0; i < nbActuatedJoints; ++i)
    {
      if(jointNames[i] == key)
      {
        // rlFrameworkToMcRtcJointMap[j] = i;
        mcRtcToRLFrameworkJointMap[i] = j;
        break;
      }
    }
    j++;
  }

  for(int i = 0; i < nbActuatedJoints; ++i)
  {
    if(mcRtcToRLFrameworkJointMap[i] == -1)
    {
      mc_rtc::log::error_and_throw("[HRP5pRLQPController] Joint '{}' was not properly mapped!", jointNames[i]);
    }
  }
}

void HRP5pRLQPController::useTorqueJointTask(bool use)
{
  if(use && !torqueJointTask->inSolver())
  {
    solver().addTask(torqueJointTask);
  }
  else if(!use && torqueJointTask->inSolver())
  {
    solver().removeTask(torqueJointTask);
  }
}

bool HRP5pRLQPController::manageModeSwitching()
{
  if(controlModeChanged_)
  {
    if(isTorqueControl_)
    {
      mc_rtc::log::info("[HRP5pRLQPController] Switching to Torque Control");
      datastore().assign<std::string>("ControlMode", "Torque");
    }
    else
    {
      mc_rtc::log::info("[HRP5pRLQPController] Switching to Position Control");
      datastore().assign<std::string>("ControlMode", "Position");
    }
    controlModeChanged_ = false;
  }

  if(isTorqueControl_)
  {
    return mc_control::fsm::Controller::run(mc_solver::FeedbackType::ClosedLoopIntegrateReal);
    // return mc_control::fsm::Controller::run(mc_solver::FeedbackType::ClosedLoop);
  }
  if(isFloatingBaseReal_)
  {
    solver().setNyquistFraction(nyquistFraction_);
    solver().setOpenLoopRealFBlowPassFilterActive(openLoopRealFBlowPassFilterActive);
    solver().setLv(1 - exp(-2 * M_PI * lv * timeStep));
    solver().setLp(1 - exp(-2 * M_PI * lp * timeStep));
    return mc_control::fsm::Controller::run(mc_solver::FeedbackType::OpenLoopWithRealFloatingBase);
  }
  else
  {
    return mc_control::fsm::Controller::run();
  }
}

void HRP5pRLQPController::activateTorqueControl(bool activate)
{
  if(activate && !isTorqueControl_)
  {
    isTorqueControl_ = true;
    isFloatingBaseReal_ = false;
    controlModeChanged_ = true;
  }
  else if(!activate && isTorqueControl_)
  {
    isTorqueControl_ = false;
    controlModeChanged_ = true;
  }
}

void HRP5pRLQPController::activateFloatingBaseReal(bool activate)
{
  if(activate && !isFloatingBaseReal_)
  {
    isFloatingBaseReal_ = true;
    isTorqueControl_ = false;
    controlModeChanged_ = true;
  }
  else if(!activate && isFloatingBaseReal_)
  {
    isFloatingBaseReal_ = false;
    controlModeChanged_ = true;
  }
}

void HRP5pRLQPController::computeLimits()
{
  const double epsilon = 1e-5;

  auto & robot = robots()[0];
  const auto & currentPos = robot.q();
  const auto & currentVel = robot.alpha();
  const auto & currentTau = robot.jointTorque();

  const auto & qLimLower = robot.ql();
  const auto & qLimUpper = robot.qu();

  const auto & qDotLimLower = robot.vl();
  const auto & qDotLimUpper = robot.vu();

  const auto & tauLimLower = robot.tl();
  const auto & tauLimUpper = robot.tu();

  const auto & tauDLimLower = robot.tdl();
  const auto & tauDLimUpper = robot.tdu();

  for(std::string joint : robot.refJointOrder())
  {
    // Skip joints not present in the multibody chain (e.g. finger joints)
    if(!robot.hasJoint(joint))
    {
      continue;
    }

    int i = robot.jointIndexByName(joint);

    // Skip fixed joints or multi-dof joints (no scalar limits)
    if(qLimLower[i].empty() || qLimUpper[i].empty())
    {
      continue;
    }

    const double ds = dsPercent_ * (qLimUpper[i][0] - qLimLower[i][0]);
    const double posLimitUp = qLimUpper[i][0] - ds;
    const double posLimitLow = qLimLower[i][0] + ds;
    const double velLimitUp = velPercent_ * qDotLimUpper[i][0];
    const double velLimitLow = velPercent_ * qDotLimLower[i][0];
    const double tauLimitUp = tauLimUpper[i][0];
    const double tauLimitLow = tauLimLower[i][0];
    const double tauDLimitUp = tauDLimUpper[i][0];
    const double tauDLimitLow = tauDLimLower[i][0];
    const double currentTauD = (currentTau[i][0] - tauOut_[i][0]) / timeStep;

    if(currentPos[i][0] > posLimitUp + epsilon)
    {
      mc_rtc::log::warning("Joint {} position upper limit breached: currentPos = {}, limit = {}", joint,
                           currentPos[i][0], posLimitUp);
    }
    if(currentPos[i][0] < posLimitLow - epsilon)
    {
      mc_rtc::log::warning("Joint {} position lower limit breached: currentPos = {}, limit = {}", joint,
                           currentPos[i][0], posLimitLow);
    }
    if(currentVel[i][0] > velLimitUp + epsilon)
    {
      mc_rtc::log::warning("Joint {} velocity upper limit breached: currentVel = {}, limit = {}", joint,
                           currentVel[i][0], velLimitUp);
    }
    if(currentVel[i][0] < velLimitLow - epsilon)
    {
      mc_rtc::log::warning("Joint {} velocity lower limit breached: currentVel = {}, limit = {}", joint,
                           currentVel[i][0], velLimitLow);
    }
    if(currentTau[i][0] > tauLimitUp + epsilon)
    {
      mc_rtc::log::warning("Joint {} torque upper limit breached: currentTau = {}, limit = {}", joint, currentTau[i][0],
                           tauLimitUp);
    }
    if(currentTau[i][0] < tauLimitLow - epsilon)
    {
      mc_rtc::log::warning("Joint {} torque lower limit breached: currentTau = {}, limit = {}", joint, currentTau[i][0],
                           tauLimitLow);
    }
    // if(currentTauD > tauDLimitUp + epsilon)
    // {
    //   mc_rtc::log::warning("Joint {} torque derivative upper limit breached: currentTauD = {}, limit = {}", joint,
    //   currentTauD,
    //                        tauDLimitUp);
    // }
    // if(currentTauD < tauDLimitLow - epsilon)
    // {
    //   mc_rtc::log::warning("Joint {} torque derivative lower limit breached: currentTauD = {}, limit = {}", joint,
    //   currentTauD,
    //                        tauDLimitLow);
    // }
  }

  tauOut_ = currentTau;
}

void HRP5pRLQPController::setHighPDGains(bool high)
{
  if(high)
  {
    kp = highKpBase_;
    kd = highKdBase_;
  }
  else
  {
    kp = pdGainsRatio_ * kpBase_;
    kd = sqrt(pdGainsRatio_) * kdBase_;
  }
  torqueJointTask->setStiffness(kp);
  torqueJointTask->setDamping(kd);
}

void HRP5pRLQPController::activateContactConstraints(bool activate)
{
  if(activate && !contactConstraintsAreEnabled_)
  {
    contactConstraintsAreEnabled_ = true;
    contactModeChanged_ = true;
  }
  else if(!activate && contactConstraintsAreEnabled_)
  {
    contactConstraintsAreEnabled_ = false;
    contactModeChanged_ = true;
  }
}

void HRP5pRLQPController::activateQPControl(bool activate)
{
  if(activate && !useQP_)
  {
    useQP_ = true;
  }
  else if(!activate && useQP_)
  {
    useQP_ = false;
  }
}

void HRP5pRLQPController::activateExternalTorqueComputation(bool activate)
{
  if(activate != datastore().call<bool>("EF_Estimator::isActive"))
  {
    datastore().call("EF_Estimator::toggleActive");
  }
}

void HRP5pRLQPController::RLuseJoyStickInputs()
{
  // Get joystick functions
  auto & stickFunc = datastore().get<std::function<Eigen::Vector2d(joystickAnalogicInputs)>>("Joystick::Stick");

  // Read sticks values
  leftStick_ = stickFunc(joystickAnalogicInputs::L_STICK);
  // Apply dead zone
  double vel_x = 0.0;
  if(std::abs(leftStick_(0) - 0.5) > joystickDeadZone_)
  {
    vel_x = (leftStick_(0) - 0.5) * 2.0 * maxVelCmd_;
  }
  double vel_y = 0.0;
  if(std::abs(leftStick_(1) - 0.5) > joystickDeadZone_)
  {
    vel_y = (leftStick_(1) - 0.5) * 2.0 * maxVelCmd_;
  }
  currentVelCmd[0] = vel_x;
  currentVelCmd[1] = vel_y;

  rightStick_ = stickFunc(joystickAnalogicInputs::R_STICK);
  double yaw_cmd = 0.0;
  if(std::abs(rightStick_(1) - 0.5) > joystickDeadZone_)
  {
    yaw_cmd = (rightStick_(1) - 0.5) * 2.0 * maxYawCmd_;
  }
  currentVelCmd[2] = yaw_cmd;

  // Read D-pad buttons
  directionButtons_ = {datastore().get<bool>("Joystick::UpPad"), datastore().get<bool>("Joystick::DownPad"),
                       datastore().get<bool>("Joystick::LeftPad"), datastore().get<bool>("Joystick::RightPad")};

  for(size_t i = 0; i < directionButtons_.size(); ++i)
  {
    if(directionButtons_[i])
    {
      switch(i)
      {
        case 0: // Up
          currentVelCmd[0] += 1.0 * maxVelCmd_;
          break;
        case 1: // Down
          currentVelCmd[0] -= 1.0 * maxVelCmd_;
          break;
        case 2: // Left
          currentVelCmd[1] += 1.0 * maxVelCmd_;
          break;
        case 3: // Right
          currentVelCmd[1] -= 1.0 * maxVelCmd_;
          break;
        default:
          break;
      }
    }
  }
}

void HRP5pRLQPController::updateDynamicConstraints()
{
  if(dynamicsConstraint)
  {
    solver().removeConstraintSet(dynamicsConstraint);
  }
  dynamicsConstraint = mc_rtc::unique_ptr<mc_solver::DynamicsConstraint>(new mc_solver::DynamicsConstraint(
      robots(), 0, {diPercent_, dsPercent_, 0.0, zeta_jointLimit_, lambda_jointLimit_}, velPercent_,
      compensateExtTorques_, true, false));
  solver().addConstraintSet(dynamicsConstraint);
}

void HRP5pRLQPController::setCompensateExtTorques(bool compensate)
{
  if(compensate == compensateExtTorques_)
  {
    return;
  }
  compensateExtTorques_ = compensate;
  updateDynamicConstraints();
  mc_rtc::log::info("[HRP5pRLQPController] External torques (tau_ext) {} the dynamics constraint",
                    compensate ? "added to" : "removed from");
}

void HRP5pRLQPController::initializeFootContacts()
{
  const mc_rtc::Configuration c =
      config_.has("contact_estimation") ? config_("contact_estimation") : mc_rtc::Configuration{};
  std::vector<std::string> frames = {"Lleg_Link5", "Rleg_Link5"};
  if(c.has("frames"))
  {
    frames = c("frames").operator std::vector<std::string>();
  }
  if(frames.size() != 2)
  {
    mc_rtc::log::error_and_throw("[HRP5pRLQPController] contact_estimation: frames must hold [left, right]");
  }
  c("pinv_damping", contactPinvDamping_);

  const auto & mb = robot().mb();
  for(size_t i = 0; i < footContacts.size(); ++i)
  {
    auto & fc = footContacts[i];
    fc = FootContact{};
    fc.frame = frames[i];
    if(!robot().hasFrame(fc.frame))
    {
      mc_rtc::log::error_and_throw("[HRP5pRLQPController] Foot frame {} not found in {}", fc.frame, robot().name());
    }
    // Actuated joints on the path from the floating base to the foot
    rbd::Jacobian jac(mb, robot().frame(fc.frame).body());
    for(int jIdx : jac.jointsPath())
    {
      if(mb.joint(jIdx).dof() == 1)
      {
        fc.legJoints.push_back(mb.joint(jIdx).name());
      }
    }
    mc_rtc::log::info("[HRP5pRLQPController] Foot {}: {} leg joints", fc.frame, fc.legJoints.size());
  }
}

void HRP5pRLQPController::updateFootContacts()
{
  // Real robot: in position control (RLPos) the control robot joints are the integrated QP output, not the encoders.
  // The observer writes the same tau_ext to the control and real robots.
  const auto & rob = realRobot(robots()[0].name());
  const auto & tauExt = rob.externalTorques();
  const auto & mb = rob.mb();
  const auto & mbc = rob.mbc();

  for(auto & fc : footContacts)
  {
    if(tauExt.size() != mb.nrDof())
    {
      fc.wrench = sva::ForceVecd::Zero();
      fc.normalForce = 0.0;
      continue;
    }
    const auto & frame = rob.frame(fc.frame);
    // Body Jacobian (body frame) restricted to the leg joints: depends on the leg encoders only
    rbd::Jacobian jac(mb, frame.body());
    const Eigen::MatrixXd & Jb = jac.bodyJacobian(mb, mbc);
    Eigen::MatrixXd J(6, static_cast<Eigen::Index>(fc.legJoints.size()));
    Eigen::VectorXd tau(J.cols());
    int col = 0;
    Eigen::Index k = 0;
    for(int jIdx : jac.jointsPath())
    {
      const int dof = mb.joint(jIdx).dof();
      if(dof == 1)
      {
        J.col(k) = Jb.col(col);
        tau(k) = tauExt(mb.jointPosInDof(jIdx));
        ++k;
      }
      col += dof;
    }
    // tau_ext,leg = J^T f  ->  f = (J J^T + lambda^2 I)^{-1} J tau_ext,leg (body frame, body origin)
    const double l2 = contactPinvDamping_ * contactPinvDamping_;
    const Eigen::Matrix6d A = J * J.transpose() + l2 * Eigen::Matrix6d::Identity();
    const Eigen::Vector6d f = A.ldlt().solve(J * tau);
    // Express it in the foot frame (sole normal = frame z)
    fc.wrench = frame.X_b_f().dualMul(sva::ForceVecd(f));
    fc.normalForce = std::max(0.0, fc.wrench.force().z()); // no filtering: the contact switch must not be delayed
  }
}

void HRP5pRLQPController::initializeQPContacts()
{
  auto & qc = qpContacts;
  if(config_.has("qp_contacts"))
  {
    const auto c = config_("qp_contacts");
    c("enabled", qc.enabled);
    if(c.has("surfaces"))
    {
      const std::vector<std::string> surfaces = c("surfaces");
      if(surfaces.size() != 2)
      {
        mc_rtc::log::error_and_throw("[HRP5pRLQPController] qp_contacts: surfaces must hold [left, right]");
      }
      qc.surfaces = {surfaces[0], surfaces[1]};
    }
    c("env_robot", qc.envRobot);
    c("env_surface", qc.envSurface);
    c("friction", qc.friction);
    c("add_force", qc.addForce);
    c("remove_force", qc.removeForce);
    c("offset", qc.useOffset);
    c("cop_margin", qc.copMargin);
    c("cop_keep_margin", qc.copKeepMargin);
    c("friction_margin", qc.frictionMargin);
  }
  if(qc.copKeepMargin >= qc.copMargin)
  {
    mc_rtc::log::error_and_throw("[HRP5pRLQPController] qp_contacts: cop_keep_margin ({}) must be < cop_margin ({})",
                                 qc.copKeepMargin, qc.copMargin);
  }
  if(qc.addForce <= qc.removeForce)
  {
    mc_rtc::log::error_and_throw("[HRP5pRLQPController] qp_contacts: add_force ({}) must be > remove_force ({})",
                                 qc.addForce, qc.removeForce);
  }
  for(size_t i = 0; i < qc.surfaces.size(); ++i)
  {
    const auto & name = qc.surfaces[i];
    if(!robot().hasSurface(name))
    {
      mc_rtc::log::error_and_throw("[HRP5pRLQPController] qp_contacts: no surface {} in {}", name, robot().name());
    }
    if(robot().surface(name).bodyName() != robot().frame(footContacts[i].frame).body())
    {
      mc_rtc::log::error_and_throw("[HRP5pRLQPController] qp_contacts: surface {} is not on the foot body {}", name,
                                   robot().frame(footContacts[i].frame).body());
    }
    // Sole bounds in the surface frame (CoP limits of the contact), from the surface points (body frame)
    const sva::PTransformd X_s_b = robot().frame(name).X_b_f().inv();
    qc.copMin[i] = Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity());
    qc.copMax[i] = -qc.copMin[i];
    const mc_rbdyn::Surface & surface = robot().surface(name);
    for(const auto & X_b_p : surface.points())
    {
      const Eigen::Vector2d p = (X_b_p * X_s_b).translation().head<2>();
      qc.copMin[i] = qc.copMin[i].cwiseMin(p);
      qc.copMax[i] = qc.copMax[i].cwiseMax(p);
    }
    mc_rtc::log::info("[HRP5pRLQPController] qp_contacts: {} sole x [{:.3f}, {:.3f}] y [{:.3f}, {:.3f}]", name,
                      qc.copMin[i].x(), qc.copMax[i].x(), qc.copMin[i].y(), qc.copMax[i].y());
  }
  mc_rtc::log::info("[HRP5pRLQPController] QP foot contacts {} (add > {} N, remove < {} N, offset {})",
                    qc.enabled ? "enabled" : "disabled", qc.addForce, qc.removeForce, qc.useOffset);
}

void HRP5pRLQPController::updateQPContacts()
{
  auto & qc = qpContacts;
  // Contact wrench estimate in each surface frame (foot frame -> body frame -> surface frame)
  for(size_t i = 0; i < qc.active.size(); ++i)
  {
    const sva::ForceVecd wBody = robot().frame(footContacts[i].frame).X_b_f().transMul(footContacts[i].wrench);
    qc.estimate[i] = robot().frame(qc.surfaces[i]).X_b_f().dualMul(wBody);
  }

  // A flat sole contact is kept while the estimated wrench is in its contact wrench cone: normal force, CoP in the
  // sole and friction. Outside of it the foot is rolling (heel/toe) or slipping and a fixed contact (zero
  // acceleration, CoP in the sole) would fight the motion: the foot goes back to the model without QP contact.
  bool changed = false;
  for(size_t i = 0; i < qc.active.size(); ++i)
  {
    const auto & w = qc.estimate[i];
    const double fz = w.force().z();
    qc.cop[i] = fz > 1e-6 ? Eigen::Vector2d(-w.couple().y() / fz, w.couple().x() / fz) : Eigen::Vector2d::Zero();
    qc.frictionRatio[i] = fz > 1e-6 ? w.force().head<2>().norm() / fz : std::numeric_limits<double>::infinity();
    auto inSole = [&](double margin)
    {
      return qc.cop[i].x() > qc.copMin[i].x() + margin && qc.cop[i].x() < qc.copMax[i].x() - margin
             && qc.cop[i].y() > qc.copMin[i].y() + margin && qc.cop[i].y() < qc.copMax[i].y() - margin;
    };
    const bool keep = fz > qc.removeForce && inSole(qc.copKeepMargin) && qc.frictionRatio[i] < qc.friction;
    const bool add = fz > qc.addForce && inSole(qc.copMargin) && qc.frictionRatio[i] < qc.frictionMargin * qc.friction;
    qc.detected[i] = qc.detected[i] ? keep : add;
    // The fixed contacts of the Initial state (contactConstraintsAreEnabled_) own the foot contacts
    const bool want = qc.enabled && !contactConstraintsAreEnabled_ && qc.detected[i];
    if(want == qc.active[i])
    {
      continue;
    }
    if(want)
    {
      addContact({robot().name(), qc.envRobot, qc.surfaces[i], qc.envSurface, qc.friction});
    }
    else
    {
      removeContact({robot().name(), qc.envRobot, qc.surfaces[i], qc.envSurface});
    }
    qc.active[i] = want;
    changed = true;
  }
  // Apply the contact changes now so that the offsets below reach the contacts solved in this iteration
  if(changed)
  {
    updateContacts();
  }

  auto & dyn = dynamicsConstraint->dynamicFunction();
  for(size_t i = 0; i < qc.active.size(); ++i)
  {
    qc.offset[i] = qc.active[i] && qc.useOffset ? qc.estimate[i] : sva::ForceVecd::Zero();
    if(qc.active[i])
    {
      dyn.contactForceOffset(robot().frame(qc.surfaces[i]), qc.offset[i]);
    }
  }
}
