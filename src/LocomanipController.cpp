#include <mc_rtc/gui/Checkbox.h>
#include <mc_rtc/gui/Label.h>
#include <mc_rtc/gui/NumberInput.h>
#include <mc_tasks/FirstOrderImpedanceTask.h>
#include <mc_tasks/ImpedanceTask.h>
#include <mc_tasks/MetaTaskLoader.h>

#include <RBDyn/FK.h>
#include <RBDyn/FV.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <BaselineWalkingController/FootManager.h>

#include <LocomanipController/LocomanipController.h>
#include <LocomanipController/ManipManager.h>
#include <LocomanipController/centroidal/CentroidalManagerPreviewControlExtZmp.h>

using namespace LMC;

LocomanipController::LocomanipController(mc_rbdyn::RobotModulePtr rm,
                                         double dt,
                                         const mc_rtc::Configuration & _config,
                                         bool allowEmptyManager)
: BWC::BaselineWalkingController(rm,
                                 dt,
                                 _config,
                                 // Merge etc/robots/<module>.yaml at the root before fsm::Controller
                                 // loads `states`, so a per-robot file can configure states (as
                                 // LogisticController).
                                 mc_control::ControllerParameters{}.load_robot_config_into({}).overwrite_config(true),
                                 true)
{
  // Setup tasks
  if(config().has("HandTaskList"))
  {
    for(const auto & handTaskConfig : config()("HandTaskList"))
    {
      Hand hand = strToHand(handTaskConfig("hand"));
      handTasks_.emplace(hand,
                         mc_tasks::MetaTaskLoader::load<mc_tasks::force::ImpedanceTask>(solver(), handTaskConfig));
      handTasks_.at(hand)->name("HandTask_" + std::to_string(hand));
    }
  }
  else
  {
    mc_rtc::log::warning("[LocomanipController] HandTaskList configuration is missing.");
  }

  // Setup managers
  if(!centroidalManager_)
  {
    if(config().has("CentroidalManager"))
    {
      std::string centroidalManagerMethod = config()("CentroidalManager")("method", std::string(""));
      if(centroidalManagerMethod == "PreviewControlExtZmp")
      {
        centroidalManager_ =
            std::make_shared<CentroidalManagerPreviewControlExtZmp>(this, config()("CentroidalManager"));
      }
      else
      {
        if(!allowEmptyManager)
        {
          mc_rtc::log::error_and_throw("[LocomanipController] Invalid centroidalManagerMethod: {}.",
                                       centroidalManagerMethod);
        }
      }
    }
    else
    {
      mc_rtc::log::warning("[LocomanipController] CentroidalManager configuration is missing.");
    }
  }
  if(config().has("ManipManager"))
  {
    manipManager_ = std::make_shared<ManipManager>(this, config()("ManipManager"));
  }
  else
  {
    mc_rtc::log::warning("[LocomanipController] ManipManager configuration is missing.");
  }

  if(config().has("DemoFSM"))
  {
    const auto demo = config()("DemoFSM");
    factory_.load(demo("states"));
    executor_.init(*this, demo);
  }
  datastore().make_call("Locomanip::objectReferencePosition", [this]() -> Eigen::Vector3d
                       { return obj().posW().translation(); });
  datastore().make_call("Locomanip::objectReferenceRpy", [this]() -> Eigen::Vector3d
                       { return mc_rbdyn::rpyFromMat(obj().posW().rotation()); });
  datastore().make_call("Locomanip::leftPhase", [this]() -> double
                       { return manipManager_ ? manipManager_->numericPhase(Hand::Left) : 0.0; });
  datastore().make_call("Locomanip::rightPhase", [this]() -> double
                       { return manipManager_ ? manipManager_->numericPhase(Hand::Right) : 0.0; });
  const auto completion = config()("CompletionState", std::string{});
  datastore().make_call("Locomanip::complete", [this, completion]() -> double
                       { return !completion.empty() && executor_.state() == completion ? 1.0 : 0.0; });
  datastore().make_call("Locomanip::setMotionScale", [this](double scale) { manipManager_->setMotionScale(scale); });
  datastore().make_call("Locomanip::motionScale", [this]() -> double { return manipManager_->motionScale(); });
  datastore().make_call("Locomanip::motionState", [this]() -> double { return manipManager_->motionState(); });

  datastore().make_call("Locomanip::motionRequestScale",
                        [this]() -> double { return manipManager_->motionRequestScale(); });
  datastore().make_call("Locomanip::motionFilteredScale",
                        [this]() -> double { return manipManager_->motionFilteredScale(); });
  datastore().make_call("Locomanip::motionRequestDelay",
                        [this]() -> double { return manipManager_->motionRequestDelay(); });
  datastore().make_call("Locomanip::motionStopCount", [this]() -> double { return manipManager_->motionStopCount(); });

  // Position control plus feedforward torque
  if(config().has("TorqueFeedforward"))
  {
    torqueFeedforwardConfig_.load(config()("TorqueFeedforward"));
  }
  torqueFeedforwardId_ = std::make_shared<rbd::InverseDynamics>(robot().mb());
  torqueFeedforwardTau_.setZero(static_cast<Eigen::Index>(robot().refJointOrder().size()));
  torqueFeedforwardOffset_.setZero(static_cast<Eigen::Index>(robot().refJointOrder().size()));
  torqueFeedforwardCommand_.setZero(static_cast<Eigen::Index>(robot().refJointOrder().size()));
  logger().addLogEntry("TorqueFeedforward_enable", this, [this]() { return torqueFeedforwardConfig_.enable; });
  logger().addLogEntry("TorqueFeedforward_interfaceGains", this, [this]() { return torqueFeedforwardInterfaceGains_; });
  logger().addLogEntry("TorqueFeedforward_tau", this,
                       [this]() -> const Eigen::VectorXd & { return torqueFeedforwardTau_; });
  logger().addLogEntry("TorqueFeedforward_offset", this,
                       [this]() -> const Eigen::VectorXd & { return torqueFeedforwardOffset_; });
  logger().addLogEntry("TorqueFeedforward_command", this,
                       [this]() -> const Eigen::VectorXd & { return torqueFeedforwardCommand_; });
  logger().addLogEntry("TorqueFeedforward_baseResidual", this,
                       [this]() -> const sva::ForceVecd & { return torqueFeedforwardBaseResidual_; });
  logger().addLogEntry("TorqueFeedforward_ramp", this, [this]() { return torqueFeedforwardRamp_; });
  for(const auto & foot : BWC::Feet::Both)
  {
    torqueFeedforwardFootWrench_[foot] = sva::ForceVecd::Zero();
    logger().addLogEntry("TorqueFeedforward_footWrench_" + std::to_string(foot), this,
                         [this, foot]() -> const sva::ForceVecd & { return torqueFeedforwardFootWrench_.at(foot); });
  }
  logger().addLogEntry("TorqueFeedforward_zmp", this,
                       [this]() -> const Eigen::Vector3d & { return torqueFeedforwardZmp_; });
  logger().addLogEntry("TorqueFeedforward_horizontalForce", this,
                       [this]() -> const Eigen::Vector2d & { return torqueFeedforwardHorizontalForce_; });
  gui()->addElement(
      this, {name(), "TorqueFeedforward"},
      mc_rtc::gui::Checkbox(
          "enable", [this]() { return torqueFeedforwardConfig_.enable; },
          [this]() { torqueFeedforwardConfig_.enable = !torqueFeedforwardConfig_.enable; }),
      mc_rtc::gui::Checkbox(
          "includeMotion", [this]() { return torqueFeedforwardConfig_.includeMotion; },
          [this]() { torqueFeedforwardConfig_.includeMotion = !torqueFeedforwardConfig_.includeMotion; }),
      mc_rtc::gui::Checkbox(
          "horizontalForceFromZmp", [this]() { return torqueFeedforwardConfig_.horizontalForceFromZmp; },
          [this]()
          {
            // It only acts with shareHorizontalForce
            torqueFeedforwardConfig_.horizontalForceFromZmp =
                !torqueFeedforwardConfig_.horizontalForceFromZmp && torqueFeedforwardConfig_.shareHorizontalForce;
          }),
      mc_rtc::gui::NumberInput(
          "feedforwardScale", [this]() { return torqueFeedforwardConfig_.feedforwardScale; },
          [this](double v) { torqueFeedforwardConfig_.feedforwardScale = v; }),
      mc_rtc::gui::NumberInput(
          "maxOffset [rad]", [this]() { return torqueFeedforwardConfig_.maxOffset; },
          [this](double v) { torqueFeedforwardConfig_.maxOffset = std::max(v, 0.0); }),
      mc_rtc::gui::NumberInput(
          "wrenchCutoffFrequency [Hz]", [this]() { return torqueFeedforwardConfig_.wrenchCutoffFrequency; },
          [this](double v) { torqueFeedforwardConfig_.wrenchCutoffFrequency = v; }),
      mc_rtc::gui::NumberInput(
          "rampDuration [s]", [this]() { return torqueFeedforwardConfig_.rampDuration; },
          [this](double v) { torqueFeedforwardConfig_.rampDuration = v; }),
      mc_rtc::gui::Label("ramp", [this]() { return torqueFeedforwardRamp_; }),
      mc_rtc::gui::Label("mode", [this]() { return torqueFeedforwardConfig_.mode; }),
      mc_rtc::gui::Label("PD gains from", [this]() -> std::string
                         {
                           if(torqueFeedforwardWaitingForGains_) { return "unavailable"; }
                           return torqueFeedforwardInterfaceGains_ ? "interface" : "config";
                         }));

  mc_rtc::log::success("[LocomanipController] Constructed.");
}

void LocomanipController::TorqueFeedforwardConfig::load(const mc_rtc::Configuration & mcRtcConfig)
{
  mcRtcConfig("enable", enable);
  mcRtcConfig("mode", mode);
  if(mode != "PositionOffset" && mode != "Torque")
  {
    mc_rtc::log::error_and_throw(
        "[LocomanipController] TorqueFeedforward mode must be PositionOffset or Torque, not {}.", mode);
  }
  mcRtcConfig("includeMotion", includeMotion);
  mcRtcConfig("feedforwardScale", feedforwardScale);
  mcRtcConfig("maxHorizontalForceRatio", maxHorizontalForceRatio);
  mcRtcConfig("shareHorizontalForce", shareHorizontalForce);
  mcRtcConfig("horizontalForceFromZmp", horizontalForceFromZmp);
  if(horizontalForceFromZmp && !shareHorizontalForce)
  {
    mc_rtc::log::error_and_throw(
        "[LocomanipController] TorqueFeedforward horizontalForceFromZmp requires shareHorizontalForce.");
  }
  mcRtcConfig("maxOffset", maxOffset);
  if(!std::isfinite(maxOffset) || maxOffset < 0.0)
  {
    mc_rtc::log::error_and_throw("[LocomanipController] TorqueFeedforward maxOffset must be finite and nonnegative.");
  }
  mcRtcConfig("wrenchCutoffFrequency", wrenchCutoffFrequency);
  mcRtcConfig("rampDuration", rampDuration);
  if(!std::isfinite(wrenchCutoffFrequency) || !std::isfinite(rampDuration))
  {
    mc_rtc::log::error_and_throw(
        "[LocomanipController] TorqueFeedforward wrenchCutoffFrequency and rampDuration must be finite.");
  }
  if(mcRtcConfig.has("kp"))
  {
    kp = static_cast<std::map<std::string, double>>(mcRtcConfig("kp"));
  }
  if(mcRtcConfig.has("kd"))
  {
    kd = static_cast<std::map<std::string, double>>(mcRtcConfig("kd"));
  }
}

void LocomanipController::reset(const mc_control::ControllerResetData & resetData)
{
  // The reset sets the joint positions: there is no offset to remove anymore
  torqueFeedforwardApplied_ = false;
  clearTorqueCommand();
  torqueFeedforwardWaitingForGains_ = false;
  // The ramp and the wrench filter start over
  torqueFeedforwardTime_ = 0.0;
  torqueFeedforwardRamp_ = 0.0;
  torqueFeedforwardFilterReady_ = false;

  BaselineWalkingController::reset(resetData);

  mc_rtc::log::success("[LocomanipController] Reset.");
}

void LocomanipController::applyTorqueFeedforward()
{
  auto & robot = this->robot();
  const auto & refJointOrder = robot.refJointOrder();
  const bool torqueMode = torqueFeedforwardConfig_.mode == "Torque";

  torqueFeedforwardTau_.setZero();
  torqueFeedforwardOffset_.setZero();
  torqueFeedforwardCommand_.setZero();

  // Ramp up after a reset or enabling, so the first cycles do not start at full torque
  torqueFeedforwardTime_ += dt();
  const double rampDuration = torqueFeedforwardConfig_.rampDuration;
  torqueFeedforwardRamp_ = rampDuration > 0.0 ? std::clamp(torqueFeedforwardTime_ / rampDuration, 0.0, 1.0) : 1.0;

  // Low-pass filter of the target foot wrenches (foot frame): they follow the DCM feedback on the measured CoM
  // velocity, and unfiltered they close a loop through the legs (see TorqueFeedforwardConfig::wrenchCutoffFrequency)
  const double cutoff = torqueFeedforwardConfig_.wrenchCutoffFrequency;
  const double filterGain = cutoff > 0.0 ? dt() / (dt() + 1.0 / (2.0 * M_PI * cutoff)) : 1.0;
  for(const auto & foot : BWC::Feet::Both)
  {
    const sva::ForceVecd & target = footTasks_.at(foot)->targetWrench();
    auto & filtered = torqueFeedforwardFootWrench_.at(foot);
    filtered = torqueFeedforwardFilterReady_
                   ? sva::ForceVecd(filtered.vector() + filterGain * (target.vector() - filtered.vector()))
                   : target;
  }
  torqueFeedforwardFilterReady_ = true;

  // The PD gains the interface applies, so that the offset gives exactly the torque
  std::vector<double> kp, kd;
  auto validTorqueGains = [&]()
  {
    if(kp.size() != refJointOrder.size() || kd.size() != refJointOrder.size()) { return false; }

    bool hasControlledJoint = false;
    for(size_t i = 0; i < refJointOrder.size(); i++)
    {
      const auto & jointName = refJointOrder[i];
      if(!robot.hasJoint(jointName)) { continue; }
      const auto jointIdx = robot.jointIndexByName(jointName);
      if(robot.mbc().q[jointIdx].size() != 1 || robot.mb().joint(jointIdx).dof() != 1) { continue; }

      hasControlledJoint = true;
      if(!std::isfinite(kp[i]) || kp[i] <= 0.0 || !std::isfinite(kd[i]) || kd[i] < 0.0) { return false; }
    }
    return hasControlledJoint;
  };
  const std::string gainsCall = robot.name() + "::GetPDGains";
  torqueFeedforwardInterfaceGains_ =
      datastore().has(gainsCall)
      && datastore().call<bool, std::vector<double> &, std::vector<double> &>(gainsCall, kp, kd)
      && kp.size() == refJointOrder.size() && (!torqueMode || validTorqueGains());
  if(!torqueFeedforwardInterfaceGains_)
  {
    const auto & config = torqueFeedforwardConfig_;
    const double missingGain = std::numeric_limits<double>::quiet_NaN();
    kp.assign(refJointOrder.size(), missingGain);
    kd.assign(refJointOrder.size(), missingGain);
    for(size_t i = 0; i < refJointOrder.size(); i++)
    {
      const auto & jointName = refJointOrder[i];
      const auto stiffness = config.kp.find(jointName);
      const auto damping = config.kd.find(jointName);
      if(stiffness != config.kp.end()) { kp[i] = stiffness->second; }
      if(damping != config.kd.end()) { kd[i] = damping->second; }
    }
    if(torqueMode && !validTorqueGains())
    {
      clearTorqueCommand();
      setControlMode("Position");
      torqueFeedforwardBaseResidual_ = sva::ForceVecd::Zero();
      if(!torqueFeedforwardWaitingForGains_)
      {
        mc_rtc::log::warning("[LocomanipController] TorqueFeedforward is waiting for valid kp and kd gains for every "
                             "controlled joint. Using position control.");
      }
      torqueFeedforwardWaitingForGains_ = true;
      return;
    }
  }
  torqueFeedforwardWaitingForGains_ = false;

  // Joint torques of the planned motion: inverse dynamics with gravity and the ground wrenches on the feet that
  // the CentroidalManager distributed (the QP is kinematic: it computes no torque, and the feet are tasks, not
  // contacts)
  auto & mbc = torqueFeedforwardMbc_;
  mbc = robot.mbc();
  if(!torqueFeedforwardConfig_.includeMotion)
  {
    for(auto & alpha : mbc.alpha)
    {
      std::fill(alpha.begin(), alpha.end(), 0.0);
    }
    for(auto & alphaD : mbc.alphaD)
    {
      std::fill(alphaD.begin(), alphaD.end(), 0.0);
    }
  }
  rbd::forwardKinematics(robot.mb(), mbc);
  rbd::forwardVelocity(robot.mb(), mbc);
  std::fill(mbc.force.begin(), mbc.force.end(), sva::ForceVecd::Zero());
  // Foot forces in world orientation (applied at each foot frame origin), for the horizontal force sharing
  std::map<BWC::Foot, Eigen::Vector3d> footForceW;
  Eigen::Vector3d totalForceW = Eigen::Vector3d::Zero();
  for(const auto & foot : BWC::Feet::Both)
  {
    const auto & footTask = footTasks_.at(foot);
    footForceW[foot] =
        footTask->frame().position().rotation().transpose() * torqueFeedforwardFootWrench_.at(foot).force();
    totalForceW += footForceW[foot];
  }
  // ZMP of the feet's wrenches: each foot's CoP (from its couple about the foot frame origin, on the sole) weighted by
  // its vertical force
  {
    Eigen::Vector3d zmp = Eigen::Vector3d::Zero();
    double weight = 0.0;
    for(const auto & foot : BWC::Feet::Both)
    {
      const sva::ForceVecd & wrench = torqueFeedforwardFootWrench_.at(foot);
      const double footFz = wrench.force().z();
      if(footFz <= 1.0 || footForceW[foot].z() <= 1.0) { continue; }
      const Eigen::Vector3d copInFoot(-wrench.couple().y() / footFz, wrench.couple().x() / footFz, 0.0);
      const auto & X_0_foot = footTasks_.at(foot)->frame().position();
      zmp += footForceW[foot].z() * (X_0_foot.translation() + X_0_foot.rotation().transpose() * copInFoot);
      weight += footForceW[foot].z();
    }
    if(weight > 1.0) { torqueFeedforwardZmp_ = zmp / weight; }
  }
  torqueFeedforwardHorizontalForce_ = totalForceW.head<2>();
  if(torqueFeedforwardConfig_.shareHorizontalForce && totalForceW.z() > 1.0)
  {
    Eigen::Vector2d totalHorizontal = totalForceW.head<2>();
    if(torqueFeedforwardConfig_.horizontalForceFromZmp)
    {
      // The force the wrenches' ZMP can produce on the CoM of the planned motion (LIPM), instead of the one the
      // CentroidalManager asks for when its control ZMP is beyond the soles (see TorqueFeedforwardConfig)
      const Eigen::Vector3d com = robot.com();
      const double height = com.z() - torqueFeedforwardZmp_.z();
      if(height > 0.1)
      {
        totalHorizontal = totalForceW.z() * (com.head<2>() - torqueFeedforwardZmp_.head<2>()) / height;
      }
    }
    if(torqueFeedforwardConfig_.maxHorizontalForceRatio > 0.0
       && totalHorizontal.norm() > torqueFeedforwardConfig_.maxHorizontalForceRatio * totalForceW.z())
    {
      totalHorizontal *= torqueFeedforwardConfig_.maxHorizontalForceRatio * totalForceW.z() / totalHorizontal.norm();
    }
    torqueFeedforwardHorizontalForce_ = totalHorizontal;
    for(const auto & foot : BWC::Feet::Both)
    {
      footForceW[foot].head<2>() = std::max(footForceW[foot].z(), 0.0) / totalForceW.z() * totalHorizontal;
    }
  }
  for(const auto & foot : BWC::Feet::Both)
  {
    const auto & footTask = footTasks_.at(foot);
    const auto & frame = footTask->frame();
    // The target wrench (filtered) is in the foot frame; RBDyn wants the external wrench in the world frame
    sva::ForceVecd footWrench = torqueFeedforwardFootWrench_.at(foot);
    if(torqueFeedforwardConfig_.shareHorizontalForce)
    {
      // Same roll and pitch couple about the foot frame origin (same CoP), shared force, no yaw couple (an internal
      // twist between the feet as well)
      Eigen::Vector3d couple = footWrench.couple();
      couple.z() = 0.0;
      footWrench = sva::ForceVecd(couple, frame.position().rotation() * footForceW[foot]);
    }
    else if(torqueFeedforwardConfig_.maxHorizontalForceRatio > 0.0)
    {
      // Limit the horizontal force in the foot frame, which keeps the CoP
      const double maxHorizontal =
          torqueFeedforwardConfig_.maxHorizontalForceRatio * std::max(footWrench.force().z(), 0.0);
      const double horizontal = footWrench.force().head<2>().norm();
      if(horizontal > maxHorizontal)
      {
        Eigen::Vector3d force = footWrench.force();
        force.head<2>() *= maxHorizontal / horizontal;
        footWrench = sva::ForceVecd(footWrench.couple(), force);
      }
    }
    auto & bodyForce = mbc.force[robot.bodyIndexByName(frame.body())];
    bodyForce = bodyForce + frame.position().transMul(footWrench);
  }
  // Residual on the floating base: the free joint's generalized force is the (couple, force) on the root body, in the
  // root body frame
  auto baseResidual = [&mbc]() -> sva::ForceVecd
  {
    const auto & baseTorque = mbc.jointTorque[0];
    return baseTorque.size() == 6 ? sva::ForceVecd(Eigen::Vector3d(baseTorque[0], baseTorque[1], baseTorque[2]),
                                                   Eigen::Vector3d(baseTorque[3], baseTorque[4], baseTorque[5]))
                                  : sva::ForceVecd::Zero();
  };
  torqueFeedforwardId_->inverseDynamics(robot.mb(), mbc);
  torqueFeedforwardBaseResidual_ = baseResidual();

  if(!torqueMode)
  {
    clearTorqueCommand();
    torqueFeedforwardQpQ_ = robot.mbc().q;
  }
  // Torque mode: the measured joint state, from the encoders (fresh from the interface each cycle)
  const auto & encoders = robot.encoderValues();
  const auto & encoderVelocities = robot.encoderVelocities();
  const bool haveEncoders = encoders.size() == refJointOrder.size() && encoderVelocities.size() == refJointOrder.size();

  for(size_t i = 0; i < refJointOrder.size(); i++)
  {
    const auto & jointName = refJointOrder[i];
    if(!robot.hasJoint(jointName))
    {
      continue;
    }
    const auto jointIdx = robot.jointIndexByName(jointName);
    if(robot.mbc().q[jointIdx].size() != 1 || mbc.jointTorque[jointIdx].size() != 1)
    {
      continue;
    }

    // Logged unscaled, so that a run without feedforward still shows what it would have been
    torqueFeedforwardTau_(static_cast<Eigen::Index>(i)) = mbc.jointTorque[jointIdx][0];
    const double tau = torqueFeedforwardConfig_.feedforwardScale * torqueFeedforwardRamp_ * mbc.jointTorque[jointIdx][0];

    if(torqueMode)
    {
      // tau_command = kp (q_ref - q) + kd (alpha_ref - alpha) + tau, the PD the interface does in Position mode
      const double q = haveEncoders ? encoders[i] : realRobot().mbc().q[jointIdx][0];
      const double alpha = haveEncoders ? encoderVelocities[i] : realRobot().mbc().alpha[jointIdx][0];
      double command =
          kp[i] * (robot.mbc().q[jointIdx][0] - q) + kd[i] * (robot.mbc().alpha[jointIdx][0] - alpha) + tau;
      if(robot.tl()[jointIdx].size() == 1 && robot.tu()[jointIdx].size() == 1)
      {
        command = std::clamp(command, robot.tl()[jointIdx][0], robot.tu()[jointIdx][0]);
      }
      robot.mbc().jointTorque[jointIdx][0] = command;
      torqueFeedforwardCommand_(static_cast<Eigen::Index>(i)) = command;
      continue;
    }

    const double jointKp = kp[i];
    if(!std::isfinite(jointKp) || jointKp <= 0.0)
    {
      continue;
    }

    // kp (q_ref + tau / kp - q) = kp (q_ref - q) + tau
    const double offset =
        std::clamp(tau / jointKp, -torqueFeedforwardConfig_.maxOffset, torqueFeedforwardConfig_.maxOffset);
    auto & q = robot.mbc().q[jointIdx][0];
    // Bound the actuator command as the QP only constrains the planned position.
    const double command = std::clamp(q + offset, robot.ql()[jointIdx][0], robot.qu()[jointIdx][0]);
    torqueFeedforwardOffset_(static_cast<Eigen::Index>(i)) = command - q;
    q = command;
  }
  torqueFeedforwardApplied_ = !torqueMode;
  if(torqueMode)
  {
    torqueFeedforwardTorqueSent_ = true;
    setControlMode("Torque");
  }
}

void LocomanipController::clearTorqueCommand()
{
  if(!torqueFeedforwardTorqueSent_)
  {
    return;
  }
  // A zero joint torque makes upstream mc_mujoco (--torque-control) fall back to its PD
  for(auto & jointTorque : robot().mbc().jointTorque)
  {
    std::fill(jointTorque.begin(), jointTorque.end(), 0.0);
  }
  torqueFeedforwardCommand_.setZero();
  torqueFeedforwardTorqueSent_ = false;
  setControlMode("Position");
}

void LocomanipController::setControlMode(const std::string & mode)
{
  // Read by mc_unitree and by mc_mujoco forks that switch control mode at runtime
  if(datastore().has("ControlMode"))
  {
    datastore().assign<std::string>("ControlMode", mode);
  }
  else
  {
    datastore().make<std::string>("ControlMode", mode);
  }
}

void LocomanipController::removeTorqueFeedforward()
{
  if(!torqueFeedforwardApplied_)
  {
    return;
  }
  // Only the joint positions were offset (no forward kinematics), so this restores the QP state exactly
  robot().mbc().q = torqueFeedforwardQpQ_;
  torqueFeedforwardApplied_ = false;
}

bool LocomanipController::run()
{
  // The interface has read last cycle's command: give the QP back the positions it integrated
  removeTorqueFeedforward();

  if(exitController_)
  {
    clearTorqueCommand();
    return false;
  }

  t_ += dt();

  if(enableManagerUpdate_)
  {
    // Update managers
    manipManager_->updateMotionScale();
    footManager_->update();
    manipManager_->update();
    centroidalManager_->update();
  }

  const bool success = mc_control::fsm::Controller::run();

  // Send the joint torque of the planned motion as a feedforward on top of the interface's joint PD
  if(success && torqueFeedforwardConfig_.enable)
  {
    applyTorqueFeedforward();
  }
  else
  {
    clearTorqueCommand();
    torqueFeedforwardWaitingForGains_ = false;
    torqueFeedforwardTau_.setZero();
    torqueFeedforwardOffset_.setZero();
    // Enabling it again ramps up from zero with a fresh filter
    torqueFeedforwardTime_ = 0.0;
    torqueFeedforwardRamp_ = 0.0;
    torqueFeedforwardFilterReady_ = false;
  }

  return success;
}

void LocomanipController::stop()
{
  removeTorqueFeedforward();
  clearTorqueCommand();

  // Clean up tasks
  for(const auto & hand : Hands::Both)
  {
    solver().removeTask(handTasks_.at(hand));
  }

  // Clean up managers
  manipManager_->stop();

  BaselineWalkingController::stop();
}
