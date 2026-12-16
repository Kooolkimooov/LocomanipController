#pragma once

#include <RBDyn/ID.h>

#include <BaselineWalkingController/BaselineWalkingController.h>

#include <LocomanipController/HandTypes.h>

namespace mc_tasks
{
namespace force
{
struct ImpedanceTask;
} // namespace force
} // namespace mc_tasks

namespace LMC
{
class ManipManager;

/** \brief Humanoid loco-manipulation controller. */
struct LocomanipController : public BWC::BaselineWalkingController
{
public:
  /** \brief Constructor.
      \param rm robot module
      \param dt control timestep
      \param _config controller configuration
      \param allowEmptyManager whether to allow the managers to be empty (assuming initialized in the parent class)
   */
  LocomanipController(mc_rbdyn::RobotModulePtr rm,
                      double dt,
                      const mc_rtc::Configuration & config,
                      bool allowEmptyManager = false);

  /** \brief Reset a controller.

      This method is called when starting the controller.
   */
  void reset(const mc_control::ControllerResetData & resetData) override;

  /** \brief Run a controller.

      This method is called every control period.
   */
  bool run() override;

  /** \brief Stop a controller.

      This method is called when stopping the controller.
   */
  void stop() override;

  /** \brief Accessor to the control object. */
  inline mc_rbdyn::Robot & obj()
  {
    return robot("obj");
  }

  /** \brief Const accessor to the control object. */
  inline const mc_rbdyn::Robot & obj() const
  {
    return robot("obj");
  }

  /** \brief Accessor to the real object. */
  inline mc_rbdyn::Robot & realObj()
  {
    return realRobot("obj");
  }

  /** \brief Const accessor to the real object. */
  inline const mc_rbdyn::Robot & realObj() const
  {
    return realRobot("obj");
  }

public:
  //! Hand tasks
  std::unordered_map<Hand, std::shared_ptr<mc_tasks::force::ImpedanceTask>> handTasks_;

  //! Manipulation manager
  std::shared_ptr<ManipManager> manipManager_;

  //! Flag to exit the controller
  bool exitController_ = false;

protected:
  /** \brief Configuration of position control plus feedforward torque.

      The joint torque of the planned motion (inverse dynamics of the QP's joint positions, velocities and
      accelerations, with gravity and the foot wrenches distributed by the CentroidalManager) is added to the
      position command of the interface's joint PD as an offset tau / kp, so that the interface applies
      kp (q_ref - q) + kd (alpha_ref - alpha) + tau. kp is read from the interface ("<robot>::GetPDGains",
      provided by mc_mujoco and mc_unitree), or from kp when the interface does not provide it.

      In Torque mode the controller instead computes that whole torque itself, from the encoders, with the interface's
      PD gains (or kp / kd when the interface does not provide them), and sends it as the joint torque command
      (datastore "ControlMode" set to "Torque"; run upstream mc_mujoco with --torque-control).
      Torque mode requires finite positive kp and finite nonnegative kd for every controlled joint.
  */
  struct TorqueFeedforwardConfig
  {
    //! Whether to add the feedforward torque
    bool enable = false;

    //! Output: "PositionOffset" (offset of the position command) or "Torque" (joint torque command)
    std::string mode = "PositionOffset";

    //! Joint PD damping used in Torque mode when the interface does not provide its gains [Nm s/rad]
    std::map<std::string, double> kd;

    //! Whether the torque includes the planned joint velocities and accelerations (else gravity and contacts only)
    bool includeMotion = true;

    //! Scale of the feedforward torque (0: none, e.g. to compare with the PD alone in Torque mode)
    double feedforwardScale = 1.0;

    /** \brief Maximum ratio of horizontal to vertical force of each foot wrench used for the torque (<= 0: no limit).

        With a large DCM error the CentroidalManager's control ZMP leaves the support region and its wrench asks for a
        horizontal force no ZMP inside the soles could produce (e.g. 150 N forward on the 33 kg G1); turned into joint
        torques, it pushes the legs far from their command. With the ZMP inside the support, the LIPM ratio is
        (CoM - ZMP) / CoM height, about 0.2 at most.
    */
    double maxHorizontalForceRatio = 0.0;

    /** \brief Whether the feet share the total horizontal force in proportion to their vertical force.

        The CentroidalManager's wrench distribution can give the two feet unequal horizontal forces (internal
        forces that do not move the CoM). Turned into joint torques they twist the robot on its soles (yaw drift)
        and load the hips. Each foot keeps its CoP but loses its yaw couple (internal twist as well). With
        maxHorizontalForceRatio, the limit then applies to the total.
    */
    bool shareHorizontalForce = false;

    /** \brief Whether the total horizontal force is the one the feet's wrenches can produce (requires
        shareHorizontalForce).

        That force is vertical force * (CoM - ZMP) / (CoM height above the ZMP), with the ZMP of the feet's wrenches,
        which the distribution keeps inside the soles, and the CoM of the planned motion. While the CentroidalManager's
        control ZMP is inside the support it equals the force of its wrenches. Beyond the soles, its DCM feedback keeps
        asking for a ZMP the CoP cannot reach and its wrenches carry that request as horizontal force, which can point
        the other way: on the real G1 in single support, with the CoM lagging toward the swing side, the stance foot's
        lateral force went from +15 N to -58 N, the feedforward lost 40 Nm of stance hip roll torque, the hip sagged
        6 deg and the robot rolled further toward the swing side. maxHorizontalForceRatio still applies after it.
        The force leaves out the hands' wrenches, so it suits configurations that plan none (G1's).
    */
    bool horizontalForceFromZmp = false;

    //! Maximum position offset [rad]
    double maxOffset = 0.3;

    /** \brief Cutoff frequency [Hz] of the first-order low-pass filter on the foot wrenches the torque uses (<= 0: no
        filter).

        The CentroidalManager's foot wrenches follow its DCM feedback, which uses the measured CoM velocity. Turned
        into joint torques as they are, they close a loop through the legs: the legs move, the measured CoM velocity
        moves with them, and so do the wrenches. On the real G1 it oscillated at 70 Hz from the first cycle; in
        simulation, the step in a foot's wrench at touchdown made the legs kick and the control ZMP leave the soles.
        The filter keeps the load transfer between the feet and cuts that loop.
    */
    double wrenchCutoffFrequency = 10.0;

    //! Duration [s] over which the torque ramps up to feedforwardScale after a reset or enabling (<= 0: no ramp)
    double rampDuration = 1.0;

    //! Joint PD stiffness used when the interface does not provide its gains [Nm/rad]
    std::map<std::string, double> kp;

    /** \brief Load mc_rtc configuration.
        \param mcRtcConfig mc_rtc configuration
    */
    void load(const mc_rtc::Configuration & mcRtcConfig);
  };

  /** \brief Offset the joint position command by the feedforward torque (end of run()). */
  void applyTorqueFeedforward();

  /** \brief Give the QP back the joint positions it integrated (start of run()). */
  void removeTorqueFeedforward();

  /** \brief Zero the Torque mode joint torque command and go back to Position mode. */
  void clearTorqueCommand();

  /** \brief Set the datastore "ControlMode" ("Position" or "Torque") read by the interface. */
  void setControlMode(const std::string & mode);

protected:
  //! Configuration of position control plus feedforward torque
  TorqueFeedforwardConfig torqueFeedforwardConfig_;

  //! Joint positions integrated by the QP, before the feedforward offset
  std::vector<std::vector<double>> torqueFeedforwardQpQ_;

  //! Inverse dynamics of the control robot, and the configuration it runs on (a copy of the control robot's)
  std::shared_ptr<rbd::InverseDynamics> torqueFeedforwardId_;
  rbd::MultiBodyConfig torqueFeedforwardMbc_;

  //! Residual wrench on the floating base [N, Nm]: the part of the planned motion the foot wrenches do not explain
  sva::ForceVecd torqueFeedforwardBaseResidual_ = sva::ForceVecd::Zero();

  //! Whether the joint positions currently hold the feedforward offset
  bool torqueFeedforwardApplied_ = false;

  //! Whether the PD gains came from the interface in the last control cycle
  bool torqueFeedforwardInterfaceGains_ = false;

  //! Whether Torque mode is waiting for a complete set of usable PD gains
  bool torqueFeedforwardWaitingForGains_ = false;

  //! Feedforward torque [Nm] and position offset [rad], in reference joint order (for logging)
  Eigen::VectorXd torqueFeedforwardTau_;
  Eigen::VectorXd torqueFeedforwardOffset_;

  //! Torque mode: joint torque command [Nm], in reference joint order (for logging)
  Eigen::VectorXd torqueFeedforwardCommand_;

  //! Whether the joint torque command currently holds a Torque mode command
  bool torqueFeedforwardTorqueSent_ = false;

  //! Foot wrenches the torque uses: the target wrenches in the foot frame after the low-pass filter [N, Nm]
  std::map<BWC::Foot, sva::ForceVecd> torqueFeedforwardFootWrench_;

  //! Whether the filter holds a value (it starts from the first target wrench)
  bool torqueFeedforwardFilterReady_ = false;

  //! Time since the feedforward started [s] (reset or enabling), and the ramp factor of the last cycle
  double torqueFeedforwardTime_ = 0.0;
  double torqueFeedforwardRamp_ = 0.0;

  //! ZMP of the feet's wrenches the torque uses [m], and the total horizontal force it applies [N] (world frame)
  Eigen::Vector3d torqueFeedforwardZmp_ = Eigen::Vector3d::Zero();
  Eigen::Vector2d torqueFeedforwardHorizontalForce_ = Eigen::Vector2d::Zero();
};
} // namespace LMC
