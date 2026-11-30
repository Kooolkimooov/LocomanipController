// LMC/G1*: mc_g1's G1 modules with fake force sensors on the feet and hands.
//
// The G1 has no F/T sensors and mc_g1 declares none, but BaselineWalkingController's foot
// FirstOrderImpedanceTasks and this controller's hand ImpedanceTasks throw on a frame without
// one. These sensors only let the tasks be built: the MuJoCo models have no matching
// <force>/<torque> sensors, so mc_mujoco leaves their wrenches at zero.
//
// The module keeps mc_g1's module name (e.g. g1_29dof_rev_1_0), so mc_mujoco still loads
// g1_mj_description's model and the controller still reads etc/robots/<module name>.yaml.

#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/RobotModuleMacros.h>
#include <mc_rtc/logging.h>

#include <map>

namespace
{

const std::string prefix = "LMC/";

// LMC/<name> wraps mc_g1's <name>
const std::vector<std::string> & wrappedModules()
{
  static const std::vector<std::string> modules = {"G1", "G1_23dof", "G1_29dof"};
  return modules;
}

mc_rbdyn::RobotModule * makeG1WithFakeForceSensors(const std::string & name)
{
  const std::string base = name.substr(prefix.size());
  auto g1 = mc_rbdyn::RobotLoader::get_robot_module(base);
  auto * rm = new mc_rbdyn::RobotModule(*g1);
  // RobotLoader sets _parameters to this module's name, but the copy still has mc_g1's canonical
  // parameters, which would make the canonical (output) robot the sensorless G1
  rm->_canonicalParameters.clear();

  const auto & bodies = rm->mb.bodyIndexByName();
  // At the origin of the LeftFoot/RightFoot surfaces of g1_description's rsdf
  for(const std::string side : {"Left", "Right"})
  {
    const std::string body = (side == "Left" ? "left" : "right") + std::string("_ankle_roll_link");
    rm->_forceSensors.emplace_back(side + "FootForceSensor", body,
                                   sva::PTransformd(Eigen::Vector3d(0.035, 0.0, -0.03)));
  }
  // Rubber hand of the 29dof models, wrist-roll rubber hand of the 23dof models
  for(const std::string side : {"left", "right"})
  {
    const std::string sensor = (side == "left" ? "Left" : "Right") + std::string("HandForceSensor");
    bool found = false;
    for(const auto & hand : {side + "_rubber_hand", side + "_wrist_roll_rubber_hand"})
    {
      if(!bodies.count(hand)) { continue; }
      rm->_forceSensors.emplace_back(sensor, hand, sva::PTransformd::Identity());
      found = true;
      break;
    }
    if(!found) { mc_rtc::log::warning("[{}] No {} hand in {}, {} is not added", name, side, rm->name, sensor); }
  }
  mc_rtc::log::info("[{}] {} with {} fake force sensors (always zero)", name, rm->name, rm->_forceSensors.size());
  return rm;
}

} // namespace

extern "C"
{
  ROBOT_MODULE_API void MC_RTC_ROBOT_MODULE(std::vector<std::string> & names)
  {
    names.clear();
    for(const auto & m : wrappedModules()) { names.push_back(prefix + m); }
  }
  ROBOT_MODULE_API void destroy(mc_rbdyn::RobotModule * ptr)
  {
    delete ptr;
  }
  ROBOT_MODULE_API mc_rbdyn::RobotModule * create(const std::string & n)
  {
    ROBOT_MODULE_CHECK_VERSION("LMC/G1")
    for(const auto & m : wrappedModules())
    {
      if(n == prefix + m) { return makeG1WithFakeForceSensors(n); }
    }
    mc_rtc::log::error("LMC/G1 module cannot create an object of type {}", n);
    return nullptr;
  }
}
