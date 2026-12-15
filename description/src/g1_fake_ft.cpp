// LMC/G1*: mc_g1's G1 modules with fake force sensors on the feet and hands.
//
// The G1 has no F/T sensors and mc_g1 declares none, but BaselineWalkingController's foot
// FirstOrderImpedanceTasks and this controller's hand ImpedanceTasks throw on a frame without
// one. These sensors only let the tasks be built: the MuJoCo models have no matching
// <force>/<torque> sensors, so mc_mujoco leaves their wrenches at zero.
//
// The module keeps mc_g1's module name (e.g. g1_29dof_rev_1_0), so mc_mujoco still loads
// g1_mj_description's model and the controller still reads etc/robots/<module name>.yaml.
//
// LMC/G1_37.4kg is LMC/G1 at the weight of the real robot (see wrappedModules). Only the
// controller sees that weight: mc_mujoco simulates the MuJoCo model's own masses.

#include <mc_rbdyn/RobotLoader.h>
#include <mc_rbdyn/RobotModuleMacros.h>
#include <mc_rtc/logging.h>

#include <map>

namespace
{

const std::string prefix = "LMC/";

struct Wrapped
{
  // mc_g1 module
  std::string base;
  // Total mass [kg] to rescale the links to, 0 keeps the URDF masses
  double mass;
};

// LMC/<name> wraps mc_g1's <base>
const std::map<std::string, Wrapped> & wrappedModules()
{
  static const std::map<std::string, Wrapped> modules = {
      {"G1", {"G1", 0}},
      {"G1_23dof", {"G1_23dof", 0}},
      {"G1_29dof", {"G1_29dof", 0}},
      // The real G1 weighs 37.4 kg on a scale against 33.3 kg in the URDF: with the URDF masses the
      // feedforward torques fall 12% short and the stance leg sags. Leg joint torques put the real
      // CoM within a few mm of the URDF's, so all links are scaled alike.
      {"G1_37.4kg", {"G1", 37.4}},
  };
  return modules;
}

// Scales the mass, first moment of mass and rotational inertia of every link by the same factor: the
// CoM of each link, and so the whole-body CoM, stays where the URDF puts it, only the weight changes.
void scaleMass(mc_rbdyn::RobotModule & rm, double totalMass, const std::string & name)
{
  double urdfMass = 0;
  for(const auto & b : rm.mb.bodies()) { urdfMass += b.inertia().mass(); }
  const double k = totalMass / urdfMass;
  for(int i = 0; i < rm.mb.nrBodies(); ++i)
  {
    const rbd::Body b = rm.mb.body(i);
    const rbd::Body scaled(k * b.inertia(), b.name());
    rm.mb.body(i, scaled);
    // Robots loaded on another base are rebuilt from the graph
    rm.mbg.nodeByName(b.name())->body = scaled;
  }
  mc_rtc::log::info("[{}] link masses scaled by {:.4f}: {:.2f} kg -> {:.2f} kg", name, k, urdfMass, totalMass);
}

mc_rbdyn::RobotModule * makeG1WithFakeForceSensors(const std::string & name, const Wrapped & wrapped)
{
  auto g1 = mc_rbdyn::RobotLoader::get_robot_module(wrapped.base);
  auto * rm = new mc_rbdyn::RobotModule(*g1);
  // RobotLoader sets _parameters to this module's name, but the copy still has mc_g1's canonical
  // parameters, which would make the canonical (output) robot the sensorless G1
  rm->_canonicalParameters.clear();
  if(wrapped.mass > 0) { scaleMass(*rm, wrapped.mass, name); }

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
    for(const auto & m : wrappedModules()) { names.push_back(prefix + m.first); }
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
      if(n == prefix + m.first) { return makeG1WithFakeForceSensors(n, m.second); }
    }
    mc_rtc::log::error("LMC/G1 module cannot create an object of type {}", n);
    return nullptr;
  }
}
