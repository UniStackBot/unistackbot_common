#include <unistackbot_contract/algorithm_base.hpp>
#include <cassert>
using namespace unistackbot_algorithm;

class Probe final : public AlgorithmBase {
  std::size_t sensor{};
  bool onInit(const InitContext &ctx, std::string &) override {
    sensor = ctx.findSensorIndex("imu/yaw");
    return sensor < ctx.sensor_names.size();
  }
  void onStep(const StateView &s, const TargetView &t, CommandWriter &out) override {
    assert(s.healthy() && s.hasPos(0) && s.vel(0) == 2 && s.eff(0) == 3);
    assert(s.sensorValid(sensor) && s.sensorValue(sensor) == 4 && s.timestampNs() == 99);
    assert(!out.setVelocity(1, 8));
    out.setPosition(0, t.hasJointTarget() ? t.jointTarget(0) : s.pos(0));
    if (t.hasDirectRef(0, 1)) out.setVelocity(0, t.directRef(0, 1), true);
    if (t.hasTwist()) out.setEffort(0, t.twist()[5]);
  }
};
UNISTACKBOT_EXPORT_ALGORITHM(Probe, "base_probe")
