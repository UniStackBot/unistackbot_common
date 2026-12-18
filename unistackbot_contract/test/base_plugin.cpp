#include <unistackbot_contract/algorithm_base.hpp>

#include <cassert>
using namespace unistackbot_algorithm;

class Probe final : public AlgorithmBase
{

	bool onInit(const InitContext & ctx, std::string &) override
	{
		sensor = ctx.findSensorIndex("imu/yaw");
		return sensor < ctx.sensor_names.size();
	}
	void onStep(const StateView & s, const TargetView & t, CommandWriter & out) override
	{
		assert(s.healthy() && s.hasPos(0) && s.vel(0) == 2 && s.eff(0) == 3);
		assert(s.sensorValid(sensor) && s.sensorValue(sensor) == 4 && s.timestampNs() == 99);
		assert(s.clockDomain() == ClockDomain::kSimulation && s.receiveTimestamp(3).domain == s.clockDomain());
		assert(s.receiveTimestamp(3).valid && s.receiveTimestamp(3).ns == 99 && !s.receiveTimestamp(4).valid);
		assert(!s.sampleTimestamp(3).valid && !s.sampleTimestamp(3).ns && !s.sampleTimestamp(4).valid);
		assert(!out.setVelocity(1, 8));
		out.setPosition(0, t.hasJointTarget() ? t.jointTarget(0) : s.pos(0));
		if (t.hasDirectRef(0, 1))
		{
			out.setVelocity(0, t.directRef(0, 1), true);
		}
		if (t.hasStiffnessRef(0))
		{
			out.setStiffness(0, t.stiffnessRef(0));
		}
		if (t.hasDampingRef(0))
		{
			out.setDamping(0, t.dampingRef(0));
		}
		if (t.hasTwist() && t.twist()[5] < 0)
		{
			out.setStiffness(0, -1);
		}
		if (t.hasTwist() && t.twist()[5] == 42)
		{
			out.setDamping(0, NAN);
		}
		if (t.hasTwist())
		{
			out.setEffort(0, t.twist()[5]);
		}
	}

private:
	std::size_t sensor{};
};
UNISTACKBOT_EXPORT_ALGORITHM(Probe, "base_probe")
