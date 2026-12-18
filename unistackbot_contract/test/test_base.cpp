#include <unistackbot_contract/plugin_export.hpp>

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <new>

#include <dlfcn.h>
using namespace unistackbot_algorithm;

// glibc interposition also counts calls made from the separately loaded DSO.
static bool measuring;
static unsigned calls;
// TSan owns malloc interposition. Count heap calls separately in the ordinary build.
#ifndef __SANITIZE_THREAD__
extern "C" void * __libc_malloc(std::size_t);
extern "C" void * malloc(std::size_t n) noexcept
{
	calls += measuring;
	return __libc_malloc(n);
}
void * operator new(std::size_t n)
{
	if (auto p = malloc(n ? n : 1))
	{
		return p;
	}
	throw std::bad_alloc();
}
void * operator new[](std::size_t n)
{
	return ::operator new(n);
}

#endif

int main(int argc, char ** argv)
{
	assert(argc == 2);
	auto lib = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
	assert(lib);
	auto list = reinterpret_cast<ListAlgorithmPlugins>(dlsym(lib, "unistackbot_list_algorithm_plugins"));
	assert(list);
	std::size_t count{};
	auto d = list(&count);
	assert(count == 1 && d->abi_version == 6 && !std::strcmp(d->name, "base_probe"));
	auto p = d->create();
	ResourceName names[] = {"arm"};
	std::uint8_t mask = 7;
	ObservationBinding rows[4]{};
	ObservationField fields[4]{};
	for (unsigned i = 0; i < 4; ++i)
	{
		std::strcpy(rows[i].resource, i == 3 ? "imu" : "arm");
		rows[i].kind = static_cast<FieldKind>(i);
		fields[i] = {i + 1., true, true, 99, 42};
		fields[i].receive_stamp = {99, ClockDomain::kSimulation, true};
	}
	std::strcpy(rows[3].interface_name, "yaw");
	AlgorithmConfig cfg{};
	cfg.command_resources = {names, 1};
	cfg.command_channel_masks = {&mask, 1};
	cfg.observation_bindings = {rows, 4};
	cfg.dt_s = .002;
	assert(p->configure(cfg).code == Status::kInvalid);
	cfg.abi_version = 6;
	mask = 9;
	assert(p->configure(cfg).code == Status::kInvalid);
	mask = kSupportedJointChannelMask;
	auto result = p->configure(cfg);
	assert(result.code == Status::kOk && result.capabilities.rt_safe);
	CycleInput in{};
	in.actual_dt_s = cfg.dt_s;
	auto & obs = in.observation;
	obs.clock_domain = ClockDomain::kSimulation;
	obs.fields = {fields, 4};
	assert(!p->activate(obs).module_initialized);
	obs.anchor_valid = true;
	obs.freshest_sample_id = 42;
	assert(p->activate(obs).module_initialized);
	AlgorithmCommand cmd{};
	double q = NAN;
	cmd.joint_targets = {names, 1};
	cmd.values = {&q, 1};
	assert(p->submit(cmd, obs).reason == AdmissionReason::kInputInvalid);
	q = 5;
	InterfaceReference refs[5]{};
	CycleOutput out{};
	out.refs = {refs, 0, 2};
	assert(p->step(in, out) == StepResult::kFault && !out.refs.count);
	out.refs.capacity = 5;
	auto tick = [&]
	{
		assert(p->step(in, out) == StepResult::kNewReference && out.refs.count == 3);
		assert(out.used_freshest_sample_id == 42 && out.valid_for_ns && out.reference_sequence);
	};
	auto send = [&](CommandType t)
	{
		cmd.type = t;
		assert(p->submit(cmd, obs).kind == AdmissionKind::kAccepted);
		tick();
	};
	measuring = true;
	send(CommandType::kJointServo);
	assert(refs[0].value == 5);
	InterfaceReference ref{0, 1, 0, 6, true};
	cmd.direct_refs = {&ref, 1};
	send(CommandType::kDirectReference);
	assert(refs[1].value == 6 && refs[1].feedforward);
	ref.channel = 3;
	assert(p->submit(cmd, obs).reason == AdmissionReason::kInputInvalid);
	cmd.twist[5] = 7;
	send(CommandType::kBodyTwist);
	assert(refs[1].channel == 2 && refs[1].value == 7);
	in.stop_transaction_id = 9;
	send(CommandType::kStop);
	assert(out.stop_transaction_id_echo == 9 && out.brake_complete);
	assert(refs[0].value == 1 && !refs[1].value && !refs[2].value);
	cmd.type = CommandType::kJointServo;
	assert(p->submit(cmd, obs).reason == AdmissionReason::kSoftStop);
	in.stop_transaction_id = 0;
	send(CommandType::kResume);
	assert(!refs[2].value && refs[0].value == 1);
	for (int i = 0; i < 5000; ++i)
	{
		tick();
	}
	InterfaceReference gains[] = {{0, 4, 0, 12, false}, {0, 5, 0, 2, false}};
	cmd.direct_refs = {gains, 2};
	cmd.type = CommandType::kDirectReference;
	assert(p->submit(cmd, obs).kind == AdmissionKind::kAccepted);
	for (int i = 0; i < 5000; ++i)
	{
		assert(p->step(in, out) == StepResult::kNewReference && out.refs.count == 5);
		assert(refs[1].channel == 4 && refs[1].value == 12 && refs[2].channel == 5 && refs[2].value == 2);
	}
	gains[1].value = -1;
	assert(p->submit(cmd, obs).reason == AdmissionReason::kInputInvalid);
	cmd.type = CommandType::kBodyTwist;
	for (double x : {-1., 42.})
	{
		cmd.twist[5] = x;
		assert(p->submit(cmd, obs).kind == AdmissionKind::kAccepted);
		assert(p->step(in, out) == StepResult::kFault);
	}
	fields[0].value = NAN;
	tick();
	assert(out.state == AlgorithmState::kHolding && refs[0].value == 1);
	fields[0].value = 2;
	tick();
	assert(out.state == AlgorithmState::kHolding && refs[0].value == 1);
	measuring = false;
#ifndef __SANITIZE_THREAD__
	std::printf("heap_calls=%u\n", calls);
#endif
	assert(!calls && p->deactivate({}).threads_stopped);
	d->destroy(p);
	dlclose(lib);
}
