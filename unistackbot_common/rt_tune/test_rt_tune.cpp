#include "rt_tune/rt_tune.hpp"

#include <cassert>
#include <cstdlib>
#include <initializer_list>

#include <sys/stat.h>
#include <sys/wait.h>

int main()
{
	using namespace unistackbot_common::rt_tune;
	std::int64_t runtime;
	std::int64_t period;
	std::int64_t old;
	assert(read_rt_throttle(runtime, period) == 0 && period > 0);
	std::printf("read-only kernel %lld/%lld us\n", (long long)runtime, (long long)period);
	char r[] = "/tmp/rt-runtime-XXXXXX";
	char p[] = "/tmp/rt-period-XXXXXX";
	int fd = mkstemp(r);
	assert(fd >= 0 && write(fd, "950000\n", 7) == 7);
	close(fd);
	fd = mkstemp(p);
	assert(fd >= 0 && write(fd, "1000000\n", 8) == 8);
	close(fd);
	assert(disable_rt_throttle(&old, r) == 0 && old == 950000);
	assert(read_rt_throttle(runtime, period, r, p) == 0 && runtime == -1 && period == 1000000);
	assert(restore_rt_throttle(old, r) == 0);
	for (int invalid : {0, -2})
	{
		assert(restore_rt_throttle(invalid, r) == EINVAL);
	}
	assert(read_rt_throttle(runtime, period, r, p) == 0 && runtime == old);
	assert(chmod(r, 0444) == 0);
	const pid_t pid = fork();
	assert(pid >= 0);
	if (!pid)
	{
		if (!geteuid())
		{
			assert(setuid(65534) == 0);
		}
		_exit(disable_rt_throttle(nullptr, r) == EACCES ? 0 : 1);
	}
	int status;
	assert(waitpid(pid, &status, 0) == pid && status == 0);
	unlink(r);
	unlink(p);
	puts("PASS read, disable, restore, EINVAL, EACCES");
	cpu_set_t allowed{};
	assert(!pthread_getaffinity_np(pthread_self(), sizeof(allowed), &allowed));
	std::vector<int> cores;
	for (int i = 0; i < CPU_SETSIZE; ++i)
	{
		if (CPU_ISSET(i, &allowed))
		{
			cores.push_back(i);
		}
	}
	assert(!cores.empty());
	ThreadSpec spec;
	spec.name = "w_left_arm_controller";
	spec.cpu = cores.front();
	assert(!apply(spec));
	char name[16]{};
	assert(!pthread_getname_np(pthread_self(), name, sizeof(name)));
	assert(!std::strcmp(name, "w_left_arm_cont"));
	auto mask = []
	{
		cpu_set_t set{};
		assert(!pthread_getaffinity_np(pthread_self(), sizeof(set), &set));
		return set;
	};
	auto one = mask();
	assert(CPU_COUNT(&one) == 1 && CPU_ISSET(spec.cpu, &one));
	spec.excluded_cpus = {spec.cpu};
	spec.cpu = -1;
	assert(apply(spec) & kAffinityFailed);
	assert(!pthread_setaffinity_np(pthread_self(), sizeof(allowed), &allowed));
	if (cores.size() > 1)
	{
		assert(!apply(spec));
		auto rest = mask();
		assert(!CPU_ISSET(cores.front(), &rest) && CPU_COUNT(&rest) == CPU_COUNT(&allowed) - 1);
		spec.cpu = cores.front();
		assert(apply(spec) & kAffinityFailed);
		rest = mask();
		assert(!CPU_ISSET(cores.front(), &rest));
		spec.cpu = -1;
		spec.cpus = {cores[0], cores[1]};
		assert(!apply(spec));
		rest = mask();
		assert(CPU_COUNT(&rest) == 1 && CPU_ISSET(cores[1], &rest));
		spec.excluded_cpus.clear();
		assert(!apply(spec));
		rest = mask();
		assert(CPU_COUNT(&rest) == 2);
	}
	spec.policy = SchedPolicy::kRr;
	spec.priority = 100;
	assert(apply(spec) & kFifoFailed);
	assert(sched_getscheduler(0) == SCHED_OTHER);
	// SCHED_BATCH can be entered without RT privileges.
	sched_param normal{};
	assert(!sched_setscheduler(0, SCHED_BATCH, &normal));
	assert(!apply(ThreadSpec{}) && sched_getscheduler(0) == SCHED_OTHER);
	puts("PASS explicit policy, truncation, single CPU, pools, exclusions and fallback");
}
