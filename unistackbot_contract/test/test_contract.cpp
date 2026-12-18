#include "unistackbot_algorithm/control/algorithm.hpp"
#include "unistackbot_algorithm/control/capabilities.hpp"
#include "unistackbot_contract/redundancy.hpp"

#include <type_traits>

using namespace unistackbot_algorithm;
static_assert(kAlgorithmAbiVersion == 6);
static_assert(std::is_trivially_copyable_v<RedundancyPreference>);
static_assert(std::is_trivially_copyable_v<AlgorithmCommand>);
static_assert(std::is_abstract_v<ControlAlgorithm>);
int main()
{
	std::uint64_t diff = 9;
	const Timestamp now{100, ClockDomain::kMonotonic, true};
	const Timestamp past{70, ClockDomain::kMonotonic, true};
	const Timestamp sim{70, ClockDomain::kSimulation, true};
	if (tryDiffNs(now, sim, diff) || tryDiffNs(past, now, diff) || tryDiffNs({}, past, diff) || tryDiffNs(now, {}, diff) || diff != 9)
	{
		return 1;
	}
	return tryDiffNs(now, past, diff) && diff == 30 ? 0 : 2;
}
