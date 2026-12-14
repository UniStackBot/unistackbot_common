#include <type_traits>
#include "unistackbot_algorithm/control/algorithm.hpp"
#include "unistackbot_algorithm/control/capabilities.hpp"
#include "unistackbot_contract/redundancy.hpp"

using namespace unistackbot_algorithm;
static_assert(kAlgorithmAbiVersion == 5);
static_assert(std::is_trivially_copyable_v<RedundancyPreference>);
static_assert(std::is_trivially_copyable_v<AlgorithmCommand>);
static_assert(std::is_abstract_v<ControlAlgorithm>);
int main() {}
