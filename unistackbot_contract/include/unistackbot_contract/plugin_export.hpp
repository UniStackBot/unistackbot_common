#pragma once
#include "unistackbot_algorithm/control/algorithm.hpp"

namespace unistackbot_algorithm
{
struct AlgorithmPluginDescriptor
{
	std::uint32_t abi_version;
	const char * name;
	ControlAlgorithm * (*create)();
	void (*destroy)(ControlAlgorithm *);
};
using ListAlgorithmPlugins = const AlgorithmPluginDescriptor * (*)(std::size_t *);
} // namespace unistackbot_algorithm

// The descriptor transfers ownership across the C ABI. Pair create with destroy in the same module.
#define UNISTACKBOT_ALGORITHM_ENTRY(Type, Name)                                                                                                                                                        \
	{::unistackbot_algorithm::kAlgorithmAbiVersion, Name,                                                                                                                                              \
	[]() -> ::unistackbot_algorithm::ControlAlgorithm *                                                                                                                                               \
	{                                                                                                                                                                                                 \
		return new Type();                                                                                                                                                                            \
	},                                                                                                                                                                                                \
	[](::unistackbot_algorithm::ControlAlgorithm * p)                                                                                                                                                 \
	{                                                                                                                                                                                                 \
		delete p;                                                                                                                                                                                     \
	}}

#define UNISTACKBOT_EXPORT_ALGORITHMS(...)                                                                                                                                                             \
	extern "C" __attribute__((visibility("default"))) const ::unistackbot_algorithm::AlgorithmPluginDescriptor * unistackbot_list_algorithm_plugins(std::size_t * count)                               \
	{                                                                                                                                                                                                  \
		static const ::unistackbot_algorithm::AlgorithmPluginDescriptor list[] = {__VA_ARGS__};                                                                                                        \
		if (count)                                                                                                                                                                                     \
		{                                                                                                                                                                                              \
			*count = sizeof(list) / sizeof(list[0]);                                                                                                                                                   \
		}                                                                                                                                                                                              \
		return list;                                                                                                                                                                                   \
	}
#define UNISTACKBOT_EXPORT_ALGORITHM(Type, Name) UNISTACKBOT_EXPORT_ALGORITHMS(UNISTACKBOT_ALGORITHM_ENTRY(Type, Name))
