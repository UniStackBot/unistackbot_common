#pragma once
#include <cmath>
#include <cstdint>

namespace unistackbot_common
{
struct SplitUint64
{
	double hi{0.0};
	double lo{0.0};
};

[[nodiscard]] inline SplitUint64 encodeUint64(std::uint64_t value) noexcept
{
	return {static_cast<double>(value >> 32), static_cast<double>(value & UINT32_MAX)};
}

[[nodiscard]] inline bool decodeUint64(double hi, double lo, std::uint64_t & out) noexcept
{
	const auto valid = [](double v)
	{
		return std::isfinite(v) && v >= 0 && v <= UINT32_MAX && std::trunc(v) == v;
	};
	if (!valid(hi) || !valid(lo))
	{
		return false;
	}
	out = (static_cast<std::uint64_t>(hi) << 32) | static_cast<std::uint64_t>(lo);
	return true;
}
}
