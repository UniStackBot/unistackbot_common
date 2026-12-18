#include "stamp_codec.hpp"
#include <cassert>
#include <initializer_list>
#include <limits>

int main()
{
	using namespace unistackbot_common;
	std::uint64_t out = 0;
	for (auto value : {0ULL, 1ULL, 0xffffffffULL, 0x100000000ULL,
		200ULL * 86400 * 1000000000 + 1, 1790000000000000001ULL, 0xffffffffffffffffULL}) {
		const auto parts = encodeUint64(value);
		assert(decodeUint64(parts.hi, parts.lo, out) && out == value);
	}
	out = 42;
	for (double v : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
	                 -1., .5, 4294967296.}) {
		assert(!decodeUint64(v, 1, out) && out == 42);
		assert(!decodeUint64(1, v, out) && out == 42);
	}
}
