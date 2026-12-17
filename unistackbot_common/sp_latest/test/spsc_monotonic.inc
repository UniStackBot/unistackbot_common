// Included in the existing fast CI executable. Pause a reader, publish
// multiple rounds, then require repeated reads to retain both identities.
static bool monotonic_handoff()
{
	using Buffer = unistackbot_common::SpscExchangeBuffer<std::uint64_t>;
	Buffer ch;
	ch.init(2, 0);
	std::atomic<bool> gate{false}, started{false}, observed{false};
	ch.set_read_handoff_gate(&gate);
	std::uint64_t data[2]{1, 1};
	ch.publish(data, 2);
	bool ok = true;
	constexpr std::uint64_t rounds = 500000;
	std::thread reader([&] {
		std::uint64_t dst[2]{}, seq = 0, stamp = 0;
		auto read = [&] {
			const auto hint = ch.seq();
			const auto prev = seq, prev_ns = stamp;
			if (!ch.read(dst, 2, seq, &stamp) || !stamp || seq < hint || seq < prev ||
				stamp < prev_ns || (seq == prev && stamp != prev_ns) ||
				dst[0] != seq || dst[1] != seq) ok = false;
		};
		started.store(true);
		read();
		read();
		if (seq != 4) ok = false;
		observed.store(true);
		for (std::uint64_t i = 0; i < rounds; ++i) read();
	});
	while (!started.load()) std::this_thread::yield();
	for (std::uint64_t i = 2; i <= rounds; ++i) {
		data[0] = data[1] = i;
		ch.publish(data, 2);
		if (i == 4) {
			gate.store(true);
			while (!observed.load()) std::this_thread::yield();
		}
	}
	reader.join();
	ch.set_read_handoff_gate(nullptr);
	std::uint64_t seq = 0, stamp = 0;
	return ok && ch.read(data, 2, seq, &stamp) && seq == rounds && stamp > 0 && !ch.protocolViolated();
}
