#ifndef D1A_FIX__SPSC_EXCHANGE_BUFFER_HPP_
#define D1A_FIX__SPSC_EXCHANGE_BUFFER_HPP_

#include "spsc_slot_exchange.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

namespace unistackbot_common
{
// One writer, one reader. Only init() allocates and both threads must be
// stopped for reconfiguration. Like SpscSlotExchange, the middle index and
// its unread bit change ownership in one exchange. Neither side retries.
template <typename T> class SpscExchangeBuffer
{
	static_assert(std::atomic<unsigned>::is_always_lock_free);
	static_assert(std::atomic<std::uint64_t>::is_always_lock_free);

public:
	SpscExchangeBuffer() = default;
	SpscExchangeBuffer(const SpscExchangeBuffer &) = delete;
	SpscExchangeBuffer & operator=(const SpscExchangeBuffer &) = delete;

	void init(std::size_t n, const T & initial)
	{
		n_ = n;
		for (auto & slot : slots_)
		{
			slot.payload.assign(n, initial);
			slot.frame_seq = 0;
			slot.publish_ns = 0;
		}
		front_ = 0;
		back_ = 1;
		middle_.store(2, std::memory_order_relaxed);
		seq_atomic_.store(0, std::memory_order_release);
		reader_has_frame_ = false;
		frame_counter_ = 0;
		protocol_violated_.store(false, std::memory_order_relaxed);
	}

	[[nodiscard]] std::size_t size() const
	{
		return n_;
	}

	void publish(const T * data, std::size_t n)
	{
		if (!data || n != n_)
		{
			return;
		}
		auto & slot = slots_[back_];
		if (n)
		{
			std::memcpy(slot.payload.data(), data, n * sizeof(T));
		}
		slot.publish_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
		const auto fseq = ++frame_counter_;
		slot.frame_seq = fseq;
		// Never touch slot after this point. It may already belong to the reader.
		back_ = middle_.exchange(back_ | kUnread, std::memory_order_acq_rel) & ~kUnread;
		seq_atomic_.store(fseq, std::memory_order_release);
	}

	void publish(const std::vector<T> & data)
	{
		publish(data.data(), data.size());
	}

	[[nodiscard]] bool read(T * dst, std::size_t cap, std::uint64_t & seq_out) const
	{
		return read(dst, cap, seq_out, nullptr);
	}

	[[nodiscard]] bool read(T * dst, std::size_t cap, std::uint64_t & seq_out, std::uint64_t * publish_ns_out) const
	{
		if (!dst || cap < n_)
		{
			return false;
		}
		const auto m = middle_.load(std::memory_order_acquire);
		if (const auto * gate = handoff_gate_.load(std::memory_order_relaxed))
		{
			while (!gate->load(std::memory_order_acquire))
			{
				std::this_thread::yield();
			}
		}

		// Only this reader clears kUnread. The writer can replace the pending
		// frame at any time, so take the index returned by exchange, never m.
		if (m & kUnread)
		{
			front_ = middle_.exchange(front_, std::memory_order_acq_rel) & ~kUnread;
			reader_has_frame_ = true;
		}
		else if (!reader_has_frame_)
		{
			return false;
		}
		const auto & slot = slots_[front_];
		if (n_)
		{
			std::memcpy(dst, slot.payload.data(), n_ * sizeof(T));
		}
		seq_out = slot.frame_seq;
		if (publish_ns_out)
		{
			*publish_ns_out = slot.publish_ns;
		}
		return true;
	}

	// Polling hint only. read() returns the identity of the actual frame.
	[[nodiscard]] std::uint64_t seq() const
	{
		return seq_atomic_.load(std::memory_order_acquire);
	}

	// Retained for compatibility. There is no longer a free-slot search that can fail.
	[[nodiscard]] bool protocolViolated() const
	{
		return protocol_violated_.load(std::memory_order_relaxed);
	}

	enum class FrameKind
	{
		kNone = 0,
		kInit,
		kLive
	};
	static FrameKind frameKind(std::uint64_t seq)
	{
		return seq == 0 ? FrameKind::kNone : FrameKind::kLive;
	}

	// Test-only pause between the unread check and the exchange.
	void set_read_handoff_gate(const std::atomic<bool> * gate) const
	{
		handoff_gate_.store(gate, std::memory_order_relaxed);
	}

private:
	struct alignas(64) Slot
	{
		std::vector<T> payload;
		std::uint64_t frame_seq = 0;
		std::uint64_t publish_ns = 0;
	};
	static constexpr unsigned kUnread = 4;
	std::size_t n_{0};
	Slot slots_[3];
	alignas(64) unsigned back_{1};
	std::uint64_t frame_counter_{0};
	alignas(64) mutable unsigned front_{0};
	mutable bool reader_has_frame_{false};
	mutable std::atomic<const std::atomic<bool> *> handoff_gate_{nullptr};
	alignas(64) mutable std::atomic<unsigned> middle_{2};
	alignas(64) std::atomic<std::uint64_t> seq_atomic_{0};
	std::atomic<bool> protocol_violated_{false};
};
} // namespace unistackbot_common
#endif // D1A_FIX__SPSC_EXCHANGE_BUFFER_HPP_
