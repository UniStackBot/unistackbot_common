#ifndef UNISTACKBOT_COMMON__SP_LATEST_HPP_
#define UNISTACKBOT_COMMON__SP_LATEST_HPP_

#include <atomic>
#include <cstdint>
#include <type_traits>

namespace unistackbot_common
{

// 单写单读的三槽值通道。写者与读者只访问各自独占的槽，
// 通过 middle_ 一次性交接索引和未读标志。慢读者允许跳过中间帧。
template <typename T> class SpLatest
{
	static_assert(std::is_trivially_copyable_v<T>, "SpLatest requires a trivially copyable POD type");

	// seq 位宽自适应 (评审两轮裁决的落点: uint32+补丁 → uint64 → 32 位兼容):
	//   64 位平台 (x86_64/AArch64) → uint64, 无绕回 (1kHz 下 ~2.9 亿年)
	//   32 位平台 → uint32, 编译期启用跳 0 绕回保护 (uint32 原子在一切现实架构上无锁)
	// 两分支均为无锁原子, static_assert 钉死 —— 拿到异构平台编译失败好过静默退化为锁
	static constexpr bool kLockFree64 = std::atomic<uint64_t>::is_always_lock_free;
	using seq_t = std::conditional_t<kLockFree64, uint64_t, uint32_t>;
	static_assert(std::atomic<seq_t>::is_always_lock_free, "seq atomic must be lock-free on target platform");

public:
	// init 占位帧判据: init() 后首个可读快照的 seq 恒为 2, 写者首次**真实** publish 后 seq≥4。
	// init 初值不一定是实际反馈 (真机总线上线前=占位值; 仿真后端 init 即真值) ——
	// 真机调用方拿到 seq==kInitFrameSeq 的快照应忽略不进控制 (上线前 CM 不动作)。
	// 已知瑕疵 (仅 32 位平台): seq_t=uint32 时 24.9 天绕回, 序列会再次经过 2 →
	// frameKind 误判 kInit 一拍; 64 位平台 (~2.9 亿年) 不涉及, 不修。
	static constexpr uint64_t kInitFrameSeq = 2;

	// 帧类别 —— 通用的"init 占位 vs 真实反馈"判断, 调用方不碰 seq 魔法数。
	enum class FrameKind : int32_t
	{
		kNone = 0, // 尚无帧，输出保持原值
		kInit = 1, // init 占位帧 (装配期初值, 非实际反馈 — 真机调用方应忽略)
		kLive = 2, // 真实发布帧
	};

	// 兼容原调用方。三槽交接不再需要重试或自旋。
	static constexpr int32_t kReadRetries = 3;
	static constexpr int32_t kRetryPauseN = []()
	{
		if (sizeof(T) > 4096u)
		{
			return 128;
		}
		if (sizeof(T) > 1024u)
		{
			return 64;
		}
		return 16;
	}();

	// seq → 帧类别。输入契约: 须为 read/readLastFrame 返回的 seq_out (恒为偶数——
	// read 只在稳定偶数时成功); 奇数输入未定义 (正常运行不可达)
	[[nodiscard]] static FrameKind frameKind(uint64_t seq)
	{
		if (seq == 0)
		{
			return FrameKind::kNone;
		}
		return (seq <= kInitFrameSeq) ? FrameKind::kInit : FrameKind::kLive;
	}

	SpLatest() = default;

	// 仅在读写线程停止时装配或重新初始化。
	void init(const T & initial)
	{
		slots_[2].payload = initial;
		slots_[2].seq = kInitFrameSeq;
		front_ = 0;
		back_ = 1;
		reader_has_frame_ = false;
		frame_counter_ = kInitFrameSeq;
		middle_.store(2 | kUnread, std::memory_order_release);
		seq_atomic_.store(kInitFrameSeq, std::memory_order_release);
	}

	void publish(const T & data)
	{
		frame_counter_ += 2;
		if (frame_counter_ == 0)
		{
			frame_counter_ = kInitFrameSeq;
		}
		const seq_t fseq = frame_counter_;
		auto & slot = slots_[back_];
		slot.payload = data;
		slot.seq = fseq;
		// release 发布完整帧，acquire 后才能复用读者归还的槽。
		back_ = middle_.exchange(back_ | kUnread, std::memory_order_acq_rel) & ~kUnread;
		seq_atomic_.store(fseq, std::memory_order_release);
	}

	bool read(T & out, uint64_t & seq_out) const
	{
		const unsigned m = middle_.load(std::memory_order_acquire);
		if (m & kUnread)
		{
			// 只有读者会清除未读位。写者可能已替换中间槽，取交换返回的索引。
			front_ = middle_.exchange(front_, std::memory_order_acq_rel) & ~kUnread;
			reader_has_frame_ = true;
		}
		else if (!reader_has_frame_)
		{
			return false;
		}
		const auto & slot = slots_[front_];
		out = slot.payload;
		seq_out = slot.seq;
		return true;
	}

	FrameKind readLastFrame(T & out, uint64_t & seq_out) const
	{
		return read(out, seq_out) ? frameKind(seq_out) : FrameKind::kNone;
	}

	// 仅供轮询，实际读到的帧序与载荷取自同一槽。
	[[nodiscard]] uint64_t seq() const
	{
		return seq_atomic_.load(std::memory_order_acquire);
	}
	[[nodiscard]] uint32_t tears() const
	{
		return 0;
	}

private:
	static_assert(std::atomic<unsigned>::is_always_lock_free);
	static constexpr unsigned kUnread = 4;
	struct alignas(64) Slot
	{
		T payload{};
		uint64_t seq{0};
	};
	Slot slots_[3];
	alignas(64) unsigned back_{1};
	seq_t frame_counter_{0};
	alignas(64) mutable unsigned front_{0};
	mutable bool reader_has_frame_{false};
	alignas(64) mutable std::atomic<unsigned> middle_{2};
	alignas(64) std::atomic<seq_t> seq_atomic_{0};
};
} // namespace unistackbot_common
#endif // UNISTACKBOT_COMMON__SP_LATEST_HPP_
