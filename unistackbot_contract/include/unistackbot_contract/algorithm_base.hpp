#pragma once
#include "unistackbot_contract/plugin_export.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace unistackbot_algorithm
{

// Views are borrowed for the duration of a hook. Only configure allocates.
class AlgorithmBase : public ControlAlgorithm
{
	static constexpr std::size_t missing = static_cast<std::size_t>(-1);
	struct Axis
	{
		std::string name;
		std::uint8_t mask;
		std::array<std::size_t, 3> rows{missing, missing, missing};
		std::array<std::size_t, kMaxCommandChannelCount> slots{};
		double hold{};
		double target{};
		bool targeted{};
		std::array<double, kMaxCommandChannelCount> direct{};
		unsigned present{};
	};
	struct Targets
	{
		bool joint{};
		bool twist{};
		bool stopped{};
		double speed{};
		std::array<double, 6> body{};
	};
	static bool usable(const ObservationField & f)
	{
		return f.valid && f.supported && std::isfinite(f.value);
	}

public:
	struct InitContext
	{
		double dt_s;
		const char * config_path;
		const std::vector<std::string> & resources;
		const std::vector<std::uint8_t> & channel_masks;
		const std::vector<std::string> & sensor_names;
		std::size_t findSensorIndex(std::string_view name) const
		{
			return std::find(sensor_names.begin(), sensor_names.end(), name) - sensor_names.begin();
		}
	};

	class StateView
	{

		std::size_t row(std::size_t i, unsigned c) const
		{
			return i < size() ? base.axes_[i].rows[c] : missing;
		}
		bool valid(std::size_t r) const
		{
			return obs.fields.data && r < obs.fields.count && usable(obs.fields[r]);
		}
		double read(std::size_t r) const
		{
			return valid(r) ? obs.fields[r].value : 0.;
		}

	public:
		StateView(const AlgorithmBase & b, const ObservationView & o, double period) : base(b), obs(o), dt(period)
		{
		}
		std::size_t size() const
		{
			return base.axes_.size();
		}
		double dtS() const
		{
			return dt;
		}
		ClockDomain clockDomain() const noexcept
		{
			return obs.clock_domain;
		}
		Timestamp receiveTimestamp(std::size_t i) const noexcept
		{
			if (obs.fields.data && i < obs.fields.count)
			{
				return obs.fields[i].receive_stamp;
			}
			else
			{
				return Timestamp{};
			}
		}
		Timestamp sampleTimestamp(std::size_t i) const noexcept
		{
			if (obs.fields.data && i < obs.fields.count)
			{
				return obs.fields[i].sample_stamp;
			}
			else
			{
				return Timestamp{0, ClockDomain::kDevice, false};
			}
		}
		std::uint64_t timestampNs() const
		{
			std::uint64_t t = 0;
			if (obs.fields.data && obs.fields.count == base.field_count_)
			{
				for (std::size_t i = 0; i < obs.fields.count; ++i)
				{
					t = std::max(t, obs.fields[i].stamp_ns);
				}
			}
			return t;
		}
		bool healthy() const
		{
			if (!obs.anchor_valid || !obs.fields.data || obs.fields.count != base.field_count_ || !std::isfinite(dt) || dt <= 0.)
			{
				return false;
			}
			for (std::size_t i = 0; i < obs.fields.count; ++i)
			{
				if (!valid(i) && !base.optional_[i])
				{
					return false;
				}
			}
			return true;
		}
		bool hasPos(std::size_t i) const
		{
			return valid(row(i, 0));
		}
		bool hasVel(std::size_t i) const
		{
			return valid(row(i, 1));
		}
		bool hasEff(std::size_t i) const
		{
			return valid(row(i, 2));
		}
		double pos(std::size_t i) const
		{
			return read(row(i, 0));
		}
		double vel(std::size_t i) const
		{
			return read(row(i, 1));
		}
		double eff(std::size_t i) const
		{
			return read(row(i, 2));
		}
		std::size_t sensorCount() const
		{
			return base.sensors_.size();
		}
		bool sensorValid(std::size_t i) const
		{
			return i < sensorCount() && valid(base.sensors_[i]);
		}
		double sensorValue(std::size_t i) const
		{
			return sensorValid(i) ? read(base.sensors_[i]) : 0.;
		}
		std::size_t findSensorIndex(std::string_view name) const
		{
			const auto & v = base.sensor_names_;
			return std::find(v.begin(), v.end(), name) - v.begin();
		}

	private:
		const AlgorithmBase & base;
		const ObservationView & obs;
		double dt;
	};

	class TargetView
	{
		const AlgorithmBase & b;

	public:
		explicit TargetView(const AlgorithmBase & base) : b(base)
		{
		}
		bool hasJointTarget() const
		{
			return b.targets_.joint;
		}
		bool hasJointTarget(std::size_t i) const
		{
			return i < b.axes_.size() && b.axes_[i].targeted;
		}
		double jointTarget(std::size_t i) const
		{
			return i < b.axes_.size() ? b.axes_[i].target : 0.;
		}
		double speedRate() const
		{
			return b.targets_.speed;
		}
		bool hasStiffnessRef(std::size_t i) const
		{
			return hasDirectRef(i, kChannelStiffness);
		}
		bool hasDampingRef(std::size_t i) const
		{
			return hasDirectRef(i, kChannelDamping);
		}
		double stiffnessRef(std::size_t i) const
		{
			return directRef(i, kChannelStiffness);
		}
		double dampingRef(std::size_t i) const
		{
			return directRef(i, kChannelDamping);
		}
		bool hasDirectRef(std::size_t i, unsigned c) const
		{
			return c < kMaxCommandChannelCount && isSupportedJointChannel(c) && i < b.axes_.size() && (b.axes_[i].present & (1u << c));
		}
		double directRef(std::size_t i, unsigned c) const
		{
			return hasDirectRef(i, c) ? b.axes_[i].direct[c] : 0.;
		}
		bool hasTwist() const
		{
			return b.targets_.twist;
		}
		const auto & twist() const
		{
			return b.targets_.body;
		}
		bool stopped() const
		{
			return b.targets_.stopped;
		}
		std::uint64_t epoch() const
		{
			return b.epoch_;
		}
	};

	class CommandWriter
	{
		friend class AlgorithmBase;

		CommandWriter(AlgorithmBase & b, CycleOutput & o) : base(b), refs(o.refs)
		{
		}
		bool set(std::size_t i, std::uint8_t c, double v, bool ff)
		{
			if (c >= kChannelStiffness && (!std::isfinite(v) || v < 0))
			{
				failed = true;
				return false;
			}
			if (i >= base.axes_.size() || !(base.axes_[i].mask & (1u << c)))
			{
				return false;
			}
			if (!std::isfinite(v))
			{
				failed = true;
				return false;
			}
			auto & slot = base.axes_[i].slots[c];
			if (slot == missing)
			{
				slot = refs.count++;
			}
			refs[slot] = {i, c, 0, v, ff};
			return true;
		}

	public:
		bool setPosition(std::size_t i, double v, bool ff = false)
		{
			return set(i, 0, v, ff);
		}
		bool setVelocity(std::size_t i, double v, bool ff = false)
		{
			return set(i, 1, v, ff);
		}
		bool setStiffness(std::size_t i, double v)
		{
			return set(i, kChannelStiffness, v, false);
		}
		bool setDamping(std::size_t i, double v)
		{
			return set(i, kChannelDamping, v, false);
		}
		bool setEffort(std::size_t i, double v, bool ff = false)
		{
			return set(i, 2, v, ff);
		}

	private:
		AlgorithmBase & base;
		MutableSpan<InterfaceReference> & refs;
		bool failed{};
	};

protected:
	std::size_t resourceIndex(std::string_view name) const
	{
		return index(name);
	}
	AlgorithmCapabilities capabilities{};
	virtual bool onInit(const InitContext &, std::string &)
	{
		return true;
	}
	virtual bool onActivate(const StateView &, std::string &)
	{
		return true;
	}
	virtual Admission onCommand(const AlgorithmCommand &, const StateView &)
	{
		return {AdmissionKind::kAccepted, AdmissionReason::kNone, 0, false};
	}
	virtual void onStep(const StateView &, const TargetView &, CommandWriter &) = 0;
	virtual void onDeactivate(bool)
	{
	}

private:
	std::size_t index(std::string_view name) const
	{
		for (std::size_t i = 0; i < axes_.size(); ++i)
		{
			if (axes_[i].name == name)
			{
				return i;
			}
		}
		return missing;
	}
	void reset(bool stop, const StateView * state)
	{
		targets_ = {};
		targets_.stopped = stop;
		for (std::size_t i = 0; i < axes_.size(); ++i)
		{
			auto & a = axes_[i];
			if (state && state->hasPos(i))
			{
				a.hold = state->pos(i);
			}
			a.target = a.hold;
			a.targeted = false;
			a.present = 0;
		}
	}
	static Admission reject(AdmissionReason reason = AdmissionReason::kInputInvalid)
	{
		return {AdmissionKind::kRejected, reason, 0, false};
	}
	template <std::size_t N> static bool terminated(const char (&s)[N])
	{
		return std::memchr(s, 0, N);
	}

public:
	ConfigureResult configure(const AlgorithmConfig & cfg) final
	{
		ConfigureResult r{};
		auto fail = [&](const char * why)
		{
			r.code = Status::kInvalid;
			std::snprintf(r.reason, sizeof(r.reason), "%s", why);
			return r;
		};
		if (active_)
		{
			return fail("already active");
		}
		configured_ = false;
		const auto names = cfg.command_resources;
		const auto masks = cfg.command_channel_masks;
		const auto rows = cfg.observation_bindings;
		if (cfg.abi_version != kAlgorithmAbiVersion || !std::isfinite(cfg.dt_s) || cfg.dt_s < 1e-6 || cfg.dt_s > 1. || !terminated(cfg.private_config_path) || !names.count || !names.data ||
			masks.count != names.count || !masks.data || !rows.count || !rows.data || (cfg.end_effectors.count && !cfg.end_effectors.data))
		{
			return fail("invalid ABI, period, path or binding spans");
		}
		dt_ = cfg.dt_s;
		axes_.clear();
		sensors_.clear();
		sensor_names_.clear();
		channels_ = 0;
		field_count_ = rows.count;
		optional_.assign(rows.count, false);
		routes_.resize(names.count);
		std::vector<std::string> resources;
		for (std::size_t i = 0; i < names.count; ++i)
		{
			if (!terminated(names[i]) || !names[i][0] || index(names[i]) != missing || !masks[i] || (masks[i] & ~kSupportedJointChannelMask))
			{
				return fail("invalid or repeated command resource");
			}
			axes_.push_back({names[i], masks[i]});
			resources.emplace_back(names[i]);
			for (unsigned c = 0; c < kMaxCommandChannelCount; ++c)
			{
				channels_ += (masks[i] >> c) & 1;
			}
		}
		for (std::size_t j = 0; j < rows.count; ++j)
		{
			const auto & row = rows[j];
			if (!terminated(row.resource) || !row.resource[0] || !terminated(row.interface_name))
			{
				return fail("invalid observation name");
			}
			auto i = index(row.resource);
			unsigned c = static_cast<unsigned>(row.kind);
			optional_[j] = row.optional && !row.required_for_anchor;
			if (i != missing && c < 3)
			{
				if (axes_[i].rows[c] != missing)
				{
					return fail("duplicate joint observation");
				}
				axes_[i].rows[c] = j;
				if (c == 0 && (axes_[i].mask & 1))
				{
					optional_[j] = false;
				}
			}
			else
			{
				std::string name(row.resource);
				if (row.interface_name[0])
				{
					name += std::string("/") + row.interface_name;
				}
				if (std::find(sensor_names_.begin(), sensor_names_.end(), name) != sensor_names_.end())
				{
					return fail("duplicate sensor observation");
				}
				sensor_names_.push_back(name);
				sensors_.push_back(j);
			}
		}
		for (const auto & a : axes_)
		{
			if ((a.mask & 1) && a.rows[0] == missing)
			{
				return fail("missing position anchor");
			}
		}

		capabilities = {};
		capabilities.semantic_version = kAlgorithmAbiVersion;
		capabilities.rt_safe = capabilities.produces_reference_sequence = true;
		capabilities.min_dt_s = 1e-6;
		capabilities.max_dt_s = 1.;
		for (auto t : {CommandType::kJointServo, CommandType::kBodyTwist, CommandType::kDirectReference, CommandType::kStop, CommandType::kResume})
		{
			capabilities.supports[static_cast<unsigned>(t)] = true;
		}
		std::vector<std::uint8_t> channels(masks.data, masks.data + masks.count);
		error_.clear();
		error_.reserve(128);
		if (!onInit({dt_, cfg.private_config_path, resources, channels, sensor_names_}, error_))
		{
			return fail(error_.empty() ? "initialization rejected" : error_.c_str());
		}
		r.capabilities = capabilities;
		configured_ = true;
		return r;
	}

	ActivateResult activate(const ObservationView & obs) final
	{
		StateView state(*this, obs, dt_);
		ActivateResult result{Status::kInvalid, {}, false};
		if (!configured_ || !state.healthy())
		{
			return result;
		}
		error_.clear();
		if (!onActivate(state, error_))
		{
			std::snprintf(result.reason, sizeof(result.reason), "%s", error_.c_str());
			return result;
		}
		reset(false, &state);
		active_ = true;
		return {Status::kOk, {}, true};
	}

	Admission submit(const AlgorithmCommand & cmd, const ObservationView & obs) final
	{
		if (!active_)
		{
			return reject(AdmissionReason::kNotReady);
		}
		StateView state(*this, obs, dt_);
		const Admission accepted{AdmissionKind::kAccepted, AdmissionReason::kNone, 0, false};
		if (cmd.type == CommandType::kStop)
		{
			if (!targets_.stopped)
			{
				reset(true, state.healthy() ? &state : nullptr);
			}
			++epoch_;
			return accepted;
		}
		if (cmd.type == CommandType::kResume)
		{
			if (!activate(obs).module_initialized)
			{
				return reject();
			}
			++epoch_;
			return accepted;
		}
		if (targets_.stopped)
		{
			return reject(AdmissionReason::kSoftStop);
		}
		const unsigned type = static_cast<unsigned>(cmd.type);
		if (type >= kCommandTypeCount || !capabilities.supports[type])
		{
			return reject(AdmissionReason::kUnsupportedCmd);
		}
		if (!state.healthy())
		{
			return reject();
		}
		auto names = cmd.joint_targets;
		auto refs = cmd.direct_refs;
		if (cmd.type == CommandType::kJointServo)
		{
			if (!names.count || names.count > axes_.size() || !names.data || !cmd.values.data || cmd.values.count != names.count || !std::isfinite(cmd.speed_rate) || cmd.speed_rate < 0.)
			{
				return reject();
			}
			for (std::size_t j = 0; j < names.count; ++j)
			{
				if (!terminated(names[j]) || !std::isfinite(cmd.values[j]))
				{
					return reject();
				}
				auto i = index(names[j]);
				if (i == missing || !(axes_[i].mask & 1))
				{
					return reject();
				}
				for (std::size_t k = 0; k < j; ++k)
				{
					if (routes_[k] == i)
					{
						return reject();
					}
				}
				routes_[j] = i;
			}
		}
		else if (cmd.type == CommandType::kDirectReference)
		{
			if (!refs.data || !refs.count || refs.count > channels_)
			{
				return reject();
			}
			for (std::size_t j = 0; j < refs.count; ++j)
			{
				auto & r = refs[j];
				if (r.resource_index >= axes_.size() || !isSupportedJointChannel(r.channel) || (r.channel >= kChannelStiffness && r.value < 0) || r.element ||
					!(axes_[r.resource_index].mask & (1u << r.channel)) || !std::isfinite(r.value))
				{
					return reject();
				}
				for (std::size_t k = 0; k < j; ++k)
				{
					if (refs[k].resource_index == r.resource_index && refs[k].channel == r.channel)
					{
						return reject();
					}
				}
			}
		}
		else if (cmd.type == CommandType::kBodyTwist)
		{
			for (double x : cmd.twist)
			{
				if (!std::isfinite(x))
				{
					return reject();
				}
			}
		}
		else
		{
			return reject(AdmissionReason::kUnsupportedCmd);
		}

		auto admission = onCommand(cmd, state);
		if (admission.kind != AdmissionKind::kAccepted)
		{
			return admission;
		}
		reset(false, nullptr);
		if (cmd.type == CommandType::kJointServo)
		{
			targets_.joint = true;
			targets_.speed = cmd.speed_rate;
			for (std::size_t j = 0; j < names.count; ++j)
			{
				auto & a = axes_[routes_[j]];
				a.targeted = true;
				a.target = cmd.values[j];
			}
		}
		else if (cmd.type == CommandType::kDirectReference)
		{
			for (std::size_t j = 0; j < refs.count; ++j)
			{
				const auto & r = refs[j];
				auto & a = axes_[r.resource_index];
				a.present |= 1u << r.channel;
				a.direct[r.channel] = r.value;
			}
		}
		else
		{
			targets_.twist = true;
			std::copy_n(cmd.twist, 6, targets_.body.begin());
		}
		++epoch_;
		return admission;
	}

	StepResult step(const CycleInput & in, CycleOutput & out) final
	{
		out.refs.count = out.events.count = out.plan_results.count = 0;
		if (!active_ || !out.refs.data || out.refs.capacity < channels_)
		{
			return StepResult::kFault;
		}
		StateView state(*this, in.observation, in.actual_dt_s);
		if (!targets_.stopped && !state.healthy())
		{
			reset(true, nullptr);
			++epoch_;
		}
		for (auto & a : axes_)
		{
			a.slots.fill(missing);
		}
		CommandWriter writer(*this, out);
		if (!targets_.stopped)
		{
			onStep(state, TargetView(*this), writer);
		}
		if (writer.failed)
		{
			out.refs.count = 0;
			return StepResult::kFault;
		}
		// Fill only motion channels. An omitted gain retains the hardware command.
		for (std::size_t i = 0; i < axes_.size(); ++i)
		{
			auto & a = axes_[i];
			if (a.slots[0] == missing)
			{
				writer.setPosition(i, a.hold);
			}
			else
			{
				a.hold = out.refs[a.slots[0]].value;
			}
			if (a.slots[1] == missing)
			{
				writer.setVelocity(i, 0.);
			}
			if (a.slots[2] == missing)
			{
				writer.setEffort(i, 0.);
			}
		}
		out.state = targets_.stopped ? AlgorithmState::kHolding : AlgorithmState::kRunning;
		out.output_class = targets_.stopped ? OutputClass::kHolding : OutputClass::kNormal;
		out.brake_complete = targets_.stopped;
		out.stop_transaction_id_echo = in.stop_transaction_id;
		out.reference_sequence = ++sequence_;
		out.output_epoch = epoch_;
		out.used_snapshot_id = in.observation.snapshot_id;
		out.used_freshest_sample_id = in.observation.freshest_sample_id;
		out.generated_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
		out.valid_for_ns = 50000000;
		return StepResult::kNewReference;
	}

	DeactivateResult deactivate(const DeactivateRequest & request) final
	{
		active_ = false;
		onDeactivate(request.allow_brake);
		return {Status::kOk, {}, true, true};
	}

private:
	std::vector<Axis> axes_;
	std::vector<std::size_t> sensors_;
	std::vector<std::size_t> routes_;
	std::vector<std::string> sensor_names_;
	std::vector<bool> optional_;
	std::size_t field_count_{};
	std::size_t channels_{};
	std::uint64_t epoch_{};
	std::uint64_t sequence_{};
	double dt_{};
	Targets targets_;
	bool configured_{};
	bool active_{};
	std::string error_;
};
} // namespace unistackbot_algorithm
