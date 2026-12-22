#ifndef MODULES_ROOT_MULTI_CORE_ROOT_HPP
#define MODULES_ROOT_MULTI_CORE_ROOT_HPP

#include "common/log.hpp"
#include "interface/module.hpp"
#include "interface/simulation_result.hpp"
#include "interface/trace.hpp"
#include "modules/cpu/cpu.hpp"
#include "modules/memory/dram.hpp"
#include "modules/memory/memory.hpp"
#include <functional>
#include <map>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <utility>

#if DETAILED_STATS

#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"

#endif // DETAILED_STATS

namespace modules {

#if DETAILED_STATS

class MultiCoreRootStats final : public interface::Stats {
    template <interface::trace_like Trace> friend class MultiCoreRoot;

private:
    common::MomentAccumulator<1> evict_lines_;

public:
    explicit MultiCoreRootStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final {
        const auto events = evict_lines_.count();
        return nlohmann::json{
            {        "evict_events",                             events },
            { "average_evict_lines", events ? evict_lines_.mean() : 0.0 },
        };
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const MultiCoreRootStats &>(rhs);
        evict_lines_ += other.evict_lines_;
        return *this;
    }

    void reset() override final { evict_lines_.reset(); }
};

#endif // DETAILED_STATS

/**
 * @brief Root module for a multi-core target system.
 *
 * @note Handles segment-entry cross-core cache eviction and sets thread-local DRAM memory participation
 *       before invoking Cpu::simulate. Eviction targets are wired directly via subcomponents:
 *         - "cpu": Cpu instance
 *         - "default_evict_target" / "default_evict_target:no_snoop": default eviction start Cache
 *         - "evict_by:<unit_id>" / "evict_by:<unit_id>:no_snoop": per-producer eviction start Cache
 *       Without ":no_snoop", eviction starts with allow_snoop = true; with ":no_snoop", allow_snoop = false.
 */
template <interface::trace_like Trace> class MultiCoreRoot final : public interface::Root<Trace> {
public:
    MultiCoreRoot(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name))
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
    }

    interface::SimulationResult simulate(Trace & trace) override final {
        if (!cpu_) [[unlikely]] { LOG_FATAL(R"(MultiCoreRoot "{}" cpu is not connected)", component_name_); }

        const auto evict_lines = trace.evict_lines();
        if (!evict_lines.empty()) {
            const auto from = trace.evict_from();
            const auto it = evict_routes_.find(from);
            const auto target = (it != evict_routes_.end()) ? it->second : default_evict_target_;
            if (!target.cache) [[unlikely]] { LOG_FATAL(R"(MultiCoreRoot "{}" has no evict target for producer "{}")", component_name_, from); }
            target.cache->evict(evict_lines, target.allow_snoop);
#if DETAILED_STATS
            stats_.evict_lines_.add_sample(static_cast<double>(evict_lines.size()));
#endif
        }

        Dram::set_memory_participation(trace.memory_participation());
        return cpu_->simulate(trace);
    }

    void connect(const std::string & subcomponent_type, interface::Module * subcomponent) override final {
        if (subcomponent_type == "cpu") {
            cpu_ = dynamic_cast<Cpu<Trace> *>(subcomponent);
            if (!cpu_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Cpu instance)", subcomponent_type, component_name_); }
            return;
        }

        constexpr std::string_view no_snoop_suffix = ":no_snoop";
        constexpr std::string_view evict_by_prefix = "evict_by:";

        std::string_view key = subcomponent_type;
        bool allow_snoop = true;
        if (key.ends_with(no_snoop_suffix)) {
            allow_snoop = false;
            key.remove_suffix(no_snoop_suffix.size());
        }

        if (key == "default_evict_target") {
            auto * cache = dynamic_cast<Cache *>(subcomponent);
            if (!cache) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Cache instance)", subcomponent_type, component_name_); }
            default_evict_target_ = { .cache = cache, .allow_snoop = allow_snoop };
            return;
        }

        if (key.starts_with(evict_by_prefix)) {
            key.remove_prefix(evict_by_prefix.size());
            if (!key.empty()) {
                auto * cache = dynamic_cast<Cache *>(subcomponent);
                if (!cache) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Cache instance)", subcomponent_type, component_name_); }
                evict_routes_[std::string(key)] = { .cache = cache, .allow_snoop = allow_snoop };
                return;
            }
        }

        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }

    void disconnect() override final {
        cpu_ = nullptr;
        evict_routes_.clear();
        default_evict_target_ = {};
    }

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    struct EvictTarget {
        Cache * cache = nullptr;
        bool allow_snoop = true;
    };

    inline static const std::string class_name_ = "MultiCoreRoot";

    const std::string spec_name_;
    const std::string component_name_;
    Cpu<Trace> * cpu_ = nullptr;
    std::map<std::string, EvictTarget, std::less<>> evict_routes_;
    EvictTarget default_evict_target_{};

#if DETAILED_STATS

    MultiCoreRootStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_ROOT_MULTI_CORE_ROOT_HPP
