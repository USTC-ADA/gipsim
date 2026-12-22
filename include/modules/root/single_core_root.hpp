#ifndef MODULES_ROOT_SINGLE_CORE_ROOT_HPP
#define MODULES_ROOT_SINGLE_CORE_ROOT_HPP

#include "common/log.hpp"
#include "interface/module.hpp"
#include "interface/simulation_result.hpp"
#include "interface/trace.hpp"
#include "modules/cpu/cpu.hpp"
#include <nlohmann/json.hpp>
#include <string>
#include <utility>

#if DETAILED_STATS

#include "interface/stats.hpp"

#endif // DETAILED_STATS

namespace modules {

#if DETAILED_STATS

class SingleCoreRootStats final : public interface::Stats {
public:
    explicit SingleCoreRootStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final { return nlohmann::json::object(); }

    Stats & operator+=(const Stats & rhs) override final {
        (void)dynamic_cast<const SingleCoreRootStats &>(rhs);
        return *this;
    }

    void reset() override final {}
};

#endif // DETAILED_STATS

/**
 * @brief Root module for a single-core target system (no cross-core eviction or shared-queue participation).
 */
template <interface::trace_like Trace> class SingleCoreRoot final : public interface::Root<Trace> {
public:
    SingleCoreRoot(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name))
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
    }

    interface::SimulationResult simulate(Trace & trace) override final {
        if (!cpu_) [[unlikely]] { LOG_FATAL(R"(SingleCoreRoot "{}" cpu is not connected)", component_name_); }
        return cpu_->simulate(trace);
    }

    void connect(const std::string & subcomponent_type, interface::Module * subcomponent) override final {
        if (subcomponent_type == "cpu") {
            cpu_ = dynamic_cast<Cpu<Trace> *>(subcomponent);
            if (!cpu_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Cpu instance)", subcomponent_type, component_name_); }
            return;
        }
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }

    void disconnect() override final { cpu_ = nullptr; }

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    inline static const std::string class_name_ = "SingleCoreRoot";

    const std::string spec_name_;
    const std::string component_name_;
    Cpu<Trace> * cpu_ = nullptr;

#if DETAILED_STATS

    SingleCoreRootStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_ROOT_SINGLE_CORE_ROOT_HPP
