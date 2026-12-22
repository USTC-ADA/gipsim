#ifndef MODULES_MMIO_MEMORY_ADAPTER_HPP
#define MODULES_MMIO_MEMORY_ADAPTER_HPP

#include "common/log.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include "modules/memory/memory.hpp"
#include "modules/mmio/mmio.hpp"
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>

#if DETAILED_STATS

#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"

#endif // DETAILED_STATS

namespace modules {

#if DETAILED_STATS

class MemoryAdapterStats final : public interface::Stats {
    friend class MemoryAdapter;

private:
    common::MomentAccumulator<0> load_count_;
    common::MomentAccumulator<0> store_count_;

public:
    explicit MemoryAdapterStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final {
        return nlohmann::json{
            {  "load_count",  load_count_.count() },
            { "store_count", store_count_.count() },
        };
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const MemoryAdapterStats &>(rhs);
        load_count_ += other.load_count_;
        store_count_ += other.store_count_;
        return *this;
    }

    void reset() override final {
        load_count_.reset();
        store_count_.reset();
    }
};

#endif // DETAILED_STATS

/**
 * @brief Adapter that exposes a Memory module (e.g. DRAM / MainMemory) as an Mmio target.
 *
 * @note Intended for uncacheable RAM traffic routed through Interconnect.
 *       Forwards requests with RequestSource::DATA_ACCESS (bypassing writeback-only paths).
 */
class MemoryAdapter final : public Mmio {
public:
    MemoryAdapter(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          posted_writes_(spec_configs.at("posted_writes").get<bool>())
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
    }

    common::cycle_t load(common::cycle_t start, uint64_t addr) override final {
        if (!memory_) [[unlikely]] { LOG_FATAL(R"(MemoryAdapter "{}" is not connected to a Memory instance)", component_name_); }

#if DETAILED_STATS
        stats_.load_count_.add_sample();
#endif

        return memory_->load(start, addr, 0, RequestSource::DATA_ACCESS);
    }

    StoreResult store(common::cycle_t start, uint64_t addr) override final {
        if (!memory_) [[unlikely]] { LOG_FATAL(R"(MemoryAdapter "{}" is not connected to a Memory instance)", component_name_); }

#if DETAILED_STATS
        stats_.store_count_.add_sample();
#endif

        const auto completed = memory_->store(start, addr, 0, RequestSource::DATA_ACCESS);
        if (posted_writes_) {
            return {
                .posted_cycle = start,
                .write_latency = static_cast<uint32_t>(completed - start),
                .is_posted = true,
            };
        }
        return {
            .posted_cycle = completed,
            .write_latency = 0,
            .is_posted = false,
        };
    }

    void connect(const std::string & subcomponent_type, Module * subcomponent) override final {
        if (subcomponent_type == "memory") {
            memory_ = dynamic_cast<Memory *>(subcomponent);
            if (!memory_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Memory instance)", subcomponent_type, component_name_); }
            return;
        }
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }

    void disconnect() override final { memory_ = nullptr; }

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    inline static const std::string class_name_ = "MemoryAdapter";

    const std::string spec_name_;
    const std::string component_name_;
    const bool posted_writes_;
    Memory * memory_ = nullptr;

#if DETAILED_STATS

    MemoryAdapterStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_MMIO_MEMORY_ADAPTER_HPP
