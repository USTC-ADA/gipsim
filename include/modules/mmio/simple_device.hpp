#ifndef MODULES_MMIO_SIMPLE_DEVICE_HPP
#define MODULES_MMIO_SIMPLE_DEVICE_HPP

#include "common/log.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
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

class SimpleDeviceStats final : public interface::Stats {
    friend class SimpleDevice;

private:
    common::MomentAccumulator<0> load_count_;
    common::MomentAccumulator<0> store_count_;

public:
    explicit SimpleDeviceStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final {
        return nlohmann::json{
            {  "load_count",  load_count_.count() },
            { "store_count", store_count_.count() },
        };
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const SimpleDeviceStats &>(rhs);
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
 * @brief Lightweight fixed-latency MMIO device.
 *
 * @note Models only the device's own service latency (excluding interconnect/bridge routing latency).
 *       Stores are posted at entry when posted_writes is enabled (default), and complete after latency_.
 */
class SimpleDevice final : public Mmio {
public:
    SimpleDevice(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          latency_(spec_configs.at("latency").get<common::cycle_t>()),
          posted_writes_(spec_configs.at("posted_writes").get<bool>())
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
    }

    common::cycle_t load(common::cycle_t start, uint64_t) override final {
#if DETAILED_STATS
        stats_.load_count_.add_sample();
#endif
        return start + latency_;
    }

    StoreResult store(common::cycle_t start, uint64_t) override final {
#if DETAILED_STATS
        stats_.store_count_.add_sample();
#endif
        if (posted_writes_) {
            return {
                .posted_cycle = start,
                .write_latency = static_cast<uint32_t>(latency_),
                .is_posted = true,
            };
        }
        return {
            .posted_cycle = start + latency_,
            .write_latency = 0,
            .is_posted = false,
        };
    }

    void connect(const std::string & subcomponent_type, Module *) override final {
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }
    void disconnect() override final {}

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    inline static const std::string class_name_ = "SimpleDevice";

    const std::string spec_name_;
    const std::string component_name_;

    const common::cycle_t latency_;
    const bool posted_writes_;

#if DETAILED_STATS

    SimpleDeviceStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_MMIO_SIMPLE_DEVICE_HPP
