#ifndef MODULES_MMIO_INTERCONNECT_HPP
#define MODULES_MMIO_INTERCONNECT_HPP

#include "common/log.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include "modules/mmio/mmio.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

#if DETAILED_STATS

#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"
#include <ranges>

#endif // DETAILED_STATS

namespace modules {

#if DETAILED_STATS

class InterconnectStats final : public interface::Stats {
    friend class Interconnect;

private:
    struct RouteStats {
        std::string name;
        common::MomentAccumulator<1> load;
        common::MomentAccumulator<1> store;
    };

    // Index [0, region_count) matches Interconnect::regions_ (sorted by begin); index region_count is default_route_.
    std::vector<RouteStats> routes_ = {};

public:
    explicit InterconnectStats(const nlohmann::json & configs) {
        struct RegionTarget {
            uint64_t begin;
            std::string name;
        };
        auto items = configs.at("regions") | std::views::transform([](const nlohmann::json & region) {
                         return RegionTarget{
                             .begin = region.at("begin").get<uint64_t>(),
                             .name = region.at("target").get<std::string>(),
                         };
                     })
                     | std::ranges::to<std::vector>();
        std::ranges::sort(items, {}, &RegionTarget::begin);

        routes_.reserve(items.size() + 1);
        for (auto & item : items) { routes_.push_back({ .name = std::move(item.name), .load = {}, .store = {} }); }
        routes_.push_back({ .name = configs.at("default_target").get<std::string>(), .load = {}, .store = {} });
    }

    nlohmann::json dump_json() const override final {
        auto make_op = [](const common::MomentAccumulator<1> & acc) {
            return nlohmann::json{
                {           "count",                    acc.count() },
                { "average_latency", acc.count() ? acc.mean() : 0.0 },
            };
        };

        common::MomentAccumulator<1> total_load;
        common::MomentAccumulator<1> total_store;
        std::vector<RouteStats> merged;
        for (const auto & entry : routes_) {
            total_load += entry.load;
            total_store += entry.store;
            if (auto it = std::ranges::find(merged, entry.name, &RouteStats::name); it == merged.end()) { merged.push_back(entry); }
            else {
                it->load += entry.load;
                it->store += entry.store;
            }
        }

        auto targets = nlohmann::json::object();
        for (const auto & entry : merged) {
            targets[entry.name] = nlohmann::json{
                {  "load",  make_op(entry.load) },
                { "store", make_op(entry.store) },
            };
        }

        return nlohmann::json{
            {    "load",  make_op(total_load) },
            {   "store", make_op(total_store) },
            { "targets",              targets },
        };
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const InterconnectStats &>(rhs);
        for (size_t i = 0; i < routes_.size(); ++i) {
            routes_[i].load += other.routes_[i].load;
            routes_[i].store += other.routes_[i].store;
        }
        return *this;
    }

    void reset() override final {
        for (auto & entry : routes_) {
            entry.load.reset();
            entry.store.reset();
        }
    }
};

#endif // DETAILED_STATS

/**
 * @brief Physical-address router for uncacheable / MMIO traffic.
 *
 * @note Dispatches each access to the target Mmio module whose half-open physical window [begin, end)
 *       contains the address (or to default_target), adding interconnect/bridge request_latency on the
 *       forward path and response_latency on the return path.
 *       Posted-write policy is decided by the downstream Mmio module; memory attributes live in Mmu.
 */
class Interconnect final : public Mmio {
public:
    Interconnect(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          regions_(read_regions_(spec_configs)),
          default_route_{
              .target_name = spec_configs.at("default_target").get<std::string>(),
              .request_latency = spec_configs.at("default_request_latency").get<common::cycle_t>(),
              .response_latency = spec_configs.at("default_response_latency").get<common::cycle_t>(),
          }
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
        if (default_route_.target_name.empty()) { LOG_FATAL(R"(Interconnect "{}" default_target must not be empty)", component_name_); }
    }

    common::cycle_t load(common::cycle_t start, uint64_t addr) override final {
        const auto idx = resolve_route_idx_(addr);
        const auto & route = idx < regions_.size() ? regions_[idx].route : default_route_;
        const auto completed = route.target->load(start + route.request_latency, addr) + route.response_latency;

#if DETAILED_STATS
        stats_.routes_[idx].load.add_sample(completed - start);
#endif

        return completed;
    }

    StoreResult store(common::cycle_t start, uint64_t addr) override final {
        const auto idx = resolve_route_idx_(addr);
        const auto & route = idx < regions_.size() ? regions_[idx].route : default_route_;
        auto result = route.target->store(start + route.request_latency, addr);

        if (result.is_posted) { result.write_latency += static_cast<uint32_t>(route.response_latency); }
        else { result.posted_cycle += route.response_latency; }

#if DETAILED_STATS
        stats_.routes_[idx].store.add_sample(result.completed_cycle() - start);
#endif

        return result;
    }

    void connect(const std::string & subcomponent_type, Module * subcomponent) override final {
        auto * mmio = dynamic_cast<Mmio *>(subcomponent);
        if (!mmio) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not an Mmio instance)", subcomponent_type, component_name_); }

        bool matched = false;
        for (auto & region : regions_) {
            if (region.route.target_name == subcomponent_type) {
                region.route.target = mmio;
                matched = true;
            }
        }
        if (default_route_.target_name == subcomponent_type) {
            default_route_.target = mmio;
            matched = true;
        }
        if (!matched) {
            LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
        }
    }
    void disconnect() override final {
        for (auto & region : regions_) { region.route.target = nullptr; }
        default_route_.target = nullptr;
    }

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    struct Route {
        std::string target_name;
        Mmio * target = nullptr;
        common::cycle_t request_latency;
        common::cycle_t response_latency;
    };

    struct Region {
        uint64_t begin = 0;
        uint64_t end = 0;
        Route route;
    };

    static std::vector<Region> read_regions_(const nlohmann::json & configs) {
        const auto & region_configs = configs.at("regions");
        std::vector<Region> regions;
        regions.reserve(region_configs.size());
        for (const auto & item : region_configs) {
            regions.emplace_back(item.at("begin").get<uint64_t>(),
                                 item.at("end").get<uint64_t>(),
                                 Route{
                                     .target_name = item.at("target").get<std::string>(),
                                     .request_latency = item.at("request_latency").get<common::cycle_t>(),
                                     .response_latency = item.at("response_latency").get<common::cycle_t>(),
                                 });
        }

        std::ranges::sort(regions, {}, &Region::begin);
        for (size_t i = 0; i < regions.size(); ++i) {
            if (regions[i].begin >= regions[i].end || regions[i].route.target_name.empty() || (i != 0 && regions[i - 1].end > regions[i].begin)) {
                LOG_FATAL("Invalid interconnect address regions");
            }
        }
        return regions;
    }

    size_t resolve_route_idx_(uint64_t addr) const {
        if (auto it = std::ranges::upper_bound(regions_, addr, {}, &Region::end); it != regions_.end() && addr >= it->begin) {
            if (!it->route.target) [[unlikely]] { LOG_FATAL(R"(Interconnect "{}" target "{}" is not connected)", component_name_, it->route.target_name); }
            return static_cast<size_t>(it - regions_.begin());
        }
        if (!default_route_.target) [[unlikely]] {
            LOG_FATAL(R"(Interconnect "{}" default target "{}" is not connected)", component_name_, default_route_.target_name);
        }
        return regions_.size();
    }

    inline static const std::string class_name_ = "Interconnect";

    const std::string spec_name_;
    const std::string component_name_;
    std::vector<Region> regions_;
    Route default_route_;

#if DETAILED_STATS

    InterconnectStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_MMIO_INTERCONNECT_HPP
