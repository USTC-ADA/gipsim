#ifndef INTERFACE_STATS_COLLECTOR_HPP
#define INTERFACE_STATS_COLLECTOR_HPP

#if DETAILED_STATS

#include "interface/stats.hpp"
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace interface {

class StatsCollector {
public:
    static void init(const nlohmann::json & hw_specs) {
        const auto & specs = hw_specs.at("specs");
        for (const auto & [simulation_unit_id, unit_config] : hw_specs.at("simulation_units").items()) {
            for (const auto & component : unit_config.at("components")) {
                const auto & component_name = component.at("component_name").get_ref<const std::string &>();
                const auto & spec_name = component.at("spec_name").get_ref<const std::string &>();
                const auto & spec = specs.at(spec_name);
                const auto & class_name = spec.at("class_name").get_ref<const std::string &>();
                if (!stats_map_.contains(component_name)) { stats_map_.emplace(component_name, Stats::create(class_name, spec)); }
            }
        }
    }

    static const std::unordered_map<std::string, std::unique_ptr<Stats>> & stats_map() { return stats_map_; }

    static void collect(const std::vector<std::pair<std::string, const Stats &>> & stats_list) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto & [component_name, stats] : stats_list) { *stats_map_.at(component_name) += stats; }
    }

private:
    inline static std::unordered_map<std::string, std::unique_ptr<Stats>> stats_map_ = {};
    inline static std::mutex mutex_ = {};
};

} // namespace interface

#endif // DETAILED_STATS

#endif // INTERFACE_STATS_COLLECTOR_HPP
