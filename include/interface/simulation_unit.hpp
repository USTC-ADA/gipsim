#ifndef INTERFACE_SIMULATION_UNIT_HPP
#define INTERFACE_SIMULATION_UNIT_HPP

#include "common/log.hpp"
#include "interface/module.hpp"
#include "interface/simulation_result.hpp"
#include "interface/trace.hpp"
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <utility>

#if DETAILED_STATS

#include "interface/stats.hpp"
#include "interface/stats_collector.hpp"
#include <algorithm>
#include <ranges>
#include <vector>

#endif // DETAILED_STATS

namespace interface {

template <trace_like Trace> class SimulationUnit {
private:
    // * simulation unit id, corresponding to QEMU vcpu_id for now
    std::string id_;

    // * component name => runtime instance
    std::unordered_map<std::string, std::unique_ptr<Module>> instances_;
    // * top-level root component instance for this simulation unit
    Root<Trace> * root_;

public:
    SimulationUnit(std::string simulation_unit_id, std::unordered_map<std::string, std::unique_ptr<Module>> instances, Root<Trace> * root)
        : id_(std::move(simulation_unit_id)),
          instances_(std::move(instances)),
          root_(root) {}
    SimulationUnit(SimulationUnit && other) noexcept
        : id_(std::move(other.id_)),
          instances_(std::move(other.instances_)),
          root_(std::exchange(other.root_, nullptr)) {}
    SimulationUnit & operator=(SimulationUnit && other) noexcept {
        if (this != &other) {
            id_ = std::move(other.id_);
            instances_ = std::move(other.instances_);
            root_ = std::exchange(other.root_, nullptr);
        }
        return *this;
    }

    void warmup(Trace & warmup_trace) {
        root_->simulate(warmup_trace);

#if DETAILED_STATS

        std::ranges::for_each(instances_, [](const auto & entry) { entry.second->reset_stats(); });

#endif // DETAILED_STATS
    }

    SimulationResult simulate(Trace & trace) {
        auto result = root_->simulate(trace);

#if DETAILED_STATS

        StatsCollector::collect(instances_ | std::views::transform([](const std::pair<const std::string, std::unique_ptr<Module>> & entry) {
                                    return std::pair<std::string, const Stats &>(entry.second->component_name(), entry.second->stats());
                                })
                                | std::ranges::to<std::vector>());
        std::ranges::for_each(instances_, [](const auto & entry) { entry.second->reset_stats(); });

#endif // DETAILED_STATS

        return result;
    }

    SimulationResult simulate(Trace & warmup_trace, Trace & trace) {
        warmup(warmup_trace);
        return simulate(trace);
    }

    const std::string & id() const { return id_; }

private:
    // * spec name => spec config
    inline static std::unordered_map<std::string, nlohmann::json> specs_ = {};
    // * simulation unit id => simulation unit config
    inline static std::unordered_map<std::string, nlohmann::json> simulation_unit_configs_ = {};

public:
    static void init(const nlohmann::json & hw_specs) {
        specs_.clear();
        simulation_unit_configs_.clear();
        for (auto & [spec_name, spec_config] : hw_specs.at("specs").items()) { specs_[spec_name] = spec_config; }
        for (auto & [simulation_unit_id, simulation_unit_config] : hw_specs.at("simulation_units").items()) {
            simulation_unit_configs_[simulation_unit_id] = simulation_unit_config;
        }
    }

    static SimulationUnit create(const std::string & simulation_unit_id) {
        const auto & unit_config = simulation_unit_configs_.at(simulation_unit_id);
        auto instances = std::unordered_map<std::string, std::unique_ptr<Module>>();
        for (const auto & component : unit_config.at("components")) {
            const auto & component_name = component.at("component_name").get_ref<const std::string &>();
            const auto & spec_name = component.at("spec_name").get_ref<const std::string &>();
            const auto spec_it = specs_.find(spec_name);
            if (spec_it == specs_.end()) [[unlikely]] { LOG_FATAL(R"(Spec "{}" not found for component "{}")", spec_name, component_name); }
            const auto & spec_configs = spec_it->second;
            instances.emplace(component_name, Module::create(spec_configs.at("class_name").get_ref<const std::string &>(), spec_configs, component_name));
        }
        for (const auto & component : unit_config.at("components")) {
            const auto & component_name = component.at("component_name").get_ref<const std::string &>();
            auto * instance = instances.at(component_name).get();
            for (const auto & [subcomponent_type, target_name_json] : component.at("subcomponents").items()) {
                const auto & target_name = target_name_json.get_ref<const std::string &>();
                instance->connect(subcomponent_type, instances.at(target_name).get());
            }
        }

        const auto & root_component_name = unit_config.at("root_component_name").get_ref<const std::string &>();
        auto * root = dynamic_cast<Root<Trace> *>(instances.at(root_component_name).get());
        if (!root) [[unlikely]] { LOG_FATAL(R"(SimulationUnit "{}" root component "{}" is not a Root class)", simulation_unit_id, root_component_name); }
        return SimulationUnit(simulation_unit_id, std::move(instances), root);
    }
};

} // namespace interface

#endif // INTERFACE_SIMULATION_UNIT_HPP
