#ifndef INTERFACE_MODULE_HPP
#define INTERFACE_MODULE_HPP

#include "interface/simulation_result.hpp"
#include "interface/trace.hpp"
#include <concepts>
#include <functional>
#include <map>
#include <memory>
#include <nlohmann/json_fwd.hpp>
#include <string>
#include <utility>

#if DETAILED_STATS

#include "interface/stats.hpp"

#endif // DETAILED_STATS

namespace interface {

class Module;

namespace _details {

template <std::derived_from<Module> ModuleImpl>
requires std::constructible_from<ModuleImpl, const nlohmann::json &, std::string>
class ModuleRegistrator;

}

class Module {
public:
    virtual ~Module() = default;

    virtual void connect(const std::string & subcomponent_type, Module * subcomponent) = 0;
    virtual void disconnect() = 0;

    virtual const std::string & class_name() const = 0;
    virtual const std::string & spec_name() const = 0;
    virtual const std::string & component_name() const = 0;

#if DETAILED_STATS

    virtual const Stats & stats() const = 0;
    virtual void reset_stats() = 0;

#endif // DETAILED_STATS

private:
    template <std::derived_from<Module> ModuleImpl>
    requires std::constructible_from<ModuleImpl, const nlohmann::json &, std::string>
    friend class _details::ModuleRegistrator;

    using create_fn_t = std::function<std::unique_ptr<Module>(const nlohmann::json &, std::string)>;

    static std::map<std::string, create_fn_t> & get_create_fn_map_() {
        static auto create_fn_map = std::map<std::string, create_fn_t>();
        return create_fn_map;
    }

    static void register_class_(const std::string & class_name, create_fn_t create_function) { get_create_fn_map_()[class_name] = std::move(create_function); }

public:
    static std::unique_ptr<Module> create(const std::string & class_name, const nlohmann::json & spec_configs, std::string component_name) {
        return get_create_fn_map_().at(class_name)(spec_configs, std::move(component_name));
    }
};

namespace _details {

template <std::derived_from<Module> ModuleImpl>
requires std::constructible_from<ModuleImpl, const nlohmann::json &, std::string>
class ModuleRegistrator {
public:
    ModuleRegistrator(const std::string & class_name) {
        Module::register_class_(class_name, [](const nlohmann::json & spec_configs, std::string component_name) -> std::unique_ptr<Module> {
            return std::make_unique<ModuleImpl>(spec_configs, std::move(component_name));
        });
    }
};

template <typename ModuleImpl> ModuleRegistrator<ModuleImpl> module_registrator;

} // namespace _details

template <trace_like Trace> class Root : public Module {
public:
    virtual SimulationResult simulate(Trace &) = 0;
};

} // namespace interface

#if DETAILED_STATS

#define USE_MODULE(class_name, module_class, stats_class)                                                                                                      \
    namespace interface::_details {                                                                                                                            \
    template <> ModuleRegistrator<module_class> module_registrator<module_class> = ModuleRegistrator<module_class>(class_name);                                \
    }                                                                                                                                                          \
    namespace interface::_details {                                                                                                                            \
    template <> StatsRegistrator<stats_class> stats_registrator<stats_class> = StatsRegistrator<stats_class>(class_name);                                      \
    }

#else

#define USE_MODULE(class_name, module_class, ...)                                                                                                              \
    namespace interface::_details {                                                                                                                            \
    template <> ModuleRegistrator<module_class> module_registrator<module_class> = ModuleRegistrator<module_class>(class_name);                                \
    }

#endif

#endif // INTERFACE_MODULE_HPP
