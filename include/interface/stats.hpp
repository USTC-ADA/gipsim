#ifndef INTERFACE_STATS_HPP
#define INTERFACE_STATS_HPP

#if DETAILED_STATS

#include <concepts>
#include <functional>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>

namespace interface {

class Stats;

namespace _details {

template <std::derived_from<Stats> StatsImpl>
requires std::constructible_from<StatsImpl, const nlohmann::json &>
class StatsRegistrator;

} // namespace _details

class Stats {
public:
    virtual ~Stats() = default;
    virtual Stats & operator+=(const Stats &) = 0;

    virtual nlohmann::json dump_json() const = 0;

    virtual void reset() = 0;

private:
    template <std::derived_from<Stats> StatsImpl>
    requires std::constructible_from<StatsImpl, const nlohmann::json &>
    friend class _details::StatsRegistrator;

    using create_fn_t = std::function<std::unique_ptr<Stats>(const nlohmann::json &)>;

    static std::map<std::string, create_fn_t> & get_create_fn_map_() {
        static auto create_fn_map = std::map<std::string, create_fn_t>();
        return create_fn_map;
    }

    static void register_stats_(const std::string & class_name, create_fn_t create_function) { get_create_fn_map_()[class_name] = std::move(create_function); }

public:
    static std::unique_ptr<Stats> create(const std::string & class_name, const nlohmann::json & spec) { return get_create_fn_map_().at(class_name)(spec); }
};

namespace _details {

template <std::derived_from<Stats> StatsImpl>
requires std::constructible_from<StatsImpl, const nlohmann::json &>
class StatsRegistrator {
public:
    StatsRegistrator(const std::string & class_name) {
        Stats::register_stats_(class_name, [](const nlohmann::json & spec) { return std::make_unique<StatsImpl>(spec); });
    }
};

template <std::derived_from<Stats> StatsImpl> StatsRegistrator<StatsImpl> stats_registrator;

} // namespace _details

} // namespace interface

#endif // DETAILED_STATS

#endif // INTERFACE_STATS_HPP
