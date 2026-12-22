#ifndef COMMON_ARGUMENT_PARSER_HPP
#define COMMON_ARGUMENT_PARSER_HPP

#include "common/log.hpp"
#include <algorithm>
#include <charconv>
#include <concepts>
#include <functional>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <vector>

namespace common {

namespace _details {

enum MatchResult { NONE, NAME, KV, INVALID_KV };

using matcher_t = std::function<MatchResult(std::string_view, nlohmann::json &)>;
using value_parser_t = std::function<bool(std::string_view, nlohmann::json &)>;

}; // namespace _details

template <typename T>
requires std::is_same_v<T, std::remove_cvref_t<T>> && (std::is_arithmetic_v<T> || std::is_same_v<T, std::string>)
class ParamDesc {
    friend class ArgParser;

private:
    std::string name_;
    T default_value_;

    _details::value_parser_t value_parser_ = [name = name_](std::string_view arg, nlohmann::json & parsed_args) {
        if constexpr (std::is_same_v<T, bool>) {
            if (arg == "true") {
                parsed_args[name] = T(true);
                return true;
            }
            else if (arg == "false") {
                parsed_args[name] = T(false);
                return true;
            }
            else { return false; }
        }
        else if constexpr (std::is_arithmetic_v<T>) {
            auto parsed_arg = T();
            auto parsed_result = std::from_chars(arg.begin(), arg.end(), parsed_arg);
            if (parsed_result.ec == std::errc{} && parsed_result.ptr == arg.end()) {
                parsed_args[name] = parsed_arg;
                return true;
            }
            else { return false; }
        }
        else if constexpr (std::is_same_v<T, std::string>) {
            parsed_args[name] = arg;
            return true;
        }
        else { std::unreachable(); }
    };


    _details::matcher_t matcher_ = [name = name_, value_parser = value_parser_](std::string_view arg, nlohmann::json & parsed_args) {
        if (arg == name) { return _details::NAME; }

        if (arg.starts_with(name) && arg[name.size()] == '=') {
            if (value_parser(arg.substr(name.size() + 1), parsed_args)) { return _details::KV; }
            else { return _details::INVALID_KV; }
        }

        return _details::NONE;
    };

public:
    template <typename U> ParamDesc(std::string name, U && default_value) : name_(std::move(name)), default_value_(std::forward<U>(default_value)) {}
};

template <typename T>
requires std::is_arithmetic_v<std::remove_cvref_t<T>>
ParamDesc(std::string, T &&) -> ParamDesc<std::remove_cvref_t<T>>;

template <std::convertible_to<std::string> T> ParamDesc(std::string, T &&) -> ParamDesc<std::string>;

class ArgParser {
private:
    nlohmann::json init_;
    std::vector<std::pair<_details::matcher_t, _details::value_parser_t>> parsers_;

    inline static const auto & logger_ = Logger::get("arg_parser");

public:
    template <typename... Ts> ArgParser(ParamDesc<Ts>... param_desc) { (add_param(param_desc), ...); }

    template <typename T> void add_param(ParamDesc<T> param_desc) {
        if (init_.contains(param_desc.name_)) { logger_.fatal("duplicated parameter name: {}", param_desc.name_); }
        init_[param_desc.name_] = param_desc.default_value_;
        parsers_.emplace_back(param_desc.matcher_, param_desc.value_parser_);
    }

    nlohmann::json parse(int argc, char ** argv) {
        auto parsed_args = init_;

        auto begin = argv, end = argv + argc;
        for (auto it = begin; it < end; it++) {
            if (!std::ranges::any_of(parsers_, [&it, end, &parsed_args](const std::pair<_details::matcher_t, _details::value_parser_t> & parser) {
                    auto & [matcher, value_parser] = parser;

                    switch (matcher(*it, parsed_args)) {
                    case _details::NONE: {
                        return false;
                    }
                    case _details::NAME: {
                        auto next_it = it + 1;
                        if (next_it != end) {
                            if (value_parser(*(it + 1), parsed_args)) {
                                ++it;
                                return true;
                            }
                            else { logger_.fatal("cannot set value for {}: {}", *it, *(it + 1)); }
                        }
                        else { logger_.fatal("no provided value for {}", *it); }
                    }
                    case _details::KV: {
                        return true;
                    }
                    case _details::INVALID_KV: {
                        logger_.fatal("invalid argument: {}", *it);
                    }
                    default: {
                        std::unreachable();
                    }
                    }
                })) {
                logger_.fatal("invalid argument: {}", *it);
            }
        }

        logger_.debug("parsed args: {}", parsed_args.dump());

        return parsed_args;
    }
};

} // namespace common

#endif // COMMON_ARGUMENT_PARSER_HPP
