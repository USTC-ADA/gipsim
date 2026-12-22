#ifndef COMMON_ENUM_HPP
#define COMMON_ENUM_HPP

#include <concepts>
#include <type_traits>
#include <utility>

namespace common {

template <typename Underlying> struct EnumBase {
    using underlying_t = Underlying;

    underlying_t value;

    template <typename T>
    requires std::constructible_from<Underlying, T &&> && (!std::same_as<std::remove_cvref_t<T>, EnumBase>)
    constexpr EnumBase(T && v) : value(std::forward<T>(v)) {}
    constexpr EnumBase(const EnumBase &) noexcept = default;
    constexpr EnumBase(EnumBase &&) noexcept = default;
    constexpr EnumBase & operator=(const EnumBase &) noexcept = default;
    constexpr EnumBase & operator=(EnumBase &&) noexcept = default;

    constexpr operator underlying_t() const noexcept { return value; }
};

} // namespace common

#define INIT_ENUM using ::common::EnumBase<underlying_t>::EnumBase
#define ADD_ENUM_VALUE(NAME, VALUE) constexpr static underlying_t NAME = VALUE

#endif // COMMON_ENUM_HPP
