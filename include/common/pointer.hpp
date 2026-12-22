#ifndef COMMON_POINTER_HPP
#define COMMON_POINTER_HPP

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

namespace common {

template <typename Dest, typename Src>
requires (!std::is_reference_v<Dest> && !std::is_reference_v<Src>)
constexpr auto offset_as(Src * src_ptr, ptrdiff_t offset = 0) {
    using Middle = std::conditional_t<std::is_const_v<Src>, const std::byte, std::byte> *;
    using Result = std::conditional_t<std::is_const_v<Src>, std::add_const_t<Dest>, Dest> *;
    return reinterpret_cast<Result>(reinterpret_cast<Middle>(src_ptr) + offset);
}

template <typename T1, typename T2>
requires (!std::is_reference_v<T1> && !std::is_reference_v<T2>)
constexpr ptrdiff_t byte_diff(T1 * ptr1, T2 * ptr2) {
    return reinterpret_cast<const std::byte *>(ptr1) - reinterpret_cast<const std::byte *>(ptr2);
}

template <size_t Alignment, typename T>
requires ((Alignment & (Alignment - 1)) == 0 && Alignment != 0) && (std::is_pointer_v<T> || std::is_integral_v<T>)
constexpr T alignup_to(T v) {
    if constexpr (std::is_pointer_v<T>) {
        auto ret = reinterpret_cast<uintptr_t>(v);
        ret = (ret + Alignment - 1) & ~(Alignment - 1);
        return reinterpret_cast<T>(ret);
    }
    else if constexpr (std::is_integral_v<T>) { return (v + Alignment - 1) & ~(Alignment - 1); }
    else { std::unreachable(); }
}

} // namespace common

#endif // COMMON_POINTER_HPP
