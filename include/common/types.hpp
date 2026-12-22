#ifndef COMMON_TYPES_HPP
#define COMMON_TYPES_HPP

#include <cstdint>

namespace common {

using cycle_t = uint64_t;

namespace literals {

constexpr cycle_t operator""_c(unsigned long long value) { return static_cast<cycle_t>(value); }

constexpr int8_t operator""_i8(unsigned long long value) { return value; }
constexpr int16_t operator""_i16(unsigned long long value) { return value; }
constexpr int32_t operator""_i32(unsigned long long value) { return value; }
constexpr int64_t operator""_i64(unsigned long long value) { return value; }

constexpr uint8_t operator""_u8(unsigned long long value) { return value; }
constexpr uint16_t operator""_u16(unsigned long long value) { return value; }
constexpr uint32_t operator""_u32(unsigned long long value) { return value; }
constexpr uint64_t operator""_u64(unsigned long long value) { return value; }

} // namespace literals

} // namespace common

#endif // COMMON_TYPES_HPP
