#ifndef TRACE_COMMON_HPP
#define TRACE_COMMON_HPP

#include <cstddef>
#include <cstdint>

namespace trace {

/**
 * @brief Store page base address with low bits containing page size and global flag.
 *
 * | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | A | B | C | D | E | F | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | A | B | C | D | E | F | (bit)
 * |         shift         | G |    __reserved     |                                   page base                                   |
 * |                                                           page base                                                           |
 */
class PageInfo {
private:
    uint64_t storage_;

public:
    constexpr static std::size_t min_offset_len = 12;

    constexpr PageInfo(uint64_t base, uint64_t shift, bool is_global) : storage_(base | shift | (is_global ? 0x40 : 0)) {}
    constexpr PageInfo(const PageInfo &) = default;
    constexpr PageInfo(PageInfo &&) noexcept = default;
    constexpr PageInfo & operator=(const PageInfo &) = default;
    constexpr PageInfo & operator=(PageInfo &&) = default;

    constexpr uint64_t base() const noexcept { return storage_ & ~uint64_t(0xfff); }
    constexpr uint64_t shift() const noexcept { return storage_ & 0x3f; }
    constexpr bool is_global() const noexcept { return storage_ & 0x40; }
};

} // namespace trace

#endif // TRACE_COMMON_HPP
