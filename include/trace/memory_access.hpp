#ifndef TRACE_MEMORY_ACCESS_HPP
#define TRACE_MEMORY_ACCESS_HPP

#include "common/types.hpp"
#include "trace/common.hpp"
#include <cstddef>
#include <cstdint>

namespace trace {

/**
 * @brief Store memory access info, including virtual / physical address, access size and page info.
 *
 * | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | A | B | C | D | E | F | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | A | B | C | D | E | F | (bit)
 * |                                                       physical address                                                        |
 * |                                                       physical address                                                        |
 * |      page shift       | G |   access width    |                               virtual page base                               |
 * |                                                       virtual page base                                                       |
 */
class AccessInfo {
private:
    uint64_t p_addr_;
    uint64_t v_page_info_;

    constexpr static uint64_t mask_(uint64_t width) {
        using namespace common::literals;
        return (1_u64 << width) - 1_u64;
    }

public:
    constexpr static std::size_t min_offset_len = 12;

    constexpr AccessInfo(uint64_t p_addr, uint64_t v_page_base, uint64_t page_shift, bool page_is_global, uint8_t access_width)
        : p_addr_(p_addr),
          v_page_info_(v_page_base | page_shift | (page_is_global ? 0x40 : 0) | (access_width << 7)) {}
    constexpr AccessInfo(const AccessInfo &) = default;
    constexpr AccessInfo(AccessInfo &&) noexcept = default;
    constexpr AccessInfo & operator=(const AccessInfo &) = default;
    constexpr AccessInfo & operator=(AccessInfo &&) = default;

    constexpr uint64_t p_addr() const noexcept { return p_addr_; }
    constexpr uint64_t p_page_base() const noexcept { return p_addr_ & ~mask_(shift()); }
    constexpr uint64_t v_page_base() const noexcept { return v_page_info_ & ~mask_(12 /* only metadata */); }
    constexpr uint64_t page_offset() const noexcept { return p_addr_ & mask_(shift()); }
    constexpr uint8_t shift() const noexcept { return v_page_info_ & mask_(6); }
    constexpr bool is_global() const noexcept { return (v_page_info_ >> 6) & mask_(1); }
    constexpr uint8_t access_size() const noexcept { return uint8_t(1) << ((v_page_info_ >> 7) & mask_(5)); }
};
static_assert(sizeof(AccessInfo) == 16);

/**
 * Store page table walk path index separately from AccessInfo to avoid padding.
 *
 */
struct PTW {
    uint32_t ptw_path_idx;
};
static_assert(sizeof(PTW) == 4);

/**
 * An access may span across two pages. This stream save the information of the second page.
 *
 * |   0   |   1   |   2   |   3   |   4   |   5   |   6   |   7   | (byte)
 * |                       memory access idx                       |
 * |                      physical page info                       |
 * |      page walk path idx       |          __reserved           |
 */
struct CrossExtraPTW {
    uint64_t mem_acc_idx;
    PageInfo p_page_info;
    uint32_t ptw_path_idx;
    uint32_t __reserved = 0;
};
static_assert(sizeof(CrossExtraPTW) == 24);

} // namespace trace

#endif // TRACE_MEMORY_ACCESS_HPP
