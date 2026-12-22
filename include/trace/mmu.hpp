#ifndef TRACE_MMU_HPP
#define TRACE_MMU_HPP

#include "common/types.hpp"
#include <array>
#include <cstdint>

namespace trace {

/**
 * @brief Each entry stores a page table walk path, including addresses passed by (at most 5 addresses) and the depth.
 */
struct PTWPath {
    std::array<uint64_t, 5> path;
    uint64_t depth;
};
static_assert(sizeof(PTWPath) == 48);

/**
 * @brief Record MMU invalidation events.
 *
 * | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | A | B | C | D | E | F | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | A | B | C | D | E | F | (bit)
 * |                                                       instruction idx                                                         |
 * |                                                       instruction idx                                                         |
 * | A | G |              __reserved               |                                                                               |
 * |                                                       virtual page base                                                       |
 */
class MMUEvent {
private:
    uint64_t instr_idx_;
    uint64_t storage_;

    constexpr static uint64_t mask_(uint64_t width) {
        using namespace common::literals;
        return (1_u64 << width) - 1_u64;
    }

public:
    MMUEvent(uint64_t instr_idx, uint64_t v_page_base, bool clear_all, bool include_global)
        : instr_idx_(instr_idx),
          storage_(v_page_base | (clear_all ? 0x1 : 0) | (include_global ? 0x2 : 0)) {}

    uint64_t instr_idx() const noexcept { return instr_idx_; }
    uint64_t v_page_base() const noexcept { return storage_ & ~mask_(12); }
    bool clear_all() const noexcept { return storage_ & 0x1; }
    bool include_global() const noexcept { return storage_ & 0x2; }
};
static_assert(sizeof(MMUEvent) == 16);

} // namespace trace

#endif // TRACE_MMU_HPP
