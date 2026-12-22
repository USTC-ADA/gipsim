#ifndef MODULES_MMU_MMU_HPP
#define MODULES_MMU_MMU_HPP

#include "common/enum.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include "trace/mmu.hpp"
#include <cstdint>

namespace modules {

struct MemoryAccessFlags : common::EnumBase<uint8_t> {
    INIT_ENUM;

    ADD_ENUM_VALUE(NONE, 0);
    ADD_ENUM_VALUE(CACHEABLE, 1);
    ADD_ENUM_VALUE(STRICT_ORDER, 2);
};

class Mmu : public interface::Module {
public:
    /**
     * @brief Compact 16-byte translation request (fits in two registers).
     *
     * v_page_info_ layout (aligned with trace::PageInfo):
     *   [63:12] 4K-aligned virtual page base
     *   [6]     global mapping bit
     *   [5:0]   page shift (log2 of page size, e.g. 12 / 21 / 30)
     */
    class TranslateRequest {
    public:
        constexpr TranslateRequest(uint64_t v_addr, uint64_t p_addr, uint8_t page_shift, bool is_global) noexcept
            : v_page_info_((v_addr & ~uint64_t{ 0xfff }) | (page_shift & 0x3f) | (is_global ? uint64_t{ 0x40 } : uint64_t{ 0 })),
              p_addr_(p_addr) {}

        constexpr uint64_t p_addr() const noexcept { return p_addr_; }
        constexpr uint64_t p_page_base() const noexcept { return p_addr_ & (~uint64_t{ 0 } << page_shift()); }
        constexpr uint64_t v_page_base() const noexcept { return v_page_info_ & ~uint64_t{ 0xfff }; }
        constexpr uint8_t page_shift() const noexcept { return static_cast<uint8_t>(v_page_info_ & 0x3f); }
        constexpr bool is_global() const noexcept { return (v_page_info_ & 0x40) != 0; }

    private:
        uint64_t v_page_info_;
        uint64_t p_addr_;
    };
    static_assert(sizeof(TranslateRequest) == 16);

    struct TranslateResult {
        common::cycle_t completed_cycle;
        MemoryAccessFlags flags;
    };

    struct InvalidateRequest {
        uint64_t v_page_base = 0;
        bool clear_all = false;
        bool include_global = false;
    };

    virtual TranslateResult translate(common::cycle_t start, TranslateRequest request, const trace::PTWPath & ptw_path) = 0;
    // depth < 0 propagates through the entire MMU hierarchy
    virtual void invalidate(InvalidateRequest request, int depth) = 0;
};

} // namespace modules

#endif // MODULES_MMU_MMU_HPP
