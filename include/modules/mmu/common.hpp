#ifndef MODULES_MMU_COMMON_HPP
#define MODULES_MMU_COMMON_HPP

#include "common/log.hpp"
#include "common/types.hpp"
#include "modules/mmu/mmu.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace modules::_details {

/**
 * @brief Reusable set-associative LRU translation cache with fill-on-return semantics.
 *
 * @note Supports mixed page sizes and intermediate page-walk cache (PWC) entries in one table.
 *       Tag layout (aligned with trace::PageInfo):
 *         [63:shift] virtual page base (low shift bits zeroed)
 *         [6]        1 if intermediate PWC entry, 0 if leaf
 *         [5:0]      page / level shift
 *       Scheduled fills stay in a sorted pending queue until their ready_cycle is reached,
 *       preventing in-flight walks from evicting live entries early or serving future fills out of order.
 */
class TranslationCache {
public:
    static constexpr uint8_t min_page_shift = 12;
    static constexpr uint8_t level_shift_bits = 9;
    static constexpr uint64_t tag_shift_mask = 0x3f;
    static constexpr uint64_t partial_tag_bit = uint64_t{ 1 } << 6;

    static constexpr uint64_t make_leaf_tag(uint64_t v_page_base, uint8_t shift) noexcept { return (v_page_base & (~uint64_t{ 0 } << shift)) | shift; }

    static constexpr uint64_t make_partial_tag(uint64_t v_page_base, uint8_t level) noexcept {
        const uint8_t shift = static_cast<uint8_t>(min_page_shift + level_shift_bits * (level - 1));
        return (v_page_base & (~uint64_t{ 0 } << shift)) | partial_tag_bit | shift;
    }

    static constexpr bool tag_covers_va(uint64_t tag, uint64_t v_page_base) noexcept {
        const uint8_t shift = static_cast<uint8_t>(tag & tag_shift_mask);
        const uint64_t mask = ~uint64_t{ 0 } << shift;
        return (tag & mask) == (v_page_base & mask);
    }

    TranslationCache(size_t num_entries, size_t associativity)
        : entries_(num_entries),
          ways_(associativity),
          set_mask_(num_entries ? (num_entries / std::max<size_t>(1, associativity)) - 1 : 0) {
        if (num_entries != 0) {
            if (associativity == 0 || num_entries % associativity != 0 || !std::has_single_bit(num_entries / associativity)) {
                LOG_FATAL("Invalid translation-cache geometry: entries={}, associativity={}", num_entries, associativity);
            }
        }
        hints_.fill(invalid_hint_);
    }

    bool enabled() const noexcept { return !entries_.empty(); }

    std::optional<MemoryAccessFlags> lookup(uint64_t tag, uint64_t p_page_base, common::cycle_t cycle) noexcept {
        if (!enabled()) { return std::nullopt; }
        install_ready_(cycle);

        const auto hint_slot = hint_index_(tag);
        auto idx = hints_[hint_slot];
        if (!(idx < entries_.size() && entries_[idx].valid && entries_[idx].tag == tag)) { idx = find_in_set_(tag); }
        if (idx == entries_.size()) { return std::nullopt; }

        auto & entry = entries_[idx];
        if (entry.p_page_base != p_page_base || entry.ready_cycle > cycle) { return std::nullopt; }

        hints_[hint_slot] = idx;
        entry.last_used = ++lru_clock_;
        return entry.flags;
    }

    void schedule_fill(uint64_t tag, uint64_t p_page_base, common::cycle_t ready_cycle, bool global, MemoryAccessFlags flags = MemoryAccessFlags::NONE) {
        if (!enabled()) { return; }
        const Entry entry{
            .tag = tag,
            .p_page_base = p_page_base,
            .ready_cycle = ready_cycle,
            .last_used = 0,
            .flags = flags,
            .valid = true,
            .global = global,
        };
        if (pending_.empty() || pending_.back().ready_cycle <= ready_cycle) { pending_.push_back(entry); }
        else {
            auto pos = std::ranges::upper_bound(pending_, ready_cycle, {}, &Entry::ready_cycle);
            pending_.insert(pos, entry);
        }
    }

    void invalidate_all(bool include_global) {
        for (auto & entry : entries_) {
            if (include_global || !entry.global) { entry.valid = false; }
        }
        std::erase_if(pending_, [=](const Entry & e) { return include_global || !e.global; });
    }

    void invalidate_page(uint64_t v_page_base, bool include_global) {
        auto matches = [=](const Entry & entry) {
            if (!entry.valid || (!include_global && entry.global)) { return false; }
            return tag_covers_va(entry.tag, v_page_base);
        };
        for (auto & entry : entries_) {
            if (matches(entry)) { entry.valid = false; }
        }
        std::erase_if(pending_, matches);
    }

private:
    struct Entry {
        uint64_t tag = 0;
        uint64_t p_page_base = 0;
        common::cycle_t ready_cycle = 0;
        uint64_t last_used = 0;
        MemoryAccessFlags flags = MemoryAccessFlags::NONE;
        bool valid = false;
        bool global = false;
    };

    static constexpr size_t invalid_hint_ = ~size_t{ 0 };

    static uint64_t tag_vpn_(uint64_t tag) noexcept { return tag >> (tag & tag_shift_mask); }
    size_t set_offset_(uint64_t tag) const noexcept { return (tag_vpn_(tag) & set_mask_) * ways_; }
    static size_t hint_index_(uint64_t tag) noexcept {
        const auto vpn = tag_vpn_(tag);
        return (vpn ^ (vpn >> 8)) & 255;
    }

    size_t find_in_set_(uint64_t tag) const noexcept {
        const auto set_begin = set_offset_(tag);
        for (size_t i = set_begin; i < set_begin + ways_; ++i) {
            if (entries_[i].valid && entries_[i].tag == tag) { return i; }
        }
        return entries_.size();
    }

    void install_ready_(common::cycle_t cycle) noexcept {
        while (!pending_.empty() && pending_.front().ready_cycle <= cycle) {
            const auto incoming = pending_.front();
            pending_.pop_front();

            const auto set_begin = set_offset_(incoming.tag);
            size_t victim = set_begin;
            size_t empty_slot = entries_.size();
            bool existing = false;

            for (size_t i = set_begin; i < set_begin + ways_; ++i) {
                if (entries_[i].valid && entries_[i].tag == incoming.tag) {
                    victim = i;
                    existing = true;
                    break;
                }
                if (!entries_[i].valid && empty_slot == entries_.size()) { empty_slot = i; }
                if (entries_[i].last_used < entries_[victim].last_used) { victim = i; }
            }
            if (!existing && empty_slot != entries_.size()) { victim = empty_slot; }

            // Preserve the earliest ready_cycle on duplicate fills of the same mapping.
            const bool same_mapping = existing && entries_[victim].p_page_base == incoming.p_page_base;
            const auto ready_cycle = same_mapping ? std::min(entries_[victim].ready_cycle, incoming.ready_cycle) : incoming.ready_cycle;

            entries_[victim] = incoming;
            entries_[victim].ready_cycle = ready_cycle;
            entries_[victim].last_used = ++lru_clock_;
            hints_[hint_index_(incoming.tag)] = victim;
        }
    }

    std::vector<Entry> entries_;
    const size_t ways_;
    const size_t set_mask_;
    uint64_t lru_clock_ = 0;
    std::deque<Entry> pending_;
    std::array<size_t, 256> hints_;
};

} // namespace modules::_details

#endif // MODULES_MMU_COMMON_HPP
