#ifndef MODULES_MMU_PAGE_WALKER_HPP
#define MODULES_MMU_PAGE_WALKER_HPP

#include "common/enum.hpp"
#include "common/log.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include "modules/memory/memory.hpp"
#include "modules/mmu/common.hpp"
#include "modules/mmu/mmu.hpp"
#include "trace/mmu.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

#if DETAILED_STATS

#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"
#include <array>

#endif // DETAILED_STATS

namespace modules {

namespace _details {

struct PageWalkerOutcome : common::EnumBase<uint8_t> {
    INIT_ENUM;

    ADD_ENUM_VALUE(PAGE_WALK, 0);
    ADD_ENUM_VALUE(COALESCED, 1);
    ADD_ENUM_VALUE(FIXED_MISS, 2);
    ADD_ENUM_VALUE(_COUNT, 3);
};

} // namespace _details

#if DETAILED_STATS

class PageWalkerStats final : public interface::Stats {
    friend class PageWalker;

private:
    std::array<common::MomentAccumulator<1>, _details::PageWalkerOutcome::_COUNT> outcomes_;
    common::MomentAccumulator<0> pte_reads_;
    common::MomentAccumulator<0> pwc_hits_;
    common::MomentAccumulator<0> invalidations_;

public:
    explicit PageWalkerStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final {
        using Outcome = _details::PageWalkerOutcome;

        uint64_t request_count = 0;
        for (const auto & acc : outcomes_) { request_count += acc.count(); }

        auto make_outcome = [this, request_count](Outcome::underlying_t outcome) {
            const auto & acc = outcomes_[outcome];
            const auto count = acc.count();
            return nlohmann::json{
                {           "count",                                                                                 count },
                {            "rate", request_count ? static_cast<double>(count) / static_cast<double>(request_count) : 0.0 },
                { "average_latency",                                                              count ? acc.mean() : 0.0 },
            };
        };

        // clang-format off
        return nlohmann::json{
            {      "request_count", request_count          },
            {          "pte_reads", pte_reads_.count()     },
            {           "pwc_hits", pwc_hits_.count()      },
            { "invalidation_count", invalidations_.count() },
            {            "outcome", {
                {  "page_walk", make_outcome(Outcome::PAGE_WALK)  },
                {  "coalesced", make_outcome(Outcome::COALESCED)  },
                { "fixed_miss", make_outcome(Outcome::FIXED_MISS) },
            } },
        };
        // clang-format on
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const PageWalkerStats &>(rhs);
        for (size_t i = 0; i < outcomes_.size(); ++i) { outcomes_[i] += other.outcomes_[i]; }
        pte_reads_ += other.pte_reads_;
        pwc_hits_ += other.pwc_hits_;
        invalidations_ += other.invalidations_;
        return *this;
    }

    void reset() override final {
        std::ranges::for_each(outcomes_, &common::MomentAccumulator<1>::reset);
        pte_reads_.reset();
        pwc_hits_.reset();
        invalidations_.reset();
    }
};

#endif // DETAILED_STATS

/**
 * @brief Terminal Mmu module modeling hardware page-table walkers, optional page-walk cache (PWC),
 *        walk coalescing for queued same-page misses, and physical memory attribute windows.
 *
 * @note Sits at the bottom of an LruTlb chain (e.g. L1 ITLB/DTLB -> L2 STLB -> PageWalker -> L1D).
 *       When walk_levels == 0, operates in fixed-latency miss mode without requiring walk_memory.
 */
class PageWalker final : public Mmu {
public:
    PageWalker(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          walk_levels_(spec_configs.at("walk_levels").get<uint8_t>()),
          miss_latency_(spec_configs.at("miss_latency").get<common::cycle_t>()),
          walk_step_latency_(spec_configs.at("walk_step_latency").get<common::cycle_t>()),
          coalesce_walks_(spec_configs.at("coalesce_walks").get<bool>()),
          coalesce_width_(spec_configs.at("coalesce_width").get<size_t>()),
          pwc_(spec_configs.at("pwc_entries").get<size_t>(), spec_configs.at("pwc_associativity").get<size_t>()),
          pwc_latency_(spec_configs.at("pwc_latency").get<common::cycle_t>()),
          partial_level_mask_(read_partial_level_mask_(spec_configs, walk_levels_)),
          walkers_(walk_levels_ ? spec_configs.at("walker_slots").get<size_t>() : 0),
          regions_(read_regions_(spec_configs))
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
        if (walk_levels_ > max_walk_levels_) { LOG_FATAL(R"(PageWalker "{}" walk_levels ({}) exceeds {})", component_name_, walk_levels_, max_walk_levels_); }
        if (walk_levels_ && walkers_.empty()) { LOG_FATAL(R"(PageWalker "{}" requires at least 1 walker slot)", component_name_); }
        if (coalesce_walks_ && coalesce_width_ == 0) { LOG_FATAL(R"(PageWalker "{}" coalesce_width must be positive)", component_name_); }
    }

    TranslateResult translate(common::cycle_t start, TranslateRequest request, const trace::PTWPath & ptw_path) override final {
        const auto flags = lookup_flags_(request.p_addr());
        if (request.page_shift() == 0) { return { .completed_cycle = start, .flags = flags }; }
        if (walk_levels_ == 0) {
            const auto completed = start + miss_latency_;
            record_outcome_(start, completed, _details::PageWalkerOutcome::FIXED_MISS);
            return { .completed_cycle = completed, .flags = flags };
        }

        if (!walk_memory_) [[unlikely]] { LOG_FATAL(R"(PageWalker "{}" walk_memory is not connected)", component_name_); }

        const auto shift = request.page_shift();
        const auto v_page_base = request.v_page_base();
        const auto p_page_base = request.p_page_base();
        const auto is_global = request.is_global();
        const auto leaf_tag = _details::TranslationCache::make_leaf_tag(v_page_base, shift);

        // Select the earliest available hardware page walker slot.
        auto & walker = *std::ranges::min_element(walkers_, {}, &WalkerSlot::ready_cycle);
        auto ready = std::max(start, walker.ready_cycle);

        // Coalesce queued misses only with an overlapping in-flight walk that completed at or after `start`.
        if (coalesce_walks_ && has_completed_walk_(leaf_tag, p_page_base, start, ready)) {
            if (start > walker.ready_cycle || walker.coalesce_count == 0 || walker.coalesce_count == coalesce_width_) {
                ++ready;
                walker.coalesce_count = 0;
            }
            ++walker.coalesce_count;
            walker.ready_cycle = ready;
            record_outcome_(start, ready, _details::PageWalkerOutcome::COALESCED);
            return { .completed_cycle = ready, .flags = flags };
        }
        walker.coalesce_count = 0;

        // Validate page geometry and trace PTW path depth.
        if (shift < _details::TranslationCache::min_page_shift
            || (shift - _details::TranslationCache::min_page_shift) % _details::TranslationCache::level_shift_bits != 0) [[unlikely]] {
            LOG_FATAL(R"(PageWalker "{}" unsupported page shift {})", component_name_, shift);
        }
        const uint8_t leaf_level =
            static_cast<uint8_t>((shift - _details::TranslationCache::min_page_shift) / _details::TranslationCache::level_shift_bits + 1);
        const uint8_t root_level = static_cast<uint8_t>(ptw_path.depth + leaf_level - 1);
        if (ptw_path.depth == 0 || ptw_path.depth > ptw_path.path.size() || root_level > walk_levels_) [[unlikely]] {
            LOG_FATAL(R"(PageWalker "{}" invalid PTW path: depth={}, leaf_level={}, walk_levels={})",
                      component_name_,
                      ptw_path.depth,
                      leaf_level,
                      walk_levels_);
        }

        // Non-leaf PWC entry at `level` caches the physical page base of the next-level page table.
        constexpr uint64_t page_base_mask = ~uint64_t{ 0 } << _details::TranslationCache::min_page_shift;
        auto next_table_base = [&](uint8_t level) noexcept { return ptw_path.path[root_level - level + 1] & page_base_mask; };

        // Probe PWC from lowest intermediate level upward to skip as many upper levels as possible.
        uint8_t start_level = root_level;
        if (pwc_.enabled() && partial_level_mask_ != 0) {
            for (uint8_t level = static_cast<uint8_t>(leaf_level + 1); level <= root_level; ++level) {
                if ((partial_level_mask_ & (1u << level))
                    && pwc_.lookup(_details::TranslationCache::make_partial_tag(v_page_base, level), next_table_base(level), ready)) {
                    start_level = static_cast<uint8_t>(level - 1);
                    ready += pwc_latency_;
#if DETAILED_STATS
                    stats_.pwc_hits_.add_sample();
#endif
                    break;
                }
            }
        }

        // Issue sequential PTE loads from start_level down to leaf_level.
        for (uint8_t level = start_level; level >= leaf_level; --level) {
            const auto pte_addr = ptw_path.path[root_level - level];
            ready = walk_memory_->load(ready + walk_step_latency_, pte_addr, 0, RequestSource::PAGE_TABLE_WALK);
#if DETAILED_STATS
            stats_.pte_reads_.add_sample();
#endif
            // Non-leaf page directory entries do not carry the leaf Global bit.
            if (pwc_.enabled() && level > leaf_level && (partial_level_mask_ & (1u << level))) {
                pwc_.schedule_fill(_details::TranslationCache::make_partial_tag(v_page_base, level), next_table_base(level), ready, false);
            }
        }

        walker.ready_cycle = ready;
        if (coalesce_walks_) { record_completed_walk_(leaf_tag, p_page_base, ready, is_global); }
        record_outcome_(start, ready, _details::PageWalkerOutcome::PAGE_WALK);
        return { .completed_cycle = ready, .flags = flags };
    }

    void invalidate(InvalidateRequest request, int depth) override final {
        if (depth == 0) { return; }

        const bool include_global = request.include_global;
        if (request.clear_all) {
            if (pwc_.enabled()) { pwc_.invalidate_all(include_global); }
            std::erase_if(completed_walks_, [=](const CompletedWalk & w) { return include_global || !w.global; });
        }
        else {
            const auto v_page_base = request.v_page_base;
            if (pwc_.enabled()) { pwc_.invalidate_page(v_page_base, include_global); }
            std::erase_if(completed_walks_, [=](const CompletedWalk & w) {
                return (include_global || !w.global) && _details::TranslationCache::tag_covers_va(w.tag, v_page_base);
            });
        }
#if DETAILED_STATS
        stats_.invalidations_.add_sample();
#endif
    }

    void connect(const std::string & subcomponent_type, Module * subcomponent) override final {
        if (subcomponent_type == "walk_memory") {
            walk_memory_ = dynamic_cast<Memory *>(subcomponent);
            if (!walk_memory_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Memory instance)", subcomponent_type, component_name_); }
            return;
        }
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }

    void disconnect() override final { walk_memory_ = nullptr; }

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    static constexpr uint8_t max_walk_levels_ = 5;
    static constexpr size_t max_completed_walks_ = 64;

    struct WalkerSlot {
        common::cycle_t ready_cycle = 0;
        size_t coalesce_count = 0;
    };

    struct CompletedWalk {
        uint64_t tag = 0;
        uint64_t p_page_base = 0;
        common::cycle_t ready_cycle = 0;
        bool global = false;
    };

    struct MemoryRegion {
        uint64_t begin = 0;
        uint64_t end = 0;
        MemoryAccessFlags flags = MemoryAccessFlags::NONE;
    };

    void record_outcome_(common::cycle_t start, common::cycle_t completed, _details::PageWalkerOutcome outcome) noexcept {
#if DETAILED_STATS
        stats_.outcomes_[outcome].add_sample(completed - start);
#else
        (void)start;
        (void)completed;
        (void)outcome;
#endif
    }

    bool has_completed_walk_(uint64_t tag, uint64_t p_page_base, common::cycle_t start, common::cycle_t ready) const noexcept {
        for (const auto & entry : completed_walks_) {
            if (entry.ready_cycle > ready) { break; }
            if (entry.ready_cycle >= start && entry.tag == tag && entry.p_page_base == p_page_base) { return true; }
        }
        return false;
    }

    void record_completed_walk_(uint64_t tag, uint64_t p_page_base, common::cycle_t ready_cycle, bool global) {
        const CompletedWalk entry{ .tag = tag, .p_page_base = p_page_base, .ready_cycle = ready_cycle, .global = global };
        if (completed_walks_.empty() || completed_walks_.back().ready_cycle <= ready_cycle) { completed_walks_.push_back(entry); }
        else {
            auto pos = std::ranges::upper_bound(completed_walks_, ready_cycle, {}, &CompletedWalk::ready_cycle);
            completed_walks_.insert(pos, entry);
        }
        if (completed_walks_.size() > max_completed_walks_) { completed_walks_.pop_front(); }
    }

    static uint8_t read_partial_level_mask_(const nlohmann::json & configs, uint8_t walk_levels) {
        uint8_t mask = 0;
        for (const auto & item : configs.at("partial_levels")) {
            const auto level = item.get<uint8_t>();
            if (level < 2 || level > walk_levels || level > max_walk_levels_) {
                LOG_FATAL("Invalid PageWalker partial_level {} (walk_levels={})", level, walk_levels);
            }
            mask |= static_cast<uint8_t>(1u << level);
        }
        return mask;
    }

    static std::vector<MemoryRegion> read_regions_(const nlohmann::json & configs) {
        const auto & region_configs = configs.at("regions");
        std::vector<MemoryRegion> regions;
        regions.reserve(region_configs.size());
        for (const auto & item : region_configs) {
            uint8_t flags = MemoryAccessFlags::NONE;
            if (item.at("cacheable").get<bool>()) { flags |= MemoryAccessFlags::CACHEABLE; }
            if (item.at("strict_order").get<bool>()) { flags |= MemoryAccessFlags::STRICT_ORDER; }
            regions.emplace_back(item.at("begin").get<uint64_t>(), item.at("end").get<uint64_t>(), MemoryAccessFlags(flags));
        }

        std::ranges::sort(regions, {}, &MemoryRegion::begin);
        for (size_t i = 0; i < regions.size(); ++i) {
            if (regions[i].begin >= regions[i].end || (i != 0 && regions[i - 1].end > regions[i].begin)) {
                LOG_FATAL("Invalid PageWalker memory attribute regions");
            }
        }
        return regions;
    }

    MemoryAccessFlags lookup_flags_(uint64_t p_addr) const noexcept {
        if (auto it = std::ranges::upper_bound(regions_, p_addr, {}, &MemoryRegion::end); it != regions_.end() && p_addr >= it->begin) { return it->flags; }
        return MemoryAccessFlags::CACHEABLE;
    }

    inline static const std::string class_name_ = "PageWalker";

    const std::string spec_name_;
    const std::string component_name_;

    const uint8_t walk_levels_;
    const common::cycle_t miss_latency_;
    const common::cycle_t walk_step_latency_;
    const bool coalesce_walks_;
    const size_t coalesce_width_;

    _details::TranslationCache pwc_;
    const common::cycle_t pwc_latency_;
    const uint8_t partial_level_mask_;

    std::vector<WalkerSlot> walkers_;
    std::deque<CompletedWalk> completed_walks_;
    std::vector<MemoryRegion> regions_;
    Memory * walk_memory_ = nullptr;

#if DETAILED_STATS

    PageWalkerStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_MMU_PAGE_WALKER_HPP
