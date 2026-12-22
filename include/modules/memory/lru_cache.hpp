#ifndef MODULES_MEMORY_LRU_CACHE_HPP
#define MODULES_MEMORY_LRU_CACHE_HPP

#include "common/log.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include "modules/memory/memory.hpp"
#include "modules/prefetcher/prefetcher.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <span>
#include <string>
#include <utility>
#include <vector>

#if DETAILED_STATS

#include "common/enum.hpp"
#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"
#include <array>

#endif // DETAILED_STATS

namespace modules {

#if DETAILED_STATS

namespace _details {

struct LruCacheOutcome : common::EnumBase<uint8_t> {
    INIT_ENUM;

    ADD_ENUM_VALUE(HIT, 0);
    ADD_ENUM_VALUE(COALESCED, 1);
    ADD_ENUM_VALUE(REMOTE_HIT, 2);
    ADD_ENUM_VALUE(MISS, 3);
    ADD_ENUM_VALUE(_COUNT, 4);
};

} // namespace _details

class LruCacheStats final : public interface::Stats {
    friend class LruCache;

private:
    std::array<common::MomentAccumulator<1>, _details::LruCacheOutcome::_COUNT> load_outcomes_;
    std::array<common::MomentAccumulator<1>, _details::LruCacheOutcome::_COUNT> store_outcomes_;
    std::array<common::MomentAccumulator<1>, RequestSource::_COUNT> source_hits_;
    std::array<common::MomentAccumulator<1>, RequestSource::_COUNT> source_misses_;

    common::MomentAccumulator<0> prefetch_issued_;
    common::MomentAccumulator<0> prefetch_useful_;
    common::MomentAccumulator<0> prefetch_late_;
    common::MomentAccumulator<0> prefetch_remote_fills_;
    common::MomentAccumulator<0> writebacks_issued_;

    common::MomentAccumulator<1> maintenance_;
    common::MomentAccumulator<0> maintenance_hits_;

    common::MomentAccumulator<0> evict_candidates_;
    common::MomentAccumulator<0> evict_invalidated_;
    common::MomentAccumulator<0> evict_invalidated_dirty_;
    common::MomentAccumulator<0> evict_remote_marked_;

    void record_access_(bool is_store, RequestSource req_src, _details::LruCacheOutcome outcome, common::cycle_t latency) noexcept {
        auto & outcomes = is_store ? store_outcomes_ : load_outcomes_;
        outcomes[outcome].add_sample(latency);
        if (req_src < RequestSource::_COUNT) {
            if (outcome == _details::LruCacheOutcome::MISS) { source_misses_[req_src].add_sample(latency); }
            else { source_hits_[req_src].add_sample(latency); }
        }
    }

public:
    explicit LruCacheStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final {
        using Outcome = _details::LruCacheOutcome;

        auto make_op = [](const std::array<common::MomentAccumulator<1>, Outcome::_COUNT> & outcomes) {
            common::MomentAccumulator<1> total;
            for (const auto & acc : outcomes) { total += acc; }
            const auto count = total.count();
            const auto misses = outcomes[Outcome::MISS].count();

            auto make_outcome = [count](const common::MomentAccumulator<1> & acc) {
                const auto n = acc.count();
                return nlohmann::json{
                    {           "count",                                                                 n },
                    {            "rate", count ? static_cast<double>(n) / static_cast<double>(count) : 0.0 },
                    { "average_latency",                                              n ? acc.mean() : 0.0 },
                };
            };

            // clang-format off
            return nlohmann::json{
                {           "count", count                                                                 },
                {      "miss_count", misses                                                                },
                {       "miss_rate", count ? static_cast<double>(misses) / static_cast<double>(count) : 0.0 },
                { "average_latency", count ? total.mean() : 0.0                                            },
                {         "outcome", {
                    {        "hit", make_outcome(outcomes[Outcome::HIT])        },
                    {  "coalesced", make_outcome(outcomes[Outcome::COALESCED])  },
                    { "remote_hit", make_outcome(outcomes[Outcome::REMOTE_HIT]) },
                    {       "miss", make_outcome(outcomes[Outcome::MISS])       },
                } },
            };
            // clang-format on
        };

        auto make_source = [this](RequestSource::underlying_t src) {
            const auto & hits = source_hits_[src];
            const auto & misses = source_misses_[src];
            const auto total = hits + misses;
            const auto count = total.count();
            const auto miss_count = misses.count();
            return nlohmann::json{
                {           "count",                                                                      count },
                {      "miss_count",                                                                 miss_count },
                {       "miss_rate", count ? static_cast<double>(miss_count) / static_cast<double>(count) : 0.0 },
                { "average_latency",                                                 count ? total.mean() : 0.0 },
            };
        };

        uint64_t load_count = 0;
        uint64_t store_count = 0;
        for (const auto & acc : load_outcomes_) { load_count += acc.count(); }
        for (const auto & acc : store_outcomes_) { store_count += acc.count(); }
        const auto access_count = load_count + store_count;
        const auto access_misses = load_outcomes_[Outcome::MISS].count() + store_outcomes_[Outcome::MISS].count();

        // clang-format off
        return nlohmann::json{
            {      "access_count", access_count                                                                       },
            { "access_miss_count", access_misses                                                                      },
            {  "access_miss_rate", access_count ? static_cast<double>(access_misses) / static_cast<double>(access_count) : 0.0 },
            { "writebacks_issued", writebacks_issued_.count()                                                         },
            {              "load", make_op(load_outcomes_)                                                            },
            {             "store", make_op(store_outcomes_)                                                           },
            {         "by_source", {
                {     "data_access", make_source(RequestSource::DATA_ACCESS)     },
                {    "instr_access", make_source(RequestSource::INSTR_ACCESS)    },
                { "page_table_walk", make_source(RequestSource::PAGE_TABLE_WALK) },
                {        "prefetch", make_source(RequestSource::PREFETCH)        },
                {       "writeback", make_source(RequestSource::WRITEBACK)       },
            } },
            {          "prefetch", {
                {       "issued", prefetch_issued_.count()       },
                {       "useful", prefetch_useful_.count()       },
                {         "late", prefetch_late_.count()         },
                { "remote_fills", prefetch_remote_fills_.count() },
            } },
            {       "maintenance", {
                {           "count", maintenance_.count()                                     },
                {            "hits", maintenance_hits_.count()                                },
                { "average_latency", maintenance_.count() ? maintenance_.mean() : 0.0         },
            } },
            {         "coherence", {
                {        "evict_candidates", evict_candidates_.count()        },
                {       "evict_invalidated", evict_invalidated_.count()       },
                { "evict_invalidated_dirty", evict_invalidated_dirty_.count() },
                {     "evict_remote_marked", evict_remote_marked_.count()     },
            } },
        };
        // clang-format on
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const LruCacheStats &>(rhs);
        for (size_t i = 0; i < _details::LruCacheOutcome::_COUNT; ++i) {
            load_outcomes_[i] += other.load_outcomes_[i];
            store_outcomes_[i] += other.store_outcomes_[i];
        }
        for (size_t i = 0; i < RequestSource::_COUNT; ++i) {
            source_hits_[i] += other.source_hits_[i];
            source_misses_[i] += other.source_misses_[i];
        }
        prefetch_issued_ += other.prefetch_issued_;
        prefetch_useful_ += other.prefetch_useful_;
        prefetch_late_ += other.prefetch_late_;
        prefetch_remote_fills_ += other.prefetch_remote_fills_;
        writebacks_issued_ += other.writebacks_issued_;
        maintenance_ += other.maintenance_;
        maintenance_hits_ += other.maintenance_hits_;
        evict_candidates_ += other.evict_candidates_;
        evict_invalidated_ += other.evict_invalidated_;
        evict_invalidated_dirty_ += other.evict_invalidated_dirty_;
        evict_remote_marked_ += other.evict_remote_marked_;
        return *this;
    }

    void reset() override final {
        std::ranges::for_each(load_outcomes_, &common::MomentAccumulator<1>::reset);
        std::ranges::for_each(store_outcomes_, &common::MomentAccumulator<1>::reset);
        std::ranges::for_each(source_hits_, &common::MomentAccumulator<1>::reset);
        std::ranges::for_each(source_misses_, &common::MomentAccumulator<1>::reset);
        prefetch_issued_.reset();
        prefetch_useful_.reset();
        prefetch_late_.reset();
        prefetch_remote_fills_.reset();
        writebacks_issued_.reset();
        maintenance_.reset();
        maintenance_hits_.reset();
        evict_candidates_.reset();
        evict_invalidated_.reset();
        evict_invalidated_dirty_.reset();
        evict_remote_marked_.reset();
    }
};

#endif // DETAILED_STATS

/**
 * @brief Set-associative LRU cache implementing the Cache interface.
 *
 * @note Models non-blocking MSHR occupancy via a min-heap of completion cycles, optional writeback vs.
 *       write-through behavior, optional external Prefetcher subcomponent, top-down depth-bounded cache
 *       maintenance, and bottom-up coherence eviction with shared-level remote snoop-fill tracking.
 */
class LruCache final : public Cache {
public:
    LruCache(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          offset_width_(spec_configs.at("offset_width").get<uint8_t>()),
          index_width_(spec_configs.at("index_width").get<uint8_t>()),
          tag_shift_(static_cast<uint8_t>(offset_width_ + index_width_)),
          associativity_(spec_configs.at("associativity").get<size_t>()),
          set_count_(validate_set_count_(offset_width_, index_width_, associativity_, component_name_)),
          index_mask_(set_count_ - 1),
          latency_(spec_configs.at("latency").get<common::cycle_t>()),
          miss_response_latency_(spec_configs.at("miss_response_latency").get<common::cycle_t>()),
          maintenance_response_latency_(spec_configs.at("maintenance_response_latency").get<common::cycle_t>()),
          snoop_fill_latency_(spec_configs.at("snoop_fill_latency").get<common::cycle_t>()),
          model_writeback_(spec_configs.at("model_writeback").get<bool>()),
          entries_(set_count_ * associativity_),
          sets_(set_count_),
          mshr_entries_(spec_configs.at("mshr_count").get<size_t>(), 0)
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
        if (mshr_entries_.empty()) { LOG_FATAL(R"(LruCache "{}" mshr_count must be positive)", component_name_); }
        init_sets_();
    }

    common::cycle_t load(common::cycle_t start_cycle, uint64_t addr, uint64_t pc, RequestSource req_src) override final {
        return access_<false>(start_cycle, addr, pc, req_src);
    }

    common::cycle_t store(common::cycle_t start_cycle, uint64_t addr, uint64_t pc, RequestSource req_src) override final {
        return access_<true>(start_cycle, addr, pc, req_src);
    }

    common::cycle_t maintain(common::cycle_t start_cycle, MaintainFlags flags, uint64_t addr, int depth) override final {
        if (depth == 0) { return start_cycle; }

        const auto index = index_of_(addr);
        const auto tag = tag_of_(addr);
        const auto line_addr = align_line_(addr);
        const bool do_clean = (flags & MaintainFlags::CLEAN) != 0;
        const bool do_invalidate = (flags & MaintainFlags::INVALIDATE) != 0;

        auto ready = start_cycle + latency_;
#if DETAILED_STATS
        bool hit = false;
#endif

        // Maintenance never allocates, trains the prefetcher, or alters LRU order except moving invalidated slots to the tail.
        auto * prev = &sets_[index];
        for (auto * entry = prev->next; entry != nullptr; prev = entry, entry = entry->next) {
            if (!entry->valid || entry->tag != tag) { continue; }
#if DETAILED_STATS
            hit = true;
#endif
            ready = std::max(ready, entry->available_cycle);
            if (do_clean && entry->is_dirty) {
                require_lower_memory_();
                const auto wb_done = lower_memory_->store(ready, line_addr, 0, RequestSource::WRITEBACK);
                ready = std::max(ready, wb_done);
                entry->is_dirty = false;
#if DETAILED_STATS
                stats_.writebacks_issued_.add_sample();
#endif
            }
            if (do_invalidate) { invalidate_entry_(prev, entry); }
            break;
        }

        if ((depth < 0 || depth > 1) && lower_cache_) { ready = lower_cache_->maintain(ready, flags, line_addr, depth < 0 ? depth : depth - 1); }
        ready += maintenance_response_latency_;

#if DETAILED_STATS
        stats_.maintenance_.add_sample(ready - start_cycle);
        if (hit) { stats_.maintenance_hits_.add_sample(); }
#endif
        return ready;
    }

    // Precondition: `addresses` is sorted in ascending order and deduplicated by the caller.
    void evict(std::span<const uint64_t> addresses, bool allow_snoop) override final {
        if (addresses.empty()) { return; }

        uint64_t prev_line = 0;
        bool has_prev = false;
        for (const auto raw_addr : addresses) {
            const auto address = align_line_(raw_addr);
            if (has_prev && address == prev_line) { continue; }
            prev_line = address;
            has_prev = true;
#if DETAILED_STATS
            stats_.evict_candidates_.add_sample();
#endif
            const auto index = index_of_(address);
            const auto tag = tag_of_(address);
            auto * prev = &sets_[index];
            for (auto * entry = prev->next; entry != nullptr; prev = entry, entry = entry->next) {
                if (!entry->valid || entry->tag != tag) { continue; }
                if (allow_snoop) {
                    // Coherence boundary with snoop forwarding: retain the line as valid with the remote bit set
                    // so the next hit pays snoop_fill_latency_ instead of falling through to lower memory.
                    entry->is_remote = true;
                    entry->is_dirty = false;
                    entry->prefetched = false;
                    entry->available_cycle = 0;
#if DETAILED_STATS
                    stats_.evict_remote_marked_.add_sample();
#endif
                }
                else {
#if DETAILED_STATS
                    stats_.evict_invalidated_.add_sample();
                    if (entry->is_dirty) { stats_.evict_invalidated_dirty_.add_sample(); }
#endif
                    invalidate_entry_(prev, entry);
                }
                break;
            }
        }

        // Propagate sorted raw addresses bottom-up so upper private caches align using their own line size.
        for (auto * upper : upper_caches_) { upper->evict(addresses, false); }
    }

    void connect_upper_cache(Cache * upper) override final {
        if (upper && std::ranges::find(upper_caches_, upper) == upper_caches_.end()) { upper_caches_.push_back(upper); }
    }

    void disconnect_upper_cache(Cache * upper) override final { std::erase(upper_caches_, upper); }

    Cache * lower_cache() const noexcept override final { return lower_cache_; }

    void connect(const std::string & subcomponent_type, Module * subcomponent) override final {
        if (subcomponent_type == "lower_memory") {
            auto * mem = dynamic_cast<Memory *>(subcomponent);
            if (!mem) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Memory instance)", subcomponent_type, component_name_); }
            if (lower_cache_) { lower_cache_->disconnect_upper_cache(this); }
            lower_memory_ = mem;
            lower_cache_ = dynamic_cast<Cache *>(subcomponent);
            if (lower_cache_) { lower_cache_->connect_upper_cache(this); }
            return;
        }
        if (subcomponent_type == "prefetcher") {
            prefetcher_ = dynamic_cast<Prefetcher *>(subcomponent);
            if (!prefetcher_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not a Prefetcher instance)", subcomponent_type, component_name_); }
            return;
        }
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }

    void disconnect() override final {
        if (lower_cache_) { lower_cache_->disconnect_upper_cache(this); }
        lower_memory_ = nullptr;
        lower_cache_ = nullptr;
        upper_caches_.clear();
        prefetcher_ = nullptr;
    }

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    struct CacheEntry {
        uint64_t tag = 0;
        common::cycle_t available_cycle = 0;
        CacheEntry * next = nullptr;
        bool valid = false;
        bool is_dirty = false;
        bool prefetched = false;
        bool is_remote = false;
    };
    static_assert(sizeof(CacheEntry) == 32);

    static size_t validate_set_count_(uint8_t offset_width, uint8_t index_width, size_t associativity, const std::string & spec_name) {
        if (offset_width == 0 || index_width >= 32 || static_cast<size_t>(offset_width) + index_width >= 64 || associativity == 0) {
            LOG_FATAL(R"(Invalid LruCache "{}" geometry: offset_width={}, index_width={}, associativity={})",
                      spec_name,
                      offset_width,
                      index_width,
                      associativity);
        }
        return size_t{ 1 } << index_width;
    }

    void init_sets_() noexcept {
        for (size_t s = 0; s < set_count_; ++s) {
            const size_t base = s * associativity_;
            sets_[s].next = &entries_[base];
            for (size_t w = 0; w + 1 < associativity_; ++w) { entries_[base + w].next = &entries_[base + w + 1]; }
            entries_[base + associativity_ - 1].next = nullptr;
        }
    }

    size_t index_of_(uint64_t addr) const noexcept { return static_cast<size_t>((addr >> offset_width_) & index_mask_); }
    uint64_t tag_of_(uint64_t addr) const noexcept { return addr >> tag_shift_; }
    uint64_t align_line_(uint64_t addr) const noexcept { return (addr >> offset_width_) << offset_width_; }
    uint64_t line_addr_(uint64_t tag, size_t index) const noexcept { return ((tag << index_width_) | index) << offset_width_; }

    void require_lower_memory_() const {
        if (!lower_memory_) [[unlikely]] { LOG_FATAL(R"(LruCache "{}" lower_memory is not connected)", component_name_); }
    }

    static void move_to_front_(CacheEntry & header, CacheEntry * prev, CacheEntry * entry) noexcept {
        if (prev == &header) [[likely]] { return; }
        prev->next = entry->next;
        entry->next = header.next;
        header.next = entry;
    }

    static void invalidate_entry_(CacheEntry * prev, CacheEntry * entry) noexcept {
        entry->valid = false;
        entry->is_dirty = false;
        entry->prefetched = false;
        entry->is_remote = false;
        entry->available_cycle = 0;
        if (entry->next == nullptr) { return; }
        prev->next = entry->next;
        auto * tail = prev->next;
        while (tail->next != nullptr) { tail = tail->next; }
        tail->next = entry;
        entry->next = nullptr;
    }

    void push_mshr_(common::cycle_t available_cycle) noexcept {
        mshr_entries_[0] = available_cycle;
        const size_t size = mshr_entries_.size();
        size_t idx = 0;
        size_t child = 1;
        while (child < size) {
            const size_t right = child + 1;
            if (right < size && mshr_entries_[right] < mshr_entries_[child]) { child = right; }
            if (mshr_entries_[child] >= available_cycle) { break; }
            mshr_entries_[idx] = mshr_entries_[child];
            idx = child;
            child = (idx << 1) + 1;
        }
        mshr_entries_[idx] = available_cycle;
    }

    template <bool IsStore> common::cycle_t access_(common::cycle_t start_cycle, uint64_t addr, uint64_t pc, RequestSource req_src) {
        const auto index = index_of_(addr);
        const auto tag = tag_of_(addr);
        const bool is_writeback = IsStore && (req_src == RequestSource::WRITEBACK);
        const bool is_prefetch = !IsStore && (req_src == RequestSource::PREFETCH);

        auto & header = sets_[index];
        auto * prev = &header;
        auto * entry = header.next;
        while (true) {
            if (entry->valid && entry->tag == tag) {
                const bool remote_hit = entry->is_remote;
                const bool pending_fill = entry->available_cycle > start_cycle;
                const bool prefetched = entry->prefetched;
                const auto tag_ready_cycle = start_cycle + latency_;

                if constexpr (IsStore) { entry->is_dirty = model_writeback_; }
                if (!is_prefetch) { entry->prefetched = false; }

                common::cycle_t ready_cycle = tag_ready_cycle;
                if (remote_hit) [[unlikely]] {
                    entry->is_remote = false;
                    if (!is_writeback) {
                        const auto snoop_issue_cycle = std::max(tag_ready_cycle, mshr_entries_[0]);
                        entry->available_cycle = snoop_issue_cycle + snoop_fill_latency_;
                        push_mshr_(entry->available_cycle);
                        ready_cycle = entry->available_cycle + miss_response_latency_;
                    }
                }
                else if (pending_fill) [[unlikely]] { ready_cycle = std::max(ready_cycle, entry->available_cycle + miss_response_latency_); }

                if constexpr (IsStore) {
                    if (!model_writeback_) {
                        require_lower_memory_();
                        ready_cycle = lower_memory_->store(ready_cycle, addr, pc, req_src);
                    }
                }

#if DETAILED_STATS
                const auto outcome = (remote_hit && !is_writeback) ? _details::LruCacheOutcome::REMOTE_HIT
                                     : pending_fill                ? _details::LruCacheOutcome::COALESCED
                                                                   : _details::LruCacheOutcome::HIT;
                stats_.record_access_(IsStore, req_src, outcome, ready_cycle - start_cycle);
                if (prefetched && !is_prefetch && !is_writeback) {
                    if (pending_fill) { stats_.prefetch_late_.add_sample(); }
                    else { stats_.prefetch_useful_.add_sample(); }
                }
#endif

                move_to_front_(header, prev, entry);
                if (!is_writeback && (prefetched || pending_fill || remote_hit)) { issue_prefetches_(tag_ready_cycle, addr, pc, req_src); }
                return ready_cycle;
            }

            if (entry->next == nullptr) { break; }
            prev = entry;
            entry = entry->next;
        }

        // Miss: evict tail victim (always an invalid slot if any exist, otherwise LRU).
        require_lower_memory_();
        const auto tag_ready_cycle = start_cycle + latency_;
        if (entry->valid && entry->is_dirty) {
            lower_memory_->store(tag_ready_cycle, line_addr_(entry->tag, index), 0, RequestSource::WRITEBACK);
#if DETAILED_STATS
            stats_.writebacks_issued_.add_sample();
#endif
        }

        move_to_front_(header, prev, entry);

        const auto access_lower_cycle = std::max(tag_ready_cycle, mshr_entries_[0]);
        entry->valid = true;
        entry->tag = tag;
        entry->is_dirty = IsStore && model_writeback_;
        entry->prefetched = false;
        entry->is_remote = false;

        if constexpr (IsStore) {
            if (model_writeback_) {
                // Full-line writebacks install directly without an RFO read from lower memory.
                entry->available_cycle = is_writeback ? access_lower_cycle : lower_memory_->load(access_lower_cycle, addr, pc, req_src);
            }
            else { entry->available_cycle = lower_memory_->store(access_lower_cycle, addr, pc, req_src); }
        }
        else { entry->available_cycle = lower_memory_->load(access_lower_cycle, addr, pc, req_src); }

        push_mshr_(entry->available_cycle);

        const auto ready_cycle = entry->available_cycle + (is_writeback ? common::cycle_t{ 0 } : miss_response_latency_);
#if DETAILED_STATS
        stats_.record_access_(IsStore, req_src, _details::LruCacheOutcome::MISS, ready_cycle - start_cycle);
#endif
        if (!is_writeback) { issue_prefetches_(tag_ready_cycle, addr, pc, req_src); }
        return ready_cycle;
    }

    void issue_prefetches_(common::cycle_t trigger_cycle, uint64_t addr, uint64_t pc, RequestSource req_src) {
        if (!prefetcher_) { return; }

        const auto issue_cycle = trigger_cycle + prefetcher_->latency();
        const auto candidates = prefetcher_->observe(pc, addr, req_src, mshr_entries_[0] <= issue_cycle);
        for (const auto prefetch_addr : candidates) {
            const auto index = index_of_(prefetch_addr);
            const auto tag = tag_of_(prefetch_addr);

            auto & header = sets_[index];
            auto * prev = &header;
            auto * entry = header.next;
            bool hit = false;
            while (true) {
                if (entry->valid && entry->tag == tag) {
                    hit = true;
                    break;
                }
                if (entry->next == nullptr) { break; }
                prev = entry;
                entry = entry->next;
            }

            if (hit && !entry->is_remote) { continue; }
            if (mshr_entries_[0] > issue_cycle) { break; }

            if (hit) {
                // Prefetching a remotely-owned line in a shared cache triggers a snoop fill.
                move_to_front_(header, prev, entry);
                entry->is_remote = false;
                entry->prefetched = true;
                entry->is_dirty = false;
                entry->available_cycle = issue_cycle + snoop_fill_latency_;
                push_mshr_(entry->available_cycle);
#if DETAILED_STATS
                stats_.prefetch_issued_.add_sample();
                stats_.prefetch_remote_fills_.add_sample();
#endif
                continue;
            }

            require_lower_memory_();
            if (entry->valid && entry->is_dirty) {
                lower_memory_->store(issue_cycle, line_addr_(entry->tag, index), 0, RequestSource::WRITEBACK);
#if DETAILED_STATS
                stats_.writebacks_issued_.add_sample();
#endif
            }

            move_to_front_(header, prev, entry);
            entry->valid = true;
            entry->tag = tag;
            entry->is_dirty = false;
            entry->prefetched = true;
            entry->is_remote = false;
            entry->available_cycle = lower_memory_->load(issue_cycle, prefetch_addr, pc, RequestSource::PREFETCH);
            push_mshr_(entry->available_cycle);
#if DETAILED_STATS
            stats_.prefetch_issued_.add_sample();
#endif
        }
    }

    inline static const std::string class_name_ = "LruCache";

    const std::string spec_name_;
    const std::string component_name_;
    const uint8_t offset_width_;
    const uint8_t index_width_;
    const uint8_t tag_shift_;
    const size_t associativity_;
    const size_t set_count_;
    const size_t index_mask_;

    const common::cycle_t latency_;
    const common::cycle_t miss_response_latency_;
    const common::cycle_t maintenance_response_latency_;
    const common::cycle_t snoop_fill_latency_;
    const bool model_writeback_;

    std::vector<CacheEntry> entries_;
    std::vector<CacheEntry> sets_;
    std::vector<common::cycle_t> mshr_entries_;

    Memory * lower_memory_ = nullptr;
    Cache * lower_cache_ = nullptr;
    std::vector<Cache *> upper_caches_;
    Prefetcher * prefetcher_ = nullptr;

#if DETAILED_STATS

    LruCacheStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_MEMORY_LRU_CACHE_HPP
