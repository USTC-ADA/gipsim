#ifndef MODULES_PREFETCHER_STRIDE_PREFETCHER_HPP
#define MODULES_PREFETCHER_STRIDE_PREFETCHER_HPP

#include "common/log.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include "modules/memory/memory.hpp"
#include "modules/prefetcher/prefetcher.hpp"
#include <bit>
#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <span>
#include <string>
#include <utility>
#include <vector>

#if DETAILED_STATS

#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"

#endif // DETAILED_STATS

namespace modules {

#if DETAILED_STATS

class StridePrefetcherStats final : public interface::Stats {
    friend class StridePrefetcher;

private:
    common::MomentAccumulator<0> observations_;
    common::MomentAccumulator<0> table_hits_;
    common::MomentAccumulator<0> table_misses_;
    common::MomentAccumulator<1> predictions_; // sample value: candidate count per triggered prediction

public:
    explicit StridePrefetcherStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final {
        const auto obs = observations_.count();
        const auto hits = table_hits_.count();
        const auto triggered = predictions_.count();

        // clang-format off
        return nlohmann::json{
            {         "observations", obs                                                                },
            {           "table_hits", hits                                                               },
            {         "table_misses", table_misses_.count()                                              },
            {       "table_hit_rate", obs ? static_cast<double>(hits) / static_cast<double>(obs) : 0.0   },
            {     "triggered_events", triggered                                                          },
            { "candidates_generated", predictions_.raw_moment<1>()                                       },
            {       "average_degree", triggered ? predictions_.mean() : 0.0                              },
        };
        // clang-format on
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const StridePrefetcherStats &>(rhs);
        observations_ += other.observations_;
        table_hits_ += other.table_hits_;
        table_misses_ += other.table_misses_;
        predictions_ += other.predictions_;
        return *this;
    }

    void reset() override final {
        observations_.reset();
        table_hits_.reset();
        table_misses_.reset();
        predictions_.reset();
    }
};

#endif // DETAILED_STATS

/**
 * @brief PC-indexed stride prefetcher implementing the Prefetcher interface.
 *
 * @note Trains per-PC signed cache-line strides in a set-associative table (RandomRP or LRU)
 *       with a 3-bit saturating confidence counter (threshold 4, initial 4, range 0..7).
 *       Predictions are conservatively clamped to the current 4 KiB physical page boundary.
 */
class StridePrefetcher final : public Prefetcher {
public:
    StridePrefetcher(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          associativity_(spec_configs.at("associativity").get<size_t>()),
          set_count_(validate_set_count_(spec_configs.at("entries").get<size_t>(), associativity_, component_name_)),
          set_mask_(set_count_ - 1),
          degree_(spec_configs.at("degree").get<size_t>()),
          offset_width_(spec_configs.at("offset_width").get<uint8_t>()),
          hash_shift_(spec_configs.at("hash_shift").get<uint8_t>()),
          latency_(spec_configs.at("latency").get<common::cycle_t>()),
          random_replacement_(spec_configs.at("random_replacement").get<bool>()),
          table_(set_count_ * associativity_),
          candidates_(degree_)
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
        if (offset_width_ == 0 || offset_width_ >= 64 || hash_shift_ >= 64) {
            LOG_FATAL(R"(Invalid StridePrefetcher "{}" geometry: offset_width={}, hash_shift={})", component_name_, offset_width_, hash_shift_);
        }
    }

    std::span<const uint64_t> observe(uint64_t pc, uint64_t addr, RequestSource req_src, bool can_issue) override final {
        if (degree_ == 0 || pc == 0 || !trains_on_(req_src)) { return {}; }

#if DETAILED_STATS
        stats_.observations_.add_sample();
#endif

        const auto line = addr >> offset_width_;
        auto * entry = lookup_or_allocate_(pc, line);
        if (!entry) { return {}; }

        const auto new_stride = static_cast<int64_t>(line) - static_cast<int64_t>(entry->last_line);
        if (new_stride == 0) { return {}; }

        if (new_stride == entry->stride) {
            if (entry->confidence < max_confidence_) { ++entry->confidence; }
        }
        else {
            if (entry->confidence > 0) { --entry->confidence; }
            if (entry->confidence < confidence_threshold_) { entry->stride = new_stride; }
        }
        entry->last_line = line;

        if (entry->confidence < confidence_threshold_ || !can_issue) { return {}; }

        size_t count = 0;
        const auto page = addr >> page_shift_;
        for (size_t distance = 1; distance <= degree_; ++distance) {
            const auto next_line = static_cast<int64_t>(line) + entry->stride * static_cast<int64_t>(distance);
            if (next_line < 0) { break; }
            const auto next_addr = static_cast<uint64_t>(next_line) << offset_width_;
            if ((next_addr >> page_shift_) != page) { break; }
            candidates_[count++] = next_addr;
        }

#if DETAILED_STATS
        if (count > 0) { stats_.predictions_.add_sample(count); }
#endif

        return { candidates_.data(), count };
    }

    common::cycle_t latency() const noexcept override final { return latency_; }

    void connect(const std::string & subcomponent_type, Module *) override final {
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }

    void disconnect() override final {}

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    static constexpr uint8_t page_shift_ = 12;
    static constexpr uint8_t initial_confidence_ = 4;
    static constexpr uint8_t confidence_threshold_ = 4;
    static constexpr uint8_t max_confidence_ = 7;

    struct Entry {
        uint64_t pc = 0;
        uint64_t last_line = 0;
        int64_t stride = 0;
        uint64_t last_used = 0;
        uint8_t confidence = initial_confidence_;
        bool valid = false;
    };

    static size_t validate_set_count_(size_t entries, size_t associativity, const std::string & component_name) {
        if (entries == 0 || associativity == 0 || entries % associativity != 0 || !std::has_single_bit(entries / associativity)) {
            LOG_FATAL(R"(Invalid StridePrefetcher "{}" table geometry: entries={}, associativity={})", component_name, entries, associativity);
        }
        return entries / associativity;
    }

    static constexpr bool trains_on_(RequestSource req_src) noexcept { return req_src == RequestSource::DATA_ACCESS || req_src == RequestSource::PREFETCH; }

    uint32_t next_rng_() noexcept {
        rng_ ^= rng_ << 13;
        rng_ ^= rng_ >> 17;
        rng_ ^= rng_ << 5;
        return rng_;
    }

    // Returns the existing Entry on hit (updating LRU timestamp), or allocates a new Entry and returns nullptr.
    Entry * lookup_or_allocate_(uint64_t pc, uint64_t line) noexcept {
        const auto set = ((pc >> 1) ^ (pc >> hash_shift_)) & set_mask_;
        const auto set_begin = set * associativity_;

        Entry * invalid = nullptr;
        Entry * lru_victim = &table_[set_begin];
        for (size_t way = 0; way < associativity_; ++way) {
            auto * candidate = &table_[set_begin + way];
            if (candidate->valid && candidate->pc == pc) {
                if (!random_replacement_) { candidate->last_used = ++access_count_; }
#if DETAILED_STATS
                stats_.table_hits_.add_sample();
#endif
                return candidate;
            }
            if (!candidate->valid && !invalid) { invalid = candidate; }
            if (!random_replacement_ && candidate->last_used < lru_victim->last_used) { lru_victim = candidate; }
        }

        Entry * victim = invalid;
        if (random_replacement_) {
            const auto random_way = next_rng_() % associativity_;
            if (!victim) { victim = &table_[set_begin + random_way]; }
        }
        else if (!victim) { victim = lru_victim; }

        *victim = Entry{
            .pc = pc,
            .last_line = line,
            .stride = 0,
            .last_used = random_replacement_ ? 0 : ++access_count_,
            .confidence = initial_confidence_,
            .valid = true,
        };
#if DETAILED_STATS
        stats_.table_misses_.add_sample();
#endif
        return nullptr;
    }

    inline static const std::string class_name_ = "StridePrefetcher";

    const std::string spec_name_;
    const std::string component_name_;
    const size_t associativity_;
    const size_t set_count_;
    const size_t set_mask_;
    const size_t degree_;
    const uint8_t offset_width_;
    const uint8_t hash_shift_;
    const common::cycle_t latency_;
    const bool random_replacement_;

    uint32_t rng_ = 0x9e37'79b9;
    uint64_t access_count_ = 0;
    std::vector<Entry> table_;
    std::vector<uint64_t> candidates_;

#if DETAILED_STATS

    StridePrefetcherStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_PREFETCHER_STRIDE_PREFETCHER_HPP
