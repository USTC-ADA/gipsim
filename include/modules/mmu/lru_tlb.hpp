#ifndef MODULES_MMU_LRU_TLB_HPP
#define MODULES_MMU_LRU_TLB_HPP

#include "common/log.hpp"
#include "common/types.hpp"
#include "interface/module.hpp"
#include "modules/mmu/common.hpp"
#include "modules/mmu/mmu.hpp"
#include "trace/mmu.hpp"
#include <cstddef>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>

#if DETAILED_STATS

#include "common/moment_accumulator.hpp"
#include "interface/stats.hpp"

#endif // DETAILED_STATS

namespace modules {

#if DETAILED_STATS

class LruTlbStats final : public interface::Stats {
    friend class LruTlb;

private:
    common::MomentAccumulator<1> hit_;
    common::MomentAccumulator<1> miss_;
    common::MomentAccumulator<0> invalidations_;

public:
    explicit LruTlbStats(const nlohmann::json &) {}

    nlohmann::json dump_json() const override final {
        const auto hit_count = hit_.count();
        const auto miss_count = miss_.count();
        const auto access_count = hit_count + miss_count;
        const auto miss_rate = access_count ? static_cast<double>(miss_count) / static_cast<double>(access_count) : 0.0;

        auto make_stat = [](const common::MomentAccumulator<1> & acc) {
            return nlohmann::json{
                {           "count",                    acc.count() },
                { "average_latency", acc.count() ? acc.mean() : 0.0 },
            };
        };

        // clang-format off
        return nlohmann::json{
            {       "access_count", access_count           },
            {         "miss_count", miss_count             },
            {          "miss_rate", miss_rate              },
            { "invalidation_count", invalidations_.count() },
            {                "hit", make_stat(hit_)        },
            {               "miss", make_stat(miss_)       },
        };
        // clang-format on
    }

    Stats & operator+=(const Stats & rhs) override final {
        const auto & other = dynamic_cast<const LruTlbStats &>(rhs);
        hit_ += other.hit_;
        miss_ += other.miss_;
        invalidations_ += other.invalidations_;
        return *this;
    }

    void reset() override final {
        hit_.reset();
        miss_.reset();
        invalidations_.reset();
    }
};

#endif // DETAILED_STATS

/**
 * @brief Composable single-level TLB implementing the Mmu interface.
 *
 * @note Arbitrary TLB hierarchies (e.g. split L1 ITLB/DTLB -> shared L2 STLB -> PageWalker)
 *       are assembled by chaining lower_mmu connections in hw_specs.
 *       invalidate(event, depth) invalidates up to `depth` levels along the chain (depth == 0 is a no-op).
 */
class LruTlb final : public Mmu {
public:
    LruTlb(const nlohmann::json & spec_configs, std::string component_name)
        : spec_name_(spec_configs.at("spec_name").get<std::string>()),
          component_name_(std::move(component_name)),
          table_(spec_configs.at("entries").get<size_t>(), spec_configs.at("associativity").get<size_t>()),
          hit_latency_(spec_configs.at("hit_latency").get<common::cycle_t>())
#if DETAILED_STATS
          ,
          stats_(spec_configs)
#endif
    {
        if (!table_.enabled()) { LOG_FATAL(R"(LruTlb "{}" entries must be positive)", component_name_); }
    }

    TranslateResult translate(common::cycle_t start, TranslateRequest request, const trace::PTWPath & ptw_path) override final {
        if (request.page_shift() == 0) {
            if (!lower_mmu_) [[unlikely]] { LOG_FATAL(R"(LruTlb "{}" lower_mmu is not connected)", component_name_); }
            return lower_mmu_->translate(start, request, ptw_path);
        }

        const auto tag = _details::TranslationCache::make_leaf_tag(request.v_page_base(), request.page_shift());
        const auto p_page_base = request.p_page_base();
        const auto lookup_done = start + hit_latency_;

        if (const auto flags = table_.lookup(tag, p_page_base, start)) {
#if DETAILED_STATS
            stats_.hit_.add_sample(hit_latency_);
#endif
            return { .completed_cycle = lookup_done, .flags = *flags };
        }

        if (!lower_mmu_) [[unlikely]] { LOG_FATAL(R"(LruTlb "{}" lower_mmu is not connected)", component_name_); }
        const auto result = lower_mmu_->translate(lookup_done, request, ptw_path);
        table_.schedule_fill(tag, p_page_base, result.completed_cycle, request.is_global(), result.flags);
#if DETAILED_STATS
        stats_.miss_.add_sample(result.completed_cycle - start);
#endif
        return result;
    }

    void invalidate(InvalidateRequest request, int depth) override final {
        if (depth == 0) { return; }

        if (request.clear_all) { table_.invalidate_all(request.include_global); }
        else { table_.invalidate_page(request.v_page_base, request.include_global); }
#if DETAILED_STATS
        stats_.invalidations_.add_sample();
#endif
        if ((depth < 0 || depth > 1) && lower_mmu_) { lower_mmu_->invalidate(request, depth < 0 ? depth : depth - 1); }
    }

    void connect(const std::string & subcomponent_type, Module * subcomponent) override final {
        if (subcomponent_type == "lower_mmu") {
            lower_mmu_ = dynamic_cast<Mmu *>(subcomponent);
            if (!lower_mmu_) { LOG_FATAL(R"(Subcomponent "{}" for "{}" is not an Mmu instance)", subcomponent_type, component_name_); }
            return;
        }
        LOG_FATAL(R"(Invalid subcomponent type for "{}" (spec "{}", component "{}"): "{}")", class_name_, spec_name_, component_name_, subcomponent_type);
    }

    void disconnect() override final { lower_mmu_ = nullptr; }

    const std::string & class_name() const override final { return class_name_; }
    const std::string & spec_name() const override final { return spec_name_; }
    const std::string & component_name() const override final { return component_name_; }

#if DETAILED_STATS

    const interface::Stats & stats() const override final { return stats_; }
    void reset_stats() override final { stats_.reset(); }

#endif // DETAILED_STATS

private:
    inline static const std::string class_name_ = "LruTlb";

    const std::string spec_name_;
    const std::string component_name_;
    _details::TranslationCache table_;
    const common::cycle_t hit_latency_;
    Mmu * lower_mmu_ = nullptr;

#if DETAILED_STATS

    LruTlbStats stats_;

#endif // DETAILED_STATS
};

} // namespace modules

#endif // MODULES_MMU_LRU_TLB_HPP
