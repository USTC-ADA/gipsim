#include "common/argument_parser.hpp"
#include "common/log.hpp"
#include "common/types.hpp"
#include "gipsim/trace.hpp"
#include "input/trace_reader.hpp"
#include "interface/module.hpp"
#include "interface/simulation_unit.hpp"
#include "modules/branch_predictor/tournament_predictor.hpp"
#include "modules/cpu/o3.hpp"
#include "modules/memory/dram.hpp"
#include "modules/memory/lru_cache.hpp"
#include "modules/mmio/interconnect.hpp"
#include "modules/mmio/memory_adapter.hpp"
#include "modules/mmio/simple_device.hpp"
#include "modules/mmu/lru_tlb.hpp"
#include "modules/mmu/page_walker.hpp"
#include "modules/prefetcher/stride_prefetcher.hpp"
#include "modules/root/multi_core_root.hpp"
#include "modules/root/single_core_root.hpp"
#include "trace/checkpoint.hpp"
#include "trace/ir.hpp"
#include "trace/memory_access.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <format>
#include <fstream>
#include <iostream>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <print>
#include <pthread.h>
#include <queue>
#include <ranges>
#include <sched.h>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#if DETAILED_STATS

#include "interface/simulation_result.hpp"
#include "interface/stats_collector.hpp"
#include <filesystem>

#endif // DETAILED_STATS

USE_MODULE("SingleCoreRoot", modules::SingleCoreRoot<gipsim::Trace>, modules::SingleCoreRootStats);
USE_MODULE("MultiCoreRoot", modules::MultiCoreRoot<gipsim::Trace>, modules::MultiCoreRootStats);
USE_MODULE("O3", modules::O3<gipsim::Trace>, modules::O3Stats);
USE_MODULE("TournamentPredictor", modules::TournamentPredictor, modules::TournamentPredictorStats);
USE_MODULE("LruCache", modules::LruCache, modules::LruCacheStats);
USE_MODULE("Dram", modules::Dram, modules::DramStats);
USE_MODULE("Interconnect", modules::Interconnect, modules::InterconnectStats);
USE_MODULE("MemoryAdapter", modules::MemoryAdapter, modules::MemoryAdapterStats);
USE_MODULE("SimpleDevice", modules::SimpleDevice, modules::SimpleDeviceStats);
USE_MODULE("LruTlb", modules::LruTlb, modules::LruTlbStats);
USE_MODULE("PageWalker", modules::PageWalker, modules::PageWalkerStats);
USE_MODULE("StridePrefetcher", modules::StridePrefetcher, modules::StridePrefetcherStats);

namespace {

const auto & logger = common::Logger::get("gipsim.simulator");

constexpr size_t task_instr_count = 1'000'000;
constexpr size_t warmup_instr_count = 10'000;
constexpr size_t period_instr_count = 1'000;

constexpr trace::PeriodicCheckpoint to_checkpoint(const trace::DependencyCheckpoint & cp) noexcept {
    return {
        .idx = { cp.idx.instr, cp.idx.mem_acc, cp.idx.br_target }
    };
}

// Producer store-scan window attached to a cross-core acquire segment.
struct SyncEvictWindow {
    static constexpr uint32_t no_producer = std::numeric_limits<uint32_t>::max();

    uint32_t producer = no_producer;
    uint64_t start_instr = 0;
    uint64_t start_mem_acc = 0;
    uint64_t first_instr = 0;
    uint64_t end_instr = 0;

    constexpr bool valid() const noexcept { return producer != no_producer; }
};

// Each segment is wrapped into a gipsim::Trace view during simulation.
struct TraceSegment {
    trace::PeriodicCheckpoint start = {};
    trace::PeriodicCheckpoint end = {};
    TraceSegment * dependency = nullptr;
    SyncEvictWindow evict_window = {};
    // Working interval in instruction units used solely to estimate shared memory participation.
    common::cycle_t participation_start = 0;
    common::cycle_t participation_end = std::numeric_limits<common::cycle_t>::max();
    double memory_participation = 1.0;
    common::cycle_t elapsed_cycles = std::numeric_limits<common::cycle_t>::max();
    common::cycle_t final_cycles = std::numeric_limits<common::cycle_t>::max();
#if DETAILED_STATS
    interface::SimulationResult result = {};
#endif
};

// Contiguous segments (~1e6 instructions) scheduled to one worker, preceded by warmup.
struct SimTask {
    uint32_t core_idx = 0;
    trace::PeriodicCheckpoint warmup_start = {};
    std::span<TraceSegment> segments = {};
};

struct IrStoreLayout {
    size_t memory_count = 0;
    std::vector<size_t> stores = {};
};

struct TimingInfo {
    using TimePoint = std::chrono::steady_clock::time_point;
    TimePoint start{};
    TimePoint trace_mapping_start{};
    TimePoint trace_mapping_end{};
    TimePoint parallel_start{};
    TimePoint parallel_end{};
    TimePoint critical_path_end{};
    TimePoint statistics_end{};
    TimePoint simulation_cleanup_end{};
    TimePoint trace_cleanup_end{};
    TimePoint end{};
};

struct SimulationContext {
    uint32_t num_threads = 1;
    std::string out_dir = {};
    nlohmann::json hw_specs = {};

    std::optional<input::TraceReader> trace_reader = {};

    std::vector<std::vector<TraceSegment>> segments = {};
    std::vector<SimTask> tasks = {};
    std::vector<IrStoreLayout> ir_layouts = {};

    common::cycle_t total_cycles = 0;
    TimingInfo timing = {};
};

// Reuse the dependency DAG in instruction units to estimate average active cores per segment.
void estimate_memory_participation(std::vector<std::vector<TraceSegment>> & segments) {
    if (segments.size() < 2) { return; }

    auto next = std::vector<size_t>(segments.size(), 0);
    size_t remaining = 0;
    for (const auto & queue : segments) { remaining += queue.size(); }

    while (remaining != 0) {
        bool progress = false;
        for (size_t core = 0; core < segments.size(); ++core) {
            auto & queue = segments[core];
            while (next[core] < queue.size()) {
                auto & segment = queue[next[core]];
                if (segment.dependency && segment.dependency->participation_end == std::numeric_limits<common::cycle_t>::max()) { break; }
                auto start = next[core] ? queue[next[core] - 1].participation_end : common::cycle_t{ 0 };
                if (segment.dependency) { start = std::max(start, segment.dependency->participation_end); }
                segment.participation_start = start;
                segment.participation_end = start + (segment.end.idx.instr - segment.start.idx.instr);
                ++next[core];
                --remaining;
                progress = true;
            }
        }
        if (!progress) { logger.fatal("Cyclic trace dependency graph"); }
    }

    struct Boundary {
        common::cycle_t time;
        size_t core;
        bool begin;
    };
    auto later = [](const Boundary & a, const Boundary & b) { return a.time > b.time; };
    std::vector<Boundary> storage;
    storage.reserve(segments.size());
    std::priority_queue<Boundary, std::vector<Boundary>, decltype(later)> boundaries(later, std::move(storage));

    std::ranges::fill(next, 0);
    auto push_begin = [&](size_t core) {
        auto & queue = segments[core];
        while (next[core] < queue.size() && queue[next[core]].participation_start == queue[next[core]].participation_end) { ++next[core]; }
        if (next[core] < queue.size()) { boundaries.push({ queue[next[core]].participation_start, core, true }); }
    };
    for (size_t core = 0; core < segments.size(); ++core) { push_begin(core); }

    common::cycle_t previous = 0;
    double integral = 0.0;
    double active = 0.0;
    while (!boundaries.empty()) {
        const auto boundary = boundaries.top();
        boundaries.pop();
        auto & segment = segments[boundary.core][next[boundary.core]];
        integral += active * static_cast<double>(boundary.time - previous);
        previous = boundary.time;
        if (boundary.begin) {
            segment.memory_participation = integral;
            active += 1.0;
            boundaries.push({ segment.participation_end, boundary.core, false });
        }
        else {
            segment.memory_participation =
                (integral - segment.memory_participation) / static_cast<double>(segment.participation_end - segment.participation_start);
            active -= 1.0;
            ++next[boundary.core];
            push_begin(boundary.core);
        }
    }
}

// Pre-parse static IR micro-op templates into memory access counts and store offsets.
std::vector<IrStoreLayout> build_ir_store_layouts(std::span<const trace::MicroOp * const> ir_span) {
    std::vector<IrStoreLayout> layouts(ir_span.size());
    for (size_t idx = 0; idx < layouts.size(); ++idx) {
        auto & layout = layouts[idx];
        for (const auto * op = ir_span[idx]; op != nullptr; op = op->next()) {
            const auto type = op->type();
            if (type != trace::MicroOp::Type::LOAD && type != trace::MicroOp::Type::STORE && type != trace::MicroOp::Type::TRANSLATE
                && type != trace::MicroOp::Type::CACHE_MAINTAIN) {
                continue;
            }
            if (type == trace::MicroOp::Type::STORE) { layout.stores.push_back(layout.memory_count); }
            ++layout.memory_count;
        }
    }
    return layouts;
}

// Scan producer's synchronization window on demand and return sorted unique store physical addresses to evict.
std::span<const uint64_t> collect_sync_invalidation_lines(std::span<const IrStoreLayout> ir_layouts, const input::TraceReader & trace_reader,
                                                          const SyncEvictWindow & window, std::vector<uint64_t> & lines) {
    lines.clear();
    const auto & producer_trace = trace_reader.per_core_trace[window.producer];
    uint64_t mem_idx = window.start_mem_acc;

    // Fast-forward mem_idx from the nearest preceding checkpoint to first_instr.
    for (uint64_t instr_idx = window.start_instr; instr_idx < window.first_instr; ++instr_idx) {
        const auto uops_idx = producer_trace.instr[instr_idx].uops_idx;
        if (uops_idx >= 0) { mem_idx += ir_layouts[uops_idx].memory_count; }
    }

    const auto * cross_end = producer_trace.cross_extra_ptw.end();
    const auto * cross = std::ranges::lower_bound(producer_trace.cross_extra_ptw, mem_idx, {}, &trace::CrossExtraPTW::mem_acc_idx);

    for (uint64_t instr_idx = window.first_instr; instr_idx < window.end_instr; ++instr_idx) {
        const auto uops_idx = producer_trace.instr[instr_idx].uops_idx;
        if (uops_idx < 0) { continue; }
        const auto & layout = ir_layouts[uops_idx];
        for (const auto offset : layout.stores) {
            const auto idx = mem_idx + offset;
            const auto & acc = producer_trace.access_info[idx];
            const auto p_addr = acc.p_addr();
            lines.push_back(p_addr);
            while (cross != cross_end && cross->mem_acc_idx < idx) { ++cross; }
            if (cross != cross_end && cross->mem_acc_idx == idx) { lines.push_back(cross->p_page_info.base()); }
            else if (acc.access_size() > 1) {
                const auto last_addr = p_addr + acc.access_size() - 1;
                if ((p_addr & ~uint64_t{ 7 }) != (last_addr & ~uint64_t{ 7 })) { lines.push_back(last_addr); }
            }
        }
        mem_idx += layout.memory_count;
    }

    std::ranges::sort(lines);
    const auto [dup_begin, dup_end] = std::ranges::unique(lines);
    lines.erase(dup_begin, dup_end);
    return lines;
}

#if DETAILED_STATS

struct CoreBreakdown {
    common::cycle_t commit = 0;
    common::cycle_t rob_empty = 0;
    common::cycle_t execution = 0;
    common::cycle_t suspension = 0;
    common::cycle_t dependency_wait = 0;
    common::cycle_t io_suspension = 0;
    common::cycle_t covered = 0;
    std::vector<interface::SimulationResult::TimeInterval> suspension_intervals = {};

    void append_interval(common::cycle_t begin, common::cycle_t end) {
        if (begin >= end) { return; }
        if (!suspension_intervals.empty() && suspension_intervals.back().end >= begin) {
            suspension_intervals.back().end = std::max(suspension_intervals.back().end, end);
        }
        else { suspension_intervals.push_back({ .begin = begin, .end = end }); }
    }
};

nlohmann::json build_cycle_breakdown_json(const std::vector<CoreBreakdown> & cores, common::cycle_t total_cycles) {
    struct Edge {
        common::cycle_t time;
        size_t core;
        int delta;
    };
    std::vector<Edge> edges;
    for (size_t c = 0; c < cores.size(); ++c) {
        for (const auto & iv : cores[c].suspension_intervals) {
            edges.push_back({ iv.begin, c, 1 });
            edges.push_back({ iv.end, c, -1 });
        }
    }
    std::ranges::sort(edges, {}, &Edge::time);

    std::vector<int> state(cores.size(), 0);
    common::cycle_t previous = 0;
    size_t suspended = 0;
    common::cycle_t all_core_suspension = 0;
    for (size_t i = 0; i < edges.size();) {
        const auto now = edges[i].time;
        if (!cores.empty() && suspended == cores.size()) { all_core_suspension += now - previous; }
        do {
            const auto & e = edges[i++];
            auto & s = state[e.core];
            const bool before = s > 0;
            s += e.delta;
            const bool after = s > 0;
            if (before != after) { suspended += after ? 1 : -1; }
        } while (i < edges.size() && edges[i].time == now);
        previous = now;
    }

    auto per_core = nlohmann::json::array();
    for (const auto & c : cores) {
        const auto unobserved = total_cycles - c.covered - c.dependency_wait;
        const auto total_suspension = c.suspension + c.dependency_wait;
        per_core.push_back({
            {                      "commit",            c.commit },
            {                   "rob_empty",         c.rob_empty },
            {                   "execution",         c.execution },
            {                  "suspension",    total_suspension },
            {             "dependency_wait",   c.dependency_wait },
            {               "io_suspension",     c.io_suspension },
            {                  "unobserved",          unobserved },
            { "all_core_suspension_overlap", all_core_suspension },
        });
    }

    return nlohmann::json{
        {                       "unit",        "cpu_cycles" },
        {               "total_cycles",        total_cycles },
        {                 "core_count",        cores.size() },
        { "all_core_suspension_cycles", all_core_suspension },
        {                      "cores", std::move(per_core) },
    };
}

#endif // DETAILED_STATS

void initialize(int argc, char ** argv, SimulationContext & ctx) {
    ctx.timing.start = std::chrono::steady_clock::now();

    auto parser = common::ArgParser(common::ParamDesc<std::string>("--trace-dir", "./trace"),
                                    common::ParamDesc<std::string>("--out-dir", "./gipsim-out"),
                                    common::ParamDesc<std::string>("--hw-specs", "./hw_specs.json"),
                                    common::ParamDesc<uint32_t>("--num-threads", 1));
    auto parsed_args = parser.parse(argc - 1, argv + 1);

    const auto trace_dir = parsed_args.at("--trace-dir").get<std::string>();
    ctx.out_dir = parsed_args.at("--out-dir").get<std::string>();
    const auto hw_specs_path = parsed_args.at("--hw-specs").get<std::string>();
    ctx.num_threads = std::max(parsed_args.at("--num-threads").get<uint32_t>(), uint32_t{ 1 });

    {
        auto ifs = std::ifstream(hw_specs_path);
        if (!ifs.is_open()) { logger.fatal("cannot open file: {}", hw_specs_path); }
        ctx.hw_specs = nlohmann::json::parse(ifs);
    }

    ctx.timing.trace_mapping_start = std::chrono::steady_clock::now();
    ctx.trace_reader.emplace(trace_dir);
    ctx.timing.trace_mapping_end = std::chrono::steady_clock::now();

    const auto & trace_reader = *ctx.trace_reader;
    const auto core_count = trace_reader.per_core_trace.size();

    struct TaskRange {
        uint32_t core_idx;
        size_t start_idx;
        size_t end_idx;
    };

    ctx.segments.assign(core_count, {});
    // checkpoint index -> per-core index of the following segment; the preceding segment has index - 1
    auto per_core_segment_idx_map = std::vector<std::vector<size_t>>(core_count);
    auto task_ranges = std::vector<TaskRange>();

    // Construct segments at dependency checkpoints, with additional splits at task boundaries.
    for (const auto & [core_idx, core_trace] : trace_reader.per_core_trace | std::views::enumerate) {
        auto & core_segments = ctx.segments[core_idx];
        const auto checkpoints = std::span(core_trace.dependency_checkpoint.begin(), core_trace.dependency_checkpoint.size());
        auto & segment_idx_map = per_core_segment_idx_map[core_idx];
        segment_idx_map.assign(checkpoints.size(), 0);
        if (core_trace.instr.size() == 0) { continue; }

        size_t task_start_idx = 0;
        size_t task_end_instr_idx = task_instr_count;
        auto append_task_range = [&]() {
            task_ranges.push_back({ static_cast<uint32_t>(core_idx), task_start_idx, core_segments.size() });
            task_start_idx = core_segments.size();
            task_end_instr_idx += task_instr_count;
        };

        for (size_t cp_idx = 0; cp_idx + 1 < checkpoints.size(); ++cp_idx) {
            auto start = to_checkpoint(checkpoints[cp_idx]);
            const auto end = to_checkpoint(checkpoints[cp_idx + 1]);
            while (task_end_instr_idx < end.idx.instr) {
                const auto & period_cp = core_trace.periodic_checkpoint[task_end_instr_idx / period_instr_count];
                core_segments.push_back({ .start = start, .end = period_cp });
                start = period_cp;
                append_task_range();
            }

            // Retain zero-length segments between coincident checkpoints to preserve dependency endpoints.
            core_segments.push_back({ .start = start, .end = end });
            segment_idx_map[cp_idx + 1] = core_segments.size();
            if (end.idx.instr == task_end_instr_idx && end.idx.instr < core_trace.instr.size()) { append_task_range(); }
        }
        if (task_start_idx != core_segments.size()) { append_task_range(); }
    }

    // Link each cross-core acquire segment to its producer release segment and attach its sync eviction window.
    size_t sync_evict_events = 0;
    for (const auto & [core_idx, core_trace] : trace_reader.per_core_trace | std::views::enumerate) {
        if (core_trace.instr.size() == 0) { continue; }
        std::vector<trace::PeriodicCheckpoint> seen(core_count, trace::PeriodicCheckpoint{});
        for (size_t cp_idx = 0; cp_idx + 1 < core_trace.dependency_checkpoint.size(); ++cp_idx) {
            const auto & from = core_trace.dependency_checkpoint[cp_idx].from;
            if (!from.valid || from.core_idx == core_idx) { continue; }

            auto & segment = ctx.segments[core_idx][per_core_segment_idx_map[core_idx][cp_idx]];
            const auto producer = static_cast<uint32_t>(from.core_idx);
            const auto & source_segment_idx_map = per_core_segment_idx_map[producer];
            const auto source_end_idx = source_segment_idx_map[from.checkpoint_idx];
            if (source_end_idx != source_segment_idx_map.front()) { segment.dependency = &ctx.segments[producer][source_end_idx - 1]; }

            const auto & source_trace = trace_reader.per_core_trace[producer];
            const auto & end = source_trace.dependency_checkpoint[from.checkpoint_idx];
            if (end.idx.instr <= seen[producer].idx.instr) { continue; }

            const auto window_begin = end.idx.instr > warmup_instr_count ? end.idx.instr - warmup_instr_count : uint64_t{ 0 };
            const auto first_instr = std::max(window_begin, seen[producer].idx.instr);
            const auto & periodic_cp = source_trace.periodic_checkpoint[first_instr / period_instr_count];
            const auto start_cp = (seen[producer].idx.instr > periodic_cp.idx.instr) ? seen[producer] : periodic_cp;
            seen[producer] = to_checkpoint(end);

            if (start_cp.idx.mem_acc < end.idx.mem_acc) {
                segment.evict_window = {
                    .producer = producer,
                    .start_instr = start_cp.idx.instr,
                    .start_mem_acc = start_cp.idx.mem_acc,
                    .first_instr = first_instr,
                    .end_instr = end.idx.instr,
                };
                ++sync_evict_events;
            }
        }
    }

    // Precompute per-segment memory participation and validate DAG acyclicity.
    estimate_memory_participation(ctx.segments);

    if (sync_evict_events != 0) { ctx.ir_layouts = build_ir_store_layouts(trace_reader.ir_span); }
    std::println("Sync invalidation: warmup={} instructions, events={}, checkpoint windows", warmup_instr_count, sync_evict_events);

    // Build simulation tasks; the first task has no warmup, subsequent tasks warm up the preceding 10000 instructions.
    ctx.tasks.clear();
    ctx.tasks.reserve(task_ranges.size());
    for (const auto & range : task_ranges) {
        auto & core_segments = ctx.segments[range.core_idx];
        const auto task_start_instr_idx = core_segments[range.start_idx].start.idx.instr;
        auto warmup_start = trace::PeriodicCheckpoint{};
        if (task_start_instr_idx > warmup_instr_count) {
            const auto & periodic_cps = trace_reader.per_core_trace[range.core_idx].periodic_checkpoint;
            warmup_start = periodic_cps[(task_start_instr_idx - warmup_instr_count) / period_instr_count];
        }
        ctx.tasks.push_back({
            .core_idx = range.core_idx,
            .warmup_start = warmup_start,
            .segments = std::span(core_segments).subspan(range.start_idx, range.end_idx - range.start_idx),
        });
    }

    interface::SimulationUnit<gipsim::Trace>::init(ctx.hw_specs);
#if DETAILED_STATS
    interface::StatsCollector::init(ctx.hw_specs);
#endif
}

void simulate(SimulationContext & ctx) {
    const auto & trace_reader = *ctx.trace_reader;
    const auto task_count = ctx.tasks.size();
    auto processed_task_count = std::atomic_size_t{ 0 };
    const auto unit_ids = std::views::iota(size_t{ 0 }, trace_reader.per_core_trace.size())
                          | std::views::transform([](size_t core_idx) { return std::format("{}", core_idx); }) | std::ranges::to<std::vector>();

    std::vector<unsigned> worker_cpus;
    if (ctx.num_threads > 1) {
        cpu_set_t allowed;
        if (sched_getaffinity(0, sizeof(allowed), &allowed) == 0) {
            for (unsigned cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
                if (CPU_ISSET(cpu, &allowed)) { worker_cpus.push_back(cpu); }
            }
        }
    }

    auto simulate_worker = [&](size_t worker) {
        // Pin each worker once on entry while respecting the process CPU affinity mask.
        if (!worker_cpus.empty()) {
            cpu_set_t allowed;
            CPU_ZERO(&allowed);
            CPU_SET(worker_cpus[worker % worker_cpus.size()], &allowed);
            if (pthread_setaffinity_np(pthread_self(), sizeof(allowed), &allowed) != 0) { LOG_WARNING("Cannot bind simulation worker {} to its CPU", worker); }
        }

        std::optional<interface::SimulationUnit<gipsim::Trace>> simulation_unit;
        std::vector<uint64_t> evict_lines;

        for (auto task_idx = processed_task_count.fetch_add(1, std::memory_order_relaxed); task_idx < task_count;
             task_idx = processed_task_count.fetch_add(1, std::memory_order_relaxed)) {
            auto & task = ctx.tasks[task_idx];

            const auto & unit_id = unit_ids[task.core_idx];
            if (!simulation_unit || simulation_unit->id() != unit_id) {
                simulation_unit.reset();
                simulation_unit.emplace(interface::SimulationUnit<gipsim::Trace>::create(unit_id));
            }

            const auto & core_trace = trace_reader.per_core_trace[task.core_idx];
            const auto & first_seg = task.segments.front();
            if (first_seg.start.idx.instr > task.warmup_start.idx.instr) {
                auto warmup_trace = gipsim::Trace(task.warmup_start, first_seg.start, core_trace, trace_reader.ir_span, first_seg.memory_participation);
                simulation_unit->warmup(warmup_trace);
            }

            for (auto & segment : task.segments) {
                std::string_view evict_from;
                std::span<const uint64_t> seg_evict_lines;
                if (segment.evict_window.valid()) {
                    seg_evict_lines = collect_sync_invalidation_lines(ctx.ir_layouts, trace_reader, segment.evict_window, evict_lines);
                    evict_from = unit_ids[segment.evict_window.producer];
                }
                auto trace =
                    gipsim::Trace(segment.start, segment.end, core_trace, trace_reader.ir_span, segment.memory_participation, evict_from, seg_evict_lines);
#if DETAILED_STATS
                auto res = simulation_unit->simulate(trace);
                segment.elapsed_cycles = res.cycles.commit + res.cycles.rob_empty + res.cycles.execution + res.cycles.suspension;
                segment.result = std::move(res);
#else
                segment.elapsed_cycles = simulation_unit->simulate(trace);
#endif
            }
        }
    };

    ctx.timing.parallel_start = std::chrono::steady_clock::now();
    {
        auto simulation_threads = std::vector<std::jthread>();
        simulation_threads.reserve(ctx.num_threads);
        for (uint32_t i = 0; i < ctx.num_threads; ++i) { simulation_threads.emplace_back(simulate_worker, i); }
    }
    ctx.timing.parallel_end = std::chrono::steady_clock::now();
}

void finalize(SimulationContext & ctx) {
    // Compute critical path across segments using multi-round topological advancement.
    auto iters = ctx.segments | std::views::transform([](std::vector<TraceSegment> & per_core) { return per_core.begin(); }) | std::ranges::to<std::vector>();
    auto queues_with_iters = std::views::zip(ctx.segments, iters);

    common::cycle_t cycles = 0;
#if DETAILED_STATS
    auto core_breakdowns = std::vector<CoreBreakdown>(ctx.segments.size());
#endif

    bool has_pending = true;
    while (has_pending) {
        has_pending = false;
        for (auto && [queue, iter] : queues_with_iters) {
            while (iter != queue.end()) {
                auto & current_segment = *iter;
                const auto * dependency = current_segment.dependency;
                if (dependency != nullptr && dependency->final_cycles == std::numeric_limits<common::cycle_t>::max()) {
                    has_pending = true;
                    break;
                }

                const auto prev_end = (iter == queue.begin()) ? common::cycle_t{ 0 } : (iter - 1)->final_cycles;
                const auto dep_end = (dependency == nullptr) ? common::cycle_t{ 0 } : dependency->final_cycles;
                const auto start_time = std::max(prev_end, dep_end);
                current_segment.final_cycles = start_time + current_segment.elapsed_cycles;

#if DETAILED_STATS
                auto & core = core_breakdowns[static_cast<size_t>(&queue - ctx.segments.data())];
                const auto & res = current_segment.result;
                core.commit += res.cycles.commit;
                core.rob_empty += res.cycles.rob_empty;
                core.execution += res.cycles.execution;
                core.suspension += res.cycles.suspension;
                core.dependency_wait += start_time - prev_end;
                core.covered += current_segment.elapsed_cycles;
                core.append_interval(prev_end, start_time);
                for (const auto & iv : res.suspension_intervals) {
                    core.io_suspension += iv.end - iv.begin;
                    core.append_interval(start_time + iv.begin, start_time + iv.end);
                }
#endif

                cycles = std::max(cycles, current_segment.final_cycles);
                ++iter;
            }
        }
    }

    ctx.total_cycles = cycles;
    ctx.timing.critical_path_end = std::chrono::steady_clock::now();
    ctx.timing.statistics_end = ctx.timing.critical_path_end;

#if DETAILED_STATS
    {
        auto detailed_stats = nlohmann::json::object();
        detailed_stats["cycle_breakdown"] = build_cycle_breakdown_json(core_breakdowns, cycles);
        for (const auto & [component_name, stats_ptr] : interface::StatsCollector::stats_map()) { detailed_stats[component_name] = stats_ptr->dump_json(); }

        const auto out_path = std::filesystem::path(ctx.out_dir);
        std::filesystem::create_directories(out_path);
        const auto stats_path = out_path / "detailed_stats.json";
        auto ofs = std::ofstream(stats_path);
        if (!ofs.is_open()) { logger.fatal("cannot open file: {}", stats_path.string()); }
        ofs << detailed_stats.dump(4) << '\n';
        ofs.close();
        if (!ofs) { logger.fatal("cannot write file: {}", stats_path.string()); }
        ctx.timing.statistics_end = std::chrono::steady_clock::now();
    }
#endif

    // Release passive simulation data structures before tearing down trace mappings.
    ctx.tasks.clear();
    ctx.tasks.shrink_to_fit();
    ctx.segments.clear();
    ctx.segments.shrink_to_fit();
    ctx.ir_layouts.clear();
    ctx.ir_layouts.shrink_to_fit();
    ctx.hw_specs = {};
    ctx.timing.simulation_cleanup_end = std::chrono::steady_clock::now();

    if (ctx.trace_reader) {
        ctx.trace_reader->parallel_cleanup_pages(ctx.num_threads);
        ctx.trace_reader.reset();
    }
    ctx.timing.trace_cleanup_end = std::chrono::steady_clock::now();
    ctx.timing.end = ctx.timing.trace_cleanup_end;

    using Milliseconds = std::chrono::duration<double, std::milli>;
    const auto & t = ctx.timing;
    std::println(std::cout, "Startup Time: {:.3f} ms", Milliseconds(t.parallel_start - t.start).count());
    std::println(std::cout, "Parallel Trace Processing Time: {:.3f} ms", Milliseconds(t.parallel_end - t.parallel_start).count());
    std::println(std::cout, "Post-processing Time: {:.3f} ms", Milliseconds(t.end - t.parallel_end).count());
    std::println(std::cout, "Simulated cycles: {}", ctx.total_cycles);
    std::println(std::cout,
                 "Startup Breakdown (ms): arguments/config={:.6f}, trace-mapping={:.6f}, task/model-setup={:.6f}",
                 Milliseconds(t.trace_mapping_start - t.start).count(),
                 Milliseconds(t.trace_mapping_end - t.trace_mapping_start).count(),
                 Milliseconds(t.parallel_start - t.trace_mapping_end).count());
    std::println(std::cout,
                 "Post-processing Breakdown (ms): critical-path={:.6f}, statistics={:.6f}, simulation-cleanup={:.6f}, trace-unmapping={:.6f}",
                 Milliseconds(t.critical_path_end - t.parallel_end).count(),
                 Milliseconds(t.statistics_end - t.critical_path_end).count(),
                 Milliseconds(t.simulation_cleanup_end - t.statistics_end).count(),
                 Milliseconds(t.trace_cleanup_end - t.simulation_cleanup_end).count());
}

} // namespace

int main(int argc, char ** argv) {
    SimulationContext ctx;
    initialize(argc, argv, ctx);
    simulate(ctx);
    finalize(ctx);
}
