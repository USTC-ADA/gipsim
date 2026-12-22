# GIPSim

**English** | [简体中文](README.zh-CN.md)

**GIPSim** (v1.0.0) is a high-performance, modular, trace-driven cycle-level microarchitectural simulator written in modern **C++23**. It models out-of-order superscalar processors, multi-level memory and translation hierarchies, hardware prefetchers, DRAM timing, and uncacheable/MMIO interconnects for both **single-core** and **multi-core** target systems.

By combining a compact **ISA-decoupled micro-op IR dictionary**, **zero-copy multi-stream memory-mapped traces**, and **dependency-DAG-based parallel segment simulation**, GIPSim achieves high parallel simulation throughput while preserving cross-core synchronization ordering, coherence invalidation effects, and shared memory contention fidelity.

---

## Table of Contents

1. [Key Features](#key-features)
2. [Repository Structure](#repository-structure)
3. [Design Framework](#design-framework)
   - [Declarative Component Factory & Topology Wiring](#1-declarative-component-factory--topology-wiring)
   - [ISA-Decoupled IR & Multi-Stream Zero-Copy Trace](#2-isa-decoupled-ir--multi-stream-zero-copy-trace)
   - [Compile-Time Dual-Mode Execution & Statistics](#3-compile-time-dual-mode-execution--statistics)
4. [Simulation Scheduling](#simulation-scheduling)
   - [Three-Phase Execution Pipeline](#1-three-phase-execution-pipeline)
   - [Checkpoint-Guided Segmentation & Task Partitioning](#2-checkpoint-guided-segmentation--task-partitioning)
   - [Cross-Core Dependency DAG, Coherence Windows & Participation Estimation](#3-cross-core-dependency-dag-coherence-windows--participation-estimation)
   - [Lock-Free Multi-Threaded Worker Scheduling](#4-lock-free-multi-threaded-worker-scheduling)
   - [Topological Critical-Path Resolution & Cycle Breakdown](#5-topological-critical-path-resolution--cycle-breakdown)
5. [Module Implementations](#module-implementations)
   - [Root Orchestrators (`SingleCoreRoot`, `MultiCoreRoot`)](#1-root-orchestrators-singlecoreroot-multicoreroot)
   - [Out-of-Order Superscalar Core (`O3`)](#2-out-of-order-superscalar-core-o3)
   - [Branch Predictor (`TournamentPredictor`)](#3-branch-predictor-tournamentpredictor)
   - [Memory Management Unit (`LruTlb`, `PageWalker`)](#4-memory-management-unit-lrutlb-pagewalker)
   - [Cache Hierarchy & Prefetcher (`LruCache`, `StridePrefetcher`)](#5-cache-hierarchy--prefetcher-lrucache-strideprefetcher)
   - [Main Memory (`Dram`)](#6-main-memory-dram)
   - [Uncacheable & MMIO Subsystem (`Interconnect`, `MemoryAdapter`, `SimpleDevice`)](#7-uncacheable--mmio-subsystem-interconnect-memoryadapter-simpledevice)
   - [Module Reference Summary](#8-module-reference-summary)
6. [Build & Usage](#build--usage)
   - [Prerequisites & Compilation](#prerequisites--compilation)
   - [Profile-Guided Optimization (PGO)](#profile-guided-optimization-pgo)
   - [Command-Line Options](#command-line-options)
   - [Hardware Specification (`hw_specs.json`)](#hardware-specification-hw_specsjson)
   - [Simulation Output](#simulation-output)
7. [License](#license)

---

## Key Features

- **ISA-Agnostic Micro-Op IR**: Decodes target instructions offline into static `trace::MicroOp` templates carrying register dependencies, intra-instruction micro-op DAG edges, execution `op_class`, cache maintenance flags, and serialization/barrier semantics—supporting diverse architectures (e.g., x86, ARM, RISC-V) under one timing engine.
- **Parallel Multi-Core & Multi-Segment Execution**: Splits long execution traces along synchronization and periodic checkpoints into `~1,000,000`-instruction tasks with `10,000`-instruction microarchitectural warmups, executing independent tasks concurrently across pinned worker threads without runtime lock contention.
- **Lightweight Cross-Core Coherence & Contention Modeling**: Replays producer store-invalidation windows across private/shared cache hierarchies (with shared-level remote snoop-fill tracking) upon cross-core acquire boundaries, and scales shared DRAM queueing delay via sweep-line concurrency estimation and an M/D/1 queueing approximation.
- **JSON-Driven Modular Topology**: Hardware components implement clean domain interfaces (`Root`, `Cpu`, `BranchPredictor`, `Mmu`, `Memory`, `Cache`, `Prefetcher`, `Mmio`) and are instantiated and wired dynamically from `hw_specs.json`.
- **Zero-Overhead Fast Mode & Rich Detailed Mode**: Builds two specialized binaries from a single source tree—`gipsim.fast` (LTO/PGO-optimized pure cycle simulation) and `gipsim.detailed` (full component statistics and cycle attribution exported to `detailed_stats.json`).

---

## Repository Structure

```text
gipsim/
├── CMakeLists.txt                          # CMake build definition (gipsim.fast & gipsim.detailed)
├── LICENSE                                 # GNU General Public License v2.0
├── format.sh                               # clang-format & cmake-format helper script
├── src/
│   └── gipsim.cpp                          # Entry point, DAG builder, task scheduler & post-processor
└── include/
    ├── common/                             # Infrastructure utilities
    │   ├── argument_parser.hpp             # Type-safe CLI parser backed by nlohmann::json
    │   ├── circular_queue.hpp              # Fixed-capacity ring buffer (used by O3 ROB)
    │   ├── enum.hpp                        # Compact strongly-typed integer enum wrapper
    │   ├── file.hpp                        # mmap FileReader & chunked FileWriter
    │   ├── log.hpp                         # ANSI-formatted compile-time threshold logger
    │   ├── moment_accumulator.hpp          # Raw/central moment accumulator (Kahan-compensated FP)
    │   ├── pointer.hpp                     # Byte-offset casting & alignment helpers
    │   └── types.hpp                       # cycle_t and integer/cycle user-defined literals
    ├── trace/                              # Binary trace record layouts
    │   ├── common.hpp                      # Compact 64-bit PageInfo (base, page shift, global bit)
    │   ├── instr.hpp                       # Instruction records & sparse page/PTW update streams
    │   ├── ir.hpp                          # Variable-length MicroOp IR node layout
    │   ├── branch.hpp                      # Branch target physical address stream
    │   ├── memory_access.hpp               # Packed AccessInfo, PTW index & cross-page streams
    │   ├── mmu.hpp                         # PTWPath dictionary & MMUEvent invalidation stream
    │   └── checkpoint.hpp                  # PeriodicCheckpoint & cross-core DependencyCheckpoint
    ├── input/
    │   └── trace_reader.hpp                # Multi-stream mmap loader, IR relocator & parallel munmap helper
    ├── gipsim/
    │   └── trace.hpp                       # Event-horizon segment Trace view satisfying trace_like
    ├── interface/                          # Core simulation framework abstractions
    │   ├── module.hpp                      # Module base class, factory registry & Root<Trace>
    │   ├── simulation_unit.hpp             # Per-core component graph container (warmup / simulate)
    │   ├── simulation_result.hpp           # Mode-dependent result (cycle_t vs. breakdown + intervals)
    │   ├── stats.hpp                       # Polymorphic Stats interface & factory registry
    │   ├── stats_collector.hpp             # Thread-safe per-component statistics aggregator
    │   └── trace.hpp                       # C++23 trace_like concept & metadata structs
    └── modules/                            # Microarchitectural timing models
        ├── root/                           # SingleCoreRoot & MultiCoreRoot
        ├── cpu/                            # Cpu interface & O3 superscalar core model
        ├── branch_predictor/               # BranchPredictor interface & TournamentPredictor
        ├── prefetcher/                     # Prefetcher interface & StridePrefetcher
        ├── mmu/                            # Mmu interface, TranslationCache, LruTlb & PageWalker
        ├── memory/                         # Memory/Cache interfaces, LruCache & Dram
        └── mmio/                           # Mmio interface, Interconnect, MemoryAdapter & SimpleDevice
```

---

## Design Framework

GIPSim's architecture separates **framework orchestration** (`interface/`, `src/gipsim.cpp`), **trace representation** (`trace/`, `input/`, `gipsim/`), and **hardware timing models** (`modules/`) into three orthogonal layers.

```mermaid
flowchart TB
    subgraph TraceLayer["Trace & Input Layer"]
        TR["input::TraceReader (mmap streams + relocated IR)"]
        GT["gipsim::Trace (Segment View, satisfies interface::trace_like)"]
        TR --> GT
    end

    subgraph FrameworkLayer["Framework & Registry Layer"]
        HW["hw_specs.json (specs + simulation_units)"]
        REG["USE_MODULE Registry (Module::create / Stats::create)"]
        SU["interface::SimulationUnit (Thread-Local Instance)"]
        SC["interface::StatsCollector (DETAILED_STATS=1)"]
        HW --> SU
        REG --> SU
        SU -.-> SC
    end

    subgraph ModuleLayer["Hardware Module Graph (per SimulationUnit)"]
        ROOT["Root (SingleCoreRoot / MultiCoreRoot)"]
        CPU["Cpu (O3)"]
        BP["BranchPredictor (TournamentPredictor)"]
        IMMU["IMMU (LruTlb -> ... -> PageWalker)"]
        DMMU["DMMU (LruTlb -> ... -> PageWalker)"]
        IC["ICache (LruCache)"]
        DC["DCache (LruCache + StridePrefetcher)"]
        LLC["L2 / L3 Cache (LruCache)"]
        DRAM["Main Memory (Dram)"]
        MMIO["MMIO Router (Interconnect -> SimpleDevice / MemoryAdapter)"]

        ROOT -->|"cpu"| CPU
        ROOT -.->|"evict_by / default_evict_target"| LLC
        CPU -->|"branch_predictor"| BP
        CPU -->|"immu"| IMMU
        CPU -->|"dmmu"| DMMU
        CPU -->|"icache"| IC
        CPU -->|"dcache"| DC
        CPU -->|"mmio"| MMIO
        IMMU -.->|"walk_memory"| DC
        DMMU -.->|"walk_memory"| DC
        IC -->|"lower_memory"| LLC
        DC -->|"lower_memory"| LLC
        LLC -->|"lower_memory"| DRAM
        MMIO -.->|"MemoryAdapter"| DRAM
    end

    GT --> SU
    SU --> ROOT
```

### 1. Declarative Component Factory & Topology Wiring

- **`interface::Module` & `USE_MODULE` Registration**: Every concrete timing component inherits from `interface::Module` (via a domain interface such as `Cpu`, `Cache`, `Mmu`, or `Mmio`) and is registered in `src/gipsim.cpp` with `USE_MODULE("ClassName", ModuleImpl, StatsImpl)`. C++23 `concepts` enforce at compile time that every registered module is constructible from `(const nlohmann::json & spec_configs, std::string component_name)`.
- **`interface::SimulationUnit<Trace>`**: Acts as an isolated hardware instance container corresponding to one simulated core/unit ID (`"0"`, `"1"`, ...). Calling `SimulationUnit::create(unit_id)` performs a two-pass assembly from `hw_specs.json`:
  1. **Instantiation Pass**: Creates each component listed in `simulation_units[unit_id].components` by looking up its `spec_name` in `specs` and invoking `Module::create(class_name, spec_configs, component_name)`.
  2. **Connection Pass**: Iterates over each component's `subcomponents` dictionary (`port_name -> target_component_name`) and calls `Module::connect(port_name, target_ptr)`, dynamically verifying interface compatibility via `dynamic_cast`.
- **Thread-Private Isolation**: Each worker thread instantiates its own `SimulationUnit` copy. Because module graphs share no mutable state across worker threads during segment execution, simulation runs completely lock-free.

### 2. ISA-Decoupled IR & Multi-Stream Zero-Copy Trace

- **C++23 `interface::trace_like` Concept**: Timing models consume traces exclusively through the `trace_like` concept (`peek_micro_op()`, `pop_micro_op()`, `peek_instr()`, `peek_instr_cross_page()`, `pop_mmu_event()`, `pop_br_target()`, `pop_mem_access()`, etc.), eliminating virtual call overhead on the hot instruction fetch loop.
- **In-Place Relocated Static IR (`trace/ir.hpp`, `input/trace_reader.hpp`)**:
  - `{trace_dir}/ir` stores unique decoded instruction templates. Upon opening, `TraceReader` maps the file with `MAP_PRIVATE` (`PROT_READ | PROT_WRITE`) and rewrites the leading offset table in-place into direct `const trace::MicroOp *` pointers (`ir_span`).
  - Each `trace::MicroOp` has a compact 6-byte header (`op_class`, `Type`, `CacheMaintFlags`, pipeline `Flags`, and 3 byte-end offsets) followed inline by variable-length `src_regs`, `dest_regs`, and intra-instruction `successors` arrays. Multi-uop instructions form contiguous chains terminated by `flags.is_final`.
- **Columnar Multi-Stream Per-Core Traces**:
  - For each core `{trace_dir}/{core_idx}/`, `TraceReader` maps 12 binary streams (`MADV_SEQUENTIAL`) inside a 256-byte-aligned `PerCoreTrace` structure to prevent false sharing:
    - **Instruction & Sparse Page Metadata**: `instr` (16B `trace::Instr`: physical PC, `uops_idx`, byte size, `BranchKind`), while virtual page changes (`instr_vpage_update`), PTW path index changes (`instr_ptw_update`), and cross-page instruction fetches (`instr_cross_extra_ptw`) are stored only when transitions occur.
    - **Memory Access & Translation**: `access_info` (16B `trace::AccessInfo` bit-packing 64-bit physical address, 4K-aligned virtual page base, 6-bit page shift, global flag, and log2 access width), `ptw` (4B `ptw_path_idx`), and sparse `cross_extra_ptw` for page-crossing accesses.
    - **MMU & Control Flow**: `ptw_path` (per-core dictionary of 48B `PTWPath` entries holding up to 5 physical PTE addresses), `mmu_event` (16B TLB invalidation events), and `br_target` (8B branch target physical PCs).
    - **Checkpoints**: `periodic_checkpoint` (recorded every `1,000` instructions with `{instr, mem_acc, br_target}` stream indices) and `dependency_checkpoint` (32B records encoding synchronization boundaries and cross-core producer links `from: {valid, core_idx, checkpoint_idx}`).
- **Event-Horizon Stream Cursor (`gipsim::Trace`)**:
  - Constructs a zero-copy slice `[start, end)` over `PerCoreTrace`, binary-searching sparse streams (`lower_bound` / `upper_bound`) once at segment entry.
  - Maintains `next_instr_event_ = min(instr_cross, next_vpage, next_ptw_update)` so advancing through normal instructions requires only a single integer comparison (`instr_idx_ == next_instr_event_`) and reconstructs virtual addresses arithmetically from `(v_page_base & ~offset_mask) | (p_addr & offset_mask)`.
- **Parallel Memory Unmapping**: At teardown, `TraceReader::parallel_cleanup_pages()` slices all mapped files into `256 MiB` chunks and issues `madvise(..., MADV_DONTNEED)` across up to 32 threads concurrently, reducing final sequential `munmap()` overhead to empty VMA/page-table cleanup.

### 3. Compile-Time Dual-Mode Execution & Statistics

Controlled by the `DETAILED_STATS` preprocessor macro:
- **Fast Mode (`gipsim.fast`, `DETAILED_STATS=0`)**:
  - `interface::SimulationResult` aliases `common::cycle_t`.
  - Strips all `Stats` members, `MomentAccumulator` updates, virtual `stats()`/`reset_stats()` methods, and `CycleBreakdownTracker` logic.
  - Compiles `O3` with simplified port-group saturation accounting and compact 128-byte (exact 2 cache lines) `RobSlot` entries, with Link-Time Optimization (LTO) enabled by default.
- **Detailed Mode (`gipsim.detailed`, `DETAILED_STATS=1`)**:
  - `interface::SimulationResult` carries per-segment `{commit, rob_empty, execution, suspension}` cycle counts and relative `suspension_intervals`.
  - Activates per-module `Stats` classes built on `common::MomentAccumulator<MaxOrder, T>` (supporting exact integer raw moments or Kahan-compensated floating-point moments for count, mean, variance, skewness, and kurtosis).
  - Aggregates per-segment statistics into `interface::StatsCollector` (merging by `component_name` under a mutex only at segment boundaries, while discarding warmup statistics).

---

## Simulation Scheduling

GIPSim executes traces through a three-stage pipeline in `src/gipsim.cpp`: **`initialize` → `simulate` → `finalize`**.

```mermaid
flowchart LR
    subgraph Init["1. Initialize"]
        A1["Parse CLI + hw_specs.json"] --> A2["mmap IR + Per-Core Streams"]
        A2 --> A3["Split Segments at Dependency + 1M-Instr Periodic Checkpoints"]
        A3 --> A4["Link Cross-Core Acquire-Release DAG + SyncEvictWindows"]
        A4 --> A5["Sweep-Line Memory Participation + Build SimTasks (10K Warmup)"]
    end

    subgraph Sim["2. Parallel Simulate"]
        B1["Atomic SimTask Queue"] --> B2["Pinned Worker 0 (Thread-Local SimulationUnit)"]
        B1 --> B3["Pinned Worker 1 (Thread-Local SimulationUnit)"]
        B1 --> B4["Pinned Worker N (Thread-Local SimulationUnit)"]
    end

    subgraph Fin["3. Finalize"]
        C1["Multi-Round Topological Critical-Path Resolution"] --> C2["Global Cycle Breakdown + detailed_stats.json"]
        C2 --> C3["Parallel madvise(MADV_DONTNEED) Cleanup"]
    end

    Init --> Sim --> Fin
```

### 1. Three-Phase Execution Pipeline

| Phase | Responsibility |
| :--- | :--- |
| **`initialize`** | Parses CLI arguments and `hw_specs.json`; memory-maps trace streams; splits traces into `TraceSegment`s and `SimTask`s; wires cross-core DAG dependencies and coherence eviction windows; precomputes DAG acyclicity and per-segment `memory_participation`; initializes `SimulationUnit` and `StatsCollector` registries. |
| **`simulate`** | Spawns `--num-threads` CPU-pinned `std::jthread` workers that dynamically claim `SimTask`s via an atomic cursor, run 10K-instruction warmups when needed, scan producer sync invalidation lines on demand, and replay segments in parallel. |
| **`finalize`** | Propagates completion timestamps through the cross-core segment DAG to compute total simulated cycles, synthesizes per-core and all-core cycle breakdowns + `detailed_stats.json` (in `gipsim.detailed`), and tears down trace mappings in parallel. |

### 2. Checkpoint-Guided Segmentation & Task Partitioning

GIPSim uses three granularity constants to balance parallelism, warmup accuracy, and synchronization precision:
- `period_instr_count = 1,000`: Interval between consecutive `PeriodicCheckpoint` records in the trace.
- `task_instr_count = 1,000,000`: Target instruction budget per parallel `SimTask`.
- `warmup_instr_count = 10,000`: Number of preceding instructions replayed before a non-initial task to warm caches, TLBs, branch predictors, and DRAM row buffers.

During segmentation, each core's instruction stream is cut at every `DependencyCheckpoint`. If the span between two dependency checkpoints crosses a `1,000,000`-instruction task boundary, GIPSim inserts an additional split at the corresponding `PeriodicCheckpoint[task_end_instr_idx / 1000]` and flushes a `SimTask` (`{core_idx, warmup_start, segments}`). Zero-length segments between coincident checkpoints are retained so dependency graph endpoints remain exact.

### 3. Cross-Core Dependency DAG, Coherence Windows & Participation Estimation

- **Acquire–Release DAG Construction**: When a core's `DependencyCheckpoint` carries a valid cross-core `from` reference (`{core_idx, checkpoint_idx}`), the consumer `TraceSegment` starting at that checkpoint sets its `dependency` pointer to the producer core's segment ending at `from.checkpoint_idx`.
- **Synchronization Store-Eviction Windows (`SyncEvictWindow`)**:
  - Along each cross-core dependency edge, GIPSim attaches a bounded producer scan window covering up to `warmup_instr_count` (`10,000`) instructions prior to the producer's release checkpoint, clipped against the latest checkpoint already observed from that producer (`seen[producer]`) so repeated synchronizations never rescan older stores.
  - Static IR templates are pre-summarized into `IrStoreLayout` records (`memory_count` and relative `stores` offsets). During parallel simulation, `collect_sync_invalidation_lines()` fast-forwards `mem_idx` from the nearest preceding checkpoint to `first_instr`, extracts all physical store addresses in `[first_instr, end_instr)` (including second-page addresses from `cross_extra_ptw` or cross-8-byte boundary addresses), and sorts/deduplicates them into `evict_lines`.
- **Sweep-Line Memory Participation Estimation (`estimate_memory_participation`)**:
  - Before timing simulation runs, GIPSim performs a topological pass over the segment DAG using instruction counts as proxy durations (`participation_start`, `participation_end`), simultaneously verifying that the trace dependency graph is acyclic.
  - A priority-queue sweep-line integrates the number of concurrently active cores over `[participation_start, participation_end)` to compute each segment's average concurrency factor `memory_participation` ($\ge 1.0$), which parameterizes shared DRAM queueing contention during parallel replay.

### 4. Lock-Free Multi-Threaded Worker Scheduling

- **CPU Affinity Pinning**: When `--num-threads > 1`, `simulate()` queries the process affinity mask (`sched_getaffinity`) and pins each worker thread (`pthread_setaffinity_np`) to a distinct allowed logical CPU (`worker_cpus[worker % worker_cpus.size()]`).
- **Dynamic Work Stealing & Stateful `SimulationUnit` Reuse**:
  - Workers fetch task indices from `std::atomic_size_t processed_task_count` (`memory_order_relaxed`). Because tasks are created in contiguous core order (`Core 0` tasks, then `Core 1` tasks, ...), a worker processing consecutive tasks of the same core **retains its live `SimulationUnit` instance** across task boundaries.
  - Even when consecutive tasks belong to the same core, any non-initial task executes `simulation_unit->warmup(warmup_trace)` over `[warmup_start, first_seg.start)` (and resets `Stats` in detailed mode) so task execution order across threads remains independent and reproducible at the task boundary.

### 5. Topological Critical-Path Resolution & Cycle Breakdown

Once all segments have independent `elapsed_cycles`, `finalize()` advances iterators across all per-core segment queues in topological rounds:

$$
\text{start\_time}(s) = \max\bigl(\text{final\_cycles}(s_{\text{prev}}),\ \text{final\_cycles}(s_{\text{dep}})\bigr), \qquad
\text{final\_cycles}(s) = \text{start\_time}(s) + \text{elapsed\_cycles}(s)
$$

$$
\text{total\_cycles} = \max_{s} \text{final\_cycles}(s)
$$

In `gipsim.detailed`:
- Cross-core synchronization stall time `dependency_wait = start_time - prev_end` is accumulated per core and recorded as a suspension interval `[prev_end, start_time)`.
- Segment-internal uncacheable/MMIO suspension intervals `[iv.begin, iv.end)` are shifted to global time `[start_time + iv.begin, start_time + iv.end)` (`io_suspension`).
- Trailing idle time after a core finishes its final segment is attributed to `unobserved = total_cycles - covered - dependency_wait`.
- A global edge-sorting sweep-line over all cores' merged suspension intervals computes `all_core_suspension_cycles`, capturing cycles where **all** simulated cores are simultaneously suspended on synchronization or I/O.

---

## Module Implementations

All 12 concrete hardware modules live under `include/modules/` and register themselves in `src/gipsim.cpp`.

### 1. Root Orchestrators (`SingleCoreRoot`, `MultiCoreRoot`)

- **`SingleCoreRoot`** (`include/modules/root/single_core_root.hpp`): Top-level `Root<Trace>` for single-core targets; delegates `simulate(trace)` directly to its connected `"cpu"` subcomponent.
- **`MultiCoreRoot`** (`include/modules/root/multi_core_root.hpp`): Top-level `Root<Trace>` for multi-core units. At the entry of every segment:
  1. Checks `trace.evict_lines()`. If non-empty, selects an eviction route matching `trace.evict_from()` (`evict_by:<producer_unit_id>`) or falls back to `default_evict_target`. Port names suffixed with `:no_snoop` set `allow_snoop = false`; otherwise `allow_snoop = true`. Invokes `target.cache->evict(evict_lines, allow_snoop)`.
  2. Updates the worker thread's active DRAM concurrency estimate via `Dram::set_memory_participation(trace.memory_participation())`.
  3. Invokes `cpu_->simulate(trace)`.

### 2. Out-of-Order Superscalar Core (`O3`)

`modules::O3<Trace>` (`include/modules/cpu/o3.hpp`) is an event-driven, cycle-level out-of-order superscalar pipeline model connecting six external ports: `"icache"`, `"dcache"`, `"immu"`, `"dmmu"`, `"mmio"`, and `"branch_predictor"`.

- **Frontend Fetch, ITLB/ICache & Branch Handling**:
  - Enforces `fetch_width` micro-ops per cycle and tracks the active fetch block (`fetch_buffer_size`, power of two). Entering a new fetch block translates virtual-to-physical PC via `immu_` and fetches the line from `icache_` (`RequestSource::INSTR_ACCESS`). When `pipelined_fetch` is enabled and sequential fallthrough or a correctly predicted branch target is known, the next block's fetch overlaps by starting one cycle earlier.
  - Handles page-crossing instructions (`peek_instr_cross_page()`), skipping redundant second-page ITLB lookups when both 4K frames belong to the same contiguous hugepage (`is_same_hugepage_`).
  - Queries `branch_predictor_->predict(...)` on `BRANCH` micro-ops. Taken branches end the current cycle's fetch group; mispredicted branches (`DIRECTION_ERROR` or `TARGET_ERROR`) stall fetch until the branch micro-op issues and resolves (`branch->result_ready_cycle + branch_mispredict_penalty_`).
  - Enforces pipeline serialization (`serialize_before`, `serialize_after`, `squash_after`) and in-band `MMUEvent` TLB shootdowns by draining all in-flight ROB entries before invalidating `immu_` (to `mmu_pou_depth_`) and `dmmu_` (`depth = -1`).
- **Rename & Dependency Graph Construction**:
  - Allocates a 64-byte-aligned `RobSlot` (128 bytes in `gipsim.fast`: hot scheduling fields in cache line 0, cold memory metadata in cache line 1) inside `CircularQueue<RobSlot>` (`rob_size`), bounded also by `load_queue_size` and `store_queue_size`.
  - **Register Dependencies**: 256-entry `RegisterDependency` table using bit-tagged 64-bit values (non-negative = ready cycle; negative = bitwise-inverted `RobSlot*` of an unissued producer). Single-consumer chains use an inline pointer in `RobSlotSuccessors` with zero heap allocation.
  - **Intra-Instruction Micro-Op Edges**: Resolved via 64-bucket `uop_dependency_buckets_` indexed by micro-op fetch sequence offsets.
  - **Memory-Dependence Prediction (`StoreSet`)**: Implements Store Sets (SSIT `pcs_` + LFST `last_`) with epoch-based periodic clearing (`store_set_clear_period`) and a 64-entry training memoization filter. Predicted dependent loads/stores link onto the unissued producer store's intrusive `memory_waiter_head` list; alias observation during `LOAD`/`STORE` execution trains PC pairs dynamically.
- **Calendar-Wheel Out-of-Order Issue & Execution**:
  - Ready micro-ops enter a 128-slot calendar wheel (`rob_ready_buckets_[cycle % 128]`). If 32 consecutive issue cycles are empty, the scheduler jumps directly to `min(earliest_ready_bucket, advance_limit)` to avoid idle cycle spinning.
  - Enforces `issue_width` and per-port structural hazards across up to 256 `OpClass` entries mapped onto named functional unit port groups (`ports` & `ops`, supporting pipelined and non-pipelined units).
  - Enforces memory barriers (`read_barrier`, `write_barrier`) and non-speculative execution (`non_speculative_issue_delay_`, waiting for all older ROB entries and pending stores to complete).
  - **Two-Stage Memory Issue (`prepare_memory_access_`)**: `LOAD` and `STORE` micro-ops first execute AGU port timing + `dmmu_` translation (handling cross-page accesses and merging `MemoryAccessFlags`) to discover whether the target physical region is `CACHEABLE` and/or `STRICT_ORDER`. If `STRICT_ORDER` is set, `check_strict_order_ready_` serializes the access at the ROB head (and drains prior stores under TSO or strict loads) before issuing to memory/MMIO.
- **LSQ, Store Buffer, Cache Maintenance & Retirement**:
  - **Cacheable Loads**: Probe the 1024-bucket hash-indexed `StoreBuffer` for the youngest older matching in-flight store (`store_buffer_forward_latency_`); on a miss, issue `dcache_->load(...)` (two parallel loads if cross-page).
  - **Cacheable Stores**: Wake register dependents at AGU completion, insert into `StoreBuffer` at translation completion (waking Store Set memory waiters immediately), and commit to `dcache_->store(...)` **at in-order retirement** (`retired_cycle_ + store_writeback_latency_`). Store Queue slots remain occupied in `store_responses_` until `dcache_->store` finishes (`release_stores_`), optionally enforcing Total Store Ordering (`needs_tso_`).
  - **Uncacheable / MMIO Accesses**: Route directly through `mmio_->load` / `mmio_->store` at issue time, honoring posted vs. non-posted `StoreResult` latencies and `STRICT_ORDER` store fences.
  - **`TRANSLATE` & `CACHE_MAINTAIN` Micro-Ops**: `TRANSLATE` performs AGU + `dmmu_` lookup; `CACHE_MAINTAIN` translates the address and invokes `dcache_cache_->maintain(...)` to `pou_depth_` (when `STOP_AT_POU` is set) or to Point of Coherency (`depth = -1`).
  - **In-Order Commit & Cycle Attribution**: Retires up to `commit_width` micro-ops per cycle after `write_latency_ + commit_latency_` (using an O(1) bit-shift ticket scheduler when `commit_width` is a power of two). In `gipsim.detailed`, `CycleBreakdownTracker` attributes every cycle of the segment across `commit`, `rob_empty` (tracking overlap with branch recovery), `execution`, and `suspension`.

### 3. Branch Predictor (`TournamentPredictor`)

`modules::TournamentPredictor` (`include/modules/branch_predictor/tournament_predictor.hpp`) models a gem5-style tournament branch predictor supporting six `BranchKind` categories:
- **Conditional Branches**: Combines a **global history predictor** (`global_history_length`, `global_counter_bits`), a PC-indexed **local history predictor** (`pc_index_width`, `local_history_length`, `local_counter_bits`), and a global-history-indexed **chooser** (`choice_counter_bits`), paired with a direct-mapped **BTB** (`btb_entries`) when predicted taken. Distinguishes `CORRECT`, `DIRECTION_ERROR`, and `TARGET_ERROR`.
- **Direct Jumps & Direct Calls**: Predicted via the BTB; calls push `fallthrough_pc` onto the circular **Return Address Stack (RAS)** (`ras_entries`).
- **Indirect Jumps & Indirect Calls**: Predicted via a 2-way set-associative **Indirect BTB (IBTB)** (`indirect_sets`) indexed by XORing shifted PC, global history, and a 3-entry recent indirect-target path history (`indirect_history_`), using 16-bit PC tags and round-robin victim replacement (calls also push `RAS`).
- **Returns**: Pop the `RAS`, falling back to a BTB lookup when the `RAS` is empty.

### 4. Memory Management Unit (`LruTlb`, `PageWalker`)

- **`_details::TranslationCache`** (`include/modules/mmu/common.hpp`): Shared set-associative LRU engine backing both TLBs and the Page-Walk Cache (PWC). Encodes page/level shift and leaf vs. partial-walk bit into 64-bit tags (supporting mixed 4K/2M/1G+ pages in a single table), accelerates repeated lookups with a 256-entry direct-mapped hint table, and enforces **fill-on-return** via a time-sorted `pending_` queue so in-flight page walks only install and evict entries once `ready_cycle` arrives.
- **`LruTlb`** (`include/modules/mmu/lru_tlb.hpp`): Composable single-level TLB (`entries`, `associativity`, `hit_latency`). Arbitrary multi-level hierarchies (e.g., split L1 ITLB / L1 DTLB → shared L2 STLB → `PageWalker`) are built by chaining `"lower_mmu"` ports. `invalidate(request, depth)` supports full or single-page flushes (honoring global-page protection unless `include_global` is set) down to `depth` levels (`depth < 0` propagates through the entire chain).
- **`PageWalker`** (`include/modules/mmu/page_walker.hpp`): Terminal `Mmu` module providing:
  - **Physical Memory Attribute Regions**: Sorted non-overlapping `[begin, end)` `regions` classifying physical addresses with `CACHEABLE` and `STRICT_ORDER` flags (defaulting to `CACHEABLE` outside configured windows).
  - **Multi-Slot Hardware Walkers & Walk Coalescing**: Schedules misses onto the earliest free slot among `walker_slots`. When `coalesce_walks` is enabled, concurrent misses to the same page overlap with an in-flight walk (up to `coalesce_width` per cycle) instead of re-walking page tables.
  - **Page-Walk Cache (PWC) & Sequential PTE Reads**: Probes `pwc_` from the lowest cached intermediate level upward (`partial_levels`, `pwc_latency`) to skip upper page-table levels, then issues sequential PTE loads (`walk_step_latency` + `walk_memory_->load(..., RequestSource::PAGE_TABLE_WALK)`) for remaining levels in `trace::PTWPath`. Setting `walk_levels = 0` enables a standalone fixed-latency (`miss_latency`) miss mode.

### 5. Cache Hierarchy & Prefetcher (`LruCache`, `StridePrefetcher`)

- **`LruCache`** (`include/modules/memory/lru_cache.hpp`): Non-blocking set-associative LRU cache (`size = (1 << index_width) * associativity * (1 << offset_width)`):
  - **Intrusive Per-Set LRU & Min-Heap MSHR Calendar**: Uses 32-byte `CacheEntry` nodes linked per set (keeping invalid slots at the tail) and models MSHR occupancy (`mshr_count`) with an O(log N) min-heap of completion timestamps. Hits to lines still in flight (`available_cycle > start_cycle`) coalesce (`COALESCED`) and complete at `max(tag_ready, available_cycle + miss_response_latency_)`.
  - **Writeback vs. Write-Through**: When `model_writeback = true`, stores mark lines dirty, dirty evictions issue `RequestSource::WRITEBACK` stores to `lower_memory`, and full-line writebacks install directly without Read-For-Ownership (RFO) reads; when `false`, stores propagate immediately to `lower_memory`.
  - **Top-Down Cache Maintenance**: `maintain(start, CLEAN | INVALIDATE, addr, depth)` writes back dirty lines on `CLEAN`, invalidates lines to the LRU tail on `INVALIDATE`, and recurses through `lower_cache_` while `depth < 0` or `depth > 1`.
  - **Bottom-Up Coherence Eviction & Remote Snoop Fills**: `connect("lower_memory", ...)` automatically registers reverse `upper_caches_` links on lower caches. When `MultiCoreRoot` invokes `evict(addresses, allow_snoop)` at a coherence point:
    - If `allow_snoop == true` (e.g., shared LLC), matching valid lines stay valid with `is_remote = true` and `is_dirty = false`; the next demand hit or prefetch pays `snoop_fill_latency_` through an MSHR (`REMOTE_HIT`) rather than missing to DRAM.
    - If `allow_snoop == false` (private upper caches), matching lines are invalidated (`invalidate_entry_`), and raw sorted addresses propagate upward to all `upper_caches_` so each level aligns addresses to its own cache-line width.
  - **Prefetcher Integration**: Triggers the optional `"prefetcher"` subcomponent on misses, coalesced in-flight hits, remote snoop hits, and first hits to prefetched lines (tracking `issued`, `useful`, `late`, and `remote_fills` statistics).
- **`StridePrefetcher`** (`include/modules/prefetcher/stride_prefetcher.hpp`): PC-indexed set-associative stride prefetcher (`entries`, `associativity`, LRU or Xorshift32 `random_replacement`) trained on `DATA_ACCESS` and `PREFETCH` requests. Uses a 3-bit confidence counter (`0..7`, initial `4`, issue threshold `4`), issuing up to `degree` line-aligned candidates after `latency` cycles while clamping predictions to the current 4 KiB physical page boundary.

### 6. Main Memory (`Dram`)

`modules::Dram` (`include/modules/memory/dram.hpp`) models an open-row single-channel DRAM controller decoding physical addresses LSB-to-MSB as `[column offset (row_size) | bank & rank | row]`:
- **Per-Bank Open-Row Timing**: Tracks open row ID, `accesses_to_open_row` (auto-closing at `max_accesses_per_row`), `ROW_HIT` / `ROW_CLOSED` / `ROW_CONFLICT` latencies, `minimum_active_time` (`tRAS`), `read_to_precharge` (`tRTP`), `write_to_precharge` (`tWR`), `activate_latency`, and `precharge_latency`.
- **Bank-Group & Channel Burst Calendar**: Enforces same-bank-group column spacing (`bank_groups_per_rank`, `bank_group_interval` / `tCCD_L`) and reserves `[cmd, cmd + burst_interval)` bus windows in a sorted interval list (`channel_intervals_`, pruned every 1,024 requests) to handle out-of-order request arrivals accurately.
- **Watermarked Writeback Buffering & Turnaround**: Buffers `RequestSource::WRITEBACK` stores up to `write_buffer_entries`, draining `write_batch_size` batches based on high/low watermarks (`write_high_thresh_perc`, `write_low_thresh_perc`) and `min_reads_per_switch`, enforcing `read_to_write` (`tRTW`) and `write_to_read` (`tWTR`) bus turnaround windows (`write_periods_`), with optional greedy bank-head write reordering (`write_head_scheduling`).
- **Statistical Multi-Core Queueing (`shared_queue`)**: When `shared_queue = true` and thread-local `memory_participation_ > 1.0`, estimates local channel/bank-group utilization $\rho$ over sliding windows of `shared_queue_entries * burst_interval` cycles and injects the incremental M/D/1 queueing waiting time $W(\rho \cdot \text{clients}) - W(\rho)$ (capped at `shared_queue_entries * service`).

### 7. Uncacheable & MMIO Subsystem (`Interconnect`, `MemoryAdapter`, `SimpleDevice`)

- **`Interconnect`** (`include/modules/mmio/interconnect.hpp`): Physical-address crossbar/bridge routing uncacheable `Mmio::load` and `Mmio::store` traffic across sorted non-overlapping `[begin, end)` windows (or `default_target`), adding per-route `request_latency` on the forward path and `response_latency` on the completion/response path.
- **`MemoryAdapter`** (`include/modules/mmio/memory_adapter.hpp`): Adapts any `Memory` module (`"memory"`, e.g., `Dram`) into an `Mmio` target for uncacheable RAM accesses (`RequestSource::DATA_ACCESS`), supporting configurable `posted_writes`.
- **`SimpleDevice`** (`include/modules/mmio/simple_device.hpp`): Fixed-latency MMIO peripheral (`latency`, `posted_writes`). When `posted_writes = true`, stores are accepted immediately at `start` (`posted_cycle = start`, `write_latency = latency_`) while still occupying store-completion tracking for ordering fences.

### 8. Module Reference Summary

| Registered `class_name` | Interface | Subcomponent Ports (`connect`) | Primary Role |
| :--- | :--- | :--- | :--- |
| `SingleCoreRoot` | `Root<Trace>` | `cpu` | Single-core simulation unit entry wrapper |
| `MultiCoreRoot` | `Root<Trace>` | `cpu`, `default_evict_target[:no_snoop]`, `evict_by:<id>[:no_snoop]` | Multi-core coherence eviction & DRAM participation setup |
| `O3` | `Cpu<Trace>` | `icache`, `dcache`, `immu`, `dmmu`, `mmio`, `branch_predictor` | Out-of-order superscalar processor pipeline |
| `TournamentPredictor` | `BranchPredictor` | *(none)* | Tournament direction predictor + BTB + RAS + IBTB |
| `LruTlb` | `Mmu` | `lower_mmu` | Composable set-associative LRU TLB level |
| `PageWalker` | `Mmu` | `walk_memory` *(when `walk_levels > 0`)* | Multi-slot PTW, PWC, walk coalescer & PMA attribute table |
| `LruCache` | `Cache` / `Memory` | `lower_memory`, `prefetcher` *(optional)* | Non-blocking MSHR cache with maintenance & snoop eviction |
| `StridePrefetcher` | `Prefetcher` | *(none)* | PC-indexed set-associative confidence stride prefetcher |
| `Dram` | `Memory` | *(none)* | Open-row bank/bank-group DRAM with write buffer & M/D/1 queue |
| `Interconnect` | `Mmio` | `<target>` names from `regions` & `default_target` | Address-window router for uncacheable / MMIO requests |
| `MemoryAdapter` | `Mmio` | `memory` | Exposes a `Memory` module as an uncacheable `Mmio` target |
| `SimpleDevice` | `Mmio` | *(none)* | Fixed-latency posted/non-posted MMIO peripheral |

---

## Build & Usage

### Prerequisites & Compilation

- **OS**: Linux (`mmap`, `madvise`, `pthread_setaffinity_np`, `sched_getaffinity`)
- **Compiler**: `g++-15` with full **C++23** support (configured in `CMakeLists.txt`)
- **Build System**: CMake $\ge$ 3.20
- **Dependencies**: [`nlohmann_json`](https://github.com/nlohmann/json) (discovered via `find_package(nlohmann_json REQUIRED)`)

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

This produces two executables in `build/`:
- `build/gipsim.fast`: High-speed LTO-enabled simulator outputting total simulated cycles and phase timing.
- `build/gipsim.detailed`: Detailed simulator additionally generating `<out-dir>/detailed_stats.json`.

### Profile-Guided Optimization (PGO)

`CMakeLists.txt` includes built-in two-stage PGO support for `gipsim.fast`:

```bash
# 1. Build instrumented binary
cmake -B build -DCMAKE_BUILD_TYPE=Release -DGIPSIM_FAST_PGO=GENERATE
cmake --build build --target gipsim.fast -j

# 2. Run representative training workload(s) to populate build/pgo
./build/gipsim.fast --trace-dir /path/to/trace --hw-specs /path/to/hw_specs.json --num-threads 8

# 3. Rebuild using collected profile data
cmake -B build -DCMAKE_BUILD_TYPE=Release -DGIPSIM_FAST_PGO=USE
cmake --build build --target gipsim.fast -j
```

### Command-Line Options

Both `gipsim.fast` and `gipsim.detailed` accept `--key value` or `--key=value` syntax:

| Option | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `--trace-dir` | `string` | `./trace` | Path to the input trace directory containing `ir` and per-core subdirectories `0/`, `1/`, ... |
| `--hw-specs` | `string` | `./hw_specs.json` | Path to the JSON hardware specification and topology configuration file |
| `--out-dir` | `string` | `./gipsim-out` | Output directory where `gipsim.detailed` writes `detailed_stats.json` |
| `--num-threads` | `uint32` | `1` | Number of parallel simulation worker threads (minimum effective value `1`) |

Example invocation:

```bash
./build/gipsim.detailed \
    --trace-dir ./trace \
    --hw-specs ./hw_specs.json \
    --out-dir ./gipsim-out \
    --num-threads 16
```

### Hardware Specification (`hw_specs.json`)

`hw_specs.json` consists of two top-level objects:
1. **`"specs"`**: Dictionary of named hardware parameter templates. Every entry specifies `"spec_name"`, `"class_name"`, and the parameters required by that module class.
2. **`"simulation_units"`**: Dictionary keyed by core/unit ID (`"0"`, `"1"`, ...), defining `"root_component_name"` and `"components"` (each binding a `"component_name"` to a `"spec_name"` and wiring `"subcomponents"`).

Minimal single-core structure example:

```json
{
  "specs": {
    "root_spec": { "spec_name": "root_spec", "class_name": "SingleCoreRoot" },
    "cpu_spec": {
      "spec_name": "cpu_spec",
      "class_name": "O3",
      "fetch_width": 4,
      "issue_width": 6,
      "commit_width": 4,
      "fetch_buffer_size": 64,
      "pipelined_fetch": true,
      "rob_size": 192,
      "load_queue_size": 64,
      "store_queue_size": 64,
      "rename_latency": 2,
      "rob_entry_latency": 1,
      "write_latency": 1,
      "commit_latency": 1,
      "store_buffer_forward_latency": 2,
      "store_writeback_latency": 1,
      "branch_mispredict_penalty": 8,
      "squash_to_fetch_latency": 4,
      "serialize_issue_delay": 1,
      "non_speculative_issue_delay": 1,
      "needs_tso": false,
      "pou_depth": 1,
      "mmu_pou_depth": 1,
      "store_set_entries": 1024,
      "store_set_lfst_entries": 128,
      "store_set_clear_period": 250000,
      "memory_dependency_shift": 2,
      "store_set_pc_shift": 2,
      "ports": { "alu": 3, "mem": 2, "br": 1 },
      "ops": [
        { "port": "alu", "latency": 1, "pipelined": true },
        { "port": "mem", "latency": 1, "pipelined": true },
        { "port": "br",  "latency": 1, "pipelined": true }
      ]
    }
  },
  "simulation_units": {
    "0": {
      "root_component_name": "core0.root",
      "components": [
        {
          "component_name": "core0.root",
          "spec_name": "root_spec",
          "subcomponents": { "cpu": "core0.cpu" }
        },
        {
          "component_name": "core0.cpu",
          "spec_name": "cpu_spec",
          "subcomponents": {
            "icache": "core0.icache",
            "dcache": "core0.dcache",
            "immu": "core0.itlb",
            "dmmu": "core0.dtlb",
            "mmio": "core0.mmio_bus",
            "branch_predictor": "core0.bp"
          }
        }
      ]
    }
  }
}
```

*(For multi-core configurations, replace `SingleCoreRoot` with `MultiCoreRoot`, wire `"default_evict_target"` or `"evict_by:<producer_id>"` to the coherence-boundary cache such as L2/L3, and enable `"shared_queue": true` in the `Dram` spec.)*

### Simulation Output

- **Standard Output (Both Modes)**: Reports synchronization invalidation summary, wall-clock phase latencies (`Startup Time`, `Parallel Trace Processing Time`, `Post-processing Time` with sub-step breakdowns), and `Simulated cycles`.
- **`<out-dir>/detailed_stats.json` (`gipsim.detailed` Only)**:
  - `"cycle_breakdown"`: Total simulated cycles, `all_core_suspension_cycles`, and per-core cycle attribution (`commit`, `rob_empty`, `execution`, `suspension`, `dependency_wait`, `io_suspension`, `unobserved`, `all_core_suspension_overlap`).
  - Per-component JSON entries keyed by `component_name` (e.g., IPC/CPI, port/op-class utilization, Store Buffer/Store Set counters, branch prediction accuracy by outcome and branch kind, TLB/PTW/PWC hit rates and latencies, cache hit/coalesced/remote-hit/miss outcomes by operation and `RequestSource`, prefetcher usefulness, DRAM row-buffer hit/closed/conflict latencies, and MMIO route traffic).

---

## License

This project is free software: you can redistribute it and/or modify it under the terms of the **GNU General Public License** as published by the Free Software Foundation, either **version 2 of the License, or (at your option) any later version** (`GPL-2.0-or-later`).

See [LICENSE](LICENSE) for the full license text.
