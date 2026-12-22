# GIPSim

[English](README.md) | **简体中文**

**GIPSim**（v1.0.0）是一个基于现代 **C++23** 编写的高性能、模块化、Trace 驱动的周期级微架构仿真器。它支持对**单核**与**多核**目标系统中的乱序超标量处理器核、多级缓存与地址转换（MMU/TLB/PTW）层次结构、硬件预取器、DRAM 控制器时序以及非缓存/MMIO 互连总线进行精细建模。

通过结合**与指令集解耦的静态微操作（Micro-Op）IR 字典**、**零拷贝多流内存映射（`mmap`）二进制 Trace** 以及**基于跨核依赖有向无环图（DAG）的分段并行仿真调度**，GIPSim 在保证跨核同步时序、缓存一致性失效语义与共享主存竞争精度的同时，实现了极高的多线程并行仿真吞吐率。

---

## 目录

1. [核心特性](#核心特性)
2. [项目目录结构](#项目目录结构)
3. [设计框架](#设计框架)
   - [声明式硬件工厂与拓扑连接机制](#1-声明式硬件工厂与拓扑连接机制)
   - [ISA 解耦的微操作 IR 与多流零拷贝 Trace](#2-isa-解耦的微操作-ir-与多流零拷贝-trace)
   - [编译期双模式执行与统计体系](#3-编译期双模式执行与统计体系)
4. [仿真调度](#仿真调度)
   - [三阶段执行流水线](#1-三阶段执行流水线)
   - [检查点引导的 Trace 分段与任务划分](#2-检查点引导的-trace-分段与任务划分)
   - [跨核依赖 DAG、同步失效窗口与访存参与度估计](#3-跨核依赖-dag同步失效窗口与访存参与度估计)
   - [无锁多线程工作线程调度与实例复用](#4-无锁多线程工作线程调度与实例复用)
   - [拓扑关键路径归约与全局周期分解](#5-拓扑关键路径归约与全局周期分解)
5. [模块实现](#模块实现)
   - [根协调模块（`SingleCoreRoot`、`MultiCoreRoot`）](#1-根协调模块singlecorerootmulticoreroot)
   - [乱序超标量处理器核（`O3`）](#2-乱序超标量处理器核o3)
   - [分支预测器（`TournamentPredictor`）](#3-分支预测器tournamentpredictor)
   - [内存管理单元（`LruTlb`、`PageWalker`）](#4-内存管理单元lrutlbpagewalker)
   - [缓存层次与硬件预取器（`LruCache`、`StridePrefetcher`）](#5-缓存层次与硬件预取器lrucachestrideprefetcher)
   - [主存控制器（`Dram`）](#6-主存控制器dram)
   - [非缓存与 MMIO 子系统（`Interconnect`、`MemoryAdapter`、`SimpleDevice`）](#7-非缓存与-mmio-子系统interconnectmemoryadaptersimpledevice)
   - [模块接口与端口速查表](#8-模块接口与端口速查表)
6. [编译与使用指南](#编译与使用指南)
   - [环境依赖与构建](#环境依赖与构建)
   - [基于剖析引导的优化（PGO）](#基于剖析引导的优化pgo)
   - [命令行参数](#命令行参数)
   - [硬件配置规范（`hw_specs.json`）](#硬件配置规范hw_specsjson)
   - [仿真输出说明](#仿真输出说明)
7. [开源许可证](#开源许可证)

---

## 核心特性

- **与 ISA 解耦的微操作 IR 表示**：目标指令在离线阶段解码为静态 `trace::MicroOp` 模板字典，完整编码源/目的寄存器依赖、指令内微操作依赖图、执行端口类别（`op_class`）、缓存维护标志及串行化/内存屏障属性，从而在统一时序引擎下支持多种指令集架构（如 x86、ARM、RISC-V）。
- **基于依赖 DAG 的多核分段并行仿真**：沿跨核同步检查点与周期性检查点将长指令流切分为约 `1,000,000` 条指令的并行任务（`SimTask`），并附加 `10,000` 条指令的微架构预热（Warmup），在绑定核心的工作线程间实现无锁并发执行。
- **轻量级跨核缓存一致性与访存竞争建模**：在跨核 Acquire 边界按需扫描生产者核的同步写窗口，沿私有/共享缓存层次执行自底向上的失效或远端探听填充标记（Remote Snoop-Fill）；同时利用扫描线算法在依赖 DAG 上预估并发活跃核数，驱动共享 DRAM 的 M/D/1 统计排队延迟模型。
- **JSON 驱动的模块化硬件组装**：所有微架构组件均实现清晰的领域抽象接口（`Root`、`Cpu`、`BranchPredictor`、`Mmu`、`Memory`、`Cache`、`Prefetcher`、`Mmio`），通过 `hw_specs.json` 动态实例化并拼装任意多级缓存、分离/共享 TLB 与 MMIO 路由拓扑。
- **零开销快速模式与精细统计模式双目标构建**：同一套代码编译生成 `gipsim.fast`（默认开启 LTO 并支持 PGO 的纯周期高速仿真）与 `gipsim.detailed`（完整采集各组件微架构统计与全系统周期归因，输出 `detailed_stats.json`）。

---

## 项目目录结构

```text
gipsim/
├── CMakeLists.txt                          # CMake 构建配置（同时定义 gipsim.fast 与 gipsim.detailed）
├── LICENSE                                 # GNU 通用公共许可证 v2.0 文本
├── format.sh                               # clang-format 与 cmake-format 代码格式化脚本
├── src/
│   └── gipsim.cpp                          # 程序入口、分段 DAG 构建、多线程任务调度与后处理
└── include/
    ├── common/                             # 通用基础设施
    │   ├── argument_parser.hpp             # 基于 nlohmann::json 的类型安全命令行解析器
    │   ├── circular_queue.hpp              # 固定容量环形队列（用于 O3 ROB）
    │   ├── enum.hpp                        # 紧凑强类型底层整型枚举基类
    │   ├── file.hpp                        # 基于 mmap 的 FileReader 与分块缓冲 FileWriter
    │   ├── log.hpp                         # 支持编译期阈值过滤与源码定位的彩色日志器
    │   ├── moment_accumulator.hpp          # 高阶原点矩/中心矩累加器（浮点特化支持 Kahan 补偿）
    │   ├── pointer.hpp                     # 字节偏移指针转换与对齐辅助函数
    │   └── types.hpp                       # cycle_t 类型及自定义整型/周期字面量
    ├── trace/                              # 二进制 Trace 数据结构布局
    │   ├── common.hpp                      # 64 位紧凑页信息 PageInfo（页基址、页大小移位、Global 位）
    │   ├── instr.hpp                       # 指令记录与稀疏虚页/PTW/跨页更新流结构
    │   ├── ir.hpp                          # 变长尾随数组的 MicroOp 微操作节点定义
    │   ├── branch.hpp                      # 分支实际跳转物理目标地址记录
    │   ├── memory_access.hpp               # 紧凑访存信息 AccessInfo、PTW 索引与跨页访存流
    │   ├── mmu.hpp                         # 页表遍历路径字典 PTWPath 与 TLB 失效事件 MMUEvent
    │   └── checkpoint.hpp                  # 周期性检查点 PeriodicCheckpoint 与跨核依赖检查点 DependencyCheckpoint
    ├── input/
    │   └── trace_reader.hpp                # 多流 mmap 加载器、IR 原地指针重定位与并行页面清理器
    ├── gipsim/
    │   └── trace.hpp                       # 满足 trace_like 约束的事件视界分段 Trace 视图
    ├── interface/                          # 仿真器核心抽象层
    │   ├── module.hpp                      # Module 基类、反射注册工厂宏 USE_MODULE 与 Root<Trace>
    │   ├── simulation_unit.hpp             # 单仿真单元（核）组件图容器（管理创建、连接、预热与仿真）
    │   ├── simulation_result.hpp           # 条件编译仿真结果类型（标量周期数 vs. 周期分解与挂起区间）
    │   ├── stats.hpp                       # 多态统计接口 Stats 与注册工厂
    │   ├── stats_collector.hpp             # 线程安全的跨线程组件统计汇总器
    │   └── trace.hpp                       # C++23 trace_like 概念（Concept）及指令/访存元数据结构
    └── modules/                            # 微架构硬件时序模块实现
        ├── root/                           # SingleCoreRoot 与 MultiCoreRoot
        ├── cpu/                            # Cpu 抽象接口与 O3 乱序超标量核心
        ├── branch_predictor/               # BranchPredictor 接口与 TournamentPredictor 锦标赛预测器
        ├── prefetcher/                     # Prefetcher 接口与 StridePrefetcher 步长预取器
        ├── mmu/                            # Mmu 接口、TranslationCache、LruTlb 与 PageWalker
        ├── memory/                         # Memory/Cache 接口、LruCache 与 Dram 控制器
        └── mmio/                           # Mmio 接口、Interconnect 路由、MemoryAdapter 与 SimpleDevice
```

---

## 设计框架

GIPSim 在架构上严格解耦为三层：**框架与注册层**（`interface/`、`src/gipsim.cpp`）、**Trace 表示与输入层**（`trace/`、`input/`、`gipsim/`）以及**微架构模块层**（`modules/`）。

```mermaid
flowchart TB
    subgraph TraceLayer["Trace 输入与视图层"]
        TR["input::TraceReader (多流 mmap + IR 原地重定位)"]
        GT["gipsim::Trace (分段零拷贝视图, 满足 interface::trace_like)"]
        TR --> GT
    end

    subgraph FrameworkLayer["框架与工厂注册层"]
        HW["hw_specs.json (specs 模板 + simulation_units 拓扑)"]
        REG["USE_MODULE 注册表 (Module::create / Stats::create)"]
        SU["interface::SimulationUnit (工作线程私有实例)"]
        SC["interface::StatsCollector (DETAILED_STATS=1 汇总)"]
        HW --> SU
        REG --> SU
        SU -.-> SC
    end

    subgraph ModuleLayer["硬件模块实例图 (每个 SimulationUnit 独立持有一套)"]
        ROOT["Root (SingleCoreRoot / MultiCoreRoot)"]
        CPU["Cpu (O3)"]
        BP["BranchPredictor (TournamentPredictor)"]
        IMMU["IMMU (LruTlb -> ... -> PageWalker)"]
        DMMU["DMMU (LruTlb -> ... -> PageWalker)"]
        IC["ICache (LruCache)"]
        DC["DCache (LruCache + StridePrefetcher)"]
        LLC["L2 / L3 Cache (LruCache)"]
        DRAM["主存控制器 (Dram)"]
        MMIO["MMIO 互连 (Interconnect -> SimpleDevice / MemoryAdapter)"]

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

### 1. 声明式硬件工厂与拓扑连接机制

- **`interface::Module` 与 `USE_MODULE` 注册机制**：所有硬件时序模块均继承自 `interface::Module`（通过 `Cpu`、`Cache`、`Mmu`、`Mmio` 等领域子接口），并在 `src/gipsim.cpp` 中通过宏 `USE_MODULE("ClassName", ModuleImpl, StatsImpl)` 完成静态工厂注册。借助 C++23 `concepts`，编译器在编译期校验每个模块均具备 `(const nlohmann::json & spec_configs, std::string component_name)` 构造函数签名。
- **`interface::SimulationUnit<Trace>` 组件图组装**：每个 `SimulationUnit` 对应目标系统中的一个仿真单元 ID（`"0"`, `"1"`, ...，对应 QEMU `vcpu_id`）。调用 `SimulationUnit::create(unit_id)` 时按两阶段构建硬件拓扑：
  1. **实例化阶段**：遍历 `simulation_units[unit_id].components`，根据每个组件的 `spec_name` 查找 `specs` 参数字典，调用 `Module::create(...)` 创建实例并存入哈希表。
  2. **端口连接阶段**：遍历每个组件的 `subcomponents` 映射（`端口名 -> 目标组件名`），调用 `Module::connect(subcomponent_type, target_ptr)` 完成指针绑定与 `dynamic_cast` 类型校验。
- **线程私有硬件状态**：并行仿真期间，每个工作线程各自持有独立的 `SimulationUnit` 实例图，仿真执行全程无需任何跨线程锁同步。

### 2. ISA 解耦的微操作 IR 与多流零拷贝 Trace

- **C++23 `interface::trace_like` 概念约束**：`Root<Trace>`、`Cpu<Trace>` 与 `O3<Trace>` 均以 `trace_like` 概念作为模板参数约束，直接内联调用 `peek_micro_op()`、`pop_micro_op()`、`peek_instr()`、`pop_mem_access()` 等方法，消除取指热路径上的虚函数开销。
- **原地重定位的静态 IR 字典（`trace/ir.hpp`、`input/trace_reader.hpp`）**：
  - `{trace_dir}/ir` 存储去重后的静态指令微操作序列模板。`TraceReader` 启动时以 `MAP_PRIVATE`（`PROT_READ | PROT_WRITE`）方式映射该文件，将文件头部的偏移量表**原地重定位**为直接指向 `trace::MicroOp` 节点的内存指针数组 `ir_span`。
  - 每个 `trace::MicroOp` 头部仅占 6 字节（含 `op_class`、`Type`、`CacheMaintFlags`、控制 `Flags` 以及三个尾随偏移量），其后紧跟变长的源寄存器索引（`src_regs`）、目的寄存器索引（`dest_regs`）与指令内后继微操作偏移（`successors`）；单条宏指令拆解出的多个微操作连续存放，以 `flags.is_final` 标记结尾。
- **按列拆分的每核多流二进制 Trace**：
  - `TraceReader` 为每个核心子目录 `{trace_dir}/{core_idx}/` 映射 12 个独立的二进制流文件（顺序流启用 `MADV_SEQUENTIAL` 内核预读提示），并封装于 `alignas(256) PerCoreTrace` 中以避免多核伪共享：
    - **指令主干与稀疏页状态流**：`instr`（16B `trace::Instr`：物理 PC、`uops_idx`、指令字节长度、`BranchKind`）；仅在发生虚页切换、页表路径变更或跨页取指时，才分别记录 `instr_vpage_update`、`instr_ptw_update` 与 `instr_cross_extra_ptw`，大幅压缩 Trace 体积。
    - **访存与地址转换流**：`access_info`（16B `trace::AccessInfo`，将 64 位物理地址、4K 对齐虚页基址、6 位页移位、Global 位及访存宽度的对数紧凑编码在两个 64 位字中）、`ptw`（4B 页表路径索引）与稀疏跨页流 `cross_extra_ptw`。
    - **MMU 字典与控制流**：`ptw_path`（每核页表遍历路径字典，每项 48B 最多记录 5 级页表项物理地址）、`mmu_event`（16B TLB 刷表/失效事件流）以及 `br_target`（8B 分支目标物理地址流）。
    - **检查点流**：`periodic_checkpoint`（每 `1,000` 条指令记录一次 `{instr, mem_acc, br_target}` 游标）与 `dependency_checkpoint`（32B，记录同步边界位置及跨核生产者引用 `from: {valid, core_idx, checkpoint_idx}`）。
- **事件视界游标（`gipsim::Trace`）**：
  - 构造片段视图 `[start, end)` 时，仅在入口处对稀疏事件流执行一次二分查找（`lower_bound` / `upper_bound`）。
  - 内部维护 `next_instr_event_ = min(instr_cross, next_vpage, next_ptw_update)`。常规指令推进仅需一次整数比较（`instr_idx_ == next_instr_event_`），并通过 `(v_page_base & ~offset_mask) | (p_addr & offset_mask)` 动态还原完整虚拟地址。
- **并行页表清理（`parallel_cleanup_pages`）**：针对超大 Trace 文件 `munmap` 串行释放页表耗时高的问题，退出阶段将所有映射区域切分为 `256 MiB` 块，最多启动 32 个线程并发调用 `madvise(..., MADV_DONTNEED)` 释放物理页帧，使随后的 `munmap` 仅需快速回收空页表与 VMA。

### 3. 编译期双模式执行与统计体系

通过编译期宏 `DETAILED_STATS` 实现零运行时分支负担的双目标构建：
- **快速模式（`gipsim.fast`，`DETAILED_STATS=0`）**：
  - `interface::SimulationResult` 直接退化为 `common::cycle_t`。
  - 完全剔除所有模块的统计计数器、虚方法 `stats()`/`reset_stats()` 与周期归因追踪器；`O3` 启用流水化端口组快速计数，并将 `RobSlot` 严格压缩至 128 字节（恰好占 2 条缓存行），同时默认开启全程序链接时优化（LTO）。
- **详细模式（`gipsim.detailed`，`DETAILED_STATS=1`）**：
  - `interface::SimulationResult` 返回片段 `{commit, rob_empty, execution, suspension}` 四维周期计数及非缓存/IO 相对挂起区间列表 `suspension_intervals`。
  - 激活基于 `common::MomentAccumulator<MaxOrder, T>` 的各模块 `Stats` 实现（整型支持精确高阶矩，浮点型采用 Kahan 误差补偿累加，可计算样本数、均值、方差、偏度与峰度）。
  - 每个片段仿真结束后，通过线程安全的 `interface::StatsCollector::collect(...)` 按 `component_name` 归并统计量并重置模块局部计数器（预热阶段的统计数据则直接重置丢弃，不计入正式结果）。

---

## 仿真调度

`src/gipsim.cpp` 将仿真全生命周期组织为 **`initialize` → `simulate` → `finalize`** 三个阶段：

```mermaid
flowchart LR
    subgraph Init["1. 初始化阶段 (initialize)"]
        A1["解析 CLI 参数与 hw_specs.json"] --> A2["mmap 映射 IR 与各核二进制流"]
        A2 --> A3["按依赖检查点与 100 万指令边界切分 TraceSegment"]
        A3 --> A4["建立跨核 Acquire-Release DAG 与同步写失效窗口"]
        A4 --> A5["扫描线预估访存参与度并封装 SimTask (含 1 万指令预热)"]
    end

    subgraph Sim["2. 并行仿真阶段 (simulate)"]
        B1["原子任务队列 SimTask"] --> B2["绑核工作线程 0 (私有 SimulationUnit)"]
        B1 --> B3["绑核工作线程 1 (私有 SimulationUnit)"]
        B1 --> B4["绑核工作线程 N (私有 SimulationUnit)"]
    end

    subgraph Fin["3. 归约后处理阶段 (finalize)"]
        C1["多轮拓扑推进求解全局关键路径周期"] --> C2["合成多核周期分解并导出 detailed_stats.json"]
        C2 --> C3["多线程并行 madvise(MADV_DONTNEED) 卸载 Trace"]
    end

    Init --> Sim --> Fin
```

### 1. 三阶段执行流水线

| 阶段 | 核心职责 |
| :--- | :--- |
| **`initialize`** | 解析命令行与 `hw_specs.json`；建立多流 `mmap` 映射；切分 `TraceSegment` 与并行任务 `SimTask`；连接跨核同步依赖边并计算生产者同步失效窗口 `SyncEvictWindow`；校验 DAG 无环性并预估各片段共享内存并发参与度 `memory_participation`；初始化 `SimulationUnit` 与 `StatsCollector` 全局注册表。 |
| **`simulate`** | 启动 `--num-threads` 个绑定宿主 CPU 亲和性的 `std::jthread` 工作线程；通过原子计数器无锁领取 `SimTask`，执行 1 万条指令预热、按需收集跨核同步脏行失效地址列表，并并发回放片段时序。 |
| **`finalize`** | 在跨核片段 DAG 上执行多轮拓扑推进求解全局完成时间与关键路径总周期数；在 `gipsim.detailed` 模式下合成单核与全核挂起周期分解、导出 `detailed_stats.json`；最后并行释放内存映射页。 |

### 2. 检查点引导的 Trace 分段与任务划分

调度器使用三个核心粒度常数协调并行度、预热开销与跨核同步精度：
- `period_instr_count = 1,000`：`PeriodicCheckpoint` 的记录间隔（1,000 条指令）。
- `task_instr_count = 1,000,000`：单个并行任务 `SimTask` 的目标指令规模（100 万条指令）。
- `warmup_instr_count = 10,000`：非首段任务开始前的微架构预热指令数（1 万条指令）。

在切分过程中，每个核心的 Trace 首先在所有 `DependencyCheckpoint` 处切分以精确对齐跨核同步点；若两个相邻依赖检查点之间的跨度超过当前 `1,000,000` 指令任务边界，则利用 `periodic_checkpoint[task_end_instr_idx / 1000]` 插入任务切分点，并将累积的连续片段打包为一个 `SimTask`。重合检查点之间的零长度片段会被保留，以确保跨核依赖指针的目标端点严格精确。除从第 0 条指令开始的首个任务外，其余每个 `SimTask` 均将前序 `10,000` 条指令处的周期性检查点设为 `warmup_start`。

### 3. 跨核依赖 DAG、同步失效窗口与访存参与度估计

- **跨核 Acquire–Release 依赖图构建**：当某核的 `DependencyCheckpoint` 含有跨核有效引用（`from.valid && from.core_idx != core_idx`）时，以该检查点为起点的消费者 `TraceSegment` 会将其 `dependency` 指针指向生产者核在 `from.checkpoint_idx` 处结束的释放片段。
- **按需同步写失效窗口（`SyncEvictWindow`）**：
  - 在建立跨核依赖边的同时，调度器为消费者片段绑定一个生产者写扫描窗口：向前回溯生产者释放点前最多 `warmup_instr_count`（`10,000`）条指令，并与当前消费者已观测到的该生产者历史进度 `seen[producer]` 取较大值，避免重复扫描早期同步过的写操作。
  - 初始化阶段预先解析静态 IR 模板得到每类指令的访存微操作总数与 Store 偏移表（`IrStoreLayout`）。工作线程执行该片段前调用 `collect_sync_invalidation_lines()`，从最近的前序检查点快速推进访存索引至窗口起点，提取窗口内所有 `STORE` 的物理地址（自动覆盖 `cross_extra_ptw` 跨页地址及跨 8 字节边界地址），排序去重后作为段入口一致性失效列表传入 `gipsim::Trace`。
- **基于扫描线的共享访存参与度估计（`estimate_memory_participation`）**：
  - 在正式时序仿真前，调度器以指令数近似片段执行时长，在跨核依赖 DAG 上做一次拓扑推进（若无法推进则立即报错检测出循环依赖环），求得每个片段在指令时间轴上的活跃区间 `[participation_start, participation_end)`。
  - 随后利用最小堆优先队列对所有核的区间起止边界执行**扫描线积分**，算出每个片段执行期间全系统的平均并发活跃核数 `memory_participation`（$\ge 1.0$），用于并行仿真阶段校准共享 DRAM 队列的多核竞争延迟。

### 4. 无锁多线程工作线程调度与实例复用

- **CPU 亲和性绑核**：当 `--num-threads > 1` 时，`simulate()` 通过 `sched_getaffinity` 读取当前进程可用 CPU 集合，并在每个工作线程入口调用 `pthread_setaffinity_np` 将线程固定到专属逻辑核上，减少线程迁移与宿主缓存抖动。
- **原子动态领任务与 `SimulationUnit` 惰性复用**：
  - 所有工作线程通过单原子变量 `processed_task_count.fetch_add(1, relaxed)` 动态拉取任务。
  - 由于 `ctx.tasks` 按核心顺序连续排列，同一工作线程连续领到同一 `core_idx` 的任务时，会**直接复用线程局部已创建的 `SimulationUnit` 实例**而无需重复构造硬件对象图；同时，所有非起始任务仍会通过 `simulation_unit->warmup(warmup_trace)` 回放前序 1 万条预热指令（并在详细模式下重置统计量），从而在任务边界处消除并行切分带来的冷启动偏差。

### 5. 拓扑关键路径归约与全局周期分解

所有并行任务完成后，`finalize()` 在各核片段队列上执行多轮拓扑推进，计算每个片段在全局时钟下的真实起止时间：

$$
\text{start\_time}(s) = \max\bigl(\text{final\_cycles}(s_{\text{prev}}),\ \text{final\_cycles}(s_{\text{dep}})\bigr), \qquad
\text{final\_cycles}(s) = \text{start\_time}(s) + \text{elapsed\_cycles}(s)
$$

$$
\text{total\_cycles} = \max_{s} \text{final\_cycles}(s)
$$

在 `gipsim.detailed` 模式下，`finalize()` 进一步完成全局周期归因：
- 将片段因等待跨核生产者完成而产生的停顿 `dependency_wait = start_time - prev_end` 计入该核的挂起时间，并记录挂起区间 `[prev_end, start_time)`。
- 将片段内部产生的非缓存/MMIO 挂起区间平移至全局时间轴 `[start_time + iv.begin, start_time + iv.end)`，累计为 `io_suspension`。
- 核心完成自身所有片段后直至全系统 `total_cycles` 结束之间的尾随空闲周期记为 `unobserved = total_cycles - covered - dependency_wait`。
- 对所有核心合并后的挂起时间区间执行一次全局事件边排序扫描线，精确统计**所有核心同时处于挂起状态**的重叠周期数 `all_core_suspension_cycles`。

---

## 模块实现

所有微架构模块均位于 `include/modules/` 下，共包含 7 个子系统、12 个注册模块类。

### 1. 根协调模块（`SingleCoreRoot`、`MultiCoreRoot`）

- **`SingleCoreRoot`**（`include/modules/root/single_core_root.hpp`）：面向单核目标系统的顶层 `Root<Trace>`，直接将 `simulate(trace)` 转发给已连接的 `"cpu"` 子组件。
- **`MultiCoreRoot`**（`include/modules/root/multi_core_root.hpp`）：面向多核目标系统的顶层协调器。在每次调用 `cpu_->simulate(trace)` 之前依次执行：
  1. **跨核一致性缓存驱逐**：若 `trace.evict_lines()` 非空，按生产者 ID 查找 `"evict_by:<unit_id>"` 路由（未配置则回退至 `"default_evict_target"`）。连接端口名带 `:no_snoop` 后缀时以 `allow_snoop = false` 直接逐出，否则以 `allow_snoop = true` 启动带远端探听转发标记的一致性驱逐。
  2. **共享主存并发度注入**：调用 `Dram::set_memory_participation(trace.memory_participation())` 更新当前工作线程的 `thread_local` DRAM 竞争系数。

### 2. 乱序超标量处理器核（`O3`）

`modules::O3<Trace>`（`include/modules/cpu/o3.hpp`）是一个事件驱动的周期级超标量乱序执行核心模型，对外连接 6 个子组件端口：`"icache"`、`"dcache"`、`"immu"`、`"dmmu"`、`"mmio"` 与 `"branch_predictor"`。

- **前端取指、ITLB/ICache 与分支恢复**：
  - 受 `fetch_width` 与取指缓冲块大小（`fetch_buffer_size`，2 的幂）约束。跨入新取指块时，先经 `immu_` 完成指令虚实地址转换，再访问 `icache_`（`RequestSource::INSTR_ACCESS`）。若开启 `pipelined_fetch`，当顺序落入下一块或前一条分支预测正确时，下一取指块可提前 1 周期流水化发起请求。
  - 支持跨页指令取指（`peek_instr_cross_page()`），并通过 `is_same_hugepage_` 自动识别同一连续大页（如 2M/1G Hugepage）内的 4K 边界跨越，避免冗余的第二次 ITLB 查询。
  - 遇到 `BRANCH` 微操作时调用 `branch_predictor_->predict(...)`：若实际发生跳转则结束当拍取指组；若预测错误（方向错误或目标地址错误），前端暂停取指，直至该分支微操作发射执行完毕并加上恢复惩罚（`branch->result_ready_cycle + branch_mispredict_penalty_`）。
  - 支持串行化标志（`serialize_before`、`serialize_after`、`squash_after`）以及流内 `MMUEvent` TLB 失效事件：先排空当前在途 ROB 微操作，再分别对 `immu_`（按 `mmu_pou_depth_` 深度）和 `dmmu_`（全深度 `-1`）执行 TLB 失效并清空取指缓冲。
- **重命名与三维依赖图构建**：
  - 在 `CircularQueue<RobSlot>`（容量 `rob_size`）中分配 64 字节对齐的 `RobSlot`（快速模式下严格为 128 字节：第 0 缓存行存放热路径调度字段，第 1 缓存行存放访存冷元数据），同时受 `load_queue_size` 与 `store_queue_size` 队列容量约束。
  - **寄存器 RAW 依赖**：256 项 `RegisterDependency` 表采用符号位标签编码（非负数表示结果就绪周期；负数按位取反编码未发射生产者 `RobSlot*` 指针）。单消费者场景通过 `RobSlotSuccessors` 内联指针直接挂载，零堆内存分配。
  - **指令内微操作依赖**：通过 64 桶 `uop_dependency_buckets_` 解析 `MicroOp::successors()` 相对序号边。
  - **访存依赖预测（`StoreSet`）**：完整实现 Store Sets 预测器（SSIT 表 `pcs_` + LFST 表 `last_`），支持基于纪元（Epoch）的周期性清零（`store_set_clear_period`）与 64 项训练去重备忘录。预测存在别名依赖的访存微操作会挂入未发射 Store 的侵入式等待链表 `memory_waiter_head`；`LOAD`/`STORE` 执行阶段观测到真实物理地址别名时自动触发动态训练。
- **时间轮乱序发射与功能单元端口调度**：
  - 所有依赖清零的微操作按 `renamed_cycle % 128` 推入 128 槽就绪时间轮（`rob_ready_buckets_`）。若连续 32 个发射周期均无就绪微操作，发射器自动跳过空闲周期直达最早就绪桶时间，显著加速长延迟访存停顿期间的仿真。
  - 每周期受 `issue_width` 限制，并在最多 256 类 `OpClass` 映射的命名端口组（`ports` 与 `ops`，支持流水化与非流水化功能单元）上追踪端口占用。
  - 支持读写内存屏障（`read_barrier` / `write_barrier`）与非投机执行（`non_speculative_issue_delay_`，等待所有更老 ROB 条目提交且在途写响应排空）。
  - **两阶段访存地址准备（`prepare_memory_access_`）**：`LOAD` 与 `STORE` 先占用执行端口完成 AGU 地址计算并访问 `dmmu_`（跨页访存自动发起双页转换并合并属性标志），从而在真正发起访存前获知目标物理页的 `CACHEABLE` 与 `STRICT_ORDER` 属性。若带 `STRICT_ORDER` 属性，`check_strict_order_ready_` 会强制等待其成为 ROB 队首（在 TSO 或严格序 Load 下同时排空前序写响应）后再予发射。
- **LSQ、Store Buffer 转发、缓存维护与按序提交**：
  - **可缓存 Load**：优先查询 1024 桶哈希索引的 `StoreBuffer`，命中更老的在途同地址 Store 时直接以 `store_buffer_forward_latency_` 完成转发；未命中则访问 `dcache_->load(...)`（跨页时并行发起两次缓存读取取最晚完成周期）。
  - **可缓存 Store**：在 AGU 完成时提前唤醒寄存器后继（如基址自增写回），在地址转换完成时写入 `StoreBuffer` 并唤醒 Store Set 访存等待者，而**真正的缓存写入推迟到 ROB 按序提交（Retire）阶段**（`retired_cycle_ + store_writeback_latency_`）调用 `dcache_->store(...)`。Store Queue 槽位通过 `store_responses_` 保持占用直至缓存写完成才释放（`release_stores_`），并支持 `needs_tso_` 强写序串行化。
  - **非缓存 / MMIO 访存**：发射时直接路由至 `mmio_->load` / `mmio_->store`，精确区分 Posted 与 Non-Posted 写返回延迟并维护严格序写屏障边界 `ordered_store_ready_cycle_`。
  - **`TRANSLATE` 与 `CACHE_MAINTAIN` 微操作**：`TRANSLATE` 执行 AGU 与 `dmmu_` 转换；`CACHE_MAINTAIN` 在地址转换后调用 `dcache_cache_->maintain(...)`，根据 `STOP_AT_POU` 标志向缓存层次传播至 `pou_depth_` 或一致性点（PoC，`depth = -1`）。
  - **按序提交与周期归因**：微操作完成后经 `write_latency_ + commit_latency_` 按序退休，每拍最多提交 `commit_width` 条（当 `commit_width` 为 2 的幂时采用位移票据算法 O(1) 计算提交拍）。在 `DETAILED_STATS=1` 下，`CycleBreakdownTracker` 将片段的每一拍精确划分为 `commit`、`rob_empty`（同时单独统计与分支恢复重叠的空窗期）、`execution` 与 `suspension`。

### 3. 分支预测器（`TournamentPredictor`）

`modules::TournamentPredictor`（`include/modules/branch_predictor/tournament_predictor.hpp`）实现了类 gem5 的锦标赛分支预测器，覆盖 6 种分支类型（`BranchKind`）：
- **条件分支（`CONDITIONAL_BRANCH`）**：结合全局历史预测表（`global_history_length`、`global_counter_bits`）、PC 索引的局部历史表 + 局部饱和计数器（`pc_index_width`、`local_history_length`、`local_counter_bits`）以及由全局历史索引的选择器（`choice_counter_bits`）；预测跳转时查询直接映射 **BTB**（`btb_entries`），精确区分 `CORRECT`、`DIRECTION_ERROR` 与 `TARGET_ERROR`。
- **直接跳转与直接调用（`DIRECT_JUMP` / `DIRECT_CALL`）**：查询并更新 BTB；调用指令同时将顺序下一条指令地址压入环形**返回地址栈 RAS**（`ras_entries`）。
- **间接跳转与间接调用（`INDIRECT_JUMP` / `INDIRECT_CALL`）**：使用 2 路组相联**间接分支目标缓冲 IBTB**（`indirect_sets`），由移位 PC、全局分支历史以及最近 3 次间接跳转目标路径历史（`indirect_history_`）异或哈希索引，采用 16 位 PC 标签与轮转替换策略（间接调用同样压入 RAS）。
- **函数返回（`RETURN`）**：优先弹出 RAS 栈顶预测返回地址，栈空时回退查询 BTB。

### 4. 内存管理单元（`LruTlb`、`PageWalker`）

- **`_details::TranslationCache`**（`include/modules/mmu/common.hpp`）：TLB 与页表遍历缓存（PWC）共用的组相联 LRU 转换表。64 位标签内联编码页大小/页表层级移位以及叶子/中间层标志（单表原生混合支持 4K/2M/1G 等多种页粒度），内置 256 项直接映射提示表（`hints_`）加速热点页查询，并通过按就绪时间排序的 `pending_` 队列实现**返回时填充（Fill-on-Return）**语义——未完成的在途页表遍历既不会提前驱逐现存有效表项，也不会在 `ready_cycle` 到达前被后续请求命中。
- **`LruTlb`**（`include/modules/mmu/lru_tlb.hpp`）：可组合单级 TLB（`entries`、`associativity`、`hit_latency`）。通过在配置中串联 `"lower_mmu"` 端口即可构建任意多级分离/共享 TLB 层次（例如 L1 ITLB / L1 DTLB → L2 STLB → `PageWalker`）。`invalidate(request, depth)` 支持全表或单页刷表（按 `include_global` 控制是否保留 Global 页），并按 `depth` 向下传播。
- **`PageWalker`**（`include/modules/mmu/page_walker.hpp`）：位于 MMU 链末端的硬件页表遍历器，提供四大核心能力：
  - **物理内存属性窗口（PMA `regions`）**：维护排序且互不重叠的物理地址区间 `[begin, end)`，为每次地址转换标记 `CACHEABLE` 与 `STRICT_ORDER` 属性（未落入特定区间的地址默认视为 `CACHEABLE`）。
  - **多槽并发遍历器与同页请求合并**：在 `walker_slots` 个硬件遍历槽中选择最早空闲槽服务缺失；开启 `coalesce_walks` 时，若同一页的前序页表遍历刚在当前请求发起后完成，允许每拍最多合并 `coalesce_width` 个排队缺失请求而无需重复遍历。
  - **页表遍历缓存（PWC）与逐级 PTE 访存**：自底向上探测 `pwc_` 中由 `partial_levels` 指定缓存的中间页目录层级（命中增加 `pwc_latency` 并跳过高层页表），随后按 `trace::PTWPath` 记录的真实物理页表项地址，通过 `"walk_memory"`（通常连接 L1D Cache，标记 `RequestSource::PAGE_TABLE_WALK`）逐级串行发起 PTE 读取（每级叠加 `walk_step_latency`）。当配置 `walk_levels = 0` 时则工作于固定延迟（`miss_latency`）缺失模式。

### 5. 缓存层次与硬件预取器（`LruCache`、`StridePrefetcher`）

- **`LruCache`**（`include/modules/memory/lru_cache.hpp`）：非阻塞组相联 LRU 缓存（容量为 `(1 << index_width) * associativity * (1 << offset_width)`）：
  - **侵入式单链表 LRU 与最小堆 MSHR 日历**：每个缓存组维护 32 字节 `CacheEntry` 单链表（无效槽位始终置于链尾优先分配），并使用大小为 `mshr_count` 的完成周期最小堆（`mshr_entries_`）高效建模非阻塞 MSHR 并发度限制。访问尚在回填途中的缓存行（`available_cycle > start_cycle`）自动计为合并命中（`COALESCED`），于 `max(tag_ready, available_cycle + miss_response_latency_)` 就绪。
  - **写回（Writeback）与写穿（Write-Through）**：`model_writeback = true` 时写命中置脏位、驱逐脏行向 `lower_memory` 发起 `RequestSource::WRITEBACK` 写回，且来自上级的整行写回缺失可直接建行而无需向下级发起 RFO 读；为 `false` 时每次写操作均直传下一级存储。
  - **自顶向下缓存维护（`maintain`）**：支持按指定层级深度 `depth` 向下传播 `CLEAN`（脏行写回清脏）与 `INVALIDATE`（置无效并移至组链尾），不污染预取器与其余有效行 LRU 顺序。
  - **自底向上一致性驱逐与远端探听填充（`evict`）**：连接 `"lower_memory"` 时自动在下级缓存建立反向 `upper_caches_` 指针。当 `MultiCoreRoot` 在跨核同步点触发 `evict(addresses, allow_snoop)` 时：
    - 若 `allow_snoop == true`（如多核共享 LLC 一致性边界），命中的有效行保留在缓存中但标记 `is_remote = true`、`is_dirty = false`；此后该核首次读取或预取该行时，通过占用一个 MSHR 槽付出 `snoop_fill_latency_` 探听转发延迟（记为 `REMOTE_HIT`），避免直接跌落至高延迟 DRAM。
    - 若 `allow_snoop == false`（如核私有 L1/L2 Cache），直接使命中行失效，并将原始排序物理地址继续向上级所有 `upper_caches_` 广播（各级按自身缓存行宽度独立对齐去重）。
  - **硬件预取器协同**：可选连接 `"prefetcher"` 子组件，在缓存缺失、在途合并命中、远端探听命中以及首次命中预取行时触发预取观察与候选行发射（完整追踪 `issued`、`useful`、`late` 与 `remote_fills` 指标）。
- **`StridePrefetcher`**（`include/modules/prefetcher/stride_prefetcher.hpp`）：基于 PC 异或折叠索引的组相联步长预取器（`entries`、`associativity`，支持 LRU 或 Xorshift32 随机替换 `random_replacement`），仅对 `DATA_ACCESS` 与 `PREFETCH` 流量进行训练。内置 3 位饱和置信度计数器（范围 `0..7`，初值 `4`，触发阈值 `4`），达到阈值且 MSHR 空闲时在 `latency` 周期后生成最多 `degree` 个候选预取行，并保守截断在当前 4 KiB 物理页边界之内以防跨页越界预取。

### 6. 主存控制器（`Dram`）

`modules::Dram`（`include/modules/memory/dram.hpp`）实现了单通道开放行（Open-Row）DRAM 时序控制器，物理地址从低位到高位依次解码为 `[列偏移 (row_size) | Bank 与 Rank | 行号]`：
- **Bank 级行缓冲状态机**：独立追踪每个 Bank 当前打开的行号与连续访问计数（达到 `max_accesses_per_row` 自动预充电关闭防饿死），精细区分行命中（`ROW_HIT`）、空行激活（`ROW_CLOSED`）与行冲突（`ROW_CONFLICT`），严格遵守最小行激活时间 `minimum_active_time`（`tRAS`）、读/写到预充电间隔 `read_to_precharge`（`tRTP`）/ `write_to_precharge`（`tWR`）、行激活延迟 `activate_latency` 及预充电延迟 `precharge_latency`。
- **Bank Group 约束与乱序安全通道突发日历**：支持同 Bank Group 连续列命令间隔约束（`bank_groups_per_rank`、`bank_group_interval` / `tCCD_L`），并利用自动合并的有序区间日历 `channel_intervals_`（每 1,024 次请求自动修剪历史区间）预留 `[cmd, cmd + burst_interval)` 数据总线突发窗口，即使乱序缓存请求的时间戳非单调到达也能精确排布总线占用。
- **高低水位线写回缓冲与读写转向调度**：针对 `RequestSource::WRITEBACK` 流量提供容量为 `write_buffer_entries` 的写缓冲队列，结合高/低水位百分比（`write_high_thresh_perc`、`write_low_thresh_perc`）、批大小 `write_batch_size` 与最小读切换阈值 `min_reads_per_switch` 批量排空写请求；严格建模读转写 `read_to_write`（`tRTW`）与写转读 `write_to_read`（`tWTR`）总线转向窗口（`write_periods_`），并支持可选的各 Bank 队首最早就绪贪心写重排（`write_head_scheduling`）。
- **多核共享队列统计排队模型（`shared_queue`）**：当启用 `shared_queue = true` 且当前片段的 `memory_participation_ > 1.0` 时，控制器按 `shared_queue_entries * burst_interval` 滑动时间窗统计本核请求速率及最忙 Bank Group 集中度以估算自身利用率 $\rho$，并基于 M/D/1 排队论公式注入多核叠加后的增量排队等待延迟 $W(\rho \cdot \text{clients}) - W(\rho)$（上限受队列深度封顶）。

### 7. 非缓存与 MMIO 子系统（`Interconnect`、`MemoryAdapter`、`SimpleDevice`）

- **`Interconnect`**（`include/modules/mmio/interconnect.hpp`）：面向非缓存与 MMIO 流量的物理地址路由器。按排序且互不重叠的半开区间 `[begin, end)`（未命中任何区间时走 `default_target`）将请求分发至下游 `Mmio` 目标模块，并在去程叠加 `request_latency`、在回程叠加 `response_latency`。
- **`MemoryAdapter`**（`include/modules/mmio/memory_adapter.hpp`）：将普通 `Memory` 模块（如 `Dram`）适配封装为 `Mmio` 目标接口，用于经由 `Interconnect` 路由的非缓存物理内存（Uncacheable RAM）访问（以 `RequestSource::DATA_ACCESS` 绕过纯写回缓冲路径），支持配置 `posted_writes`。
- **`SimpleDevice`**（`include/modules/mmio/simple_device.hpp`）：轻量级固定延迟外设模型（`latency`、`posted_writes`）。开启 `posted_writes` 时写请求在入口拍立即返回接收确认（`posted_cycle = start`），同时保留完整写完成延迟 `write_latency` 供处理器强序指令和写队列追踪。

### 8. 模块接口与端口速查表

| 注册类名 (`class_name`) | 实现领域接口 | 子组件连接端口 (`subcomponents`) | 功能职责概述 |
| :--- | :--- | :--- | :--- |
| `SingleCoreRoot` | `Root<Trace>` | `cpu` | 单核仿真单元顶层入口封装 |
| `MultiCoreRoot` | `Root<Trace>` | `cpu`, `default_evict_target[:no_snoop]`, `evict_by:<id>[:no_snoop]` | 多核跨核一致性缓存驱逐路由与 DRAM 并发度注入 |
| `O3` | `Cpu<Trace>` | `icache`, `dcache`, `immu`, `dmmu`, `mmio`, `branch_predictor` | 乱序超标量处理器核（含 ROB/LSQ/StoreBuffer/StoreSet） |
| `TournamentPredictor` | `BranchPredictor` | *(无)* | 锦标赛方向预测器 + BTB + RAS + IBTB |
| `LruTlb` | `Mmu` | `lower_mmu` | 可串联组相联 LRU TLB（支持混合页大小与返回时填充） |
| `PageWalker` | `Mmu` | `walk_memory` *(`walk_levels > 0` 时必填)* | 多槽硬件页表遍历器、PWC、同页合并与物理内存属性表 |
| `LruCache` | `Cache` / `Memory` | `lower_memory`, `prefetcher` *(可选)* | 非阻塞最小堆 MSHR 缓存，支持缓存维护与探听驱逐 |
| `StridePrefetcher` | `Prefetcher` | *(无)* | PC 索引组相联置信度步长预取器（4K 页边界保护） |
| `Dram` | `Memory` | *(无)* | 开放行多 Bank/BankGroup DRAM（含写缓冲与 M/D/1 共享队列） |
| `Interconnect` | `Mmio` | `regions` 中的各 `<target>` 名及 `default_target` | 非缓存与 MMIO 物理地址窗口路由互连 |
| `MemoryAdapter` | `Mmio` | `memory` | 将 `Memory` 实例适配为非缓存 `Mmio` 访问目标 |
| `SimpleDevice` | `Mmio` | *(无)* | 固定延迟 Posted / Non-Posted MMIO 外设模型 |

---

## 编译与使用指南

### 环境依赖与构建

- **操作系统**：Linux（依赖 POSIX `mmap`、`madvise`、`sched_getaffinity`、`pthread_setaffinity_np`）
- **编译器**：支持完整 **C++23** 标准的 `g++-15`（已在 `CMakeLists.txt` 中指定）
- **构建工具**：CMake $\ge$ 3.20
- **第三方库**：[`nlohmann_json`](https://github.com/nlohmann/json)（通过 `find_package(nlohmann_json REQUIRED)` 引入）

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

构建完成后将在 `build/` 目录下生成两个可执行文件：
- `build/gipsim.fast`：默认开启 LTO 的高速仿真器，仅输出总周期数与各阶段耗时。
- `build/gipsim.detailed`：详细统计仿真器，额外在输出目录生成 `detailed_stats.json`。

### 基于剖析引导的优化（PGO）

`CMakeLists.txt` 为 `gipsim.fast` 内置了两阶段 PGO 编译选项（`GIPSIM_FAST_PGO`）：

```bash
# 1. 编译插桩版 gipsim.fast
cmake -B build -DCMAKE_BUILD_TYPE=Release -DGIPSIM_FAST_PGO=GENERATE
cmake --build build --target gipsim.fast -j

# 2. 使用代表性负载运行一次训练，采集剖析数据至 build/pgo
./build/gipsim.fast --trace-dir /path/to/trace --hw-specs /path/to/hw_specs.json --num-threads 8

# 3. 利用剖析数据重新编译优化版 gipsim.fast
cmake -B build -DCMAKE_BUILD_TYPE=Release -DGIPSIM_FAST_PGO=USE
cmake --build build --target gipsim.fast -j
```

### 命令行参数

`gipsim.fast` 与 `gipsim.detailed` 均支持 `--key value` 或 `--key=value` 传参格式：

| 参数名 | 类型 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- |
| `--trace-dir` | `string` | `./trace` | 输入 Trace 根目录路径（内含 `ir` 文件及各核心子目录 `0/`, `1/`, ...） |
| `--hw-specs` | `string` | `./hw_specs.json` | 硬件参数模板与拓扑连接 JSON 配置文件路径 |
| `--out-dir` | `string` | `./gipsim-out` | 输出目录路径（`gipsim.detailed` 将在此写入 `detailed_stats.json`） |
| `--num-threads` | `uint32` | `1` | 并行仿真工作线程数（最小有效值为 `1`） |

运行示例：

```bash
./build/gipsim.detailed \
    --trace-dir ./trace \
    --hw-specs ./hw_specs.json \
    --out-dir ./gipsim-out \
    --num-threads 16
```

### 硬件配置规范（`hw_specs.json`）

`hw_specs.json` 由两个顶层字段组成：
1. **`"specs"`**：硬件规格参数字典。每个条目包含 `"spec_name"`、`"class_name"` 以及对应模块类所需的微架构参数，可被多个实例共享复用。
2. **`"simulation_units"`**：按核心/单元 ID（`"0"`, `"1"`, ...）组织的组件图定义，指定顶层根组件 `"root_component_name"` 以及组件实例列表 `"components"`（每个实例通过 `"spec_name"` 引用参数模板，并通过 `"subcomponents"` 声明端口连接关系）。

单核拓扑结构片段示例：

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

*（在多核配置中，只需将根模块替换为 `MultiCoreRoot`，将其 `"default_evict_target"` 或 `"evict_by:<producer_id>"` 端口连接至共享一致性边界缓存如 L2/L3，并在 `Dram` 规格中开启 `"shared_queue": true` 即可。）*

### 仿真输出说明

- **标准输出（两种模式共有）**：输出跨核同步失效事件摘要、宿主墙钟阶段耗时（`Startup Time`、`Parallel Trace Processing Time`、`Post-processing Time` 及其子项耗时分解）以及最终仿真的全局总周期数 `Simulated cycles`。
- **`<out-dir>/detailed_stats.json`（仅 `gipsim.detailed` 生成）**：
  - `"cycle_breakdown"`：包含全系统总周期数、全核同时挂起周期数 `all_core_suspension_cycles`，以及每个核心的细分周期分解（`commit`、`rob_empty`、`execution`、`suspension`、`dependency_wait`、`io_suspension`、`unobserved`、`all_core_suspension_overlap`）。
  - 按 `component_name` 索引的各硬件组件详细统计（包括核心 IPC/CPI、各端口与 `op_class` 微操作分布、Store Buffer 转发与 Store Set 预测/训练次数、分支预测按结果与分支类别的准确率、TLB/PTW/PWC 命中率与平均延迟、各级缓存按读写与 `RequestSource` 分类的命中/合并/远端探听/缺失指标、预取器有效性与迟到率、DRAM 行命中/空行/行冲突延迟与写批次数，以及 MMIO 各路由目标的读写流量与平均延迟）。

---

## 开源许可证

本项目基于自由软件基金会（Free Software Foundation）发布的 **GNU 通用公共许可证第 2 版或（按您的选择）任何更高版本**（**GNU General Public License v2.0 or later**，SPDX 标识符：`GPL-2.0-or-later`）开源发布。

完整许可证文本请参阅 [LICENSE](LICENSE)。
