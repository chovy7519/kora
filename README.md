# Kora

[![CI](https://github.com/chovy7519/kora/actions/workflows/ci.yml/badge.svg)](https://github.com/chovy7519/kora/actions/workflows/ci.yml)
[![Rust](https://img.shields.io/badge/rust-1.88%2B-orange?logo=rust)](https://www.rust-lang.org/)
[![License](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue)](#license)
[![WASM](https://img.shields.io/badge/target-wasm32--unknown--unknown-654FF0?logo=webassembly)](#wasm-构建与浏览器集成)
[![UDS](https://img.shields.io/badge/companion-UDS%20Workbench-0EA5E9)](https://github.com/chovy7519/UDS)

> **AI-Native Semantic Spatial Modeling Kernel in Rust**  
> 面向智慧城市、量子城市与空间智能的语义化 SketchUp 内核。

- **仓库地址**：https://github.com/chovy7519/kora
- **配套工作台（UDS）**：https://github.com/chovy7519/UDS（已在 `PrototypeStudio` 中通过 `kora-wasm` 集成实时 3D 交互建模）

`Kora`（源自古希腊语 *Chora / χώρα* —— 实体与虚空间共生的活场所）是一个纯无头（Headless-First）的 Rust 空间建模内核与 AI 交互协议实现。

它保留 SketchUp 直觉的平面多面体推拉与粘性几何体验，同时原生同步维护**建筑体块语义、立面风貌导则（`FacadeControl`）、虚空间（院落 / 通廊 / 广场 / 架空）与空间关系图谱**，让 AI Agent、城市数字孪生与规划设计工作台能够无损理解、精准编辑、毫秒级校验空间原型。

---

## 核心架构

### 1. 四层纯无头内核与多壳同构

```mermaid
flowchart TD
    subgraph Shells["多壳同构运行形态（同一套 Rust 核心）"]
        WASM["`**kora-wasm**
        WebAssembly 浏览器内核
        直连 UDS PrototypeStudio`"]
        MCP["`**kora-mcp**
        9 工具 SSP MCP Server
        JSON-RPC 2.0 over stdio`"]
        CLI["`**kora CLI**
        demo / eval / render
        批处理与 CI 校验`"]
    end

    subgraph Protocol["统一操作流与无头感知层"]
        OPS["`**kora-ops**
        Command IR · 原子事务 · 分支 A/B Diff
        语义选择器 · OBJ / glTF / GeoJSON / .kora.json`"]
        SVG["`**kora-render-svg**
        纯 CPU Set-of-Mark 标注渲染器
        Plan / Newell 排序 Iso / Elevation`"]
    end

    subgraph Kernel["纯无头核心引擎（零 GUI 依赖 · 全 f64 Z-Up 米制）"]
        SEM["`**kora-semantics**
        SpatialWorld · MassSemantics · FacadeControl
        VoidEntity 虚空间 · SpatialRelation 图谱
        控规指标诊断 · UDS PrototypeSpecV2 无损提取`"]
        BREP["`**kora-brep**
        SlotMap + SmallVec 非流形 PlanarBRep
        Push/Pull · 轴向推拉 · 画线印刻 · Slice · 共面愈合`"]
        MATH["`**kora-math**
        GeoFrame · Tolerance · Plane64
        CurveMeta 分段弧线 · robust 精确几何谓词`"]
    end

    WASM --> OPS
    WASM --> SVG
    MCP --> OPS
    MCP --> SVG
    CLI --> OPS
    CLI --> SVG

    OPS --> SEM
    OPS --> BREP
    SVG --> SEM
    SVG --> BREP

    SEM <--> BREP
    BREP --> MATH
    SEM --> MATH
```

### 2. 人机同源 Command IR 与无损数据流

```mermaid
flowchart LR
    H["`**人类交互 (UDS 3D 视口)**
    L/R/P/F/M/Q/S/E · 坐标轴 Gizmo · BoxEdit`"] --> IR
    A["`**AI Agent (MCP / SSP)**
    spatial_compose · spatial_sketch · spatial_annotate`"] --> IR

    IR["`**确定性 Command IR**
    kora-ops 事务与快照引擎`"] --> BREP["`**PlanarBRep 拓扑更新**
    T-Junction 缝合 + 共面愈合`"]
    BREP --> SEM["`**增量空间关系图谱**
    临街率 / 退界 / 间距 / 院落朝向`"]
    SEM --> EVAL["`**毫秒级控规与形态诊断**
    含可一键执行的 suggested_op`"]
    EVAL -. "自修正闭环 / 分支对比" .-> IR

    SEM --> EX1[".kora.json（完整语义状态）"]
    SEM --> EX2[".obj（纯平面 N-gon 零对角线）"]
    SEM --> EX3[".gltf / .geojson（三维与 GIS 交换）"]
    SEM --> EX4["UDS PrototypeSpecV2（无损转入 UDS）"]
    SEM --> EX5["Set-of-Mark SVG（AI 多视角视觉反馈）"]
```

---

## 工作区模块一览

| Crate | 职责定位 | 关键能力 |
| :--- | :--- | :--- |
| [`kora-math`](crates/kora-math) | Layer 0 · 数学与精确谓词 | `GeoFrame`（`f64` Z-Up 米制）、`Tolerance`、`Plane64`、`CurveMeta` 分段曲线参数保留、`robust` 精确 2D 谓词、凹多边形半平面多段裁剪与 OBB |
| [`kora-brep`](crates/kora-brep) | Layer 1 · 非流形平面多面体 | `SlotMap` + `SmallVec` `PlanarBRep`、`FacadeControl` / `FaceRole`、格林公式精确楼层切面积、推拉/轴向推拉/画线切面/偏移/印刻/旋转/缩放、T-Junction 缝合与共面愈合、水密体积校验 |
| [`kora-semantics`](crates/kora-semantics) | Layer 2 · 空间语义图谱 | `SpatialWorld`、`SiteContext`、`MassSemantics`、`VoidEntity`（院落/通廊/广场/架空/退界带）、增量 `SpatialRelation`、控规诊断（附 `suggested_op`）、UDS `PrototypeSpecV2` 无损桥接 |
| [`kora-ops`](crates/kora-ops) | Layer 3 · Command IR 与 I/O | 三层统一 `SpatialOp`、声明式语义选择器、原子事务与 `locked` 保护、`Arc<SpatialWorld>` 分支/A-B Diff/撤销重做、`.kora.json` / 纯净 N-gon `.obj` / `.gltf` / `.geojson` 导出 |
| [`kora-render-svg`](crates/kora-render-svg) | 无头视觉渲染器 | 纯 CPU Set-of-Mark 标注渲染（平面图 `Plan`、2D 重叠射线深度 Newell 拓扑排序轴测图 `Iso`、立面天际线 `Elevation`） |
| [`kora-mcp`](crates/kora-mcp) | CLI 与 AI MCP Server | 二进制 `kora`：`mcp`（9 工具 JSON-RPC 2.0 over stdio）、`demo`、`eval`、`render` |
| [`kora-wasm`](crates/kora-wasm) | WebAssembly 浏览器绑定 | `wasm-bindgen` 封装 `KoraWasmSession`，向 UDS 等前端输出零对角线 B-Rep 边线、完整 SU 交互工具、坐标系推拉、BoxEdit 固定数值编辑与实时指标 |

---

## 快速开始

### 环境要求
- Rust `1.88+`（Edition 2021）
- 如需编译 WebAssembly：`rustup target add wasm32-unknown-unknown` 与 `wasm-bindgen-cli 0.2.130`

> **Windows (GNU 工具链) 提示**：若本地仓库父目录包含中文字符（如 `1-工具开发`），GNU `ld` 需要纯 ASCII 的目标目录，执行前设置 `$env:CARGO_TARGET_DIR = "$env:LOCALAPPDATA\kora-target"` 即可。

### 克隆与验证

```bash
git clone https://github.com/chovy7519/kora.git
cd kora

# 运行全工作区单元测试（全部 7 个 crate）
cargo test --workspace

# 运行庆盛滨水退台合院空间原型端到端演示
# 输出 .kora.json / .obj / .gltf / .geojson / UDS PrototypeSpecV2 / 三视角标注 SVG / A-B 分支 Diff
cargo run -p kora-mcp -- demo --out out/qingsheng_waterfront

# 校验空间原型的控规指标、立面风貌导则与 B-Rep 拓扑水密性
cargo run -p kora-mcp -- eval out/qingsheng_waterfront/prototype.kora.json

# 独立渲染 Plan / Iso / Elevation 标注 SVG
cargo run -p kora-mcp -- render out/qingsheng_waterfront/prototype.kora.json --out out/re_render

# 启动 9 工具 SSP MCP Server（JSON-RPC 2.0 over stdio）
cargo run -p kora-mcp -- mcp
```

### WASM 构建与浏览器集成

Linux / macOS：

```bash
cargo build -p kora-wasm --target wasm32-unknown-unknown --release
wasm-bindgen --target web --out-dir out/wasm-pkg target/wasm32-unknown-unknown/release/kora_wasm.wasm
```

Windows PowerShell（也可直接指定输出到 UDS 工作台目录）：

```powershell
# 输出到 out/wasm-pkg
.\scripts\build-wasm.ps1

# 或直接同步到同级 UDS 仓库
.\scripts\build-wasm.ps1 -OutDir ..\UDS\src\prototype\kora\pkg
```

---

## AI 交互协议（SSP over MCP）

`kora mcp` 遵循 **Spatial Semantic Protocol (SSP)**，向 AI Agent 暴露 9 个正交高杠杆工具：

| 分类 | 工具名 | 作用 |
| :--- | :--- | :--- |
| **感知** | `spatial_inspect` | 按 LOD 0 / 1 / 2 分层检视用地指标、体块语义、立面风貌导则与拓扑摘要 |
| **感知** | `spatial_query` | 查询间距、视廊、退界包络、空间关系图谱，或无损提取 `UdsGrammarV2` |
| **感知** | `spatial_render` | 无头生成带 Set-of-Mark 标签的 `Plan` / `Iso` / `Elevation` 标注 SVG |
| **建模** | `spatial_compose` | 城市空间复合原语（沿边置块、合院/U/L 形、退台、连廊、挖空虚空间） |
| **建模** | `spatial_sketch` | SketchUp 级精确平面编辑（画线切面、面推拉、轴向推拉、偏移、删线共面愈合） |
| **建模** | `spatial_annotate` | 写入或锁定建筑用途、角色与立面风貌导则（`FacadeControl`） |
| **推演** | `spatial_evaluate` | 控规指标、日照间距、退界、立面连续性与 B-Rep 水密性诊断（附 `suggested_op`） |
| **推演** | `spatial_branch` | 轻量快照分支、A/B 方案多维 Diff、合并及 Undo / Redo |
| **交换** | `spatial_io` | 导入导出 `.kora.json`、纯净 N-gon `.obj`、`.gltf`、`.geojson` 与 `UdsGrammarV2` |

MCP Client 配置示例：

```json
{
  "mcpServers": {
    "kora": {
      "command": "cargo",
      "args": ["run", "--quiet", "--manifest-path", "/path/to/kora/Cargo.toml", "-p", "kora-mcp", "--", "mcp"]
    }
  }
}
```

---

## 导出格式与坐标系约定

- **内部坐标系**：内核全程采用右手 **Z-Up 米制 `f64`**；仅在 `kora-wasm`、glTF 2.0 与 OBJ 边界按 `(x, y, z) -> (x, z, -y)` 转换为 Y-Up。
- **纯净无对角线平面 vs 三角网**：
  - **`.obj`（推荐导入 SketchUp / Rhino）**：按 `PlanarBRep` 真实平面多边形直接输出 N-gon（无任何三角化对角线，仅对带内孔平面局部三角化）。
  - **`.gltf`（glTF 2.0 Embedded）**：遵循标准三角网渲染规范，适用于 Web / 引擎预览。
  - **`.kora.json` & `UDS PrototypeSpecV2`**：完整保留体块语义、虚空间、立面风貌与空间关系图谱。

---

## License

Dual-licensed under either of:

- [MIT License](LICENSE-MIT)
- [Apache License, Version 2.0](LICENSE-APACHE)

at your option.
