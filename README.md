# Kora

> **AI-Native Semantic Spatial Modeling Kernel in Rust**  
> 面向智慧城市、量子城市与空间智能的语义化 SketchUp 内核。

`Kora`（源自古希腊语 *Chora / χώρα* —— 实体与虚空间共生的活场所）是一个纯无头（Headless-First）的 Rust 空间建模内核与 AI 交互协议实现。

它保留 SketchUp 直觉的平面多面体推拉与粘性几何体验，同时原生同步维护**建筑体块语义、立面风貌导则、虚空间（院落/通廊/广场/架空）与空间关系图谱**，让 AI Agent、城市数字孪生与规划设计工作台（如 UDS）能够无损理解、精准编辑、毫秒级校验空间原型。

## 核心架构

```text
crates/
├── kora-math/        # GeoFrame (f64 Z-Up 米制)、Tolerance、Plane64、CurveMeta 弧线近似、robust 精确谓词
├── kora-brep/        # Slotmap + SmallVec 非流形 PlanarBRep、粘性几何、Push/Pull、Slice、Coplanar Heal、earcutr 三角化
├── kora-semantics/   # SpatialWorld、Mass + FacadeControl(风貌) + VoidEntity(虚空间) + SpatialRelation 图谱、控规指标、UDS PrototypeSpecV2 桥接
├── kora-ops/         # 三层统一 Command IR、原子事务与回滚、分支 A/B 对比、声明式语义选择器、.kora.json / GeoJSON / glTF 2.0 导出
├── kora-render-svg/  # 纯 CPU 无头 Set-of-Mark 标注渲染器（平面图 / 轴测图 / 滨水立面天际线 SVG）
└── kora-mcp/         # Kora CLI 与 9 工具 SSP MCP Server（JSON-RPC 2.0 over stdio）
```

## 快速开始

> **Windows (GNU 工具链) 提示**：若仓库所在父目录包含中文字符（如 `1-工具开发`），GNU `ld` 需要纯 ASCII 的构建目录，执行前设置 `$env:CARGO_TARGET_DIR = "$env:LOCALAPPDATA\kora-target"` 即可。

```powershell
# 运行全工作区测试
cargo test --workspace

# 运行庆盛滨水退台合院空间原型端到端演示（生成 .kora.json / .gltf / UDS PrototypeSpecV2 / 三视角标注 SVG）
cargo run -p kora-mcp -- demo --out out/qingsheng_waterfront

# 启动 MCP Server（供 AI Agent 通过 stdio 接入）
cargo run -p kora-mcp -- mcp
```

## AI 交互协议（SSP over MCP）

`kora mcp` 暴露 9 个正交高杠杆工具：
- **感知**：`spatial_inspect`（LOD 0/1/2）、`spatial_query`（间距/视廊/退界包络/关系查询/提取 UDS 语法）、`spatial_render`（无头标注 SVG）
- **建模**：`spatial_compose`（城市空间复合原语）、`spatial_sketch`（SketchUp 级推拉/画线/切分）、`spatial_annotate`（语义与立面风貌导则标注）
- **验证与推演**：`spatial_evaluate`（规范/拓扑/形态全量诊断）、`spatial_branch`（分支/A-B Diff/合并/撤销重做）、`spatial_io`（`.kora.json` / `UdsGrammarV2` / `GeoJSON` / `glTF 2.0`）
