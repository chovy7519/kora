use std::io::{BufRead, Write};

use kora_ops::{
    export_geojson, export_gltf_embedded, export_kora_json, export_obj_ngon, import_kora_json,
    KoraEngine, SpatialOp, SpatialQuery, TierAOp, TierBOp,
};
use kora_render_svg::{render_svg, RenderOptions, RenderView};
use kora_semantics::extract_uds_prototype_spec_v2;
use serde_json::{json, Value};

/// Stateful SSP MCP Server wrapping `KoraEngine`.
pub struct KoraMcpServer {
    pub engine: KoraEngine,
}

impl Default for KoraMcpServer {
    fn default() -> Self {
        Self::new()
    }
}

impl KoraMcpServer {
    pub fn new() -> Self {
        Self {
            engine: KoraEngine::new(),
        }
    }

    /// Run JSON-RPC 2.0 MCP loop over stdio.
    pub fn run_stdio(&mut self) -> std::io::Result<()> {
        let stdin = std::io::stdin();
        let stdout = std::io::stdout();
        let mut reader = std::io::BufReader::new(stdin.lock());
        let mut writer = std::io::BufWriter::new(stdout.lock());

        let mut line = String::new();
        loop {
            line.clear();
            let bytes = reader.read_line(&mut line)?;
            if bytes == 0 {
                break;
            }
            let trimmed = line.trim();
            if trimmed.is_empty() {
                continue;
            }
            let Ok(req) = serde_json::from_str::<Value>(trimmed) else {
                let err = json!({
                    "jsonrpc": "2.0",
                    "id": Value::Null,
                    "error": { "code": -32700, "message": "Parse error" }
                });
                writeln!(writer, "{err}")?;
                writer.flush()?;
                continue;
            };
            if let Some(resp) = self.handle_rpc(&req) {
                writeln!(writer, "{resp}")?;
                writer.flush()?;
            }
        }
        Ok(())
    }

    /// Handle a single MCP JSON-RPC 2.0 message (also directly testable in unit tests!).
    pub fn handle_rpc(&mut self, req: &Value) -> Option<Value> {
        let method = req.get("method").and_then(|m| m.as_str()).unwrap_or("");
        let id = req.get("id").cloned();

        // Notifications have no id and require no response.
        if id.is_none() && method.starts_with("notifications/") {
            return None;
        }
        let resp_id = id.unwrap_or(Value::Null);

        match method {
            "initialize" => Some(json!({
                "jsonrpc": "2.0",
                "id": resp_id,
                "result": {
                    "protocolVersion": "2024-11-05",
                    "capabilities": { "tools": {} },
                    "serverInfo": {
                        "name": "kora-mcp",
                        "version": env!("CARGO_PKG_VERSION")
                    }
                }
            })),
            "ping" => Some(json!({
                "jsonrpc": "2.0",
                "id": resp_id,
                "result": {}
            })),
            "tools/list" => Some(json!({
                "jsonrpc": "2.0",
                "id": resp_id,
                "result": { "tools": Self::tool_definitions() }
            })),
            "tools/call" => {
                let params = req.get("params").cloned().unwrap_or(json!({}));
                let name = params.get("name").and_then(|n| n.as_str()).unwrap_or("");
                let args = params.get("arguments").cloned().unwrap_or(json!({}));
                let (result_json, is_error) = match self.call_tool(name, &args) {
                    Ok(val) => (val, false),
                    Err(msg) => (json!({ "error": msg }), true),
                };
                let text = serde_json::to_string_pretty(&result_json).unwrap_or_default();
                Some(json!({
                    "jsonrpc": "2.0",
                    "id": resp_id,
                    "result": {
                        "content": [{ "type": "text", "text": text }],
                        "isError": is_error
                    }
                }))
            }
            _ => Some(json!({
                "jsonrpc": "2.0",
                "id": resp_id,
                "error": { "code": -32601, "message": format!("Method not found: {method}") }
            })),
        }
    }

    pub fn tool_definitions() -> Value {
        json!([
            {
                "name": "spatial_inspect",
                "description": "Inspect the current Kora spatial world at LOD 0 (executive digest), LOD 1 (entity OBBs, semantic faces & facade controls), or LOD 2 (exact f64 vertices).",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "lod": { "type": "integer", "enum": [0, 1, 2], "default": 0 },
                        "targets": { "type": "array", "items": { "type": "string" } },
                        "include_relations": { "type": "boolean", "default": true }
                    }
                }
            },
            {
                "name": "spatial_query",
                "description": "Run exact geometric/topological queries: setback_envelope, distance, sightline, find_by_relation, or extract_grammar (lossless UDS PrototypeSpecV2).",
                "inputSchema": {
                    "type": "object",
                    "required": ["query"],
                    "properties": {
                        "query": { "type": "string", "enum": ["setback_envelope", "distance", "sightline", "find_by_relation", "extract_grammar"] }
                    },
                    "additionalProperties": true
                }
            },
            {
                "name": "spatial_render",
                "description": "Render headless Set-of-Mark annotated architectural SVG views (plan, iso, elevation) with entity IDs, site edges, voids, and zoning HUD.",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "view": { "type": "string", "enum": ["plan", "iso", "elevation"], "default": "iso" },
                        "from_edge": { "type": "string" },
                        "annotate_ids": { "type": "boolean", "default": true },
                        "highlight": { "type": "array", "items": { "type": "string" } },
                        "width": { "type": "integer", "default": 1120 },
                        "height": { "type": "integer", "default": 800 }
                    }
                }
            },
            {
                "name": "spatial_compose",
                "description": "Execute Tier-B urban compositional operations in an atomic transaction (InitSite, PlaceMass, StepBack, CarveVoid, SpanBridge, SplitMass, AdjustFloors, AnnotateMass, AnnotateFacade).",
                "inputSchema": {
                    "type": "object",
                    "required": ["ops"],
                    "properties": {
                        "ops": { "type": "array", "items": { "type": "object" } },
                        "dry_run": { "type": "boolean", "default": false },
                        "intent_note": { "type": "string" }
                    }
                }
            },
            {
                "name": "spatial_sketch",
                "description": "Execute Tier-A SketchUp direct geometry operations on PlanarBRep (SketchEdge, PushPull, OffsetLoop, SliceByPlane, AddArc, Transform, DeleteEntity).",
                "inputSchema": {
                    "type": "object",
                    "required": ["ops"],
                    "properties": {
                        "ops": { "type": "array", "items": { "type": "object" } },
                        "dry_run": { "type": "boolean", "default": false }
                    }
                }
            },
            {
                "name": "spatial_annotate",
                "description": "Pin/override mass semantics (MassPart, program, lock) or urban facade character controls (FacadeControl: interface_type, wwr_range, ground_transparency, rhythm, arcade_depth_m, palette).",
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "mass_op": { "type": "object" },
                        "facade_op": { "type": "object" }
                    }
                }
            },
            {
                "name": "spatial_evaluate",
                "description": "Run full urban zoning, morphology, facade control coverage, and B-Rep topology validation with actionable suggested_op fixes.",
                "inputSchema": { "type": "object", "properties": {} }
            },
            {
                "name": "spatial_branch",
                "description": "Manage design exploration branches: fork, switch, list, diff, merge, undo, redo.",
                "inputSchema": {
                    "type": "object",
                    "required": ["action"],
                    "properties": {
                        "action": { "type": "string", "enum": ["fork", "switch", "list", "diff", "merge", "undo", "redo"] },
                        "name": { "type": "string" },
                        "compare_with": { "type": "string" }
                    }
                }
            },
            {
                "name": "spatial_io",
                "description": "Import or export semantic spatial prototypes in kora_json (.kora.json), uds_grammar_v2, geojson, obj (clean diagonal-free N-gon planar OBJ for Rhino/SketchUp), or gltf (embedded glTF 2.0).",
                "inputSchema": {
                    "type": "object",
                    "required": ["action", "format"],
                    "properties": {
                        "action": { "type": "string", "enum": ["import", "export"] },
                        "format": { "type": "string", "enum": ["kora_json", "uds_grammar_v2", "geojson", "obj", "gltf"] },
                        "payload": { "type": "string" },
                        "id": { "type": "string" },
                        "name": { "type": "string" }
                    }
                }
            }
        ])
    }

    pub fn call_tool(&mut self, name: &str, args: &Value) -> Result<Value, String> {
        match name {
            "spatial_inspect" => {
                let lod = args.get("lod").and_then(|v| v.as_u64()).unwrap_or(0) as u8;
                let targets: Option<Vec<String>> = args
                    .get("targets")
                    .and_then(|v| serde_json::from_value(v.clone()).ok());
                let include_rel = args
                    .get("include_relations")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true);
                Ok(self.engine.inspect(lod, targets.as_deref(), include_rel))
            }
            "spatial_query" => {
                let q: SpatialQuery = serde_json::from_value(args.clone())
                    .map_err(|e| format!("invalid spatial_query args: {e}"))?;
                self.engine.query(q).map_err(|e| e.to_string())
            }
            "spatial_render" => {
                let view_kind = args.get("view").and_then(|v| v.as_str()).unwrap_or("iso");
                let view = match view_kind {
                    "plan" => RenderView::Plan,
                    "elevation" => RenderView::Elevation {
                        from_edge: args
                            .get("from_edge")
                            .and_then(|v| v.as_str())
                            .map(|s| s.to_string()),
                    },
                    _ => RenderView::Iso,
                };
                let opts = RenderOptions {
                    width: args.get("width").and_then(|v| v.as_u64()).unwrap_or(1120) as u32,
                    height: args.get("height").and_then(|v| v.as_u64()).unwrap_or(800) as u32,
                    annotate_ids: args
                        .get("annotate_ids")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(true),
                    highlight_uids: args
                        .get("highlight")
                        .and_then(|v| serde_json::from_value(v.clone()).ok())
                        .unwrap_or_default(),
                };
                let svg = render_svg(self.engine.world(), &view, &opts);
                Ok(json!({
                    "view": view_kind,
                    "mime_type": "image/svg+xml",
                    "svg": svg
                }))
            }
            "spatial_compose" => {
                let ops_val = args
                    .get("ops")
                    .ok_or_else(|| "missing `ops` array".to_string())?;
                let b_ops: Vec<TierBOp> = serde_json::from_value(ops_val.clone())
                    .map_err(|e| format!("invalid TierBOp list: {e}"))?;
                let ops = b_ops.into_iter().map(SpatialOp::Compose).collect();
                let dry_run = args
                    .get("dry_run")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let note = args
                    .get("intent_note")
                    .and_then(|v| v.as_str())
                    .map(|s| s.to_string());
                let res = self.engine.apply_ops(ops, dry_run, note);
                serde_json::to_value(res).map_err(|e| e.to_string())
            }
            "spatial_sketch" => {
                let ops_val = args
                    .get("ops")
                    .ok_or_else(|| "missing `ops` array".to_string())?;
                let a_ops: Vec<TierAOp> = serde_json::from_value(ops_val.clone())
                    .map_err(|e| format!("invalid TierAOp list: {e}"))?;
                let ops = a_ops.into_iter().map(SpatialOp::Sketch).collect();
                let dry_run = args
                    .get("dry_run")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let res = self.engine.apply_ops(ops, dry_run, None);
                serde_json::to_value(res).map_err(|e| e.to_string())
            }
            "spatial_annotate" => {
                let mut ops = Vec::new();
                if let Some(mo) = args.get("mass_op") {
                    let b: TierBOp = serde_json::from_value(mo.clone())
                        .map_err(|e| format!("invalid mass_op: {e}"))?;
                    ops.push(SpatialOp::Compose(b));
                }
                if let Some(fo) = args.get("facade_op") {
                    let b: TierBOp = serde_json::from_value(fo.clone())
                        .map_err(|e| format!("invalid facade_op: {e}"))?;
                    ops.push(SpatialOp::Compose(b));
                }
                if ops.is_empty() {
                    // Allow passing direct AnnotateMass / AnnotateFacade object at top level
                    let b: TierBOp = serde_json::from_value(args.clone())
                        .map_err(|e| format!("invalid annotate args: {e}"))?;
                    ops.push(SpatialOp::Compose(b));
                }
                let res = self.engine.apply_ops(ops, false, None);
                serde_json::to_value(res).map_err(|e| e.to_string())
            }
            "spatial_evaluate" => {
                let (metrics, diagnostics) = self.engine.evaluate();
                Ok(json!({
                    "branch": self.engine.active_branch,
                    "metrics": metrics,
                    "diagnostics": diagnostics
                }))
            }
            "spatial_branch" => {
                let action = args
                    .get("action")
                    .and_then(|v| v.as_str())
                    .ok_or_else(|| "missing `action`".to_string())?;
                let name = args.get("name").and_then(|v| v.as_str()).unwrap_or("");
                match action {
                    "fork" => serde_json::to_value(
                        self.engine.fork_branch(name).map_err(|e| e.to_string())?,
                    )
                    .map_err(|e| e.to_string()),
                    "switch" => serde_json::to_value(
                        self.engine.switch_branch(name).map_err(|e| e.to_string())?,
                    )
                    .map_err(|e| e.to_string()),
                    "list" => {
                        serde_json::to_value(self.engine.list_branches()).map_err(|e| e.to_string())
                    }
                    "diff" => {
                        let other = args
                            .get("compare_with")
                            .and_then(|v| v.as_str())
                            .unwrap_or("main");
                        let base = if name.is_empty() {
                            self.engine.active_branch.clone()
                        } else {
                            name.to_string()
                        };
                        serde_json::to_value(
                            self.engine
                                .diff_branches(other, &base)
                                .map_err(|e| e.to_string())?,
                        )
                        .map_err(|e| e.to_string())
                    }
                    "merge" => serde_json::to_value(
                        self.engine.merge_branch(name).map_err(|e| e.to_string())?,
                    )
                    .map_err(|e| e.to_string()),
                    "undo" => serde_json::to_value(self.engine.undo().map_err(|e| e.to_string())?)
                        .map_err(|e| e.to_string()),
                    "redo" => serde_json::to_value(self.engine.redo().map_err(|e| e.to_string())?)
                        .map_err(|e| e.to_string()),
                    _ => Err(format!("unknown branch action `{action}`")),
                }
            }
            "spatial_io" => {
                let action = args
                    .get("action")
                    .and_then(|v| v.as_str())
                    .unwrap_or("export");
                let format = args
                    .get("format")
                    .and_then(|v| v.as_str())
                    .unwrap_or("kora_json");
                match (action, format) {
                    ("export", "kora_json") => {
                        let s = export_kora_json(&self.engine).map_err(|e| e.to_string())?;
                        Ok(json!({ "format": "kora_json", "data": s }))
                    }
                    ("export", "uds_grammar_v2") => {
                        let id = args
                            .get("id")
                            .and_then(|v| v.as_str())
                            .unwrap_or("custom:kora_proto");
                        let nm = args
                            .get("name")
                            .and_then(|v| v.as_str())
                            .unwrap_or("Kora Spatial Prototype");
                        let spec = extract_uds_prototype_spec_v2(
                            self.engine.world(),
                            id,
                            nm,
                            "Exported from Kora Semantic Kernel",
                            &self.engine.tol,
                        );
                        serde_json::to_value(spec).map_err(|e| e.to_string())
                    }
                    ("export", "geojson") => Ok(export_geojson(self.engine.world())),
                    ("export", "obj") => {
                        let obj = export_obj_ngon(self.engine.world(), true);
                        Ok(json!({ "format": "obj", "data": obj }))
                    }
                    ("export", "gltf") => {
                        let gltf =
                            export_gltf_embedded(self.engine.world()).map_err(|e| e.to_string())?;
                        Ok(json!({ "format": "gltf", "data": gltf }))
                    }
                    ("import", "kora_json") => {
                        let payload = args
                            .get("payload")
                            .and_then(|v| v.as_str())
                            .ok_or_else(|| "missing `payload`".to_string())?;
                        self.engine = import_kora_json(payload).map_err(|e| e.to_string())?;
                        Ok(
                            json!({ "status": "imported", "parcel_id": self.engine.world().site.parcel_id }),
                        )
                    }
                    _ => Err(format!("unsupported spatial_io ({action}, {format})")),
                }
            }
            _ => Err(format!("unknown tool `{name}`")),
        }
    }
}
