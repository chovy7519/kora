mod demo;
mod mcp;

use std::env;
use std::fs;
use std::path::PathBuf;

use kora_ops::import_kora_json;
use kora_render_svg::{render_svg, RenderOptions, RenderView};

use crate::mcp::KoraMcpServer;

fn main() {
    let args: Vec<String> = env::args().collect();
    let cmd = args.get(1).map(|s| s.as_str()).unwrap_or("help");

    match cmd {
        "mcp" => {
            let mut server = KoraMcpServer::new();
            if let Err(e) = server.run_stdio() {
                eprintln!("kora mcp error: {e}");
                std::process::exit(1);
            }
        }
        "demo" => {
            let out_dir = args
                .windows(2)
                .find(|w| w[0] == "--out")
                .map(|w| PathBuf::from(&w[1]))
                .unwrap_or_else(|| PathBuf::from("out/qingsheng_waterfront"));
            match demo::run_qingsheng_demo(&out_dir) {
                Ok(summary) => {
                    println!("{}", serde_json::to_string_pretty(&summary).unwrap());
                }
                Err(e) => {
                    eprintln!("kora demo failed: {e}");
                    std::process::exit(1);
                }
            }
        }
        "eval" => {
            let Some(path) = args.get(2) else {
                eprintln!("Usage: kora eval <file.kora.json>");
                std::process::exit(2);
            };
            let raw = fs::read_to_string(path).unwrap_or_else(|e| {
                eprintln!("Failed to read {path}: {e}");
                std::process::exit(1);
            });
            let engine = import_kora_json(&raw).unwrap_or_else(|e| {
                eprintln!("Failed to parse kora json: {e}");
                std::process::exit(1);
            });
            let (metrics, diagnostics) = engine.evaluate();
            println!(
                "{}",
                serde_json::to_string_pretty(&serde_json::json!({
                    "metrics": metrics,
                    "diagnostics": diagnostics
                }))
                .unwrap()
            );
        }
        "render" => {
            let Some(path) = args.get(2) else {
                eprintln!("Usage: kora render <file.kora.json> [--out <dir>]");
                std::process::exit(2);
            };
            let out_dir = args
                .windows(2)
                .find(|w| w[0] == "--out")
                .map(|w| PathBuf::from(&w[1]))
                .unwrap_or_else(|| PathBuf::from("out/render"));
            let raw = fs::read_to_string(path).unwrap_or_else(|e| {
                eprintln!("Failed to read {path}: {e}");
                std::process::exit(1);
            });
            let engine = import_kora_json(&raw).unwrap_or_else(|e| {
                eprintln!("Failed to parse kora json: {e}");
                std::process::exit(1);
            });
            fs::create_dir_all(&out_dir).unwrap();
            let opts = RenderOptions::default();
            fs::write(
                out_dir.join("plan.svg"),
                render_svg(engine.world(), &RenderView::Plan, &opts),
            )
            .unwrap();
            fs::write(
                out_dir.join("iso.svg"),
                render_svg(engine.world(), &RenderView::Iso, &opts),
            )
            .unwrap();
            fs::write(
                out_dir.join("elevation.svg"),
                render_svg(
                    engine.world(),
                    &RenderView::Elevation { from_edge: None },
                    &opts,
                ),
            )
            .unwrap();
            println!(
                "Rendered plan.svg, iso.svg, elevation.svg to {}",
                out_dir.display()
            );
        }
        _ => {
            println!(
                "Kora — AI-Native Semantic Spatial Modeling Kernel (v{})\n\n\
                 Commands:\n  \
                 kora mcp                             Start 9-tool SSP MCP server over stdio\n  \
                 kora demo [--out <dir>]              Run Qingsheng waterfront courtyard prototype demo\n  \
                 kora eval <file.kora.json>           Evaluate urban zoning, facade controls & topology\n  \
                 kora render <file.kora.json> [--out] Render annotated Plan/Iso/Elevation SVGs",
                env!("CARGO_PKG_VERSION")
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use crate::mcp::KoraMcpServer;

    #[test]
    fn mcp_protocol_end_to_end_and_lock_guard() {
        let mut srv = KoraMcpServer::new();

        // 1. initialize
        let init_resp = srv
            .handle_rpc(&json!({ "jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {} }))
            .unwrap();
        assert_eq!(init_resp["result"]["serverInfo"]["name"], "kora-mcp");

        // 2. tools/list => 9 SSP tools
        let list_resp = srv
            .handle_rpc(&json!({ "jsonrpc": "2.0", "id": 2, "method": "tools/list" }))
            .unwrap();
        let tools = list_resp["result"]["tools"].as_array().unwrap();
        assert_eq!(tools.len(), 9);

        // 3. spatial_compose via MCP
        let comp = srv
            .call_tool(
                "spatial_compose",
                &json!({
                    "ops": [
                        {
                            "op": "PlaceMass",
                            "uid": "mass:test_bar",
                            "part": "podium",
                            "footprint": {
                                "kind": "along_site_edge",
                                "edge": "E0",
                                "setback": 8.0,
                                "along_range": [0.1, 0.8],
                                "depth": 18.0
                            },
                            "floors": 4,
                            "floor_height": 3.6
                        },
                        {
                            "op": "AnnotateMass",
                            "target": "mass:test_bar",
                            "locked": true,
                            "pin": true
                        }
                    ]
                }),
            )
            .unwrap();
        assert_eq!(comp["status"], "ok");
        assert!(comp["metrics_delta"]["far"]["after"].as_f64().unwrap() > 0.5);

        // 4. Verify human lock prevents AI mutation and rolls back cleanly!
        let rejected = srv
            .call_tool(
                "spatial_sketch",
                &json!({
                    "ops": [
                        { "op": "PushPull", "target_face": "mass:test_bar/top", "distance": 5.0 }
                    ]
                }),
            )
            .unwrap();
        assert_eq!(rejected["status"], "rejected");
        assert!(rejected["error"].as_str().unwrap().contains("locked"));

        // 5. Render annotated ISO SVG via MCP
        let svg_res = srv
            .call_tool(
                "spatial_render",
                &json!({ "view": "iso", "annotate_ids": true }),
            )
            .unwrap();
        let svg = svg_res["svg"].as_str().unwrap();
        assert!(svg.starts_with("<svg"));
        assert!(svg.contains("mass:test_bar"));

        // 6. Export lossless UDS PrototypeSpecV2 via spatial_query
        let gram = srv
            .call_tool(
                "spatial_query",
                &json!({ "query": "extract_grammar", "id": "custom:test" }),
            )
            .unwrap();
        assert_eq!(gram["schemaVersion"], 2);
        assert!(gram["grammar"]["edgePolicy"]["frontageRatio"].is_number());
    }

    #[test]
    fn demo_pipeline_generates_all_deliverables() {
        let tmp = std::env::temp_dir().join("kora_test_qingsheng_demo");
        let _ = std::fs::remove_dir_all(&tmp);
        let summary = crate::demo::run_qingsheng_demo(&tmp).unwrap();
        assert!(summary["scheme_a_summary"]["far"].as_f64().unwrap() > 1.5);
        assert!(tmp.join("prototype.kora.json").exists());
        assert!(tmp.join("prototype.gltf").exists());
        assert!(tmp.join("uds_prototype_v2.json").exists());
        assert!(tmp.join("view_plan.svg").exists());
        assert!(tmp.join("view_iso.svg").exists());
        assert!(tmp.join("view_elevation_water.svg").exists());
        let _ = std::fs::remove_dir_all(&tmp);
    }
}
