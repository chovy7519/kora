use kora_math::SemanticOrigin;
use serde::{Deserialize, Serialize};

/// Semantic role of a BRep face in urban massing & facade control.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FaceRole {
    Roof,
    Ground,
    Facade { facing_site_edge: Option<u32> },
    CourtWall { void_uid: Option<String> },
    Soffit,
    StepBackRoof,
    BridgeDeck,
    CutSection,
    Unknown,
}

/// Urban design interface hierarchy for facade character control.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FacadeInterface {
    ActiveStreet,
    Waterfront,
    Courtyard,
    Secondary,
    BlankWall,
}

/// Architectural facade composition rhythm guidelines.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FacadeRhythm {
    HorizontalBands,
    VerticalFins,
    Tripartite,
    ModularGrid,
    TerracedGreen,
}

/// First-class urban design facade & character control attached directly to a `Face`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FacadeControl {
    pub interface_type: FacadeInterface,
    /// Window-to-wall ratio bounds `[min, max]` in `0.0..=1.0`.
    pub wwr_range: Option<(f32, f32)>,
    /// Ground-floor / base visual permeability in `0.0..=1.0`.
    pub ground_transparency: Option<f32>,
    pub rhythm: Option<FacadeRhythm>,
    /// Structural / compositional bay module in meters (e.g. 8.4m).
    pub bay_module_m: Option<f64>,
    /// Ground arcade / colonnade / Lingnan Qilou depth in meters.
    pub arcade_depth_m: Option<f64>,
    /// Recommended material / color palette tokens (e.g. `warm_stone`, `terracotta`, `low_e_glass`).
    #[serde(default)]
    pub palette: Vec<String>,
    pub origin: SemanticOrigin,
}

impl FacadeControl {
    pub fn default_for_interface(interface_type: FacadeInterface, origin: SemanticOrigin) -> Self {
        match interface_type {
            FacadeInterface::ActiveStreet => Self {
                interface_type,
                wwr_range: Some((0.40, 0.65)),
                ground_transparency: Some(0.70),
                rhythm: Some(FacadeRhythm::Tripartite),
                bay_module_m: Some(8.4),
                arcade_depth_m: Some(3.5),
                palette: vec!["warm_stone".into(), "low_e_glass".into()],
                origin,
            },
            FacadeInterface::Waterfront => Self {
                interface_type,
                wwr_range: Some((0.45, 0.70)),
                ground_transparency: Some(0.65),
                rhythm: Some(FacadeRhythm::TerracedGreen),
                bay_module_m: Some(8.4),
                arcade_depth_m: Some(3.0),
                palette: vec![
                    "light_concrete".into(),
                    "timber_louver".into(),
                    "low_e_glass".into(),
                ],
                origin,
            },
            FacadeInterface::Courtyard => Self {
                interface_type,
                wwr_range: Some((0.35, 0.55)),
                ground_transparency: Some(0.55),
                rhythm: Some(FacadeRhythm::HorizontalBands),
                bay_module_m: Some(7.2),
                arcade_depth_m: Some(2.4),
                palette: vec!["warm_plaster".into(), "timber_louver".into()],
                origin,
            },
            FacadeInterface::Secondary => Self {
                interface_type,
                wwr_range: Some((0.25, 0.45)),
                ground_transparency: Some(0.30),
                rhythm: Some(FacadeRhythm::ModularGrid),
                bay_module_m: Some(8.4),
                arcade_depth_m: None,
                palette: vec!["warm_stone".into()],
                origin,
            },
            FacadeInterface::BlankWall => Self {
                interface_type,
                wwr_range: Some((0.0, 0.15)),
                ground_transparency: Some(0.0),
                rhythm: Some(FacadeRhythm::VerticalFins),
                bay_module_m: None,
                arcade_depth_m: None,
                palette: vec!["warm_stone".into()],
                origin,
            },
        }
    }
}
