//! The cell report — one sheet that gathers what the other tools measure:
//! cycle times and step spans (the bake), the tightest clearance (the
//! verifier), I/O counts and findings (the map), the scenario matrix, the
//! BOM's totals, the plan-view footprint, the sections a domain module
//! contributes (an assembly's joint and its tightening rows), and the
//! hashes of the externally supplied attachments (whose input revision
//! is not verified here).
//!
//! It is a *reading* surface, not a judging one: the same numbers a CI
//! run asserts on with pytest, laid out for the person approving the
//! cell and for the agent iterating on it. Every field is JSON, so a
//! script can `assert report.footprint["area"] <= 20`; the Markdown is
//! the same data for humans. Nothing in here decides pass or fail — that
//! stays with the `assert`.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use serde::Serialize;

use botrail_model::RobotSource;

use crate::iomap::{self, PointStatus};
use crate::rollout::SequenceTimeline;
use crate::verify::Clearance;
use crate::Scene;

/// A robot of the cell, as the report names it.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RobotSummary {
    pub name: String,
    pub dof: usize,
    /// World position of the base.
    pub base: [f64; 3],
    pub catalog: Option<String>,
    pub manufacturer: Option<String>,
    pub model: Option<String>,
    /// Catalog `reach_mm` in metres, when declared.
    pub reach: Option<f64>,
    /// The cabinet driving this arm: the `robot_controller` node declared
    /// for it, else the line the bill derives (`<robot>/controller`);
    /// `None` for a machine that needs none (a vehicle, a hand).
    pub controller: Option<ControllerSummary>,
}

/// Which cabinet an arm runs on, and where it stands.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ControllerSummary {
    pub name: String,
    pub model: Option<String>,
    /// The obstacle or frame the box stands at (`IoNode.place`); `None`
    /// until somebody places it.
    pub place: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct StepRow {
    pub name: String,
    pub sequence: String,
    pub start: f64,
    pub end: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RobotUse {
    pub robot: String,
    /// The arm of a dual-arm robot this row counts; `None` for the
    /// robot's own row (every arm merged).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub group: Option<String>,
    pub busy: f64,
    /// Fraction of the cycle spent moving, 0..1.
    pub utilization: f64,
}

impl RobotUse {
    /// `robot`, or `robot/arm` for an arm's row.
    pub fn label(&self) -> String {
        match &self.group {
            Some(group) => format!("{}/{}", self.robot, group),
            None => self.robot.clone(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ClearanceRow {
    pub distance: f64,
    pub t: f64,
    pub pair: Option<(String, String)>,
}

/// One baked cycle.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CycleSummary {
    pub name: String,
    pub sequences: Vec<String>,
    pub scenario: Option<String>,
    pub duration: f64,
    pub steps: Vec<StepRow>,
    pub robots: Vec<RobotUse>,
    pub clearance: Option<ClearanceRow>,
    /// `(sequence, step, arm)` — the path taken through branching steps.
    pub branches: Vec<(String, String, usize)>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct NodeUsage {
    pub name: String,
    pub kind: String,
    /// Points bound onto this node.
    pub bound: usize,
    /// Channels the node declares.
    pub channels: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct FindingRow {
    pub severity: String,
    pub code: String,
    pub message: String,
}

/// The I/O map, summarised: point counts by kind and status, node usage,
/// and the lint findings.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct IoSummary {
    /// The program set the derivation ran over.
    pub sequences: Vec<String>,
    /// Real points (cosmetic magazine points left out).
    pub points: usize,
    pub by_kind: BTreeMap<String, usize>,
    pub bound: usize,
    pub unbound: usize,
    pub internal: usize,
    pub safety: usize,
    pub nodes: Vec<NodeUsage>,
    pub findings: Vec<FindingRow>,
}

/// One row of the scenario matrix.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ScenarioRow {
    pub name: String,
    pub ok: bool,
    pub duration: Option<f64>,
    pub error: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct BomSummary {
    pub rows: usize,
    pub unidentified: usize,
    /// Quantity per category.
    pub by_category: BTreeMap<String, u32>,
    /// Σ qty × attribute for every numeric attribute any row carries.
    pub totals: BTreeMap<String, f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct FootprintSummary {
    pub min: [f64; 2],
    pub max: [f64; 2],
    pub width: f64,
    pub depth: f64,
    /// Plan-view area of the bounding rectangle, m².
    pub area: f64,
    /// Tallest non-ground item, m.
    pub height: f64,
}

/// A machine tool in the cell — an equipment group whose part is a
/// `machine_tool.*` category — with the door, the panel and the
/// controller a tending cell hands over against.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MachineSummary {
    pub name: String,
    pub category: String,
    pub manufacturer: Option<String>,
    pub model: Option<String>,
    pub catalog: Option<String>,
    /// The side door, when the machine has one.
    pub door: Option<DoorSummary>,
    /// The panel's buttons (zone sensors under `<machine>/panel/`).
    pub buttons: Vec<String>,
    /// The I/O node under the machine's name (`<machine>/cnc`) and the
    /// programs it hosts.
    pub controller: Option<String>,
    pub programs: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct DoorSummary {
    pub name: String,
    /// `manual`, `air`, `servo` — from the door's part attributes.
    pub drive: Option<String>,
    pub stroke_mm: Option<f64>,
    /// Axis speed (m/s) when the door is a device.
    pub speed: Option<f64>,
    /// The end-of-travel lanes an interlock reads (`…/closed`, `…/open`).
    pub lanes: Vec<String>,
    /// `true` when the door is a linear axis the machine drives.
    pub driven: bool,
}

/// A file written from this cell, with its size and digest.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Deliverable {
    pub path: String,
    pub sha256: Option<String>,
    pub bytes: Option<u64>,
}

/// A section a domain module contributes — an assembly's joint and its
/// tightening rows, a machining process — as Markdown rendered under its
/// title, and as JSON carried verbatim.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ReportSection {
    pub title: String,
    pub markdown: String,
    pub json: serde_json::Value,
}

/// Every optional field serializes as `null` rather than disappearing:
/// the JSON keeps one shape whether or not a bake was supplied, which is
/// what a script (or an agent) reading it wants.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CellReport {
    pub title: String,
    pub robots: Vec<RobotSummary>,
    pub cycles: Vec<CycleSummary>,
    pub io: Option<IoSummary>,
    /// Why the I/O map could not be derived, when it could not.
    pub io_error: Option<String>,
    pub scenarios: Vec<ScenarioRow>,
    pub machines: Vec<MachineSummary>,
    pub bom: BomSummary,
    pub footprint: FootprintSummary,
    pub sections: Vec<ReportSection>,
    pub deliverables: Vec<Deliverable>,
}

/// One baked cycle handed to the report, with the clearance already
/// measured against the scene it was baked from (the caller owns that
/// snapshot).
pub struct CycleInput<'a> {
    pub name: String,
    pub timeline: &'a SequenceTimeline,
    pub clearance: Option<Clearance>,
}

pub struct CellReportInput<'a> {
    pub title: Option<String>,
    /// Program scope for I/O derivation; absent means all programs.
    pub sequences: Option<Vec<String>>,
    pub cycles: Vec<CycleInput<'a>>,
    pub scenarios: Vec<ScenarioRow>,
    pub sections: Vec<ReportSection>,
    pub deliverables: Vec<Deliverable>,
    /// Ground threshold for the footprint (see [`crate::layout`]).
    pub ground_z: f64,
}

impl Scene {
    /// Gathers the report over this scene (see the module docs).
    pub fn cell_report(&self, input: CellReportInput<'_>) -> CellReport {
        let bom = self.bom();
        let robots = self
            .robots()
            .iter()
            .map(|r| {
                let base = r.base_pose().translation.vector;
                let (catalog, manufacturer, model, reach) = catalog_identity(&r.model.source);
                RobotSummary {
                    name: r.name.clone(),
                    dof: r.model.dof(),
                    base: [base.x, base.y, base.z],
                    catalog,
                    manufacturer,
                    model,
                    reach,
                    controller: self.controller_summary(&r.name, &bom),
                }
            })
            .collect();

        let cycles = input
            .cycles
            .iter()
            .map(|c| {
                let tl = c.timeline;
                CycleSummary {
                    name: c.name.clone(),
                    sequences: tl.sequences.clone(),
                    scenario: tl.scenario.clone(),
                    duration: tl.duration,
                    steps: tl
                        .step_spans
                        .iter()
                        .map(|s| StepRow {
                            name: s.name.clone(),
                            sequence: s.sequence.clone(),
                            start: s.start,
                            end: s.end,
                        })
                        .collect(),
                    robots: tl
                        .robots
                        .iter()
                        .flat_map(|r| {
                            let mut rows = vec![RobotUse {
                                robot: r.name.clone(),
                                group: None,
                                busy: tl.busy_seconds(&r.name).unwrap_or(0.0),
                                utilization: tl.utilization(&r.name).unwrap_or(0.0),
                            }];
                            // A dual-arm robot: a row per arm under its own,
                            // the line-balancing figure between the arms.
                            let groups = self
                                .robots()
                                .iter()
                                .find(|s| s.name == r.name)
                                .map(|s| s.model.groups())
                                .unwrap_or_default();
                            if groups.len() > 1 {
                                for group in groups {
                                    let busy =
                                        crate::handshake::group_busy(tl, &r.name, &group.name)
                                            .map(|spans| {
                                                spans.iter().map(|(s, e)| e - s).sum::<f64>() + 0.0
                                            })
                                            .unwrap_or(0.0);
                                    rows.push(RobotUse {
                                        robot: r.name.clone(),
                                        group: Some(group.name),
                                        busy,
                                        utilization: if tl.duration > 0.0 {
                                            busy / tl.duration
                                        } else {
                                            0.0
                                        },
                                    });
                                }
                            }
                            rows
                        })
                        .collect(),
                    clearance: c.clearance.as_ref().map(|cl| ClearanceRow {
                        distance: cl.distance,
                        t: cl.t,
                        pair: cl.pair.clone(),
                    }),
                    branches: tl
                        .branches
                        .iter()
                        .map(|b| (b.sequence.clone(), b.step.clone(), b.arm))
                        .collect(),
                }
            })
            .collect();

        let refs = input
            .sequences
            .as_ref()
            .map(|v| v.iter().map(String::as_str).collect::<Vec<_>>());
        let (io, io_error) = match iomap::derive(self, refs.as_deref()) {
            Ok(d) => (Some(io_summary(&d)), None),
            Err(e) => (None, Some(e.to_string())),
        };

        // `bom` was gathered above, with the robots.
        let mut by_category: BTreeMap<String, u32> = BTreeMap::new();
        for row in &bom.rows {
            *by_category.entry(row.category.clone()).or_default() += row.qty;
        }
        let totals: BTreeMap<String, f64> = bom
            .attribute_keys()
            .into_iter()
            .filter_map(|k| bom.total(&k).map(|t| (k, t)))
            .collect();
        let bom_summary = BomSummary {
            rows: bom.rows.len(),
            unidentified: bom.unidentified().len(),
            by_category,
            totals,
        };

        let fp = self.footprint(input.ground_z);
        let footprint = FootprintSummary {
            min: fp.min,
            max: fp.max,
            width: fp.width(),
            depth: fp.depth(),
            area: fp.area(),
            height: fp.height,
        };

        let title = input.title.clone().unwrap_or_else(|| {
            self.robots()
                .first()
                .map(|r| format!("{} cell", r.name))
                .unwrap_or_else(|| "cell".to_string())
        });

        CellReport {
            title,
            robots,
            cycles,
            io,
            io_error,
            scenarios: input.scenarios,
            machines: self.machine_summaries(),
            bom: bom_summary,
            footprint,
            sections: input.sections,
            deliverables: input.deliverables,
        }
    }

    /// The machine tools of the cell: every part pinned with a
    /// `machine_tool.*` category on a group, with its door (a device the
    /// machine drives, or a loose leaf with limit switches), its panel
    /// buttons and the controller hosting its program.
    /// The cabinet an arm runs on: its declared node, else the derived
    /// line on the bill (which carries the catalog's controller name).
    fn controller_summary(&self, robot: &str, bom: &crate::part::Bom) -> Option<ControllerSummary> {
        if let Some(node) = self.io_map().nodes.iter().find(|n| {
            matches!(&n.kind, crate::iomap::IoNodeKind::RobotController { robots } if robots.iter().any(|r| r == robot))
        }) {
            let model = bom
                .rows
                .iter()
                .find(|row| row.names.iter().any(|n| n == &node.name))
                .and_then(|row| row.model.clone())
                .or_else(|| node.model.clone());
            return Some(ControllerSummary {
                name: node.name.clone(),
                model,
                place: node.place.clone(),
            });
        }
        let derived = format!("{robot}/controller");
        bom.rows
            .iter()
            .find(|row| row.names.iter().any(|n| n == &derived))
            .map(|row| ControllerSummary {
                name: derived.clone(),
                model: row.model.clone(),
                place: None,
            })
    }

    fn machine_summaries(&self) -> Vec<MachineSummary> {
        use crate::seq::DeviceKind;
        let text = |attrs: &std::collections::BTreeMap<String, crate::part::PartAttr>,
                    key: &str|
         -> Option<String> {
            attrs.get(key).map(|a| match a {
                crate::part::PartAttr::Text(t) => t.clone(),
                crate::part::PartAttr::Number(n) => num(*n),
            })
        };
        let number = |attrs: &std::collections::BTreeMap<String, crate::part::PartAttr>,
                      key: &str|
         -> Option<f64> {
            attrs.get(key).and_then(|a| match a {
                crate::part::PartAttr::Number(n) => Some(*n),
                crate::part::PartAttr::Text(t) => t.parse().ok(),
            })
        };
        let mut out = Vec::new();
        for entry in self.parts() {
            let category = match &entry.part.category {
                Some(c)
                    if c.starts_with("machine_tool.") && !c.starts_with("machine_tool.door") =>
                {
                    c.clone()
                }
                _ => continue,
            };
            let name = entry.target.clone();
            let prefix = format!("{name}/");
            // The door: the part row under the machine with a door
            // category, then the device or the limit switches behind it.
            let door = self
                .parts()
                .iter()
                .find(|p| {
                    p.target.starts_with(&prefix)
                        && p.part
                            .category
                            .as_deref()
                            .is_some_and(|c| c.starts_with("machine_tool.door"))
                })
                .map(|p| {
                    let device = self.devices().iter().find(|d| d.name == p.target);
                    let (speed, mut lanes) = match device.map(|d| &d.kind) {
                        Some(DeviceKind::LinearAxis { speed, stops, .. }) => (
                            Some(*speed),
                            stops
                                .iter()
                                .map(|(stop, _)| format!("{}/{stop}", p.target))
                                .collect::<Vec<_>>(),
                        ),
                        _ => (None, Vec::new()),
                    };
                    if lanes.is_empty() {
                        lanes = self
                            .sensors()
                            .iter()
                            .filter(|s| s.name.starts_with(&format!("{}/", p.target)))
                            .map(|s| s.name.clone())
                            .collect();
                    }
                    DoorSummary {
                        name: p.target.clone(),
                        drive: text(&p.part.attributes, "drive"),
                        stroke_mm: number(&p.part.attributes, "stroke_mm"),
                        speed,
                        lanes,
                        driven: device.is_some(),
                    }
                });
            let buttons: Vec<String> = self
                .sensors()
                .iter()
                .filter(|s| s.name.starts_with(&format!("{prefix}panel/")))
                .map(|s| s.name.clone())
                .collect();
            let node = self
                .io_map()
                .nodes
                .iter()
                .find(|n| n.name.starts_with(&prefix) && !n.programs.is_empty());
            out.push(MachineSummary {
                name,
                category,
                manufacturer: entry.part.manufacturer.clone(),
                model: entry.part.model.clone(),
                catalog: entry.part.catalog.as_ref().map(|c| c.id.clone()),
                door,
                buttons,
                controller: node.map(|n| n.name.clone()),
                programs: node.map(|n| n.programs.clone()).unwrap_or_default(),
            });
        }
        out
    }
}

fn catalog_identity(
    source: &RobotSource,
) -> (Option<String>, Option<String>, Option<String>, Option<f64>) {
    match source {
        RobotSource::Catalog {
            id, revision, meta, ..
        } => (
            Some(format!("{id}@{revision}")),
            meta.manufacturer.clone(),
            meta.product.clone(),
            meta.specs
                .iter()
                .find(|(k, _)| k == "reach_mm")
                .map(|(_, v)| v / 1000.0),
        ),
        RobotSource::Composite { base, .. } => catalog_identity(base),
        _ => (None, None, None, None),
    }
}

fn io_summary(d: &iomap::IoDerivation) -> IoSummary {
    let mut by_kind: BTreeMap<String, usize> = BTreeMap::new();
    let (mut points, mut bound, mut unbound, mut internal, mut safety) = (0, 0, 0, 0, 0);
    for p in &d.points {
        if matches!(p.status, PointStatus::Cosmetic) {
            continue;
        }
        points += 1;
        *by_kind.entry(p.kind.as_str().to_string()).or_default() += 1;
        if p.safety {
            safety += 1;
        }
        match p.status {
            PointStatus::Bound(_) => bound += 1,
            PointStatus::Unbound => unbound += 1,
            PointStatus::Internal => internal += 1,
            _ => {}
        }
    }
    let nodes =
        d.io.nodes
            .iter()
            .map(|n| NodeUsage {
                name: n.name.clone(),
                kind: n.kind.as_str().to_string(),
                bound: d.io.bindings.iter().filter(|b| b.node == n.name).count(),
                channels: n.channels.len(),
            })
            .collect();
    let findings = d
        .report
        .findings
        .iter()
        .map(|f| FindingRow {
            severity: f.severity.as_str().to_string(),
            code: f.code.as_str().to_string(),
            message: f.message.clone(),
        })
        .collect();
    IoSummary {
        sequences: d.sequences.clone(),
        points,
        by_kind,
        bound,
        unbound,
        internal,
        safety,
        nodes,
        findings,
    }
}

fn num(v: f64) -> String {
    if v.fract() == 0.0 && v.abs() < 1e15 {
        format!("{}", v as i64)
    } else {
        let s = format!("{v:.3}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    }
}

impl CellReport {
    /// The cycle time of the named cycle (or the first when `None`).
    pub fn cycle_time(&self, name: Option<&str>) -> Option<f64> {
        match name {
            Some(n) => self.cycles.iter().find(|c| c.name == n).map(|c| c.duration),
            None => self.cycles.first().map(|c| c.duration),
        }
    }

    /// The tightest clearance over all cycles that measured one.
    pub fn min_clearance(&self) -> Option<f64> {
        self.cycles
            .iter()
            .filter_map(|c| c.clearance.as_ref().map(|cl| cl.distance))
            .fold(None, |acc, d| Some(acc.map_or(d, |a: f64| a.min(d))))
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).expect("report serializes")
    }

    /// The report as a Markdown document: a summary table, then one
    /// section per area.
    pub fn to_markdown(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "# {} — cell report\n", self.title);

        // ---- summary ---------------------------------------------------
        out.push_str("| | |\n|---|---|\n");
        let robots: Vec<String> = self
            .robots
            .iter()
            .map(|r| {
                let ident = [r.manufacturer.as_deref(), r.model.as_deref()]
                    .into_iter()
                    .flatten()
                    .collect::<Vec<_>>()
                    .join(" ");
                let cabinet = match &r.controller {
                    Some(c) if c.place.is_some() => format!(", cabinet {}", c.name),
                    Some(c) => format!(", cabinet {} — unplaced", c.name),
                    None => String::new(),
                };
                if ident.is_empty() {
                    format!("{} ({} DOF{cabinet})", r.name, r.dof)
                } else {
                    format!("{} ({ident}, {} DOF{cabinet})", r.name, r.dof)
                }
            })
            .collect();
        let _ = writeln!(out, "| Robots | {} |", robots.join(", "));
        if self.cycles.is_empty() {
            out.push_str("| Cycle time | — (no bake supplied) |\n");
        } else {
            let cycles: Vec<String> = self
                .cycles
                .iter()
                .map(|c| format!("{}: {:.2} s", c.name, c.duration))
                .collect();
            let _ = writeln!(out, "| Cycle time | {} |", cycles.join(", "));
        }
        match self
            .cycles
            .iter()
            .filter_map(|c| c.clearance.as_ref().map(|cl| (c, cl)))
            .min_by(|a, b| a.1.distance.partial_cmp(&b.1.distance).unwrap())
        {
            Some((c, cl)) => {
                let _ = writeln!(
                    out,
                    "| Min clearance | {:.3} m at {:.2} s ({}){} |",
                    cl.distance,
                    cl.t,
                    c.name,
                    cl.pair
                        .as_ref()
                        .map(|(a, b)| format!(" — {a} / {b}"))
                        .unwrap_or_default()
                );
            }
            None => out.push_str("| Min clearance | — |\n"),
        }
        let _ = writeln!(
            out,
            "| Footprint | {:.2} × {:.2} m ({:.1} m²), height {:.2} m |",
            self.footprint.width, self.footprint.depth, self.footprint.area, self.footprint.height
        );
        match &self.io {
            Some(io) => {
                let kinds: Vec<String> =
                    io.by_kind.iter().map(|(k, n)| format!("{n} {k}")).collect();
                let errors = io.findings.iter().filter(|f| f.severity == "error").count();
                let _ = writeln!(
                    out,
                    "| I/O | {} points ({}), {} unbound, {} finding(s){} |",
                    io.points,
                    if kinds.is_empty() {
                        "none".to_string()
                    } else {
                        kinds.join(", ")
                    },
                    io.unbound,
                    io.findings.len(),
                    if errors > 0 {
                        format!(", **{errors} error(s)**")
                    } else {
                        String::new()
                    }
                );
            }
            None => {
                let _ = writeln!(
                    out,
                    "| I/O | not derived: {} |",
                    self.io_error.as_deref().unwrap_or("unknown error")
                );
            }
        }
        let totals: Vec<String> = self
            .bom
            .totals
            .iter()
            .map(|(k, v)| format!("{k} {}", num(*v)))
            .collect();
        let _ = writeln!(
            out,
            "| BOM | {} lines, {} unidentified{} |",
            self.bom.rows,
            self.bom.unidentified,
            if totals.is_empty() {
                String::new()
            } else {
                format!(", {}", totals.join(", "))
            }
        );
        if !self.scenarios.is_empty() {
            let ok = self.scenarios.iter().filter(|s| s.ok).count();
            let _ = writeln!(out, "| Scenarios | {ok}/{} passed |", self.scenarios.len());
        }
        if !self.deliverables.is_empty() {
            let _ = writeln!(
                out,
                "| Deliverables | {} files hashed |",
                self.deliverables.len()
            );
        }

        // ---- cycles ----------------------------------------------------
        for c in &self.cycles {
            let _ = writeln!(
                out,
                "\n## Cycle `{}`{}\n",
                c.name,
                c.scenario
                    .as_ref()
                    .map(|s| format!(" (scenario `{s}`)"))
                    .unwrap_or_default()
            );
            let _ = writeln!(
                out,
                "Programs: {}. Duration **{:.2} s**.\n",
                c.sequences
                    .iter()
                    .map(|s| format!("`{s}`"))
                    .collect::<Vec<_>>()
                    .join(", "),
                c.duration
            );
            if !c.robots.is_empty() {
                out.push_str("| robot | busy (s) | utilization |\n|---|---|---|\n");
                for r in &c.robots {
                    let _ = writeln!(
                        out,
                        "| {} | {:.2} | {:.0} % |",
                        r.label(),
                        r.busy,
                        r.utilization * 100.0
                    );
                }
                out.push('\n');
            }
            if let Some(cl) = &c.clearance {
                let _ = writeln!(
                    out,
                    "Min clearance {:.3} m at {:.2} s{}.\n",
                    cl.distance,
                    cl.t,
                    cl.pair
                        .as_ref()
                        .map(|(a, b)| format!(" ({a} / {b})"))
                        .unwrap_or_default()
                );
            }
            if !c.branches.is_empty() {
                let path: Vec<String> = c
                    .branches
                    .iter()
                    .map(|(s, step, arm)| format!("{s}/{step} → arm {arm}"))
                    .collect();
                let _ = writeln!(out, "Branches taken: {}.\n", path.join("; "));
            }
            out.push_str("| step | start (s) | end (s) |\n|---|---|---|\n");
            for s in &c.steps {
                let name = if c.sequences.len() > 1 {
                    format!("{}/{}", s.sequence, s.name)
                } else {
                    s.name.clone()
                };
                let _ = writeln!(out, "| {name} | {:.2} | {:.2} |", s.start, s.end);
            }
        }

        // ---- I/O -------------------------------------------------------
        if let Some(io) = &self.io {
            out.push_str("\n## I/O\n\n");
            let _ = writeln!(
                out,
                "{} points over {}: {} bound, {} unbound, {} internal, {} safety.\n",
                io.points,
                io.sequences
                    .iter()
                    .map(|s| format!("`{s}`"))
                    .collect::<Vec<_>>()
                    .join(", "),
                io.bound,
                io.unbound,
                io.internal,
                io.safety
            );
            if !io.by_kind.is_empty() {
                out.push_str("| kind | points |\n|---|---|\n");
                for (k, n) in &io.by_kind {
                    let _ = writeln!(out, "| {k} | {n} |");
                }
                out.push('\n');
            }
            if !io.nodes.is_empty() {
                out.push_str("| node | kind | bound / channels |\n|---|---|---|\n");
                for n in &io.nodes {
                    let _ = writeln!(
                        out,
                        "| {} | {} | {} / {} |",
                        n.name, n.kind, n.bound, n.channels
                    );
                }
                out.push('\n');
            }
            if !io.findings.is_empty() {
                out.push_str("Findings:\n\n");
                for f in &io.findings {
                    let _ = writeln!(out, "- **{}** `{}`: {}", f.severity, f.code, f.message);
                }
            }
        } else if let Some(err) = &self.io_error {
            let _ = writeln!(out, "\n## I/O\n\nNot derived: {err}\n");
        }

        // ---- scenarios -------------------------------------------------
        if !self.scenarios.is_empty() {
            out.push_str("\n## Scenarios\n\n| scenario | result | cycle (s) |\n|---|---|---|\n");
            for s in &self.scenarios {
                let _ = writeln!(
                    out,
                    "| {} | {} | {} |",
                    s.name,
                    if s.ok {
                        "ok".to_string()
                    } else {
                        format!("**failed** — {}", s.error.as_deref().unwrap_or(""))
                    },
                    s.duration.map(|d| format!("{d:.2}")).unwrap_or_default()
                );
            }
        }

        // ---- machines --------------------------------------------------
        if !self.machines.is_empty() {
            out.push_str(
                "\n## Machines\n\n| machine | door | stroke | drive | lanes | buttons | controller |\n|---|---|---|---|---|---|---|\n",
            );
            for m in &self.machines {
                let ident = [m.manufacturer.as_deref(), m.model.as_deref()]
                    .into_iter()
                    .flatten()
                    .collect::<Vec<_>>()
                    .join(" ");
                let machine = if ident.is_empty() {
                    m.name.clone()
                } else {
                    format!("{} ({ident})", m.name)
                };
                let (door, stroke, drive, lanes) = match &m.door {
                    Some(d) => (
                        if d.driven {
                            format!(
                                "{} (axis{})",
                                d.name,
                                d.speed.map(|v| format!(", {v:.2} m/s")).unwrap_or_default()
                            )
                        } else {
                            format!("{} (loose leaf)", d.name)
                        },
                        d.stroke_mm
                            .map(|s| format!("{} mm", num(s)))
                            .unwrap_or_else(|| "—".to_string()),
                        d.drive.clone().unwrap_or_else(|| "—".to_string()),
                        if d.lanes.is_empty() {
                            "—".to_string()
                        } else {
                            d.lanes.join(", ")
                        },
                    ),
                    None => (
                        "—".to_string(),
                        "—".to_string(),
                        "—".to_string(),
                        "—".to_string(),
                    ),
                };
                let buttons = if m.buttons.is_empty() {
                    "—".to_string()
                } else {
                    m.buttons
                        .iter()
                        .map(|b| b.rsplit('/').next().unwrap_or(b).to_string())
                        .collect::<Vec<_>>()
                        .join(", ")
                };
                let controller = match &m.controller {
                    Some(c) if !m.programs.is_empty() => format!("{c} ({})", m.programs.join(", ")),
                    Some(c) => c.clone(),
                    None => "—".to_string(),
                };
                let _ = writeln!(
                    out,
                    "| {machine} | {door} | {stroke} | {drive} | {lanes} | {buttons} | {controller} |"
                );
            }
        }

        // ---- BOM -------------------------------------------------------
        out.push_str("\n## Bill of materials\n\n");
        let _ = writeln!(
            out,
            "{} lines, {} unidentified.\n",
            self.bom.rows, self.bom.unidentified
        );
        if !self.bom.by_category.is_empty() {
            out.push_str("| category | qty |\n|---|---|\n");
            for (k, n) in &self.bom.by_category {
                let _ = writeln!(out, "| {k} | {n} |");
            }
            out.push('\n');
        }
        if !self.bom.totals.is_empty() {
            let totals: Vec<String> = self
                .bom
                .totals
                .iter()
                .map(|(k, v)| format!("{k} = {}", num(*v)))
                .collect();
            let _ = writeln!(out, "Totals: {}.\n", totals.join(", "));
        }

        // ---- footprint -------------------------------------------------
        out.push_str("\n## Footprint\n\n");
        let _ = writeln!(
            out,
            "x {:.2} … {:.2} m, y {:.2} … {:.2} m — {:.2} × {:.2} m, {:.2} m², tallest item {:.2} m.\n",
            self.footprint.min[0],
            self.footprint.max[0],
            self.footprint.min[1],
            self.footprint.max[1],
            self.footprint.width,
            self.footprint.depth,
            self.footprint.area,
            self.footprint.height
        );

        // ---- contributed sections --------------------------------------
        for s in &self.sections {
            let _ = write!(out, "\n## {}\n\n{}", s.title, s.markdown);
            if !s.markdown.ends_with('\n') {
                out.push('\n');
            }
        }

        // ---- deliverables ----------------------------------------------
        if !self.deliverables.is_empty() {
            out.push_str("\n## Deliverables\n\n| file | bytes | sha256 |\n|---|---|---|\n");
            for d in &self.deliverables {
                let _ = writeln!(
                    out,
                    "| {} | {} | {} |",
                    d.path,
                    d.bytes.map(|b| b.to_string()).unwrap_or_default(),
                    d.sha256.as_deref().unwrap_or("")
                );
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::part::{Part, PartAttr};
    use botrail_model::{Geometry, RobotModel};
    use nalgebra::{Isometry3, Vector3};
    use std::sync::Arc;

    const URDF: &str = r#"<robot name="arm">
  <link name="base"/>
  <link name="l1"><collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="l1"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/>
  </joint>
</robot>"#;

    #[test]
    fn report_gathers_bom_footprint_and_io_without_a_bake() {
        let mut scene = Scene::new(Arc::new(RobotModel::from_urdf_str(URDF).unwrap()));
        scene
            .add_obstacle(
                "table",
                Geometry::Box {
                    size: Vector3::new(1.0, 0.5, 0.7),
                },
                Isometry3::translation(1.0, 0.0, 0.35),
            )
            .unwrap();
        let mut part = Part {
            model: Some("T-1".into()),
            ..Part::default()
        };
        part.attributes
            .insert("mass_kg".into(), PartAttr::Number(30.0));
        scene.set_part("table", None, part).unwrap();
        let report = scene.cell_report(CellReportInput {
            title: None,
            sequences: None,
            cycles: Vec::new(),
            scenarios: vec![ScenarioRow {
                name: "baseline".into(),
                ok: true,
                duration: Some(1.5),
                error: None,
            }],
            sections: vec![ReportSection {
                title: "Assembly".into(),
                markdown: "Joint `lid`: 4 × M5.\n".into(),
                json: serde_json::json!({"joint": "lid", "screws": 4}),
            }],
            deliverables: vec![Deliverable {
                path: "bom.csv".into(),
                sha256: Some("abc".into()),
                bytes: Some(120),
            }],
            ground_z: 0.02,
        });
        assert_eq!(report.title, "arm cell");
        assert_eq!(report.robots.len(), 1);
        // The robot line, the controller it needs, and the table.
        assert_eq!(report.bom.rows, 3);
        assert_eq!(report.bom.unidentified, 2);
        assert_eq!(report.bom.totals.get("mass_kg"), Some(&30.0));
        assert!((report.footprint.width - 1.5).abs() < 1e-9);
        assert!((report.footprint.area - 0.75).abs() < 1e-9);
        assert!(report.io.is_some(), "{:?}", report.io_error);
        assert_eq!(report.cycle_time(None), None);
        assert_eq!(report.min_clearance(), None);
        let md = report.to_markdown();
        assert!(md.starts_with("# arm cell — cell report\n"), "{md}");
        assert!(md.contains("| Cycle time | — (no bake supplied) |"));
        assert!(
            md.contains("| BOM | 3 lines, 2 unidentified, mass_kg 30 |"),
            "{md}"
        );
        assert!(md.contains("| Scenarios | 1/1 passed |"));
        assert!(md.contains("| bom.csv | 120 | abc |"));
        let json: serde_json::Value = serde_json::from_str(&report.to_json()).unwrap();
        assert_eq!(json["footprint"]["area"], 0.75);
        assert_eq!(json["bom"]["by_category"]["part"], 1);
        assert_eq!(json["deliverables"][0]["sha256"], "abc");
    }

    /// The dual-arm fixture with a left-arm motion and a right-arm ramp
    /// fired together, then a wait on each arm.
    fn dual_cell() -> (Scene, String) {
        use crate::motion::{Segment, SegmentKind};
        use crate::seq::{Action, Condition, Sequence, Step};
        use botrail_model::RobotModel;
        use std::sync::Arc;
        let urdf = include_str!("../../../examples/assets/dual_arm_test.urdf");
        let mut scene = Scene::new(Arc::new(RobotModel::from_urdf_str(urdf).unwrap()));
        let robot = scene.robots()[0].name.clone();
        let q = {
            let model = &scene.robots()[0].model;
            model.joints[model.joint_index("left_shoulder").unwrap()]
                .q_index
                .unwrap()
        };
        let mut goal = scene.joint_positions().to_vec();
        goal[q] = 1.0;
        scene
            .add_segment_in_group(
                0,
                Some("left"),
                "left_reach",
                Segment {
                    kind: SegmentKind::Joint,
                    goal_positions: goal,
                    constraints: vec![],
                },
            )
            .unwrap();
        scene.set_sequences(vec![Sequence {
            name: "both".into(),
            steps: vec![
                Step {
                    name: "go".into(),
                    actions: vec![
                        Action::StartMotion {
                            motion: "left_reach".into(),
                        },
                        Action::StartRamp {
                            robot: None,
                            targets: vec![("right_elbow".into(), 0.8)],
                            duration: 0.5,
                            check: false,
                        },
                    ],
                    transition: Condition::GroupDone {
                        robot: robot.clone(),
                        group: "right".into(),
                    },
                    select: Vec::new(),
                },
                Step {
                    name: "both".into(),
                    actions: vec![],
                    transition: Condition::RobotDone {
                        robot: robot.clone(),
                    },
                    select: Vec::new(),
                },
            ],
        }]);
        (scene, robot)
    }

    #[test]
    fn a_dual_arm_robot_reports_each_arm() {
        use crate::rollout::RolloutOptions;
        let (scene, robot) = dual_cell();
        let tl = scene
            .simulate_sequence("both", &RolloutOptions::default())
            .unwrap();
        let report = scene.cell_report(CellReportInput {
            title: None,
            sequences: None,
            cycles: vec![CycleInput {
                name: "both".into(),
                timeline: &tl,
                clearance: None,
            }],
            scenarios: vec![],
            sections: vec![],
            deliverables: vec![],
            ground_z: 0.0,
        });
        let rows = &report.cycles[0].robots;
        let labels: Vec<String> = rows.iter().map(|r| r.label()).collect();
        assert_eq!(
            labels,
            [
                robot.clone(),
                format!("{robot}/left"),
                format!("{robot}/right")
            ]
        );
        // The 0.5 s ramp is the right arm's whole cycle; the left motion
        // outlasts it; the robot's own row merges both.
        assert!((rows[2].busy - 0.5).abs() < 1e-9, "{rows:?}");
        assert!(rows[1].busy > rows[2].busy, "{rows:?}");
        assert!(rows[0].busy >= rows[1].busy, "{rows:?}");
        let md = report.to_markdown();
        assert!(md.contains(&format!("| {robot}/right | 0.50 |")), "{md}");
        // The robot's own row carries no arm key.
        let json: serde_json::Value = serde_json::from_str(&report.to_json()).unwrap();
        assert!(json["cycles"][0]["robots"][0].get("group").is_none());
        assert_eq!(json["cycles"][0]["robots"][1]["group"], "left");
    }
}
