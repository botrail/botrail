//! Part identity — what a resident *is* commercially — and the bill of
//! materials derived from it.
//!
//! A [`Part`] carries no geometry and no behaviour: it names the thing (a
//! catalog reference, a maker, a model number, a category), counts it, and
//! holds whatever free attributes the user wants summed later (`mass_kg`,
//! `power_w`, a price). Geometry stays on the obstacle, behaviour on the
//! device, electrical identity on the I/O map. Parts exist so that a bill
//! of materials can be *derived* from the scene instead of authored beside
//! it, in the same spirit as the I/O points being derived from the
//! sequences: the user authors what is in the cell and where, and the
//! parts list falls out.
//!
//! Identity attaches to a resident by name — a robot, an obstacle or a
//! whole obstacle group (a USD subtree, a generated fence — everything
//! under `<target>/`), a sensor, a device, an I/O node — through
//! [`Scene::set_part`]. Catalog robots and tools need no authoring at all:
//! their identity is read off the [`RobotSource`](botrail_model::RobotSource)
//! provenance record.
//!
//! [`Scene::bom`] lists every piece of *equipment* the scene holds —
//! robots and their tools, conveyors, axes, vehicles, sensors, controller
//! boxes — whether or not it has been identified (an unidentified line is
//! the to-do list of a purchasing sheet), plus every obstacle or group a
//! part was pinned to. Bare obstacles are geometry (scenery, stock, a
//! workpiece pool) and are not listed unless the user says they are parts.
//!
//! What is bought but has no body in the scene — the bolts and nuts a
//! bracket takes, a fitting, a part that came in inside a CAD assembly —
//! is an *item* ([`PartTargetKind::Item`], [`Scene::set_item`]): a line of
//! the bill under a name of its own, with no resident standing for it.
//! The one tree is the name tree: an item's unit is its name's prefix
//! (`guard/hardware/bolts` is the guard's), and [`Scene::bom_by_unit`]
//! reads the same prefixes to lay the bill out unit by unit.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use serde::{Deserialize, Serialize};

use crate::iomap::IoNodeKind;
use crate::seq::{DeviceKind, SensorKind};
use crate::{Scene, SceneError};

/// A catalog package reference: the id as resolved plus, when known, the
/// dataset revision it was fetched at. `revision: None` is a hand-written
/// reference that has not been pinned (a part named by its catalog id
/// without going through `Robot.from_catalog`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct CatalogRef {
    pub id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub revision: Option<String>,
}

impl CatalogRef {
    /// `id@revision`, or the bare id when unpinned — the form BOM tables
    /// and generated scripts use.
    pub fn display(&self) -> String {
        match &self.revision {
            Some(revision) => format!("{}@{}", self.id, revision),
            None => self.id.clone(),
        }
    }

    /// Parses `id` or `id@revision`.
    pub fn parse(text: &str) -> CatalogRef {
        match text.split_once('@') {
            Some((id, revision)) if !revision.is_empty() => CatalogRef {
                id: id.to_string(),
                revision: Some(revision.to_string()),
            },
            _ => CatalogRef {
                id: text.trim_end_matches('@').to_string(),
                revision: None,
            },
        }
    }
}

/// A free part attribute: a number (summable — `mass_kg`, `power_w`, a
/// price) or a text (`ip_rating`, a note). Untagged on the wire, so a
/// project file reads `{"mass_kg": 45, "finish": "RAL 7035"}`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum PartAttr {
    Number(f64),
    Text(String),
}

impl PartAttr {
    pub fn as_number(&self) -> Option<f64> {
        match self {
            PartAttr::Number(n) => Some(*n),
            PartAttr::Text(_) => None,
        }
    }

    fn cell(&self) -> String {
        match self {
            PartAttr::Number(n) => trim_float(*n),
            PartAttr::Text(t) => t.clone(),
        }
    }
}

/// What a resident *is*: identity and count, nothing else. Every field is
/// optional so a part can be as thin as `model="GVL-1200"` and still land
/// on the BOM; the catalog reference is what `Robot.from_catalog` fills
/// in by itself.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Part {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub catalog: Option<CatalogRef>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub manufacturer: Option<String>,
    /// Model / part number.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model: Option<String>,
    /// BOM category (`conveyor`, `sensor.photoelectric`, `structure.fence`,
    /// ...). Overrides the category the resident's kind implies.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub category: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    /// How many of them this target stands for. One resident is one part
    /// by default; a group generated as twelve fence panels says 12.
    #[serde(default = "one")]
    pub qty: u32,
    /// Free attributes, summed by [`Bom::total`] when numeric. botrail
    /// never validates them.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub attributes: BTreeMap<String, PartAttr>,
}

fn one() -> u32 {
    1
}

impl Default for Part {
    fn default() -> Self {
        Part {
            catalog: None,
            manufacturer: None,
            model: None,
            category: None,
            description: None,
            qty: 1,
            attributes: BTreeMap::new(),
        }
    }
}

impl Part {
    /// True when the part names nothing that identifies a product — no
    /// catalog reference, maker or model.
    pub fn is_unidentified(&self) -> bool {
        self.catalog.is_none() && self.manufacturer.is_none() && self.model.is_none()
    }
}

/// Which kind of resident a part entry is pinned to. Kinds have separate
/// name spaces (a conveyor device and its belt slab may both be `belt`),
/// so the kind is part of the key.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum PartTargetKind {
    Robot,
    Obstacle,
    /// Every obstacle under `<target>/` — an imported subtree, a generated
    /// assembly. Counted as one line.
    Group,
    Sensor,
    Device,
    /// A camera fixture (the purchasable `sensor.camera` article).
    Camera,
    /// A LiDAR scanner (the purchasable `sensor.lidar` article).
    Lidar,
    IoNode,
    /// A cable / tube route or a clamp of the routing plan, by name — the
    /// derived line of the cable list; a pin here overlays its identity.
    Route,
    /// An end-effector in a robot's tool stack, by the name its BOM row
    /// carries (`<robot>/tool`, `<robot>/tool2`, `<robot>/tool/tool3` for
    /// a tool that is itself a stack). A catalog tool brings its own
    /// identity; a made one — a bracket welded on from a URDF string —
    /// gets it pinned here.
    Tool,
    /// An article with no body in the scene, under the name its entry gives
    /// it — a lot of bolts, a fitting, a part inside an imported assembly.
    /// Nothing stands for it but the entry itself; a
    /// [`parent`](PartEntry::parent) ties its life to a resident or group.
    Item,
}

impl PartTargetKind {
    pub fn as_str(self) -> &'static str {
        match self {
            PartTargetKind::Robot => "robot",
            PartTargetKind::Obstacle => "obstacle",
            PartTargetKind::Group => "group",
            PartTargetKind::Sensor => "sensor",
            PartTargetKind::Device => "device",
            PartTargetKind::Camera => "camera",
            PartTargetKind::Lidar => "lidar",
            PartTargetKind::IoNode => "io_node",
            PartTargetKind::Tool => "tool",
            PartTargetKind::Route => "route",
            PartTargetKind::Item => "item",
        }
    }

    pub fn parse(text: &str) -> Option<PartTargetKind> {
        Some(match text {
            "robot" => PartTargetKind::Robot,
            "obstacle" => PartTargetKind::Obstacle,
            "group" => PartTargetKind::Group,
            "sensor" => PartTargetKind::Sensor,
            "device" => PartTargetKind::Device,
            "camera" => PartTargetKind::Camera,
            "lidar" => PartTargetKind::Lidar,
            "io_node" => PartTargetKind::IoNode,
            "tool" => PartTargetKind::Tool,
            "route" => PartTargetKind::Route,
            "item" => PartTargetKind::Item,
            _ => return None,
        })
    }
}

/// How the thing behind a pin was made: the generator that built it and
/// the arguments it was called with, as plain JSON — what building it
/// again with one argument changed needs (`bt.parts.rebuild`). It is not
/// identity: re-pinning the part leaves it in place, and no table of the
/// bill shows it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PartGenerator {
    /// The generator's name (`frame_unit`).
    pub name: String,
    /// Its arguments by keyword.
    #[serde(default)]
    #[cfg_attr(feature = "ts", ts(type = "Record<string, unknown>"))]
    pub args: serde_json::Map<String, serde_json::Value>,
}

/// One authored part pinning: `part` describes the resident (or group)
/// `target` of kind `kind` — or, for an [item](PartTargetKind::Item), the
/// article `target` names by itself.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PartEntry {
    pub target: String,
    pub kind: PartTargetKind,
    pub part: Part,
    /// An item's parent: the resident or group it belongs to, an ancestor
    /// of its name (`guard` for `guard/hardware/bolts`). The item leaves
    /// the bill when its parent leaves the scene. `None` is an item that
    /// stands by itself, there until it is removed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent: Option<String>,
    /// The generator that made what this entry is pinned to, when it
    /// recorded itself.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub generator: Option<PartGenerator>,
}

/// One thing a BOM row stands for: the `(kind, name)` a part is pinned to
/// and the studio selects by. `derived` marks a line only the bill names —
/// a tool welded onto an arm (`<robot>/tool`), an arm mounted on a body
/// (`<robot>/left`), the controller an arm needs (`<robot>/controller`)
/// before a cabinet is declared — with no scene object of its own.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct BomTarget {
    pub kind: PartTargetKind,
    pub name: String,
    #[serde(default)]
    pub derived: bool,
}

/// What makes two BOM lines one product: category, catalog reference,
/// maker, model.
type MergeKey = (String, Option<String>, Option<String>, Option<String>);

/// One line of the bill of materials: identical products merged, their
/// resident names kept for traceability.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct BomRow {
    /// The unit the line belongs to — the head of its names — in a bill
    /// laid out by unit ([`Scene::bom_by_unit`]); `None` in the flat bill.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unit: Option<String>,
    /// Never empty: the part's own category or the one its resident kind
    /// implies (`manipulator`, `tool`, `conveyor`, `sensor.photoelectric`,
    /// `plc`, ..., `part` for a bare identified obstacle).
    pub category: String,
    /// The residents (or groups) this line stands for, in scene order.
    pub names: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub manufacturer: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub model: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub catalog: Option<CatalogRef>,
    pub qty: u32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub attributes: BTreeMap<String, PartAttr>,
    /// Contents per purchase unit; included items are not extra purchasing rows.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub order: Option<botrail_model::mounting::CatalogOrder>,
    /// What stands behind each entry of `names`, in the same order: the
    /// `(kind, name)` the studio selects by. Not a column of any table.
    #[serde(skip)]
    pub targets: Vec<BomTarget>,
}

impl BomRow {
    fn from_part(kind: PartTargetKind, category: &str, name: &str, part: &Part) -> BomRow {
        BomRow {
            unit: None,
            category: part
                .category
                .clone()
                .unwrap_or_else(|| category.to_string()),
            names: vec![name.to_string()],
            manufacturer: part.manufacturer.clone(),
            model: part.model.clone(),
            catalog: part.catalog.clone(),
            qty: part.qty,
            description: part.description.clone(),
            attributes: part.attributes.clone(),
            order: None,
            targets: vec![BomTarget {
                kind,
                name: name.to_string(),
                derived: false,
            }],
        }
    }

    /// Lays an authored part over a derived line: every field the part
    /// states wins, its attributes are merged in over the derived ones,
    /// and its quantity replaces the derived one.
    fn apply(&mut self, part: &Part) {
        if let Some(category) = &part.category {
            self.category = category.clone();
        }
        if part.catalog.is_some() {
            self.catalog = part.catalog.clone();
        }
        if part.manufacturer.is_some() {
            self.manufacturer = part.manufacturer.clone();
        }
        if part.model.is_some() {
            self.model = part.model.clone();
        }
        if part.description.is_some() {
            self.description = part.description.clone();
        }
        self.qty = part.qty;
        for (key, value) in &part.attributes {
            self.attributes.insert(key.clone(), value.clone());
        }
    }

    /// The identity two lines must share to be one product. `None` for an
    /// unidentified line — those never merge, each stays under its own
    /// resident name so the sheet says which one still needs a number.
    fn merge_key(&self) -> Option<MergeKey> {
        if self.catalog.is_none() && self.manufacturer.is_none() && self.model.is_none() {
            return None;
        }
        Some((
            self.category.clone(),
            self.catalog.as_ref().map(CatalogRef::display),
            self.manufacturer.clone(),
            self.model.clone(),
        ))
    }

    /// True when nothing identifies the product yet.
    pub fn is_unidentified(&self) -> bool {
        self.merge_key().is_none()
    }
}

/// The bill of materials: one row per distinct product, in scene order
/// (robots and tools, then devices, sensors, I/O nodes, then identified
/// obstacles and groups in the order their parts were pinned).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Bom {
    pub rows: Vec<BomRow>,
}

impl Bom {
    /// Σ qty × attribute over the rows that carry `key` as a number, or
    /// `None` when no row does — a missing figure must not read as zero.
    pub fn total(&self, key: &str) -> Option<f64> {
        let mut sum = None;
        for row in &self.rows {
            if let Some(value) = row.attributes.get(key).and_then(PartAttr::as_number) {
                *sum.get_or_insert(0.0) += value * f64::from(row.qty);
            }
        }
        sum
    }

    /// Every attribute key any row carries, sorted — the extra columns of
    /// the tables.
    pub fn attribute_keys(&self) -> Vec<String> {
        let mut keys: Vec<String> = self
            .rows
            .iter()
            .flat_map(|row| row.attributes.keys().cloned())
            .collect();
        keys.sort();
        keys.dedup();
        keys
    }

    /// Rows whose product is still unidentified — the to-do list.
    pub fn unidentified(&self) -> Vec<&BomRow> {
        self.rows.iter().filter(|r| r.is_unidentified()).collect()
    }

    /// Whether this bill is laid out by unit — its tables then lead with
    /// a `unit` column.
    pub fn by_unit(&self) -> bool {
        self.rows.iter().any(|row| row.unit.is_some())
    }

    fn header(&self) -> Vec<String> {
        let mut columns: Vec<String> = Vec::new();
        if self.by_unit() {
            columns.push("unit".to_string());
        }
        columns.extend(
            [
                "category",
                "manufacturer",
                "model",
                "catalog",
                "qty",
                "description",
                "names",
            ]
            .iter()
            .map(|s| s.to_string()),
        );
        columns.extend(self.attribute_keys());
        columns
    }

    fn cells(&self, row: &BomRow) -> Vec<String> {
        let mut cells = Vec::new();
        if self.by_unit() {
            cells.push(row.unit.clone().unwrap_or_default());
        }
        cells.extend([
            row.category.clone(),
            row.manufacturer.clone().unwrap_or_default(),
            row.model.clone().unwrap_or_default(),
            row.catalog
                .as_ref()
                .map(CatalogRef::display)
                .unwrap_or_default(),
            row.qty.to_string(),
            row.description.clone().unwrap_or_default(),
            row.names.join("; "),
        ]);
        for key in self.attribute_keys() {
            cells.push(
                row.attributes
                    .get(&key)
                    .map(PartAttr::cell)
                    .unwrap_or_default(),
            );
        }
        cells
    }

    /// RFC 4180 CSV: header row, one line per product, attribute columns
    /// after the fixed ones.
    pub fn to_csv(&self) -> String {
        let mut out = String::new();
        out.push_str(
            &self
                .header()
                .iter()
                .map(|c| csv_cell(c))
                .collect::<Vec<_>>()
                .join(","),
        );
        out.push('\n');
        for row in &self.rows {
            out.push_str(
                &self
                    .cells(row)
                    .iter()
                    .map(|c| csv_cell(c))
                    .collect::<Vec<_>>()
                    .join(","),
            );
            out.push('\n');
        }
        out
    }

    /// A Markdown table with a numbered first column, followed by the
    /// numeric totals when any row carries one.
    pub fn to_markdown(&self) -> String {
        let mut out = String::new();
        let header = self.header();
        out.push_str("| # | ");
        out.push_str(&header.join(" | "));
        out.push_str(" |\n|---|");
        for _ in &header {
            out.push_str("---|");
        }
        out.push('\n');
        for (i, row) in self.rows.iter().enumerate() {
            let _ = write!(out, "| {} | ", i + 1);
            out.push_str(
                &self
                    .cells(row)
                    .iter()
                    .map(|c| md_cell(c))
                    .collect::<Vec<_>>()
                    .join(" | "),
            );
            out.push_str(" |\n");
        }
        let totals: Vec<String> = self
            .attribute_keys()
            .into_iter()
            .filter_map(|key| {
                self.total(&key)
                    .map(|t| format!("{key} = {}", trim_float(t)))
            })
            .collect();
        if !totals.is_empty() {
            let _ = write!(out, "\nTotals: {}\n", totals.join(", "));
        }
        out
    }

    /// `{"rows": [...], "totals": {...}}` — the machine-readable form.
    pub fn to_json(&self) -> String {
        let totals: BTreeMap<String, f64> = self
            .attribute_keys()
            .into_iter()
            .filter_map(|key| self.total(&key).map(|t| (key, t)))
            .collect();
        let doc = serde_json::json!({ "rows": self.rows, "totals": totals });
        serde_json::to_string_pretty(&doc).expect("BOM serializes")
    }
}

fn csv_cell(text: &str) -> String {
    if text.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", text.replace('"', "\"\""))
    } else {
        text.to_string()
    }
}

fn md_cell(text: &str) -> String {
    text.replace('|', "\\|").replace('\n', " ")
}

/// A number the way a table wants it: `45`, `2.5`, `855`, never `45.0`
/// or `2.5000000001`.
fn trim_float(value: f64) -> String {
    if value.fract() == 0.0 && value.abs() < 1e15 {
        format!("{}", value as i64)
    } else {
        let s = format!("{value:.6}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    }
}

/// Where a scene name resolves for part pinning: the residents and groups
/// of that name, and the item of that name if one has been added.
fn resolve_hits(scene: &Scene, target: &str) -> Vec<PartTargetKind> {
    let mut hits = resident_hits(scene, target);
    if target_exists(scene, target, PartTargetKind::Item) {
        hits.push(PartTargetKind::Item);
    }
    hits
}

/// The residents and groups a name stands for — everything with a body or
/// a line of its own in the scene; an item is neither.
fn resident_hits(scene: &Scene, target: &str) -> Vec<PartTargetKind> {
    let mut hits = Vec::new();
    if scene.robot_index(target).is_some() {
        hits.push(PartTargetKind::Robot);
    }
    if scene.devices().iter().any(|d| d.name == target) {
        hits.push(PartTargetKind::Device);
    }
    if scene.sensors().iter().any(|s| s.name == target) {
        hits.push(PartTargetKind::Sensor);
    }
    if scene.cameras().iter().any(|c| c.name == target) {
        hits.push(PartTargetKind::Camera);
    }
    if scene.lidars().iter().any(|l| l.name == target) {
        hits.push(PartTargetKind::Lidar);
    }
    if scene.io_map().nodes.iter().any(|n| n.name == target)
        || controller_row_names(scene).iter().any(|n| n == target)
    {
        hits.push(PartTargetKind::IoNode);
    }
    if scene.routing_plan().routes.iter().any(|r| r.name == target)
        || scene
            .routing_plan()
            .supports
            .iter()
            .any(|s| s.name() == target)
    {
        hits.push(PartTargetKind::Route);
    }
    if tool_row_names(scene).iter().any(|n| n == target) {
        hits.push(PartTargetKind::Tool);
    }
    let exact = scene.obstacles().iter().any(|o| o.name == target);
    let group = scene
        .obstacles()
        .iter()
        .any(|o| crate::name_under(&o.name, target));
    // A name that is both an obstacle and the parent of others is the
    // whole assembly — the exact prim is one piece of it.
    match (exact, group) {
        (_, true) => hits.push(PartTargetKind::Group),
        (true, false) => hits.push(PartTargetKind::Obstacle),
        (false, false) => {}
    }
    hits
}

/// The names the BOM gives the tools welded onto every robot — what a
/// `PartTargetKind::Tool` part is pinned to.
fn tool_row_names(scene: &Scene) -> Vec<String> {
    scene
        .robots
        .iter()
        .flat_map(|robot| robot_lines(robot).into_iter().skip(1))
        .flat_map(|line| line.row.names)
        .collect()
}

/// The names the BOM gives the controller every arm needs
/// (`<robot>/controller`) — what a `PartTargetKind::IoNode` part is pinned
/// to before, or instead of, a `robot_controller` node being declared for
/// the arm. The name stays valid while the arm exists, so a pin survives
/// the node's declaration (the node's line then wears it).
fn controller_row_names(scene: &Scene) -> Vec<String> {
    scene
        .robots
        .iter()
        .filter(|r| needs_controller(scene, r))
        .map(|r| format!("{}/controller", r.name))
        .collect()
}

/// Whether a robot is an arm with a controller box of its own: an arm
/// from the catalog (`manipulator`), or an articulated model loaded from
/// a URDF / USD that is not the legs or the airframe of a vehicle. A
/// vehicle carries its controller on board, a positioner, a gripper or a
/// hand loaded on its own is driven by someone else's, and a frames-only
/// body is not a machine at all — none of those get a line.
fn needs_controller(scene: &Scene, robot: &crate::SceneRobot) -> bool {
    // A machine's mechanism — a machine tool's axes, a die casting
    // machine's platen and plunger — is driven by the machine's own
    // control, which is part of the machine.
    if scene.is_machine_mechanism_named(&robot.name) {
        return false;
    }
    // The vehicle rule of `bom`: legs (a gait mount), running gear (a
    // wheel mount) or the whole airframe (a rigid mount on a vehicle with
    // no body of its own) *are* the vehicle.
    if let Some(mount) = &robot.mount {
        let bodiless = scene.devices.iter().any(|d| {
            d.name == mount.device
                && matches!(&d.kind, DeviceKind::Vehicle { body, .. } if body.is_empty())
        });
        if mount.gait.is_some() || mount.drive.is_some() || bodiless {
            return false;
        }
    }
    // The catalog says what a package is; a bare model is an arm when it
    // has joints to drive.
    match catalog_of(&robot.model.source).and_then(|(_, _, meta)| meta.category.as_deref()) {
        Some(category) => category == "manipulator",
        None => !robot.model.actuated_joints.is_empty(),
    }
}

/// The catalog package an arm's identity comes from: its own, or — for
/// a composite — its base's, else the arm welded onto a bare body.
fn catalog_of(
    source: &botrail_model::RobotSource,
) -> Option<(&String, &String, &botrail_model::CatalogMeta)> {
    use botrail_model::RobotSource;
    match source {
        RobotSource::Catalog {
            id, revision, meta, ..
        } => Some((id, revision, meta)),
        RobotSource::Composite {
            base, tool, role, ..
        } => catalog_of(base).or_else(|| {
            matches!(role, botrail_model::MountRole::Arm)
                .then(|| catalog_of(tool))
                .flatten()
        }),
        RobotSource::UrdfXml(_) | RobotSource::Usd { .. } => None,
    }
}

/// Whether an order-set item is the controller (`Control Box`,
/// `Controller, teach pendant and robot cables`, `制御箱`); the earlier
/// the word, the surer — a cable named after the box it runs to loses to
/// the box.
fn controller_word_at(name: &str) -> Option<usize> {
    let lower = name.to_lowercase();
    [
        "controller",
        "control box",
        "control cabinet",
        "control unit",
        "制御箱",
        "制御装置",
        "コントローラ",
    ]
    .iter()
    .filter_map(|word| lower.find(word))
    .min()
}

/// The derived line for the controller an arm needs, `<robot>/controller`.
/// Identified from the arm's catalog provenance where it can be: the
/// controller the maker lists (`specs.controller`) when there is exactly
/// one; the arm's order set when that set includes the controller (the
/// line is then no purchase of its own — it reads as the arm's package).
/// Otherwise unidentified, with what is known in the description — the
/// candidates, the set note — so the purchasing to-do says what to ask.
fn controller_row(robot: &crate::SceneRobot) -> BomRow {
    let name = format!("{}/controller", robot.name);
    let mut row = BomRow {
        unit: None,
        category: "robot_controller".into(),
        names: vec![name.clone()],
        manufacturer: None,
        model: None,
        catalog: None,
        qty: 1,
        description: None,
        attributes: BTreeMap::new(),
        order: None,
        targets: vec![BomTarget {
            kind: PartTargetKind::IoNode,
            name,
            derived: true,
        }],
    };
    let mut notes = vec![format!("controller for {}", robot.name)];
    if let Some((id, revision, meta)) = catalog_of(&robot.model.source) {
        match meta.controllers.as_slice() {
            [] => {}
            [one] => {
                row.manufacturer = meta.manufacturer.clone();
                row.model = Some(one.clone());
            }
            many => {
                let maker = meta
                    .manufacturer
                    .as_ref()
                    .map(|m| format!("{m} "))
                    .unwrap_or_default();
                notes.push(format!("{maker}{}", many.join(" or ")));
            }
        }
        let include = meta.order.as_ref().and_then(|order| {
            order
                .includes
                .iter()
                .filter_map(|i| controller_word_at(&i.name).map(|at| (at, i)))
                .min_by_key(|(at, _)| *at)
                .map(|(_, i)| i)
        });
        if let Some(include) = include {
            row.catalog = Some(CatalogRef {
                id: id.clone(),
                revision: Some(revision.clone()),
            });
            if row.manufacturer.is_none() {
                row.manufacturer = meta.manufacturer.clone();
            }
            if row.model.is_none() {
                row.model = include.part_number.clone();
            }
            let set = meta
                .order
                .as_ref()
                .and_then(|o| o.part_number.clone())
                .or_else(|| meta.product.clone())
                .unwrap_or_else(|| robot.name.clone());
            let mut text = format!("in the {set} set: {}", include.name);
            if let Some(note) = &include.note {
                text.push_str(" — ");
                text.push_str(note);
            }
            notes.push(text);
        }
    }
    row.description = Some(notes.join("; "));
    row
}

/// The `robot_controller` node declared for an arm, if any.
fn declared_controller<'a>(scene: &'a Scene, robot: &str) -> Option<&'a crate::iomap::IoNode> {
    scene.io.nodes.iter().find(|n| {
        matches!(&n.kind, IoNodeKind::RobotController { robots } if robots.iter().any(|r| r == robot))
    })
}

fn target_exists(scene: &Scene, target: &str, kind: PartTargetKind) -> bool {
    match kind {
        PartTargetKind::Robot => scene.robot_index(target).is_some(),
        PartTargetKind::Tool => tool_row_names(scene).iter().any(|n| n == target),
        PartTargetKind::Device => scene.devices().iter().any(|d| d.name == target),
        PartTargetKind::Sensor => scene.sensors().iter().any(|s| s.name == target),
        PartTargetKind::Camera => scene.cameras().iter().any(|c| c.name == target),
        PartTargetKind::Lidar => scene.lidars().iter().any(|l| l.name == target),
        PartTargetKind::IoNode => {
            scene.io_map().nodes.iter().any(|n| n.name == target)
                || controller_row_names(scene).iter().any(|n| n == target)
        }
        PartTargetKind::Obstacle => scene.obstacles().iter().any(|o| o.name == target),
        PartTargetKind::Route => {
            scene.routing_plan().routes.iter().any(|r| r.name == target)
                || scene
                    .routing_plan()
                    .supports
                    .iter()
                    .any(|s| s.name() == target)
        }
        PartTargetKind::Group => scene
            .obstacles()
            .iter()
            .any(|o| crate::name_under(&o.name, target)),
        // An item is its own entry: it exists once it has been added.
        PartTargetKind::Item => scene
            .parts
            .iter()
            .any(|p| p.kind == PartTargetKind::Item && p.target == target),
    }
}

/// Whether an entry still has something to stand on: its target, or — for
/// an item, which is its own target — the parent it was given.
fn entry_stands(scene: &Scene, entry: &PartEntry) -> bool {
    match entry.kind {
        PartTargetKind::Item => entry
            .parent
            .as_deref()
            .is_none_or(|parent| !resident_hits(scene, parent).is_empty()),
        kind => target_exists(scene, &entry.target, kind),
    }
}

/// The unit a line belongs to: the first `depth` segments of its name
/// (`guard` for `guard/hardware/bolts`; a USD prim path's leading slash
/// is not a segment). A shorter name is its own unit.
fn unit_of(name: &str, depth: usize) -> String {
    name.trim_start_matches('/')
        .split('/')
        .take(depth.max(1))
        .collect::<Vec<_>>()
        .join("/")
}

/// The category a resident kind implies when its part states none. The
/// names follow the catalog's `category` vocabulary where one exists
/// (`manipulator`, `plc`, `io.remote`, `sensor.photoelectric`, ...).
fn device_category(kind: &DeviceKind) -> Option<&'static str> {
    match kind {
        DeviceKind::Conveyor { .. } => Some("conveyor"),
        DeviceKind::LinearAxis { .. } => Some("axis.linear"),
        DeviceKind::Vehicle { .. } => Some("vehicle"),
        DeviceKind::Lift { .. } => Some("lift"),
        // A magazine and a return chute model an endless line; they are
        // not equipment anyone buys.
        DeviceKind::Source { .. } | DeviceKind::Sink { .. } => None,
    }
}

fn sensor_category(kind: &SensorKind) -> Option<&'static str> {
    match kind {
        SensorKind::Zone { .. } => Some("sensor.area"),
        SensorKind::Beam { .. } => Some("sensor.photoelectric"),
        // The purchasable article is the *camera* (`sensor.camera`); a
        // vision sensor is judgement bound to it, and a second BOM line
        // would double-count the hardware (design/design-camera.md 判断 10).
        SensorKind::Vision { .. } => None,
        // Same rule for the scanner: the article is the *lidar*
        // (`sensor.lidar`), a field is judgement bound to it
        // (design/design-lidar.md 判断 L1).
        SensorKind::Field { .. } => None,
    }
}

fn io_node_category(kind: &IoNodeKind) -> &'static str {
    match kind {
        IoNodeKind::Plc => "plc",
        IoNodeKind::SafetyPlc => "plc.safety",
        IoNodeKind::RemoteIo => "io.remote",
        IoNodeKind::RobotController { .. } => "robot_controller",
        IoNodeKind::Other { .. } => "other",
    }
}

/// One line a robot puts on the bill, and where its body is on the robot:
/// `root` is the robot's link the article's own root is — the robot's
/// root for the machine itself, the link a tool or a mounted arm is
/// welded on by.
struct RobotLine {
    row: BomRow,
    root: String,
}

/// The BOM lines a robot's provenance implies, the machine's own first: a
/// catalog package is a fully identified line, a composite is its base
/// plus its tool(s), a bare URDF/USD robot is an unidentified line under
/// the instance name.
fn robot_lines(robot: &crate::SceneRobot) -> Vec<RobotLine> {
    let model = &robot.model;
    let mut walk = RobotWalk {
        robot: &robot.name,
        tools: 0,
        lines: Vec::new(),
    };
    walk.visit(
        &model.source,
        &robot.name,
        "robot",
        &model.links[model.root_link].name,
        "",
    );
    walk.lines
}

/// The walk down a robot's provenance that names its lines.
struct RobotWalk<'a> {
    /// The instance name every line hangs off.
    robot: &'a str,
    /// The tools met so far: they number through the whole stack
    /// (`arm/tool`, `arm/tool2`, `arm/tool2/tool3`).
    tools: usize,
    lines: Vec<RobotLine>,
}

impl RobotWalk<'_> {
    /// The target a line stands for: the first line a robot's provenance
    /// yields is the machine itself — pinned and selected by the instance
    /// name — and every later one a tool or a mounted arm only the bill
    /// names (`<robot>/tool`, `<robot>/left`), with no scene object.
    fn target(&self, name: &str) -> BomTarget {
        if self.lines.is_empty() {
            BomTarget {
                kind: PartTargetKind::Robot,
                name: self.robot.to_string(),
                derived: false,
            }
        } else {
            BomTarget {
                kind: PartTargetKind::Tool,
                name: name.to_string(),
                derived: true,
            }
        }
    }

    /// `name` is the line's own name, `root` the robot's link this part's
    /// root is, and `prefix` what the welds above it put before every one
    /// of its link names.
    fn visit(
        &mut self,
        source: &botrail_model::RobotSource,
        name: &str,
        role_category: &str,
        root: &str,
        prefix: &str,
    ) {
        use botrail_model::RobotSource;
        match source {
            RobotSource::Catalog {
                id, revision, meta, ..
            } => {
                let attributes: BTreeMap<String, PartAttr> = meta
                    .specs
                    .iter()
                    .map(|(k, v)| (k.clone(), PartAttr::Number(*v)))
                    .collect();
                let target = self.target(name);
                self.lines.push(RobotLine {
                    row: BomRow {
                        unit: None,
                        category: meta
                            .category
                            .clone()
                            .unwrap_or_else(|| role_category.to_string()),
                        names: vec![name.to_string()],
                        manufacturer: meta.manufacturer.clone(),
                        model: meta.product.clone(),
                        catalog: Some(CatalogRef {
                            id: id.clone(),
                            revision: Some(revision.clone()),
                        }),
                        qty: 1,
                        description: None,
                        attributes,
                        order: meta.order.clone(),
                        targets: vec![target],
                    },
                    root: root.to_string(),
                });
            }
            RobotSource::Composite {
                base,
                tool,
                mount,
                prefix: welded,
                role,
                group,
                ..
            } => {
                self.visit(base, name, role_category, root, prefix);
                // The welded part's own root, as the composite names it.
                let prefix = format!("{prefix}{}", welded.as_deref().unwrap_or(""));
                let root = format!("{prefix}{mount}");
                let (name, role_category) = match role {
                    // An arm bolted to a body is a robot of its own on the
                    // bill, named after its group (`pair/left`), not a tool.
                    botrail_model::MountRole::Arm => {
                        let arm = group
                            .clone()
                            .or_else(|| {
                                welded
                                    .as_deref()
                                    .map(|p| p.trim_end_matches('_').to_string())
                            })
                            .unwrap_or_else(|| "arm".to_string());
                        (format!("{name}/{arm}"), "robot")
                    }
                    botrail_model::MountRole::Tool => {
                        self.tools += 1;
                        let tool = if self.tools == 1 {
                            format!("{name}/tool")
                        } else {
                            format!("{name}/tool{}", self.tools)
                        };
                        (tool, "tool")
                    }
                };
                self.visit(tool, &name, role_category, &root, &prefix);
            }
            // A URDF that is nothing but frames — the bare body `dual_arm`
            // hangs two arms off — is not something to buy.
            RobotSource::UrdfXml(xml)
                if !xml.contains("<joint")
                    && !xml.contains("<visual")
                    && !xml.contains("<collision") => {}
            RobotSource::UrdfXml(_) | RobotSource::Usd { .. } => {
                let target = self.target(name);
                self.lines.push(RobotLine {
                    row: BomRow {
                        unit: None,
                        category: role_category.to_string(),
                        names: vec![name.to_string()],
                        manufacturer: None,
                        model: None,
                        catalog: None,
                        qty: 1,
                        description: None,
                        attributes: BTreeMap::new(),
                        order: None,
                        targets: vec![target],
                    },
                    root: root.to_string(),
                });
            }
        }
    }
}

/// The tool line each link of a robot belongs to, in link order: the name
/// of the line it came into the robot with (`arm/tool2`, `pair/right` — a
/// [`PartTargetKind::Tool`] target of the bill), `None` for the machine's
/// own links. A link is part of the article whose root it hangs from,
/// nearest first — fingers welded onto a gripper's jaws are their own
/// line, not the gripper's. What a viewer needs to say which product is
/// under the pointer: the arm, or the gripper on its flange.
pub fn link_tools(robot: &crate::SceneRobot) -> Vec<Option<String>> {
    let model = &robot.model;
    // The link each line's body starts at; the machine's own line (the
    // first) owns its links as `None`.
    let mut owner: Vec<Option<Option<String>>> = vec![None; model.links.len()];
    for (i, line) in robot_lines(robot).into_iter().enumerate() {
        if let Some(root) = model.link_index(&line.root) {
            owner[root] = Some((i > 0).then(|| line.row.names[0].clone()));
        }
    }
    let mut parent = vec![None; model.links.len()];
    for joint in &model.joints {
        parent[joint.child_link] = Some(joint.parent_link);
    }
    (0..model.links.len())
        .map(|link| {
            // Up the tree to the nearest link a line starts at; a link
            // count bounds the climb.
            let mut at = Some(link);
            for _ in 0..model.links.len() {
                let Some(i) = at else { break };
                if let Some(line) = &owner[i] {
                    return line.clone();
                }
                at = parent[i];
            }
            None
        })
        .collect()
}

/// Merges identical products, keeping first-seen order.
fn merge_rows(lines: Vec<BomRow>) -> Vec<BomRow> {
    let mut rows: Vec<BomRow> = Vec::new();
    for line in lines {
        let Some(key) = line.merge_key() else {
            rows.push(line);
            continue;
        };
        match rows
            .iter_mut()
            .find(|r| r.merge_key().as_ref() == Some(&key))
        {
            Some(row) => {
                // Derived route lines of one product add their lengths:
                // the purchase wants metres of this cable, not a count.
                let both_routes = [&*row, &line].iter().all(|r| {
                    !r.targets.is_empty()
                        && r.targets
                            .iter()
                            .all(|t| t.derived && t.kind == PartTargetKind::Route)
                });
                row.qty += line.qty;
                row.names.extend(line.names);
                row.targets.extend(line.targets);
                if row.description.is_none() {
                    row.description = line.description;
                }
                // Lines bought by the metre — a route's cable, a duct —
                // add up: the row's length is the length to buy.
                let by_length =
                    row.category.starts_with("cable.") || row.category == "pneumatic.tube";
                for (k, v) in line.attributes {
                    if (both_routes || by_length)
                        && matches!(k.as_str(), "length_m" | "purchase_length_m" | "mass_kg")
                    {
                        if let (Some(a), Some(b)) = (
                            row.attributes.get(&k).and_then(PartAttr::as_number),
                            v.as_number(),
                        ) {
                            row.attributes
                                .insert(k, PartAttr::Number(((a + b) * 1000.0).round() / 1000.0));
                            continue;
                        }
                    }
                    row.attributes.entry(k).or_insert(v);
                }
            }
            None => rows.push(line),
        }
    }
    rows
}

impl Scene {
    // ------------------------------------------------------------ authoring

    /// The authored part pinnings, in authoring order.
    pub fn parts(&self) -> &[PartEntry] {
        &self.parts
    }

    /// The part pinned to `target` (any kind), if one is.
    pub fn part(&self, target: &str) -> Option<&PartEntry> {
        self.parts.iter().find(|p| p.target == target)
    }

    /// Resolve an existing resident without adding or changing its identity.
    pub fn part_target_kind(
        &self,
        target: &str,
        kind: Option<PartTargetKind>,
    ) -> Result<PartTargetKind, SceneError> {
        Ok(match kind {
            Some(kind) => {
                if !target_exists(self, target, kind) {
                    return Err(SceneError::BadPart(format!(
                        "no {} named `{target}`",
                        kind.as_str()
                    )));
                }
                kind
            }
            None => {
                let hits = resolve_hits(self, target);
                match hits.as_slice() {
                    [one] => *one,
                    [] => {
                        return Err(SceneError::BadPart(format!(
                            "`{target}` is not a robot, tool, device, sensor, camera, lidar, \
                             I/O node, obstacle or obstacle group in this scene (an article \
                             with no body there is an item: kind=\"item\")"
                        )))
                    }
                    many => {
                        return Err(SceneError::BadPart(format!(
                            "`{target}` names several things ({}); pass kind=",
                            many.iter()
                                .map(|k| k.as_str())
                                .collect::<Vec<_>>()
                                .join(", ")
                        )))
                    }
                }
            }
        })
    }

    /// Pins a part to a resident or group by name and returns the kind it
    /// resolved to. Without `kind` the name is looked up in every name
    /// space (robot, device, sensor, I/O node, obstacle, group of
    /// obstacles under `<name>/`); a name that lives in several is an
    /// error asking for the kind. Re-pinning the same target replaces the
    /// part. `kind = Item` adds the item if there is none of that name
    /// ([`Scene::set_item`], without a parent).
    pub fn set_part(
        &mut self,
        target: &str,
        kind: Option<PartTargetKind>,
        part: Part,
    ) -> Result<PartTargetKind, SceneError> {
        if kind == Some(PartTargetKind::Item) {
            self.set_item(target, None, part)?;
            return Ok(PartTargetKind::Item);
        }
        let kind = self.part_target_kind(target, kind)?;
        if part.qty == 0 {
            return Err(SceneError::BadPart(format!(
                "part `{target}`: qty must be at least 1"
            )));
        }
        match self
            .parts
            .iter_mut()
            .find(|p| p.target == target && p.kind == kind)
        {
            Some(slot) => slot.part = part,
            None => self.parts.push(PartEntry {
                target: target.to_string(),
                kind,
                part,
                parent: None,
                generator: None,
            }),
        }
        Ok(kind)
    }

    /// Adds an item — an article with no body in the scene — to the bill
    /// under `name`, or replaces the part of the item of that name. The
    /// name places it: its unit is the name's prefix
    /// (`guard/hardware/bolts`). `parent` names the resident or group it
    /// belongs to, which must be an ancestor of the name; the item then
    /// leaves the bill when its parent leaves the scene. Without one a new
    /// item stands by itself, and an existing one keeps the parent it has.
    ///
    /// A name that already stands for a resident or a group is refused:
    /// one article is one line, pinned to what is there.
    pub fn set_item(
        &mut self,
        name: &str,
        parent: Option<&str>,
        part: Part,
    ) -> Result<(), SceneError> {
        if name.is_empty() {
            return Err(SceneError::BadPart("an item needs a name".to_string()));
        }
        if part.qty == 0 {
            return Err(SceneError::BadPart(format!(
                "part `{name}`: qty must be at least 1"
            )));
        }
        if let Some(kind) = resident_hits(self, name).first() {
            let kind = kind.as_str();
            return Err(SceneError::BadPart(format!(
                "`{name}` is a {kind} in this scene — pin the part to it (kind=\"{kind}\") \
                 rather than adding an item of the same name"
            )));
        }
        if let Some(parent) = parent {
            item_parent_ok(self, name, parent)?;
        }
        match self
            .parts
            .iter_mut()
            .find(|p| p.kind == PartTargetKind::Item && p.target == name)
        {
            Some(slot) => {
                slot.part = part;
                if let Some(parent) = parent {
                    slot.parent = Some(parent.to_string());
                }
            }
            None => self.parts.push(PartEntry {
                target: name.to_string(),
                kind: PartTargetKind::Item,
                part,
                parent: parent.map(str::to_string),
                generator: None,
            }),
        }
        Ok(())
    }

    /// Records (or, with `None`, forgets) the generator that made what the
    /// part on `target` is pinned to. `kind` picks the entry when the name
    /// carries several.
    pub fn set_part_generator(
        &mut self,
        target: &str,
        kind: Option<PartTargetKind>,
        generator: Option<PartGenerator>,
    ) -> Result<(), SceneError> {
        let mut slots = self
            .parts
            .iter_mut()
            .filter(|p| p.target == target && kind.is_none_or(|k| p.kind == k));
        match (slots.next(), slots.next()) {
            (Some(slot), None) => {
                slot.generator = generator;
                Ok(())
            }
            (None, _) => Err(SceneError::BadPart(format!("no part pinned to `{target}`"))),
            (Some(_), Some(_)) => Err(SceneError::BadPart(format!(
                "`{target}` carries several parts; pass kind="
            ))),
        }
    }

    /// Unpins the part(s) on `target`.
    pub fn remove_part(&mut self, target: &str) -> Result<(), SceneError> {
        let before = self.parts.len();
        self.parts.retain(|p| p.target != target);
        if self.parts.len() == before {
            return Err(SceneError::BadPart(format!("no part pinned to `{target}`")));
        }
        Ok(())
    }

    /// Replaces the whole pinning list (project load). Every entry must
    /// resolve.
    pub fn set_parts(&mut self, parts: Vec<PartEntry>) -> Result<(), SceneError> {
        for entry in &parts {
            if entry.kind == PartTargetKind::Item {
                if let Some(parent) = &entry.parent {
                    item_parent_ok(self, &entry.target, parent)?;
                }
            } else if !target_exists(self, &entry.target, entry.kind) {
                return Err(SceneError::BadPart(format!(
                    "part `{}`: no {} of that name",
                    entry.target,
                    entry.kind.as_str()
                )));
            }
        }
        self.parts = parts;
        Ok(())
    }

    /// Drops pinnings whose target has left the scene, and the items whose
    /// parent has. Called by the resident removals so a deleted conveyor
    /// does not linger on the BOM.
    pub(crate) fn prune_parts(&mut self) {
        let keep: Vec<bool> = self.parts.iter().map(|p| entry_stands(self, p)).collect();
        let mut it = keep.into_iter();
        self.parts.retain(|_| it.next().unwrap_or(false));
    }

    /// Follows a robot rename.
    pub(crate) fn rename_part_target(&mut self, kind: PartTargetKind, old: &str, new: &str) {
        let prefix = format!("{old}/");
        for port in &mut self.connection_plan.ports {
            if port.target_kind == kind && port.target == old {
                port.target = new.to_string();
            } else if kind == PartTargetKind::Robot
                && port.target_kind == PartTargetKind::Tool
                && port.target.starts_with(&prefix)
            {
                port.target = format!("{new}/{}", &port.target[prefix.len()..]);
            } else if kind == PartTargetKind::Robot
                && port.target_kind == PartTargetKind::IoNode
                && port.target == format!("{old}/controller")
            {
                port.target = format!("{new}/controller");
            }
            if kind == PartTargetKind::Robot {
                if let Some(io) = &mut port.io {
                    if io.point == old {
                        io.point = new.to_string();
                    }
                }
            }
        }
        for entry in &mut self.parts {
            if entry.kind == kind && entry.target == old {
                entry.target = new.to_string();
            } else if kind == PartTargetKind::Robot
                && entry.kind == PartTargetKind::Tool
                && entry.target.starts_with(&prefix)
            {
                // The tools ride the robot's name: `arm/tool` follows `arm`.
                entry.target = format!("{new}/{}", &entry.target[prefix.len()..]);
            } else if kind == PartTargetKind::Robot
                && entry.kind == PartTargetKind::IoNode
                && entry.target == format!("{old}/controller")
            {
                // So does the arm's derived controller line.
                entry.target = format!("{new}/controller");
            } else if entry.kind == PartTargetKind::Item {
                // And the items that belong to it — or, on a robot, to a
                // line that rides its name (`arm/tool`) — their names
                // with it.
                let Some(parent) = entry.parent.as_deref() else {
                    continue;
                };
                let rides = parent == old
                    || (kind == PartTargetKind::Robot && crate::name_under(parent, old));
                if rides {
                    entry.parent = Some(format!("{new}{}", &parent[old.len()..]));
                    if let Some(rest) = entry.target.strip_prefix(old) {
                        entry.target = format!("{new}{rest}");
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------ BOM

    /// The bill of materials derived from the scene: robots and tools
    /// (identity from their catalog provenance), the controller every arm
    /// needs (`<robot>/controller`, unless a `robot_controller` node
    /// declares it), conveyors / axes / vehicles, sensors, I/O nodes —
    /// each once, identified or not — plus every obstacle or group a
    /// part is pinned to, and every item. Identical products merge into
    /// one row with the quantity summed.
    pub fn bom(&self) -> Bom {
        Bom {
            rows: merge_rows(self.bom_lines()),
        }
    }

    /// The same bill laid out by unit: every line under the unit its name
    /// starts with — the first `depth` segments (`guard` for
    /// `guard/hardware/bolts`; a robot is its own unit, with its tools and
    /// its controller under it) — and identical products merged *within*
    /// a unit only, so each unit reads as what it is built from. Units
    /// come in the order their first line does, and every row says which
    /// one it is ([`BomRow::unit`]).
    pub fn bom_by_unit(&self, depth: usize) -> Bom {
        let mut units: Vec<(String, Vec<BomRow>)> = Vec::new();
        for line in self.bom_lines() {
            let unit = unit_of(line.names.first().map_or("", String::as_str), depth);
            match units.iter_mut().find(|(name, _)| *name == unit) {
                Some((_, lines)) => lines.push(line),
                None => units.push((unit, vec![line])),
            }
        }
        Bom {
            rows: units
                .into_iter()
                .flat_map(|(unit, lines)| {
                    merge_rows(lines).into_iter().map(move |mut row| {
                        row.unit = Some(unit.clone());
                        row
                    })
                })
                .collect(),
        }
    }

    /// One line per thing on the bill, before identical products merge.
    fn bom_lines(&self) -> Vec<BomRow> {
        let mut lines: Vec<BomRow> = Vec::new();
        let explicit = |kind: PartTargetKind, name: &str| -> Option<&Part> {
            self.parts
                .iter()
                .find(|p| p.kind == kind && p.target == name)
                .map(|p| &p.part)
        };

        for robot in &self.robots {
            // A machine's mechanism is not an article of its own: the
            // machine is one line (the part pinned to its body), and the
            // mechanism inside it is how that line moves — unless a part
            // is pinned to the mechanism itself.
            if self.is_machine_mechanism_named(&robot.name)
                && explicit(PartTargetKind::Robot, &robot.name).is_none()
            {
                continue;
            }
            let mut robot_rows: Vec<BomRow> = robot_lines(robot)
                .into_iter()
                .map(|line| line.row)
                .collect();
            if let Some(part) = explicit(PartTargetKind::Robot, &robot.name) {
                if let Some(first) = robot_rows.first_mut() {
                    first.apply(part);
                }
            }
            // The tools after it, each by its row name: a pinned part is
            // the identity of a made tool, or the last word on a catalog one.
            for row in robot_rows.iter_mut().skip(1) {
                if let Some(part) = row
                    .names
                    .first()
                    .and_then(|n| explicit(PartTargetKind::Tool, n))
                {
                    row.apply(part);
                }
            }
            lines.extend(robot_rows);
            // The controller the arm needs: a line of its own until a
            // `robot_controller` node declares the cabinet — that node's
            // line then stands for it (see the nodes below).
            if needs_controller(self, robot) && declared_controller(self, &robot.name).is_none() {
                let mut row = controller_row(robot);
                let name = row.names[0].clone();
                if let Some(part) = explicit(PartTargetKind::IoNode, &name) {
                    row.apply(part);
                }
                lines.push(row);
            }
        }
        for device in &self.devices {
            let part = explicit(PartTargetKind::Device, &device.name);
            // A vehicle whose machine is a robot *is* that robot: legs (a
            // gait mount), running gear (a wheel mount — a semi-humanoid,
            // even when a footprint box stands in for its body), or the
            // whole airframe (a rigid mount on a vehicle with no body of
            // its own — a UAV). One machine, listed once on the robot's
            // line — unless the device was pinned to a part of its own. An
            // AMR carrying an arm stays two rows: the chassis has a body,
            // so vehicle and rider are two products.
            let bodiless = matches!(&device.kind,
                DeviceKind::Vehicle { body, .. } if body.is_empty());
            let is_the_robot = self.robots.iter().any(|r| {
                r.mount.as_ref().is_some_and(|m| {
                    m.device == device.name && (m.gait.is_some() || m.drive.is_some() || bodiless)
                })
            });
            // A formation is how its members move together, not a machine
            // anyone buys: the members are listed, the formation is not.
            let formation = matches!(&device.kind,
                DeviceKind::Vehicle { members, body, .. } if !members.is_empty() && body.is_empty());
            if (is_the_robot || formation) && part.is_none() {
                continue;
            }
            let Some(category) = device_category(&device.kind).or(part.and(Some("device"))) else {
                continue;
            };
            let mut row = BomRow::from_part(
                PartTargetKind::Device,
                category,
                &device.name,
                &Part::default(),
            );
            if let Some(part) = part {
                row.apply(part);
            }
            lines.push(row);
        }
        for sensor in &self.sensors {
            let Some(category) = sensor_category(&sensor.kind) else {
                continue;
            };
            let mut row = BomRow::from_part(
                PartTargetKind::Sensor,
                category,
                &sensor.name,
                &Part::default(),
            );
            if let Some(part) = explicit(PartTargetKind::Sensor, &sensor.name) {
                row.apply(part);
            }
            lines.push(row);
        }
        for camera in &self.cameras {
            // The purchasable article: any vision sensors looking through
            // it are judgement, not hardware (they add no line of their
            // own — see `sensor_category`).
            let mut row = BomRow::from_part(
                PartTargetKind::Camera,
                "sensor.camera",
                &camera.name,
                &Part::default(),
            );
            if let Some(part) = explicit(PartTargetKind::Camera, &camera.name) {
                row.apply(part);
            }
            lines.push(row);
        }
        for lidar in &self.lidars {
            // The purchasable article: any field sensors sweeping through
            // it are judgement, not hardware (design/design-lidar.md 判断
            // L1 — the camera rule, applied to scanners).
            let mut row = BomRow::from_part(
                PartTargetKind::Lidar,
                "sensor.lidar",
                &lidar.name,
                &Part::default(),
            );
            if let Some(part) = explicit(PartTargetKind::Lidar, &lidar.name) {
                row.apply(part);
            }
            lines.push(row);
        }
        for node in &self.io.nodes {
            let mut row = BomRow::from_part(
                PartTargetKind::IoNode,
                io_node_category(&node.kind),
                &node.name,
                &Part::default(),
            );
            // The I/O map's own model column is the node's identity until a
            // part says otherwise.
            row.model = node.model.clone();
            if let IoNodeKind::Other { label } = &node.kind {
                row.description = Some(label.clone());
            }
            if let Some(part) = explicit(PartTargetKind::IoNode, &node.name) {
                row.apply(part);
            } else if let IoNodeKind::RobotController { robots } = &node.kind {
                // A part pinned on an arm's derived controller line
                // (`<robot>/controller`) follows the arm onto the cabinet
                // declared for it afterwards.
                if let Some(part) = robots
                    .iter()
                    .find_map(|r| explicit(PartTargetKind::IoNode, &format!("{r}/controller")))
                {
                    row.apply(part);
                }
            }
            lines.push(row);
        }
        for entry in &self.parts {
            if matches!(
                entry.kind,
                PartTargetKind::Obstacle | PartTargetKind::Group | PartTargetKind::Item
            ) {
                lines.push(BomRow::from_part(
                    entry.kind,
                    "part",
                    &entry.target,
                    &entry.part,
                ));
            }
        }
        // The cables and tubes, derived from the routing plan: the line by
        // its spec, cut and purchase length on the row; a part pinned to
        // the route's name overlays the spec's identity.
        for mut row in crate::routing::bom_rows(self) {
            if let Some(part) = row
                .names
                .first()
                .and_then(|n| explicit(PartTargetKind::Route, n))
            {
                row.apply(part);
            }
            lines.push(row);
        }
        lines
    }
}

/// An item's parent has to be there, and above the item in the name tree.
fn item_parent_ok(scene: &Scene, name: &str, parent: &str) -> Result<(), SceneError> {
    if resident_hits(scene, parent).is_empty() {
        return Err(SceneError::BadPart(format!(
            "item `{name}`: its parent `{parent}` is not a resident or a group in this scene"
        )));
    }
    if !crate::name_under(name, parent) {
        return Err(SceneError::BadPart(format!(
            "item `{name}`: its parent `{parent}` must be an ancestor of its name (`{parent}/…`)"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::iomap::IoNode;
    use crate::seq::{Device, DeviceKind, Sensor, SensorKind, SensorWatch};
    use botrail_model::{Geometry, RobotModel, RobotSource};
    use nalgebra::{Isometry3, Point3, Vector3};
    use std::sync::Arc;

    const URDF: &str = r#"<robot name="arm">
  <link name="base"/>
  <link name="l1"><collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="l1"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="1" velocity="1"/>
  </joint>
</robot>"#;

    fn scene() -> Scene {
        Scene::new(Arc::new(RobotModel::from_urdf_str(URDF).unwrap()))
    }

    fn box_geometry() -> Geometry {
        Geometry::Box {
            size: Vector3::new(0.1, 0.1, 0.1),
        }
    }

    fn part(model: &str) -> Part {
        Part {
            model: Some(model.to_string()),
            ..Part::default()
        }
    }

    fn catalog_arm(meta: botrail_model::CatalogMeta) -> Scene {
        let mut model = RobotModel::from_urdf_str(URDF).unwrap();
        let inner = std::mem::replace(&mut model.source, RobotSource::UrdfXml(String::new()));
        model.source = RobotSource::Catalog {
            allowed_collisions: Vec::new(),
            id: "fanuc/lr-mate/200id/r1".into(),
            revision: "sha".into(),
            tcp: None,
            flange: None,
            mount: None,
            grasp: Vec::new(),
            arms: Vec::new(),
            meta,
            inner: Box::new(inner),
        };
        Scene::new(Arc::new(model))
    }

    fn cabinet(name: &str, robots: &[&str]) -> IoNode {
        IoNode {
            name: name.into(),
            kind: IoNodeKind::RobotController {
                robots: robots.iter().map(|s| s.to_string()).collect(),
            },
            programs: Vec::new(),
            uplink: None,
            channels: Vec::new(),
            place: None,
            model: Some("e-Series".into()),
            monitor: false,
        }
    }

    fn include(name: &str, note: Option<&str>) -> botrail_model::mounting::OrderInclude {
        botrail_model::mounting::OrderInclude {
            name: name.into(),
            catalog: None,
            part_number: None,
            qty: 1,
            note: note.map(str::to_string),
        }
    }

    fn item(model: &str, qty: u32) -> Part {
        Part {
            model: Some(model.to_string()),
            qty,
            ..Part::default()
        }
    }

    /// A scene with the two boxes of a `guard` and one of a `base`.
    fn framed() -> Scene {
        let mut scene = scene();
        for name in ["guard/posts/p0", "guard/posts/p1", "base/legs/l0"] {
            scene
                .add_obstacle(name, box_geometry(), Isometry3::identity())
                .unwrap();
        }
        scene
    }

    #[test]
    fn an_item_is_a_line_with_no_resident() {
        let mut scene = framed();
        // Nothing in the scene is called that, and nothing needs to be.
        scene
            .set_item("guard/hardware/bolts", Some("guard"), item("CBM6-12", 16))
            .unwrap();
        scene
            .set_item("base/hardware/bolts", Some("base"), item("CBM6-12", 8))
            .unwrap();
        let bom = scene.bom();
        let bolts = bom
            .rows
            .iter()
            .find(|r| r.model.as_deref() == Some("CBM6-12"))
            .unwrap();
        // One product, the lots added up, each under its own name.
        assert_eq!(bolts.qty, 24);
        assert_eq!(
            bolts.names,
            vec![
                "guard/hardware/bolts".to_string(),
                "base/hardware/bolts".to_string()
            ]
        );
        assert_eq!(bolts.category, "part");
        assert!(bolts
            .targets
            .iter()
            .all(|t| t.kind == PartTargetKind::Item && !t.derived));
        // The name resolves to the item once it is there: a re-pin without
        // a kind replaces the part and leaves the parent alone.
        assert_eq!(
            scene
                .set_part("guard/hardware/bolts", None, item("CBM6-16", 16))
                .unwrap(),
            PartTargetKind::Item
        );
        let entry = scene.part("guard/hardware/bolts").unwrap();
        assert_eq!(entry.part.model.as_deref(), Some("CBM6-16"));
        assert_eq!(entry.parent.as_deref(), Some("guard"));
        // So does naming the kind with no parent.
        scene
            .set_part(
                "guard/hardware/bolts",
                Some(PartTargetKind::Item),
                item("CBM6-12", 16),
            )
            .unwrap();
        assert_eq!(
            scene
                .part("guard/hardware/bolts")
                .unwrap()
                .parent
                .as_deref(),
            Some("guard")
        );
        assert_eq!(scene.parts().len(), 2);
    }

    #[test]
    fn an_item_leaves_with_its_parent_and_stands_alone_without_one() {
        let mut scene = framed();
        scene
            .set_item("guard/hardware/bolts", Some("guard"), item("CBM6-12", 16))
            .unwrap();
        // A unit of nothing but items: no parent, nothing to outlive.
        scene
            .set_item("pneumatics/manifold", None, item("SY5000-8", 1))
            .unwrap();
        // The guard loses one post: it is still there, and so are its bolts.
        scene.remove_obstacle("guard/posts/p0").unwrap();
        assert_eq!(scene.parts().len(), 2);
        // It loses the last: the bolts go with it; the manifold stays.
        scene.remove_obstacle("guard/posts/p1").unwrap();
        let left: Vec<&str> = scene.parts().iter().map(|p| p.target.as_str()).collect();
        assert_eq!(left, vec!["pneumatics/manifold"]);
        scene.remove_part("pneumatics/manifold").unwrap();
        assert!(scene.parts().is_empty());
    }

    #[test]
    fn an_item_is_refused_where_something_already_stands() {
        let mut scene = framed();
        // One article, one line: what is there gets the pin.
        let err = scene
            .set_item("guard", None, item("X", 1))
            .unwrap_err()
            .to_string();
        assert!(err.contains("is a group"), "{err}");
        let err = scene
            .set_item("arm/controller", None, item("X", 1))
            .unwrap_err()
            .to_string();
        assert!(err.contains("is a io_node"), "{err}");
        // A parent has to exist and to be above the item in the name tree.
        let err = scene
            .set_item("guard/hardware/bolts", Some("fence"), item("X", 1))
            .unwrap_err()
            .to_string();
        assert!(err.contains("not a resident or a group"), "{err}");
        let err = scene
            .set_item("guard/hardware/bolts", Some("base"), item("X", 1))
            .unwrap_err()
            .to_string();
        assert!(err.contains("ancestor"), "{err}");
        assert!(scene.set_item("", None, item("X", 1)).is_err());
        assert!(scene.set_item("loose", None, item("X", 0)).is_err());
        assert!(scene.parts().is_empty());
        // And a list read back from a project is held to the same.
        let orphan = PartEntry {
            target: "guard/hardware/bolts".into(),
            kind: PartTargetKind::Item,
            part: item("X", 1),
            parent: Some("fence".into()),
            generator: None,
        };
        assert!(scene.set_parts(vec![orphan]).is_err());
    }

    #[test]
    fn items_ride_a_robot_rename() {
        let mut scene = framed();
        scene
            .set_item("arm/dress_pack", Some("arm"), item("LSH-25", 1))
            .unwrap();
        scene
            .set_item("guard/hardware/bolts", Some("guard"), item("CBM6-12", 16))
            .unwrap();
        // An item of the arm's controller line rides the same rename.
        scene
            .set_item(
                "arm/controller/cable",
                Some("arm/controller"),
                item("CBL-5M", 1),
            )
            .unwrap();
        assert_eq!(scene.rename_robot(0, "left"), "left");
        let cable = scene.part("left/controller/cable").unwrap();
        assert_eq!(cable.parent.as_deref(), Some("left/controller"));
        let entry = scene.part("left/dress_pack").unwrap();
        assert_eq!(entry.parent.as_deref(), Some("left"));
        assert!(scene.part("arm/dress_pack").is_none());
        assert!(scene.part("guard/hardware/bolts").is_some());
    }

    #[test]
    fn a_generator_record_stays_when_the_part_is_repinned() {
        let mut scene = framed();
        scene
            .set_part("guard", None, part("enclosure 965x1000x760"))
            .unwrap();
        let mut args = serde_json::Map::new();
        args.insert("template".into(), "enclosure".into());
        args.insert("size".into(), serde_json::json!([0.965, 1.0, 0.76]));
        let record = PartGenerator {
            name: "frame_unit".into(),
            args,
        };
        scene
            .set_part_generator("guard", None, Some(record.clone()))
            .unwrap();
        // The identity is the user's to overwrite; how it was made is not
        // identity, and no table shows it.
        scene.set_part("guard", None, part("our guard")).unwrap();
        let entry = scene.part("guard").unwrap();
        assert_eq!(entry.part.model.as_deref(), Some("our guard"));
        assert_eq!(entry.generator.as_ref(), Some(&record));
        assert!(!scene.bom().to_csv().contains("frame_unit"));
        // It needs a pin to ride on.
        assert!(scene
            .set_part_generator("base", None, Some(record))
            .is_err());
        scene.set_part_generator("guard", None, None).unwrap();
        assert!(scene.part("guard").unwrap().generator.is_none());
    }

    #[test]
    fn the_bill_by_unit_merges_within_a_unit_only() {
        let mut scene = framed();
        scene
            .set_item("guard/hardware/bolts", Some("guard"), item("CBM6-12", 16))
            .unwrap();
        scene
            .set_item("guard/hardware/spare", Some("guard"), item("CBM6-12", 4))
            .unwrap();
        scene
            .set_item("base/hardware/bolts", Some("base"), item("CBM6-12", 8))
            .unwrap();
        let mut plate = part("PL-1");
        plate
            .attributes
            .insert("mass_kg".into(), PartAttr::Number(2.5));
        scene.set_part("base/legs/l0", None, plate).unwrap();

        // The flat bill: one line of bolts.
        let flat = scene.bom();
        assert!(!flat.by_unit());
        let bolts = |bom: &Bom| -> Vec<(Option<String>, u32)> {
            bom.rows
                .iter()
                .filter(|r| r.model.as_deref() == Some("CBM6-12"))
                .map(|r| (r.unit.clone(), r.qty))
                .collect()
        };
        assert_eq!(bolts(&flat), vec![(None, 28)]);

        // By unit: the guard's two lots are one line of the guard, the
        // base's its own; the arm is a unit with its controller under it.
        let by_unit = scene.bom_by_unit(1);
        assert!(by_unit.by_unit());
        assert_eq!(
            bolts(&by_unit),
            vec![
                (Some("guard".to_string()), 20),
                (Some("base".to_string()), 8)
            ]
        );
        let units: Vec<&str> = by_unit
            .rows
            .iter()
            .map(|r| r.unit.as_deref().unwrap())
            .collect();
        assert_eq!(units, vec!["arm", "arm", "guard", "base", "base"]);
        assert_eq!(by_unit.rows[1].names, vec!["arm/controller".to_string()]);
        // The same things, counted the same.
        let qty = |bom: &Bom| bom.rows.iter().map(|r| r.qty).sum::<u32>();
        assert_eq!(qty(&by_unit), qty(&flat));
        assert_eq!(by_unit.total("mass_kg"), flat.total("mass_kg"));
        // The tables lead with the unit.
        let csv = by_unit.to_csv();
        assert!(
            csv.starts_with("unit,category,manufacturer,model,catalog,qty,description,names"),
            "{csv}"
        );
        assert!(csv.contains("guard,part,,CBM6-12,,20,,guard/hardware/bolts; guard/hardware/spare"));
        assert!(flat.to_csv().starts_with("category,"));
        // Two segments deep, the hardware is a unit of its own.
        let deeper = scene.bom_by_unit(2);
        assert!(deeper
            .rows
            .iter()
            .any(|r| r.unit.as_deref() == Some("guard/hardware") && r.qty == 20));
        assert_eq!(unit_of("/World/Pedestal/top", 1), "World");
        assert_eq!(unit_of("arm", 3), "arm");
    }

    #[test]
    fn robot_without_catalog_is_an_unidentified_line() {
        let scene = scene();
        let bom = scene.bom();
        // The arm, and the controller it needs.
        assert_eq!(bom.rows.len(), 2);
        assert_eq!(bom.rows[0].category, "robot");
        assert_eq!(bom.rows[0].names, vec!["arm".to_string()]);
        assert!(bom.rows[0].is_unidentified());
        assert_eq!(bom.unidentified().len(), 2);
    }

    #[test]
    fn an_arm_needs_a_controller_until_a_cabinet_is_declared() {
        let mut scene = scene();
        let bom = scene.bom();
        let ctrl = &bom.rows[1];
        assert_eq!(ctrl.category, "robot_controller");
        assert_eq!(ctrl.names, vec!["arm/controller".to_string()]);
        assert!(ctrl.is_unidentified());
        assert_eq!(ctrl.description.as_deref(), Some("controller for arm"));
        // Identity is pinned on the derived line's name, as an I/O node.
        assert_eq!(
            scene
                .set_part("arm/controller", None, part("CB3 control box"))
                .unwrap(),
            PartTargetKind::IoNode
        );
        let bom = scene.bom();
        assert_eq!(bom.rows[1].model.as_deref(), Some("CB3 control box"));
        assert_eq!(bom.unidentified().len(), 1);
        // Declaring the cabinet replaces the derived line with the node's
        // own, and the pin follows the arm onto it.
        scene.upsert_io_node(cabinet("UR", &["arm"])).unwrap();
        let bom = scene.bom();
        let controllers: Vec<&BomRow> = bom
            .rows
            .iter()
            .filter(|r| r.category == "robot_controller")
            .collect();
        assert_eq!(controllers.len(), 1);
        assert_eq!(controllers[0].names, vec!["UR".to_string()]);
        assert_eq!(controllers[0].model.as_deref(), Some("CB3 control box"));
        // The pin stays: its name is valid while the arm exists.
        assert_eq!(scene.parts().len(), 1);
        // The node's own pin is the last word.
        scene.set_part("UR", None, part("CB5")).unwrap();
        let bom = scene.bom();
        let cabinet_row = bom
            .rows
            .iter()
            .find(|r| r.category == "robot_controller")
            .unwrap();
        assert_eq!(cabinet_row.model.as_deref(), Some("CB5"));
    }

    #[test]
    fn a_catalog_arm_names_its_controller() {
        // One controller listed: the line is identified by it.
        let scene = catalog_arm(botrail_model::CatalogMeta {
            manufacturer: Some("FANUC".into()),
            product: Some("LR Mate 200iD".into()),
            category: Some("manipulator".into()),
            controllers: vec!["R-30iB Mate Plus".into()],
            ..Default::default()
        });
        let bom = scene.bom();
        let ctrl = &bom.rows[1];
        assert_eq!(ctrl.names, vec!["arm/controller".to_string()]);
        assert_eq!(ctrl.manufacturer.as_deref(), Some("FANUC"));
        assert_eq!(ctrl.model.as_deref(), Some("R-30iB Mate Plus"));
        assert!(ctrl.catalog.is_none());
        assert!(!ctrl.is_unidentified());
        // Several: nothing is chosen — the candidates go in the description
        // and the line stays on the purchasing to-do list.
        let scene = catalog_arm(botrail_model::CatalogMeta {
            manufacturer: Some("FANUC".into()),
            category: Some("manipulator".into()),
            controllers: vec!["R-30iB Plus".into(), "R-30iB Mate Plus".into()],
            ..Default::default()
        });
        let ctrl = scene.bom().rows[1].clone();
        assert!(ctrl.is_unidentified());
        assert_eq!(
            ctrl.description.as_deref(),
            Some("controller for arm; FANUC R-30iB Plus or R-30iB Mate Plus")
        );
        // In the order set: identified through the arm's package, no
        // purchase of its own.
        let scene = catalog_arm(botrail_model::CatalogMeta {
            manufacturer: Some("Doosan Robotics".into()),
            product: Some("M1509".into()),
            category: Some("manipulator".into()),
            order: Some(botrail_model::mounting::CatalogOrder {
                part_number: Some("M1509".into()),
                unit: "set".into(),
                includes: vec![
                    include("M1509 arm", None),
                    include("Robot cable 6 m (arm to controller)", None),
                    include(
                        "Controller, teach pendant and robot cables",
                        Some("requires a supplier quotation"),
                    ),
                ],
                requires: Vec::new(),
                note: None,
            }),
            ..Default::default()
        });
        let ctrl = scene.bom().rows[1].clone();
        assert_eq!(
            ctrl.catalog.as_ref().map(CatalogRef::display).as_deref(),
            Some("fanuc/lr-mate/200id/r1@sha")
        );
        assert_eq!(ctrl.manufacturer.as_deref(), Some("Doosan Robotics"));
        assert!(ctrl.model.is_none());
        assert!(!ctrl.is_unidentified());
        assert_eq!(
            ctrl.description.as_deref(),
            Some(
                "controller for arm; in the M1509 set: Controller, teach pendant and robot \
                 cables — requires a supplier quotation"
            )
        );
    }

    #[test]
    fn only_arms_get_a_controller_line() {
        // A gripper loaded on its own is driven by someone else's cabinet;
        // a vehicle carries its controller on board.
        for category in ["gripper.parallel", "vehicle.amr", "external_axis"] {
            let mut scene = catalog_arm(botrail_model::CatalogMeta {
                category: Some(category.into()),
                ..Default::default()
            });
            assert!(
                scene
                    .bom()
                    .rows
                    .iter()
                    .all(|r| r.category != "robot_controller"),
                "{category}"
            );
            assert!(scene.set_part("arm/controller", None, part("x")).is_err());
        }
    }

    #[test]
    fn a_mechanism_inside_a_machine_is_the_machines_not_an_arm() {
        // A die casting machine's platen and plunger are a robot to the
        // engine and nothing to a buyer: the machine is one line, with no
        // arm and no controller box beside it — once the group they stand
        // in is pinned as a machine.
        let mut scene = scene();
        scene.rename_robot(0, "dcm/axes");
        scene
            .add_obstacle("dcm/bed", box_geometry(), Isometry3::identity())
            .unwrap();
        let rows = |scene: &Scene| -> Vec<String> {
            scene
                .bom()
                .rows
                .iter()
                .map(|r| r.category.clone())
                .collect()
        };
        assert!(rows(&scene).contains(&"robot".to_string()));
        assert!(rows(&scene).contains(&"robot_controller".to_string()));
        assert!(!scene.is_machine_mechanism(0));
        // A group that is not a machine changes nothing ...
        let mut fixture = part("F-1");
        fixture.category = Some("structure.table".into());
        scene
            .set_part("dcm", Some(PartTargetKind::Group), fixture)
            .unwrap();
        assert!(!scene.is_machine_mechanism(0));
        // ... a machine's does.
        let mut machine = part("UB850iS2");
        machine.category = Some("machine.die_casting".into());
        scene
            .set_part("dcm", Some(PartTargetKind::Group), machine)
            .unwrap();
        assert!(scene.is_machine_mechanism(0));
        assert_eq!(rows(&scene), vec!["machine.die_casting".to_string()]);
        assert!(scene.is_own_controller(0, "whichever host runs it"));
    }

    #[test]
    fn the_controller_pin_follows_a_rename() {
        let mut scene = scene();
        scene.set_part("arm/controller", None, part("CB3")).unwrap();
        scene.rename_robot(0, "r1");
        assert_eq!(scene.parts()[0].target, "r1/controller");
        let bom = scene.bom();
        assert_eq!(bom.rows[1].names, vec!["r1/controller".to_string()]);
        assert_eq!(bom.rows[1].model.as_deref(), Some("CB3"));
    }

    #[test]
    fn set_part_resolves_kind_and_identifies_the_line() {
        let mut scene = scene();
        let mut p = part("M-20iD/25");
        p.manufacturer = Some("FANUC".into());
        p.attributes
            .insert("mass_kg".into(), PartAttr::Number(250.0));
        assert_eq!(
            scene.set_part("arm", None, p).unwrap(),
            PartTargetKind::Robot
        );
        let bom = scene.bom();
        assert_eq!(bom.rows[0].manufacturer.as_deref(), Some("FANUC"));
        assert_eq!(bom.rows[0].model.as_deref(), Some("M-20iD/25"));
        assert_eq!(bom.total("mass_kg"), Some(250.0));
        assert_eq!(bom.total("price"), None);
    }

    #[test]
    fn identical_products_merge_and_unidentified_do_not() {
        let mut scene = scene();
        for name in ["table_a", "table_b", "table_c"] {
            scene
                .add_obstacle(name, box_geometry(), Isometry3::identity())
                .unwrap();
        }
        // Two identified as the same table, one left bare (not a part at
        // all — bare obstacles are geometry).
        let mut p = part("HFS8-1200");
        p.attributes
            .insert("mass_kg".into(), PartAttr::Number(30.0));
        scene.set_part("table_a", None, p.clone()).unwrap();
        scene.set_part("table_b", None, p).unwrap();
        // Two unidentified sensors stay two lines.
        for name in ["eye_1", "eye_2"] {
            scene
                .upsert_sensor(Sensor {
                    name: name.into(),
                    kind: SensorKind::Beam {
                        from: Point3::origin(),
                        to: Point3::new(1.0, 0.0, 0.0),
                        radius: 0.01,
                    },
                    watch: SensorWatch::All,
                    mount: None,
                    ids: None,
                })
                .unwrap();
        }
        let bom = scene.bom();
        let tables: Vec<&BomRow> = bom.rows.iter().filter(|r| r.category == "part").collect();
        assert_eq!(tables.len(), 1);
        assert_eq!(tables[0].qty, 2);
        assert_eq!(
            tables[0].names,
            vec!["table_a".to_string(), "table_b".to_string()]
        );
        assert_eq!(bom.total("mass_kg"), Some(60.0));
        let eyes: Vec<&BomRow> = bom
            .rows
            .iter()
            .filter(|r| r.category == "sensor.photoelectric")
            .collect();
        assert_eq!(eyes.len(), 2);
    }

    #[test]
    fn group_prefix_is_one_line_and_ambiguity_needs_a_kind() {
        let mut scene = scene();
        for name in ["env/Pedestal/Column", "env/Pedestal/Plate"] {
            scene
                .add_obstacle(name, box_geometry(), Isometry3::identity())
                .unwrap();
        }
        assert_eq!(
            scene
                .set_part("env/Pedestal", None, part("PD-500"))
                .unwrap(),
            PartTargetKind::Group
        );
        // A device and an obstacle sharing a name is ambiguous...
        scene
            .add_obstacle("belt", box_geometry(), Isometry3::identity())
            .unwrap();
        scene.upsert_device(Device {
            name: "belt".into(),
            kind: DeviceKind::Conveyor {
                zone_pose: Isometry3::identity(),
                zone_size: Vector3::new(1.0, 1.0, 1.0),
                velocity: Vector3::new(0.1, 0.0, 0.0),
                running: false,
                encoder: false,
            },
        });
        assert!(matches!(
            scene.set_part("belt", None, part("GVL")),
            Err(SceneError::BadPart(_))
        ));
        // ...until the kind is named.
        scene
            .set_part("belt", Some(PartTargetKind::Device), part("GVL-1200"))
            .unwrap();
        let bom = scene.bom();
        let conveyor = bom.rows.iter().find(|r| r.category == "conveyor").unwrap();
        assert_eq!(conveyor.model.as_deref(), Some("GVL-1200"));
        assert_eq!(bom.rows.iter().filter(|r| r.category == "part").count(), 1);
        // Unknown names are rejected.
        assert!(scene.set_part("nothing", None, part("x")).is_err());
    }

    #[test]
    fn rows_say_what_they_stand_for() {
        // A catalog arm sold as a set with its control box: the machine is
        // the robot's own line, selected by the instance name; the
        // controller a derived line nothing in the scene stands for.
        let mut scene = catalog_arm(botrail_model::CatalogMeta {
            manufacturer: Some("Universal Robots".into()),
            product: Some("UR5e".into()),
            category: Some("manipulator".into()),
            order: Some(botrail_model::mounting::CatalogOrder {
                part_number: None,
                unit: "set".into(),
                includes: vec![include("Control Box", None)],
                requires: Vec::new(),
                note: None,
            }),
            ..Default::default()
        });
        scene.upsert_device(Device {
            name: "belt".into(),
            kind: DeviceKind::Conveyor {
                zone_pose: Isometry3::identity(),
                zone_size: Vector3::new(1.0, 1.0, 1.0),
                velocity: Vector3::new(0.1, 0.0, 0.0),
                running: false,
                encoder: false,
            },
        });
        for name in ["fence/0", "fence/1", "post"] {
            scene
                .add_obstacle(name, box_geometry(), Isometry3::identity())
                .unwrap();
        }
        // A group pin and an obstacle pin of one product merge into one
        // row that stands for both targets.
        scene.set_part("fence", None, part("FP-1000")).unwrap();
        scene.set_part("post", None, part("FP-1000")).unwrap();
        let bom = scene.bom();
        let targets: Vec<(&str, &str, bool)> = bom
            .rows
            .iter()
            .flat_map(|r| {
                r.targets
                    .iter()
                    .map(|t| (t.kind.as_str(), t.name.as_str(), t.derived))
            })
            .collect();
        assert_eq!(
            targets,
            vec![
                ("robot", "arm", false),
                ("io_node", "arm/controller", true),
                ("device", "belt", false),
                ("group", "fence", false),
                ("obstacle", "post", false),
            ]
        );
        for row in &bom.rows {
            assert_eq!(row.targets.len(), row.names.len(), "{:?}", row.names);
        }
        // The set's controller is identified through the arm's package.
        assert!(!bom.rows[1].is_unidentified());
        assert!(bom.rows[2].is_unidentified());
    }

    /// A gripper on an adapter plate on the arm, a finger bolted to its
    /// jaw: every link is on the line of the article it came with, under
    /// the name the bill gives that line — and the machine's own links say
    /// nothing. The wire carries the same.
    #[test]
    fn links_name_the_tool_line_they_came_with() {
        let part = |xml: &str| RobotModel::from_urdf_str(xml).unwrap();
        let adapter = part(
            r#"<robot name="adapter">
  <link name="plate"><collision><geometry><box size="0.05 0.05 0.01"/></geometry></collision></link>
  <link name="plate_tcp"/>
  <joint name="plate_tcp_joint" type="fixed"><parent link="plate"/><child link="plate_tcp"/></joint>
</robot>"#,
        );
        let gripper = part(
            r#"<robot name="gripper">
  <link name="mount"><collision><geometry><box size="0.04 0.04 0.04"/></geometry></collision></link>
  <link name="jaw"/>
  <joint name="slide" type="prismatic">
    <parent link="mount"/><child link="jaw"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="0.01" effort="1" velocity="1"/>
  </joint>
</robot>"#,
        );
        let finger = part(
            r#"<robot name="finger">
  <link name="finger"><collision><geometry><box size="0.01 0.01 0.05"/></geometry></collision></link>
</robot>"#,
        );
        let hand = gripper
            .mount(
                &finger,
                "jaw",
                Isometry3::identity(),
                Some("left_"),
                botrail_model::MountRole::Arm,
                None,
            )
            .unwrap();
        let robot = part(URDF)
            .attach_tool(
                &adapter,
                Some("l1"),
                None,
                Isometry3::identity(),
                Some("plate_tcp"),
                None,
                None,
            )
            .unwrap()
            .attach_tool(
                &hand,
                Some("plate_tcp"),
                None,
                Isometry3::identity(),
                None,
                Some("g_"),
                None,
            )
            .unwrap();
        let scene = Scene::new(Arc::new(robot));
        let robot = &scene.robots()[0];
        let links: Vec<(&str, Option<String>)> = robot
            .model
            .links
            .iter()
            .map(|l| l.name.as_str())
            .zip(link_tools(robot))
            .collect();
        let tool = |name: &str| Some(name.to_string());
        assert_eq!(
            links,
            vec![
                ("base", None),
                ("l1", None),
                ("plate", tool("arm/tool")),
                ("plate_tcp", tool("arm/tool")),
                ("g_mount", tool("arm/tool2")),
                ("g_jaw", tool("arm/tool2")),
                ("g_left_finger", tool("arm/tool2/left")),
            ]
        );
        // Every name is a tool line of the bill, and every tool line of
        // the bill has links.
        let mut named: Vec<String> = links.iter().filter_map(|(_, t)| t.clone()).collect();
        named.dedup();
        let on_the_bill: Vec<String> = scene
            .bom()
            .rows
            .iter()
            .flat_map(|r| &r.targets)
            .filter(|t| t.kind == PartTargetKind::Tool)
            .map(|t| t.name.clone())
            .collect();
        assert_eq!(named, on_the_bill);

        let wire = crate::wire::SceneDescriptionMsg::from_scene(
            &scene,
            |_| (String::new(), String::new()),
            |_| None,
        );
        let sent: Vec<Option<&str>> = wire.robots[0]
            .links
            .iter()
            .map(|l| l.tool.as_deref())
            .collect();
        assert_eq!(
            sent,
            links.iter().map(|(_, t)| t.as_deref()).collect::<Vec<_>>()
        );
        // A machine's own link carries no `tool` key at all.
        let json = serde_json::to_value(&wire.robots[0].links[0]).unwrap();
        assert!(json.get("tool").is_none(), "{json}");
    }

    /// Two arms on a bare body: the body is nothing to buy, so the first
    /// arm is the robot's own line and only the second is named.
    #[test]
    fn a_mounted_arm_is_named_and_the_first_is_the_robot() {
        let arm = RobotModel::from_urdf_str(URDF).unwrap();
        let pair = RobotModel::dual_arm(
            None,
            &arm,
            &arm,
            None,
            Isometry3::identity(),
            None,
            Isometry3::translation(0.0, 0.5, 0.0),
        )
        .unwrap();
        let scene = Scene::new(Arc::new(pair));
        let robot = &scene.robots()[0];
        let name = robot.name.clone();
        let links: Vec<(&str, Option<String>)> = robot
            .model
            .links
            .iter()
            .map(|l| l.name.as_str())
            .zip(link_tools(robot))
            .collect();
        let right = Some(format!("{name}/right"));
        assert_eq!(
            links,
            vec![
                ("body", None),
                ("left_base", None),
                ("left_l1", None),
                ("right_base", right.clone()),
                ("right_l1", right),
            ]
        );
    }

    #[test]
    fn removing_the_resident_drops_its_part() {
        let mut scene = scene();
        scene
            .add_obstacle("g/a", box_geometry(), Isometry3::identity())
            .unwrap();
        scene.set_part("g", None, part("G-1")).unwrap();
        assert_eq!(scene.parts().len(), 1);
        scene.remove_obstacle("g/a").unwrap();
        assert!(scene.parts().is_empty());
        assert!(scene.remove_part("g").is_err());
    }

    #[test]
    fn tables_render() {
        let mut scene = scene();
        let mut p = part("A, \"quoted\"");
        p.attributes.insert("mass_kg".into(), PartAttr::Number(2.5));
        p.attributes
            .insert("note".into(), PartAttr::Text("x|y".into()));
        scene.set_part("arm", None, p).unwrap();
        let bom = scene.bom();
        let csv = bom.to_csv();
        assert!(csv.starts_with(
            "category,manufacturer,model,catalog,qty,description,names,mass_kg,note\n"
        ));
        assert!(csv.contains("\"A, \"\"quoted\"\"\""));
        let md = bom.to_markdown();
        assert!(md.contains("x\\|y"));
        assert!(md.contains("Totals: mass_kg = 2.5"));
        let json: serde_json::Value = serde_json::from_str(&bom.to_json()).unwrap();
        assert_eq!(json["totals"]["mass_kg"], 2.5);
        assert_eq!(json["rows"][0]["model"], "A, \"quoted\"");
    }

    #[test]
    fn catalog_ref_parses_pinned_and_bare() {
        assert_eq!(
            CatalogRef::parse("keyence/pz-g61n@abc"),
            CatalogRef {
                id: "keyence/pz-g61n".into(),
                revision: Some("abc".into())
            }
        );
        assert_eq!(
            CatalogRef::parse("keyence/pz-g61n"),
            CatalogRef {
                id: "keyence/pz-g61n".into(),
                revision: None
            }
        );
        assert_eq!(CatalogRef::parse("a@").display(), "a");
    }
}
