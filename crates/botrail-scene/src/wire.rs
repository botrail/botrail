//! JSON wire protocol between the botrail server and the studio UI.
//!
//! Messages (tagged with `"type"`):
//! - server -> client: `scene_init` (per-robot descriptions), `obstacles`
//!   (full obstacle list, resent on every change), `state` (per-robot joint
//!   positions and link poses, collision pairs, min obstacle distance)
//! - client -> server: `set_joint_positions`, `set_tcp_target`,
//!   `add_obstacle`, `update_obstacle_pose`, `update_obstacle_geometry`,
//!   `remove_obstacle`
//!
//! Robot addressing: server -> client messages carry the robot **instance
//! name** (`RobotDescMsg::name`) as the scope key; client -> server messages
//! take `robot: Option<String>` where `None` means the first robot (kept for
//! pre-multi-robot clients).

use std::collections::BTreeMap;
use std::path::Path;

use nalgebra::{Isometry3, Vector3};
use serde::{Deserialize, Serialize};

use crate::Scene;
use botrail_collide::ColliderId;
use botrail_model::{Geometry, JointType};

/// Position + quaternion (x, y, z, w), in meters / world frame unless noted.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PoseMsg {
    pub position: [f64; 3],
    pub quaternion: [f64; 4],
}

impl From<&Isometry3<f64>> for PoseMsg {
    fn from(iso: &Isometry3<f64>) -> Self {
        let t = iso.translation;
        let q = iso.rotation.coords;
        PoseMsg {
            position: [t.x, t.y, t.z],
            quaternion: [q.x, q.y, q.z, q.w],
        }
    }
}

impl From<&PoseMsg> for Isometry3<f64> {
    fn from(msg: &PoseMsg) -> Self {
        let [x, y, z, w] = msg.quaternion;
        let rotation = nalgebra::Unit::try_new(nalgebra::Quaternion::new(w, x, y, z), 1e-9)
            .unwrap_or_else(nalgebra::UnitQuaternion::identity);
        Isometry3::from_parts(
            nalgebra::Translation3::new(msg.position[0], msg.position[1], msg.position[2]),
            rotation,
        )
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum GeometryMsg {
    Box {
        size: [f64; 3],
    },
    Cylinder {
        radius: f64,
        length: f64,
    },
    Sphere {
        radius: f64,
    },
    Mesh {
        /// URL the studio can fetch the mesh from (e.g. `/meshes/0`).
        url: String,
        /// Lower-case file extension so the client can pick a loader.
        ext: String,
        scale: [f64; 3],
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct VisualMsg {
    /// Link-local transform of this shape.
    pub origin: PoseMsg,
    pub geometry: GeometryMsg,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub visual_asset: Option<VisualAssetMsg>,
    /// The colour the robot file authored for this visual (URDF material
    /// or USD `displayColor`), linear RGB. Absent — the common case for
    /// robots that name no materials — leaves the viewer to shade the
    /// link however it tells links apart.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<[f32; 3]>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct LinkMsg {
    pub name: String,
    pub visuals: Vec<VisualMsg>,
    /// The line of the bill this link belongs to when it is not the
    /// robot's own: the tool or mounted arm it came into the robot with
    /// (`arm/tool2`), a `tool` target of the `bom` message. Absent on the
    /// machine's own links — what tells a gripper from the arm it is on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool: Option<String>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub enum JointTypeMsg {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
}

impl From<JointType> for JointTypeMsg {
    fn from(jt: JointType) -> Self {
        match jt {
            JointType::Revolute => JointTypeMsg::Revolute,
            JointType::Continuous => JointTypeMsg::Continuous,
            JointType::Prismatic => JointTypeMsg::Prismatic,
            JointType::Fixed => JointTypeMsg::Fixed,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct JointMsg {
    pub name: String,
    pub joint_type: JointTypeMsg,
    /// Index into the joint position vector; `None` for fixed and mimic
    /// joints.
    pub q_index: Option<usize>,
    /// `[lower, upper]` position limits; `None` for fixed/continuous joints.
    pub limits: Option<[f64; 2]>,
    /// Set when this joint follows another one instead of carrying a DOF.
    pub mimic: Option<JointMimicMsg>,
}

/// A joint's coupling to the joint that drives it: the joint's value is
/// `multiplier * <source position> + offset`. Clients need this to place a
/// mimic joint (a gripper's second finger) when they run their own FK.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct JointMimicMsg {
    /// Name of the driving joint; always one with a `q_index`.
    pub joint: String,
    pub multiplier: f64,
    pub offset: f64,
}

/// Reference to the robot's source USD stage, for client-side rendering
/// (three-usd-robot). Present only for USD-sourced robots on hosts that
/// serve assets.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct UsdAssetMsg {
    /// URL of the stage; relative references resolve against it.
    pub url: String,
    /// Articulation root prim path (joint/link names are prim paths).
    pub articulation_root: String,
}

/// One robot instance. The instance `name` is the scope key every
/// robot-addressed message uses from here on.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct RobotDescMsg {
    /// Scene-unique instance name.
    pub name: String,
    /// When present, the client renders the robot from this USD asset
    /// (client-side FK); the `links` visuals then serve only as fallback.
    pub usd_asset: Option<UsdAssetMsg>,
    /// World pose of the robot's root link.
    pub base_pose: PoseMsg,
    pub links: Vec<LinkMsg>,
    /// `q_index` is the robot-local DOF index.
    pub joints: Vec<JointMsg>,
    /// Suggested end-effector link for the TCP gizmo (deepest leaf link).
    pub tcp_link: Option<String>,
    /// The planning groups — the arms. One for a single-arm robot (its
    /// whole DOF, tipped at `tcp_link`); one per arm for a dual-arm robot,
    /// each with its own tip. What `group` on a client message names.
    #[serde(default)]
    pub groups: Vec<GroupMsg>,
}

/// One planning group (an arm) of a robot.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct GroupMsg {
    pub name: String,
    /// Robot-local DOF indices the group drives, ascending.
    pub joints: Vec<usize>,
    /// The link a motion of this group places (its TCP).
    pub tip_link: String,
    /// The link the group's chain hangs off.
    pub base_link: String,
    /// The arm's tool-mounting face, when declared.
    pub flange_link: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct SceneDescriptionMsg {
    pub robots: Vec<RobotDescMsg>,
}

/// A named world-frame pose (mount point / teach reference).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct FrameMsg {
    pub name: String,
    pub pose: PoseMsg,
}

/// How a piece of scenery moves (see [`crate::scenery`]).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum SceneryJointKindMsg {
    /// Turns about the axis; the position is an angle (rad).
    Hinge,
    /// Travels along the axis; the position is a distance (m).
    Slide,
}

/// A door, a drawer, a rack: the obstacles that move together on a hinge
/// or a slide, and where they stand on it.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SceneryJointMsg {
    pub name: String,
    pub kind: SceneryJointKindMsg,
    /// The obstacle the joint is mounted on: `axis` and `origin` are in
    /// its frame, so they follow it. World coordinates without one.
    #[serde(default)]
    pub base: Option<String>,
    pub axis: [f64; 3],
    /// A point on the axis.
    pub origin: [f64; 3],
    /// `[lower, upper]` of the position.
    pub range: [f64; 2],
    pub position: f64,
    /// The obstacles that move with it.
    pub objects: Vec<String>,
}

/// One cable or tube route as the studio draws and lists it: the
/// resolved centerline (bends tessellated) at the line's radius, its
/// anchors, spans and lengths, and the findings of the static checks.
/// Re-sent whenever the plan or a resident it hangs on changes. A route
/// that cannot be resolved comes with an empty centerline and `error`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct RouteMsg {
    pub name: String,
    pub spec: String,
    /// `cable` | `tube` | `hose`.
    pub kind: String,
    /// `power` | `pneumatic` | `signal` | `network`, when resolved.
    pub medium: Option<String>,
    pub carries: Vec<String>,
    pub centerline: Vec<[f64; 3]>,
    /// Half the outer diameter; a display default when the spec has none.
    pub radius_m: f64,
    /// Linear RGB, like an obstacle's.
    pub color: [f32; 3],
    pub spans: Vec<RouteSpanMsg>,
    pub anchors: Vec<RouteAnchorMsg>,
    pub length_m: f64,
    pub cut_length_m: f64,
    pub purchase_length_m: Option<f64>,
    pub findings: Vec<RouteFindingMsg>,
    pub error: Option<String>,
    /// The way as authored (what an edit replaces).
    #[serde(default)]
    pub via: Vec<crate::routing::Via>,
}

/// A support a route may pass, for the way-point editor.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct RouteSupportMsg {
    pub name: String,
    /// `duct` | `clamp` | `carrier`.
    pub kind: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct RouteSpanMsg {
    /// `fixed` | `moving` | `dressed`.
    pub kind: String,
    pub from: String,
    pub to: String,
    pub from_s: f64,
    pub to_s: f64,
    /// The rope tracks a replay of this span is named by: when the loaded
    /// cycle carries one, the rope draws the span and its design tube steps
    /// aside.
    #[serde(default)]
    pub ropes: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct RouteAnchorMsg {
    pub name: String,
    /// `port` | `clamp`.
    pub kind: String,
    pub position: [f64; 3],
    /// A port's exit direction (world, unit).
    pub exit: Option<[f64; 3]>,
    pub moving: bool,
    /// What the holder leaves the line free to do: `fixed` | `rotating`
    /// | `sliding` | `strap`.
    pub holder: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct RouteFindingMsg {
    pub severity: String,
    pub code: String,
    /// The route — or the duct / carrier a bundle finding is about.
    #[serde(default)]
    pub route: String,
    pub message: String,
    pub position: Option<[f64; 3]>,
    pub s_m: Option<f64>,
    /// When, on a baked cycle; the static checks have none.
    #[serde(default)]
    pub t_s: Option<f64>,
    /// The replayed rope the finding was read off, and the sample on it:
    /// drawn there as the cycle plays.
    #[serde(default)]
    pub rope: Option<String>,
    #[serde(default)]
    pub sample: Option<usize>,
}

/// A machine tool's control as the studio shows it: which joints are its
/// axes, and the tables an operator fills in — the page a control's
/// OFFSET key brings up.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct NcMachineMsg {
    /// The robot whose joints are the axes (the machine's name).
    pub robot: String,
    /// Where X, Y and Z are in that robot's joint vector.
    pub axes: [usize; 3],
    /// Each axis's travel `[low, high]`, machine coordinates (m).
    pub travel: [[f64; 2]; 3],
    pub work_offsets: Vec<NcWorkOffsetMsg>,
    pub tools: Vec<NcToolMsg>,
    pub m_codes: Vec<NcMCodeMsg>,
}

/// One work offset: its name (`G54`, `G154 P1`) and the machine
/// coordinates of the work zero (m).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct NcWorkOffsetMsg {
    pub name: String,
    pub xyz: [f64; 3],
}

/// One pocket of the tool table: what `H<number>` adds to Z, and the tool
/// that is in it where it was entered as a body.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct NcToolMsg {
    pub number: u32,
    /// The table's entry: gauge line to tip (m).
    pub length: f64,
    pub diameter: Option<f64>,
    /// The cutter of the body in the pocket: `flat`, `ball`, `bull_nose`
    /// or `drill`.
    pub cutter: Option<String>,
    /// The body's own length (m) — the entry's, unless somebody measured
    /// wrong.
    pub body_length: Option<f64>,
}

/// One row of the machine's M-code table: a code that is the machine's to
/// carry out, and what it does in words.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct NcMCodeMsg {
    pub code: u32,
    pub what: String,
}

/// A part program: its name and its text.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct NcProgramMsg {
    pub name: String,
    pub text: String,
}

/// One toolpath's display overlay: world-resolved polylines, split into
/// cutting (feed) and rapid strokes. The part frame is resolved server
/// side, so moving the frame re-sends the overlay.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct ToolpathOverlayMsg {
    pub name: String,
    /// Cutting polylines, each a list of `[x, y, z]` (world meters).
    pub feed: Vec<Vec<[f64; 3]>>,
    /// Rapid polylines.
    pub rapid: Vec<Vec<[f64; 3]>>,
    /// Points the last face check flagged on this path, if any — what
    /// `check_toolpath` / `check_paint` found, for the studio to draw over
    /// the strokes. Empty (and absent from older files) means unchecked or
    /// clean; the two are the same to a viewer.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub marks: Vec<PathMarkMsg>,
}

/// One flagged point on a toolpath overlay.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct PathMarkMsg {
    /// World position.
    pub position: [f64; 3],
    /// Stable snake_case tag of the finding: `unreachable`, `config_jump`,
    /// `collision` (reach check); `no_target`, `too_far`, `too_close`,
    /// `oblique` (paint check). The studio colours by tag and falls back
    /// to a neutral for tags it does not know.
    pub kind: String,
}

/// A colour key for an obstacle whose colours mean something.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LegendMsg {
    pub title: String,
    /// Swatches top to bottom; an empty label is a swatch with no text.
    pub stops: Vec<LegendStopMsg>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LegendStopMsg {
    /// Linear RGB, like every colour on the wire.
    pub color: [f32; 3],
    pub label: String,
}

impl From<&crate::Legend> for LegendMsg {
    fn from(l: &crate::Legend) -> Self {
        LegendMsg {
            title: l.title.clone(),
            stops: l
                .stops
                .iter()
                .map(|s| LegendStopMsg {
                    color: s.color,
                    label: s.label.clone(),
                })
                .collect(),
        }
    }
}

impl From<&LegendMsg> for crate::Legend {
    fn from(l: &LegendMsg) -> Self {
        crate::Legend {
            title: l.title.clone(),
            stops: l
                .stops
                .iter()
                .map(|s| crate::LegendStop {
                    color: s.color,
                    label: s.label.clone(),
                })
                .collect(),
        }
    }
}

/// Outcome of the most recent IK solve, echoed with the resulting state.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct IkStatusMsg {
    pub converged: bool,
    /// Remaining position error (m).
    pub pos_error: f64,
    /// Remaining orientation error (rad).
    pub rot_error: f64,
    /// The arm the solve spent, when the robot has several.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<String>,
}

/// Per-robot slice of a `state` message.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct RobotStateMsg {
    /// Instance name (matches `RobotDescMsg::name`).
    pub name: String,
    pub joint_positions: Vec<f64>,
    /// World pose of the robot's root link.
    pub base_pose: PoseMsg,
    /// World pose per link, aligned with `RobotDescMsg::links`.
    pub link_poses: Vec<PoseMsg>,
    /// Present on the robot an IK solve just ran for.
    pub ik_status: Option<IkStatusMsg>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ObstacleMsg {
    pub name: String,
    pub geometry: GeometryMsg,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub visual_asset: Option<Box<VisualAssetMsg>>,
    /// World pose.
    pub pose: PoseMsg,
    /// Disabled obstacles render but are excluded from collision checking.
    #[serde(default = "default_true")]
    pub enabled: bool,
    /// Invisible obstacles still collide; they are simply not drawn. Files
    /// written before this existed have every obstacle visible, which is
    /// what they meant.
    #[serde(default = "default_true")]
    pub visible: bool,
    /// A walkable top face — a stair tread, a mezzanine slab: footfalls of
    /// a walking machine snap onto it. Files written before this existed
    /// have no walkable surfaces, which is what they meant.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub walkable: bool,
    /// A stopper for conveyed parts: the belt advection stops a part
    /// short of it. Files written before this existed have none.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub stopper: bool,
    /// Display colour, linear RGB, from the scene file's
    /// `primvars:displayColor`. Absent means "no authored appearance": the
    /// studio then draws the obstacle as a neutral collision proxy.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<[f32; 3]>,
    /// How the surface takes light. Absent means "no authored appearance",
    /// same as `color`: the studio picks. Projects written before this
    /// existed simply have no material, which is the same thing.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<MaterialMsg>,
    /// What the colours mean, when they mean something (a film map's
    /// micron ramp). Absent for ordinary scenery.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub legend: Option<LegendMsg>,
    /// Present while the obstacle is attached to (grasped by) a robot link.
    #[serde(default)]
    pub attached_to: Option<AttachmentMsg>,
    /// Authored physics properties. Absent for ordinary scenery — files
    /// written before this existed simply have none, which is what they
    /// meant.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physics: Option<PhysicsMsg>,
}

/// Metalness/roughness, the pair every viewer botrail hands a scene to
/// already speaks (glTF, USD Preview Surface, three.js).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct MaterialMsg {
    pub metalness: f32,
    pub roughness: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub opacity: Option<f32>,
    /// A surface pattern the studio draws over the colour: `wood`,
    /// `checker_plate` or `plastic`. A name this build does not know is
    /// dropped on the way in, so a newer project still opens.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finish: Option<String>,
}

/// Authored physics of an obstacle (design-physics.md). Inert on a
/// kinematic bake: absent props — and present ones, when `physics` is not
/// requested — leave the obstacle the static body it always was.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct PhysicsMsg {
    /// A dynamic body: gravity, contact and friction own its pose during a
    /// physics bake. (Kinematic bodies are rollout-internal — robot links,
    /// device-driven scenery — and never authored on an obstacle.)
    pub dynamic: bool,
    /// Total mass in kg; absent derives it from the collision shape's
    /// volume at 1000 kg/m³.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<f64>,
    pub friction: f64,
    pub restitution: f64,
    pub linear_damping: f64,
    pub angular_damping: f64,
    /// Continuous collision detection, for small fast parts.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub ccd: bool,
}

impl From<&botrail_physics::BodyProps> for PhysicsMsg {
    fn from(p: &botrail_physics::BodyProps) -> Self {
        PhysicsMsg {
            dynamic: p.kind == botrail_physics::BodyKind::Dynamic,
            mass: p.mass,
            friction: p.material.friction,
            restitution: p.material.restitution,
            linear_damping: p.linear_damping,
            angular_damping: p.angular_damping,
            ccd: p.ccd,
        }
    }
}

impl From<&PhysicsMsg> for botrail_physics::BodyProps {
    fn from(m: &PhysicsMsg) -> Self {
        botrail_physics::BodyProps {
            kind: if m.dynamic {
                botrail_physics::BodyKind::Dynamic
            } else {
                botrail_physics::BodyKind::Static
            },
            mass: m.mass,
            material: botrail_physics::PhysicsMaterial {
                friction: m.friction,
                restitution: m.restitution,
            },
            linear_damping: m.linear_damping,
            angular_damping: m.angular_damping,
            ccd: m.ccd,
            // Stated mass properties are a robot link's (from its model),
            // never an obstacle's wire message.
            mass_properties: None,
        }
    }
}

impl From<crate::Material> for MaterialMsg {
    fn from(m: crate::Material) -> Self {
        MaterialMsg {
            metalness: m.metalness,
            roughness: m.roughness,
            opacity: m.opacity,
            finish: m.finish.map(|f| f.as_str().to_string()),
        }
    }
}

impl From<MaterialMsg> for crate::Material {
    fn from(m: MaterialMsg) -> Self {
        crate::Material::new(m.metalness, m.roughness)
            .with_opacity(m.opacity)
            .with_finish(m.finish.as_deref().and_then(crate::Finish::parse))
    }
}

fn default_true() -> bool {
    true
}

/// Attachment state of a grasped obstacle (see `ObstacleMsg::attached_to`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct AttachmentMsg {
    /// Carrying robot instance name; `None` means the first robot.
    #[serde(default)]
    pub robot: Option<String>,
    /// Carrying link name.
    pub link: String,
    /// Fixed relative pose: `link ← object`.
    pub grasp: PoseMsg,
    /// Links allowed to touch the object (carrying link, gripper fingers).
    pub touch_links: Vec<String>,
}

/// One side of a collision pair.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub enum ColliderRefMsg {
    Link {
        /// Owning robot instance name.
        robot: String,
        name: String,
    },
    Obstacle {
        name: String,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct CollisionPairMsg {
    pub a: ColliderRefMsg,
    pub b: ColliderRefMsg,
}

/// A time-parameterized trajectory, uniformly sampled for playback.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct TrajectoryMsg {
    pub duration: f64,
    /// Sample timestamps (uniform except the exact final point).
    pub times: Vec<f64>,
    /// Joint positions per sample.
    pub joint_positions: Vec<Vec<f64>>,
    /// World pose of every link per sample (FK precomputed server-side).
    /// `None` for USD-rendered robots — the client applies
    /// `joint_positions` itself.
    pub link_poses: Option<Vec<Vec<PoseMsg>>>,
    /// World-pose track per attached (grasped) object, aligned with
    /// `times`. `None` when nothing is attached.
    #[serde(default)]
    pub object_tracks: Option<Vec<ObjectTrackMsg>>,
}

/// Per-sample world poses for one scene object riding the robot during
/// playback (a grasped obstacle).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct ObjectTrackMsg {
    /// Obstacle name.
    pub name: String,
    /// One world pose per trajectory sample — or exactly one pose for a
    /// track that never moves, which the client reads as constant — or,
    /// with `at`, only the samples that say something.
    pub poses: Vec<PoseMsg>,
    /// One flag per sample: false while the object is stowed (waiting in a
    /// magazine, or taken off the line) and should not be drawn. Empty
    /// means "always visible" — what every track was before magazines.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub visible: Vec<bool>,
    /// The sparse form of a baked track: the trajectory sample each of
    /// `poses` belongs to, rising. A sample that is not listed has the
    /// pose of the last one listed before it — nothing moved in between,
    /// or the object was not drawn there (`shown`). A part that waits most
    /// of a cycle, a stage of a part being cut that is on screen for two
    /// seconds of it, cost what they do instead of the whole grid. Empty:
    /// `poses` is per sample (or the one constant pose).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub at: Vec<u32>,
    /// With `at`, the stretches the object is drawn for, each `[first,
    /// last]` in trajectory samples; it is stowed outside them. Empty:
    /// drawn throughout. (`visible` is not sent with `at`.)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub shown: Vec<[u32; 2]>,
}

impl ObjectTrackMsg {
    /// The same track with only the samples that say something: the ends
    /// of every stretch the object rests through, every sample it moves
    /// at, and nothing of what it is stowed for. A track that moves at
    /// every sample and is always drawn stays as it is, and so does the
    /// one-pose form of one that never moves.
    pub fn sparse(mut self) -> ObjectTrackMsg {
        let n = self.poses.len();
        if n < 2 || !self.at.is_empty() {
            return self;
        }
        let hides = self.visible.len() == n && self.visible.iter().any(|v| !*v);
        let drawn = |k: usize| !hides || self.visible[k];
        let keep: Vec<usize> = (0..n)
            .filter(|&k| {
                drawn(k)
                    && (k == 0
                        || k + 1 == n
                        || !drawn(k - 1)
                        || !drawn(k + 1)
                        || self.poses[k] != self.poses[k - 1]
                        || self.poses[k] != self.poses[k + 1])
            })
            .collect();
        if !hides && keep.len() == n {
            return self;
        }
        let mut shown = Vec::new();
        if hides {
            let mut k = 0;
            while k < n {
                if drawn(k) {
                    let first = k;
                    while k + 1 < n && drawn(k + 1) {
                        k += 1;
                    }
                    shown.push([first as u32, k as u32]);
                }
                k += 1;
            }
            if shown.is_empty() {
                // Never drawn: a stretch that holds no sample.
                shown.push([1, 0]);
            }
        }
        let (at, poses): (Vec<u32>, Vec<PoseMsg>) = if keep.is_empty() {
            (vec![0], vec![self.poses[0].clone()])
        } else {
            keep.iter()
                .map(|&k| (k as u32, self.poses[k].clone()))
                .unzip()
        };
        self.at = at;
        self.poses = poses;
        self.shown = shown;
        self.visible.clear();
        self
    }
}

/// Vertex positions of one simulated cloth (a garment folded by the
/// grippers, a sheet) over a baked cycle, on the cloth's own clock: a
/// sample per step of its solver rather than per playback frame, and only
/// the two ends of a span in which it lies still. The viewer blends between
/// the samples around the playback time. A chunk of a streaming bake
/// carries the samples of its window. Produced by a cloth pass
/// (`botrail-cloth`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct ClothTrackMsg {
    /// Cloth name.
    pub name: String,
    /// Triangles over the vertex indices of `points`.
    pub triangles: Vec<[u32; 3]>,
    /// When each sample of `points` holds (s), increasing.
    pub times: Vec<f64>,
    /// One `[x, y, z]` per vertex per sample (world metres). A track with
    /// one sample never moves.
    pub points: Vec<Vec<[f32; 3]>>,
    /// Vertices a gripper holds from each sample on; empty for a cloth
    /// that is never held.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub held: Vec<Vec<u32>>,
    /// Landmark name → vertex index (a garment's hem corners, cuffs and
    /// shoulders; a sheet's corners).
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub landmarks: std::collections::BTreeMap<String, u32>,
}

/// A TCP path constraint (see `motion::Constraint`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum ConstraintMsg {
    OrientationCone {
        axis_local: [f64; 3],
        axis_world: [f64; 3],
        /// Half-angle of the cone (rad).
        angle: f64,
    },
    PositionBox {
        min: [f64; 3],
        max: [f64; 3],
    },
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum SegmentKindMsg {
    Joint,
    CartesianLine,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SegmentMsg {
    pub kind: SegmentKindMsg,
    /// Goal configuration in DOF order.
    pub goal_positions: Vec<f64>,
    pub constraints: Vec<ConstraintMsg>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct MotionMsg {
    pub name: String,
    /// Owning robot instance name; `None` means the first robot.
    #[serde(default)]
    pub robot: Option<String>,
    /// The planning group (an arm of the owner) the motion drives; `None`
    /// leaves it to the robot (its sole group, else every joint).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<String>,
    pub segments: Vec<SegmentMsg>,
}

// --------------------------------------------------- sequences (PLC-style)

/// A user-defined internal signal (PLC internal relay).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SignalDefMsg {
    pub name: String,
    pub initial: bool,
}

/// A user-defined internal word (a PLC data register).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct WordDefMsg {
    pub name: String,
    pub initial: f64,
    /// An `INT` rather than a `REAL`.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub integer: bool,
}

/// An analog input: a 4–20 mA transmitter measuring a word lane.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct AnalogMsg {
    pub name: String,
    /// The word lane measured.
    pub source: String,
    /// Engineering value at 4 mA and at 20 mA.
    pub range: [f64; 2],
    #[serde(default)]
    pub unit: String,
    /// The input module's counts at 4 mA and at 20 mA.
    pub raw: [i64; 2],
    /// The obstacle that is the transmitter's body (where its tag hangs).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub place: Option<String>,
}

/// One side of a comparison or a word expression: a word's name, or a
/// constant.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(untagged)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum OperandMsg {
    Word(String),
    Const(f64),
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum CompareOpMsg {
    #[serde(rename = ">=")]
    Ge,
    #[serde(rename = ">")]
    Gt,
    #[serde(rename = "<=")]
    Le,
    #[serde(rename = "<")]
    Lt,
    #[serde(rename = "==")]
    Eq,
    #[serde(rename = "!=")]
    Ne,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum ArithOpMsg {
    #[serde(rename = "+")]
    Add,
    #[serde(rename = "-")]
    Sub,
    #[serde(rename = "*")]
    Mul,
    #[serde(rename = "/")]
    Div,
}

/// What a word is written with: one operand, or one arithmetic
/// instruction over two.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct WordExprMsg {
    pub left: OperandMsg,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub op: Option<ArithOpMsg>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub right: Option<OperandMsg>,
}

/// A named initial-state delta — one row of the cell's test-case matrix.
/// The unmodified scene is the reserved scenario `baseline`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ScenarioMsg {
    pub name: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub signals: Vec<ScenarioSignalMsg>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub obstacles: Vec<ScenarioObstacleMsg>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<ScenarioJointsMsg>,
    /// Inputs forced for the whole run (absent in older files).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub faults: Vec<FaultMsg>,
}

/// A forced input of a scenario: a contact stuck at a value, or an open
/// wire (input level low — the functional value follows the binding's
/// polarity).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[serde(tag = "kind", rename_all = "snake_case")]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum FaultMsg {
    Stuck {
        target: String,
        value: bool,
    },
    Open {
        target: String,
    },
    /// An I/O node dropped off: every input wired on it opens.
    NodeDown {
        target: String,
    },
}

/// An internal-signal initial value a scenario overrides.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ScenarioSignalMsg {
    pub name: String,
    pub value: bool,
}

/// An obstacle pose a scenario overrides.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ScenarioObstacleMsg {
    pub name: String,
    pub pose: PoseMsg,
}

/// A robot start configuration a scenario overrides.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ScenarioJointsMsg {
    pub robot: String,
    pub positions: Vec<f64>,
}

/// A pseudo-sensor: geometric test published as a read-only input signal.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SensorMsg {
    pub name: String,
    pub kind: SensorKindMsg,
    pub watch: SensorWatchMsg,
    /// Vehicle this sensor rides on; its geometry is then read in that
    /// vehicle's frame. `None` (the usual case) is a floor fixture.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mount: Option<String>,
    /// An identification reader's table, `(obstacle, id)`: the sensor
    /// then records the word lane `<name>.id`. Absent for a plain
    /// presence sensor.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ids: Option<Vec<IdEntryMsg>>,
}

/// One row of an identification reader's table.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct IdEntryMsg {
    pub obstacle: String,
    pub id: i64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum SensorKindMsg {
    /// Presence/area sensor: ON while a watched body overlaps the box.
    Zone { pose: PoseMsg, size: [f64; 3] },
    /// Photoelectric beam: ON while the segment is interrupted.
    Beam {
        from: [f64; 3],
        to: [f64; 3],
        radius: f64,
    },
    /// Vision presence: ON while a watched body overlaps the named
    /// camera's view frustum (occlusion-tested against other obstacles).
    Vision {
        camera: String,
        /// Detection band along the view axis (m); `None` = the camera's
        /// near/far clip.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        detect_range: Option<[f64; 2]>,
        occlusion: bool,
    },
    /// Laser-scanner field: ON while a watched body crosses the named
    /// lidar's scan-plane sector (shadow-tested against other obstacles).
    Field {
        lidar: String,
        /// Field radius (m); `None` = the lidar's max range.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        range: Option<f64>,
        /// Angular window `[start, end]` in the scan frame (deg, 0 = +X,
        /// CCW); `None` = the lidar's full sweep.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        sector: Option<[f64; 2]>,
        shadowing: bool,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum SensorWatchMsg {
    Objects {
        names: Vec<String>,
    },
    AllObjects,
    /// Any robot's links trip it.
    Robot,
    /// Only the named robot instances' links trip it.
    Robots {
        names: Vec<String>,
    },
    /// Only the named arms' links trip it.
    Groups {
        groups: Vec<GroupRefMsg>,
    },
    All,
}

/// One arm of one robot, by name.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct GroupRefMsg {
    pub robot: String,
    pub group: String,
}

/// A camera: a named viewpoint with pinhole optics. Presentation only —
/// it publishes no signal (a vision sensor referencing it is the planned
/// signal path).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct CameraMsg {
    pub name: String,
    /// Show the generic housing without affecting the optics or frustum.
    #[serde(default = "default_body_visible")]
    pub body_visible: bool,
    pub mount: CameraMountMsg,
    /// Offset in the mount frame (world pose for a `world` mount).
    /// -Z is the view direction, +Y is image-up.
    pub pose: PoseMsg,
    /// Horizontal field of view, degrees.
    pub fov_deg: f64,
    /// Image size in pixels (frustum aspect, export pixel size).
    pub resolution: [u32; 2],
    pub near: f64,
    pub far: f64,
}

/// What a camera is bolted to.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum CameraMountMsg {
    /// A fixture; the pose is a world pose.
    World,
    /// Rides a vehicle device.
    Vehicle { device: String },
    /// Bolted to a robot link (a wrist camera).
    Link { robot: String, link: String },
}

/// A LiDAR scanner: a named scan origin with a planar sweep. Presentation
/// only — it publishes no signal (a field sensor referencing it is the
/// planned signal path).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LidarMsg {
    pub name: String,
    /// Show the generic housing without affecting scanning or field overlays.
    #[serde(default = "default_body_visible")]
    pub body_visible: bool,
    pub mount: LidarMountMsg,
    /// Offset in the mount frame (world pose for a `world` mount). The
    /// scan plane is local XY, angle 0 along +X, CCW toward +Y (the ROS
    /// laser frame).
    pub pose: PoseMsg,
    /// Full scan angle, degrees, up to 360.
    pub fov_deg: f64,
    /// Measuring range `[min, max]`, meters.
    pub range: [f64; 2],
    /// Angular resolution, degrees (the scan API's default step).
    pub resolution_deg: f64,
    /// Vertical channels (scan rings); `1` is a planar scanner.
    #[serde(default = "default_channels")]
    pub channels: u32,
    /// Full vertical field of view, degrees, centered on the scan
    /// plane; `0` for a planar scanner.
    #[serde(default)]
    pub vfov_deg: f64,
}

fn default_channels() -> u32 {
    1
}

fn default_body_visible() -> bool {
    true
}

/// What a LiDAR scanner is bolted to.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum LidarMountMsg {
    /// A fixture; the pose is a world pose.
    World,
    /// Rides a vehicle device.
    Vehicle { device: String },
    /// Bolted to a robot link.
    Link { robot: String, link: String },
}

/// A scripted auxiliary device commanded from sequences.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct DeviceMsg {
    pub name: String,
    pub kind: DeviceKindMsg,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum DeviceKindMsg {
    /// Advects unattached obstacles whose origin lies inside the zone.
    Conveyor {
        zone_pose: PoseMsg,
        zone_size: [f64; 3],
        velocity: [f64; 3],
        running: bool,
        /// Records the belt's travel as the word lane `<name>.encoder`.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        encoder: bool,
    },
    /// Moves the listed obstacles along `axis` within `range`; `stops`
    /// are its named positions (each a `<axis>/<stop>` input lane).
    LinearAxis {
        objects: Vec<String>,
        axis: [f64; 3],
        speed: f64,
        position: f64,
        range: [f64; 2],
        #[serde(default)]
        stops: Vec<LiftStopMsg>,
        /// Solenoid coils `(coil, stop)`: an output `<axis>/<coil>` that
        /// drives the axis to the named stop (a cylinder's valve).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        coils: Vec<CoilMsg>,
        /// Records the actual position as the word lane `<name>.encoder`.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        encoder: bool,
        /// A lifter's tray: a box in the world at `position = 0`, riding
        /// the axis, whose floor raises the loose parts it meets.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tray: Option<VehicleTrayMsg>,
    },
    /// Feeds parked carriers onto the line every `interval` seconds.
    Source {
        pool: Vec<String>,
        park: PoseMsg,
        pitch: [f64; 3],
        pose: PoseMsg,
        interval: f64,
        running: bool,
    },
    /// Returns carriers that reach its zone to `source`'s magazine.
    Sink {
        zone_pose: PoseMsg,
        zone_size: [f64; 3],
        source: String,
    },
    /// A guided transport vehicle: drives station to station along an
    /// authored path, carrying its body obstacles rigidly.
    Vehicle {
        path: VehiclePathMsg,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        wheels: Vec<crate::wheels::VehicleWheel>,
        body: Vec<String>,
        speed: f64,
        turn_speed: f64,
        start: String,
        /// May it drive a leg backwards instead of turning around for it?
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        allow_reverse: bool,
        /// Steepest grade the drive may climb, as rise over horizontal run
        /// (0.10 = 10 %). Absent means level paths only.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_grade: Option<f64>,
        /// Cruise speed of a leg driven in reverse; absent backs at
        /// `speed`. Differential drives only.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reverse_speed: Option<f64>,
        /// The gear a right-angle corner takes with `allow_reverse` —
        /// absent is `forward`, the historic rule. Differential drives only.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        prefer: Option<GearMsg>,
        /// A steered drive's turning radius: present means the machine
        /// rounds its corners with arcs of this radius instead of pivoting
        /// (`drive="steered"`); `allow_reverse` / `reverse_speed` / `prefer`
        /// apply as for a differential drive, `max_grade` does not (level
        /// paths only).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        turn_radius: Option<f64>,
        /// Holonomic drive: the machine translates while holding its
        /// heading — no pivot turns. `allow_reverse` is then unused;
        /// `max_grade` still applies (it is a ground drive).
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        holonomic: bool,
        /// Aerial drive: present means the machine flies its legs (z free,
        /// each axis at its own rate); `allow_reverse` / `max_grade` are
        /// then unused.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        aerial: Option<AerialMsg>,
        /// Load deck in the vehicle frame: pose plus full size.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tray: Option<VehicleTrayMsg>,
        /// Present makes the vehicle a formation: these vehicles board at
        /// their slots on a goto and ride its motion to the station.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        members: Vec<FormationMemberMsg>,
    },
    /// A lift (elevator): the car obstacles ride along `axis` between
    /// named stops, carrying what the capture zone held at dispatch —
    /// loose parts by origin, vehicles whole.
    Lift {
        car: Vec<String>,
        /// Capture zone at the reference position (`position = 0`).
        zone_pose: PoseMsg,
        zone_size: [f64; 3],
        axis: [f64; 3],
        speed: f64,
        stops: Vec<LiftStopMsg>,
        start: String,
    },
}

/// An authored vehicle guide path: waypoints on the guidance surface
/// (`[x, y, z]` — z is the floor height there) plus named station stops
/// (as waypoint indices).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct VehiclePathMsg {
    /// Written as `[x, y, z]`; a legacy two-element `[x, y]` is read as
    /// z = 0, so pre-3D projects and recordings load unchanged.
    #[serde(deserialize_with = "waypoints_2_or_3")]
    pub waypoints: Vec<[f64; 3]>,
    pub stations: Vec<VehicleStationMsg>,
    pub ring: bool,
}

/// Accepts waypoint lists written as `[x, y]` (legacy, z = 0) or
/// `[x, y, z]`.
fn waypoints_2_or_3<'de, D>(deserializer: D) -> Result<Vec<[f64; 3]>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Wp {
        Three([f64; 3]),
        Two([f64; 2]),
    }
    let raw = Vec::<Wp>::deserialize(deserializer)?;
    Ok(raw
        .into_iter()
        .map(|w| match w {
            Wp::Three(p) => p,
            Wp::Two([x, y]) => [x, y, 0.0],
        })
        .collect())
}

/// Which way a differential-drive machine faces on a leg: `forward`
/// drives where it faces, `reverse` backs along the leg.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum GearMsg {
    Forward,
    Reverse,
}

impl From<crate::seq::Gear> for GearMsg {
    fn from(gear: crate::seq::Gear) -> Self {
        match gear {
            crate::seq::Gear::Forward => GearMsg::Forward,
            crate::seq::Gear::Reverse => GearMsg::Reverse,
        }
    }
}

impl From<GearMsg> for crate::seq::Gear {
    fn from(gear: GearMsg) -> Self {
        match gear {
            GearMsg::Forward => crate::seq::Gear::Forward,
            GearMsg::Reverse => crate::seq::Gear::Reverse,
        }
    }
}

/// The aerial drive of a flying vehicle: present on the wire means the
/// machine flies its legs — z is free, each axis at its own rate.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct AerialMsg {
    pub climb_speed: f64,
    pub descent_speed: f64,
    /// Hold this yaw over the whole flight; absent flies course-facing.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fixed_yaw: Option<f64>,
}

/// One vehicle of a formation and its slot — its vehicle frame in the
/// formation's frame.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct FormationMemberMsg {
    pub vehicle: String,
    pub slot: PoseMsg,
}

/// A vehicle's load deck, in the vehicle frame.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct VehicleTrayMsg {
    pub pose: PoseMsg,
    pub size: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct VehicleStationMsg {
    pub name: String,
    pub index: usize,
    /// The gear the leg into this station is driven in — forks first
    /// into a pallet, drive-unit first onto a charger. Absent, the
    /// corner rule decides. Differential drives only.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arrive: Option<GearMsg>,
}

/// One named stop of a lift, metres along its axis from the reference.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LiftStopMsg {
    pub name: String,
    pub at: f64,
}

/// A solenoid coil of a cylinder-like axis and the stop it drives to.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct CoilMsg {
    pub coil: String,
    pub stop: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum DeviceCommandMsg {
    Start,
    Stop,
    SetSpeed {
        speed: f64,
    },
    MoveTo {
        position: f64,
    },
    /// Send a vehicle to a named station; await with `device_done`.
    Goto {
        station: String,
    },
    /// Run a stopped conveyor for exactly `distance` metres, then stop
    /// (indexed transfer); await with `device_done`.
    Advance {
        distance: f64,
    },
    /// Send a lift to a named stop; await with `device_done`. The cargo
    /// is fixed the moment this fires (the doors are closed).
    MoveToStop {
        stop: String,
    },
}

/// A weld-flash binding: while `signal` is true, draw an arc flash at
/// `robot`'s TCP.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct FlashMsg {
    pub name: String,
    pub signal: String,
    pub robot: String,
    /// Rendering kind; absent in older payloads (= flash).
    #[serde(default)]
    pub kind: FlashKindMsg,
    /// Link spun visually while the signal is on (cut traces).
    #[serde(default)]
    pub spin_link: Option<String>,
    /// Spray-cone size, `[length, radius]` in meters (spray effects only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cone: Option<[f64; 2]>,
    /// The obstacle a lamp lights (lamp effects only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub obstacle: Option<String>,
    /// The lamp's lit colour, linear RGB (lamp effects only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub color: Option<[f32; 3]>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum FlashKindMsg {
    #[default]
    Flash,
    Trace,
    Spray,
    /// The bound link spun while the signal is on, nothing drawn.
    Spin,
    /// An obstacle lit in its colour while the signal is on: an indicator
    /// lamp on a panel, a tower light.
    Lamp,
}

pub fn flash_kind_msg(kind: crate::seq::FlashKind) -> FlashKindMsg {
    match kind {
        crate::seq::FlashKind::Flash => FlashKindMsg::Flash,
        crate::seq::FlashKind::Trace => FlashKindMsg::Trace,
        crate::seq::FlashKind::Lamp => FlashKindMsg::Lamp,
        crate::seq::FlashKind::Spray => FlashKindMsg::Spray,
        crate::seq::FlashKind::Spin => FlashKindMsg::Spin,
    }
}

pub fn flash_kind_from_msg(kind: FlashKindMsg) -> crate::seq::FlashKind {
    match kind {
        FlashKindMsg::Flash => crate::seq::FlashKind::Flash,
        FlashKindMsg::Trace => crate::seq::FlashKind::Trace,
        FlashKindMsg::Spray => crate::seq::FlashKind::Spray,
        FlashKindMsg::Spin => crate::seq::FlashKind::Spin,
        FlashKindMsg::Lamp => crate::seq::FlashKind::Lamp,
    }
}

/// One controller of a live plant session (`bt.vc.Session`), as its link
/// reports it.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct PlantHostMsg {
    pub name: String,
    /// The link, kind and endpoint: `modbus 127.0.0.1:5020`, `opcua
    /// opc.tcp://…`, `loopback`, `replay`, `by hand`.
    pub link: String,
    /// Exchanges the link has served: Modbus polls, OPC UA writes, replay
    /// rows.
    #[serde(default)]
    pub exchanges: u64,
    /// The link's last error, when it is down.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// A breakpoint on a lane's edge: the session pauses when the lane takes
/// it.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct PlantBreakMsg {
    pub lane: String,
    pub rising: bool,
}

/// Where the controller's reading of a point and the model's lane parted
/// for longer than the tolerance.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct DeviationMsg {
    /// The point's lane (`s1`, `press/extended`, `dp.raw`).
    pub lane: String,
    /// The stretch the two disagreed over, seconds.
    pub start: f64,
    pub end: f64,
    /// `late` / `early` (the machine's edge against the model's),
    /// `level` (the two stand apart to the end of the run, or never
    /// agreed), `value` (a word outside its band).
    pub kind: String,
    /// One line for a person: `s1 rose 0.50 s later than the model`.
    pub note: String,
}

/// A controller's own I/O image as it was read over a run — from a
/// machine's log, or by a read-only monitor — beside the model's lanes:
/// the points the model computes itself (sensors, limit switches,
/// feedback words) are *compared*, never overwritten.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct ReadingsMsg {
    /// The controller the image is of.
    pub host: String,
    /// Where it came from: `log line.csv`, `modbus read 10.0.0.5:502`.
    pub source: String,
    /// How long a disagreement may last before it counts, seconds.
    pub tolerance: f64,
    /// The read levels by lane; `times[0]` is the first reading.
    #[serde(default)]
    pub signals: Vec<SignalTrackMsg>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub words: Vec<WordTrackMsg>,
    #[serde(default)]
    pub deviations: Vec<DeviationMsg>,
}

/// The state of the live plant session a studio watches: who the
/// controllers are and how the loop keeps time, what is forced, where it
/// breaks, whether it records. Sent whenever it changes and with every
/// window of the stream.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct PlantStatusMsg {
    /// `pick (plant of PLC1)`.
    pub label: String,
    /// The plant clock after the last scan.
    pub t: f64,
    /// The scan period.
    pub dt: f64,
    /// `realtime`, `sync` or `free`.
    pub pace: String,
    /// The realtime speed factor.
    pub speed: f64,
    pub paused: bool,
    /// Why it paused on its own: the break it hit (`↑part_at_pick at
    /// 12.34 s`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub halted: Option<String>,
    pub hosts: Vec<PlantHostMsg>,
    /// Lag behind the wall clock in realtime pace (ms): mean and worst,
    /// and the scans that started more than a period late.
    #[serde(default)]
    pub lag_ms: f64,
    #[serde(default)]
    pub lag_max_ms: f64,
    #[serde(default)]
    pub overruns: u64,
    /// Lanes pinned by a force, with the level.
    #[serde(default)]
    pub forced: Vec<(String, bool)>,
    /// Word lanes pinned by a force, with the value.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub forced_words: Vec<(String, f64)>,
    #[serde(default)]
    pub breaks: Vec<PlantBreakMsg>,
    /// Since when the session records a clip (plant seconds); absent when
    /// it does not.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recording_from: Option<f64>,
    /// Whether the stream follows the live plant: false while a clip the
    /// session published stands on the dock instead.
    #[serde(default = "default_true")]
    pub following: bool,
    /// The lanes a click presses: the push buttons of the cell's panels.
    #[serde(default)]
    pub buttons: Vec<String>,
    /// The clips published so far, newest last.
    #[serde(default)]
    pub clips: Vec<String>,
    /// A monitor (`bt.vc.monitor`): the session only reads the controller
    /// — nothing is forced, pressed or written, and the studio's hands on
    /// the plant are off.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub read_only: bool,
    /// The controller's image as read so far (a monitor), the last
    /// stretch of it; the finished timeline carries the whole.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub readings: Option<ReadingsMsg>,
    /// Why the last command from the studio was refused.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub refused: Option<String>,
}

/// A hand on the live plant session from the studio: the transport, a
/// force, a push button, a breakpoint, the recording. Queued for the
/// session's loop, which applies it before its next scan.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "command", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub enum PlantCommandMsg {
    /// Hold the plant where it stands; the controller keeps polling a
    /// frozen world and its writes wait for the next scan.
    Pause,
    Resume,
    /// `n` scans, then hold again.
    Step {
        n: u32,
    },
    /// The realtime speed factor.
    Speed {
        speed: f64,
    },
    /// Pin a lane (a PLC force) until `unforce`.
    Force {
        lane: String,
        value: bool,
    },
    Unforce {
        lane: String,
    },
    /// Pin a word lane to a number until `unforce`: a register, or what
    /// an analog input's transmitter measures.
    ForceWord {
        lane: String,
        value: f64,
    },
    /// Key a value into a defined word (a setpoint), once.
    Write {
        word: String,
        value: f64,
    },
    /// Press a push button: its lane high for `hold_s` plant seconds (the
    /// session's default when absent).
    Press {
        lane: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        hold_s: Option<f64>,
    },
    /// Set (`on`) or clear a breakpoint on a lane's rising or falling
    /// edge.
    Break {
        lane: String,
        rising: bool,
        on: bool,
    },
    /// Start or stop recording a clip; stopping publishes it to the dock.
    Record {
        on: bool,
    },
    /// Follow the live plant again after a clip.
    Follow,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SequenceMsg {
    pub name: String,
    pub steps: Vec<StepMsg>,
    /// The program's rungs and gates, when it has any (absent from older
    /// files; a program with rungs alone has no steps).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub logic: Option<LogicMsg>,
}

/// The continuous half of a program (`crate::seq::Logic`): rungs scanned
/// every scan after the step transitions, and the step chain's gates.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LogicMsg {
    #[serde(default)]
    pub rungs: Vec<RungMsg>,
    /// The step chain advances only while this holds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub enable: Option<ConditionMsg>,
    /// While this holds the step chain is held in its first step.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reset: Option<ConditionMsg>,
    /// The step chain starts over when it ends.
    #[serde(default)]
    pub cycle: bool,
    /// The program is the equipment's, not a controller's: it runs with
    /// the plant and stays out of the I/O map.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub plant: bool,
}

/// One rung: a contact network and the outputs it drives.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct RungMsg {
    #[serde(default)]
    pub comment: String,
    pub condition: ConditionMsg,
    pub outputs: Vec<RungOutputMsg>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum RungOutputMsg {
    /// The target follows the rung: a signal, a run coil (a device's
    /// name) or a solenoid coil (`<axis>/<coil>`).
    Coil { target: String },
    /// Latches the signal on.
    Set { signal: String },
    /// Latches the signal off (and clears a counter of that name).
    Reset { signal: String },
    /// On-delay timer: the signal comes on after `seconds` of the rung.
    Ton { signal: String, seconds: f64 },
    /// Up-counter: the signal is on from `preset` rising edges.
    Ctu { signal: String, preset: u32 },
    /// A transfer or an arithmetic instruction into a word, every scan
    /// the rung conducts.
    Move { word: String, value: WordExprMsg },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct StepMsg {
    pub name: String,
    /// Entry actions, fired when the step becomes active.
    pub actions: Vec<ActionMsg>,
    /// The step completes when this condition holds.
    pub transition: ConditionMsg,
    /// SFC selection divergence: when non-empty this is a branching step
    /// — no actions, `transition` unused, the arms' conditions are the
    /// outgoing transitions (first to hold wins, authored order =
    /// priority) and every arm rejoins at the next step.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub select: Vec<SelectArmMsg>,
}

/// One arm of a branching step: its guard plus the steps it runs.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct SelectArmMsg {
    pub condition: ConditionMsg,
    pub steps: Vec<StepMsg>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct RampTargetMsg {
    pub joint: String,
    pub value: f64,
}

/// Robot-addressed actions carry `robot` — the instance name, or `None`
/// for the scene's sole robot (ambiguous, and rejected, with several).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum ActionMsg {
    /// Start a named motion (its owning robot drives); await it with the
    /// `done` condition.
    StartMotion { motion: String },
    /// Start a toolpath (continuous Cartesian process path) on `robot`;
    /// await with `done`.
    StartToolpath {
        #[serde(default)]
        robot: Option<String>,
        toolpath: String,
    },
    /// Run an NC part program on a machine tool's axes (`robot`, an NC
    /// machine); await with `done`. `block` runs one block of it — what
    /// the control runs between two machine functions.
    RunProgram {
        #[serde(default)]
        robot: Option<String>,
        program: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        block: Option<usize>,
    },
    /// Linearly ramp joints (gripper open/close); await with `done`.
    /// `check`: the straight joint line is checked against the world when
    /// the ramp starts.
    StartRamp {
        #[serde(default)]
        robot: Option<String>,
        targets: Vec<RampTargetMsg>,
        duration: f64,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        check: bool,
    },
    /// Hand the robot (or one arm) to a registered policy — a learned or
    /// scripted controller supplied at bake time — for at most
    /// `max_duration` seconds at `hz` decisions per second; await with
    /// `done`.
    Policy {
        policy: String,
        #[serde(default)]
        robot: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        group: Option<String>,
        hz: f64,
        max_duration: f64,
    },
    /// Grasp an obstacle at its current relative pose (instantaneous).
    Attach {
        #[serde(default)]
        robot: Option<String>,
        object: String,
        #[serde(default)]
        link: Option<String>,
        #[serde(default)]
        touch_links: Option<Vec<String>>,
        /// The arm that grasps (a dual-arm robot); `link` defaults to its tip.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        group: Option<String>,
    },
    /// Release an obstacle where it is (instantaneous; the carrier is
    /// looked up from the attachment).
    Detach { object: String },
    /// Latch onto a moving part: taught poses ride its motion until the
    /// track is released (conveyor tracking).
    Track {
        #[serde(default)]
        robot: Option<String>,
        object: String,
        #[serde(default)]
        link: Option<String>,
        /// The arm that follows (a dual-arm robot).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        group: Option<String>,
    },
    /// Stop following the tracked part (instantaneous).
    Untrack {
        #[serde(default)]
        robot: Option<String>,
        /// The arm whose track to release (a robot tracking with both).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        group: Option<String>,
    },
    /// Write an internal signal.
    Set { signal: String, value: bool },
    /// Write a word: a transfer or one arithmetic instruction.
    SetWord { word: String, value: WordExprMsg },
    /// Command an auxiliary device (output coil).
    Device {
        device: String,
        command: DeviceCommandMsg,
    },
    /// Lower a parked walker's body `depth` metres below standing (and
    /// pitch it nose-down by `lean` rad), feet planted; `depth = 0`
    /// stands it up. `duration` defaults to a pace. Await with `done`.
    Crouch {
        #[serde(default)]
        robot: Option<String>,
        depth: f64,
        #[serde(default, skip_serializing_if = "is_zero")]
        lean: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        duration: Option<f64>,
    },
}

fn is_zero(value: &f64) -> bool {
    *value == 0.0
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub enum ConditionMsg {
    /// Always true — fire the actions and move on.
    Immediately,
    /// Every motion/ramp started by this step has finished.
    Done,
    /// The named robot has no motion/ramp in flight (interlock building
    /// block).
    RobotDone { robot: String },
    /// The named arm of the named robot has no motion/ramp in flight.
    GroupDone { robot: String, group: String },
    /// On-delay timer from step entry (TON).
    Elapsed { seconds: f64 },
    /// Level test of a signal.
    Signal { name: String, value: bool },
    /// Rising edge: on this scan, off the previous one (`-|P|-`).
    Rising { name: String },
    /// Falling edge: off this scan, on the previous one (`-|N|-`).
    Falling { name: String },
    /// A linear axis reached its commanded position.
    DeviceDone { device: String },
    /// Series contacts (AND).
    All { conditions: Vec<ConditionMsg> },
    /// Parallel contacts (OR).
    Any { conditions: Vec<ConditionMsg> },
    /// The inverse of a condition.
    Not { condition: Box<ConditionMsg> },
    /// A program stands in the named step (its step relay as a contact).
    StepActive { sequence: String, step: String },
    /// A comparison contact over words.
    Compare {
        left: OperandMsg,
        op: CompareOpMsg,
        right: OperandMsg,
    },
}

/// One step's interval on a baked timeline.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct StepSpanMsg {
    pub name: String,
    pub start: f64,
    pub end: f64,
    /// Owning sequence (for a robot move span: the sequence whose step
    /// started the move). `name` is a display string — prefixed in
    /// multi-program bakes and free to repeat — so structural consumers
    /// (the SFC chart) key on `sequence`/`step` instead. Empty on
    /// recording timelines, which have no sequence behind them.
    #[serde(default)]
    pub sequence: String,
    /// Flat-step index within `sequence` (rollout's pre-order flatten).
    #[serde(default)]
    pub step: usize,
    /// For a robot move span: the arm (planning group) the move drove,
    /// when the robot has several.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<String>,
}

/// One resolved selection divergence: which arm `sequence` took at the
/// branching step. Untaken arms leave no step spans — and a taken *empty*
/// arm leaves none either — so this is the only complete record of the
/// path a bake took.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct BranchTakenMsg {
    pub sequence: String,
    /// The branching step's display name.
    pub step: String,
    /// Pre-order ordinal of the branching step within its sequence.
    pub select: usize,
    /// Taken arm index, authored order.
    pub arm: usize,
}

/// A boolean signal as a step function (timing-chart lane).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct SignalTrackMsg {
    pub name: String,
    /// Edge times; `values[i]` holds from `times[i]` on. `times[0] = 0`.
    pub times: Vec<f64>,
    pub values: Vec<bool>,
    /// Where the lane comes from: `"signal"` (internal relay), `"sensor"`
    /// (input), or `"device"` (output lane). A line's worth of sources and
    /// sinks is hundreds of device lanes, and the timing chart needs to
    /// fold those away by default rather than bury the process signals.
    #[serde(default)]
    pub kind: String,
}

/// A word — a number — as a step function (timing-chart lane): an
/// encoder's travel (`feed.encoder`), an identification reader's id
/// (`reader.id`). `values[i]` holds from `times[i]` on; `integer` says
/// the lane is a count, drawn and labelled without decimals.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct WordTrackMsg {
    pub name: String,
    pub times: Vec<f64>,
    pub values: Vec<f64>,
    #[serde(default)]
    pub kind: String,
    #[serde(default)]
    pub integer: bool,
}

/// One robot's playable track on a baked timeline.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct RobotTimelineMsg {
    /// Instance name (matches `RobotDescMsg::name`).
    pub name: String,
    pub trajectory: TrajectoryMsg,
    /// Intervals a motion/ramp drove this robot, labelled with the motion
    /// name — the timeline's robot lanes.
    #[serde(default)]
    pub moves: Vec<StepSpanMsg>,
    /// Base pose per sample, for a robot riding a vehicle. Empty for the
    /// usual bolted-down robot, whose base is in the scene description.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub base: Vec<PoseMsg>,
}

/// A vehicle's reference-frame pose track on a baked timeline — what
/// places its mounted sensors (authored in the vehicle frame) during
/// playback. A one-pose track is constant.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct VehicleTrackMsg {
    /// Device name.
    pub name: String,
    /// Pose per sample on the timeline's shared grid.
    pub poses: Vec<PoseMsg>,
}

/// A baked sequence rollout: each robot rides its own embedded trajectory
/// on a single clock (the studio plays them with the existing machinery),
/// grasped/tracked objects follow world-pose tracks, plus the step bands
/// and signal lanes for the timeline display.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct TimelineMsg {
    /// Cycle time in seconds.
    pub duration: f64,
    /// Per-robot tracks; every trajectory shares the same sample grid.
    pub robots: Vec<RobotTimelineMsg>,
    /// World-pose track per moving scene object, aligned with the (shared)
    /// trajectory sample grid. Empty when nothing rides along.
    pub objects: Vec<ObjectTrackMsg>,
    /// Vertex track per simulated cloth, on the same grid. Empty (and absent
    /// from older files) when the cell has no cloth.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cloths: Vec<ClothTrackMsg>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ropes: Vec<crate::rope::RopeTrack>,
    /// What the moving spans of the routes did over this cycle (bends,
    /// stretch, sag, contact, free length, twist), each with its time —
    /// filled when the cycle carries a `bt.routing.animate` replay.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub route_findings: Vec<RouteFindingMsg>,
    /// What the controller's own I/O image read over this run, and where
    /// it parted from the model — a replayed machine log, or a monitor.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub readings: Option<ReadingsMsg>,
    /// Reference-frame track per vehicle that drove, on the same grid.
    #[serde(default)]
    pub vehicles: Vec<VehicleTrackMsg>,
    pub step_spans: Vec<StepSpanMsg>,
    pub signals: Vec<SignalTrackMsg>,
    /// Word lanes (encoders, readers); absent from older files.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub words: Vec<WordTrackMsg>,
    /// Every selection divergence this bake resolved, in resolution order.
    #[serde(default)]
    pub branches: Vec<BranchTakenMsg>,
    /// Touch episodes of a physics bake; empty on a kinematic one.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub contacts: Vec<ContactMsg>,
    /// The physics engine this bake stepped under (`"rapier"`); absent on
    /// a kinematic bake. What the dock's physics toggle reflects.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physics: Option<String>,
}

/// One touch episode of a physics bake (see `rollout::ContactSpan`):
/// what touched what, when, where it began, and how hard at the peak.
/// The studio marks episode starts during playback with a flat
/// annotation ring (the gizmo idiom — a touch is a fact to point at,
/// not a light source).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct ContactMsg {
    pub a: String,
    pub b: String,
    pub start: f64,
    pub end: f64,
    /// World position where the touch began.
    pub position: [f64; 3],
    /// Peak total contact force over the episode (N).
    pub peak_force: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct PlanStatsMsg {
    /// Wall-clock planning + timing time.
    pub planning_time_ms: f64,
    /// Waypoints in the (shortcut) path before time sampling.
    pub waypoints: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub enum ServerMessage {
    SceneInit {
        scene: SceneDescriptionMsg,
    },
    /// The full obstacle list; resent whenever it changes.
    Obstacles {
        obstacles: Vec<ObstacleMsg>,
    },
    /// The full named-frame list; resent whenever it changes.
    Frames {
        frames: Vec<FrameMsg>,
    },
    /// Every door, drawer and rack; resent whenever one is declared,
    /// removed or moved (the members' new poses come as `obstacles`).
    SceneryJoints {
        joints: Vec<SceneryJointMsg>,
    },
    /// Every cable / tube route, resolved at the current poses; resent
    /// whenever the plan, an obstacle, a frame or a robot pose changes.
    Routes {
        routes: Vec<RouteMsg>,
        /// The ducts, clamps and carriers a way may pass.
        #[serde(default)]
        supports: Vec<RouteSupportMsg>,
    },
    /// The ways one route could take (`suggest_route`), best first.
    RouteCandidates {
        route: String,
        candidates: Vec<crate::routing::RouteCandidate>,
    },
    /// The full toolpath-overlay list; resent whenever a toolpath or a
    /// part frame changes.
    Toolpaths {
        toolpaths: Vec<ToolpathOverlayMsg>,
    },
    /// The machine tools' controls and the part programs; resent whenever
    /// a table entry or a program changes.
    Nc {
        machines: Vec<NcMachineMsg>,
        programs: Vec<NcProgramMsg>,
    },
    State {
        /// One entry per robot, in `SceneDescriptionMsg::robots` order.
        robots: Vec<RobotStateMsg>,
        /// Colliding pairs at this configuration (empty when collision-free).
        collisions: Vec<CollisionPairMsg>,
        /// Minimum robot-obstacle distance; `null` without obstacles.
        min_distance: Option<f64>,
    },
    /// Response to a `plan_request` (broadcast to every client).
    PlanResult {
        /// Robot instance the plan is for (plays back on that robot).
        robot: String,
        ok: bool,
        error: Option<String>,
        trajectory: Option<TrajectoryMsg>,
        stats: Option<PlanStatsMsg>,
    },
    /// The full motion list; resent whenever it changes.
    Motions {
        motions: Vec<MotionMsg>,
    },
    /// The full sequence + internal-signal lists; resent on every change.
    Sequences {
        sequences: Vec<SequenceMsg>,
        signals: Vec<SignalDefMsg>,
        /// Internal words and analog inputs.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        words: Vec<WordDefMsg>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        analogs: Vec<AnalogMsg>,
    },
    /// The full pseudo-sensor list; resent on every change.
    Sensors {
        sensors: Vec<SensorMsg>,
    },
    /// The full device list; resent on every change.
    Devices {
        devices: Vec<DeviceMsg>,
    },
    /// The full camera list; resent on every change.
    Cameras {
        cameras: Vec<CameraMsg>,
    },
    /// The full LiDAR list; resent on every change.
    Lidars {
        lidars: Vec<LidarMsg>,
    },
    /// The full scenario list; resent on every change.
    Scenarios {
        scenarios: Vec<ScenarioMsg>,
    },
    /// The full weld-flash list; resent on every change.
    Effects {
        flashes: Vec<FlashMsg>,
    },
    /// The bill of materials as the scene derives it (`Scene::bom`):
    /// every equipment line, identified or not, with the residents and
    /// derived lines it stands for. Resent whenever a part is pinned or
    /// unpinned and whenever a resident that has a line comes or goes.
    /// Display only in the studio — the tree badges, the part card, the
    /// BOM table — and never re-derived there.
    Bom {
        lines: Vec<BomLineMsg>,
        /// Σ qty × attribute over the lines, per numeric attribute key.
        totals: BTreeMap<String, f64>,
    },
    /// The I/O map: the assignment layer as authored plus the points and
    /// findings derived from it over every sequence. Resent whenever the
    /// map, the sequences, the sensors or the devices change.
    Io {
        io: crate::iomap::IoMap,
        points: Vec<IoPointMsg>,
        findings: Vec<IoFindingMsg>,
        /// The electrical topology (hosts, stations, programs, field
        /// devices and the wires between them) — the same graph
        /// `export_topology` writes, cosmetic rows left out.
        topology: TopologyMsg,
    },
    /// Response to a `scan_lidar` request (broadcast to every client):
    /// one simulated sweep's valid returns as world-frame points — the
    /// collider truth (massing bodies included, display-only meshes
    /// not), for the viewport's scan overlay. A snapshot of the scene as
    /// it stood at the request; a client refreshes by asking again.
    ScanResult {
        ok: bool,
        lidar: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        error: Option<String>,
        /// World-frame hit points, meters, rounded to 0.1 mm (display
        /// data — the analysis-grade sweep stays in the Python API).
        points: Vec<[f64; 3]>,
    },
    /// The host's answer to the first `drag` of a grab: whether the body
    /// is the engine's to move (a bolted mirror, or a part a program
    /// holds, is not).
    Grab {
        name: String,
        held: bool,
    },
    /// The live plant session a studio watches (`bt.vc.Session` with a
    /// studio connected), or `None` when it ends.
    Plant {
        status: Option<PlantStatusMsg>,
    },
    /// One window of a streaming bake (`start_bake`): the tracks sampled
    /// after `from` up to the timeline's `duration`, on the same 30 Hz
    /// lattice as every other chunk, so the client appends them; the step
    /// bands, branches and signal lanes are the whole bake so far (the
    /// client replaces them), the touches those that began in the window.
    /// `done` closes the stream; the bake is then the host's retained
    /// result, replayed to late joiners like any bake.
    BakeChunk {
        /// The id the client started the stream under (`start_bake`'s
        /// `stream`): a client that has moved on to a newer stream drops
        /// the chunks of the one it left, its closing chunk included.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        stream: Option<u32>,
        from: f64,
        done: bool,
        /// From when the stream is live — paced to the wall clock, the
        /// world open to a hand (`drag`): `0` for the world with no
        /// program, the programs' end for a physics run that goes on
        /// after them; absent while programs run.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        live_from: Option<f64>,
        timeline: TimelineMsg,
    },
    /// Response to a `simulate_sequence` request (broadcast to every client).
    SequenceResult {
        ok: bool,
        sequence: String,
        /// Scenario the rollout ran under; absent = `baseline`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scenario: Option<String>,
        error: Option<String>,
        timeline: Option<TimelineMsg>,
        planning_time_ms: Option<f64>,
        /// The streaming bake this answers (`start_bake`'s `stream`): a
        /// stream refused or failed. Absent for every batch bake.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        stream: Option<u32>,
    },
    /// Response to a USD-recording playback request (broadcast to every
    /// client): a baked animation (an Isaac Sim capture or a botrail
    /// export) lifted onto the scene's robot.
    RecordingResult {
        ok: bool,
        /// Source layer path (display form).
        source: String,
        error: Option<String>,
        /// `"joint_state"` (q(t) recovered, client plays joints) or
        /// `"transforms"` (link-pose playback) when ok.
        mode: Option<String>,
        warnings: Vec<String>,
        /// Playable timeline (no step/signal lanes) when ok.
        timeline: Option<TimelineMsg>,
    },
    /// Response to an `export_usd` request: the last simulated timeline
    /// baked as a usda layer, for the client to save as a file download.
    UsdDocument {
        ok: bool,
        /// Suggested file name (`<sequences>.usda`).
        name: String,
        /// The usda layer text when ok.
        text: Option<String>,
        error: Option<String>,
        warnings: Vec<String>,
    },
    /// Response to a `plan_motion` request (broadcast to every client).
    MotionResult {
        /// Owning robot instance (plays back on that robot).
        robot: String,
        ok: bool,
        motion: String,
        error: Option<String>,
        trajectory: Option<TrajectoryMsg>,
        /// Time at which each segment ends (playback markers).
        segment_ends: Vec<f64>,
        planning_time_ms: Option<f64>,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub enum ClientMessage {
    SetJointPositions {
        /// Target robot instance name; `None` means the first robot.
        #[serde(default)]
        robot: Option<String>,
        positions: Vec<f64>,
    },
    /// Ask the server to solve IK for `link` toward `pose` (world frame),
    /// seeded from the current configuration, and apply the result.
    SetTcpTarget {
        /// Target robot instance name; `None` means the first robot.
        #[serde(default)]
        robot: Option<String>,
        link: String,
        pose: PoseMsg,
        /// The arm to solve with (a dual-arm robot); `None` infers it
        /// from `link`.
        #[serde(default)]
        group: Option<String>,
    },
    /// Places the robot's root link at `pose` (world frame).
    SetRobotBasePose {
        /// Target robot instance name; `None` means the first robot.
        #[serde(default)]
        robot: Option<String>,
        pose: PoseMsg,
    },
    /// The server may uniquify the requested name; the authoritative list
    /// comes back in the next `obstacles` broadcast.
    AddObstacle {
        obstacle: ObstacleMsg,
    },
    UpdateObstaclePose {
        name: String,
        pose: PoseMsg,
    },
    /// Batched pose write: the studio's group gizmo drags a whole imported
    /// subtree (a pedestal, a conveyor) rather than one prim. One message
    /// rather than one per member, because each pose write rebroadcasts the
    /// entire obstacle list — a 20-prim group would otherwise cost 20 full
    /// broadcasts per drag frame.
    ///
    /// Frames ride along: a teach frame left behind by the machine it was
    /// taught on is a silently wrong cell, not a cosmetic issue.
    UpdatePoses {
        #[serde(default)]
        obstacles: Vec<(String, PoseMsg)>,
        #[serde(default)]
        frames: Vec<(String, PoseMsg)>,
    },
    /// Moves a door, a drawer or a rack to `position` (rad / m, held
    /// within its range); its members' poses and the joint come back.
    SetSceneryJoint {
        name: String,
        position: f64,
    },
    UpdateObstacleGeometry {
        name: String,
        geometry: GeometryMsg,
    },
    RemoveObstacle {
        name: String,
    },
    /// Include/exclude an obstacle from collision checking.
    SetObstacleEnabled {
        name: String,
        enabled: bool,
    },
    /// Attach an obstacle to a robot link at its current relative pose.
    /// `link = None` uses the default TCP link; `touch_links = None`
    /// defaults to the link's subtree (the gripper).
    AttachObstacle {
        name: String,
        /// Carrying robot instance name; `None` means the first robot.
        #[serde(default)]
        robot: Option<String>,
        #[serde(default)]
        link: Option<String>,
        #[serde(default)]
        touch_links: Option<Vec<String>>,
        /// The arm that grasps (a dual-arm robot); `link` then defaults
        /// to its tip.
        #[serde(default)]
        group: Option<String>,
    },
    /// Detach an obstacle; its pose freezes where the robot holds it.
    DetachObstacle {
        name: String,
    },
    /// Plan from the current configuration to `goal_positions` (the target
    /// robot's DOF order); other robots are frozen collision bodies.
    PlanRequest {
        /// Target robot instance name; `None` means the first robot.
        #[serde(default)]
        robot: Option<String>,
        goal_positions: Vec<f64>,
        /// The arm to plan (a dual-arm robot); `None` is the robot's sole
        /// group, or every joint.
        #[serde(default)]
        group: Option<String>,
    },
    /// Append a segment (creates the motion when missing).
    AddSegment {
        motion: String,
        /// Owner when the motion is created (an existing motion keeps its
        /// owner); `None` means the first robot.
        #[serde(default)]
        robot: Option<String>,
        segment: SegmentMsg,
        /// The arm a created motion drives (an existing motion keeps
        /// its arm).
        #[serde(default)]
        group: Option<String>,
    },
    RemoveSegment {
        motion: String,
        index: usize,
    },
    ClearMotion {
        motion: String,
    },
    /// Remove the motion itself (`clear_motion` leaves it listed, empty).
    RemoveMotion {
        motion: String,
    },
    /// Plan every segment of the motion from the current configuration.
    PlanMotion {
        motion: String,
    },
    /// Add or replace a sequence wholesale (steps are small).
    UpsertSequence {
        sequence: SequenceMsg,
    },
    RemoveSequence {
        name: String,
    },
    /// Declare (or re-initialize) an internal signal.
    DefineSignal {
        name: String,
        initial: bool,
    },
    RemoveSignal {
        name: String,
    },
    /// Roll out the sequence against a scene snapshot; the result arrives
    /// as a `sequence_result`. `scenario` applies a named initial-state
    /// delta to the snapshot first (`None`/`"baseline"` = the scene as
    /// it stands).
    SimulateSequence {
        name: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scenario: Option<String>,
        /// The bake's time cap in seconds (the engine's 120 s when absent):
        /// a run still waiting past it is reported as timed out.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_duration: Option<f64>,
        /// Bake under the host's physics (`SessionHost::physics` — the
        /// whole cell by default, design-world-physics.md §3.6). Absent or
        /// false is the kinematic bake; a host without physics answers
        /// `true` with a failed `sequence_result`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        physics: Option<bool>,
    },
    /// Roll out several sequences as concurrently-running programs (one
    /// shared world, PLC scan order = list order); the result arrives as
    /// a `sequence_result`.
    SimulateSequences {
        names: Vec<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scenario: Option<String>,
        /// The bake's time cap in seconds (the engine's 120 s when absent).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_duration: Option<f64>,
        /// Bake under the host's physics (see `simulate_sequence`).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        physics: Option<bool>,
    },
    /// Bake `duration` seconds of the cell with no program at all under
    /// the host's physics — the world under gravity, nothing driven
    /// (`Scene::simulate_physics_with`); the result arrives as a
    /// `sequence_result` labelled `physics`.
    SimulatePhysics {
        duration: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scenario: Option<String>,
    },
    /// Start a *streaming* bake: the host rolls the programs `names` out
    /// (none: the cell with no program, under physics — the world under
    /// gravity, paced to the clock) and sends the tracks as they grow
    /// (`bake_chunk`) until the programs end, `stop_bake`, or
    /// `max_duration` (the engine's 120 s when absent; a program still
    /// waiting past it is a timed-out `sequence_result`, the chunks so
    /// far staying on the dock). `physics` bakes under the host's physics
    /// (`SessionHost::physics`); a physics run goes on after its programs
    /// end — the world live, open to a hand — until `stop_bake`. A host
    /// that cannot stream (no engine, no thread) answers with a failed
    /// `sequence_result`.
    StartBake {
        #[serde(default)]
        names: Vec<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scenario: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_duration: Option<f64>,
        #[serde(default)]
        physics: bool,
        /// The client's id for the stream, echoed on its every chunk (and
        /// on a failure), so the client can tell it from one it left.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        stream: Option<u32>,
    },
    /// End the streaming bake where it stands: the last chunk arrives
    /// with `done`, and the whole bake becomes the host's retained result.
    StopBake,
    /// A hand on a body of the streaming physics bake (the mouse pick of
    /// a physics viewer, design-physics-pick.md): hold body `name` (an
    /// obstacle, or a robot link as `robot/link`) at `local` in its own
    /// frame and pull it toward `target` in the world. Sent as the mouse
    /// moves; the host answers the first one of a grab with `grab`.
    Drag {
        name: String,
        local: [f64; 3],
        target: [f64; 3],
    },
    /// The hand lets go.
    Release,
    /// A hand on the live plant session (`bt.vc.Session`): applied by its
    /// loop before the next scan.
    Plant {
        command: PlantCommandMsg,
    },
    /// Bake the last simulated timeline as a usda layer; the result
    /// arrives as a `usd_document` (the browser saves it as a download).
    ExportUsd {
        fps: f64,
    },
    /// Add or replace a scenario wholesale.
    UpsertScenario {
        scenario: ScenarioMsg,
    },
    /// Remove a scenario.
    RemoveScenario {
        name: String,
    },
    /// Add or replace a pseudo-sensor.
    UpsertSensor {
        sensor: SensorMsg,
    },
    RemoveSensor {
        name: String,
    },
    /// Add or replace an auxiliary device.
    UpsertDevice {
        device: DeviceMsg,
    },
    RemoveDevice {
        name: String,
    },
    /// Add or replace a camera.
    UpsertCamera {
        camera: CameraMsg,
    },
    RemoveCamera {
        name: String,
    },
    /// Add or replace a LiDAR scanner.
    UpsertLidar {
        lidar: LidarMsg,
    },
    RemoveLidar {
        name: String,
    },
    /// Requests one simulated sweep of the named lidar; answered with a
    /// `scan_result` broadcast. `t` sweeps at that instant of the last
    /// baked cycle — the client sends its playhead whenever a timeline
    /// is loaded, so the overlay matches what the viewport shows;
    /// absent, the scene as authored.
    ScanLidar {
        name: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        t: Option<f64>,
    },
    /// I/O map edits (the assignment layer — nodes, bindings,
    /// declarations). Each is validated the way the Python API is and
    /// rebroadcasts the `io` message.
    UpsertIoNode {
        node: crate::iomap::IoNode,
    },
    RemoveIoNode {
        name: String,
    },
    BindIo {
        binding: crate::iomap::IoBinding,
    },
    /// Drops the binding of `point` on `node` — on every node when absent.
    UnbindIo {
        point: crate::iomap::IoPointId,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        node: Option<String>,
    },
    DeclareIo {
        decl: crate::iomap::IoDecl,
    },
    UndeclareIo {
        name: String,
    },
    /// Gives every unbound point a channel (`Scene::auto_assign_io`).
    AutoAssignIo {
        #[serde(default)]
        reassign: bool,
    },
    /// Replaces one route's way points (`Scene::set_route_via`) and
    /// rebroadcasts the routes and the BOM.
    UpdateRouteVia {
        route: String,
        via: Vec<crate::routing::Via>,
    },
    /// Asks for the ways a route could take; answered with `route_candidates`.
    SuggestRoute {
        route: String,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct VisualAssetMsg {
    /// URL at runtime, source path in a saved project.
    pub url: String,
    pub prim_path: String,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub color_override: bool,
    pub transform: [f64; 16],
}

pub fn visual_asset_msg(
    source: &botrail_model::VisualAsset,
    mesh_url: &mut impl FnMut(&Path) -> (String, String),
) -> VisualAssetMsg {
    VisualAssetMsg {
        url: mesh_url(&source.path).0,
        prim_path: source.prim_path.clone(),
        color_override: source.color_override,
        transform: source.transform,
    }
}

impl From<&VisualAssetMsg> for botrail_model::VisualAsset {
    fn from(msg: &VisualAssetMsg) -> Self {
        Self {
            path: msg.url.clone().into(),
            prim_path: msg.prim_path.clone(),
            color_override: msg.color_override,
            transform: msg.transform,
        }
    }
}

/// Converts a model geometry to its wire form; `mesh_url` maps a mesh path
/// to a URL + extension (URL assignment is a server concern).
pub fn geometry_msg(
    geometry: &Geometry,
    mesh_url: &mut impl FnMut(&Path) -> (String, String),
) -> GeometryMsg {
    match geometry {
        Geometry::Box { size } => GeometryMsg::Box {
            size: [size.x, size.y, size.z],
        },
        Geometry::Cylinder { radius, length } => GeometryMsg::Cylinder {
            radius: *radius,
            length: *length,
        },
        Geometry::Sphere { radius } => GeometryMsg::Sphere { radius: *radius },
        Geometry::Mesh { path, scale } => {
            let (url, ext) = mesh_url(path);
            GeometryMsg::Mesh {
                url,
                ext,
                scale: [scale.x, scale.y, scale.z],
            }
        }
    }
}

/// Converts a wire geometry back into a model geometry. Mesh geometries are
/// rejected: clients cannot upload meshes over the socket (yet).
pub fn geometry_from_msg(msg: &GeometryMsg) -> Result<Geometry, String> {
    match msg {
        GeometryMsg::Box { size } => Ok(Geometry::Box {
            size: Vector3::new(size[0], size[1], size[2]),
        }),
        GeometryMsg::Cylinder { radius, length } => Ok(Geometry::Cylinder {
            radius: *radius,
            length: *length,
        }),
        GeometryMsg::Sphere { radius } => Ok(Geometry::Sphere { radius: *radius }),
        GeometryMsg::Mesh { .. } => Err("mesh obstacles are not supported yet".to_string()),
    }
}

impl SceneDescriptionMsg {
    /// Builds the description, mapping each mesh path to a URL + extension
    /// via `mesh_url` (URL assignment is a server concern). `usd_asset`
    /// yields the host-mapped stage reference for the robot at the given
    /// index, for client-side robot rendering.
    pub fn from_scene(
        scene: &Scene,
        mut mesh_url: impl FnMut(&Path) -> (String, String),
        mut usd_asset: impl FnMut(usize) -> Option<UsdAssetMsg>,
    ) -> Self {
        let robots = scene
            .robots()
            .iter()
            .enumerate()
            .map(|(index, sr)| {
                let model = &sr.model;
                let links = model
                    .links
                    .iter()
                    .zip(crate::part::link_tools(sr))
                    .map(|(link, tool)| LinkMsg {
                        name: link.name.clone(),
                        tool,
                        visuals: link
                            .visuals
                            .iter()
                            .map(|shape| VisualMsg {
                                origin: PoseMsg::from(&shape.origin),
                                geometry: geometry_msg(&shape.geometry, &mut mesh_url),
                                visual_asset: shape
                                    .visual_asset
                                    .as_ref()
                                    .map(|v| visual_asset_msg(v, &mut mesh_url)),
                                color: shape.color,
                            })
                            .collect(),
                    })
                    .collect();
                let joints = model
                    .joints
                    .iter()
                    .map(|joint| JointMsg {
                        name: joint.name.clone(),
                        joint_type: joint.joint_type.into(),
                        q_index: joint.q_index,
                        limits: match joint.joint_type {
                            JointType::Revolute | JointType::Prismatic => {
                                joint.limits.map(|l| [l.lower, l.upper])
                            }
                            _ => None,
                        },
                        mimic: joint.mimic.map(|m| JointMimicMsg {
                            joint: model.joints[m.source_joint].name.clone(),
                            multiplier: m.multiplier,
                            offset: m.offset,
                        }),
                    })
                    .collect();
                let groups = model
                    .groups()
                    .into_iter()
                    .map(|g| GroupMsg {
                        name: g.name,
                        joints: g.joints,
                        tip_link: model.links[g.tip].name.clone(),
                        base_link: model.links[g.base].name.clone(),
                        flange_link: g.flange.map(|i| model.links[i].name.clone()),
                    })
                    .collect();
                RobotDescMsg {
                    name: sr.name.clone(),
                    usd_asset: usd_asset(index),
                    base_pose: PoseMsg::from(sr.base_pose()),
                    links,
                    joints,
                    tcp_link: Some(model.links[model.default_tcp_link()].name.clone()),
                    groups,
                }
            })
            .collect();
        SceneDescriptionMsg { robots }
    }
}

// ------------------------------------------------------ motion conversions

use crate::motion::{Constraint, Motion, Segment, SegmentKind};

fn vec3(a: [f64; 3]) -> Vector3<f64> {
    Vector3::new(a[0], a[1], a[2])
}

fn arr3(v: &Vector3<f64>) -> [f64; 3] {
    [v.x, v.y, v.z]
}

pub fn constraint_msg(c: &Constraint) -> ConstraintMsg {
    match c {
        Constraint::OrientationCone {
            axis_local,
            axis_world,
            angle,
        } => ConstraintMsg::OrientationCone {
            axis_local: arr3(axis_local),
            axis_world: arr3(axis_world),
            angle: *angle,
        },
        Constraint::PositionBox { min, max } => ConstraintMsg::PositionBox {
            min: arr3(min),
            max: arr3(max),
        },
    }
}

pub fn constraint_from_msg(msg: &ConstraintMsg) -> Constraint {
    match msg {
        ConstraintMsg::OrientationCone {
            axis_local,
            axis_world,
            angle,
        } => Constraint::OrientationCone {
            axis_local: vec3(*axis_local),
            axis_world: vec3(*axis_world),
            angle: *angle,
        },
        ConstraintMsg::PositionBox { min, max } => Constraint::PositionBox {
            min: vec3(*min),
            max: vec3(*max),
        },
    }
}

pub fn segment_msg(segment: &Segment) -> SegmentMsg {
    SegmentMsg {
        kind: match segment.kind {
            SegmentKind::Joint => SegmentKindMsg::Joint,
            SegmentKind::CartesianLine => SegmentKindMsg::CartesianLine,
        },
        goal_positions: segment.goal_positions.clone(),
        constraints: segment.constraints.iter().map(constraint_msg).collect(),
    }
}

pub fn segment_from_msg(msg: &SegmentMsg) -> Segment {
    Segment {
        kind: match msg.kind {
            SegmentKindMsg::Joint => SegmentKind::Joint,
            SegmentKindMsg::CartesianLine => SegmentKind::CartesianLine,
        },
        goal_positions: msg.goal_positions.clone(),
        constraints: msg.constraints.iter().map(constraint_from_msg).collect(),
    }
}

pub fn motion_msg(scene: &Scene, motion: &Motion) -> MotionMsg {
    MotionMsg {
        name: motion.name.clone(),
        // `None` for the first robot keeps single-robot wire/projects
        // byte-identical to the pre-multi-robot format.
        robot: (motion.robot != 0).then(|| scene.robots()[motion.robot].name.clone()),
        group: motion.group.and_then(|g| {
            scene.robots()[motion.robot]
                .model
                .groups()
                .into_iter()
                .nth(g)
                .map(|g| g.name)
        }),
        segments: motion.segments.iter().map(segment_msg).collect(),
    }
}

/// Converts a wire motion back into a scene motion. An unknown owning robot
/// or group is rejected (`Err` says which).
pub fn motion_from_msg(scene: &Scene, msg: &MotionMsg) -> Result<Motion, String> {
    let robot = match &msg.robot {
        Some(name) => scene
            .robot_index(name)
            .ok_or_else(|| format!("unknown robot `{name}`"))?,
        None => 0,
    };
    let group = match &msg.group {
        Some(name) => Some(
            scene.robots()[robot]
                .model
                .group_index(name)
                .ok_or_else(|| format!("unknown group `{name}`"))?,
        ),
        None => None,
    };
    Ok(Motion {
        name: msg.name.clone(),
        robot,
        group,
        segments: msg.segments.iter().map(segment_from_msg).collect(),
    })
}

/// The full motion list as a `motions` message.
pub fn motions_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Motions {
        motions: scene
            .motions()
            .iter()
            .map(|m| motion_msg(scene, m))
            .collect(),
    }
}

// ---------------------------------------------------- sequence conversions

use crate::seq::{
    Action, Condition, Device, DeviceCommand, DeviceKind, Sensor, SensorKind, SensorWatch,
    Sequence, SignalDef, Step,
};

pub fn action_msg(action: &Action) -> ActionMsg {
    match action {
        Action::StartMotion { motion } => ActionMsg::StartMotion {
            motion: motion.clone(),
        },
        Action::StartToolpath { robot, toolpath } => ActionMsg::StartToolpath {
            robot: robot.clone(),
            toolpath: toolpath.clone(),
        },
        Action::RunProgram {
            robot,
            program,
            block,
        } => ActionMsg::RunProgram {
            robot: robot.clone(),
            program: program.clone(),
            block: *block,
        },
        Action::StartRamp {
            robot,
            targets,
            duration,
            check,
        } => ActionMsg::StartRamp {
            robot: robot.clone(),
            targets: targets
                .iter()
                .map(|(joint, value)| RampTargetMsg {
                    joint: joint.clone(),
                    value: *value,
                })
                .collect(),
            duration: *duration,
            check: *check,
        },
        Action::Policy {
            policy,
            robot,
            group,
            hz,
            max_duration,
        } => ActionMsg::Policy {
            policy: policy.clone(),
            robot: robot.clone(),
            group: group.clone(),
            hz: *hz,
            max_duration: *max_duration,
        },
        Action::Attach {
            robot,
            object,
            link,
            touch_links,
            group,
        } => ActionMsg::Attach {
            robot: robot.clone(),
            object: object.clone(),
            link: link.clone(),
            touch_links: touch_links.clone(),
            group: group.clone(),
        },
        Action::Detach { object } => ActionMsg::Detach {
            object: object.clone(),
        },
        Action::Track {
            robot,
            object,
            link,
            group,
        } => ActionMsg::Track {
            robot: robot.clone(),
            object: object.clone(),
            link: link.clone(),
            group: group.clone(),
        },
        Action::Untrack { robot, group } => ActionMsg::Untrack {
            robot: robot.clone(),
            group: group.clone(),
        },
        Action::Set { signal, value } => ActionMsg::Set {
            signal: signal.clone(),
            value: *value,
        },
        Action::SetWord { word, value } => ActionMsg::SetWord {
            word: word.clone(),
            value: word_expr_msg(value),
        },
        Action::Device { device, command } => ActionMsg::Device {
            device: device.clone(),
            command: match command {
                DeviceCommand::Start => DeviceCommandMsg::Start,
                DeviceCommand::Stop => DeviceCommandMsg::Stop,
                DeviceCommand::SetSpeed(speed) => DeviceCommandMsg::SetSpeed { speed: *speed },
                DeviceCommand::MoveTo(position) => DeviceCommandMsg::MoveTo {
                    position: *position,
                },
                DeviceCommand::Goto { station } => DeviceCommandMsg::Goto {
                    station: station.clone(),
                },
                DeviceCommand::MoveToStop(stop) => {
                    DeviceCommandMsg::MoveToStop { stop: stop.clone() }
                }
                DeviceCommand::Advance(distance) => DeviceCommandMsg::Advance {
                    distance: *distance,
                },
            },
        },
        Action::Crouch {
            robot,
            depth,
            lean,
            duration,
        } => ActionMsg::Crouch {
            robot: robot.clone(),
            depth: *depth,
            lean: *lean,
            duration: *duration,
        },
    }
}

pub fn action_from_msg(msg: &ActionMsg) -> Action {
    match msg {
        ActionMsg::StartMotion { motion } => Action::StartMotion {
            motion: motion.clone(),
        },
        ActionMsg::StartToolpath { robot, toolpath } => Action::StartToolpath {
            robot: robot.clone(),
            toolpath: toolpath.clone(),
        },
        ActionMsg::RunProgram {
            robot,
            program,
            block,
        } => Action::RunProgram {
            robot: robot.clone(),
            program: program.clone(),
            block: *block,
        },
        ActionMsg::StartRamp {
            robot,
            targets,
            duration,
            check,
        } => Action::StartRamp {
            robot: robot.clone(),
            targets: targets.iter().map(|t| (t.joint.clone(), t.value)).collect(),
            duration: *duration,
            check: *check,
        },
        ActionMsg::Policy {
            policy,
            robot,
            group,
            hz,
            max_duration,
        } => Action::Policy {
            policy: policy.clone(),
            robot: robot.clone(),
            group: group.clone(),
            hz: *hz,
            max_duration: *max_duration,
        },
        ActionMsg::Attach {
            robot,
            object,
            link,
            touch_links,
            group,
        } => Action::Attach {
            robot: robot.clone(),
            object: object.clone(),
            link: link.clone(),
            touch_links: touch_links.clone(),
            group: group.clone(),
        },
        ActionMsg::Detach { object } => Action::Detach {
            object: object.clone(),
        },
        ActionMsg::Track {
            robot,
            object,
            link,
            group,
        } => Action::Track {
            robot: robot.clone(),
            object: object.clone(),
            link: link.clone(),
            group: group.clone(),
        },
        ActionMsg::Untrack { robot, group } => Action::Untrack {
            robot: robot.clone(),
            group: group.clone(),
        },
        ActionMsg::Set { signal, value } => Action::Set {
            signal: signal.clone(),
            value: *value,
        },
        ActionMsg::SetWord { word, value } => Action::SetWord {
            word: word.clone(),
            value: word_expr_from_msg(value),
        },
        ActionMsg::Device { device, command } => Action::Device {
            device: device.clone(),
            command: match command {
                DeviceCommandMsg::Start => DeviceCommand::Start,
                DeviceCommandMsg::Stop => DeviceCommand::Stop,
                DeviceCommandMsg::SetSpeed { speed } => DeviceCommand::SetSpeed(*speed),
                DeviceCommandMsg::MoveTo { position } => DeviceCommand::MoveTo(*position),
                DeviceCommandMsg::Goto { station } => DeviceCommand::Goto {
                    station: station.clone(),
                },
                DeviceCommandMsg::MoveToStop { stop } => DeviceCommand::MoveToStop(stop.clone()),
                DeviceCommandMsg::Advance { distance } => DeviceCommand::Advance(*distance),
            },
        },
        ActionMsg::Crouch {
            robot,
            depth,
            lean,
            duration,
        } => Action::Crouch {
            robot: robot.clone(),
            depth: *depth,
            lean: *lean,
            duration: *duration,
        },
    }
}

pub fn seq_condition_msg(condition: &Condition) -> ConditionMsg {
    match condition {
        Condition::Immediately => ConditionMsg::Immediately,
        Condition::Done => ConditionMsg::Done,
        Condition::RobotDone { robot } => ConditionMsg::RobotDone {
            robot: robot.clone(),
        },
        Condition::GroupDone { robot, group } => ConditionMsg::GroupDone {
            robot: robot.clone(),
            group: group.clone(),
        },
        Condition::Elapsed { seconds } => ConditionMsg::Elapsed { seconds: *seconds },
        Condition::Signal { name, value } => ConditionMsg::Signal {
            name: name.clone(),
            value: *value,
        },
        Condition::Rising { name } => ConditionMsg::Rising { name: name.clone() },
        Condition::Falling { name } => ConditionMsg::Falling { name: name.clone() },
        Condition::DeviceDone { device } => ConditionMsg::DeviceDone {
            device: device.clone(),
        },
        Condition::All(cs) => ConditionMsg::All {
            conditions: cs.iter().map(seq_condition_msg).collect(),
        },
        Condition::Any(cs) => ConditionMsg::Any {
            conditions: cs.iter().map(seq_condition_msg).collect(),
        },
        Condition::Not(c) => ConditionMsg::Not {
            condition: Box::new(seq_condition_msg(c)),
        },
        Condition::StepActive { sequence, step } => ConditionMsg::StepActive {
            sequence: sequence.clone(),
            step: step.clone(),
        },
        Condition::Compare { left, op, right } => ConditionMsg::Compare {
            left: operand_msg(left),
            op: match op {
                crate::seq::CompareOp::Ge => CompareOpMsg::Ge,
                crate::seq::CompareOp::Gt => CompareOpMsg::Gt,
                crate::seq::CompareOp::Le => CompareOpMsg::Le,
                crate::seq::CompareOp::Lt => CompareOpMsg::Lt,
                crate::seq::CompareOp::Eq => CompareOpMsg::Eq,
                crate::seq::CompareOp::Ne => CompareOpMsg::Ne,
            },
            right: operand_msg(right),
        },
    }
}

pub fn seq_condition_from_msg(msg: &ConditionMsg) -> Condition {
    match msg {
        ConditionMsg::Immediately => Condition::Immediately,
        ConditionMsg::Done => Condition::Done,
        ConditionMsg::RobotDone { robot } => Condition::RobotDone {
            robot: robot.clone(),
        },
        ConditionMsg::GroupDone { robot, group } => Condition::GroupDone {
            robot: robot.clone(),
            group: group.clone(),
        },
        ConditionMsg::Elapsed { seconds } => Condition::Elapsed { seconds: *seconds },
        ConditionMsg::Signal { name, value } => Condition::Signal {
            name: name.clone(),
            value: *value,
        },
        ConditionMsg::Rising { name } => Condition::Rising { name: name.clone() },
        ConditionMsg::Falling { name } => Condition::Falling { name: name.clone() },
        ConditionMsg::DeviceDone { device } => Condition::DeviceDone {
            device: device.clone(),
        },
        ConditionMsg::All { conditions } => {
            Condition::All(conditions.iter().map(seq_condition_from_msg).collect())
        }
        ConditionMsg::Any { conditions } => {
            Condition::Any(conditions.iter().map(seq_condition_from_msg).collect())
        }
        ConditionMsg::Not { condition } => {
            Condition::Not(Box::new(seq_condition_from_msg(condition)))
        }
        ConditionMsg::StepActive { sequence, step } => Condition::StepActive {
            sequence: sequence.clone(),
            step: step.clone(),
        },
        ConditionMsg::Compare { left, op, right } => Condition::Compare {
            left: operand_from_msg(left),
            op: match op {
                CompareOpMsg::Ge => crate::seq::CompareOp::Ge,
                CompareOpMsg::Gt => crate::seq::CompareOp::Gt,
                CompareOpMsg::Le => crate::seq::CompareOp::Le,
                CompareOpMsg::Lt => crate::seq::CompareOp::Lt,
                CompareOpMsg::Eq => crate::seq::CompareOp::Eq,
                CompareOpMsg::Ne => crate::seq::CompareOp::Ne,
            },
            right: operand_from_msg(right),
        },
    }
}

pub fn operand_msg(operand: &crate::seq::Operand) -> OperandMsg {
    match operand {
        crate::seq::Operand::Word(name) => OperandMsg::Word(name.clone()),
        crate::seq::Operand::Const(x) => OperandMsg::Const(*x),
    }
}

pub fn operand_from_msg(msg: &OperandMsg) -> crate::seq::Operand {
    match msg {
        OperandMsg::Word(name) => crate::seq::Operand::Word(name.clone()),
        OperandMsg::Const(x) => crate::seq::Operand::Const(*x),
    }
}

pub fn word_expr_msg(value: &crate::seq::WordExpr) -> WordExprMsg {
    use crate::seq::ArithOp;
    WordExprMsg {
        left: operand_msg(&value.left),
        op: value.op.as_ref().map(|(op, _)| match op {
            ArithOp::Add => ArithOpMsg::Add,
            ArithOp::Sub => ArithOpMsg::Sub,
            ArithOp::Mul => ArithOpMsg::Mul,
            ArithOp::Div => ArithOpMsg::Div,
        }),
        right: value.op.as_ref().map(|(_, r)| operand_msg(r)),
    }
}

pub fn word_expr_from_msg(msg: &WordExprMsg) -> crate::seq::WordExpr {
    use crate::seq::ArithOp;
    crate::seq::WordExpr {
        left: operand_from_msg(&msg.left),
        op: match (&msg.op, &msg.right) {
            (Some(op), Some(right)) => Some((
                match op {
                    ArithOpMsg::Add => ArithOp::Add,
                    ArithOpMsg::Sub => ArithOp::Sub,
                    ArithOpMsg::Mul => ArithOp::Mul,
                    ArithOpMsg::Div => ArithOp::Div,
                },
                operand_from_msg(right),
            )),
            _ => None,
        },
    }
}

pub fn word_def_msg(word: &crate::seq::WordDef) -> WordDefMsg {
    WordDefMsg {
        name: word.name.clone(),
        initial: word.initial,
        integer: word.integer,
    }
}

pub fn analog_msg(analog: &crate::seq::Analog) -> AnalogMsg {
    AnalogMsg {
        name: analog.name.clone(),
        source: analog.source.clone(),
        range: [analog.range.0, analog.range.1],
        unit: analog.unit.clone(),
        raw: [analog.raw.0, analog.raw.1],
        place: analog.place.clone(),
    }
}

pub fn analog_from_msg(msg: &AnalogMsg) -> crate::seq::Analog {
    crate::seq::Analog {
        name: msg.name.clone(),
        source: msg.source.clone(),
        range: (msg.range[0], msg.range[1]),
        unit: msg.unit.clone(),
        raw: (msg.raw[0], msg.raw[1]),
        place: msg.place.clone(),
    }
}

fn step_msg(step: &Step) -> StepMsg {
    StepMsg {
        name: step.name.clone(),
        actions: step.actions.iter().map(action_msg).collect(),
        transition: seq_condition_msg(&step.transition),
        select: step
            .select
            .iter()
            .map(|arm| SelectArmMsg {
                condition: seq_condition_msg(&arm.condition),
                steps: arm.steps.iter().map(step_msg).collect(),
            })
            .collect(),
    }
}

fn step_from_msg(msg: &StepMsg) -> Step {
    Step {
        name: msg.name.clone(),
        actions: msg.actions.iter().map(action_from_msg).collect(),
        transition: seq_condition_from_msg(&msg.transition),
        select: msg
            .select
            .iter()
            .map(|arm| crate::seq::SelectArm {
                condition: seq_condition_from_msg(&arm.condition),
                steps: arm.steps.iter().map(step_from_msg).collect(),
            })
            .collect(),
    }
}

pub fn sequence_msg(sequence: &Sequence) -> SequenceMsg {
    SequenceMsg {
        name: sequence.name.clone(),
        steps: sequence.steps.iter().map(step_msg).collect(),
        logic: None,
    }
}

/// A program as its message: the step chain with its rungs and gates.
pub fn program_msg(scene: &Scene, sequence: &Sequence) -> SequenceMsg {
    SequenceMsg {
        logic: scene.logic(&sequence.name).map(logic_msg),
        ..sequence_msg(sequence)
    }
}

pub fn sequence_from_msg(msg: &SequenceMsg) -> Sequence {
    Sequence {
        name: msg.name.clone(),
        steps: msg.steps.iter().map(step_from_msg).collect(),
    }
}

pub fn logic_msg(logic: &crate::seq::Logic) -> LogicMsg {
    use crate::seq::RungOutput;
    LogicMsg {
        rungs: logic
            .rungs
            .iter()
            .map(|r| RungMsg {
                comment: r.comment.clone(),
                condition: seq_condition_msg(&r.condition),
                outputs: r
                    .outputs
                    .iter()
                    .map(|o| match o {
                        RungOutput::Coil { target } => RungOutputMsg::Coil {
                            target: target.clone(),
                        },
                        RungOutput::Set { signal } => RungOutputMsg::Set {
                            signal: signal.clone(),
                        },
                        RungOutput::Reset { signal } => RungOutputMsg::Reset {
                            signal: signal.clone(),
                        },
                        RungOutput::Ton { signal, seconds } => RungOutputMsg::Ton {
                            signal: signal.clone(),
                            seconds: *seconds,
                        },
                        RungOutput::Ctu { signal, preset } => RungOutputMsg::Ctu {
                            signal: signal.clone(),
                            preset: *preset,
                        },
                        RungOutput::Move { word, value } => RungOutputMsg::Move {
                            word: word.clone(),
                            value: word_expr_msg(value),
                        },
                    })
                    .collect(),
            })
            .collect(),
        enable: logic.enable.as_ref().map(seq_condition_msg),
        reset: logic.reset.as_ref().map(seq_condition_msg),
        cycle: logic.cycle,
        plant: logic.plant,
    }
}

/// The logic of the program a sequence message carries (empty when the
/// message has none — storing it clears the program's rungs and gates).
pub fn logic_from_msg(msg: &SequenceMsg) -> crate::seq::Logic {
    use crate::seq::{Logic, Rung, RungOutput};
    let Some(l) = &msg.logic else {
        return Logic {
            name: msg.name.clone(),
            ..Default::default()
        };
    };
    Logic {
        name: msg.name.clone(),
        rungs: l
            .rungs
            .iter()
            .map(|r| Rung {
                comment: r.comment.clone(),
                condition: seq_condition_from_msg(&r.condition),
                outputs: r
                    .outputs
                    .iter()
                    .map(|o| match o {
                        RungOutputMsg::Coil { target } => RungOutput::Coil {
                            target: target.clone(),
                        },
                        RungOutputMsg::Set { signal } => RungOutput::Set {
                            signal: signal.clone(),
                        },
                        RungOutputMsg::Reset { signal } => RungOutput::Reset {
                            signal: signal.clone(),
                        },
                        RungOutputMsg::Ton { signal, seconds } => RungOutput::Ton {
                            signal: signal.clone(),
                            seconds: *seconds,
                        },
                        RungOutputMsg::Ctu { signal, preset } => RungOutput::Ctu {
                            signal: signal.clone(),
                            preset: *preset,
                        },
                        RungOutputMsg::Move { word, value } => RungOutput::Move {
                            word: word.clone(),
                            value: word_expr_from_msg(value),
                        },
                    })
                    .collect(),
            })
            .collect(),
        enable: l.enable.as_ref().map(seq_condition_from_msg),
        reset: l.reset.as_ref().map(seq_condition_from_msg),
        cycle: l.cycle,
        plant: l.plant,
    }
}

pub fn signal_def_msg(signal: &SignalDef) -> SignalDefMsg {
    SignalDefMsg {
        name: signal.name.clone(),
        initial: signal.initial,
    }
}

/// The full sequence + signal lists as a `sequences` message.
pub fn sequences_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Sequences {
        sequences: scene
            .sequences()
            .iter()
            .map(|s| program_msg(scene, s))
            .collect(),
        signals: scene.signals().iter().map(signal_def_msg).collect(),
        words: scene.words().iter().map(word_def_msg).collect(),
        analogs: scene.analogs().iter().map(analog_msg).collect(),
    }
}

pub fn sensor_msg(sensor: &Sensor) -> SensorMsg {
    SensorMsg {
        mount: sensor.mount.clone(),
        ids: sensor.ids.as_ref().map(|ids| {
            ids.iter()
                .map(|(obstacle, id)| IdEntryMsg {
                    obstacle: obstacle.clone(),
                    id: *id,
                })
                .collect()
        }),
        name: sensor.name.clone(),
        kind: match &sensor.kind {
            SensorKind::Zone { pose, size } => SensorKindMsg::Zone {
                pose: PoseMsg::from(pose),
                size: [size.x, size.y, size.z],
            },
            SensorKind::Beam { from, to, radius } => SensorKindMsg::Beam {
                from: [from.x, from.y, from.z],
                to: [to.x, to.y, to.z],
                radius: *radius,
            },
            SensorKind::Vision {
                camera,
                detect_range,
                occlusion,
            } => SensorKindMsg::Vision {
                camera: camera.clone(),
                detect_range: *detect_range,
                occlusion: *occlusion,
            },
            SensorKind::Field {
                lidar,
                range,
                sector,
                shadowing,
            } => SensorKindMsg::Field {
                lidar: lidar.clone(),
                range: *range,
                sector: *sector,
                shadowing: *shadowing,
            },
        },
        watch: match &sensor.watch {
            SensorWatch::Objects(names) => SensorWatchMsg::Objects {
                names: names.clone(),
            },
            SensorWatch::AllObjects => SensorWatchMsg::AllObjects,
            SensorWatch::Robot => SensorWatchMsg::Robot,
            SensorWatch::Robots(names) => SensorWatchMsg::Robots {
                names: names.clone(),
            },
            SensorWatch::Groups(groups) => SensorWatchMsg::Groups {
                groups: groups
                    .iter()
                    .map(|(robot, group)| GroupRefMsg {
                        robot: robot.clone(),
                        group: group.clone(),
                    })
                    .collect(),
            },
            SensorWatch::All => SensorWatchMsg::All,
        },
    }
}

pub fn sensor_from_msg(msg: &SensorMsg) -> Sensor {
    Sensor {
        mount: msg.mount.clone(),
        ids: msg
            .ids
            .as_ref()
            .map(|ids| ids.iter().map(|e| (e.obstacle.clone(), e.id)).collect()),
        name: msg.name.clone(),
        kind: match &msg.kind {
            SensorKindMsg::Zone { pose, size } => SensorKind::Zone {
                pose: pose.into(),
                size: Vector3::new(size[0], size[1], size[2]),
            },
            SensorKindMsg::Beam { from, to, radius } => SensorKind::Beam {
                from: nalgebra::Point3::new(from[0], from[1], from[2]),
                to: nalgebra::Point3::new(to[0], to[1], to[2]),
                radius: *radius,
            },
            SensorKindMsg::Vision {
                camera,
                detect_range,
                occlusion,
            } => SensorKind::Vision {
                camera: camera.clone(),
                detect_range: *detect_range,
                occlusion: *occlusion,
            },
            SensorKindMsg::Field {
                lidar,
                range,
                sector,
                shadowing,
            } => SensorKind::Field {
                lidar: lidar.clone(),
                range: *range,
                sector: *sector,
                shadowing: *shadowing,
            },
        },
        watch: match &msg.watch {
            SensorWatchMsg::Objects { names } => SensorWatch::Objects(names.clone()),
            SensorWatchMsg::AllObjects => SensorWatch::AllObjects,
            SensorWatchMsg::Robots { names } => SensorWatch::Robots(names.clone()),
            SensorWatchMsg::Groups { groups } => SensorWatch::Groups(
                groups
                    .iter()
                    .map(|g| (g.robot.clone(), g.group.clone()))
                    .collect(),
            ),
            SensorWatchMsg::Robot => SensorWatch::Robot,
            SensorWatchMsg::All => SensorWatch::All,
        },
    }
}

pub fn camera_msg(camera: &crate::seq::Camera) -> CameraMsg {
    CameraMsg {
        name: camera.name.clone(),
        body_visible: camera.body_visible,
        mount: match &camera.mount {
            crate::seq::CameraMount::World => CameraMountMsg::World,
            crate::seq::CameraMount::Vehicle { device } => CameraMountMsg::Vehicle {
                device: device.clone(),
            },
            crate::seq::CameraMount::Link { robot, link } => CameraMountMsg::Link {
                robot: robot.clone(),
                link: link.clone(),
            },
        },
        pose: PoseMsg::from(&camera.pose),
        fov_deg: camera.fov_deg,
        resolution: camera.resolution,
        near: camera.near,
        far: camera.far,
    }
}

pub fn camera_from_msg(msg: &CameraMsg) -> crate::seq::Camera {
    crate::seq::Camera {
        name: msg.name.clone(),
        body_visible: msg.body_visible,
        mount: match &msg.mount {
            CameraMountMsg::World => crate::seq::CameraMount::World,
            CameraMountMsg::Vehicle { device } => crate::seq::CameraMount::Vehicle {
                device: device.clone(),
            },
            CameraMountMsg::Link { robot, link } => crate::seq::CameraMount::Link {
                robot: robot.clone(),
                link: link.clone(),
            },
        },
        pose: (&msg.pose).into(),
        fov_deg: msg.fov_deg,
        resolution: msg.resolution,
        near: msg.near,
        far: msg.far,
    }
}

/// The full camera list as a `cameras` message.
pub fn cameras_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Cameras {
        cameras: scene.cameras().iter().map(camera_msg).collect(),
    }
}

pub fn lidar_msg(lidar: &crate::seq::Lidar) -> LidarMsg {
    LidarMsg {
        name: lidar.name.clone(),
        body_visible: lidar.body_visible,
        mount: match &lidar.mount {
            crate::seq::LidarMount::World => LidarMountMsg::World,
            crate::seq::LidarMount::Vehicle { device } => LidarMountMsg::Vehicle {
                device: device.clone(),
            },
            crate::seq::LidarMount::Link { robot, link } => LidarMountMsg::Link {
                robot: robot.clone(),
                link: link.clone(),
            },
        },
        pose: PoseMsg::from(&lidar.pose),
        fov_deg: lidar.fov_deg,
        range: lidar.range,
        resolution_deg: lidar.resolution_deg,
        channels: lidar.channels,
        vfov_deg: lidar.vfov_deg,
    }
}

pub fn lidar_from_msg(msg: &LidarMsg) -> crate::seq::Lidar {
    crate::seq::Lidar {
        name: msg.name.clone(),
        body_visible: msg.body_visible,
        mount: match &msg.mount {
            LidarMountMsg::World => crate::seq::LidarMount::World,
            LidarMountMsg::Vehicle { device } => crate::seq::LidarMount::Vehicle {
                device: device.clone(),
            },
            LidarMountMsg::Link { robot, link } => crate::seq::LidarMount::Link {
                robot: robot.clone(),
                link: link.clone(),
            },
        },
        pose: (&msg.pose).into(),
        fov_deg: msg.fov_deg,
        range: msg.range,
        resolution_deg: msg.resolution_deg,
        channels: msg.channels,
        vfov_deg: msg.vfov_deg,
    }
}

/// The full LiDAR list as a `lidars` message.
pub fn lidars_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Lidars {
        lidars: scene.lidars().iter().map(lidar_msg).collect(),
    }
}

pub fn device_msg(device: &Device) -> DeviceMsg {
    DeviceMsg {
        name: device.name.clone(),
        kind: match &device.kind {
            DeviceKind::Conveyor {
                zone_pose,
                zone_size,
                velocity,
                running,
                encoder,
            } => DeviceKindMsg::Conveyor {
                zone_pose: PoseMsg::from(zone_pose),
                zone_size: [zone_size.x, zone_size.y, zone_size.z],
                velocity: [velocity.x, velocity.y, velocity.z],
                running: *running,
                encoder: *encoder,
            },
            DeviceKind::LinearAxis {
                objects,
                axis,
                speed,
                position,
                range,
                stops,
                coils,
                encoder,
                tray,
            } => DeviceKindMsg::LinearAxis {
                objects: objects.clone(),
                axis: [axis.x, axis.y, axis.z],
                speed: *speed,
                position: *position,
                range: [range.0, range.1],
                stops: stops
                    .iter()
                    .map(|(name, at)| LiftStopMsg {
                        name: name.clone(),
                        at: *at,
                    })
                    .collect(),
                coils: coils
                    .iter()
                    .map(|(coil, stop)| CoilMsg {
                        coil: coil.clone(),
                        stop: stop.clone(),
                    })
                    .collect(),
                encoder: *encoder,
                tray: tray.as_ref().map(|(pose, size)| VehicleTrayMsg {
                    pose: PoseMsg::from(pose),
                    size: [size.x, size.y, size.z],
                }),
            },
            DeviceKind::Source {
                pool,
                park,
                pitch,
                pose,
                interval,
                running,
            } => DeviceKindMsg::Source {
                pool: pool.clone(),
                park: PoseMsg::from(park),
                pitch: [pitch.x, pitch.y, pitch.z],
                pose: PoseMsg::from(pose),
                interval: *interval,
                running: *running,
            },
            DeviceKind::Sink {
                zone_pose,
                zone_size,
                source,
            } => DeviceKindMsg::Sink {
                zone_pose: PoseMsg::from(zone_pose),
                zone_size: [zone_size.x, zone_size.y, zone_size.z],
                source: source.clone(),
            },
            DeviceKind::Vehicle {
                path,
                wheels,
                body,
                speed,
                turn_speed,
                start,
                drive,
                tray,
                members,
            } => DeviceKindMsg::Vehicle {
                members: members
                    .iter()
                    .map(|m| FormationMemberMsg {
                        vehicle: m.vehicle.clone(),
                        slot: PoseMsg::from(&m.slot),
                    })
                    .collect(),
                wheels: wheels.clone(),
                allow_reverse: drive.allow_reverse(),
                max_grade: drive.max_grade(),
                reverse_speed: drive.reverse_speed_stated(),
                prefer: match drive.prefer() {
                    crate::seq::Gear::Forward => None,
                    gear => Some(gear.into()),
                },
                turn_radius: drive.turn_radius(),
                holonomic: matches!(drive, crate::seq::Drive::Holonomic { .. }),
                aerial: match drive {
                    crate::seq::Drive::Aerial {
                        climb_speed,
                        descent_speed,
                        yaw,
                    } => Some(AerialMsg {
                        climb_speed: *climb_speed,
                        descent_speed: *descent_speed,
                        fixed_yaw: match yaw {
                            crate::seq::AerialYaw::Fixed(psi) => Some(*psi),
                            crate::seq::AerialYaw::Course => None,
                        },
                    }),
                    crate::seq::Drive::Differential { .. }
                    | crate::seq::Drive::Steered { .. }
                    | crate::seq::Drive::Holonomic { .. } => None,
                },
                tray: tray.map(|(pose, size)| VehicleTrayMsg {
                    pose: PoseMsg::from(&pose),
                    size: [size.x, size.y, size.z],
                }),
                path: VehiclePathMsg {
                    waypoints: path.waypoints.iter().map(|p| [p.x, p.y, p.z]).collect(),
                    stations: path
                        .stations
                        .iter()
                        .map(|(name, index)| VehicleStationMsg {
                            name: name.clone(),
                            index: *index,
                            arrive: path.arrival(name).map(GearMsg::from),
                        })
                        .collect(),
                    ring: path.ring,
                },
                body: body.clone(),
                speed: *speed,
                turn_speed: *turn_speed,
                start: start.clone(),
            },
            DeviceKind::Lift {
                car,
                zone_pose,
                zone_size,
                axis,
                speed,
                stops,
                start,
            } => DeviceKindMsg::Lift {
                car: car.clone(),
                zone_pose: PoseMsg::from(zone_pose),
                zone_size: [zone_size.x, zone_size.y, zone_size.z],
                axis: [axis.x, axis.y, axis.z],
                speed: *speed,
                stops: stops
                    .iter()
                    .map(|(name, at)| LiftStopMsg {
                        name: name.clone(),
                        at: *at,
                    })
                    .collect(),
                start: start.clone(),
            },
        },
    }
}

pub fn device_from_msg(msg: &DeviceMsg) -> Device {
    Device {
        name: msg.name.clone(),
        kind: match &msg.kind {
            DeviceKindMsg::Conveyor {
                zone_pose,
                zone_size,
                velocity,
                running,
                encoder,
            } => DeviceKind::Conveyor {
                zone_pose: zone_pose.into(),
                zone_size: Vector3::new(zone_size[0], zone_size[1], zone_size[2]),
                velocity: Vector3::new(velocity[0], velocity[1], velocity[2]),
                running: *running,
                encoder: *encoder,
            },
            DeviceKindMsg::LinearAxis {
                objects,
                axis,
                speed,
                position,
                range,
                stops,
                coils,
                encoder,
                tray,
            } => DeviceKind::LinearAxis {
                objects: objects.clone(),
                axis: nalgebra::Unit::try_new(Vector3::new(axis[0], axis[1], axis[2]), 1e-9)
                    .unwrap_or_else(|| nalgebra::Unit::new_unchecked(Vector3::x())),
                speed: *speed,
                position: *position,
                range: (range[0], range[1]),
                stops: stops.iter().map(|s| (s.name.clone(), s.at)).collect(),
                coils: coils
                    .iter()
                    .map(|c| (c.coil.clone(), c.stop.clone()))
                    .collect(),
                encoder: *encoder,
                tray: tray.as_ref().map(|t| {
                    (
                        (&t.pose).into(),
                        Vector3::new(t.size[0], t.size[1], t.size[2]),
                    )
                }),
            },
            DeviceKindMsg::Source {
                pool,
                park,
                pitch,
                pose,
                interval,
                running,
            } => DeviceKind::Source {
                pool: pool.clone(),
                park: park.into(),
                pitch: Vector3::new(pitch[0], pitch[1], pitch[2]),
                pose: pose.into(),
                interval: *interval,
                running: *running,
            },
            DeviceKindMsg::Sink {
                zone_pose,
                zone_size,
                source,
            } => DeviceKind::Sink {
                zone_pose: zone_pose.into(),
                zone_size: Vector3::new(zone_size[0], zone_size[1], zone_size[2]),
                source: source.clone(),
            },
            DeviceKindMsg::Vehicle {
                path,
                wheels,
                body,
                speed,
                turn_speed,
                start,
                allow_reverse,
                max_grade,
                reverse_speed,
                prefer,
                turn_radius,
                holonomic,
                aerial,
                tray,
                members,
            } => DeviceKind::Vehicle {
                members: members
                    .iter()
                    .map(|m| crate::seq::FormationMember {
                        vehicle: m.vehicle.clone(),
                        slot: (&m.slot).into(),
                    })
                    .collect(),
                wheels: wheels.clone(),
                drive: match aerial {
                    Some(a) => crate::seq::Drive::Aerial {
                        climb_speed: a.climb_speed,
                        descent_speed: a.descent_speed,
                        yaw: a
                            .fixed_yaw
                            .map(crate::seq::AerialYaw::Fixed)
                            .unwrap_or(crate::seq::AerialYaw::Course),
                    },
                    None if *holonomic => crate::seq::Drive::Holonomic {
                        max_grade: *max_grade,
                    },
                    None if turn_radius.is_some() => crate::seq::Drive::Steered {
                        turn_radius: turn_radius.unwrap_or(0.0),
                        allow_reverse: *allow_reverse,
                        reverse_speed: *reverse_speed,
                        prefer: prefer.map(Into::into).unwrap_or_default(),
                    },
                    None => crate::seq::Drive::Differential {
                        allow_reverse: *allow_reverse,
                        max_grade: *max_grade,
                        reverse_speed: *reverse_speed,
                        prefer: prefer.map(Into::into).unwrap_or_default(),
                    },
                },
                tray: tray.as_ref().map(|t| {
                    (
                        (&t.pose).into(),
                        Vector3::new(t.size[0], t.size[1], t.size[2]),
                    )
                }),
                path: crate::seq::VehiclePath {
                    waypoints: path
                        .waypoints
                        .iter()
                        .map(|p| nalgebra::Point3::new(p[0], p[1], p[2]))
                        .collect(),
                    stations: path
                        .stations
                        .iter()
                        .map(|s| (s.name.clone(), s.index))
                        .collect(),
                    ring: path.ring,
                    arrivals: path
                        .stations
                        .iter()
                        .filter_map(|s| s.arrive.map(|g| (s.name.clone(), g.into())))
                        .collect(),
                },
                body: body.clone(),
                speed: *speed,
                turn_speed: *turn_speed,
                start: start.clone(),
            },
            DeviceKindMsg::Lift {
                car,
                zone_pose,
                zone_size,
                axis,
                speed,
                stops,
                start,
            } => DeviceKind::Lift {
                car: car.clone(),
                zone_pose: zone_pose.into(),
                zone_size: Vector3::new(zone_size[0], zone_size[1], zone_size[2]),
                axis: nalgebra::Unit::try_new(Vector3::new(axis[0], axis[1], axis[2]), 1e-9)
                    .unwrap_or_else(|| nalgebra::Unit::new_unchecked(Vector3::z())),
                speed: *speed,
                stops: stops.iter().map(|s| (s.name.clone(), s.at)).collect(),
                start: start.clone(),
            },
        },
    }
}

/// The full pseudo-sensor list as a `sensors` message.
pub fn sensors_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Sensors {
        sensors: scene.sensors().iter().map(sensor_msg).collect(),
    }
}

pub fn scenario_msg(scenario: &crate::seq::Scenario) -> ScenarioMsg {
    ScenarioMsg {
        name: scenario.name.clone(),
        signals: scenario
            .signals
            .iter()
            .map(|(name, value)| ScenarioSignalMsg {
                name: name.clone(),
                value: *value,
            })
            .collect(),
        obstacles: scenario
            .obstacles
            .iter()
            .map(|(name, pose)| ScenarioObstacleMsg {
                name: name.clone(),
                pose: PoseMsg::from(pose),
            })
            .collect(),
        joints: scenario
            .joints
            .iter()
            .map(|(robot, positions)| ScenarioJointsMsg {
                robot: robot.clone(),
                positions: positions.clone(),
            })
            .collect(),
        faults: scenario
            .faults
            .iter()
            .map(|f| match f.kind {
                crate::seq::FaultKind::StuckAt(value) => FaultMsg::Stuck {
                    target: f.target.clone(),
                    value,
                },
                crate::seq::FaultKind::Open => FaultMsg::Open {
                    target: f.target.clone(),
                },
                crate::seq::FaultKind::NodeDown => FaultMsg::NodeDown {
                    target: f.target.clone(),
                },
            })
            .collect(),
    }
}

pub fn scenario_from_msg(msg: &ScenarioMsg) -> crate::seq::Scenario {
    crate::seq::Scenario {
        name: msg.name.clone(),
        signals: msg
            .signals
            .iter()
            .map(|s| (s.name.clone(), s.value))
            .collect(),
        obstacles: msg
            .obstacles
            .iter()
            .map(|o| (o.name.clone(), (&o.pose).into()))
            .collect(),
        joints: msg
            .joints
            .iter()
            .map(|j| (j.robot.clone(), j.positions.clone()))
            .collect(),
        faults: msg
            .faults
            .iter()
            .map(|f| match f {
                FaultMsg::Stuck { target, value } => crate::seq::Fault {
                    target: target.clone(),
                    kind: crate::seq::FaultKind::StuckAt(*value),
                },
                FaultMsg::Open { target } => crate::seq::Fault {
                    target: target.clone(),
                    kind: crate::seq::FaultKind::Open,
                },
                FaultMsg::NodeDown { target } => crate::seq::Fault {
                    target: target.clone(),
                    kind: crate::seq::FaultKind::NodeDown,
                },
            })
            .collect(),
    }
}

/// The full scenario list as a `scenarios` message.
pub fn scenarios_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Scenarios {
        scenarios: scene.scenarios().iter().map(scenario_msg).collect(),
    }
}

/// The full weld-flash list as an `effects` message.
/// One derived I/O point (see `crate::iomap::IoPoint`), flattened for
/// the studio's table.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct IoPointMsg {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub aspect: Option<String>,
    /// `name` or `name.aspect`.
    pub label: String,
    /// `"input"` / `"output"`.
    pub direction: String,
    /// `"DI"`, `"DO"`, `"Word"`, ...
    pub kind: String,
    /// The derivation rule: `"sensor"`, `"signal:handshake"`, ...
    pub source: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub host: Option<String>,
    pub safety: bool,
    /// `(sequence, flat step index, step name)` triples.
    pub writers: Vec<StepRefMsg>,
    pub readers: Vec<StepRefMsg>,
    /// `"bound"`, `"unbound"`, `"internal"`, `"cosmetic"`, `"constant"`.
    pub status: String,
    /// The binding behind a bound point (`node`, `channel`, `address`,
    /// `tag`), when there is one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub node: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub channel: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub address: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tag: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct StepRefMsg {
    pub sequence: String,
    pub index: usize,
    pub name: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct IoFindingMsg {
    /// `"error"` / `"warning"` / `"info"`.
    pub severity: String,
    pub code: String,
    pub message: String,
    pub at: Vec<StepRefMsg>,
}

/// The topology graph (see `crate::iomap::Topology`), flattened for the
/// studio: kinds as strings, the edge's point / channel facts as optional
/// fields.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct TopologyMsg {
    pub nodes: Vec<TopoNodeMsg>,
    pub edges: Vec<TopoEdgeMsg>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct TopoNodeMsg {
    /// `host:PLC1`, `prog:transfer`, `sensor:eye`, `device:belt`, ...
    pub id: String,
    /// `"host"`, `"station"`, `"program"`, `"sensor"`, `"device"`,
    /// `"robot"`, `"field"`, `"declared"`.
    pub kind: String,
    pub label: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub host: Option<String>,
    /// A host that no node declares (`<cell>`, `<robot>`).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub implicit: bool,
    /// The declared node's kind (`"plc"`, `"remote io"`, ...) for hosts
    /// and stations.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub node_kind: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct TopoEdgeMsg {
    pub from: String,
    pub to: String,
    /// `"uplink"`, `"io"`, `"handshake"`, `"functional"`.
    pub kind: String,
    pub label: String,
    /// The signal lane behind the edge (live colouring), if any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lane: Option<String>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub safety: bool,
    /// `io` edges: the point label and its channel, when bound.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub point: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub node: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub channel: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub address: Option<String>,
    /// `uplink` edges: the bus label.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bus: Option<String>,
    /// `handshake` / `functional` edges: the signal.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub signal: Option<String>,
}

pub fn topology_msg(t: &crate::iomap::Topology) -> TopologyMsg {
    use crate::iomap::{TopoEdgeKind, TopoNodeKind};
    TopologyMsg {
        nodes: t
            .nodes
            .iter()
            .map(|n| TopoNodeMsg {
                id: n.id.clone(),
                kind: n.kind.as_str().to_string(),
                label: n.label.clone(),
                host: n.host.clone(),
                implicit: matches!(n.kind, TopoNodeKind::Host { implicit: true, .. }),
                node_kind: match &n.kind {
                    TopoNodeKind::Host { kind, .. } | TopoNodeKind::Station { kind } => {
                        Some(kind.clone())
                    }
                    _ => None,
                },
            })
            .collect(),
        edges: t
            .edges
            .iter()
            .map(|e| {
                let mut m = TopoEdgeMsg {
                    from: e.from.clone(),
                    to: e.to.clone(),
                    kind: e.kind.as_str().to_string(),
                    label: e.label.clone(),
                    lane: e.lane.clone(),
                    safety: e.safety,
                    point: None,
                    node: None,
                    channel: None,
                    address: None,
                    bus: None,
                    signal: None,
                };
                match &e.kind {
                    TopoEdgeKind::Uplink { bus } => m.bus = bus.clone(),
                    TopoEdgeKind::Io {
                        point,
                        node,
                        channel,
                        address,
                    } => {
                        m.point = Some(point.label());
                        m.node = node.clone();
                        m.channel = channel.clone();
                        m.address = address.clone();
                    }
                    TopoEdgeKind::Handshake { signal } | TopoEdgeKind::Functional { signal } => {
                        m.signal = Some(signal.clone())
                    }
                }
                m
            })
            .collect(),
    }
}

fn step_ref_msg(s: &crate::iomap::StepRef) -> StepRefMsg {
    StepRefMsg {
        sequence: s.sequence.clone(),
        index: s.index,
        name: s.name.clone(),
    }
}

/// The I/O map message: the authored layer plus the derivation over every
/// sequence. A scene whose sequences cannot be walked (an ambiguous robot
/// reference, an unknown motion) still gets the layer, with the reason as
/// an error finding and no points.
pub fn io_message(scene: &Scene) -> ServerMessage {
    use crate::iomap::{derive, PointStatus};
    let io = scene.io_map().clone();
    match derive(scene, None) {
        Ok(d) => ServerMessage::Io {
            points: d
                .points
                .iter()
                .map(|p| {
                    let binding = match p.status {
                        PointStatus::Bound(i) => io.bindings.get(i),
                        _ => None,
                    };
                    let channel = binding.and_then(|b| {
                        io.node(&b.node)
                            .and_then(|n| n.channels.iter().find(|c| c.id == b.channel))
                    });
                    IoPointMsg {
                        name: p.id.name.clone(),
                        aspect: p.id.aspect.map(|a| a.as_str().to_string()),
                        label: p.label(),
                        direction: p.id.direction.as_str().to_string(),
                        kind: p.kind.as_str().to_string(),
                        source: p.source.as_str().to_string(),
                        host: p.host.clone(),
                        safety: p.safety,
                        writers: p.writers.iter().map(step_ref_msg).collect(),
                        readers: p.readers.iter().map(step_ref_msg).collect(),
                        status: p.status.as_str().to_string(),
                        node: binding.map(|b| b.node.clone()),
                        channel: binding.map(|b| b.channel.clone()),
                        address: channel.and_then(|c| c.address.clone()),
                        tag: binding.and_then(|b| b.tag.clone()),
                    }
                })
                .collect(),
            findings: d
                .report
                .findings
                .iter()
                .map(|f| IoFindingMsg {
                    severity: f.severity.as_str().to_string(),
                    code: f.code.as_str().to_string(),
                    message: f.message.clone(),
                    at: f.at.iter().map(step_ref_msg).collect(),
                })
                .collect(),
            topology: topology_msg(&crate::iomap::topology(scene, &d, false)),
            io,
        },
        Err(e) => ServerMessage::Io {
            io,
            points: Vec::new(),
            findings: vec![IoFindingMsg {
                severity: "error".into(),
                code: "unknown_ref".into(),
                message: format!("the I/O map cannot be derived: {e}"),
                at: Vec::new(),
            }],
            topology: TopologyMsg {
                nodes: Vec::new(),
                edges: Vec::new(),
            },
        },
    }
}

pub fn effects_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Effects {
        flashes: scene
            .weld_flashes()
            .iter()
            .map(|f| FlashMsg {
                name: f.name.clone(),
                signal: f.signal.clone(),
                robot: f.robot.clone(),
                kind: flash_kind_msg(f.kind),
                spin_link: f.spin_link.clone(),
                cone: f.cone.map(|c| [c.length, c.radius]),
                obstacle: f.obstacle.clone(),
                color: f.color,
            })
            .collect(),
    }
}

/// The full device list as a `devices` message.
pub fn devices_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Devices {
        devices: scene.devices().iter().map(device_msg).collect(),
    }
}

/// One line of the bill of materials on the wire: a `BomRow` with the
/// order data flattened and the derived state made explicit.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct BomLineMsg {
    pub category: String,
    pub manufacturer: Option<String>,
    /// Model / part number, or the product name — whichever identified it.
    pub model: Option<String>,
    pub catalog: Option<crate::part::CatalogRef>,
    pub qty: u32,
    pub description: Option<String>,
    pub attributes: BTreeMap<String, crate::part::PartAttr>,
    /// Contents per purchase unit, when the catalog states them.
    pub order: Option<BomOrderMsg>,
    /// The residents, groups and derived lines this row stands for.
    pub targets: Vec<crate::part::BomTarget>,
    /// False while nothing identifies the product (`Bom::unidentified`).
    pub identified: bool,
}

/// A catalog product's purchase unit: what one order of it includes and
/// what its installation documents require alongside it.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct BomOrderMsg {
    pub part_number: Option<String>,
    /// `each`, `set`, ...
    pub unit: String,
    pub includes: Vec<BomOrderItemMsg>,
    pub requires: Vec<BomOrderItemMsg>,
    pub note: Option<String>,
}

/// One item of an order's `includes` / `requires`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[cfg_attr(feature = "ts", derive(ts_rs::TS), ts(export))]
pub struct BomOrderItemMsg {
    /// The item's name, or its category for a requirement that names none.
    pub name: String,
    pub qty: u32,
    pub part_number: Option<String>,
    pub catalog: Option<String>,
    pub note: Option<String>,
}

fn bom_order_msg(order: &botrail_model::mounting::CatalogOrder) -> BomOrderMsg {
    BomOrderMsg {
        part_number: order.part_number.clone(),
        unit: order.unit.clone(),
        includes: order
            .includes
            .iter()
            .map(|i| BomOrderItemMsg {
                name: i.name.clone(),
                qty: i.qty,
                part_number: i.part_number.clone(),
                catalog: i.catalog.clone(),
                note: i.note.clone(),
            })
            .collect(),
        requires: order
            .requires
            .iter()
            .map(|r| BomOrderItemMsg {
                name: r
                    .part_number
                    .clone()
                    .or_else(|| r.category.clone())
                    .or_else(|| r.catalog.clone())
                    .unwrap_or_default(),
                qty: r.qty,
                part_number: r.part_number.clone(),
                catalog: r.catalog.clone(),
                note: r.note.clone(),
            })
            .collect(),
        note: order.note.clone(),
    }
}

fn bom_line_msg(row: &crate::part::BomRow) -> BomLineMsg {
    BomLineMsg {
        category: row.category.clone(),
        manufacturer: row.manufacturer.clone(),
        model: row.model.clone(),
        catalog: row.catalog.clone(),
        qty: row.qty,
        description: row.description.clone(),
        attributes: row.attributes.clone(),
        order: row.order.as_ref().map(bom_order_msg),
        targets: row.targets.clone(),
        identified: !row.is_unidentified(),
    }
}

/// The bill of materials as a `bom` message.
pub fn bom_message(scene: &Scene) -> ServerMessage {
    let bom = scene.bom();
    let totals = bom
        .attribute_keys()
        .into_iter()
        .filter_map(|key| bom.total(&key).map(|total| (key, total)))
        .collect();
    ServerMessage::Bom {
        lines: bom.rows.iter().map(bom_line_msg).collect(),
        totals,
    }
}

/// The machine tools' controls and the part programs as an `nc` message.
/// A machine whose robot or axes no longer resolve is left out.
pub fn nc_message(scene: &Scene) -> ServerMessage {
    let cutter = |body: &crate::nc::NcToolBody| {
        match body.cutter {
            crate::nc::NcCutter::Flat => "flat",
            crate::nc::NcCutter::Ball => "ball",
            crate::nc::NcCutter::BullNose => "bull_nose",
            crate::nc::NcCutter::Drill => "drill",
        }
        .to_string()
    };
    ServerMessage::Nc {
        machines: scene
            .nc_machines()
            .iter()
            .filter_map(|machine| {
                let (_, axes, resolved) = scene.nc_axes(machine).ok()?;
                Some(NcMachineMsg {
                    robot: machine.robot.clone(),
                    axes,
                    travel: [0, 1, 2].map(|i| [resolved.lower[i], resolved.upper[i]]),
                    work_offsets: machine
                        .work_offsets
                        .iter()
                        .map(|(name, xyz)| NcWorkOffsetMsg {
                            name: name.clone(),
                            xyz: *xyz,
                        })
                        .collect(),
                    tools: machine
                        .tools
                        .iter()
                        .map(|(number, tool)| NcToolMsg {
                            number: *number,
                            length: tool.length,
                            diameter: tool.diameter,
                            cutter: tool.body.as_ref().map(cutter),
                            body_length: tool.body.as_ref().map(|body| body.length),
                        })
                        .collect(),
                    m_codes: machine
                        .m_codes
                        .iter()
                        .map(|(code, what)| NcMCodeMsg {
                            code: *code,
                            what: what.clone(),
                        })
                        .collect(),
                })
            })
            .collect(),
        programs: scene
            .nc_programs()
            .iter()
            .map(|program| NcProgramMsg {
                name: program.name.clone(),
                text: program.text.clone(),
            })
            .collect(),
    }
}

/// The full toolpath-overlay list as a `toolpaths` message.
pub fn toolpaths_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Toolpaths {
        toolpaths: scene
            .toolpaths()
            .iter()
            .filter_map(|tp| {
                let (feed, rapid) = crate::toolpath::overlay_polylines(scene, tp)?;
                Some(ToolpathOverlayMsg {
                    name: tp.name.clone(),
                    feed,
                    rapid,
                    marks: scene
                        .toolpath_marks(&tp.name)
                        .iter()
                        .map(|m| PathMarkMsg {
                            position: [m.position.x, m.position.y, m.position.z],
                            kind: m.kind.clone(),
                        })
                        .collect(),
                })
            })
            .collect(),
    }
}

/// Every route, resolved at the current poses, as a `routes` message.
pub fn routes_message(scene: &Scene) -> ServerMessage {
    use crate::routing::{AnchorKind, SpanKind};
    let report = scene.routing_report();
    let routes = scene
        .routing_plan()
        .routes
        .iter()
        .zip(&report.routes)
        .zip(&report.geometries)
        .map(|((route, row), geometry)| {
            let findings = report
                .findings
                .iter()
                .filter(|f| f.route == route.name)
                .map(|f| RouteFindingMsg {
                    severity: f.severity.clone(),
                    route: f.route.clone(),
                    code: f.code.clone(),
                    message: f.message.clone(),
                    position: f.position,
                    s_m: f.s_m,
                    t_s: f.t_s,
                    rope: f.rope.clone(),
                    sample: f.sample,
                })
                .collect();
            match geometry {
                Some(g) => RouteMsg {
                    name: route.name.clone(),
                    spec: route.spec.clone(),
                    kind: g.kind.as_str().to_string(),
                    medium: g.medium.map(|m| format!("{m:?}").to_lowercase()),
                    carries: route.carries.clone(),
                    centerline: g.centerline.clone(),
                    radius_m: g.od_m.map(|d| d / 2.0).unwrap_or(0.004),
                    color: g.color,
                    spans: g
                        .spans
                        .iter()
                        .enumerate()
                        .map(|(k, s)| RouteSpanMsg {
                            ropes: crate::routing::span_rope_names(&route.name, &g.spans, k),
                            kind: match s.kind {
                                SpanKind::Fixed => "fixed".to_string(),
                                SpanKind::Moving => "moving".to_string(),
                                SpanKind::Dressed => "dressed".to_string(),
                            },
                            from: s.from.clone(),
                            to: s.to.clone(),
                            from_s: s.from_s,
                            to_s: s.to_s,
                        })
                        .collect(),
                    anchors: g
                        .anchors
                        .iter()
                        .map(|a| RouteAnchorMsg {
                            name: a.name.clone(),
                            kind: match a.kind {
                                AnchorKind::Port => "port".to_string(),
                                AnchorKind::Clamp => "clamp".to_string(),
                            },
                            position: a.position,
                            exit: a.exit,
                            moving: a.moving,
                            holder: a.holder.name().to_string(),
                        })
                        .collect(),
                    length_m: g.length_m,
                    cut_length_m: g.cut_length_m,
                    purchase_length_m: g.purchase_length_m,
                    findings,
                    error: None,
                    via: route.via.clone(),
                },
                None => RouteMsg {
                    name: route.name.clone(),
                    spec: route.spec.clone(),
                    kind: row.kind.as_str().to_string(),
                    medium: None,
                    carries: route.carries.clone(),
                    centerline: Vec::new(),
                    radius_m: 0.004,
                    color: [0.45, 0.45, 0.47],
                    spans: Vec::new(),
                    anchors: Vec::new(),
                    length_m: 0.0,
                    cut_length_m: 0.0,
                    purchase_length_m: None,
                    error: report
                        .findings
                        .iter()
                        .find(|f| f.route == route.name && f.code == "route_endpoint")
                        .map(|f| f.message.clone()),
                    via: route.via.clone(),
                    findings,
                },
            }
        })
        .collect();
    let supports = scene
        .routing_plan()
        .supports
        .iter()
        .map(|s| RouteSupportMsg {
            name: s.name().to_string(),
            kind: match s {
                crate::routing::Support::Duct { .. } => "duct",
                crate::routing::Support::Clamp { .. } => "clamp",
                crate::routing::Support::Carrier { .. } => "carrier",
            }
            .to_string(),
        })
        .collect();
    ServerMessage::Routes { routes, supports }
}

/// The full frame list as a `frames` message.
pub fn frames_message(scene: &Scene) -> ServerMessage {
    ServerMessage::Frames {
        frames: scene
            .frames()
            .iter()
            .map(|f| FrameMsg {
                name: f.name.clone(),
                pose: PoseMsg::from(&f.pose),
            })
            .collect(),
    }
}

/// A scenery joint in wire form (and as a project saves it).
pub fn scenery_joint_msg(joint: &crate::scenery::SceneryJoint) -> SceneryJointMsg {
    SceneryJointMsg {
        name: joint.name.clone(),
        kind: match joint.kind {
            crate::scenery::SceneryJointKind::Hinge => SceneryJointKindMsg::Hinge,
            crate::scenery::SceneryJointKind::Slide => SceneryJointKindMsg::Slide,
        },
        base: joint.base.clone(),
        axis: [joint.axis.x, joint.axis.y, joint.axis.z],
        origin: [joint.origin.x, joint.origin.y, joint.origin.z],
        range: [joint.range.0, joint.range.1],
        position: joint.position,
        objects: joint.objects.clone(),
    }
}

/// The joint a wire form (or a saved project) describes.
pub fn scenery_joint_from_msg(msg: &SceneryJointMsg) -> crate::scenery::SceneryJoint {
    let axis = nalgebra::Vector3::from(msg.axis);
    crate::scenery::SceneryJoint {
        name: msg.name.clone(),
        kind: match msg.kind {
            SceneryJointKindMsg::Hinge => crate::scenery::SceneryJointKind::Hinge,
            SceneryJointKindMsg::Slide => crate::scenery::SceneryJointKind::Slide,
        },
        base: msg.base.clone(),
        axis: nalgebra::Unit::try_new(axis, 1e-9).unwrap_or_else(nalgebra::Vector3::z_axis),
        origin: nalgebra::Point3::from(msg.origin),
        range: (msg.range[0], msg.range[1]),
        position: msg.position,
        objects: msg.objects.clone(),
    }
}

/// The full scenery-joint list as a `scenery_joints` message.
pub fn scenery_joints_message(scene: &Scene) -> ServerMessage {
    ServerMessage::SceneryJoints {
        joints: scene
            .scenery_joints()
            .iter()
            .map(scenery_joint_msg)
            .collect(),
    }
}

/// A scene attachment in wire form (link indices become link names).
pub fn attachment_msg(scene: &Scene, attachment: &crate::Attachment) -> AttachmentMsg {
    let model = &scene.robots()[attachment.robot].model;
    AttachmentMsg {
        robot: (attachment.robot != 0).then(|| scene.robots()[attachment.robot].name.clone()),
        link: model.links[attachment.link].name.clone(),
        grasp: PoseMsg::from(&attachment.grasp),
        touch_links: attachment
            .touch_links
            .iter()
            .map(|&l| model.links[l].name.clone())
            .collect(),
    }
}

/// Converts a wire attachment back into a scene attachment. Unknown robot
/// or link names are rejected (`Err` carries the offending name).
pub fn attachment_from_msg(
    scene: &Scene,
    object: &str,
    msg: &AttachmentMsg,
) -> Result<crate::Attachment, String> {
    let robot = match &msg.robot {
        Some(name) => scene.robot_index(name).ok_or_else(|| name.clone())?,
        None => 0,
    };
    let model = &scene.robots()[robot].model;
    let link_index =
        |name: &str| -> Result<usize, String> { model.link_index(name).ok_or(name.to_string()) };
    Ok(crate::Attachment {
        object: object.to_string(),
        robot,
        link: link_index(&msg.link)?,
        grasp: (&msg.grasp).into(),
        touch_links: msg
            .touch_links
            .iter()
            .map(|l| link_index(l))
            .collect::<Result<_, _>>()?,
    })
}

/// The full obstacle list as an `obstacles` message; `mesh_url` maps a mesh
/// obstacle's file path to the URL + extension clients fetch it from.
pub fn obstacles_message(
    scene: &Scene,
    mut mesh_url: impl FnMut(&Path) -> (String, String),
) -> ServerMessage {
    ServerMessage::Obstacles {
        obstacles: scene
            .obstacles()
            .iter()
            .map(|o| ObstacleMsg {
                name: o.name.clone(),
                geometry: geometry_msg(&o.geometry, &mut mesh_url),
                visual_asset: o
                    .visual_asset
                    .as_ref()
                    .map(|v| Box::new(visual_asset_msg(v, &mut mesh_url))),
                pose: PoseMsg::from(&o.pose),
                enabled: o.enabled,
                visible: o.visible,
                walkable: o.walkable,
                stopper: o.stopper,
                color: o.color,
                material: o.material.map(Into::into),
                legend: o.legend.as_ref().map(Into::into),
                attached_to: scene.attachment(&o.name).map(|a| attachment_msg(scene, a)),
                physics: o.physics.as_ref().map(Into::into),
            })
            .collect(),
    }
}

fn collider_ref(scene: &Scene, id: ColliderId) -> ColliderRefMsg {
    match id {
        ColliderId::Link { robot, link } => ColliderRefMsg::Link {
            robot: scene.robots()[robot].name.clone(),
            name: scene.robots()[robot].model.links[link].name.clone(),
        },
        ColliderId::Obstacle(k) => ColliderRefMsg::Obstacle {
            name: scene.obstacles()[k].name.clone(),
        },
        // A cable's fixed span, by its route name (nothing in the tree to
        // light, but the pair reads right).
        ColliderId::Route(k) => ColliderRefMsg::Obstacle {
            name: scene.route_collider_name(k),
        },
        // Scene::remap_obstacle_ids rewrites attached ids to obstacle ids
        // before pairs leave the scene layer.
        ColliderId::Attached(_) => unreachable!("attached ids are remapped by Scene"),
    }
}

/// Current scene state as a `state` message.
pub fn state_message(scene: &Scene) -> ServerMessage {
    state_message_with_ik(scene, None)
}

/// Current scene state as a `state` message; `ik_status` tags the robot at
/// the given index with an IK outcome.
pub fn state_message_with_ik(
    scene: &Scene,
    ik_status: Option<(usize, IkStatusMsg)>,
) -> ServerMessage {
    let collisions = scene
        .check_collisions()
        .into_iter()
        .map(|pair| CollisionPairMsg {
            a: collider_ref(scene, pair.a),
            b: collider_ref(scene, pair.b),
        })
        .collect();
    let robots = scene
        .robots()
        .iter()
        .enumerate()
        .map(|(index, sr)| RobotStateMsg {
            name: sr.name.clone(),
            joint_positions: sr.joint_positions().to_vec(),
            base_pose: PoseMsg::from(sr.base_pose()),
            link_poses: scene
                .link_poses_for(index)
                .iter()
                .map(PoseMsg::from)
                .collect(),
            ik_status: ik_status
                .as_ref()
                .filter(|(robot, _)| *robot == index)
                .map(|(_, status)| status.clone()),
        })
        .collect();
    ServerMessage::State {
        robots,
        collisions,
        min_distance: scene.min_obstacle_distance(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use botrail_model::RobotModel;
    use std::sync::Arc;

    fn sample_scene() -> Scene {
        let urdf = r#"
        <robot name="wire_bot">
          <link name="base">
            <visual>
              <geometry><box size="0.1 0.2 0.3"/></geometry>
            </visual>
            <visual>
              <geometry><mesh filename="meshes/arm.stl" scale="2 2 2"/></geometry>
            </visual>
          </link>
          <link name="tip"/>
          <joint name="j" type="revolute">
            <parent link="base"/><child link="tip"/>
            <origin xyz="0 0 1"/>
            <axis xyz="0 0 1"/>
            <limit lower="-1" upper="1" effort="1" velocity="1"/>
          </joint>
        </robot>"#;
        Scene::new(Arc::new(RobotModel::from_urdf_str(urdf).unwrap()))
    }

    #[test]
    fn scene_description_json_shape() {
        let scene = sample_scene();
        let desc = SceneDescriptionMsg::from_scene(
            &scene,
            |path| {
                assert!(path.ends_with("meshes/arm.stl"));
                ("/meshes/0".to_string(), "stl".to_string())
            },
            |_| None,
        );
        let msg = ServerMessage::SceneInit { scene: desc };
        let json: serde_json::Value =
            serde_json::from_str(&serde_json::to_string(&msg).unwrap()).unwrap();
        assert_eq!(json["type"], "scene_init");
        let robot = &json["scene"]["robots"][0];
        assert_eq!(robot["name"], "wire_bot");
        assert_eq!(robot["links"][0]["visuals"][0]["geometry"]["kind"], "box");
        assert_eq!(
            robot["links"][0]["visuals"][1]["geometry"]["url"],
            "/meshes/0"
        );
        assert_eq!(robot["joints"][0]["joint_type"], "revolute");
        assert_eq!(robot["joints"][0]["q_index"], 0);
        assert_eq!(robot["tcp_link"], "tip");
        // A single-arm robot is one group over its whole DOF, tipped at
        // the gizmo's default link.
        assert_eq!(robot["groups"].as_array().unwrap().len(), 1);
        assert_eq!(robot["groups"][0]["name"], "arm");
        assert_eq!(robot["groups"][0]["joints"], serde_json::json!([0]));
        assert_eq!(robot["groups"][0]["tip_link"], "tip");
        assert_eq!(robot["groups"][0]["flange_link"], serde_json::Value::Null);
    }

    #[test]
    fn dual_arm_description_names_both_arms() {
        let urdf = include_str!("../../../examples/assets/dual_arm_test.urdf");
        let scene = Scene::new(Arc::new(RobotModel::from_urdf_str(urdf).unwrap()));
        let desc =
            SceneDescriptionMsg::from_scene(&scene, |_| (String::new(), String::new()), |_| None);
        let robot = &desc.robots[0];
        let names: Vec<&str> = robot.groups.iter().map(|g| g.name.as_str()).collect();
        assert_eq!(names, ["left", "right"]);
        assert_eq!(robot.groups[0].tip_link, "left_hand");
        assert_eq!(robot.groups[1].tip_link, "right_hand");
        assert_eq!(robot.groups[0].base_link, "left_base");
        // Each arm drives its own joints; BFS interleaves the arms in q.
        let all: Vec<usize> = robot
            .groups
            .iter()
            .flat_map(|g| g.joints.iter().copied())
            .collect();
        let mut sorted = all.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), all.len());
        assert_eq!(
            sorted.len(),
            robot.joints.iter().filter(|j| j.q_index.is_some()).count()
        );
        // The messages that name an arm default to none of them.
        let msg: ClientMessage = serde_json::from_str(
            r#"{"type":"set_tcp_target","link":"left_hand","group":"left","pose":{"position":[0,0.3,0.1],"quaternion":[0,0,0,1]}}"#,
        )
        .unwrap();
        let ClientMessage::SetTcpTarget { group, .. } = msg else {
            panic!("expected set_tcp_target");
        };
        assert_eq!(group.as_deref(), Some("left"));
        let msg: ClientMessage =
            serde_json::from_str(r#"{"type":"add_segment","motion":"m","segment":{"kind":"joint","goal_positions":[0.0],"constraints":[]}}"#)
                .unwrap();
        let ClientMessage::AddSegment { group, .. } = msg else {
            panic!("expected add_segment");
        };
        assert_eq!(group, None);
    }

    #[test]
    fn timeline_span_attribution_and_branches_roundtrip() {
        let msg = TimelineMsg {
            route_findings: Vec::new(),
            physics: None,
            vehicles: Vec::new(),
            contacts: Vec::new(),
            duration: 1.0,
            robots: vec![],
            objects: vec![],
            cloths: vec![],
            ropes: Vec::new(),
            readings: None,
            step_spans: vec![StepSpanMsg {
                name: "a/wait".into(),
                start: 0.0,
                end: 0.5,
                sequence: "a".into(),
                step: 3,
                group: None,
            }],
            signals: vec![],
            words: vec![],
            branches: vec![BranchTakenMsg {
                sequence: "a".into(),
                step: "gate".into(),
                select: 0,
                arm: 1,
            }],
        };
        let back: TimelineMsg =
            serde_json::from_str(&serde_json::to_string(&msg).unwrap()).unwrap();
        assert_eq!(back, msg);

        // Timelines serialized before the attribution fields default clean.
        let old: TimelineMsg = serde_json::from_str(
            r#"{"duration":1.0,"robots":[],"objects":[],
                "step_spans":[{"name":"wait","start":0.0,"end":0.5}],
                "signals":[]}"#,
        )
        .unwrap();
        assert_eq!(old.step_spans[0].sequence, "");
        assert_eq!(old.step_spans[0].step, 0);
        assert!(old.branches.is_empty());
    }

    #[test]
    fn mimic_joints_are_described_for_client_side_fk() {
        let urdf = r#"
        <robot name="gripper_bot">
          <link name="palm"/><link name="left"/><link name="right"/>
          <joint name="finger_left" type="prismatic">
            <parent link="palm"/><child link="left"/>
            <axis xyz="0 1 0"/>
            <limit lower="0" upper="0.04" effort="1" velocity="1"/>
          </joint>
          <joint name="finger_right" type="prismatic">
            <parent link="palm"/><child link="right"/>
            <axis xyz="0 1 0"/>
            <limit lower="-0.04" upper="0" effort="1" velocity="1"/>
            <mimic joint="finger_left" multiplier="-1" offset="0.001"/>
          </joint>
        </robot>"#;
        let scene = Scene::new(Arc::new(RobotModel::from_urdf_str(urdf).unwrap()));
        let desc =
            SceneDescriptionMsg::from_scene(&scene, |_| (String::new(), String::new()), |_| None);
        let joints = &desc.robots[0].joints;
        assert_eq!(joints[0].q_index, Some(0));
        assert!(joints[0].mimic.is_none());
        assert_eq!(joints[1].q_index, None);
        let mimic = joints[1].mimic.as_ref().unwrap();
        assert_eq!(mimic.joint, "finger_left");
        assert_eq!((mimic.multiplier, mimic.offset), (-1.0, 0.001));
    }

    #[test]
    fn state_message_json_shape() {
        let scene = sample_scene();
        let json: serde_json::Value =
            serde_json::from_str(&serde_json::to_string(&state_message(&scene)).unwrap()).unwrap();
        assert_eq!(json["type"], "state");
        let robot = &json["robots"][0];
        assert_eq!(robot["name"], "wire_bot");
        assert_eq!(robot["joint_positions"].as_array().unwrap().len(), 1);
        assert_eq!(robot["link_poses"].as_array().unwrap().len(), 2);
        // tip link sits 1m above base at q = 0
        assert_eq!(robot["link_poses"][1]["position"][2], 1.0);
        assert_eq!(robot["ik_status"], serde_json::Value::Null);
        assert_eq!(json["collisions"].as_array().unwrap().len(), 0);
        assert_eq!(json["min_distance"], serde_json::Value::Null);
    }

    #[test]
    fn multi_robot_scene_and_state_shapes() {
        let mut scene = sample_scene();
        let model = scene.robots()[0].model.clone();
        let second = scene.add_robot(model, None, nalgebra::Isometry3::translation(1.0, 0.0, 0.0));
        assert_eq!(second, "wire_bot_2");

        let desc =
            SceneDescriptionMsg::from_scene(&scene, |_| (String::new(), String::new()), |_| None);
        assert_eq!(desc.robots.len(), 2);
        assert_eq!(desc.robots[1].name, "wire_bot_2");
        assert_eq!(desc.robots[1].base_pose.position[0], 1.0);
        // q_index stays robot-local for the twin.
        assert_eq!(desc.robots[1].joints[0].q_index, Some(0));

        // Per-robot state, with the IK tag landing on the addressed robot.
        let status = IkStatusMsg {
            converged: true,
            pos_error: 0.0,
            rot_error: 0.0,
            group: None,
        };
        let msg = state_message_with_ik(&scene, Some((1, status)));
        let ServerMessage::State { robots, .. } = &msg else {
            panic!("expected state");
        };
        assert_eq!(robots.len(), 2);
        assert_eq!(robots[1].name, "wire_bot_2");
        assert!((robots[1].base_pose.position[0] - 1.0).abs() < 1e-12);
        assert!(robots[0].ik_status.is_none());
        assert!(robots[1].ik_status.is_some());

        // Overlapping twins produce link collisions scoped by robot name.
        scene.set_robot_base_pose_for(1, nalgebra::Isometry3::identity());
        let json: serde_json::Value =
            serde_json::from_str(&serde_json::to_string(&state_message(&scene)).unwrap()).unwrap();
        let pair = &json["collisions"][0];
        assert_eq!(pair["a"]["kind"], "link");
        assert_eq!(pair["a"]["robot"], "wire_bot");
        assert_eq!(pair["b"]["robot"], "wire_bot_2");
    }

    #[test]
    fn robot_addressed_client_messages_parse() {
        // Old JSON without `robot` still parses (first-robot default)...
        let msg: ClientMessage =
            serde_json::from_str(r#"{"type":"plan_request","goal_positions":[0.5]}"#).unwrap();
        assert_eq!(
            msg,
            ClientMessage::PlanRequest {
                robot: None,
                goal_positions: vec![0.5],
                group: None,
            }
        );
        // ...and the addressed form carries the instance name.
        let msg: ClientMessage = serde_json::from_str(
            r#"{"type":"set_robot_base_pose","robot":"arm_b",
                "pose":{"position":[0,0,0],"quaternion":[0,0,0,1]}}"#,
        )
        .unwrap();
        let ClientMessage::SetRobotBasePose { robot, .. } = msg else {
            panic!("wrong variant");
        };
        assert_eq!(robot.as_deref(), Some("arm_b"));
    }

    #[test]
    fn obstacles_and_collisions_in_messages() {
        let mut scene = sample_scene();
        scene
            .add_obstacle(
                "ball",
                Geometry::Sphere { radius: 0.2 },
                nalgebra::Isometry3::translation(0.0, 0.0, 1.0),
            )
            .unwrap();

        let no_mesh = |_: &Path| (String::new(), String::new());
        let json: serde_json::Value = serde_json::from_str(
            &serde_json::to_string(&obstacles_message(&scene, no_mesh)).unwrap(),
        )
        .unwrap();
        assert_eq!(json["type"], "obstacles");
        assert_eq!(json["obstacles"][0]["name"], "ball");
        assert_eq!(json["obstacles"][0]["geometry"]["kind"], "sphere");
        assert_eq!(json["obstacles"][0]["pose"]["position"][2], 1.0);

        // The ball (r=0.2 at z=1.0) engulfs the tip link's location; the tip
        // has no geometry, but the base's visual box does not reach it, so
        // check a colliding configuration via a bigger obstacle instead.
        scene
            .set_obstacle_pose("ball", nalgebra::Isometry3::translation(0.0, 0.0, 0.0))
            .unwrap();
        let json: serde_json::Value =
            serde_json::from_str(&serde_json::to_string(&state_message(&scene)).unwrap()).unwrap();
        assert_eq!(json["collisions"][0]["a"]["kind"], "link");
        assert_eq!(json["collisions"][0]["a"]["robot"], "wire_bot");
        assert_eq!(json["collisions"][0]["b"]["kind"], "obstacle");
        assert_eq!(json["collisions"][0]["b"]["name"], "ball");
        assert_eq!(json["min_distance"], 0.0);
    }

    #[test]
    fn attached_obstacles_carry_attachment_state() {
        let mut scene = sample_scene();
        scene
            .add_obstacle(
                "box",
                Geometry::Sphere { radius: 0.02 },
                nalgebra::Isometry3::translation(0.1, 0.0, 1.0),
            )
            .unwrap();
        scene.attach_obstacle("box", Some("tip"), None).unwrap();

        let no_mesh = |_: &Path| (String::new(), String::new());
        let json: serde_json::Value = serde_json::from_str(
            &serde_json::to_string(&obstacles_message(&scene, no_mesh)).unwrap(),
        )
        .unwrap();
        assert_eq!(json["obstacles"][0]["attached_to"]["link"], "tip");
        assert_eq!(
            json["obstacles"][0]["attached_to"]["grasp"]["position"][0],
            0.1
        );
        assert_eq!(json["obstacles"][0]["attached_to"]["touch_links"][0], "tip");

        // Un-attached obstacle messages (e.g. from older clients) read back
        // with `attached_to = None`.
        let msg: ObstacleMsg = serde_json::from_str(
            r#"{"name":"o","geometry":{"kind":"sphere","radius":0.1},
                "pose":{"position":[0,0,0],"quaternion":[0,0,0,1]}}"#,
        )
        .unwrap();
        assert_eq!(msg.attached_to, None);
    }

    #[test]
    fn attach_client_messages_parse_with_defaults() {
        let msg: ClientMessage =
            serde_json::from_str(r#"{"type":"attach_obstacle","name":"box"}"#).unwrap();
        assert_eq!(
            msg,
            ClientMessage::AttachObstacle {
                name: "box".into(),
                robot: None,
                link: None,
                touch_links: None,
                group: None,
            }
        );
        let msg: ClientMessage = serde_json::from_str(
            r#"{"type":"attach_obstacle","name":"box","link":"tip","touch_links":["tip"]}"#,
        )
        .unwrap();
        assert_eq!(
            msg,
            ClientMessage::AttachObstacle {
                name: "box".into(),
                robot: None,
                link: Some("tip".into()),
                touch_links: Some(vec!["tip".into()]),
                group: None,
            }
        );
        let msg: ClientMessage =
            serde_json::from_str(r#"{"type":"detach_obstacle","name":"box"}"#).unwrap();
        assert_eq!(msg, ClientMessage::DetachObstacle { name: "box".into() });
    }

    #[test]
    fn trajectory_msg_object_tracks_default_none() {
        // Trajectories serialized before object_tracks existed still read.
        let msg: TrajectoryMsg = serde_json::from_str(
            r#"{"duration":1.0,"times":[0.0,1.0],
                "joint_positions":[[0.0],[1.0]],"link_poses":null}"#,
        )
        .unwrap();
        assert_eq!(msg.object_tracks, None);
    }

    #[test]
    fn geometry_msg_roundtrip_and_mesh_rejection() {
        let geom = geometry_from_msg(&GeometryMsg::Box {
            size: [0.1, 0.2, 0.3],
        })
        .unwrap();
        assert!(matches!(geom, Geometry::Box { size } if (size.y - 0.2).abs() < 1e-12));
        assert!(geometry_from_msg(&GeometryMsg::Mesh {
            url: "/meshes/0".into(),
            ext: "stl".into(),
            scale: [1.0, 1.0, 1.0],
        })
        .is_err());
    }

    #[test]
    fn client_message_roundtrip() {
        let msg: ClientMessage =
            serde_json::from_str(r#"{"type":"set_joint_positions","positions":[0.25]}"#).unwrap();
        assert_eq!(
            msg,
            ClientMessage::SetJointPositions {
                robot: None,
                positions: vec![0.25]
            }
        );

        let msg: ClientMessage = serde_json::from_str(
            r#"{"type":"set_tcp_target","link":"tip","pose":{"position":[0.1,0.2,0.3],"quaternion":[0,0,0,1]}}"#,
        )
        .unwrap();
        let ClientMessage::SetTcpTarget { link, pose, .. } = msg else {
            panic!("wrong variant");
        };
        assert_eq!(link, "tip");
        let iso: nalgebra::Isometry3<f64> = (&pose).into();
        assert!((iso.translation.z - 0.3).abs() < 1e-12);
    }

    /// The I/O message carries the layer, the derived points with their
    /// channels, the report, and the topology graph — and a scenario with
    /// faults says so on the wire.
    #[test]
    fn io_message_carries_points_findings_topology_and_faults_serialize() {
        let mut scene = crate::iomap::tests::pick_cell();
        scene
            .upsert_io_node(crate::iomap::tests::node(
                "UR",
                crate::iomap::IoNodeKind::RobotController {
                    robots: vec![scene.robots()[0].name.clone()],
                },
                &[],
                crate::iomap::tests::ur_channels(),
            ))
            .unwrap();
        scene.auto_assign_io(None, false).unwrap();
        let ServerMessage::Io {
            io,
            points,
            findings,
            topology,
        } = io_message(&scene)
        else {
            panic!("io message");
        };
        assert_eq!(io.nodes.len(), 1);
        let part = points.iter().find(|p| p.label == "part_at_pick").unwrap();
        assert_eq!(
            (part.node.as_deref(), part.channel.as_deref()),
            (Some("UR"), Some("DI0"))
        );
        assert!(findings.is_empty(), "{findings:?}");
        assert!(topology
            .nodes
            .iter()
            .any(|n| n.id == "host:UR" && n.kind == "host" && !n.implicit));
        assert!(topology.edges.iter().any(|e| e.kind == "io"
            && e.point.as_deref() == Some("conv")
            && e.channel.as_deref() == Some("DO0")));
        let json = serde_json::to_string(&io_message(&scene)).unwrap();
        assert!(
            json.contains("\"type\":\"io\"") && json.contains("\"topology\":{"),
            "{json}"
        );
        // The studio's graph is the exporters' graph: same nodes and edges
        // as `export_topology` writes (one builder in iomap.rs), so the
        // figure in a design document and the overlay cannot disagree.
        let d = crate::iomap::derive(&scene, None).unwrap();
        let t = crate::iomap::topology(&scene, &d, false);
        assert_eq!(topology.nodes.len(), t.nodes.len());
        assert_eq!(topology.edges.len(), t.edges.len());
        let mmd = crate::iomap::render_mermaid(&t, &[]);
        for n in &topology.nodes {
            let id: String =
                n.id.chars()
                    .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
                    .collect();
            assert!(mmd.contains(&id), "{id} missing from\n{mmd}");
        }

        // A scenario's faults ride the scenarios message, tagged by kind.
        scene
            .upsert_scenario(crate::seq::Scenario {
                name: "beam_stuck".into(),
                signals: vec![],
                obstacles: vec![],
                joints: vec![],
                faults: vec![
                    crate::seq::Fault {
                        target: "part_at_pick".into(),
                        kind: crate::seq::FaultKind::StuckAt(false),
                    },
                    crate::seq::Fault {
                        target: "spec_ok".into(),
                        kind: crate::seq::FaultKind::Open,
                    },
                ],
            })
            .unwrap();
        let json = serde_json::to_string(&scenarios_message(&scene)).unwrap();
        assert!(
            json.contains(
                "\"faults\":[{\"kind\":\"stuck\",\"target\":\"part_at_pick\",\"value\":false},{\"kind\":\"open\",\"target\":\"spec_ok\"}]"
            ),
            "{json}"
        );
        // ... and back through the client message.
        let msg: ClientMessage = serde_json::from_str(
            r#"{"type":"upsert_scenario","scenario":{"name":"x","faults":[{"kind":"open","target":"eye"}]}}"#,
        )
        .unwrap();
        let ClientMessage::UpsertScenario { scenario } = msg else {
            panic!("wrong variant");
        };
        let back = scenario_from_msg(&scenario);
        assert_eq!(
            back.faults,
            vec![crate::seq::Fault {
                target: "eye".into(),
                kind: crate::seq::FaultKind::Open
            }]
        );
    }

    #[test]
    fn denormalized_quaternion_is_normalized() {
        let pose = PoseMsg {
            position: [0.0; 3],
            quaternion: [0.0, 0.0, 2.0, 0.0], // 2x unit z-quat (180 deg about z)
        };
        let iso: nalgebra::Isometry3<f64> = (&pose).into();
        assert!((iso.rotation.norm() - 1.0).abs() < 1e-12);
        let zero = PoseMsg {
            position: [0.0; 3],
            quaternion: [0.0; 4],
        };
        let iso: nalgebra::Isometry3<f64> = (&zero).into();
        assert_eq!(iso.rotation, nalgebra::UnitQuaternion::identity());
    }

    /// A track on the grid, the object at `x` at each sample.
    fn track(xs: &[f64], visible: &[bool]) -> ObjectTrackMsg {
        ObjectTrackMsg {
            name: "part".into(),
            poses: xs
                .iter()
                .map(|&x| PoseMsg {
                    position: [x, 0.0, 0.0],
                    quaternion: [0.0, 0.0, 0.0, 1.0],
                })
                .collect(),
            visible: visible.to_vec(),
            at: Vec::new(),
            shown: Vec::new(),
        }
    }

    /// What a client reads back from a sparse track at sample `k`: the
    /// pose of the last sample listed at or before it, and whether the
    /// object is drawn there.
    fn read(track: &ObjectTrackMsg, k: u32) -> (f64, bool) {
        let i = track.at.partition_point(|&at| at <= k).max(1) - 1;
        let shown = track.shown.is_empty() || track.shown.iter().any(|&[a, b]| a <= k && k <= b);
        (track.poses[i].position[0], shown)
    }

    #[test]
    fn a_sparse_track_keeps_the_samples_that_say_something() {
        // Rests, moves for three samples, rests again: the ends of each
        // rest and every sample of the move.
        let xs = [0.0, 0.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.3, 0.3, 0.3];
        let sparse = track(&xs, &[]).sparse();
        assert_eq!(sparse.at, vec![0, 3, 4, 5, 6, 9]);
        assert!(sparse.shown.is_empty() && sparse.visible.is_empty());
        for (k, &x) in xs.iter().enumerate() {
            assert_eq!(read(&sparse, k as u32), (x, true), "sample {k}");
        }
        // Made sparse once, it stays as it is.
        assert_eq!(sparse.clone().sparse(), sparse);

        // Stowed for a stretch: nothing of it is sent, and the stretches it
        // is drawn for are said — it reads as it did where it is drawn.
        let shown = [
            true, true, false, false, false, false, true, true, true, true,
        ];
        let xs = [0.0, 0.0, 5.0, 5.0, 5.0, 5.0, 0.3, 0.3, 0.3, 0.4];
        let sparse = track(&xs, &shown).sparse();
        assert_eq!(sparse.at, vec![0, 1, 6, 8, 9]);
        assert_eq!(sparse.shown, vec![[0, 1], [6, 9]]);
        assert!(sparse.visible.is_empty());
        for (k, (&x, &drawn)) in xs.iter().zip(&shown).enumerate() {
            let (pose, is_drawn) = read(&sparse, k as u32);
            assert_eq!(is_drawn, drawn, "sample {k}");
            if drawn {
                assert_eq!(pose, x, "sample {k}");
            }
        }

        // Never drawn: one pose, and a stretch that holds no sample.
        let never = track(&[1.0, 2.0, 3.0], &[false, false, false]).sparse();
        assert_eq!((never.at.clone(), never.poses.len()), (vec![0], 1));
        assert_eq!(never.shown, vec![[1, 0]]);
        assert!((0..3).all(|k| !read(&never, k).1));

        // Moving at every sample and always drawn, there is nothing to
        // leave out: the per-sample form stands. So does the one pose of a
        // track that never moves.
        let moving = track(&[0.0, 0.1, 0.2, 0.3], &[]);
        assert_eq!(moving.clone().sparse(), moving);
        let constant = track(&[0.7], &[]);
        assert_eq!(constant.clone().sparse(), constant);
        // All flags up is "always drawn": no stretches are said.
        let flagged = track(&[0.0, 0.0, 0.0, 0.2], &[true; 4]).sparse();
        assert_eq!(flagged.at, vec![0, 2, 3]);
        assert!(flagged.shown.is_empty() && flagged.visible.is_empty());
    }
}
