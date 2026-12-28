//! Scene state (robot + joint configuration + obstacles) and the JSON wire
//! protocol spoken between the botrail server and the studio UI.
//!
//! The Rust types in [`wire`] are the single source of truth for the
//! protocol. The TypeScript side (`studio/src/generated/`) is generated from
//! them via ts-rs — run `scripts/gen_protocol.sh` after changing them.

pub mod apt;
pub mod carve;
pub mod cloth;
pub mod coat;
pub mod connections;
pub mod dynamics;
pub mod exchange;
pub mod formation;
pub mod gait;
pub mod gcode;
pub mod grasp;
pub mod handshake;
pub mod interlock;
pub mod iomap;
pub mod layout;
pub mod motion;
pub mod mounting;
pub mod nc;
pub mod nc_cut;
pub mod part;
pub mod physics_world;
pub mod plcopen;
pub mod project;
pub mod raster;
pub mod report;
pub mod rl;
pub mod rollout;
pub mod rope;
pub mod routing;
pub mod scan;
pub mod scenery;
pub mod script;
pub mod seq;
pub mod st;
pub mod stages;
pub mod toolpath;
pub mod verify;
pub mod wheels;
pub mod wire;

#[cfg(test)]
mod testdata;

use std::sync::Arc;

use motion::{Motion, MotionError, PlannedMotion, Segment};

pub use botrail_collide::ContactWindow;
use botrail_collide::{Acm, ColliderId, CollisionPair, InterRobotAcm, RobotCollider, RobotQuery};
// Re-exported: it appears in `Scene::add_obstacle_with_collider`'s public
// signature, so downstream crates get to name it without a collide dep.
pub use botrail_collide::ObstacleCollider;
use botrail_model::{Geometry, RobotModel};
use nalgebra::{Isometry3, Point3};
use thiserror::Error;

/// Random-configuration samples used to auto-populate the ACM with
/// by-design contacts (MoveIt-Setup-Assistant style) at scene construction.
const ACM_SAMPLES: usize = 256;
const ACM_THRESHOLD: f64 = 0.95;

#[derive(Debug, Error)]
pub enum SceneError {
    #[error("expected {expected} joint positions, got {got}")]
    WrongDof { expected: usize, got: usize },
    #[error("unknown obstacle `{0}`")]
    UnknownObstacle(String),
    #[error("unknown link `{0}`")]
    UnknownLink(String),
    #[error("obstacle `{0}` is already attached")]
    AlreadyAttached(String),
    #[error("obstacle `{0}` is not attached")]
    NotAttached(String),
    #[error("unknown sequence `{0}`")]
    UnknownSequence(String),
    #[error("unknown signal `{0}`")]
    UnknownSignal(String),
    #[error("unknown word `{0}`")]
    UnknownWord(String),
    #[error("{0}")]
    BadWord(String),
    #[error("unknown sensor `{0}`")]
    UnknownSensor(String),
    #[error("unknown device `{0}`")]
    UnknownDevice(String),
    #[error("unknown camera `{0}`")]
    UnknownCamera(String),
    #[error("{0}")]
    BadCamera(String),
    #[error("unknown lidar `{0}`")]
    UnknownLidar(String),
    #[error("{0}")]
    BadLidar(String),
    #[error("{0}")]
    BadGrasp(String),
    #[error("{0}")]
    BadDynamics(String),
    #[error("unknown robot `{0}`")]
    UnknownRobot(String),
    #[error("unknown group `{0}`")]
    UnknownGroup(String),
    #[error("{0}")]
    AmbiguousGroup(String),
    #[error("unknown scenario `{0}`")]
    UnknownScenario(String),
    #[error("{0}")]
    BadScenario(String),
    #[error("{0}")]
    UnsupportedGeometry(String),
    #[error("{0}")]
    BadMount(String),
    #[error("{0}")]
    BadEffect(String),
    #[error("unknown I/O node `{0}`")]
    UnknownIoNode(String),
    #[error("unknown channel `{1}` on I/O node `{0}`")]
    UnknownIoChannel(String, String),
    #[error("no binding for `{0}`")]
    UnknownIoBinding(String),
    #[error("no I/O declaration for `{0}`")]
    UnknownIoDecl(String),
    #[error("{0}")]
    BadIo(String),
    #[error("{0}")]
    BadPart(String),
    #[error("unknown scenery joint `{0}`")]
    UnknownSceneryJoint(String),
    #[error("{0}")]
    BadSceneryJoint(String),
    #[error("unknown frame `{0}`")]
    UnknownFrame(String),
}

/// Whether `name` sits under `group` in the name tree: `guard/panels/back`
/// is under `guard`; `guardrail`, and `guard` itself, are not. A group is a
/// name prefix closed by a slash, and this is the one place that rule
/// lives — the group pins, the units of a bill, a machine's mechanism and
/// `min_clearance(to=)` all read it here.
pub fn name_under(name: &str, group: &str) -> bool {
    name.strip_prefix(group)
        .is_some_and(|rest| rest.starts_with('/'))
}

/// Whether the obstacle `name` is one `to` names: an entry equal to it, or
/// a group it sits in (`guard` for `guard/panels/back`, not `guardrail`).
pub fn names_match(to: &[String], name: &str) -> bool {
    to.iter()
        .any(|entry| name == entry || name_under(name, entry))
}

/// Rewrites `RobotDone` references inside a (possibly nested) condition.
fn rename_in_condition(condition: &mut seq::Condition, old: &str, new: &str) {
    match condition {
        seq::Condition::RobotDone { robot } if robot == old => *robot = new.to_string(),
        seq::Condition::GroupDone { robot, .. } if robot == old => *robot = new.to_string(),
        seq::Condition::All(parts) | seq::Condition::Any(parts) => {
            for part in parts {
                rename_in_condition(part, old, new);
            }
        }
        _ => {}
    }
}

/// Renames a robot through a step list — actions, transitions, and the
/// arms of every branching step, recursively (an earlier version stopped
/// at the top level and left select arms pointing at the old name).
fn rename_in_steps(steps: &mut [seq::Step], old: &str, new: &str) {
    for step in steps {
        for action in &mut step.actions {
            if let Some(name) = action.robot_mut() {
                if name == old {
                    *name = new.to_string();
                }
            }
        }
        rename_in_condition(&mut step.transition, old, new);
        for arm in &mut step.select {
            rename_in_condition(&mut arm.condition, old, new);
            rename_in_steps(&mut arm.steps, old, new);
        }
    }
}

#[derive(Debug, Clone)]
pub struct Obstacle {
    pub name: String,
    pub geometry: Geometry,
    pub visual_asset: Option<botrail_model::VisualAsset>,
    pub pose: Isometry3<f64>,
    /// Disabled obstacles keep their geometry but are excluded from
    /// collision checking (and therefore from planning validity).
    pub enabled: bool,
    /// Invisible obstacles still collide; they are simply not drawn. The
    /// mirror of `enabled`, and what lets a workpiece ship a display mesh
    /// alongside the convex pieces that actually do the colliding —
    /// without the pieces sitting on top of the shell.
    pub visible: bool,
    /// A walkable surface: a stair tread, a mezzanine slab — its top face
    /// is a place a walking machine's feet may stand. Footfalls snap onto
    /// it, and the walker (body and rider) is allowed to touch it, the way
    /// no one collision-checks a floor. Only an upright box can say what
    /// its top face is, so only one can be walkable.
    pub walkable: bool,
    /// A stopper: conveyed parts stop against it instead of flowing
    /// through it — the end plate of a belt, the blade of a stopper
    /// cylinder (raised into the parts' path it blocks, lowered out of it
    /// it does not). Kinematic advection only; a physics bake stops parts
    /// by contact anyway. Never affects collision checking or planning.
    pub stopper: bool,
    /// Display colour, linear RGB — the authored `primvars:displayColor` for
    /// imported scenery. `None` leaves the shading to the viewer, which is
    /// what a bare `add_box` gets. Never affects collision or planning.
    pub color: Option<[f32; 3]>,
    /// How the surface takes light. `None` leaves it to the viewer, same as
    /// `color`. Never affects collision or planning.
    pub material: Option<Material>,
    /// What this obstacle's colours mean, when they mean something (a film
    /// map's micron ramp). Drawn by the studio as a colour key. Never
    /// affects collision or planning.
    pub legend: Option<Legend>,
    /// Authored physics properties. `None` — and any props on a bake run
    /// *without* a physics backend — leave the obstacle exactly as it
    /// always was: a static collision body. Only a physics rollout reads
    /// this (see `rollout::RolloutOptions::physics`).
    pub physics: Option<botrail_physics::BodyProps>,
}

/// A surface pattern the studio draws over the colour — timber grain, the
/// raised bars of tread plate, the pebble of moulded plastic — so a box
/// stops reading as a flat paint chip. Presentation only: the rollout's
/// pictures and a USD export carry the colour and the two knobs, never
/// the pattern (design-rl-tabletop.md G5, decision D4).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Finish {
    Wood,
    CheckerPlate,
    Plastic,
}

impl Finish {
    pub const ALL: [Finish; 3] = [Finish::Wood, Finish::CheckerPlate, Finish::Plastic];

    /// The name the Python API, the project file and the wire use.
    pub fn as_str(self) -> &'static str {
        match self {
            Finish::Wood => "wood",
            Finish::CheckerPlate => "checker_plate",
            Finish::Plastic => "plastic",
        }
    }

    pub fn parse(name: &str) -> Option<Finish> {
        Finish::ALL.into_iter().find(|f| f.as_str() == name)
    }

    /// `(metalness, roughness)` the finish reads as when the author gave
    /// neither: tread plate is bright metal, timber and plastic are not.
    pub fn defaults(self) -> (f32, f32) {
        match self {
            Finish::Wood => (0.0, 0.65),
            Finish::CheckerPlate => (0.9, 0.45),
            Finish::Plastic => (0.0, 0.5),
        }
    }
}

/// The two PBR knobs that decide whether a surface reads as bare steel, a
/// painted panel or a concrete floor. Both are 0..1 and use the
/// glTF / USD Preview Surface convention, with an optional
/// alpha override for thin glazing. Independent of collision and friction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    /// 0 for dielectrics (paint, concrete, plastic), 1 for bare metal.
    pub metalness: f32,
    /// 0 mirror, 1 fully diffuse.
    pub roughness: f32,
    /// Optional alpha override for thin transparent covers; not refraction.
    pub opacity: Option<f32>,
    /// The pattern drawn over the colour, if any (studio only).
    pub finish: Option<Finish>,
}

impl Material {
    /// Clamps both knobs into 0..1, which is what every consumer assumes.
    pub fn new(metalness: f32, roughness: f32) -> Material {
        Material {
            metalness: metalness.clamp(0.0, 1.0),
            roughness: roughness.clamp(0.0, 1.0),
            opacity: None,
            finish: None,
        }
    }

    pub fn with_opacity(mut self, opacity: Option<f32>) -> Self {
        self.opacity = opacity.map(|v| v.clamp(0.0, 1.0));
        self
    }

    pub fn with_finish(mut self, finish: Option<Finish>) -> Self {
        self.finish = finish;
        self
    }
}

/// One obstacle in an [`Scene::add_obstacles`] batch.
#[derive(Debug, Clone)]
pub struct ObstacleSpec {
    pub name: String,
    pub geometry: Geometry,
    pub visual_asset: Option<botrail_model::VisualAsset>,
    pub pose: Isometry3<f64>,
    pub color: Option<[f32; 3]>,
    pub material: Option<Material>,
}

/// One point a face diagnosis flagged on a toolpath, for the studio to
/// draw: where, and what kind of finding (a stable snake_case tag —
/// `unreachable`, `collision`, `too_far`, ...). Presentation only.
#[derive(Debug, Clone, PartialEq)]
pub struct PathMark {
    /// World position of the flagged sample.
    pub position: Point3<f64>,
    pub kind: String,
}

/// A colour key for an obstacle whose colours *mean* something — a film
/// map, a clearance heat map. Drawn by the studio next to the viewport;
/// never affects collision or planning.
#[derive(Debug, Clone, PartialEq)]
pub struct Legend {
    pub title: String,
    /// Swatches top to bottom. Empty labels draw a swatch with no text,
    /// so a ramp can label every other step.
    pub stops: Vec<LegendStop>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct LegendStop {
    /// Linear RGB, same convention as obstacle colours.
    pub color: [f32; 3],
    pub label: String,
}

/// A named world-frame pose — a mount point / teach reference, typically
/// imported from a scene file. Not a collision object.
#[derive(Debug, Clone)]
pub struct Frame {
    pub name: String,
    pub pose: Isometry3<f64>,
}

/// A link-obstacle pair whose contact is process-intended — a milling
/// cutter in its stock, a chuck's jaws on the part they close on. The pair
/// is excused from collision checking, planning validity, and the
/// min-distance metric; toolpath *rapids* deliberately ignore the
/// exemption (while not cutting, all contact is forbidden — see
/// `toolpath`). It holds wherever the obstacle is: standing in the cell,
/// or carried — by this robot or by another machine (the part on an
/// ejector that the jaws take over). Keyed by obstacle name so it
/// survives the enabled-filtering and obstacle edits.
#[derive(Debug, Clone, PartialEq)]
pub struct AllowedContact {
    pub robot: usize,
    pub link: usize,
    pub obstacle: String,
}

/// The declared contacts with their obstacles found: `(robot, link,
/// obstacle)` for a link's, `(object, obstacle)` for a carried part's
/// with what it is fitted to (the ones declared without a window), and
/// every such fitting with its place in the declared list (`fitted`:
/// `(object, obstacle, k)`, for the window).
#[derive(Debug, Clone, Default)]
struct ContactIndex {
    links: Vec<(usize, usize, usize)>,
    objects: Vec<(usize, usize)>,
    fitted: Vec<(usize, usize, usize)>,
}

/// An obstacle that is not in the query asked about (see
/// [`Scene::query_slots`]).
const NOT_IN_QUERY: usize = usize::MAX;

/// A carried object allowed to meet an obstacle while it is attached — the
/// part being *fitted*: a screw in the hole it is driven into, a cover on
/// the dowels and the face it is set down on. Unconditional, or only
/// within a [`ContactWindow`] (the hole's axis and its tolerance), so a
/// screw off its hole is still a collision. Keyed by names, consulted
/// whenever the object is attached (checking, planning, `min_clearance`);
/// toolpath rapids ignore it like every allowance.
#[derive(Debug, Clone, PartialEq)]
pub struct AllowedObjectContact {
    pub object: String,
    pub obstacle: String,
    pub window: Option<ContactWindow>,
}

/// An obstacle rigidly attached to a robot link — a grasped object. While
/// attached, the obstacle's world pose is kept in sync with the link
/// (`link_pose ∘ grasp`), and for collision checking it moves with the robot
/// (checked against the environment and non-touch links) instead of being a
/// static obstacle.
#[derive(Debug, Clone)]
pub struct Attachment {
    /// Obstacle name.
    pub object: String,
    /// Carrying robot index (into `Scene::robots`).
    pub robot: usize,
    /// Carrying link index.
    pub link: usize,
    /// Fixed relative pose: `link ← object`.
    pub grasp: Isometry3<f64>,
    /// Links of the carrying robot allowed to touch the object (the
    /// carrying link and e.g. the gripper fingers).
    pub touch_links: Vec<usize>,
}

/// A robot instance placed in the scene: the model plus its placement state
/// (base pose, joint configuration) and per-robot collision data. Instances
/// are addressed by their scene-unique `name`.
#[derive(Clone)]
pub struct SceneRobot {
    /// Scene-unique instance name (defaults to the model name, uniquified).
    pub name: String,
    pub model: Arc<RobotModel>,
    /// World pose of the robot's root link.
    base: Isometry3<f64>,
    joint_positions: Vec<f64>,
    collider: RobotCollider,
    /// Intra-robot allowed collision matrix.
    acm: Acm,
    /// Vehicle this robot rides on, if any: its base is then derived from
    /// that vehicle's frame rather than set directly.
    pub mount: Option<crate::seq::RobotMount>,
    /// Per-link contact material for physics bakes (`set_link_material`),
    /// indexed like `model.links`; `None` links use the engine default.
    link_materials: Vec<Option<botrail_physics::PhysicsMaterial>>,
    /// Force-limited gripper drive (`set_gripper_drive`) — under a
    /// physics bake the driven fingers go dynamic and hold by friction.
    pub(crate) gripper_drive: Option<crate::grasp::GripperDrive>,
    /// Dynamic-robot declaration (`set_robot_dynamics`) — under a physics
    /// bake every link is a body and every joint a motor.
    pub(crate) dynamics: Option<crate::dynamics::RobotDynamics>,
}

impl SceneRobot {
    /// Builds the instance's collision data; returns collision warnings.
    fn new(name: String, model: Arc<RobotModel>, base: Isometry3<f64>) -> (Self, Vec<String>) {
        let joint_positions = model.neutral_positions();
        let (collider, warnings) = RobotCollider::from_model(&model);
        let mut acm = Acm::adjacent(&model);
        // What the model's maker declared may touch (a catalog package's
        // `self_collision.allowed_pairs`, `Robot.allow_collisions`): pairs
        // that overlap in most poses but not nearly all, which the sampling
        // below must not be loosened to catch.
        for &(i, j) in &model.allowed_collisions {
            acm.allow(i, j);
        }
        // Self-collision analysis is base-invariant: links move rigidly with
        // the base, so the identity-base sampling stays valid. (Inter-robot
        // pairs are NOT base-invariant, which is why the inter-robot ACM has
        // no auto-generation.)
        for (i, j) in botrail_collide::detect_always_colliding(
            &model,
            &collider,
            &acm,
            ACM_SAMPLES,
            ACM_THRESHOLD,
        ) {
            acm.allow(i, j);
        }
        (
            SceneRobot {
                link_materials: vec![None; model.links.len()],
                gripper_drive: None,
                dynamics: None,
                name,
                model,
                base,
                joint_positions,
                collider,
                acm,
                mount: None,
            },
            warnings,
        )
    }

    /// World pose of the robot's root link.
    pub fn base_pose(&self) -> &Isometry3<f64> {
        &self.base
    }

    pub fn joint_positions(&self) -> &[f64] {
        &self.joint_positions
    }

    pub fn collider(&self) -> &RobotCollider {
        &self.collider
    }

    /// Per-link authored contact materials, indexed like `model.links`.
    pub fn link_materials(&self) -> &[Option<botrail_physics::PhysicsMaterial>] {
        &self.link_materials
    }

    /// Intra-robot allowed collision matrix.
    pub fn acm(&self) -> &Acm {
        &self.acm
    }
}

/// Robots placed in a world with obstacles. All poses entering or leaving
/// the scene (link poses, IK targets, obstacle poses, constraints) are in
/// the world frame; each robot's root sits at its base pose. Collision
/// checking runs against solid colliders (see botrail-collide's shape
/// policy). A scene may hold no robot at all ([`Scene::empty`] — a
/// conveyor line, an AGV loop, a drone cell with a box airframe); the
/// robot-implicit accessors (`robot()`, `joint_positions()`, …) mean the
/// *first* robot, exist for the single-robot code paths (wire v2,
/// bindings), and panic on an empty scene — callers that may see one
/// resolve a robot by name/index first (the bindings already do).
#[derive(Clone)]
pub struct Scene {
    robots: Vec<SceneRobot>,
    /// Penetration the collision checks forgive (m): zero as authored; a
    /// physics rollout sets it on its world, where everything resting on
    /// something sits a little into it (`ContactAllowance::slack`).
    pub(crate) collision_slack: f64,
    /// Allowed collision pairs between links of different robots
    /// (`(robot, link)` keyed). Default: everything is checked.
    inter_acm: InterRobotAcm,
    obstacles: Vec<Obstacle>,
    obstacle_colliders: Vec<ObstacleCollider>,
    /// Where each obstacle is in `obstacles`, by name: what every tick of a
    /// bake asks for what is carried and what was declared, and a line's
    /// worth of obstacles is too many to look through each time.
    obstacle_lookup: std::collections::HashMap<String, usize>,
    attachments: Vec<Attachment>,
    /// Grasps that follow coils (`bind_grasp`).
    grasp_bindings: Vec<grasp::GraspBinding>,
    motions: Vec<Motion>,
    sequences: Vec<seq::Sequence>,
    /// Rungs and gates, by program name (`seq::Logic`).
    logics: Vec<seq::Logic>,
    signals: Vec<seq::SignalDef>,
    /// Internal words (`seq::WordDef`) and analog inputs (`seq::Analog`).
    words: Vec<seq::WordDef>,
    analogs: Vec<seq::Analog>,
    sensors: Vec<seq::Sensor>,
    devices: Vec<seq::Device>,
    cameras: Vec<seq::Camera>,
    lidars: Vec<seq::Lidar>,
    weld_flashes: Vec<seq::WeldFlash>,
    scenarios: Vec<seq::Scenario>,
    frames: Vec<Frame>,
    /// Doors, drawers and racks: scenery posed on a hinge or a slide
    /// (see [`scenery`]).
    scenery_joints: Vec<scenery::SceneryJoint>,
    toolpaths: Vec<toolpath::Toolpath>,
    /// Machine tools' controls: the robots whose joints are NC axes, each
    /// with its rates and its work-offset and tool tables (see [`nc`]).
    nc_machines: Vec<nc::NcMachine>,
    /// Part programs, by name. Authoring data, like toolpaths.
    nc_programs: Vec<nc::NcProgram>,
    /// The latest face diagnosis per toolpath — the marks a check left on
    /// the path for the studio to draw. Presentation state, keyed by
    /// toolpath name and dropped when the path changes.
    toolpath_marks: Vec<(String, Vec<PathMark>)>,
    allowed_contacts: Vec<AllowedContact>,
    allowed_object_contacts: Vec<AllowedObjectContact>,
    /// The declared contacts by obstacle index — what every tick of a bake
    /// asks of what is carried. Built on first use, dropped wherever the
    /// obstacles or the declarations change (`forget_contact_index`).
    contact_index: std::sync::OnceLock<ContactIndex>,
    /// Spray applicators by name — the calibrated footprints brushes refer
    /// to. Authoring data, like toolpaths.
    applicators: Vec<(String, coat::Applicator)>,
    /// Brushes: named process settings a toolpath's feed moves run with.
    brushes: Vec<coat::Brush>,
    /// The assignment layer of the I/O map: controller nodes, point →
    /// channel bindings, declarations. Everything else about I/O is
    /// derived from the sequences (see [`iomap`]).
    io: iomap::IoMap,
    /// Part identity pinned to residents and groups by name — what each
    /// thing *is* commercially. Authoring data the BOM is derived from
    /// (see [`part`]); never read by collision, planning or the rollout.
    parts: Vec<part::PartEntry>,
    connection_plan: connections::ConnectionPlan,
    /// Cable and tube routes: specs, supports and the routes between
    /// ports (see [`routing`]). Authoring data; the geometry, lengths, BOM
    /// rows and checks are derived from it and the residents' poses.
    routing_plan: routing::RoutingPlan,
    /// Bumped when the connection or routing plan is set: part of the
    /// route colliders' cache key.
    plan_gen: u64,
    /// The fixed spans of the routes as colliders, derived on demand.
    route_cache: routing::RouteCache,
    /// Inputs a scenario's faults pin for the run — filled by
    /// `apply_scenario` on a rollout snapshot, read by the rollout. Never
    /// authored, never saved: the live scene's list is empty.
    forced_inputs: Vec<(String, bool)>,
    /// Link shapes that could not be used for collision (e.g. unreadable
    /// mesh files). Surface these to the user once.
    pub collision_warnings: Vec<String>,
}

impl Scene {
    pub fn new(robot: Arc<RobotModel>) -> Self {
        Self::with_base(robot, Isometry3::identity())
    }

    /// A scene with no robot in it — a cell of devices, vehicles and
    /// obstacles (a conveyor line, an AGV loop). `add_robot` works as on
    /// any scene; everything robot-implicit stays out of reach until one
    /// is added.
    pub fn empty() -> Self {
        Self {
            robots: Vec::new(),
            collision_slack: 0.0,
            inter_acm: InterRobotAcm::default(),
            obstacles: Vec::new(),
            obstacle_colliders: Vec::new(),
            obstacle_lookup: std::collections::HashMap::new(),
            attachments: Vec::new(),
            grasp_bindings: Vec::new(),
            motions: Vec::new(),
            sequences: Vec::new(),
            logics: Vec::new(),
            signals: Vec::new(),
            words: Vec::new(),
            analogs: Vec::new(),
            sensors: Vec::new(),
            devices: Vec::new(),
            cameras: Vec::new(),
            lidars: Vec::new(),
            weld_flashes: Vec::new(),
            scenarios: Vec::new(),
            frames: Vec::new(),
            scenery_joints: Vec::new(),
            toolpaths: Vec::new(),
            nc_machines: Vec::new(),
            nc_programs: Vec::new(),
            toolpath_marks: Vec::new(),
            allowed_contacts: Vec::new(),
            allowed_object_contacts: Vec::new(),
            contact_index: std::sync::OnceLock::new(),
            applicators: Vec::new(),
            brushes: Vec::new(),
            io: iomap::IoMap::default(),
            parts: Vec::new(),
            connection_plan: connections::ConnectionPlan::default(),
            routing_plan: routing::RoutingPlan::default(),
            plan_gen: 0,
            route_cache: routing::RouteCache::default(),
            forced_inputs: Vec::new(),
            collision_warnings: Vec::new(),
        }
    }

    /// A scene with the robot root placed at `base` (world frame).
    pub fn with_base(robot: Arc<RobotModel>, base: Isometry3<f64>) -> Self {
        let mut scene = Self::empty();
        scene.add_robot(robot, None, base);
        scene
    }

    // ---------------------------------------------------------------- robots

    pub fn robots(&self) -> &[SceneRobot] {
        &self.robots
    }

    /// Index of the robot instance named `name`.
    pub fn robot_index(&self, name: &str) -> Option<usize> {
        self.robots.iter().position(|r| r.name == name)
    }

    fn unique_robot_name(&self, requested: &str) -> String {
        let base = if requested.is_empty() {
            "robot"
        } else {
            requested
        };
        if self.robot_index(base).is_none() {
            return base.to_string();
        }
        let mut n = 2;
        loop {
            let candidate = format!("{base}_{n}");
            if self.robot_index(&candidate).is_none() {
                return candidate;
            }
            n += 1;
        }
    }

    /// Adds another robot instance with its root at `base` (world frame) and
    /// returns its (possibly uniquified) instance name. `name = None`
    /// defaults to the model name.
    pub fn add_robot(
        &mut self,
        model: Arc<RobotModel>,
        name: Option<&str>,
        base: Isometry3<f64>,
    ) -> String {
        let name = self.unique_robot_name(name.unwrap_or(&model.name));
        let (scene_robot, mut warnings) = SceneRobot::new(name.clone(), model.clone(), base);
        self.robots.push(scene_robot);
        self.collision_warnings.append(&mut warnings);
        self.mount_declared_cameras(&name, &model);
        name
    }

    /// The cameras a model declares on its links (a USD asset's head or
    /// wrist camera) become link-mounted scene cameras named
    /// `<robot>/<camera>` — without the generic housing, since the robot's
    /// own geometry is the housing. A name already taken is left alone: a
    /// camera someone authored is not overwritten by a re-added robot.
    fn mount_declared_cameras(&mut self, robot: &str, model: &RobotModel) {
        for declared in &model.cameras {
            let name = format!("{robot}/{}", declared.name);
            if self.cameras.iter().any(|c| c.name == name) {
                continue;
            }
            let Some(link) = model.links.get(declared.link) else {
                continue;
            };
            let camera = seq::Camera {
                name,
                body_visible: false,
                mount: seq::CameraMount::Link {
                    robot: robot.to_string(),
                    link: link.name.clone(),
                },
                pose: declared.pose,
                fov_deg: declared.fov_deg,
                resolution: declared.resolution,
                near: declared.near,
                far: declared.far,
            };
            if let Err(e) = self.upsert_camera(camera) {
                self.collision_warnings.push(format!(
                    "{robot}: declared camera `{}` skipped: {e}",
                    declared.name
                ));
            }
        }
    }

    /// Renames a robot instance; the name is uniquified against the other
    /// robots. Returns the final name.
    pub fn rename_robot(&mut self, robot: usize, name: &str) -> String {
        if self.robots[robot].name == name {
            return name.to_string();
        }
        let taken: Vec<String> = self
            .robots
            .iter()
            .enumerate()
            .filter(|(i, _)| *i != robot)
            .map(|(_, r)| r.name.clone())
            .collect();
        let base = if name.is_empty() { "robot" } else { name };
        let mut candidate = base.to_string();
        let mut n = 2;
        while taken.contains(&candidate) {
            candidate = format!("{base}_{n}");
            n += 1;
        }
        let old = std::mem::replace(&mut self.robots[robot].name, candidate.clone());

        // Everything internal addresses robots by index, but the *authored*
        // layer addresses them by instance name: sequence actions, the
        // `RobotDone` condition, and the robot list a zone sensor watches.
        // A rename that only touched the roster would leave those pointing
        // at a robot that no longer exists, and the scene would not fail
        // until the sequence was simulated.
        let swap = |name: &mut String| {
            if *name == old {
                *name = candidate.clone();
            }
        };
        for sensor in &mut self.sensors {
            match &mut sensor.watch {
                seq::SensorWatch::Robots(names) => names.iter_mut().for_each(swap),
                seq::SensorWatch::Groups(pairs) => {
                    pairs.iter_mut().for_each(|(robot, _)| swap(robot))
                }
                _ => {}
            }
        }
        for sequence in &mut self.sequences {
            rename_in_steps(&mut sequence.steps, &old, &candidate);
        }
        // Everything else authored by robot name: weld flashes, scenario
        // start configurations, and the I/O map's controller nodes and
        // handshake bindings.
        for flash in &mut self.weld_flashes {
            swap(&mut flash.robot);
        }
        for machine in &mut self.nc_machines {
            swap(&mut machine.robot);
        }
        for scenario in &mut self.scenarios {
            for (robot, _) in &mut scenario.joints {
                swap(robot);
            }
        }
        for node in &mut self.io.nodes {
            if let iomap::IoNodeKind::RobotController { robots } = &mut node.kind {
                robots.iter_mut().for_each(swap);
            }
        }
        for binding in &mut self.io.bindings {
            if binding.point.aspect.is_some_and(|a| {
                matches!(
                    a,
                    iomap::Aspect::Start | iomap::Aspect::Done | iomap::Aspect::Program
                )
            }) {
                swap(&mut binding.point.name);
            }
        }
        // Optics bolted to its links, and the cameras it brought along
        // under its old name (`old/eye` → `new/eye`) — with the vision
        // sensors and parts that name them.
        let mut renamed_cameras = Vec::new();
        for camera in &mut self.cameras {
            if let seq::CameraMount::Link { robot, .. } = &mut camera.mount {
                swap(robot);
            }
            if let Some(rest) = camera.name.strip_prefix(&format!("{old}/")) {
                let renamed = format!("{candidate}/{rest}");
                renamed_cameras.push((
                    std::mem::replace(&mut camera.name, renamed.clone()),
                    renamed,
                ));
            }
        }
        for (from, to) in &renamed_cameras {
            for sensor in &mut self.sensors {
                if let seq::SensorKind::Vision { camera, .. } = &mut sensor.kind {
                    if camera == from {
                        *camera = to.clone();
                    }
                }
            }
            self.rename_part_target(part::PartTargetKind::Camera, from, to);
        }
        for lidar in &mut self.lidars {
            if let seq::LidarMount::Link { robot, .. } = &mut lidar.mount {
                swap(robot);
            }
        }
        self.rename_part_target(part::PartTargetKind::Robot, &old, &candidate);
        candidate
    }

    /// Allows a link pair of two *different* robots to collide (e.g. shared
    /// mount plates). Intra-robot pairs belong to the per-robot [`Acm`].
    pub fn allow_inter_robot_collision(&mut self, a: (usize, usize), b: (usize, usize)) {
        self.inter_acm.allow(a, b);
    }

    pub fn inter_acm(&self) -> &InterRobotAcm {
        &self.inter_acm
    }

    /// The first robot's model — the legacy single-robot accessor. The
    /// single-robot code paths (wire v2, pyo3/wasm bindings) address the
    /// robot implicitly; until explicit robot names are threaded through
    /// them (R1/R2 of the multi-robot plan), "the robot" means the first.
    pub fn robot(&self) -> &Arc<RobotModel> {
        &self.robots[0].model
    }

    // --------------------------------------------------------------- frames

    pub fn frames(&self) -> &[Frame] {
        &self.frames
    }

    pub fn frame(&self, name: &str) -> Option<&Frame> {
        self.frames.iter().find(|f| f.name == name)
    }

    /// Adds or replaces a named world-frame pose.
    pub fn add_frame(&mut self, name: &str, pose: Isometry3<f64>) {
        match self.frames.iter_mut().find(|f| f.name == name) {
            Some(frame) => frame.pose = pose,
            None => self.frames.push(Frame {
                name: name.to_string(),
                pose,
            }),
        }
    }

    /// World pose of the first robot's root link (legacy accessor).
    pub fn robot_base_pose(&self) -> &Isometry3<f64> {
        self.robots[0].base_pose()
    }

    pub fn set_robot_base_pose(&mut self, pose: Isometry3<f64>) {
        self.set_robot_base_pose_for(0, pose);
    }

    pub fn set_robot_base_pose_for(&mut self, robot: usize, pose: Isometry3<f64>) {
        self.robots[robot].base = pose;
        self.sync_attached_poses();
    }

    /// Puts robot `robot` on the vehicle `device`, `offset` from its frame:
    /// from here its base is derived, not set. The base moves to where the
    /// vehicle is parked immediately, so the live scene shows the machine
    /// assembled before any sequence runs.
    pub fn mount_robot(
        &mut self,
        robot: usize,
        device: &str,
        offset: Isometry3<f64>,
    ) -> Result<(), SceneError> {
        self.mount_robot_with(robot, device, Some(offset), None)
    }

    /// [`Scene::mount_robot`], optionally with a gait: the robot then *is*
    /// the vehicle's legs and walks whenever it drives. With a gait, the
    /// offset defaults to the one that stands the stance feet on the
    /// vehicle plane, and the robot is put into its stance.
    pub fn mount_robot_with(
        &mut self,
        robot: usize,
        device: &str,
        offset: Option<Isometry3<f64>>,
        gait: Option<crate::seq::GaitSpec>,
    ) -> Result<(), SceneError> {
        self.mount_robot_with_gear(robot, device, offset, gait, None)
    }

    /// [`Scene::mount_robot`] for a machine that rolls: the robot *is* the
    /// vehicle's running gear — a humanoid upper body on a wheeled base,
    /// modelled whole — and its wheel joints turn by what the vehicle
    /// drives. The offset defaults to the one that puts the drive's base
    /// frame (or, without one, the wheels' contact plane under their
    /// centroid) on the vehicle frame.
    pub fn mount_robot_on_wheels(
        &mut self,
        robot: usize,
        device: &str,
        offset: Option<Isometry3<f64>>,
        drive: crate::seq::WheelDrive,
    ) -> Result<(), SceneError> {
        self.mount_robot_with_gear(robot, device, offset, None, Some(drive))
    }

    /// [`Scene::mount_robot`] with the running gear stated outright: a
    /// gait (the robot walks its vehicle), a wheel drive (it rolls it), or
    /// both — a wheel-legged machine, wheels hanging from its feet, whose
    /// [`crate::seq::WheelDrive::mode`] says which of the two takes the
    /// route (design-wheel-legged.md). Walking, it is mounted in its
    /// stance with the feet — the axles — a wheel radius over the vehicle
    /// plane; rolling, it is mounted as it stands, which is the posture it
    /// travels in, and its hubs are put that radius over the plane.
    pub fn mount_robot_with_gear(
        &mut self,
        robot: usize,
        device: &str,
        offset: Option<Isometry3<f64>>,
        gait: Option<crate::seq::GaitSpec>,
        drive: Option<crate::seq::WheelDrive>,
    ) -> Result<(), SceneError> {
        let (start, body) = match self.devices.iter().find(|d| d.name == device) {
            Some(crate::seq::Device {
                kind:
                    crate::seq::DeviceKind::Vehicle {
                        path,
                        start,
                        body,
                        drive: driven,
                        ..
                    },
                ..
            }) => {
                if drive.is_some() && matches!(driven, crate::seq::Drive::Aerial { .. }) {
                    return Err(SceneError::BadMount(format!(
                        "wheels roll on a floor, and vehicle `{device}` flies (an aerial drive)"
                    )));
                }
                (
                    path.frame_at(start).ok_or_else(|| {
                        SceneError::BadMount(format!(
                            "vehicle `{device}` starts at unknown station `{start}`"
                        ))
                    })?,
                    body.clone(),
                )
            }
            Some(_) => {
                return Err(SceneError::BadMount(format!(
                    "`{device}` is not a vehicle; only vehicles carry robots"
                )))
            }
            None => return Err(SceneError::UnknownDevice(device.to_string())),
        };
        // A walking or rolling robot stands *inside* its vehicle's body —
        // the footprint the aisle check drives — so contact between its
        // links and that body is the arrangement, not a collision.
        if gait.is_some() || drive.is_some() {
            for member in &body {
                for link in 0..self.robots[robot].model.links.len() {
                    self.allow_link_obstacle_contact(robot, link, member)?;
                }
            }
        }
        let (offset, stance) = match (&gait, &drive) {
            (Some(spec), Some(wheels)) => {
                let resolved = crate::wheels::resolve_wheel_legs(
                    &self.robots[robot].model,
                    spec,
                    wheels,
                    self.robots[robot].joint_positions(),
                )
                .map_err(SceneError::BadMount)?;
                let stance = match wheels.mode {
                    crate::seq::LocomotionMode::Auto | crate::seq::LocomotionMode::Walk => {
                        Some(resolved.gait.stance)
                    }
                    crate::seq::LocomotionMode::Roll => None,
                };
                (offset.unwrap_or(resolved.offset), stance)
            }
            (Some(spec), None) => {
                let resolved = crate::gait::resolve_gait(
                    &self.robots[robot].model,
                    spec,
                    self.robots[robot].joint_positions(),
                )
                .map_err(|m| SceneError::BadMount(format!("gait: {m}")))?;
                (offset.unwrap_or(resolved.offset), Some(resolved.stance))
            }
            (None, Some(spec)) => {
                if spec.mode == crate::seq::LocomotionMode::Walk {
                    return Err(SceneError::BadMount(
                        "wheels: mode \"walk\" needs legs — mount the robot with a gait as \
                         well, or let it roll"
                            .into(),
                    ));
                }
                let resolved = crate::wheels::resolve_wheel_drive(
                    &self.robots[robot].model,
                    spec,
                    self.robots[robot].joint_positions(),
                )
                .map_err(|m| SceneError::BadMount(format!("wheels: {m}")))?;
                (offset.unwrap_or(resolved.offset), None)
            }
            (None, None) => (offset.unwrap_or_else(Isometry3::identity), None),
        };
        self.robots[robot].mount = Some(crate::seq::RobotMount {
            device: device.to_string(),
            offset,
            reference: None,
            gait,
            spin: Vec::new(),
            drive,
        });
        self.set_robot_base_pose_for(robot, start * offset);
        if let Some(q) = stance {
            self.set_joint_positions_for(robot, q)?;
        }
        Ok(())
    }

    /// Places the vehicle `device` at `station` as if it had been authored
    /// there: its body moves, what rests in its tray rides along (what a
    /// drive would carry), the robots mounted on it stand on it there —
    /// holding what they hold — and the station becomes the one a bake
    /// starts from. A mounted robot is taught where it works this way:
    /// `set_robot_base_pose_for` moves the robot alone and leaves the
    /// vehicle's body at the start, so a part in hand meeting the body
    /// shows only in the bake. Placing it back at the station it started
    /// at undoes it.
    pub fn place_vehicle(&mut self, device: &str, station: &str) -> Result<(), SceneError> {
        let (path, body, start, tray) = match self.devices().iter().find(|d| d.name == device) {
            Some(crate::seq::Device {
                kind:
                    crate::seq::DeviceKind::Vehicle {
                        path,
                        body,
                        start,
                        tray,
                        ..
                    },
                ..
            }) => (path.clone(), body.clone(), start.clone(), *tray),
            Some(_) => {
                return Err(SceneError::BadMount(format!(
                    "`{device}` is not a vehicle; only a vehicle is placed at a station"
                )))
            }
            None => return Err(SceneError::UnknownDevice(device.to_string())),
        };
        let from = path.frame_at(&start).ok_or_else(|| {
            SceneError::BadMount(format!(
                "vehicle `{device}` starts at unknown station `{start}`"
            ))
        })?;
        let to = path.frame_at(station).ok_or_else(|| {
            let names: Vec<String> = path
                .stations
                .iter()
                .map(|(n, _)| format!("`{n}`"))
                .collect();
            SceneError::BadMount(format!(
                "vehicle `{device}` has no station `{station}` (stations: {})",
                names.join(", ")
            ))
        })?;
        let moved = to * from.inverse();
        let riders: Vec<String> = match tray {
            None => Vec::new(),
            Some((zone, size)) => {
                let zone = from * zone;
                self.obstacles
                    .iter()
                    .filter(|o| {
                        let local = zone.inverse_transform_point(&nalgebra::Point3::from(
                            o.pose.translation.vector,
                        ));
                        !body.contains(&o.name)
                            && !self.is_attached(&o.name)
                            && local.x.abs() <= size.x / 2.0
                            && local.y.abs() <= size.y / 2.0
                            && local.z.abs() <= size.z / 2.0
                    })
                    .map(|o| o.name.clone())
                    .collect()
            }
        };
        for name in body.iter().chain(&riders) {
            if self.is_attached(name) {
                continue;
            }
            let pose = moved * self.obstacles[self.obstacle_index(name)?].pose;
            self.set_obstacle_pose(name, pose)?;
        }
        for d in &mut self.devices {
            if let crate::seq::DeviceKind::Vehicle { start, .. } = &mut d.kind {
                if d.name == device {
                    *start = station.to_string();
                }
            }
        }
        for r in 0..self.robots.len() {
            let offset = match &self.robots[r].mount {
                Some(mount) if mount.device == device => mount.offset,
                _ => continue,
            };
            self.set_robot_base_pose_for(r, to * offset);
        }
        Ok(())
    }

    /// The posture walker `robot` takes crouched `depth` metres below its
    /// standing height and leaned `lean` rad nose-down, where it stands now
    /// (its current base pose, taken as standing): `(base pose, joint
    /// positions)` — the body lowered and pitched as a crouch moves it
    /// (`seq::Action::Crouch`), each leg of its gait solved so its foot
    /// stays where the stance puts it, walked there from the stance in
    /// small steps with the bake's own per-leg solve, so a pose taught on
    /// it is the one the bake reaches. The scene is not changed. Errors
    /// name the leg that cannot keep its foot planted.
    pub fn crouch_pose(
        &self,
        robot: usize,
        depth: f64,
        lean: f64,
    ) -> Result<(Isometry3<f64>, Vec<f64>), SceneError> {
        let r = self
            .robots
            .get(robot)
            .ok_or_else(|| SceneError::UnknownRobot(robot.to_string()))?;
        let spec = r
            .mount
            .as_ref()
            .and_then(|m| m.gait.as_ref())
            .ok_or_else(|| {
                SceneError::BadMount(format!(
                    "`{}` has no gait to crouch on — mount it with `gait=`",
                    r.name
                ))
            })?;
        if !(depth.is_finite() && depth >= 0.0 && lean.is_finite()) {
            return Err(SceneError::BadMount(format!(
                "a crouch is a depth >= 0 (m) and a finite lean (rad), got {depth} / {lean}"
            )));
        }
        let gait = crate::gait::resolve_gait(&r.model, spec, r.joint_positions())
            .map_err(|m| SceneError::BadMount(format!("gait: {m}")))?;
        let base = *r.base_pose();
        let mut q = r.joint_positions().to_vec();
        for qi in gait.leg_joints() {
            q[qi] = gait.stance[qi];
        }
        let poses = botrail_kin::forward_kinematics_with_base(&r.model, &q, &base)
            .map_err(|e| SceneError::BadMount(e.to_string()))?;
        let feet: Vec<Isometry3<f64>> = gait.legs.iter().map(|l| poses[l.foot]).collect();
        const STEPS: usize = 16;
        let mut body = base;
        for k in 1..=STEPS {
            let s = k as f64 / STEPS as f64;
            body = nalgebra::Translation3::new(0.0, 0.0, -depth * s)
                * base
                * Isometry3::from_parts(
                    nalgebra::Translation3::identity(),
                    nalgebra::UnitQuaternion::from_axis_angle(
                        &nalgebra::Vector3::y_axis(),
                        lean * s,
                    ),
                );
            q = crate::rollout::solve_planted_legs(&r.model, &gait, &body, &feet, &q).map_err(
                |(i, result)| {
                    SceneError::BadMount(format!(
                        "`{}` cannot crouch to {depth:.3} m (lean {lean:.3} rad): leg `{}` cannot \
                         keep its foot planted {:.0}% of the way ({:.1e} m / {:.1e} rad short)",
                        r.name,
                        gait.legs[i].name,
                        s * 100.0,
                        result.pos_error,
                        result.rot_error
                    ))
                },
            )?;
        }
        Ok((body, q))
    }

    /// Records a carrier frame captured from a loaded model. This does not
    /// move the robot; a mismatched actual offset remains visible to review.
    pub fn set_mount_reference(
        &mut self,
        robot: usize,
        reference: crate::mounting::VehicleMountReference,
    ) -> Result<(), SceneError> {
        reference.validate(&self.robots[robot].model)?;
        let mount = self.robots[robot].mount.as_mut().ok_or_else(|| {
            SceneError::BadMount("mount reference needs a vehicle-mounted robot".into())
        })?;
        if mount.gait.is_some() || !mount.spin.is_empty() || mount.drive.is_some() {
            return Err(SceneError::BadMount(
                "carrier frame review is for rigid vehicle mounts, not gait, spin or wheels".into(),
            ));
        }
        mount.reference = Some(reference);
        Ok(())
    }

    /// Declares the mounted machine's free-spinning joints — a
    /// multirotor's propellers, turned at `rate` rad/s (signed, so
    /// counter-rotating pairs read right) while its vehicle is off the
    /// ground it started on, or moving at all. Presentation only: the
    /// spin is baked into the joint track for studio and USD, and no
    /// check reads the phase — the collision stays the swept solid the
    /// catalog authors (design-drone.md §3.4). Continuous joints only.
    pub fn set_mount_spin(
        &mut self,
        robot: usize,
        spin: Vec<(String, f64)>,
    ) -> Result<(), SceneError> {
        if self.robots[robot].mount.is_none() {
            return Err(SceneError::BadMount(
                "spin needs a mounted robot — call mount_robot first".to_string(),
            ));
        }
        if !spin.is_empty()
            && self.robots[robot]
                .mount
                .as_ref()
                .is_some_and(|m| m.reference.is_some())
        {
            return Err(SceneError::BadMount(
                "carrier frame review is for rigid vehicle mounts, not spin".into(),
            ));
        }
        let model = &self.robots[robot].model;
        let names = model.actuated_joint_names();
        let limits = model.actuated_joint_limits();
        for (joint, rate) in &spin {
            let Some(index) = names.iter().position(|n| n == joint) else {
                return Err(SceneError::BadMount(format!(
                    "spin joint `{joint}` is not an actuated joint of this robot (joints: {})",
                    names.join(", ")
                )));
            };
            if limits[index].is_some() {
                return Err(SceneError::BadMount(format!(
                    "spin joint `{joint}` has position limits — a spun joint must be \
                     continuous (a rotor), or the spin would drive it through its stops"
                )));
            }
            if !rate.is_finite() || *rate == 0.0 {
                return Err(SceneError::BadMount(format!(
                    "spin joint `{joint}`: rate {rate} rad/s — state a finite, non-zero \
                     signed rate, or drop the joint"
                )));
            }
            let rolls = self.robots[robot].mount.as_ref().is_some_and(|m| {
                m.drive.as_ref().is_some_and(|d| {
                    d.wheels
                        .iter()
                        .any(|w| &w.joint == joint || w.steer.as_ref() == Some(joint))
                })
            });
            if rolls {
                return Err(SceneError::BadMount(format!(
                    "spin joint `{joint}` is a wheel of this mount: it turns by what the \
                     vehicle drives, not at a rate"
                )));
            }
        }
        self.robots[robot].mount.as_mut().expect("mounted").spin = spin;
        Ok(())
    }

    /// The vehicle a robot rides on, with its mounting offset.
    pub fn robot_mount(&self, robot: usize) -> Option<&crate::seq::RobotMount> {
        self.robots[robot].mount.as_ref()
    }

    /// World pose of every link of the first robot at configuration `q`
    /// (legacy accessor).
    pub fn fk(&self, q: &[f64]) -> Result<Vec<Isometry3<f64>>, SceneError> {
        self.fk_for(0, q)
    }

    /// World pose of every link of robot `robot` at configuration `q`.
    pub fn fk_for(&self, robot: usize, q: &[f64]) -> Result<Vec<Isometry3<f64>>, SceneError> {
        let r = &self.robots[robot];
        botrail_kin::forward_kinematics_with_base(&r.model, q, &r.base).map_err(|_| {
            SceneError::WrongDof {
                expected: r.model.dof(),
                got: q.len(),
            }
        })
    }

    /// Solves IK for the first robot's `link` toward a world-frame target
    /// (legacy accessor).
    pub fn solve_ik_world(
        &self,
        link: usize,
        target_world: &Isometry3<f64>,
        seed: &[f64],
        options: &botrail_kin::IkOptions,
    ) -> Result<botrail_kin::IkResult, botrail_kin::KinError> {
        self.solve_ik_world_for(0, link, target_world, seed, options)
    }

    /// Solves IK for `link` of robot `robot` toward a world-frame target:
    /// the target is re-expressed in that robot's base frame before handing
    /// it to the base-frame solver.
    pub fn solve_ik_world_for(
        &self,
        robot: usize,
        link: usize,
        target_world: &Isometry3<f64>,
        seed: &[f64],
        options: &botrail_kin::IkOptions,
    ) -> Result<botrail_kin::IkResult, botrail_kin::KinError> {
        let r = &self.robots[robot];
        let target_base = r.base.inverse() * target_world;
        botrail_kin::solve_ik(&r.model, link, &target_base, seed, options)
    }

    /// The first robot's joint configuration (legacy accessor).
    pub fn joint_positions(&self) -> &[f64] {
        self.robots[0].joint_positions()
    }

    pub fn set_joint_positions(&mut self, positions: Vec<f64>) -> Result<(), SceneError> {
        self.set_joint_positions_for(0, positions)
    }

    pub fn set_joint_positions_for(
        &mut self,
        robot: usize,
        positions: Vec<f64>,
    ) -> Result<(), SceneError> {
        let r = &mut self.robots[robot];
        if positions.len() != r.model.dof() {
            return Err(SceneError::WrongDof {
                expected: r.model.dof(),
                got: positions.len(),
            });
        }
        r.joint_positions = positions;
        self.sync_attached_poses();
        Ok(())
    }

    /// World pose of every link of the first robot at the current
    /// configuration (legacy accessor).
    pub fn link_poses(&self) -> Vec<Isometry3<f64>> {
        self.link_poses_for(0)
    }

    /// World pose of every link of robot `robot` at its current
    /// configuration.
    pub fn link_poses_for(&self, robot: usize) -> Vec<Isometry3<f64>> {
        self.fk_for(robot, &self.robots[robot].joint_positions)
            .expect("joint_positions length is enforced by set_joint_positions")
    }

    // ------------------------------------------------------------ obstacles

    pub fn obstacles(&self) -> &[Obstacle] {
        &self.obstacles
    }

    /// The obstacle and its collider, by name (carving needs the solid
    /// shapes for containment).
    /// The collision colliders, aligned with [`Self::obstacles`].
    pub fn obstacle_colliders(&self) -> &[ObstacleCollider] {
        &self.obstacle_colliders
    }

    pub(crate) fn obstacle_with_collider(
        &self,
        name: &str,
    ) -> Option<(&Obstacle, &ObstacleCollider)> {
        let index = self.obstacle_at(name)?;
        Some((&self.obstacles[index], &self.obstacle_colliders[index]))
    }

    /// Where the obstacle `name` is in `obstacles`.
    pub(crate) fn obstacle_at(&self, name: &str) -> Option<usize> {
        self.obstacle_lookup.get(name).copied()
    }

    /// The obstacle `name`.
    pub(crate) fn obstacle_named(&self, name: &str) -> Option<&Obstacle> {
        self.obstacle_at(name).map(|i| &self.obstacles[i])
    }

    fn obstacle_index(&self, name: &str) -> Result<usize, SceneError> {
        self.obstacle_at(name)
            .ok_or_else(|| SceneError::UnknownObstacle(name.to_string()))
    }

    fn unique_name(&self, requested: &str) -> String {
        let base = if requested.is_empty() {
            "obstacle"
        } else {
            requested
        };
        if self.obstacle_index(base).is_err() {
            return base.to_string();
        }
        let mut n = 2;
        loop {
            let candidate = format!("{base}_{n}");
            if self.obstacle_index(&candidate).is_err() {
                return candidate;
            }
            n += 1;
        }
    }

    /// Adds an obstacle and returns its (possibly uniquified) name.
    pub fn add_obstacle(
        &mut self,
        name: &str,
        geometry: Geometry,
        pose: Isometry3<f64>,
    ) -> Result<String, SceneError> {
        let collider = ObstacleCollider::from_geometry(&geometry)
            .map_err(|e| SceneError::UnsupportedGeometry(e.to_string()))?;
        let name = self.unique_name(name);
        self.obstacle_lookup
            .insert(name.clone(), self.obstacles.len());
        self.forget_contact_index();
        self.obstacles.push(Obstacle {
            visual_asset: None,
            name: name.clone(),
            geometry,
            pose,
            enabled: true,
            visible: true,
            walkable: false,
            stopper: false,
            color: None,
            material: None,
            legend: None,
            physics: None,
        });
        self.obstacle_colliders.push(collider);
        Ok(name)
    }

    /// Adds a batch of obstacles atomically: all colliders are built first
    /// (in parallel under the `parallel` feature — mesh VHACD dominates),
    /// and nothing is inserted if any geometry fails. Returns the final
    /// (possibly uniquified) names.
    pub fn add_obstacles(&mut self, batch: Vec<ObstacleSpec>) -> Result<Vec<String>, SceneError> {
        let geometries: Vec<Geometry> = batch.iter().map(|s| s.geometry.clone()).collect();
        let colliders = botrail_collide::build_obstacle_colliders(&geometries)
            .into_iter()
            .collect::<Result<Vec<_>, _>>()
            .map_err(|e| SceneError::UnsupportedGeometry(e.to_string()))?;
        let mut names = Vec::with_capacity(batch.len());
        for (spec, collider) in batch.into_iter().zip(colliders) {
            let name = self.unique_name(&spec.name);
            self.obstacle_lookup
                .insert(name.clone(), self.obstacles.len());
            self.forget_contact_index();
            self.obstacles.push(Obstacle {
                visual_asset: spec.visual_asset,
                name: name.clone(),
                geometry: spec.geometry,
                pose: spec.pose,
                enabled: true,
                visible: true,
                walkable: false,
                stopper: false,
                color: spec.color,
                material: spec.material,
                legend: None,
                physics: None,
            });
            self.obstacle_colliders.push(collider);
            names.push(name);
        }
        Ok(names)
    }

    /// Adds an obstacle with a caller-built collider — the path for
    /// in-memory mesh geometry (wasm imports), where the mesh `path` in
    /// `geometry` is a virtual identifier that is never read.
    pub fn add_obstacle_with_collider(
        &mut self,
        name: &str,
        geometry: Geometry,
        pose: Isometry3<f64>,
        collider: ObstacleCollider,
    ) -> String {
        let name = self.unique_name(name);
        self.obstacle_lookup
            .insert(name.clone(), self.obstacles.len());
        self.forget_contact_index();
        self.obstacles.push(Obstacle {
            visual_asset: None,
            name: name.clone(),
            geometry,
            pose,
            enabled: true,
            visible: true,
            walkable: false,
            stopper: false,
            color: None,
            material: None,
            legend: None,
            physics: None,
        });
        self.obstacle_colliders.push(collider);
        name
    }

    pub fn remove_obstacle(&mut self, name: &str) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles.remove(index);
        self.obstacle_colliders.remove(index);
        self.obstacle_lookup = self
            .obstacles
            .iter()
            .enumerate()
            .map(|(i, o)| (o.name.clone(), i))
            .collect();
        self.forget_contact_index();
        self.attachments.retain(|a| a.object != name);
        self.prune_parts();
        self.prune_scenery_joints();
        Ok(())
    }

    pub fn set_obstacle_pose(
        &mut self,
        name: &str,
        pose: Isometry3<f64>,
    ) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles[index].pose = pose;
        // Moving an attached object re-grasps it: the new world pose becomes
        // the new fixed relative pose (so e.g. gizmo-dragging a held object
        // adjusts the grip instead of being overwritten on the next sync).
        if let Some(k) = self.attachments.iter().position(|a| a.object == name) {
            let att = &self.attachments[k];
            let link_pose = self.link_poses_for(att.robot)[att.link];
            self.attachments[k].grasp = link_pose.inverse() * pose;
        }
        Ok(())
    }

    /// Enables/disables an obstacle for collision checking (geometry and
    /// pose are kept; disabled obstacles still render in the UI).
    pub fn set_obstacle_enabled(&mut self, name: &str, enabled: bool) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles[index].enabled = enabled;
        Ok(())
    }

    /// Sets the display colour (linear RGB); `None` hands the shading back to
    /// the viewer. Display only — collision and planning are unaffected.
    pub fn set_obstacle_color(
        &mut self,
        name: &str,
        color: Option<[f32; 3]>,
    ) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles[index].color = color;
        if let Some(source) = &mut self.obstacles[index].visual_asset {
            source.color_override = color.is_some();
        }
        Ok(())
    }

    pub fn set_obstacle_visual_asset(
        &mut self,
        name: &str,
        source: Option<botrail_model::VisualAsset>,
    ) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles[index].visual_asset = source;
        Ok(())
    }

    pub fn set_obstacle_visible(&mut self, name: &str, visible: bool) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles[index].visible = visible;
        Ok(())
    }

    /// Marks an obstacle's top face as a place a walking machine's feet
    /// may stand (a stair tread, a mezzanine slab). Only an upright box —
    /// yaw rotation is fine — has an unambiguous top face; anything else
    /// is refused by name.
    pub fn set_obstacle_walkable(&mut self, name: &str, walkable: bool) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        if walkable {
            let o = &self.obstacles[index];
            if !matches!(o.geometry, Geometry::Box { .. }) {
                return Err(SceneError::UnsupportedGeometry(format!(
                    "`{name}` is not a box — only an upright box has the flat top \
                     face a foothold needs"
                )));
            }
            let up = (o.pose.rotation * nalgebra::Vector3::z()).z;
            if up < (1.0f64).to_radians().cos() {
                return Err(SceneError::UnsupportedGeometry(format!(
                    "`{name}` is tilted {:.1}° — a walkable box must stand upright \
                     (yaw only), or its top face is not a floor",
                    up.clamp(-1.0, 1.0).acos().to_degrees()
                )));
            }
        }
        self.obstacles[index].walkable = walkable;
        Ok(())
    }

    /// Marks an obstacle a stopper for conveyed parts (or clears it): the
    /// kinematic belt advection stops a part short of it when its bounds
    /// lie across the part's path, and parts queue behind one another in
    /// front of it. Any geometry; nothing else about the obstacle changes.
    pub fn set_obstacle_stopper(&mut self, name: &str, stopper: bool) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles[index].stopper = stopper;
        Ok(())
    }

    /// The walkable surface under (over) a point: among walkable boxes
    /// whose top face covers `(x, y)` and whose top is within `reach` of
    /// `z_hint`, the highest — as `(top height, obstacle index, margin)`,
    /// margin being how far inside the face's boundary the point sits.
    /// `None` when nothing walkable supports the point (the caller falls
    /// back to the vehicle plane).
    pub fn floor_support(
        &self,
        x: f64,
        y: f64,
        z_hint: f64,
        reach: f64,
    ) -> Option<(f64, usize, f64)> {
        let mut best: Option<(f64, usize, f64)> = None;
        for (i, o) in self.obstacles.iter().enumerate() {
            if !o.walkable {
                continue;
            }
            let Geometry::Box { size } = &o.geometry else {
                continue;
            };
            let half = size / 2.0;
            let local =
                o.pose
                    .inverse_transform_point(&nalgebra::Point3::new(x, y, o.pose.translation.z));
            let (mx, my) = (half.x - local.x.abs(), half.y - local.y.abs());
            if mx < 0.0 || my < 0.0 {
                continue;
            }
            let top = o.pose.translation.z + half.z;
            if (top - z_hint).abs() > reach {
                continue;
            }
            let margin = mx.min(my);
            if best.map(|(t, _, _)| top > t).unwrap_or(true) {
                best = Some((top, i, margin));
            }
        }
        best
    }

    pub fn set_obstacle_material(
        &mut self,
        name: &str,
        material: Option<Material>,
    ) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles[index].material = material;
        Ok(())
    }

    /// Sets (or clears) an obstacle's authored physics properties. Inert
    /// unless a bake runs with a physics backend — a scene full of
    /// dynamic-marked parts still bakes bit-identically to before when
    /// `physics` is off (design-physics.md §8).
    pub fn set_obstacle_physics(
        &mut self,
        name: &str,
        physics: Option<botrail_physics::BodyProps>,
    ) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles[index].physics = physics;
        Ok(())
    }

    /// The authored physics properties of an obstacle, if any.
    pub fn obstacle_physics(
        &self,
        name: &str,
    ) -> Result<Option<&botrail_physics::BodyProps>, SceneError> {
        let index = self.obstacle_index(name)?;
        Ok(self.obstacles[index].physics.as_ref())
    }

    /// Sets a robot link's contact material for physics bakes — the
    /// name-keyed sibling of `set_physics`, for the surface the robot
    /// brings to a contact: a fingertip's rubber pad, a steel pusher.
    /// Inert without a physics backend; links without an authored
    /// material keep the engine default.
    pub fn set_link_material(
        &mut self,
        robot: usize,
        link: &str,
        friction: Option<f64>,
        restitution: Option<f64>,
    ) -> Result<(), SceneError> {
        let sr = &mut self.robots[robot];
        let index = sr
            .model
            .link_index(link)
            .ok_or_else(|| SceneError::UnknownLink(link.to_string()))?;
        let material = sr.link_materials[index].get_or_insert_with(Default::default);
        if let Some(friction) = friction {
            material.friction = friction;
        }
        if let Some(restitution) = restitution {
            material.restitution = restitution;
        }
        Ok(())
    }

    /// A robot link's authored contact material, if any.
    pub fn link_material(
        &self,
        robot: usize,
        link: usize,
    ) -> Option<botrail_physics::PhysicsMaterial> {
        self.robots[robot]
            .link_materials
            .get(link)
            .copied()
            .flatten()
    }

    /// The obstacle's physics properties as a bake (and the USD export)
    /// resolves them: the authored props, with the mass default filled
    /// from the obstacle's part identity (`mass_kg`) when the body is
    /// dynamic and no explicit mass is set — a catalog workpiece knows
    /// what it weighs. `None` when no props are authored at all.
    pub fn resolved_body_props(&self, name: &str) -> Option<botrail_physics::BodyProps> {
        let obstacle = self.obstacles.iter().find(|o| o.name == name)?;
        let mut props = obstacle.physics.clone()?;
        if props.kind == botrail_physics::BodyKind::Dynamic && props.mass.is_none() {
            if let Some(entry) = self.part(name) {
                if entry.kind == part::PartTargetKind::Obstacle {
                    if let Some(kg) = entry
                        .part
                        .attributes
                        .get("mass_kg")
                        .and_then(part::PartAttr::as_number)
                    {
                        if kg.is_finite() && kg > 0.0 {
                            props.mass = Some(kg);
                        }
                    }
                }
            }
        }
        Some(props)
    }

    /// Attaches (or clears) the colour key an obstacle's colours are read
    /// against. Presentation only.
    pub fn set_obstacle_legend(
        &mut self,
        name: &str,
        legend: Option<Legend>,
    ) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        self.obstacles[index].legend = legend;
        Ok(())
    }

    pub fn set_obstacle_geometry(
        &mut self,
        name: &str,
        geometry: Geometry,
    ) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        let collider = ObstacleCollider::from_geometry(&geometry)
            .map_err(|e| SceneError::UnsupportedGeometry(e.to_string()))?;
        self.obstacles[index].geometry = geometry;
        self.obstacle_colliders[index] = collider;
        Ok(())
    }

    // ---------------------------------------------------------- attachments

    pub fn attachments(&self) -> &[Attachment] {
        &self.attachments
    }

    pub fn attachment(&self, object: &str) -> Option<&Attachment> {
        self.attachments.iter().find(|a| a.object == object)
    }

    fn is_attached(&self, object: &str) -> bool {
        self.attachments.iter().any(|a| a.object == object)
    }

    /// The link and every link below it in `robot`'s kinematic tree — the
    /// gripper subtree when `link` is the tool link. Used as the default
    /// touch set.
    pub(crate) fn link_subtree(&self, robot: usize, link: usize) -> Vec<usize> {
        let mut result = vec![link];
        let mut stack = vec![link];
        while let Some(l) = stack.pop() {
            for joint in &self.robots[robot].model.joints {
                if joint.parent_link == l {
                    result.push(joint.child_link);
                    stack.push(joint.child_link);
                }
            }
        }
        result
    }

    /// Attaches an obstacle to a link of the first robot (legacy accessor;
    /// see [`Scene::attach_obstacle_to`]).
    pub fn attach_obstacle(
        &mut self,
        name: &str,
        link: Option<&str>,
        touch_links: Option<&[String]>,
    ) -> Result<(), SceneError> {
        self.attach_obstacle_to(0, name, link, touch_links)
    }

    /// Attaches an obstacle to a link of robot `robot`, capturing the grasp
    /// transform from the current poses (`grasp = link_pose⁻¹ ∘
    /// obstacle_pose`). `link = None` uses that robot's default TCP link;
    /// `touch_links = None` defaults to the link's subtree (the gripper).
    pub fn attach_obstacle_to(
        &mut self,
        robot: usize,
        name: &str,
        link: Option<&str>,
        touch_links: Option<&[String]>,
    ) -> Result<(), SceneError> {
        self.attach_obstacle_in_group(robot, None, name, link, touch_links)
    }

    /// [`Scene::attach_obstacle_to`] naming the arm: `link = None` then
    /// defaults to that group's tip (see [`Scene::resolve_group`] for the
    /// unnamed case).
    pub fn attach_obstacle_in_group(
        &mut self,
        robot: usize,
        group: Option<&str>,
        name: &str,
        link: Option<&str>,
        touch_links: Option<&[String]>,
    ) -> Result<(), SceneError> {
        let index = self.obstacle_index(name)?;
        if self.is_attached(name) {
            return Err(SceneError::AlreadyAttached(name.to_string()));
        }
        let link = match link {
            Some(l) => self.robots[robot]
                .model
                .link_index(l)
                .ok_or_else(|| SceneError::UnknownLink(l.to_string()))?,
            None => {
                let g = self.resolve_group(robot, group, None)?;
                self.group_tip(robot, g)
            }
        };
        let model = &self.robots[robot].model;
        let touch_links = match touch_links {
            Some(names) => {
                let mut indices = Vec::with_capacity(names.len());
                for l in names {
                    match model.link_index(l) {
                        Some(index) => indices.push(index),
                        // The one named group: `"tool"` exempts the whole
                        // tool subtree — mount, fingers, everything a close
                        // brings against the part. On a robot of several
                        // arms it is the hand of the arm that carries: the
                        // mount every tool shares is the body, and its
                        // subtree would exempt the other arm too. A model
                        // that really has a link called `tool` keeps the
                        // literal meaning (the arm above resolved it).
                        None if l == "tool" => {
                            indices.extend(self.link_subtree(robot, model.hand_root(link)));
                        }
                        None => return Err(SceneError::UnknownLink(l.to_string())),
                    }
                }
                if !indices.contains(&link) {
                    indices.push(link);
                }
                indices.sort_unstable();
                indices.dedup();
                indices
            }
            None => self.link_subtree(robot, link),
        };
        let grasp = self.link_poses_for(robot)[link].inverse() * self.obstacles[index].pose;
        self.attachments.push(Attachment {
            object: name.to_string(),
            robot,
            link,
            grasp,
            touch_links,
        });
        Ok(())
    }

    /// Detaches an obstacle: its pose freezes at the current FK-derived
    /// world pose and it returns to the static environment set.
    pub fn detach_obstacle(&mut self, name: &str) -> Result<(), SceneError> {
        if !self.is_attached(name) {
            return Err(SceneError::NotAttached(name.to_string()));
        }
        self.sync_attached_poses();
        self.attachments.retain(|a| a.object != name);
        Ok(())
    }

    /// Replaces all attachments verbatim (project load) — stored grasp
    /// transforms are used as-is instead of being captured from the current
    /// poses. Entries referencing unknown obstacles, robots, or links are
    /// dropped.
    pub fn set_attachments(&mut self, attachments: Vec<Attachment>) {
        let known = |a: &Attachment| {
            self.obstacle_at(&a.object).is_some()
                && a.robot < self.robots.len()
                && a.link < self.robots[a.robot].model.links.len()
        };
        self.attachments = attachments.into_iter().filter(|a| known(a)).collect();
        self.sync_attached_poses();
    }

    /// Re-derives the world pose of every attached obstacle from the
    /// current configuration, so `obstacles()` (and the UI) always see
    /// grasped objects where the robot holds them.
    fn sync_attached_poses(&mut self) {
        if self.attachments.is_empty() {
            return;
        }
        let poses: Vec<Vec<Isometry3<f64>>> = (0..self.robots.len())
            .map(|r| self.link_poses_for(r))
            .collect();
        for att in &self.attachments {
            if let Some(i) = self.obstacle_at(&att.object) {
                self.obstacles[i].pose = poses[att.robot][att.link] * att.grasp;
            }
        }
    }

    /// World-frame axis-aligned bounds of one obstacle, as `(min, max)`.
    ///
    /// What a cell needs to seat a workpiece on a fixture without writing
    /// down a number measured from one revision of the mesh — ask the
    /// geometry where its underside is and lift it to the pallet.
    pub fn obstacle_bounds(&self, name: &str) -> Option<([f64; 3], [f64; 3])> {
        let i = self.obstacle_at(name)?;
        self.obstacle_colliders[i].aabb(&self.obstacles[i].pose)
    }

    // ------------------------------------------------------------ collision

    /// Enabled *static* obstacles as a collision query (attached obstacles
    /// move with the robot and are queried separately), plus the mapping
    /// from query index back to the obstacle's index in `self.obstacles`.
    fn obstacle_query(&self) -> (Vec<(Isometry3<f64>, &ObstacleCollider)>, Vec<usize>) {
        let mut query = Vec::new();
        let mut map = Vec::new();
        let attached = self.attached_mask();
        for (i, (o, c)) in self
            .obstacles
            .iter()
            .zip(&self.obstacle_colliders)
            .enumerate()
        {
            if o.enabled && !attached[i] {
                query.push((o.pose, c));
                map.push(i);
            }
        }
        (query, map)
    }

    /// Enabled attached obstacles as riding colliders, plus the mapping from
    /// query index back to `self.obstacles`.
    fn attached_query(&self) -> (Vec<botrail_collide::AttachedCollider<'_>>, Vec<usize>) {
        let mut query = Vec::new();
        let mut map = Vec::new();
        for att in &self.attachments {
            let Some(i) = self.obstacle_at(&att.object) else {
                continue;
            };
            if !self.obstacles[i].enabled {
                continue;
            }
            query.push(botrail_collide::AttachedCollider {
                robot: att.robot,
                link: att.link,
                offset: att.grasp,
                collider: &self.obstacle_colliders[i],
                skip_links: &att.touch_links,
            });
            map.push(i);
        }
        (query, map)
    }

    /// Every robot's collision query against the given per-robot link poses
    /// (aligned with `self.robots`).
    fn robot_queries<'a>(&'a self, poses: &'a [Vec<Isometry3<f64>>]) -> Vec<RobotQuery<'a>> {
        self.robots
            .iter()
            .zip(poses)
            .map(|(r, link_poses)| RobotQuery {
                collider: &r.collider,
                link_poses,
                acm: &r.acm,
            })
            .collect()
    }

    /// Current link poses of every robot, in `self.robots` order.
    fn all_link_poses(&self) -> Vec<Vec<Isometry3<f64>>> {
        (0..self.robots.len())
            .map(|r| self.link_poses_for(r))
            .collect()
    }

    /// Rewrites query-local ids back to `self.obstacles` order. Attached
    /// ids also become plain obstacle ids, so downstream consumers (wire,
    /// highlighting) only ever see links and obstacles.
    fn remap_obstacle_ids(
        mut pairs: Vec<CollisionPair>,
        obstacle_map: &[usize],
        attached_map: &[usize],
    ) -> Vec<CollisionPair> {
        for pair in &mut pairs {
            for id in [&mut pair.a, &mut pair.b] {
                match id {
                    // Route colliders ride behind the obstacles in a query.
                    ColliderId::Obstacle(k) => {
                        *id = if *k < obstacle_map.len() {
                            ColliderId::Obstacle(obstacle_map[*k])
                        } else {
                            ColliderId::Route(*k - obstacle_map.len())
                        }
                    }
                    ColliderId::Attached(k) => *id = ColliderId::Obstacle(attached_map[*k]),
                    ColliderId::Link { .. } | ColliderId::Route(_) => {}
                }
            }
        }
        pairs
    }

    /// One robot against itself at the current configuration: its links
    /// under the intra-robot ACM, plus what it carries against its own
    /// links (touch links exempt) — no obstacles, no other robots. What
    /// the scan tick prices between the two arms of a dual-arm robot.
    pub fn check_self_collisions_for(&self, robot: usize) -> Vec<CollisionPair> {
        let poses = self.link_poses_for(robot);
        let r = &self.robots[robot];
        let query = [RobotQuery {
            collider: &r.collider,
            link_poses: &poses,
            acm: &r.acm,
        }];
        let (attached, attached_map) = self.attached_query();
        let mut mine = Vec::new();
        let mut mine_map = Vec::new();
        for (att, obstacle) in attached.into_iter().zip(attached_map) {
            if att.robot == robot {
                mine.push(botrail_collide::AttachedCollider { robot: 0, ..att });
                mine_map.push(obstacle);
            }
        }
        let pairs = botrail_collide::check_scene(
            &query,
            &self.inter_acm,
            &[],
            &mine,
            &botrail_collide::ContactAllowance::default(),
        );
        let mut pairs = Self::remap_obstacle_ids(pairs, &[], &mine_map);
        for pair in &mut pairs {
            for id in [&mut pair.a, &mut pair.b] {
                if let ColliderId::Link { robot: r, .. } = id {
                    *r = robot;
                }
            }
        }
        pairs
    }

    /// Only the pairs that span two robots (including the objects they
    /// carry) at the current configuration — the scan-tick verification's
    /// question, answered without computing the self-collision and
    /// obstacle contacts a full [`Scene::check_collisions`] would also
    /// price. Attached objects report under their obstacle identity, as
    /// everywhere else.
    pub fn check_cross_robot_collisions(&self) -> Vec<CollisionPair> {
        let poses = self.all_link_poses();
        let (attached, attached_map) = self.attached_query();
        let mut allowance = botrail_collide::ContactAllowance::default();
        self.carried_allowance_into(&mut allowance, &attached_map);
        let pairs = botrail_collide::check_cross_robot(
            &self.robot_queries(&poses),
            &self.inter_acm,
            &attached,
            &allowance,
        );
        Self::remap_obstacle_ids(pairs, &[], &attached_map)
    }

    /// The declared contacts whose obstacle is being carried (`attached_map`:
    /// attached query index -> obstacle index): a link's with a part stays
    /// excused while the part rides a link — its own robot's or another
    /// machine's — and so does a carried part's with what it is fitted
    /// to, where that is carried too.
    fn carried_allowance_into(
        &self,
        allowance: &mut botrail_collide::ContactAllowance,
        attached_map: &[usize],
    ) {
        if attached_map.is_empty() {
            return;
        }
        // Which carried thing each obstacle is, if it is carried: a cell
        // declares hundreds of contacts and carries a few things, and
        // this is asked every tick.
        const FREE: usize = usize::MAX;
        let mut carried = vec![FREE; self.obstacles.len()];
        for (k, &m) in attached_map.iter().enumerate() {
            carried[m] = k;
        }
        let index = self.contact_index();
        for &(robot, link, obstacle) in &index.links {
            if carried[obstacle] != FREE {
                allowance.allow_carried(robot, link, carried[obstacle]);
            }
        }
        // A part fitted to something that is carried too — the fixture on
        // a machine's table. A window is a line in the world, so only a
        // fitting declared without one follows what it was declared for.
        for &(object, obstacle) in &index.objects {
            if carried[object] != FREE && carried[obstacle] != FREE {
                allowance.allow_carried_objects(carried[object], carried[obstacle]);
            }
        }
    }

    /// The declared contacts with their obstacles found (see
    /// [`ContactIndex`]), built once and kept until something changes.
    fn contact_index(&self) -> &ContactIndex {
        self.contact_index.get_or_init(|| ContactIndex {
            links: self
                .allowed_contacts
                .iter()
                .filter_map(|c| Some((c.robot, c.link, self.obstacle_at(&c.obstacle)?)))
                .collect(),
            objects: self
                .allowed_object_contacts
                .iter()
                .filter(|c| c.window.is_none())
                .filter_map(|c| {
                    Some((self.obstacle_at(&c.object)?, self.obstacle_at(&c.obstacle)?))
                })
                .collect(),
            fitted: self
                .allowed_object_contacts
                .iter()
                .enumerate()
                .filter_map(|(k, c)| {
                    Some((
                        self.obstacle_at(&c.object)?,
                        self.obstacle_at(&c.obstacle)?,
                        k,
                    ))
                })
                .collect(),
        })
    }

    /// Where each obstacle stands in a query (`map`: query index ->
    /// obstacle index) — the map read the other way, [`NOT_IN_QUERY`] for
    /// an obstacle the query leaves out. A line declares thousands of
    /// contacts and asks every tick: each is then two look-ups, not a
    /// search of the query.
    fn query_slots(&self, map: &[usize]) -> Vec<usize> {
        let mut slots = vec![NOT_IN_QUERY; self.obstacles.len()];
        for (k, &m) in map.iter().enumerate() {
            if slots[m] == NOT_IN_QUERY {
                slots[m] = k;
            }
        }
        slots
    }

    /// Which obstacles ride a link, by obstacle index.
    fn attached_mask(&self) -> Vec<bool> {
        let mut mask = vec![false; self.obstacles.len()];
        for a in &self.attachments {
            if let Some(i) = self.obstacle_at(&a.object) {
                mask[i] = true;
            }
        }
        mask
    }

    /// The link contacts declared for the obstacles of a query (`slots`,
    /// see [`Scene::query_slots`]) — `robot`'s only, as robot 0 of a
    /// query of its own, or every robot's.
    fn link_allowance_into(
        &self,
        allowance: &mut botrail_collide::ContactAllowance,
        slots: &[usize],
        only: Option<usize>,
    ) {
        for &(robot, link, obstacle) in &self.contact_index().links {
            if slots[obstacle] == NOT_IN_QUERY {
                continue;
            }
            match only {
                None => allowance.allow(robot, link, slots[obstacle]),
                Some(r) if r == robot => allowance.allow(0, link, slots[obstacle]),
                Some(_) => {}
            }
        }
    }

    fn forget_contact_index(&mut self) {
        self.contact_index = std::sync::OnceLock::new();
    }

    /// What a robot riding a travelling vehicle touches in the environment
    /// right now — its links and what it holds, against every enabled
    /// obstacle that is not `carried` (the vehicle's body and load) and not
    /// attached to anything — as `(link or held object, obstacle)` names.
    /// The rider's aisle check: self-collision and the other robots are
    /// not its question, and are not priced.
    pub fn rider_obstacle_contacts(
        &self,
        robot: usize,
        carried: &[String],
    ) -> Vec<(String, String)> {
        let r = &self.robots[robot];
        let poses = self.link_poses_for(robot);
        let queries = [RobotQuery {
            collider: &r.collider,
            link_poses: &poses,
            acm: &r.acm,
        }];
        let mut obstacles = Vec::new();
        let mut map = Vec::new();
        let mut left_out = self.attached_mask();
        for name in carried {
            if let Some(i) = self.obstacle_at(name) {
                left_out[i] = true;
            }
        }
        for (i, (o, c)) in self
            .obstacles
            .iter()
            .zip(&self.obstacle_colliders)
            .enumerate()
        {
            if o.enabled && !left_out[i] {
                obstacles.push((o.pose, c));
                map.push(i);
            }
        }
        let mut attached = Vec::new();
        let mut attached_map = Vec::new();
        for att in &self.attachments {
            if att.robot != robot {
                continue;
            }
            let Some(i) = self.obstacle_at(&att.object) else {
                continue;
            };
            if !self.obstacles[i].enabled {
                continue;
            }
            attached.push(botrail_collide::AttachedCollider {
                robot: 0,
                link: att.link,
                offset: att.grasp,
                collider: &self.obstacle_colliders[i],
                skip_links: &att.touch_links,
            });
            attached_map.push(i);
        }
        let mut allowance = botrail_collide::ContactAllowance::default();
        let slots = self.query_slots(&map);
        self.link_allowance_into(&mut allowance, &slots, Some(robot));
        self.object_allowance_into(&mut allowance, &attached_map, &slots);
        botrail_collide::check_against_obstacles(&queries, &obstacles, &attached, &allowance)
            .into_iter()
            .filter_map(|pair| {
                let obstacle = match pair.b {
                    ColliderId::Obstacle(k) => self.obstacles[map[k]].name.clone(),
                    _ => return None,
                };
                let part = match pair.a {
                    ColliderId::Link { link, .. } => r.model.links[link].name.clone(),
                    ColliderId::Attached(k) => self.obstacles[attached_map[k]].name.clone(),
                    ColliderId::Obstacle(_) | ColliderId::Route(_) => return None,
                };
                Some((part, obstacle))
            })
            .collect()
    }

    /// What a robot's links touch among the *named* obstacles right now —
    /// the narrow probe a travelling vehicle runs against every robot it
    /// passes: only the vehicle's own body and load are asked about, so
    /// the cost is the pair, not the scene. Contact allowances apply, so
    /// a dock guide a parked arm legitimately touches can be whitelisted
    /// the usual way. Returns `(link name, obstacle)` pairs.
    pub fn robot_contacts_among(&self, robot: usize, names: &[String]) -> Vec<(String, String)> {
        let r = &self.robots[robot];
        let poses = self.link_poses_for(robot);
        let queries = [RobotQuery {
            collider: &r.collider,
            link_poses: &poses,
            acm: &r.acm,
        }];
        // The named ones, in the scene's order: found by name, not by
        // looking at every obstacle for each (a vehicle crossing a line
        // asks this of every robot, every tick it moves).
        let mut map: Vec<usize> = names
            .iter()
            .filter_map(|n| self.obstacle_at(n))
            .filter(|&i| self.obstacles[i].enabled && !self.is_attached(&self.obstacles[i].name))
            .collect();
        map.sort_unstable();
        map.dedup();
        let obstacles: Vec<_> = map
            .iter()
            .map(|&i| (self.obstacles[i].pose, &self.obstacle_colliders[i]))
            .collect();
        let mut allowance = botrail_collide::ContactAllowance::default();
        self.link_allowance_into(&mut allowance, &self.query_slots(&map), Some(robot));
        botrail_collide::check_against_obstacles(&queries, &obstacles, &[], &allowance)
            .into_iter()
            .filter_map(|pair| {
                let obstacle = match pair.b {
                    ColliderId::Obstacle(k) => self.obstacles[map[k]].name.clone(),
                    _ => return None,
                };
                let part = match pair.a {
                    ColliderId::Link { link, .. } => r.model.links[link].name.clone(),
                    // The probe queries links only — nothing is attached.
                    ColliderId::Attached(_) => return None,
                    ColliderId::Obstacle(_) | ColliderId::Route(_) => return None,
                };
                Some((part, obstacle))
            })
            .collect()
    }

    /// Marks contact between `link` of `robot` and obstacle `obstacle` as
    /// process-intended (see [`AllowedContact`]). Idempotent.
    pub fn allow_link_obstacle_contact(
        &mut self,
        robot: usize,
        link: usize,
        obstacle: &str,
    ) -> Result<(), SceneError> {
        self.obstacle_index(obstacle)?;
        if link >= self.robots[robot].model.links.len() {
            return Err(SceneError::UnknownLink(format!("link index {link}")));
        }
        let entry = AllowedContact {
            robot,
            link,
            obstacle: obstacle.to_string(),
        };
        if !self.allowed_contacts.contains(&entry) {
            self.allowed_contacts.push(entry);
            self.forget_contact_index();
        }
        Ok(())
    }

    /// Removes an allowed-contact entry; `false` when it was not present.
    pub fn disallow_link_obstacle_contact(
        &mut self,
        robot: usize,
        link: usize,
        obstacle: &str,
    ) -> bool {
        self.forget_contact_index();
        let before = self.allowed_contacts.len();
        self.allowed_contacts
            .retain(|c| !(c.robot == robot && c.link == link && c.obstacle == obstacle));
        self.allowed_contacts.len() != before
    }

    pub fn allowed_contacts(&self) -> &[AllowedContact] {
        &self.allowed_contacts
    }

    pub fn set_allowed_contacts(&mut self, contacts: Vec<AllowedContact>) {
        self.allowed_contacts = contacts;
        self.forget_contact_index();
    }

    /// Lets the obstacle `object`, while it is carried, meet `obstacle` —
    /// anywhere, or only inside `window` (see [`AllowedObjectContact`]).
    /// Re-declaring a pair replaces its window. Both must be obstacles.
    pub fn allow_object_obstacle_contact(
        &mut self,
        object: &str,
        obstacle: &str,
        window: Option<ContactWindow>,
    ) -> Result<(), SceneError> {
        self.obstacle_index(object)?;
        self.obstacle_index(obstacle)?;
        if object == obstacle {
            return Err(SceneError::BadEffect(format!(
                "`{object}` cannot be allowed to meet itself"
            )));
        }
        if let Some(w) = &window {
            if !(w.radius >= 0.0 && w.radius.is_finite() && w.angle >= 0.0 && w.angle.is_finite()) {
                return Err(SceneError::BadEffect(format!(
                    "contact window for `{object}` in `{obstacle}`: radius and angle must be finite and non-negative"
                )));
            }
        }
        let entry = AllowedObjectContact {
            object: object.to_string(),
            obstacle: obstacle.to_string(),
            window,
        };
        self.forget_contact_index();
        match self
            .allowed_object_contacts
            .iter_mut()
            .find(|c| c.object == object && c.obstacle == obstacle)
        {
            Some(slot) => *slot = entry,
            None => self.allowed_object_contacts.push(entry),
        }
        Ok(())
    }

    /// Removes an allowed object contact; `false` when it was not present.
    pub fn disallow_object_obstacle_contact(&mut self, object: &str, obstacle: &str) -> bool {
        self.forget_contact_index();
        let before = self.allowed_object_contacts.len();
        self.allowed_object_contacts
            .retain(|c| !(c.object == object && c.obstacle == obstacle));
        self.allowed_object_contacts.len() != before
    }

    pub fn allowed_object_contacts(&self) -> &[AllowedObjectContact] {
        &self.allowed_object_contacts
    }

    pub fn set_allowed_object_contacts(&mut self, contacts: Vec<AllowedObjectContact>) {
        self.allowed_object_contacts = contacts;
        self.forget_contact_index();
    }

    /// Adds the object allowances to a query's `allowance`: every declared
    /// pair whose object is among the attached colliders (`attached_map`:
    /// query index -> obstacle index) and whose obstacle is among the
    /// queried ones (`slots`, the query's map read the other way — see
    /// [`Scene::query_slots`]).
    fn object_allowance_into(
        &self,
        allowance: &mut botrail_collide::ContactAllowance,
        attached_map: &[usize],
        slots: &[usize],
    ) {
        if attached_map.is_empty() {
            return;
        }
        let carried = self.query_slots(attached_map);
        for &(object, obstacle, k) in &self.contact_index().fitted {
            if carried[object] != NOT_IN_QUERY && slots[obstacle] != NOT_IN_QUERY {
                allowance.allow_object(
                    carried[object],
                    slots[obstacle],
                    self.allowed_object_contacts[k].window,
                );
            }
        }
    }

    // ------------------------------------------------- applicators / brushes

    /// Declares (or replaces) a spray applicator under `name`. Validated
    /// the way `spray_coat` would validate it, so a bad pattern fails
    /// here rather than at bake time.
    pub fn define_applicator(
        &mut self,
        name: &str,
        applicator: coat::Applicator,
    ) -> Result<(), coat::CoatError> {
        applicator.validate()?;
        match self.applicators.iter_mut().find(|(n, _)| n == name) {
            Some(slot) => slot.1 = applicator,
            None => self.applicators.push((name.to_string(), applicator)),
        }
        Ok(())
    }

    pub fn applicator(&self, name: &str) -> Option<&coat::Applicator> {
        self.applicators
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, a)| a)
    }

    pub fn applicators(&self) -> &[(String, coat::Applicator)] {
        &self.applicators
    }

    pub fn remove_applicator(&mut self, name: &str) -> bool {
        let before = self.applicators.len();
        self.applicators.retain(|(n, _)| n != name);
        self.applicators.len() != before
    }

    /// Declares (or replaces) a brush. Its applicator must already be
    /// declared.
    pub fn define_brush(&mut self, brush: coat::Brush) -> Result<(), coat::CoatError> {
        brush.validate()?;
        if self.applicator(&brush.applicator).is_none() {
            return Err(coat::CoatError::UnknownApplicator(brush.applicator.clone()));
        }
        match self.brushes.iter_mut().find(|b| b.name == brush.name) {
            Some(slot) => *slot = brush,
            None => self.brushes.push(brush),
        }
        Ok(())
    }

    pub fn brush(&self, name: &str) -> Option<&coat::Brush> {
        self.brushes.iter().find(|b| b.name == name)
    }

    pub fn brushes(&self) -> &[coat::Brush] {
        &self.brushes
    }

    pub fn remove_brush(&mut self, name: &str) -> bool {
        let before = self.brushes.len();
        self.brushes.retain(|b| b.name != name);
        self.brushes.len() != before
    }

    /// Replaces the whole applicator + brush set (project load).
    pub fn set_process_settings(
        &mut self,
        applicators: Vec<(String, coat::Applicator)>,
        brushes: Vec<coat::Brush>,
    ) {
        self.applicators = applicators;
        self.brushes = brushes;
    }

    /// The allowance re-keyed to the *filtered* obstacle indices of the
    /// current query (`map`: filtered index -> obstacle index), plus the
    /// object allowances of what is attached (`attached_map`, the same way).
    fn contact_allowance(
        &self,
        map: &[usize],
        attached_map: &[usize],
        routes: &routing::RouteColliders<'_>,
    ) -> botrail_collide::ContactAllowance {
        let mut allowance = botrail_collide::ContactAllowance::default();
        allowance.slack = self.collision_slack;
        routes.allow_into(&mut allowance, map.len());
        let slots = self.query_slots(map);
        self.object_allowance_into(&mut allowance, attached_map, &slots);
        self.carried_allowance_into(&mut allowance, attached_map);
        self.link_allowance_into(&mut allowance, &slots, None);
        allowance
    }

    /// Self-collision (ACM-filtered), robot-vs-robot, robot-vs-obstacle,
    /// and attached-object pairs at the current configuration.
    pub fn check_collisions(&self) -> Vec<CollisionPair> {
        let poses = self.all_link_poses();
        let routes = self.route_colliders();
        let (mut query, map) = self.obstacle_query();
        routes.extend_query(&mut query);
        let (attached, attached_map) = self.attached_query();
        let pairs = botrail_collide::check_scene(
            &self.robot_queries(&poses),
            &self.inter_acm,
            &query,
            &attached,
            &self.contact_allowance(&map, &attached_map, &routes),
        );
        Self::remap_obstacle_ids(pairs, &map, &attached_map)
    }

    /// Collision pairs with the first robot at configuration `q` (legacy
    /// accessor; see [`Scene::collisions_at_for`]).
    pub fn collisions_at(&self, q: &[f64]) -> Result<Vec<CollisionPair>, SceneError> {
        self.collisions_at_for(0, q)
    }

    /// Collision pairs with robot `robot` at configuration `q` and every
    /// other robot frozen at its current configuration (the scene state is
    /// not modified). Attached obstacles ride the evaluated poses.
    pub fn collisions_at_for(
        &self,
        robot: usize,
        q: &[f64],
    ) -> Result<Vec<CollisionPair>, SceneError> {
        self.collisions_at_impl(robot, q, true)
    }

    fn collisions_at_impl(
        &self,
        robot: usize,
        q: &[f64],
        honor_allowed_contacts: bool,
    ) -> Result<Vec<CollisionPair>, SceneError> {
        let mut poses = Vec::with_capacity(self.robots.len());
        for r in 0..self.robots.len() {
            poses.push(if r == robot {
                self.fk_for(r, q)?
            } else {
                self.link_poses_for(r)
            });
        }
        let routes = self.route_colliders();
        let (mut query, map) = self.obstacle_query();
        routes.extend_query(&mut query);
        let (attached, attached_map) = self.attached_query();
        let allowance = if honor_allowed_contacts {
            self.contact_allowance(&map, &attached_map, &routes)
        } else {
            // A cable's own end on the arm's base is never a collision.
            let mut allowance = botrail_collide::ContactAllowance::default();
            routes.allow_into(&mut allowance, map.len());
            allowance
        };
        let pairs = botrail_collide::check_scene(
            &self.robot_queries(&poses),
            &self.inter_acm,
            &query,
            &attached,
            &allowance,
        );
        Ok(Self::remap_obstacle_ids(pairs, &map, &attached_map))
    }

    /// True when `q` is valid for the first robot (legacy accessor; see
    /// [`Scene::is_state_valid_for`]).
    pub fn is_state_valid(&self, q: &[f64]) -> bool {
        self.is_state_valid_for(0, q)
    }

    /// True when `q` has the right DOF for robot `robot`, respects its
    /// position limits, and is collision-free — with every other robot as a
    /// collision body frozen at its current configuration. This is the
    /// validity predicate handed to planners. Only the pairs that involve
    /// this robot — its links, what it carries — count: another robot's
    /// held part resting against a stop is not this one's to resolve (and
    /// under physics a resting part sits a millimetre into what holds it).
    pub fn is_state_valid_for(&self, robot: usize, q: &[f64]) -> bool {
        let model = &self.robots[robot].model;
        if q.len() != model.dof() {
            return false;
        }
        let within = q
            .iter()
            .zip(model.actuated_joint_limits())
            .all(|(v, limits)| match limits {
                Some((lo, hi)) => *v >= lo - 1e-9 && *v <= hi + 1e-9,
                None => true,
            });
        if !within {
            return false;
        }
        let carried = self.carried_by(robot, None);
        let involves = |id: &ColliderId| match id {
            ColliderId::Link { robot: r, .. } => *r == robot,
            ColliderId::Obstacle(k) => carried.contains(k),
            ColliderId::Attached(_) | ColliderId::Route(_) => false,
        };
        match self.collisions_at_for(robot, q) {
            Ok(pairs) => !pairs.iter().any(|p| involves(&p.a) || involves(&p.b)),
            Err(_) => false,
        }
    }

    /// The obstacles attached to robot `robot` — on `links` when given,
    /// anywhere on it otherwise — by obstacle index.
    pub(crate) fn carried_by(&self, robot: usize, links: Option<&[usize]>) -> Vec<usize> {
        self.attachments
            .iter()
            .filter(|a| a.robot == robot && links.is_none_or(|l| l.contains(&a.link)))
            .filter_map(|a| self.obstacle_index(&a.object).ok())
            .collect()
    }

    /// [`Scene::is_state_valid_for`] for a motion of one arm: only the
    /// collision pairs that involve what the arm moves — its links and
    /// what they carry — count. The rest of the robot is frozen for this
    /// plan, and a static contact elsewhere (the other arm's held part
    /// resting where it was picked) is not this arm's to resolve; the
    /// scan tick still prices every meeting of the two arms. A group
    /// spanning the whole robot is the plain check.
    pub fn is_state_valid_for_group(
        &self,
        robot: usize,
        group: Option<&botrail_model::Group>,
        q: &[f64],
    ) -> bool {
        let model = &self.robots[robot].model;
        let Some(group) = group.filter(|g| g.joints.len() < model.dof()) else {
            return self.is_state_valid_for(robot, q);
        };
        if q.len() != model.dof() {
            return false;
        }
        let within = q
            .iter()
            .zip(model.actuated_joint_limits())
            .all(|(v, limits)| match limits {
                Some((lo, hi)) => *v >= lo - 1e-9 && *v <= hi + 1e-9,
                None => true,
            });
        if !within {
            return false;
        }
        let moving = self.link_subtree(robot, group.base);
        let carried = self.carried_by(robot, Some(&moving));
        let involves = |id: &ColliderId| match id {
            ColliderId::Link { robot: r, link } => *r == robot && moving.contains(link),
            ColliderId::Obstacle(k) => carried.contains(k),
            ColliderId::Attached(_) | ColliderId::Route(_) => false,
        };
        match self.collisions_at_for(robot, q) {
            Ok(pairs) => !pairs.iter().any(|p| involves(&p.a) || involves(&p.b)),
            Err(_) => false,
        }
    }

    /// [`Scene::is_state_valid_for`] with the allowed-contact exemptions
    /// suspended — every link-obstacle pair of this robot counts.
    /// Toolpath rapids use this: a cutter through the stock while *not*
    /// cutting is a crash, however allowed the pair is during feed. As
    /// there, only the pairs that involve this robot — its links, what it
    /// carries — count: a contact declared for another machine (its base
    /// on its stand, a platen on its tie bars) stands as it did before
    /// this arm moved, and is not its crash.
    pub fn is_state_valid_strict_for(&self, robot: usize, q: &[f64]) -> bool {
        let model = &self.robots[robot].model;
        if q.len() != model.dof() {
            return false;
        }
        let within = q
            .iter()
            .zip(model.actuated_joint_limits())
            .all(|(v, limits)| match limits {
                Some((lo, hi)) => *v >= lo - 1e-9 && *v <= hi + 1e-9,
                None => true,
            });
        if !within {
            return false;
        }
        let carried = self.carried_by(robot, None);
        let involves = |id: &ColliderId| match id {
            ColliderId::Link { robot: r, .. } => *r == robot,
            ColliderId::Obstacle(k) => carried.contains(k),
            ColliderId::Attached(_) | ColliderId::Route(_) => false,
        };
        match self.collisions_at_impl(robot, q, false) {
            Ok(pairs) => !pairs.iter().any(|p| involves(&p.a) || involves(&p.b)),
            Err(_) => false,
        }
    }

    /// Minimum robot-obstacle distance over every robot (0 when colliding);
    /// `None` without obstacles or collision geometry. Attached objects
    /// count as part of the robot side. Robot-robot clearance is not
    /// included.
    pub fn min_obstacle_distance(&self) -> Option<f64> {
        let poses = self.all_link_poses();
        let routes = self.route_colliders();
        let (mut query, map) = self.obstacle_query();
        routes.extend_query(&mut query);
        let (attached, attached_map) = self.attached_query();
        botrail_collide::min_robot_obstacle_distance(
            &self.robot_queries(&poses),
            &query,
            &attached,
            &self.contact_allowance(&map, &attached_map, &routes),
        )
    }

    /// [`Scene::min_obstacle_distance`] against only the environment
    /// obstacles `to` names — each an obstacle's name or a group it sits
    /// in (`guard` stands for every `guard/...`; see [`names_match`]). The
    /// robot side is unchanged: the links and the objects they carry.
    /// `None` when nothing `to` names is enabled with collision geometry.
    pub fn min_obstacle_distance_to(&self, to: &[String]) -> Option<f64> {
        let poses = self.all_link_poses();
        let (query, map) = self.obstacle_query();
        let (query, map): (Vec<_>, Vec<_>) = query
            .into_iter()
            .zip(map)
            .filter(|(_, i)| names_match(to, &self.obstacles[*i].name))
            .unzip();
        let (attached, attached_map) = self.attached_query();
        botrail_collide::min_robot_obstacle_distance(
            &self.robot_queries(&poses),
            &query,
            &attached,
            &self.contact_allowance(&map, &attached_map, &self.route_colliders()),
        )
    }

    /// The entries of `to` that name no obstacle in the scene, neither
    /// one by its name nor a group of them — a typo, reported rather than
    /// measured as nothing.
    pub fn unmatched_obstacle_names(&self, to: &[String]) -> Vec<String> {
        to.iter()
            .filter(|entry| {
                !self
                    .obstacles
                    .iter()
                    .any(|o| names_match(std::slice::from_ref(*entry), &o.name))
            })
            .cloned()
            .collect()
    }

    /// The first robot's intra-robot ACM (legacy accessor).
    pub fn acm(&self) -> &Acm {
        self.robots[0].acm()
    }

    // --------------------------------------------------------------- groups

    /// Resolves a `group=` argument on robot `robot` to an index into its
    /// [`botrail_model::RobotModel::groups`]. Named, it must exist. Unnamed:
    /// the sole group when the robot has one; else the most specific
    /// group `link` hangs off when a link is given (the arm a hand belongs
    /// to); else `Ok(None)` — the whole robot — while the groups are merely
    /// derived, and an error naming the groups once they are declared (the
    /// author has said the robot has arms; which one is not a guess).
    pub fn resolve_group(
        &self,
        robot: usize,
        group: Option<&str>,
        link: Option<usize>,
    ) -> Result<Option<usize>, SceneError> {
        let model = &self.robots[robot].model;
        if let Some(name) = group {
            return model
                .group_index(name)
                .map(Some)
                .ok_or_else(|| SceneError::UnknownGroup(name.to_string()));
        }
        let groups = model.groups();
        if groups.len() == 1 {
            return Ok(Some(0));
        }
        if let Some(link) = link {
            if let Some(g) = model.group_for_link(link) {
                return Ok(Some(g));
            }
        }
        if model.groups_are_derived() {
            return Ok(None);
        }
        Err(SceneError::AmbiguousGroup(format!(
            "robot `{}` has several groups ({:?}); pass `group=` to say which arm",
            self.robots[robot].name,
            groups.iter().map(|g| g.name.as_str()).collect::<Vec<_>>()
        )))
    }

    /// The link a group's motions place: the group's tip, or the robot's
    /// default TCP for the whole robot (`None`).
    pub fn group_tip(&self, robot: usize, group: Option<usize>) -> usize {
        let model = &self.robots[robot].model;
        group
            .and_then(|g| model.groups().into_iter().nth(g))
            .map(|g| g.tip)
            .unwrap_or_else(|| model.default_tcp_link())
    }

    /// The IK joint mask of a group (`None` for the whole robot).
    pub fn group_joint_mask(&self, robot: usize, group: Option<usize>) -> Option<Vec<bool>> {
        let model = &self.robots[robot].model;
        group
            .and_then(|g| model.groups().into_iter().nth(g))
            .map(|g| motion::group_mask(model.dof(), &g))
    }

    /// Plans a collision-free joint path for `robot` from `start` to
    /// `goal` inside `group` (see [`motion::plan_joint_path`]); every other
    /// robot is a frozen collision body.
    pub fn plan_joint_path_for(
        &self,
        robot: usize,
        group: Option<usize>,
        start: &[f64],
        goal: &[f64],
        options: &botrail_plan::PlanOptions,
    ) -> Result<Vec<Vec<f64>>, botrail_plan::PlanError> {
        let group = group.and_then(|g| self.robots[robot].model.groups().into_iter().nth(g));
        let mut none = |_: &[f64]| true;
        motion::plan_joint_path(self, robot, group.as_ref(), start, goal, &mut none, options)
    }

    // -------------------------------------------------------------- motions

    pub fn motions(&self) -> &[Motion] {
        &self.motions
    }

    fn motion_index(&self, name: &str) -> Result<usize, MotionError> {
        self.motions
            .iter()
            .position(|m| m.name == name)
            .ok_or_else(|| MotionError::UnknownMotion(name.to_string()))
    }

    /// Appends a segment to `motion` (a first-robot motion), creating the
    /// motion if needed (legacy accessor; see [`Scene::add_segment_for`]).
    pub fn add_segment(&mut self, motion: &str, segment: Segment) -> Result<(), MotionError> {
        self.add_segment_for(0, motion, segment)
    }

    /// Appends a segment to `motion`, creating the motion (owned by robot
    /// `robot`) if needed. An existing motion keeps its owner; the goal DOF
    /// is checked against the owner.
    pub fn add_segment_for(
        &mut self,
        robot: usize,
        motion: &str,
        segment: Segment,
    ) -> Result<(), MotionError> {
        self.add_segment_in_group(robot, None, motion, segment)
    }

    /// [`Scene::add_segment_for`] naming the planning group a new motion
    /// drives (`None` leaves it to the robot — see
    /// [`motion::Motion::group`]). An existing motion keeps its group.
    pub fn add_segment_in_group(
        &mut self,
        robot: usize,
        group: Option<&str>,
        motion: &str,
        segment: Segment,
    ) -> Result<(), MotionError> {
        let group = match group {
            Some(name) => Some(
                self.robots[robot]
                    .model
                    .group_index(name)
                    .ok_or_else(|| MotionError::UnknownGroup(name.to_string()))?,
            ),
            None => None,
        };
        let owner = self
            .motion_index(motion)
            .map(|i| self.motions[i].robot)
            .unwrap_or(robot);
        let dof = self.robots[owner].model.dof();
        if segment.goal_positions.len() != dof {
            return Err(MotionError::WrongDof {
                index: self
                    .motion_index(motion)
                    .map(|i| self.motions[i].segments.len())
                    .unwrap_or(0),
                expected: dof,
                got: segment.goal_positions.len(),
            });
        }
        let index = match self.motion_index(motion) {
            Ok(i) => i,
            Err(_) => {
                self.motions.push(Motion {
                    name: motion.to_string(),
                    robot: owner,
                    group,
                    segments: Vec::new(),
                });
                self.motions.len() - 1
            }
        };
        self.motions[index].segments.push(segment);
        Ok(())
    }

    pub fn remove_segment(&mut self, motion: &str, segment: usize) -> Result<(), MotionError> {
        let index = self.motion_index(motion)?;
        if segment >= self.motions[index].segments.len() {
            return Err(MotionError::BadSegmentIndex(segment));
        }
        self.motions[index].segments.remove(segment);
        Ok(())
    }

    /// Removes every segment (the motion itself stays listed).
    pub fn clear_motion(&mut self, motion: &str) -> Result<(), MotionError> {
        let index = self.motion_index(motion)?;
        self.motions[index].segments.clear();
        Ok(())
    }

    /// Removes the motion itself, name and all — what [`Scene::clear_motion`]
    /// leaves behind still shows in the motion list, the project, the
    /// generated script and the hand-over set. A sequence that starts it
    /// keeps its authored reference and stops validating (`unknown motion`)
    /// until a motion of that name comes back: the same as a frame that went
    /// missing ([`Scene::remove_frame`]), and the same finding a cleared
    /// motion already gets (`has no segments`).
    pub fn remove_motion(&mut self, motion: &str) -> Result<(), MotionError> {
        let index = self.motion_index(motion)?;
        self.motions.remove(index);
        Ok(())
    }

    pub fn set_motions(&mut self, motions: Vec<Motion>) {
        self.motions = motions;
    }

    /// Removes a named frame. Toolpaths that reference it keep their
    /// authored reference and simply fail to resolve until it comes back
    /// (the same as loading a project whose frame is missing).
    pub fn remove_frame(&mut self, name: &str) -> Result<(), SceneError> {
        let before = self.frames.len();
        self.frames.retain(|f| f.name != name);
        if self.frames.len() == before {
            return Err(SceneError::UnknownFrame(name.to_string()));
        }
        Ok(())
    }

    pub fn set_frames(&mut self, frames: Vec<Frame>) {
        self.frames = frames;
    }

    /// Plans all segments of `motion` from the current configuration.
    pub fn plan_motion(
        &self,
        name: &str,
        plan_options: &botrail_plan::PlanOptions,
        limits: &botrail_traj::Limits,
    ) -> Result<PlannedMotion, MotionError> {
        let index = self.motion_index(name)?;
        motion::plan_motion(self, &self.motions[index], plan_options, limits)
    }

    // ----------------------------------------------------------- toolpaths

    pub fn toolpaths(&self) -> &[toolpath::Toolpath] {
        &self.toolpaths
    }

    pub fn toolpath(&self, name: &str) -> Option<&toolpath::Toolpath> {
        self.toolpaths.iter().find(|t| t.name == name)
    }

    fn toolpath_index(&self, name: &str) -> Result<usize, toolpath::ToolpathError> {
        self.toolpaths
            .iter()
            .position(|t| t.name == name)
            .ok_or_else(|| toolpath::ToolpathError::UnknownToolpath(name.to_string()))
    }

    /// Adds or replaces a toolpath (keyed by name). Any diagnosis marks
    /// on a path of that name are dropped: they described the old path.
    pub fn add_toolpath(&mut self, tp: toolpath::Toolpath) {
        self.toolpath_marks.retain(|(n, _)| *n != tp.name);
        match self.toolpaths.iter_mut().find(|t| t.name == tp.name) {
            Some(existing) => *existing = tp,
            None => self.toolpaths.push(tp),
        }
    }

    pub fn remove_toolpath(&mut self, name: &str) -> bool {
        self.toolpath_marks.retain(|(n, _)| n != name);
        let before = self.toolpaths.len();
        self.toolpaths.retain(|t| t.name != name);
        self.toolpaths.len() != before
    }

    pub fn set_toolpaths(&mut self, toolpaths: Vec<toolpath::Toolpath>) {
        self.toolpath_marks.clear();
        self.toolpaths = toolpaths;
    }

    // -------------------------------------------------------- NC machines

    pub fn nc_machines(&self) -> &[nc::NcMachine] {
        &self.nc_machines
    }

    /// The control of the machine whose axes are robot `robot`.
    pub fn nc_machine(&self, robot: &str) -> Option<&nc::NcMachine> {
        self.nc_machines.iter().find(|m| m.robot == robot)
    }

    /// Whether robot `robot` is a machine tool's axes rather than an arm:
    /// it then has no controller box of its own, no reach to draw and no
    /// robot program to export.
    pub fn is_nc_machine(&self, robot: usize) -> bool {
        let name = &self.robots[robot].name;
        self.nc_machines.iter().any(|m| &m.robot == name)
    }

    /// Whether robot `robot` is the mechanism of a machine rather than an
    /// arm: a machine tool's axes, or a mechanism that stands inside a
    /// group pinned as a machine (a part of category `machine.*` or
    /// `machine_tool.*` — a die casting machine's platen, ejector and
    /// plunger, under `<machine>/axes`). It then has no controller box of
    /// its own, no reach to draw and no line of its own on the bill, and
    /// is driven by whichever host runs the machine's program.
    pub fn is_machine_mechanism(&self, robot: usize) -> bool {
        self.is_machine_mechanism_named(&self.robots[robot].name)
    }

    /// [`Scene::is_machine_mechanism`] by the robot's name.
    pub fn is_machine_mechanism_named(&self, name: &str) -> bool {
        if self.nc_machines.iter().any(|m| m.robot == name) {
            return true;
        }
        self.parts.iter().any(|entry| {
            entry.kind == part::PartTargetKind::Group
                && name_under(name, &entry.target)
                && entry
                    .part
                    .category
                    .as_deref()
                    .is_some_and(|c| c.starts_with("machine.") || c.starts_with("machine_tool."))
        })
    }

    fn nc_machine_mut(&mut self, robot: &str) -> Result<&mut nc::NcMachine, nc::NcError> {
        self.nc_machines
            .iter_mut()
            .find(|m| m.robot == robot)
            .ok_or_else(|| nc::NcError::Machine(format!("`{robot}` is not an NC machine")))
    }

    /// Declares (or replaces) the control of a machine tool. Its three
    /// axes must be prismatic joints of the robot with travel limits.
    pub fn define_nc_machine(&mut self, machine: nc::NcMachine) -> Result<(), nc::NcError> {
        self.nc_axes(&machine)?;
        self.nc_changer(&machine)?;
        match self
            .nc_machines
            .iter_mut()
            .find(|m| m.robot == machine.robot)
        {
            Some(existing) => *existing = machine,
            None => self.nc_machines.push(machine),
        }
        Ok(())
    }

    pub fn remove_nc_machine(&mut self, robot: &str) -> bool {
        let before = self.nc_machines.len();
        self.nc_machines.retain(|m| m.robot != robot);
        self.nc_machines.len() != before
    }

    pub fn set_nc_machines(&mut self, machines: Vec<nc::NcMachine>) {
        self.nc_machines = machines;
    }

    /// Enters a work offset in a machine's table — `name` is `G54`…`G59`
    /// or `G154 P<n>`, `xyz` the machine coordinates of the work zero (m)
    /// — or clears it with `None`.
    pub fn set_work_offset(
        &mut self,
        machine: &str,
        name: &str,
        xyz: Option<[f64; 3]>,
    ) -> Result<(), nc::NcError> {
        let name = nc::work_offset_name(name)?;
        let machine = self.nc_machine_mut(machine)?;
        match xyz {
            Some(xyz) => machine.work_offsets.insert(name, xyz),
            None => machine.work_offsets.remove(&name),
        };
        Ok(())
    }

    /// Enters a tool in a machine's tool table, or clears it with `None`.
    pub fn set_nc_tool(
        &mut self,
        machine: &str,
        number: u32,
        tool: Option<nc::NcTool>,
    ) -> Result<(), nc::NcError> {
        if let Some(body) = tool.as_ref().and_then(|t| t.body.as_ref()) {
            body.validate()
                .map_err(|why| nc::NcError::Machine(format!("tool {number}: {why}")))?;
        }
        let machine = self.nc_machine_mut(machine)?;
        match tool {
            Some(tool) => machine.tools.insert(number, tool),
            None => machine.tools.remove(&number),
        };
        Ok(())
    }

    /// Enters an M code in a machine's table — a function that is the
    /// machine's to carry out (a door, a vise, a relay), with what it does
    /// in words — or clears it with `None`. The control then stops at it
    /// and waits instead of refusing it.
    pub fn set_nc_m_code(
        &mut self,
        machine: &str,
        code: u32,
        what: Option<String>,
    ) -> Result<(), nc::NcError> {
        if nc::CONTROL_M_CODES.contains(&code) {
            return Err(nc::NcError::Machine(format!(
                "M{code} is the control's own — it cannot be a machine function"
            )));
        }
        let machine = self.nc_machine_mut(machine)?;
        match what {
            Some(what) => machine.m_codes.insert(code, what),
            None => machine.m_codes.remove(&code),
        };
        Ok(())
    }

    pub fn nc_programs(&self) -> &[nc::NcProgram] {
        &self.nc_programs
    }

    pub fn nc_program(&self, name: &str) -> Option<&nc::NcProgram> {
        self.nc_programs.iter().find(|p| p.name == name)
    }

    /// Adds or replaces a part program (keyed by name).
    pub fn add_nc_program(&mut self, program: nc::NcProgram) {
        match self.nc_programs.iter_mut().find(|p| p.name == program.name) {
            Some(existing) => *existing = program,
            None => self.nc_programs.push(program),
        }
    }

    pub fn remove_nc_program(&mut self, name: &str) -> bool {
        let before = self.nc_programs.len();
        self.nc_programs.retain(|p| p.name != name);
        self.nc_programs.len() != before
    }

    pub fn set_nc_programs(&mut self, programs: Vec<nc::NcProgram>) {
        self.nc_programs = programs;
    }

    /// A machine's axes resolved against its robot: the robot's index, the
    /// position in its joint vector of X, Y and Z, and the travels and
    /// rates the interpreter and the timing read.
    pub fn nc_axes(
        &self,
        machine: &nc::NcMachine,
    ) -> Result<(usize, [usize; 3], nc::NcAxes), nc::NcError> {
        let fail = |message: String| nc::NcError::Machine(message);
        let robot = self
            .robot_index(&machine.robot)
            .ok_or_else(|| fail(format!("unknown robot `{}`", machine.robot)))?;
        let model = &self.robots[robot].model;
        let mut index = [0usize; 3];
        let (mut lower, mut upper, mut rapid) = ([0.0; 3], [0.0; 3], [0.0; 3]);
        for (i, name) in machine.axes.iter().enumerate() {
            let axis = ['X', 'Y', 'Z'][i];
            let joint = model
                .joint_index(name)
                .map(|ji| &model.joints[ji])
                .ok_or_else(|| {
                    fail(format!(
                        "`{}` has no joint `{name}` for its {axis} axis",
                        machine.robot
                    ))
                })?;
            let (Some(q), Some(limits)) = (joint.q_index, joint.limits) else {
                return Err(fail(format!(
                    "joint `{name}` of `{}` cannot be the {axis} axis: an axis is a driven joint with travel limits",
                    machine.robot
                )));
            };
            if joint.joint_type != botrail_model::JointType::Prismatic || limits.velocity <= 0.0 {
                return Err(fail(format!(
                    "joint `{name}` of `{}` cannot be the {axis} axis: an axis is a prismatic joint with a rapid rate (its velocity limit)",
                    machine.robot
                )));
            }
            index[i] = q;
            (lower[i], upper[i], rapid[i]) = (limits.lower, limits.upper, limits.velocity);
        }
        if index[0] == index[1] || index[1] == index[2] || index[0] == index[2] {
            return Err(fail(format!(
                "`{}` names one joint for two axes",
                machine.robot
            )));
        }
        if machine.max_feed <= 0.0
            || machine.acceleration.iter().any(|a| *a <= 0.0)
            || machine.junction_deviation <= 0.0
            || machine.tool_change_s < 0.0
        {
            return Err(fail(format!(
                "`{}`: feed, accelerations and junction deviation must be positive",
                machine.robot
            )));
        }
        Ok((
            robot,
            index,
            nc::NcAxes {
                lower,
                upper,
                rapid,
                acceleration: machine.acceleration,
                max_feed: machine.max_feed,
                junction_deviation: machine.junction_deviation,
                tool_change_s: machine.tool_change_s,
                spindle_max_rpm: machine.spindle_max_rpm,
            },
        ))
    }

    /// A machine's tool changer resolved against its robot's joints: the
    /// columns of the shuttle and the carousel in the joint vector, and
    /// the shuttle's values at rest and at the spindle. `None` for a
    /// machine that declares no changer.
    pub fn nc_changer(
        &self,
        machine: &nc::NcMachine,
    ) -> Result<Option<(usize, usize, [f64; 2])>, nc::NcError> {
        let Some(changer) = &machine.changer else {
            return Ok(None);
        };
        let fail = |message: String| nc::NcError::Machine(message);
        let robot = self
            .robot_index(&machine.robot)
            .ok_or_else(|| fail(format!("unknown robot `{}`", machine.robot)))?;
        let model = &self.robots[robot].model;
        let joint = |name: &str, part: &str| {
            model
                .joint_index(name)
                .map(|ji| &model.joints[ji])
                .ok_or_else(|| {
                    fail(format!(
                        "`{}` has no joint `{name}` for its tool changer's {part}",
                        machine.robot
                    ))
                })
        };
        let shuttle = joint(&changer.shuttle, "shuttle")?;
        let (Some(s), Some(limits), botrail_model::JointType::Prismatic) =
            (shuttle.q_index, shuttle.limits, shuttle.joint_type)
        else {
            return Err(fail(format!(
                "joint `{}` of `{}` cannot be the tool changer's shuttle: a shuttle is a prismatic joint whose limits are its rest and the spindle",
                changer.shuttle, machine.robot
            )));
        };
        // A carousel goes the short way round to each pocket, turn upon
        // turn: a joint with stops would run into them.
        let carousel = joint(&changer.carousel, "carousel")?;
        let (Some(c), botrail_model::JointType::Continuous) =
            (carousel.q_index, carousel.joint_type)
        else {
            return Err(fail(format!(
                "joint `{}` of `{}` cannot be the tool changer's carousel: a carousel is a joint that turns freely (a continuous joint)",
                changer.carousel, machine.robot
            )));
        };
        if changer.pockets < 2 {
            return Err(fail(format!(
                "`{}`: a tool changer's carousel has at least two pockets",
                machine.robot
            )));
        }
        if s == c
            || machine
                .axes
                .iter()
                .any(|a| *a == changer.shuttle || *a == changer.carousel)
        {
            return Err(fail(format!(
                "`{}` names one joint for two parts of its control",
                machine.robot
            )));
        }
        Ok(Some((s, c, [limits.lower, limits.upper])))
    }

    /// A program read whole by its machine's control, untimed: the moves
    /// in machine coordinates, the axes resolved against the robot, the
    /// robot's joint vector the reading started from.
    #[allow(clippy::type_complexity)]
    fn read_nc_program(
        &self,
        machine: &str,
        program: &str,
        start: Option<&[f64]>,
        block: Option<usize>,
    ) -> Result<(nc::NcPlan, usize, [usize; 3], nc::NcAxes, Vec<f64>), nc::NcError> {
        let control = self
            .nc_machine(machine)
            .ok_or_else(|| nc::NcError::Machine(format!("`{machine}` is not an NC machine")))?;
        let text = &self
            .nc_program(program)
            .ok_or_else(|| nc::NcError::Machine(format!("unknown NC program `{program}`")))?
            .text;
        let (robot, index, axes) = self.nc_axes(control)?;
        let q0: Vec<f64> = match start {
            Some(q) => q.to_vec(),
            None => self.robots[robot].joint_positions.clone(),
        };
        let from = [q0[index[0]], q0[index[1]], q0[index[2]]];
        let plan = nc::interpret(
            text,
            &axes,
            &control.work_offsets,
            &control.tools,
            &control.m_codes,
            from,
            &nc::NcOptions {
                block,
                ..nc::NcOptions::default()
            },
        )?;
        Ok((plan, robot, index, axes, q0))
    }

    /// The blocks of part program `program` on machine `machine`: what its
    /// control runs on its own, in order, and the machine function each
    /// stops at (see [`nc::outline`]). Read from the robot's joints
    /// standing at `start` (the scene's own when `None`).
    pub fn nc_outline(
        &self,
        machine: &str,
        program: &str,
        start: Option<&[f64]>,
    ) -> Result<Vec<nc::NcBlock>, nc::NcError> {
        let (plan, _, index, _, q0) = self.read_nc_program(machine, program, start, None)?;
        let from = [q0[index[0]], q0[index[1]], q0[index[2]]];
        Ok(nc::outline(&plan, from))
    }

    /// Reads part program `program` as machine `machine`'s control would
    /// run it, from the robot's joints standing at `start` (the scene's
    /// own when `None`), and times it. Nothing in the scene moves.
    ///
    /// `block` reads one block of it — what the control runs between two
    /// machine functions, from where the axes stand; `None` reads the
    /// program whole, its machine functions as events that take no time
    /// (a dry run: nothing answers them here).
    pub fn plan_nc_program(
        &self,
        machine: &str,
        program: &str,
        start: Option<&[f64]>,
        block: Option<usize>,
    ) -> Result<nc::PlannedProgram, nc::NcError> {
        let (plan, robot, index, axes, q0) =
            self.read_nc_program(machine, program, start, block)?;
        let from = [q0[index[0]], q0[index[1]], q0[index[2]]];
        let run = nc::time_plan(&plan, &axes, from);
        // The axes' three columns, spread over the robot's joint vector;
        // whatever else the robot has stands where it stood.
        let spread = |row: &[f64], rest: &[f64]| {
            let mut q = rest.to_vec();
            for i in 0..3 {
                q[index[i]] = row[i];
            }
            q
        };
        let still = vec![0.0; q0.len()];
        let mut trajectory = botrail_traj::JointTrajectory {
            times: run.trajectory.times.clone(),
            positions: run
                .trajectory
                .positions
                .iter()
                .map(|p| spread(p, &q0))
                .collect(),
            velocities: run
                .trajectory
                .velocities
                .iter()
                .map(|v| spread(v, &still))
                .collect(),
        };
        // … but a tool changer, which the control works at each tool change.
        if let Some(control) = self.nc_machine(machine) {
            if let (Some(changer), Some((shuttle, carousel, reach))) =
                (&control.changer, self.nc_changer(control)?)
            {
                nc::work_changer(
                    &mut trajectory,
                    &run.changes,
                    changer,
                    shuttle,
                    carousel,
                    reach,
                );
            }
        }
        Ok(nc::PlannedProgram {
            robot,
            run,
            trajectory,
            ends: plan.ends,
        })
    }

    /// A program run on its machine as a timeline of its own — the dry
    /// run a setup is proven with before anything else in the cell moves.
    /// The axes run from where they stand (or from `start`); `riders` —
    /// the fixture, the stock: what is clamped to the link `carrier` — go
    /// with that link from where they stand now; every other robot holds
    /// still. The machine's track names the run after the program, as a
    /// bake's does, so the passes that read a bake read this.
    pub fn nc_dry_run(
        &self,
        machine: &str,
        program: &str,
        carrier: &str,
        riders: &[String],
        start: Option<&[f64]>,
    ) -> Result<rollout::SequenceTimeline, nc::NcError> {
        let planned = self.plan_nc_program(machine, program, start, None)?;
        let fail = |message: String| nc::NcError::Machine(message);
        let model = &self.robots[planned.robot].model;
        let link = model
            .link_index(carrier)
            .ok_or_else(|| fail(format!("`{machine}` has no link `{carrier}`")))?;
        // Where the carrier stands now is what the riders are clamped to.
        let now = self
            .fk_for(planned.robot, &self.robots[planned.robot].joint_positions)
            .map_err(|e| fail(e.to_string()))?[link];
        let mut timeline =
            self.timeline_from_trajectory(planned.robot, &planned.trajectory, program);
        for rider in riders {
            let obstacle = self
                .obstacles
                .iter()
                .find(|o| &o.name == rider)
                .ok_or_else(|| fail(format!("unknown obstacle `{rider}`")))?;
            timeline.objects.push(rollout::ObjectTrack {
                name: rider.clone(),
                spans: vec![rollout::TrackSpan::Follow {
                    t0: 0.0,
                    t1: timeline.duration,
                    robot: planned.robot,
                    link,
                    offset: now.inverse() * obstacle.pose,
                }],
            });
        }
        Ok(timeline)
    }

    /// The marks the last check left on toolpath `name`, if any.
    pub fn toolpath_marks(&self, name: &str) -> &[PathMark] {
        self.toolpath_marks
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, m)| m.as_slice())
            .unwrap_or(&[])
    }

    /// Records a face diagnosis on toolpath `name` — what a `check_*`
    /// found, as points to draw — replacing any earlier one. An empty
    /// list clears the marks (a clean check leaves a clean path). Errors
    /// on an unknown toolpath.
    pub fn set_toolpath_marks(
        &mut self,
        name: &str,
        marks: Vec<PathMark>,
    ) -> Result<(), toolpath::ToolpathError> {
        self.toolpath_index(name)?;
        self.toolpath_marks.retain(|(n, _)| n != name);
        if !marks.is_empty() {
            self.toolpath_marks.push((name.to_string(), marks));
        }
        Ok(())
    }

    /// Bakes toolpath `name` for robot `robot` into one continuous
    /// trajectory (commanded feed held wherever joint limits allow). `tcp`
    /// selects the tool link; `None` uses the model's declared TCP.
    pub fn plan_toolpath(
        &self,
        name: &str,
        robot: usize,
        tcp: Option<usize>,
        options: &toolpath::ToolpathOptions,
    ) -> Result<toolpath::PlannedToolpath, toolpath::ToolpathError> {
        let index = self.toolpath_index(name)?;
        let tcp = tcp.unwrap_or_else(|| self.robots[robot].model.default_tcp_link());
        let limits = motion::traj_limits(&self.robots[robot].model);
        toolpath::plan_toolpath(self, &self.toolpaths[index], robot, tcp, &limits, options)
    }

    /// Attempts every sample of toolpath `name` and reports all failures
    /// (reach / branch jump / collision) without aborting — the pre-teach
    /// face diagnosis.
    pub fn check_toolpath(
        &self,
        name: &str,
        robot: usize,
        tcp: Option<usize>,
        options: &toolpath::ToolpathOptions,
    ) -> Result<toolpath::ToolpathReport, toolpath::ToolpathError> {
        let index = self.toolpath_index(name)?;
        let tcp = tcp.unwrap_or_else(|| self.robots[robot].model.default_tcp_link());
        toolpath::check_toolpath(self, &self.toolpaths[index], robot, tcp, options)
    }

    /// Checks toolpath `name` as a spray program against obstacle
    /// `target`: standoff and incidence at every feed sample, judged
    /// against `limits`. Geometry only — no robot involved.
    pub fn check_paint(
        &self,
        name: &str,
        target: &str,
        limits: &coat::PaintLimits,
        options: &toolpath::ToolpathOptions,
    ) -> Result<coat::PaintReport, coat::CoatError> {
        let index = self.toolpath_index(name)?;
        coat::check_paint(self, &self.toolpaths[index], target, limits, options)
    }

    /// Wraps a single-robot trajectory as a [`rollout::SequenceTimeline`]
    /// so the existing consumers — playback, USD export, clearance re-scan
    /// — accept it without a sequence. Other robots hold their current
    /// configuration; objects are all static. Script export is not the
    /// audience (the timeline carries no planned moves).
    pub fn timeline_from_trajectory(
        &self,
        robot: usize,
        trajectory: &botrail_traj::JointTrajectory,
        label: &str,
    ) -> rollout::SequenceTimeline {
        let duration = trajectory.duration();
        let robots = self
            .robots
            .iter()
            .enumerate()
            .map(|(i, r)| rollout::RobotTrack {
                name: r.name.clone(),
                trajectory: if i == robot {
                    trajectory.clone()
                } else {
                    botrail_traj::JointTrajectory {
                        times: vec![0.0],
                        positions: vec![r.joint_positions().to_vec()],
                        velocities: vec![vec![0.0; r.model.dof()]],
                    }
                },
                moves: if i == robot {
                    vec![rollout::StepSpan {
                        name: label.to_string(),
                        start: 0.0,
                        end: duration,
                        sequence: String::new(),
                        step: 0,
                        group: None,
                    }]
                } else {
                    Vec::new()
                },
                planned: Vec::new(),
                base: None,
                footfalls: Vec::new(),
                sway: Vec::new(),
                pitch: Vec::new(),
                rise: Vec::new(),
                locomotion: Vec::new(),
            })
            .collect();
        rollout::SequenceTimeline {
            duration,
            sequences: Vec::new(),
            scenario: None,
            physics: None,
            physics_scope: None,
            contacts: Vec::new(),
            cloths: Vec::new(),
            ropes: Vec::new(),
            readings: None,
            grasps: Vec::new(),
            robots,
            objects: Vec::new(),
            vehicles: Vec::new(),
            signals: Vec::new(),
            words: Vec::new(),
            step_spans: Vec::new(),
            branches: Vec::new(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Translation3, UnitQuaternion, Vector3};

    fn sample_scene() -> Scene {
        let urdf = r#"
        <robot name="r">
          <link name="a">
            <visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>
          </link>
          <link name="b">
            <visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual>
          </link>
          <joint name="j" type="revolute">
            <parent link="a"/><child link="b"/>
            <origin xyz="0 0 0.5"/>
            <axis xyz="0 0 1"/>
            <limit lower="-1" upper="1" effort="1" velocity="1"/>
          </joint>
        </robot>"#;
        Scene::new(Arc::new(
            botrail_model::RobotModel::from_urdf_str(urdf).unwrap(),
        ))
    }

    fn iso(x: f64, y: f64, z: f64) -> Isometry3<f64> {
        Isometry3::from_parts(Translation3::new(x, y, z), UnitQuaternion::identity())
    }

    #[test]
    fn starts_at_neutral_and_validates_dof() {
        let mut scene = sample_scene();
        assert_eq!(scene.joint_positions(), &[0.0]);
        assert!(scene.set_joint_positions(vec![0.5]).is_ok());
        assert!(matches!(
            scene.set_joint_positions(vec![0.1, 0.2]),
            Err(SceneError::WrongDof { .. })
        ));
    }

    #[test]
    fn link_poses_follow_configuration() {
        let scene = sample_scene();
        let poses = scene.link_poses();
        assert!((poses[1].translation.z - 0.5).abs() < 1e-12);
    }

    #[test]
    fn obstacle_lifecycle_and_collisions() {
        let mut scene = sample_scene();
        assert!(scene.check_collisions().is_empty());
        assert_eq!(scene.min_obstacle_distance(), None);

        // Box far away: no collision, positive distance.
        let name = scene
            .add_obstacle(
                "table",
                Geometry::Box {
                    size: Vector3::new(0.2, 0.2, 0.2),
                },
                iso(1.0, 0.0, 0.0),
            )
            .unwrap();
        assert_eq!(name, "table");
        assert!(scene.check_collisions().is_empty());
        let d = scene.min_obstacle_distance().unwrap();
        assert!((d - 0.85).abs() < 1e-9, "d = {d}");

        // Move it onto link b (at z = 0.5): collision, distance 0.
        scene
            .set_obstacle_pose("table", iso(0.0, 0.0, 0.5))
            .unwrap();
        let pairs = scene.check_collisions();
        assert_eq!(pairs.len(), 1);
        assert_eq!(scene.min_obstacle_distance(), Some(0.0));

        scene.remove_obstacle("table").unwrap();
        assert!(scene.check_collisions().is_empty());
        assert!(matches!(
            scene.remove_obstacle("table"),
            Err(SceneError::UnknownObstacle(_))
        ));
    }

    #[test]
    fn base_pose_shifts_links_collisions_and_ik() {
        let mut scene = sample_scene();
        // Obstacle sitting on link b's identity-base location (z = 0.5).
        scene
            .add_obstacle(
                "blocker",
                Geometry::Box {
                    size: Vector3::new(0.2, 0.2, 0.2),
                },
                iso(0.0, 0.0, 0.5),
            )
            .unwrap();
        assert_eq!(scene.check_collisions().len(), 1);

        // Moving the base a meter away clears the collision and shifts
        // every link pose by the base transform.
        scene.set_robot_base_pose(iso(1.0, 0.0, 0.0));
        assert!(scene.check_collisions().is_empty());
        let poses = scene.link_poses();
        assert!((poses[0].translation.x - 1.0).abs() < 1e-12);
        assert!((poses[1].translation.x - 1.0).abs() < 1e-12);
        assert!((poses[1].translation.z - 0.5).abs() < 1e-12);

        // World-frame IK: a target expressed in the world frame lands on
        // the same configuration the identity-base solve finds for the
        // base-local target.
        let world_target = scene.robot_base_pose() * iso(0.0, 0.0, 0.5);
        let ik = scene
            .solve_ik_world(1, &world_target, &[0.3], &botrail_kin::IkOptions::default())
            .unwrap();
        assert!(ik.converged);
    }

    #[test]
    fn disabled_obstacles_are_skipped_and_ids_stay_stable() {
        let mut scene = sample_scene();
        // Two boxes on link b (z = 0.5): both collide when enabled.
        scene
            .add_obstacle(
                "first",
                Geometry::Box {
                    size: Vector3::new(0.2, 0.2, 0.2),
                },
                iso(0.0, 0.0, 0.5),
            )
            .unwrap();
        scene
            .add_obstacle(
                "second",
                Geometry::Box {
                    size: Vector3::new(0.2, 0.2, 0.2),
                },
                iso(0.0, 0.0, 0.5),
            )
            .unwrap();
        assert_eq!(scene.check_collisions().len(), 2);

        // Disabling the FIRST must not shift the second's reported id.
        scene.set_obstacle_enabled("first", false).unwrap();
        let pairs = scene.check_collisions();
        assert_eq!(pairs.len(), 1);
        let ColliderId::Obstacle(k) = pairs[0].b else {
            panic!("expected obstacle id");
        };
        assert_eq!(scene.obstacles()[k].name, "second");

        // Disabled obstacles also drop out of planning validity.
        scene.set_obstacle_enabled("second", false).unwrap();
        assert!(scene.check_collisions().is_empty());
        assert_eq!(scene.min_obstacle_distance(), None);
    }

    #[test]
    fn attach_captures_grasp_and_follows_joints() {
        let mut scene = sample_scene();
        scene
            .add_obstacle(
                "box",
                Geometry::Box {
                    size: Vector3::new(0.04, 0.04, 0.04),
                },
                iso(0.1, 0.0, 0.5),
            )
            .unwrap();
        // link=None defaults to the TCP link (deepest leaf = "b").
        scene.attach_obstacle("box", None, None).unwrap();
        let att = scene.attachment("box").unwrap();
        assert_eq!(att.link, 1);
        assert_eq!(att.touch_links, vec![1]);
        assert!((att.grasp.translation.vector - Vector3::new(0.1, 0.0, 0.0)).norm() < 1e-12);

        // Rotating the joint (about z at b's origin) carries the box along.
        scene.set_joint_positions(vec![0.7]).unwrap();
        let pose = scene.obstacles()[0].pose;
        let expected = Vector3::new(0.1 * 0.7f64.cos(), 0.1 * 0.7f64.sin(), 0.5);
        assert!((pose.translation.vector - expected).norm() < 1e-12);

        // Detaching freezes the pose; further joint motion leaves it.
        scene.detach_obstacle("box").unwrap();
        assert!(scene.attachments().is_empty());
        scene.set_joint_positions(vec![0.0]).unwrap();
        assert!((scene.obstacles()[0].pose.translation.vector - expected).norm() < 1e-12);
    }

    #[test]
    fn attached_object_collides_as_part_of_the_robot() {
        let mut scene = sample_scene();
        // Held box overlapping its carrying link b: suppressed by the
        // default touch set, so the scene stays collision-free.
        scene
            .add_obstacle(
                "held",
                Geometry::Box {
                    size: Vector3::new(0.1, 0.1, 0.1),
                },
                iso(0.1, 0.0, 0.5),
            )
            .unwrap();
        scene.attach_obstacle("held", None, None).unwrap();
        assert!(scene.check_collisions().is_empty());

        // A wall overlapping the held box (but clear of every link) is a
        // collision — reported as an obstacle/obstacle pair — and makes the
        // current configuration invalid for planning.
        scene
            .add_obstacle(
                "wall",
                Geometry::Box {
                    size: Vector3::new(0.1, 0.1, 0.1),
                },
                iso(0.2, 0.0, 0.5),
            )
            .unwrap();
        let pairs = scene.check_collisions();
        assert_eq!(pairs.len(), 1);
        let (ColliderId::Obstacle(a), ColliderId::Obstacle(b)) = (pairs[0].a, pairs[0].b) else {
            panic!("expected obstacle/obstacle pair, got {pairs:?}");
        };
        assert_eq!(scene.obstacles()[a].name, "held");
        assert_eq!(scene.obstacles()[b].name, "wall");
        assert!(!scene.is_state_valid(&[0.0]));

        // Rotating the held box away from the wall clears it again.
        assert!(scene.is_state_valid(&[1.0]));

        // Clearance measures the held box, not just the links: held right
        // face at x=0.15, wall left face at x=0.55 when moved out.
        scene.set_obstacle_pose("wall", iso(0.6, 0.0, 0.5)).unwrap();
        let d = scene.min_obstacle_distance().unwrap();
        assert!((d - 0.4).abs() < 1e-9, "d = {d}");
    }

    #[test]
    fn moving_an_attached_obstacle_regrasps() {
        let mut scene = sample_scene();
        scene
            .add_obstacle(
                "box",
                Geometry::Box {
                    size: Vector3::new(0.04, 0.04, 0.04),
                },
                iso(0.1, 0.0, 0.5),
            )
            .unwrap();
        scene.attach_obstacle("box", Some("b"), None).unwrap();
        // Drag the held box to a new world pose: the grasp updates so the
        // new relative pose sticks across joint motion.
        scene.set_obstacle_pose("box", iso(0.0, 0.2, 0.5)).unwrap();
        scene
            .set_joint_positions(vec![std::f64::consts::FRAC_PI_2])
            .unwrap();
        let pose = scene.obstacles()[0].pose;
        assert!((pose.translation.vector - Vector3::new(-0.2, 0.0, 0.5)).norm() < 1e-9);
    }

    #[test]
    fn attach_errors_and_cleanup() {
        let mut scene = sample_scene();
        assert!(matches!(
            scene.attach_obstacle("ghost", None, None),
            Err(SceneError::UnknownObstacle(_))
        ));
        scene
            .add_obstacle("box", Geometry::Sphere { radius: 0.02 }, iso(0.1, 0.0, 0.5))
            .unwrap();
        assert!(matches!(
            scene.attach_obstacle("box", Some("nope"), None),
            Err(SceneError::UnknownLink(_))
        ));
        scene.attach_obstacle("box", Some("b"), None).unwrap();
        assert!(matches!(
            scene.attach_obstacle("box", Some("b"), None),
            Err(SceneError::AlreadyAttached(_))
        ));
        // Removing the obstacle drops its attachment.
        scene.remove_obstacle("box").unwrap();
        assert!(scene.attachments().is_empty());
        assert!(matches!(
            scene.detach_obstacle("box"),
            Err(SceneError::NotAttached(_))
        ));
    }

    fn link_id(robot: usize, link: usize) -> ColliderId {
        ColliderId::Link { robot, link }
    }

    #[test]
    fn added_robots_get_unique_names() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        assert_eq!(scene.robots()[0].name, "r");
        let n1 = scene.add_robot(model.clone(), None, iso(5.0, 0.0, 0.0));
        assert_eq!(n1, "r_2");
        let n2 = scene.add_robot(model, Some("buddy"), iso(10.0, 0.0, 0.0));
        assert_eq!(n2, "buddy");
        assert_eq!(scene.robot_index("r_2"), Some(1));
        assert_eq!(scene.robot_index("buddy"), Some(2));
        assert_eq!(scene.robot_index("nope"), None);
        // All far apart: no collisions, and the legacy single-robot
        // accessors still mean the first robot.
        assert!(scene.check_collisions().is_empty());
        assert_eq!(scene.joint_positions(), &[0.0]);
    }

    #[test]
    fn overlapping_robots_collide_unless_inter_acm_allows() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        // Second instance right on top of the first: links coincide
        // pairwise (a-a at z=0, b-b at z=0.5).
        scene.add_robot(model, None, Isometry3::identity());
        let pairs = scene.check_collisions();
        assert_eq!(
            pairs,
            vec![
                CollisionPair {
                    a: link_id(0, 0),
                    b: link_id(1, 0),
                },
                CollisionPair {
                    a: link_id(0, 1),
                    b: link_id(1, 1),
                },
            ]
        );
        // Robot-robot contact invalidates planning states for either robot…
        assert!(!scene.is_state_valid_for(0, &[0.0]));
        assert!(!scene.is_state_valid_for(1, &[0.0]));
        // …but is not part of the obstacle clearance readout.
        assert_eq!(scene.min_obstacle_distance(), None);

        scene.allow_inter_robot_collision((0, 0), (1, 0));
        scene.allow_inter_robot_collision((0, 1), (1, 1));
        assert!(scene.check_collisions().is_empty());
        assert!(scene.is_state_valid_for(0, &[0.0]));
    }

    /// A post on the base and a paddle two joints away: they overlap for
    /// about a third of the shoulder's travel — far from the "nearly always"
    /// the scene's own sampling allows, and not adjacent.
    const BULKY: &str = r#"<robot name="bulky">
      <link name="base"/>
      <link name="post"><collision><origin xyz="0.3 0 0.2"/>
        <geometry><box size="0.1 0.1 0.4"/></geometry></collision></link>
      <joint name="post_mount" type="fixed"><parent link="base"/><child link="post"/></joint>
      <link name="arm"/>
      <joint name="shoulder" type="revolute"><parent link="base"/><child link="arm"/>
        <axis xyz="0 0 1"/><limit lower="-3.1" upper="3.1" effort="1" velocity="1"/></joint>
      <link name="paddle"><collision><origin xyz="0.3 0 0.2"/>
        <geometry><box size="0.1 0.3 0.1"/></geometry></collision></link>
      <joint name="wrist" type="revolute"><parent link="arm"/><child link="paddle"/>
        <axis xyz="1 0 0"/><limit lower="-0.1" upper="0.1" effort="1" velocity="1"/></joint>
    </robot>"#;

    #[test]
    fn a_declared_pair_may_touch_and_the_declaration_survives_a_project() {
        let model = RobotModel::from_urdf_str(BULKY).unwrap();
        let scene = Scene::new(Arc::new(model.clone()));
        let names = |scene: &Scene| -> Vec<(String, String)> {
            scene
                .check_collisions()
                .iter()
                .map(|pair| {
                    let name = |id: &ColliderId| match id {
                        ColliderId::Link { link, .. } => scene.robot().links[*link].name.clone(),
                        other => format!("{other:?}"),
                    };
                    (name(&pair.a), name(&pair.b))
                })
                .collect()
        };
        // Undeclared, the pair is a collision where the paddle passes the post.
        assert_eq!(
            names(&scene),
            vec![("post".to_string(), "paddle".to_string())]
        );
        assert!(!scene.is_state_valid_for(0, &[0.0, 0.0]));

        // Declared by the model's maker, it is the design.
        let declared = model.allow_collisions(&[("paddle", "post")]).unwrap();
        let scene = Scene::new(Arc::new(declared));
        assert!(names(&scene).is_empty());
        assert!(scene.is_state_valid_for(0, &[0.0, 0.0]));

        // A hand-made declaration is the project's to carry, and the
        // script's to repeat.
        let project = scene.to_project();
        assert_eq!(
            project.robots[0].allowed_collisions,
            vec![("post".to_string(), "paddle".to_string())]
        );
        let json = serde_json::to_string(&project).unwrap();
        let back: crate::project::ProjectFile = serde_json::from_str(&json).unwrap();
        let again = Scene::from_project(&back).unwrap();
        assert_eq!(
            again.robot().allowed_collisions,
            scene.robot().allowed_collisions
        );
        assert!(again.check_collisions().is_empty());
        let code = crate::project::generate_python(&project);
        assert!(
            code.contains("robot = robot.allow_collisions([(\"post\", \"paddle\")])"),
            "{code}"
        );
        // A robot that declares nothing writes nothing.
        let plain = Scene::new(Arc::new(model)).to_project();
        assert!(!serde_json::to_string(&plain)
            .unwrap()
            .contains("allowed_collisions"));
    }

    #[test]
    fn renaming_a_robot_carries_the_authored_references_with_it() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        scene.add_robot(model, Some("b"), iso(2.0, 0.0, 0.0));

        // A zone that watches only `b`, and a step addressed to it.
        scene
            .upsert_sensor(seq::Sensor {
                name: "zone".into(),
                kind: seq::SensorKind::Zone {
                    pose: Isometry3::identity(),
                    size: nalgebra::Vector3::new(1.0, 1.0, 1.0),
                },
                watch: seq::SensorWatch::Robots(vec!["b".into()]),
                mount: None,
                ids: None,
            })
            .unwrap();
        scene.upsert_sequence(seq::Sequence {
            name: "cell".into(),
            steps: vec![seq::Step {
                name: "wait".into(),
                actions: vec![seq::Action::Untrack {
                    robot: Some("b".into()),
                    group: None,
                }],
                transition: seq::Condition::All(vec![
                    seq::Condition::RobotDone { robot: "b".into() },
                    seq::Condition::Immediately,
                ]),
                select: Vec::new(),
            }],
        });

        assert_eq!(scene.rename_robot(1, "far"), "far");
        assert_eq!(scene.robots()[1].name, "far");

        // The authored layer addresses robots by name, so it has to move
        // too — otherwise the sequence only fails when it is simulated.
        match &scene.sensors()[0].watch {
            seq::SensorWatch::Robots(names) => assert_eq!(names, &["far"]),
            other => panic!("{other:?}"),
        }
        let step = &scene.sequences()[0].steps[0];
        match &step.actions[0] {
            seq::Action::Untrack { robot, .. } => assert_eq!(robot.as_deref(), Some("far")),
            other => panic!("{other:?}"),
        }
        match &step.transition {
            seq::Condition::All(parts) => match &parts[0] {
                seq::Condition::RobotDone { robot } => assert_eq!(robot, "far"),
                other => panic!("{other:?}"),
            },
            other => panic!("{other:?}"),
        }

        // A name already taken is uniquified, and references follow the
        // name the robot actually got.
        assert_eq!(
            scene.rename_robot(1, scene.robots()[0].name.clone().as_str()),
            format!("{}_2", scene.robots()[0].name)
        );
    }

    #[test]
    fn rename_follows_select_arms_flashes_scenarios_and_the_io_map() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        scene.add_robot(model, Some("b"), iso(1.0, 0.0, 0.0));
        // A branching step whose arm addresses `b`, a flash on `b`, a
        // scenario start pose for `b`, a controller node listing `b`, and
        // a handshake binding for `b`.
        scene.upsert_sequence(seq::Sequence {
            name: "cell".into(),
            steps: vec![seq::Step {
                name: "judge".into(),
                actions: Vec::new(),
                transition: seq::Condition::Immediately,
                select: vec![seq::SelectArm {
                    condition: seq::Condition::RobotDone { robot: "b".into() },
                    steps: vec![seq::Step {
                        name: "park".into(),
                        actions: vec![seq::Action::Untrack {
                            robot: Some("b".into()),
                            group: None,
                        }],
                        transition: seq::Condition::Immediately,
                        select: Vec::new(),
                    }],
                }],
            }],
        });
        scene.define_signal("arc", false);
        scene.add_weld_flash("flash", "arc", "b").expect("flash");
        scene
            .upsert_scenario(seq::Scenario {
                name: "alt".into(),
                signals: Vec::new(),
                obstacles: Vec::new(),
                joints: vec![("b".into(), vec![0.5])],
                faults: vec![],
            })
            .expect("scenario");
        scene
            .upsert_io_node(iomap::IoNode {
                name: "RC".into(),
                kind: iomap::IoNodeKind::RobotController {
                    robots: vec!["b".into()],
                },
                programs: Vec::new(),
                uplink: None,
                channels: vec![iomap::IoChannel {
                    id: "DI0".into(),
                    kind: iomap::ChannelKind::Di,
                    port: Some(0),
                    address: None,
                    electrical: None,
                    unit: None,
                }],
                place: None,
                model: None,
                monitor: false,
            })
            .expect("node");
        scene
            .bind_io(iomap::IoBinding {
                point: iomap::IoPointId::parse("b.done", iomap::IoDirection::Input),
                node: "RC".into(),
                channel: "DI0".into(),
                tag: None,
                field: None,
                invert: false,
                contact: None,
                safety: false,
                device: None,
                note: None,
                auto: false,
            })
            .expect("binding");

        assert_eq!(scene.rename_robot(1, "far"), "far");
        let arm = &scene.sequences()[0].steps[0].select[0];
        assert!(matches!(&arm.condition, seq::Condition::RobotDone { robot } if robot == "far"));
        assert!(
            matches!(&arm.steps[0].actions[0], seq::Action::Untrack { robot, .. } if robot.as_deref() == Some("far"))
        );
        assert_eq!(scene.weld_flashes()[0].robot, "far");
        assert_eq!(scene.scenarios()[0].joints[0].0, "far");
        match &scene.io_map().nodes[0].kind {
            iomap::IoNodeKind::RobotController { robots } => assert_eq!(robots, &["far"]),
            other => panic!("{other:?}"),
        }
        assert_eq!(scene.io_map().bindings[0].point.name, "far");
    }

    #[test]
    fn other_robots_are_frozen_collision_bodies_for_validity() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        // Robot 1 overlapping robot 0: states of either robot are invalid.
        scene.add_robot(model, None, iso(0.08, 0.0, 0.0));
        assert!(!scene.is_state_valid_for(0, &[0.0]));
        assert!(!scene.is_state_valid_for(1, &[0.0]));
        // Validity reads the *current* scene state: moving robot 1's base
        // away clears robot 0's predicate without touching robot 0.
        scene.set_robot_base_pose_for(1, iso(2.0, 0.0, 0.0));
        assert!(scene.is_state_valid_for(0, &[0.0]));
        assert!(scene.is_state_valid_for(1, &[0.0]));
    }

    #[test]
    fn attached_object_collides_with_other_robot() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        scene.add_robot(model, None, iso(0.12, 0.0, 0.0));
        // Held cube rides robot 0's link b at (0.1, 0, 0.5); robot 1's link
        // b spans x = [0.07, 0.17] there. The carrier's touch links suppress
        // robot 0 contact, but robot 1 must be reported.
        scene
            .add_obstacle(
                "held",
                Geometry::Box {
                    size: Vector3::new(0.04, 0.04, 0.04),
                },
                iso(0.1, 0.0, 0.5),
            )
            .unwrap();
        scene.attach_obstacle_to(0, "held", None, None).unwrap();
        let att = scene.attachment("held").unwrap();
        assert_eq!(att.robot, 0);
        let pairs = scene.check_collisions();
        assert_eq!(pairs.len(), 1);
        let (ColliderId::Link { robot, link }, ColliderId::Obstacle(k)) = (pairs[0].a, pairs[0].b)
        else {
            panic!("expected link/obstacle pair, got {pairs:?}");
        };
        assert_eq!((robot, link), (1, 1));
        assert_eq!(scene.obstacles()[k].name, "held");
    }

    #[test]
    fn attach_to_second_robot_follows_its_joints() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        scene.add_robot(model, None, iso(3.0, 0.0, 0.0));
        scene
            .add_obstacle(
                "box",
                Geometry::Box {
                    size: Vector3::new(0.04, 0.04, 0.04),
                },
                iso(3.1, 0.0, 0.5),
            )
            .unwrap();
        scene.attach_obstacle_to(1, "box", Some("b"), None).unwrap();
        assert_eq!(scene.attachment("box").unwrap().robot, 1);
        // Rotating robot 1's joint carries the box; robot 0 stays put.
        scene
            .set_joint_positions_for(1, vec![std::f64::consts::FRAC_PI_2])
            .unwrap();
        let pose = scene.obstacles()[0].pose;
        assert!((pose.translation.vector - Vector3::new(3.0, 0.1, 0.5)).norm() < 1e-9);
        // Moving robot 0 leaves the grasped box alone.
        scene.set_joint_positions(vec![0.5]).unwrap();
        assert!(
            (scene.obstacles()[0].pose.translation.vector - Vector3::new(3.0, 0.1, 0.5)).norm()
                < 1e-9
        );
    }

    /// The hand-over: a part one machine carries, another's jaws close on.
    /// Declared for the jaws, the pair is excused while the part is still
    /// held by the first — in the full check, in the cross-robot check
    /// the scan tick runs, and as a valid state for either — and it is a
    /// collision between two robots without the declaration.
    #[test]
    fn a_declared_contact_holds_while_another_robot_carries_the_part() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        scene.add_robot(model, None, iso(0.3, 0.0, 0.0));
        // A bar on robot 0's upper link, long enough to reach robot 1's.
        scene
            .add_obstacle(
                "bar",
                Geometry::Box {
                    size: Vector3::new(0.3, 0.02, 0.02),
                },
                iso(0.15, 0.0, 0.5),
            )
            .unwrap();
        scene.attach_obstacle_to(0, "bar", Some("b"), None).unwrap();
        let met = vec![CollisionPair {
            a: link_id(1, 1),
            b: ColliderId::Obstacle(0),
        }];
        assert_eq!(scene.check_cross_robot_collisions(), met);
        assert_eq!(scene.check_collisions(), met);
        assert!(!scene.is_state_valid_for(1, &[0.0]));

        scene.allow_link_obstacle_contact(1, 1, "bar").unwrap();
        assert!(scene.check_cross_robot_collisions().is_empty());
        assert!(scene.check_collisions().is_empty());
        assert!(scene.is_state_valid_for(1, &[0.0]));
        assert!(scene.is_state_valid_for(0, &[0.0]));

        // The declaration is the pair's: withdrawn, the contact counts again.
        assert!(scene.disallow_link_obstacle_contact(1, 1, "bar"));
        assert_eq!(scene.check_cross_robot_collisions(), met);
    }

    /// What is declared is found by name whatever else comes and goes: an
    /// obstacle removed from before the carried one moves it up the list,
    /// and one added after a check is known to the next.
    #[test]
    fn a_declared_contact_follows_its_obstacle_through_the_list() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        scene.add_robot(model, None, iso(0.3, 0.0, 0.0));
        let bar = Geometry::Box {
            size: Vector3::new(0.3, 0.02, 0.02),
        };
        scene
            .add_obstacle("spare", bar.clone(), iso(5.0, 0.0, 0.5))
            .unwrap();
        scene
            .add_obstacle("bar", bar.clone(), iso(0.15, 0.0, 0.5))
            .unwrap();
        scene.attach_obstacle_to(0, "bar", Some("b"), None).unwrap();
        scene.allow_link_obstacle_contact(1, 1, "bar").unwrap();
        assert!(scene.check_cross_robot_collisions().is_empty());
        assert_eq!(scene.obstacle_at("bar"), Some(1));
        // The one before it goes: the bar is first now, and still excused.
        scene.remove_obstacle("spare").unwrap();
        assert_eq!(scene.obstacle_at("bar"), Some(0));
        assert_eq!(scene.obstacle_at("spare"), None);
        assert!(scene.check_cross_robot_collisions().is_empty());
        // A second bar, carried the same way and not declared, is met —
        // and excused once it is.
        scene
            .add_obstacle("bar2", bar, iso(0.15, 0.0, 0.5))
            .unwrap();
        scene
            .attach_obstacle_to(0, "bar2", Some("b"), None)
            .unwrap();
        assert_eq!(
            scene.check_cross_robot_collisions(),
            vec![CollisionPair {
                a: link_id(1, 1),
                b: ColliderId::Obstacle(1),
            }]
        );
        scene.allow_link_obstacle_contact(1, 1, "bar2").unwrap();
        assert!(scene.check_cross_robot_collisions().is_empty());
        // A name is taken once: the next of the same is numbered.
        let again = scene
            .add_obstacle(
                "bar",
                Geometry::Box {
                    size: Vector3::new(0.1, 0.1, 0.1),
                },
                iso(9.0, 0.0, 0.5),
            )
            .unwrap();
        assert_eq!(again, "bar_2");
        assert_eq!(scene.obstacle_at("bar_2"), Some(2));
    }

    /// A toolpath's rapid suspends the contacts declared for the arm that
    /// runs it — and only that arm's: another machine's declared contact
    /// stands, and is not this arm's crash.
    #[test]
    fn a_strict_state_counts_only_the_robots_own_contacts() {
        let mut scene = sample_scene();
        let model = scene.robot().clone();
        scene.add_robot(model, None, iso(2.0, 0.0, 0.0));
        // A block through robot 1's upper link: declared, as a base on its
        // stand is.
        scene
            .add_obstacle(
                "stand",
                Geometry::Box {
                    size: Vector3::new(0.1, 0.1, 0.1),
                },
                iso(2.0, 0.0, 0.5),
            )
            .unwrap();
        assert!(!scene.is_state_valid_for(1, &[0.0]));
        scene.allow_link_obstacle_contact(1, 1, "stand").unwrap();
        assert!(scene.is_state_valid_for(1, &[0.0]));
        // Suspended for the robot it was declared for; none of robot 0's
        // business either way.
        assert!(!scene.is_state_valid_strict_for(1, &[0.0]));
        assert!(scene.is_state_valid_strict_for(0, &[0.0]));
        assert!(scene.is_state_valid_for(0, &[0.0]));
    }

    #[test]
    fn obstacle_names_are_uniquified() {
        let mut scene = sample_scene();
        let g = || Geometry::Sphere { radius: 0.05 };
        assert_eq!(
            scene.add_obstacle("ball", g(), iso(1.0, 0.0, 0.0)).unwrap(),
            "ball"
        );
        assert_eq!(
            scene.add_obstacle("ball", g(), iso(1.2, 0.0, 0.0)).unwrap(),
            "ball_2"
        );
        assert_eq!(
            scene.add_obstacle("", g(), iso(1.4, 0.0, 0.0)).unwrap(),
            "obstacle"
        );
    }

    #[test]
    fn mesh_obstacles_collide_via_vhacd() {
        let mut scene = sample_scene();
        let dir = std::env::temp_dir().join(format!("botrail-scene-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let stl = dir.join("box.stl");
        std::fs::write(
            &stl,
            botrail_mesh::to_stl_binary(&botrail_mesh::box_mesh([0.3, 0.3, 0.3])),
        )
        .unwrap();

        // Mesh box engulfing link b (at z = 0.5): collision.
        let name = scene
            .add_obstacle(
                "m",
                Geometry::Mesh {
                    path: stl.clone(),
                    scale: Vector3::new(1.0, 1.0, 1.0),
                },
                iso(0.0, 0.0, 0.5),
            )
            .unwrap();
        assert!(!scene.check_collisions().is_empty());

        // Moved away: clear, with a sane positive clearance.
        scene.set_obstacle_pose(&name, iso(2.0, 0.0, 0.0)).unwrap();
        assert!(scene.check_collisions().is_empty());
        assert!(scene.min_obstacle_distance().unwrap() > 1.0);

        // A missing file still fails cleanly.
        assert!(scene
            .add_obstacle(
                "missing",
                Geometry::Mesh {
                    path: dir.join("nope.stl"),
                    scale: Vector3::new(1.0, 1.0, 1.0),
                },
                iso(1.0, 0.0, 0.0),
            )
            .is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
