//! Shared scene state: single source of truth for Python callers and
//! connected studio clients.
//!
//! All protocol/planning logic lives in botrail-session; this hub supplies
//! the server-side plumbing ([`SessionHost`]: mutex-guarded scene, websocket
//! broadcast, Instant clock, stderr logging) plus the Python-facing sugar.

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock, Weak};
use std::time::Instant;

use botrail_kin::IkOptions;
use botrail_model::Geometry;
use botrail_scene::wire::{self, PoseMsg, ServerMessage};
use botrail_scene::{ObstacleSpec, Scene, SceneError};
use botrail_session::SessionHost;
use nalgebra::Isometry3;
use tokio::sync::broadcast;

pub(crate) use botrail_session::traj_limits;

/// `(position, quaternion_xyzw)` — the pose shape crossing into Python.
pub type PoseArrays = ([f64; 3], [f64; 4]);

fn pose_arrays(pose: &Isometry3<f64>) -> PoseArrays {
    let t = pose.translation;
    let q = pose.rotation.coords;
    ([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
}

/// The named scanner's measuring band in `scene`; the scan already
/// resolved the name, so a miss cannot happen.
fn scan_band(scene: &Scene, name: &str) -> [f64; 2] {
    scene
        .lidars()
        .iter()
        .find(|l| l.name == name)
        .expect("the scan resolved this lidar")
        .range
}

fn no_bake() -> String {
    "nothing baked yet — simulate a sequence first".to_string()
}

pub struct SceneHub {
    scene: Mutex<Scene>,
    /// Serialized `ServerMessage`s fanned out to every websocket client.
    pub tx: broadcast::Sender<String>,
    /// Mesh id (URL path segment) -> filesystem path. Grows lazily as
    /// robot/obstacle mesh visuals are mapped to URLs.
    meshes: Mutex<Vec<PathBuf>>,
    visual_roots: Mutex<std::collections::HashMap<usize, botrail_usd::StagePackage>>,
    /// Last successful recording playback, replayed to late-joining
    /// clients — the normal flow is "script plays, then the browser opens",
    /// so the original broadcast usually lands before anyone connects.
    last_recording: Mutex<Option<String>>,
    /// Last successful rollout (pre-rollout snapshot + timeline), baked on
    /// demand by the studio's USD download.
    baked: Mutex<Option<(Scene, botrail_scene::rollout::SequenceTimeline)>>,
    /// What the studio's physics toggle bakes under (`bt.studio(scene,
    /// physics=)`): the whole cell by default; `None` serves the studio
    /// without physics.
    studio_physics: Mutex<Option<botrail_scene::rollout::PhysicsOptions>>,
    /// The streaming bake in flight, if any (`start_bake`).
    bake_stream: Mutex<Option<BakeStream>>,
    /// The viewer's hand on a body of the streaming bake
    /// (design-physics-pick.md): what the message loop last asked for,
    /// taken by the stream thread before its next tick.
    hand: Mutex<Hand>,
    /// The studio's hands on the live plant session (`bt.vc.Session`):
    /// queued by the message loop, drained by the session's own loop
    /// before each scan.
    plant_commands: Mutex<Vec<botrail_scene::wire::PlantCommandMsg>>,
    /// This hub's own `Arc`, for the stream thread to hold.
    self_weak: Weak<SceneHub>,
    /// The cloths every bake of this cell is followed by (`bt.cloth.add`):
    /// simulated against the finished cycle and laid on its timeline.
    cloths: Mutex<Vec<crate::cloth::PassDecl>>,
    /// Why the cloth passes of the last bake could not run, if any could
    /// not — taken by the Python call that asked for the bake.
    cloth_errors: Mutex<Vec<String>>,
}

/// A streaming bake on its thread and the flag that ends it.
struct BakeStream {
    stop: Arc<AtomicBool>,
    thread: std::thread::JoinHandle<()>,
}

/// The hand on a body: the latest request from the viewer and the body
/// the stream has acknowledged holding (so `grab` goes out once per grab).
#[derive(Default)]
struct Hand {
    pending: Option<HandCommand>,
    acked: Option<String>,
}

enum HandCommand {
    Drag {
        name: String,
        local: [f64; 3],
        target: [f64; 3],
    },
    Release,
}

impl SessionHost for SceneHub {
    fn with_scene<R>(&self, f: impl FnOnce(&mut Scene) -> R) -> R {
        f(&mut self.scene.lock().expect("scene mutex poisoned"))
    }

    fn robot_asset_url(&self, robot: usize, path: &std::path::Path) -> Option<String> {
        // Namespaced by robot index (not name: names are user-chosen and
        // would need URL escaping); the client treats the URL as opaque.
        path.file_name()
            .map(|f| format!("/usd-assets/{robot}/{}", f.to_string_lossy()))
    }

    fn mesh_url(&self, path: &std::path::Path) -> (String, String) {
        let mut meshes = self.meshes.lock().expect("mesh registry poisoned");
        let id = meshes.iter().position(|p| p == path).unwrap_or_else(|| {
            meshes.push(path.to_path_buf());
            meshes.len() - 1
        });
        let ext = path
            .extension()
            .map(|e| e.to_string_lossy().to_lowercase())
            .unwrap_or_default();
        let url = if matches!(ext.as_str(), "usd" | "usda" | "usdc" | "usdz") {
            let mut roots = self.visual_roots.lock().expect("visual registry poisoned");
            let absolute = if path.is_absolute() {
                path.to_path_buf()
            } else {
                std::env::current_dir().unwrap_or_default().join(path)
            };
            let pack = roots.entry(id).or_insert_with(|| {
                botrail_usd::stage_package(path).unwrap_or_else(|e| {
                    eprintln!("botrail: USD assets: {e}");
                    botrail_usd::StagePackage {
                        root: absolute.parent().unwrap().to_path_buf(),
                        stage: absolute.clone(),
                        files: vec![absolute.clone()],
                    }
                })
            });
            let relative = pack.stage.strip_prefix(&pack.root).unwrap_or(path);
            format!(
                "/mesh-assets/{id}/{}",
                relative.to_string_lossy().replace('\\', "/")
            )
        } else {
            format!("/meshes/{id}")
        };
        (url, ext)
    }

    fn has_listeners(&self) -> bool {
        self.tx.receiver_count() > 0
    }

    fn emit(&self, msg: &ServerMessage) {
        // Send errors just mean no client is connected right now.
        let _ = self
            .tx
            .send(serde_json::to_string(msg).expect("wire types serialize infallibly"));
    }

    fn now_ms(&self) -> f64 {
        static START: OnceLock<Instant> = OnceLock::new();
        START.get_or_init(Instant::now).elapsed().as_secs_f64() * 1000.0
    }

    fn log(&self, message: &str) {
        eprintln!("botrail: {message}");
    }

    fn physics(
        &self,
    ) -> Option<(
        Box<dyn botrail_physics::PhysicsBackend>,
        botrail_scene::rollout::PhysicsOptions,
    )> {
        let options = self
            .studio_physics
            .lock()
            .expect("studio physics mutex poisoned")
            .clone()?;
        Some((
            Box::new(botrail_physics_rapier::RapierBackend::new()),
            options,
        ))
    }

    fn start_bake_stream(
        &self,
        names: &[String],
        scenario: Option<&str>,
        max_duration: Option<f64>,
        physics: bool,
        stream: Option<u32>,
    ) {
        self.join_bake_stream();
        let label = botrail_session::bake_label(names);
        let backend = if physics || names.is_empty() {
            let Some((backend, physics)) = self.physics() else {
                botrail_session::emit_stream_failed(
                    self,
                    &label,
                    scenario,
                    botrail_session::PHYSICS_UNAVAILABLE.to_string(),
                    stream,
                );
                return;
            };
            Some((backend, physics))
        } else {
            None
        };
        let Some(hub) = self.self_weak.upgrade() else {
            return;
        };
        let scenario: Option<String> = scenario
            .filter(|s| *s != botrail_scene::seq::BASELINE_SCENARIO)
            .map(str::to_string);
        let mut scene = self.snapshot();
        if let Some(name) = &scenario {
            if let Err(e) = scene.apply_scenario(name) {
                botrail_session::emit_stream_failed(
                    self,
                    &label,
                    scenario.as_deref(),
                    e.to_string(),
                    stream,
                );
                return;
            }
        }
        let mut options = botrail_scene::rollout::RolloutOptions::default();
        if let Some(cap) = max_duration.filter(|cap| cap.is_finite() && *cap > 0.0) {
            options.max_duration = cap;
        } else if names.is_empty() {
            // The world under gravity with no time asked for: the studio's
            // physics toggle. Nothing to time out — it runs until stopped.
            options.max_duration = f64::INFINITY;
        }
        let backend = backend.map(|(backend, physics)| {
            options.physics = Some(physics);
            backend
        });
        // The world with no program is live from the start; a physics run
        // goes live when its programs end and runs on until stopped.
        // Nothing of the live stretch is kept: to see it again is to run
        // it again (design-physics-pick.md §8).
        let mode = botrail_session::StreamMode {
            id: stream,
            pace: names.is_empty(),
            tail: backend.is_some() && !names.is_empty(),
            forget: true,
        };
        let names: Vec<String> = names.to_vec();
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        let thread = std::thread::Builder::new()
            .name("botrail-bake-stream".to_string())
            .spawn(move || {
                let refs: Vec<&str> = names.iter().map(String::as_str).collect();
                let steer = |live: &mut botrail_scene::rollout::LiveRollout| {
                    let mut hand = hub.hand.lock().expect("hand mutex poisoned");
                    match hand.pending.take() {
                        Some(HandCommand::Drag {
                            name,
                            local,
                            target,
                        }) => {
                            let held = live
                                .drag(&name, local.into(), target.into())
                                .unwrap_or(false);
                            // The first drag of a grab is answered: the
                            // viewer learns whether the body is held.
                            if hand.acked.as_deref() != Some(name.as_str()) {
                                hand.acked = Some(name.clone());
                                drop(hand);
                                hub.emit(&ServerMessage::Grab { name, held });
                            }
                        }
                        Some(HandCommand::Release) => {
                            hand.acked = None;
                            drop(hand);
                            live.release();
                        }
                        None => {}
                    }
                };
                let result = botrail_session::run_bake_stream(
                    &*hub,
                    &scene,
                    &refs,
                    scenario.as_deref(),
                    &options,
                    backend,
                    &|| flag.load(Ordering::Relaxed),
                    &|seconds| std::thread::sleep(std::time::Duration::from_secs_f64(seconds)),
                    mode,
                    &steer,
                );
                *hub.hand.lock().expect("hand mutex poisoned") = Hand::default();
                if let Err(error) = result {
                    botrail_session::emit_stream_failed(
                        &*hub,
                        &label,
                        scenario.as_deref(),
                        error,
                        stream,
                    );
                }
            })
            .expect("spawn the bake stream thread");
        *self.bake_stream.lock().expect("bake stream mutex poisoned") =
            Some(BakeStream { stop, thread });
    }

    fn drag(&self, name: &str, local: [f64; 3], target: [f64; 3]) {
        self.hand.lock().expect("hand mutex poisoned").pending = Some(HandCommand::Drag {
            name: name.to_string(),
            local,
            target,
        });
    }

    fn release(&self) {
        self.hand.lock().expect("hand mutex poisoned").pending = Some(HandCommand::Release);
    }

    fn plant_command(&self, command: botrail_scene::wire::PlantCommandMsg) {
        self.plant_commands
            .lock()
            .expect("plant commands mutex poisoned")
            .push(command);
    }

    fn stop_bake_stream(&self) {
        if let Some(stream) = self
            .bake_stream
            .lock()
            .expect("bake stream mutex poisoned")
            .as_ref()
        {
            stream.stop.store(true, Ordering::Relaxed);
        }
    }

    /// A batch bake asked for while a stream runs: the stream's last chunk
    /// lands first, so the results reach the studio in order.
    fn before_bake(&self) {
        self.join_bake_stream();
    }

    /// The registered cloths, simulated against the cycle just baked. A
    /// pass that cannot run (a signal or a frame the cell no longer has)
    /// leaves the bake as it is and is reported; one the solver stops part
    /// way keeps what it reached (`ClothTrack::failure`).
    fn after_bake(&self, scene: &Scene, timeline: &mut botrail_scene::rollout::SequenceTimeline) {
        let cloths = self.cloths.lock().expect("cloths mutex poisoned").clone();
        let mut errors = Vec::new();
        for decl in &cloths {
            let track = decl.resolve(scene).and_then(|pass| {
                botrail_cloth::pass::animate(scene, timeline, &pass).map_err(|e| e.to_string())
            });
            match track {
                Ok(track) => {
                    if let Some((t, reason)) = &track.failure {
                        self.log(&format!(
                            "cloth `{}` stopped at {t:.2} s: {reason}",
                            track.name
                        ));
                    }
                    timeline.cloths.retain(|c| c.name != track.name);
                    timeline.cloths.push(track);
                }
                Err(e) => {
                    let message = format!("cloth `{}`: {e}", decl.name());
                    self.log(&message);
                    errors.push(message);
                }
            }
        }
        *self
            .cloth_errors
            .lock()
            .expect("cloth errors mutex poisoned") = errors;
    }

    fn store_baked(&self, scene: &Scene, timeline: &botrail_scene::rollout::SequenceTimeline) {
        *self.baked.lock().expect("baked mutex poisoned") = Some((scene.clone(), timeline.clone()));
    }

    fn baked(&self) -> Option<(Scene, botrail_scene::rollout::SequenceTimeline)> {
        self.baked.lock().expect("baked mutex poisoned").clone()
    }
}

/// What makes a mounted robot its vehicle's running gear, if anything.
pub enum MountGear {
    /// Bolted on: an arm on a chassis, an airframe on its flight path.
    Rigid,
    /// The robot is the vehicle's legs.
    Legs(botrail_scene::seq::GaitSpec),
    /// The robot is the vehicle's wheels; `posture` — `(joint, value)` —
    /// is how it is put as it is mounted.
    Wheels {
        drive: botrail_scene::seq::WheelDrive,
        posture: Vec<(String, f64)>,
    },
    /// Both: a wheel-legged machine, wheels hanging from its feet. Rolling,
    /// it is mounted in the gait's stance with `posture` laid over it — the
    /// way it travels; walking, in the stance.
    WheelLegs {
        gait: botrail_scene::seq::GaitSpec,
        drive: botrail_scene::seq::WheelDrive,
        posture: Vec<(String, f64)>,
    },
}

impl SceneHub {
    pub fn new(scene: Scene) -> Arc<Self> {
        let (tx, _) = broadcast::channel(64);
        Arc::new_cyclic(|weak| SceneHub {
            scene: Mutex::new(scene),
            tx,
            meshes: Mutex::new(Vec::new()),
            visual_roots: Mutex::new(std::collections::HashMap::new()),
            last_recording: Mutex::new(None),
            baked: Mutex::new(None),
            studio_physics: Mutex::new(Some(botrail_scene::rollout::PhysicsOptions::world())),
            bake_stream: Mutex::new(None),
            hand: Mutex::new(Hand::default()),
            plant_commands: Mutex::new(Vec::new()),
            self_weak: weak.clone(),
            cloths: Mutex::new(Vec::new()),
            cloth_errors: Mutex::new(Vec::new()),
        })
    }

    /// Registers a cloth pass (replacing one of the same name): every bake
    /// from here on carries its track.
    pub fn add_cloth(&self, decl: crate::cloth::PassDecl) {
        let mut cloths = self.cloths.lock().expect("cloths mutex poisoned");
        cloths.retain(|c| c.name() != decl.name());
        cloths.push(decl);
    }

    /// Removes a registered cloth pass; false if there was none.
    pub fn remove_cloth(&self, name: &str) -> bool {
        let mut cloths = self.cloths.lock().expect("cloths mutex poisoned");
        let before = cloths.len();
        cloths.retain(|c| c.name() != name);
        cloths.len() != before
    }

    pub fn cloth_names(&self) -> Vec<String> {
        self.cloths
            .lock()
            .expect("cloths mutex poisoned")
            .iter()
            .map(|c| c.name().to_string())
            .collect()
    }

    /// What kept the last bake's cloth passes from running, cleared.
    fn take_cloth_errors(&self) -> Result<(), String> {
        let errors = std::mem::take(
            &mut *self
                .cloth_errors
                .lock()
                .expect("cloth errors mutex poisoned"),
        );
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors.join("; "))
        }
    }

    /// Ends a running streaming bake and waits for its last chunk.
    fn join_bake_stream(&self) {
        let stream = self
            .bake_stream
            .lock()
            .expect("bake stream mutex poisoned")
            .take();
        if let Some(stream) = stream {
            stream.stop.store(true, Ordering::Relaxed);
            let _ = stream.thread.join();
        }
    }

    /// Sets what the studio's physics toggle means on this host (`None`
    /// serves the studio without physics).
    pub fn set_studio_physics(&self, options: Option<botrail_scene::rollout::PhysicsOptions>) {
        *self
            .studio_physics
            .lock()
            .expect("studio physics mutex poisoned") = options;
    }

    /// The last successful `recording_result` (serialized), for handshakes.
    pub fn last_recording_json(&self) -> Option<String> {
        self.last_recording
            .lock()
            .expect("recording mutex poisoned")
            .clone()
    }

    /// The last successful bake as a serialized `sequence_result`, for
    /// handshakes (late joiners get the cycle a headless script baked).
    pub fn last_sequence_result_json(&self) -> Option<String> {
        botrail_session::baked_result_message(self)
            .map(|msg| serde_json::to_string(&msg).expect("wire types serialize infallibly"))
    }

    /// Filesystem path behind `/meshes/{id}`.
    pub fn mesh_path(&self, id: usize) -> Option<PathBuf> {
        self.meshes
            .lock()
            .expect("mesh registry poisoned")
            .get(id)
            .cloned()
    }

    pub fn visual_asset_path(&self, id: usize, relative: &str) -> Option<PathBuf> {
        let packs = self.visual_roots.lock().ok()?;
        let pack = packs.get(&id)?;
        let requested = pack.root.join(relative);
        // Only composed dependencies are public. Named catalog files can be
        // symlinks into a download cache; unrelated siblings stay private.
        pack.files.iter().find(|p| **p == requested).cloned()
    }

    pub fn scene_init_json(&self) -> String {
        let msg = self.with_scene(|scene| botrail_session::scene_init_message(self, scene));
        serde_json::to_string(&msg).expect("wire types serialize infallibly")
    }

    /// The connection handshake (scene_init … state), serialized — the
    /// order comes from `botrail_session::initial_messages`, the single
    /// definition shared with the wasm host.
    pub fn handshake_jsons(&self) -> Vec<String> {
        botrail_session::initial_messages(self)
            .iter()
            .map(|msg| serde_json::to_string(msg).expect("wire types serialize infallibly"))
            .collect()
    }

    /// Directory `/usd-assets/{robot}/*` serves (that robot's stage
    /// directory, so relative references inside the stage resolve).
    pub fn robot_asset_dir(&self, robot: usize) -> Option<PathBuf> {
        self.with_scene(|scene| {
            let (path, _) = scene.robots().get(robot)?.model.source.usd_stage()?;
            path.parent().map(|p| p.to_path_buf())
        })
    }

    pub fn state_json(&self) -> String {
        let msg = self.with_scene(|scene| wire::state_message(scene));
        serde_json::to_string(&msg).expect("wire types serialize infallibly")
    }

    // --------------------------------------------------------------- robots

    /// Resolves an optional robot instance name to its index. `None` means
    /// the sole robot and is ambiguous (an error) when several exist.
    pub fn robot_index(&self, robot: Option<&str>) -> Result<usize, String> {
        self.with_scene(|scene| {
            let names = || {
                scene
                    .robots()
                    .iter()
                    .map(|r| format!("{:?}", r.name))
                    .collect::<Vec<_>>()
                    .join(", ")
            };
            match robot {
                Some(name) => scene
                    .robot_index(name)
                    .ok_or_else(|| format!("unknown robot `{name}` (robots: {})", names())),
                None if scene.robots().len() == 1 => Ok(0),
                None if scene.robots().is_empty() => {
                    Err("scene has no robot; add one with add_robot".to_string())
                }
                None => Err(format!(
                    "scene has {} robots; pass robot=<name> (one of: {})",
                    scene.robots().len(),
                    names()
                )),
            }
        })
    }

    pub fn robot_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.robots().iter().map(|r| r.name.clone()).collect())
    }

    pub fn robot_model(&self, robot: usize) -> std::sync::Arc<botrail_model::RobotModel> {
        self.with_scene(|scene| scene.robots()[robot].model.clone())
    }

    /// Adds a robot instance and re-runs the handshake broadcast — the
    /// robot roster lives in `scene_init`, and that message resets the
    /// studio store, so the full content refresh must follow it.
    pub fn add_robot(
        &self,
        model: std::sync::Arc<botrail_model::RobotModel>,
        name: Option<&str>,
        base: Isometry3<f64>,
    ) -> String {
        let final_name = self.with_scene(|scene| scene.add_robot(model, name, base));
        self.broadcast_handshake();
        final_name
    }

    fn broadcast_handshake(&self) {
        for msg in botrail_session::initial_messages(self) {
            self.emit(&msg);
        }
    }

    pub fn set_joint_positions_for(
        &self,
        robot: usize,
        positions: Vec<f64>,
    ) -> Result<(), SceneError> {
        botrail_session::set_joint_positions_for(self, robot, positions)
    }

    pub fn joint_positions(&self) -> Vec<f64> {
        self.with_scene(|scene| scene.joint_positions().to_vec())
    }

    pub fn joint_positions_for(&self, robot: usize) -> Vec<f64> {
        self.with_scene(|scene| scene.robots()[robot].joint_positions().to_vec())
    }

    pub fn link_pose_for(&self, robot: usize, link_name: &str) -> Option<PoseArrays> {
        self.with_scene(|scene| {
            let index = scene.robots()[robot].model.link_index(link_name)?;
            let pose = scene.link_poses_for(robot)[index];
            let t = pose.translation;
            let q = pose.rotation.coords;
            Some(([t.x, t.y, t.z], [q.x, q.y, q.z, q.w]))
        })
    }

    /// World pose of `link_name` of robot `robot` at configuration `q` —
    /// forward kinematics alone, the scene's joints untouched.
    pub fn link_pose_at(
        &self,
        robot: usize,
        link_name: &str,
        q: &[f64],
    ) -> Result<PoseArrays, String> {
        self.with_scene(|scene| {
            let index = scene.robots()[robot]
                .model
                .link_index(link_name)
                .ok_or_else(|| format!("unknown link `{link_name}`"))?;
            let poses = scene.fk_for(robot, q).map_err(|e| e.to_string())?;
            Ok(pose_arrays(&poses[index]))
        })
    }

    /// World pose of the robot root as `(position, quaternion_xyzw)`.
    pub fn robot_base_pose(&self) -> PoseArrays {
        pose_arrays(&self.robot_base_isometry())
    }

    // ------------------------------------------------------ scenery joints

    /// Declares (or replaces) a door, a drawer or a rack; `origin` and
    /// `axis` are world coordinates as the scene stands.
    #[allow(clippy::too_many_arguments)]
    pub fn add_scenery_joint(
        &self,
        name: &str,
        kind: botrail_scene::scenery::SceneryJointKind,
        objects: Vec<String>,
        origin: [f64; 3],
        axis: [f64; 3],
        range: (f64, f64),
        position: f64,
        base: Option<String>,
    ) -> Result<(), SceneError> {
        botrail_session::add_scenery_joint(
            self,
            name,
            kind,
            objects,
            nalgebra::Point3::from(origin),
            nalgebra::Vector3::from(axis),
            range,
            position,
            base,
        )
    }

    pub fn remove_scenery_joint(&self, name: &str) -> bool {
        botrail_session::remove_scenery_joint(self, name)
    }

    pub fn set_scenery_joint(&self, name: &str, position: f64) -> Result<f64, SceneError> {
        botrail_session::set_scenery_joint(self, name, position)
    }

    pub fn scenery_joint_names(&self) -> Vec<String> {
        self.with_scene(|scene| {
            scene
                .scenery_joints()
                .iter()
                .map(|j| j.name.clone())
                .collect()
        })
    }

    /// A joint with its origin and axis in the world, as the scene stands.
    pub fn scenery_joint(
        &self,
        name: &str,
    ) -> Option<(botrail_scene::scenery::SceneryJoint, [f64; 3], [f64; 3])> {
        self.with_scene(|scene| {
            let joint = scene.scenery_joint(name)?;
            let (origin, axis) = scene.scenery_joint_axis(joint);
            Some((
                joint.clone(),
                [origin.x, origin.y, origin.z],
                [axis.x, axis.y, axis.z],
            ))
        })
    }

    // -------------------------------------------------------------- frames

    /// Adds or replaces a named world frame and broadcasts the frame list.
    pub fn add_frame(&self, name: &str, pose: Isometry3<f64>) {
        botrail_session::add_frames(self, vec![(name.to_string(), pose)]);
    }

    pub fn add_frames(&self, frames: Vec<(String, Isometry3<f64>)>) {
        botrail_session::add_frames(self, frames);
    }

    pub fn remove_frame(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_frame(self, name)
    }

    pub fn frames(&self) -> Vec<(String, PoseArrays)> {
        self.with_scene(|scene| {
            scene
                .frames()
                .iter()
                .map(|f| (f.name.clone(), pose_arrays(&f.pose)))
                .collect()
        })
    }

    pub fn frame_pose(&self, name: &str) -> Option<PoseArrays> {
        self.with_scene(|scene| scene.frame(name).map(|f| pose_arrays(&f.pose)))
    }

    pub fn robot_base_isometry(&self) -> Isometry3<f64> {
        self.robot_base_isometry_for(0)
    }

    pub fn robot_base_isometry_for(&self, robot: usize) -> Isometry3<f64> {
        self.with_scene(|scene| *scene.robots()[robot].base_pose())
    }

    pub fn set_robot_base_pose_for(&self, robot: usize, pose: Isometry3<f64>) {
        botrail_session::set_robot_base_pose_for(self, robot, pose);
    }

    /// Puts a robot on a vehicle; the base then follows it. Broadcasts the
    /// new state, since mounting moves the robot to the vehicle at once.
    /// With running gear — a gait, or wheels — the offset defaults to the
    /// one derived from it (the stance feet, the base frame, on the floor).
    pub fn mount_robot_with(
        &self,
        robot: usize,
        device: &str,
        offset: Option<Isometry3<f64>>,
        gear: MountGear,
        spin: Vec<(String, f64)>,
        reference: Option<botrail_scene::mounting::VehicleMountReference>,
    ) -> Result<(), SceneError> {
        let result = self.with_scene(|scene| {
            if let Some(reference) = &reference {
                reference.validate(&scene.robots()[robot].model)?;
                if offset.as_ref().is_some_and(|p| {
                    !p.translation
                        .vector
                        .iter()
                        .chain(p.rotation.coords.iter())
                        .all(|v| v.is_finite())
                }) {
                    return Err(SceneError::BadMount(
                        "carrier mounting offset must be finite".into(),
                    ));
                }
                if !matches!(gear, MountGear::Rigid) || !spin.is_empty() {
                    return Err(SceneError::BadMount(
                        "carrier frame review is for rigid vehicle mounts, not gait, spin or wheels"
                            .into(),
                    ));
                }
            }
            // The posture first: a rolling machine is mounted the way it
            // travels, as a gait mounts it in its stance. `over` is what
            // the posture is laid on — for a wheel-legged machine the
            // stance, so the joints it does not name stand as they walk.
            let pose = |scene: &mut Scene, over: &[(String, f64)], posture: &[(String, f64)]| {
                if over.is_empty() && posture.is_empty() {
                    return Ok(());
                }
                let names = scene.robots()[robot].model.actuated_joint_names();
                let mut q = scene.robots()[robot].joint_positions().to_vec();
                for (joint, value) in over.iter().chain(posture) {
                    let Some(qi) = names.iter().position(|n| n == joint) else {
                        return Err(SceneError::BadMount(format!(
                            "wheels: posture joint `{joint}` is not an actuated joint of this \
                             robot"
                        )));
                    };
                    q[qi] = *value;
                }
                scene.set_joint_positions_for(robot, q)
            };
            match gear {
                MountGear::Wheels { drive, posture } => {
                    pose(scene, &[], &posture)?;
                    scene.mount_robot_on_wheels(robot, device, offset, drive)?;
                }
                MountGear::WheelLegs {
                    gait,
                    drive,
                    posture,
                } => {
                    // Rolling, this is the posture it travels in. Walking,
                    // the mount stands the legs in the stance over it, and
                    // the rest of the machine (a head, an arm) keeps it.
                    pose(scene, &gait.stance, &posture)?;
                    scene.mount_robot_with_gear(robot, device, offset, Some(gait), Some(drive))?;
                }
                MountGear::Legs(gait) => {
                    scene.mount_robot_with(robot, device, offset, Some(gait))?
                }
                MountGear::Rigid => scene.mount_robot_with(robot, device, offset, None)?,
            }
            if let Some(reference) = reference {
                scene.set_mount_reference(robot, reference)?;
            }
            if !spin.is_empty() {
                scene.set_mount_spin(robot, spin.clone())?;
            }
            Ok(())
        });
        if result.is_ok() {
            botrail_session::emit_state(self);
        }
        result
    }

    pub fn set_tcp_target_for(
        &self,
        robot: usize,
        link: &str,
        pose: &PoseMsg,
        options: &IkOptions,
        group: Option<&str>,
    ) -> Result<botrail_kin::IkResult, String> {
        botrail_session::set_tcp_target_for(self, robot, link, pose, options, group)
    }

    // ------------------------------------------------------------ obstacles

    pub fn add_obstacle(
        &self,
        name: &str,
        geometry: Geometry,
        pose: Isometry3<f64>,
    ) -> Result<String, SceneError> {
        botrail_session::add_obstacle(self, name, geometry, pose)
    }

    /// Adds many obstacles with one broadcast; returns the final names.
    pub fn add_obstacles(&self, batch: Vec<ObstacleSpec>) -> Result<Vec<String>, SceneError> {
        botrail_session::add_obstacles(self, batch)
    }

    pub fn remove_obstacle(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_obstacle(self, name)
    }

    pub fn add_carve_stages(
        &self,
        stages: Vec<(String, Geometry, botrail_scene::ObstacleCollider)>,
        pose: Isometry3<f64>,
        material: botrail_scene::Material,
    ) -> Vec<String> {
        botrail_session::add_carve_stages(self, stages, pose, material)
    }

    pub fn add_display_stages(
        &self,
        stages: Vec<(String, Geometry, botrail_scene::ObstacleCollider)>,
        pose: Isometry3<f64>,
        material: botrail_scene::Material,
        legend: Option<botrail_scene::Legend>,
    ) -> Vec<String> {
        botrail_session::add_display_stages(self, stages, pose, material, legend)
    }

    pub fn add_shape_stages(
        &self,
        stages: Vec<botrail_session::ShapeStage>,
        pose: Isometry3<f64>,
        legend: Option<botrail_scene::Legend>,
    ) -> Vec<String> {
        botrail_session::add_shape_stages(self, stages, pose, legend)
    }

    pub fn emit_timeline(
        &self,
        scene: &Scene,
        timeline: &botrail_scene::rollout::SequenceTimeline,
    ) {
        botrail_session::emit_timeline(self, scene, timeline);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn show_display_mesh(
        &self,
        name: &str,
        geometry: Geometry,
        pose: Isometry3<f64>,
        collider: botrail_scene::ObstacleCollider,
        material: botrail_scene::Material,
        legend: Option<botrail_scene::Legend>,
        hides: Option<&str>,
    ) -> Result<String, SceneError> {
        botrail_session::show_display_mesh(
            self, name, geometry, pose, collider, material, legend, hides,
        )
    }

    pub fn set_obstacle_enabled(&self, name: &str, enabled: bool) -> Result<(), SceneError> {
        botrail_session::set_obstacle_enabled(self, name, enabled)
    }

    pub fn set_obstacle_color(
        &self,
        name: &str,
        color: Option<[f32; 3]>,
    ) -> Result<(), SceneError> {
        botrail_session::set_obstacle_color(self, name, color)
    }

    pub fn set_obstacle_visible(&self, name: &str, visible: bool) -> Result<(), SceneError> {
        botrail_session::set_obstacle_visible(self, name, visible)
    }

    pub fn set_obstacle_walkable(&self, name: &str, walkable: bool) -> Result<(), SceneError> {
        botrail_session::set_obstacle_walkable(self, name, walkable)
    }

    pub fn set_obstacle_stopper(&self, name: &str, stopper: bool) -> Result<(), SceneError> {
        botrail_session::set_obstacle_stopper(self, name, stopper)
    }

    pub fn set_obstacle_material(
        &self,
        name: &str,
        material: Option<botrail_scene::Material>,
    ) -> Result<(), SceneError> {
        botrail_session::set_obstacle_material(self, name, material)
    }

    pub fn set_obstacle_legend(
        &self,
        name: &str,
        legend: Option<botrail_scene::Legend>,
    ) -> Result<(), SceneError> {
        botrail_session::set_obstacle_legend(self, name, legend)
    }

    pub fn set_obstacle_physics(
        &self,
        name: &str,
        physics: Option<botrail_physics::BodyProps>,
    ) -> Result<(), SceneError> {
        botrail_session::set_obstacle_physics(self, name, physics)
    }

    pub fn obstacle_physics(&self, name: &str) -> Option<botrail_physics::BodyProps> {
        self.with_scene(|scene| scene.obstacle_physics(name).ok().flatten().cloned())
    }

    pub fn set_obstacle_pose(&self, name: &str, pose: Isometry3<f64>) -> Result<(), SceneError> {
        botrail_session::set_obstacle_pose(self, name, pose)
    }

    /// `(metalness, roughness)` of an obstacle, when one was authored.
    pub fn obstacle_material(&self, name: &str) -> Result<Option<(f32, f32)>, SceneError> {
        self.with_scene(|scene| {
            let obstacle = scene
                .obstacles()
                .iter()
                .find(|o| o.name == name)
                .ok_or_else(|| SceneError::UnknownObstacle(name.to_string()))?;
            Ok(obstacle.material.map(|m| (m.metalness, m.roughness)))
        })
    }

    /// The surface pattern of an obstacle's material, by name, when it has one.
    pub fn obstacle_finish(&self, name: &str) -> Result<Option<String>, SceneError> {
        self.with_scene(|scene| {
            let obstacle = scene
                .obstacles()
                .iter()
                .find(|o| o.name == name)
                .ok_or_else(|| SceneError::UnknownObstacle(name.to_string()))?;
            Ok(obstacle
                .material
                .and_then(|m| m.finish)
                .map(|f| f.as_str().to_string()))
        })
    }

    pub fn obstacle_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.obstacles().iter().map(|o| o.name.clone()).collect())
    }

    /// World pose of an obstacle as `(position, quaternion_xyzw)`.
    pub fn obstacle_pose(&self, name: &str) -> Option<PoseArrays> {
        self.with_scene(|scene| {
            let o = scene.obstacles().iter().find(|o| o.name == name)?;
            let t = o.pose.translation;
            let q = o.pose.rotation.coords;
            Some(([t.x, t.y, t.z], [q.x, q.y, q.z, q.w]))
        })
    }

    pub fn obstacle_bounds(&self, name: &str) -> Option<([f64; 3], [f64; 3])> {
        self.with_scene(|scene| scene.obstacle_bounds(name))
    }

    /// The size of a box obstacle in its own frame; the inner `None` is
    /// an obstacle of another shape, the outer one a name that is not an
    /// obstacle.
    pub fn obstacle_box(&self, name: &str) -> Option<Option<[f64; 3]>> {
        self.with_scene(|scene| {
            let o = scene.obstacles().iter().find(|o| o.name == name)?;
            Some(match &o.geometry {
                botrail_model::Geometry::Box { size } => Some([size.x, size.y, size.z]),
                _ => None,
            })
        })
    }

    /// Renames a robot instance; the new name is uniquified against the
    /// others. Returns the name it actually got.
    pub fn rename_robot(&self, robot: usize, name: &str) -> String {
        botrail_session::rename_robot(self, robot, name)
    }

    /// Excuses a link pair of two *different* robots from collision
    /// checking (shared mount plates, deliberately touching fixtures).
    /// Names are resolved against the scene; `Err` describes what was not
    /// found.
    pub fn allow_inter_robot_collision(
        &self,
        robot_a: &str,
        link_a: &str,
        robot_b: &str,
        link_b: &str,
    ) -> Result<(), String> {
        let resolved = self.with_scene(|scene| {
            let robot = |name: &str| {
                scene.robot_index(name).ok_or_else(|| {
                    let names: Vec<_> = scene.robots().iter().map(|r| &r.name).collect();
                    format!("unknown robot `{name}` (robots: {names:?})")
                })
            };
            let (ia, ib) = (robot(robot_a)?, robot(robot_b)?);
            if ia == ib {
                return Err(format!(
                    "`{robot_a}` is on both sides: this excuses a pair of *different* robots, \
                     and a robot's own links are governed by its self-collision matrix"
                ));
            }
            let link = |r: usize, name: &str| {
                scene.robots()[r].model.link_index(name).ok_or_else(|| {
                    format!("robot `{}` has no link `{name}`", scene.robots()[r].name)
                })
            };
            Ok(((ia, link(ia, link_a)?), (ib, link(ib, link_b)?)))
        })?;
        botrail_session::allow_inter_robot_collision(self, resolved.0, resolved.1);
        Ok(())
    }

    /// `None` for an unknown obstacle; `Some(None)` for one with no colour.
    pub fn obstacle_color(&self, name: &str) -> Option<Option<[f32; 3]>> {
        self.with_scene(|scene| {
            let o = scene.obstacles().iter().find(|o| o.name == name)?;
            Some(o.color)
        })
    }

    pub fn attach_obstacle_to(
        &self,
        robot: usize,
        group: Option<&str>,
        name: &str,
        link: Option<&str>,
        touch_links: Option<&[String]>,
    ) -> Result<(), SceneError> {
        botrail_session::attach_obstacle_to(self, robot, group, name, link, touch_links)
    }

    /// Pure query — no broadcast: the scene is read at its current pose.
    pub fn grasp_close(
        &self,
        robot: usize,
        object: &str,
        joints: Option<&[String]>,
        closed: Option<&[(String, f64)]>,
        clearance: f64,
    ) -> Result<Vec<(String, f64)>, SceneError> {
        self.with_scene(|scene| scene.grasp_close(robot, object, joints, closed, clearance))
    }

    /// Physics-only annotation — nothing visual changes, so no broadcast.
    pub fn set_link_material(
        &self,
        robot: usize,
        link: &str,
        friction: Option<f64>,
        restitution: Option<f64>,
    ) -> Result<(), SceneError> {
        self.with_scene(|scene| scene.set_link_material(robot, link, friction, restitution))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn set_gripper_drive(
        &self,
        robot: usize,
        joints: Option<&[String]>,
        max_force: Option<f64>,
        stiffness: Option<f64>,
        damping: Option<f64>,
        finger_mass: Option<f64>,
    ) -> Result<(), SceneError> {
        self.with_scene(|scene| {
            scene.set_gripper_drive(robot, joints, max_force, stiffness, damping, finger_mass)
        })
    }

    /// A grasp bound to a coil — plant behaviour, nothing visual: no
    /// broadcast.
    #[allow(clippy::too_many_arguments)]
    pub fn bind_grasp(
        &self,
        signal: &str,
        robot: usize,
        link: Option<&str>,
        group: Option<&str>,
        parts: Option<&[String]>,
        reach_m: Option<f64>,
        touch_links: Option<&[String]>,
    ) -> Result<(), SceneError> {
        self.with_scene(|scene| {
            scene.bind_grasp(signal, robot, link, group, parts, reach_m, touch_links)
        })
    }

    pub fn unbind_grasp(&self, signal: &str) -> Result<(), SceneError> {
        self.with_scene(|scene| scene.unbind_grasp(signal))
    }

    pub fn grasp_bindings(&self) -> Vec<botrail_scene::grasp::GraspBinding> {
        self.with_scene(|scene| scene.grasp_bindings().to_vec())
    }

    #[allow(clippy::too_many_arguments)]
    pub fn set_robot_dynamics(
        &self,
        robot: usize,
        dynamic: bool,
        max_force: Option<f64>,
        damping: Option<f64>,
        mass_floor: Option<f64>,
        armature: Option<f64>,
        floating: Option<bool>,
    ) -> Result<(), SceneError> {
        self.with_scene(|scene| {
            scene.set_robot_dynamics_with(
                robot, dynamic, max_force, damping, mass_floor, armature, floating,
            )
        })
    }

    pub fn robot_dynamics(&self, robot: usize) -> bool {
        self.snapshot().robot_dynamics(robot).is_some()
    }

    pub fn detach_obstacle(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::detach_obstacle(self, name)
    }

    /// Attached obstacles as (object, carrying link name) pairs.
    pub fn attachments(&self) -> Vec<(String, String)> {
        self.with_scene(|scene| {
            scene
                .attachments()
                .iter()
                .map(|a| {
                    (
                        a.object.clone(),
                        scene.robots()[a.robot].model.links[a.link].name.clone(),
                    )
                })
                .collect()
        })
    }

    // ----------------------------------------------------- allowed contacts

    pub fn allow_link_obstacle_contact(
        &self,
        robot: usize,
        link: usize,
        obstacle: &str,
    ) -> Result<(), SceneError> {
        self.with_scene(|scene| scene.allow_link_obstacle_contact(robot, link, obstacle))
    }

    pub fn disallow_link_obstacle_contact(
        &self,
        robot: usize,
        link: usize,
        obstacle: &str,
    ) -> bool {
        self.with_scene(|scene| scene.disallow_link_obstacle_contact(robot, link, obstacle))
    }

    pub fn allow_object_obstacle_contact(
        &self,
        object: &str,
        obstacle: &str,
        window: Option<botrail_scene::ContactWindow>,
    ) -> Result<(), SceneError> {
        self.with_scene(|scene| scene.allow_object_obstacle_contact(object, obstacle, window))
    }

    pub fn disallow_object_obstacle_contact(&self, object: &str, obstacle: &str) -> bool {
        self.with_scene(|scene| scene.disallow_object_obstacle_contact(object, obstacle))
    }

    // ------------------------------------------------------------ toolpaths

    pub fn add_toolpath(&self, tp: botrail_scene::toolpath::Toolpath) {
        botrail_session::upsert_toolpath(self, tp);
    }

    // Applicators and brushes are authoring data the studio does not (yet)
    // draw, so they go straight to the scene: no broadcast.
    pub fn define_applicator(
        &self,
        name: &str,
        applicator: botrail_scene::coat::Applicator,
    ) -> Result<(), String> {
        self.with_scene(|scene| {
            scene
                .define_applicator(name, applicator)
                .map_err(|e| e.to_string())
        })
    }

    pub fn define_brush(&self, brush: botrail_scene::coat::Brush) -> Result<(), String> {
        self.with_scene(|scene| scene.define_brush(brush).map_err(|e| e.to_string()))
    }

    pub fn remove_applicator(&self, name: &str) -> bool {
        self.with_scene(|scene| scene.remove_applicator(name))
    }

    pub fn remove_brush(&self, name: &str) -> bool {
        self.with_scene(|scene| scene.remove_brush(name))
    }

    pub fn applicator_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.applicators().iter().map(|(n, _)| n.clone()).collect())
    }

    pub fn brush_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.brushes().iter().map(|b| b.name.clone()).collect())
    }

    pub fn brush(&self, name: &str) -> Option<botrail_scene::coat::Brush> {
        self.with_scene(|scene| scene.brush(name).cloned())
    }

    pub fn remove_toolpath(&self, name: &str) -> bool {
        botrail_session::remove_toolpath(self, name)
    }

    pub fn set_toolpath_marks(
        &self,
        name: &str,
        marks: Vec<botrail_scene::PathMark>,
    ) -> Result<(), String> {
        botrail_session::set_toolpath_marks(self, name, marks)
    }

    pub fn toolpath_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.toolpaths().iter().map(|t| t.name.clone()).collect())
    }

    // ---------------------------------------------------------- NC machines

    // A machine's control and its part programs: what the studio's NC
    // panel lists, so every change of a table or a program is rebroadcast.
    pub fn define_nc_machine(&self, machine: botrail_scene::nc::NcMachine) -> Result<(), String> {
        let done =
            self.with_scene(|scene| scene.define_nc_machine(machine).map_err(|e| e.to_string()));
        botrail_session::emit_nc(self);
        done
    }

    pub fn remove_nc_machine(&self, robot: &str) -> bool {
        let removed = self.with_scene(|scene| scene.remove_nc_machine(robot));
        botrail_session::emit_nc(self);
        removed
    }

    pub fn nc_machine(&self, robot: &str) -> Option<botrail_scene::nc::NcMachine> {
        self.with_scene(|scene| scene.nc_machine(robot).cloned())
    }

    pub fn nc_machine_names(&self) -> Vec<String> {
        self.with_scene(|scene| {
            scene
                .nc_machines()
                .iter()
                .map(|m| m.robot.clone())
                .collect()
        })
    }

    pub fn nc_axes(
        &self,
        machine: &botrail_scene::nc::NcMachine,
    ) -> Result<(usize, [usize; 3], botrail_scene::nc::NcAxes), String> {
        self.with_scene(|scene| scene.nc_axes(machine).map_err(|e| e.to_string()))
    }

    /// The machine's tool changer on its robot's joints, if it has one.
    pub fn nc_changer(
        &self,
        machine: &botrail_scene::nc::NcMachine,
    ) -> Result<Option<(usize, usize, [f64; 2])>, String> {
        self.with_scene(|scene| scene.nc_changer(machine).map_err(|e| e.to_string()))
    }

    pub fn set_work_offset(
        &self,
        machine: &str,
        name: &str,
        xyz: Option<[f64; 3]>,
    ) -> Result<(), String> {
        let done = self.with_scene(|scene| {
            scene
                .set_work_offset(machine, name, xyz)
                .map_err(|e| e.to_string())
        });
        botrail_session::emit_nc(self);
        done
    }

    pub fn set_nc_tool(
        &self,
        machine: &str,
        number: u32,
        tool: Option<botrail_scene::nc::NcTool>,
    ) -> Result<(), String> {
        let done = self.with_scene(|scene| {
            scene
                .set_nc_tool(machine, number, tool)
                .map_err(|e| e.to_string())
        });
        botrail_session::emit_nc(self);
        done
    }

    pub fn add_nc_program(&self, program: botrail_scene::nc::NcProgram) {
        self.with_scene(|scene| scene.add_nc_program(program));
        botrail_session::emit_nc(self);
    }

    pub fn remove_nc_program(&self, name: &str) -> bool {
        let removed = self.with_scene(|scene| scene.remove_nc_program(name));
        botrail_session::emit_nc(self);
        removed
    }

    pub fn nc_program(&self, name: &str) -> Option<String> {
        self.with_scene(|scene| scene.nc_program(name).map(|p| p.text.clone()))
    }

    pub fn nc_program_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.nc_programs().iter().map(|p| p.name.clone()).collect())
    }

    pub fn nc_dry_run(
        &self,
        machine: &str,
        program: &str,
        carrier: &str,
        riders: &[String],
        start: Option<&[f64]>,
    ) -> Result<(botrail_scene::rollout::SequenceTimeline, Scene), String> {
        self.with_scene(|scene| {
            scene
                .nc_dry_run(machine, program, carrier, riders, start)
                .map(|timeline| (timeline, scene.clone()))
                .map_err(|e| e.to_string())
        })
    }

    pub fn plan_nc_program(
        &self,
        machine: &str,
        program: &str,
        start: Option<&[f64]>,
        block: Option<usize>,
    ) -> Result<botrail_scene::nc::PlannedProgram, String> {
        self.with_scene(|scene| {
            scene
                .plan_nc_program(machine, program, start, block)
                .map_err(|e| e.to_string())
        })
    }

    pub fn nc_outline(
        &self,
        machine: &str,
        program: &str,
        start: Option<&[f64]>,
    ) -> Result<Vec<botrail_scene::nc::NcBlock>, String> {
        self.with_scene(|scene| {
            scene
                .nc_outline(machine, program, start)
                .map_err(|e| e.to_string())
        })
    }

    pub fn set_nc_m_code(
        &self,
        machine: &str,
        code: u32,
        what: Option<String>,
    ) -> Result<(), String> {
        let done = self.with_scene(|scene| {
            scene
                .set_nc_m_code(machine, code, what)
                .map_err(|e| e.to_string())
        });
        botrail_session::emit_nc(self);
        done
    }

    pub fn plan_toolpath(
        &self,
        name: &str,
        robot: usize,
        tcp: Option<usize>,
        options: &botrail_scene::toolpath::ToolpathOptions,
    ) -> Result<botrail_scene::toolpath::PlannedToolpath, String> {
        self.with_scene(|scene| {
            scene
                .plan_toolpath(name, robot, tcp, options)
                .map_err(|e| e.to_string())
        })
    }

    pub fn check_toolpath(
        &self,
        name: &str,
        robot: usize,
        tcp: Option<usize>,
        options: &botrail_scene::toolpath::ToolpathOptions,
    ) -> Result<botrail_scene::toolpath::ToolpathReport, String> {
        self.with_scene(|scene| {
            scene
                .check_toolpath(name, robot, tcp, options)
                .map_err(|e| e.to_string())
        })
    }

    pub fn check_paint(
        &self,
        name: &str,
        target: &str,
        limits: &botrail_scene::coat::PaintLimits,
        options: &botrail_scene::toolpath::ToolpathOptions,
    ) -> Result<botrail_scene::coat::PaintReport, String> {
        self.with_scene(|scene| {
            scene
                .check_paint(name, target, limits, options)
                .map_err(|e| e.to_string())
        })
    }

    /// Wraps a trajectory as a single-robot timeline plus the scene
    /// snapshot its consumers (USD export, clearance re-scan) need.
    pub fn timeline_from_trajectory(
        &self,
        robot: usize,
        trajectory: &botrail_traj::JointTrajectory,
        label: &str,
    ) -> (botrail_scene::rollout::SequenceTimeline, Scene) {
        self.with_scene(|scene| {
            (
                scene.timeline_from_trajectory(robot, trajectory, label),
                scene.clone(),
            )
        })
    }

    /// Stores a timeline as the session's latest bake and broadcasts it
    /// to connected studios — what a live rollout does at `finish`, so an
    /// episode driven from Python plays back (and downloads as USD) like
    /// a batch bake. The message is only built when someone listens.
    pub fn publish_timeline(
        &self,
        snapshot: &Scene,
        timeline: &botrail_scene::rollout::SequenceTimeline,
        name: &str,
    ) {
        self.store_baked(snapshot, timeline);
        if !self.has_listeners() {
            return;
        }
        self.emit(&ServerMessage::SequenceResult {
            ok: true,
            sequence: name.to_string(),
            scenario: timeline.scenario.clone(),
            error: None,
            // The moving spans' verdicts ride the cycle to the studio's
            // ROUTING tab, each with the time to seek to.
            timeline: Some(botrail_session::timeline_msg_for_studio(snapshot, timeline)),
            planning_time_ms: None,
            stream: None,
        });
    }

    // ------------------------------------------------------------ sequences

    /// Adds or replaces a sequence from its wire-format JSON.
    pub fn upsert_sequence_json(&self, json: &str) -> Result<(), String> {
        let msg: wire::SequenceMsg =
            serde_json::from_str(json).map_err(|e| format!("invalid sequence JSON: {e}"))?;
        botrail_session::upsert_program(self, &msg);
        Ok(())
    }

    pub fn remove_sequence(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_sequence(self, name)
    }

    pub fn sequence_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.sequences().iter().map(|s| s.name.clone()).collect())
    }

    pub fn define_signal(&self, name: &str, initial: bool) {
        botrail_session::define_signal(self, name, initial);
    }

    pub fn remove_signal(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_signal(self, name)
    }

    pub fn define_word(&self, name: &str, initial: f64, integer: bool) -> Result<(), SceneError> {
        botrail_session::define_word(self, name, initial, integer)
    }

    pub fn remove_word(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_word(self, name)
    }

    pub fn upsert_analog(&self, analog: botrail_scene::seq::Analog) -> Result<(), SceneError> {
        botrail_session::upsert_analog(self, analog)
    }

    pub fn remove_analog(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_analog(self, name)
    }

    pub fn signals(&self) -> Vec<(String, bool)> {
        self.with_scene(|scene| {
            scene
                .signals()
                .iter()
                .map(|s| (s.name.clone(), s.initial))
                .collect()
        })
    }

    pub fn upsert_sensor(&self, sensor: botrail_scene::seq::Sensor) -> Result<(), SceneError> {
        botrail_session::upsert_sensor(self, sensor)
    }

    pub fn upsert_io_node(&self, node: botrail_scene::iomap::IoNode) -> Result<(), SceneError> {
        botrail_session::upsert_io_node(self, node)
    }

    pub fn remove_io_node(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_io_node(self, name)
    }

    pub fn bind_io(&self, binding: botrail_scene::iomap::IoBinding) -> Result<(), SceneError> {
        botrail_session::bind_io(self, binding)
    }

    pub fn unbind_io(
        &self,
        point: &botrail_scene::iomap::IoPointId,
        node: Option<&str>,
    ) -> Result<usize, SceneError> {
        botrail_session::unbind_io(self, point, node)
    }

    pub fn declare_io(&self, decl: botrail_scene::iomap::IoDecl) {
        botrail_session::declare_io(self, decl)
    }

    pub fn undeclare_io(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::undeclare_io(self, name)
    }

    pub fn io_map(&self) -> botrail_scene::iomap::IoMap {
        self.with_scene(|scene| scene.io_map().clone())
    }

    // ------------------------------------------------------------- parts

    pub fn set_part(
        &self,
        target: &str,
        kind: Option<botrail_scene::part::PartTargetKind>,
        part: botrail_scene::part::Part,
    ) -> Result<botrail_scene::part::PartTargetKind, SceneError> {
        botrail_session::set_part(self, target, kind, part)
    }

    pub fn set_item(
        &self,
        name: &str,
        parent: Option<&str>,
        part: botrail_scene::part::Part,
    ) -> Result<(), SceneError> {
        botrail_session::set_item(self, name, parent, part)
    }

    pub fn set_part_generator(
        &self,
        target: &str,
        kind: Option<botrail_scene::part::PartTargetKind>,
        generator: Option<botrail_scene::part::PartGenerator>,
    ) -> Result<(), SceneError> {
        botrail_session::set_part_generator(self, target, kind, generator)
    }

    pub fn remove_part(&self, target: &str) -> Result<(), SceneError> {
        botrail_session::remove_part(self, target)
    }

    pub fn part(&self, target: &str) -> Option<botrail_scene::part::PartEntry> {
        self.with_scene(|scene| scene.part(target).cloned())
    }

    pub fn parts(&self) -> Vec<botrail_scene::part::PartEntry> {
        self.with_scene(|scene| scene.parts().to_vec())
    }

    pub fn bom(&self) -> botrail_scene::part::Bom {
        self.with_scene(|scene| scene.bom())
    }

    pub fn bom_by_unit(&self, depth: usize) -> botrail_scene::part::Bom {
        self.with_scene(|scene| scene.bom_by_unit(depth))
    }

    pub fn auto_assign_io(
        &self,
        sequences: Option<&[&str]>,
        reassign: bool,
    ) -> Result<botrail_scene::iomap::IoReport, botrail_scene::iomap::IoError> {
        botrail_session::auto_assign_io(self, sequences, reassign)
    }

    pub fn remove_sensor(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_sensor(self, name)
    }

    pub fn sensor_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.sensors().iter().map(|s| s.name.clone()).collect())
    }

    pub fn upsert_camera(&self, camera: botrail_scene::seq::Camera) -> Result<(), SceneError> {
        botrail_session::upsert_camera(self, camera)
    }

    pub fn upsert_cameras(
        &self,
        cameras: Vec<botrail_scene::seq::Camera>,
    ) -> Result<(), SceneError> {
        botrail_session::upsert_cameras(self, cameras)
    }

    pub fn remove_camera(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_camera(self, name)
    }

    pub fn camera_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.cameras().iter().map(|c| c.name.clone()).collect())
    }

    pub fn upsert_lidar(&self, lidar: botrail_scene::seq::Lidar) -> Result<(), SceneError> {
        botrail_session::upsert_lidar(self, lidar)
    }

    pub fn remove_lidar(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_lidar(self, name)
    }

    pub fn lidar_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.lidars().iter().map(|l| l.name.clone()).collect())
    }

    /// One simulated sweep plus the scanner's measuring band. `t` sweeps
    /// at that instant of the last bake (the pre-rollout snapshot pair
    /// `store_baked` keeps) instead of the scene as it stands.
    pub fn lidar_scan(
        &self,
        name: &str,
        t: Option<f64>,
        noise: Option<botrail_scene::scan::ScanNoise>,
    ) -> Result<(botrail_scene::scan::LidarScan, [f64; 2]), String> {
        match t {
            None => self.with_scene(|scene| {
                let scan = botrail_scene::scan::lidar_scan(scene, name, noise)
                    .map_err(|e| e.to_string())?;
                Ok((scan, scan_band(scene, name)))
            }),
            Some(t) => {
                let (scene, timeline) = self.baked().ok_or_else(no_bake)?;
                let scan = botrail_scene::scan::lidar_scan_at(&scene, &timeline, name, t, noise)
                    .map_err(|e| e.to_string())?;
                let band = scan_band(&scene, name);
                Ok((scan, band))
            }
        }
    }

    /// One sweep per frame of the export grid over the whole last bake.
    pub fn scan_sweep(
        &self,
        name: &str,
        fps: f64,
        noise: Option<botrail_scene::scan::ScanNoise>,
    ) -> Result<(Vec<botrail_scene::scan::LidarScan>, [f64; 2]), String> {
        let (scene, timeline) = self.baked().ok_or_else(no_bake)?;
        let frames = botrail_scene::scan::scan_sweep(&scene, &timeline, name, fps, noise)
            .map_err(|e| e.to_string())?;
        let band = scan_band(&scene, name);
        Ok((frames, band))
    }

    pub fn add_scenario(&self, scenario: botrail_scene::seq::Scenario) -> Result<(), SceneError> {
        botrail_session::upsert_scenario(self, scenario)
    }

    pub fn remove_scenario(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_scenario(self, name)
    }

    pub fn scenario_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.scenarios().iter().map(|s| s.name.clone()).collect())
    }

    /// An authored-content snapshot (sequence definitions for coverage —
    /// scenario deltas never touch those, so any snapshot serves).
    pub fn authored_snapshot(&self) -> Scene {
        self.with_scene(|scene| scene.clone())
    }

    pub fn add_cut_trace(
        &self,
        name: &str,
        signal: &str,
        robot: &str,
        spin_link: Option<&str>,
    ) -> Result<(), SceneError> {
        botrail_session::add_cut_trace(self, name, signal, robot, spin_link)
    }

    pub fn add_weld_flash(&self, name: &str, signal: &str, robot: &str) -> Result<(), SceneError> {
        botrail_session::add_weld_flash(self, name, signal, robot)
    }

    pub fn add_spin(
        &self,
        name: &str,
        signal: &str,
        robot: &str,
        link: &str,
    ) -> Result<(), SceneError> {
        botrail_session::add_spin(self, name, signal, robot, link)
    }

    pub fn add_lamp(
        &self,
        name: &str,
        signal: &str,
        obstacle: &str,
        color: [f32; 3],
    ) -> Result<(), SceneError> {
        botrail_session::add_lamp(self, name, signal, obstacle, color)
    }

    /// The studio's commands for the live plant session since the last
    /// call, in arrival order.
    pub fn take_plant_commands(&self) -> Vec<botrail_scene::wire::PlantCommandMsg> {
        std::mem::take(
            &mut *self
                .plant_commands
                .lock()
                .expect("plant commands mutex poisoned"),
        )
    }

    pub fn add_spray_cone(
        &self,
        name: &str,
        signal: &str,
        robot: &str,
        length: f64,
        radius: f64,
    ) -> Result<(), SceneError> {
        botrail_session::add_spray_cone(self, name, signal, robot, length, radius)
    }

    pub fn upsert_device(&self, device: botrail_scene::seq::Device) {
        botrail_session::upsert_device(self, device);
    }

    pub fn place_vehicle(&self, device: &str, station: &str) -> Result<(), SceneError> {
        botrail_session::place_vehicle(self, device, station)
    }

    /// Robot `robot` crouched `depth` m (leaned `lean` rad) where it
    /// stands: `(base pose, joints)`, the scene untouched.
    pub fn crouch_pose(
        &self,
        robot: usize,
        depth: f64,
        lean: f64,
    ) -> Result<(PoseArrays, Vec<f64>), SceneError> {
        self.with_scene(|scene| {
            scene
                .crouch_pose(robot, depth, lean)
                .map(|(base, q)| (pose_arrays(&base), q))
        })
    }

    pub fn remove_device(&self, name: &str) -> Result<(), SceneError> {
        botrail_session::remove_device(self, name)
    }

    pub fn device_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.devices().iter().map(|d| d.name.clone()).collect())
    }

    /// Rolls out a sequence (broadcasting the result to the studio) and
    /// returns the timeline plus the snapshot it ran against.
    /// Rolls out several sequences concurrently (one PLC scan advances
    /// every program, in list order); one timeline comes back. Under a
    /// scenario, the returned snapshot is the *applied* one — the world
    /// the timeline actually ran in, which is what its FK, USD export,
    /// and clearance checks must read.
    pub fn simulate_sequences(
        &self,
        names: &[&str],
        scenario: Option<&str>,
        options: &botrail_scene::rollout::RolloutOptions,
    ) -> Result<(botrail_scene::rollout::SequenceTimeline, Scene), String> {
        self.simulate_sequences_with(names, scenario, options, None)
    }

    /// [`simulate_sequences`](Self::simulate_sequences) with an injected
    /// physics backend (design-physics.md).
    pub fn simulate_sequences_with(
        &self,
        names: &[&str],
        scenario: Option<&str>,
        options: &botrail_scene::rollout::RolloutOptions,
        backend: Option<Box<dyn botrail_physics::PhysicsBackend>>,
    ) -> Result<(botrail_scene::rollout::SequenceTimeline, Scene), String> {
        self.simulate_sequences_driven(names, scenario, options, backend, Vec::new())
    }

    /// [`simulate_sequences_with`](Self::simulate_sequences_with) with
    /// registered policies for the sequences' `Policy` steps.
    pub fn simulate_sequences_driven(
        &self,
        names: &[&str],
        scenario: Option<&str>,
        options: &botrail_scene::rollout::RolloutOptions,
        backend: Option<Box<dyn botrail_physics::PhysicsBackend>>,
        policies: Vec<(String, Box<dyn botrail_scene::rl::PolicyDriver>)>,
    ) -> Result<(botrail_scene::rollout::SequenceTimeline, Scene), String> {
        let scenario = scenario.filter(|s| *s != botrail_scene::seq::BASELINE_SCENARIO);
        let mut snapshot = self.snapshot();
        if let Some(scenario) = scenario {
            snapshot
                .apply_scenario(scenario)
                .map_err(|e| e.to_string())?;
        }
        let timeline = botrail_session::simulate_sequences_and_emit_driven(
            self, names, scenario, options, backend, policies,
        )?;
        self.take_cloth_errors()?;
        Ok((timeline, snapshot))
    }

    /// Bakes `duration` seconds of the cell with no program at all
    /// (design-world-physics.md W0), broadcasting the result to the
    /// studio like a sequence bake. Returns the timeline plus the
    /// snapshot it ran against.
    pub fn simulate_physics(
        &self,
        duration: f64,
        scenario: Option<&str>,
        options: &botrail_scene::rollout::RolloutOptions,
        backend: Option<Box<dyn botrail_physics::PhysicsBackend>>,
    ) -> Result<(botrail_scene::rollout::SequenceTimeline, Scene), String> {
        let scenario = scenario.filter(|s| *s != botrail_scene::seq::BASELINE_SCENARIO);
        let mut snapshot = self.snapshot();
        if let Some(scenario) = scenario {
            snapshot
                .apply_scenario(scenario)
                .map_err(|e| e.to_string())?;
        }
        let timeline = botrail_session::simulate_physics_and_emit_with(
            self, duration, scenario, options, backend,
        )?;
        Ok((timeline, snapshot))
    }

    // ------------------------------------------------------------ usd export

    /// Bakes a trajectory into a USD animation layer at `path`: robot link
    /// transforms as timeSamples (USD-sourced robots reference their stage,
    /// URDF robots are authored from the model), every obstacle as a prim,
    /// and grasped objects riding the arm on sampled tracks. Returns
    /// exporter warnings.
    pub fn export_trajectory_usd(
        &self,
        robot: usize,
        traj: &botrail_traj::JointTrajectory,
        path: &std::path::Path,
        fps: f64,
    ) -> Result<Vec<String>, String> {
        if !(fps.is_finite() && fps > 0.0) {
            return Err(format!("fps must be positive, got {fps}"));
        }
        let scene = self.snapshot();
        let duration = traj.duration();
        // Frame times on the fps grid, plus the exact final time.
        let mut times = Vec::new();
        let mut k = 0u64;
        loop {
            let t = k as f64 / fps;
            if t >= duration - 1e-9 {
                break;
            }
            times.push(t);
            k += 1;
        }
        times.push(duration);

        let mut link_poses = Vec::with_capacity(times.len());
        for &t in &times {
            let poses = scene
                .fk_for(robot, &traj.sample(t))
                .map_err(|e| e.to_string())?;
            link_poses.push(poses);
        }
        // Objects held by *this* robot ride its trajectory; everything else
        // (including other robots' cargo) stays at its current pose.
        let objects: Vec<botrail_usd::export::ObjectSpec> = scene
            .obstacles()
            .iter()
            // A collision proxy is not part of the picture: the export
            // is what someone opens in usdview, and hidden means hidden.
            .filter(|o| o.visible)
            .map(|o| {
                let track = match scene.attachment(&o.name).filter(|a| a.robot == robot) {
                    Some(att) => botrail_usd::export::PoseTrack::Sampled(
                        link_poses.iter().map(|p| p[att.link] * att.grasp).collect(),
                    ),
                    None => botrail_usd::export::PoseTrack::Static(o.pose),
                };
                botrail_usd::export::ObjectSpec {
                    material: o.material.map(|m| botrail_usd::export::SurfaceMaterial {
                        metalness: m.metalness,
                        roughness: m.roughness,
                        opacity: m.opacity,
                    }),
                    visual_asset: o.visual_asset.clone(),
                    name: o.name.clone(),
                    geometry: o.geometry.clone(),
                    track,
                    color: o.color,
                    visible: Vec::new(),
                    physics: scene.resolved_body_props(&o.name).map(|props| {
                        botrail_usd::export::PhysicsSpec {
                            dynamic: props.kind == botrail_physics::BodyKind::Dynamic,
                            mass: (props.kind == botrail_physics::BodyKind::Dynamic)
                                .then_some(props.mass)
                                .flatten(),
                            friction: props.material.friction,
                            restitution: props.material.restitution,
                        }
                    }),
                }
            })
            .collect();
        let joint_samples: Vec<Vec<f64>> = times.iter().map(|&t| traj.sample(t)).collect();
        // A sole robot exports under the historical `Robot` prim (byte
        // compatibility); named instances appear once several exist.
        let name = if scene.robots().len() == 1 {
            "Robot".to_string()
        } else {
            scene.robots()[robot].name.clone()
        };
        let robots = [botrail_usd::export::RobotAnimation {
            name: &name,
            model: &scene.robots()[robot].model,
            link_poses: &link_poses,
            joint_samples: Some(&joint_samples),
        }];
        let input = botrail_usd::export::AnimationInput {
            robots: &robots,
            times: &times,
            objects: &objects,
            curves: &[],
            cameras: &[],
            cloths: &[],
            ropes: &[],
        };
        let options = botrail_usd::export::ExportOptions {
            fps,
            ..Default::default()
        };
        botrail_usd::export::write_animation(path, &input, &options).map_err(|e| e.to_string())
    }

    /// Writes the scene as it stands to a static USD layer at `path`:
    /// robots at their current joint positions, visible obstacles at
    /// their poses, toolpath overlays and cameras. Returns exporter
    /// warnings.
    pub fn export_scene_usd(&self, path: &std::path::Path) -> Result<Vec<String>, String> {
        let scene = self.snapshot();
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_else(|| "scene".to_string());
        let exported = botrail_session::usd::bake_scene(&scene, &stem)?;
        botrail_usd::export::write_exported(path, exported).map_err(|e| e.to_string())
    }

    /// Writes the scene as it stands to a *simulation* stage at `path`:
    /// the world of `physics_plan(options)` in UsdPhysics (see
    /// `botrail_session::usd::bake_simulation`). Returns exporter warnings.
    pub fn export_simulation_usd(
        &self,
        path: &std::path::Path,
        options: &botrail_scene::rollout::PhysicsOptions,
    ) -> Result<Vec<String>, String> {
        let scene = self.snapshot();
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_else(|| "scene".to_string());
        let exported = botrail_session::usd::bake_simulation(&scene, options, &stem)?;
        botrail_usd::export::write_exported(path, exported).map_err(|e| e.to_string())
    }

    /// Loads a baked USD recording (an Isaac Sim capture or a botrail
    /// export), lifts it onto the scene's robot, broadcasts the playable
    /// timeline to the studio, and returns
    /// `(mode, duration, warnings, moving-object names)`.
    #[allow(clippy::type_complexity)]
    pub fn play_usd_animation(
        &self,
        path: &std::path::Path,
        force_transforms: bool,
        robot_roots: Vec<(String, String)>,
    ) -> Result<(String, f64, Vec<String>, Vec<String>), String> {
        let scene = self.snapshot();
        // Only what the scene draws. A recording is the animation of the
        // visible world — `export_usd` omits invisible obstacles — so
        // asking for a prim for a hidden collision proxy is asking for a
        // warning per proxy, and a workpiece ships dozens of them.
        let obstacle_names: Vec<String> = scene
            .obstacles()
            .iter()
            .filter(|o| o.visible)
            .map(|o| o.name.clone())
            .collect();
        let robots: Vec<(String, &botrail_model::RobotModel)> = scene
            .robots()
            .iter()
            .map(|r| (r.name.clone(), r.model.as_ref()))
            .collect();
        let options = botrail_usd::recording::RecordingImportOptions {
            search_paths: Vec::new(),
            force_transforms,
            robot_roots,
        };
        let source = path.display().to_string();
        match botrail_usd::recording::import_recording(path, &robots, &obstacle_names, &options) {
            Ok(rec) => {
                use botrail_usd::recording::RecordingMode;
                // The reported mode summarizes all robots.
                let mode = match (
                    rec.robots
                        .iter()
                        .all(|r| r.mode == RecordingMode::JointState),
                    rec.robots
                        .iter()
                        .all(|r| r.mode == RecordingMode::Transforms),
                ) {
                    (true, _) => "joint_state".to_string(),
                    (_, true) => "transforms".to_string(),
                    _ => "mixed".to_string(),
                };
                let duration = rec.times.last().copied().unwrap_or(0.0);
                let track_names: Vec<String> =
                    rec.object_tracks.iter().map(|(n, ..)| n.clone()).collect();
                let timeline = wire::TimelineMsg {
                    route_findings: Vec::new(),
                    duration,
                    // Recordings replay captured link/object poses; the
                    // vehicle frame was not captured, so mounted sensors
                    // draw at the parked frame here.
                    vehicles: Vec::new(),
                    cloths: Vec::new(),
                    ropes: Vec::new(),
                    readings: None,
                    contacts: Vec::new(),
                    physics: None,
                    robots: rec
                        .robots
                        .iter()
                        .enumerate()
                        .map(|(i, r)| wire::RobotTimelineMsg {
                            // Joint values alone cannot place a robot whose
                            // base moved — a recorded AMR would replay with
                            // its arm left behind at the parked base. The
                            // root link's recorded pose *is* the base, so
                            // send it whenever it actually moves.
                            base: {
                                let root = scene.robots()[i].model.root_link;
                                let first = r.link_poses.first().map(|f| f[root]);
                                let moves = first.is_some_and(|a| {
                                    r.link_poses.iter().any(|f| {
                                        (f[root].translation.vector - a.translation.vector).norm()
                                            > 1e-9
                                            || f[root].rotation.angle_to(&a.rotation) > 1e-9
                                    })
                                });
                                if moves && r.mode == RecordingMode::JointState {
                                    r.link_poses
                                        .iter()
                                        .map(|f| wire::PoseMsg::from(&f[root]))
                                        .collect()
                                } else {
                                    Vec::new()
                                }
                            },
                            name: r.name.clone(),
                            trajectory: wire::TrajectoryMsg {
                                duration,
                                times: rec.times.clone(),
                                joint_positions: r.joint_samples.clone().unwrap_or_default(),
                                link_poses: match r.mode {
                                    // Joint mode rides the joint-playback path.
                                    RecordingMode::JointState => None,
                                    RecordingMode::Transforms => Some(
                                        r.link_poses
                                            .iter()
                                            .map(|frame| {
                                                frame.iter().map(wire::PoseMsg::from).collect()
                                            })
                                            .collect(),
                                    ),
                                },
                                object_tracks: None,
                            },
                            moves: Vec::new(),
                        })
                        .collect(),
                    objects: rec
                        .object_tracks
                        .iter()
                        .map(|(name, poses, visible)| {
                            let poses: Vec<wire::PoseMsg> =
                                poses.iter().map(wire::PoseMsg::from).collect();
                            let shown = visible.iter().all(|v| *v);
                            // A track that never moves and is always shown
                            // is its one pose; every other one goes with
                            // the samples that say something — the same
                            // as the baked-timeline path.
                            if shown && poses.len() > 1 && poses.iter().all(|p| *p == poses[0]) {
                                return wire::ObjectTrackMsg {
                                    name: name.clone(),
                                    poses: poses[..1].to_vec(),
                                    visible: Vec::new(),
                                    at: Vec::new(),
                                    shown: Vec::new(),
                                };
                            }
                            let track = wire::ObjectTrackMsg {
                                name: name.clone(),
                                poses,
                                visible: if shown { Vec::new() } else { visible.clone() },
                                at: Vec::new(),
                                shown: Vec::new(),
                            };
                            // … counted on the robots' clock: a recording
                            // without a robot keeps a pose a sample, for the
                            // client to count its clock by.
                            if rec.robots.is_empty() {
                                track
                            } else {
                                track.sparse()
                            }
                        })
                        .collect(),
                    step_spans: Vec::new(),
                    signals: Vec::new(),
                    words: Vec::new(),
                    branches: Vec::new(),
                };
                let msg = ServerMessage::RecordingResult {
                    ok: true,
                    source,
                    error: None,
                    mode: Some(mode.to_string()),
                    warnings: rec.warnings.clone(),
                    timeline: Some(timeline),
                };
                self.with_scene(|_live| {
                    *self
                        .last_recording
                        .lock()
                        .expect("recording mutex poisoned") =
                        Some(serde_json::to_string(&msg).expect("wire types serialize infallibly"));
                    self.emit(&msg);
                });
                Ok((mode.to_string(), duration, rec.warnings, track_names))
            }
            Err(e) => {
                self.emit(&ServerMessage::RecordingResult {
                    ok: false,
                    source,
                    error: Some(e.to_string()),
                    mode: None,
                    warnings: Vec::new(),
                    timeline: None,
                });
                Err(e.to_string())
            }
        }
    }

    // ------------------------------------------------------------ collision

    /// Colliding pairs as ((kind, name), (kind, name)) tuples.
    pub fn collision_pairs(&self) -> Vec<((String, String), (String, String))> {
        self.with_scene(|scene| {
            let describe = |id: botrail_collide::ColliderId| match id {
                botrail_collide::ColliderId::Link { robot, link } => (
                    "link".to_string(),
                    scene.robots()[robot].model.links[link].name.clone(),
                ),
                botrail_collide::ColliderId::Obstacle(k) => {
                    ("obstacle".to_string(), scene.obstacles()[k].name.clone())
                }
                botrail_collide::ColliderId::Route(k) => {
                    ("route".to_string(), scene.route_collider_name(k))
                }
                // Remapped to obstacle ids by Scene before pairs get here.
                botrail_collide::ColliderId::Attached(_) => {
                    unreachable!("attached ids are remapped by Scene")
                }
            };
            scene
                .check_collisions()
                .into_iter()
                .map(|p| (describe(p.a), describe(p.b)))
                .collect()
        })
    }

    pub fn min_obstacle_distance(&self) -> Option<f64> {
        self.with_scene(|scene| scene.min_obstacle_distance())
    }

    /// [`Self::min_obstacle_distance`] against only the obstacles `to`
    /// names; `Err` names the entries that match nothing.
    pub fn min_obstacle_distance_to(&self, to: &[String]) -> Result<Option<f64>, String> {
        self.with_scene(|scene| {
            let unknown = scene.unmatched_obstacle_names(to);
            if unknown.is_empty() {
                Ok(scene.min_obstacle_distance_to(to))
            } else {
                Err(format!("to= names no obstacle: {}", unknown.join(", ")))
            }
        })
    }

    pub fn collision_warnings(&self) -> Vec<String> {
        self.with_scene(|scene| scene.collision_warnings.clone())
    }

    // -------------------------------------------------------------- motions

    pub fn add_segment_for(
        &self,
        robot: usize,
        group: Option<&str>,
        motion: &str,
        segment: botrail_scene::motion::Segment,
    ) -> Result<(), String> {
        botrail_session::add_segment_for(self, robot, group, motion, segment)
    }

    pub fn remove_segment(&self, motion: &str, index: usize) -> Result<(), String> {
        botrail_session::remove_segment(self, motion, index)
    }

    pub fn remove_motion(&self, motion: &str) -> Result<(), String> {
        botrail_session::remove_motion(self, motion)
    }

    pub fn clear_motion(&self, motion: &str) -> Result<(), String> {
        botrail_session::clear_motion(self, motion)
    }

    /// The owning robot index of a named motion.
    pub fn motion_owner(&self, name: &str) -> Option<usize> {
        self.with_scene(|scene| {
            scene
                .motions()
                .iter()
                .find(|m| m.name == name)
                .map(|m| m.robot)
        })
    }

    pub fn motion_names(&self) -> Vec<String> {
        self.with_scene(|scene| scene.motions().iter().map(|m| m.name.clone()).collect())
    }

    pub fn motion_segments(&self, name: &str) -> Vec<(String, Vec<f64>)> {
        self.with_scene(|scene| {
            scene
                .motions()
                .iter()
                .find(|m| m.name == name)
                .map(|m| {
                    m.segments
                        .iter()
                        .map(|s| {
                            let kind = match s.kind {
                                botrail_scene::motion::SegmentKind::Joint => "joint",
                                botrail_scene::motion::SegmentKind::CartesianLine => {
                                    "cartesian_line"
                                }
                            };
                            (kind.to_string(), s.goal_positions.clone())
                        })
                        .collect()
                })
                .unwrap_or_default()
        })
    }

    /// Plans a whole motion against a scene snapshot (no broadcast).
    pub fn plan_motion_snapshot(
        &self,
        name: &str,
        options: &botrail_plan::PlanOptions,
    ) -> Result<botrail_scene::motion::PlannedMotion, String> {
        botrail_session::plan_motion_snapshot(self, name, options)
    }

    /// Plans a whole motion against a scene snapshot and broadcasts the
    /// outcome as a `motion_result`.
    pub fn plan_motion_and_broadcast(
        &self,
        name: &str,
        options: &botrail_plan::PlanOptions,
    ) -> Result<(botrail_scene::motion::PlannedMotion, f64), String> {
        botrail_session::plan_motion_and_emit(self, name, options)
    }

    // -------------------------------------------------------------- project

    pub fn project(&self) -> botrail_scene::project::ProjectFile {
        self.with_scene(|scene| scene.to_project())
    }

    pub fn project_json(&self) -> String {
        self.with_scene(|scene| scene.to_project().to_json())
    }

    pub fn apply_project_json(&self, json: &str) -> Result<(), String> {
        let project =
            botrail_scene::project::ProjectFile::from_json(json).map_err(|e| e.to_string())?;
        self.with_scene(|scene| scene.apply_project(&project))
            .map_err(|e| e.to_string())?;
        *self
            .last_recording
            .lock()
            .expect("recording mutex poisoned") = None;
        // Full-content refresh; the shared definition keeps this in lockstep
        // with the handshake (scene_init is skipped — a project load cannot
        // change the robot).
        for msg in botrail_session::refresh_messages(self) {
            self.emit(&msg);
        }
        Ok(())
    }

    pub fn python_code(&self) -> String {
        self.with_scene(|scene| botrail_scene::project::generate_python(&scene.to_project()))
    }

    // ------------------------------------------------------------- planning

    pub fn plan_to_for(
        &self,
        robot: usize,
        group: Option<usize>,
        goal: &[f64],
        options: &botrail_plan::PlanOptions,
    ) -> Result<(botrail_traj::JointTrajectory, Vec<Vec<f64>>, f64), String> {
        botrail_session::plan_to_for(self, robot, group, goal, options)
    }

    pub fn plan_and_broadcast_for(
        &self,
        robot: usize,
        group: Option<usize>,
        goal: &[f64],
        options: &botrail_plan::PlanOptions,
    ) -> Result<(botrail_traj::JointTrajectory, Vec<Vec<f64>>, f64), String> {
        botrail_session::plan_and_emit_for(self, robot, group, goal, options)
    }

    pub fn handle_client_message(&self, text: &str) {
        botrail_session::handle_client_message(self, text);
    }
}
