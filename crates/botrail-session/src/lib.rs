//! Shared session logic: the wire-protocol dispatch and planning helpers
//! used by both the Python server hub (botrail-py) and the browser session
//! (botrail-wasm).
//!
//! The two environments differ only in plumbing, which the host supplies
//! through [`SessionHost`]: how the scene is accessed (mutex vs RefCell),
//! where outgoing messages go (websocket broadcast vs a collected Vec), the
//! wall clock (Instant vs Date.now), and logging. Everything protocol- or
//! planning-shaped lives here, once.

pub mod usd;

use std::path::Path;

use botrail_kin::{IkMode, IkOptions, IkResult};
use botrail_model::Geometry;
use botrail_scene::motion::{PlannedMotion, Segment};
use botrail_scene::rollout::SequenceTimeline;
use botrail_scene::wire::{
    self, ClientMessage, IkStatusMsg, PoseMsg, SceneDescriptionMsg, ServerMessage,
};
use botrail_scene::{ObstacleSpec, Scene, SceneError};
use nalgebra::Isometry3;

/// Environment plumbing a session runs on.
pub trait SessionHost {
    /// Exclusive scene access. Implementations hold a lock (or borrow) for
    /// the duration of `f`, so keep the work brief — long-running planning
    /// goes through [`snapshot`](Self::snapshot) instead.
    fn with_scene<R>(&self, f: impl FnOnce(&mut Scene) -> R) -> R;

    /// Maps a mesh file path to the `(url, extension)` pair clients fetch
    /// the visual from. Hosts without mesh serving keep the default empty
    /// mapping (clients skip such visuals).
    fn mesh_url(&self, _path: &Path) -> (String, String) {
        (String::new(), String::new())
    }

    /// URL the client can fetch a USD-sourced robot's stage from (relative
    /// references must resolve against it); `robot` is the scene index of
    /// the robot the stage belongs to. `None` (default) keeps the client on
    /// the legacy link-visual rendering path.
    fn robot_asset_url(&self, _robot: usize, _path: &Path) -> Option<String> {
        None
    }

    /// Sends one server message to the connected client(s).
    fn emit(&self, msg: &ServerMessage);

    /// Whether any client is listening.
    ///
    /// Broadcasts are not free to *build*: a `state` message runs a full
    /// min-distance query over every link-obstacle pair, and an
    /// `obstacles` message clones the list and maps every mesh to a URL.
    /// A script authoring a cell headlessly — an example, a test, a CI
    /// bake — pays that on every joint and every obstacle move, for
    /// nobody. Hosts that can tell say so here and the emit helpers skip
    /// the work; a client that connects later gets the whole scene from
    /// [`initial_messages`], so nothing is lost by staying quiet.
    fn has_listeners(&self) -> bool {
        true
    }

    /// Wall clock in milliseconds, for planning-time stats.
    fn now_ms(&self) -> f64;

    /// Reports a rejected client message or failed operation.
    fn log(&self, message: &str);

    /// Scene snapshot that planning runs against, so the live scene stays
    /// accessible while a plan is in flight.
    fn snapshot(&self) -> Scene {
        self.with_scene(|scene| scene.clone())
    }

    /// What a client's `physics: true` means on this host: a fresh
    /// backend to bake with and the options to lower under
    /// (design-world-physics.md 判断 D12 — the host owns the meaning, the
    /// client sends a bit). `None` (the default) is a host without a
    /// physics engine; such a request is answered with a failed
    /// `sequence_result` rather than a silent kinematic bake.
    fn physics(
        &self,
    ) -> Option<(
        Box<dyn botrail_physics::PhysicsBackend>,
        botrail_scene::rollout::PhysicsOptions,
    )> {
        None
    }

    /// Starts a streaming bake (`start_bake`): the host runs
    /// [`run_bake_stream`] off the message loop and stops it on
    /// [`stop_bake_stream`](Self::stop_bake_stream). `stream` is the
    /// client's id for it, echoed on every chunk. The default refuses in
    /// a failed `sequence_result` — a host without a thread (the browser
    /// session) or without an engine.
    fn start_bake_stream(
        &self,
        names: &[String],
        scenario: Option<&str>,
        _max_duration: Option<f64>,
        _physics: bool,
        stream: Option<u32>,
    ) where
        Self: Sized,
    {
        emit_stream_failed(
            self,
            &bake_label(names),
            scenario,
            PHYSICS_UNAVAILABLE.to_string(),
            stream,
        );
    }

    /// Ends the streaming bake where it stands (no-op without one).
    fn stop_bake_stream(&self) {}

    /// A hand on a body of the streaming bake (`drag`): the host hands it
    /// to the rollout on its thread (see [`run_bake_stream`]'s `steer`).
    /// The default has no stream to steer and drops it.
    fn drag(&self, _name: &str, _local: [f64; 3], _target: [f64; 3]) {}

    /// The hand lets go (`release`).
    fn release(&self) {}

    /// A hand on the live plant session (`plant`): the host queues it for
    /// the session's loop (`bt.vc.Session`), which applies it before its
    /// next scan. The default has no session and logs the command.
    fn plant_command(&self, command: wire::PlantCommandMsg) {
        self.log(&format!(
            "no plant session listens for {command:?} — run the cell as a plant (bt.vc.Session) with this studio open"
        ));
    }

    /// Called before any bake this host is asked for, so a streaming bake
    /// in flight can be wound up first and its last chunk lands before the
    /// new result.
    fn before_bake(&self) {}

    /// Called on every successful bake before it is retained and
    /// broadcast: the host's chance to add what it simulates on top of a
    /// finished cycle — cloth (`botrail-cloth`), which this crate does not
    /// link because the browser build cannot. `scene` is the snapshot the
    /// bake ran against. The default adds nothing.
    fn after_bake(&self, _scene: &Scene, _timeline: &mut SequenceTimeline) {}

    /// Retains the last successful rollout — the pre-rollout scene
    /// snapshot plus its timeline — so a later `export_usd` request can
    /// bake it without re-simulating. Hosts that never export keep the
    /// no-op default.
    fn store_baked(&self, _scene: &Scene, _timeline: &SequenceTimeline) {}

    /// The retained rollout, cloned (see [`store_baked`](Self::store_baked)).
    fn baked(&self) -> Option<(Scene, SequenceTimeline)> {
        None
    }
}

/// The connection handshake, in order: scene_init, obstacles, motions,
/// sequences, sensors, devices, cameras, lidars, scenarios, effects, frames,
/// scenery joints, toolpaths, nc, routes, io, parts, state. Mesh
/// visuals are mapped to URLs through the host's
/// [`mesh_url`](SessionHost::mesh_url). This is the single definition of
/// the handshake — hosts must not hand-roll it.
pub fn initial_messages(host: &impl SessionHost) -> Vec<ServerMessage> {
    let mut messages = vec![host.with_scene(|scene| scene_init_message(host, scene))];
    messages.extend(refresh_messages(host));
    messages
}

/// Every scene-content message except `scene_init`, in handshake order:
/// obstacles, motions, sequences, sensors, devices, cameras, lidars, scenarios,
/// effects, frames, scenery joints, toolpaths, nc, routes, io, parts, state. Re-sent wholesale after
/// bulk changes (project load),
/// where the robot — and therefore `scene_init` — cannot change.
pub fn refresh_messages(host: &impl SessionHost) -> Vec<ServerMessage> {
    host.with_scene(|scene| {
        vec![
            wire::obstacles_message(scene, |p| host.mesh_url(p)),
            wire::motions_message(scene),
            wire::sequences_message(scene),
            wire::sensors_message(scene),
            wire::devices_message(scene),
            wire::cameras_message(scene),
            wire::lidars_message(scene),
            wire::scenarios_message(scene),
            wire::effects_message(scene),
            wire::frames_message(scene),
            wire::scenery_joints_message(scene),
            wire::toolpaths_message(scene),
            wire::nc_message(scene),
            wire::routes_message(scene),
            wire::io_message(scene),
            wire::bom_message(scene),
            wire::state_message(scene),
        ]
    })
}

/// Rebroadcasts the routes when there are any: their shape hangs on the
/// residents' poses, so an obstacle, frame or base-pose change re-resolves
/// them (`emit_routes_if_moving` for joint changes, which only move the
/// spans clamped to a robot link).
pub fn emit_routes(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    if host.with_scene(|scene| scene.routing_plan().is_empty()) {
        return;
    }
    let msg = host.with_scene(|scene| wire::routes_message(scene));
    host.emit(&msg);
}

fn emit_routes_if_moving(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    if host.with_scene(|scene| scene.routing_has_moving_anchors()) {
        emit_routes(host);
    }
}

/// Replaces the routing plan and rebroadcasts routes and the BOM.
pub fn set_routing_plan(
    host: &impl SessionHost,
    plan: botrail_scene::routing::RoutingPlan,
) -> Result<(), String> {
    host.with_scene(|scene| scene.set_routing_plan(plan))?;
    emit_routes(host);
    emit_bom(host);
    Ok(())
}

/// Replaces one route's way points and rebroadcasts routes and the BOM.
pub fn set_route_via(
    host: &impl SessionHost,
    route: &str,
    via: Vec<botrail_scene::routing::Via>,
) -> Result<(), String> {
    host.with_scene(|scene| scene.set_route_via(route, via))?;
    emit_routes(host);
    emit_bom(host);
    Ok(())
}

/// Replaces the connection plan; ports carry the geometry routes hang on,
/// so the routes are rebroadcast too.
pub fn set_connection_plan(
    host: &impl SessionHost,
    plan: botrail_scene::connections::ConnectionPlan,
) -> Result<(), String> {
    host.with_scene(|scene| scene.set_connection_plan(plan))?;
    emit_routes(host);
    Ok(())
}

/// The `scene_init` message, with mesh/asset URLs mapped through the host.
pub fn scene_init_message(host: &impl SessionHost, scene: &Scene) -> ServerMessage {
    let usd_asset = |robot: usize| match scene.robots()[robot].model.source.usd_stage() {
        Some((path, articulation_root)) => {
            host.robot_asset_url(robot, path)
                .map(|url| wire::UsdAssetMsg {
                    url,
                    articulation_root: articulation_root.to_string(),
                })
        }
        None => None,
    };
    ServerMessage::SceneInit {
        scene: SceneDescriptionMsg::from_scene(scene, |p| host.mesh_url(p), usd_asset),
    }
}

/// Handles one raw client message, emitting whatever a server should
/// broadcast in response. Rejections are logged, never fatal.
pub fn handle_client_message(host: &impl SessionHost, text: &str) {
    let msg: ClientMessage = match serde_json::from_str(text) {
        Ok(msg) => msg,
        Err(e) => return host.log(&format!("unparseable client message: {e}")),
    };
    if let Err(e) = dispatch(host, msg) {
        host.log(&e);
    }
}

/// Resolves a wire robot reference: an instance name, or `None` for the
/// first robot (pre-multi-robot clients).
fn resolve_robot(host: &impl SessionHost, robot: &Option<String>) -> Result<usize, String> {
    match robot {
        Some(name) => host.with_scene(|scene| {
            scene
                .robot_index(name)
                .ok_or_else(|| format!("unknown robot `{name}`"))
        }),
        None => Ok(0),
    }
}

fn dispatch(host: &impl SessionHost, msg: ClientMessage) -> Result<(), String> {
    match msg {
        ClientMessage::SetJointPositions { robot, positions } => resolve_robot(host, &robot)
            .and_then(|robot| {
                set_joint_positions_for(host, robot, positions).map_err(|e| e.to_string())
            })
            .map_err(|e| format!("rejected set_joint_positions: {e}")),
        ClientMessage::SetTcpTarget {
            robot,
            link,
            pose,
            group,
        } => {
            // Warm-seeded streaming solve: the gizmo sends targets at
            // ~60Hz, so a few iterations per message are enough.
            let options = IkOptions {
                mode: IkMode::Pose,
                ..IkOptions::streaming()
            };
            resolve_robot(host, &robot)
                .and_then(|robot| {
                    set_tcp_target_for(host, robot, &link, &pose, &options, group.as_deref())
                        .map(|_| ())
                })
                .map_err(|e| format!("rejected tcp target: {e}"))
        }
        ClientMessage::SetRobotBasePose { robot, pose } => {
            let robot = resolve_robot(host, &robot)
                .map_err(|e| format!("rejected set_robot_base_pose: {e}"))?;
            set_robot_base_pose_for(host, robot, (&pose).into());
            Ok(())
        }
        ClientMessage::AddObstacle { obstacle } => wire::geometry_from_msg(&obstacle.geometry)
            .and_then(|geometry| {
                add_obstacle(host, &obstacle.name, geometry, (&obstacle.pose).into())
                    .map(|_| ())
                    .map_err(|e| e.to_string())
            })
            .map_err(|e| format!("rejected add_obstacle: {e}")),
        ClientMessage::UpdateObstaclePose { name, pose } => {
            set_obstacle_pose(host, &name, (&pose).into())
                .map_err(|e| format!("rejected update_obstacle_pose: {e}"))
        }
        ClientMessage::UpdatePoses { obstacles, frames } => {
            update_poses(host, obstacles, frames).map_err(|e| format!("rejected update_poses: {e}"))
        }
        ClientMessage::SetSceneryJoint { name, position } => {
            set_scenery_joint(host, &name, position)
                .map(|_| ())
                .map_err(|e| format!("rejected set_scenery_joint: {e}"))
        }
        ClientMessage::UpdateObstacleGeometry { name, geometry } => {
            wire::geometry_from_msg(&geometry)
                .and_then(|geometry| {
                    set_obstacle_geometry(host, &name, geometry).map_err(|e| e.to_string())
                })
                .map_err(|e| format!("rejected update_obstacle_geometry: {e}"))
        }
        ClientMessage::RemoveObstacle { name } => {
            remove_obstacle(host, &name).map_err(|e| format!("rejected remove_obstacle: {e}"))
        }
        ClientMessage::SetObstacleEnabled { name, enabled } => {
            set_obstacle_enabled(host, &name, enabled)
                .map_err(|e| format!("rejected set_obstacle_enabled: {e}"))
        }
        ClientMessage::UpdateRouteVia { route, via } => {
            set_route_via(host, &route, via).map_err(|e| format!("rejected update_route_via: {e}"))
        }
        ClientMessage::SuggestRoute { route } => {
            let candidates = host
                .with_scene(|scene| scene.route_candidates(&route))
                .map_err(|e| format!("rejected suggest_route: {e}"))?;
            host.emit(&ServerMessage::RouteCandidates { route, candidates });
            Ok(())
        }
        ClientMessage::AttachObstacle {
            name,
            robot,
            link,
            touch_links,
            group,
        } => resolve_robot(host, &robot)
            .and_then(|robot| {
                attach_obstacle_to(
                    host,
                    robot,
                    group.as_deref(),
                    &name,
                    link.as_deref(),
                    touch_links.as_deref(),
                )
                .map_err(|e| e.to_string())
            })
            .map_err(|e| format!("rejected attach_obstacle: {e}")),
        ClientMessage::DetachObstacle { name } => {
            detach_obstacle(host, &name).map_err(|e| format!("rejected detach_obstacle: {e}"))
        }
        ClientMessage::PlanRequest {
            robot,
            goal_positions,
            group,
        } => {
            let robot =
                resolve_robot(host, &robot).map_err(|e| format!("rejected plan_request: {e}"))?;
            // A client that names no group plans the robot's sole group,
            // or every joint of a robot with several.
            let group = match group {
                Some(name) => host
                    .with_scene(|scene| scene.resolve_group(robot, Some(&name), None))
                    .map_err(|e| format!("rejected plan_request: {e}"))?,
                None => {
                    host.with_scene(|scene| scene.resolve_group(robot, None, None).ok().flatten())
                }
            };
            // Failure is reported to clients inside the plan_result.
            let _ = plan_and_emit_for(
                host,
                robot,
                group,
                &goal_positions,
                &botrail_plan::PlanOptions::default(),
            );
            Ok(())
        }
        ClientMessage::AddSegment {
            motion,
            robot,
            segment,
            group,
        } => resolve_robot(host, &robot)
            .and_then(|robot| {
                add_segment_for(
                    host,
                    robot,
                    group.as_deref(),
                    &motion,
                    wire::segment_from_msg(&segment),
                )
            })
            .map_err(|e| format!("rejected add_segment: {e}")),
        ClientMessage::RemoveSegment { motion, index } => remove_segment(host, &motion, index)
            .map_err(|e| format!("rejected remove_segment: {e}")),
        ClientMessage::ClearMotion { motion } => {
            clear_motion(host, &motion).map_err(|e| format!("rejected clear_motion: {e}"))
        }
        ClientMessage::RemoveMotion { motion } => {
            remove_motion(host, &motion).map_err(|e| format!("rejected remove_motion: {e}"))
        }
        ClientMessage::PlanMotion { motion } => {
            // Failure is reported to clients inside the motion_result.
            let _ = plan_motion_and_emit(host, &motion, &botrail_plan::PlanOptions::default());
            Ok(())
        }
        ClientMessage::UpsertSequence { sequence } => {
            upsert_program(host, &sequence);
            Ok(())
        }
        ClientMessage::RemoveSequence { name } => {
            remove_sequence(host, &name).map_err(|e| format!("rejected remove_sequence: {e}"))
        }
        ClientMessage::DefineSignal { name, initial } => {
            define_signal(host, &name, initial);
            Ok(())
        }
        ClientMessage::RemoveSignal { name } => {
            remove_signal(host, &name).map_err(|e| format!("rejected remove_signal: {e}"))
        }
        ClientMessage::SimulateSequence {
            name,
            scenario,
            max_duration,
            physics,
        } => {
            // Failure is reported to clients inside the sequence_result.
            let _ = simulate_client_bake(
                host,
                &[name.as_str()],
                scenario.as_deref(),
                rollout_options(max_duration),
                physics.unwrap_or(false),
            );
            Ok(())
        }
        ClientMessage::SimulateSequences {
            names,
            scenario,
            max_duration,
            physics,
        } => {
            let names: Vec<&str> = names.iter().map(String::as_str).collect();
            let _ = simulate_client_bake(
                host,
                &names,
                scenario.as_deref(),
                rollout_options(max_duration),
                physics.unwrap_or(false),
            );
            Ok(())
        }
        ClientMessage::StartBake {
            names,
            scenario,
            max_duration,
            physics,
            stream,
        } => {
            host.start_bake_stream(&names, scenario.as_deref(), max_duration, physics, stream);
            Ok(())
        }
        ClientMessage::StopBake => {
            host.stop_bake_stream();
            Ok(())
        }
        ClientMessage::Drag {
            name,
            local,
            target,
        } => {
            host.drag(&name, local, target);
            Ok(())
        }
        ClientMessage::Release => {
            host.release();
            Ok(())
        }
        ClientMessage::Plant { command } => {
            host.plant_command(command);
            Ok(())
        }
        ClientMessage::SimulatePhysics { duration, scenario } => {
            host.before_bake();
            let Some((backend, physics)) = host.physics() else {
                emit_physics_refused(host, "physics", scenario.as_deref());
                return Ok(());
            };
            let mut options = rollout_options(Some(duration));
            options.physics = Some(physics);
            let _ = simulate_physics_and_emit_with(
                host,
                duration,
                scenario.as_deref(),
                &options,
                Some(backend),
            );
            Ok(())
        }
        ClientMessage::UpsertScenario { scenario } => {
            upsert_scenario(host, wire::scenario_from_msg(&scenario))
                .map_err(|e| format!("rejected upsert_scenario: {e}"))
        }
        ClientMessage::RemoveScenario { name } => {
            remove_scenario(host, &name).map_err(|e| format!("rejected remove_scenario: {e}"))
        }
        ClientMessage::ExportUsd { fps } => {
            host.emit(&export_usd_document(host, fps));
            Ok(())
        }
        ClientMessage::UpsertSensor { sensor } => {
            upsert_sensor(host, wire::sensor_from_msg(&sensor))
                .map_err(|e| format!("rejected upsert_sensor: {e}"))
        }
        ClientMessage::RemoveSensor { name } => {
            remove_sensor(host, &name).map_err(|e| format!("rejected remove_sensor: {e}"))
        }
        ClientMessage::UpsertDevice { device } => {
            upsert_device(host, wire::device_from_msg(&device));
            Ok(())
        }
        ClientMessage::RemoveDevice { name } => {
            remove_device(host, &name).map_err(|e| format!("rejected remove_device: {e}"))
        }
        ClientMessage::UpsertCamera { camera } => {
            upsert_camera(host, wire::camera_from_msg(&camera))
                .map_err(|e| format!("rejected upsert_camera: {e}"))
        }
        ClientMessage::RemoveCamera { name } => {
            remove_camera(host, &name).map_err(|e| format!("rejected remove_camera: {e}"))
        }
        ClientMessage::UpsertLidar { lidar } => upsert_lidar(host, wire::lidar_from_msg(&lidar))
            .map_err(|e| format!("rejected upsert_lidar: {e}")),
        ClientMessage::RemoveLidar { name } => {
            remove_lidar(host, &name).map_err(|e| format!("rejected remove_lidar: {e}"))
        }
        ClientMessage::ScanLidar { name, t } => {
            // Failure is reported to clients inside the scan_result.
            // `t` sweeps the baked cycle the way capture does — the
            // client sends its playhead whenever a timeline is loaded,
            // so the overlay matches the picture; without `t` the sweep
            // sees the scene as authored.
            let scan = match t {
                None => host.with_scene(|scene| {
                    botrail_scene::scan::lidar_scan(scene, &name, None)
                        .map(|scan| scan.points(true, 1))
                }),
                Some(t) => match host.baked() {
                    Some((scene, timeline)) => {
                        botrail_scene::scan::lidar_scan_at(&scene, &timeline, &name, t, None)
                            .map(|scan| scan.points(true, 1))
                    }
                    None => Err(botrail_scene::SceneError::BadLidar(
                        "scan at t: nothing baked yet — simulate a sequence first".to_string(),
                    )),
                },
            };
            let round = |v: f64| (v * 1e4).round() / 1e4;
            let msg = match scan {
                Ok(points) => ServerMessage::ScanResult {
                    ok: true,
                    lidar: name,
                    error: None,
                    points: points
                        .iter()
                        .map(|p| [round(p.x), round(p.y), round(p.z)])
                        .collect(),
                },
                Err(e) => ServerMessage::ScanResult {
                    ok: false,
                    lidar: name,
                    error: Some(e.to_string()),
                    points: Vec::new(),
                },
            };
            host.emit(&msg);
            Ok(())
        }
        ClientMessage::UpsertIoNode { node } => {
            upsert_io_node(host, node).map_err(|e| format!("rejected upsert_io_node: {e}"))
        }
        ClientMessage::RemoveIoNode { name } => {
            remove_io_node(host, &name).map_err(|e| format!("rejected remove_io_node: {e}"))
        }
        ClientMessage::BindIo { binding } => {
            bind_io(host, binding).map_err(|e| format!("rejected bind_io: {e}"))
        }
        ClientMessage::UnbindIo { point, node } => unbind_io(host, &point, node.as_deref())
            .map(|_| ())
            .map_err(|e| format!("rejected unbind_io: {e}")),
        ClientMessage::DeclareIo { decl } => {
            declare_io(host, decl);
            Ok(())
        }
        ClientMessage::UndeclareIo { name } => {
            undeclare_io(host, &name).map_err(|e| format!("rejected undeclare_io: {e}"))
        }
        ClientMessage::AutoAssignIo { reassign } => auto_assign_io(host, None, reassign)
            .map(|_| ())
            .map_err(|e| format!("rejected auto_assign_io: {e}")),
    }
}

// ---------------------------------------------------------------- state

pub fn emit_state(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::state_message(scene));
    host.emit(&msg);
    emit_routes_if_moving(host);
}

/// Robot motion drags attached (grasped) obstacles along; clients learn
/// obstacle poses only from `obstacles` broadcasts, so any joint/base
/// change must rebroadcast the list while something is attached.
fn emit_obstacles_if_attached(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let attached = host.with_scene(|scene| !scene.attachments().is_empty());
    if attached {
        let msg = host.with_scene(|scene| wire::obstacles_message(scene, |p| host.mesh_url(p)));
        host.emit(&msg);
    }
}

pub fn set_joint_positions_for(
    host: &impl SessionHost,
    robot: usize,
    positions: Vec<f64>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_joint_positions_for(robot, positions))?;
    emit_obstacles_if_attached(host);
    emit_state(host);
    Ok(())
}

pub fn set_robot_base_pose_for(host: &impl SessionHost, robot: usize, pose: Isometry3<f64>) {
    host.with_scene(|scene| scene.set_robot_base_pose_for(robot, pose));
    emit_obstacles_if_attached(host);
    emit_state(host);
    emit_routes(host);
}

pub fn set_tcp_target_for(
    host: &impl SessionHost,
    robot: usize,
    link: &str,
    pose: &PoseMsg,
    options: &IkOptions,
    group: Option<&str>,
) -> Result<IkResult, String> {
    let (result, state) = host.with_scene(|scene| -> Result<_, String> {
        let index = scene.robots()[robot]
            .model
            .link_index(link)
            .ok_or_else(|| format!("unknown link `{link}`"))?;
        // The solve spends the arm's joints only: the named group's, or
        // the one the link hangs off. A link on no arm in particular (a
        // torso) solves on its chain as before.
        let group = match group {
            Some(_) => scene
                .resolve_group(robot, group, Some(index))
                .map_err(|e| e.to_string())?,
            None => scene.resolve_group(robot, None, Some(index)).ok().flatten(),
        };
        let options = IkOptions {
            joint_mask: scene.group_joint_mask(robot, group),
            ..options.clone()
        };
        let target: Isometry3<f64> = pose.into();
        let seed = scene.robots()[robot].joint_positions().to_vec();
        let result = scene
            .solve_ik_world_for(robot, index, &target, &seed, &options)
            .map_err(|e| e.to_string())?;
        scene
            .set_joint_positions_for(robot, result.q.clone())
            .map_err(|e| e.to_string())?;
        let status = IkStatusMsg {
            converged: result.converged,
            pos_error: result.pos_error,
            rot_error: result.rot_error,
            // Name the arm only where there are several to tell apart.
            group: group.and_then(|g| {
                let model = &scene.robots()[robot].model;
                let groups = model.groups();
                (groups.len() > 1).then(|| groups[g].name.clone())
            }),
        };
        Ok((
            result,
            wire::state_message_with_ik(scene, Some((robot, status))),
        ))
    })?;
    emit_obstacles_if_attached(host);
    host.emit(&state);
    Ok(result)
}

// ------------------------------------------------------------ obstacles

fn emit_obstacles_and_state(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::obstacles_message(scene, |p| host.mesh_url(p)));
    host.emit(&msg);
    emit_state(host);
    emit_routes(host);
}

/// Adds an obstacle and returns its (possibly uniquified) name.
pub fn add_obstacle(
    host: &impl SessionHost,
    name: &str,
    geometry: Geometry,
    pose: Isometry3<f64>,
) -> Result<String, SceneError> {
    let final_name = host.with_scene(|scene| scene.add_obstacle(name, geometry, pose))?;
    emit_obstacles_and_state(host);
    Ok(final_name)
}

/// Adds a batch of obstacles with a single obstacles/state emission
/// (importers add tens to hundreds at once). Returns the final names.
pub fn add_obstacles(
    host: &impl SessionHost,
    batch: Vec<ObstacleSpec>,
) -> Result<Vec<String>, SceneError> {
    let names = host.with_scene(|scene| scene.add_obstacles(batch))?;
    emit_obstacles_and_state(host);
    Ok(names)
}

pub fn remove_obstacle(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    let pinned = host.with_scene(|scene| !scene.parts().is_empty());
    host.with_scene(|scene| scene.remove_obstacle(name))?;
    emit_obstacles_and_state(host);
    // A removed obstacle may have been the last member of a pinned group.
    if pinned {
        emit_bom(host);
    }
    Ok(())
}

/// Registers progressive-carve stage obstacles: display-only meshes with
/// a supplied cheap collider (they register disabled — VHACD on a mesh
/// nobody collides with would be pure cost), the material that renders
/// them as finished scenery, and one obstacles/state emission for the
/// lot. A previous run's stage of the same name is replaced. Returns the
/// final names.
pub fn add_carve_stages(
    host: &impl SessionHost,
    stages: Vec<(String, Geometry, botrail_scene::ObstacleCollider)>,
    pose: Isometry3<f64>,
    material: botrail_scene::Material,
) -> Vec<String> {
    add_display_stages(host, stages, pose, material, None)
}

/// [`add_carve_stages`] for any progressive display (a film building up):
/// each stage may carry a colour key.
pub fn add_display_stages(
    host: &impl SessionHost,
    stages: Vec<(String, Geometry, botrail_scene::ObstacleCollider)>,
    pose: Isometry3<f64>,
    material: botrail_scene::Material,
    legend: Option<botrail_scene::Legend>,
) -> Vec<String> {
    let stages = stages
        .into_iter()
        .map(|(name, geometry, collider)| ShapeStage {
            name,
            geometry,
            collider,
            material,
            color: None,
        })
        .collect();
    add_shape_stages(host, stages, pose, legend)
}

/// One stage of a display that changes: what is drawn, and how — its
/// material, and a colour painted over its own where the colour is the
/// point (a temperature band).
pub struct ShapeStage {
    pub name: String,
    pub geometry: Geometry,
    pub collider: botrail_scene::ObstacleCollider,
    pub material: botrail_scene::Material,
    pub color: Option<[f32; 3]>,
}

/// [`add_display_stages`] with each stage's own look: registers the
/// stages as display-only obstacles at `pose` (replacing any of the same
/// name), each under the colour key, and tells the studio once.
pub fn add_shape_stages(
    host: &impl SessionHost,
    stages: Vec<ShapeStage>,
    pose: Isometry3<f64>,
    legend: Option<botrail_scene::Legend>,
) -> Vec<String> {
    let names = host.with_scene(|scene| {
        stages
            .into_iter()
            .map(|stage| {
                let _ = scene.remove_obstacle(&stage.name);
                let final_name = scene.add_obstacle_with_collider(
                    &stage.name,
                    stage.geometry,
                    pose,
                    stage.collider,
                );
                let _ = scene.set_obstacle_enabled(&final_name, false);
                let _ = scene.set_obstacle_material(&final_name, Some(stage.material));
                if stage.color.is_some() {
                    let _ = scene.set_obstacle_color(&final_name, stage.color);
                }
                let _ = scene.set_obstacle_legend(&final_name, legend.clone());
                final_name
            })
            .collect::<Vec<_>>()
    });
    emit_obstacles_and_state(host);
    names
}

/// Registers a display-only mesh (a film map, a clearance map): a
/// disabled obstacle with a cheap collider, a material, and the colour
/// key its colours are read against, optionally standing in for `hides`
/// (which is made invisible; its collision is untouched). Replaces any
/// obstacle of the same name. Returns the final name.
#[allow(clippy::too_many_arguments)]
pub fn show_display_mesh(
    host: &impl SessionHost,
    name: &str,
    geometry: Geometry,
    pose: Isometry3<f64>,
    collider: botrail_scene::ObstacleCollider,
    material: botrail_scene::Material,
    legend: Option<botrail_scene::Legend>,
    hides: Option<&str>,
) -> Result<String, SceneError> {
    let final_name = host.with_scene(|scene| {
        if let Some(target) = hides {
            scene.set_obstacle_visible(target, false)?;
        }
        let _ = scene.remove_obstacle(name);
        let final_name = scene.add_obstacle_with_collider(name, geometry, pose, collider);
        let _ = scene.set_obstacle_enabled(&final_name, false);
        let _ = scene.set_obstacle_material(&final_name, Some(material));
        let _ = scene.set_obstacle_legend(&final_name, legend);
        Ok::<_, SceneError>(final_name)
    })?;
    emit_obstacles_and_state(host);
    Ok(final_name)
}

/// Retains a timeline as the session's last bake and (when anyone is
/// listening) re-broadcasts it as a `sequence_result` — for timelines
/// assembled outside the simulate path (the progressive-carve
/// augmentation). The retained pair also feeds the USD download and the
/// late-join handshake replay.
pub fn emit_timeline(
    host: &impl SessionHost,
    scene: &Scene,
    timeline: &botrail_scene::rollout::SequenceTimeline,
) {
    host.store_baked(scene, timeline);
    if host.has_listeners() {
        let msg = ServerMessage::SequenceResult {
            ok: true,
            sequence: timeline.sequences.join(" + "),
            scenario: timeline.scenario.clone(),
            error: None,
            timeline: Some(timeline_msg_for_studio(scene, timeline)),
            planning_time_ms: None,
            stream: None,
        };
        host.emit(&msg);
    }
}

/// The timeline as the studio plays it: [`timeline_msg`] plus, when the
/// cycle carries a `bt.routing.animate` replay (rope tracks named
/// `route:…`), the moving spans' verdicts with their times, for the
/// ROUTING tab to list and seek to. The rope bake itself uses the bare
/// message.
pub fn timeline_msg_for_studio(
    scene: &Scene,
    timeline: &botrail_scene::rollout::SequenceTimeline,
) -> wire::TimelineMsg {
    let mut msg = timeline_display_msg(scene, timeline);
    if timeline
        .ropes
        .iter()
        .any(|r| r.name.starts_with("route:") || r.name.starts_with("carrier:"))
    {
        if let Ok(report) = scene.routing_timeline_report(timeline, 0.05, 0.15) {
            msg.route_findings = report
                .findings
                .iter()
                .map(|f| wire::RouteFindingMsg {
                    severity: f.severity.clone(),
                    code: f.code.clone(),
                    route: f.route.clone(),
                    message: f.message.clone(),
                    position: f.position,
                    s_m: f.s_m,
                    t_s: f.t_s,
                    rope: f.rope.clone(),
                    sample: f.sample,
                })
                .collect();
        }
    }
    msg
}

pub fn set_obstacle_pose(
    host: &impl SessionHost,
    name: &str,
    pose: Isometry3<f64>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_pose(name, pose))?;
    emit_obstacles_and_state(host);
    Ok(())
}

/// Includes/excludes an obstacle from collision checking.
pub fn set_obstacle_enabled(
    host: &impl SessionHost,
    name: &str,
    enabled: bool,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_enabled(name, enabled))?;
    emit_obstacles_and_state(host);
    Ok(())
}

pub fn set_obstacle_color(
    host: &impl SessionHost,
    name: &str,
    color: Option<[f32; 3]>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_color(name, color))?;
    emit_obstacles_and_state(host);
    Ok(())
}

pub fn set_obstacle_visible(
    host: &impl SessionHost,
    name: &str,
    visible: bool,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_visible(name, visible))?;
    emit_obstacles_and_state(host);
    Ok(())
}

/// Marks an obstacle's top face walkable (a stair tread, a mezzanine slab)
/// and rebroadcasts.
pub fn set_obstacle_walkable(
    host: &impl SessionHost,
    name: &str,
    walkable: bool,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_walkable(name, walkable))?;
    emit_obstacles_and_state(host);
    Ok(())
}

/// Marks an obstacle a stopper for conveyed parts and rebroadcasts.
pub fn set_obstacle_stopper(
    host: &impl SessionHost,
    name: &str,
    stopper: bool,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_stopper(name, stopper))?;
    emit_obstacles_and_state(host);
    Ok(())
}

pub fn set_obstacle_material(
    host: &impl SessionHost,
    name: &str,
    material: Option<botrail_scene::Material>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_material(name, material))?;
    emit_obstacles_and_state(host);
    Ok(())
}

/// Sets or clears an obstacle's authored physics properties and
/// rebroadcasts (the studio shows nothing for them yet, but a saved
/// project must carry what the scene holds).
pub fn set_obstacle_physics(
    host: &impl SessionHost,
    name: &str,
    physics: Option<botrail_physics::BodyProps>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_physics(name, physics))?;
    emit_obstacles_and_state(host);
    Ok(())
}

/// Attaches or clears an obstacle's colour key and rebroadcasts.
pub fn set_obstacle_legend(
    host: &impl SessionHost,
    name: &str,
    legend: Option<botrail_scene::Legend>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_legend(name, legend))?;
    emit_obstacles_and_state(host);
    Ok(())
}

/// Writes a batch of obstacle (and frame) poses with a single broadcast.
/// Nothing is applied unless every name resolves, so a group drag cannot
/// half-move a subtree.
pub fn update_poses(
    host: &impl SessionHost,
    obstacles: Vec<(String, PoseMsg)>,
    frames: Vec<(String, PoseMsg)>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| {
        for (name, _) in &obstacles {
            if !scene.obstacles().iter().any(|o| &o.name == name) {
                return Err(SceneError::UnknownObstacle(name.clone()));
            }
        }
        for (name, pose) in &obstacles {
            scene.set_obstacle_pose(name, pose.into())?;
        }
        for (name, pose) in &frames {
            scene.add_frame(name, pose.into());
        }
        Ok::<(), SceneError>(())
    })?;
    emit_obstacles_and_state(host);
    host.emit(&host.with_scene(|scene| wire::frames_message(scene)));
    Ok(())
}

/// Renames a robot instance, returning the name it actually got. The
/// roster lives in `scene_init`, and that message resets the client store,
/// so the whole handshake follows it.
pub fn rename_robot(host: &impl SessionHost, robot: usize, name: &str) -> String {
    let final_name = host.with_scene(|scene| scene.rename_robot(robot, name));
    for msg in initial_messages(host) {
        host.emit(&msg);
    }
    final_name
}

/// Excuses a link pair of two different robots from collision checking.
/// `state` carries the collision list, so clients need it resent.
pub fn allow_inter_robot_collision(host: &impl SessionHost, a: (usize, usize), b: (usize, usize)) {
    host.with_scene(|scene| scene.allow_inter_robot_collision(a, b));
    emit_state(host);
}

pub fn set_obstacle_geometry(
    host: &impl SessionHost,
    name: &str,
    geometry: Geometry,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_obstacle_geometry(name, geometry))?;
    emit_obstacles_and_state(host);
    Ok(())
}

pub fn attach_obstacle_to(
    host: &impl SessionHost,
    robot: usize,
    group: Option<&str>,
    name: &str,
    link: Option<&str>,
    touch_links: Option<&[String]>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.attach_obstacle_in_group(robot, group, name, link, touch_links))?;
    emit_obstacles_and_state(host);
    Ok(())
}

/// Detaches an obstacle (its pose freezes where the robot holds it) and
/// rebroadcasts obstacles + state.
pub fn detach_obstacle(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.detach_obstacle(name))?;
    emit_obstacles_and_state(host);
    Ok(())
}

// -------------------------------------------------------- scenery joints

fn emit_scenery_joints(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::scenery_joints_message(scene));
    host.emit(&msg);
}

/// Declares (or replaces) a door, a drawer or a rack and rebroadcasts the
/// list. `origin` and `axis` are world coordinates as the scene stands.
#[allow(clippy::too_many_arguments)]
pub fn add_scenery_joint(
    host: &impl SessionHost,
    name: &str,
    kind: botrail_scene::scenery::SceneryJointKind,
    objects: Vec<String>,
    origin: nalgebra::Point3<f64>,
    axis: nalgebra::Vector3<f64>,
    range: (f64, f64),
    position: f64,
    base: Option<String>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| {
        scene.add_scenery_joint(name, kind, objects, origin, axis, range, position, base)
    })?;
    emit_scenery_joints(host);
    Ok(())
}

pub fn remove_scenery_joint(host: &impl SessionHost, name: &str) -> bool {
    let removed = host.with_scene(|scene| scene.remove_scenery_joint(name));
    if removed {
        emit_scenery_joints(host);
    }
    removed
}

/// Moves a scenery joint (held within its range) and rebroadcasts its
/// members' poses, the collisions and the joint. Returns where it stands.
pub fn set_scenery_joint(
    host: &impl SessionHost,
    name: &str,
    position: f64,
) -> Result<f64, SceneError> {
    let at = host.with_scene(|scene| scene.set_scenery_joint(name, position))?;
    emit_obstacles_and_state(host);
    emit_scenery_joints(host);
    Ok(at)
}

// --------------------------------------------------------------- frames

fn emit_frames(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::frames_message(scene));
    host.emit(&msg);
    // Toolpath overlays are resolved through part frames, so a frame move
    // re-resolves them — and so are the routes anchored on frames.
    emit_toolpaths(host);
    emit_routes(host);
}

fn emit_toolpaths(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::toolpaths_message(scene));
    host.emit(&msg);
}

/// Rebroadcasts the machine tools' controls and the part programs: after
/// a table entry, an M code or a program changed.
pub fn emit_nc(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::nc_message(scene));
    host.emit(&msg);
}

/// Adds or replaces a toolpath and rebroadcasts the overlay list.
pub fn upsert_toolpath(host: &impl SessionHost, toolpath: botrail_scene::toolpath::Toolpath) {
    host.with_scene(|scene| scene.add_toolpath(toolpath));
    emit_toolpaths(host);
}

/// Records a face diagnosis on a toolpath (the marks a `check_*` left)
/// and rebroadcasts the overlays so the studio draws them. An empty list
/// clears.
pub fn set_toolpath_marks(
    host: &impl SessionHost,
    name: &str,
    marks: Vec<botrail_scene::PathMark>,
) -> Result<(), String> {
    host.with_scene(|scene| scene.set_toolpath_marks(name, marks))
        .map_err(|e| e.to_string())?;
    emit_toolpaths(host);
    Ok(())
}

/// Removes a toolpath and rebroadcasts; `false` when it was unknown.
pub fn remove_toolpath(host: &impl SessionHost, name: &str) -> bool {
    let removed = host.with_scene(|scene| scene.remove_toolpath(name));
    if removed {
        emit_toolpaths(host);
    }
    removed
}

/// Adds/updates named world frames and rebroadcasts the frame list.
pub fn add_frames(host: &impl SessionHost, frames: Vec<(String, Isometry3<f64>)>) {
    host.with_scene(|scene| {
        for (name, pose) in frames {
            scene.add_frame(&name, pose);
        }
    });
    emit_frames(host);
}

/// Removes a named frame and rebroadcasts the frame list (and the toolpath
/// overlays, which may have referenced it).
pub fn remove_frame(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_frame(name))?;
    emit_frames(host);
    emit_toolpaths(host);
    Ok(())
}

// -------------------------------------------------------------- motions

fn emit_motions(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::motions_message(scene));
    host.emit(&msg);
}

pub fn add_segment_for(
    host: &impl SessionHost,
    robot: usize,
    group: Option<&str>,
    motion: &str,
    segment: Segment,
) -> Result<(), String> {
    host.with_scene(|scene| scene.add_segment_in_group(robot, group, motion, segment))
        .map_err(|e| e.to_string())?;
    emit_motions(host);
    Ok(())
}

pub fn remove_segment(host: &impl SessionHost, motion: &str, index: usize) -> Result<(), String> {
    host.with_scene(|scene| scene.remove_segment(motion, index))
        .map_err(|e| e.to_string())?;
    emit_motions(host);
    Ok(())
}

pub fn clear_motion(host: &impl SessionHost, motion: &str) -> Result<(), String> {
    host.with_scene(|scene| scene.clear_motion(motion))
        .map_err(|e| e.to_string())?;
    emit_motions(host);
    Ok(())
}

pub fn remove_motion(host: &impl SessionHost, motion: &str) -> Result<(), String> {
    host.with_scene(|scene| scene.remove_motion(motion))
        .map_err(|e| e.to_string())?;
    emit_motions(host);
    Ok(())
}

// ------------------------------------------------------------ sequences

fn emit_sequences(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::sequences_message(scene));
    host.emit(&msg);
    emit_io(host);
}

/// Rebroadcasts the I/O map (assignment layer + derivation). Called after
/// any edit the derivation reads: sequences, signals, sensors, devices,
/// and the map itself.
fn emit_io(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::io_message(scene));
    host.emit(&msg);
}

pub fn upsert_io_node(
    host: &impl SessionHost,
    node: botrail_scene::iomap::IoNode,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.upsert_io_node(node))?;
    emit_io(host);
    emit_bom(host);
    Ok(())
}

pub fn remove_io_node(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_io_node(name))?;
    emit_io(host);
    emit_bom(host);
    Ok(())
}

pub fn bind_io(
    host: &impl SessionHost,
    binding: botrail_scene::iomap::IoBinding,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.bind_io(binding))?;
    emit_io(host);
    Ok(())
}

pub fn unbind_io(
    host: &impl SessionHost,
    point: &botrail_scene::iomap::IoPointId,
    node: Option<&str>,
) -> Result<usize, SceneError> {
    let n = host.with_scene(|scene| scene.unbind_io(point, node))?;
    emit_io(host);
    Ok(n)
}

pub fn declare_io(host: &impl SessionHost, decl: botrail_scene::iomap::IoDecl) {
    host.with_scene(|scene| scene.declare_io(decl));
    emit_io(host);
}

pub fn undeclare_io(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.undeclare_io(name))?;
    emit_io(host);
    Ok(())
}

pub fn set_io_map(
    host: &impl SessionHost,
    io: botrail_scene::iomap::IoMap,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_io_map(io))?;
    emit_io(host);
    emit_bom(host);
    Ok(())
}

pub fn auto_assign_io(
    host: &impl SessionHost,
    sequences: Option<&[&str]>,
    reassign: bool,
) -> Result<botrail_scene::iomap::IoReport, botrail_scene::iomap::IoError> {
    let report = host.with_scene(|scene| scene.auto_assign_io(sequences, reassign))?;
    emit_io(host);
    Ok(report)
}

/// Adds or replaces a sequence wholesale and rebroadcasts the list.
pub fn upsert_sequence(host: &impl SessionHost, sequence: botrail_scene::seq::Sequence) {
    host.with_scene(|scene| scene.upsert_sequence(sequence));
    emit_sequences(host);
}

/// Adds or replaces a program from its message: the step chain and its
/// rungs and gates (a message without logic clears them).
pub fn upsert_program(host: &impl SessionHost, msg: &wire::SequenceMsg) {
    host.with_scene(|scene| {
        scene.upsert_sequence(wire::sequence_from_msg(msg));
        scene.upsert_logic(wire::logic_from_msg(msg));
    });
    emit_sequences(host);
}

pub fn remove_sequence(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_sequence(name))?;
    emit_sequences(host);
    Ok(())
}

/// Declares (or re-initializes) an internal signal and rebroadcasts.
pub fn define_signal(host: &impl SessionHost, name: &str, initial: bool) {
    host.with_scene(|scene| scene.define_signal(name, initial));
    emit_sequences(host);
}

pub fn remove_signal(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_signal(name))?;
    emit_sequences(host);
    Ok(())
}

pub fn define_word(
    host: &impl SessionHost,
    name: &str,
    initial: f64,
    integer: bool,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.define_word(name, initial, integer))?;
    emit_sequences(host);
    Ok(())
}

pub fn remove_word(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_word(name))?;
    emit_sequences(host);
    Ok(())
}

pub fn upsert_analog(
    host: &impl SessionHost,
    analog: botrail_scene::seq::Analog,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.upsert_analog(analog))?;
    emit_sequences(host);
    Ok(())
}

pub fn remove_analog(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_analog(name))?;
    emit_sequences(host);
    Ok(())
}

fn emit_sensors(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::sensors_message(scene));
    host.emit(&msg);
    emit_io(host);
}

/// Adds or replaces a pseudo-sensor and rebroadcasts the list.
fn emit_scenarios(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::scenarios_message(scene));
    host.emit(&msg);
}

pub fn upsert_scenario(
    host: &impl SessionHost,
    scenario: botrail_scene::seq::Scenario,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.upsert_scenario(scenario))?;
    emit_scenarios(host);
    Ok(())
}

pub fn remove_scenario(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_scenario(name))?;
    emit_scenarios(host);
    Ok(())
}

pub fn upsert_sensor(
    host: &impl SessionHost,
    sensor: botrail_scene::seq::Sensor,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.upsert_sensor(sensor))?;
    emit_sensors(host);
    emit_bom(host);
    Ok(())
}

pub fn remove_sensor(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_sensor(name))?;
    emit_sensors(host);
    emit_bom(host);
    Ok(())
}

fn emit_devices(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::devices_message(scene));
    host.emit(&msg);
    emit_io(host);
}

fn emit_cameras(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::cameras_message(scene));
    host.emit(&msg);
}

/// Adds or replaces a camera and rebroadcasts the list.
pub fn upsert_camera(
    host: &impl SessionHost,
    camera: botrail_scene::seq::Camera,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.upsert_camera(camera))?;
    emit_cameras(host);
    emit_bom(host);
    Ok(())
}

/// Adds or replaces several cameras at once (a stage's authored cameras on
/// import), broadcasting the list once.
pub fn upsert_cameras(
    host: &impl SessionHost,
    cameras: Vec<botrail_scene::seq::Camera>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| {
        cameras
            .into_iter()
            .try_for_each(|camera| scene.upsert_camera(camera))
    })?;
    emit_cameras(host);
    emit_bom(host);
    Ok(())
}

/// A `Camera` prim imported from a stage as a world fixture: named like
/// the stage's other prims, drawn with the studio's generic housing (the
/// prim has no geometry of its own to mark where it stands).
pub fn stage_camera(
    name: String,
    imported: &botrail_usd::ImportedCamera,
) -> botrail_scene::seq::Camera {
    botrail_scene::seq::Camera {
        name,
        body_visible: true,
        mount: botrail_scene::seq::CameraMount::World,
        pose: imported.pose,
        fov_deg: imported.optics.fov_deg,
        resolution: imported.optics.resolution,
        near: imported.optics.near,
        far: imported.optics.far,
    }
}

pub fn remove_camera(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_camera(name))?;
    emit_cameras(host);
    // Removal prunes any part pinned to it (the sensor pattern).
    emit_bom(host);
    Ok(())
}

fn emit_lidars(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::lidars_message(scene));
    host.emit(&msg);
}

/// Adds or replaces a LiDAR scanner and rebroadcasts the list.
pub fn upsert_lidar(
    host: &impl SessionHost,
    lidar: botrail_scene::seq::Lidar,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.upsert_lidar(lidar))?;
    emit_lidars(host);
    emit_bom(host);
    Ok(())
}

pub fn remove_lidar(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_lidar(name))?;
    emit_lidars(host);
    // Removal prunes any part pinned to it (the sensor pattern).
    emit_bom(host);
    Ok(())
}

/// Adds or replaces an auxiliary device and rebroadcasts the list.
/// Declares (or replaces) a weld flash and rebroadcasts the effects list.
pub fn add_weld_flash(
    host: &impl SessionHost,
    name: &str,
    signal: &str,
    robot: &str,
) -> Result<(), botrail_scene::SceneError> {
    host.with_scene(|scene| scene.add_weld_flash(name, signal, robot))?;
    if host.has_listeners() {
        let msg = host.with_scene(|scene| wire::effects_message(scene));
        host.emit(&msg);
    }
    Ok(())
}

/// Declares (or replaces) a cut trace and rebroadcasts the effects list.
pub fn add_cut_trace(
    host: &impl SessionHost,
    name: &str,
    signal: &str,
    robot: &str,
    spin_link: Option<&str>,
) -> Result<(), botrail_scene::SceneError> {
    host.with_scene(|scene| scene.add_cut_trace(name, signal, robot, spin_link))?;
    if host.has_listeners() {
        let msg = host.with_scene(|scene| wire::effects_message(scene));
        host.emit(&msg);
    }
    Ok(())
}

/// Declares (or replaces) a spray cone and rebroadcasts the effects list.
pub fn add_spray_cone(
    host: &impl SessionHost,
    name: &str,
    signal: &str,
    robot: &str,
    length: f64,
    radius: f64,
) -> Result<(), botrail_scene::SceneError> {
    host.with_scene(|scene| scene.add_spray_cone(name, signal, robot, length, radius))?;
    if host.has_listeners() {
        let msg = host.with_scene(|scene| wire::effects_message(scene));
        host.emit(&msg);
    }
    Ok(())
}

pub fn add_spin(
    host: &impl SessionHost,
    name: &str,
    signal: &str,
    robot: &str,
    link: &str,
) -> Result<(), botrail_scene::SceneError> {
    host.with_scene(|scene| scene.add_spin(name, signal, robot, link))?;
    if host.has_listeners() {
        let msg = host.with_scene(|scene| wire::effects_message(scene));
        host.emit(&msg);
    }
    Ok(())
}

/// Declares (or replaces) an indicator lamp and rebroadcasts the effects
/// list.
pub fn add_lamp(
    host: &impl SessionHost,
    name: &str,
    signal: &str,
    obstacle: &str,
    color: [f32; 3],
) -> Result<(), botrail_scene::SceneError> {
    host.with_scene(|scene| scene.add_lamp(name, signal, obstacle, color))?;
    if host.has_listeners() {
        let msg = host.with_scene(|scene| wire::effects_message(scene));
        host.emit(&msg);
    }
    Ok(())
}

/// One window of a live plant session (`bt.vc.Session`) to the connected
/// studios: the tracks after `sent` as a `bake_chunk` that is live from
/// the start, so the dock follows its head. Returns the clock the window
/// reached — the `sent` of the next call. With nobody listening nothing
/// is built and the window is skipped (a studio that connects later gets
/// the whole bands and lanes with its first window anyway).
pub fn emit_live_window(
    host: &impl SessionHost,
    scene: &Scene,
    live: &botrail_scene::rollout::LiveRollout,
    sent: f64,
    done: bool,
) -> f64 {
    if !host.has_listeners() {
        return live.t();
    }
    let window = live.timeline_since(sent);
    let chunk = timeline_window_msg(scene, &window, sent);
    let reached = window.duration;
    // A window with nothing sampled yet (less than a lattice step since
    // the last) waits for the next, as a streaming bake's does.
    let has_samples = chunk.robots.iter().any(|r| !r.trajectory.times.is_empty())
        || chunk.objects.iter().any(|o| !o.poses.is_empty())
        || chunk.vehicles.iter().any(|v| !v.poses.is_empty());
    if !done && !has_samples {
        return sent;
    }
    host.emit(&ServerMessage::BakeChunk {
        stream: None,
        from: sent,
        done,
        live_from: Some(0.0),
        timeline: chunk,
    });
    reached
}

/// Places a vehicle at one of its stations as if authored there — its
/// body, its load and the robots on it (`Scene::place_vehicle`).
pub fn place_vehicle(
    host: &impl SessionHost,
    device: &str,
    station: &str,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.place_vehicle(device, station))?;
    emit_devices(host);
    emit_obstacles_and_state(host);
    Ok(())
}

pub fn upsert_device(host: &impl SessionHost, device: botrail_scene::seq::Device) {
    host.with_scene(|scene| scene.upsert_device(device));
    emit_devices(host);
    emit_bom(host);
}

pub fn remove_device(host: &impl SessionHost, name: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_device(name))?;
    emit_devices(host);
    emit_bom(host);
    Ok(())
}

/// Rebroadcasts the bill of materials — after a pin changes, and after a
/// resident that has a line on it comes or goes (its row appears, moves
/// or disappears, and a pruned pin with it).
fn emit_bom(host: &impl SessionHost) {
    if !host.has_listeners() {
        return;
    }
    let msg = host.with_scene(|scene| wire::bom_message(scene));
    host.emit(&msg);
}

/// Pins a part to a resident or group and rebroadcasts the pinning list.
/// Returns the kind the target resolved to.
pub fn set_part(
    host: &impl SessionHost,
    target: &str,
    kind: Option<botrail_scene::part::PartTargetKind>,
    part: botrail_scene::part::Part,
) -> Result<botrail_scene::part::PartTargetKind, SceneError> {
    let kind = host.with_scene(|scene| scene.set_part(target, kind, part))?;
    emit_bom(host);
    Ok(kind)
}

/// Adds an item — an article with no body in the scene — to the bill, or
/// replaces the part of the item of that name, and rebroadcasts.
pub fn set_item(
    host: &impl SessionHost,
    name: &str,
    parent: Option<&str>,
    part: botrail_scene::part::Part,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_item(name, parent, part))?;
    emit_bom(host);
    Ok(())
}

/// Records the generator behind the part on `target` (`None` forgets it).
/// The bill does not show it, so nothing is rebroadcast.
pub fn set_part_generator(
    host: &impl SessionHost,
    target: &str,
    kind: Option<botrail_scene::part::PartTargetKind>,
    generator: Option<botrail_scene::part::PartGenerator>,
) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.set_part_generator(target, kind, generator))
}

/// Unpins the part on `target` and rebroadcasts.
pub fn remove_part(host: &impl SessionHost, target: &str) -> Result<(), SceneError> {
    host.with_scene(|scene| scene.remove_part(target))?;
    emit_bom(host);
    Ok(())
}

/// Rolls out a sequence against a scene snapshot and emits the outcome as
/// a `sequence_result` message.
/// The rollout options a client's simulate request asks for: the engine's
/// defaults, with the time cap it names (a finite, positive number of
/// seconds) — a cell longer than the default 120 s is simulated from the
/// studio by raising it, and a stall under a fault still surfaces at it.
fn rollout_options(max_duration: Option<f64>) -> botrail_scene::rollout::RolloutOptions {
    let mut options = botrail_scene::rollout::RolloutOptions::default();
    if let Some(cap) = max_duration.filter(|cap| cap.is_finite() && *cap > 0.0) {
        options.max_duration = cap;
    }
    options
}

/// A client's sequence bake, kinematic or — with `physics` — under the
/// host's engine and options; a host without one refuses the physics
/// request inside the `sequence_result` so the client's toggle can fall
/// back.
fn simulate_client_bake(
    host: &impl SessionHost,
    names: &[&str],
    scenario: Option<&str>,
    mut options: botrail_scene::rollout::RolloutOptions,
    physics: bool,
) -> Result<SequenceTimeline, String> {
    host.before_bake();
    let backend = if physics {
        let Some((backend, physics)) = host.physics() else {
            let label = names.join(" + ");
            emit_physics_refused(host, &label, scenario);
            return Err(PHYSICS_UNAVAILABLE.to_string());
        };
        options.physics = Some(physics);
        Some(backend)
    } else {
        None
    };
    simulate_sequences_and_emit_with(host, names, scenario, &options, backend)
}

/// What a host without a physics engine says to a physics request.
pub const PHYSICS_UNAVAILABLE: &str =
    "physics is not available on this host: bake from Python (`bt.studio(scene)` serves \
     the studio with an engine), or keep the physics toggle off";

/// Answers a physics request on a host without an engine: a failed
/// `sequence_result` under `label`, so the client's toggle falls back.
pub fn emit_physics_refused(host: &impl SessionHost, label: &str, scenario: Option<&str>) {
    emit_physics_failed(host, label, scenario, PHYSICS_UNAVAILABLE.to_string());
}

/// A physics bake that could not run, reported to the clients.
pub fn emit_physics_failed(
    host: &impl SessionHost,
    label: &str,
    scenario: Option<&str>,
    error: String,
) {
    emit_stream_failed(host, label, scenario, error, None);
}

/// A streaming bake that could not start or ended in an error, reported
/// to the clients under its id (`start_bake`'s `stream`): a client that
/// has since started another stream knows the failure is not its own.
pub fn emit_stream_failed(
    host: &impl SessionHost,
    label: &str,
    scenario: Option<&str>,
    error: String,
    stream: Option<u32>,
) {
    host.emit(&ServerMessage::SequenceResult {
        ok: false,
        sequence: label.to_string(),
        scenario: scenario
            .filter(|s| *s != botrail_scene::seq::BASELINE_SCENARIO)
            .map(str::to_string),
        error: Some(error),
        timeline: None,
        planning_time_ms: None,
        stream,
    });
}

/// Simulated seconds per streamed chunk of a bake that runs as fast as
/// it can (a program bake).
pub const STREAM_CHUNK_SECONDS: f64 = 0.25;

/// Simulated seconds per streamed chunk of a paced bake — the world under
/// gravity, watched live and poked (design-physics-pick.md): a display
/// frame, so a hand on a body sees its answer within a frame or two.
pub const STREAM_CHUNK_SECONDS_LIVE: f64 = 1.0 / 30.0;

/// How far a paced stream may run ahead of the wall clock (s): far
/// enough that playback never waits, close enough that a stop lands
/// about where the viewer is watching.
pub const STREAM_LEAD_SECONDS: f64 = 1.0;

/// The longest a live stream sleeps without asking whether it was
/// stopped (s).
pub const STREAM_SLEEP_SLICE_SECONDS: f64 = 0.05;

/// The label a bake's results carry: its programs, or `physics` for the
/// cell with no program.
pub fn bake_label(names: &[String]) -> String {
    if names.is_empty() {
        "physics".to_string()
    } else {
        names.join(" + ")
    }
}

/// How a streaming bake runs (see [`run_bake_stream`]).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StreamMode {
    /// The client's name for the stream (`start_bake`'s `stream`),
    /// echoed on every chunk and on its failure: a client that has moved
    /// on to a newer stream tells this one's last chunks apart.
    pub id: Option<u32>,
    /// Live from the start: the world with no program, watched and
    /// poked as it runs.
    pub pace: bool,
    /// When the programs end, the world runs on live until the stream is
    /// stopped — the result of a physics run, open to a hand
    /// (design-physics-pick.md §7). The programs' bake is retained as it
    /// stood at their end; the tail is not part of it.
    pub tail: bool,
    /// Keep nothing of the live stretch (design-physics-pick.md §8): the
    /// rollout forgets each window once it is sent, and the world with no
    /// program retains no bake at its end — to see it again is to run it
    /// again. The programs of a run with a tail are retained all the
    /// same, at their end.
    pub forget: bool,
}

/// A streaming bake (design-world-physics.md §3.6): the programs `names`
/// — or, with none, the world under gravity — advanced chunk by chunk and
/// sent as `bake_chunk`s until the programs end, `stop` says so, or the
/// program-less bake reaches `options.max_duration`. A program still
/// waiting at the cap fails the way a batch bake does (timed out), after
/// its last chunk. A program bake runs as fast as it can; a *live*
/// stretch holds the simulated clock at most [`STREAM_LEAD_SECONDS`]
/// ahead of the wall clock with `sleep`, so a hand's pull shows as it
/// happens and a stop lands where the viewer is. The world with no
/// program is live from the start (`mode.pace`); a program bake with
/// `mode.tail` goes live when its programs end and the world runs on
/// until stopped. Every chunk carries the stream's id and, once live,
/// from when (`live_from`). `steer` runs before every tick with the live
/// rollout: what the viewer does to the world as it runs (a hand on a
/// body, design-physics-pick.md). The bake is retained (`store_baked`)
/// like any sequence result — the whole stream on the way out, or with a
/// tail the programs' bake at their end — and returned; with
/// `mode.forget` the live stretch is not kept (the rollout forgets each
/// window once sent), so the world with no program retains nothing and
/// returns `None`. Each chunk is sampled from
/// [`LiveRollout::timeline_since`], so a long stream costs the same per
/// chunk as a short one. `scene` is the snapshot to bake (the scenario
/// already applied), `scenario` its name for the timeline's
/// self-description.
///
/// [`LiveRollout::timeline_since`]: botrail_scene::rollout::LiveRollout::timeline_since
#[allow(clippy::too_many_arguments)]
pub fn run_bake_stream(
    host: &impl SessionHost,
    scene: &Scene,
    names: &[&str],
    scenario: Option<&str>,
    options: &botrail_scene::rollout::RolloutOptions,
    backend: Option<Box<dyn botrail_physics::PhysicsBackend>>,
    stop: &dyn Fn() -> bool,
    sleep: &dyn Fn(f64),
    mode: StreamMode,
    steer: &dyn Fn(&mut botrail_scene::rollout::LiveRollout),
) -> Result<Option<SequenceTimeline>, String> {
    let debug = std::env::var("BT_PHYS_DEBUG").is_ok();
    // For a stream with no program — the world under gravity — this is
    // the world's time, not a program's cap: the seconds the client asked
    // for, or forever (`+inf`, the studio's toggle) until it stops it.
    let cap = options.max_duration;
    let opened_at = host.now_ms();
    let mut live = if names.is_empty() {
        scene
            .open_physics_rollout(cap, options, backend)
            .map_err(|e| e.to_string())?
    } else {
        scene
            .open_rollout(names, options, backend)
            .map_err(|e| e.to_string())?
    };
    if debug {
        eprintln!(
            "STREAM open: {:.1} ms ({} obstacles, {} programs)",
            host.now_ms() - opened_at,
            scene.obstacles().len(),
            names.len()
        );
    }
    let scenario = scenario
        .filter(|s| *s != botrail_scene::seq::BASELINE_SCENARIO)
        .map(str::to_string);
    let dt = live.dt();
    let ticks = |seconds: f64| (seconds / dt).round().max(1.0) as usize;
    // From when the stream is live: the world with no program from the
    // start, a program bake with a tail from its programs' end.
    let mut live_from = mode.pace.then_some(0.0);
    let mut ticks_per_chunk = ticks(if mode.pace {
        STREAM_CHUNK_SECONDS_LIVE
    } else {
        STREAM_CHUNK_SECONDS
    });
    let t_start = host.now_ms();
    // The wall-clock instant a live stretch paces the simulated zero to.
    let mut t0 = t_start;
    let mut sent = 0.0;
    let mut chunks = 0usize;
    // The programs' bake, kept at their end while the world runs on.
    let mut retained: Option<SequenceTimeline> = None;
    // Whether the programs are over and the world runs on after them.
    let tailing = |live_from: Option<f64>| !names.is_empty() && live_from.is_some();
    // The last chunk goes out before an error is reported, so the clip up
    // to the failure stays on the dock under the diagnosis.
    let mut failure: Option<String> = None;
    loop {
        let stopped = stop();
        if !stopped {
            for _ in 0..ticks_per_chunk {
                if (live.finished() && !tailing(live_from))
                    || (names.is_empty() && live.t() + 1e-9 >= cap)
                {
                    break;
                }
                steer(&mut live);
                if let Err(e) = live.tick() {
                    failure = Some(e.to_string());
                    break;
                }
            }
        }
        // The programs just ended: their bake is kept as it stands, and
        // the world runs on live from here, paced from now.
        if mode.tail
            && !stopped
            && failure.is_none()
            && !names.is_empty()
            && live_from.is_none()
            && live.finished()
        {
            let mut timeline = live.timeline();
            timeline.scenario = scenario.clone();
            host.store_baked(scene, &timeline);
            retained = Some(timeline);
            live_from = Some(live.t());
            ticks_per_chunk = ticks(STREAM_CHUNK_SECONDS_LIVE);
            t0 = host.now_ms() - live.t() * 1000.0;
        }
        let done = stopped
            || failure.is_some()
            || (live.finished() && !tailing(live_from))
            || (names.is_empty() && live.t() + 1e-9 >= cap);
        let ticked_at = host.now_ms();
        let window = live.timeline_since(sent);
        let chunk = timeline_window_msg(scene, &window, sent);
        let from = sent;
        sent = window.duration;
        let has_samples = chunk.robots.iter().any(|r| !r.trajectory.times.is_empty())
            || chunk.objects.iter().any(|o| !o.poses.is_empty())
            || chunk.vehicles.iter().any(|v| !v.poses.is_empty());
        if done || has_samples {
            host.emit(&ServerMessage::BakeChunk {
                stream: mode.id,
                from,
                done,
                live_from,
                timeline: chunk,
            });
            chunks += 1;
            if debug && chunks == 1 {
                eprintln!(
                    "STREAM first chunk: ticks {:.1} ms, window+emit {:.1} ms, t = {:.2} s",
                    ticked_at - t_start,
                    host.now_ms() - ticked_at,
                    sent
                );
            }
        }
        if done {
            break;
        }
        if mode.forget && live_from.is_some() {
            // Sent is shown: the live world keeps no past.
            live.forget_before(sent);
        }
        if live_from.is_some() {
            // Sleep off whatever runs past the lead, in slices, so a stop
            // is heard within one.
            let mut wait = sent - (host.now_ms() - t0) / 1000.0 - STREAM_LEAD_SECONDS;
            while wait > 0.0 && !stop() {
                let slice = wait.min(STREAM_SLEEP_SLICE_SECONDS);
                sleep(slice);
                wait -= slice;
            }
        }
    }
    if debug {
        eprintln!(
            "STREAM end: {} chunks, {:.2} s simulated in {:.1} ms",
            chunks,
            sent,
            host.now_ms() - t_start
        );
    }
    if let Some(error) = failure {
        return Err(error);
    }
    if let Some(timeline) = retained {
        return Ok(Some(timeline));
    }
    if mode.forget && live_from.is_some() {
        // The world with no program, watched and gone.
        return Ok(None);
    }
    let mut timeline = live.finish();
    timeline.scenario = scenario;
    host.after_bake(scene, &mut timeline);
    host.store_baked(scene, &timeline);
    if !timeline.cloths.is_empty() && host.has_listeners() {
        // The chunks went out before the cloth existed: the whole bake,
        // cloth included, replaces the streamed clip.
        host.emit(&ServerMessage::SequenceResult {
            ok: true,
            sequence: bake_label(&timeline.sequences),
            scenario: timeline.scenario.clone(),
            error: None,
            timeline: Some(timeline_display_msg(scene, &timeline)),
            planning_time_ms: None,
            stream: None,
        });
    }
    Ok(Some(timeline))
}

pub fn simulate_sequence_and_emit(
    host: &impl SessionHost,
    name: &str,
    scenario: Option<&str>,
    options: &botrail_scene::rollout::RolloutOptions,
) -> Result<botrail_scene::rollout::SequenceTimeline, String> {
    simulate_sequences_and_emit(host, &[name], scenario, options)
}

/// The last successful bake as a `sequence_result` message, for late
/// joiners: the normal flow is "script bakes, then the browser opens",
/// and without this replay a studio connecting after a headless
/// `simulate_sequence` sees a scene with no cycle to play. Mirrors the
/// recording replay.
pub fn baked_result_message(host: &impl SessionHost) -> Option<ServerMessage> {
    let (scene, timeline) = host.baked()?;
    Some(ServerMessage::SequenceResult {
        ok: true,
        sequence: bake_label(&timeline.sequences),
        scenario: timeline.scenario.clone(),
        error: None,
        timeline: Some(timeline_msg_for_studio(&scene, &timeline)),
        planning_time_ms: None,
        stream: None,
    })
}

/// Rolls out several sequences *concurrently* (one scan advances every
/// program, in list order) and emits the outcome as a `sequence_result`
/// message — the result is one timeline, so playback and the timing chart
/// need no notion of "which program" beyond the qualified step names.
///
/// `scenario` applies a named initial-state delta to the snapshot before
/// the rollout — and everything downstream (the broadcast timeline's FK
/// and object poses, the retained bake the USD download serves) reads
/// the *applied* snapshot, so a scenario-moved obstacle is where the
/// scenario put it, everywhere.
pub fn simulate_sequences_and_emit(
    host: &impl SessionHost,
    names: &[&str],
    scenario: Option<&str>,
    options: &botrail_scene::rollout::RolloutOptions,
) -> Result<botrail_scene::rollout::SequenceTimeline, String> {
    simulate_sequences_and_emit_with(host, names, scenario, options, None)
}

/// [`simulate_sequences_and_emit`] with an injected physics backend
/// (design-physics.md): dynamic obstacles run under the engine, and the
/// timeline says so. `None` is the kinematic bake, bit for bit.
pub fn simulate_sequences_and_emit_with(
    host: &impl SessionHost,
    names: &[&str],
    scenario: Option<&str>,
    options: &botrail_scene::rollout::RolloutOptions,
    backend: Option<Box<dyn botrail_physics::PhysicsBackend>>,
) -> Result<botrail_scene::rollout::SequenceTimeline, String> {
    simulate_sequences_and_emit_driven(host, names, scenario, options, backend, Vec::new())
}

/// [`simulate_sequences_and_emit_with`] with registered policies for the
/// sequences' `Policy` steps (design-rl.md R3).
pub fn simulate_sequences_and_emit_driven(
    host: &impl SessionHost,
    names: &[&str],
    scenario: Option<&str>,
    options: &botrail_scene::rollout::RolloutOptions,
    backend: Option<Box<dyn botrail_physics::PhysicsBackend>>,
    policies: Vec<(String, Box<dyn botrail_scene::rl::PolicyDriver>)>,
) -> Result<botrail_scene::rollout::SequenceTimeline, String> {
    let name = names.join(" + ");
    bake_and_emit(host, &name, scenario, |snapshot| {
        snapshot
            .simulate_sequences_driven(names, options, backend, policies)
            .map_err(|e| e.to_string())
    })
}

/// Bakes `duration` seconds of the cell with no program at all
/// ([`Scene::simulate_physics_with`] — design-world-physics.md W0) and
/// broadcasts the result like a sequence bake, labelled `physics`.
pub fn simulate_physics_and_emit_with(
    host: &impl SessionHost,
    duration: f64,
    scenario: Option<&str>,
    options: &botrail_scene::rollout::RolloutOptions,
    backend: Option<Box<dyn botrail_physics::PhysicsBackend>>,
) -> Result<SequenceTimeline, String> {
    bake_and_emit(host, "physics", scenario, |snapshot| {
        snapshot
            .simulate_physics_with(duration, options, backend)
            .map_err(|e| e.to_string())
    })
}

/// The shared shape of a bake request: apply the scenario to a snapshot,
/// run the bake against it, retain and broadcast the result (or its
/// diagnosis) as a `sequence_result`.
fn bake_and_emit(
    host: &impl SessionHost,
    name: &str,
    scenario: Option<&str>,
    run: impl FnOnce(&Scene) -> Result<SequenceTimeline, String>,
) -> Result<SequenceTimeline, String> {
    let scenario = scenario.filter(|s| *s != botrail_scene::seq::BASELINE_SCENARIO);
    let mut snapshot = host.snapshot();
    let applied = scenario
        .map(|s| snapshot.apply_scenario(s).map(|()| s))
        .transpose()
        .map_err(|e| e.to_string());
    let result = applied.and_then(|applied| {
        let t0 = host.now_ms();
        let mut result = run(&snapshot);
        if let Ok(timeline) = &mut result {
            timeline.scenario = applied.map(str::to_string);
            host.after_bake(&snapshot, timeline);
        }
        result.map(|timeline| (timeline, host.now_ms() - t0))
    });
    let msg = match &result {
        Ok((timeline, ms)) => {
            host.store_baked(&snapshot, timeline);
            ServerMessage::SequenceResult {
                ok: true,
                sequence: name.to_string(),
                scenario: timeline.scenario.clone(),
                error: None,
                timeline: Some(timeline_display_msg(&snapshot, timeline)),
                planning_time_ms: Some(*ms),
                stream: None,
            }
        }
        Err(e) => ServerMessage::SequenceResult {
            ok: false,
            sequence: name.to_string(),
            scenario: scenario.map(str::to_string),
            error: Some(e.clone()),
            timeline: None,
            planning_time_ms: None,
            stream: None,
        },
    };
    host.emit(&msg);
    result.map(|(timeline, _)| timeline)
}

/// Bakes the host's retained rollout as a downloadable usda document.
/// Robot-asset references are flagged rather than resolved: a browser
/// download is one file, so a layer that references a USD robot's asset
/// directory only replays next to those assets (Python's `export_usd`
/// copies them; catalog/URDF robots are self-contained and carry no
/// warning).
fn export_usd_document(host: &impl SessionHost, fps: f64) -> ServerMessage {
    let refused = |error: String| ServerMessage::UsdDocument {
        ok: false,
        name: String::new(),
        text: None,
        error: Some(error),
        warnings: Vec::new(),
    };
    let Some((scene, timeline)) = host.baked() else {
        return refused("nothing to export yet — simulate a sequence first".to_string());
    };
    let mut stem = if timeline.sequences.is_empty() {
        "cell".to_string()
    } else {
        timeline.sequences.join("_")
    };
    if let Some(scenario) = &timeline.scenario {
        stem.push('_');
        stem.push_str(scenario);
    }
    // One file, no siblings: the meshes go inline for the download.
    let options = botrail_usd::export::ExportOptions {
        fps,
        mesh_layers: false,
    };
    let exported = match usd::bake_timeline(&scene, &timeline, &options, None, None, &stem) {
        Ok(exported) => exported,
        Err(e) => return refused(e),
    };
    let text = match exported.to_usda() {
        Ok(text) => text,
        Err(e) => return refused(e.to_string()),
    };
    let mut warnings = exported.warnings;
    if !exported.assets.is_empty() {
        warnings.push(format!(
            "the layer references robot assets ({}_assets/…) the download does not \
             carry — place it next to a Python `export_usd` output, or use that \
             export directly, for a portable copy",
            stem
        ));
    }
    ServerMessage::UsdDocument {
        ok: true,
        name: format!("{stem}.usda"),
        text: Some(text),
        error: None,
        warnings,
    }
}

/// The samples a second a whole cycle is sent with: thirty, up to ten
/// minutes of plant; fifteen up to twenty minutes; ten beyond. The
/// studio reads between two samples, so a coarser grid plays the same
/// picture — and a line's shift, at thirty a second, is more than a
/// browser takes in one message.
pub fn playback_rate(duration: f64) -> f64 {
    if duration <= 600.0 {
        30.0
    } else if duration <= 1200.0 {
        15.0
    } else {
        10.0
    }
}

/// A pose as a whole cycle is sent with it: to the micron, and its turn
/// to as fine — all a picture shows, in half the digits a pose worked
/// out down a chain of links comes with.
fn told(pose: PoseMsg) -> PoseMsg {
    fn fine(v: f64) -> f64 {
        let r = (v * 1e6).round() / 1e6;
        // (No negative zero: it would be sent with its sign.)
        if r == 0.0 {
            0.0
        } else {
            r
        }
    }
    PoseMsg {
        position: pose.position.map(fine),
        quaternion: pose.quaternion.map(fine),
    }
}

/// Samples a baked timeline at ~30Hz for playback: every robot rides its
/// embedded trajectory (link poses precomputed for URDF robots) on one
/// shared sample grid, tracked objects get world-pose tracks derived from
/// their spans (via each carrier's FK). The poses are as computed — what
/// a pass that works on the cycle reads (a rope's bake); the studio is
/// sent [`timeline_display_msg`].
pub fn timeline_msg(
    scene: &Scene,
    timeline: &botrail_scene::rollout::SequenceTimeline,
) -> wire::TimelineMsg {
    timeline_msg_at(scene, timeline, 30.0, false)
}

/// The timeline as a picture: [`timeline_msg`] at the rate its length
/// asks for ([`playback_rate`]), its poses to the micron ([`told`]).
pub fn timeline_display_msg(
    scene: &Scene,
    timeline: &botrail_scene::rollout::SequenceTimeline,
) -> wire::TimelineMsg {
    timeline_msg_at(scene, timeline, playback_rate(timeline.duration), true)
}

fn timeline_msg_at(
    scene: &Scene,
    timeline: &botrail_scene::rollout::SequenceTimeline,
    rate: f64,
    display: bool,
) -> wire::TimelineMsg {
    // All robot tracks span [0, duration], so their resample grids agree —
    // the objects' shared time base.
    let sampled: Vec<(Vec<f64>, Vec<Vec<f64>>)> = timeline
        .robots
        .iter()
        .map(|track| track.trajectory.resample(1.0 / rate))
        .collect();
    // A robot-less cell (a conveyor line, an AGV loop) still has objects
    // and vehicles to animate, so the clock is built from the duration at
    // the same rate the robot resample would have used.
    let grid: Vec<f64> = match sampled.first() {
        Some((times, _)) => times.clone(),
        None => {
            let steps = (timeline.duration * rate).ceil().max(1.0) as usize;
            (0..=steps)
                .map(|k| (k as f64 / steps as f64) * timeline.duration)
                .collect()
        }
    };
    let rows: Vec<Vec<Vec<f64>>> = sampled.into_iter().map(|(_, rows)| rows).collect();
    timeline_msg_on(scene, timeline, grid, rows, None, display)
}

/// The window of a timeline after `from`: the tracks sampled on the
/// 30 Hz lattice `k / 30` at every point in `(from, duration]` — an
/// absolute lattice, so consecutive windows of a growing bake concatenate
/// into one continuous track set (the streaming bake's chunks). Constant
/// tracks are not collapsed: a chunk's arrays all have the window's
/// length. Step bands, branches and signal lanes are the whole bake so
/// far; the touches only those that began in the window, after `from`
/// (the previous window's end), so none goes out twice. `timeline` may
/// be the whole bake or only what the window reads (`timeline_since`).
pub fn timeline_window_msg(
    scene: &Scene,
    timeline: &botrail_scene::rollout::SequenceTimeline,
    from: f64,
) -> wire::TimelineMsg {
    const RATE: f64 = 30.0;
    let mut grid = Vec::new();
    let mut k = ((from + 1e-9) * RATE).floor() as i64 + 1;
    while (k as f64) / RATE <= timeline.duration + 1e-9 {
        grid.push(k as f64 / RATE);
        k += 1;
    }
    let rows: Vec<Vec<Vec<f64>>> = timeline
        .robots
        .iter()
        .map(|track| grid.iter().map(|&t| track.trajectory.sample(t)).collect())
        .collect();
    timeline_msg_on(scene, timeline, grid, rows, Some(from), false)
}

/// A cloth track's wire form: its own samples, not the playback grid's. A
/// window after `from` keeps the samples after it.
fn cloth_track_msg(
    track: &botrail_scene::cloth::ClothTrack,
    window: Option<f64>,
) -> wire::ClothTrackMsg {
    let first = window.map_or(0, |from| track.times.partition_point(|&t| t <= from + 1e-9));
    wire::ClothTrackMsg {
        name: track.name.clone(),
        triangles: track.triangles.clone(),
        times: track.times[first..].to_vec(),
        points: track.points[first..].to_vec(),
        held: if track.held.iter().all(Vec::is_empty) {
            Vec::new()
        } else {
            track.held[first..].to_vec()
        },
        landmarks: track.landmarks.clone(),
    }
}

/// The wire form of a timeline sampled on `grid`, with `rows[r][k]` robot
/// `r`'s joints at `grid[k]`. The whole timeline (`window: None`) folds
/// tracks that never move into a single pose; a window after `from`
/// keeps every sample so it can be appended, and only the touches that
/// began after `from`.
/// The samples of a robot's track that say something: the first and the
/// last, both ends of every stretch it stands still, and all of every
/// move. Standing still is told against the sample the stretch began
/// with, to a billionth of a radian (or of a metre): a trajectory
/// resampled across a wait wobbles in its last bits, and a wobble
/// compared sample to sample would read as a move the whole wait long.
fn telling_samples(rows: &[Vec<f64>]) -> Vec<usize> {
    const STILL: f64 = 1e-9;
    let mut keep = Vec::new();
    let Some(mut anchor) = rows.first() else {
        return keep;
    };
    keep.push(0);
    for (k, row) in rows.iter().enumerate().skip(1) {
        let still = row.len() == anchor.len()
            && row.iter().zip(anchor).all(|(a, b)| (a - b).abs() <= STILL);
        if !still {
            if keep.last() != Some(&(k - 1)) {
                keep.push(k - 1);
            }
            keep.push(k);
            anchor = row;
        }
    }
    if keep.last() != Some(&(rows.len() - 1)) {
        keep.push(rows.len() - 1);
    }
    keep
}

fn timeline_msg_on(
    scene: &Scene,
    timeline: &botrail_scene::rollout::SequenceTimeline,
    grid: Vec<f64>,
    rows: Vec<Vec<Vec<f64>>>,
    window: Option<f64>,
    display: bool,
) -> wire::TimelineMsg {
    let collapse = window.is_none();
    // A picture's poses go rounded ([`told`]).
    let pose_msg = |pose: &nalgebra::Isometry3<f64>| -> PoseMsg {
        if display {
            told(PoseMsg::from(pose))
        } else {
            PoseMsg::from(pose)
        }
    };
    let sampled: Vec<(Vec<f64>, Vec<Vec<f64>>)> =
        rows.into_iter().map(|r| (grid.clone(), r)).collect();
    // A window's touches: those that began strictly after the previous
    // window's end. (Step bands, branches and signal lanes go whole
    // either way: the client replaces them, and an open step's band grows
    // with the clock.)
    let window_from = window.unwrap_or(f64::NEG_INFINITY);
    let grid: &[f64] = &grid;

    // A mounted robot's base moves; everything that does FK off it has to
    // ask the track, not the parked scene.
    let base_at = |r: usize, t: f64| -> nalgebra::Isometry3<f64> {
        botrail_scene::rollout::SequenceTimeline::base_pose(&timeline.robots[r], t)
            .unwrap_or(*scene.robots()[r].base_pose())
    };

    let mut object_tracks: Vec<wire::ObjectTrackMsg> = timeline
        .objects
        .iter()
        .map(|track| wire::ObjectTrackMsg {
            name: track.name.clone(),
            poses: Vec::with_capacity(grid.len()),
            visible: Vec::with_capacity(grid.len()),
            at: Vec::new(),
            shown: Vec::new(),
        })
        .collect();
    if !object_tracks.is_empty() {
        for (k, &t) in grid.iter().enumerate() {
            let all_poses: Vec<Vec<nalgebra::Isometry3<f64>>> = scene
                .robots()
                .iter()
                .enumerate()
                .map(|(r, sr)| {
                    botrail_kin::forward_kinematics_with_base(
                        &sr.model,
                        &sampled[r].1[k],
                        &base_at(r, t),
                    )
                    .expect("timeline q has robot DOF")
                })
                .collect();
            for (msg, track) in object_tracks.iter_mut().zip(&timeline.objects) {
                let pose =
                    botrail_scene::rollout::SequenceTimeline::object_pose(track, &all_poses, t)
                        .unwrap_or_default();
                msg.poses.push(pose_msg(&pose));
                msg.visible
                    .push(botrail_scene::rollout::SequenceTimeline::object_visible(
                        track, t,
                    ));
            }
        }
    }

    for msg in &mut object_tracks {
        if msg.visible.iter().all(|v| *v) {
            msg.visible.clear();
        }
        if !collapse {
            continue;
        }
        // A track that never moves and is always drawn collapses to a
        // single pose — the client reads a one-pose track as constant.
        if msg.visible.is_empty()
            && msg.poses.len() > 1
            && msg.poses.iter().all(|p| *p == msg.poses[0])
        {
            msg.poses.truncate(1);
            continue;
        }
        // Every other track goes with the samples that say something: a
        // part that waits most of the cycle, a carve stage on screen for
        // two seconds of it — a hundred stages would otherwise each ship
        // a copy of the whole grid. Those samples are counted on the
        // robots' clock, which the message carries; a cell without a
        // robot has its clock rebuilt by the client from its densest
        // track, so there every track stays a pose a sample.
        if timeline.robots.is_empty() {
            continue;
        }
        *msg = std::mem::replace(
            msg,
            wire::ObjectTrackMsg {
                name: String::new(),
                poses: Vec::new(),
                visible: Vec::new(),
                at: Vec::new(),
                shown: Vec::new(),
            },
        )
        .sparse();
    }

    // The vehicle frames, sampled like the object tracks — they place the
    // mounted sensors during playback. The robot-less clock above covers
    // them too, so every track shares one grid.
    let mut vehicles: Vec<wire::VehicleTrackMsg> = timeline
        .vehicles
        .iter()
        .map(|track| wire::VehicleTrackMsg {
            name: track.name.clone(),
            poses: grid
                .iter()
                .map(|&t| {
                    pose_msg(
                        &botrail_scene::rollout::SequenceTimeline::span_pose(&track.spans, &[], t)
                            .unwrap_or_default(),
                    )
                })
                .collect(),
        })
        .collect();
    for msg in &mut vehicles {
        if collapse && msg.poses.len() > 1 && msg.poses.iter().all(|p| *p == msg.poses[0]) {
            msg.poses.truncate(1);
        }
    }

    let robots = timeline
        .robots
        .iter()
        .zip(sampled)
        .enumerate()
        .map(|(r, (track, (times, joint_positions)))| {
            let sr = &scene.robots()[r];
            // Every robot but the first — whose samples are the clock the
            // objects' tracks are counted on — goes with the samples that
            // say something: all of them where it moves, one at each end
            // of a stretch it stands still. The client interpolates
            // between two samples, so a still stretch reads still; a
            // line's worth of machines waits most of the time, and a pose
            // for every link at every thirtieth of a second of that is
            // most of what a line weighs. A robot on a moving base moves
            // when its base does: it is told on its joints and where the
            // base stands. (A window of a streaming bake keeps the whole
            // lattice.)
            let (times, joint_positions) = if collapse && r > 0 {
                let keep = if track.base.is_none() {
                    telling_samples(&joint_positions)
                } else {
                    let rows: Vec<Vec<f64>> = joint_positions
                        .iter()
                        .zip(&times)
                        .map(|(q, &t)| {
                            let base = base_at(r, t);
                            let mut row = q.clone();
                            row.extend(base.translation.vector.iter());
                            row.extend(base.rotation.coords.iter());
                            row
                        })
                        .collect();
                    telling_samples(&rows)
                };
                (
                    keep.iter().map(|&k| times[k]).collect(),
                    keep.iter().map(|&k| joint_positions[k].clone()).collect(),
                )
            } else {
                (times, joint_positions)
            };
            // USD-rendered robots do FK client-side; skip precomputed poses —
            // unless a camera or lidar rides one of this robot's links,
            // which the studio can only place from sampled world poses.
            let link_poses = (sr.model.source.usd_stage().is_none()
                || camera_rides_robot(scene, &sr.name))
            .then(|| {
                joint_positions
                    .iter()
                    .zip(&times)
                    .map(|(q, &t)| {
                        botrail_kin::forward_kinematics_with_base(&sr.model, q, &base_at(r, t))
                            .expect("timeline q has robot DOF")
                            .iter()
                            .map(&pose_msg)
                            .collect()
                    })
                    .collect()
            });
            // USD robots do FK in the browser, so a moving base has to go
            // over as its own track for the studio to place them.
            let base = if track.base.is_some() {
                times.iter().map(|&t| pose_msg(&base_at(r, t))).collect()
            } else {
                Vec::new()
            };
            wire::RobotTimelineMsg {
                base,
                name: track.name.clone(),
                trajectory: wire::TrajectoryMsg {
                    duration: timeline.duration,
                    times,
                    joint_positions,
                    link_poses,
                    object_tracks: None,
                },
                moves: track
                    .moves
                    .iter()
                    .map(|s| wire::StepSpanMsg {
                        name: s.name.clone(),
                        start: s.start,
                        end: s.end,
                        sequence: s.sequence.clone(),
                        step: s.step,
                        group: s.group.clone(),
                    })
                    .collect(),
            }
        })
        .collect();

    wire::TimelineMsg {
        route_findings: Vec::new(),
        readings: timeline.readings.clone(),
        duration: timeline.duration,
        physics: timeline.physics.clone(),
        robots,
        vehicles,
        objects: object_tracks,
        ropes: timeline
            .ropes
            .iter()
            .map(|track| {
                let mut t = track.clone();
                // Keep the predecessor for standalone window interpolation.
                let first = window.map_or(0, |from| {
                    t.times.partition_point(|s| *s < from).saturating_sub(1)
                });
                t.times.drain(..first);
                t.points.drain(..first);
                t.held.drain(..first);
                for c in &mut t.connectors {
                    c.poses.drain(..first);
                }
                t
            })
            .collect(),
        cloths: timeline
            .cloths
            .iter()
            .map(|track| cloth_track_msg(track, window))
            .collect(),
        step_spans: timeline
            .step_spans
            .iter()
            .map(|s| wire::StepSpanMsg {
                name: s.name.clone(),
                start: s.start,
                end: s.end,
                sequence: s.sequence.clone(),
                step: s.step,
                group: None,
            })
            .collect(),
        branches: timeline
            .branches
            .iter()
            .map(|b| wire::BranchTakenMsg {
                sequence: b.sequence.clone(),
                step: b.step.clone(),
                select: b.select,
                arm: b.arm,
            })
            .collect(),
        signals: timeline
            .signals
            .iter()
            .map(|s| wire::SignalTrackMsg {
                name: s.name.clone(),
                times: s.edges.iter().map(|(t, _)| *t).collect(),
                values: s.edges.iter().map(|(_, v)| *v).collect(),
                kind: s.kind.as_str().to_string(),
            })
            .collect(),
        words: timeline
            .words
            .iter()
            .map(|w| wire::WordTrackMsg {
                name: w.name.clone(),
                times: w.samples.iter().map(|(t, _)| *t).collect(),
                values: w.samples.iter().map(|(_, v)| *v).collect(),
                kind: w.kind.as_str().to_string(),
                integer: w.integer,
            })
            .collect(),
        contacts: timeline
            .contacts
            .iter()
            .filter(|c| collapse || c.start > window_from)
            .map(|c| wire::ContactMsg {
                a: c.a.clone(),
                b: c.b.clone(),
                start: c.start,
                end: c.end,
                position: [c.position.x, c.position.y, c.position.z],
                peak_force: c.peak_force,
            })
            .collect(),
    }
}

// ------------------------------------------------------------- planning

/// Plans robot `robot` from its current configuration to `goal` against a
/// snapshot of the scene, then time-parameterizes the path; every other
/// robot is a frozen collision body at its current configuration. `group`
/// (an index into the robot's groups) confines the search to one arm's
/// joints; `None` samples every joint. Returns the trajectory, the sparse
/// shortcut path (kept for script export), and the wall-clock milliseconds
/// spent.
pub fn plan_to_for(
    host: &impl SessionHost,
    robot: usize,
    group: Option<usize>,
    goal: &[f64],
    options: &botrail_plan::PlanOptions,
) -> Result<(botrail_traj::JointTrajectory, Vec<Vec<f64>>, f64), String> {
    plan_to_snapshot(host, &host.snapshot(), robot, group, goal, options)
}

fn plan_to_snapshot(
    host: &impl SessionHost,
    snapshot: &Scene,
    robot: usize,
    group: Option<usize>,
    goal: &[f64],
    options: &botrail_plan::PlanOptions,
) -> Result<(botrail_traj::JointTrajectory, Vec<Vec<f64>>, f64), String> {
    let start = snapshot.robots()[robot].joint_positions().to_vec();

    let t0 = host.now_ms();
    let path = snapshot
        .plan_joint_path_for(robot, group, &start, goal, options)
        .map_err(|e| e.to_string())?;
    let limits = traj_limits(&snapshot.robots()[robot].model);
    let traj = botrail_scene::motion::time_joint_path(&path, &limits).map_err(|e| e.to_string())?;
    let ms = host.now_ms() - t0;
    Ok((traj, path, ms))
}

/// Runs [`plan_to_for`] and emits a `plan_result` tagged with the robot's
/// instance name, so clients play it back on the right arm.
pub fn plan_and_emit_for(
    host: &impl SessionHost,
    robot: usize,
    group: Option<usize>,
    goal: &[f64],
    options: &botrail_plan::PlanOptions,
) -> Result<(botrail_traj::JointTrajectory, Vec<Vec<f64>>, f64), String> {
    let snapshot = host.snapshot();
    let result = plan_to_snapshot(host, &snapshot, robot, group, goal, options);
    let robot_name = snapshot.robots()[robot].name.clone();
    let msg = match &result {
        Ok((traj, path, ms)) => ServerMessage::PlanResult {
            robot: robot_name,
            ok: true,
            error: None,
            trajectory: Some(trajectory_msg_scene(&snapshot, robot, traj)),
            stats: Some(wire::PlanStatsMsg {
                planning_time_ms: *ms,
                waypoints: path.len(),
            }),
        },
        Err(e) => ServerMessage::PlanResult {
            robot: robot_name,
            ok: false,
            error: Some(e.clone()),
            trajectory: None,
            stats: None,
        },
    };
    host.emit(&msg);
    result
}

/// Plans a whole motion against a scene snapshot (nothing emitted). The
/// trajectory is timed with the owning robot's limits.
pub fn plan_motion_snapshot(
    host: &impl SessionHost,
    name: &str,
    options: &botrail_plan::PlanOptions,
) -> Result<PlannedMotion, String> {
    let snapshot = host.snapshot();
    let owner = motion_owner(&snapshot, name)?;
    snapshot
        .plan_motion(name, options, &traj_limits(&snapshot.robots()[owner].model))
        .map_err(|e| e.to_string())
}

/// The owning robot of a named motion.
fn motion_owner(scene: &Scene, name: &str) -> Result<usize, String> {
    scene
        .motions()
        .iter()
        .find(|m| m.name == name)
        .map(|m| m.robot)
        .ok_or_else(|| format!("unknown motion `{name}`"))
}

/// Plans a whole motion against a scene snapshot and emits the outcome as a
/// `motion_result` message.
pub fn plan_motion_and_emit(
    host: &impl SessionHost,
    name: &str,
    options: &botrail_plan::PlanOptions,
) -> Result<(PlannedMotion, f64), String> {
    let t0 = host.now_ms();
    let snapshot = host.snapshot();
    let result = motion_owner(&snapshot, name).and_then(|owner| {
        snapshot
            .plan_motion(name, options, &traj_limits(&snapshot.robots()[owner].model))
            .map_err(|e| e.to_string())
    });
    let ms = host.now_ms() - t0;
    // The result plays back on the owning robot; an unknown motion (no
    // owner) reports its error against the first robot.
    let owner = motion_owner(&snapshot, name).unwrap_or(0);
    let robot_name = snapshot.robots()[owner].name.clone();
    let msg = match &result {
        Ok(planned) => ServerMessage::MotionResult {
            robot: robot_name,
            ok: true,
            motion: name.to_string(),
            error: None,
            trajectory: Some(trajectory_msg_scene(&snapshot, owner, &planned.trajectory)),
            segment_ends: planned.segment_ends.clone(),
            planning_time_ms: Some(ms),
        },
        Err(e) => ServerMessage::MotionResult {
            robot: robot_name,
            ok: false,
            motion: name.to_string(),
            error: Some(e.clone()),
            trajectory: None,
            segment_ends: Vec::new(),
            planning_time_ms: None,
        },
    };
    host.emit(&msg);
    result.map(|planned| (planned, ms))
}

/// Samples a trajectory of robot `robot` at ~30Hz with per-sample FK for
/// playback. Obstacles attached to *that* robot get world-pose tracks baked
/// alongside, whatever the robot's rendering path — the client never does
/// FK for obstacles. (Objects held by other robots don't move during this
/// playback; their live pose stands.)
pub fn trajectory_msg(
    host: &impl SessionHost,
    robot: usize,
    traj: &botrail_traj::JointTrajectory,
) -> wire::TrajectoryMsg {
    trajectory_msg_scene(&host.snapshot(), robot, traj)
}

fn trajectory_msg_scene(
    scene: &Scene,
    robot: usize,
    traj: &botrail_traj::JointTrajectory,
) -> wire::TrajectoryMsg {
    let (model, base, attachments, camera_riding) = {
        (
            scene.robots()[robot].model.clone(),
            *scene.robots()[robot].base_pose(),
            scene
                .attachments()
                .iter()
                .filter(|a| a.robot == robot)
                .cloned()
                .collect::<Vec<_>>(),
            camera_rides_robot(scene, &scene.robots()[robot].name),
        )
    };
    let (times, joint_positions) = traj.resample(1.0 / 30.0);
    // USD-rendered robots do FK client-side; skip the precomputed poses —
    // unless a camera rides a link (see `timeline_msg`).
    let want_link_poses = model.source.usd_stage().is_none() || camera_riding;
    let mut link_poses = want_link_poses.then(|| Vec::with_capacity(joint_positions.len()));
    let mut object_tracks = (!attachments.is_empty()).then(|| {
        attachments
            .iter()
            .map(|a| wire::ObjectTrackMsg {
                name: a.object.clone(),
                poses: Vec::with_capacity(joint_positions.len()),
                // A grasped object rides the arm the whole way; nothing to
                // hide.
                visible: Vec::new(),
                at: Vec::new(),
                shown: Vec::new(),
            })
            .collect::<Vec<_>>()
    });
    if link_poses.is_some() || object_tracks.is_some() {
        for q in &joint_positions {
            let poses = botrail_kin::forward_kinematics_with_base(&model, q, &base)
                .expect("trajectory q has robot DOF");
            if let Some(link_poses) = &mut link_poses {
                link_poses.push(poses.iter().map(PoseMsg::from).collect());
            }
            if let Some(tracks) = &mut object_tracks {
                for (track, att) in tracks.iter_mut().zip(&attachments) {
                    track
                        .poses
                        .push(PoseMsg::from(&(poses[att.link] * att.grasp)));
                }
            }
        }
    }
    wire::TrajectoryMsg {
        duration: traj.duration(),
        times,
        joint_positions,
        link_poses,
        object_tracks,
    }
}

/// Is a camera or LiDAR bolted to one of `robot`'s links? Then its link
/// poses must travel on the wire even for a USD-rendered robot (whose own
/// FK is client-side) — the mounted group is placed from sampled world
/// poses.
fn camera_rides_robot(scene: &Scene, robot: &str) -> bool {
    scene.cameras().iter().any(|c| {
        matches!(&c.mount,
            botrail_scene::seq::CameraMount::Link { robot: r, .. } if r == robot)
    }) || scene.lidars().iter().any(|l| {
        matches!(&l.mount,
            botrail_scene::seq::LidarMount::Link { robot: r, .. } if r == robot)
    })
}

/// Trajectory limits derived from the model (see
/// [`botrail_scene::motion::traj_limits`]) — re-exported for hosts.
pub use botrail_scene::motion::traj_limits;

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::sync::Arc;

    #[test]
    fn a_robotless_timeline_still_has_a_clock() {
        // An AGV loop with no robot anywhere: the wire timeline has no
        // robot trajectory to borrow a sample grid from, so one is built
        // from the duration — and the object and vehicle tracks ride it.
        let mut scene = Scene::empty();
        scene
            .add_obstacle(
                "chassis",
                botrail_model::Geometry::Box {
                    size: nalgebra::Vector3::new(0.4, 0.3, 0.2),
                },
                nalgebra::Isometry3::translation(0.0, 0.0, 0.1),
            )
            .unwrap();
        scene.upsert_device(botrail_scene::seq::Device {
            name: "agv".into(),
            kind: botrail_scene::seq::DeviceKind::Vehicle {
                wheels: Vec::new(),
                path: botrail_scene::seq::VehiclePath {
                    waypoints: vec![
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        nalgebra::Point3::new(2.0, 0.0, 0.0),
                    ],
                    stations: vec![("a".into(), 0), ("b".into(), 1)],
                    ring: false,
                    arrivals: Vec::new(),
                },
                body: vec!["chassis".into()],
                speed: 0.5,
                turn_speed: 1.0,
                start: "a".into(),
                drive: botrail_scene::seq::Drive::Differential {
                    allow_reverse: false,
                    max_grade: None,
                    reverse_speed: None,
                    prefer: botrail_scene::seq::Gear::Forward,
                },
                tray: None,
                members: Vec::new(),
            },
        });
        scene.upsert_sequence(botrail_scene::seq::Sequence {
            name: "haul".into(),
            steps: vec![botrail_scene::seq::Step {
                name: "go".into(),
                actions: vec![botrail_scene::seq::Action::Device {
                    device: "agv".into(),
                    command: botrail_scene::seq::DeviceCommand::Goto {
                        station: "b".into(),
                    },
                }],
                transition: botrail_scene::seq::Condition::DeviceDone {
                    device: "agv".into(),
                },
                select: Vec::new(),
            }],
        });
        let tl = scene
            .simulate_sequence("haul", &botrail_scene::rollout::RolloutOptions::default())
            .unwrap();
        let msg = timeline_msg(&scene, &tl);
        assert!(msg.robots.is_empty());
        let chassis = msg
            .objects
            .iter()
            .find(|o| o.name == "chassis")
            .expect("the body is tracked");
        assert!(chassis.poses.len() > 30, "{}", chassis.poses.len());
        let agv = &msg.vehicles[0];
        assert_eq!(agv.poses.len(), chassis.poses.len());
        // With nothing but its tracks to count the clock by, a track stays
        // a pose a sample even where the body stands still: here it waits
        // a second at the far station.
        scene.upsert_sequence(botrail_scene::seq::Sequence {
            name: "haul_and_wait".into(),
            steps: vec![
                botrail_scene::seq::Step {
                    name: "go".into(),
                    actions: vec![botrail_scene::seq::Action::Device {
                        device: "agv".into(),
                        command: botrail_scene::seq::DeviceCommand::Goto {
                            station: "b".into(),
                        },
                    }],
                    transition: botrail_scene::seq::Condition::DeviceDone {
                        device: "agv".into(),
                    },
                    select: Vec::new(),
                },
                botrail_scene::seq::Step {
                    name: "stand".into(),
                    actions: Vec::new(),
                    transition: botrail_scene::seq::Condition::Elapsed { seconds: 1.0 },
                    select: Vec::new(),
                },
            ],
        });
        let waited = scene
            .simulate_sequence(
                "haul_and_wait",
                &botrail_scene::rollout::RolloutOptions::default(),
            )
            .unwrap();
        let msg_waited = timeline_msg(&scene, &waited);
        let stood = msg_waited
            .objects
            .iter()
            .find(|o| o.name == "chassis")
            .unwrap();
        assert!(stood.at.is_empty() && stood.shown.is_empty());
        assert_eq!(stood.poses.len(), msg_waited.vehicles[0].poses.len());
        assert!(stood.poses.len() > chassis.poses.len() + 25);
        // The last sample is the arrival, at the duration.
        let last = chassis.poses.last().unwrap();
        assert!((last.position[0] - 2.0).abs() < 1e-3, "{:?}", last.position);
    }

    /// Minimal single-threaded host: RefCell scene, collected messages.
    struct TestHost {
        scene: RefCell<Scene>,
        out: RefCell<Vec<ServerMessage>>,
        logs: RefCell<Vec<String>>,
        baked: RefCell<Option<(Scene, SequenceTimeline)>>,
    }

    impl TestHost {
        fn from_scene(scene: Scene) -> Self {
            TestHost {
                scene: RefCell::new(scene),
                out: RefCell::new(Vec::new()),
                logs: RefCell::new(Vec::new()),
                baked: RefCell::new(None),
            }
        }

        fn new() -> Self {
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
            let model = botrail_model::RobotModel::from_urdf_str(urdf).unwrap();
            Self::from_scene(Scene::new(Arc::new(model)))
        }

        fn message_types(&self) -> Vec<&'static str> {
            self.out
                .borrow()
                .iter()
                .map(|m| match m {
                    ServerMessage::SceneInit { .. } => "scene_init",
                    ServerMessage::Obstacles { .. } => "obstacles",
                    ServerMessage::State { .. } => "state",
                    ServerMessage::PlanResult { .. } => "plan_result",
                    ServerMessage::Motions { .. } => "motions",
                    ServerMessage::Frames { .. } => "frames",
                    ServerMessage::SceneryJoints { .. } => "scenery_joints",
                    ServerMessage::Routes { .. } => "routes",
                    ServerMessage::RouteCandidates { .. } => "route_candidates",
                    ServerMessage::Toolpaths { .. } => "toolpaths",
                    ServerMessage::Nc { .. } => "nc",
                    ServerMessage::MotionResult { .. } => "motion_result",
                    ServerMessage::Sequences { .. } => "sequences",
                    ServerMessage::BakeChunk { .. } => "bake_chunk",
                    ServerMessage::Grab { .. } => "grab",
                    ServerMessage::SequenceResult { .. } => "sequence_result",
                    ServerMessage::ScanResult { .. } => "scan_result",
                    ServerMessage::Sensors { .. } => "sensors",
                    ServerMessage::Devices { .. } => "devices",
                    ServerMessage::Cameras { .. } => "cameras",
                    ServerMessage::Lidars { .. } => "lidars",
                    ServerMessage::Scenarios { .. } => "scenarios",
                    ServerMessage::Effects { .. } => "effects",
                    ServerMessage::Io { .. } => "io",
                    ServerMessage::Bom { .. } => "bom",
                    ServerMessage::RecordingResult { .. } => "recording_result",
                    ServerMessage::UsdDocument { .. } => "usd_document",
                    ServerMessage::Plant { .. } => "plant",
                })
                .collect()
        }
    }

    impl SessionHost for TestHost {
        fn with_scene<R>(&self, f: impl FnOnce(&mut Scene) -> R) -> R {
            f(&mut self.scene.borrow_mut())
        }
        fn emit(&self, msg: &ServerMessage) {
            self.out.borrow_mut().push(msg.clone());
        }
        fn now_ms(&self) -> f64 {
            0.0
        }
        fn log(&self, message: &str) {
            self.logs.borrow_mut().push(message.to_string());
        }
        fn store_baked(&self, scene: &Scene, timeline: &SequenceTimeline) {
            *self.baked.borrow_mut() = Some((scene.clone(), timeline.clone()));
        }
        fn baked(&self) -> Option<(Scene, SequenceTimeline)> {
            self.baked.borrow().clone()
        }
    }

    /// The test host with a physics engine: what `bt.studio` serves.
    struct PhysicsHost(TestHost);

    impl SessionHost for PhysicsHost {
        fn with_scene<R>(&self, f: impl FnOnce(&mut Scene) -> R) -> R {
            self.0.with_scene(f)
        }
        fn emit(&self, msg: &ServerMessage) {
            self.0.emit(msg)
        }
        fn now_ms(&self) -> f64 {
            0.0
        }
        fn log(&self, message: &str) {
            self.0.log(message)
        }
        fn store_baked(&self, scene: &Scene, timeline: &SequenceTimeline) {
            self.0.store_baked(scene, timeline)
        }
        fn baked(&self) -> Option<(Scene, SequenceTimeline)> {
            self.0.baked()
        }
        fn physics(
            &self,
        ) -> Option<(
            Box<dyn botrail_physics::PhysicsBackend>,
            botrail_scene::rollout::PhysicsOptions,
        )> {
            Some((
                Box::new(botrail_physics_rapier::RapierBackend::new()),
                botrail_scene::rollout::PhysicsOptions::world(),
            ))
        }
    }

    /// The test host with a cloth pass: it lays a three-sample track on
    /// every bake, as `bt.cloth` does on the Python host.
    struct ClothHost(TestHost);

    impl SessionHost for ClothHost {
        fn with_scene<R>(&self, f: impl FnOnce(&mut Scene) -> R) -> R {
            self.0.with_scene(f)
        }
        fn emit(&self, msg: &ServerMessage) {
            self.0.emit(msg)
        }
        fn now_ms(&self) -> f64 {
            0.0
        }
        fn log(&self, message: &str) {
            self.0.log(message)
        }
        fn store_baked(&self, scene: &Scene, timeline: &SequenceTimeline) {
            self.0.store_baked(scene, timeline)
        }
        fn baked(&self) -> Option<(Scene, SequenceTimeline)> {
            self.0.baked()
        }
        fn after_bake(&self, _scene: &Scene, timeline: &mut SequenceTimeline) {
            let at = |z: f32| vec![[0.0, 0.0, z], [1.0, 0.0, z], [0.0, 1.0, z]];
            timeline.cloths.push(botrail_scene::cloth::ClothTrack {
                name: "sheet".into(),
                triangles: vec![[0, 1, 2]],
                times: vec![0.0, 0.5, timeline.duration],
                points: vec![at(0.0), at(0.1), at(0.2)],
                held: vec![vec![], vec![1], vec![]],
                ..Default::default()
            });
        }
    }

    /// A pass the host runs after the bake (`after_bake`) reaches every
    /// consumer of the cycle: the result message, the retained bake a late
    /// joiner and the USD download read, a window of it, and — since the
    /// chunks of a streamed bake went out before the cloth existed — a
    /// whole result after the stream.
    #[test]
    fn a_host_pass_after_the_bake_puts_cloth_on_the_timeline() {
        let host = ClothHost(TestHost::from_scene(hover_scene()));
        handle_client_message(
            &host,
            r#"{"type":"simulate_sequence","name":"wait","max_duration":2.0}"#,
        );
        let (ok, _, timeline, error) = last_result(&host.0.out.borrow());
        assert!(ok, "{error:?}");
        let timeline = timeline.unwrap();
        let cloth = &timeline.cloths[0];
        assert_eq!(cloth.name, "sheet");
        assert_eq!(cloth.times, [0.0, 0.5, timeline.duration]);
        assert_eq!(cloth.points[1][2], [0.0, 1.0, 0.1]);
        assert_eq!(cloth.held, [vec![], vec![1], vec![]]);
        assert_eq!(cloth.triangles, [[0, 1, 2]]);
        let (scene, baked) = host.baked().expect("the bake is retained");
        assert_eq!(baked.cloths.len(), 1);
        match baked_result_message(&host) {
            Some(ServerMessage::SequenceResult {
                timeline: Some(replayed),
                ..
            }) => assert_eq!(replayed.cloths, timeline.cloths),
            other => panic!("expected the replayed bake, got {other:?}"),
        }
        // A window keeps the samples after its start.
        let window = timeline_window_msg(&scene, &baked, 0.5);
        assert_eq!(window.cloths[0].times, [baked.duration]);
        assert_eq!(window.cloths[0].points.len(), 1);
        assert_eq!(window.cloths[0].triangles, [[0, 1, 2]]);
        // Streamed: the whole bake follows the last chunk.
        host.0.out.borrow_mut().clear();
        let streamed = run_bake_stream(
            &host,
            &scene,
            &["wait"],
            None,
            &botrail_scene::rollout::RolloutOptions::default(),
            None,
            &|| false,
            &|_| {},
            StreamMode::default(),
            &|_| {},
        )
        .unwrap()
        .expect("a program bake is kept");
        assert_eq!(streamed.cloths.len(), 1);
        let out = host.0.out.borrow();
        assert!(matches!(
            out[out.len() - 2],
            ServerMessage::BakeChunk { done: true, .. }
        ));
        let (ok, label, whole, _) = last_result(&out);
        assert!(ok);
        assert_eq!(label, "wait");
        assert_eq!(whole.unwrap().cloths[0].times.len(), 3);
    }

    /// A cell for the physics toggle: a box hovering over nothing, and a
    /// one-step program that waits.
    fn hover_scene() -> Scene {
        let mut scene = Scene::empty();
        scene
            .add_obstacle(
                "hover",
                botrail_model::Geometry::Box {
                    size: nalgebra::Vector3::new(0.1, 0.1, 0.1),
                },
                nalgebra::Isometry3::translation(0.0, 0.0, 0.5),
            )
            .unwrap();
        scene.upsert_sequence(botrail_scene::seq::Sequence {
            name: "wait".into(),
            steps: vec![botrail_scene::seq::Step {
                name: "hold".into(),
                actions: Vec::new(),
                transition: botrail_scene::seq::Condition::Elapsed { seconds: 1.0 },
                select: Vec::new(),
            }],
        });
        scene
    }

    fn last_result(
        out: &[ServerMessage],
    ) -> (bool, String, Option<wire::TimelineMsg>, Option<String>) {
        match out.last() {
            Some(ServerMessage::SequenceResult {
                ok,
                sequence,
                timeline,
                error,
                ..
            }) => (*ok, sequence.clone(), timeline.clone(), error.clone()),
            other => panic!("expected sequence_result, got {other:?}"),
        }
    }

    /// The studio's physics toggle (design-world-physics.md §3.6): the
    /// same request with `physics: true` bakes under the host's engine
    /// and the timeline says so; a host without physics refuses it in
    /// the result instead of quietly baking kinematically; a bake with
    /// no program at all is `simulate_physics`.
    #[test]
    fn a_physics_bake_request_uses_the_host_engine_or_is_refused() {
        let host = PhysicsHost(TestHost::from_scene(hover_scene()));
        handle_client_message(
            &host,
            r#"{"type":"simulate_sequence","name":"wait","max_duration":2.0,"physics":true}"#,
        );
        let (ok, label, timeline, error) = last_result(&host.0.out.borrow());
        assert!(ok, "{error:?}");
        assert_eq!(label, "wait");
        let timeline = timeline.unwrap();
        assert_eq!(timeline.physics.as_deref(), Some("rapier"));
        // The hovering box fell: it has an object track.
        assert!(timeline.objects.iter().any(|o| o.name == "hover"));
        // The same request without the bit is the kinematic bake.
        handle_client_message(
            &host,
            r#"{"type":"simulate_sequence","name":"wait","max_duration":2.0}"#,
        );
        let (ok, _, timeline, _) = last_result(&host.0.out.borrow());
        assert!(ok);
        let timeline = timeline.unwrap();
        assert_eq!(timeline.physics, None);
        assert!(timeline.objects.is_empty());
        // No program: the world under gravity for `duration` seconds.
        handle_client_message(&host, r#"{"type":"simulate_physics","duration":1.5}"#);
        let (ok, label, timeline, error) = last_result(&host.0.out.borrow());
        assert!(ok, "{error:?}");
        assert_eq!(label, "physics");
        let timeline = timeline.unwrap();
        assert!((timeline.duration - 1.5).abs() < 1e-9);
        assert_eq!(timeline.physics.as_deref(), Some("rapier"));
        assert!(timeline.step_spans.is_empty());
        // A host without an engine refuses, by name, in the result.
        let plain = TestHost::from_scene(hover_scene());
        handle_client_message(
            &plain,
            r#"{"type":"simulate_sequences","names":["wait"],"physics":true}"#,
        );
        let (ok, label, timeline, error) = last_result(&plain.out.borrow());
        assert!(!ok && timeline.is_none());
        assert_eq!(label, "wait");
        assert!(error.unwrap().contains("physics is not available"));
        handle_client_message(&plain, r#"{"type":"simulate_physics","duration":1.0}"#);
        let (ok, label, _, error) = last_result(&plain.out.borrow());
        assert!(!ok);
        assert_eq!(label, "physics");
        assert!(error.unwrap().contains("physics is not available"));
    }

    /// A streaming bake's windows concatenate into the whole: the same
    /// lattice, no sample twice, none missed, and the final bake retained
    /// (design-world-physics.md §3.6, streaming).
    #[test]
    fn a_physics_stream_sends_appendable_windows_and_retains_the_bake() {
        use std::cell::Cell;
        let host = PhysicsHost(TestHost::from_scene(hover_scene()));
        let (backend, physics) = host.physics().unwrap();
        let options = botrail_scene::rollout::RolloutOptions {
            max_duration: 2.0,
            physics: Some(physics),
            ..Default::default()
        };
        let chunks_seen = Cell::new(0usize);
        let slept = Cell::new(0.0);
        let timeline = run_bake_stream(
            &host,
            &host.0.scene.borrow().clone(),
            &[],
            None,
            &options,
            Some(backend),
            &|| false,
            &|s| slept.set(slept.get() + s),
            StreamMode {
                id: Some(7),
                pace: true,
                tail: false,
                forget: false,
            },
            &|_| {},
        )
        .unwrap()
        .expect("a kept stream retains its bake");
        assert!((timeline.duration - 2.0).abs() < 1e-9);
        let out = host.0.out.borrow();
        let mut times: Vec<f64> = Vec::new();
        let mut poses: Vec<wire::PoseMsg> = Vec::new();
        let mut done_seen = false;
        for msg in out.iter() {
            let ServerMessage::BakeChunk {
                stream,
                from,
                done,
                live_from,
                timeline,
            } = msg
            else {
                panic!("unexpected {msg:?}");
            };
            chunks_seen.set(chunks_seen.get() + 1);
            assert!(!done_seen, "a chunk after done");
            done_seen = *done;
            // Every chunk carries the client's id; the world with no
            // program is live from its start.
            assert_eq!(*stream, Some(7));
            assert_eq!(*live_from, Some(0.0));
            let hover = timeline.objects.iter().find(|o| o.name == "hover").unwrap();
            // Every sample in this window lies after `from`, on the lattice.
            let n = hover.poses.len();
            let first = ((*from + 1e-9) * 30.0).floor() as i64 + 1;
            let lattice: Vec<f64> = (0..n).map(|k| (first + k as i64) as f64 / 30.0).collect();
            for t in &lattice {
                assert!(*t > *from - 1e-9 && *t <= timeline.duration + 1e-9);
            }
            times.extend(lattice);
            poses.extend(hover.poses.iter().cloned());
        }
        assert!(done_seen);
        assert!(chunks_seen.get() >= 3, "{}", chunks_seen.get());
        // The host clock stood still while the simulated one ran on, so
        // past the lead the loop asked to sleep — pacing to the viewer.
        assert!(slept.get() > 0.0);
        // The lattice is continuous from the first point …
        for (k, t) in times.iter().enumerate() {
            assert!(
                (t - (k as f64 + 1.0) / 30.0).abs() < 1e-9,
                "sample {k} at {t}"
            );
        }
        // … and the concatenation is what one window from the start gives
        // (each window was cut from the live rollout: the same samples,
        // to the rounding of a shifted span start).
        let whole = timeline_window_msg(&host.0.scene.borrow(), &timeline, 0.0);
        let hover = whole.objects.iter().find(|o| o.name == "hover").unwrap();
        assert_eq!(hover.poses.len(), poses.len());
        for (k, (a, b)) in hover.poses.iter().zip(&poses).enumerate() {
            let gap = (0..3)
                .map(|i| (a.position[i] - b.position[i]).abs())
                .chain((0..4).map(|i| (a.quaternion[i] - b.quaternion[i]).abs()))
                .fold(0.0, f64::max);
            assert!(gap < 1e-9, "sample {k} off by {gap}");
        }
        // The box fell: the last pose is below the first.
        assert!(poses.last().unwrap().position[2] < poses[0].position[2] - 0.3);
        // The whole bake is the retained result, replayed as `physics`.
        let replay = baked_result_message(&host).unwrap();
        match replay {
            ServerMessage::SequenceResult {
                ok,
                sequence,
                timeline,
                ..
            } => {
                assert!(ok);
                assert_eq!(sequence, "physics");
                assert_eq!(timeline.unwrap().physics.as_deref(), Some("rapier"));
            }
            other => panic!("{other:?}"),
        }
        // A host without a thread refuses to stream, by name and under the
        // stream's id.
        let plain = TestHost::from_scene(hover_scene());
        handle_client_message(
            &plain,
            r#"{"type":"start_bake","max_duration":1.0,"physics":true,"stream":41}"#,
        );
        let (ok, label, _, error) = last_result(&plain.out.borrow());
        assert!(!ok);
        assert_eq!(label, "physics");
        assert!(error.unwrap().contains("physics is not available"));
        assert!(matches!(
            plain.out.borrow().last(),
            Some(ServerMessage::SequenceResult {
                stream: Some(41),
                ..
            })
        ));
        handle_client_message(
            &plain,
            r#"{"type":"start_bake","names":["wait"],"physics":true}"#,
        );
        let (ok, label, _, _) = last_result(&plain.out.borrow());
        assert!(!ok);
        assert_eq!(label, "wait");
        handle_client_message(&plain, r#"{"type":"stop_bake"}"#);
    }

    /// The studio's world stream keeps nothing (design-physics-pick.md
    /// §8): the rollout forgets each window once it is sent and nothing
    /// is retained at the end — yet the windows are the ones a stream
    /// that remembers everything sends.
    #[test]
    fn a_forgetting_world_stream_sends_the_same_windows_and_keeps_nothing() {
        let run = |forget: bool| {
            let host = PhysicsHost(TestHost::from_scene(hover_scene()));
            let scene = host.0.scene.borrow().clone();
            let (backend, physics) = host.physics().unwrap();
            let options = botrail_scene::rollout::RolloutOptions {
                max_duration: 2.0,
                physics: Some(physics),
                ..Default::default()
            };
            let kept = run_bake_stream(
                &host,
                &scene,
                &[],
                None,
                &options,
                Some(backend),
                &|| false,
                &|_| {},
                StreamMode {
                    id: None,
                    pace: true,
                    tail: false,
                    forget,
                },
                &|_| {},
            )
            .unwrap();
            let poses: Vec<wire::PoseMsg> = host
                .0
                .out
                .borrow()
                .iter()
                .filter_map(|m| match m {
                    ServerMessage::BakeChunk { timeline, .. } => timeline
                        .objects
                        .iter()
                        .find(|o| o.name == "hover")
                        .map(|o| o.poses.clone()),
                    _ => None,
                })
                .flatten()
                .collect();
            (kept.is_some(), host.baked().is_some(), poses)
        };
        let (kept, retained, remembered) = run(false);
        assert!(kept && retained);
        let (kept, retained, forgotten) = run(true);
        assert!(!kept && !retained, "the live world keeps nothing");
        assert_eq!(forgotten.len(), remembered.len());
        // The box fell through the windows either way, to the rounding of
        // a physics-sampled span cut at a shifted start.
        assert!(remembered.last().unwrap().position[2] < remembered[0].position[2] - 0.3);
        for (k, (a, b)) in forgotten.iter().zip(&remembered).enumerate() {
            let gap = (0..3)
                .map(|i| (a.position[i] - b.position[i]).abs())
                .chain((0..4).map(|i| (a.quaternion[i] - b.quaternion[i]).abs()))
                .fold(0.0, f64::max);
            assert!(gap < 1e-9, "sample {k} off by {gap}");
        }
    }

    /// A stream with no program — the world under gravity — asked for
    /// with no time at all runs until the client stops it: there is no
    /// program to time out.
    #[test]
    fn a_physics_stream_with_no_program_and_no_time_runs_until_stopped() {
        let host = PhysicsHost(TestHost::from_scene(hover_scene()));
        let scene = host.0.scene.borrow().clone();
        let (backend, physics) = host.physics().unwrap();
        let options = botrail_scene::rollout::RolloutOptions {
            max_duration: f64::INFINITY,
            physics: Some(physics),
            ..Default::default()
        };
        let polls = std::cell::Cell::new(0usize);
        let timeline = run_bake_stream(
            &host,
            &scene,
            &[],
            None,
            &options,
            Some(backend),
            &|| {
                polls.set(polls.get() + 1);
                polls.get() > 4
            },
            &|_| {},
            StreamMode::default(),
            &|_| {},
        )
        .unwrap()
        .expect("a kept stream retains its bake");
        // Four chunks of a quarter second: stopped, not timed out.
        assert!(timeline.duration > 0.6, "{}", timeline.duration);
    }

    /// A program streams too: its step band grows with the clock, the
    /// stream ends when the program does, and the whole bake is retained
    /// under the program's name — physics or kinematic. A program still
    /// waiting at the cap fails after its last chunk, as a batch bake
    /// would.
    #[test]
    fn a_program_streams_to_its_end_and_a_stalled_one_times_out_after_its_chunks() {
        let host = PhysicsHost(TestHost::from_scene(hover_scene()));
        let scene = host.0.scene.borrow().clone();
        let (backend, physics) = host.physics().unwrap();
        let options = botrail_scene::rollout::RolloutOptions {
            max_duration: 5.0,
            physics: Some(physics.clone()),
            ..Default::default()
        };
        let timeline = run_bake_stream(
            &host,
            &scene,
            &["wait"],
            None,
            &options,
            Some(backend),
            &|| false,
            &|_| panic!("a program bake is not paced"),
            StreamMode::default(),
            &|_| {},
        )
        .unwrap()
        .expect("a kept stream retains its bake");
        // The program's one-second wait ended the stream, not the cap.
        assert!(
            (timeline.duration - 1.0).abs() < 0.05,
            "{}",
            timeline.duration
        );
        assert_eq!(timeline.physics.as_deref(), Some("rapier"));
        let out = host.0.out.borrow();
        let chunks: Vec<_> = out
            .iter()
            .filter_map(|m| match m {
                ServerMessage::BakeChunk { done, timeline, .. } => Some((*done, timeline.clone())),
                _ => None,
            })
            .collect();
        assert!(chunks.len() >= 3);
        // Every chunk carries the whole band so far, the open step running
        // to the clock; the last one is closed at the program's end.
        for (k, (done, tl)) in chunks.iter().enumerate() {
            assert_eq!(tl.step_spans.len(), 1, "chunk {k}");
            assert_eq!(tl.step_spans[0].name, "hold");
            assert!(
                (tl.step_spans[0].end - tl.duration).abs() < 1e-6,
                "chunk {k}"
            );
            assert_eq!(*done, k + 1 == chunks.len());
        }
        assert_eq!(
            bake_label(&timeline.sequences),
            "wait",
            "retained under the program's name"
        );
        drop(out);
        // Kinematic streams too (the box stays put: no track).
        let plain = PhysicsHost(TestHost::from_scene(hover_scene()));
        let kinematic = run_bake_stream(
            &plain,
            &scene,
            &["wait"],
            None,
            &botrail_scene::rollout::RolloutOptions::default(),
            None,
            &|| false,
            &|_| {},
            StreamMode::default(),
            &|_| {},
        )
        .unwrap()
        .expect("a kept stream retains its bake");
        assert_eq!(kinematic.physics, None);
        assert!(kinematic.objects.is_empty());
        // A program that never ends within the cap: the chunks up to the
        // cap go out, then the timeout is the error — like the batch bake.
        let mut stalled = hover_scene();
        stalled.upsert_sequence(botrail_scene::seq::Sequence {
            name: "forever".into(),
            steps: vec![botrail_scene::seq::Step {
                name: "hold".into(),
                actions: Vec::new(),
                transition: botrail_scene::seq::Condition::Elapsed { seconds: 60.0 },
                select: Vec::new(),
            }],
        });
        let host = PhysicsHost(TestHost::from_scene(stalled.clone()));
        let (backend, physics) = host.physics().unwrap();
        let options = botrail_scene::rollout::RolloutOptions {
            max_duration: 0.6,
            physics: Some(physics),
            ..Default::default()
        };
        let err = run_bake_stream(
            &host,
            &stalled,
            &["forever"],
            None,
            &options,
            Some(backend),
            &|| false,
            &|_| {},
            StreamMode::default(),
            &|_| {},
        )
        .unwrap_err();
        assert!(err.contains("timed out"), "{err}");
        let out = host.0.out.borrow();
        let last = out.iter().rev().find_map(|m| match m {
            ServerMessage::BakeChunk { done, timeline, .. } => Some((*done, timeline.duration)),
            _ => None,
        });
        let (done, duration) = last.expect("chunks before the failure");
        assert!(done);
        assert!((duration - 0.6).abs() < 0.02, "{duration}");
        assert!(host.baked().is_none(), "a failed bake is not retained");
    }

    /// A physics run with a tail (the studio's): the program streams as
    /// fast as it goes and its bake is retained at its end; from there the
    /// world runs on live — `live_from` the program's end, paced, a hand
    /// free to pull on it — until stopped, and the retained bake stays
    /// the program's alone.
    #[test]
    fn a_physics_run_goes_live_when_its_programs_end_and_keeps_its_bake() {
        use std::cell::Cell;
        let host = PhysicsHost(TestHost::from_scene(hover_scene()));
        let scene = host.0.scene.borrow().clone();
        let (backend, physics) = host.physics().unwrap();
        let options = botrail_scene::rollout::RolloutOptions {
            max_duration: 5.0,
            physics: Some(physics),
            ..Default::default()
        };
        let ticks = Cell::new(0usize);
        let slept = Cell::new(0.0);
        let timeline = run_bake_stream(
            &host,
            &scene,
            &["wait"],
            None,
            &options,
            Some(backend),
            // Past the cap: the tail is the world's time, not the program's.
            &|| ticks.get() >= 600,
            &|s| slept.set(slept.get() + s),
            StreamMode {
                id: Some(3),
                pace: false,
                tail: true,
                forget: true,
            },
            &|_| ticks.set(ticks.get() + 1),
        )
        .unwrap()
        .expect("a kept stream retains its bake");
        // The returned and retained bake is the program's.
        assert!(
            (timeline.duration - 1.0).abs() < 0.05,
            "{}",
            timeline.duration
        );
        assert_eq!(bake_label(&timeline.sequences), "wait");
        let (_, baked) = host.baked().unwrap();
        assert!((baked.duration - timeline.duration).abs() < 1e-9);
        let out = host.0.out.borrow();
        let chunks: Vec<(Option<f64>, bool, f64)> = out
            .iter()
            .filter_map(|m| match m {
                ServerMessage::BakeChunk {
                    stream,
                    done,
                    live_from,
                    timeline,
                    ..
                } => {
                    assert_eq!(*stream, Some(3));
                    Some((*live_from, *done, timeline.duration))
                }
                _ => None,
            })
            .collect();
        // Not live while the program runs; live from its end after.
        let first_live = chunks
            .iter()
            .position(|c| c.0.is_some())
            .expect("the world went live");
        assert!(first_live > 0);
        let end = chunks[first_live].0.unwrap();
        assert!((end - timeline.duration).abs() < 1e-9, "live from {end}");
        assert!(chunks[..first_live].iter().all(|c| c.0.is_none() && !c.1));
        assert!(chunks[first_live..].iter().all(|c| c.0 == Some(end)));
        // It ran on past the program and the cap until stopped.
        let (_, done, last) = *chunks.last().unwrap();
        assert!(done && last > options.max_duration, "stopped at {last}");
        assert!(chunks[first_live..chunks.len() - 1].iter().all(|c| !c.1));
        // Live chunks are a display frame long, and paced.
        let (_, _, a) = chunks[first_live + 1];
        let (_, _, b) = chunks[first_live + 2];
        assert!(
            (b - a - STREAM_CHUNK_SECONDS_LIVE).abs() < 0.011,
            "{}",
            b - a
        );
        assert!(slept.get() > 0.0);
    }

    #[test]
    fn handshake_order() {
        let host = TestHost::new();
        let msgs = initial_messages(&host);
        assert!(matches!(msgs[0], ServerMessage::SceneInit { .. }));
        assert!(matches!(msgs[1], ServerMessage::Obstacles { .. }));
        assert!(matches!(msgs[2], ServerMessage::Motions { .. }));
        assert!(matches!(msgs[3], ServerMessage::Sequences { .. }));
        assert!(matches!(msgs[4], ServerMessage::Sensors { .. }));
        assert!(matches!(msgs[5], ServerMessage::Devices { .. }));
        assert!(matches!(msgs[6], ServerMessage::Cameras { .. }));
        assert!(matches!(msgs[7], ServerMessage::Lidars { .. }));
        assert!(matches!(msgs[8], ServerMessage::Scenarios { .. }));
        assert!(matches!(msgs[9], ServerMessage::Effects { .. }));
        assert!(matches!(msgs[10], ServerMessage::Frames { .. }));
        assert!(matches!(msgs[11], ServerMessage::SceneryJoints { .. }));
        assert!(matches!(msgs[12], ServerMessage::Toolpaths { .. }));
        assert!(matches!(msgs[13], ServerMessage::Nc { .. }));
        assert!(matches!(msgs[14], ServerMessage::Routes { .. }));
        assert!(matches!(msgs[15], ServerMessage::Io { .. }));
        assert!(matches!(msgs[16], ServerMessage::Bom { .. }));
        assert!(matches!(msgs[17], ServerMessage::State { .. }));
    }

    #[test]
    fn add_frames_broadcasts_the_list() {
        let host = TestHost::new();
        add_frames(
            &host,
            vec![("mount".to_string(), Isometry3::translation(1.0, 0.0, 0.5))],
        );
        // A frame move re-resolves toolpath overlays, so both lists go out.
        assert_eq!(host.message_types(), ["frames", "toolpaths"]);
        let out = host.out.borrow();
        let ServerMessage::Frames { frames } = &out[0] else {
            panic!("expected frames");
        };
        assert_eq!(frames[0].name, "mount");
        assert!((frames[0].pose.position[2] - 0.5).abs() < 1e-12);
    }

    #[test]
    fn joint_positions_roundtrip_emits_state() {
        let host = TestHost::new();
        handle_client_message(&host, r#"{"type":"set_joint_positions","positions":[0.5]}"#);
        assert_eq!(host.message_types(), ["state"]);
        assert_eq!(host.scene.borrow().joint_positions(), &[0.5]);
        assert!(host.logs.borrow().is_empty());
    }

    #[test]
    fn a_motion_is_removed_by_name_and_the_list_goes_out() {
        // What the studio's delete button sends. `clear_motion` leaves the
        // motion listed, empty; `remove_motion` takes the name as well, and
        // every client gets the new list.
        let host = TestHost::new();
        let add = |motion: &str| {
            handle_client_message(
                &host,
                &format!(
                    r#"{{"type":"add_segment","motion":"{motion}","segment":{{"kind":"joint","goal_positions":[0.3],"constraints":[]}}}}"#
                ),
            );
        };
        add("main");
        add("other");
        handle_client_message(&host, r#"{"type":"clear_motion","motion":"main"}"#);
        let names = |host: &TestHost| -> Vec<String> {
            host.scene
                .borrow()
                .motions()
                .iter()
                .map(|m| m.name.clone())
                .collect()
        };
        assert_eq!(names(&host), ["main", "other"]);
        host.out.borrow_mut().clear();
        handle_client_message(&host, r#"{"type":"remove_motion","motion":"main"}"#);
        assert_eq!(names(&host), ["other"]);
        assert_eq!(host.message_types(), ["motions"]);
        assert!(host.logs.borrow().is_empty());
        // A name that is not there is refused by name, and nothing goes out.
        host.out.borrow_mut().clear();
        handle_client_message(&host, r#"{"type":"remove_motion","motion":"main"}"#);
        assert!(host.message_types().is_empty());
        let logs = host.logs.borrow();
        assert_eq!(logs.len(), 1);
        assert!(
            logs[0].contains("rejected remove_motion: unknown motion `main`"),
            "{}",
            logs[0]
        );
    }

    #[test]
    fn bad_dof_is_logged_not_fatal() {
        let host = TestHost::new();
        handle_client_message(
            &host,
            r#"{"type":"set_joint_positions","positions":[0.1, 0.2]}"#,
        );
        assert!(host.message_types().is_empty());
        assert_eq!(host.logs.borrow().len(), 1);
    }

    #[test]
    fn obstacle_lifecycle_emits_obstacles_then_state() {
        let host = TestHost::new();
        handle_client_message(
            &host,
            r#"{"type":"add_obstacle","obstacle":{"name":"box","geometry":{"kind":"box","size":[0.2,0.2,0.2]},"pose":{"position":[1.0,0.0,0.0],"quaternion":[0.0,0.0,0.0,1.0]}}}"#,
        );
        assert_eq!(host.message_types(), ["obstacles", "state"]);
        assert_eq!(host.scene.borrow().obstacles().len(), 1);
    }

    #[test]
    fn set_scenery_joint_moves_the_members_and_answers_with_the_joint() {
        use botrail_scene::scenery::SceneryJointKind;
        let host = TestHost::new();
        let cube = Geometry::Box {
            size: nalgebra::Vector3::new(0.05, 0.05, 0.05),
        };
        add_obstacle(&host, "post", cube.clone(), Isometry3::identity()).unwrap();
        add_obstacle(&host, "leaf", cube, Isometry3::translation(1.0, 0.0, 0.5)).unwrap();
        add_scenery_joint(
            &host,
            "door",
            SceneryJointKind::Hinge,
            vec!["leaf".into()],
            nalgebra::Point3::origin(),
            nalgebra::Vector3::z(),
            (0.0, 1.0),
            0.0,
            Some("post".into()),
        )
        .unwrap();
        host.out.borrow_mut().clear();
        // Asked past its stop: it goes as far as it can.
        handle_client_message(
            &host,
            r#"{"type":"set_scenery_joint","name":"door","position":9}"#,
        );
        assert_eq!(
            host.message_types(),
            ["obstacles", "state", "scenery_joints"]
        );
        let leaf = host.with_scene(|s| {
            s.obstacles()
                .iter()
                .find(|o| o.name == "leaf")
                .unwrap()
                .pose
        });
        assert!(
            (leaf.translation.vector - nalgebra::Vector3::new(1f64.cos(), 1f64.sin(), 0.5)).norm()
                < 1e-12
        );
        assert_eq!(
            host.with_scene(|s| s.scenery_joint("door").unwrap().position),
            1.0
        );
        // The handshake carries the joints to a studio that connects later.
        assert!(initial_messages(&host).iter().any(|m| matches!(
            m,
            ServerMessage::SceneryJoints { joints } if joints.len() == 1 && joints[0].position == 1.0
        )));
        // An unknown joint moves nothing.
        host.out.borrow_mut().clear();
        handle_client_message(
            &host,
            r#"{"type":"set_scenery_joint","name":"gate","position":0}"#,
        );
        assert!(host.message_types().is_empty());
    }

    #[test]
    fn update_poses_moves_a_subtree_in_one_broadcast() {
        let host = TestHost::new();
        host.with_scene(|scene| {
            for (name, z) in [("/W/Pedestal/Plate", 0.1), ("/W/Pedestal/Column", 0.4)] {
                scene
                    .add_obstacle(
                        name,
                        Geometry::Sphere { radius: 0.02 },
                        Isometry3::translation(0.0, 0.0, z),
                    )
                    .unwrap();
            }
            scene.add_frame("/W/Pedestal/Mount", Isometry3::translation(0.0, 0.0, 0.6));
        });

        handle_client_message(
            &host,
            r#"{"type":"update_poses",
                "obstacles":[
                  ["/W/Pedestal/Plate",{"position":[1.0,0.0,0.1],"quaternion":[0,0,0,1]}],
                  ["/W/Pedestal/Column",{"position":[1.0,0.0,0.4],"quaternion":[0,0,0,1]}]],
                "frames":[
                  ["/W/Pedestal/Mount",{"position":[1.0,0.0,0.6],"quaternion":[0,0,0,1]}]]}"#,
        );

        // One obstacles + state pair for the whole subtree, plus frames —
        // not one broadcast per member.
        assert_eq!(host.message_types(), ["obstacles", "state", "frames"]);
        let scene = host.scene.borrow();
        for name in ["/W/Pedestal/Plate", "/W/Pedestal/Column"] {
            let o = scene.obstacles().iter().find(|o| o.name == name).unwrap();
            assert!((o.pose.translation.x - 1.0).abs() < 1e-12, "{name}");
        }
        // The teach frame came with it; leaving it behind would silently
        // invalidate anything taught against this machine.
        let mount = scene.frame("/W/Pedestal/Mount").unwrap();
        assert!((mount.pose.translation.x - 1.0).abs() < 1e-12);
    }

    #[test]
    fn update_poses_is_all_or_nothing() {
        let host = TestHost::new();
        host.with_scene(|scene| {
            scene
                .add_obstacle(
                    "real",
                    Geometry::Sphere { radius: 0.02 },
                    Isometry3::identity(),
                )
                .unwrap();
        });
        handle_client_message(
            &host,
            r#"{"type":"update_poses","obstacles":[
                 ["real",{"position":[5.0,0.0,0.0],"quaternion":[0,0,0,1]}],
                 ["ghost",{"position":[5.0,0.0,0.0],"quaternion":[0,0,0,1]}]]}"#,
        );
        // A typo in one member must not half-move the subtree.
        assert!(host.message_types().is_empty());
        assert_eq!(host.logs.borrow().len(), 1);
        let scene = host.scene.borrow();
        assert_eq!(scene.obstacles()[0].pose.translation.x, 0.0);
    }

    #[test]
    fn plan_request_emits_plan_result() {
        let host = TestHost::new();
        handle_client_message(&host, r#"{"type":"plan_request","goal_positions":[0.8]}"#);
        let out = host.out.borrow();
        assert_eq!(out.len(), 1);
        match &out[0] {
            ServerMessage::PlanResult { ok, trajectory, .. } => {
                assert!(ok);
                assert!(trajectory.is_some());
            }
            other => panic!("expected plan_result, got {other:?}"),
        }
    }

    #[test]
    fn set_robot_base_pose_moves_base_and_emits_state() {
        let host = TestHost::new();
        handle_client_message(
            &host,
            r#"{"type":"set_robot_base_pose","pose":{"position":[1.0,2.0,0.5],"quaternion":[0.0,0.0,0.0,1.0]}}"#,
        );
        assert_eq!(host.message_types(), ["state"]);
        let scene = host.scene.borrow();
        assert!((scene.robot_base_pose().translation.x - 1.0).abs() < 1e-12);
        // The state message's link poses follow the base.
        let out = host.out.borrow();
        match &out[0] {
            ServerMessage::State { robots, .. } => {
                assert!((robots[0].base_pose.position[0] - 1.0).abs() < 1e-12);
                assert!((robots[0].link_poses[0].position[1] - 2.0).abs() < 1e-12);
            }
            other => panic!("expected state, got {other:?}"),
        }
    }

    #[test]
    fn group_addressed_messages_drive_one_arm() {
        let urdf = include_str!("../../../examples/assets/dual_arm_test.urdf");
        let model = botrail_model::RobotModel::from_urdf_str(urdf).unwrap();
        let host = TestHost::from_scene(Scene::new(std::sync::Arc::new(model)));
        let q_of = |name: &str| {
            let model = host.scene.borrow().robots()[0].model.clone();
            model.joints[model.joint_index(name).unwrap()]
                .q_index
                .unwrap()
        };
        let (ls, le, rs, re) = (
            q_of("left_shoulder"),
            q_of("left_elbow"),
            q_of("right_shoulder"),
            q_of("right_elbow"),
        );

        // The gizmo names the arm it drags; the solve names it back and
        // leaves the other arm alone.
        handle_client_message(
            &host,
            r#"{"type":"set_tcp_target","link":"left_hand","group":"left","pose":{"position":[0.1,0.3,0.2],"quaternion":[0,0,0,1]}}"#,
        );
        assert_eq!(host.message_types(), ["state"]);
        let out = host.out.borrow();
        let ServerMessage::State { robots, .. } = &out[0] else {
            panic!("expected state, got {:?}", out[0]);
        };
        let status = robots[0].ik_status.as_ref().expect("ik status");
        assert_eq!(status.group.as_deref(), Some("left"));
        drop(out);
        host.with_scene(|scene| {
            let q = scene.joint_positions();
            assert!(q[ls].abs() > 1e-6 || q[le].abs() > 1e-6);
            assert_eq!(q[rs], 0.0);
            assert_eq!(q[re], 0.0);
        });

        // A created motion belongs to the named arm.
        host.out.borrow_mut().clear();
        let goal = host.with_scene(|scene| scene.joint_positions().to_vec());
        let goal = serde_json::to_string(&goal).unwrap();
        handle_client_message(
            &host,
            &format!(
                r#"{{"type":"add_segment","motion":"right_move","group":"right","segment":{{"kind":"joint","goal_positions":{goal},"constraints":[]}}}}"#
            ),
        );
        assert!(host.logs.borrow().is_empty(), "{:?}", host.logs.borrow());
        host.with_scene(|scene| {
            let motion = scene
                .motions()
                .iter()
                .find(|m| m.name == "right_move")
                .unwrap();
            let group = motion.group.expect("motion names its arm");
            assert_eq!(scene.robots()[0].model.groups()[group].name, "right");
        });

        // An unknown arm is rejected and logged.
        handle_client_message(
            &host,
            r#"{"type":"set_tcp_target","link":"left_hand","group":"tail","pose":{"position":[0.1,0.3,0.2],"quaternion":[0,0,0,1]}}"#,
        );
        assert_eq!(host.logs.borrow().len(), 1);
    }

    #[test]
    fn robot_addressed_messages_drive_the_named_robot() {
        let host = TestHost::new();
        let (model, second) = host.with_scene(|scene| {
            let model = scene.robots()[0].model.clone();
            let name = scene.add_robot(
                model.clone(),
                Some("arm_b"),
                Isometry3::translation(1.0, 0.0, 0.0),
            );
            (model, name)
        });
        let _ = model;
        assert_eq!(second, "arm_b");

        handle_client_message(
            &host,
            r#"{"type":"set_joint_positions","robot":"arm_b","positions":[0.4]}"#,
        );
        assert!(host.logs.borrow().is_empty());
        host.with_scene(|scene| {
            assert_eq!(scene.robots()[1].joint_positions(), &[0.4]);
            assert_eq!(scene.robots()[0].joint_positions(), &[0.0]);
        });

        // Unknown robot names are rejected and logged, nothing emitted.
        host.out.borrow_mut().clear();
        handle_client_message(
            &host,
            r#"{"type":"set_joint_positions","robot":"ghost","positions":[0.1]}"#,
        );
        assert!(host.message_types().is_empty());
        assert_eq!(host.logs.borrow().len(), 1);
    }

    #[test]
    fn second_robot_plans_broadcast_with_the_robot_tag() {
        let host = TestHost::new();
        host.with_scene(|scene| {
            let model = scene.robots()[0].model.clone();
            scene.add_robot(model, Some("arm_b"), Isometry3::translation(1.0, 0.0, 0.0));
        });
        handle_client_message(
            &host,
            r#"{"type":"plan_request","robot":"arm_b","goal_positions":[0.6]}"#,
        );
        let out = host.out.borrow();
        let ServerMessage::PlanResult {
            robot,
            ok,
            trajectory,
            ..
        } = &out[0]
        else {
            panic!("expected plan_result, got {out:?}");
        };
        assert_eq!(robot, "arm_b");
        assert!(ok);
        assert!(trajectory.is_some());
    }

    /// TestHost with a robot whose source is a USD stage reference and a
    /// host that serves assets.
    fn usd_host() -> TestHost {
        use botrail_model::{Geometry as G, Joint, JointLimits, JointType, Link, Shape};
        use nalgebra::{Translation3, Unit, UnitQuaternion, Vector3};
        let shape = || Shape {
            visual_asset: None,
            origin: Isometry3::identity(),
            geometry: G::Box {
                size: Vector3::new(0.1, 0.1, 0.1),
            },
            color: None,
        };
        let links = vec![
            Link {
                name: "/R/base".into(),
                visuals: vec![shape()],
                collisions: vec![],
                parent_joint: None,
                inertial: None,
            },
            Link {
                name: "/R/arm".into(),
                visuals: vec![shape()],
                collisions: vec![],
                parent_joint: None,
                inertial: None,
            },
        ];
        let joints = vec![Joint {
            name: "/R/j1".into(),
            joint_type: JointType::Revolute,
            origin: Isometry3::from_parts(
                Translation3::new(0.0, 0.0, 0.5),
                UnitQuaternion::identity(),
            ),
            axis: Unit::new_normalize(Vector3::z()),
            limits: Some(JointLimits {
                lower: -1.0,
                upper: 1.0,
                velocity: 1.0,
                effort: 1.0,
            }),
            parent_link: 0,
            child_link: 1,
            q_index: None,
            mimic: None,
        }];
        let model = botrail_model::RobotModel::from_parts(
            "usdbot".into(),
            links,
            joints,
            botrail_model::RobotSource::Usd {
                path: "/tmp/robots/arm.usda".into(),
                articulation_root: "/R".into(),
            },
        )
        .unwrap();
        TestHost::from_scene(Scene::new(Arc::new(model)))
    }

    struct AssetHost(TestHost);

    impl SessionHost for AssetHost {
        fn with_scene<R>(&self, f: impl FnOnce(&mut Scene) -> R) -> R {
            self.0.with_scene(f)
        }
        fn robot_asset_url(&self, robot: usize, path: &Path) -> Option<String> {
            path.file_name()
                .map(|f| format!("/usd-assets/{robot}/{}", f.to_string_lossy()))
        }
        fn emit(&self, msg: &ServerMessage) {
            self.0.emit(msg);
        }
        fn now_ms(&self) -> f64 {
            0.0
        }
        fn log(&self, message: &str) {
            self.0.log(message);
        }
    }

    #[test]
    fn usd_robot_scene_init_references_the_asset() {
        let host = AssetHost(usd_host());
        let msgs = initial_messages(&host);
        let ServerMessage::SceneInit { scene } = &msgs[0] else {
            panic!("expected scene_init");
        };
        let asset = scene.robots[0]
            .usd_asset
            .as_ref()
            .expect("usd_asset present");
        assert_eq!(asset.url, "/usd-assets/0/arm.usda");
        assert_eq!(asset.articulation_root, "/R");

        // A host without asset serving (wasm) keeps the legacy path.
        let plain = usd_host();
        let msgs = initial_messages(&plain);
        let ServerMessage::SceneInit { scene } = &msgs[0] else {
            panic!("expected scene_init");
        };
        assert!(scene.robots[0].usd_asset.is_none());
    }

    #[test]
    fn usd_robot_trajectories_are_joint_only() {
        let host = AssetHost(usd_host());
        handle_client_message(&host, r#"{"type":"plan_request","goal_positions":[0.8]}"#);
        let out = host.0.out.borrow();
        match &out[0] {
            ServerMessage::PlanResult { ok, trajectory, .. } => {
                assert!(ok);
                let traj = trajectory.as_ref().unwrap();
                assert!(traj.link_poses.is_none(), "USD robots skip pose baking");
                assert!(!traj.joint_positions.is_empty());
            }
            other => panic!("expected plan_result, got {other:?}"),
        }

        // Legacy URDF robots keep precomputed poses.
        let legacy = TestHost::new();
        handle_client_message(&legacy, r#"{"type":"plan_request","goal_positions":[0.8]}"#);
        let out = legacy.out.borrow();
        match &out[0] {
            ServerMessage::PlanResult { trajectory, .. } => {
                assert!(trajectory.as_ref().unwrap().link_poses.is_some());
            }
            other => panic!("expected plan_result, got {other:?}"),
        }
    }

    #[test]
    fn a_simulate_request_names_its_time_cap() {
        // A cell longer than the engine's 120 s default is simulated from
        // the studio by naming a cap; a cap shorter than the cycle times
        // the run out, which is also how a stall under a fault surfaces.
        let host = TestHost::new();
        handle_client_message(
            &host,
            r#"{"type":"upsert_sequence","sequence":{"name":"wait","steps":[
                {"name":"hold","actions":[],"transition":{"type":"elapsed","seconds":1.0}}
            ]}}"#,
        );
        host.out.borrow_mut().clear();
        handle_client_message(
            &host,
            r#"{"type":"simulate_sequence","name":"wait","max_duration":0.5}"#,
        );
        let out = host.out.borrow();
        let ServerMessage::SequenceResult { ok, error, .. } = &out[0] else {
            panic!("expected sequence_result, got {out:?}");
        };
        assert!(!ok);
        assert!(
            error
                .as_deref()
                .is_some_and(|e| e.contains("timed out after 0.5s")),
            "{error:?}"
        );
        drop(out);
        host.out.borrow_mut().clear();
        handle_client_message(
            &host,
            r#"{"type":"simulate_sequences","names":["wait"],"max_duration":5}"#,
        );
        let out = host.out.borrow();
        let ServerMessage::SequenceResult { ok, timeline, .. } = &out[0] else {
            panic!("expected sequence_result, got {out:?}");
        };
        assert!(ok);
        assert!((timeline.as_ref().unwrap().duration - 1.0).abs() < 0.02);
    }

    #[test]
    fn sequence_upsert_simulate_and_result_roundtrip() {
        let host = TestHost::new();
        host.with_scene(|scene| {
            scene
                .add_obstacle(
                    "box",
                    Geometry::Sphere { radius: 0.02 },
                    Isometry3::translation(0.1, 0.0, 0.5),
                )
                .unwrap();
            scene
                .add_segment(
                    "go",
                    Segment {
                        kind: botrail_scene::motion::SegmentKind::Joint,
                        goal_positions: vec![0.8],
                        constraints: vec![],
                    },
                )
                .unwrap();
        });
        handle_client_message(
            &host,
            r#"{"type":"define_signal","name":"flag","initial":false}"#,
        );
        handle_client_message(
            &host,
            r#"{"type":"upsert_sequence","sequence":{"name":"pick","steps":[
                {"name":"grasp","actions":[{"type":"attach","object":"box"}],
                 "transition":{"type":"immediately"}},
                {"name":"move","actions":[{"type":"start_motion","motion":"go"}],
                 "transition":{"type":"done"}},
                {"name":"mark","actions":[{"type":"set","signal":"flag","value":true}],
                 "transition":{"type":"elapsed","seconds":0.2}}
            ]}}"#,
        );
        // Every sequence / signal edit re-derives the I/O map behind it.
        assert_eq!(host.message_types(), ["sequences", "io", "sequences", "io"]);
        host.out.borrow_mut().clear();

        handle_client_message(&host, r#"{"type":"simulate_sequence","name":"pick"}"#);
        let out = host.out.borrow();
        let ServerMessage::SequenceResult {
            ok,
            timeline,
            error,
            ..
        } = &out[0]
        else {
            panic!("expected sequence_result, got {out:?}");
        };
        assert!(ok, "{error:?}");
        let tl = timeline.as_ref().unwrap();
        assert_eq!(tl.step_spans.len(), 3);
        assert_eq!(tl.step_spans[1].name, "move");
        // A single robot track (sequences drive the first robot until R3),
        // named after the instance...
        assert_eq!(tl.robots.len(), 1);
        assert_eq!(tl.robots[0].name, "r");
        // ...and the grasped box rides the timeline's object track — as
        // the samples that say something: it rests until it is taken, so
        // the track is the sparse form, from the first sample to the last.
        let tracks = &tl.objects;
        assert_eq!(tracks[0].name, "box");
        let samples = tl.robots[0].trajectory.times.len();
        assert_eq!(tracks[0].at.len(), tracks[0].poses.len());
        assert!(tracks[0].poses.len() < samples && tracks[0].shown.is_empty());
        assert_eq!(
            (
                tracks[0].at[0] as usize,
                *tracks[0].at.last().unwrap() as usize
            ),
            (0, samples - 1)
        );
        let last = tracks[0].poses.last().unwrap();
        assert!((last.position[0] - 0.1 * 0.8f64.cos()).abs() < 1e-6);
        // ...and the signal lane records the mark edge.
        assert_eq!(tl.signals.len(), 1);
        assert_eq!(tl.signals[0].values, vec![false, true]);
        // The live scene stays untouched by the rollout.
        host.with_scene(|scene| {
            assert!(scene.attachments().is_empty());
            assert_eq!(scene.joint_positions(), &[0.0]);
        });

        drop(out);
        host.out.borrow_mut().clear();
        // A broken sequence reports through the result, not a log.
        handle_client_message(
            &host,
            r#"{"type":"upsert_sequence","sequence":{"name":"bad","steps":[
                {"name":"x","actions":[{"type":"start_motion","motion":"nope"}],
                 "transition":{"type":"done"}}]}}"#,
        );
        host.out.borrow_mut().clear();
        handle_client_message(&host, r#"{"type":"simulate_sequence","name":"bad"}"#);
        let out = host.out.borrow();
        let ServerMessage::SequenceResult { ok, error, .. } = &out[0] else {
            panic!("expected sequence_result");
        };
        assert!(!ok && error.as_ref().unwrap().contains("unknown motion"));
    }

    #[test]
    fn simulate_sequences_rolls_programs_together() {
        let host = TestHost::new();
        host.with_scene(|scene| {
            scene
                .add_segment(
                    "go",
                    Segment {
                        kind: botrail_scene::motion::SegmentKind::Joint,
                        goal_positions: vec![0.8],
                        constraints: vec![],
                    },
                )
                .unwrap();
        });
        handle_client_message(
            &host,
            r#"{"type":"define_signal","name":"go_ahead","initial":false}"#,
        );
        // Station program waits for the supervisor's release signal.
        handle_client_message(
            &host,
            r#"{"type":"upsert_sequence","sequence":{"name":"station","steps":[
                {"name":"await release","actions":[],
                 "transition":{"type":"signal","name":"go_ahead","value":true}},
                {"name":"work","actions":[{"type":"start_motion","motion":"go"}],
                 "transition":{"type":"done"}}
            ]}}"#,
        );
        // Supervisor program releases after a delay.
        handle_client_message(
            &host,
            r#"{"type":"upsert_sequence","sequence":{"name":"boss","steps":[
                {"name":"think","actions":[],
                 "transition":{"type":"elapsed","seconds":0.3}},
                {"name":"release","actions":[{"type":"set","signal":"go_ahead","value":true}],
                 "transition":{"type":"immediately"}}
            ]}}"#,
        );
        host.out.borrow_mut().clear();

        handle_client_message(
            &host,
            r#"{"type":"simulate_sequences","names":["station","boss"]}"#,
        );
        let out = host.out.borrow();
        let ServerMessage::SequenceResult {
            ok,
            timeline,
            error,
            ..
        } = &out[0]
        else {
            panic!("expected sequence_result, got {out:?}");
        };
        assert!(ok, "{error:?}");
        let tl = timeline.as_ref().unwrap();
        // Program-qualified step spans, and the cross-program gate held
        // the move until the supervisor's release.
        assert!(tl.step_spans.iter().any(|s| s.name == "station/work"));
        assert!(tl.step_spans.iter().any(|s| s.name == "boss/release"));
        let work = tl
            .step_spans
            .iter()
            .find(|s| s.name == "station/work")
            .unwrap();
        assert!(work.start >= 0.3, "work started at {}", work.start);
    }

    /// The I/O map edits the studio sends: each applies through the same
    /// validation the Python API uses and rebroadcasts the `io` message;
    /// a bad one is logged, not applied.
    #[test]
    fn io_map_edits_via_client_messages() {
        let host = TestHost::new();
        handle_client_message(
            &host,
            r#"{"type":"define_signal","name":"vacuum","initial":false}"#,
        );
        handle_client_message(
            &host,
            r#"{"type":"upsert_sequence","sequence":{"name":"pick","steps":[
                {"name":"grip","actions":[{"type":"set","signal":"vacuum","value":true}],
                 "transition":{"type":"elapsed","seconds":0.1}}]}}"#,
        );
        host.out.borrow_mut().clear();
        // A robot controller for the scene's robot with two channels.
        let robot = host.with_scene(|s| s.robots()[0].name.clone());
        handle_client_message(
            &host,
            &format!(
                r#"{{"type":"upsert_io_node","node":{{"name":"UR","kind":{{"kind":"robot_controller","robots":["{robot}"]}},
                    "programs":["pick"],
                    "channels":[{{"id":"DO0","kind":"do","port":0}},{{"id":"DO1","kind":"do","port":1}}]}}}}"#
            ),
        );
        // A declared cabinet takes the arm's derived controller line, so
        // the BOM follows the map.
        assert_eq!(host.message_types(), ["io", "bom"]);
        let (nodes, unbound) = match &host.out.borrow()[0] {
            ServerMessage::Io { io, points, .. } => (
                io.nodes.len(),
                points.iter().filter(|p| p.status == "unbound").count(),
            ),
            other => panic!("{other:?}"),
        };
        assert_eq!((nodes, unbound), (1, 1));
        host.out.borrow_mut().clear();
        // Bind, then auto-assign has nothing left; unbind; a bad channel is refused.
        handle_client_message(
            &host,
            r#"{"type":"bind_io","binding":{"point":{"name":"vacuum","direction":"output"},"node":"UR","channel":"DO1","field":"YV1"}}"#,
        );
        assert_eq!(host.message_types(), ["io"]);
        match &host.out.borrow()[0] {
            ServerMessage::Io { points, .. } => {
                let p = points.iter().find(|p| p.label == "vacuum").unwrap();
                assert_eq!(
                    (p.status.as_str(), p.channel.as_deref()),
                    ("bound", Some("DO1"))
                );
            }
            other => panic!("{other:?}"),
        }
        host.out.borrow_mut().clear();
        handle_client_message(
            &host,
            r#"{"type":"bind_io","binding":{"point":{"name":"vacuum","direction":"output"},"node":"UR","channel":"DO9"}}"#,
        );
        assert!(host.out.borrow().is_empty());
        assert!(host
            .logs
            .borrow()
            .iter()
            .any(|l| l.contains("rejected bind_io")));
        handle_client_message(
            &host,
            r#"{"type":"unbind_io","point":{"name":"vacuum","direction":"output"}}"#,
        );
        handle_client_message(&host, r#"{"type":"auto_assign_io"}"#);
        assert_eq!(host.message_types(), ["io", "io"]);
        {
            let out = host.out.borrow();
            match out.last().unwrap() {
                ServerMessage::Io { points, .. } => {
                    let p = points.iter().find(|p| p.label == "vacuum").unwrap();
                    assert_eq!(
                        p.channel.as_deref(),
                        Some("DO0"),
                        "auto-assign takes the first free channel"
                    );
                }
                other => panic!("{other:?}"),
            }
        }
        host.out.borrow_mut().clear();
        // Declarations, then the node goes (bindings cascade).
        handle_client_message(
            &host,
            r#"{"type":"declare_io","decl":{"name":"estop_ok","role":"input","safety":true}}"#,
        );
        handle_client_message(&host, r#"{"type":"undeclare_io","name":"estop_ok"}"#);
        handle_client_message(&host, r#"{"type":"remove_io_node","name":"UR"}"#);
        // Removing a node moves its line off the bill, so the BOM follows.
        assert_eq!(host.message_types(), ["io", "io", "io", "bom"]);
        let out = host.out.borrow();
        let last_io = out
            .iter()
            .rev()
            .find(|m| matches!(m, ServerMessage::Io { .. }))
            .unwrap();
        match last_io {
            ServerMessage::Io { io, .. } => {
                assert!(io.nodes.is_empty() && io.bindings.is_empty() && io.decls.is_empty());
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn scenarios_broadcast_and_steer_simulation() {
        let host = TestHost::new();
        handle_client_message(
            &host,
            r#"{"type":"define_signal","name":"go","initial":false}"#,
        );
        handle_client_message(
            &host,
            r#"{"type":"upsert_sequence","sequence":{"name":"s","steps":[
                {"name":"gate","actions":[],"transition":{"type":"immediately"},
                 "select":[
                   {"condition":{"type":"signal","name":"go","value":true},
                    "steps":[{"name":"fast","actions":[],"transition":{"type":"immediately"}}]},
                   {"condition":{"type":"immediately"},
                    "steps":[{"name":"slow","actions":[],"transition":{"type":"immediately"}}]}
                 ]}]}}"#,
        );
        host.out.borrow_mut().clear();

        handle_client_message(
            &host,
            r#"{"type":"upsert_scenario","scenario":{"name":"rush",
                "signals":[{"name":"go","value":true}]}}"#,
        );
        assert_eq!(host.message_types(), ["scenarios"]);
        // The reserved name is rejected and logged, not applied.
        handle_client_message(
            &host,
            r#"{"type":"upsert_scenario","scenario":{"name":"baseline"}}"#,
        );
        assert!(host
            .logs
            .borrow()
            .iter()
            .any(|l| l.contains("rejected upsert_scenario")));
        host.out.borrow_mut().clear();

        // The scenario steers the branch; the result says which world ran.
        handle_client_message(
            &host,
            r#"{"type":"simulate_sequence","name":"s","scenario":"rush"}"#,
        );
        {
            let out = host.out.borrow();
            let ServerMessage::SequenceResult {
                ok,
                scenario,
                timeline,
                error,
                ..
            } = &out[0]
            else {
                panic!("expected sequence_result, got {out:?}");
            };
            assert!(ok, "{error:?}");
            assert_eq!(scenario.as_deref(), Some("rush"));
            let names: Vec<&str> = timeline
                .as_ref()
                .unwrap()
                .step_spans
                .iter()
                .map(|s| s.name.as_str())
                .collect();
            assert!(names.contains(&"fast") && !names.contains(&"slow"));
        }
        host.out.borrow_mut().clear();

        // Without a scenario the live scene decides (and it says so).
        handle_client_message(&host, r#"{"type":"simulate_sequence","name":"s"}"#);
        {
            let out = host.out.borrow();
            let ServerMessage::SequenceResult {
                scenario, timeline, ..
            } = &out[0]
            else {
                panic!("expected sequence_result");
            };
            assert_eq!(scenario.as_deref(), None);
            assert!(timeline
                .as_ref()
                .unwrap()
                .step_spans
                .iter()
                .any(|s| s.name == "slow"));
        }

        // The handshake carries the scenario list.
        let types: Vec<&'static str> = initial_messages(&host)
            .iter()
            .map(|m| match m {
                ServerMessage::Devices { .. } => "devices",
                ServerMessage::Cameras { .. } => "cameras",
                ServerMessage::Lidars { .. } => "lidars",
                ServerMessage::Scenarios { .. } => "scenarios",
                ServerMessage::Effects { .. } => "effects",
                _ => "_",
            })
            .collect();
        let devices = types.iter().position(|t| *t == "devices").unwrap();
        assert_eq!(types[devices + 1], "cameras");
        assert_eq!(types[devices + 2], "lidars");
        assert_eq!(types[devices + 3], "scenarios");
        assert_eq!(types[devices + 4], "effects");
    }

    #[test]
    fn export_usd_bakes_the_retained_rollout() {
        let host = TestHost::new();
        // Before any rollout: a refusal, not a crash.
        handle_client_message(&host, r#"{"type":"export_usd","fps":60.0}"#);
        {
            let out = host.out.borrow();
            let ServerMessage::UsdDocument { ok, error, .. } = &out[0] else {
                panic!("expected usd_document, got {out:?}");
            };
            assert!(!ok && error.as_ref().unwrap().contains("simulate"));
        }
        host.out.borrow_mut().clear();

        host.with_scene(|scene| {
            scene
                .add_segment(
                    "go",
                    Segment {
                        kind: botrail_scene::motion::SegmentKind::Joint,
                        goal_positions: vec![0.8],
                        constraints: vec![],
                    },
                )
                .unwrap();
        });
        handle_client_message(
            &host,
            r#"{"type":"upsert_sequence","sequence":{"name":"cycle","steps":[
                {"name":"run","actions":[{"type":"start_motion","motion":"go"}],
                 "transition":{"type":"done"}}]}}"#,
        );
        handle_client_message(&host, r#"{"type":"simulate_sequence","name":"cycle"}"#);
        host.out.borrow_mut().clear();

        handle_client_message(&host, r#"{"type":"export_usd","fps":30.0}"#);
        let out = host.out.borrow();
        let ServerMessage::UsdDocument {
            ok,
            name,
            text,
            error,
            warnings,
        } = &out[0]
        else {
            panic!("expected usd_document, got {out:?}");
        };
        assert!(ok, "{error:?}");
        assert_eq!(name, "cycle.usda");
        // A URDF robot bakes self-contained: no asset warning, and the
        // text is a usda layer with the animated robot prim.
        assert!(warnings.is_empty(), "{warnings:?}");
        let text = text.as_ref().unwrap();
        assert!(text.starts_with("#usda"), "{}", &text[..40.min(text.len())]);
        assert!(text.contains("timeSamples"));
        assert!(text.contains("\"Robot\""));
    }

    #[test]
    fn unparseable_message_is_logged() {
        let host = TestHost::new();
        handle_client_message(&host, "not json");
        assert!(host.message_types().is_empty());
        assert_eq!(host.logs.borrow().len(), 1);
    }

    #[test]
    fn attach_detach_dispatch_rebroadcasts_obstacles() {
        let host = TestHost::new();
        host.with_scene(|scene| {
            scene
                .add_obstacle(
                    "box",
                    Geometry::Sphere { radius: 0.02 },
                    Isometry3::translation(0.1, 0.0, 0.5),
                )
                .unwrap()
        });
        handle_client_message(&host, r#"{"type":"attach_obstacle","name":"box"}"#);
        assert_eq!(host.message_types(), ["obstacles", "state"]);
        assert!(host.logs.borrow().is_empty());
        {
            let out = host.out.borrow();
            let ServerMessage::Obstacles { obstacles } = &out[0] else {
                panic!("expected obstacles");
            };
            let att = obstacles[0].attached_to.as_ref().expect("attached");
            assert_eq!(att.link, "b");
        }

        host.out.borrow_mut().clear();
        handle_client_message(&host, r#"{"type":"detach_obstacle","name":"box"}"#);
        assert_eq!(host.message_types(), ["obstacles", "state"]);
        {
            let out = host.out.borrow();
            let ServerMessage::Obstacles { obstacles } = &out[0] else {
                panic!("expected obstacles");
            };
            assert!(obstacles[0].attached_to.is_none());
        }

        // Unknown obstacle: logged, nothing emitted.
        host.out.borrow_mut().clear();
        handle_client_message(&host, r#"{"type":"attach_obstacle","name":"ghost"}"#);
        assert!(host.message_types().is_empty());
        assert_eq!(host.logs.borrow().len(), 1);
    }

    #[test]
    fn scan_lidar_dispatch_broadcasts_the_cloud() {
        let host = TestHost::new();
        host.with_scene(|scene| {
            scene
                .add_obstacle(
                    "wall",
                    Geometry::Box {
                        size: nalgebra::Vector3::new(0.1, 6.0, 2.0),
                    },
                    Isometry3::translation(2.0, 0.0, 0.5),
                )
                .unwrap();
            scene
                .upsert_lidar(botrail_scene::seq::Lidar {
                    body_visible: true,
                    name: "gate".into(),
                    mount: botrail_scene::seq::LidarMount::World,
                    // Clear of the test robot at the origin — a scan
                    // origin inside a link collider blinds every beam
                    // (the engine's documented rule).
                    pose: Isometry3::translation(0.0, -1.5, 0.5),
                    fov_deg: 90.0,
                    range: [0.05, 10.0],
                    resolution_deg: 1.0,
                    channels: 1,
                    vfov_deg: 0.0,
                })
                .unwrap();
        });
        handle_client_message(&host, r#"{"type":"scan_lidar","name":"gate"}"#);
        assert_eq!(host.message_types(), ["scan_result"]);
        {
            let out = host.out.borrow();
            let ServerMessage::ScanResult {
                ok,
                lidar,
                points,
                error,
            } = &out[0]
            else {
                panic!("expected scan_result");
            };
            assert!(*ok && error.is_none() && lidar == "gate");
            // Every return lies on the wall face x = 1.95 (rounding to
            // 0.1 mm keeps that visible).
            assert!(!points.is_empty());
            assert!(
                points.iter().all(|p| (p[0] - 1.95).abs() < 1e-3),
                "{points:?}"
            );
        }

        // Unknown scanner: the failure rides inside the scan_result.
        host.out.borrow_mut().clear();
        handle_client_message(&host, r#"{"type":"scan_lidar","name":"ghost"}"#);
        {
            let out = host.out.borrow();
            let ServerMessage::ScanResult {
                ok, error, points, ..
            } = &out[0]
            else {
                panic!("expected scan_result");
            };
            assert!(!*ok && error.is_some() && points.is_empty());
        }

        // t without a bake: the refusal names the fix, inside the
        // scan_result like every other failure.
        host.out.borrow_mut().clear();
        handle_client_message(&host, r#"{"type":"scan_lidar","name":"gate","t":1.0}"#);
        let out = host.out.borrow();
        let ServerMessage::ScanResult { ok, error, .. } = &out[0] else {
            panic!("expected scan_result");
        };
        assert!(!*ok && error.as_deref().unwrap_or("").contains("simulate"));
    }

    #[test]
    fn joint_updates_rebroadcast_obstacles_while_attached() {
        let host = TestHost::new();
        host.with_scene(|scene| {
            scene
                .add_obstacle(
                    "held",
                    Geometry::Sphere { radius: 0.02 },
                    Isometry3::translation(0.1, 0.0, 0.5),
                )
                .unwrap();
        });
        // Nothing attached: joint updates emit state only.
        handle_client_message(&host, r#"{"type":"set_joint_positions","positions":[0.2]}"#);
        assert_eq!(host.message_types(), ["state"]);
        host.out.borrow_mut().clear();

        host.with_scene(|scene| scene.attach_obstacle("held", None, None).unwrap());
        handle_client_message(&host, r#"{"type":"set_joint_positions","positions":[0.9]}"#);
        assert_eq!(host.message_types(), ["obstacles", "state"]);
        let out = host.out.borrow();
        let ServerMessage::Obstacles { obstacles } = &out[0] else {
            panic!("expected obstacles");
        };
        // The rebroadcast carries the followed pose. Grasped at q=0.2 and
        // moved to q=0.9, the box swings by the 0.7 rad delta.
        let p = &obstacles[0].pose.position;
        assert!((p[0] - 0.1 * 0.7f64.cos()).abs() < 1e-9);
        assert!((p[1] - 0.1 * 0.7f64.sin()).abs() < 1e-9);
    }

    #[test]
    fn trajectories_bake_attached_object_tracks() {
        let host = TestHost::new();
        host.with_scene(|scene| {
            scene
                .add_obstacle(
                    "held",
                    Geometry::Sphere { radius: 0.02 },
                    Isometry3::translation(0.1, 0.0, 0.5),
                )
                .unwrap();
            scene.attach_obstacle("held", None, None).unwrap();
        });
        handle_client_message(&host, r#"{"type":"plan_request","goal_positions":[0.8]}"#);
        let out = host.out.borrow();
        let ServerMessage::PlanResult { ok, trajectory, .. } = &out[0] else {
            panic!("expected plan_result");
        };
        assert!(ok);
        let traj = trajectory.as_ref().unwrap();
        let tracks = traj.object_tracks.as_ref().expect("object tracks");
        assert_eq!(tracks.len(), 1);
        assert_eq!(tracks[0].name, "held");
        assert_eq!(tracks[0].poses.len(), traj.times.len());
        // The final sample lands exactly on the goal: the held object sits
        // at Rz(0.8)·(0.1, 0, 0) + (0, 0, 0.5).
        let last = tracks[0].poses.last().unwrap();
        assert!((last.position[0] - 0.1 * 0.8f64.cos()).abs() < 1e-9);
        assert!((last.position[1] - 0.1 * 0.8f64.sin()).abs() < 1e-9);
        assert!((last.position[2] - 0.5).abs() < 1e-12);
    }

    #[test]
    fn usd_robots_get_object_tracks_without_link_poses() {
        let host = AssetHost(usd_host());
        host.with_scene(|scene| {
            scene
                .add_obstacle(
                    "held",
                    Geometry::Sphere { radius: 0.02 },
                    Isometry3::translation(0.1, 0.0, 0.5),
                )
                .unwrap();
            scene.attach_obstacle("held", None, None).unwrap();
        });
        handle_client_message(&host, r#"{"type":"plan_request","goal_positions":[0.8]}"#);
        let out = host.0.out.borrow();
        let ServerMessage::PlanResult { trajectory, .. } = &out[0] else {
            panic!("expected plan_result");
        };
        let traj = trajectory.as_ref().unwrap();
        assert!(traj.link_poses.is_none(), "USD robots skip pose baking");
        assert!(traj.object_tracks.is_some(), "objects are baked regardless");
    }
}
