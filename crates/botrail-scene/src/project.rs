//! The `.botrail` project format: a self-contained JSON snapshot of the
//! robots (embedded source + world base pose + joint state), obstacles, and
//! motions — plus a Python code generator that reproduces the project
//! programmatically.
//!
//! Version 2 stores robots as a list; each entry carries its instance
//! name, source, base pose, and joint state. Version 1 files (single
//! `robot_urdf`, base implicitly at the world origin) are still read.
//!
//! Known limitation: mesh assets are referenced by filesystem path, not
//! embedded (asset bundling arrives with the zip-based v3 format). In a
//! project file a mesh obstacle's `url` field holds that local path.
//! Primitive-only robots and scenes are fully self-contained.

use std::sync::Arc;

use nalgebra::Isometry3;
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::wire::{
    device_from_msg, device_msg, geometry_from_msg, geometry_msg, motion_from_msg, motion_msg,
    sensor_from_msg, sensor_msg, sequence_from_msg, signal_def_msg, ActionMsg, ConditionMsg,
    ConstraintMsg, DeviceMsg, FrameMsg, GeometryMsg, MotionMsg, ObstacleMsg, PoseMsg,
    SegmentKindMsg, SensorMsg, SequenceMsg, SignalDefMsg,
};
use crate::{ObstacleSpec, Scene};

pub const PROJECT_VERSION: u32 = 2;

#[derive(Debug, Error)]
pub enum ProjectError {
    #[error("unsupported project version {0} (expected <= {PROJECT_VERSION})")]
    Version(u32),
    #[error("invalid project JSON: {0}")]
    Json(String),
    #[error("embedded robot failed to parse: {0}")]
    Robot(String),
    #[error("project does not fit this scene: {0}")]
    Incompatible(String),
    #[error("{0}")]
    Scene(String),
}

/// One arm of a dual-arm catalog package (`frames.arms[]`), as the
/// project keeps it to redeclare the planning group on rebuild.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct CatalogArmMsg {
    pub name: String,
    /// The arm's TCP link.
    pub tip: String,
    /// The arm's actuated joints as the manifest lists them.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<String>,
    /// The arm's tool-mounting face.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flange: Option<String>,
}

/// Where a project robot comes from.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
// Persisted provenance mirrors RobotSource; retain the public field types.
#[allow(clippy::large_enum_variant)]
pub enum RobotSourceMsg {
    /// URDF XML (xacro already expanded), embedded verbatim.
    Urdf { xml: String },
    /// USD stage reference (local path until asset bundling lands). The
    /// application layer re-imports it via botrail-usd on load.
    Usd {
        path: String,
        articulation_root: String,
    },
    /// A catalog package (`Robot.from_catalog`): id + pinned revision for
    /// provenance and script export, plus the fetched inner source so
    /// loading needs no network.
    Catalog {
        id: String,
        revision: String,
        #[serde(default)]
        tcp: Option<String>,
        #[serde(default)]
        flange: Option<String>,
        #[serde(default)]
        mount: Option<String>,
        /// Grasp-surface frames (`frames.grasp_frames`), reapplied on
        /// rebuild. Absent in older files.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        grasp: Vec<String>,
        /// The arms of a dual-arm package (`frames.arms[]`), reapplied as
        /// planning groups on rebuild. Absent for single-arm packages and
        /// in older files.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        arms: Vec<CatalogArmMsg>,
        /// Link pairs the package declares may touch
        /// (`self_collision.allowed_pairs`), reapplied on rebuild. Absent
        /// for packages that declare none and in older files.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        allowed_collisions: Vec<(String, String)>,
        /// Manifest identity (maker, product name, category, numeric
        /// specs) — what the BOM names the package by. Absent in files
        /// written before parts existed; those lines then show the id only.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        manufacturer: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        product: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        category: Option<String>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        specs: Vec<(String, f64)>,
        /// The controllers the maker pairs the arm with (`specs.controller`)
        /// — the derived controller line's name. Absent in older files.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        controllers: Vec<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        mounting: Option<botrail_model::mounting::MountingSpec>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        order: Option<botrail_model::mounting::CatalogOrder>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        kit: Option<botrail_model::kit::KitSpec>,
        #[serde(default)]
        compatibility: botrail_model::compatibility::Compatibility,
        #[serde(default)]
        electrical: Option<serde_json::Value>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        sources: Vec<botrail_model::mounting::CatalogSource>,
        inner: Box<RobotSourceMsg>,
    },
    /// A part welded onto a base robot (`Robot.attach_tool`,
    /// `Robot.mount`): both part sources plus the weld parameters, so
    /// loading re-runs the attach.
    Composite {
        base: Box<RobotSourceMsg>,
        tool: Box<RobotSourceMsg>,
        flange: String,
        mount: String,
        offset: PoseMsg,
        #[serde(default)]
        tcp: Option<String>,
        #[serde(default)]
        prefix: Option<String>,
        /// `tool` (an end-effector on an arm, the default) or `arm` (a
        /// manipulator bolted to a body — `Robot.mount` / `Robot.dual_arm`).
        #[serde(default, skip_serializing_if = "MountRoleMsg::is_tool")]
        role: MountRoleMsg,
        /// The group addressed (a tool's arm) or created (a mounted arm).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        group: Option<String>,
    },
}

/// What a welded part is to its composite (see
/// [`botrail_model::MountRole`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum MountRoleMsg {
    #[default]
    Tool,
    Arm,
}

impl MountRoleMsg {
    fn is_tool(&self) -> bool {
        *self == MountRoleMsg::Tool
    }
}

impl From<botrail_model::MountRole> for MountRoleMsg {
    fn from(role: botrail_model::MountRole) -> Self {
        match role {
            botrail_model::MountRole::Tool => MountRoleMsg::Tool,
            botrail_model::MountRole::Arm => MountRoleMsg::Arm,
        }
    }
}

impl From<MountRoleMsg> for botrail_model::MountRole {
    fn from(role: MountRoleMsg) -> Self {
        match role {
            MountRoleMsg::Tool => botrail_model::MountRole::Tool,
            MountRoleMsg::Arm => botrail_model::MountRole::Arm,
        }
    }
}

/// A declared planning group (`Robot.define_group`), by names.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct GroupSpecMsg {
    pub name: String,
    /// The link a motion of the group places.
    pub tip: String,
    /// The actuated joints it drives.
    pub joints: Vec<String>,
    /// This arm's tool-mounting face.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flange: Option<String>,
}

impl From<&botrail_model::GroupSpec> for GroupSpecMsg {
    fn from(spec: &botrail_model::GroupSpec) -> Self {
        GroupSpecMsg {
            name: spec.name.clone(),
            tip: spec.tip.clone(),
            joints: spec.joints.clone(),
            flange: spec.flange.clone(),
        }
    }
}

impl From<&GroupSpecMsg> for botrail_model::GroupSpec {
    fn from(msg: &GroupSpecMsg) -> Self {
        botrail_model::GroupSpec {
            name: msg.name.clone(),
            tip: msg.tip.clone(),
            joints: msg.joints.clone(),
            flange: msg.flange.clone(),
        }
    }
}

/// Whether rebuilding `source` declares groups by itself — an arm mounted
/// on a body, a tool attached to a named arm — so a project need not
/// spell them out again.
impl RobotSourceMsg {
    /// Meshes/textures in embedded URDF, including all component wrappers.
    pub fn visit_urdf_paths_mut(
        &mut self,
        f: &mut impl FnMut(&str) -> Result<String, String>,
    ) -> Result<(), String> {
        match self {
            Self::Urdf { xml } => {
                *xml = botrail_model::rewrite_urdf_filenames(xml, f)?;
                Ok(())
            }
            Self::Catalog { inner, .. } => inner.visit_urdf_paths_mut(f),
            Self::Composite { base, tool, .. } => {
                base.visit_urdf_paths_mut(f)?;
                tool.visit_urdf_paths_mut(f)
            }
            Self::Usd { .. } => Ok(()),
        }
    }

    /// Includes USD components nested under catalog provenance and tool mounts.
    pub fn visit_usd_paths_mut<E>(
        &mut self,
        f: &mut impl FnMut(&mut String) -> Result<(), E>,
    ) -> Result<(), E> {
        match self {
            Self::Usd { path, .. } => f(path),
            Self::Catalog { inner, .. } => inner.visit_usd_paths_mut(f),
            Self::Composite { base, tool, .. } => {
                base.visit_usd_paths_mut(f)?;
                tool.visit_usd_paths_mut(f)
            }
            Self::Urdf { .. } => Ok(()),
        }
    }
}

fn source_declares_groups(source: &botrail_model::RobotSource) -> bool {
    match source {
        botrail_model::RobotSource::Composite {
            base,
            tool,
            role,
            group,
            ..
        } => {
            *role == botrail_model::MountRole::Arm
                || group.is_some()
                || source_declares_groups(base)
                || source_declares_groups(tool)
        }
        botrail_model::RobotSource::Catalog { arms, inner, .. } => {
            !arms.is_empty() || source_declares_groups(inner)
        }
        _ => false,
    }
}

/// [`RobotSourceMsg`] from a model's provenance record.
pub fn robot_source_msg(source: &botrail_model::RobotSource) -> RobotSourceMsg {
    match source {
        botrail_model::RobotSource::UrdfXml(xml) => RobotSourceMsg::Urdf { xml: xml.clone() },
        botrail_model::RobotSource::Usd {
            path,
            articulation_root,
        } => RobotSourceMsg::Usd {
            path: path.display().to_string(),
            articulation_root: articulation_root.clone(),
        },
        botrail_model::RobotSource::Catalog {
            id,
            revision,
            tcp,
            flange,
            mount,
            grasp,
            arms,
            allowed_collisions,
            meta,
            inner,
        } => RobotSourceMsg::Catalog {
            allowed_collisions: allowed_collisions.clone(),
            id: id.clone(),
            revision: revision.clone(),
            tcp: tcp.clone(),
            flange: flange.clone(),
            mount: mount.clone(),
            grasp: grasp.clone(),
            arms: arms
                .iter()
                .map(|a| CatalogArmMsg {
                    name: a.name.clone(),
                    tip: a.tip.clone(),
                    joints: a.joints.clone(),
                    flange: a.flange.clone(),
                })
                .collect(),
            manufacturer: meta.manufacturer.clone(),
            product: meta.product.clone(),
            category: meta.category.clone(),
            specs: meta.specs.clone(),
            controllers: meta.controllers.clone(),
            mounting: meta.mounting.clone(),
            order: meta.order.clone(),
            kit: meta.kit.clone(),
            compatibility: meta.compatibility.clone(),
            electrical: meta.electrical.clone(),
            sources: meta.sources.clone(),
            inner: Box::new(robot_source_msg(inner)),
        },
        botrail_model::RobotSource::Composite {
            base,
            tool,
            flange,
            mount,
            offset,
            tcp,
            prefix,
            role,
            group,
        } => RobotSourceMsg::Composite {
            base: Box::new(robot_source_msg(base)),
            tool: Box::new(robot_source_msg(tool)),
            flange: flange.clone(),
            mount: mount.clone(),
            offset: PoseMsg::from(offset),
            tcp: tcp.clone(),
            prefix: prefix.clone(),
            role: (*role).into(),
            group: group.clone(),
        },
    }
}

/// The link pairs a model's source declares may touch, by name: a catalog
/// package's own, and those of the parts of a composite (tool names
/// prefixed the way the weld prefixes them).
fn source_allowed_collisions(source: &botrail_model::RobotSource) -> Vec<(String, String)> {
    match source {
        botrail_model::RobotSource::Catalog {
            allowed_collisions,
            inner,
            ..
        } => {
            let mut pairs = allowed_collisions.clone();
            pairs.extend(source_allowed_collisions(inner));
            pairs
        }
        botrail_model::RobotSource::Composite {
            base, tool, prefix, ..
        } => {
            let rename = |name: &String| match prefix {
                Some(p) => format!("{p}{name}"),
                None => name.clone(),
            };
            let mut pairs = source_allowed_collisions(base);
            pairs.extend(
                source_allowed_collisions(tool)
                    .iter()
                    .map(|(a, b)| (rename(a), rename(b))),
            );
            pairs
        }
        _ => Vec::new(),
    }
}

/// The pairs declared on the model by hand — what its source does not
/// already say — by name, for the project file.
fn declared_allowed_collisions(model: &botrail_model::RobotModel) -> Vec<(String, String)> {
    let from_source = source_allowed_collisions(&model.source);
    model
        .allowed_collisions
        .iter()
        .map(|&(i, j)| (model.links[i].name.clone(), model.links[j].name.clone()))
        .filter(|(a, b)| {
            !from_source
                .iter()
                .any(|(x, y)| (x == a && y == b) || (x == b && y == a))
        })
        .collect()
}

/// Restores the link pairs a project declares may touch on a rebuilt model.
pub fn apply_allowed_collisions(
    model: &mut botrail_model::RobotModel,
    msg: &ProjectRobotMsg,
) -> Result<(), ProjectError> {
    if msg.allowed_collisions.is_empty() {
        return Ok(());
    }
    let pairs: Vec<(&str, &str)> = msg
        .allowed_collisions
        .iter()
        .map(|(a, b)| (a.as_str(), b.as_str()))
        .collect();
    *model = model
        .allow_collisions(&pairs)
        .map_err(|e| ProjectError::Robot(e.to_string()))?;
    Ok(())
}

/// Restores the planning groups a project declares on a rebuilt model
/// (`Robot.define_group`); a message without any leaves the model's own
/// (derived, or produced by its source) in place.
pub fn apply_declared_groups(
    model: &mut botrail_model::RobotModel,
    msg: &ProjectRobotMsg,
) -> Result<(), ProjectError> {
    if msg.groups.is_empty() {
        return Ok(());
    }
    model.declared_groups = msg
        .groups
        .iter()
        .map(botrail_model::GroupSpec::from)
        .collect();
    model
        .validate_groups()
        .map_err(|e| ProjectError::Robot(e.to_string()))
}

/// Rebuilds a robot model from its persisted source. `import_usd` supplies
/// the USD importer, which lives outside this crate — pass a closure that
/// errors when importing is unavailable in the caller's context.
pub fn model_from_source(
    msg: &RobotSourceMsg,
    import_usd: &dyn Fn(&str, &str) -> Result<botrail_model::RobotModel, String>,
) -> Result<botrail_model::RobotModel, ProjectError> {
    match msg {
        RobotSourceMsg::Urdf { xml } => botrail_model::RobotModel::from_urdf_str(xml)
            .map_err(|e| ProjectError::Robot(e.to_string())),
        RobotSourceMsg::Usd {
            path,
            articulation_root,
        } => import_usd(path, articulation_root).map_err(ProjectError::Robot),
        RobotSourceMsg::Catalog {
            id,
            revision,
            tcp,
            flange,
            mount,
            grasp,
            arms,
            allowed_collisions,
            manufacturer,
            product,
            category,
            specs,
            controllers,
            mounting,
            order,
            kit,
            compatibility,
            electrical,
            sources,
            inner,
        } => {
            // Rebuild from the embedded inner source (no network), then
            // restore the catalog provenance and manifest frames on the
            // model.
            let mut model = model_from_source(inner, import_usd)?;
            if kit.is_some() {
                model.name = id.split('/').nth(2).unwrap_or(id).to_string();
            }
            if kit.is_some() && mounting.is_some() {
                return Err(ProjectError::Robot(
                    "kit mounting declarations belong to its components".into(),
                ));
            }
            compatibility
                .validate(sources)
                .map_err(ProjectError::Robot)?;
            if let Some(kit) = kit {
                kit.validate(sources, order.as_ref())
                    .map_err(ProjectError::Robot)?;
            }
            if let Some(spec) = mounting {
                spec.validate(sources, order.as_ref())
                    .map_err(ProjectError::Robot)?;
                for face in &spec.interfaces {
                    if model.link_index(&face.frame).is_none() {
                        return Err(ProjectError::Robot(format!(
                            "mounting frame `{}` does not exist",
                            face.frame
                        )));
                    }
                }
            }
            if let Some(tcp) = tcp {
                model.tcp_link = model.link_index(tcp);
            }
            if let Some(flange) = flange {
                model.flange_link = model.link_index(flange);
            }
            if let Some(mount) = mount {
                model.mount_link = model.link_index(mount);
            }
            model.grasp_links = grasp.iter().filter_map(|g| model.link_index(g)).collect();
            // The package's arms, as planning groups again.
            for arm in arms {
                let joints: Vec<&str> = arm.joints.iter().map(String::as_str).collect();
                model = model
                    .define_group(
                        &arm.name,
                        &arm.tip,
                        (!joints.is_empty()).then_some(joints.as_slice()),
                        arm.flange.as_deref(),
                    )
                    .map_err(|e| ProjectError::Robot(format!("catalog arm `{}`: {e}", arm.name)))?;
            }
            // ...and the pairs it declares may touch.
            let pairs: Vec<(&str, &str)> = allowed_collisions
                .iter()
                .map(|(a, b)| (a.as_str(), b.as_str()))
                .collect();
            model = model
                .allow_collisions(&pairs)
                .map_err(|e| ProjectError::Robot(format!("catalog package `{id}`: {e}")))?;
            let inner_source = std::mem::replace(
                &mut model.source,
                botrail_model::RobotSource::UrdfXml(String::new()),
            );
            model.source = botrail_model::RobotSource::Catalog {
                id: id.clone(),
                revision: revision.clone(),
                tcp: tcp.clone(),
                flange: flange.clone(),
                mount: mount.clone(),
                grasp: grasp.clone(),
                arms: arms
                    .iter()
                    .map(|a| botrail_model::CatalogArm {
                        name: a.name.clone(),
                        tip: a.tip.clone(),
                        joints: a.joints.clone(),
                        flange: a.flange.clone(),
                    })
                    .collect(),
                allowed_collisions: allowed_collisions.clone(),
                meta: botrail_model::CatalogMeta {
                    manufacturer: manufacturer.clone(),
                    product: product.clone(),
                    category: category.clone(),
                    specs: specs.clone(),
                    controllers: controllers.clone(),
                    mounting: mounting.clone(),
                    order: order.clone(),
                    kit: kit.clone(),
                    compatibility: compatibility.clone(),
                    electrical: electrical.clone(),
                    sources: sources.clone(),
                },
                inner: Box::new(inner_source),
            };
            Ok(model)
        }
        RobotSourceMsg::Composite {
            base,
            tool,
            flange,
            mount,
            offset,
            tcp,
            prefix,
            role,
            group,
        } => {
            let base = model_from_source(base, import_usd)?;
            let tool = model_from_source(tool, import_usd)?;
            match role {
                MountRoleMsg::Tool => base.attach_tool(
                    &tool,
                    Some(flange),
                    Some(mount),
                    offset.into(),
                    tcp.as_deref(),
                    prefix.as_deref(),
                    group.as_deref(),
                ),
                MountRoleMsg::Arm => base.mount(
                    &tool,
                    flange,
                    offset.into(),
                    prefix.as_deref(),
                    botrail_model::MountRole::Arm,
                    group.as_deref(),
                ),
            }
            .map_err(|e| ProjectError::Robot(e.to_string()))
        }
    }
}

/// One robot in a project.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ProjectRobotMsg {
    /// Scene-unique instance name; `None` (older files) falls back to the
    /// model name.
    #[serde(default)]
    pub name: Option<String>,
    pub source: RobotSourceMsg,
    /// World pose of the robot's root link.
    pub base_pose: PoseMsg,
    pub joint_positions: Vec<f64>,
    /// The vehicle this robot rides, if any (absent in older files, and
    /// for a robot bolted to the floor).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mount: Option<RobotMountMsg>,
    /// Per-link contact materials for physics bakes (`set_link_material`) —
    /// a fingertip's rubber pad. Absent in older files.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub link_materials: Vec<LinkMaterialMsg>,
    /// Force-limited gripper drive (`set_gripper_drive`), the friction-
    /// grasp declaration. Absent in older files and for undriven robots.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gripper_drive: Option<GripperDriveMsg>,
    /// Dynamic-robot declaration (`set_robot_dynamics`): under a physics
    /// bake the whole robot is an articulated body driven by motors.
    /// Absent in older files and for kinematic robots.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dynamics: Option<RobotDynamicsMsg>,
    /// Declared planning groups (`Robot.define_group`): the arms of a
    /// dual-arm robot, by name. Absent when the groups are derived from
    /// the tree or the source produces them itself (a mounted arm).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub groups: Vec<GroupSpecMsg>,
    /// Link pairs declared to be allowed to touch (`Robot.allow_collisions`),
    /// by name — those the source does not already declare (a catalog
    /// package carries its own). Absent in older files.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub allowed_collisions: Vec<(String, String)>,
    /// Scene names of the cameras the model declares on its links
    /// (`<robot>/<camera>`, mounted by `add_robot`). One missing from
    /// `cameras` was removed on purpose, and the generated script says so.
    /// Absent in older files and for models without cameras.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub declared_cameras: Vec<String>,
}

/// A gripper drive as a project carries it: the declaration, re-resolved
/// against the model on load (empty `joints` = derived from the tool
/// mount, `None` numbers = the kind-scaled defaults).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct GripperDriveMsg {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_force: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stiffness: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub damping: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finger_mass: Option<f64>,
}

/// A grasp that follows a coil (`bind_grasp`) as a project carries it:
/// the declaration by names, re-resolved on load.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct GraspBindingMsg {
    pub signal: String,
    pub robot: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub link: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub parts: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reach_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub touch_links: Option<Vec<String>>,
}

/// A dynamic-robot declaration as a project carries it: the servo
/// overrides (`None` = the kind-scaled defaults), the mass floor and the
/// reflected drive inertia.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct RobotDynamicsMsg {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_force: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub damping: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_floor: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub armature: Option<f64>,
    /// The base's kind under physics: `true` a free rigid body, `false`
    /// a mirror on its stand or vehicle, absent = derived by the bake.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub floating: Option<bool>,
}

/// One link's authored contact material.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct LinkMaterialMsg {
    pub link: String,
    pub friction: f64,
    pub restitution: f64,
}

/// A robot riding a vehicle (`Scene::mount_robot`): the device, where the
/// base sits in its frame, and — for a machine whose legs are the robot —
/// the gait that walks it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct RobotMountMsg {
    pub device: String,
    pub offset: PoseMsg,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference: Option<crate::mounting::VehicleMountReference>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gait: Option<GaitMsg>,
    /// Presentation: `(joint, rad/s)` spun while the vehicle flies or
    /// moves (a multirotor's propellers). Absent in older files.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub spin: Vec<(String, f64)>,
    /// The wheels, for a machine that rolls its vehicle. Absent in older
    /// files and on every other mount.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drive: Option<WheelDriveMsg>,
}

/// [`crate::seq::WheelDrive`] as a project carries it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct WheelDriveMsg {
    /// May be empty: a machine whose wheels are part of its chassis mesh.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub wheels: Vec<MountWheelMsg>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base_frame: Option<String>,
    /// How a mount with legs as well takes its route (a wheel-legged
    /// machine). Absent in older files, and left out when it is `auto`,
    /// the default.
    #[serde(default, skip_serializing_if = "LocomotionModeMsg::is_auto")]
    pub mode: LocomotionModeMsg,
    /// The tallest break in the floor the wheels roll over, metres.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub max_step: f64,
}

/// [`crate::seq::LocomotionMode`] as a project carries it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "lowercase")]
pub enum LocomotionModeMsg {
    #[default]
    Auto,
    Roll,
    Walk,
}

impl LocomotionModeMsg {
    fn is_auto(mode: &LocomotionModeMsg) -> bool {
        *mode == LocomotionModeMsg::Auto
    }
}

impl From<crate::seq::LocomotionMode> for LocomotionModeMsg {
    fn from(mode: crate::seq::LocomotionMode) -> Self {
        match mode {
            crate::seq::LocomotionMode::Auto => LocomotionModeMsg::Auto,
            crate::seq::LocomotionMode::Roll => LocomotionModeMsg::Roll,
            crate::seq::LocomotionMode::Walk => LocomotionModeMsg::Walk,
        }
    }
}

impl From<LocomotionModeMsg> for crate::seq::LocomotionMode {
    fn from(mode: LocomotionModeMsg) -> Self {
        match mode {
            LocomotionModeMsg::Auto => crate::seq::LocomotionMode::Auto,
            LocomotionModeMsg::Roll => crate::seq::LocomotionMode::Roll,
            LocomotionModeMsg::Walk => crate::seq::LocomotionMode::Walk,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct MountWheelMsg {
    pub joint: String,
    /// Rolling radius, metres.
    pub radius: f64,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub lateral_ratio: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub steer: Option<String>,
}

fn is_zero(value: &f64) -> bool {
    *value == 0.0
}

pub fn wheel_drive_msg(drive: &crate::seq::WheelDrive) -> WheelDriveMsg {
    WheelDriveMsg {
        wheels: drive
            .wheels
            .iter()
            .map(|w| MountWheelMsg {
                joint: w.joint.clone(),
                radius: w.radius,
                lateral_ratio: w.lateral_ratio,
                steer: w.steer.clone(),
            })
            .collect(),
        base_frame: drive.base_frame.clone(),
        mode: drive.mode.into(),
        max_step: drive.max_step,
    }
}

pub fn wheel_drive_from_msg(msg: &WheelDriveMsg) -> crate::seq::WheelDrive {
    crate::seq::WheelDrive {
        wheels: msg
            .wheels
            .iter()
            .map(|w| crate::seq::MountWheel {
                joint: w.joint.clone(),
                radius: w.radius,
                lateral_ratio: w.lateral_ratio,
                steer: w.steer.clone(),
            })
            .collect(),
        base_frame: msg.base_frame.clone(),
        mode: msg.mode.into(),
        max_step: msg.max_step,
    }
}

/// [`crate::seq::GaitSpec`] as a project carries it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct GaitMsg {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body_link: Option<String>,
    pub legs: Vec<GaitLegMsg>,
    pub pattern: GaitPatternMsg,
    pub period: f64,
    pub lift: f64,
    /// The standing configuration, `(joint, value)`.
    pub stance: Vec<(String, f64)>,
    pub max_stride: f64,
    #[serde(default)]
    pub foot_radius: f64,
    /// `(joint, amplitude)` swung in step with the first leg.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub arm_swing: Vec<(String, f64)>,
    #[serde(default)]
    pub bob: f64,
    #[serde(default)]
    pub lateral: f64,
    /// Tallest step the machine may take, metres (see `GaitSpec::max_step`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_step: Option<f64>,
    /// The pace the machine walks the walked legs of a route at, m/s, and
    /// the pivot rate (see `GaitSpec::speed`). Absent in older files.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turn_speed: Option<f64>,
    /// The tread margin a foothold needs (see `GaitSpec::foothold`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub foothold: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct GaitLegMsg {
    pub name: String,
    pub foot: String,
    /// `point`, `sole` or `sole_yaw_free`.
    pub contact: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum GaitPatternMsg {
    Walk,
    Trot,
    Biped,
    Custom { duty: f64, phases: Vec<f64> },
}

pub fn gait_msg(spec: &crate::seq::GaitSpec) -> GaitMsg {
    use crate::seq::{FootContact, GaitPattern};
    GaitMsg {
        body_link: spec.body_link.clone(),
        legs: spec
            .legs
            .iter()
            .map(|l| GaitLegMsg {
                name: l.name.clone(),
                foot: l.foot.clone(),
                contact: match l.contact {
                    FootContact::Point => "point",
                    FootContact::Sole { yaw_free: false } => "sole",
                    FootContact::Sole { yaw_free: true } => "sole_yaw_free",
                }
                .to_string(),
            })
            .collect(),
        pattern: match &spec.pattern {
            GaitPattern::Walk => GaitPatternMsg::Walk,
            GaitPattern::Trot => GaitPatternMsg::Trot,
            GaitPattern::Biped => GaitPatternMsg::Biped,
            GaitPattern::Custom { duty, phases } => GaitPatternMsg::Custom {
                duty: *duty,
                phases: phases.clone(),
            },
        },
        period: spec.period,
        lift: spec.lift,
        stance: spec.stance.clone(),
        max_stride: spec.max_stride,
        foot_radius: spec.foot_radius,
        arm_swing: spec.arm_swing.clone(),
        bob: spec.bob,
        lateral: spec.lateral,
        max_step: spec.max_step,
        speed: spec.speed,
        turn_speed: spec.turn_speed,
        foothold: spec.foothold,
    }
}

pub fn gait_from_msg(msg: &GaitMsg) -> Result<crate::seq::GaitSpec, String> {
    use crate::seq::{FootContact, GaitPattern, GaitSpec, LegSpec};
    let mut legs = Vec::with_capacity(msg.legs.len());
    for leg in &msg.legs {
        let contact = match leg.contact.as_str() {
            "point" => FootContact::Point,
            "sole" => FootContact::Sole { yaw_free: false },
            "sole_yaw_free" => FootContact::Sole { yaw_free: true },
            other => {
                return Err(format!(
                    "leg `{}`: contact must be point, sole or sole_yaw_free, got `{other}`",
                    leg.name
                ))
            }
        };
        legs.push(LegSpec {
            name: leg.name.clone(),
            foot: leg.foot.clone(),
            contact,
        });
    }
    Ok(GaitSpec {
        body_link: msg.body_link.clone(),
        legs,
        pattern: match &msg.pattern {
            GaitPatternMsg::Walk => GaitPattern::Walk,
            GaitPatternMsg::Trot => GaitPattern::Trot,
            GaitPatternMsg::Biped => GaitPattern::Biped,
            GaitPatternMsg::Custom { duty, phases } => GaitPattern::Custom {
                duty: *duty,
                phases: phases.clone(),
            },
        },
        period: msg.period,
        lift: msg.lift,
        stance: msg.stance.clone(),
        max_stride: msg.max_stride,
        foot_radius: msg.foot_radius,
        arm_swing: msg.arm_swing.clone(),
        bob: msg.bob,
        lateral: msg.lateral,
        max_step: msg.max_step,
        speed: msg.speed,
        turn_speed: msg.turn_speed,
        foothold: msg.foothold,
    })
}

/// A `.botrail` project: one robot cell as text — robots and their
/// placement, obstacles, frames, motions, sequences, signals, sensors,
/// devices, scenarios, toolpaths, the I/O map and the parts pinned to all
/// of them. Every list is additive: a field a file does not carry is
/// empty. `version` is 2.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ProjectFile {
    /// Project file format version (currently 2).
    pub version: u32,
    pub robots: Vec<ProjectRobotMsg>,
    pub obstacles: Vec<ObstacleMsg>,
    pub motions: Vec<MotionMsg>,
    /// Named world frames (absent in older v2 files).
    #[serde(default)]
    pub frames: Vec<FrameMsg>,
    /// Doors, drawers and racks: scenery on a hinge or a slide, each over
    /// the obstacles that move on it (absent in older files).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub scenery_joints: Vec<crate::wire::SceneryJointMsg>,
    /// PLC-style sequences (absent in older v2 files).
    #[serde(default)]
    pub sequences: Vec<SequenceMsg>,
    /// Internal signal declarations (absent in older v2 files).
    #[serde(default)]
    pub signals: Vec<SignalDefMsg>,
    /// Internal words and analog inputs (absent in older files).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub words: Vec<crate::wire::WordDefMsg>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub analogs: Vec<crate::wire::AnalogMsg>,
    /// Pseudo-sensors (absent in older v2 files).
    #[serde(default)]
    pub sensors: Vec<SensorMsg>,
    /// Auxiliary devices (absent in older v2 files).
    #[serde(default)]
    pub devices: Vec<DeviceMsg>,
    /// Cameras (absent in older files).
    #[serde(default)]
    pub cameras: Vec<crate::wire::CameraMsg>,
    /// LiDAR scanners (absent in older files).
    #[serde(default)]
    pub lidars: Vec<crate::wire::LidarMsg>,
    /// Weld-flash bindings (absent in older files).
    #[serde(default)]
    pub flashes: Vec<crate::wire::FlashMsg>,
    /// Grasps that follow coils (`bind_grasp`; absent in older files).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub grasps: Vec<GraspBindingMsg>,
    /// Scenarios — named initial-state deltas (absent in older files).
    #[serde(default)]
    pub scenarios: Vec<crate::wire::ScenarioMsg>,
    /// Toolpaths — Cartesian process paths (absent in older files).
    #[serde(default)]
    pub toolpaths: Vec<crate::toolpath::ToolpathMsg>,
    /// Machine tools' controls — the robots whose joints are NC axes, with
    /// their work-offset and tool tables (absent in older files).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub nc_machines: Vec<crate::nc::NcMachine>,
    /// NC part programs, by name (absent in older files).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub nc_programs: Vec<crate::nc::NcProgram>,
    /// Process-contact exemptions, by names (absent in older files).
    #[serde(default)]
    pub allowed_contacts: Vec<AllowedContactMsg>,
    /// Carried-object contact exemptions — a part allowed to meet what it
    /// is fitted into (absent in older files).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub allowed_object_contacts: Vec<AllowedObjectContactMsg>,
    /// Spray applicators by name (absent in older files).
    #[serde(default)]
    pub applicators: Vec<ApplicatorMsg>,
    /// Brushes — named process settings toolpath strokes run with (absent
    /// in older files).
    #[serde(default)]
    pub brushes: Vec<crate::coat::Brush>,
    /// The I/O map's assignment layer — controller nodes, point → channel
    /// bindings, declarations (absent in older files). The points
    /// themselves are derived, never stored.
    #[serde(default)]
    pub io: crate::iomap::IoMap,
    /// Part identity pinned to residents and groups (absent in older
    /// files). The BOM itself is derived, never stored.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub parts: Vec<crate::part::PartEntry>,
    /// Physical interface requirements and utility connections. These do
    /// not execute the cell; the I/O assignment remains in `io`.
    #[serde(
        default,
        skip_serializing_if = "crate::connections::ConnectionPlan::is_empty"
    )]
    pub connection_plan: crate::connections::ConnectionPlan,
    /// Cable and tube routes — specs, supports, routes (absent in older
    /// files). Their geometry, lengths and BOM rows are derived.
    #[serde(default, skip_serializing_if = "crate::routing::RoutingPlan::is_empty")]
    pub routing: crate::routing::RoutingPlan,
}

/// One named [`crate::coat::Applicator`].
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ApplicatorMsg {
    pub name: String,
    #[serde(flatten)]
    pub applicator: crate::coat::Applicator,
}

/// One [`crate::AllowedContact`] by names: robot instance, link, obstacle.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct AllowedContactMsg {
    pub robot: String,
    pub link: String,
    pub obstacle: String,
}

/// One [`crate::AllowedObjectContact`] by names, with its window if any.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct AllowedObjectContactMsg {
    pub object: String,
    pub obstacle: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub window: Option<ContactWindowMsg>,
}

/// A [`crate::ContactWindow`]: the line the carried object's origin must
/// lie within `radius` of (through `point`, along `axis`, metres) and the
/// `angle` (radians) its +Z may lean from that axis.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct ContactWindowMsg {
    pub point: [f64; 3],
    pub axis: [f64; 3],
    pub radius: f64,
    pub angle: f64,
}

fn window_msg(w: &crate::ContactWindow) -> ContactWindowMsg {
    ContactWindowMsg {
        point: [w.point.x, w.point.y, w.point.z],
        axis: [w.axis.x, w.axis.y, w.axis.z],
        radius: w.radius,
        angle: w.angle,
    }
}

fn window_from_msg(m: &ContactWindowMsg) -> Result<crate::ContactWindow, ProjectError> {
    let axis = nalgebra::Vector3::new(m.axis[0], m.axis[1], m.axis[2]);
    let norm = axis.norm();
    if !(norm.is_finite() && norm > 1e-12) {
        return Err(ProjectError::Incompatible(
            "contact window axis must not be zero".to_string(),
        ));
    }
    Ok(crate::ContactWindow {
        point: nalgebra::Point3::new(m.point[0], m.point[1], m.point[2]),
        axis: nalgebra::Unit::new_normalize(axis),
        radius: m.radius,
        angle: m.angle,
    })
}

fn identity_pose() -> PoseMsg {
    PoseMsg {
        position: [0.0; 3],
        quaternion: [0.0, 0.0, 0.0, 1.0],
    }
}

impl ProjectFile {
    pub fn from_json(json: &str) -> Result<Self, ProjectError> {
        #[derive(Deserialize)]
        struct VersionProbe {
            version: u32,
        }
        let probe: VersionProbe =
            serde_json::from_str(json).map_err(|e| ProjectError::Json(e.to_string()))?;
        match probe.version {
            1 => {
                /// The v1 layout: one implicit robot at the world origin.
                #[derive(Deserialize)]
                struct ProjectV1 {
                    robot_urdf: String,
                    joint_positions: Vec<f64>,
                    obstacles: Vec<ObstacleMsg>,
                    motions: Vec<MotionMsg>,
                }
                let v1: ProjectV1 =
                    serde_json::from_str(json).map_err(|e| ProjectError::Json(e.to_string()))?;
                Ok(ProjectFile {
                    version: PROJECT_VERSION,
                    robots: vec![ProjectRobotMsg {
                        name: None,
                        source: RobotSourceMsg::Urdf { xml: v1.robot_urdf },
                        base_pose: identity_pose(),
                        joint_positions: v1.joint_positions,
                        mount: None,
                        link_materials: Vec::new(),
                        gripper_drive: None,
                        dynamics: None,
                        groups: Vec::new(),
                        allowed_collisions: Vec::new(),
                        declared_cameras: Vec::new(),
                    }],
                    obstacles: v1.obstacles,
                    motions: v1.motions,
                    frames: Vec::new(),
                    scenery_joints: Vec::new(),
                    sequences: Vec::new(),
                    signals: Vec::new(),
                    words: Vec::new(),
                    analogs: Vec::new(),
                    sensors: Vec::new(),
                    devices: Vec::new(),
                    cameras: Vec::new(),
                    lidars: Vec::new(),
                    flashes: Vec::new(),
                    grasps: Vec::new(),
                    scenarios: Vec::new(),
                    toolpaths: Vec::new(),
                    nc_machines: Vec::new(),
                    nc_programs: Vec::new(),
                    allowed_contacts: Vec::new(),
                    allowed_object_contacts: Vec::new(),
                    applicators: Vec::new(),
                    brushes: Vec::new(),
                    io: crate::iomap::IoMap::default(),
                    parts: Vec::new(),
                    connection_plan: crate::connections::ConnectionPlan::default(),
                    routing: crate::routing::RoutingPlan::default(),
                })
            }
            2 => {
                // `robots: []` is a working cell too — a conveyor line, an
                // AGV loop — so an empty list loads instead of erroring.
                serde_json::from_str(json).map_err(|e| ProjectError::Json(e.to_string()))
            }
            v => Err(ProjectError::Version(v)),
        }
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).expect("project serializes infallibly")
    }

    /// The JSON Schema (draft 2020-12) of the `.botrail` file, generated
    /// from these very types — the contract an agent or an editor writes
    /// projects against. Doc comments become descriptions.
    #[cfg(feature = "schema")]
    pub fn json_schema() -> String {
        let mut schema = schemars::schema_for!(ProjectFile);
        let obj = schema.ensure_object();
        obj.insert(
            "title".to_string(),
            serde_json::Value::String("botrail project (.botrail)".to_string()),
        );
        obj.insert(
            "$id".to_string(),
            serde_json::Value::String(
                "https://botrail.github.io/botrail/schema/project.schema.json".to_string(),
            ),
        );
        serde_json::to_string_pretty(&schema).expect("schema serializes")
    }
}

/// Project files reference mesh files by local path, carried in the wire
/// geometry's `url` field.
fn mesh_path_url(path: &std::path::Path) -> (String, String) {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_lowercase())
        .unwrap_or_default();
    (path.display().to_string(), ext)
}

/// The inverse of [`mesh_path_url`]: rebuilds model geometry, mapping a
/// mesh's `url` back to a filesystem path (unlike the wire-facing
/// `geometry_from_msg`, which rejects meshes from clients).
fn geometry_from_project(msg: &GeometryMsg) -> Result<botrail_model::Geometry, String> {
    match msg {
        GeometryMsg::Mesh { url, scale, .. } => Ok(botrail_model::Geometry::Mesh {
            path: url.into(),
            scale: nalgebra::Vector3::new(scale[0], scale[1], scale[2]),
        }),
        other => geometry_from_msg(other),
    }
}

impl Scene {
    pub fn to_project(&self) -> ProjectFile {
        let mut mesh_url = mesh_path_url;
        ProjectFile {
            version: PROJECT_VERSION,
            robots: self
                .robots()
                .iter()
                .map(|r| ProjectRobotMsg {
                    name: Some(r.name.clone()),
                    source: robot_source_msg(&r.model.source),
                    base_pose: PoseMsg::from(r.base_pose()),
                    joint_positions: r.joint_positions().to_vec(),
                    mount: r.mount.as_ref().map(|m| RobotMountMsg {
                        device: m.device.clone(),
                        offset: PoseMsg::from(&m.offset),
                        reference: m.reference.clone(),
                        gait: m.gait.as_ref().map(gait_msg),
                        spin: m.spin.clone(),
                        drive: m.drive.as_ref().map(wheel_drive_msg),
                    }),
                    link_materials: r
                        .model
                        .links
                        .iter()
                        .enumerate()
                        .filter_map(|(i, link)| {
                            let m = r.link_materials().get(i).copied().flatten()?;
                            Some(LinkMaterialMsg {
                                link: link.name.clone(),
                                friction: m.friction,
                                restitution: m.restitution,
                            })
                        })
                        .collect(),
                    gripper_drive: r.gripper_drive.as_ref().map(|d| GripperDriveMsg {
                        joints: d.named.clone(),
                        max_force: d.max_force,
                        stiffness: d.stiffness,
                        damping: d.damping,
                        finger_mass: Some(d.finger_mass),
                    }),
                    dynamics: r.dynamics.as_ref().map(|d| RobotDynamicsMsg {
                        max_force: d.max_force,
                        damping: d.damping,
                        mass_floor: Some(d.mass_floor),
                        armature: d.armature,
                        floating: d.floating,
                    }),
                    groups: if source_declares_groups(&r.model.source) {
                        Vec::new()
                    } else {
                        r.model
                            .declared_groups
                            .iter()
                            .map(GroupSpecMsg::from)
                            .collect()
                    },
                    allowed_collisions: declared_allowed_collisions(&r.model),
                    declared_cameras: r
                        .model
                        .cameras
                        .iter()
                        .map(|c| format!("{}/{}", r.name, c.name))
                        .collect(),
                })
                .collect(),
            obstacles: self
                .obstacles()
                .iter()
                .map(|o| ObstacleMsg {
                    name: o.name.clone(),
                    geometry: geometry_msg(&o.geometry, &mut mesh_url),
                    visual_asset: o
                        .visual_asset
                        .as_ref()
                        .map(|v| Box::new(crate::wire::visual_asset_msg(v, &mut mesh_url))),
                    pose: PoseMsg::from(&o.pose),
                    enabled: o.enabled,
                    visible: o.visible,
                    walkable: o.walkable,
                    stopper: o.stopper,
                    color: o.color,
                    material: o.material.map(Into::into),
                    legend: o.legend.as_ref().map(Into::into),
                    attached_to: self
                        .attachment(&o.name)
                        .map(|a| crate::wire::attachment_msg(self, a)),
                    physics: o.physics.as_ref().map(Into::into),
                })
                .collect(),
            motions: self.motions().iter().map(|m| motion_msg(self, m)).collect(),
            sequences: self
                .sequences()
                .iter()
                .map(|s| crate::wire::program_msg(self, s))
                .collect(),
            signals: self.signals().iter().map(signal_def_msg).collect(),
            words: self.words().iter().map(crate::wire::word_def_msg).collect(),
            analogs: self.analogs().iter().map(crate::wire::analog_msg).collect(),
            sensors: self.sensors().iter().map(sensor_msg).collect(),
            devices: self.devices().iter().map(device_msg).collect(),
            cameras: self.cameras().iter().map(crate::wire::camera_msg).collect(),
            lidars: self.lidars().iter().map(crate::wire::lidar_msg).collect(),
            flashes: self
                .weld_flashes()
                .iter()
                .map(|f| crate::wire::FlashMsg {
                    name: f.name.clone(),
                    signal: f.signal.clone(),
                    robot: f.robot.clone(),
                    kind: crate::wire::flash_kind_msg(f.kind),
                    obstacle: f.obstacle.clone(),
                    color: f.color,
                    spin_link: f.spin_link.clone(),
                    cone: f.cone.map(|c| [c.length, c.radius]),
                })
                .collect(),
            grasps: self
                .grasp_bindings()
                .iter()
                .map(|b| GraspBindingMsg {
                    signal: b.signal.clone(),
                    robot: self.robots()[b.robot].name.clone(),
                    link: b.link_name.clone(),
                    group: b.group.clone(),
                    parts: b.parts.clone(),
                    reach_m: b.reach_m,
                    touch_links: b.touch_links.clone(),
                })
                .collect(),
            scenarios: self
                .scenarios()
                .iter()
                .map(crate::wire::scenario_msg)
                .collect(),
            toolpaths: self
                .toolpaths()
                .iter()
                .map(crate::toolpath::toolpath_msg)
                .collect(),
            nc_machines: self.nc_machines().to_vec(),
            nc_programs: self.nc_programs().to_vec(),
            allowed_contacts: self
                .allowed_contacts()
                .iter()
                .map(|c| AllowedContactMsg {
                    robot: self.robots()[c.robot].name.clone(),
                    link: self.robots()[c.robot].model.links[c.link].name.clone(),
                    obstacle: c.obstacle.clone(),
                })
                .collect(),
            allowed_object_contacts: self
                .allowed_object_contacts()
                .iter()
                .map(|c| AllowedObjectContactMsg {
                    object: c.object.clone(),
                    obstacle: c.obstacle.clone(),
                    window: c.window.as_ref().map(window_msg),
                })
                .collect(),
            applicators: self
                .applicators()
                .iter()
                .map(|(name, a)| ApplicatorMsg {
                    name: name.clone(),
                    applicator: a.clone(),
                })
                .collect(),
            brushes: self.brushes().to_vec(),
            io: self.io_map().clone(),
            parts: self.parts().to_vec(),
            connection_plan: self.connection_plan().clone(),
            routing: self.routing_plan().clone(),
            frames: self
                .frames()
                .iter()
                .map(|f| FrameMsg {
                    name: f.name.clone(),
                    pose: PoseMsg::from(&f.pose),
                })
                .collect(),
            scenery_joints: self
                .scenery_joints()
                .iter()
                .map(crate::wire::scenery_joint_msg)
                .collect(),
        }
    }

    /// Builds a fresh scene (robots included) from a project. USD-sourced
    /// robots need the importer and are handled one layer up (botrail-py's
    /// `load_project`), which re-imports each and then calls
    /// `apply_project`.
    pub fn from_project(project: &ProjectFile) -> Result<Scene, ProjectError> {
        let mut models = Vec::with_capacity(project.robots.len());
        for robot_msg in &project.robots {
            let mut robot = model_from_source(&robot_msg.source, &|_, _| {
                Err(
                    "USD-sourced robot: re-import it via the USD importer, then apply_project"
                        .to_string(),
                )
            })?;
            apply_declared_groups(&mut robot, robot_msg)?;
            apply_allowed_collisions(&mut robot, robot_msg)?;
            models.push(Arc::new(robot));
        }
        let mut scene = Scene::empty();
        for model in models {
            scene.add_robot(model, None, Isometry3::identity());
        }
        scene.apply_project(project)?;
        Ok(scene)
    }

    /// Applies a project's state (names, base poses, joints, obstacles,
    /// motions) onto this scene. The robot models themselves are kept; the
    /// project must have the same robot count and per-robot DOF.
    pub fn apply_project(&mut self, project: &ProjectFile) -> Result<(), ProjectError> {
        project
            .connection_plan
            .validate()
            .map_err(ProjectError::Incompatible)?;
        if project.robots.len() != self.robots().len() {
            return Err(ProjectError::Incompatible(format!(
                "project has {} robots, scene has {}",
                project.robots.len(),
                self.robots().len()
            )));
        }
        for (i, robot_msg) in project.robots.iter().enumerate() {
            if robot_msg.joint_positions.len() != self.robots()[i].model.dof() {
                return Err(ProjectError::Incompatible(format!(
                    "project robot {i} has {} DOF, scene robot has {}",
                    robot_msg.joint_positions.len(),
                    self.robots()[i].model.dof()
                )));
            }
        }
        // Restore instance names (older files carry none and keep the
        // model-derived defaults); reject duplicates before mutating.
        {
            let mut names: Vec<String> = self.robots().iter().map(|r| r.name.clone()).collect();
            for (i, robot_msg) in project.robots.iter().enumerate() {
                if let Some(name) = &robot_msg.name {
                    names[i] = name.clone();
                }
            }
            let mut seen = std::collections::HashSet::new();
            for name in &names {
                if !seen.insert(name) {
                    return Err(ProjectError::Incompatible(format!(
                        "duplicate robot instance name `{name}`"
                    )));
                }
            }
            for (i, name) in names.into_iter().enumerate() {
                self.robots[i].name = name;
            }
        }
        // Build the new obstacle set before mutating anything.
        let mut obstacles = Vec::with_capacity(project.obstacles.len());
        for o in &project.obstacles {
            let geometry = geometry_from_project(&o.geometry).map_err(ProjectError::Scene)?;
            obstacles.push((
                ObstacleSpec {
                    visual_asset: o.visual_asset.as_deref().map(Into::into),
                    name: o.name.clone(),
                    geometry,
                    pose: (&o.pose).into(),
                    color: o.color,
                    material: o.material.clone().map(Into::into),
                },
                o.enabled,
                o.visible,
                o.walkable,
                o.stopper,
                o.legend.as_ref().map(Into::into),
                o.physics.as_ref().map(Into::into),
            ));
        }

        while let Some(existing) = self.obstacles().first().map(|o| o.name.clone()) {
            self.remove_obstacle(&existing)
                .expect("existing obstacle is removable");
        }
        for (spec, enabled, visible, walkable, stopper, legend, physics) in obstacles {
            let final_name = self
                .add_obstacle(&spec.name, spec.geometry, spec.pose)
                .map_err(|e| ProjectError::Scene(e.to_string()))?;
            self.set_obstacle_color(&final_name, spec.color)
                .expect("obstacle was just added");
            self.set_obstacle_material(&final_name, spec.material)
                .expect("obstacle was just added");
            self.obstacles
                .iter_mut()
                .find(|o| o.name == final_name)
                .expect("obstacle was just added")
                .visual_asset = spec.visual_asset;
            self.set_obstacle_legend(&final_name, legend)
                .expect("obstacle was just added");
            self.set_obstacle_physics(&final_name, physics)
                .expect("obstacle was just added");
            if !enabled {
                self.set_obstacle_enabled(&final_name, false)
                    .expect("obstacle was just added");
            }
            if !visible {
                self.set_obstacle_visible(&final_name, false)
                    .expect("obstacle was just added");
            }
            if walkable {
                self.set_obstacle_walkable(&final_name, true)
                    .map_err(|e| ProjectError::Scene(e.to_string()))?;
            }
            if stopper {
                self.set_obstacle_stopper(&final_name, true)
                    .expect("obstacle was just added");
            }
        }
        for (i, robot_msg) in project.robots.iter().enumerate() {
            self.set_robot_base_pose_for(i, (&robot_msg.base_pose).into());
            self.set_joint_positions_for(i, robot_msg.joint_positions.clone())
                .map_err(|e| ProjectError::Scene(e.to_string()))?;
        }
        // Restore attachments verbatim (stored grasp transforms, not
        // re-captured) once obstacles and joints are in place.
        let mut attachments = Vec::new();
        for o in &project.obstacles {
            if let Some(msg) = &o.attached_to {
                let attachment =
                    crate::wire::attachment_from_msg(self, &o.name, msg).map_err(|name| {
                        ProjectError::Incompatible(format!(
                            "attachment of `{}` references unknown robot or link `{name}`",
                            o.name
                        ))
                    })?;
                attachments.push(attachment);
            }
        }
        self.set_attachments(attachments);
        let mut motions = Vec::with_capacity(project.motions.len());
        for msg in &project.motions {
            motions.push(motion_from_msg(self, msg).map_err(|what| {
                ProjectError::Incompatible(format!("motion `{}` references {what}", msg.name))
            })?);
        }
        self.set_motions(motions);
        let mut toolpaths = Vec::with_capacity(project.toolpaths.len());
        for msg in &project.toolpaths {
            toolpaths.push(crate::toolpath::toolpath_from_msg(msg).map_err(|e| {
                ProjectError::Incompatible(format!("toolpath `{}`: {e}", msg.name))
            })?);
        }
        self.set_toolpaths(toolpaths);
        self.set_nc_machines(Vec::new());
        for machine in &project.nc_machines {
            self.define_nc_machine(machine.clone()).map_err(|e| {
                ProjectError::Incompatible(format!("NC machine `{}`: {e}", machine.robot))
            })?;
        }
        self.set_nc_programs(project.nc_programs.clone());
        for a in &project.applicators {
            a.applicator
                .validate()
                .map_err(|e| ProjectError::Incompatible(format!("applicator `{}`: {e}", a.name)))?;
        }
        for b in &project.brushes {
            b.validate()
                .map_err(|e| ProjectError::Incompatible(e.to_string()))?;
            if !project.applicators.iter().any(|a| a.name == b.applicator) {
                return Err(ProjectError::Incompatible(format!(
                    "brush `{}` references unknown applicator `{}`",
                    b.name, b.applicator
                )));
            }
        }
        self.set_process_settings(
            project
                .applicators
                .iter()
                .map(|a| (a.name.clone(), a.applicator.clone()))
                .collect(),
            project.brushes.clone(),
        );
        for msg in &project.allowed_contacts {
            let robot = self.robot_index(&msg.robot).ok_or_else(|| {
                ProjectError::Incompatible(format!(
                    "allowed contact references unknown robot `{}`",
                    msg.robot
                ))
            })?;
            let link = self.robots()[robot]
                .model
                .link_index(&msg.link)
                .ok_or_else(|| {
                    ProjectError::Incompatible(format!(
                        "allowed contact references unknown link `{}`",
                        msg.link
                    ))
                })?;
            self.allow_link_obstacle_contact(robot, link, &msg.obstacle)
                .map_err(|e| ProjectError::Incompatible(e.to_string()))?;
        }
        for msg in &project.allowed_object_contacts {
            let window = msg.window.as_ref().map(window_from_msg).transpose()?;
            self.allow_object_obstacle_contact(&msg.object, &msg.obstacle, window)
                .map_err(|e| ProjectError::Incompatible(e.to_string()))?;
        }
        self.set_sequences(project.sequences.iter().map(sequence_from_msg).collect());
        for sequence in &project.sequences {
            self.upsert_logic(crate::wire::logic_from_msg(sequence));
        }
        self.set_sensors(project.sensors.iter().map(sensor_from_msg).collect());
        self.set_devices(project.devices.iter().map(device_from_msg).collect());
        self.set_cameras(
            project
                .cameras
                .iter()
                .map(crate::wire::camera_from_msg)
                .collect(),
        );
        self.set_lidars(
            project
                .lidars
                .iter()
                .map(crate::wire::lidar_from_msg)
                .collect(),
        );
        // Mounts need their vehicles in place. Mounting parks the robot at
        // the vehicle's start station and, with a gait, stands it in its
        // stance; the file's own pose and joints then take precedence.
        for (i, robot_msg) in project.robots.iter().enumerate() {
            let Some(mount) = &robot_msg.mount else {
                continue;
            };
            let name = self.robots()[i].name.clone();
            let gait = mount
                .gait
                .as_ref()
                .map(gait_from_msg)
                .transpose()
                .map_err(|m| ProjectError::Incompatible(format!("robot `{name}` gait: {m}")))?;
            let offset = Some((&mount.offset).into());
            // Legs, wheels, or both (a wheel-legged machine): the file's
            // offset is taken as saved, so the mount is not re-derived
            // from whatever posture the robot loads in.
            self.mount_robot_with_gear(
                i,
                &mount.device,
                offset,
                gait,
                mount.drive.as_ref().map(wheel_drive_from_msg),
            )
            .map_err(|e| ProjectError::Incompatible(format!("robot `{name}` mount: {e}")))?;
            if let Some(reference) = &mount.reference {
                self.set_mount_reference(i, reference.clone())
                    .map_err(|e| {
                        ProjectError::Incompatible(format!("robot `{name}` mount reference: {e}"))
                    })?;
            }
            if !mount.spin.is_empty() {
                self.set_mount_spin(i, mount.spin.clone())
                    .map_err(|e| ProjectError::Incompatible(format!("robot `{name}` spin: {e}")))?;
            }
            self.set_robot_base_pose_for(i, (&robot_msg.base_pose).into());
            self.set_joint_positions_for(i, robot_msg.joint_positions.clone())
                .map_err(|e| ProjectError::Scene(e.to_string()))?;
        }
        for (i, robot_msg) in project.robots.iter().enumerate() {
            for m in &robot_msg.link_materials {
                let name = self.robots()[i].name.clone();
                self.set_link_material(i, &m.link, Some(m.friction), Some(m.restitution))
                    .map_err(|e| {
                        ProjectError::Incompatible(format!("robot `{name}` link material: {e}"))
                    })?;
            }
            if let Some(drive) = &robot_msg.gripper_drive {
                let name = self.robots()[i].name.clone();
                let joints = (!drive.joints.is_empty()).then_some(drive.joints.as_slice());
                self.set_gripper_drive(
                    i,
                    joints,
                    drive.max_force,
                    drive.stiffness,
                    drive.damping,
                    drive.finger_mass,
                )
                .map_err(|e| {
                    ProjectError::Incompatible(format!("robot `{name}` gripper drive: {e}"))
                })?;
            }
            if let Some(d) = &robot_msg.dynamics {
                let name = self.robots()[i].name.clone();
                self.set_robot_dynamics_with(
                    i,
                    true,
                    d.max_force,
                    d.damping,
                    d.mass_floor,
                    d.armature,
                    d.floating,
                )
                .map_err(|e| ProjectError::Incompatible(format!("robot `{name}` dynamics: {e}")))?;
            }
        }
        self.set_scenarios(
            project
                .scenarios
                .iter()
                .map(crate::wire::scenario_from_msg)
                .collect(),
        );
        self.set_signals(
            project
                .signals
                .iter()
                .map(|s| crate::seq::SignalDef {
                    name: s.name.clone(),
                    initial: s.initial,
                })
                .collect(),
        );
        self.set_words(
            project
                .words
                .iter()
                .map(|w| crate::seq::WordDef {
                    name: w.name.clone(),
                    initial: w.initial,
                    integer: w.integer,
                })
                .collect(),
        );
        self.set_analogs(
            project
                .analogs
                .iter()
                .map(crate::wire::analog_from_msg)
                .collect(),
        );
        self.set_frames(
            project
                .frames
                .iter()
                .map(|f| crate::Frame {
                    name: f.name.clone(),
                    pose: (&f.pose).into(),
                })
                .collect(),
        );
        self.set_scenery_joints(
            project
                .scenery_joints
                .iter()
                .map(crate::wire::scenery_joint_from_msg)
                .collect(),
        );
        self.set_weld_flashes(
            project
                .flashes
                .iter()
                .map(|f| crate::seq::WeldFlash {
                    name: f.name.clone(),
                    signal: f.signal.clone(),
                    robot: f.robot.clone(),
                    kind: crate::wire::flash_kind_from_msg(f.kind),
                    spin_link: f.spin_link.clone(),
                    cone: f
                        .cone
                        .map(|[length, radius]| crate::seq::SprayCone { length, radius }),
                    obstacle: f.obstacle.clone(),
                    color: f.color,
                })
                .collect(),
        );
        for g in &project.grasps {
            let robot = self.robot_index(&g.robot).ok_or_else(|| {
                ProjectError::Incompatible(format!(
                    "grasp on `{}`: unknown robot `{}`",
                    g.signal, g.robot
                ))
            })?;
            let parts = (!g.parts.is_empty()).then_some(g.parts.as_slice());
            self.bind_grasp(
                &g.signal,
                robot,
                g.link.as_deref(),
                g.group.as_deref(),
                parts,
                g.reach_m,
                g.touch_links.as_deref(),
            )
            .map_err(|e| ProjectError::Incompatible(format!("grasp on `{}`: {e}", g.signal)))?;
        }
        self.set_io_map(project.io.clone())
            .map_err(|e| ProjectError::Incompatible(format!("I/O map: {e}")))?;
        // Parts last: they pin to everything above by name.
        self.set_parts(project.parts.clone())
            .map_err(|e| ProjectError::Incompatible(format!("parts: {e}")))?;
        self.set_connection_plan(project.connection_plan.clone())
            .map_err(ProjectError::Incompatible)?;
        self.set_routing_plan(project.routing.clone())
            .map_err(|e| ProjectError::Incompatible(format!("routing: {e}")))?;
        Ok(())
    }
}

// ------------------------------------------------------------- codegen

/// A gait as the `bt.Gait(...)` call that rebuilds it.
fn py_gait(gait: &GaitMsg) -> String {
    let legs: Vec<String> = gait
        .legs
        .iter()
        .map(|l| format!("{:?}: ({:?}, {:?})", l.name, l.foot, l.contact))
        .collect();
    let stance: Vec<String> = gait
        .stance
        .iter()
        .map(|(j, v)| format!("{j:?}: {v}"))
        .collect();
    let mut call = format!(
        "bt.Gait(legs={{{}}}, stance={{{}}}, period={}, lift={}, max_stride={}, foot_radius={}",
        legs.join(", "),
        stance.join(", "),
        gait.period,
        gait.lift,
        gait.max_stride,
        gait.foot_radius
    );
    match &gait.pattern {
        GaitPatternMsg::Walk => call.push_str(", pattern=\"walk\""),
        GaitPatternMsg::Trot => call.push_str(", pattern=\"trot\""),
        GaitPatternMsg::Biped => call.push_str(", pattern=\"biped\""),
        GaitPatternMsg::Custom { duty, phases } => call.push_str(&format!(
            ", pattern=\"custom\", duty={duty}, phases={}",
            py_list(phases)
        )),
    }
    if !gait.arm_swing.is_empty() {
        let swing: Vec<String> = gait
            .arm_swing
            .iter()
            .map(|(j, a)| format!("{j:?}: {a}"))
            .collect();
        call.push_str(&format!(", arm_swing={{{}}}", swing.join(", ")));
    }
    if gait.bob != 0.0 || gait.lateral != 0.0 {
        call.push_str(&format!(", bob={}, lateral={}", gait.bob, gait.lateral));
    }
    if let Some(body) = &gait.body_link {
        call.push_str(&format!(", body_link={body:?}"));
    }
    if let Some(step) = gait.max_step {
        call.push_str(&format!(", max_step={step}"));
    }
    if let Some(speed) = gait.speed {
        call.push_str(&format!(", speed={speed:?}"));
    }
    if let Some(turn) = gait.turn_speed {
        call.push_str(&format!(", turn_speed={turn:?}"));
    }
    if let Some(margin) = gait.foothold {
        call.push_str(&format!(", foothold={margin:?}"));
    }
    call.push(')');
    call
}

fn py_wheels(drive: &WheelDriveMsg) -> String {
    let wheels: Vec<String> = drive
        .wheels
        .iter()
        .map(|w| {
            if w.lateral_ratio == 0.0 {
                format!("{:?}: {:?}", w.joint, w.radius)
            } else {
                format!("{:?}: ({:?}, {:?})", w.joint, w.radius, w.lateral_ratio)
            }
        })
        .collect();
    let mut call = format!("bt.Wheels({{{}}}", wheels.join(", "));
    let steer: Vec<String> = drive
        .wheels
        .iter()
        .filter_map(|w| w.steer.as_ref().map(|s| format!("{:?}: {s:?}", w.joint)))
        .collect();
    if !steer.is_empty() {
        call.push_str(&format!(", steer={{{}}}", steer.join(", ")));
    }
    if let Some(frame) = &drive.base_frame {
        call.push_str(&format!(", base_frame={frame:?}"));
    }
    match drive.mode {
        LocomotionModeMsg::Auto => {}
        LocomotionModeMsg::Roll => call.push_str(", mode=\"roll\""),
        LocomotionModeMsg::Walk => call.push_str(", mode=\"walk\""),
    }
    if drive.max_step != 0.0 {
        call.push_str(&format!(", max_step={:?}", drive.max_step));
    }
    call.push(')');
    call
}

fn py_list(values: &[f64]) -> String {
    // Joint limits/contact endpoints must survive script replay. Six decimal
    // places can move a gripper away from its saved terminal contact (or round
    // a joint beyond its limit). Debug emits round-trippable float literals.
    let items: Vec<String> = values.iter().map(|v| format!("{v:?}")).collect();
    format!("[{}]", items.join(", "))
}

fn py_tuple(values: &[f64]) -> String {
    // Poses must preserve catalog-frame comparisons and replayed motion
    // just as joint vectors do; decimal rounding changes their evidence.
    let items: Vec<String> = values.iter().map(|v| format!("{v:?}")).collect();
    format!("({})", items.join(", "))
}

/// Whether a quaternion (x, y, z, w) turns nothing.
fn is_identity_rotation(q: &[f64; 4]) -> bool {
    q[0].abs() < 1e-12
        && q[1].abs() < 1e-12
        && q[2].abs() < 1e-12
        && (q[3].abs() - 1.0).abs() < 1e-12
}

fn is_identity_pose(pose: &PoseMsg) -> bool {
    pose.position.iter().all(|v| v.abs() < 1e-12)
        && (pose.quaternion[3] - 1.0).abs() < 1e-12
        && pose.quaternion[..3].iter().all(|v| v.abs() < 1e-12)
}

/// The `, robot="…"` kwarg selecting robot `i` — empty for single-robot
/// projects, where the implicit default keeps the script identical to the
/// pre-multi-robot output.
/// `, group="left"` for an action addressed to one arm, else nothing.
fn group_kwarg(group: &Option<String>) -> String {
    match group {
        Some(name) => format!(", group={name:?}"),
        None => String::new(),
    }
}

fn robot_kwarg(project: &ProjectFile, i: usize) -> String {
    // A hand-edited file can carry robot-addressed entries with no robots
    // left; the generator degrades to the implicit form rather than panic.
    if project.robots.len() <= 1 {
        return String::new();
    }
    match &project.robots[i].name {
        Some(name) => format!(", robot={name:?}"),
        // Multi-robot projects written by botrail always carry names; a
        // hand-edited file without them cannot be addressed reliably.
        None => String::new(),
    }
}

/// `robot_kwarg` looked up by stored instance name (attachment/motion
/// references), falling back to the first robot.
fn robot_kwarg_for_name(project: &ProjectFile, name: &Option<String>) -> String {
    let index = name
        .as_ref()
        .and_then(|n| {
            project
                .robots
                .iter()
                .position(|r| r.name.as_ref() == Some(n))
        })
        .unwrap_or(0);
    robot_kwarg(project, index)
}

/// Emits Python that builds `source` into the variable `var`; embedded URDF
/// text goes into an `r'''...'''` constant named `konst`. Composites emit
/// their parts first (`{var}_tool`, `{konst}_TOOL`), then the attach call.
fn emit_robot_build(
    out: &mut String,
    source: &RobotSourceMsg,
    var: &str,
    konst: &str,
    embed_catalog: bool,
) {
    match source {
        RobotSourceMsg::Urdf { xml } => {
            // Triple-quote guard: a URDF containing ''' would break the literal.
            let urdf = xml.replace("'''", "'\\''\\''\\'");
            out.push_str(&format!("{konst} = r'''{urdf}'''\n\n"));
            out.push_str(&format!("{var} = bt.Robot.from_urdf_string({konst})\n"));
        }
        RobotSourceMsg::Usd {
            path,
            articulation_root,
        } => {
            out.push_str(&format!(
                "{var} = bt.Robot.from_usd({path:?}, articulation_root={articulation_root:?})\n"
            ));
        }
        RobotSourceMsg::Catalog {
            id,
            revision,
            inner,
            mounting,
            order,
            kit,
            compatibility,
            electrical,
            sources,
            ..
        } => {
            if embed_catalog
                || revision.starts_with("local-sha256:")
                || kit.is_some()
                || *compatibility != botrail_model::compatibility::Compatibility::default()
                || electrical.is_some()
            {
                // Replay the captured source and declarations without Hub access.
                // After project load, file paths refer to the extracted bundle.
                let json = serde_json::to_string(source).expect("catalog source");
                let literal = serde_json::to_string(&json).expect("source literal");
                out.push_str(&format!("{var} = bt.Robot._from_source_json({literal})\n"));
                return;
            }
            // Deterministic re-fetch: the pinned revision makes this the
            // same bytes the project was authored from.
            let format = if matches!(inner.as_ref(), RobotSourceMsg::Usd { .. }) {
                ", format=\"usd\""
            } else {
                ""
            };
            out.push_str(&format!(
                "{var} = bt.Robot.from_catalog({id:?}, revision={revision:?}{format})\n"
            ));
            let snapshot = serde_json::to_string(&(mounting, order, sources))
                .expect("catalog mounting snapshot");
            // JSON string escaping is also a valid Python string literal;
            // Rust Debug can emit \u{...}, which Python cannot parse.
            let literal = serde_json::to_string(&snapshot).expect("snapshot literal");
            out.push_str(&format!(
                "{var} = {var}._with_catalog_mounting_json({literal})\n"
            ));
        }
        RobotSourceMsg::Composite {
            base,
            tool,
            flange,
            mount,
            offset,
            tcp,
            prefix,
            role,
            group,
        } => {
            emit_robot_build(out, base, var, konst, embed_catalog);
            let tool_var = format!("{var}_tool");
            emit_robot_build(
                out,
                tool,
                &tool_var,
                &format!("{konst}_TOOL"),
                embed_catalog,
            );
            let mut kwargs = String::new();
            if !is_identity_pose(offset) {
                kwargs.push_str(&format!(
                    ", offset_position={}, offset_quaternion={}",
                    py_tuple(&offset.position),
                    py_tuple(&offset.quaternion)
                ));
            }
            match role {
                MountRoleMsg::Tool => {
                    if let Some(tcp) = tcp {
                        kwargs.push_str(&format!(", tcp={tcp:?}"));
                    }
                    if let Some(prefix) = prefix {
                        kwargs.push_str(&format!(", prefix={prefix:?}"));
                    }
                    if let Some(group) = group {
                        kwargs.push_str(&format!(", group={group:?}"));
                    }
                    out.push_str(&format!(
                        "{var} = {var}.attach_tool({tool_var}, flange={flange:?}, mount={mount:?}{kwargs})\n"
                    ));
                }
                MountRoleMsg::Arm => {
                    if let Some(prefix) = prefix {
                        kwargs.push_str(&format!(", prefix={prefix:?}"));
                    }
                    if let Some(group) = group {
                        kwargs.push_str(&format!(", group={group:?}"));
                    }
                    out.push_str(&format!(
                        "{var} = {var}.mount({tool_var}, at={flange:?}{kwargs})\n"
                    ));
                }
            }
        }
    }
}

/// Generates a standalone Python script that rebuilds the project with the
/// botrail API. The robot sources are embedded so the script is
/// self-contained.
pub fn generate_python(project: &ProjectFile) -> String {
    generate_python_impl(project, false)
}

/// Rebuild catalog models from their captured sources without Hub access.
/// Mesh and USD paths still need to exist; load a portable project first to
/// resolve them from its bundled assets.
pub fn generate_python_embedded(project: &ProjectFile) -> String {
    generate_python_impl(project, true)
}

fn generate_python_impl(project: &ProjectFile, embed_catalog: bool) -> String {
    let mut out = String::new();
    out.push_str("\"\"\"Generated by botrail studio — rebuilds the saved project.\"\"\"\n\n");
    if project.applicators.is_empty()
        && project.io.nodes.is_empty()
        && project.connection_plan.is_empty()
        && project.routing.is_empty()
        && project.parts.iter().all(|p| p.generator.is_none())
    {
        out.push_str("import botrail as bt\n\n");
    } else {
        // Applicators, I/O node channel lists and the arguments a
        // generator recorded are emitted as JSON literals (see below).
        out.push_str("import json\n\nimport botrail as bt\n\n");
    }
    for (i, robot_msg) in project.robots.iter().enumerate() {
        let var = if i == 0 {
            "robot".to_string()
        } else {
            format!("robot_{}", i + 1)
        };
        let konst = if i == 0 {
            "URDF".to_string()
        } else {
            format!("URDF_{}", i + 1)
        };
        emit_robot_build(&mut out, &robot_msg.source, &var, &konst, embed_catalog);
        for g in &robot_msg.groups {
            let joints: Vec<String> = g.joints.iter().map(|j| format!("{j:?}")).collect();
            let flange = match &g.flange {
                Some(f) => format!(", flange={f:?}"),
                None => String::new(),
            };
            out.push_str(&format!(
                "{var} = {var}.define_group({:?}, tip={:?}, joints=[{}]{flange})\n",
                g.name,
                g.tip,
                joints.join(", ")
            ));
        }
        if !robot_msg.allowed_collisions.is_empty() {
            let pairs: Vec<String> = robot_msg
                .allowed_collisions
                .iter()
                .map(|(a, b)| format!("({a:?}, {b:?})"))
                .collect();
            out.push_str(&format!(
                "{var} = {var}.allow_collisions([{}])\n",
                pairs.join(", ")
            ));
        }
        let mut kwargs = String::new();
        // The instance name is always spelled out: a renamed robot is
        // referred to by that name everywhere after this line — its part,
        // its tools' rows (`arm/tool`), zones watching it, I/O nodes — and
        // a script that let the model's own name stand in would break at
        // the first of them.
        if let Some(name) = &robot_msg.name {
            kwargs.push_str(&format!(", name={name:?}"));
        }
        if !is_identity_pose(&robot_msg.base_pose) {
            kwargs.push_str(&format!(
                ", base_position={}, base_quaternion={}",
                py_tuple(&robot_msg.base_pose.position),
                py_tuple(&robot_msg.base_pose.quaternion)
            ));
        }
        if i == 0 {
            out.push_str(&format!("scene = bt.Scene({var}{kwargs})\n"));
        } else {
            out.push_str(&format!("scene.add_robot({var}{kwargs})\n"));
        }
        // A camera the model declares is mounted by the line above; one the
        // scene no longer has was removed on purpose, and the script has
        // to say so or it comes back.
        for camera in &robot_msg.declared_cameras {
            if !project.cameras.iter().any(|c| &c.name == camera) {
                out.push_str(&format!("scene.remove_camera({camera:?})\n"));
            }
        }
    }
    if project.robots.is_empty() {
        // A cell of devices and obstacles alone — the scene opens empty.
        out.push_str("scene = bt.Scene()\n");
    }

    for o in &project.obstacles {
        let pos = py_tuple(&o.pose.position);
        let quat = py_tuple(&o.pose.quaternion);
        match &o.geometry {
            GeometryMsg::Box { size } => out.push_str(&format!(
                "scene.add_box({:?}, size={}, position={}, quaternion={})\n",
                o.name,
                py_tuple(size),
                pos,
                quat
            )),
            GeometryMsg::Sphere { radius } => out.push_str(&format!(
                "scene.add_sphere({:?}, radius={radius}, position={pos}, quaternion={quat})\n",
                o.name
            )),
            GeometryMsg::Cylinder { radius, length } => out.push_str(&format!(
                "scene.add_cylinder({:?}, radius={radius}, length={length}, position={pos}, quaternion={quat})\n",
                o.name
            )),
            GeometryMsg::Mesh { url, scale, .. } => out.push_str(&format!(
                "scene.add_mesh({:?}, path={url:?}, position={pos}, scale={}, quaternion={quat})\n",
                o.name,
                py_tuple(scale)
            )),
        }
        // Switches and appearance are part of the scene, so a rebuild has
        // to carry them: a script that comes back in bare grey, with every
        // collision proxy on show, has not rebuilt the cell.
        if !o.enabled {
            out.push_str(&format!(
                "scene.set_obstacle_enabled({:?}, False)\n",
                o.name
            ));
        }
        if !o.visible {
            out.push_str(&format!(
                "scene.set_obstacle_visible({:?}, False)\n",
                o.name
            ));
        }
        if o.walkable {
            out.push_str(&format!(
                "scene.set_obstacle_walkable({:?}, True)\n",
                o.name
            ));
        }
        if o.stopper {
            out.push_str(&format!("scene.set_obstacle_stopper({:?}, True)\n", o.name));
        }
        if let Some([r, g, b]) = o.color {
            out.push_str(&format!(
                "scene.set_obstacle_color({:?}, ({r}, {g}, {b}))\n",
                o.name
            ));
        }
        if let Some(m) = &o.material {
            let alpha = m
                .opacity
                .map(|v| format!(", opacity={v}"))
                .unwrap_or_default();
            let finish = m
                .finish
                .as_deref()
                .map(|f| format!(", finish={f:?}"))
                .unwrap_or_default();
            out.push_str(&format!(
                "scene.set_obstacle_material({:?}, metalness={}, roughness={}{alpha}{finish})\n",
                o.name, m.metalness, m.roughness
            ));
        }
        if let Some(v) = &o.visual_asset {
            out.push_str(&format!(
                "scene.set_obstacle_visual_asset({:?}, {:?}, {:?}, {}, color_override={})\n",
                o.name,
                v.url,
                v.prim_path,
                py_tuple(&v.transform),
                if v.color_override { "True" } else { "False" }
            ));
        }
    }
    for frame in &project.frames {
        out.push_str(&format!(
            "scene.add_frame({:?}, position={}, quaternion={})\n",
            frame.name,
            py_tuple(&frame.pose.position),
            py_tuple(&frame.pose.quaternion)
        ));
    }
    // Doors and drawers, after the obstacles they move: `add_hinge` and
    // `add_slide` take the axis in the world as the scene stands, so the
    // saved one (in its base's frame) is carried there by the base's pose.
    for joint in &project.scenery_joints {
        let frame: Isometry3<f64> = joint
            .base
            .as_deref()
            .and_then(|base| project.obstacles.iter().find(|o| o.name == base))
            .map(|base| (&base.pose).into())
            .unwrap_or_else(Isometry3::identity);
        let origin = frame * nalgebra::Point3::from(joint.origin);
        let axis = frame * nalgebra::Vector3::from(joint.axis);
        let base = joint
            .base
            .as_deref()
            .map(|base| format!(", base={base:?}"))
            .unwrap_or_default();
        let call = match joint.kind {
            crate::wire::SceneryJointKindMsg::Hinge => "add_hinge",
            crate::wire::SceneryJointKindMsg::Slide => "add_slide",
        };
        out.push_str(&format!(
            "scene.{call}({:?}, {}, origin={}, axis={}, range={}, position={:?}{base})\n",
            joint.name,
            py_str_list(&joint.objects),
            py_tuple(&[origin.x, origin.y, origin.z]),
            py_tuple(&[axis.x, axis.y, axis.z]),
            py_tuple(&joint.range),
            joint.position,
        ));
    }
    for (i, robot_msg) in project.robots.iter().enumerate() {
        out.push_str(&format!(
            "scene.set_joint_positions({}{})\n",
            py_list(&robot_msg.joint_positions),
            robot_kwarg(project, i)
        ));
    }
    // Attach after obstacles and joints so the captured grasp matches the
    // saved relative pose.
    for o in &project.obstacles {
        if let Some(att) = &o.attached_to {
            let touch: Vec<String> = att.touch_links.iter().map(|l| format!("{l:?}")).collect();
            out.push_str(&format!(
                "scene.attach({:?}, link={:?}, touch_links=[{}]{})\n",
                o.name,
                att.link,
                touch.join(", "),
                robot_kwarg_for_name(project, &att.robot)
            ));
        }
    }

    for motion in &project.motions {
        out.push('\n');
        for segment in &motion.segments {
            let kind = match segment.kind {
                SegmentKindMsg::Joint => "joint",
                SegmentKindMsg::CartesianLine => "cartesian_line",
            };
            let mut extras = String::new();
            for constraint in &segment.constraints {
                match constraint {
                    ConstraintMsg::OrientationCone {
                        axis_local,
                        axis_world,
                        angle,
                    } => extras.push_str(&format!(
                        ", orientation_cone=({}, {}, {angle})",
                        py_tuple(axis_local),
                        py_tuple(axis_world)
                    )),
                    ConstraintMsg::PositionBox { min, max } => extras.push_str(&format!(
                        ", position_box=({}, {})",
                        py_tuple(min),
                        py_tuple(max)
                    )),
                }
            }
            if let Some(group) = &motion.group {
                extras.push_str(&format!(", group={group:?}"));
            }
            out.push_str(&format!(
                "scene.add_segment({:?}, goal={}, kind={:?}{}{})\n",
                motion.name,
                py_list(&segment.goal_positions),
                kind,
                extras,
                robot_kwarg_for_name(project, &motion.robot)
            ));
        }
    }

    for device in &project.devices {
        match &device.kind {
            crate::wire::DeviceKindMsg::Conveyor {
                zone_pose,
                zone_size,
                velocity,
                running,
                encoder,
            } => out.push_str(&format!(
                "scene.add_conveyor({:?}, zone_position={}, zone_size={}, velocity={}, zone_quaternion={}, running={}{})\n",
                device.name,
                py_tuple(&zone_pose.position),
                py_tuple(zone_size),
                py_tuple(velocity),
                py_tuple(&zone_pose.quaternion),
                if *running { "True" } else { "False" },
                if *encoder { ", encoder=True" } else { "" },
            )),
            crate::wire::DeviceKindMsg::LinearAxis {
                objects,
                axis,
                speed,
                position,
                range,
                stops,
                coils,
                encoder,
                tray,
            } => {
                let items: Vec<String> = objects.iter().map(|n| format!("{n:?}")).collect();
                let tray = match tray {
                    Some(t) => format!(
                        ", tray_position={}, tray_size={}",
                        py_tuple(&t.pose.position),
                        py_tuple(&t.size)
                    ),
                    None => String::new(),
                };
                let stops = if stops.is_empty() {
                    String::new()
                } else {
                    let entries: Vec<String> =
                        stops.iter().map(|s| format!("{:?}: {}", s.name, s.at)).collect();
                    format!(", stops={{{}}}", entries.join(", "))
                };
                let coils = if coils.is_empty() {
                    String::new()
                } else {
                    let entries: Vec<String> = coils
                        .iter()
                        .map(|c| format!("{:?}: {:?}", c.coil, c.stop))
                        .collect();
                    format!(", coils={{{}}}", entries.join(", "))
                };
                let encoder = if *encoder { ", encoder=True" } else { "" };
                out.push_str(&format!(
                    "scene.add_linear_axis({:?}, objects=[{}], axis={}, speed={speed}, range={}, position={position}{stops}{coils}{encoder}{tray})\n",
                    device.name,
                    items.join(", "),
                    py_tuple(axis),
                    py_tuple(range),
                ));
            }
            crate::wire::DeviceKindMsg::Source {
                pool,
                park,
                pitch,
                pose,
                interval,
                running,
            } => {
                let items: Vec<String> = pool.iter().map(|n| format!("{n:?}")).collect();
                // How a carrier stands on the line and in the magazine,
                // where that is not upright.
                let mut turned = String::new();
                if !is_identity_rotation(&pose.quaternion) {
                    turned.push_str(&format!(", quaternion={}", py_tuple(&pose.quaternion)));
                }
                if !is_identity_rotation(&park.quaternion) {
                    turned.push_str(&format!(", park_quaternion={}", py_tuple(&park.quaternion)));
                }
                out.push_str(&format!(
                    "scene.add_source({:?}, pool=[{}], park={}, pitch={}, position={}, interval={interval}, running={}{turned})\n",
                    device.name,
                    items.join(", "),
                    py_tuple(&park.position),
                    py_tuple(pitch),
                    py_tuple(&pose.position),
                    if *running { "True" } else { "False" },
                ));
            }
            crate::wire::DeviceKindMsg::Sink {
                zone_pose,
                zone_size,
                source,
            } => out.push_str(&format!(
                "scene.add_sink({:?}, zone_position={}, zone_size={}, source={source:?})\n",
                device.name,
                py_tuple(&zone_pose.position),
                py_tuple(zone_size),
            )),
            crate::wire::DeviceKindMsg::Vehicle {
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
            } => {
                let waypoints: Vec<String> = path
                    .waypoints
                    .iter()
                    .map(|p| {
                        // A level waypoint round-trips in the 2-tuple form
                        // the author wrote.
                        if p[2].abs() < 1e-12 {
                            format!("({}, {})", p[0], p[1])
                        } else {
                            format!("({}, {}, {})", p[0], p[1], p[2])
                        }
                    })
                    .collect();
                let stations: Vec<String> = path
                    .stations
                    .iter()
                    .map(|s| format!("{:?}: {}", s.name, s.index))
                    .collect();
                let body_items: Vec<String> = body.iter().map(|n| format!("{n:?}")).collect();
                let deck = match tray {
                    Some(t) => format!(
                        ", tray_position={}, tray_size={}",
                        py_tuple(&t.pose.position),
                        py_tuple(&t.size)
                    ),
                    None => String::new(),
                };
                let mut extras = String::new();
                if path.ring {
                    extras.push_str(", ring=True");
                }
                if *allow_reverse {
                    extras.push_str(", allow_reverse=True");
                }
                if let Some(g) = max_grade {
                    extras.push_str(&format!(", max_grade={g}"));
                }
                if let Some(v) = reverse_speed {
                    extras.push_str(&format!(", reverse_speed={v}"));
                }
                if matches!(prefer, Some(crate::wire::GearMsg::Reverse)) {
                    extras.push_str(", prefer=\"reverse\"");
                }
                let arrivals: Vec<String> = path
                    .stations
                    .iter()
                    .filter_map(|s| {
                        s.arrive.map(|g| {
                            let gear = match g {
                                crate::wire::GearMsg::Forward => "forward",
                                crate::wire::GearMsg::Reverse => "reverse",
                            };
                            format!("{:?}: {gear:?}", s.name)
                        })
                    })
                    .collect();
                if !arrivals.is_empty() {
                    extras.push_str(&format!(", arrive={{{}}}", arrivals.join(", ")));
                }
                if *holonomic {
                    extras.push_str(", drive=\"holonomic\"");
                }
                if let Some(r) = turn_radius {
                    extras.push_str(&format!(", drive=\"steered\", turn_radius={r}"));
                }
                if let Some(a) = aerial {
                    extras.push_str(&format!(
                        ", drive=\"aerial\", climb_speed={}, descent_speed={}",
                        a.climb_speed, a.descent_speed
                    ));
                    if let Some(psi) = a.fixed_yaw {
                        extras.push_str(&format!(", fixed_yaw={psi}"));
                    }
                }
                // A formation is the same call plus its crew: slots are
                // planar by construction, (x, y, yaw) in its frame.
                let (call, crew) = if members.is_empty() {
                    ("add_vehicle", String::new())
                } else {
                    let slots: Vec<String> = members
                        .iter()
                        .map(|m| {
                            let slot: Isometry3<f64> = (&m.slot).into();
                            let yaw = slot.rotation.euler_angles().2;
                            let p = &m.slot.position;
                            format!("{:?}: {}", m.vehicle, py_tuple(&[p[0], p[1], yaw]))
                        })
                        .collect();
                    ("add_formation", format!(", members={{{}}}", slots.join(", ")))
                };
                out.push_str(&format!(
                    "scene.{call}({:?}{crew}, body=[{}], path=[{}], stations={{{}}}, \
                     speed={speed}, turn_speed={turn_speed}, start={start:?}{extras}{deck})\n",
                    device.name,
                    body_items.join(", "),
                    waypoints.join(", "),
                    stations.join(", "),
                ));
                for wheel in wheels {
                    out.push_str(&format!(
                        "scene.set_vehicle_wheel({:?}, {:?}, radius={}, axis={}, pivot={}, lateral_ratio={})\n",
                        device.name, wheel.object, wheel.radius, py_tuple(&wheel.axis),
                        py_tuple(&wheel.pivot), wheel.lateral_ratio,
                    ));
                }
            }
            crate::wire::DeviceKindMsg::Lift {
                car,
                zone_pose,
                zone_size,
                axis,
                speed,
                stops,
                start,
            } => {
                let members: Vec<String> = car.iter().map(|n| format!("{n:?}")).collect();
                let stop_items: Vec<String> = stops
                    .iter()
                    .map(|s| format!("{:?}: {}", s.name, s.at))
                    .collect();
                // The stored zone sits at the reference position; the
                // authoring call gives it where the car stands at `start`.
                let start_at = stops
                    .iter()
                    .find(|s| &s.name == start)
                    .map(|s| s.at)
                    .unwrap_or(0.0);
                let zone_at_start = [
                    zone_pose.position[0] + axis[0] * start_at,
                    zone_pose.position[1] + axis[1] * start_at,
                    zone_pose.position[2] + axis[2] * start_at,
                ];
                let quat = if zone_pose.quaternion == [0.0, 0.0, 0.0, 1.0] {
                    String::new()
                } else {
                    format!(", zone_quaternion={}", py_tuple(&zone_pose.quaternion))
                };
                out.push_str(&format!(
                    "scene.add_lift({:?}, car=[{}], zone_position={}, zone_size={}, \
                     stops={{{}}}, speed={speed}, axis={}{quat}, start={start:?})\n",
                    device.name,
                    members.join(", "),
                    py_tuple(&zone_at_start),
                    py_tuple(zone_size),
                    stop_items.join(", "),
                    py_tuple(axis),
                ));
            }
        }
    }
    // Mounts after the vehicles they ride. A gait stands the robot in its
    // stance, so the saved joints are set again afterwards.
    for (i, robot_msg) in project.robots.iter().enumerate() {
        let Some(mount) = &robot_msg.mount else {
            continue;
        };
        let gait = match &mount.gait {
            Some(g) => format!(", gait={}", py_gait(g)),
            None => String::new(),
        };
        let spin = if mount.spin.is_empty() {
            String::new()
        } else {
            let items: Vec<String> = mount
                .spin
                .iter()
                .map(|(joint, rate)| format!("{joint:?}: {rate}"))
                .collect();
            format!(", spin={{{}}}", items.join(", "))
        };
        let wheels = match &mount.drive {
            Some(d) => format!(", wheels={}", py_wheels(d)),
            None => String::new(),
        };
        out.push_str(&format!(
            "scene.mount_robot({:?}, offset_position={}, offset_quaternion={}{}{gait}{spin}{wheels})\n",
            mount.device,
            py_tuple(&mount.offset.position),
            py_tuple(&mount.offset.quaternion),
            robot_kwarg(project, i)
        ));
        if let Some(reference) = &mount.reference {
            let json = serde_json::to_string(reference).expect("vehicle mount reference");
            let literal = serde_json::to_string(&json).expect("mount reference literal");
            out.push_str(&format!(
                "scene._set_mount_reference_json({literal}{})\n",
                robot_kwarg(project, i)
            ));
        }
        if mount.gait.is_some() {
            out.push_str(&format!(
                "scene.set_joint_positions({}{})\n",
                py_list(&robot_msg.joint_positions),
                robot_kwarg(project, i)
            ));
        }
    }
    for camera in &project.cameras {
        let mount = match &camera.mount {
            crate::wire::CameraMountMsg::World => String::new(),
            crate::wire::CameraMountMsg::Vehicle { device } => format!(", mount={device:?}"),
            crate::wire::CameraMountMsg::Link { robot, link } => {
                format!(", robot={robot:?}, link={link:?}")
            }
        };
        out.push_str(&format!(
            "scene.add_camera({:?}, position={}, quaternion={}, fov={}, resolution=({}, {}), near={}, far={}, body_visible={}{mount})\n",
            camera.name,
            py_tuple(&camera.pose.position),
            py_tuple(&camera.pose.quaternion),
            camera.fov_deg,
            camera.resolution[0],
            camera.resolution[1],
            camera.near,
            camera.far,
            if camera.body_visible { "True" } else { "False" },
        ));
    }
    for lidar in &project.lidars {
        let mount = match &lidar.mount {
            crate::wire::LidarMountMsg::World => String::new(),
            crate::wire::LidarMountMsg::Vehicle { device } => format!(", mount={device:?}"),
            crate::wire::LidarMountMsg::Link { robot, link } => {
                format!(", robot={robot:?}, link={link:?}")
            }
        };
        let rings = if lidar.channels > 1 {
            format!(", channels={}, vfov={}", lidar.channels, lidar.vfov_deg)
        } else {
            String::new()
        };
        out.push_str(&format!(
            "scene.add_lidar({:?}, position={}, quaternion={}, fov={}, range=({}, {}), resolution={}, body_visible={}{rings}{mount})\n",
            lidar.name,
            py_tuple(&lidar.pose.position),
            py_tuple(&lidar.pose.quaternion),
            lidar.fov_deg,
            lidar.range[0],
            lidar.range[1],
            lidar.resolution_deg,
            if lidar.body_visible { "True" } else { "False" },
        ));
    }
    // Sensors come after cameras and lidars: a vision or field sensor
    // names the optics it judges through, and the generated script must
    // run top to bottom.
    for sensor in &project.sensors {
        let mount = sensor
            .mount
            .as_ref()
            .map_or_else(String::new, |device| format!(", mount={device:?}"));
        let watch = match &sensor.watch {
            crate::wire::SensorWatchMsg::AllObjects => String::new(),
            crate::wire::SensorWatchMsg::Objects { names } => {
                let items: Vec<String> = names.iter().map(|n| format!("{n:?}")).collect();
                format!(", watch=[{}]", items.join(", "))
            }
            crate::wire::SensorWatchMsg::Robot => ", watch=[], watch_robot=True".to_string(),
            crate::wire::SensorWatchMsg::Robots { names } => {
                let items: Vec<String> = names.iter().map(|n| format!("{n:?}")).collect();
                format!(", watch=[], watch_robots=[{}]", items.join(", "))
            }
            crate::wire::SensorWatchMsg::Groups { groups } => {
                let items: Vec<String> = groups
                    .iter()
                    .map(|g| format!("({:?}, {:?})", g.robot, g.group))
                    .collect();
                format!(", watch=[], watch_groups=[{}]", items.join(", "))
            }
            crate::wire::SensorWatchMsg::All => ", watch_robot=True".to_string(),
        };
        let ids = sensor.ids.as_ref().map_or_else(String::new, |ids| {
            let entries: Vec<String> = ids
                .iter()
                .map(|e| format!("{:?}: {}", e.obstacle, e.id))
                .collect();
            format!(", ids={{{}}}", entries.join(", "))
        });
        match &sensor.kind {
            crate::wire::SensorKindMsg::Zone { pose, size } => out.push_str(&format!(
                "scene.add_zone_sensor({:?}, position={}, size={}, quaternion={}{watch}{mount}{ids})\n",
                sensor.name,
                py_tuple(&pose.position),
                py_tuple(size),
                py_tuple(&pose.quaternion),
            )),
            crate::wire::SensorKindMsg::Beam { from, to, radius } => out.push_str(&format!(
                "scene.add_beam_sensor({:?}, frm={}, to={}, radius={radius}{watch}{mount})\n",
                sensor.name,
                py_tuple(from),
                py_tuple(to),
            )),
            crate::wire::SensorKindMsg::Vision {
                camera,
                detect_range,
                occlusion,
            } => {
                let range = detect_range
                    .map(|[a, b]| format!(", detect_range=({a}, {b})"))
                    .unwrap_or_default();
                let occ = if *occlusion { "" } else { ", occlusion=False" };
                out.push_str(&format!(
                    "scene.add_vision_sensor({:?}, camera={camera:?}{range}{occ}{watch})\n",
                    sensor.name,
                ));
            }
            crate::wire::SensorKindMsg::Field {
                lidar,
                range,
                sector,
                shadowing,
            } => {
                let range = range.map(|r| format!(", range={r}")).unwrap_or_default();
                let sector = sector
                    .map(|[a, b]| format!(", sector=({a}, {b})"))
                    .unwrap_or_default();
                let shadow = if *shadowing { "" } else { ", shadowing=False" };
                out.push_str(&format!(
                    "scene.add_field_sensor({:?}, lidar={lidar:?}{range}{sector}{shadow}{watch})\n",
                    sensor.name,
                ));
            }
        }
    }
    for signal in &project.signals {
        out.push_str(&format!(
            "scene.define_signal({:?}, initial={})\n",
            signal.name,
            if signal.initial { "True" } else { "False" }
        ));
    }
    for flash in &project.flashes {
        match flash.kind {
            crate::wire::FlashKindMsg::Flash => out.push_str(&format!(
                "scene.add_weld_flash({:?}, signal={:?}, robot={:?})\n",
                flash.name, flash.signal, flash.robot
            )),
            crate::wire::FlashKindMsg::Trace => {
                let spin = match &flash.spin_link {
                    Some(link) => format!(", spin_link={link:?}"),
                    None => String::new(),
                };
                out.push_str(&format!(
                    "scene.add_cut_trace({:?}, signal={:?}, robot={:?}{spin})\n",
                    flash.name, flash.signal, flash.robot
                ));
            }
            crate::wire::FlashKindMsg::Spray => {
                let [length, radius] = flash.cone.unwrap_or([0.25, 0.08]);
                out.push_str(&format!(
                    "scene.add_spray_cone({:?}, signal={:?}, robot={:?}, length={length}, radius={radius})\n",
                    flash.name, flash.signal, flash.robot
                ));
            }
            crate::wire::FlashKindMsg::Spin => {
                let link = flash.spin_link.clone().unwrap_or_default();
                out.push_str(&format!(
                    "scene.add_spin({:?}, signal={:?}, robot={:?}, link={link:?})\n",
                    flash.name, flash.signal, flash.robot
                ));
            }
            crate::wire::FlashKindMsg::Lamp => {
                let obstacle = flash.obstacle.clone().unwrap_or_default();
                let [r, g, b] = flash.color.unwrap_or([1.0, 0.0, 0.0]);
                out.push_str(&format!(
                    "scene.add_lamp({:?}, signal={:?}, obstacle={obstacle:?}, color=({r}, {g}, {b}))\n",
                    flash.name, flash.signal
                ));
            }
        }
    }
    for g in &project.grasps {
        let quoted = |names: &[String]| {
            names
                .iter()
                .map(|n| format!("{n:?}"))
                .collect::<Vec<_>>()
                .join(", ")
        };
        let mut args = vec![format!("{:?}", g.signal), format!("robot={:?}", g.robot)];
        if !g.parts.is_empty() {
            args.push(format!("parts=[{}]", quoted(&g.parts)));
        }
        if let Some(reach) = g.reach_m {
            args.push(format!("reach_m={reach}"));
        }
        if let Some(link) = &g.link {
            args.push(format!("link={link:?}"));
        }
        if let Some(group) = &g.group {
            args.push(format!("group={group:?}"));
        }
        if let Some(touch) = &g.touch_links {
            args.push(format!("touch_links=[{}]", quoted(touch)));
        }
        out.push_str(&format!("scene.bind_grasp({})\n", args.join(", ")));
    }
    for a in &project.applicators {
        // The applicator as the dict `bt.paint.applicator` builds — the
        // JSON is that dict, so it round-trips as a literal.
        let json = serde_json::to_string(&a.applicator).unwrap_or_default();
        out.push_str(&format!(
            "scene.define_applicator({:?}, json.loads({json:?}))\n",
            a.name
        ));
    }
    for b in &project.brushes {
        let mut kwargs = format!("flow={}", b.flow);
        if b.lead != 0.0 {
            kwargs.push_str(&format!(", lead={}", b.lead));
        }
        if b.lag != 0.0 {
            kwargs.push_str(&format!(", lag={}", b.lag));
        }
        out.push_str(&format!(
            "scene.define_brush({:?}, applicator={:?}, {kwargs})\n",
            b.name, b.applicator
        ));
    }
    for tp in &project.toolpaths {
        out.push('\n');
        let frame_kwarg = match &tp.frame {
            Some(f) => format!("frame={f:?}"),
            None => String::new(),
        };
        out.push_str(&format!("_tp = bt.toolpath.builder({frame_kwarg})\n"));
        for m in &tp.moves {
            let (targets, feed, brush) = match m {
                crate::toolpath::ToolMoveMsg::Rapid { targets } => (targets, None, None),
                crate::toolpath::ToolMoveMsg::Feed {
                    feed,
                    targets,
                    brush,
                } => (targets, Some(*feed), brush.as_deref()),
            };
            if let Some(f) = feed {
                match brush {
                    Some(b) => out.push_str(&format!("_tp.feed({f}, brush={b:?})\n")),
                    None => out.push_str(&format!("_tp.feed({f})\n")),
                }
            }
            let call = if feed.is_some() {
                "line_to"
            } else {
                "rapid_to"
            };
            for t in targets {
                let mut extras = String::new();
                if t.tool_axis != [0.0, 0.0, 1.0] {
                    extras.push_str(&format!(", axis={}", py_tuple(&t.tool_axis)));
                }
                if let Some(s) = t.spin {
                    extras.push_str(&format!(", spin={s}"));
                }
                out.push_str(&format!("_tp.{call}({}{extras})\n", py_tuple(&t.position)));
            }
        }
        out.push_str(&format!("scene.add_toolpath({:?}, _tp.build())\n", tp.name));
    }
    for machine in &project.nc_machines {
        out.push('\n');
        let mut kwargs = format!(
            "axes=({:?}, {:?}, {:?}), max_feed={}, acceleration={}, junction_deviation={}, \
             tool_change_s={}",
            machine.axes[0],
            machine.axes[1],
            machine.axes[2],
            machine.max_feed,
            py_tuple(&machine.acceleration),
            machine.junction_deviation,
            machine.tool_change_s,
        );
        if let Some(rpm) = machine.spindle_max_rpm {
            kwargs.push_str(&format!(", spindle_max_rpm={rpm}"));
        }
        if let Some(changer) = &machine.changer {
            kwargs.push_str(&format!(
                ", changer=({:?}, {:?}, {})",
                changer.shuttle, changer.carousel, changer.pockets
            ));
        }
        out.push_str(&format!(
            "scene.define_nc_machine({:?}, {kwargs})\n",
            machine.robot
        ));
        for (name, xyz) in &machine.work_offsets {
            out.push_str(&format!(
                "scene.set_work_offset({:?}, {name:?}, {})\n",
                machine.robot,
                py_tuple(xyz)
            ));
        }
        for (number, tool) in &machine.tools {
            let diameter = match tool.diameter {
                Some(d) => format!(", diameter={d}"),
                None => String::new(),
            };
            // The tool's body goes as the JSON the table stores it in.
            let body = match &tool.body {
                Some(body) => format!(
                    ", body={:?}",
                    serde_json::to_string(body).expect("a tool body serializes")
                ),
                None => String::new(),
            };
            out.push_str(&format!(
                "scene.set_nc_tool({:?}, {number}, length={}{diameter}{body})\n",
                machine.robot, tool.length
            ));
        }
        for (code, what) in &machine.m_codes {
            out.push_str(&format!(
                "scene.set_nc_m_code({:?}, {code}, {what:?})\n",
                machine.robot
            ));
        }
    }
    for program in &project.nc_programs {
        out.push_str(&format!(
            "scene.add_nc_program({:?}, {:?})\n",
            program.name, program.text
        ));
    }
    for contact in &project.allowed_contacts {
        out.push_str(&format!(
            "scene.allow_link_obstacle_contact({:?}, {:?}{})\n",
            contact.link,
            contact.obstacle,
            robot_kwarg_for_name(project, &Some(contact.robot.clone()))
        ));
    }
    for contact in &project.allowed_object_contacts {
        let window = match &contact.window {
            Some(w) => format!(
                ", window=({}, {}, {}, {})",
                py_tuple(&w.point),
                py_tuple(&w.axis),
                w.radius,
                w.angle
            ),
            None => String::new(),
        };
        out.push_str(&format!(
            "scene.allow_object_obstacle_contact({:?}, {:?}{window})\n",
            contact.object, contact.obstacle
        ));
    }
    for scenario in &project.scenarios {
        let mut kwargs = String::new();
        if !scenario.signals.is_empty() {
            let entries: Vec<String> = scenario
                .signals
                .iter()
                .map(|s| format!("{:?}: {}", s.name, if s.value { "True" } else { "False" }))
                .collect();
            kwargs.push_str(&format!(", signals={{{}}}", entries.join(", ")));
        }
        if !scenario.obstacles.is_empty() {
            let entries: Vec<String> = scenario
                .obstacles
                .iter()
                .map(|o| {
                    format!(
                        "{:?}: ({}, {})",
                        o.name,
                        py_tuple(&o.pose.position),
                        py_tuple(&o.pose.quaternion)
                    )
                })
                .collect();
            kwargs.push_str(&format!(", obstacles={{{}}}", entries.join(", ")));
        }
        if !scenario.joints.is_empty() {
            let entries: Vec<String> = scenario
                .joints
                .iter()
                .map(|j| format!("{:?}: {}", j.robot, py_list(&j.positions)))
                .collect();
            kwargs.push_str(&format!(", joints={{{}}}", entries.join(", ")));
        }
        if !scenario.faults.is_empty() {
            let entries: Vec<String> = scenario
                .faults
                .iter()
                .map(|f| match f {
                    crate::wire::FaultMsg::Stuck { target, value } => {
                        format!(
                            "bt.io.stuck({:?}, {})",
                            target,
                            if *value { "True" } else { "False" }
                        )
                    }
                    crate::wire::FaultMsg::Open { target } => format!("bt.io.open({:?})", target),
                    crate::wire::FaultMsg::NodeDown { target } => {
                        format!("bt.io.node_down({:?})", target)
                    }
                })
                .collect();
            kwargs.push_str(&format!(", faults=[{}]", entries.join(", ")));
        }
        out.push_str(&format!(
            "scene.add_scenario({:?}{kwargs})\n",
            scenario.name
        ));
    }
    for word in &project.words {
        out.push_str(&format!(
            "scene.define_word({:?}, {}{})\n",
            word.name,
            py_number(word.initial),
            if word.integer { ", integer=True" } else { "" }
        ));
    }
    for analog in &project.analogs {
        out.push_str(&format!(
            "scene.add_analog({:?}, source={:?}, range=({}, {}), unit={:?}, raw=({}, {}){})\n",
            analog.name,
            analog.source,
            py_number(analog.range[0]),
            py_number(analog.range[1]),
            analog.unit,
            analog.raw[0],
            analog.raw[1],
            match &analog.place {
                Some(place) => format!(", place={place:?}"),
                None => String::new(),
            },
        ));
    }
    for sequence in &project.sequences {
        out.push('\n');
        out.push_str(&format!("sequence = scene.sequence({:?})\n", sequence.name));
        py_steps(&mut out, "sequence", &sequence.steps, 0);
        if let Some(logic) = &sequence.logic {
            py_logic(&mut out, "sequence", logic);
        }
    }
    py_io_map(&mut out, &project.io);
    py_parts(&mut out, &project.parts);
    if !project.connection_plan.is_empty() {
        let json =
            serde_json::to_string(&project.connection_plan).expect("validated connection plan");
        out.push_str(&format!(
            "\nbt.connections.restore(scene, json.loads({json:?}))\n"
        ));
    }
    if !project.routing.is_empty() {
        let json = serde_json::to_string(&project.routing).expect("validated routing plan");
        out.push_str(&format!(
            "\nbt.routing.restore(scene, json.loads({json:?}))\n"
        ));
    }

    // Motion-only projects retain their previews, after mounts and contact
    // allowances have been restored. Sequence goals can depend on a future
    // vehicle pose or attachment state: only plan them when that step runs.
    if project.sequences.is_empty() {
        for motion in &project.motions {
            out.push_str(&format!(
                "\ntrajectory = scene.plan_motion({:?})\n",
                motion.name
            ));
        }
    }
    out.push_str("\nbt.studio(scene)\n");
    out
}

/// Emits the part pinnings as `scene.set_part(...)` calls — after every
/// resident, since each pins to one by name. The kind is always spelled
/// out so the rebuild does not depend on name-space resolution. An item
/// names its parent; a generator's record goes back as it was recorded —
/// the script still lists the boxes it made, so nothing done to them
/// since is lost.
fn py_parts(out: &mut String, parts: &[crate::part::PartEntry]) {
    use crate::part::PartAttr;
    if parts.is_empty() {
        return;
    }
    out.push('\n');
    for entry in parts {
        let part = &entry.part;
        let mut kwargs = format!("kind={:?}", entry.kind.as_str());
        if let Some(parent) = &entry.parent {
            kwargs.push_str(&format!(", parent={parent:?}"));
        }
        if let Some(catalog) = &part.catalog {
            kwargs.push_str(&format!(", catalog={:?}", catalog.display()));
        }
        if let Some(v) = &part.manufacturer {
            kwargs.push_str(&format!(", manufacturer={v:?}"));
        }
        if let Some(v) = &part.model {
            kwargs.push_str(&format!(", model={v:?}"));
        }
        if let Some(v) = &part.category {
            kwargs.push_str(&format!(", category={v:?}"));
        }
        if let Some(v) = &part.description {
            kwargs.push_str(&format!(", description={v:?}"));
        }
        if part.qty != 1 {
            kwargs.push_str(&format!(", qty={}", part.qty));
        }
        for (key, value) in &part.attributes {
            let literal = match value {
                PartAttr::Number(n) => format!("{n}"),
                PartAttr::Text(t) => format!("{t:?}"),
            };
            // Attribute keys that are not identifiers go through the
            // `attributes=` dict; plain ones read as keywords.
            let is_ident = !key.is_empty()
                && key.chars().enumerate().all(|(i, c)| {
                    c == '_' || c.is_ascii_alphabetic() || (i > 0 && c.is_ascii_digit())
                });
            if is_ident && !PART_KEYWORDS.contains(&key.as_str()) {
                kwargs.push_str(&format!(", {key}={literal}"));
            } else {
                kwargs.push_str(&format!(", attributes={{{key:?}: {literal}}}"));
            }
        }
        if let Some(generator) = &entry.generator {
            let json = serde_json::to_string(&generator.args).expect("generator args serialize");
            kwargs.push_str(&format!(
                ", generator=({:?}, json.loads({json:?}))",
                generator.name
            ));
        }
        out.push_str(&format!("scene.set_part({:?}, {kwargs})\n", entry.target));
    }
}

/// Keyword names `set_part` reserves; an attribute spelled like one goes
/// through the `attributes=` dict instead.
const PART_KEYWORDS: &[&str] = &[
    "kind",
    "catalog",
    "manufacturer",
    "model",
    "category",
    "description",
    "qty",
    "attributes",
    "parent",
    "generator",
];

/// Emits the I/O map's assignment layer: nodes (channels as a JSON
/// literal — the dicts `bt.io` templates build), then bindings, then
/// declarations. Nodes first because a binding names its node.
fn py_io_map(out: &mut String, io: &crate::iomap::IoMap) {
    use crate::iomap::{IoDirection, IoNodeKind};
    if io.is_empty() {
        return;
    }
    out.push('\n');
    for node in &io.nodes {
        let mut kwargs = format!("kind={:?}", node.kind.as_str());
        match &node.kind {
            IoNodeKind::RobotController { robots } => {
                kwargs.push_str(&format!(", robots={}", py_str_list(robots)));
            }
            IoNodeKind::Other { label } => kwargs.push_str(&format!(", label={label:?}")),
            _ => {}
        }
        if !node.programs.is_empty() {
            kwargs.push_str(&format!(", programs={}", py_str_list(&node.programs)));
        }
        if let Some(uplink) = &node.uplink {
            match &uplink.bus {
                Some(bus) => kwargs.push_str(&format!(", uplink=({:?}, {:?})", uplink.parent, bus)),
                None => kwargs.push_str(&format!(", uplink={:?}", uplink.parent)),
            }
        }
        if !node.channels.is_empty() {
            let json = serde_json::to_string(&node.channels).unwrap_or_default();
            kwargs.push_str(&format!(", channels=json.loads({json:?})"));
        }
        if let Some(place) = &node.place {
            kwargs.push_str(&format!(", place={place:?}"));
        }
        if let Some(model) = &node.model {
            kwargs.push_str(&format!(", model={model:?}"));
        }
        if node.monitor {
            kwargs.push_str(", monitor=True");
        }
        out.push_str(&format!("scene.add_io_node({:?}, {kwargs})\n", node.name));
    }
    for b in &io.bindings {
        let method = match b.point.direction {
            IoDirection::Input => "bind_input",
            IoDirection::Output => "bind_output",
        };
        let mut kwargs = String::new();
        if let Some(tag) = &b.tag {
            kwargs.push_str(&format!(", tag={tag:?}"));
        }
        if let Some(field) = &b.field {
            kwargs.push_str(&format!(", field={field:?}"));
        }
        if b.invert {
            kwargs.push_str(", invert=True");
        }
        if let Some(contact) = b.contact {
            kwargs.push_str(&format!(
                ", contact={:?}",
                contact.as_str().to_ascii_lowercase()
            ));
        }
        if b.safety {
            kwargs.push_str(", safety=True");
        }
        if let Some(e) = &b.device {
            if let Some(v) = e.voltage {
                kwargs.push_str(&format!(", voltage={v}"));
            }
            if let Some(l) = e.logic {
                kwargs.push_str(&format!(", logic={:?}", l.as_str()));
            }
        }
        if let Some(note) = &b.note {
            kwargs.push_str(&format!(", note={note:?}"));
        }
        out.push_str(&format!(
            "scene.{method}({:?}, {:?}, {:?}{kwargs})\n",
            b.point.label(),
            b.node,
            b.channel
        ));
    }
    for d in &io.decls {
        let mut kwargs = String::new();
        if let Some(role) = d.role {
            kwargs.push_str(&format!(", role={:?}", role.as_str()));
        }
        if let Some(kind) = d.kind {
            kwargs.push_str(&format!(", kind={:?}", kind.as_str().to_ascii_lowercase()));
        }
        if d.safety {
            kwargs.push_str(", safety=True");
        }
        if let Some(pair) = &d.pair {
            kwargs.push_str(&format!(", pair={pair:?}"));
        }
        if let Some(note) = &d.note {
            kwargs.push_str(&format!(", note={note:?}"));
        }
        if let Some(host) = &d.host {
            kwargs.push_str(&format!(", host={host:?}"));
        }
        out.push_str(&format!("scene.declare_io({:?}{kwargs})\n", d.name));
    }
}

fn py_str_list(items: &[String]) -> String {
    let parts: Vec<String> = items.iter().map(|s| format!("{s:?}")).collect();
    format!("[{}]", parts.join(", "))
}

/// Emits `owner.step(...)` lines, recursing into branch arms with
/// depth-suffixed `sel`/`arm` variables (rebinding across sequential
/// branches at one depth is fine — each is finished before the next).
fn py_steps(out: &mut String, owner: &str, steps: &[crate::wire::StepMsg], depth: usize) {
    let suffix = |base: &str| {
        if depth == 0 {
            base.to_string()
        } else {
            format!("{base}{}", depth + 1)
        }
    };
    for step in steps {
        if step.select.is_empty() {
            let actions: Vec<String> = step.actions.iter().map(py_action).collect();
            out.push_str(&format!(
                "{owner}.step({:?}, actions=[{}], transition={})\n",
                step.name,
                actions.join(", "),
                py_condition(&step.transition)
            ));
        } else {
            let sel = suffix("sel");
            let arm = suffix("arm");
            out.push_str(&format!("{sel} = {owner}.select({:?})\n", step.name));
            for select_arm in &step.select {
                out.push_str(&format!(
                    "{arm} = {sel}.when({})\n",
                    py_condition(&select_arm.condition)
                ));
                py_steps(out, &arm, &select_arm.steps, depth + 1);
            }
        }
    }
}

/// A program's gates and rungs, in the authoring vocabulary.
fn py_logic(out: &mut String, owner: &str, logic: &crate::wire::LogicMsg) {
    use crate::wire::RungOutputMsg;
    let mut gates: Vec<String> = Vec::new();
    if let Some(c) = &logic.enable {
        gates.push(format!("enable={}", py_condition(c)));
    }
    if let Some(c) = &logic.reset {
        gates.push(format!("reset={}", py_condition(c)));
    }
    if logic.cycle {
        gates.push("cycle=True".to_string());
    }
    if !gates.is_empty() {
        out.push_str(&format!("{owner}.gates({})\n", gates.join(", ")));
    }
    if logic.plant {
        out.push_str(&format!("{owner}.plant()\n"));
    }
    for rung in &logic.rungs {
        let comment = if rung.comment.is_empty() {
            String::new()
        } else {
            format!(", comment={:?}", rung.comment)
        };
        out.push_str(&format!(
            "{owner}.rung({}{comment})",
            py_condition(&rung.condition)
        ));
        for output in &rung.outputs {
            out.push_str(&match output {
                RungOutputMsg::Coil { target } => format!(".coil({target:?})"),
                RungOutputMsg::Set { signal } => format!(".set({signal:?})"),
                RungOutputMsg::Reset { signal } => format!(".reset({signal:?})"),
                RungOutputMsg::Ton { signal, seconds } => format!(".ton({signal:?}, {seconds})"),
                RungOutputMsg::Ctu { signal, preset } => format!(".ctu({signal:?}, {preset})"),
                RungOutputMsg::Move { word, value } => {
                    format!(".move({word:?}, {})", py_word_expr(value))
                }
            });
        }
        out.push('\n');
    }
}

/// A number as Python writes it: whole values without a fraction.
fn py_number(x: f64) -> String {
    if x.fract() == 0.0 && x.abs() < 1e15 {
        format!("{}", x as i64)
    } else {
        format!("{x}")
    }
}

fn py_operand(operand: &crate::wire::OperandMsg) -> String {
    match operand {
        crate::wire::OperandMsg::Word(name) => format!("bt.seq.word({name:?})"),
        crate::wire::OperandMsg::Const(x) => py_number(*x),
    }
}

fn py_word_expr(value: &crate::wire::WordExprMsg) -> String {
    match (&value.op, &value.right) {
        (Some(op), Some(right)) => format!(
            "bt.seq.calc({}, {:?}, {})",
            py_operand(&value.left),
            serde_json::to_value(op)
                .ok()
                .and_then(|v| v.as_str().map(str::to_string))
                .unwrap_or_default(),
            py_operand(right)
        ),
        _ => py_operand(&value.left),
    }
}

fn py_action(action: &ActionMsg) -> String {
    // A `robot=` kwarg appears only when the action names one, so
    // single-robot scripts keep their pre-multi-robot output byte for byte.
    let robot_kwarg = |robot: &Option<String>| match robot {
        Some(name) => format!(", robot={name:?}"),
        None => String::new(),
    };
    match action {
        ActionMsg::StartMotion { motion } => format!("bt.seq.motion({motion:?})"),
        ActionMsg::StartToolpath { robot, toolpath } => {
            format!("bt.seq.toolpath({toolpath:?}{})", robot_kwarg(robot))
        }
        ActionMsg::RunProgram {
            robot,
            program,
            block,
        } => {
            format!(
                "bt.seq.run_program({:?}, {program:?}{})",
                robot.as_deref().unwrap_or_default(),
                block.map(|k| format!(", block={k}")).unwrap_or_default()
            )
        }
        ActionMsg::StartRamp {
            robot,
            targets,
            duration,
            check,
        } => {
            let entries: Vec<String> = targets
                .iter()
                .map(|t| format!("{:?}: {:?}", t.joint, t.value))
                .collect();
            format!(
                "bt.seq.ramp({{{}}}, duration={duration}{}{})",
                entries.join(", "),
                robot_kwarg(robot),
                if *check { ", check=True" } else { "" }
            )
        }
        ActionMsg::Attach {
            robot,
            object,
            link,
            touch_links,
            group,
        } => {
            let mut extras = String::new();
            if let Some(link) = link {
                extras.push_str(&format!(", link={link:?}"));
            }
            if let Some(touch) = touch_links {
                let names: Vec<String> = touch.iter().map(|t| format!("{t:?}")).collect();
                extras.push_str(&format!(", touch_links=[{}]", names.join(", ")));
            }
            extras.push_str(&robot_kwarg(robot));
            extras.push_str(&group_kwarg(group));
            format!("bt.seq.attach({object:?}{extras})")
        }
        ActionMsg::Policy {
            policy,
            robot,
            group,
            hz,
            max_duration,
        } => format!(
            "bt.seq.policy({policy:?}, hz={hz:?}, max_duration={max_duration:?}{}{})",
            robot_kwarg(robot),
            group_kwarg(group)
        ),
        ActionMsg::Detach { object } => format!("bt.seq.detach({object:?})"),
        ActionMsg::Track {
            robot,
            object,
            link,
            group,
        } => match link {
            Some(link) => format!(
                "bt.seq.track({object:?}, link={link:?}{}{})",
                robot_kwarg(robot),
                group_kwarg(group)
            ),
            None => format!(
                "bt.seq.track({object:?}{}{})",
                robot_kwarg(robot),
                group_kwarg(group)
            ),
        },
        ActionMsg::Untrack { robot, group } => {
            let mut kwargs = match robot {
                Some(name) => format!("robot={name:?}"),
                None => String::new(),
            };
            if let Some(group) = group {
                if !kwargs.is_empty() {
                    kwargs.push_str(", ");
                }
                kwargs.push_str(&format!("group={group:?}"));
            }
            format!("bt.seq.untrack({kwargs})")
        }
        ActionMsg::Set { signal, value } => format!(
            "bt.seq.set_signal({signal:?}, {})",
            if *value { "True" } else { "False" }
        ),
        ActionMsg::SetWord { word, value } => {
            format!("bt.seq.set_word({word:?}, {})", py_word_expr(value))
        }
        ActionMsg::Device { device, command } => match command {
            crate::wire::DeviceCommandMsg::Start => format!("bt.seq.start({device:?})"),
            crate::wire::DeviceCommandMsg::Stop => format!("bt.seq.stop({device:?})"),
            crate::wire::DeviceCommandMsg::SetSpeed { speed } => {
                format!("bt.seq.set_speed({device:?}, {speed})")
            }
            crate::wire::DeviceCommandMsg::MoveTo { position } => {
                format!("bt.seq.move_to({device:?}, {position})")
            }
            crate::wire::DeviceCommandMsg::Goto { station } => {
                format!("bt.seq.goto({device:?}, {station:?})")
            }
            crate::wire::DeviceCommandMsg::Advance { distance } => {
                format!("bt.seq.advance({device:?}, {distance})")
            }
            crate::wire::DeviceCommandMsg::MoveToStop { stop } => {
                format!("bt.seq.move_to({device:?}, {stop:?})")
            }
        },
        ActionMsg::Crouch {
            robot,
            depth,
            lean,
            duration,
        } => {
            // The robot is the call's first argument (`None`: the scene's
            // sole robot, as everywhere else).
            let mut out = match robot {
                Some(name) => format!("bt.seq.crouch({name:?}, {depth:?}"),
                None => format!("bt.seq.crouch(None, {depth:?}"),
            };
            if *lean != 0.0 {
                out.push_str(&format!(", lean={lean:?}"));
            }
            if let Some(d) = duration {
                out.push_str(&format!(", duration={d:?}"));
            }
            out.push(')');
            out
        }
    }
}

/// A condition in the authoring vocabulary (`bt.seq.signal("x", True)`)
/// — the script generator's rendering, reused by the coverage report so
/// an uncovered arm is named the way it was written.
pub(crate) fn py_condition(condition: &ConditionMsg) -> String {
    match condition {
        ConditionMsg::Immediately => "bt.seq.immediately()".to_string(),
        ConditionMsg::Done => "bt.seq.done()".to_string(),
        ConditionMsg::RobotDone { robot } => format!("bt.seq.robot_done({robot:?})"),
        ConditionMsg::GroupDone { robot, group } => {
            format!("bt.seq.robot_done({robot:?}, group={group:?})")
        }
        ConditionMsg::Elapsed { seconds } => format!("bt.seq.elapsed({seconds})"),
        ConditionMsg::Signal { name, value } => format!(
            "bt.seq.signal({name:?}, {})",
            if *value { "True" } else { "False" }
        ),
        ConditionMsg::Rising { name } => format!("bt.seq.rising({name:?})"),
        ConditionMsg::Falling { name } => format!("bt.seq.falling({name:?})"),
        ConditionMsg::DeviceDone { device } => format!("bt.seq.device_done({device:?})"),
        ConditionMsg::All { conditions } => {
            let inner: Vec<String> = conditions.iter().map(py_condition).collect();
            format!("bt.seq.all_of({})", inner.join(", "))
        }
        ConditionMsg::Any { conditions } => {
            let inner: Vec<String> = conditions.iter().map(py_condition).collect();
            format!("bt.seq.any_of({})", inner.join(", "))
        }
        ConditionMsg::Not { condition } => format!("bt.seq.not_({})", py_condition(condition)),
        ConditionMsg::Compare { left, op, right } => format!(
            "bt.seq.compare({}, {:?}, {})",
            py_operand(left),
            serde_json::to_value(op)
                .ok()
                .and_then(|v| v.as_str().map(str::to_string))
                .unwrap_or_default(),
            py_operand(right)
        ),
        ConditionMsg::StepActive { sequence, step } => {
            format!("bt.seq.step_active({sequence:?}, {step:?})")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::{Constraint, Segment, SegmentKind};
    use botrail_model::{Geometry, RobotModel};
    use nalgebra::{Isometry3, Vector3};

    const ARM: &str = include_str!("../../../examples/assets/simple_arm.urdf");

    fn sample_scene() -> Scene {
        let mut scene = Scene::new(Arc::new(RobotModel::from_urdf_str(ARM).unwrap()));
        scene
            .add_obstacle(
                "wall",
                Geometry::Box {
                    size: Vector3::new(0.05, 0.8, 0.5),
                },
                Isometry3::translation(0.28, 0.0, 0.45),
            )
            .unwrap();
        scene
            .set_obstacle_color("wall", Some([0.2, 0.4, 0.6]))
            .unwrap();
        scene
            .set_obstacle_material("wall", Some(crate::Material::new(0.8, 0.3)))
            .unwrap();
        scene
            .set_joint_positions(vec![0.1, 0.2, -0.3, 0.0, 0.4, 0.0])
            .unwrap();
        scene
            .add_segment(
                "main",
                Segment {
                    kind: SegmentKind::Joint,
                    goal_positions: vec![0.5, 0.6, -0.7, 0.1, 0.0, 0.0],
                    constraints: vec![Constraint::OrientationCone {
                        axis_local: Vector3::z(),
                        axis_world: Vector3::x(),
                        angle: 0.8,
                    }],
                },
            )
            .unwrap();
        scene
            .add_segment(
                "main",
                Segment {
                    kind: SegmentKind::CartesianLine,
                    goal_positions: vec![0.5, 0.7, -0.9, 0.1, 0.0, 0.0],
                    constraints: vec![],
                },
            )
            .unwrap();
        scene
    }

    /// `sample_scene` plus a machine tool's axes declared as an NC
    /// machine, with a work offset, two tools and a part program.
    fn nc_scene() -> Scene {
        nc_scene_on(crate::testdata::AXES_URDF, None)
    }

    /// The same on the machine `urdf` describes, its control working
    /// `changer`.
    fn nc_scene_on(urdf: &str, changer: Option<crate::nc::NcChanger>) -> Scene {
        use crate::nc::{NcMachine, NcProgram, NcTool};
        let mut scene = sample_scene();
        let model = std::sync::Arc::new(RobotModel::from_urdf_str(urdf).unwrap());
        scene.add_robot(
            model,
            Some("vmc/axes"),
            Isometry3::translation(2.0, 0.0, 0.0),
        );
        scene
            .define_nc_machine(NcMachine {
                robot: "vmc/axes".into(),
                axes: ["x".into(), "y".into(), "z".into()],
                max_feed: 0.2,
                acceleration: [5.0; 3],
                junction_deviation: 5e-5,
                tool_change_s: 3.0,
                spindle_max_rpm: Some(8000.0),
                work_offsets: Default::default(),
                tools: Default::default(),
                m_codes: Default::default(),
                changer,
            })
            .unwrap();
        scene
            .set_work_offset("vmc/axes", "g54", Some([-0.15, -0.10, -0.20]))
            .unwrap();
        for (number, length) in [(1, 0.08), (2, 0.10)] {
            let tool = NcTool {
                length,
                diameter: Some(0.01),
                body: None,
            };
            scene.set_nc_tool("vmc/axes", number, Some(tool)).unwrap();
        }
        scene.add_nc_program(NcProgram {
            name: "op10".into(),
            text: "G90 G21 G53 G0 Z0.\nT1 M6\nS3000 M3\nG54 G0 X-20. Y0.\nG43 Z5. H1\n\
                   G1 Z-1. F300.\nX20. F600.\nG0 Z5.\nM5\nG53 G0 Z0.\nG53 G0 X-300. Y-100.\nM30\n"
                .into(),
        });
        scene
    }

    /// `nc_scene` — the machine without a changer — with `program` out
    /// of `from`.
    fn nc_scene_with_program(from: &Scene, program: &str) -> Scene {
        let mut scene = nc_scene();
        scene.add_nc_program(from.nc_program(program).unwrap().clone());
        scene
    }

    fn run_program_step(program: &str) -> crate::seq::Sequence {
        crate::seq::Sequence {
            name: "vmc".into(),
            steps: vec![crate::seq::Step {
                name: "machining".into(),
                actions: vec![crate::seq::Action::RunProgram {
                    robot: Some("vmc/axes".into()),
                    program: program.into(),
                    block: None,
                }],
                transition: crate::seq::Condition::Done,
                select: vec![],
            }],
        }
    }

    #[test]
    fn an_nc_program_runs_on_its_machines_axes_and_round_trips() {
        let mut scene = nc_scene();
        scene.upsert_sequence(run_program_step("op10"));
        // The dry run and the bake are the same motion: the step takes as
        // long as the program, and the axes end where it parks them.
        let planned = scene
            .plan_nc_program("vmc/axes", "op10", None, None)
            .unwrap();
        assert_eq!(planned.run.tool_changes, 1);
        assert!(planned.run.cutting_time > 0.0 && planned.run.rapid_time > 0.0);
        let options = crate::rollout::RolloutOptions::default();
        let tl = scene.simulate_sequence("vmc", &options).unwrap();
        assert!(
            (tl.duration - planned.run.duration()).abs() < 0.02,
            "{} vs {}",
            tl.duration,
            planned.run.duration()
        );
        let track = tl.robots.iter().find(|r| r.name == "vmc/axes").unwrap();
        let model = &scene.robots()[scene.robot_index("vmc/axes").unwrap()].model;
        let q = |name: &str| {
            model.joints[model.joint_index(name).unwrap()]
                .q_index
                .unwrap()
        };
        let end = track.trajectory.positions.last().unwrap();
        assert!((end[q("x")] + 0.300).abs() < 1e-9 && (end[q("y")] + 0.100).abs() < 1e-9);
        assert!(end[q("z")].abs() < 1e-9);
        // Mid-cut the tool tip is 1 mm into the work: Z = -200 - 1 + 80.
        let cut = planned.run.spans.iter().find(|s| s.line == 7).unwrap();
        let mid = track.trajectory.sample((cut.start + cut.end) / 2.0);
        assert!((mid[q("z")] + 0.121).abs() < 1e-6, "{mid:?}");
        assert_eq!(track.moves.len(), 1);
        assert_eq!(track.moves[0].name, "op10");

        // The machine is not an arm: no line of its own on the bill, no
        // controller, no mark on the layout sheet.
        let bom = scene.bom();
        assert!(!bom
            .rows
            .iter()
            .any(|r| r.names.iter().any(|n| n.starts_with("vmc/axes"))));
        let arm = scene.robots()[0].name.clone();
        let controllers: Vec<&String> = bom
            .rows
            .iter()
            .flat_map(|r| &r.names)
            .filter(|n| n.ends_with("/controller"))
            .collect();
        assert_eq!(controllers, vec![&format!("{arm}/controller")]);

        // Round trip: the control, its two tables and the program.
        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(reloaded.nc_machines(), scene.nc_machines());
        assert_eq!(reloaded.nc_programs(), scene.nc_programs());
        let again = reloaded.simulate_sequence("vmc", &options).unwrap();
        assert!((again.duration - tl.duration).abs() < 1e-9);
        let python = generate_python(&scene.to_project());
        for needle in [
            "scene.define_nc_machine(\"vmc/axes\", axes=(\"x\", \"y\", \"z\"), max_feed=0.2",
            "scene.set_work_offset(\"vmc/axes\", \"G54\", (-0.15, -0.1, -0.2))",
            "scene.set_nc_tool(\"vmc/axes\", 2, length=0.1, diameter=0.01)",
            "scene.add_nc_program(\"op10\", \"G90 G21 G53 G0 Z0.\\nT1 M6",
            "bt.seq.run_program(\"vmc/axes\", \"op10\")",
        ] {
            assert!(python.contains(needle), "missing `{needle}` in:\n{python}");
        }
        // A file from before NC machines existed loads with none.
        let mut legacy = serde_json::from_str::<serde_json::Value>(&json).unwrap();
        legacy.as_object_mut().unwrap().remove("nc_machines");
        legacy.as_object_mut().unwrap().remove("nc_programs");
        let project = ProjectFile::from_json(&legacy.to_string()).unwrap();
        assert!(project.nc_machines.is_empty() && project.nc_programs.is_empty());
    }

    /// `nc_scene` on a machine whose model has an umbrella tool changer,
    /// declared to the control, and a program that uses two tools.
    fn changer_scene() -> Scene {
        use crate::nc::{NcChanger, NcProgram};
        let mut scene = nc_scene_on(
            crate::testdata::AXES_CHANGER_URDF,
            Some(NcChanger {
                shuttle: "tool_shuttle".into(),
                carousel: "tool_carousel".into(),
                pockets: 20,
            }),
        );
        scene.add_nc_program(NcProgram {
            name: "two_tools".into(),
            text: "G90 G21 G53 G0 Z0.\nT1 M6\nG54 G0 X-20. Y0.\nG43 Z5. H1\nG1 Z-1. F300.\n\
                   G0 Z5.\nT2 M6\nG43 Z5. H2\nG1 Z-1. F300.\nG0 Z5.\nG53 G0 Z0.\nM30\n"
                .into(),
        });
        scene
    }

    #[test]
    fn a_tool_changer_is_worked_at_each_tool_change_and_round_trips() {
        let mut scene = changer_scene();
        let model = scene.robots()[scene.robot_index("vmc/axes").unwrap()]
            .model
            .clone();
        let q = |name: &str| {
            model.joints[model.joint_index(name).unwrap()]
                .q_index
                .unwrap()
        };
        let (shuttle, carousel) = (q("tool_shuttle"), q("tool_carousel"));
        let planned = scene
            .plan_nc_program("vmc/axes", "two_tools", None, None)
            .unwrap();
        let changes = planned.run.changes.clone();
        assert_eq!(changes.iter().map(|c| c.tool).collect::<Vec<_>>(), [1, 2]);
        let step = std::f64::consts::TAU / 20.0;
        let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} != {b}");
        // Tool 1 is pocket 1, which stands at the spindle already: the
        // shuttle runs in and out. For tool 2 the carousel turns a pocket
        // in between, and stays there to the program's end.
        for (change, from, to) in [(&changes[0], 0.0, 0.0), (&changes[1], 0.0, -step)] {
            let [t_in, t_out] = change.handover();
            for (t, reach, turn) in [
                (change.start, 0.0, from),
                (t_in, 0.2, from),
                (t_out, 0.2, to),
                (change.end, 0.0, to),
            ] {
                let at = planned.trajectory.sample(t);
                near(at[shuttle], reach);
                near(at[carousel], turn);
                // The head stands at the top for all of it.
                near(at[q("z")], 0.0);
            }
        }
        let end = planned.trajectory.positions.last().unwrap();
        near(end[shuttle], 0.0);
        near(end[carousel], -step);
        // The changer takes no time of its own: the program is as long,
        // and its axes are where they are, as on the machine without one.
        let plain = nc_scene_with_program(&scene, "two_tools")
            .plan_nc_program("vmc/axes", "two_tools", None, None)
            .unwrap();
        near(plain.run.duration(), planned.run.duration());
        assert_eq!(
            plain.run.trajectory.positions,
            planned.run.trajectory.positions
        );

        // Baked, the robot's own track has it; and a second run starts
        // from where the first left the carousel — at pocket 2 — so tool
        // 1's change now turns it back.
        scene.upsert_sequence(run_program_step("two_tools"));
        let options = crate::rollout::RolloutOptions::default();
        let tl = scene.simulate_sequence("vmc", &options).unwrap();
        let track = tl.robots.iter().find(|r| r.name == "vmc/axes").unwrap();
        let [t_in, t_out] = changes[1].handover();
        near(track.trajectory.sample((t_in + t_out) / 2.0)[shuttle], 0.2);
        near(
            track.trajectory.sample((t_in + t_out) / 2.0)[carousel],
            -step / 2.0,
        );
        near(track.trajectory.positions.last().unwrap()[carousel], -step);
        let again = scene
            .plan_nc_program(
                "vmc/axes",
                "two_tools",
                Some(track.trajectory.positions.last().unwrap()),
                None,
            )
            .unwrap();
        let first = &again.run.changes[0];
        near(again.trajectory.sample(first.start)[carousel], -step);
        near(again.trajectory.sample(first.end)[carousel], 0.0);

        // Round trip: the changer is the control's, in the file and in
        // the generated script.
        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(reloaded.nc_machines(), scene.nc_machines());
        let baked = reloaded.simulate_sequence("vmc", &options).unwrap();
        let other = baked.robots.iter().find(|r| r.name == "vmc/axes").unwrap();
        assert_eq!(other.trajectory.positions, track.trajectory.positions);
        let python = generate_python(&scene.to_project());
        assert!(
            python.contains(
                "spindle_max_rpm=8000, changer=(\"tool_shuttle\", \"tool_carousel\", 20))\n"
            ),
            "{python}"
        );
        // A file from before changers existed has none.
        assert!(!nc_scene().to_project().to_json().contains("changer"));
    }

    #[test]
    fn a_tool_changer_is_two_more_joints_of_the_right_kind() {
        use crate::nc::{NcChanger, NcMachine};
        let mut scene = changer_scene();
        let control = scene.nc_machines()[0].clone();
        let mut refused = |shuttle: &str, carousel: &str, pockets: u32| {
            scene
                .define_nc_machine(NcMachine {
                    changer: Some(NcChanger {
                        shuttle: shuttle.into(),
                        carousel: carousel.into(),
                        pockets,
                    }),
                    ..control.clone()
                })
                .unwrap_err()
                .to_string()
        };
        for (shuttle, carousel, pockets, why) in [
            (
                "slide",
                "tool_carousel",
                20,
                "has no joint `slide` for its tool changer's shuttle",
            ),
            (
                "tool_shuttle",
                "turret",
                20,
                "has no joint `turret` for its tool changer's carousel",
            ),
            // The shuttle slides between two ends; the carousel turns, and freely.
            (
                "tool_carousel",
                "tool_carousel",
                20,
                "cannot be the tool changer's shuttle",
            ),
            (
                "tool_shuttle",
                "tool_shuttle",
                20,
                "cannot be the tool changer's carousel",
            ),
            ("tool_shuttle", "tool_carousel", 1, "at least two pockets"),
            // An axis is not also the changer's.
            (
                "x",
                "tool_carousel",
                20,
                "names one joint for two parts of its control",
            ),
        ] {
            let message = refused(shuttle, carousel, pockets);
            assert!(
                message.contains(why),
                "{shuttle}/{carousel}/{pockets}: {message}"
            );
        }
        // Nothing was replaced by a refusal.
        assert_eq!(scene.nc_machines()[0], control);
    }

    /// A program that calls the cell: the control runs it block by block,
    /// and between two blocks the machine's own steps answer the M code.
    #[test]
    fn a_program_with_machine_functions_runs_block_by_block() {
        use crate::nc::NcProgram;
        use crate::seq::{Action, Condition, Logic, Sequence, Step};
        let mut scene = nc_scene();
        scene
            .set_nc_m_code("vmc/axes", 21, Some("call the cell".into()))
            .unwrap();
        // The control's own codes are not the machine's to take.
        let err = scene
            .set_nc_m_code("vmc/axes", 6, Some("tool change".into()))
            .unwrap_err()
            .to_string();
        assert!(err.contains("M6 is the control's own"), "{err}");
        scene.add_nc_program(NcProgram {
            name: "cell".into(),
            text: "G90 G21 G53 G0 Z0.\nT1 M6\nS3000 M3\nG54 G0 X-20. Y0.\nG43 Z5. H1\n\
                   G1 Z-1. F300.\nX20. F600.\nG0 Z5.\nM5\nG53 G0 Z0.\n\
                   G53 G0 X-300. Y-100.\nM21\nG0 X0.\nM99\n"
                .into(),
        });
        for signal in ["vmc/m21", "vmc/m_fin"] {
            scene.define_signal(signal, false);
        }
        let step = |name: &str, actions: Vec<Action>, transition: Condition| Step {
            name: name.into(),
            actions,
            transition,
            select: vec![],
        };
        let block = |k: usize| Action::RunProgram {
            robot: Some("vmc/axes".into()),
            program: "cell".into(),
            block: Some(k),
        };
        let set = |signal: &str, value: bool| Action::Set {
            signal: signal.into(),
            value,
        };
        let high = |name: &str, value: bool| Condition::Signal {
            name: name.into(),
            value,
        };
        // The machine: the cut, the relay and its M-FIN, the move after
        // it, and over again.
        scene.upsert_sequence(Sequence {
            name: "vmc".into(),
            steps: vec![
                step("L1-L11", vec![block(0)], Condition::Done),
                step(
                    "L12 M21",
                    vec![set("vmc/m21", true)],
                    high("vmc/m_fin", true),
                ),
                step(
                    "L12 M21 done",
                    vec![set("vmc/m21", false)],
                    high("vmc/m_fin", false),
                ),
                step("L13", vec![block(1)], Condition::Done),
            ],
        });
        scene.upsert_logic(Logic {
            name: "vmc".into(),
            cycle: true,
            ..Logic::default()
        });
        // The cell: answers the relay a second after it comes on, and
        // watches the machine get back to its cut.
        scene.upsert_sequence(Sequence {
            name: "cell".into(),
            steps: vec![
                step("wait", vec![], high("vmc/m21", true)),
                step("work", vec![], Condition::Elapsed { seconds: 1.0 }),
                step("fin", vec![set("vmc/m_fin", true)], high("vmc/m21", false)),
                step(
                    "clear",
                    vec![set("vmc/m_fin", false)],
                    Condition::Elapsed { seconds: 6.0 },
                ),
            ],
        });
        let options = crate::rollout::RolloutOptions::default();
        let tl = scene
            .simulate_sequences(&["cell", "vmc"], &options)
            .unwrap();
        let track = tl.robots.iter().find(|r| r.name == "vmc/axes").unwrap();
        let names: Vec<&str> = track.moves.iter().map(|m| m.name.as_str()).collect();
        assert_eq!(&names[..3], ["cell#0", "cell#1", "cell#0"], "{names:?}");

        // The cut is the block read on its own, and the axes then stand
        // parked for as long as the cell takes.
        let robot = scene.robot_index("vmc/axes").unwrap();
        let cut = scene
            .plan_nc_program("vmc/axes", "cell", None, Some(0))
            .unwrap();
        assert!((track.moves[0].end - cut.run.duration()).abs() < 1e-9);
        assert!(
            track.moves[1].start > track.moves[0].end + 1.0,
            "{:?}",
            track.moves
        );
        let model = &scene.robots()[robot].model;
        let x = model.joints[model.joint_index("x").unwrap()]
            .q_index
            .unwrap();
        let waiting = track.trajectory.sample(track.moves[0].end + 0.5);
        assert!((waiting[x] + 0.300).abs() < 1e-9, "{waiting:?}");
        // The block after the call is read in the offset the cut called:
        // work X0 is machine X-150.
        let after = track.trajectory.sample(track.moves[1].end);
        assert!((after[x] + 0.150).abs() < 1e-9, "{after:?}");

        // The control's lanes: the spindle from its M3 to its M5, the tool
        // once it is in, and the line it runs — none while it waits for
        // the cell at its M21.
        let lane = |name: &str| tl.signals.iter().find(|s| s.name == name).unwrap();
        let word = |name: &str| tl.words.iter().find(|w| w.name == name).unwrap();
        let on = cut
            .run
            .events
            .iter()
            .find(|e| matches!(e.event, crate::nc::NcEvent::Spindle { .. }))
            .unwrap()
            .t;
        let off = cut.run.spans.iter().find(|s| s.line == 10).unwrap().start;
        let spindle = lane("vmc/axes.spindle");
        assert!(!spindle.value_at(on - 0.05) && spindle.value_at(on + 0.05));
        assert!(spindle.value_at(off - 0.05) && !spindle.value_at(off + 0.05));
        assert_eq!(word("vmc/axes.rpm").value_at(on + 0.05), 3000.0);
        assert_eq!(word("vmc/axes.rpm").value_at(off + 0.05), 0.0);
        assert_eq!(word("vmc/axes.tool").value_at(0.0), 0.0);
        assert_eq!(word("vmc/axes.tool").value_at(on), 1.0);
        let feed = cut.run.spans.iter().find(|s| s.line == 7).unwrap();
        assert_eq!(
            word("vmc/axes.line").value_at((feed.start + feed.end) / 2.0),
            7.0
        );
        assert_eq!(
            word("vmc/axes.line").value_at(track.moves[0].end + 0.5),
            0.0
        );
        assert!(!lane("vmc/axes.coolant").value_at(tl.duration));

        // Run whole, the same program has nobody to answer its M21.
        scene.upsert_sequence(run_program_step("cell"));
        scene.upsert_logic(Logic {
            name: "vmc".into(),
            ..Logic::default()
        });
        let err = scene
            .simulate_sequence("vmc", &options)
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("line 12: M21 is a machine function") && err.contains("bt.nc.sequence"),
            "{err}"
        );
        // The dry run reads it whole: the call is an event, and takes no
        // time.
        let dry = scene
            .plan_nc_program("vmc/axes", "cell", None, None)
            .unwrap();
        assert!(dry
            .run
            .events
            .iter()
            .any(|e| e.event == crate::nc::NcEvent::Function(21) && e.line == 12));
        assert_eq!(dry.ends, crate::nc::NcEnd::Repeat { line: 14 });
        let outline = scene.nc_outline("vmc/axes", "cell", None).unwrap();
        assert_eq!(outline.len(), 2);
        // (Line 1 retracts a head that is already up: it does nothing.)
        assert_eq!(outline[0].lines, Some([2, 11]));

        // What a studio is told of the control: its axes in the robot's
        // joint vector, the three tables, and the programs' text.
        let crate::wire::ServerMessage::Nc { machines, programs } = crate::wire::nc_message(&scene)
        else {
            panic!("an nc message");
        };
        assert_eq!(machines.len(), 1);
        let control = &machines[0];
        assert_eq!(control.robot, "vmc/axes");
        let axes = scene.robots()[robot].model.clone();
        let joint = |name: &str| {
            axes.joints[axes.joint_index(name).unwrap()]
                .q_index
                .unwrap()
        };
        assert_eq!(control.axes, [joint("x"), joint("y"), joint("z")]);
        assert!(control.travel[0][0] < control.travel[0][1]);
        assert_eq!(
            control
                .work_offsets
                .iter()
                .map(|o| (o.name.as_str(), o.xyz))
                .collect::<Vec<_>>(),
            vec![("G54", [-0.15, -0.10, -0.20])]
        );
        assert_eq!(
            control
                .tools
                .iter()
                .map(|t| (t.number, t.length, t.cutter.clone(), t.body_length))
                .collect::<Vec<_>>(),
            vec![(1, 0.08, None, None), (2, 0.10, None, None)]
        );
        assert_eq!(
            control
                .m_codes
                .iter()
                .map(|m| (m.code, m.what.as_str()))
                .collect::<Vec<_>>(),
            vec![(21, "call the cell")]
        );
        let cell = programs.iter().find(|p| p.name == "cell").unwrap();
        assert!(cell.text.contains("M21") && programs.iter().any(|p| p.name == "op10"));

        // The table and the block numbers are the project's.
        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(reloaded.nc_machines(), scene.nc_machines());
        scene.upsert_sequence(Sequence {
            name: "vmc".into(),
            steps: vec![step("L13", vec![block(1)], Condition::Done)],
        });
        let python = generate_python(&scene.to_project());
        for needle in [
            "scene.set_nc_m_code(\"vmc/axes\", 21, \"call the cell\")",
            "bt.seq.run_program(\"vmc/axes\", \"cell\", block=1)",
        ] {
            assert!(python.contains(needle), "missing `{needle}` in:\n{python}");
        }
    }

    #[test]
    fn what_the_control_cannot_read_fails_the_bake_by_step_and_line() {
        use crate::nc::NcProgram;
        let options = crate::rollout::RolloutOptions::default();
        let mut scene = nc_scene();
        // Past the Y travel on line 2; a tool nobody entered on line 3.
        for (text, needle) in [
            (
                "G54 G90 G0 X0. Y0.\nG0 Y150.\n",
                "line 2: Y 50.000 mm is past the Y travel",
            ),
            (
                "G54 G90 G0 X0. Y0.\nT3 M6\nG43 Z5. H3\n",
                "line 3: tool length H3 is not in the tool table",
            ),
        ] {
            scene.add_nc_program(NcProgram {
                name: "bad".into(),
                text: text.into(),
            });
            scene.upsert_sequence(run_program_step("bad"));
            let err = scene
                .simulate_sequence("vmc", &options)
                .unwrap_err()
                .to_string();
            assert!(
                err.contains("machining") && err.contains("NC program `bad` on `vmc/axes`"),
                "{err}"
            );
            assert!(err.contains(needle), "{err}");
        }
        // A program is run on a machine, and only on one.
        let arm = scene.robots()[0].name.clone();
        scene.upsert_sequence(crate::seq::Sequence {
            name: "vmc".into(),
            steps: vec![crate::seq::Step {
                name: "machining".into(),
                actions: vec![crate::seq::Action::RunProgram {
                    robot: Some(arm.clone()),
                    program: "op10".into(),
                    block: None,
                }],
                transition: crate::seq::Condition::Done,
                select: vec![],
            }],
        });
        let err = scene
            .simulate_sequence("vmc", &options)
            .unwrap_err()
            .to_string();
        assert!(
            err.contains(&format!("`{arm}` is not an NC machine")),
            "{err}"
        );
        scene.upsert_sequence(run_program_step("op99"));
        let err = scene
            .simulate_sequence("vmc", &options)
            .unwrap_err()
            .to_string();
        assert!(err.contains("unknown NC program `op99`"), "{err}");
        // An axis is a prismatic joint with travel limits: an arm's are not.
        let joints: Vec<String> = {
            let model = &scene.robots()[0].model;
            model
                .actuated_joints
                .iter()
                .take(3)
                .map(|&j| model.joints[j].name.clone())
                .collect()
        };
        let err = scene
            .define_nc_machine(crate::nc::NcMachine {
                robot: arm.clone(),
                axes: [joints[0].clone(), joints[1].clone(), joints[2].clone()],
                ..scene.nc_machines()[0].clone()
            })
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("cannot be the X axis: an axis is a prismatic joint"),
            "{err}"
        );
        assert!(scene
            .set_work_offset("vmc/axes", "G60", Some([0.0; 3]))
            .is_err());
    }

    #[test]
    fn toolpaths_round_trip_through_project_and_python() {
        use crate::toolpath::{PathTarget, ToolMove, ToolMoveKind, Toolpath};
        use nalgebra::{Point3, Unit};
        let mut scene = sample_scene();
        scene.add_frame("part", Isometry3::translation(0.3, 0.0, 0.2));
        scene.add_toolpath(Toolpath {
            name: "trim".into(),
            frame: Some("part".into()),
            moves: vec![
                ToolMove {
                    kind: ToolMoveKind::Rapid,
                    targets: vec![PathTarget {
                        position: Point3::new(0.0, 0.0, 0.02),
                        tool_axis: Unit::new_normalize(Vector3::z()),
                        spin: None,
                    }],
                    brush: None,
                },
                ToolMove {
                    kind: ToolMoveKind::Feed(0.015),
                    targets: vec![PathTarget {
                        position: Point3::new(0.1, 0.0, 0.0),
                        tool_axis: Unit::new_normalize(Vector3::new(0.1, 0.0, 1.0)),
                        spin: Some(0.4),
                    }],
                    brush: None,
                },
            ],
        });

        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(reloaded.toolpaths().len(), 1);
        let tp = reloaded.toolpath("trim").unwrap();
        assert_eq!(tp.frame.as_deref(), Some("part"));
        assert_eq!(tp.moves.len(), 2);
        assert!(matches!(tp.moves[1].kind, ToolMoveKind::Feed(f) if (f - 0.015).abs() < 1e-12));
        assert_eq!(tp.moves[1].targets[0].spin, Some(0.4));
        // The generated Python re-authors the toolpath through the builder.
        let py = generate_python(&reloaded.to_project());
        assert!(py.contains("bt.toolpath.builder(frame=\"part\")"), "{py}");
        assert!(py.contains("_tp.feed(0.015)"), "{py}");
        assert!(
            py.contains("scene.add_toolpath(\"trim\", _tp.build())"),
            "{py}"
        );
        // Older files without the field still load.
        let mut without: serde_json::Value = serde_json::from_str(&json).unwrap();
        without.as_object_mut().unwrap().remove("toolpaths");
        let legacy = Scene::from_project(
            &ProjectFile::from_json(&serde_json::to_string(&without).unwrap()).unwrap(),
        )
        .unwrap();
        assert!(legacy.toolpaths().is_empty());
    }

    #[test]
    fn scenery_joints_round_trip_through_project_and_python() {
        use crate::scenery::SceneryJointKind;
        use nalgebra::Point3;
        let mut scene = sample_scene();
        let cube = || Geometry::Box {
            size: Vector3::new(0.05, 0.05, 0.05),
        };
        // A post turned a quarter about Z, a leaf hung on it, opened a little.
        let post = Isometry3::new(
            Vector3::new(1.0, 2.0, 0.0),
            Vector3::z() * std::f64::consts::FRAC_PI_2,
        );
        scene.add_obstacle("gate/post", cube(), post).unwrap();
        scene
            .add_obstacle("gate/leaf", cube(), Isometry3::translation(1.0, 2.5, 0.5))
            .unwrap();
        scene
            .add_scenery_joint(
                "gate",
                SceneryJointKind::Hinge,
                vec!["gate/leaf".into()],
                Point3::new(1.0, 2.0, 0.0),
                Vector3::z(),
                (-2.0, 2.0),
                0.0,
                Some("gate/post".into()),
            )
            .unwrap();
        scene.set_scenery_joint("gate", 0.25).unwrap();

        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(reloaded.scenery_joints(), scene.scenery_joints());
        // It still moves about where it hangs.
        let mut moved = reloaded.clone();
        moved
            .set_scenery_joint("gate", 0.25 + std::f64::consts::FRAC_PI_2)
            .unwrap();
        let leaf = |s: &Scene| {
            s.obstacles()
                .iter()
                .find(|o| o.name == "gate/leaf")
                .unwrap()
                .pose
                .translation
                .vector
        };
        let arm = leaf(&reloaded) - Vector3::new(1.0, 2.0, 0.5);
        let turned = leaf(&moved) - Vector3::new(1.0, 2.0, 0.5);
        assert!(
            (turned - Vector3::new(-arm.y, arm.x, 0.0)).norm() < 1e-9,
            "{turned:?}"
        );
        // The generated Python declares it again, the axis in the world.
        let py = generate_python(&reloaded.to_project());
        assert!(
            py.contains("scene.add_hinge(\"gate\", [\"gate/leaf\"], origin=(1.0, 2.0, 0.0), axis=(0.0, 0.0, 1.0), range=(-2.0, 2.0), position=0.25, base=\"gate/post\")"),
            "{py}"
        );
        // Older files without the field still load, and a joint whose
        // member is gone is dropped rather than refusing the file.
        let mut without: serde_json::Value = serde_json::from_str(&json).unwrap();
        without.as_object_mut().unwrap().remove("scenery_joints");
        let legacy = Scene::from_project(
            &ProjectFile::from_json(&serde_json::to_string(&without).unwrap()).unwrap(),
        )
        .unwrap();
        assert!(legacy.scenery_joints().is_empty());
        let mut orphan: serde_json::Value = serde_json::from_str(&json).unwrap();
        orphan["scenery_joints"][0]["objects"] = serde_json::json!(["gate/ghost"]);
        let pruned = Scene::from_project(
            &ProjectFile::from_json(&serde_json::to_string(&orphan).unwrap()).unwrap(),
        )
        .unwrap();
        assert!(pruned.scenery_joints().is_empty());
    }

    #[test]
    fn io_map_round_trips_through_project_and_python() {
        use crate::iomap::{
            ChannelKind, DeclRole, IoBinding, IoChannel, IoDecl, IoDirection, IoNode, IoNodeKind,
            IoPointId, Uplink,
        };
        let mut scene = sample_scene();
        scene.define_signal("vacuum", false);
        scene
            .upsert_io_node(IoNode {
                name: "PLC1".into(),
                kind: IoNodeKind::Plc,
                programs: vec!["pick".into()],
                uplink: None,
                channels: vec![IoChannel {
                    id: "DO0".into(),
                    kind: ChannelKind::Do,
                    port: None,
                    address: Some("%QX0.0".into()),
                    electrical: None,
                    unit: None,
                }],
                place: Some("panel".into()),
                model: Some("S7-1200".into()),
                monitor: false,
            })
            .unwrap();
        scene
            .upsert_io_node(IoNode {
                name: "RIO1".into(),
                kind: IoNodeKind::RemoteIo,
                programs: Vec::new(),
                uplink: Some(Uplink {
                    parent: "PLC1".into(),
                    bus: Some("PROFINET".into()),
                }),
                channels: vec![IoChannel {
                    id: "DI0".into(),
                    kind: ChannelKind::Di,
                    port: None,
                    address: Some("%IX1.0".into()),
                    electrical: Some(crate::iomap::Electrical {
                        voltage: Some(24.0),
                        logic: Some(crate::iomap::Logic::Pnp),
                    }),
                    unit: None,
                }],
                place: None,
                model: None,
                monitor: false,
            })
            .unwrap();
        scene
            .bind_io(IoBinding {
                point: IoPointId::parse("vacuum", IoDirection::Output),
                node: "PLC1".into(),
                channel: "DO0".into(),
                tag: Some("Vacuum".into()),
                field: Some("YV1".into()),
                invert: true,
                contact: Some(crate::iomap::Contact::Nc),
                safety: false,
                device: None,
                note: Some("valve".into()),
                auto: false,
            })
            .unwrap();
        scene.declare_io(IoDecl {
            name: "estop_ok".into(),
            role: Some(DeclRole::Input),
            kind: Some(ChannelKind::SafeDi),
            safety: true,
            pair: None,
            note: None,
            host: None,
        });

        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(reloaded.io_map(), scene.io_map());
        // The generated Python re-authors the layer through the API.
        let py = generate_python(&reloaded.to_project());
        assert!(py.contains("import json"), "{py}");
        assert!(
            py.contains("scene.add_io_node(\"PLC1\", kind=\"plc\", programs=[\"pick\"], channels=json.loads("),
            "{py}"
        );
        assert!(py.contains("uplink=(\"PLC1\", \"PROFINET\")"), "{py}");
        assert!(
            py.contains("scene.bind_output(\"vacuum\", \"PLC1\", \"DO0\", tag=\"Vacuum\", field=\"YV1\", invert=True, contact=\"nc\", note=\"valve\")"),
            "{py}"
        );
        assert!(
            py.contains(
                "scene.declare_io(\"estop_ok\", role=\"input\", kind=\"safedi\", safety=True)"
            ),
            "{py}"
        );
        // Older files without the field still load, empty.
        let mut without: serde_json::Value = serde_json::from_str(&json).unwrap();
        without.as_object_mut().unwrap().remove("io");
        let legacy = Scene::from_project(
            &ProjectFile::from_json(&serde_json::to_string(&without).unwrap()).unwrap(),
        )
        .unwrap();
        assert!(legacy.io_map().is_empty());
        // A binding onto a node the file does not have is refused on load.
        let mut broken: serde_json::Value = serde_json::from_str(&json).unwrap();
        broken["io"]["bindings"][0]["node"] = serde_json::Value::String("nope".into());
        let err = Scene::from_project(
            &ProjectFile::from_json(&serde_json::to_string(&broken).unwrap()).unwrap(),
        )
        .err()
        .expect("must fail");
        assert!(err.to_string().contains("I/O map"), "{err}");
    }

    #[test]
    fn parts_round_trip_through_project_and_python() {
        use crate::part::{CatalogRef, Part, PartAttr, PartTargetKind};
        let mut scene = sample_scene();
        // A pinned robot with a free-form attribute and a description.
        let mut robot_part = Part {
            manufacturer: Some("FANUC".into()),
            model: Some("M-20iD/25".into()),
            description: Some("handling arm".into()),
            ..Part::default()
        };
        robot_part
            .attributes
            .insert("mass_kg".into(), PartAttr::Number(250.0));
        robot_part
            .attributes
            .insert("finish".into(), PartAttr::Text("RAL 1021".into()));
        scene.set_part("simple_arm", None, robot_part).unwrap();
        // A catalog-referenced obstacle group with a quantity, and an
        // attribute whose key collides with a keyword.
        scene
            .add_obstacle(
                "fence/panel_0",
                Geometry::Box {
                    size: Vector3::new(1.0, 0.05, 2.0),
                },
                Isometry3::identity(),
            )
            .unwrap();
        let mut fence = Part {
            catalog: Some(CatalogRef::parse("botrail/fence-panel@abc123")),
            category: Some("structure.fence".into()),
            qty: 12,
            ..Part::default()
        };
        fence
            .attributes
            .insert("model".into(), PartAttr::Text("shadowed".into()));
        assert_eq!(
            scene.set_part("fence", None, fence).unwrap(),
            PartTargetKind::Group
        );

        // An item under the fence — a line with no resident — and the
        // record of the generator that made the fence.
        scene
            .set_item(
                "fence/hardware/bolts",
                Some("fence"),
                Part {
                    model: Some("M8x20".into()),
                    qty: 48,
                    ..Part::default()
                },
            )
            .unwrap();
        let mut args = serde_json::Map::new();
        args.insert("height".into(), serde_json::json!(2.0));
        args.insert("door".into(), serde_json::json!([1, 1]));
        args.insert("model".into(), serde_json::Value::Null);
        args.insert("note".into(), serde_json::json!("a \"quoted\" 名前"));
        scene
            .set_part_generator(
                "fence",
                None,
                Some(crate::part::PartGenerator {
                    name: "fence".into(),
                    args,
                }),
            )
            .unwrap();

        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(reloaded.parts(), scene.parts());
        assert_eq!(reloaded.bom(), scene.bom());

        let py = generate_python(&reloaded.to_project());
        assert!(py.contains("import json"), "{py}");
        assert!(
            py.contains(
                "scene.set_part(\"fence/hardware/bolts\", kind=\"item\", parent=\"fence\", model=\"M8x20\", qty=48)"
            ),
            "{py}"
        );
        assert!(
            py.contains(
                r#"generator=("fence", json.loads("{\"door\":[1,1],\"height\":2.0,\"model\":null,\"note\":\"a \\\"quoted\\\" 名前\"}")))"#
            ),
            "{py}"
        );
        assert!(
            py.contains(
                "scene.set_part(\"simple_arm\", kind=\"robot\", manufacturer=\"FANUC\", model=\"M-20iD/25\", description=\"handling arm\", finish=\"RAL 1021\", mass_kg=250)"
            ),
            "{py}"
        );
        assert!(
            py.contains(
                "scene.set_part(\"fence\", kind=\"group\", catalog=\"botrail/fence-panel@abc123\", category=\"structure.fence\", qty=12, attributes={\"model\": \"shadowed\"}, generator=(\"fence\","
            ),
            "{py}"
        );
        // Older files without the field still load, empty.
        let mut without: serde_json::Value = serde_json::from_str(&json).unwrap();
        without.as_object_mut().unwrap().remove("parts");
        let legacy = Scene::from_project(
            &ProjectFile::from_json(&serde_json::to_string(&without).unwrap()).unwrap(),
        )
        .unwrap();
        assert!(legacy.parts().is_empty());
        // A part pinned to something the file does not have is refused.
        let mut broken: serde_json::Value = serde_json::from_str(&json).unwrap();
        broken["parts"][0]["target"] = serde_json::Value::String("nope".into());
        let err = Scene::from_project(
            &ProjectFile::from_json(&serde_json::to_string(&broken).unwrap()).unwrap(),
        )
        .err()
        .expect("must fail");
        assert!(err.to_string().contains("parts"), "{err}");
    }

    #[test]
    fn catalog_meta_survives_the_project() {
        // A catalog robot's identity rides on the provenance record; the
        // project must carry it so a reloaded cell's BOM still names the
        // machine (no network on load).
        let mut model = RobotModel::from_urdf_str(ARM).unwrap();
        let inner = std::mem::replace(
            &mut model.source,
            botrail_model::RobotSource::UrdfXml(String::new()),
        );
        model.grasp_links = vec![model.link_index("tool0").unwrap()];
        model.source = botrail_model::RobotSource::Catalog {
            allowed_collisions: Vec::new(),
            id: "franka/fr/fr3/r1".into(),
            revision: "deadbeef".into(),
            tcp: None,
            flange: None,
            mount: None,
            grasp: vec!["tool0".into()],
            arms: Vec::new(),
            meta: botrail_model::CatalogMeta {
                manufacturer: Some("Franka Robotics".into()),
                product: Some("FR3".into()),
                category: Some("manipulator".into()),
                specs: vec![("payload_kg".into(), 3.0), ("reach_mm".into(), 855.0)],
                ..Default::default()
            },
            inner: Box::new(inner),
        };
        let scene = Scene::new(Arc::new(model));
        let bom = scene.bom();
        assert_eq!(bom.rows[0].manufacturer.as_deref(), Some("Franka Robotics"));
        assert_eq!(bom.rows[0].model.as_deref(), Some("FR3"));
        assert_eq!(bom.rows[0].category, "manipulator");
        assert_eq!(
            bom.rows[0].catalog.as_ref().map(|c| c.display()),
            Some("franka/fr/fr3/r1@deadbeef".to_string())
        );
        assert_eq!(bom.total("reach_mm"), Some(855.0));

        let json = scene.to_project().to_json();
        assert!(
            json.contains("\"manufacturer\": \"Franka Robotics\""),
            "{json}"
        );
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(reloaded.bom(), bom);
        // Grasp frames ride the provenance record and resolve on reload.
        let rm = &reloaded.robots()[0].model;
        assert_eq!(rm.grasp_links, vec![rm.link_index("tool0").unwrap()]);
        // Files written before the identity fields existed still load;
        // the line then carries the id and revision only.
        let mut old: serde_json::Value = serde_json::from_str(&json).unwrap();
        for key in ["manufacturer", "product", "category", "specs"] {
            old["robots"][0]["source"]
                .as_object_mut()
                .unwrap()
                .remove(key);
        }
        let legacy = Scene::from_project(
            &ProjectFile::from_json(&serde_json::to_string(&old).unwrap()).unwrap(),
        )
        .unwrap();
        let row = &legacy.bom().rows[0];
        assert!(row.manufacturer.is_none());
        assert_eq!(
            row.catalog.as_ref().map(|c| c.id.clone()),
            Some("franka/fr/fr3/r1".to_string())
        );
    }

    #[test]
    fn project_roundtrip_preserves_everything() {
        let mut scene = sample_scene();
        scene.set_robot_base_pose(Isometry3::translation(0.5, -0.2, 0.8));
        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();

        assert_eq!(reloaded.robot().name, scene.robot().name);
        assert_eq!(reloaded.joint_positions(), scene.joint_positions());
        let base = reloaded.robot_base_pose();
        assert!((base.translation.vector - Vector3::new(0.5, -0.2, 0.8)).norm() < 1e-12);
        assert_eq!(reloaded.obstacles().len(), 1);
        assert_eq!(reloaded.obstacles()[0].name, "wall");
        assert_eq!(reloaded.obstacles()[0].color, Some([0.2, 0.4, 0.6]));
        // Appearance survives the round trip in both channels: a project
        // that comes back grey and matte has not been reloaded.
        assert_eq!(
            reloaded.obstacles()[0].material,
            Some(crate::Material::new(0.8, 0.3))
        );
        assert_eq!(reloaded.motions().len(), 1);
        let motion = &reloaded.motions()[0];
        assert_eq!(motion.name, "main");
        assert_eq!(motion.segments.len(), 2);
        assert_eq!(motion.segments[1].kind, SegmentKind::CartesianLine);
        assert!(matches!(
            motion.segments[0].constraints[0],
            Constraint::OrientationCone { angle, .. } if (angle - 0.8).abs() < 1e-12
        ));
        // The reloaded scene still collision-checks: the collider was rebuilt
        // from the project, so it agrees with the original both on the
        // colliding pairs and on the clearance — and a `None` clearance would
        // mean it came back with no obstacle geometry at all.
        assert_eq!(reloaded.check_collisions(), scene.check_collisions());
        let clearance = reloaded
            .min_obstacle_distance()
            .expect("the rebuilt collider lost its obstacles");
        assert!((clearance - scene.min_obstacle_distance().unwrap()).abs() < 1e-12);
    }

    /// A vehicle's gears — the reverse speed, the corner preference and a
    /// station's arrival gear — survive the project file and come back
    /// out of the generated Python as the kwargs that set them.
    #[test]
    fn vehicle_gears_roundtrip_and_generate_python() {
        use crate::seq::{Device, DeviceKind, Drive, Gear, VehiclePath};
        let mut scene = sample_scene();
        scene.upsert_device(Device {
            name: "agf".into(),
            kind: DeviceKind::Vehicle {
                wheels: Vec::new(),
                path: VehiclePath {
                    waypoints: vec![
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        nalgebra::Point3::new(2.0, 0.0, 0.0),
                        nalgebra::Point3::new(2.0, 1.0, 0.0),
                    ],
                    stations: vec![("charger".into(), 0), ("bay".into(), 2)],
                    ring: false,
                    arrivals: vec![
                        ("bay".into(), Gear::Forward),
                        ("charger".into(), Gear::Reverse),
                    ],
                },
                body: Vec::new(),
                speed: 0.3,
                turn_speed: 0.8,
                start: "charger".into(),
                drive: Drive::Differential {
                    allow_reverse: true,
                    max_grade: None,
                    reverse_speed: Some(2.2),
                    prefer: Gear::Reverse,
                },
                tray: None,
                members: Vec::new(),
            },
        });
        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        let device = reloaded.devices().iter().find(|d| d.name == "agf").unwrap();
        let DeviceKind::Vehicle { path, drive, .. } = &device.kind else {
            panic!("not a vehicle");
        };
        assert_eq!(path.arrival("bay"), Some(Gear::Forward));
        assert_eq!(path.arrival("charger"), Some(Gear::Reverse));
        assert!(matches!(
            drive,
            Drive::Differential { allow_reverse: true, reverse_speed: Some(v), prefer: Gear::Reverse, .. }
                if (*v - 2.2).abs() < 1e-12
        ));
        let py = generate_python(&reloaded.to_project());
        assert!(
            py.contains("allow_reverse=True, reverse_speed=2.2, prefer=\"reverse\""),
            "{py}"
        );
        assert!(
            py.contains("arrive={\"charger\": \"reverse\", \"bay\": \"forward\"}"),
            "{py}"
        );
        // The historic default writes none of it.
        let mut scene = sample_scene();
        scene.upsert_device(Device {
            name: "agv".into(),
            kind: DeviceKind::Vehicle {
                wheels: Vec::new(),
                path: VehiclePath {
                    waypoints: vec![
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        nalgebra::Point3::new(1.0, 0.0, 0.0),
                    ],
                    stations: vec![("a".into(), 0)],
                    ring: false,
                    arrivals: Vec::new(),
                },
                body: Vec::new(),
                speed: 0.5,
                turn_speed: 1.0,
                start: "a".into(),
                drive: Drive::default(),
                tray: None,
                members: Vec::new(),
            },
        });
        let py = generate_python(&scene.to_project());
        assert!(
            !py.contains("reverse_speed") && !py.contains("prefer") && !py.contains("arrive"),
            "{py}"
        );
        assert!(!scene.to_project().to_json().contains("\"prefer\""));
    }

    #[test]
    fn attachments_roundtrip_and_generate_python() {
        let mut scene = sample_scene();
        scene
            .add_obstacle(
                "held",
                Geometry::Sphere { radius: 0.02 },
                Isometry3::translation(0.2, 0.0, 0.4),
            )
            .unwrap();
        let tcp = scene.robot().links[scene.robot().default_tcp_link()]
            .name
            .clone();
        scene.attach_obstacle("held", None, None).unwrap();
        let saved_grasp = scene.attachment("held").unwrap().grasp;

        let json = scene.to_project().to_json();
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        let att = reloaded.attachment("held").expect("attachment survives");
        assert_eq!(reloaded.robot().links[att.link].name, tcp);
        assert!(
            (att.grasp.translation.vector - saved_grasp.translation.vector).norm() < 1e-12
                && att.grasp.rotation.angle_to(&saved_grasp.rotation) < 1e-12
        );
        // The reloaded held obstacle still rides the arm.
        assert_eq!(
            reloaded.check_collisions().len(),
            scene.check_collisions().len()
        );

        let code = generate_python(&scene.to_project());
        assert!(
            code.contains(&format!("scene.attach(\"held\", link=\"{tcp}\"")),
            "missing attach line:\n{code}"
        );

        // A project referencing a link the robot doesn't have is rejected.
        let mut bad = scene.to_project();
        bad.obstacles[1].attached_to.as_mut().unwrap().link = "phantom".into();
        let mut other = Scene::new(scene.robot().clone());
        assert!(matches!(
            other.apply_project(&bad),
            Err(ProjectError::Incompatible(_))
        ));
    }

    #[test]
    fn sequences_and_signals_roundtrip_and_generate_python() {
        let mut scene = sample_scene();
        scene.define_signal("armed", true);
        scene
            .upsert_sensor(crate::seq::Sensor {
                name: "eye".into(),
                kind: crate::seq::SensorKind::Zone {
                    pose: Isometry3::translation(0.3, 0.0, 0.5),
                    size: Vector3::new(0.1, 0.1, 0.1),
                },
                watch: crate::seq::SensorWatch::AllObjects,
                mount: None,
                ids: None,
            })
            .unwrap();
        scene.upsert_sequence(crate::seq::Sequence {
            name: "cycle".into(),
            steps: vec![
                crate::seq::Step {
                    name: "run".into(),
                    actions: vec![crate::seq::Action::StartMotion {
                        motion: "main".into(),
                    }],
                    transition: crate::seq::Condition::All(vec![
                        crate::seq::Condition::Done,
                        crate::seq::Condition::Signal {
                            name: "armed".into(),
                            value: true,
                        },
                    ]),
                    select: Vec::new(),
                },
                crate::seq::Step {
                    name: "wait".into(),
                    actions: vec![crate::seq::Action::Set {
                        signal: "armed".into(),
                        value: false,
                    }],
                    transition: crate::seq::Condition::Elapsed { seconds: 0.5 },
                    select: Vec::new(),
                },
                crate::seq::Step {
                    name: "next part".into(),
                    actions: vec![],
                    transition: crate::seq::Condition::Rising {
                        name: "armed".into(),
                    },
                    select: Vec::new(),
                },
                crate::seq::Step {
                    name: "judge".into(),
                    actions: vec![],
                    transition: crate::seq::Condition::Immediately,
                    select: vec![
                        crate::seq::SelectArm {
                            condition: crate::seq::Condition::Signal {
                                name: "armed".into(),
                                value: true,
                            },
                            steps: vec![crate::seq::Step {
                                name: "disarm".into(),
                                actions: vec![crate::seq::Action::Set {
                                    signal: "armed".into(),
                                    value: false,
                                }],
                                transition: crate::seq::Condition::Immediately,
                                select: Vec::new(),
                            }],
                        },
                        crate::seq::SelectArm {
                            condition: crate::seq::Condition::Falling {
                                name: "armed".into(),
                            },
                            steps: vec![],
                        },
                    ],
                },
            ],
        });

        let robot = scene.robots()[0].name.clone();
        scene
            .upsert_scenario(crate::seq::Scenario {
                name: "disarmed".into(),
                signals: vec![("armed".into(), false)],
                obstacles: vec![("wall".into(), Isometry3::translation(0.5, 0.0, 0.45))],
                joints: vec![(robot.clone(), vec![0.1, 0.0, 0.0, 0.0, 0.0, 0.0])],
                faults: vec![
                    crate::seq::Fault {
                        target: "armed".into(),
                        kind: crate::seq::FaultKind::StuckAt(true),
                    },
                    crate::seq::Fault {
                        target: "eye".into(),
                        kind: crate::seq::FaultKind::Open,
                    },
                ],
            })
            .unwrap();

        let json = scene.to_project().to_json();
        let doc: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(
            doc["scenarios"][0]["faults"],
            serde_json::json!([
                {"kind": "stuck", "target": "armed", "value": true},
                {"kind": "open", "target": "eye"}
            ])
        );
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(reloaded.signals().len(), 1);
        assert!(reloaded.signals()[0].initial);
        // Scenarios survive the round trip and still apply.
        assert_eq!(reloaded.scenarios().len(), 1);
        let mut applied = reloaded.clone();
        applied.apply_scenario("disarmed").unwrap();
        assert!(!applied.signals()[0].initial);
        // The faults came back and resolved: the open eye reads low (nothing bound).
        assert_eq!(
            applied.forced_inputs(),
            &[("armed".to_string(), true), ("eye".to_string(), false)]
        );
        assert!(
            reloaded.forced_inputs().is_empty(),
            "the live scene never carries forces"
        );
        assert!((applied.obstacles()[0].pose.translation.x - 0.5).abs() < 1e-9);
        assert!((applied.joint_positions()[0] - 0.1).abs() < 1e-9);
        let seq = reloaded.sequence("cycle").expect("sequence survives");
        assert_eq!(seq.steps.len(), 4);
        assert!(matches!(
            &seq.steps[0].transition,
            crate::seq::Condition::All(cs) if cs.len() == 2
        ));
        // Edges and branch arms make the round trip intact.
        assert!(matches!(
            &seq.steps[2].transition,
            crate::seq::Condition::Rising { name } if name == "armed"
        ));
        assert_eq!(seq.steps[3].select.len(), 2);
        assert_eq!(seq.steps[3].select[0].steps.len(), 1);
        assert!(seq.steps[3].select[1].steps.is_empty());

        let code = generate_python(&scene.to_project());
        for needle in [
            "scene.define_signal(\"armed\", initial=True)",
            "sequence = scene.sequence(\"cycle\")",
            "bt.seq.motion(\"main\")",
            "bt.seq.all_of(bt.seq.done(), bt.seq.signal(\"armed\", True))",
            "bt.seq.set_signal(\"armed\", False)",
            "bt.seq.elapsed(0.5)",
            "bt.seq.rising(\"armed\")",
            "sel = sequence.select(\"judge\")",
            "arm = sel.when(bt.seq.signal(\"armed\", True))",
            "arm.step(\"disarm\", actions=[bt.seq.set_signal(\"armed\", False)], \
             transition=bt.seq.immediately())",
            "arm = sel.when(bt.seq.falling(\"armed\"))",
            "scene.add_scenario(\"disarmed\", signals={\"armed\": False}, \
             obstacles={\"wall\": ((0.5, 0.0, 0.45), \
             (0.0, 0.0, 0.0, 1.0))}, joints={",
            "]}, faults=[bt.io.stuck(\"armed\", True), bt.io.open(\"eye\")])",
        ] {
            assert!(code.contains(needle), "missing `{needle}`:\n{code}");
        }

        // Older projects without the fields still read.
        let mut bare: serde_json::Value = serde_json::from_str(&json).unwrap();
        bare.as_object_mut().unwrap().remove("sequences");
        bare.as_object_mut().unwrap().remove("signals");
        let project = ProjectFile::from_json(&bare.to_string()).unwrap();
        assert!(project.sequences.is_empty() && project.signals.is_empty());
    }

    #[test]
    fn v1_project_reads_with_identity_base() {
        // A minimal v1 file (flat robot_urdf, no robots list).
        let v1 = serde_json::json!({
            "version": 1,
            "robot_urdf": ARM,
            "joint_positions": [0.1, 0.2, -0.3, 0.0, 0.4, 0.0],
            "obstacles": [],
            "motions": [],
        })
        .to_string();
        let project = ProjectFile::from_json(&v1).unwrap();
        assert_eq!(project.version, PROJECT_VERSION);
        let scene = Scene::from_project(&project).unwrap();
        assert_eq!(scene.robot_base_pose(), &Isometry3::identity());
        assert_eq!(scene.joint_positions()[1], 0.2);
    }

    #[test]
    fn version_mismatch_is_rejected() {
        let mut project = sample_scene().to_project();
        project.version = 99;
        let json = project.to_json();
        assert!(matches!(
            ProjectFile::from_json(&json),
            Err(ProjectError::Version(99))
        ));
    }

    #[test]
    fn empty_robot_lists_load_as_a_robotless_scene() {
        // `robots: []` is a working cell (a conveyor line, an AGV loop) —
        // it loads, applies, and regenerates as `bt.Scene()`. Built from an
        // actually robot-less scene: one with robot-addressed leftovers is
        // a hand-edit, and the generator merely degrades on those.
        let mut scene = Scene::empty();
        scene
            .add_obstacle(
                "bench",
                botrail_model::Geometry::Box {
                    size: Vector3::new(0.5, 0.5, 0.5),
                },
                Isometry3::translation(1.0, 0.0, 0.25),
            )
            .unwrap();
        let json = scene.to_project().to_json();
        let back = ProjectFile::from_json(&json).unwrap();
        let rebuilt = Scene::from_project(&back).unwrap();
        assert!(rebuilt.robots().is_empty());
        assert_eq!(rebuilt.obstacles().len(), 1);
        let code = generate_python(&back);
        assert!(code.contains("scene = bt.Scene()\n"), "{code}");
        assert!(code.contains("scene.add_box(\"bench\""), "{code}");
    }

    #[test]
    fn robot_count_and_duplicate_names_are_checked() {
        let mut project = sample_scene().to_project();
        project.robots.push(project.robots[0].clone());
        // Two robots into a one-robot scene: count mismatch.
        let mut scene = sample_scene();
        assert!(matches!(
            scene.apply_project(&project),
            Err(ProjectError::Incompatible(_))
        ));
        // Duplicate instance names are rejected.
        let mut scene = sample_scene();
        scene.add_robot(
            scene.robot().clone(),
            None,
            Isometry3::translation(2.0, 0.0, 0.0),
        );
        assert!(matches!(
            scene.apply_project(&project),
            Err(ProjectError::Incompatible(_))
        ));
    }

    #[test]
    fn multi_robot_projects_round_trip() {
        let mut scene = sample_scene();
        scene.add_robot(
            scene.robot().clone(),
            Some("second"),
            Isometry3::translation(2.0, 0.0, 0.0),
        );
        scene
            .set_joint_positions_for(1, vec![0.3, -0.2, 0.1, 0.0, 0.0, 0.6])
            .unwrap();
        // A motion owned by the second robot, and a grasp by it.
        scene
            .add_segment_for(
                1,
                "second_move",
                Segment {
                    kind: SegmentKind::Joint,
                    goal_positions: vec![0.0; 6],
                    constraints: vec![],
                },
            )
            .unwrap();
        scene
            .add_obstacle(
                "held",
                Geometry::Sphere { radius: 0.02 },
                Isometry3::translation(2.0, 0.0, 0.8),
            )
            .unwrap();
        scene.attach_obstacle_to(1, "held", None, None).unwrap();

        let project = scene.to_project();
        assert_eq!(project.robots.len(), 2);
        assert_eq!(project.robots[1].name.as_deref(), Some("second"));
        assert_eq!(project.robots[1].base_pose.position, [2.0, 0.0, 0.0]);
        assert_eq!(project.robots[1].joint_positions[5], 0.6);
        let motion = project
            .motions
            .iter()
            .find(|m| m.name == "second_move")
            .unwrap();
        assert_eq!(motion.robot.as_deref(), Some("second"));

        let reloaded =
            Scene::from_project(&ProjectFile::from_json(&project.to_json()).unwrap()).unwrap();
        assert_eq!(reloaded.robots().len(), 2);
        assert_eq!(reloaded.robots()[1].name, "second");
        assert_eq!(reloaded.robots()[1].base_pose().translation.vector.x, 2.0);
        assert_eq!(reloaded.robots()[1].joint_positions()[5], 0.6);
        let motion = reloaded
            .motions()
            .iter()
            .find(|m| m.name == "second_move")
            .unwrap();
        assert_eq!(motion.robot, 1);
        let att = reloaded.attachment("held").unwrap();
        assert_eq!(att.robot, 1);
        // The generated script re-addresses each robot by name.
        let script = generate_python(&project);
        assert!(script.contains("scene.add_robot(robot_2, name=\"second\""));
        assert!(script.contains("robot=\"second\""));
    }

    #[test]
    fn apply_project_replaces_state_and_checks_dof() {
        let scene = sample_scene();
        let project = scene.to_project();

        let mut other = Scene::new(scene.robot().clone());
        other
            .add_obstacle(
                "old",
                Geometry::Sphere { radius: 0.05 },
                Isometry3::translation(1.0, 0.0, 0.0),
            )
            .unwrap();
        other.apply_project(&project).unwrap();
        assert_eq!(other.obstacles().len(), 1);
        assert_eq!(other.obstacles()[0].name, "wall");
        assert_eq!(other.motions().len(), 1);

        let mut bad = project.clone();
        bad.robots[0].joint_positions = vec![0.0; 3];
        assert!(matches!(
            other.apply_project(&bad),
            Err(ProjectError::Incompatible(_))
        ));
    }

    #[test]
    fn a_finish_survives_the_project_and_its_python_and_an_unknown_one_is_dropped() {
        let mut scene = sample_scene();
        scene
            .set_obstacle_material(
                "wall",
                Some(crate::Material::new(0.0, 0.65).with_finish(Some(crate::Finish::Wood))),
            )
            .unwrap();
        let project = scene.to_project();
        let json = project.to_json();
        assert!(json.contains("\"finish\"") && json.contains("\"wood\""));
        let reloaded = Scene::from_project(&ProjectFile::from_json(&json).unwrap()).unwrap();
        assert_eq!(
            reloaded.obstacles()[0].material.and_then(|m| m.finish),
            Some(crate::Finish::Wood)
        );
        assert!(generate_python(&project).contains(
            "scene.set_obstacle_material(\"wall\", metalness=0, roughness=0.65, finish=\"wood\")"
        ));
        // A finish this build has no picture for is not an error: the
        // material stays, the pattern goes.
        let newer = json.replace("\"wood\"", "\"marble\"");
        let reloaded = Scene::from_project(&ProjectFile::from_json(&newer).unwrap()).unwrap();
        assert_eq!(
            reloaded.obstacles()[0].material,
            Some(crate::Material::new(0.0, 0.65))
        );
    }

    #[test]
    fn generated_python_contains_the_full_recipe() {
        let mut scene = sample_scene();
        scene.set_robot_base_pose(Isometry3::translation(1.0, 0.0, 0.0));
        let code = generate_python(&scene.to_project());
        for needle in [
            "import botrail as bt",
            "bt.Robot.from_urdf_string(URDF)",
            "base_position=(1.0, 0.0, 0.0)",
            "scene.add_box(\"wall\"",
            // Appearance is part of the recipe: a rebuild that loses it
            // is not a rebuild.
            "scene.set_obstacle_color(\"wall\", (0.2, 0.4, 0.6))",
            "scene.set_obstacle_material(\"wall\", metalness=0.8, roughness=0.3)",
            "scene.set_joint_positions(",
            "scene.add_segment(\"main\"",
            "kind=\"cartesian_line\"",
            "orientation_cone=(",
            "scene.plan_motion(\"main\")",
            "bt.studio(scene)",
        ] {
            assert!(code.contains(needle), "missing `{needle}`:\n{code}");
        }
        // Identity base stays out of the generated constructor; the
        // instance name stays in.
        let mut plain = sample_scene();
        plain.set_robot_base_pose(Isometry3::identity());
        let code = generate_python(&plain.to_project());
        assert!(!code.contains("base_position="), "{code}");
        assert!(code.contains("scene = bt.Scene(robot, name=\""), "{code}");
    }

    #[test]
    fn generated_previews_wait_for_contacts_and_sequence_motions_wait_for_execution() {
        let mut project = sample_scene().to_project();
        project.allowed_contacts.push(AllowedContactMsg {
            robot: project.robots[0].name.clone().unwrap(),
            link: "base_link".into(),
            obstacle: "wall".into(),
        });
        let code = generate_python(&project);
        assert!(
            code.find("scene.allow_link_obstacle_contact(").unwrap()
                < code.find("trajectory = scene.plan_motion(").unwrap()
        );

        project.sequences.push(crate::wire::SequenceMsg {
            logic: None,
            name: "cycle".into(),
            steps: vec![],
        });
        let code = generate_python(&project);
        assert!(code.contains("scene.add_segment(\"main\""));
        assert!(!code.contains("scene.plan_motion("));
    }

    /// A model's declared cameras (a USD asset's head camera) are mounted
    /// on its links when the robot is added, follow a rename, and a removed
    /// one stays removed: the project restores the camera list as saved,
    /// and the generated script says `remove_camera` after `add_robot`.
    #[test]
    fn declared_cameras_are_mounted_renamed_and_removable() {
        let mut model = RobotModel::from_urdf_str(ARM).unwrap();
        let tip = model.links.len() - 1;
        model.cameras.push(botrail_model::LinkCamera {
            name: "eye".into(),
            link: tip,
            pose: Isometry3::translation(0.0, 0.0, 0.05),
            fov_deg: 60.0,
            resolution: [640, 480],
            near: 0.05,
            far: 10.0,
        });
        let mut scene = Scene::new(Arc::new(model));
        let robot = scene.robots()[0].name.clone();
        let camera = scene
            .cameras()
            .iter()
            .find(|c| c.name == format!("{robot}/eye"))
            .unwrap();
        assert!(
            !camera.body_visible,
            "the robot's own geometry is the housing"
        );
        assert_eq!(
            camera.mount,
            crate::seq::CameraMount::Link {
                robot: robot.clone(),
                link: scene.robot().links[tip].name.clone(),
            }
        );

        // A vision sensor and a part follow the camera through a rename.
        scene.set_sensors(vec![crate::seq::Sensor {
            name: "sees".into(),
            kind: crate::seq::SensorKind::Vision {
                camera: format!("{robot}/eye"),
                detect_range: None,
                occlusion: false,
            },
            watch: crate::seq::SensorWatch::All,
            mount: None,
            ids: None,
        }]);
        scene.rename_robot(0, "left");
        let camera = scene
            .cameras()
            .iter()
            .find(|c| c.name == "left/eye")
            .expect("renamed");
        assert!(
            matches!(&camera.mount, crate::seq::CameraMount::Link { robot, .. } if robot == "left")
        );
        assert!(matches!(
            &scene.sensors()[0].kind,
            crate::seq::SensorKind::Vision { camera, .. } if camera == "left/eye"
        ));

        // Removed on purpose: the file says so and the script replays it.
        scene.set_sensors(Vec::new());
        scene.remove_camera("left/eye").unwrap();
        let project = scene.to_project();
        assert_eq!(project.robots[0].declared_cameras, ["left/eye"]);
        let reloaded = Scene::from_project(&project).unwrap();
        assert!(reloaded.cameras().is_empty());
        let code = generate_python(&project);
        assert!(
            code.contains("scene.remove_camera(\"left/eye\")\n"),
            "{code}"
        );
        // Present, it is authored like any camera — and not removed.
        let mut kept = Scene::new(Arc::new(RobotModel::from_urdf_str(ARM).unwrap()));
        kept.rename_robot(0, "left");
        let code = generate_python(&kept.to_project());
        assert!(!code.contains("remove_camera"), "{code}");
    }
}
