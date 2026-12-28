//! Python bindings for botrail (`botrail._core`).

mod catalog;
mod cloth;
mod hub;
mod rl;
mod rope;
mod server;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use botrail_model::RobotModel;
use botrail_session::SessionHost;
use pyo3::exceptions::{PyIOError, PyTypeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::PyDict;

use hub::SceneHub;

fn model_err(e: botrail_model::ModelError) -> PyErr {
    PyValueError::new_err(e.to_string())
}

/// A parsed robot model (kinematic tree + geometry). Immutable.
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct Robot {
    inner: Arc<RobotModel>,
}

impl Robot {
    /// Every link's pose in the root frame, the joints at `positions` or
    /// all at zero.
    fn fk(&self, positions: Option<Vec<f64>>) -> PyResult<Vec<nalgebra::Isometry3<f64>>> {
        let q = positions.unwrap_or_else(|| vec![0.0; self.inner.dof()]);
        botrail_kin::forward_kinematics(&self.inner, &q)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }
}

#[pymethods]
impl Robot {
    fn _mounting_report_json(&self) -> String {
        serde_json::to_string(&botrail_scene::mounting::report_robot(&self.inner))
            .expect("mounting report")
    }

    /// Script replay restores the declarations saved by the authoring version,
    /// including absent metadata in old projects. Never enrich a saved review
    /// silently from a newly understood field in a pinned catalog package.
    fn _with_catalog_mounting_json(&self, json: &str) -> PyResult<Self> {
        use botrail_model::mounting::{CatalogOrder, CatalogSource, MountingSpec};
        let (mounting, order, sources): (
            Option<MountingSpec>,
            Option<CatalogOrder>,
            Vec<CatalogSource>,
        ) = serde_json::from_str(json)
            .map_err(|e| PyValueError::new_err(format!("catalog mounting snapshot: {e}")))?;
        if let Some(spec) = &mounting {
            spec.validate(&sources, order.as_ref())
                .map_err(PyValueError::new_err)?;
            for face in &spec.interfaces {
                if self.inner.link_index(&face.frame).is_none() {
                    return Err(PyValueError::new_err(format!(
                        "mounting frame `{}` does not exist",
                        face.frame
                    )));
                }
            }
        }
        let mut model = (*self.inner).clone();
        let botrail_model::RobotSource::Catalog { meta, .. } = &mut model.source else {
            return Err(PyValueError::new_err(
                "catalog mounting snapshot requires a catalog model",
            ));
        };
        meta.mounting = mounting;
        meta.order = order;
        meta.sources = sources;
        Ok(Self {
            inner: Arc::new(model),
        })
    }

    /// Loads a robot from a URDF file. Mesh paths are resolved relative to
    /// the file; `package://` URIs are resolved heuristically.
    #[staticmethod]
    fn from_urdf(path: PathBuf) -> PyResult<Self> {
        Ok(Robot {
            inner: Arc::new(RobotModel::from_urdf_file(&path).map_err(model_err)?),
        })
    }

    #[staticmethod]
    fn from_urdf_string(xml: &str) -> PyResult<Self> {
        Ok(Robot {
            inner: Arc::new(RobotModel::from_urdf_str(xml).map_err(model_err)?),
        })
    }

    /// Expands a Xacro file (no ROS required) and loads the resulting URDF.
    #[staticmethod]
    fn from_xacro(path: PathBuf) -> PyResult<Self> {
        Ok(Robot {
            inner: Arc::new(RobotModel::from_xacro_file(&path).map_err(model_err)?),
        })
    }

    /// Imports a robot from a USD articulation (UsdPhysics joints and rigid
    /// bodies, e.g. Isaac Sim assets). Link/joint names are the prim paths;
    /// revolute limits are converted from degrees, distances from the
    /// stage's `metersPerUnit`, and Y-up stages are re-modeled as Z-up.
    /// `articulation_root` defaults to the first prim carrying
    /// `PhysicsArticulationRootAPI`; `search_paths` resolve external
    /// (`omniverse://`) references against local directories.
    #[staticmethod]
    #[pyo3(signature = (path, articulation_root = None, search_paths = None))]
    fn from_usd(
        path: PathBuf,
        articulation_root: Option<String>,
        search_paths: Option<Vec<PathBuf>>,
    ) -> PyResult<Self> {
        let imported = botrail_usd::import_robot(
            &path,
            &botrail_usd::RobotImportOptions {
                search_paths: search_paths.unwrap_or_default(),
                articulation_root,
                ..Default::default()
            },
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        for warning in &imported.warnings {
            eprintln!("botrail: usd robot import: {warning}");
        }
        Ok(Robot {
            inner: Arc::new(imported.model),
        })
    }

    /// Loads a robot or tool from the botrail model catalog (the Hugging
    /// Face dataset `botrail/botrail-catalog`) by id — exact
    /// (`robotiq/2f/2f-85/r1`) or any unambiguous shorthand (`2f-85`,
    /// `robotiq/2f-85`). Needs the optional dependency `huggingface_hub`
    /// (`pip install botrail[catalog]`).
    ///
    /// `revision` pins a dataset commit SHA; without it the newest catalog
    /// is fetched and the resolved SHA is recorded in the robot's source,
    /// so saved projects and generated scripts replay bit-identically.
    /// Downloads land in the standard Hugging Face cache. `format` forces
    /// `"urdf"` or `"usd"`; by default the URDF is preferred. A TCP the
    /// package manifest declares (`frames.tcp_default`) becomes `tcp_link`.
    /// Packages distributed as `recipe_only`/`metadata_only` raise with a
    /// pointer to building them locally.
    #[staticmethod]
    #[pyo3(signature = (id, revision = None, format = None))]
    fn from_catalog(
        py: Python<'_>,
        id: &str,
        revision: Option<&str>,
        format: Option<&str>,
    ) -> PyResult<Self> {
        Ok(Robot {
            inner: catalog::robot_from_catalog(py, id, revision, format)?,
        })
    }

    /// Loads a locally built catalog package directory containing manifest.yaml.
    /// Preserves its product ID, frames, BOM and mounting declarations. The
    /// revision is local-sha256:<digest of package files>, not a Hub commit.
    /// Needs PyYAML (included in botrail[catalog]); no network request is made.
    /// Save a project to bundle its geometry for portable, offline replay.
    #[staticmethod]
    #[pyo3(signature = (path, format = None, *, catalog_root = None))]
    fn from_package(
        py: Python<'_>,
        path: PathBuf,
        format: Option<&str>,
        catalog_root: Option<PathBuf>,
    ) -> PyResult<Self> {
        Ok(Self {
            inner: Arc::new(catalog::from_package(
                py,
                &path,
                format,
                catalog_root.as_deref(),
            )?),
        })
    }

    /// Restore an embedded local package source in a generated project script.
    #[staticmethod]
    fn _from_source_json(json: &str) -> PyResult<Self> {
        let source = serde_json::from_str(json)
            .map_err(|e| PyValueError::new_err(format!("robot source: {e}")))?;
        let import_usd = |path: &str, articulation_root: &str| {
            botrail_usd::import_robot(
                std::path::Path::new(path),
                &botrail_usd::RobotImportOptions {
                    articulation_root: Some(articulation_root.to_string()),
                    ..Default::default()
                },
            )
            .map(|imported| imported.model)
            .map_err(|e| e.to_string())
        };
        let model = botrail_scene::project::model_from_source(&source, &import_usd)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(Self {
            inner: Arc::new(model),
        })
    }

    #[getter]
    fn name(&self) -> String {
        self.inner.name.clone()
    }

    #[getter]
    fn dof(&self) -> usize {
        self.inner.dof()
    }

    /// Actuated joint names in `q`-vector order.
    #[getter]
    fn joint_names(&self) -> Vec<String> {
        self.inner
            .actuated_joint_names()
            .into_iter()
            .map(str::to_string)
            .collect()
    }

    /// Per actuated joint: `(lower, upper)` or `None` for continuous joints.
    #[getter]
    fn joint_limits(&self) -> Vec<Option<(f64, f64)>> {
        self.inner.actuated_joint_limits()
    }

    /// Joints that follow another joint (URDF `<mimic>`, USD
    /// `PhysxMimicJointAPI`) instead of carrying a DOF of their own:
    /// `{joint: (source joint, multiplier, offset)}`. Their value is
    /// `multiplier * <source position> + offset`, and they never appear in
    /// `joint_names` or in a joint position vector.
    #[getter]
    fn mimic_joints(&self) -> BTreeMap<String, (String, f64, f64)> {
        self.inner
            .mimic_joints()
            .into_iter()
            .map(|ji| {
                let joint = &self.inner.joints[ji];
                let mimic = joint.mimic.expect("listed as a mimic joint");
                (
                    joint.name.clone(),
                    (
                        self.inner.joints[mimic.source_joint].name.clone(),
                        mimic.multiplier,
                        mimic.offset,
                    ),
                )
            })
            .collect()
    }

    /// Value of every joint at `positions`, keyed by joint name: the DOF
    /// value for actuated joints, the mimic relation for driven ones, and
    /// 0 for fixed joints.
    fn joint_values(&self, positions: Vec<f64>) -> PyResult<BTreeMap<String, f64>> {
        if positions.len() != self.inner.dof() {
            return Err(PyValueError::new_err(format!(
                "expected {} joint positions, got {}",
                self.inner.dof(),
                positions.len()
            )));
        }
        Ok(self
            .inner
            .joints
            .iter()
            .zip(self.inner.joint_values(&positions))
            .map(|(joint, value)| (joint.name.clone(), value))
            .collect())
    }

    #[getter]
    fn link_names(&self) -> Vec<String> {
        self.inner.links.iter().map(|l| l.name.clone()).collect()
    }

    /// Where every link's frame stands with the joints at `positions` (all
    /// at zero without), in the robot's root frame: `{link: (position,
    /// quaternion_xyzw)}`.
    #[pyo3(signature = (positions=None))]
    fn link_poses(
        &self,
        positions: Option<Vec<f64>>,
    ) -> PyResult<BTreeMap<String, hub::PoseArrays>> {
        let poses = self.fk(positions)?;
        Ok(self
            .inner
            .links
            .iter()
            .zip(&poses)
            .map(|(link, pose)| (link.name.clone(), pose_arrays(pose)))
            .collect())
    }

    /// What each link is drawn from, with the joints at `positions` (all at
    /// zero without): one entry per visual shape — its `link`, where the
    /// shape stands in the robot's root frame (`position`, `quaternion`
    /// xyzw) and, for a robot read from USD, the gprim it is drawn from as
    /// `asset = (file, prim path, transform)` — the arguments of
    /// `Scene.set_obstacle_visual_asset`, so the picture of a link can be
    /// bound to something else that stands where the link does. `asset` is
    /// `None` for a primitive or a mesh file (a URDF robot).
    #[pyo3(signature = (positions=None))]
    fn visuals<'py>(
        &self,
        py: Python<'py>,
        positions: Option<Vec<f64>>,
    ) -> PyResult<Vec<Bound<'py, PyDict>>> {
        let poses = self.fk(positions)?;
        let mut out = Vec::new();
        for (link, pose) in self.inner.links.iter().zip(&poses) {
            for shape in &link.visuals {
                let (position, quaternion) = pose_arrays(&(pose * shape.origin));
                let d = PyDict::new(py);
                d.set_item("link", &link.name)?;
                d.set_item("position", position)?;
                d.set_item("quaternion", quaternion)?;
                d.set_item(
                    "asset",
                    shape.visual_asset.as_ref().map(|asset| {
                        (
                            asset.path.to_string_lossy().into_owned(),
                            asset.prim_path.clone(),
                            asset.transform.to_vec(),
                        )
                    }),
                )?;
                out.push(d);
            }
        }
        Ok(out)
    }

    /// Default end-effector link name: the TCP declared by a tool
    /// attachment or catalog manifest when present, otherwise the deepest
    /// leaf in the kinematic tree. A robot declared to have several arms
    /// has no single TCP — ask `group(name).tip`.
    #[getter]
    fn tcp_link(&self) -> PyResult<String> {
        let groups = self.inner.groups();
        if groups.len() > 1 && !self.inner.groups_are_derived() {
            return Err(PyValueError::new_err(format!(
                "the robot has several arms ({:?}); use group(name).tip",
                groups.iter().map(|g| g.name.as_str()).collect::<Vec<_>>()
            )));
        }
        Ok(self.inner.links[self.inner.default_tcp_link()].name.clone())
    }

    /// Declared tool-mounting face (catalog `frames.flange_frame`; after
    /// `attach_tool`, the mounted tool's onward flange if it has one).
    /// `attach_tool` uses it when `flange` is omitted.
    #[getter]
    fn flange_link(&self) -> Option<String> {
        self.inner
            .flange_link
            .map(|i| self.inner.links[i].name.clone())
    }

    /// Declared mounting face when this model is a tool (catalog
    /// `frames.mount_frame`). `attach_tool` uses it when `mount` is
    /// omitted, falling back to the tool's root link.
    #[getter]
    fn mount_link(&self) -> Option<String> {
        self.inner
            .mount_link
            .map(|i| self.inner.links[i].name.clone())
    }

    /// Declared grasp-surface frames (catalog `frames.grasp_frames`): the
    /// fingertips of a hand, the pads of a gripper — where the product
    /// says it holds things. Empty when the source declares none; after
    /// `attach_tool` the mounted tool's ride along.
    #[getter]
    fn grasp_frames(&self) -> Vec<String> {
        self.inner
            .grasp_links
            .iter()
            .map(|&i| self.inner.links[i].name.clone())
            .collect()
    }

    /// The planning groups — the arms — by name: what every `group=`
    /// argument addresses. A single-arm robot has one (`"arm"`, every
    /// joint, tipped at `tcp_link`); a dual-arm robot has one per arm.
    /// Declared by the catalog manifest or `define_group`, else read off
    /// the kinematic tree: each moving branch of a body is a group, tipped
    /// at the branch's own tool mount rather than at a fingertip.
    #[getter]
    fn groups(&self) -> Vec<String> {
        self.inner.groups().into_iter().map(|g| g.name).collect()
    }

    /// One planning group: its joints, tip (TCP) link, flange and base.
    fn group(&self, name: &str) -> PyResult<Group> {
        let groups = self.inner.groups();
        let names: Vec<&str> = groups.iter().map(|g| g.name.as_str()).collect();
        let found = groups
            .iter()
            .find(|g| g.name == name)
            .cloned()
            .ok_or_else(|| {
                PyValueError::new_err(format!("unknown group `{name}`; groups: {names:?}"))
            })?;
        Ok(Group::from_model(&self.inner, found))
    }

    /// Declares (or redeclares, by name) a planning group and returns the
    /// robot carrying it; this robot is not modified. `tip` is the link a
    /// motion of the group places — an arm's TCP. `joints` names the
    /// actuated joints it drives; omitted, they are the joints on `tip`'s
    /// chain minus those of any group tipped above it (a waist declared as
    /// a group of its own stays out of the arm). `flange` names the arm's
    /// tool-mounting face, which `attach_tool(..., group=)` uses.
    ///
    /// The first declaration replaces the derived groups outright: from
    /// then on the declaration is the truth, and an arm not declared is
    /// not a group.
    ///
    /// ```python
    /// robot = robot.define_group("left", tip="left_ee_link",
    ///                            joints=[f"left_joint{i}" for i in range(1, 8)])
    /// ```
    #[pyo3(signature = (name, tip, joints = None, flange = None))]
    fn define_group(
        &self,
        name: &str,
        tip: &str,
        joints: Option<Vec<String>>,
        flange: Option<&str>,
    ) -> PyResult<Robot> {
        let joints: Option<Vec<&str>> = joints
            .as_ref()
            .map(|list| list.iter().map(String::as_str).collect());
        Ok(Robot {
            inner: Arc::new(
                self.inner
                    .define_group(name, tip, joints.as_deref(), flange)
                    .map_err(model_err)?,
            ),
        })
    }

    /// Declares link pairs that may touch — an SRDF's `disable_collisions`
    /// — and returns the robot with them added; the input is not modified.
    /// A scene already allows adjacent links and pairs that touch in nearly
    /// every pose on its own; this is for what only the machine's maker can
    /// say: the bulky torso capsules of a whole-body machine overlap in
    /// *most* poses, and that is the design. A catalog package carries its
    /// own (`self_collision.allowed_pairs`).
    ///
    /// ```python
    /// robot = robot.allow_collisions([("link_torso_2", "link_torso_4")])
    /// ```
    fn allow_collisions(&self, pairs: Vec<(String, String)>) -> PyResult<Robot> {
        let refs: Vec<(&str, &str)> = pairs
            .iter()
            .map(|(a, b)| (a.as_str(), b.as_str()))
            .collect();
        Ok(Robot {
            inner: Arc::new(self.inner.allow_collisions(&refs).map_err(model_err)?),
        })
    }

    /// The link pairs declared to be allowed to touch, by name: the
    /// package's own and those added with `allow_collisions`.
    #[getter]
    fn allowed_collisions(&self) -> Vec<(String, String)> {
        self.inner
            .allowed_collisions
            .iter()
            .map(|&(i, j)| {
                (
                    self.inner.links[i].name.clone(),
                    self.inner.links[j].name.clone(),
                )
            })
            .collect()
    }

    /// Bolts `part` — a manipulator — onto this robot's link `at` as an
    /// arm of its own, and returns the composite; neither input is
    /// modified. The part's root goes on `at` at the offset; `prefix`
    /// namespaces its link and joint names (required when the names
    /// collide — two of the same arm). The arm becomes a planning group
    /// named `group` (the prefix without its trailing `_` by default) with
    /// the part's TCP and flange, so tools then attach per arm:
    /// `attach_tool(gripper, group="left")`. See `dual_arm` for the
    /// two-arm shorthand.
    #[pyo3(signature = (part, at, offset_position = None, offset_quaternion = None, prefix = None, group = None))]
    fn mount(
        &self,
        part: &Robot,
        at: &str,
        offset_position: Option<[f64; 3]>,
        offset_quaternion: Option<[f64; 4]>,
        prefix: Option<&str>,
        group: Option<&str>,
    ) -> PyResult<Robot> {
        let offset = pose_from(offset_position.unwrap_or([0.0; 3]), offset_quaternion);
        Ok(Robot {
            inner: Arc::new(
                self.inner
                    .mount(
                        &part.inner,
                        at,
                        offset,
                        prefix,
                        botrail_model::MountRole::Arm,
                        group,
                    )
                    .map_err(model_err)?,
            ),
        })
    }

    /// Two arms on one body, as a single robot with the groups `left` and
    /// `right` (link and joint names prefixed `left_` / `right_`): the
    /// dual-arm a single controller drives. `body` is the torso the arms
    /// bolt to — omitted, a bare frame named after the left arm — and
    /// `left_mount` / `right_mount` name the body links the arm roots go
    /// on (the body's root by default) at the given poses. Tools then
    /// attach per arm: `attach_tool(gripper, group="left")`.
    ///
    /// ```python
    /// ur = bt.Robot.from_catalog("ur5e")
    /// pair = bt.Robot.dual_arm(ur, ur, left_position=(0, 0.3, 0.8), left_quaternion=QL,
    ///                          right_position=(0, -0.3, 0.8), right_quaternion=QR)
    /// pair.groups   # ['left', 'right']
    /// ```
    #[staticmethod]
    #[pyo3(signature = (left, right, left_position = None, left_quaternion = None, right_position = None, right_quaternion = None, body = None, left_mount = None, right_mount = None))]
    #[allow(clippy::too_many_arguments)]
    fn dual_arm(
        left: &Robot,
        right: &Robot,
        left_position: Option<[f64; 3]>,
        left_quaternion: Option<[f64; 4]>,
        right_position: Option<[f64; 3]>,
        right_quaternion: Option<[f64; 4]>,
        body: Option<&Robot>,
        left_mount: Option<&str>,
        right_mount: Option<&str>,
    ) -> PyResult<Robot> {
        let left_at = pose_from(left_position.unwrap_or([0.0; 3]), left_quaternion);
        let right_at = pose_from(right_position.unwrap_or([0.0; 3]), right_quaternion);
        Ok(Robot {
            inner: Arc::new(
                RobotModel::dual_arm(
                    body.map(|b| &*b.inner),
                    &left.inner,
                    &right.inner,
                    left_mount,
                    left_at,
                    right_mount,
                    right_at,
                )
                .map_err(model_err)?,
            ),
        })
    }

    /// Solves inverse kinematics. With `quaternion=None` only the position
    /// is matched. `link` defaults to the TCP link, `seed` to the neutral
    /// configuration. When the seeded solve does not converge, up to
    /// `restarts` further attempts run from deterministically generated
    /// seeds (limits midpoint first, then fixed-seed uniform samples within
    /// the limits) — the same call always returns the same answer. Pass
    /// `restarts=0` to solve strictly from the given seed. Always returns
    /// the best configuration found; check `result.converged`.
    /// `group` names the arm to solve with (its tip is the default `link`);
    /// the joints of any other arm stay at the seed. `centering` is how
    /// strongly a redundant arm's free joints are drawn toward mid-range
    /// once the pose is met (default 0.1): `0` leaves them where the seed
    /// had them, so the answer lands next to the seed — what teaching a
    /// pose from a near one, or a step along a path, wants.
    #[pyo3(signature = (position, quaternion = None, link = None, seed = None, max_iters = 100, restarts = None, group = None, centering = None))]
    #[allow(clippy::too_many_arguments)]
    fn ik(
        &self,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
        link: Option<&str>,
        seed: Option<Vec<f64>>,
        max_iters: usize,
        restarts: Option<usize>,
        group: Option<&str>,
        centering: Option<f64>,
    ) -> PyResult<IkResult> {
        let (target, mode) = ik_target(position, quaternion);
        let (group, link_index) = resolve_group_link(&self.inner, group, link)?;
        let seed = seed.unwrap_or_else(|| self.inner.neutral_positions());
        let defaults = botrail_kin::IkOptions::default();
        let options = botrail_kin::IkOptions {
            mode,
            max_iters,
            restarts: restarts.unwrap_or(defaults.restarts),
            joint_mask: group_joint_mask(&self.inner, group),
            null_space_gain: centering_gain(centering, defaults.null_space_gain)?,
            ..defaults
        };
        let result = botrail_kin::solve_ik(&self.inner, link_index, &target, &seed, &options)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(IkResult { inner: result })
    }

    /// Welds a tool (end-effector) onto this robot's flange and returns the
    /// composite robot; neither input is modified. The DOF vector becomes
    /// this robot's joints followed by the tool's, mimic joints included.
    ///
    /// `flange` defaults to the robot's declared `flange_link` and `mount`
    /// to the tool's declared `mount_link` (catalog manifests declare
    /// both), falling back to the tool's root — so catalog parts attach
    /// with no arguments, and a coupling's outward face becomes the
    /// composite's flange for the next `attach_tool` in the stack.
    /// `offset` places the mount relative to the flange (e.g. a coupling's
    /// thickness); the mount must resolve to the tool's root link. `tcp`
    /// names a tool link to become the composite's `tcp_link` — otherwise a
    /// TCP declared on the tool carries over, falling back to the
    /// deepest-leaf heuristic. When both models share a link/joint name,
    /// pass `prefix` to namespace the tool's names.
    ///
    /// ```python
    /// robot = ur5e.attach_tool(coupling).attach_tool(gripper)  # catalog parts
    /// robot = ur5e.attach_tool(
    ///     gripper, flange="flange", mount="robotiq_arg2f_base_link",
    ///     offset_position=(0, 0, 0.0139), tcp="tcp",
    /// )
    /// ```
    #[allow(clippy::too_many_arguments)]
    /// On a dual-arm robot, `group` names the arm the tool goes on: its
    /// declared flange is the default `flange`, and its TCP becomes the
    /// tool's. Without it, a `flange` on one of the arms says which.
    #[pyo3(signature = (tool, flange = None, mount = None, offset_position = None, offset_quaternion = None, tcp = None, prefix = None, group = None))]
    fn attach_tool(
        &self,
        tool: &Robot,
        flange: Option<&str>,
        mount: Option<&str>,
        offset_position: Option<[f64; 3]>,
        offset_quaternion: Option<[f64; 4]>,
        tcp: Option<&str>,
        prefix: Option<&str>,
        group: Option<&str>,
    ) -> PyResult<Robot> {
        let offset = pose_from(offset_position.unwrap_or([0.0; 3]), offset_quaternion);
        Ok(Robot {
            inner: Arc::new(
                self.inner
                    .attach_tool(&tool.inner, flange, mount, offset, tcp, prefix, group)
                    .map_err(model_err)?,
            ),
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "Robot(name='{}', dof={}, links={})",
            self.inner.name,
            self.inner.dof(),
            self.inner.links.len()
        )
    }
}

/// What a machining pass takes besides the cell: how fine to cut, how
/// often to look, the shape to start from and the stretch of the bake to
/// take.
#[derive(Clone)]
struct MachiningArgs {
    tolerance: f64,
    chord_tolerance: f64,
    max_deviation: f64,
    tile_size: Option<f64>,
    dt: f64,
    stage_period: f64,
    max_stages: usize,
    start: Option<botrail_mesh::MeshData>,
    window: Option<(f64, f64)>,
}

/// The shape a carve is to start from, as Python names it: what an earlier
/// pass left (a `StockCarve`), or a mesh file in the stock's own frame.
fn start_shape(start: Option<&Bound<'_, PyAny>>) -> PyResult<Option<botrail_mesh::MeshData>> {
    let Some(start) = start.filter(|value| !value.is_none()) else {
        return Ok(None);
    };
    if let Ok(carve) = start.downcast::<StockCarve>() {
        return Ok(Some(carve.get().inner.mesh.clone()));
    }
    let path: PathBuf = start.extract().map_err(|_| {
        PyTypeError::new_err(
            "shape is what an earlier carve left (a StockCarve) or a mesh file in the stock's frame",
        )
    })?;
    botrail_mesh::load_path(&path)
        .map(Some)
        .map_err(|e| PyValueError::new_err(format!("shape {}: {e}", path.display())))
}

/// Runs the machining pass of `nc_cut` with names resolved: the machine
/// by its robot's name, the spindle by its link's, the design model by
/// its file.
#[allow(clippy::too_many_arguments)]
fn run_machining(
    scene: &botrail_scene::Scene,
    timeline: &botrail_scene::rollout::SequenceTimeline,
    stock: &str,
    machine: &str,
    spindle_link: &str,
    fixtures: &[String],
    design: Option<&Path>,
    args: MachiningArgs,
) -> PyResult<(usize, usize, botrail_scene::nc_cut::Machining)> {
    let index = scene
        .robot_index(machine)
        .ok_or_else(|| PyValueError::new_err(format!("unknown robot `{machine}`")))?;
    let spindle = resolve_link(&scene.robots()[index].model, Some(spindle_link))?;
    let model = design
        .map(|path| {
            botrail_mesh::load_path(path)
                .map_err(|e| PyValueError::new_err(format!("design model {}: {e}", path.display())))
        })
        .transpose()?;
    let options = botrail_scene::nc_cut::MachiningOptions {
        chord_tolerance: args.chord_tolerance,
        max_deviation: args.max_deviation,
        tile_size: args.tile_size,
        dt: args.dt,
        stage_period: args.stage_period,
        max_stages: args.max_stages,
        start: args.start,
        window: args.window,
        ..botrail_scene::nc_cut::MachiningOptions::default()
    };
    let result = botrail_scene::nc_cut::machine_stock(
        scene,
        timeline,
        stock,
        index,
        spindle,
        fixtures,
        model.as_ref().map(|m| (m, args.tolerance)),
        &options,
    )
    .map_err(|e| PyValueError::new_err(e.to_string()))?;
    Ok((index, spindle, result))
}

/// A machining pass's result as the dict `bt.nc` reads.
fn machining_report<'py>(
    py: Python<'py>,
    result: &botrail_scene::nc_cut::Machining,
) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item(
        "carve",
        Py::new(
            py,
            StockCarve {
                inner: result.carve.clone(),
            },
        )?,
    )?;
    d.set_item("initial_volume", result.carve.initial_volume)?;
    d.set_item("removed_volume", result.carve.removed_volume)?;
    d.set_item("remaining_volume", result.carve.remaining_volume)?;
    let issues: Vec<_> = result
        .issues
        .iter()
        .map(|issue| {
            (
                issue.kind.as_str(),
                issue.program.clone(),
                issue.line,
                issue.tool,
                issue.time,
                issue.volume,
                issue.what.clone(),
            )
        })
        .collect();
    d.set_item("issues", issues)?;
    let lines: Vec<_> = result
        .lines
        .iter()
        .map(|line| (line.program.clone(), line.line, line.tool, line.volume))
        .collect();
    d.set_item("lines", lines)?;
    d.set_item("cut_span", result.cut_span)?;
    let tools: Vec<_> = result
        .tools
        .iter()
        .map(|span| (span.tool, span.from, span.to))
        .collect();
    d.set_item("tools", tools)?;
    let changes: Vec<_> = result
        .changes
        .iter()
        .map(|change| (change.tool, change.start, change.end))
        .collect();
    d.set_item("changes", changes)?;
    d.set_item("unbodied", result.unbodied.clone())?;
    d.set_item("stages", result.stages.len())?;
    match &result.design {
        Some(check) => {
            let design = PyDict::new(py);
            design.set_item("tolerance", check.tolerance)?;
            design.set_item("excess_volume", check.excess_volume)?;
            design.set_item("gouge_volume", check.gouge_volume)?;
            design.set_item("excess_bounds", check.excess_bounds)?;
            design.set_item("gouge_bounds", check.gouge_bounds)?;
            d.set_item("design", design)?;
        }
        None => d.set_item("design", py.None())?,
    }
    Ok(d)
}

fn resolve_link(model: &RobotModel, link: Option<&str>) -> PyResult<usize> {
    match link {
        Some(name) => model
            .link_index(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown link `{name}`"))),
        None => Ok(model.default_tcp_link()),
    }
}

/// A camera pose at `position` aimed at `target`: -Z along the view ray,
/// +Y up-ish (world +Z as the up hint; world +Y for a straight-down or
/// straight-up view, where the hint degenerates).
fn look_at_pose(position: [f64; 3], target: [f64; 3]) -> PyResult<nalgebra::Isometry3<f64>> {
    use nalgebra::{Isometry3, Matrix3, Translation3, UnitQuaternion, Vector3};
    let eye = Vector3::from(position);
    let fwd = Vector3::from(target) - eye;
    if fwd.norm() < 1e-9 {
        return Err(PyValueError::new_err(
            "look_at target coincides with the camera position",
        ));
    }
    let f = fwd.normalize();
    let hint = if f.z.abs() > 0.999 {
        Vector3::y()
    } else {
        Vector3::z()
    };
    let z = -f;
    let x = hint.cross(&z).normalize();
    let y = z.cross(&x);
    let rot = Matrix3::from_columns(&[x, y, z]);
    // The closed-form conversion: `from_matrix`'s iterative refinement
    // stalls at exactly π (e.g. any camera looking along -Y from +Y) and
    // silently returns identity.
    let q = UnitQuaternion::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(rot));
    Ok(Isometry3::from_parts(Translation3::from(eye), q))
}

fn pose_from(position: [f64; 3], quaternion: Option<[f64; 4]>) -> nalgebra::Isometry3<f64> {
    (&botrail_scene::wire::PoseMsg {
        position,
        quaternion: quaternion.unwrap_or([0.0, 0.0, 0.0, 1.0]),
    })
        .into()
}

/// One footfall as Python sees it: `(leg, lift, land, (x, y, z))`.
type FootfallRow = (String, f64, f64, (f64, f64, f64));

/// A crouch as Python sees it: `((position, quaternion_xyzw), joints)`.
type CrouchPose = (([f64; 3], [f64; 4]), Vec<f64>);

/// A gait from a `bt.Gait` (anything with a `_spec()` returning the plain
/// dict `bt.gait.Gait._spec` builds) or from such a dict directly.
/// The plain dict an authoring dataclass (`bt.Gait`, `bt.Wheels`) builds for
/// the extension. Only "this object has no `_spec`" is reworded — what the
/// dataclass itself refuses (a bad pattern, an undeclared wheel) is the
/// author's message and passes through.
fn spec_of<'py>(
    obj: &Bound<'py, PyAny>,
    expected: &str,
) -> PyResult<Bound<'py, pyo3::types::PyDict>> {
    match obj.call_method0("_spec") {
        Ok(spec) => Ok(spec.downcast_into::<pyo3::types::PyDict>()?),
        Err(e) if e.is_instance_of::<pyo3::exceptions::PyAttributeError>(obj.py()) => {
            Err(PyValueError::new_err(expected.to_string()))
        }
        Err(e) => Err(e),
    }
}

fn gait_from_py(obj: &Bound<'_, PyAny>) -> PyResult<botrail_scene::seq::GaitSpec> {
    use botrail_scene::seq::{FootContact, GaitPattern, GaitSpec, LegSpec};
    use pyo3::types::PyDict;
    let spec: Bound<'_, PyDict> = if obj.is_instance_of::<PyDict>() {
        obj.downcast::<PyDict>()?.clone()
    } else {
        spec_of(
            obj,
            "gait must be a bt.Gait (or the dict its _spec() builds)",
        )?
    };
    let field = |key: &str| -> PyResult<Bound<'_, PyAny>> {
        spec.get_item(key)?
            .ok_or_else(|| PyValueError::new_err(format!("gait spec lacks `{key}`")))
    };
    let optional = |key: &str| -> PyResult<Option<Bound<'_, PyAny>>> {
        Ok(spec.get_item(key)?.filter(|v| !v.is_none()))
    };
    let legs: Vec<(String, String, String)> = field("legs")?.extract()?;
    let legs = legs
        .into_iter()
        .map(|(name, foot, contact)| {
            let contact = match contact.as_str() {
                "point" => FootContact::Point,
                "sole" => FootContact::Sole { yaw_free: false },
                "sole_yaw_free" => FootContact::Sole { yaw_free: true },
                other => {
                    return Err(PyValueError::new_err(format!(
                        "leg `{name}`: contact must be point, sole or sole_yaw_free, got `{other}`"
                    )))
                }
            };
            Ok(LegSpec {
                name,
                foot,
                contact,
            })
        })
        .collect::<PyResult<Vec<_>>>()?;
    let pattern: String = match optional("pattern")? {
        Some(v) => v.extract()?,
        None => "trot".to_string(),
    };
    let pattern = match pattern.as_str() {
        "walk" => GaitPattern::Walk,
        "trot" => GaitPattern::Trot,
        "biped" => GaitPattern::Biped,
        "custom" => GaitPattern::Custom {
            duty: field("duty")?.extract()?,
            phases: field("phases")?.extract()?,
        },
        other => {
            return Err(PyValueError::new_err(format!(
                "pattern must be walk, trot, biped or custom, got `{other}`"
            )))
        }
    };
    let number = |key: &str, default: f64| -> PyResult<f64> {
        match optional(key)? {
            Some(v) => v.extract(),
            None => Ok(default),
        }
    };
    let pairs = |key: &str| -> PyResult<Vec<(String, f64)>> {
        match optional(key)? {
            Some(v) => v.extract(),
            None => Ok(Vec::new()),
        }
    };
    Ok(GaitSpec {
        body_link: optional("body_link")?.map(|v| v.extract()).transpose()?,
        legs,
        pattern,
        period: number("period", 0.5)?,
        lift: number("lift", 0.06)?,
        stance: pairs("stance")?,
        max_stride: number("max_stride", 0.4)?,
        foot_radius: number("foot_radius", 0.0)?,
        arm_swing: pairs("arm_swing")?,
        bob: number("bob", 0.0)?,
        lateral: number("lateral", 0.0)?,
        max_step: optional("max_step")?.map(|v| v.extract()).transpose()?,
        speed: optional("speed")?.map(|v| v.extract()).transpose()?,
        turn_speed: optional("turn_speed")?.map(|v| v.extract()).transpose()?,
        foothold: optional("foothold")?.map(|v| v.extract()).transpose()?,
    })
}

/// A `bt.Wheels` (or the dict its `_spec()` builds): the wheel drive, and
/// the posture — `(joint, value)` — the machine is put in as it is mounted.
fn wheels_from_py(
    obj: &Bound<'_, PyAny>,
) -> PyResult<(botrail_scene::seq::WheelDrive, Vec<(String, f64)>)> {
    use botrail_scene::seq::{MountWheel, WheelDrive};
    use pyo3::types::PyDict;
    let spec: Bound<'_, PyDict> = if obj.is_instance_of::<PyDict>() {
        obj.downcast::<PyDict>()?.clone()
    } else {
        spec_of(
            obj,
            "wheels must be a bt.Wheels (or the dict its _spec() builds)",
        )?
    };
    let optional = |key: &str| -> PyResult<Option<Bound<'_, PyAny>>> {
        Ok(spec.get_item(key)?.filter(|v| !v.is_none()))
    };
    let wheels: Vec<(String, f64, f64, Option<String>)> = match optional("wheels")? {
        Some(v) => v.extract()?,
        None => Vec::new(),
    };
    let posture: Vec<(String, f64)> = match optional("posture")? {
        Some(v) => v.extract()?,
        None => Vec::new(),
    };
    let mode = match optional("mode")? {
        Some(v) => {
            let name: String = v.extract()?;
            botrail_scene::seq::LocomotionMode::parse(&name)
                .map_err(|m| PyValueError::new_err(format!("wheels: {m}")))?
        }
        None => botrail_scene::seq::LocomotionMode::default(),
    };
    Ok((
        WheelDrive {
            wheels: wheels
                .into_iter()
                .map(|(joint, radius, lateral_ratio, steer)| MountWheel {
                    joint,
                    radius,
                    lateral_ratio,
                    steer,
                })
                .collect(),
            base_frame: optional("base_frame")?.map(|v| v.extract()).transpose()?,
            mode,
            max_step: match optional("max_step")? {
                Some(v) => v.extract()?,
                None => 0.0,
            },
        },
        posture,
    ))
}

/// An obstacle pose in a scenario dict: a bare position (upright) or a
/// `(position, quaternion)` pair.
#[derive(FromPyObject)]
enum ScenarioPose {
    Pair(([f64; 3], [f64; 4])),
    Position([f64; 3]),
}

impl ScenarioPose {
    fn into_iso(self) -> nalgebra::Isometry3<f64> {
        match self {
            ScenarioPose::Pair((position, quaternion)) => pose_from(position, Some(quaternion)),
            ScenarioPose::Position(position) => pose_from(position, None),
        }
    }
}

fn sensor_watch(
    watch: Option<Vec<String>>,
    watch_robot: bool,
    watch_robots: Option<Vec<String>>,
    watch_groups: Option<Vec<(String, String)>>,
) -> botrail_scene::seq::SensorWatch {
    use botrail_scene::seq::SensorWatch;
    if let Some(groups) = watch_groups {
        // Named arms combined with anything else has no dedicated
        // variant; watch everything (the superset) rather than silently
        // dropping one.
        return match (watch.as_deref(), watch_robot, watch_robots.as_deref()) {
            (None | Some([]), false, None | Some([])) => SensorWatch::Groups(groups),
            _ => SensorWatch::All,
        };
    }
    if let Some(robots) = watch_robots {
        // Named robots combined with objects or "any robot" has no
        // dedicated variant; watch everything (the superset) rather than
        // silently dropping one.
        return match (watch.as_deref(), watch_robot) {
            (None | Some([]), false) => SensorWatch::Robots(robots),
            _ => SensorWatch::All,
        };
    }
    match (watch, watch_robot) {
        (None, false) => SensorWatch::AllObjects,
        (None, true) => SensorWatch::All,
        (Some(names), false) => SensorWatch::Objects(names),
        (Some(names), true) if names.is_empty() => SensorWatch::Robot,
        // Named objects plus the robot has no dedicated variant; watch
        // everything (the superset) rather than silently dropping one.
        (Some(_), true) => SensorWatch::All,
    }
}

/// What the studio uses for an obstacle with no authored material. Filling
/// one knob leaves the other here rather than at zero, so naming a
/// metalness does not silently turn a surface into a mirror.
const DEFAULT_METALNESS: f32 = 0.05;
const DEFAULT_ROUGHNESS: f32 = 0.80;

fn scene_err(e: botrail_scene::SceneError) -> PyErr {
    PyValueError::new_err(e.to_string())
}

/// The engine name a `physics` argument selects: `None` for the kinematic
/// bake — what a vectorised rollout builds one backend per world from.
fn physics_engine(arg: Option<&Bound<'_, PyAny>>) -> PyResult<Option<String>> {
    let Some(v) = arg else { return Ok(None) };
    if let Ok(b) = v.extract::<bool>() {
        return Ok(b.then(|| "rapier".to_string()));
    }
    let name: String = v
        .extract()
        .map_err(|_| PyValueError::new_err("physics must be a bool or an engine name string"))?;
    match name.as_str() {
        "rapier" => Ok(Some(name)),
        other => Err(PyValueError::new_err(format!(
            "unknown physics engine `{other}` (available: \"rapier\")"
        ))),
    }
}

/// A fresh backend of the named engine (`None`: no physics).
fn backend_named(engine: &Option<String>) -> Option<Box<dyn botrail_physics::PhysicsBackend>> {
    engine.as_deref().map(|_| {
        Box::new(botrail_physics_rapier::RapierBackend::new())
            as Box<dyn botrail_physics::PhysicsBackend>
    })
}

/// Resolves the `physics` argument of a bake: `None`/`False` is the
/// kinematic bake, `True` the default engine, a string names one
/// (`"rapier"` is the only engine today — design-physics.md).
fn physics_backend(
    arg: Option<&Bound<'_, PyAny>>,
) -> PyResult<Option<Box<dyn botrail_physics::PhysicsBackend>>> {
    let Some(v) = arg else { return Ok(None) };
    if let Ok(b) = v.extract::<bool>() {
        return Ok(b.then(|| {
            Box::new(botrail_physics_rapier::RapierBackend::new())
                as Box<dyn botrail_physics::PhysicsBackend>
        }));
    }
    let name: String = v
        .extract()
        .map_err(|_| PyValueError::new_err("physics must be a bool or an engine name string"))?;
    match name.as_str() {
        "rapier" => Ok(Some(Box::new(botrail_physics_rapier::RapierBackend::new()))),
        other => Err(PyValueError::new_err(format!(
            "unknown physics engine `{other}` (available: \"rapier\")"
        ))),
    }
}

/// How a physics bake runs (`physics=bt.Physics(...)` on `simulate_sequence`,
/// `simulate_sequences`, `open_rollout` and `simulate_physics`): the
/// engine, and what it owns. `world=False` (the default) is the declared
/// scope — only obstacles marked with `set_physics` and robots declared
/// with `set_robot_physics` are the engine's, exactly `physics=True`.
/// `world=True` hands it the whole cell (design-world-physics.md): every
/// obstacle folds into a rigid unit by its name hierarchy and part
/// identity, and a unit stays a kinematic mirror only when authoring or
/// identity says so (`set_physics(dynamic=False)`, a device moving it by
/// name, a walkable floor, an equipment part pin such as `structure.*`);
/// the rest — a box on the floor included — is dynamic. `ground` is a
/// static plane at that height (default `0.0` under `world=True`, none
/// otherwise); `anchored=False` lets even the equipment loose;
/// `substeps` per 100 Hz scan and `gravity` (m/s²) are the engine's.
///
/// Under the world scope every robot is an articulated body too. `powered`
/// says whether its motors are on: `True` runs the servo of
/// `set_robot_physics` on every joint (the plan's positions are the
/// command), `False` switches every motor off — the joints keep their
/// travel limits and a viscous drag (`passive_damping`, N·m·s/rad) and the
/// machine folds under gravity; `None` (default) is powered when a program
/// runs and unpowered in `simulate_physics`. Walkers and aircraft float
/// (their base is a free body); an arm keeps its stand.
///
/// `settle` is the world's tail in seconds: once every program has ended,
/// the engine keeps running until everything it owns is at rest — a
/// dropped part landed — or the tail runs out; `0` (default) ends the bake
/// where the programs end. The bake's `max_duration` is the programs'
/// time to finish and does not count the tail.
#[pyclass(frozen, module = "botrail._core", get_all)]
#[derive(Clone, Debug)]
struct Physics {
    engine: String,
    world: bool,
    ground: Option<f64>,
    anchored: bool,
    substeps: u32,
    gravity: (f64, f64, f64),
    powered: Option<bool>,
    passive_damping: f64,
    settle: f64,
}

#[pymethods]
impl Physics {
    #[new]
    #[pyo3(signature = (engine = "rapier", world = false, ground = None, anchored = true, substeps = 4, gravity = (0.0, 0.0, -9.81), powered = None, passive_damping = 1.0, settle = 0.0))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        engine: &str,
        world: bool,
        ground: Option<f64>,
        anchored: bool,
        substeps: u32,
        gravity: (f64, f64, f64),
        powered: Option<bool>,
        passive_damping: f64,
        settle: f64,
    ) -> PyResult<Self> {
        if !(passive_damping.is_finite() && passive_damping >= 0.0) {
            return Err(PyValueError::new_err(format!(
                "passive_damping must be non-negative, got {passive_damping}"
            )));
        }
        if !(settle.is_finite() && settle >= 0.0) {
            return Err(PyValueError::new_err(format!(
                "settle must be a non-negative number of seconds, got {settle}"
            )));
        }
        if engine != "rapier" {
            return Err(PyValueError::new_err(format!(
                "unknown physics engine `{engine}` (available: \"rapier\")"
            )));
        }
        if substeps == 0 {
            return Err(PyValueError::new_err("substeps must be at least 1"));
        }
        if let Some(z) = ground {
            if !z.is_finite() {
                return Err(PyValueError::new_err(format!(
                    "ground must be finite, got {z}"
                )));
            }
        }
        if ![gravity.0, gravity.1, gravity.2]
            .iter()
            .all(|g| g.is_finite())
        {
            return Err(PyValueError::new_err("gravity must be finite"));
        }
        Ok(Physics {
            engine: engine.to_string(),
            world,
            ground,
            anchored,
            substeps,
            gravity,
            powered,
            passive_damping,
            settle,
        })
    }

    fn __repr__(&self) -> String {
        let py_bool = |b: bool| if b { "True" } else { "False" };
        format!(
            "Physics(engine='{}', world={}, ground={}, anchored={}, substeps={}, gravity={:?}, powered={}, passive_damping={}, settle={})",
            self.engine,
            py_bool(self.world),
            match self.ground {
                Some(z) => z.to_string(),
                None => "None".to_string(),
            },
            py_bool(self.anchored),
            self.substeps,
            self.gravity,
            match self.powered {
                Some(p) => py_bool(p).to_string(),
                None => "None".to_string(),
            },
            self.passive_damping,
            self.settle
        )
    }
}

impl Physics {
    /// The rollout's options: the ground defaults to `z = 0` under the
    /// world scope and to none under the declared one.
    fn options(&self) -> botrail_scene::rollout::PhysicsOptions {
        use botrail_scene::rollout::{PhysicsOptions, PhysicsScope};
        PhysicsOptions {
            substeps: self.substeps,
            gravity: [self.gravity.0, self.gravity.1, self.gravity.2],
            scope: if self.world {
                PhysicsScope::World
            } else {
                PhysicsScope::Declared
            },
            ground: self.ground.or(if self.world { Some(0.0) } else { None }),
            anchored: self.anchored,
            powered: self.powered,
            passive_damping: self.passive_damping,
            settle: self.settle,
        }
    }

    fn backend(&self) -> Box<dyn botrail_physics::PhysicsBackend> {
        Box::new(botrail_physics_rapier::RapierBackend::new())
    }
}

/// The vectorised twin of [`physics_bake`]: the engine name every world
/// builds its own backend from (`None` for the kinematic bake), with a
/// `Physics` object's options landing on `options.physics` the same way
/// — so a `VecEnv` runs the world scope, a powered cell, a ground plane
/// exactly as the single environment does (design-rl-tabletop.md G11).
fn physics_engine_bake(
    options: &mut botrail_scene::rollout::RolloutOptions,
    arg: Option<&Bound<'_, PyAny>>,
) -> PyResult<Option<String>> {
    if let Some(v) = arg {
        if let Ok(physics) = v.extract::<PyRef<'_, Physics>>() {
            options.physics = Some(physics.options());
            return Ok(Some(physics.engine.clone()));
        }
    }
    physics_engine(arg)
}

/// Resolves a bake's `physics` argument into the backend to inject and
/// the options to bake with: `None`/`False` is the kinematic bake, `True`
/// or an engine name the declared scope with the engine's defaults, a
/// `Physics` object exactly what it says. The options land on
/// `options.physics` so the rollout lowers the scope asked for.
fn physics_bake(
    options: &mut botrail_scene::rollout::RolloutOptions,
    arg: Option<&Bound<'_, PyAny>>,
) -> PyResult<Option<Box<dyn botrail_physics::PhysicsBackend>>> {
    if let Some(v) = arg {
        if let Ok(physics) = v.extract::<PyRef<'_, Physics>>() {
            options.physics = Some(physics.options());
            return Ok(Some(physics.backend()));
        }
    }
    physics_backend(arg)
}

/// The audit of a physics bake's lowering (`Scene.physics_plan`): one row
/// per rigid unit the engine would see — what it is (`ground`, `fixed`,
/// `dynamic`), which obstacles it carries, the rule that decided it and
/// its mass — so a world-scope bake can be read before it is run.
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct PhysicsPlan {
    inner: botrail_scene::physics_world::PhysicsPlan,
}

#[pymethods]
impl PhysicsPlan {
    /// The rows as dicts: `name`, `kind` (`"ground"` / `"fixed"` /
    /// `"dynamic"`), `members` (obstacle names, frame first), `reason`,
    /// `mass_kg` (`None` when derived from the shape).
    #[getter]
    fn rows<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        self.inner
            .rows
            .iter()
            .map(|row| {
                let d = PyDict::new(py);
                d.set_item("name", &row.name)?;
                d.set_item("kind", row.kind.as_str())?;
                d.set_item("members", &row.members)?;
                d.set_item("reason", &row.reason)?;
                d.set_item("mass_kg", row.mass)?;
                Ok(d)
            })
            .collect()
    }

    /// Enabled obstacles lowered as individual kinematic mirrors without
    /// a row of their own (the declared scope's everything-else).
    #[getter]
    fn mirrors(&self) -> usize {
        self.inner.mirrors
    }

    /// Names of the units the engine owns.
    fn dynamic(&self) -> Vec<String> {
        self.inner.dynamic().map(|r| r.name.clone()).collect()
    }

    /// Dynamic units that start the bake interpenetrating another
    /// obstacle, as `(unit, obstacle)` pairs — authored into a fixture,
    /// sunk into a shelf: the engine will push them apart on the first
    /// tick, so this is the warning to read first.
    #[getter]
    fn overlaps(&self) -> Vec<(String, String)> {
        self.inner.overlaps.clone()
    }

    fn to_markdown(&self) -> String {
        self.inner.to_markdown()
    }

    fn __len__(&self) -> usize {
        self.inner.rows.len()
    }

    fn __repr__(&self) -> String {
        let dynamic = self.inner.dynamic().count();
        format!(
            "PhysicsPlan({} bodies, {} dynamic, {} mirrored, {} overlapping)",
            self.inner.rows.len(),
            dynamic,
            self.inner.mirrors,
            self.inner.overlaps.len()
        )
    }
}

/// A part attribute from a Python value: int/float → number (bools are
/// refused — they are ints in Python and would sum), str → text.
fn part_attr(key: &str, value: &Bound<'_, PyAny>) -> PyResult<botrail_scene::part::PartAttr> {
    use botrail_scene::part::PartAttr;
    if value.is_instance_of::<pyo3::types::PyBool>() {
        return Err(PyValueError::new_err(format!(
            "set_part: attribute {key:?} is a bool — attributes are numbers or text"
        )));
    }
    if let Ok(number) = value.extract::<f64>() {
        return Ok(PartAttr::Number(number));
    }
    if let Ok(text) = value.extract::<String>() {
        return Ok(PartAttr::Text(text));
    }
    Err(PyValueError::new_err(format!(
        "set_part: attribute {key:?} must be a number or a string"
    )))
}

fn part_attr_object(py: Python<'_>, value: &botrail_scene::part::PartAttr) -> PyObject {
    use botrail_scene::part::PartAttr;
    match value {
        PartAttr::Number(n) => n.into_pyobject(py).expect("float").into_any().unbind(),
        PartAttr::Text(t) => t.into_pyobject(py).expect("str").into_any().unbind(),
    }
}

fn part_dict<'py>(
    py: Python<'py>,
    part: &botrail_scene::part::Part,
) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("catalog", part.catalog.as_ref().map(|c| c.display()))?;
    d.set_item("manufacturer", part.manufacturer.clone())?;
    d.set_item("model", part.model.clone())?;
    d.set_item("category", part.category.clone())?;
    d.set_item("description", part.description.clone())?;
    d.set_item("qty", part.qty)?;
    let attributes = PyDict::new(py);
    for (key, value) in &part.attributes {
        attributes.set_item(key, part_attr_object(py, value))?;
    }
    d.set_item("attributes", attributes)?;
    Ok(d)
}

fn part_entry_dict(py: Python<'_>, entry: &botrail_scene::part::PartEntry) -> PyResult<PyObject> {
    let d = part_dict(py, &entry.part)?;
    d.set_item("target", entry.target.clone())?;
    d.set_item("kind", entry.kind.as_str())?;
    d.set_item("parent", entry.parent.clone())?;
    match &entry.generator {
        Some(generator) => {
            let g = PyDict::new(py);
            g.set_item("name", generator.name.clone())?;
            let args = serde_json::Value::Object(generator.args.clone());
            g.set_item("args", json_to_py(py, &args)?)?;
            d.set_item("generator", g)?;
        }
        None => d.set_item("generator", py.None())?,
    }
    Ok(d.into_any().unbind())
}

/// A generator's record from Python: `(name, args)`, the arguments a dict
/// of plain JSON values (what `json.dumps` takes — numbers, strings,
/// bools, `None`, lists and dicts of those).
fn part_generator(value: &Bound<'_, PyAny>) -> PyResult<botrail_scene::part::PartGenerator> {
    let (name, args): (String, Bound<'_, PyDict>) = value.extract().map_err(|_| {
        PyValueError::new_err(
            "set_part: generator must be (name, args) — the generator's name and a dict of \
             its arguments",
        )
    })?;
    let py = value.py();
    let options = PyDict::new(py);
    options.set_item("allow_nan", false)?;
    let json: String = py
        .import("json")?
        .call_method("dumps", (args,), Some(&options))
        .map_err(|e| {
            PyValueError::new_err(format!(
                "set_part: generator {name:?}: its arguments must be plain JSON values ({e})"
            ))
        })?
        .extract()?;
    match serde_json::from_str(&json) {
        Ok(serde_json::Value::Object(args)) => {
            Ok(botrail_scene::part::PartGenerator { name, args })
        }
        _ => Err(PyValueError::new_err(format!(
            "set_part: generator {name:?}: its arguments must be a dict keyed by strings"
        ))),
    }
}

/// A serde_json value as the matching Python object (dicts, lists,
/// numbers, strings, bools, None) — how report sections come back.
/// A contact window as Python passes it: `(point, axis, radius, angle)`.
type ContactWindowArg = ((f64, f64, f64), (f64, f64, f64), f64, f64);

fn json_to_py(py: Python<'_>, value: &serde_json::Value) -> PyResult<PyObject> {
    use pyo3::types::{PyList, PyString};
    Ok(match value {
        serde_json::Value::Null => py.None(),
        serde_json::Value::Bool(b) => b.into_pyobject(py)?.to_owned().into_any().unbind(),
        serde_json::Value::Number(n) => {
            if let Some(i) = n.as_i64() {
                i.into_pyobject(py)?.into_any().unbind()
            } else if let Some(u) = n.as_u64() {
                u.into_pyobject(py)?.into_any().unbind()
            } else {
                n.as_f64()
                    .unwrap_or(f64::NAN)
                    .into_pyobject(py)?
                    .into_any()
                    .unbind()
            }
        }
        serde_json::Value::String(s) => PyString::new(py, s).into_any().unbind(),
        serde_json::Value::Array(items) => {
            let list = PyList::empty(py);
            for item in items {
                list.append(json_to_py(py, item)?)?;
            }
            list.into_any().unbind()
        }
        serde_json::Value::Object(map) => {
            let dict = PyDict::new(py);
            for (k, v) in map {
                dict.set_item(k, json_to_py(py, v)?)?;
            }
            dict.into_any().unbind()
        }
    })
}

fn bom_row_dict(py: Python<'_>, row: &botrail_scene::part::BomRow) -> PyResult<PyObject> {
    let d = PyDict::new(py);
    if let Some(unit) = &row.unit {
        d.set_item("unit", unit.clone())?;
    }
    d.set_item("category", row.category.clone())?;
    d.set_item("names", row.names.clone())?;
    d.set_item("manufacturer", row.manufacturer.clone())?;
    d.set_item("model", row.model.clone())?;
    d.set_item("catalog", row.catalog.as_ref().map(|c| c.display()))?;
    if let Some(order) = &row.order {
        let json =
            serde_json::to_string(order).map_err(|e| PyValueError::new_err(e.to_string()))?;
        d.set_item("order", py.import("json")?.call_method1("loads", (json,))?)?;
    }

    d.set_item("qty", row.qty)?;
    d.set_item("description", row.description.clone())?;
    let attributes = PyDict::new(py);
    for (key, value) in &row.attributes {
        attributes.set_item(key, part_attr_object(py, value))?;
    }
    d.set_item("attributes", attributes)?;
    // What each name stands for — the `(kind, name)` a part pins to; a
    // derived line (a tool, an arm's controller) has no scene object.
    let targets = pyo3::types::PyList::empty(py);
    for target in &row.targets {
        let t = PyDict::new(py);
        t.set_item("kind", target.kind.as_str())?;
        t.set_item("name", target.name.clone())?;
        t.set_item("derived", target.derived)?;
        targets.append(t)?;
    }
    d.set_item("targets", targets)?;
    Ok(d.into_any().unbind())
}

fn ik_target(
    position: [f64; 3],
    quaternion: Option<[f64; 4]>,
) -> (nalgebra::Isometry3<f64>, botrail_kin::IkMode) {
    let pose = botrail_scene::wire::PoseMsg {
        position,
        quaternion: quaternion.unwrap_or([0.0, 0.0, 0.0, 1.0]),
    };
    let mode = match quaternion {
        Some(_) => botrail_kin::IkMode::Pose,
        None => botrail_kin::IkMode::Position,
    };
    ((&pose).into(), mode)
}

/// A planning group of a robot — an arm: the joints one planned motion
/// drives and the link it drives to.
#[pyclass(frozen, module = "botrail._core")]
struct Group {
    name: String,
    joints: Vec<String>,
    tip: String,
    flange: Option<String>,
    base: String,
    first_link: String,
    derived: bool,
}

impl Group {
    fn from_model(model: &RobotModel, g: botrail_model::Group) -> Self {
        Group {
            name: g.name,
            joints: g
                .joints
                .iter()
                .map(|&qi| model.joints[model.actuated_joints[qi]].name.clone())
                .collect(),
            tip: model.links[g.tip].name.clone(),
            flange: g.flange.map(|i| model.links[i].name.clone()),
            base: model.links[g.base].name.clone(),
            first_link: g
                .joints
                .first()
                .map(|&qi| model.joints[model.actuated_joints[qi]].child_link)
                .map_or_else(
                    || model.links[g.base].name.clone(),
                    |i| model.links[i].name.clone(),
                ),
            derived: g.derived,
        }
    }
}

#[pymethods]
impl Group {
    #[getter]
    fn name(&self) -> String {
        self.name.clone()
    }

    /// The actuated joints the group drives, base to tip.
    #[getter]
    fn joints(&self) -> Vec<String> {
        self.joints.clone()
    }

    /// The link a motion of the group places (its TCP).
    #[getter]
    fn tip(&self) -> String {
        self.tip.clone()
    }

    /// The arm's tool-mounting face, when declared.
    #[getter]
    fn flange(&self) -> Option<String> {
        self.flange.clone()
    }

    /// The link the group's chain hangs off.
    #[getter]
    fn base(&self) -> String {
        self.base.clone()
    }

    /// The link the group's first joint moves. Its frame is that joint's,
    /// and it stays put on the base: where an arm starts — its shoulder,
    /// which is where a vendor quotes an arm's reach from, not the origin of
    /// the body the shoulder is bolted to. The base itself for a group
    /// without joints.
    #[getter]
    fn first_link(&self) -> String {
        self.first_link.clone()
    }

    /// Read off the kinematic tree rather than declared.
    #[getter]
    fn derived(&self) -> bool {
        self.derived
    }

    fn __repr__(&self) -> String {
        format!(
            "Group(name='{}', joints={}, tip='{}'{})",
            self.name,
            self.joints.len(),
            self.tip,
            if self.derived { ", derived" } else { "" }
        )
    }
}

/// Resolves `group=` / `link=` against a model: the group index (`None`
/// for the whole robot) and the link to place. A named group's tip is the
/// default link; a link alone names the arm it hangs off; neither, on a
/// robot with one group, is that group and its tip — and on a robot with
/// several, the whole robot while they are merely derived, an error once
/// they are declared.
fn resolve_group_link(
    model: &RobotModel,
    group: Option<&str>,
    link: Option<&str>,
) -> PyResult<(Option<usize>, usize)> {
    let groups = model.groups();
    let names = || groups.iter().map(|g| g.name.as_str()).collect::<Vec<_>>();
    let g = match group {
        Some(name) => Some(model.group_index(name).ok_or_else(|| {
            PyValueError::new_err(format!("unknown group `{name}`; groups: {:?}", names()))
        })?),
        None => None,
    };
    match (g, link) {
        (Some(g), Some(l)) => Ok((Some(g), resolve_link(model, Some(l))?)),
        (Some(g), None) => Ok((Some(g), groups[g].tip)),
        (None, Some(l)) => {
            let li = resolve_link(model, Some(l))?;
            let g = if groups.len() == 1 {
                Some(0)
            } else {
                model.group_for_link(li)
            };
            Ok((g, li))
        }
        (None, None) => {
            if groups.len() == 1 {
                Ok((Some(0), groups[0].tip))
            } else if model.groups_are_derived() {
                Ok((None, model.default_tcp_link()))
            } else {
                Err(PyValueError::new_err(format!(
                    "the robot has several arms ({:?}); pass group=",
                    names()
                )))
            }
        }
    }
}

/// The IK joint mask of a group index (`None` for the whole robot).
fn group_joint_mask(model: &RobotModel, group: Option<usize>) -> Option<Vec<bool>> {
    group
        .and_then(|g| model.groups().into_iter().nth(g))
        .map(|g| botrail_scene::motion::group_mask(model.dof(), &g))
}

/// The names of the joints at `q_indices`.
fn pick_names(names: &[String], q_indices: &[usize]) -> Vec<String> {
    q_indices.iter().map(|&qi| names[qi].clone()).collect()
}

/// Result of an IK solve.
#[pyclass(frozen, module = "botrail._core")]
struct IkResult {
    inner: botrail_kin::IkResult,
}

#[pymethods]
impl IkResult {
    /// Best joint configuration found (always within limits).
    #[getter]
    fn q(&self) -> Vec<f64> {
        self.inner.q.clone()
    }

    #[getter]
    fn converged(&self) -> bool {
        self.inner.converged
    }

    /// Remaining position error (m).
    #[getter]
    fn pos_error(&self) -> f64 {
        self.inner.pos_error
    }

    /// Remaining orientation error (rad).
    #[getter]
    fn rot_error(&self) -> f64 {
        self.inner.rot_error
    }

    #[getter]
    fn iters(&self) -> usize {
        self.inner.iters
    }

    fn __repr__(&self) -> String {
        format!(
            "IkResult(converged={}, pos_error={:.2e}, rot_error={:.2e}, iters={})",
            self.inner.converged, self.inner.pos_error, self.inner.rot_error, self.inner.iters
        )
    }
}

/// The cell: one or more robots in a workspace, with the obstacles,
/// frames, sensors, devices, motions, and sequences around them. Shared
/// with the studio server: state changes made here are pushed to
/// connected browsers immediately.
#[pyclass(frozen, module = "botrail._core")]
struct Scene {
    hub: Arc<SceneHub>,
    robot: Option<Robot>,
}

impl Scene {
    /// Resolves an optional `robot=` argument to a robot index. `None`
    /// means the sole robot and is an error when the scene has several.
    fn resolve_robot(&self, robot: Option<&str>) -> PyResult<usize> {
        self.hub.robot_index(robot).map_err(PyValueError::new_err)
    }

    #[allow(clippy::too_many_arguments)]
    fn bind_point(
        &self,
        direction: botrail_scene::iomap::IoDirection,
        name: &str,
        node: &str,
        channel: &str,
        tag: Option<String>,
        field: Option<String>,
        invert: bool,
        contact: Option<&str>,
        safety: bool,
        voltage: Option<f64>,
        logic: Option<&str>,
        note: Option<String>,
    ) -> PyResult<()> {
        use botrail_scene::iomap::{Contact, Electrical, IoBinding, IoPointId, Logic};
        let contact =
            match contact {
                None => None,
                Some(c) => Some(Contact::parse(c).ok_or_else(|| {
                    PyValueError::new_err(format!("unknown contact {c:?} (no, nc)"))
                })?),
            };
        let logic =
            match logic {
                None => None,
                Some(l) => Some(Logic::parse(l).ok_or_else(|| {
                    PyValueError::new_err(format!("unknown logic {l:?} (pnp, npn)"))
                })?),
            };
        let device = if voltage.is_some() || logic.is_some() {
            Some(Electrical { voltage, logic })
        } else {
            None
        };
        self.hub
            .bind_io(IoBinding {
                point: IoPointId::parse(name, direction),
                node: node.to_string(),
                channel: channel.to_string(),
                tag,
                field,
                invert,
                contact,
                safety,
                device,
                note,
                auto: false,
            })
            .map_err(scene_err)
    }

    /// Derives the I/O map over the authored snapshot (state-free: nothing
    /// is stored on the scene).
    fn derive_io(
        &self,
        sequences: Option<Vec<String>>,
    ) -> PyResult<botrail_scene::iomap::IoDerivation> {
        let scene = self.hub.authored_snapshot();
        let names: Option<Vec<&str>> = sequences
            .as_ref()
            .map(|v| v.iter().map(String::as_str).collect());
        botrail_scene::iomap::derive(&scene, names.as_deref())
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Applies an `add_*` call's optional `color=`, passing the obstacle's
    /// final name through. A `None` colour is left alone so the obstacle
    /// keeps the viewer's neutral shading.
    fn paint(&self, name: String, color: Option<[f32; 3]>) -> PyResult<String> {
        if color.is_some() {
            self.hub
                .set_obstacle_color(&name, color)
                .map_err(scene_err)?;
        }
        Ok(name)
    }
}

#[pymethods]
impl Scene {
    /// A scene with the robot root placed at the world-frame base pose
    /// (identity when omitted). `name` sets the robot's scene-unique
    /// instance name (default: the model name).
    #[new]
    #[pyo3(signature = (robot = None, base_position = None, base_quaternion = None, name = None))]
    fn new(
        robot: Option<&Robot>,
        base_position: Option<[f64; 3]>,
        base_quaternion: Option<[f64; 4]>,
        name: Option<&str>,
    ) -> PyResult<Self> {
        let Some(robot) = robot else {
            // A cell with no robot in it — devices, vehicles and obstacles
            // only. The base/name kwargs describe the robot, so passing
            // them without one is a confusion worth naming.
            if base_position.is_some() || base_quaternion.is_some() || name.is_some() {
                return Err(PyValueError::new_err(
                    "base_position/base_quaternion/name describe the robot; \
                     pass them with one, or place robots via add_robot",
                ));
            }
            return Ok(Scene {
                hub: SceneHub::new(botrail_scene::Scene::empty()),
                robot: None,
            });
        };
        let base = pose_from(base_position.unwrap_or([0.0; 3]), base_quaternion);
        let mut scene = botrail_scene::Scene::with_base(robot.inner.clone(), base);
        if let Some(name) = name {
            scene.rename_robot(0, name);
        }
        Ok(Scene {
            hub: SceneHub::new(scene),
            robot: Some(robot.clone()),
        })
    }

    /// Adds another robot instance and returns its (possibly uniquified)
    /// scene-unique instance name. `name` defaults to the model name.
    /// Connected studios pick the new robot up immediately (the handshake
    /// is re-broadcast).
    #[pyo3(signature = (robot, name = None, base_position = None, base_quaternion = None))]
    fn add_robot(
        &self,
        robot: &Robot,
        name: Option<&str>,
        base_position: Option<[f64; 3]>,
        base_quaternion: Option<[f64; 4]>,
    ) -> String {
        let base = pose_from(base_position.unwrap_or([0.0; 3]), base_quaternion);
        self.hub.add_robot(robot.inner.clone(), name, base)
    }

    /// Puts a robot on a vehicle: from here its base is derived from that
    /// vehicle's frame, `offset` away, and re-derived every scan tick — an
    /// arm and a chassis become an AMR. Planned motions cannot start while
    /// the vehicle is driving (a plan is baked in world coordinates); ramps
    /// can, which is how an arm stows itself on the move.
    ///
    /// With a `gait` (a `bt.Gait`) the robot *is* the vehicle's legs: it
    /// walks whenever the vehicle drives, and stands in the gait's stance
    /// when it does not. The offset then defaults to the one that puts the
    /// stance feet on the vehicle plane, and the robot is set to its stance.
    /// `spin` is presentation: `{joint: rad/s}` turned while the vehicle
    /// is off its starting ground or moving — a multirotor's propellers,
    /// signed so counter-rotating pairs read right. Continuous joints
    /// only; no check reads the phase (the collision stays the swept
    /// solid the catalog authors).
    ///
    /// With `wheels` (a `bt.Wheels`) the robot *is* the vehicle's running
    /// gear — a humanoid upper body on a wheeled base, modelled whole: its
    /// wheel joints turn by exactly what the vehicle drives, the machine
    /// is one purchase, and a walkable surface under it is where it
    /// rolls, not a collision. The robot is put in the wheels' posture,
    /// and the offset defaults to the one that stands its base frame (or
    /// its wheels) on the vehicle frame.
    ///
    /// With both, the robot is a wheel-legged machine — wheels for feet,
    /// one hanging from each foot link of the gait, the wheel radius for
    /// its `foot_radius`. The wheels' `mode` says which gear takes the
    /// route: `"roll"` (the legs held in the stance with the wheels'
    /// posture laid over it, every wheel turned by its hub's travel) or
    /// `"walk"` (the wheels locked, the axles planted like feet).
    ///
    /// `carrier` records the loaded vehicle model's flange frame and catalog
    /// provenance for `bt.mounting.report(scene)`. With no offset, the first
    /// mount-side `allowed_poses` entry is used, or the mounting faces
    /// coincide if none is declared. An explicit offset is kept and
    /// reviewed, not corrected. `flange` / `mount` select exact model links;
    /// defaults are the carrier flange and arm mount (or arm root). This is
    /// a catalog-frame alignment check, not a mechanical fit certification.
    #[pyo3(signature = (device, offset_position = None, offset_quaternion = None, robot = None, gait = None, spin = None, *, wheels = None, carrier = None, flange = None, mount = None))]
    #[allow(clippy::too_many_arguments)]
    fn mount_robot(
        &self,
        device: &str,
        offset_position: Option<[f64; 3]>,
        offset_quaternion: Option<[f64; 4]>,
        robot: Option<&str>,
        gait: Option<&Bound<'_, PyAny>>,
        spin: Option<std::collections::BTreeMap<String, f64>>,
        wheels: Option<&Bound<'_, PyAny>>,
        carrier: Option<&Robot>,
        flange: Option<&str>,
        mount: Option<&str>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        if carrier.is_none() && (flange.is_some() || mount.is_some()) {
            return Err(PyValueError::new_err("flange= and mount= require carrier="));
        }
        let model = self.hub.robot_model(index);
        let reference = carrier
            .map(|carrier| {
                botrail_scene::mounting::VehicleMountReference::new(
                    &carrier.inner,
                    &model,
                    flange,
                    mount,
                )
            })
            .transpose()
            .map_err(scene_err)?;
        let gait = gait.map(gait_from_py).transpose()?;
        let wheels = wheels.map(wheels_from_py).transpose()?;
        let offset = match (
            offset_position,
            offset_quaternion,
            gait.is_some() || wheels.is_some(),
        ) {
            // Derived from the stance (the feet on the floor) or from the
            // wheels (the base frame on the vehicle frame).
            (None, None, true) => None,
            (None, None, false) if reference.is_some() => Some(
                reference
                    .as_ref()
                    .unwrap()
                    .aligned_offset(&model)
                    .map_err(scene_err)?,
            ),
            (position, quaternion, _) => Some(pose_from(position.unwrap_or([0.0; 3]), quaternion)),
        };
        let spin = spin.map(|m| m.into_iter().collect()).unwrap_or_default();
        let gear = match (gait, wheels) {
            // Both: a wheel-legged machine (design-wheel-legged.md).
            (Some(gait), Some((drive, posture))) => hub::MountGear::WheelLegs {
                gait,
                drive,
                posture,
            },
            (Some(gait), None) => hub::MountGear::Legs(gait),
            (None, Some((drive, posture))) => hub::MountGear::Wheels { drive, posture },
            (None, None) => hub::MountGear::Rigid,
        };
        self.hub
            .mount_robot_with(index, device, offset, gear, spin, reference)
            .map_err(scene_err)
    }

    /// Generated Python restores the captured carrier frame without fetching
    /// a catalog or reconstructing the carrier's visual geometry.
    #[pyo3(signature = (json, robot = None))]
    fn _set_mount_reference_json(&self, json: &str, robot: Option<&str>) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        let reference = serde_json::from_str(json)
            .map_err(|e| PyValueError::new_err(format!("vehicle mount reference: {e}")))?;
        self.hub
            .with_scene(|scene| scene.set_mount_reference(index, reference))
            .map_err(scene_err)
    }

    #[getter]
    fn robot(&self) -> PyResult<Robot> {
        if self.hub.robot_names().is_empty() {
            return Err(PyValueError::new_err(
                "scene has no robot; add one with add_robot",
            ));
        }
        Ok(Robot {
            inner: self.hub.robot_model(0),
        })
    }

    /// Instance names of every robot in the scene, in insertion order.
    #[getter]
    fn robots(&self) -> Vec<String> {
        self.hub.robot_names()
    }

    /// The model of the robot instance named `name`.
    fn robot_of(&self, name: &str) -> PyResult<Robot> {
        let index = self.resolve_robot(Some(name))?;
        Ok(Robot {
            inner: self.hub.robot_model(index),
        })
    }

    /// World pose of the robot root as `(position, quaternion_xyzw)`.
    #[getter]
    fn robot_base_pose(&self) -> ([f64; 3], [f64; 4]) {
        self.hub.robot_base_pose()
    }

    /// World base pose of the robot instance named `name`.
    fn robot_base_pose_of(&self, name: &str) -> PyResult<([f64; 3], [f64; 4])> {
        let index = self.resolve_robot(Some(name))?;
        let pose = self.hub.robot_base_isometry_for(index);
        let t = pose.translation;
        let q = pose.rotation.coords;
        Ok(([t.x, t.y, t.z], [q.x, q.y, q.z, q.w]))
    }

    /// Places the robot root at the world-frame pose and pushes the new
    /// state to connected studio clients.
    #[pyo3(signature = (position, quaternion = None, robot = None))]
    fn set_robot_base_pose(
        &self,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
        robot: Option<&str>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        self.hub
            .set_robot_base_pose_for(index, pose_from(position, quaternion));
        Ok(())
    }

    #[getter]
    fn joint_positions(&self) -> Vec<f64> {
        self.hub.joint_positions()
    }

    /// Joint configuration of the robot instance named `name`.
    fn joint_positions_of(&self, name: &str) -> PyResult<Vec<f64>> {
        let index = self.resolve_robot(Some(name))?;
        Ok(self.hub.joint_positions_for(index))
    }

    #[pyo3(signature = (positions, robot = None))]
    fn set_joint_positions(&self, positions: Vec<f64>, robot: Option<&str>) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        self.hub
            .set_joint_positions_for(index, positions)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// World pose of a link as `(position, quaternion_xyzw)`.
    #[pyo3(signature = (link_name, robot = None))]
    fn link_pose(&self, link_name: &str, robot: Option<&str>) -> PyResult<([f64; 3], [f64; 4])> {
        let index = self.resolve_robot(robot)?;
        self.hub
            .link_pose_for(index, link_name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown link `{link_name}`")))
    }

    /// Adds a box obstacle (full extents, meters). Returns the final name,
    /// which may be uniquified. Changes are pushed to connected studios.
    #[pyo3(signature = (name, size, position, quaternion = None, color = None))]
    fn add_box(
        &self,
        name: &str,
        size: [f64; 3],
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
        color: Option<[f32; 3]>,
    ) -> PyResult<String> {
        let name = self
            .hub
            .add_obstacle(
                name,
                botrail_model::Geometry::Box {
                    size: nalgebra::Vector3::new(size[0], size[1], size[2]),
                },
                pose_from(position, quaternion),
            )
            .map_err(scene_err)?;
        self.paint(name, color)
    }

    #[pyo3(signature = (name, radius, position, quaternion = None, color = None))]
    fn add_sphere(
        &self,
        name: &str,
        radius: f64,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
        color: Option<[f32; 3]>,
    ) -> PyResult<String> {
        let name = self
            .hub
            .add_obstacle(
                name,
                botrail_model::Geometry::Sphere { radius },
                pose_from(position, quaternion),
            )
            .map_err(scene_err)?;
        self.paint(name, color)
    }

    /// Adds a cylinder obstacle (URDF convention: axis along local +z).
    #[pyo3(signature = (name, radius, length, position, quaternion = None, color = None))]
    fn add_cylinder(
        &self,
        name: &str,
        radius: f64,
        length: f64,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
        color: Option<[f32; 3]>,
    ) -> PyResult<String> {
        let name = self
            .hub
            .add_obstacle(
                name,
                botrail_model::Geometry::Cylinder { radius, length },
                pose_from(position, quaternion),
            )
            .map_err(scene_err)?;
        self.paint(name, color)
    }

    /// Adds a mesh obstacle from an STL/OBJ file. The collision shape is a
    /// VHACD convex decomposition (computed on first load, then cached on
    /// disk); the studio renders the original mesh.
    #[pyo3(signature = (name, path, position, scale = None, quaternion = None, color = None))]
    fn add_mesh(
        &self,
        name: &str,
        path: PathBuf,
        position: [f64; 3],
        scale: Option<[f64; 3]>,
        quaternion: Option<[f64; 4]>,
        color: Option<[f32; 3]>,
    ) -> PyResult<String> {
        let s = scale.unwrap_or([1.0; 3]);
        let name = self
            .hub
            .add_obstacle(
                name,
                botrail_model::Geometry::Mesh {
                    path,
                    scale: nalgebra::Vector3::new(s[0], s[1], s[2]),
                },
                pose_from(position, quaternion),
            )
            .map_err(scene_err)?;
        self.paint(name, color)
    }

    /// Imports the static geometry of a USD stage (usda/usdc/usdz —
    /// references, variants, and instancing are composed) as obstacles,
    /// normalized to meters / Z-up. Leaf Xform/Scope prims become named
    /// frames (see `frame()`), usable as robot mount points; `Camera`
    /// prims become world-fixture cameras (see `add_camera`) with the
    /// authored optics, whatever their visibility. Obstacle, frame and
    /// camera names are the prim paths, optionally prefixed. Returns the
    /// added obstacle names.
    ///
    /// An articulated subtree is a robot (`articulated="robot"`, the
    /// default): it is skipped, with a notice naming `Robot.from_usd`.
    /// `articulated="scenery"` imports it like the rest — every body at its
    /// authored pose — for props whose doors and drawers are joints.
    #[pyo3(signature = (path, prefix = None, search_paths = None, articulated = "robot"))]
    fn load_usd(
        &self,
        path: PathBuf,
        prefix: Option<String>,
        search_paths: Option<Vec<PathBuf>>,
        articulated: &str,
    ) -> PyResult<Vec<String>> {
        let articulations_as_scenery = match articulated {
            "robot" => false,
            "scenery" => true,
            other => {
                return Err(PyValueError::new_err(format!(
                    "articulated must be \"robot\" or \"scenery\", got {other:?}"
                )))
            }
        };
        let options = botrail_usd::ImportOptions {
            search_paths: search_paths.unwrap_or_default(),
            articulations_as_scenery,
            ..Default::default()
        };
        let imported = botrail_usd::import_usd(&path, &options)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        for warning in &imported.warnings {
            eprintln!("botrail: usd import: {warning}");
        }
        for root in &imported.robot_roots {
            eprintln!(
                "botrail: usd import: skipped robot articulation at `{root}` — import it with \
                 bt.Robot.from_usd(path, articulation_root={root:?})"
            );
        }
        let prefix = prefix.unwrap_or_default();
        let physics: Vec<(Option<f64>, Option<f64>, Option<f64>)> = imported
            .nodes
            .iter()
            .map(|n| (n.mass, n.friction, n.restitution))
            .collect();
        let node_names: Vec<String> = imported.nodes.iter().map(|n| n.name.clone()).collect();
        let batch = imported
            .nodes
            .into_iter()
            .map(|n| botrail_scene::ObstacleSpec {
                visual_asset: n.visual_asset,
                name: format!("{prefix}{}", n.name),
                geometry: n.geometry,
                pose: n.pose,
                color: n.color,
                // Source shading is retained by visual_asset. Material is
                // reserved for an explicit botrail finish override.
                material: None,
            })
            .collect();
        let names = self.hub.add_obstacles(batch).map_err(scene_err)?;
        // The doors and drawers of a prop taken as scenery keep their
        // joints (`articulated="scenery"`), shut as authored, over the
        // names the obstacles actually got.
        let named: std::collections::HashMap<&str, &str> = node_names
            .iter()
            .map(String::as_str)
            .zip(names.iter().map(String::as_str))
            .collect();
        for joint in &imported.joints {
            let objects: Vec<String> = joint
                .objects
                .iter()
                .filter_map(|node| named.get(node.as_str()).map(|name| name.to_string()))
                .collect();
            let base = joint
                .base
                .as_deref()
                .and_then(|node| named.get(node))
                .map(|name| name.to_string());
            let (kind, free) = if joint.hinge {
                (
                    botrail_scene::scenery::SceneryJointKind::Hinge,
                    (-std::f64::consts::PI, std::f64::consts::PI),
                )
            } else {
                (botrail_scene::scenery::SceneryJointKind::Slide, (-1.0, 1.0))
            };
            if let Err(e) = self.hub.add_scenery_joint(
                &format!("{prefix}{}", joint.name),
                kind,
                objects,
                joint.origin.coords.into(),
                joint.axis.into(),
                joint.range.unwrap_or(free),
                0.0,
                base,
            ) {
                eprintln!("botrail: usd import: {e}; left as fixed scenery");
            }
        }
        // A stage that weighs its bodies (`PhysicsMassAPI`) or binds them a
        // physics material hands those on; inert until the obstacle is made
        // dynamic, like `set_physics`.
        for (name, (mass, friction, restitution)) in names.iter().zip(physics) {
            if mass.is_none() && friction.is_none() && restitution.is_none() {
                continue;
            }
            let mut props = self.hub.obstacle_physics(name).unwrap_or_default();
            if let Some(mass) = mass {
                props.mass = Some(mass);
            }
            if let Some(friction) = friction {
                props.material.friction = friction;
            }
            if let Some(restitution) = restitution {
                props.material.restitution = restitution;
            }
            self.hub
                .set_obstacle_physics(name, Some(props))
                .map_err(scene_err)?;
        }
        self.hub.add_frames(
            imported
                .frames
                .into_iter()
                .map(|f| (format!("{prefix}{}", f.name), f.pose))
                .collect(),
        );
        let cameras: Vec<_> = imported
            .cameras
            .iter()
            .map(|c| botrail_session::stage_camera(format!("{prefix}{}", c.name), c))
            .collect();
        if !cameras.is_empty() {
            self.hub.upsert_cameras(cameras).map_err(scene_err)?;
        }
        Ok(names)
    }

    /// Imports a URDF or xacro as **scenery**: every visual becomes an
    /// obstacle named `<prefix>/<link>`, posed at the model's zero
    /// configuration and placed at `position` / `quaternion`. Links that
    /// carry no geometry become named frames (see `frame()`), so a file can
    /// name where the next thing mounts. `args` fills the file's
    /// `$(arg …)` substitutions, which is what lets one parametric file
    /// draw every size a product is sold in. `geometry="collision"` reads
    /// the collision shapes instead of the visuals. Returns the obstacle
    /// names it added.
    ///
    /// This is furniture, not a machine: joints are taken at zero and
    /// nothing here articulates. A robot is `Robot.from_urdf` /
    /// `Robot.from_xacro` and `add_robot`.
    // The argument list is the Python signature; grouping it would change
    // the call, not tidy it.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (
        path, prefix = None, position = None, quaternion = None, args = None,
        geometry = "visual", frames = true, package_paths = None
    ))]
    fn load_urdf(
        &self,
        path: PathBuf,
        prefix: Option<String>,
        position: Option<[f64; 3]>,
        quaternion: Option<[f64; 4]>,
        args: Option<std::collections::HashMap<String, String>>,
        geometry: &str,
        frames: bool,
        package_paths: Option<std::collections::HashMap<String, PathBuf>>,
    ) -> PyResult<Vec<String>> {
        let collision = match geometry {
            "visual" => false,
            "collision" => true,
            other => {
                return Err(PyValueError::new_err(format!(
                    "geometry must be \"visual\" or \"collision\", not `{other}`"
                )))
            }
        };
        let options = botrail_model::ModelOptions {
            package_paths: package_paths.unwrap_or_default(),
            xacro_args: args.unwrap_or_default(),
        };
        // Plain URDF passes through the xacro reader unchanged, so one path
        // serves both.
        let model = RobotModel::from_xacro_file_with(&path, &options).map_err(model_err)?;
        let poses = botrail_kin::forward_kinematics(&model, &vec![0.0; model.dof()])
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let base = pose_from(position.unwrap_or([0.0; 3]), quaternion);
        let prefix = match prefix {
            Some(p) if !p.is_empty() => format!("{}/", p.trim_end_matches('/')),
            _ => String::new(),
        };
        let mut batch = Vec::new();
        let mut named = Vec::new();
        for (index, link) in model.links.iter().enumerate() {
            let shapes = if collision {
                &link.collisions
            } else {
                &link.visuals
            };
            let world = base * poses[index];
            if shapes.is_empty() {
                if frames {
                    named.push((format!("{prefix}{}", link.name), world));
                }
                continue;
            }
            for (i, shape) in shapes.iter().enumerate() {
                let name = if shapes.len() == 1 {
                    format!("{prefix}{}", link.name)
                } else {
                    format!("{prefix}{}/{i}", link.name)
                };
                batch.push(botrail_scene::ObstacleSpec {
                    visual_asset: shape.visual_asset.clone(),
                    name,
                    geometry: shape.geometry.clone(),
                    pose: world * shape.origin,
                    color: shape.color,
                    material: None,
                });
            }
        }
        let names = self.hub.add_obstacles(batch).map_err(scene_err)?;
        self.hub.add_frames(named);
        Ok(names)
    }

    /// Hangs obstacles on a hinge — a fence door, a cabinet door, a lid:
    /// `objects` (the leaf, its handle, whatever rides on it) turn together
    /// about the line through `origin` along `axis`, by an angle in
    /// radians within `range`. `origin` and `axis` are world coordinates
    /// as the scene stands; with `base` — the obstacle the leaf hangs on,
    /// a post or the carcass — they are kept in its frame, so moving the
    /// unit moves the hinge with it. `position` is what the objects'
    /// current poses count as (shut is 0). The joint is passive scenery:
    /// `set_scenery_joint` (or a hand, in the studio) poses it; no
    /// sequence drives it. Naming an existing joint replaces it.
    #[pyo3(signature = (name, objects, origin, axis = [0.0, 0.0, 1.0], range = (0.0, std::f64::consts::FRAC_PI_2), position = 0.0, base = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_hinge(
        &self,
        name: &str,
        objects: Vec<String>,
        origin: [f64; 3],
        axis: [f64; 3],
        range: (f64, f64),
        position: f64,
        base: Option<String>,
    ) -> PyResult<()> {
        self.hub
            .add_scenery_joint(
                name,
                botrail_scene::scenery::SceneryJointKind::Hinge,
                objects,
                origin,
                axis,
                range,
                position,
                base,
            )
            .map_err(scene_err)
    }

    /// Puts obstacles on a slide — a drawer, a dishwasher rack, a sliding
    /// door: `objects` travel together along `axis` by a distance in
    /// metres within `range`. The rest is as `add_hinge`; `origin` only
    /// says where the studio draws the rail (the first object's position
    /// when left out).
    #[pyo3(signature = (name, objects, axis, range, position = 0.0, base = None, origin = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_slide(
        &self,
        name: &str,
        objects: Vec<String>,
        axis: [f64; 3],
        range: (f64, f64),
        position: f64,
        base: Option<String>,
        origin: Option<[f64; 3]>,
    ) -> PyResult<()> {
        let origin = origin
            .or_else(|| {
                objects
                    .first()
                    .and_then(|o| self.hub.obstacle_pose(o))
                    .map(|p| p.0)
            })
            .unwrap_or([0.0; 3]);
        self.hub
            .add_scenery_joint(
                name,
                botrail_scene::scenery::SceneryJointKind::Slide,
                objects,
                origin,
                axis,
                range,
                position,
                base,
            )
            .map_err(scene_err)
    }

    /// Moves a hinge or a slide to `position` (radians / metres), held
    /// within its range, and its objects with it. Returns where it stands.
    fn set_scenery_joint(&self, name: &str, position: f64) -> PyResult<f64> {
        self.hub
            .set_scenery_joint(name, position)
            .map_err(scene_err)
    }

    /// A hinge or a slide as a dict: `kind` (`"hinge"` / `"slide"`),
    /// `position`, `range`, `origin` and `axis` (world, as the scene
    /// stands), `objects` and `base`.
    fn scenery_joint<'py>(&self, py: Python<'py>, name: &str) -> PyResult<Bound<'py, PyDict>> {
        let (joint, origin, axis) = self
            .hub
            .scenery_joint(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown scenery joint `{name}`")))?;
        let d = PyDict::new(py);
        d.set_item(
            "kind",
            match joint.kind {
                botrail_scene::scenery::SceneryJointKind::Hinge => "hinge",
                botrail_scene::scenery::SceneryJointKind::Slide => "slide",
            },
        )?;
        d.set_item("position", joint.position)?;
        d.set_item("range", joint.range)?;
        d.set_item("origin", origin)?;
        d.set_item("axis", axis)?;
        d.set_item("objects", joint.objects)?;
        d.set_item("base", joint.base)?;
        Ok(d)
    }

    /// The names of the scene's hinges and slides.
    #[getter]
    fn scenery_joints(&self) -> Vec<String> {
        self.hub.scenery_joint_names()
    }

    /// Forgets a hinge or a slide; its objects stay where they stand.
    fn remove_scenery_joint(&self, name: &str) -> PyResult<()> {
        if self.hub.remove_scenery_joint(name) {
            Ok(())
        } else {
            Err(PyValueError::new_err(format!(
                "unknown scenery joint `{name}`"
            )))
        }
    }

    /// Registers (or updates) a named world frame.
    #[pyo3(signature = (name, position, quaternion = None))]
    fn add_frame(&self, name: &str, position: [f64; 3], quaternion: Option<[f64; 4]>) {
        self.hub.add_frame(name, pose_from(position, quaternion));
    }

    /// Removes a named frame.
    fn remove_frame(&self, name: &str) -> PyResult<()> {
        self.hub.remove_frame(name).map_err(scene_err)
    }

    /// All named frames as `{name: (position, quaternion_xyzw)}`.
    #[getter]
    fn frames(&self) -> std::collections::HashMap<String, ([f64; 3], [f64; 4])> {
        self.hub.frames().into_iter().collect()
    }

    /// Pose of a named frame as `(position, quaternion_xyzw)` — e.g.
    /// `scene.set_robot_base_pose(*scene.frame("/World/mount"))`.
    fn frame(&self, name: &str) -> PyResult<([f64; 3], [f64; 4])> {
        self.hub
            .frame_pose(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown frame `{name}`")))
    }

    fn remove_obstacle(&self, name: &str) -> PyResult<()> {
        self.hub.remove_obstacle(name).map_err(scene_err)
    }

    /// Includes/excludes an obstacle from collision checking (it keeps
    /// rendering in the studio either way).
    fn set_obstacle_enabled(&self, name: &str, enabled: bool) -> PyResult<()> {
        self.hub
            .set_obstacle_enabled(name, enabled)
            .map_err(scene_err)
    }

    /// Sets an obstacle's display colour, linear RGB in 0..1. `None` hands
    /// the shading back to the viewer. Display only — collision and planning
    /// see the same geometry either way.
    #[pyo3(signature = (name, color))]
    fn set_obstacle_color(&self, name: &str, color: Option<[f32; 3]>) -> PyResult<()> {
        self.hub.set_obstacle_color(name, color).map_err(scene_err)
    }

    /// Sets the display gprim independently of the obstacle's collision shape.
    /// The column-major transform maps source coordinates into obstacle-local
    /// metres. Used by generated Python to reproduce imported USD appearance.
    #[pyo3(signature = (name, path, prim_path, transform, color_override = false))]
    fn set_obstacle_visual_asset(
        &self,
        name: &str,
        path: PathBuf,
        prim_path: String,
        transform: [f64; 16],
        color_override: bool,
    ) -> PyResult<()> {
        if !transform.iter().all(|v| v.is_finite()) || !prim_path.starts_with('/') {
            return Err(PyValueError::new_err(
                "visual asset requires a finite transform and absolute prim path",
            ));
        }
        self.hub
            .with_scene(|s| {
                s.set_obstacle_visual_asset(
                    name,
                    Some(botrail_model::VisualAsset {
                        path,
                        prim_path,
                        transform,
                        color_override,
                    }),
                )
            })
            .map_err(scene_err)?;
        self.hub.emit(&self.hub.with_scene(|scene| {
            botrail_scene::wire::obstacles_message(scene, |p| self.hub.mesh_url(p))
        }));
        Ok(())
    }

    /// Hides or shows an obstacle without touching whether it collides.
    /// A hidden obstacle is still a real obstacle: this is how a workpiece
    /// carries a display mesh and its convex collision pieces at once.
    fn set_obstacle_visible(&self, name: &str, visible: bool) -> PyResult<()> {
        self.hub
            .set_obstacle_visible(name, visible)
            .map_err(scene_err)
    }

    /// Marks an obstacle's top face as a place a walking machine's feet
    /// may stand — a stair tread, a mezzanine slab. Footfalls snap onto
    /// it and the walker may touch it (nobody collision-checks a floor
    /// against the machine standing on it); everything else still
    /// collides with it normally. Only an upright box (yaw rotation is
    /// fine) can be walkable.
    #[pyo3(signature = (name, walkable = true))]
    fn set_obstacle_walkable(&self, name: &str, walkable: bool) -> PyResult<()> {
        self.hub
            .set_obstacle_walkable(name, walkable)
            .map_err(scene_err)
    }

    /// Marks an obstacle a stopper for conveyed parts (or clears it): a
    /// belt's advection stops a part short of it when its bounds lie
    /// across the part's path — the end plate of a belt, the blade of a
    /// stopper cylinder raised into the parts' way (lowered out of it, it
    /// blocks nothing) — and parts queue behind one another in front of
    /// it. Nothing else about the obstacle changes; a physics bake stops
    /// parts by contact regardless.
    #[pyo3(signature = (name, stopper = true))]
    fn set_obstacle_stopper(&self, name: &str, stopper: bool) -> PyResult<()> {
        self.hub
            .set_obstacle_stopper(name, stopper)
            .map_err(scene_err)
    }

    /// Sets how an obstacle's surface takes light. Passing no appearance values
    /// clears the material, handing the choice back to the viewer. `finish`
    /// — `"wood"`, `"checker_plate"` or `"plastic"` — is a surface pattern
    /// the studio draws over the colour (timber grain, the raised bars of
    /// tread plate, moulded plastic); on its own it also picks the two knobs
    /// that finish reads as. Pictures a rollout renders and a USD export
    /// keep the colour and the knobs and ignore the pattern.
    #[pyo3(signature = (name, metalness = None, roughness = None, *, opacity = None, finish = None))]
    fn set_obstacle_material(
        &self,
        name: &str,
        metalness: Option<f32>,
        roughness: Option<f32>,
        opacity: Option<f32>,
        finish: Option<&str>,
    ) -> PyResult<()> {
        if opacity.is_some_and(|v| !v.is_finite() || !(0.0..=1.0).contains(&v)) {
            return Err(PyValueError::new_err("opacity must be finite and in 0..1"));
        }
        let finish = match finish {
            None => None,
            Some(name) => Some(botrail_scene::Finish::parse(name).ok_or_else(|| {
                let known: Vec<&str> = botrail_scene::Finish::ALL
                    .iter()
                    .map(|f| f.as_str())
                    .collect();
                PyValueError::new_err(format!(
                    "finish must be one of {}, not {name:?}",
                    known.join(", ")
                ))
            })?),
        };
        let material = match (metalness, roughness, opacity, finish) {
            (None, None, None, None) => None,
            // One knob given is still an authored material; the other takes
            // the finish's own figure, else the studio's default, rather
            // than silently going to zero.
            (m, r, opacity, finish) => {
                let (fm, fr) = finish
                    .map(|f| f.defaults())
                    .unwrap_or((DEFAULT_METALNESS, DEFAULT_ROUGHNESS));
                Some(
                    botrail_scene::Material::new(m.unwrap_or(fm), r.unwrap_or(fr))
                        .with_opacity(opacity)
                        .with_finish(finish),
                )
            }
        };
        self.hub
            .set_obstacle_material(name, material)
            .map_err(scene_err)
    }

    /// Bakes `duration` seconds of the cell with **no program at all**:
    /// devices parked, robots holding their pose, and the physics engine
    /// settling, dropping or collapsing whatever it owns. The default is
    /// the whole cell (`bt.Physics(world=True)`, ground at `z = 0`):
    /// what is unsupported falls, what rests stays, what is bolted down
    /// (`set_physics(dynamic=False)`, device-driven, walkable, an
    /// equipment part pin) never moves. Pass `physics=bt.Physics(...)`
    /// to choose otherwise (`physics=True` is the declared scope). The
    /// result is an ordinary timeline — studio playback, USD export and
    /// pose queries all work — broadcast to the studio like any bake.
    /// `scenario` applies a named initial-state delta first.
    #[pyo3(signature = (duration, dt = 0.01, scenario = None, physics = None))]
    fn simulate_physics(
        &self,
        duration: f64,
        dt: f64,
        scenario: Option<&str>,
        physics: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<SequenceTimeline> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(PyValueError::new_err(format!(
                "dt must be positive, got {dt}"
            )));
        }
        if !(duration.is_finite() && duration > 0.0) {
            return Err(PyValueError::new_err(format!(
                "duration must be positive, got {duration}"
            )));
        }
        let mut options = botrail_scene::rollout::RolloutOptions {
            dt,
            max_duration: duration,
            ..Default::default()
        };
        let backend = match physics {
            None => {
                options.physics = Some(botrail_scene::rollout::PhysicsOptions::world());
                Some(Box::new(botrail_physics_rapier::RapierBackend::new())
                    as Box<dyn botrail_physics::PhysicsBackend>)
            }
            Some(_) => {
                let backend = physics_bake(&mut options, physics)?;
                if backend.is_none() {
                    return Err(PyValueError::new_err(
                        "simulate_physics needs a physics engine: physics=True, \
                         an engine name, or bt.Physics(...)",
                    ));
                }
                if options.physics.is_none() {
                    options.physics = Some(botrail_scene::rollout::PhysicsOptions::default());
                }
                backend
            }
        };
        let (timeline, scene) = self
            .hub
            .simulate_physics(duration, scenario, &options, backend)
            .map_err(PyValueError::new_err)?;
        Ok(SequenceTimeline {
            inner: timeline,
            scene,
        })
    }

    /// What a physics bake would hand the engine, before running it: the
    /// ground, every rigid unit (its obstacles, `fixed` or `dynamic`, the
    /// rule that decided it, its mass) and the count of obstacles
    /// mirrored individually. The default audits the whole cell
    /// (`bt.Physics(world=True)`); `physics=True` audits the declared
    /// scope. Robots are not listed — their lowering is the
    /// declaration's (`set_robot_physics`).
    #[pyo3(signature = (physics = None))]
    fn physics_plan(&self, physics: Option<&Bound<'_, PyAny>>) -> PyResult<PhysicsPlan> {
        let mut options = botrail_scene::rollout::RolloutOptions::default();
        let physics_options = match physics {
            None => botrail_scene::rollout::PhysicsOptions::world(),
            Some(_) => {
                physics_bake(&mut options, physics)?;
                options.physics.unwrap_or_default()
            }
        };
        let scene = self.hub.snapshot();
        Ok(PhysicsPlan {
            inner: scene.physics_plan(&physics_options),
        })
    }

    /// Marks an obstacle for physics: `dynamic=True` hands its pose to
    /// the engine during a physics bake (`simulate_sequence(...,
    /// physics=True)`) — it falls, collides, settles. All properties are
    /// inert on a kinematic bake, so authoring them never changes an
    /// existing cell. Repeated calls merge: only the knobs you pass
    /// change. `mass` in kg (unset derives it from the collision shape's
    /// volume at 1000 kg/m³); `ccd` enables continuous collision
    /// detection for small fast parts.
    #[pyo3(signature = (name, dynamic = None, mass = None, friction = None, restitution = None, linear_damping = None, angular_damping = None, ccd = None))]
    #[allow(clippy::too_many_arguments)]
    fn set_physics(
        &self,
        name: &str,
        dynamic: Option<bool>,
        mass: Option<f64>,
        friction: Option<f64>,
        restitution: Option<f64>,
        linear_damping: Option<f64>,
        angular_damping: Option<f64>,
        ccd: Option<bool>,
    ) -> PyResult<()> {
        let mut props = self.hub.obstacle_physics(name).unwrap_or_default();
        if let Some(dynamic) = dynamic {
            props.kind = if dynamic {
                botrail_physics::BodyKind::Dynamic
            } else {
                botrail_physics::BodyKind::Static
            };
        }
        if mass.is_some() {
            if let Some(m) = mass {
                if !(m.is_finite() && m > 0.0) {
                    return Err(PyValueError::new_err(format!(
                        "mass must be positive, got {m}"
                    )));
                }
            }
            props.mass = mass;
        }
        if let Some(friction) = friction {
            props.material.friction = friction;
        }
        if let Some(restitution) = restitution {
            props.material.restitution = restitution;
        }
        if let Some(linear_damping) = linear_damping {
            props.linear_damping = linear_damping;
        }
        if let Some(angular_damping) = angular_damping {
            props.angular_damping = angular_damping;
        }
        if let Some(ccd) = ccd {
            props.ccd = ccd;
        }
        self.hub
            .set_obstacle_physics(name, Some(props))
            .map_err(scene_err)
    }

    /// Attaches a colour key to an obstacle whose colours mean something
    /// — `stops` is a list of `((r, g, b), label)` swatches top to bottom,
    /// linear RGB, empty labels allowed — or clears it with `stops=None`.
    /// The studio draws it beside the viewport while the obstacle is in
    /// the scene. Presentation only.
    #[pyo3(signature = (name, title = "", stops = None))]
    fn set_obstacle_legend(
        &self,
        name: &str,
        title: &str,
        stops: Option<Vec<LegendStopArg>>,
    ) -> PyResult<()> {
        let legend = stops.map(|stops| botrail_scene::Legend {
            title: title.to_string(),
            stops: stops
                .into_iter()
                .map(|((r, g, b), label)| botrail_scene::LegendStop {
                    color: [r, g, b],
                    label,
                })
                .collect(),
        });
        self.hub
            .set_obstacle_legend(name, legend)
            .map_err(scene_err)
    }

    /// `(metalness, roughness)`, or `None` when the obstacle has no
    /// authored material.
    fn obstacle_material(&self, name: &str) -> PyResult<Option<(f32, f32)>> {
        self.hub.obstacle_material(name).map_err(scene_err)
    }

    /// The physics knobs an obstacle carries — what `set_physics` set, or
    /// the mass and physics material the stage it came from authored — as a
    /// dict (`dynamic`,
    /// `mass`, `friction`, `restitution`, `linear_damping`,
    /// `angular_damping`, `ccd`), or `None` when it carries none.
    fn obstacle_physics(&self, py: Python<'_>, name: &str) -> PyResult<Option<PyObject>> {
        let Some(props) = self.hub.obstacle_physics(name) else {
            return Ok(None);
        };
        let d = PyDict::new(py);
        d.set_item(
            "dynamic",
            matches!(props.kind, botrail_physics::BodyKind::Dynamic),
        )?;
        d.set_item("mass", props.mass)?;
        d.set_item("friction", props.material.friction)?;
        d.set_item("restitution", props.material.restitution)?;
        d.set_item("linear_damping", props.linear_damping)?;
        d.set_item("angular_damping", props.angular_damping)?;
        d.set_item("ccd", props.ccd)?;
        Ok(Some(d.into_any().unbind()))
    }

    /// The surface pattern (`"wood"`, `"checker_plate"`, `"plastic"`) the
    /// obstacle's material carries, or `None`.
    fn obstacle_finish(&self, name: &str) -> PyResult<Option<String>> {
        self.hub.obstacle_finish(name).map_err(scene_err)
    }

    /// Explicit alpha override, or None when the source/viewer supplies it.
    fn obstacle_opacity(&self, name: &str) -> PyResult<Option<f32>> {
        self.hub
            .with_scene(|scene| {
                let obstacle = scene
                    .obstacles()
                    .iter()
                    .find(|o| o.name == name)
                    .ok_or_else(|| botrail_scene::SceneError::UnknownObstacle(name.to_string()))?;
                Ok(obstacle.material.and_then(|m| m.opacity))
            })
            .map_err(scene_err)
    }

    #[pyo3(signature = (name, position, quaternion = None))]
    fn set_obstacle_pose(
        &self,
        name: &str,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
    ) -> PyResult<()> {
        self.hub
            .set_obstacle_pose(name, pose_from(position, quaternion))
            .map_err(scene_err)
    }

    #[getter]
    fn obstacle_names(&self) -> Vec<String> {
        self.hub.obstacle_names()
    }

    /// World pose of an obstacle as `(position, quaternion_xyzw)`.
    fn obstacle_pose(&self, name: &str) -> PyResult<([f64; 3], [f64; 4])> {
        self.hub
            .obstacle_pose(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown obstacle `{name}`")))
    }

    /// World-frame axis-aligned bounds of an obstacle, as `(min, max)`.
    /// A cell that has to sit a workpiece on a pallet asks the geometry
    /// where its underside is instead of hard-coding a measured number
    /// that quietly stops matching when the mesh is rebuilt.
    fn obstacle_bounds(&self, name: &str) -> PyResult<([f64; 3], [f64; 3])> {
        self.hub
            .obstacle_bounds(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown obstacle `{name}`")))
    }

    /// The size `(x, y, z)` of a box obstacle in its own frame (metres),
    /// or `None` when the obstacle is not a box. With `obstacle_pose`
    /// this is the plate itself rather than its world bounds: what a
    /// hole table is laid out in (`bt.assembly.hole_table`).
    fn obstacle_box(&self, name: &str) -> PyResult<Option<[f64; 3]>> {
        self.hub
            .obstacle_box(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown obstacle `{name}`")))
    }

    /// Renames a robot instance, returning the name it actually got (a
    /// name already taken is uniquified). Sequence actions, `robot_done`
    /// conditions and a zone sensor's watch list follow the robot, so a
    /// cell can be renamed after it has been authored.
    #[pyo3(signature = (robot, name))]
    fn rename_robot(&self, robot: &str, name: &str) -> PyResult<String> {
        let index = self.resolve_robot(Some(robot))?;
        Ok(self.hub.rename_robot(index, name))
    }

    /// Excuses one link pair of two *different* robots from collision
    /// checking — the escape hatch for arms that share a mount plate or are
    /// meant to touch. Unlike a robot's own self-collision matrix, which is
    /// generated by sampling, inter-robot pairs are never inferred: whether
    /// two arms may touch depends on where their bases stand, so it is the
    /// author's call.
    #[pyo3(signature = (robot_a, link_a, robot_b, link_b))]
    fn allow_inter_robot_collision(
        &self,
        robot_a: &str,
        link_a: &str,
        robot_b: &str,
        link_b: &str,
    ) -> PyResult<()> {
        self.hub
            .allow_inter_robot_collision(robot_a, link_a, robot_b, link_b)
            .map_err(PyValueError::new_err)
    }

    /// Whether an obstacle takes part in collision checking and physics
    /// (`set_obstacle_enabled`) — what a pool draw parks things out of.
    fn obstacle_enabled(&self, name: &str) -> PyResult<bool> {
        self.hub
            .snapshot()
            .obstacles()
            .iter()
            .find(|o| o.name == name)
            .map(|o| o.enabled)
            .ok_or_else(|| PyValueError::new_err(format!("unknown obstacle `{name}`")))
    }

    /// Whether an obstacle is drawn (`set_obstacle_visible`).
    fn obstacle_visible(&self, name: &str) -> PyResult<bool> {
        self.hub
            .snapshot()
            .obstacles()
            .iter()
            .find(|o| o.name == name)
            .map(|o| o.visible)
            .ok_or_else(|| PyValueError::new_err(format!("unknown obstacle `{name}`")))
    }

    /// An obstacle's display colour as linear RGB, or `None` when it has
    /// none and the viewer picks the shading.
    fn obstacle_color(&self, name: &str) -> PyResult<Option<[f32; 3]>> {
        self.hub
            .obstacle_color(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown obstacle `{name}`")))
    }

    /// Attaches an obstacle to a robot link at its current relative pose —
    /// a grasp. While attached the object follows the link (live, in
    /// planning, and in playback) and collides as part of the robot.
    /// `link=None` uses the TCP link; `touch_links=None` allows contact
    /// with the link's subtree (the gripper).
    /// `group` names the arm: `link=None` is then that arm's tip.
    #[pyo3(signature = (name, link = None, touch_links = None, robot = None, group = None))]
    fn attach(
        &self,
        name: &str,
        link: Option<&str>,
        touch_links: Option<Vec<String>>,
        robot: Option<&str>,
        group: Option<&str>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        self.hub
            .attach_obstacle_to(index, group, name, link, touch_links.as_deref())
            .map_err(scene_err)
    }

    /// Detaches an obstacle; its pose freezes where the robot holds it.
    fn detach(&self, name: &str) -> PyResult<()> {
        self.hub.detach_obstacle(name).map_err(scene_err)
    }

    /// Solves the joint values that close the robot's gripper on obstacle
    /// `name`, to a signed `clearance` from its surface (the default is
    /// half a millimetre of overtravel — measured to report contact
    /// reliably under physics without disturbing the part). Returns
    /// `{joint: value}`, ready to hand to `bt.seq.ramp`.
    ///
    /// Pose the grasp first — the solve runs at the current configuration
    /// and the part's current pose, the same contract as `attach`. Drive
    /// joints default to every actuated joint below the tool mount (mimic
    /// followers close with their drivers); a limitless drive joint needs
    /// its fully-closed value in `closed`.
    #[pyo3(signature = (name, robot = None, joints = None, closed = None, clearance = None))]
    fn grasp_close<'py>(
        &self,
        py: Python<'py>,
        name: &str,
        robot: Option<&str>,
        joints: Option<Vec<String>>,
        closed: Option<std::collections::HashMap<String, f64>>,
        clearance: Option<f64>,
    ) -> PyResult<Bound<'py, PyDict>> {
        let index = self.resolve_robot(robot)?;
        let closed: Option<Vec<(String, f64)>> = closed.map(|m| m.into_iter().collect());
        let solved = self
            .hub
            .grasp_close(
                index,
                name,
                joints.as_deref(),
                closed.as_deref(),
                clearance.unwrap_or(botrail_scene::grasp::DEFAULT_CLEARANCE),
            )
            .map_err(scene_err)?;
        let out = PyDict::new(py);
        for (joint, value) in solved {
            out.set_item(joint, value)?;
        }
        Ok(out)
    }

    /// Sets a robot link's contact material for physics bakes — the
    /// name-keyed sibling of `set_physics`, for the surface the robot
    /// brings to a contact (a fingertip's rubber pad). Inert without a
    /// physics backend; links keep the engine default (friction 0.5,
    /// restitution 0) unless set.
    #[pyo3(signature = (link, friction = None, restitution = None, robot = None))]
    fn set_link_material(
        &self,
        link: &str,
        friction: Option<f64>,
        restitution: Option<f64>,
        robot: Option<&str>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        self.hub
            .set_link_material(index, link, friction, restitution)
            .map_err(scene_err)
    }

    /// Declares a force-limited drive on the robot's gripper joints
    /// (design-grasping.md G3). Under `physics=True` the driven fingers
    /// become dynamic bodies moved by force-capped position motors: a
    /// grasped part is held by *friction*, so a too-weak cap or a
    /// too-fast carry slips for real, and `grasp_report()` reads the slip
    /// back. Without a physics backend the declaration is inert.
    ///
    /// * `joints` — driven actuated joints; default derives every
    ///   actuated joint below the tool mount (mimics follow either way).
    /// * `max_force` — per-joint force cap in N (prismatic) / N·m
    ///   (revolute); default is each joint's URDF effort limit.
    /// * `stiffness`, `damping` — motor gains; the defaults saturate the
    ///   cap within ~a millimetre and bound the free speed.
    /// * `finger_mass` — mass floor per driven finger body, kg (default
    ///   0.2, a finger-plus-carriage moving mass). The engine's contact
    ///   stiffness scales with the pair's masses, so a mesh-derived
    ///   few-gram finger cannot develop a newton-scale clamp.
    #[pyo3(signature = (joints = None, max_force = None, stiffness = None, damping = None, finger_mass = None, robot = None))]
    fn set_gripper_drive(
        &self,
        joints: Option<Vec<String>>,
        max_force: Option<f64>,
        stiffness: Option<f64>,
        damping: Option<f64>,
        finger_mass: Option<f64>,
        robot: Option<&str>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        self.hub
            .set_gripper_drive(
                index,
                joints.as_deref(),
                max_force,
                stiffness,
                damping,
                finger_mass,
            )
            .map_err(scene_err)
    }

    /// Binds a robot's grasp to a coil: the plant's side of a vacuum valve
    /// or a gripper solenoid (design-virtual-commissioning.md VC2). While
    /// `signal` is high the tool takes the nearest candidate part within
    /// `reach_m` of its surface; when it falls, it releases what it holds.
    /// Every edge counts, whoever made it — a step's `set_signal`, a
    /// controller's coil write on the wire, a force. A sequence on a bound
    /// tool writes the coil and never `attach`es: a PLC has no attach
    /// command, so the exchange and the PLCopen / ST exports carry only the
    /// coil.
    ///
    /// * `parts` — the obstacles the grasp may take, by name or group;
    ///   default any enabled obstacle nobody holds.
    /// * `reach_m` — how far from the tool's surface a part may be to be
    ///   taken; `None` runs no distance test and takes the nearest named
    ///   part on the rising edge wherever it stands (a part designated by
    ///   name, as an authored `attach` would). One of `parts` / `reach_m`
    ///   is required.
    /// * `link`, `group` — the anchor: a link, or the tip of an arm of a
    ///   dual-arm robot (default the TCP).
    /// * `touch_links` — links allowed to touch the carried part, as
    ///   `bt.seq.attach(touch_links=)`.
    #[pyo3(signature = (signal, robot = None, parts = None, reach_m = None, link = None, group = None, touch_links = None))]
    #[allow(clippy::too_many_arguments)]
    fn bind_grasp(
        &self,
        signal: &str,
        robot: Option<&str>,
        parts: Option<Vec<String>>,
        reach_m: Option<f64>,
        link: Option<&str>,
        group: Option<&str>,
        touch_links: Option<Vec<String>>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        self.hub
            .bind_grasp(
                signal,
                index,
                link,
                group,
                parts.as_deref(),
                reach_m,
                touch_links.as_deref(),
            )
            .map_err(scene_err)
    }

    /// Drops the grasp that follows `signal`.
    fn unbind_grasp(&self, signal: &str) -> PyResult<()> {
        self.hub.unbind_grasp(signal).map_err(scene_err)
    }

    /// The grasps bound to coils: one dict per binding with `signal`,
    /// `robot`, `link`, `parts`, `reach_m`, `group`, `touch_links`.
    fn grasp_bindings<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        let robots = self.hub.with_scene(|scene| {
            scene
                .robots()
                .iter()
                .map(|r| (r.name.clone(), r.model.clone()))
                .collect::<Vec<_>>()
        });
        self.hub
            .grasp_bindings()
            .iter()
            .map(|b| {
                let d = PyDict::new(py);
                d.set_item("signal", &b.signal)?;
                d.set_item("robot", &robots[b.robot].0)?;
                d.set_item("link", &robots[b.robot].1.links[b.link].name)?;
                d.set_item("parts", b.parts.clone())?;
                d.set_item("reach_m", b.reach_m)?;
                d.set_item("group", b.group.clone())?;
                d.set_item("touch_links", b.touch_links.clone())?;
                Ok(d)
            })
            .collect()
    }

    /// Declares a robot dynamic under physics bakes (design-rl-dynamics.md):
    /// every link with geometry becomes a rigid body weighing what its
    /// model states (URDF `<inertial>`, USD `PhysicsMassAPI`; else its
    /// shape at the default density, at least `mass_floor` kg), every
    /// joint a force-capped servo following the planned motion, and the
    /// baked track is the physical joint state read back each scan. The
    /// base assembly stays on its stand (or vehicle). Without a physics
    /// backend the declaration is inert; `dynamic=False` removes it.
    ///
    /// * `max_force` — servo force cap in N·m (revolute) / N (prismatic);
    ///   default each joint's URDF effort limit, which must then exist.
    /// * `damping` — the velocity loop's gain (default the cap per
    ///   0.02 rad/s or 2 mm/s of velocity error).
    /// * `mass_floor` — least mass of a link without inertials (default 0.2 kg).
    /// * `armature` — reflected drive inertia per joint, kg·m² revolute /
    ///   kg prismatic (default 0.1 / 10): a geared motor's rotor through
    ///   the gear ratio squared, which also keeps a light wrist from
    ///   drooping under the impulse-solved motor.
    ///
    /// * `floating` — the base's kind under physics: `True` a free rigid
    ///   body (it falls, tips and collapses with the rest — a walker on
    ///   its feet, a multirotor), `False` a mirror on its stand or vehicle
    ///   whatever the scope, `None` (default) lets the bake derive it: a
    ///   world-scope bake (`bt.Physics(world=True)`) floats walkers and
    ///   aircraft, the declared scope floats nothing.
    ///
    /// A dynamic robot is what `botrail.rl.Torque` drives.
    #[pyo3(signature = (robot = None, dynamic = true, max_force = None, damping = None, mass_floor = None, armature = None, floating = None))]
    #[allow(clippy::too_many_arguments)]
    fn set_robot_physics(
        &self,
        robot: Option<&str>,
        dynamic: bool,
        max_force: Option<f64>,
        damping: Option<f64>,
        mass_floor: Option<f64>,
        armature: Option<f64>,
        floating: Option<bool>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        self.hub
            .set_robot_dynamics(
                index, dynamic, max_force, damping, mass_floor, armature, floating,
            )
            .map_err(scene_err)
    }

    /// Whether the named robot (or the only one) is declared dynamic.
    #[pyo3(signature = (robot = None))]
    fn robot_physics(&self, robot: Option<&str>) -> PyResult<bool> {
        let index = self.resolve_robot(robot)?;
        Ok(self.hub.robot_dynamics(index))
    }

    /// Attached obstacles as `(object, link)` name pairs.
    #[getter]
    fn attachments(&self) -> Vec<(String, String)> {
        self.hub.attachments()
    }

    /// Writes the scene to a USD layer that opens in usdview / Omniverse /
    /// Blender. With a `trajectory`, an animation: robot link motion as
    /// timeSamples, obstacles as prims, grasped objects riding along —
    /// `robot` names the instance the trajectory belongs to (required when
    /// the scene has several). Without one, the cell as it stands: robots
    /// at their current joint positions, every visible obstacle at its
    /// pose, toolpaths and cameras — the static layer a layout is handed
    /// around as. The extension picks the serialization — `.usda` text,
    /// `.usdc`/`.usd` binary crate (about half the size). USD-sourced
    /// robots reference their original stage (assets copied to a sibling
    /// `<stem>_assets/` directory); URDF robots are authored from the
    /// model's visuals. Returns exporter warnings.
    ///
    /// `physics=` writes the static cell as a *simulation stage* instead —
    /// the world a physics engine can own (Isaac Sim / Isaac Lab), in
    /// UsdPhysics: robots as articulations (links with mass and
    /// colliders, joints with limits and drives), the dynamic units of
    /// `physics_plan()` as rigid bodies, what a device moves as kinematic
    /// bodies, everything else that collides as static colliders, a
    /// conveyor's belt with a surface velocity, the ground as a plane.
    /// The vocabulary is a bake's: `True` is the declared scope,
    /// `bt.Physics(world=True)` the whole cell. Collision follows
    /// `enabled`, the picture follows `visible` (an invisible collision
    /// proxy is authored as a guide). It does not combine with a
    /// `trajectory`: an animation and a simulation would fight over the
    /// same prims.
    #[pyo3(signature = (path, trajectory = None, fps = 60.0, robot = None, physics = None))]
    fn export_usd(
        &self,
        path: PathBuf,
        trajectory: Option<&Trajectory>,
        fps: f64,
        robot: Option<&str>,
        physics: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<Vec<String>> {
        let mut bake = botrail_scene::rollout::RolloutOptions::default();
        let simulate = physics_bake(&mut bake, physics)?.is_some();
        if simulate {
            if trajectory.is_some() {
                return Err(PyValueError::new_err(
                    "`physics=` writes a simulation stage, which has no animation: \
                     export the trajectory on its own, without `physics=`",
                ));
            }
            if robot.is_some() {
                return Err(PyValueError::new_err(
                    "`robot` names the instance a trajectory belongs to; \
                     a simulation stage takes the whole scene",
                ));
            }
            return self
                .hub
                .export_simulation_usd(&path, &bake.physics.unwrap_or_default())
                .map_err(PyValueError::new_err);
        }
        match trajectory {
            Some(trajectory) => {
                let index = self.resolve_robot(robot)?;
                self.hub
                    .export_trajectory_usd(index, &trajectory.inner, &path, fps)
                    .map_err(PyValueError::new_err)
            }
            None => {
                if robot.is_some() {
                    return Err(PyValueError::new_err(
                        "`robot` names the instance a trajectory belongs to; \
                         a static export takes the whole scene",
                    ));
                }
                self.hub
                    .export_scene_usd(&path)
                    .map_err(PyValueError::new_err)
            }
        }
    }

    /// Plays a baked USD recording (an Isaac Sim capture or a botrail
    /// export) on the scene's robots and broadcasts it to the studio.
    /// Joint playback is used when the layer carries `JointStateAPI`
    /// samples for every actuated joint; otherwise the recorded body
    /// transforms are replayed directly (`force_transforms` forces the
    /// latter). With several robots each is located at
    /// `/World/<sanitized instance name>` (the export convention);
    /// `robot_roots` maps instance names to prim paths when the recording
    /// placed them elsewhere. Returns `{"mode", "duration", "warnings"}`.
    #[pyo3(signature = (path, force_transforms = false, robot_roots = None))]
    fn play_usd_animation<'py>(
        &self,
        py: Python<'py>,
        path: PathBuf,
        force_transforms: bool,
        robot_roots: Option<std::collections::HashMap<String, String>>,
    ) -> PyResult<Bound<'py, PyDict>> {
        let (mode, duration, warnings, object_tracks) = self
            .hub
            .play_usd_animation(
                &path,
                force_transforms,
                robot_roots
                    .map(|m| m.into_iter().collect())
                    .unwrap_or_default(),
            )
            .map_err(PyValueError::new_err)?;
        let out = PyDict::new(py);
        out.set_item("mode", mode)?;
        out.set_item("duration", duration)?;
        out.set_item("warnings", warnings)?;
        out.set_item("object_tracks", object_tracks)?;
        Ok(out)
    }

    // ------------------------------------------------------------ sequences

    /// Declares (or re-initializes) an internal signal — a PLC internal
    /// relay written by `bt.seq.set_signal` actions and read by
    /// `bt.seq.signal` transitions.
    #[pyo3(signature = (name, initial = false))]
    fn define_signal(&self, name: &str, initial: bool) {
        self.hub.define_signal(name, initial);
    }

    fn remove_signal(&self, name: &str) -> PyResult<()> {
        self.hub.remove_signal(name).map_err(scene_err)
    }

    /// Declares (or re-initializes) an internal word — a PLC data
    /// register: a setpoint, a computed value, a process quantity.
    /// Compared with `bt.seq.word(name) >= ...`, written by
    /// `bt.seq.set_word` and a rung's `.move(...)`. `integer=True` makes
    /// it an `INT` (every write rounds), else a `REAL`.
    #[pyo3(signature = (name, initial = 0.0, integer = false))]
    fn define_word(&self, name: &str, initial: f64, integer: bool) -> PyResult<()> {
        self.hub
            .define_word(name, initial, integer)
            .map_err(scene_err)
    }

    fn remove_word(&self, name: &str) -> PyResult<()> {
        self.hub.remove_word(name).map_err(scene_err)
    }

    /// Declared internal words as `(name, initial, integer)`.
    #[getter]
    fn words(&self) -> Vec<(String, f64, bool)> {
        self.hub.with_scene(|scene| {
            scene
                .words()
                .iter()
                .map(|w| (w.name.clone(), w.initial, w.integer))
                .collect()
        })
    }

    /// Adds an analog input: a transmitter on a 4–20 mA loop measuring the
    /// word lane `source` (a defined word, `<device>.encoder`) over
    /// `range` — the engineering value at 4 mA and at 20 mA — into an
    /// input module whose counts run over `raw`. Programs read the scaled
    /// value as `bt.seq.word(name)` and the counts as
    /// `bt.seq.word(name + ".raw")`; an open loop (`bt.io.open(name)`)
    /// reads 0 mA, below `raw[0]`.
    /// `place` names the obstacle that is the transmitter's body: the
    /// studio hangs the input's tag there.
    #[pyo3(signature = (name, source, range, unit = "", raw = (0, 4000), place = None))]
    fn add_analog(
        &self,
        name: &str,
        source: &str,
        range: (f64, f64),
        unit: &str,
        raw: (i64, i64),
        place: Option<String>,
    ) -> PyResult<()> {
        self.hub
            .upsert_analog(botrail_scene::seq::Analog {
                name: name.to_string(),
                source: source.to_string(),
                range,
                unit: unit.to_string(),
                raw,
                place,
            })
            .map_err(scene_err)
    }

    fn remove_analog(&self, name: &str) -> PyResult<()> {
        self.hub.remove_analog(name).map_err(scene_err)
    }

    /// The analog inputs as dicts: `name`, `source`, `range`, `unit`, `raw`.
    #[getter]
    fn analogs<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        let analogs = self.hub.with_scene(|scene| scene.analogs().to_vec());
        analogs
            .into_iter()
            .map(|a| {
                let d = PyDict::new(py);
                d.set_item("name", a.name)?;
                d.set_item("source", a.source)?;
                d.set_item("range", a.range)?;
                d.set_item("unit", a.unit)?;
                d.set_item("raw", a.raw)?;
                d.set_item("place", a.place)?;
                Ok(d)
            })
            .collect()
    }

    /// Binds a weld flash to a signal at a robot's TCP: while the signal
    /// is true during playback, the studio draws an arc flash there and
    /// the USD export blinks an emissive prim. Pure presentation, driven
    /// by the same baked signal a weld controller's "current on" output
    /// would be — declare the signal first (`define_signal`), author it
    /// from the sequence that owns the weld.
    #[pyo3(signature = (name, signal, robot))]
    fn add_weld_flash(&self, name: &str, signal: &str, robot: &str) -> PyResult<()> {
        self.hub
            .add_weld_flash(name, signal, robot)
            .map_err(scene_err)
    }

    /// Binds an accumulating cut trace to a signal at a robot's TCP:
    /// while the signal is true during playback, the studio draws the
    /// TCP's trail (the cut so far) and spins `spin_link` if given. Pure
    /// presentation, like `add_weld_flash`; in USD the toolpath curves
    /// already carry the picture.
    /// Binds a spin effect to a signal: while the signal is true during
    /// playback, the studio turns `link` of `robot` about its own Z —
    /// a screwdriver's bit running a screw down — and draws nothing else.
    /// Pure presentation, like `add_weld_flash`; USD export carries
    /// nothing for it.
    #[pyo3(signature = (name, signal, robot, link))]
    fn add_spin(&self, name: &str, signal: &str, robot: &str, link: &str) -> PyResult<()> {
        self.hub
            .add_spin(name, signal, robot, link)
            .map_err(scene_err)
    }

    /// The indicator lamps declared (`add_lamp`), each as `{name, signal,
    /// obstacle, color}`.
    fn lamps<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        let lamps: Vec<_> = self.hub.with_scene(|scene| {
            scene
                .weld_flashes()
                .iter()
                .filter(|f| f.kind == botrail_scene::seq::FlashKind::Lamp)
                .map(|f| {
                    (
                        f.name.clone(),
                        f.signal.clone(),
                        f.obstacle.clone().unwrap_or_default(),
                        f.color.unwrap_or([1.0, 0.0, 0.0]),
                    )
                })
                .collect()
        });
        lamps
            .into_iter()
            .map(|(name, signal, obstacle, color)| {
                let d = PyDict::new(py);
                d.set_item("name", name)?;
                d.set_item("signal", signal)?;
                d.set_item("obstacle", obstacle)?;
                d.set_item("color", (color[0], color[1], color[2]))?;
                Ok(d)
            })
            .collect()
    }

    /// Binds an indicator lamp to a signal: `obstacle` is drawn lit in
    /// `color` (linear RGB, default red) while `signal` — an internal
    /// signal or a sensor's lane — is on, as authored otherwise. The pilot
    /// light a PLC drives with an output, shown the way the operator sees
    /// it. Pure presentation, like `add_weld_flash`; USD export carries
    /// nothing for it.
    #[pyo3(signature = (name, signal, obstacle, color = (1.0, 0.0, 0.0)))]
    fn add_lamp(
        &self,
        name: &str,
        signal: &str,
        obstacle: &str,
        color: (f32, f32, f32),
    ) -> PyResult<()> {
        self.hub
            .add_lamp(name, signal, obstacle, [color.0, color.1, color.2])
            .map_err(scene_err)
    }

    #[pyo3(signature = (name, signal, robot, spin_link = None))]
    fn add_cut_trace(
        &self,
        name: &str,
        signal: &str,
        robot: &str,
        spin_link: Option<&str>,
    ) -> PyResult<()> {
        self.hub
            .add_cut_trace(name, signal, robot, spin_link)
            .map_err(scene_err)
    }

    /// Binds a spray-cone effect to a signal at a robot's TCP: while the
    /// signal is true during playback, the studio draws a translucent
    /// cone `length` long and `radius` wide at its base along the TCP's
    /// spray direction (its -Z), and USD export carries a beam of the
    /// same size with animated visibility. Bind it to the effective
    /// trigger a timeline writes with `with_trigger_signal` so it
    /// follows what actually sprayed rather than the enable alone. Pure
    /// presentation, like `add_weld_flash`.
    #[pyo3(signature = (name, signal, robot, length = 0.25, radius = 0.08))]
    fn add_spray_cone(
        &self,
        name: &str,
        signal: &str,
        robot: &str,
        length: f64,
        radius: f64,
    ) -> PyResult<()> {
        self.hub
            .add_spray_cone(name, signal, robot, length, radius)
            .map_err(scene_err)
    }

    /// Declared internal signals as `(name, initial)` pairs.
    #[getter]
    fn signals(&self) -> Vec<(String, bool)> {
        self.hub.signals()
    }

    /// Adds a box-shaped presence sensor: its name becomes a read-only
    /// input signal, ON while a watched body overlaps the zone. `watch` is
    /// a list of obstacle names (default: every obstacle); pass
    /// `watch_robot=True` to sense robot links too (with `watch=[]` for a
    /// robot-only light curtain).
    /// `watch_groups=[(robot, group), ...]` watches the named arms only —
    /// the interlock zone that sees one arm of a dual-arm robot and not
    /// the other.
    ///
    /// `ids={"carrier_a": 1, "carrier_b": 2}` makes the zone an
    /// identification reader (RFID, code reader): besides its presence
    /// lane it records the word lane `<name>.id` — the smallest id among
    /// the watched bodies it sees, 0 for none — which a controller reads
    /// once declared on it (`declare_io("<name>.id", role="input",
    /// host="PLC1")`).
    #[pyo3(signature = (name, position, size, quaternion = None, watch = None, watch_robot = false, watch_robots = None, mount = None, watch_groups = None, ids = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_zone_sensor(
        &self,
        name: &str,
        position: [f64; 3],
        size: [f64; 3],
        quaternion: Option<[f64; 4]>,
        watch: Option<Vec<String>>,
        watch_robot: bool,
        watch_robots: Option<Vec<String>>,
        mount: Option<String>,
        watch_groups: Option<Vec<(String, String)>>,
        ids: Option<std::collections::BTreeMap<String, i64>>,
    ) -> PyResult<()> {
        if let Some(ids) = &ids {
            for (obstacle, id) in ids {
                if *id <= 0 || *id > i16::MAX as i64 {
                    return Err(PyValueError::new_err(format!(
                        "id {id} of {obstacle:?} must be 1..=32767 (0 means nothing seen)"
                    )));
                }
            }
        }
        self.hub
            .upsert_sensor(botrail_scene::seq::Sensor {
                name: name.to_string(),
                kind: botrail_scene::seq::SensorKind::Zone {
                    pose: pose_from(position, quaternion),
                    size: nalgebra::Vector3::new(size[0], size[1], size[2]),
                },
                watch: sensor_watch(watch, watch_robot, watch_robots, watch_groups),
                mount,
                ids: ids.map(|m| m.into_iter().collect()),
            })
            .map_err(scene_err)
    }

    /// Adds a photoelectric beam sensor between two world points, ON while
    /// the beam is interrupted. Watch semantics as in `add_zone_sensor`.
    #[pyo3(signature = (name, frm, to, radius = 0.005, watch = None, watch_robot = false, watch_robots = None, mount = None, watch_groups = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_beam_sensor(
        &self,
        name: &str,
        frm: [f64; 3],
        to: [f64; 3],
        radius: f64,
        watch: Option<Vec<String>>,
        watch_robot: bool,
        watch_robots: Option<Vec<String>>,
        mount: Option<String>,
        watch_groups: Option<Vec<(String, String)>>,
    ) -> PyResult<()> {
        self.hub
            .upsert_sensor(botrail_scene::seq::Sensor {
                name: name.to_string(),
                kind: botrail_scene::seq::SensorKind::Beam {
                    from: nalgebra::Point3::new(frm[0], frm[1], frm[2]),
                    to: nalgebra::Point3::new(to[0], to[1], to[2]),
                    radius,
                },
                watch: sensor_watch(watch, watch_robot, watch_robots, watch_groups),
                mount,
                ids: None,
            })
            .map_err(scene_err)
    }

    /// Adds a vision presence sensor looking through `camera`: its name
    /// becomes a read-only input signal, ON while a watched body overlaps
    /// the camera's view frustum. `detect_range` narrows the detection
    /// band along the view axis (default: the camera's near/far clip);
    /// `occlusion` (default on) ray-tests each candidate's origin against
    /// the other obstacles, so a body hidden behind another does not trip
    /// it. Geometry only — no pixels are rendered or interpreted, and
    /// robot links (when watched) detect by overlap alone.
    #[pyo3(signature = (name, camera, watch = None, watch_robot = false, watch_robots = None, detect_range = None, occlusion = true))]
    #[allow(clippy::too_many_arguments)]
    fn add_vision_sensor(
        &self,
        name: &str,
        camera: &str,
        watch: Option<Vec<String>>,
        watch_robot: bool,
        watch_robots: Option<Vec<String>>,
        detect_range: Option<[f64; 2]>,
        occlusion: bool,
    ) -> PyResult<()> {
        self.hub
            .upsert_sensor(botrail_scene::seq::Sensor {
                name: name.to_string(),
                kind: botrail_scene::seq::SensorKind::Vision {
                    camera: camera.to_string(),
                    detect_range,
                    occlusion,
                },
                watch: sensor_watch(watch, watch_robot, watch_robots, None),
                mount: None,
                ids: None,
            })
            .map_err(scene_err)
    }

    /// Adds a laser-scanner field sweeping through `lidar`: its name
    /// becomes a read-only input signal, ON while a watched body crosses
    /// the scanner's scan-plane sector. `range` shrinks the field radius
    /// (default: the lidar's max range) and `sector=(start, end)` narrows
    /// its angular window (degrees in the scan frame, 0 = +X, CCW;
    /// default: the full sweep) — one scanner carries several fields, the
    /// warning/protective field-set shape. `shadowing` (default on)
    /// ray-tests each candidate's origin against the other obstacles, so
    /// a body hidden behind another does not trip it. Geometry only — no
    /// per-angle rays are cast, robot links (when watched) detect by
    /// overlap alone, and a vehicle-mounted field ignores its own
    /// machine's body.
    #[pyo3(signature = (name, lidar, watch = None, watch_robot = false, watch_robots = None, range = None, sector = None, shadowing = true))]
    #[allow(clippy::too_many_arguments)]
    fn add_field_sensor(
        &self,
        name: &str,
        lidar: &str,
        watch: Option<Vec<String>>,
        watch_robot: bool,
        watch_robots: Option<Vec<String>>,
        range: Option<f64>,
        sector: Option<[f64; 2]>,
        shadowing: bool,
    ) -> PyResult<()> {
        self.hub
            .upsert_sensor(botrail_scene::seq::Sensor {
                name: name.to_string(),
                kind: botrail_scene::seq::SensorKind::Field {
                    lidar: lidar.to_string(),
                    range,
                    sector,
                    shadowing,
                },
                watch: sensor_watch(watch, watch_robot, watch_robots, None),
                mount: None,
                ids: None,
            })
            .map_err(scene_err)
    }

    fn remove_sensor(&self, name: &str) -> PyResult<()> {
        self.hub.remove_sensor(name).map_err(scene_err)
    }

    #[getter]
    fn sensor_names(&self) -> Vec<String> {
        self.hub.sensor_names()
    }

    /// Adds a camera: a named viewpoint with pinhole optics, drawn as a
    /// frustum in the studio. Presentation only — it publishes no signal
    /// and never affects planning or the cycle. `position`/`quaternion`
    /// are in the mount frame (-Z looks, +Y is image-up); `look_at` aims
    /// the camera at a world point instead of giving a quaternion. Mount
    /// it with `mount=` (a vehicle device) or `robot=`/`link=` (a wrist
    /// camera); default is a world fixture. `fov` is the horizontal field
    /// of view in degrees (default 60); `resolution` sets the frustum
    /// aspect and the pixel size of exports (default 1280x720).
    ///
    /// `from_catalog=` names a `sensor.camera` package: its flat specs
    /// become the optics defaults (fov/resolution and, from the range
    /// specs, near/far), explicit arguments still win, and the package's
    /// identity lands on the BOM (`set_part(kind="camera")`). With an
    /// explicit pose, `position`/`quaternion` place the package's *mount
    /// face* and the optical axis follows the package's own calibration
    /// (`frames.camera_frames`); `look_at` aims the optical axis itself.
    #[pyo3(signature = (name, position = [0.0, 0.0, 0.0], quaternion = None, look_at = None, fov = None, resolution = None, near = None, far = None, mount = None, robot = None, link = None, from_catalog = None, revision = None, body_visible = true))]
    #[allow(clippy::too_many_arguments)]
    fn add_camera(
        &self,
        py: Python<'_>,
        name: &str,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
        look_at: Option<[f64; 3]>,
        fov: Option<f64>,
        resolution: Option<[u32; 2]>,
        near: Option<f64>,
        far: Option<f64>,
        mount: Option<String>,
        robot: Option<String>,
        link: Option<String>,
        from_catalog: Option<String>,
        revision: Option<String>,
        body_visible: bool,
    ) -> PyResult<()> {
        let package = from_catalog
            .as_deref()
            .map(|query| catalog::camera_from_catalog(py, query, revision.as_deref()))
            .transpose()?;
        let fov = fov
            .or(package.as_ref().and_then(|p| p.fov_h_deg))
            .unwrap_or(60.0);
        let resolution = resolution
            .or(package.as_ref().and_then(|p| p.resolution))
            .unwrap_or([1280, 720]);
        let near = near
            .or(package.as_ref().and_then(|p| p.near))
            .unwrap_or(0.05);
        let far = far.or(package.as_ref().and_then(|p| p.far)).unwrap_or(30.0);
        let camera_mount = match (mount, robot, link) {
            (None, None, None) => botrail_scene::seq::CameraMount::World,
            (Some(device), None, None) => botrail_scene::seq::CameraMount::Vehicle { device },
            (None, Some(robot), Some(link)) => {
                botrail_scene::seq::CameraMount::Link { robot, link }
            }
            (None, Some(_), None) => {
                return Err(PyValueError::new_err(
                    "a robot-mounted camera needs link= (the link it is bolted to)",
                ))
            }
            _ => {
                return Err(PyValueError::new_err(
                    "pass either mount= (a vehicle) or robot=/link=, not both",
                ))
            }
        };
        let pose = match look_at {
            Some(target) => {
                if quaternion.is_some() {
                    return Err(PyValueError::new_err(
                        "pass either quaternion= or look_at=, not both",
                    ));
                }
                if !matches!(camera_mount, botrail_scene::seq::CameraMount::World) {
                    return Err(PyValueError::new_err(
                        "look_at= aims a world fixture; a mounted camera moves, so give \
                         its quaternion in the mount frame instead",
                    ));
                }
                look_at_pose(position, target)?
            }
            // The given pose places the package's mount face; the optical
            // axis follows its calibration. (`look_at` above aims the
            // optical axis itself, so the offset does not apply there.)
            None => match package.as_ref().and_then(|p| p.optical_offset) {
                Some(offset) => pose_from(position, quaternion) * offset,
                None => pose_from(position, quaternion),
            },
        };
        self.hub
            .upsert_camera(botrail_scene::seq::Camera {
                name: name.to_string(),
                body_visible,
                mount: camera_mount,
                pose,
                fov_deg: fov,
                resolution,
                near,
                far,
            })
            .map_err(scene_err)?;
        if let Some(pkg) = package {
            // The identity a BOM line names it by — the same shape
            // `bt.catalog.Product.identify` writes.
            let mut attributes = std::collections::BTreeMap::new();
            for (key, value) in &pkg.meta.specs {
                attributes.insert(key.clone(), botrail_scene::part::PartAttr::Number(*value));
            }
            let part = botrail_scene::part::Part {
                catalog: Some(botrail_scene::part::CatalogRef {
                    id: pkg.id,
                    revision: Some(pkg.revision),
                }),
                manufacturer: pkg.meta.manufacturer,
                model: pkg.meta.product,
                category: pkg.meta.category,
                description: None,
                qty: 1,
                attributes,
            };
            self.hub
                .set_part(
                    name,
                    Some(botrail_scene::part::PartTargetKind::Camera),
                    part,
                )
                .map_err(scene_err)?;
        }
        Ok(())
    }

    fn remove_camera(&self, name: &str) -> PyResult<()> {
        self.hub.remove_camera(name).map_err(scene_err)
    }

    #[getter]
    fn camera_names(&self) -> Vec<String> {
        self.hub.camera_names()
    }

    /// The horizontal field of view (degrees) of the named camera — what
    /// a picture channel's default decimation cell is sized from.
    fn camera_fov(&self, name: &str) -> PyResult<f64> {
        self.hub
            .snapshot()
            .cameras()
            .iter()
            .find(|c| c.name == name)
            .map(|c| c.fov_deg)
            .ok_or_else(|| PyValueError::new_err(format!("unknown camera `{name}`")))
    }

    /// Adds a LiDAR scanner: a named scan origin with a planar sweep,
    /// drawn as a sector in the studio. Presentation only — it publishes
    /// no signal and never affects planning or the cycle (a field sensor
    /// referencing it is the planned signal path). The scan plane is the
    /// local XY plane, angle 0 along +X, counter-clockwise toward +Y (the
    /// ROS laser frame); `yaw` aims that +X heading in the mount frame
    /// (degrees about +Z) instead of giving a quaternion. Mount it with
    /// `mount=` (a vehicle device) or `robot=`/`link=`; default is a
    /// world fixture. `fov` is the full scan angle in degrees up to 360
    /// (default 270), `range` the measuring band `[min, max]` in meters
    /// (default (0.05, 20.0)), `resolution` the angular step in degrees
    /// the scan API will default to (default 0.5).
    ///
    /// `from_catalog=` names a `sensor.lidar` package: its flat specs
    /// become the sweep defaults (fov/resolution and, from the range
    /// specs, the measuring band), explicit arguments still win, and the
    /// package's identity lands on the BOM (`set_part(kind="lidar")`).
    /// The given pose places the package's *mount face* and the scan
    /// origin follows the package's own frame (`frames.lidar_frames` —
    /// ROS laser convention, which is botrail's, so no rotation fix).
    #[pyo3(signature = (name, position = [0.0, 0.0, 0.0], quaternion = None, yaw = None, fov = None, range = None, resolution = None, channels = None, vfov = None, mount = None, robot = None, link = None, from_catalog = None, revision = None, body_visible = true))]
    #[allow(clippy::too_many_arguments)]
    fn add_lidar(
        &self,
        py: Python<'_>,
        name: &str,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
        yaw: Option<f64>,
        fov: Option<f64>,
        range: Option<[f64; 2]>,
        resolution: Option<f64>,
        channels: Option<u32>,
        vfov: Option<f64>,
        mount: Option<String>,
        robot: Option<String>,
        link: Option<String>,
        from_catalog: Option<String>,
        revision: Option<String>,
        body_visible: bool,
    ) -> PyResult<()> {
        let package = from_catalog
            .as_deref()
            .map(|query| catalog::lidar_from_catalog(py, query, revision.as_deref()))
            .transpose()?;
        let fov = fov
            .or(package.as_ref().and_then(|p| p.scan_fov_deg))
            .unwrap_or(270.0);
        let range = range
            .or(package.as_ref().and_then(|p| p.range))
            .unwrap_or([0.05, 20.0]);
        let resolution = resolution
            .or(package.as_ref().and_then(|p| p.resolution_deg))
            .unwrap_or(0.5);
        let channels = channels
            .or(package.as_ref().and_then(|p| p.channels))
            .unwrap_or(1);
        let vfov = vfov
            .or(package.as_ref().and_then(|p| p.vfov_deg))
            .unwrap_or(0.0);
        let lidar_mount = match (mount, robot, link) {
            (None, None, None) => botrail_scene::seq::LidarMount::World,
            (Some(device), None, None) => botrail_scene::seq::LidarMount::Vehicle { device },
            (None, Some(robot), Some(link)) => botrail_scene::seq::LidarMount::Link { robot, link },
            (None, Some(_), None) => {
                return Err(PyValueError::new_err(
                    "a robot-mounted lidar needs link= (the link it is bolted to)",
                ))
            }
            _ => {
                return Err(PyValueError::new_err(
                    "pass either mount= (a vehicle) or robot=/link=, not both",
                ))
            }
        };
        let mount_pose = match yaw {
            Some(deg) => {
                if quaternion.is_some() {
                    return Err(PyValueError::new_err(
                        "pass either quaternion= or yaw=, not both",
                    ));
                }
                let half = deg.to_radians() / 2.0;
                pose_from(position, Some([0.0, 0.0, half.sin(), half.cos()]))
            }
            None => pose_from(position, quaternion),
        };
        // The given pose (yaw included) places the package's mount face;
        // the scan origin follows its own calibration.
        let pose = match package.as_ref().and_then(|p| p.scan_offset) {
            Some(offset) => mount_pose * offset,
            None => mount_pose,
        };
        self.hub
            .upsert_lidar(botrail_scene::seq::Lidar {
                name: name.to_string(),
                body_visible,
                mount: lidar_mount,
                pose,
                fov_deg: fov,
                range,
                resolution_deg: resolution,
                channels,
                vfov_deg: vfov,
            })
            .map_err(scene_err)?;
        if let Some(pkg) = package {
            // The identity a BOM line names it by — the same shape
            // `bt.catalog.Product.identify` writes.
            let mut attributes = std::collections::BTreeMap::new();
            for (key, value) in &pkg.meta.specs {
                attributes.insert(key.clone(), botrail_scene::part::PartAttr::Number(*value));
            }
            let part = botrail_scene::part::Part {
                catalog: Some(botrail_scene::part::CatalogRef {
                    id: pkg.id,
                    revision: Some(pkg.revision),
                }),
                manufacturer: pkg.meta.manufacturer,
                model: pkg.meta.product,
                category: pkg.meta.category,
                description: None,
                qty: 1,
                attributes,
            };
            self.hub
                .set_part(name, Some(botrail_scene::part::PartTargetKind::Lidar), part)
                .map_err(scene_err)?;
        }
        Ok(())
    }

    fn remove_lidar(&self, name: &str) -> PyResult<()> {
        self.hub.remove_lidar(name).map_err(scene_err)
    }

    #[getter]
    fn lidar_names(&self) -> Vec<String> {
        self.hub.lidar_names()
    }

    /// Simulates one sweep of the named lidar: one ray per beam at the
    /// scanner's angular resolution, against the scene's *collision*
    /// shapes — obstacles and robot links alike, massing bodies included.
    /// That is the honest complement of `capture_depth` (the rendered
    /// meshes): what the scan sees is what the cell can hit. Blind-spot
    /// analysis in one call: `0.0` ranges are no-returns, `hits` names
    /// what each beam struck, `points()`/`save_ply()` give the cloud.
    /// Deterministic — two calls return identical data.
    ///
    /// Without `t` the sweep sees the scene as it stands (a parked
    /// vehicle, the current joint pose). `t` sweeps at that instant of
    /// the last baked cycle instead — joints, moved objects and the
    /// vehicle the scanner rides all follow the timeline's tracks
    /// (clamped to the duration; simulate a sequence first).
    ///
    /// `noise` adds Gaussian range noise, 1σ meters (a datasheet's
    /// ±3 cm accuracy reads as `noise=0.03`) — what a beam hits never
    /// changes, only how far it reports it, clamped to the measuring
    /// band. Still deterministic: the draw is a pure hash of `seed`,
    /// beam and instant, so the same call repeats bit-for-bit and a
    /// different seed is an independent stream.
    #[pyo3(signature = (name, t = None, noise = 0.0, seed = 0))]
    fn lidar_scan(&self, name: &str, t: Option<f64>, noise: f64, seed: u64) -> PyResult<ScanFrame> {
        let (scan, range) = self
            .hub
            .lidar_scan(name, t, scan_noise(noise, seed)?)
            .map_err(PyValueError::new_err)?;
        Ok(ScanFrame {
            inner: scan,
            lidar: name.to_string(),
            min_range: range[0],
            max_range: range[1],
        })
    }

    /// One sweep per frame over the whole last baked cycle, on the
    /// export grid (`1/fps` steps plus the final instant). The corridor
    /// survey for a riding scanner: merge the frames' `points()` and the
    /// drive's visibility is one cloud. `noise`/`seed` as in
    /// `lidar_scan` — every frame draws its own beams, so the merged
    /// cloud thickens the way a real drive's does.
    #[pyo3(signature = (name, fps = 10.0, noise = 0.0, seed = 0))]
    fn scan_sweep(&self, name: &str, fps: f64, noise: f64, seed: u64) -> PyResult<Vec<ScanFrame>> {
        let (frames, range) = self
            .hub
            .scan_sweep(name, fps, scan_noise(noise, seed)?)
            .map_err(PyValueError::new_err)?;
        Ok(frames
            .into_iter()
            .map(|scan| ScanFrame {
                inner: scan,
                lidar: name.to_string(),
                min_range: range[0],
                max_range: range[1],
            })
            .collect())
    }

    /// Adds a conveyor: while running, any unattached obstacle whose origin
    /// lies inside the zone box is carried at `velocity` (m/s). Start/stop
    /// it from sequences with `bt.seq.start`/`bt.seq.stop`.
    ///
    /// A part stops short of a *stopper* in its path (an obstacle flagged
    /// `set_obstacle_stopper`) and short of a part ahead that stopped, so
    /// parts queue against a raised blade. With `encoder=True` the belt's
    /// travel is recorded as the word lane `<name>.encoder` (metres run,
    /// REAL) and derived as a feedback word for the controller that
    /// commands the belt.
    #[pyo3(signature = (name, zone_position, zone_size, velocity, zone_quaternion = None, running = true, encoder = false))]
    #[allow(clippy::too_many_arguments)]
    fn add_conveyor(
        &self,
        name: &str,
        zone_position: [f64; 3],
        zone_size: [f64; 3],
        velocity: [f64; 3],
        zone_quaternion: Option<[f64; 4]>,
        running: bool,
        encoder: bool,
    ) -> PyResult<()> {
        self.hub.upsert_device(botrail_scene::seq::Device {
            name: name.to_string(),
            kind: botrail_scene::seq::DeviceKind::Conveyor {
                zone_pose: pose_from(zone_position, zone_quaternion),
                zone_size: nalgebra::Vector3::new(zone_size[0], zone_size[1], zone_size[2]),
                velocity: nalgebra::Vector3::new(velocity[0], velocity[1], velocity[2]),
                running,
                encoder,
            },
        });
        Ok(())
    }

    /// Adds a feeder: every `interval` seconds while running it puts the
    /// next waiting member of `pool` at `position`.
    ///
    /// The pool is finite because a baked timeline holds a fixed set of
    /// named object tracks — an endless line is this plus an `add_sink`
    /// that returns carriers to the magazine. Member `i` waits at
    /// `park + pitch * i`, and a member that does not start on its slot
    /// starts out on the line (an already-loaded belt).
    ///
    /// `quaternion` (x, y, z, w) is how a member stands when it is put on
    /// the line — a casting born in a die that opens sideways, a carton
    /// fed on its end — and `park_quaternion` how it waits in the
    /// magazine; both are upright by default.
    #[pyo3(signature = (name, pool, park, position, pitch = None, interval = 0.0, running = false,
                        quaternion = None, park_quaternion = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_source(
        &self,
        name: &str,
        pool: Vec<String>,
        park: [f64; 3],
        position: [f64; 3],
        pitch: Option<[f64; 3]>,
        interval: f64,
        running: bool,
        quaternion: Option<[f64; 4]>,
        park_quaternion: Option<[f64; 4]>,
    ) -> PyResult<()> {
        for object in &pool {
            if self.hub.obstacle_pose(object).is_none() {
                return Err(PyValueError::new_err(format!(
                    "unknown obstacle `{object}`"
                )));
            }
        }
        let pitch = pitch.unwrap_or([0.0; 3]);
        self.hub.upsert_device(botrail_scene::seq::Device {
            name: name.to_string(),
            kind: botrail_scene::seq::DeviceKind::Source {
                pool,
                park: pose_from(park, park_quaternion),
                pitch: nalgebra::Vector3::new(pitch[0], pitch[1], pitch[2]),
                pose: pose_from(position, quaternion),
                interval,
                running,
            },
        });
        Ok(())
    }

    /// Adds the far end of a line: any unattached carrier reaching the zone
    /// goes back to `source`'s magazine, free to be fed again.
    #[pyo3(signature = (name, zone_position, zone_size, source, zone_quaternion = None))]
    fn add_sink(
        &self,
        name: &str,
        zone_position: [f64; 3],
        zone_size: [f64; 3],
        source: &str,
        zone_quaternion: Option<[f64; 4]>,
    ) -> PyResult<()> {
        if !self.hub.device_names().iter().any(|d| d == source) {
            return Err(PyValueError::new_err(format!(
                "unknown source device `{source}`"
            )));
        }
        self.hub.upsert_device(botrail_scene::seq::Device {
            name: name.to_string(),
            kind: botrail_scene::seq::DeviceKind::Sink {
                zone_pose: pose_from(zone_position, zone_quaternion),
                zone_size: nalgebra::Vector3::new(zone_size[0], zone_size[1], zone_size[2]),
                source: source.to_string(),
            },
        });
        Ok(())
    }

    /// Adds a linear axis (door / lifter / indexer) moving the listed
    /// obstacles along `axis` at `speed`, positioned within `range` by
    /// `bt.seq.move_to`; await it with `bt.seq.device_done`.
    ///
    /// `stops` names positions along the axis (`{"closed": 0.0, "open":
    /// 0.76}`): `bt.seq.move_to(name, "open")` drives to one, and each is
    /// a read-only input lane `<name>/<stop>` — ON while the axis stands
    /// at it, off between stops — the limit switch an interlock waits on
    /// (`bt.seq.signal("door/closed")`), and a DI on the I/O list.
    ///
    /// What the axis drives is checked against every robot each tick: a
    /// leaf closing on an arm still inside is a `DeviceCollision` error
    /// naming the device, the obstacle, the robot and the link.
    ///
    /// `coils` makes the axis a solenoid-driven cylinder: `{"extend":
    /// "extended", "retract": "retracted"}` names an output coil per stop
    /// (`<name>/<coil>`), and a stop no coil names is the spring-return
    /// position a single-solenoid cylinder goes back to when its coil
    /// drops. The controller then sees the cylinder as two coils and two
    /// limit switches — never a position word — and `device_done` is the
    /// switch of the stop the step sent it to. `encoder=True` records the
    /// actual position as the word lane `<name>.encoder` (REAL), derived
    /// as a feedback word for the controller that positions the axis.
    ///
    /// `tray_position` and `tray_size` make the axis a lifter: an upright
    /// box in the world, authored where it stands at `position = 0`,
    /// that rides the axis. Its floor is a seat: of the loose parts whose
    /// origin lies in the box, the lowest rises with the floor once the
    /// floor reaches its underside and is set down again at the height
    /// it was taken from — so a plate that starts below a pallet picks
    /// it up on the way, two lifters under one pallet do not move it
    /// twice, and the pallet is back on its belt when they are down. The
    /// rest of the box rides that part (the workpiece on the pallet),
    /// and a conveyor does not carry what is held up. The axis must
    /// point up.
    #[pyo3(signature = (name, objects, axis, speed, range, position = 0.0, stops = None, coils = None, encoder = false, tray_position = None, tray_size = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_linear_axis(
        &self,
        name: &str,
        objects: Vec<String>,
        axis: [f64; 3],
        speed: f64,
        range: [f64; 2],
        position: f64,
        stops: Option<std::collections::BTreeMap<String, f64>>,
        coils: Option<std::collections::BTreeMap<String, String>>,
        encoder: bool,
        tray_position: Option<[f64; 3]>,
        tray_size: Option<[f64; 3]>,
    ) -> PyResult<()> {
        let axis = nalgebra::Unit::try_new(nalgebra::Vector3::new(axis[0], axis[1], axis[2]), 1e-9)
            .ok_or_else(|| PyValueError::new_err("axis must be a nonzero vector"))?;
        let tray = match (tray_position, tray_size) {
            (Some(at), Some(size)) => {
                if !size.iter().all(|v| v.is_finite() && *v > 0.0) {
                    return Err(PyValueError::new_err(format!(
                        "tray_size must be positive, got {size:?}"
                    )));
                }
                if axis.z < 0.999 {
                    return Err(PyValueError::new_err(
                        "a tray lifts what it meets: the axis must point up (a pusher is not a lifter)",
                    ));
                }
                Some((
                    nalgebra::Isometry3::translation(at[0], at[1], at[2]),
                    nalgebra::Vector3::new(size[0], size[1], size[2]),
                ))
            }
            (None, None) => None,
            _ => {
                return Err(PyValueError::new_err(
                    "a tray takes both tray_position and tray_size",
                ))
            }
        };
        if !(speed.is_finite() && speed > 0.0) {
            return Err(PyValueError::new_err(format!(
                "speed must be positive, got {speed}"
            )));
        }
        let mut named = Vec::new();
        for (stop, at) in stops.unwrap_or_default() {
            if stop.is_empty() || stop.contains('/') {
                return Err(PyValueError::new_err(format!(
                    "stop name {stop:?} must be non-empty and contain no `/`"
                )));
            }
            if !at.is_finite() || at < range[0] - 1e-9 || at > range[1] + 1e-9 {
                return Err(PyValueError::new_err(format!(
                    "stop {stop:?} at {at} is outside the axis range [{}, {}]",
                    range[0], range[1]
                )));
            }
            named.push((stop, at));
        }
        let mut coil_list = Vec::new();
        for (coil, stop) in coils.unwrap_or_default() {
            if coil.is_empty() || coil.contains('/') {
                return Err(PyValueError::new_err(format!(
                    "coil name {coil:?} must be non-empty and contain no `/`"
                )));
            }
            if !named.iter().any(|(n, _)| *n == stop) {
                return Err(PyValueError::new_err(format!(
                    "coil {coil:?} drives to unknown stop {stop:?} (stops: {})",
                    named
                        .iter()
                        .map(|(n, _)| format!("{n:?}"))
                        .collect::<Vec<_>>()
                        .join(", ")
                )));
            }
            coil_list.push((coil, stop));
        }
        if !coil_list.is_empty() {
            let uncoiled = named
                .iter()
                .filter(|(n, _)| !coil_list.iter().any(|(_, s)| s == n))
                .count();
            if uncoiled > 1 {
                return Err(PyValueError::new_err(format!(
                    "{uncoiled} stops have no coil — a cylinder has one spring-return stop at most"
                )));
            }
        }
        self.hub.upsert_device(botrail_scene::seq::Device {
            name: name.to_string(),
            kind: botrail_scene::seq::DeviceKind::LinearAxis {
                objects,
                axis,
                speed,
                position,
                range: (range[0], range[1]),
                stops: named,
                coils: coil_list,
                encoder,
                tray,
            },
        });
        Ok(())
    }

    /// Adds a lift (elevator): the `car` obstacles ride along `axis`
    /// between named `stops`, and whatever the capture zone holds when
    /// the ride is commanded rides too — loose parts by origin, and
    /// vehicles whole (body, deck load, mounted robot). Command it with
    /// `bt.seq.move_to(name, "2F")` and await `bt.seq.device_done(name)`.
    /// The zone (like the car) is authored where the car stands at
    /// `start`; a vehicle half out of it refuses to board by name.
    /// Doors are ordinary authoring — an `add_linear_axis` panel and a
    /// signal — not part of the device. Car entries name obstacles
    /// exactly, or as subtree prefixes.
    #[pyo3(signature = (name, car, zone_position, zone_size, stops, speed = 0.5,
                        axis = [0.0, 0.0, 1.0], zone_quaternion = None, start = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_lift(
        &self,
        name: &str,
        car: Vec<String>,
        zone_position: [f64; 3],
        zone_size: [f64; 3],
        stops: std::collections::BTreeMap<String, f64>,
        speed: f64,
        axis: [f64; 3],
        zone_quaternion: Option<[f64; 4]>,
        start: Option<String>,
    ) -> PyResult<()> {
        let axis = nalgebra::Unit::try_new(nalgebra::Vector3::new(axis[0], axis[1], axis[2]), 1e-9)
            .ok_or_else(|| PyValueError::new_err("axis must be a nonzero vector"))?;
        if stops.is_empty() {
            return Err(PyValueError::new_err(
                "stops is empty; name at least the stop the car starts at",
            ));
        }
        if !(speed.is_finite() && speed > 0.0) {
            return Err(PyValueError::new_err(format!(
                "speed must be positive, got {speed}"
            )));
        }
        // The default start is the lowest stop (deterministic).
        let start = match start {
            Some(s) => {
                if !stops.contains_key(&s) {
                    return Err(PyValueError::new_err(format!(
                        "start `{s}` is not a stop (stops: {})",
                        stops
                            .keys()
                            .map(|k| format!("`{k}`"))
                            .collect::<Vec<_>>()
                            .join(", ")
                    )));
                }
                s
            }
            None => stops
                .iter()
                .min_by(|a, b| {
                    a.1.partial_cmp(b.1)
                        .unwrap_or(std::cmp::Ordering::Equal)
                        .then(a.0.cmp(b.0))
                })
                .map(|(n, _)| n.clone())
                .expect("stops is non-empty"),
        };
        // Car entries: exact obstacle names, or subtree prefixes.
        let known = self.hub.obstacle_names();
        let mut members: Vec<String> = Vec::new();
        for entry in &car {
            if known.iter().any(|n| n == entry) {
                members.push(entry.clone());
                continue;
            }
            let group = entry.trim_end_matches('/');
            let hits: Vec<String> = known
                .iter()
                .filter(|n| botrail_scene::name_under(n, group))
                .cloned()
                .collect();
            if hits.is_empty() {
                return Err(PyValueError::new_err(format!(
                    "car entry `{entry}` matches no obstacle (exactly or as a prefix)"
                )));
            }
            members.extend(hits);
        }
        let mut seen = std::collections::HashSet::new();
        members.retain(|m| seen.insert(m.clone()));
        // The zone is authored where the car stands at `start`; store it
        // at the reference position so it rides `axis · position`.
        let start_value = stops[&start];
        let mut zone_pose = pose_from(zone_position, zone_quaternion);
        zone_pose.translation.vector -= axis.into_inner() * start_value;
        self.hub.upsert_device(botrail_scene::seq::Device {
            name: name.to_string(),
            kind: botrail_scene::seq::DeviceKind::Lift {
                car: members,
                zone_pose,
                zone_size: nalgebra::Vector3::new(zone_size[0], zone_size[1], zone_size[2]),
                axis,
                speed,
                stops: stops.into_iter().collect(),
                start,
            },
        });
        Ok(())
    }

    /// Adds a guided transport vehicle (an AGV / AMR as the cell sees it):
    /// it drives station to station along `path` — straight legs at
    /// `speed`, in-place pivot turns at `turn_speed` — carrying the `body`
    /// obstacles rigidly. Dispatch it with `bt.seq.goto(name, station)` and
    /// await arrival with `bt.seq.device_done(name)`. The arrival heading
    /// is the last leg's direction, so the waypoint before a station sets
    /// how the vehicle docks. Body entries name obstacles exactly, or as
    /// subtree prefixes (`"/World/AGV"` takes every obstacle under it).
    ///
    /// Waypoints are `(x, y)` or `(x, y, z)`: z is the floor height on the
    /// guidance surface, so a ramp climbs with its waypoints (the body
    /// stays level, and speed is spent along the 3D path). A path that
    /// climbs needs `max_grade` — the steepest rise over horizontal run
    /// the machine may take (0.10 = 10 %); without it only level paths
    /// pass validation.
    ///
    /// `drive="aerial"` makes the machine a multirotor: z is its own axis
    /// (any climb, no grade rule, vertical legs fly — a ground station
    /// under an overhead waypoint *is* the takeoff), `speed` is the
    /// horizontal cruise and each leg's clock is the slower axis,
    /// `max(run/speed, rise/climb_speed (or descent_speed))`. The nose
    /// faces each leg's course, or holds `fixed_yaw` the whole flight.
    #[pyo3(signature = (name, body, path, stations, speed = 0.5,
                        turn_speed = std::f64::consts::FRAC_PI_2,
                        start = None, ring = false, allow_reverse = false,
                        max_grade = None, drive = "differential",
                        climb_speed = None, descent_speed = None,
                        fixed_yaw = None,
                        tray_position = None, tray_size = None,
                        tray_quaternion = None,
                        reverse_speed = None, prefer = "forward", arrive = None,
                        turn_radius = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_vehicle(
        &self,
        name: &str,
        body: Vec<String>,
        path: Vec<Vec<f64>>,
        stations: std::collections::BTreeMap<String, usize>,
        speed: f64,
        turn_speed: f64,
        start: Option<String>,
        ring: bool,
        allow_reverse: bool,
        max_grade: Option<f64>,
        drive: &str,
        climb_speed: Option<f64>,
        descent_speed: Option<f64>,
        fixed_yaw: Option<f64>,
        tray_position: Option<[f64; 3]>,
        tray_size: Option<[f64; 3]>,
        tray_quaternion: Option<[f64; 4]>,
        reverse_speed: Option<f64>,
        prefer: &str,
        arrive: Option<std::collections::BTreeMap<String, String>>,
        turn_radius: Option<f64>,
    ) -> PyResult<()> {
        if path.len() < 2 {
            return Err(PyValueError::new_err(format!(
                "path needs at least 2 waypoints, got {}",
                path.len()
            )));
        }
        if stations.is_empty() {
            return Err(PyValueError::new_err(
                "stations is empty; name at least the stop the vehicle starts at",
            ));
        }
        for (station, index) in &stations {
            if *index >= path.len() {
                return Err(PyValueError::new_err(format!(
                    "station `{station}` points at waypoint {index}, \
                     but the path has {}",
                    path.len()
                )));
            }
        }
        if !(speed.is_finite() && speed > 0.0) {
            return Err(PyValueError::new_err(format!(
                "speed must be positive, got {speed}"
            )));
        }
        if !(turn_speed.is_finite() && turn_speed > 0.0) {
            return Err(PyValueError::new_err(format!(
                "turn_speed must be positive, got {turn_speed}"
            )));
        }
        if let Some(g) = max_grade {
            if !(g.is_finite() && g > 0.0) {
                return Err(PyValueError::new_err(format!(
                    "max_grade must be positive (rise over run), got {g}"
                )));
            }
        }
        if let Some(v) = reverse_speed {
            if !(v.is_finite() && v > 0.0) {
                return Err(PyValueError::new_err(format!(
                    "reverse_speed must be positive, got {v}"
                )));
            }
        }
        let gear = |word: &str, what: &str| -> PyResult<botrail_scene::seq::Gear> {
            match word {
                "forward" => Ok(botrail_scene::seq::Gear::Forward),
                "reverse" => Ok(botrail_scene::seq::Gear::Reverse),
                other => Err(PyValueError::new_err(format!(
                    "{what} must be \"forward\" or \"reverse\", got {other:?}"
                ))),
            }
        };
        let prefer = gear(prefer, "prefer")?;
        let mut arrivals: Vec<(String, botrail_scene::seq::Gear)> = Vec::new();
        for (station, word) in arrive.iter().flatten() {
            if !stations.contains_key(station) {
                return Err(PyValueError::new_err(format!(
                    "arrive names `{station}`, which is not a station (stations: {})",
                    stations
                        .keys()
                        .map(|k| format!("`{k}`"))
                        .collect::<Vec<_>>()
                        .join(", ")
                )));
            }
            arrivals.push((
                station.clone(),
                gear(word, &format!("arrive[{station:?}]"))?,
            ));
        }
        let gears = reverse_speed.is_some()
            || prefer != botrail_scene::seq::Gear::Forward
            || !arrivals.is_empty();
        let mut waypoints: Vec<nalgebra::Point3<f64>> = Vec::with_capacity(path.len());
        for (i, p) in path.iter().enumerate() {
            match p.as_slice() {
                [x, y] => waypoints.push(nalgebra::Point3::new(*x, *y, 0.0)),
                [x, y, z] => waypoints.push(nalgebra::Point3::new(*x, *y, *z)),
                other => {
                    return Err(PyValueError::new_err(format!(
                        "path waypoint {i} needs 2 or 3 coordinates (x, y[, z]), got {}",
                        other.len()
                    )))
                }
            }
        }
        if turn_radius.is_some() && drive != "steered" {
            return Err(PyValueError::new_err(
                "turn_radius belongs to drive=\"steered\" — a machine that rounds its corners \
                 instead of pivoting",
            ));
        }
        let drive = match drive {
            "differential" => {
                if climb_speed.is_some() || descent_speed.is_some() || fixed_yaw.is_some() {
                    return Err(PyValueError::new_err(
                        "climb_speed / descent_speed / fixed_yaw belong to drive=\"aerial\"",
                    ));
                }
                botrail_scene::seq::Drive::Differential {
                    allow_reverse,
                    max_grade,
                    reverse_speed,
                    prefer,
                }
            }
            "steered" => {
                if climb_speed.is_some() || descent_speed.is_some() || fixed_yaw.is_some() {
                    return Err(PyValueError::new_err(
                        "climb_speed / descent_speed / fixed_yaw belong to drive=\"aerial\"",
                    ));
                }
                if max_grade.is_some() {
                    return Err(PyValueError::new_err(
                        "a steered drive rounds its corners on the level: max_grade does not apply",
                    ));
                }
                let Some(radius) = turn_radius else {
                    return Err(PyValueError::new_err(
                        "drive=\"steered\" needs turn_radius (metres, the vehicle frame's)",
                    ));
                };
                if !(radius.is_finite() && radius > 0.0) {
                    return Err(PyValueError::new_err(format!(
                        "turn_radius must be positive, got {radius}"
                    )));
                }
                botrail_scene::seq::Drive::Steered {
                    turn_radius: radius,
                    allow_reverse,
                    reverse_speed,
                    prefer,
                }
            }
            "holonomic" => {
                if climb_speed.is_some() || descent_speed.is_some() || fixed_yaw.is_some() {
                    return Err(PyValueError::new_err(
                        "climb_speed / descent_speed / fixed_yaw belong to drive=\"aerial\"",
                    ));
                }
                if allow_reverse || gears {
                    return Err(PyValueError::new_err(
                        "allow_reverse / reverse_speed / prefer / arrive are differential-drive \
                         ideas; a holonomic machine never turns in the first place",
                    ));
                }
                botrail_scene::seq::Drive::Holonomic { max_grade }
            }
            "aerial" => {
                if allow_reverse || max_grade.is_some() || gears {
                    return Err(PyValueError::new_err(
                        "allow_reverse / max_grade / reverse_speed / prefer / arrive belong to a \
                         ground drive; an aerial machine flies its legs",
                    ));
                }
                let (Some(climb), Some(descent)) = (climb_speed, descent_speed) else {
                    return Err(PyValueError::new_err(
                        "drive=\"aerial\" needs climb_speed and descent_speed (m/s)",
                    ));
                };
                if !(climb.is_finite() && climb > 0.0 && descent.is_finite() && descent > 0.0) {
                    return Err(PyValueError::new_err(format!(
                        "climb_speed / descent_speed must be positive, got {climb} / {descent}"
                    )));
                }
                botrail_scene::seq::Drive::Aerial {
                    climb_speed: climb,
                    descent_speed: descent,
                    yaw: fixed_yaw
                        .map(botrail_scene::seq::AerialYaw::Fixed)
                        .unwrap_or(botrail_scene::seq::AerialYaw::Course),
                }
            }
            other => {
                return Err(PyValueError::new_err(format!(
                    "drive must be \"differential\", \"steered\", \"holonomic\" or \
                     \"aerial\", got {other:?}"
                )))
            }
        };
        // The default start is the lowest-index station (deterministic).
        let start = match start {
            Some(s) => {
                if !stations.contains_key(&s) {
                    return Err(PyValueError::new_err(format!(
                        "start `{s}` is not a station (stations: {})",
                        stations
                            .keys()
                            .map(|k| format!("`{k}`"))
                            .collect::<Vec<_>>()
                            .join(", ")
                    )));
                }
                s
            }
            None => stations
                .iter()
                .min_by_key(|(name, index)| (**index, (*name).clone()))
                .map(|(name, _)| name.clone())
                .expect("stations is non-empty"),
        };
        // Body entries: exact obstacle names, or subtree prefixes.
        let known = self.hub.obstacle_names();
        let mut members: Vec<String> = Vec::new();
        for entry in &body {
            if known.iter().any(|n| n == entry) {
                members.push(entry.clone());
                continue;
            }
            let group = entry.trim_end_matches('/');
            let hits: Vec<String> = known
                .iter()
                .filter(|n| botrail_scene::name_under(n, group))
                .cloned()
                .collect();
            if hits.is_empty() {
                return Err(PyValueError::new_err(format!(
                    "body entry `{entry}` matches no obstacle (exactly or as a prefix)"
                )));
            }
            members.extend(hits);
        }
        let mut seen = std::collections::HashSet::new();
        members.retain(|m| seen.insert(m.clone()));
        // The load deck, given in the vehicle frame: anything resting in it
        // rides along, so a part the arm sets down simply joins the load.
        let tray = match (tray_position, tray_size) {
            (Some(position), Some(size)) => {
                if size.iter().any(|v| !(v.is_finite() && *v > 0.0)) {
                    return Err(PyValueError::new_err(format!(
                        "tray_size must be positive, got {size:?}"
                    )));
                }
                Some((
                    pose_from(position, tray_quaternion),
                    nalgebra::Vector3::new(size[0], size[1], size[2]),
                ))
            }
            (None, None) => None,
            _ => {
                return Err(PyValueError::new_err(
                    "a tray needs both tray_position and tray_size",
                ))
            }
        };
        self.hub.upsert_device(botrail_scene::seq::Device {
            name: name.to_string(),
            kind: botrail_scene::seq::DeviceKind::Vehicle {
                wheels: Vec::new(),
                path: botrail_scene::seq::VehiclePath {
                    waypoints,
                    stations: stations.into_iter().collect(),
                    ring,
                    arrivals,
                },
                body: members,
                speed,
                turn_speed,
                start,
                drive,
                tray,
                members: Vec::new(),
            },
        });
        Ok(())
    }

    /// Adds a *formation*: the vehicles `members` carrying one load as one
    /// machine — several platforms under a long frame, the way a
    /// master-follower pair of heavy AGVs shares a load. The formation is a
    /// vehicle with no body of its own: `path` is the load's, and its frame
    /// is the load's centre. `members` maps each vehicle to its *slot* —
    /// `(x, y)` or `(x, y, yaw)`, its vehicle frame in the formation's
    /// frame. The members are vehicles of their own (`add_vehicle`), checked
    /// when the cell is simulated — so a member's path can be authored
    /// after the formation, from
    /// [`formation_slot`][botrail.Scene.formation_slot].
    ///
    /// `bt.seq.goto(name, station)` boards the members — every one must be
    /// parked on its slot (within 5 mm and 1°), or the dispatch refuses by
    /// name — and carries them whole, turns about the centre included:
    /// their bodies, decks, mounted robots and what those hold ride
    /// rigidly, and each member's own aisle checks run as it moves. On
    /// arrival they are free again; a member is back on its own path when
    /// that path has a waypoint where the formation set it down
    /// ([`formation_slot`][botrail.Scene.formation_slot] gives it).
    /// Aboard, a member's own goto is refused and its `device_done` waits
    /// for the formation's.
    ///
    /// What is checked: a formation goes no faster than its slowest member
    /// (`speed` against each member's), and turning about its centre at
    /// `turn_speed` drives a member `r` metres out at `turn_speed · r` —
    /// over its speed is refused with the turn rate that fits. A
    /// differential member moves only along its heading: a route that
    /// would drag one sideways is refused by name (two side by side turn
    /// like the wheels of one large differential drive; one ahead of the
    /// centre cannot). Holonomic members ride any route.
    ///
    /// `drive` is the formation's own: `"differential"` (it faces each leg,
    /// pivoting about its centre — a long load follows the aisle) or
    /// `"holonomic"` (it translates, the load keeps its heading). A load
    /// one member holds (`bt.seq.attach(..., robot=<its platform>)`) may
    /// rest on the link of the same name on the other members' platforms.
    /// The other arguments are `add_vehicle`'s.
    #[pyo3(signature = (name, members, path, stations, speed = 0.5,
                        turn_speed = std::f64::consts::FRAC_PI_2,
                        start = None, ring = false, allow_reverse = false,
                        max_grade = None, drive = "differential",
                        reverse_speed = None, prefer = "forward", arrive = None,
                        body = None, tray_position = None, tray_size = None,
                        tray_quaternion = None, climb_speed = None,
                        descent_speed = None, fixed_yaw = None, turn_radius = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_formation(
        &self,
        name: &str,
        members: BTreeMap<String, Vec<f64>>,
        path: Vec<Vec<f64>>,
        stations: BTreeMap<String, usize>,
        speed: f64,
        turn_speed: f64,
        start: Option<String>,
        ring: bool,
        allow_reverse: bool,
        max_grade: Option<f64>,
        drive: &str,
        reverse_speed: Option<f64>,
        prefer: &str,
        arrive: Option<BTreeMap<String, String>>,
        body: Option<Vec<String>>,
        tray_position: Option<[f64; 3]>,
        tray_size: Option<[f64; 3]>,
        tray_quaternion: Option<[f64; 4]>,
        climb_speed: Option<f64>,
        descent_speed: Option<f64>,
        fixed_yaw: Option<f64>,
        turn_radius: Option<f64>,
    ) -> PyResult<()> {
        if members.is_empty() {
            return Err(PyValueError::new_err(
                "members is empty; a formation carries at least one vehicle",
            ));
        }
        let mut slots = Vec::with_capacity(members.len());
        for (vehicle, slot) in &members {
            let (x, y, yaw) = match slot.as_slice() {
                [x, y] => (*x, *y, 0.0),
                [x, y, yaw] => (*x, *y, *yaw),
                other => {
                    return Err(PyValueError::new_err(format!(
                        "member `{vehicle}`: a slot is (x, y) or (x, y, yaw), got {} values",
                        other.len()
                    )))
                }
            };
            if !(x.is_finite() && y.is_finite() && yaw.is_finite()) {
                return Err(PyValueError::new_err(format!(
                    "member `{vehicle}`: the slot must be finite, got {slot:?}"
                )));
            }
            slots.push(botrail_scene::seq::FormationMember {
                vehicle: vehicle.clone(),
                slot: nalgebra::Isometry3::from_parts(
                    nalgebra::Translation3::new(x, y, 0.0),
                    nalgebra::UnitQuaternion::from_axis_angle(&nalgebra::Vector3::z_axis(), yaw),
                ),
            });
        }
        self.add_vehicle(
            name,
            body.unwrap_or_default(),
            path,
            stations,
            speed,
            turn_speed,
            start,
            ring,
            allow_reverse,
            max_grade,
            drive,
            climb_speed,
            descent_speed,
            fixed_yaw,
            tray_position,
            tray_size,
            tray_quaternion,
            reverse_speed,
            prefer,
            arrive,
            turn_radius,
        )?;
        self.hub
            .with_scene(|scene| scene.set_formation_members(name, slots))
            .map_err(PyValueError::new_err)?;
        self.hub.emit(
            &self
                .hub
                .with_scene(|scene| botrail_scene::wire::devices_message(scene)),
        );
        Ok(())
    }

    /// Where `member` stands — `((x, y, z), yaw)`, its vehicle frame —
    /// once formation `formation` has driven to `station` from its start
    /// (by way of station `via` first, when given): the frame the goto
    /// parks the formation at, composed with the member's slot. Put it on
    /// the member's own path so the member is back on its path when the
    /// formation lets it go, and can drive off under its own power.
    #[pyo3(signature = (formation, member, station, via = None))]
    fn formation_slot(
        &self,
        formation: &str,
        member: &str,
        station: &str,
        via: Option<&str>,
    ) -> PyResult<((f64, f64, f64), f64)> {
        let pose = self
            .hub
            .with_scene(|scene| scene.formation_slot(formation, member, station, via))
            .map_err(PyValueError::new_err)?;
        let t = pose.translation.vector;
        Ok(((t.x, t.y, t.z), pose.rotation.euler_angles().2))
    }

    /// Places the vehicle `name` at `station` as if it had been authored
    /// there: its body moves, what rests in its tray rides along, the
    /// robots mounted on it stand on it there (holding what they hold),
    /// and the station becomes the one a bake starts from. This is how a
    /// mounted robot is taught where it works: `set_robot_base_pose`
    /// moves the robot alone and leaves the vehicle's body at the start,
    /// so a part in hand meeting the body only shows in the bake. Place it
    /// back at the station it started at to undo.
    fn place_vehicle(&self, name: &str, station: &str) -> PyResult<()> {
        self.hub.place_vehicle(name, station).map_err(scene_err)
    }

    /// The posture a mounted walker takes crouched `depth` metres below its
    /// standing height and leaned `lean` rad nose-down, where it stands now
    /// (its current base pose, taken as standing): `(base_pose, joints)`,
    /// with `base_pose` as `(position, quaternion_xyzw)`. Each leg of its
    /// gait is solved so its foot stays where the stance puts it — the same
    /// solve `bt.seq.crouch` runs every scan tick, so an arm pose taught on
    /// this posture (`set_robot_base_pose(*base_pose)`,
    /// `set_joint_positions(joints)`, then IK) is the one the bake reaches.
    /// The scene is not changed. Raises ValueError naming the leg that
    /// cannot keep its foot planted.
    #[pyo3(signature = (depth, lean = 0.0, robot = None))]
    fn crouch_pose(&self, depth: f64, lean: f64, robot: Option<&str>) -> PyResult<CrouchPose> {
        let index = self.resolve_robot(robot)?;
        self.hub.crouch_pose(index, depth, lean).map_err(scene_err)
    }

    /// Rotates a disabled wheel visual from the vehicle's travelled distance.
    /// Axis and pivot are in the visual's local frame; radius is in metres.
    /// A mecanum wheel uses lateral_ratio=-1 or +1 for its roller handedness.
    #[pyo3(signature = (vehicle, object, *, radius, axis=(0.0, 1.0, 0.0), pivot=(0.0, 0.0, 0.0), lateral_ratio=0.0))]
    fn set_vehicle_wheel(
        &self,
        vehicle: &str,
        object: &str,
        radius: f64,
        axis: (f64, f64, f64),
        pivot: (f64, f64, f64),
        lateral_ratio: f64,
    ) -> PyResult<()> {
        let wheel = botrail_scene::wheels::VehicleWheel {
            object: object.to_string(),
            radius,
            axis: [axis.0, axis.1, axis.2],
            pivot: [pivot.0, pivot.1, pivot.2],
            lateral_ratio,
        };
        self.hub
            .with_scene(|scene| scene.set_vehicle_wheel(vehicle, wheel))
            .map_err(PyValueError::new_err)?;
        self.hub.emit(
            &self
                .hub
                .with_scene(|scene| botrail_scene::wire::devices_message(scene)),
        );
        Ok(())
    }

    fn remove_device(&self, name: &str) -> PyResult<()> {
        self.hub.remove_device(name).map_err(scene_err)
    }

    #[getter]
    fn device_names(&self) -> Vec<String> {
        self.hub.device_names()
    }

    /// The cell's I/O points, *derived* from how the sequences use the
    /// scene's names (nothing to author): sensors are inputs, coils and
    /// device commands are outputs, signals read or written across
    /// controllers are handshake wires, robots driven from another host
    /// get start/done points. `sequences` picks the program set (default:
    /// every sequence — pass what you would pass to `simulate_sequences`
    /// when alternative programs coexist). See docs/guides/io-map.md.
    #[pyo3(signature = (sequences = None))]
    fn io_points(&self, sequences: Option<Vec<String>>) -> PyResult<Vec<IoPoint>> {
        let d = self.derive_io(sequences)?;
        Ok(d.points.into_iter().map(|p| IoPoint { inner: p }).collect())
    }

    /// Where each program of the set runs, as `(program, host)` pairs —
    /// the node that lists it, a robot's controller for a program that
    /// drives only that robot (`<name>` of the node, or the implicit
    /// `<arm>`), else the implicit cell host `<cell>`. The hosts a
    /// loopback session answers for (`bt.vc.run_fat` opens one for every
    /// host of the program set).
    #[pyo3(signature = (sequences = None))]
    fn program_hosts(&self, sequences: Option<Vec<String>>) -> PyResult<Vec<(String, String)>> {
        Ok(self.derive_io(sequences)?.program_hosts)
    }

    /// Lint findings over the derived I/O map: name clashes, unreferenced
    /// definitions, numeric (word/analog) points, programs on the
    /// implicit cell host. `assert scene.io_report().errors() == []` is
    /// the CI form.
    #[pyo3(signature = (sequences = None))]
    fn io_report(&self, sequences: Option<Vec<String>>) -> PyResult<IoReport> {
        let d = self.derive_io(sequences)?;
        Ok(IoReport { inner: d.report })
    }

    /// The I/O list as text: `format` is `"csv"`, `"md"` (Markdown table),
    /// `"json"` (raw fields, step indices included) or `"comments"` (the
    /// device-comment table: one row per bound point, its address and a
    /// comment — the binding's note, else its tag, else the point's name).
    #[pyo3(signature = (format = "csv", sequences = None))]
    fn io_list(&self, format: &str, sequences: Option<Vec<String>>) -> PyResult<String> {
        let d = self.derive_io(sequences)?;
        if format == "analog" {
            // The analog loops: instrument range → 4–20 mA → counts → scaling.
            return Ok(self
                .hub
                .with_scene(|scene| botrail_scene::iomap::render_analog(scene, &d)));
        }
        render_io(&d, format)
    }

    /// Writes the I/O list to `path`; the format follows the extension
    /// (`.csv`, `.md`, `.json`).
    #[pyo3(signature = (path, sequences = None))]
    fn export_io_list(&self, path: PathBuf, sequences: Option<Vec<String>>) -> PyResult<()> {
        let format = match path.extension().and_then(|e| e.to_str()) {
            Some("csv") => "csv",
            Some("md") | Some("markdown") => "md",
            Some("json") => "json",
            other => {
                return Err(PyValueError::new_err(format!(
                    "export_io_list: unknown extension {:?} — use .csv, .md or .json",
                    other.unwrap_or("")
                )))
            }
        };
        let d = self.derive_io(sequences)?;
        let text = render_io(&d, format)?;
        std::fs::write(&path, text)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    /// Declares a controller / I/O node of the cell's assignment layer:
    /// `kind` is `"plc"`, `"safety_plc"`, `"remote_io"`,
    /// `"robot_controller"` (with `robots=[...]`) or `"other"`.
    /// `programs` lists the sequences this node runs (unlisted programs
    /// are placed implicitly — see the I/O map guide); `uplink` is the
    /// parent node (`"PLC1"` or `("PLC1", "PROFINET")`) whose I/O a remote
    /// station or safety module belongs to; `channels` are the dicts the
    /// `bt.io` templates build (`bt.io.di8(base="%IX0.0") + bt.io.do8(...)`
    /// or `bt.io.ur_standard()`).
    /// `monitor=True` makes a PLC report the active step of every program
    /// it runs in a word per program (`<program>.step`): the ST export
    /// writes it on every transition and a plant session records it as
    /// the controller's step bands, so the studio's SFC chart shows a PLC
    /// under test the way it shows the cell's own programs.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (name, kind = "plc", robots = None, programs = None, uplink = None,
        channels = None, place = None, model = None, label = None, monitor = false))]
    fn add_io_node(
        &self,
        name: &str,
        kind: &str,
        robots: Option<Vec<String>>,
        programs: Option<Vec<String>>,
        uplink: Option<Bound<'_, PyAny>>,
        channels: Option<Vec<Bound<'_, PyAny>>>,
        place: Option<String>,
        model: Option<String>,
        label: Option<String>,
        monitor: bool,
    ) -> PyResult<()> {
        if monitor && kind != "plc" {
            return Err(PyValueError::new_err(
                "monitor=True only applies to kind=\"plc\" — only a PLC's ST export writes step words",
            ));
        }
        use botrail_scene::iomap::{IoNode, IoNodeKind, Uplink};
        let kind = match kind {
            "plc" => IoNodeKind::Plc,
            "safety_plc" => IoNodeKind::SafetyPlc,
            "remote_io" => IoNodeKind::RemoteIo,
            "robot_controller" => IoNodeKind::RobotController {
                robots: robots.clone().unwrap_or_default(),
            },
            "other" => IoNodeKind::Other {
                label: label.clone().unwrap_or_else(|| "other".to_string()),
            },
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown I/O node kind {other:?} (plc, safety_plc, remote_io, robot_controller, other)"
                )))
            }
        };
        if kind.as_str() != "robot_controller" && robots.as_ref().is_some_and(|r| !r.is_empty()) {
            return Err(PyValueError::new_err(
                "robots= only applies to kind=\"robot_controller\"",
            ));
        }
        if let IoNodeKind::RobotController { robots } = &kind {
            if robots.is_empty() {
                return Err(PyValueError::new_err(
                    "a robot_controller node needs robots=[...] — the arms it drives",
                ));
            }
        }
        let uplink = match uplink {
            None => None,
            Some(obj) => Some(if let Ok(parent) = obj.extract::<String>() {
                Uplink { parent, bus: None }
            } else if let Ok((parent, bus)) = obj.extract::<(String, String)>() {
                Uplink {
                    parent,
                    bus: Some(bus),
                }
            } else {
                return Err(PyValueError::new_err(
                    "uplink= is a node name or a (node, bus) pair",
                ));
            }),
        };
        let channels = channels
            .unwrap_or_default()
            .iter()
            .map(channel_from_py)
            .collect::<PyResult<Vec<_>>>()?;
        self.hub
            .upsert_io_node(IoNode {
                name: name.to_string(),
                kind,
                programs: programs.unwrap_or_default(),
                uplink,
                channels,
                place,
                model,
                monitor,
            })
            .map_err(scene_err)
    }

    /// Removes a node and every binding on it.
    fn remove_io_node(&self, name: &str) -> PyResult<()> {
        self.hub.remove_io_node(name).map_err(scene_err)
    }

    // ------------------------------------------------------------- parts

    /// Pins a part — what the thing *is* commercially — to a resident or
    /// group by name: a robot, a tool in its stack (by its BOM row name,
    /// `arm/tool`, `arm/tool2` — the identity of a made bracket, or the
    /// last word on a catalog one), a device, a sensor, an I/O node, an
    /// obstacle, or an obstacle group (everything under `name/` — an
    /// imported subtree, a generated fence). Identity is optional and
    /// free-form: `catalog` (`"id"` or `"id@revision"` or `(id,
    /// revision)`), `manufacturer`, `model`, `category` (`"conveyor"`,
    /// `"structure.fence"`, ...), `description`, `qty` (how many the
    /// target stands for), and any further keywords or `attributes={...}`
    /// as free attributes (numbers are summed by `bom().total(key)`,
    /// text is carried). Pass `kind=` (`"robot"`, `"tool"`, `"device"`,
    /// `"sensor"`, `"io_node"`, `"obstacle"`, `"group"`) when a name lives in several
    /// name spaces. Re-pinning replaces. Returns the kind resolved. The
    /// BOM (`bom()`) is derived from these plus the catalog identity of
    /// robots and tools.
    ///
    /// `kind="item"` pins to nothing: it adds an *item*, an article that
    /// is bought but has no body in the scene (bolts, a fitting, a part
    /// inside an imported assembly), under `name` — which places it: its
    /// unit is the name's prefix (`guard/hardware/bolts`). `parent=` names
    /// the resident or group it belongs to, an ancestor of its name; the
    /// item leaves the bill when its parent leaves the scene, and without
    /// one it stands until `remove_part`. A name that already stands for
    /// a resident or group is refused — pin the part to that.
    ///
    /// `generator=(name, args)` records how the target was made — the
    /// generator and a dict of its arguments (plain JSON values) — which
    /// `bt.parts.rebuild` reads. It is kept through a re-pin and shown in
    /// no table.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (name, *, kind = None, catalog = None, manufacturer = None, model = None,
        category = None, description = None, qty = 1, attributes = None, parent = None,
        generator = None, **extra))]
    fn set_part(
        &self,
        name: &str,
        kind: Option<&str>,
        catalog: Option<Bound<'_, PyAny>>,
        manufacturer: Option<String>,
        model: Option<String>,
        category: Option<String>,
        description: Option<String>,
        qty: u32,
        attributes: Option<Bound<'_, PyDict>>,
        parent: Option<String>,
        generator: Option<Bound<'_, PyAny>>,
        extra: Option<Bound<'_, PyDict>>,
    ) -> PyResult<String> {
        use botrail_scene::part::{CatalogRef, Part, PartTargetKind};
        let kind = match kind {
            None => None,
            Some(text) => Some(PartTargetKind::parse(text).ok_or_else(|| {
                PyValueError::new_err(format!(
                    "set_part: unknown kind {text:?} — use \"robot\", \"tool\", \"device\", \
                     \"sensor\", \"camera\", \"lidar\", \"io_node\", \"route\", \
                     \"obstacle\", \"group\" or \"item\""
                ))
            })?),
        };
        if parent.is_some() && kind != Some(PartTargetKind::Item) {
            return Err(PyValueError::new_err(
                "set_part: parent= is an item's — pass kind=\"item\"",
            ));
        }
        let generator = generator.as_ref().map(part_generator).transpose()?;
        let catalog = match catalog {
            None => None,
            Some(value) => Some(if let Ok(text) = value.extract::<String>() {
                CatalogRef::parse(&text)
            } else if let Ok((id, revision)) = value.extract::<(String, Option<String>)>() {
                CatalogRef { id, revision }
            } else {
                return Err(PyValueError::new_err(
                    "set_part: catalog must be \"id\", \"id@revision\" or (id, revision)",
                ));
            }),
        };
        let mut part = Part {
            catalog,
            manufacturer,
            model,
            category,
            description,
            qty,
            attributes: BTreeMap::new(),
        };
        for dict in [attributes, extra].into_iter().flatten() {
            for (key, value) in dict.iter() {
                let key: String = key.extract().map_err(|_| {
                    PyValueError::new_err("set_part: attribute names must be strings")
                })?;
                part.attributes
                    .insert(key.clone(), part_attr(&key, &value)?);
            }
        }
        let kind = if kind == Some(PartTargetKind::Item) {
            self.hub
                .set_item(name, parent.as_deref(), part)
                .map_err(scene_err)?;
            PartTargetKind::Item
        } else {
            self.hub.set_part(name, kind, part).map_err(scene_err)?
        };
        if generator.is_some() {
            self.hub
                .set_part_generator(name, Some(kind), generator)
                .map_err(scene_err)?;
        }
        Ok(kind.as_str().to_string())
    }

    /// Unpins the part on `name`.
    fn remove_part(&self, name: &str) -> PyResult<()> {
        self.hub.remove_part(name).map_err(scene_err)
    }

    /// The part pinned to `name` as a dict (`target`, `kind`, `catalog`,
    /// `manufacturer`, `model`, `category`, `description`, `qty`,
    /// `attributes`, an item's `parent`, and `generator` — `{"name",
    /// "args"}` where a generator recorded itself), or `None`.
    fn part(&self, py: Python<'_>, name: &str) -> PyResult<Option<PyObject>> {
        self.hub
            .part(name)
            .map(|entry| part_entry_dict(py, &entry))
            .transpose()
    }

    /// Every pinned part, in authoring order (see `part()` for the shape).
    fn parts(&self, py: Python<'_>) -> PyResult<Vec<PyObject>> {
        self.hub
            .parts()
            .iter()
            .map(|entry| part_entry_dict(py, entry))
            .collect()
    }

    /// The bill of materials derived from the scene: robots and their
    /// tools (catalog identity when loaded from the catalog), the
    /// controller every arm needs (`<robot>/controller`, until a
    /// `robot_controller` node declares it), conveyors / axes / vehicles,
    /// sensors and I/O nodes — each listed whether or not it has been
    /// identified — plus every obstacle or group a part was pinned to and
    /// every item. Identical products merge into one row with the
    /// quantity summed.
    ///
    /// `group_by="unit"` lays the same bill out by unit instead: every
    /// line under the unit its name starts with (the first `depth`
    /// segments — `guard` for `guard/hardware/bolts`; a robot is its own
    /// unit, its tools and controller under it), identical products
    /// merged within a unit only. Each row then carries `unit`, and the
    /// tables lead with that column.
    #[pyo3(signature = (group_by = None, depth = 1))]
    fn bom(&self, group_by: Option<&str>, depth: usize) -> PyResult<Bom> {
        let inner = match group_by {
            None => self.hub.bom(),
            Some("unit") => {
                if depth == 0 {
                    return Err(PyValueError::new_err("bom: depth must be at least 1"));
                }
                self.hub.bom_by_unit(depth)
            }
            Some(other) => {
                return Err(PyValueError::new_err(format!(
                    "bom: unknown group_by {other:?} — use \"unit\""
                )))
            }
        };
        Ok(Bom { inner })
    }

    /// Writes the BOM to `path`; the format follows the extension
    /// (`.csv`, `.md`, `.json`) unless `format` says otherwise.
    /// `group_by` / `depth` are `bom()`'s.
    #[pyo3(signature = (path, format = None, group_by = None, depth = 1))]
    fn export_bom(
        &self,
        path: PathBuf,
        format: Option<&str>,
        group_by: Option<&str>,
        depth: usize,
    ) -> PyResult<()> {
        self.bom(group_by, depth)?.save(path, format)
    }

    // ------------------------------------------------------- PLCopen XML

    /// The sequences as PLCopen XML (IEC 61131-10, TC6 v2.01): one SFC
    /// program per sequence (`sequences=` a subset; default all), steps
    /// with their entry actions and transitions, `select` as a selection
    /// divergence, and the cycle jump at the end (`cycle=False` parks the
    /// program in a final step). Conditions are ST expressions; device
    /// coils and commands write the I/O map's variables (declared once as
    /// resource globals, with `AT` addresses from PLC-side bindings);
    /// robot commands call stub function blocks the control engineer
    /// replaces — or the start / done handshake where the map says the
    /// robot is driven from another host. Opens in Beremiz / OpenPLC
    /// Editor. Deterministic (fixed timestamps).
    #[pyo3(signature = (sequences = None, *, name = "cell", cycle = true, task_interval_ms = 10))]
    fn plcopen(
        &self,
        sequences: Option<Vec<String>>,
        name: &str,
        cycle: bool,
        task_interval_ms: u32,
    ) -> PyResult<String> {
        let options = botrail_scene::plcopen::PlcopenOptions {
            sequences,
            name: name.to_string(),
            task_interval_ms,
            cycle,
        };
        botrail_scene::plcopen::render_plcopen(&self.hub.authored_snapshot(), &options)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Writes `plcopen()` to `path` (`.xml`).
    #[pyo3(signature = (path, sequences = None, *, name = "cell", cycle = true, task_interval_ms = 10))]
    fn export_plcopen(
        &self,
        path: PathBuf,
        sequences: Option<Vec<String>>,
        name: &str,
        cycle: bool,
        task_interval_ms: u32,
    ) -> PyResult<()> {
        let text = self.plcopen(sequences, name, cycle, task_interval_ms)?;
        std::fs::write(&path, text)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    // ------------------------------------------------------- exchange

    /// The exchange of controller `host` over `sequences` (every sequence
    /// by default): the half of the I/O map that host sees, turned to the
    /// plant's side — what the controller writes (coils, device commands,
    /// robot start / program words) are the plant's inputs, what it reads
    /// (sensors, limit switches, in-position and done contacts, handshake
    /// wires) are its outputs — with the PLCopen variable, type, initial
    /// value and binding of every point, the numbered robot commands and
    /// the device parameters. Derived, never authored; the table a PLC
    /// under test is wired to (`bt.vc`).
    #[pyo3(signature = (host, sequences = None))]
    fn exchange(&self, host: &str, sequences: Option<Vec<String>>) -> PyResult<Exchange> {
        let scene = self.hub.authored_snapshot();
        let names: Option<Vec<&str>> = sequences
            .as_ref()
            .map(|v| v.iter().map(String::as_str).collect());
        botrail_scene::exchange::derive(&scene, names.as_deref(), host)
            .map(|inner| Exchange { inner })
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// The programs of controller `host` as IEC 61131-3 Structured Text —
    /// the form a runtime compiles itself (OpenPLC's matiec, Beremiz,
    /// CODESYS and the IDEs that read ST but not PLCopen XML). The same
    /// logic as the PLCopen export, as a step-flag program: one `BOOL` per
    /// step, the transitions as `IF step AND condition` blocks, the
    /// exchange's points as located globals (`AT %IX0.0` from the bindings
    /// on PLC-family nodes), robot commands as the start / program / done
    /// handshake written for a polled link. `cycle=False` parks a program
    /// after its last step instead of starting over.
    #[pyo3(signature = (host, sequences = None, *, cycle = true, task_interval_ms = 10))]
    fn st(
        &self,
        host: &str,
        sequences: Option<Vec<String>>,
        cycle: bool,
        task_interval_ms: u32,
    ) -> PyResult<String> {
        let options = botrail_scene::st::StOptions {
            sequences,
            host: host.to_string(),
            task_interval_ms,
            cycle,
        };
        botrail_scene::st::render_st(&self.hub.authored_snapshot(), &options)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Writes `st()` to `path` (`.st`).
    #[pyo3(signature = (path, host, sequences = None, *, cycle = true, task_interval_ms = 10))]
    fn export_st(
        &self,
        path: PathBuf,
        host: &str,
        sequences: Option<Vec<String>>,
        cycle: bool,
        task_interval_ms: u32,
    ) -> PyResult<()> {
        let text = self.st(host, sequences, cycle, task_interval_ms)?;
        std::fs::write(&path, text)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    // -------------------------------------------------- interlock table

    /// The interlock table over `sequences` (every sequence by default):
    /// one row per output a step switches — a signal, a device command, a
    /// robot motion or ramp, a grasp — with the condition that admits the
    /// step (the previous step's transition, an arm's condition, the
    /// cycle's last transition for a first step), the steps it follows and
    /// the inputs the condition reads, each classified (sensor, signal,
    /// device lane, device, robot), a signal traced to the program and
    /// step that writes it, an address where the host has it bound. The
    /// control designer's interlock sheet, derived rather than typed.
    #[pyo3(signature = (sequences = None))]
    fn interlocks(&self, sequences: Option<Vec<String>>) -> PyResult<InterlockTable> {
        let scene = self.hub.authored_snapshot();
        let refs: Option<Vec<&str>> = sequences
            .as_ref()
            .map(|v| v.iter().map(String::as_str).collect());
        let inner = scene
            .interlock_table(refs.as_deref())
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(InterlockTable { inner })
    }

    /// Writes `interlocks()` to `path`; the format follows the extension
    /// (`.md`, `.csv`, `.json`).
    #[pyo3(signature = (path, sequences = None))]
    fn export_interlocks(&self, path: PathBuf, sequences: Option<Vec<String>>) -> PyResult<()> {
        self.interlocks(sequences)?.save(path, None)
    }

    // ------------------------------------------------------ layout sheet

    /// The plan-view layout sheet as text: `format` is `"svg"` (a
    /// self-contained drawing, `scale` pixels per metre), `"dxf"` (a
    /// minimal R12 file for 2D CAD, in `units` — `"mm"` or `"m"`) or
    /// `"json"` (the drawn items in world metres). The sheet is derived
    /// from the scene: every visible obstacle as its footprint (convex
    /// hulls of primitives, bounding boxes of meshes), robots as base marks
    /// with the catalog reach as a dashed circle, conveyor / sink zones,
    /// axis travel and vehicle routes, sensor zones and beams, named
    /// frames, labels (pinned parts first, then named groups), a metre
    /// grid and the overall dimensions. Anything whose top sits at or
    /// below `ground_z` is floor: drawn faint, left out of the extents.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (format = "svg", *, scale = 100.0, units = "mm", ground_z = 0.02,
        frames = true, labels = true, reach = true, grid = Some(1.0), title = None))]
    fn layout(
        &self,
        format: &str,
        scale: f64,
        units: &str,
        ground_z: f64,
        frames: bool,
        labels: bool,
        reach: bool,
        grid: Option<f64>,
        title: Option<String>,
    ) -> PyResult<String> {
        if !matches!(units, "mm" | "m") {
            return Err(PyValueError::new_err(format!(
                "layout: units must be \"mm\" or \"m\", got {units:?}"
            )));
        }
        let options = botrail_scene::layout::LayoutOptions {
            ground_z,
            frames,
            labels,
            reach,
            grid,
            title: title.unwrap_or_default(),
        };
        let sheet = self.hub.authored_snapshot().layout(&options);
        match format {
            "svg" => Ok(sheet.to_svg(scale)),
            "dxf" => Ok(sheet.to_dxf(units)),
            "json" => Ok(sheet.to_json()),
            other => Err(PyValueError::new_err(format!(
                "layout: unknown format {other:?} — use \"svg\", \"dxf\" or \"json\""
            ))),
        }
    }

    /// Writes the layout sheet to `path`; the format follows the extension
    /// (`.svg`, `.dxf`, `.json`) unless `format` says otherwise. The other
    /// keywords are `layout()`'s.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (path, format = None, *, scale = 100.0, units = "mm", ground_z = 0.02,
        frames = true, labels = true, reach = true, grid = Some(1.0), title = None))]
    fn export_layout(
        &self,
        path: PathBuf,
        format: Option<&str>,
        scale: f64,
        units: &str,
        ground_z: f64,
        frames: bool,
        labels: bool,
        reach: bool,
        grid: Option<f64>,
        title: Option<String>,
    ) -> PyResult<()> {
        let format = match format {
            Some(f) => f.to_string(),
            None => match path.extension().and_then(|e| e.to_str()) {
                Some("svg") => "svg".to_string(),
                Some("dxf") => "dxf".to_string(),
                Some("json") => "json".to_string(),
                other => {
                    return Err(PyValueError::new_err(format!(
                        "export_layout: unknown extension {:?} — use .svg, .dxf or .json (or pass format=)",
                        other.unwrap_or("")
                    )))
                }
            },
        };
        let text = self.layout(
            &format, scale, units, ground_z, frames, labels, reach, grid, title,
        )?;
        std::fs::write(&path, text)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    /// The plan-view extent of the equipment as a dict — `min`, `max`
    /// (x, y in metres), `width`, `depth`, `area` (m²), `height` (tallest
    /// non-ground item). Ground is anything whose top is at or below
    /// `ground_z`.
    #[pyo3(signature = (ground_z = 0.02))]
    fn footprint(&self, py: Python<'_>, ground_z: f64) -> PyResult<PyObject> {
        let fp = self.hub.authored_snapshot().footprint(ground_z);
        let d = PyDict::new(py);
        d.set_item("min", fp.min)?;
        d.set_item("max", fp.max)?;
        d.set_item("width", fp.width())?;
        d.set_item("depth", fp.depth())?;
        d.set_item("area", fp.area())?;
        d.set_item("height", fp.height)?;
        Ok(d.into_any().unbind())
    }

    // ------------------------------------------------------- cell report

    /// Gathers the cell report: robots, the cycles you pass (`timelines`
    /// — a `SequenceTimeline`, a list, or a `{name: timeline}` dict; each
    /// with its step spans, robot utilization and, unless
    /// `clearance_dt=None`, the tightest clearance re-scanned against the
    /// scene it was baked from), the I/O map's counts and findings, the
    /// scenario matrix (`scenarios=` a `ScenarioRuns` — its runs also
    /// stand in for `timelines` when none are given), the BOM's totals,
    /// the plan-view footprint, and the SHA-256 of every file in
    /// `deliverables` (external attachments with unverified provenance).
    /// `sequences` scopes the report's I/O summary; default all.
    /// `sections` are what a domain module contributes — dicts with
    /// `title`, `markdown` and `json` (`bt.assembly.report_section`) —
    /// rendered under their titles before the deliverables. For a
    /// common snapshot, fresh bakes and verified files, use `bt.export_cell`.
    /// A reading surface — pytest keeps the `assert`s.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (timelines = None, *, scenarios = None, deliverables = None,
        clearance_dt = Some(0.01), title = None, ground_z = 0.02, sequences = None, sections = None))]
    fn cell_report(
        &self,
        py: Python<'_>,
        timelines: Option<Bound<'_, PyAny>>,
        scenarios: Option<PyRef<'_, ScenarioRuns>>,
        deliverables: Option<Vec<PathBuf>>,
        clearance_dt: Option<f64>,
        title: Option<String>,
        ground_z: f64,
        sequences: Option<Vec<String>>,
        sections: Option<Vec<Bound<'_, PyAny>>>,
    ) -> PyResult<CellReport> {
        use botrail_scene::report::{
            CellReportInput, CycleInput, Deliverable, ReportSection, ScenarioRow,
        };
        if let Some(dt) = clearance_dt {
            if !(dt.is_finite() && dt > 0.0) {
                return Err(PyValueError::new_err(format!(
                    "clearance_dt must be positive, got {dt}"
                )));
            }
        }
        // Collect (name, timeline pyref) pairs.
        let mut named: Vec<(String, PyRef<'_, SequenceTimeline>)> = Vec::new();
        let explicit = timelines.is_some();
        match timelines {
            None => {}
            Some(value) => {
                if let Ok(tl) = value.extract::<PyRef<'_, SequenceTimeline>>() {
                    let name = tl.inner.sequences.join("+");
                    named.push((name, tl));
                } else if let Ok(dict) = value.downcast::<PyDict>() {
                    for (k, v) in dict.iter() {
                        let name: String = k.extract().map_err(|_| {
                            PyValueError::new_err("cell_report: timeline names must be strings")
                        })?;
                        let tl: PyRef<'_, SequenceTimeline> = v.extract().map_err(|_| {
                            PyValueError::new_err(
                                "cell_report: timelines values must be SequenceTimeline",
                            )
                        })?;
                        named.push((name, tl));
                    }
                } else if let Ok(list) = value.extract::<Vec<PyRef<'_, SequenceTimeline>>>() {
                    for tl in list {
                        let mut name = tl.inner.sequences.join("+");
                        if let Some(sc) = &tl.inner.scenario {
                            name = format!("{name} ({sc})");
                        }
                        named.push((name, tl));
                    }
                } else {
                    return Err(PyValueError::new_err(
                        "cell_report: timelines must be a SequenceTimeline, a list of them, or a {name: timeline} dict",
                    ));
                }
            }
        }
        let mut scenario_rows: Vec<ScenarioRow> = Vec::new();
        if let Some(runs) = &scenarios {
            for (name, tl) in &runs.runs {
                let tl = tl.borrow(py);
                scenario_rows.push(ScenarioRow {
                    name: name.clone(),
                    ok: true,
                    duration: Some(tl.inner.duration),
                    error: None,
                });
                if !explicit {
                    named.push((name.clone(), tl));
                }
            }
            for (name, error) in &runs.failures {
                scenario_rows.push(ScenarioRow {
                    name: name.clone(),
                    ok: false,
                    duration: None,
                    error: Some(error.clone()),
                });
            }
        }
        // Clearances against each timeline's own snapshot.
        let mut clearances: Vec<Option<botrail_scene::verify::Clearance>> = Vec::new();
        for (_, tl) in &named {
            let clearance = match clearance_dt {
                Some(dt) => tl
                    .scene
                    .timeline_min_clearance(&tl.inner, dt)
                    .map_err(|e| PyValueError::new_err(e.to_string()))?,
                None => None,
            };
            clearances.push(clearance);
        }
        let cycles: Vec<CycleInput<'_>> = named
            .iter()
            .zip(clearances)
            .map(|((name, tl), clearance)| CycleInput {
                name: name.clone(),
                timeline: &tl.inner,
                clearance,
            })
            .collect();
        // Deliverable digests: hashlib on the Python side keeps the core
        // dependency-free.
        let mut files = Vec::new();
        for path in deliverables.unwrap_or_default() {
            let bytes = std::fs::read(&path)
                .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))?;
            let digest: String = py
                .import("hashlib")?
                .call_method1("sha256", (pyo3::types::PyBytes::new(py, &bytes),))?
                .call_method0("hexdigest")?
                .extract()?;
            files.push(Deliverable {
                path: path.display().to_string(),
                sha256: Some(digest),
                bytes: Some(bytes.len() as u64),
            });
        }
        // Contributed sections: the JSON half goes through Python's own
        // encoder, as the deliverable digests go through hashlib.
        let mut contributed = Vec::new();
        for (i, item) in sections.unwrap_or_default().iter().enumerate() {
            let field = |key: &str| -> PyResult<String> {
                item.get_item(key)
                    .and_then(|v| v.extract::<String>())
                    .map_err(|_| {
                        PyValueError::new_err(format!(
                            "sections[{i}]: needs a string `{key}` (a dict with title, markdown, json)"
                        ))
                    })
            };
            let title = field("title")?;
            let markdown = field("markdown")?;
            let json = match item.get_item("json") {
                Ok(v) if !v.is_none() => {
                    let text: String = py.import("json")?.call_method1("dumps", (v,))?.extract()?;
                    serde_json::from_str(&text)
                        .map_err(|e| PyValueError::new_err(format!("sections[{i}].json: {e}")))?
                }
                _ => serde_json::Value::Null,
            };
            contributed.push(ReportSection {
                title,
                markdown,
                json,
            });
        }
        let report = self.hub.authored_snapshot().cell_report(CellReportInput {
            title,
            cycles,
            scenarios: scenario_rows,
            sections: contributed,
            deliverables: files,
            ground_z,
            sequences,
        });
        Ok(CellReport { inner: report })
    }

    /// Wires an input point (`"beam_pick"`, `"line"` for a device's
    /// in-position input, `"far.done"` for a robot's done contact) to a
    /// channel of `node`. `invert=True` flips the wire level (NC wiring);
    /// `contact` (`"no"` / `"nc"`), `field` (the device on the far end),
    /// `voltage` / `logic` (`"pnp"` / `"npn"`) and `note` document it.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (name, node, channel, tag = None, field = None, invert = false, contact = None,
        safety = false, voltage = None, logic = None, note = None))]
    fn bind_input(
        &self,
        name: &str,
        node: &str,
        channel: &str,
        tag: Option<String>,
        field: Option<String>,
        invert: bool,
        contact: Option<&str>,
        safety: bool,
        voltage: Option<f64>,
        logic: Option<&str>,
        note: Option<String>,
    ) -> PyResult<()> {
        self.bind_point(
            botrail_scene::iomap::IoDirection::Input,
            name,
            node,
            channel,
            tag,
            field,
            invert,
            contact,
            safety,
            voltage,
            logic,
            note,
        )
    }

    /// Wires an output point (`"conv"` for a run coil, `"vacuum"` for a
    /// coil, `"line.index"` for an indexed-transfer start, `"far.start"`
    /// for a robot start) to a channel of `node`. Same keywords as
    /// `bind_input`.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (name, node, channel, tag = None, field = None, invert = false, contact = None,
        safety = false, voltage = None, logic = None, note = None))]
    fn bind_output(
        &self,
        name: &str,
        node: &str,
        channel: &str,
        tag: Option<String>,
        field: Option<String>,
        invert: bool,
        contact: Option<&str>,
        safety: bool,
        voltage: Option<f64>,
        logic: Option<&str>,
        note: Option<String>,
    ) -> PyResult<()> {
        self.bind_point(
            botrail_scene::iomap::IoDirection::Output,
            name,
            node,
            channel,
            tag,
            field,
            invert,
            contact,
            safety,
            voltage,
            logic,
            note,
        )
    }

    /// Drops the binding of an input point — on `node`, or everywhere.
    #[pyo3(signature = (name, node = None))]
    fn unbind_input(&self, name: &str, node: Option<&str>) -> PyResult<usize> {
        let point =
            botrail_scene::iomap::IoPointId::parse(name, botrail_scene::iomap::IoDirection::Input);
        self.hub.unbind_io(&point, node).map_err(scene_err)
    }

    /// Drops the binding of an output point — on `node`, or everywhere.
    #[pyo3(signature = (name, node = None))]
    fn unbind_output(&self, name: &str, node: Option<&str>) -> PyResult<usize> {
        let point =
            botrail_scene::iomap::IoPointId::parse(name, botrail_scene::iomap::IoDirection::Output);
        self.hub.unbind_io(&point, node).map_err(scene_err)
    }

    /// An exception to the derivation, or an unmodelled point. `role` is
    /// `"input"` (an external contact whatever the sequences do),
    /// `"output"` (a coil — also promotes a magazine to a real feeder),
    /// `"internal"` (a relay, no I/O) or `"exclude"` (off the table). A
    /// name the scene does not have becomes a new declared point when
    /// `role` is input or output. `kind` overrides the channel type
    /// (`"safe_di"`, ...), `safety` marks the safety class, `pair` names
    /// the other channel of a two-channel safety input. `host` names the
    /// node the point belongs to when no program of the set reads or
    /// writes it — a word a hand-written PLC program will read
    /// (`declare_io("reader.id", role="input", host="PLC1")`).
    #[pyo3(signature = (name, role = None, kind = None, safety = false, pair = None, note = None, host = None))]
    #[allow(clippy::too_many_arguments)]
    fn declare_io(
        &self,
        name: &str,
        role: Option<&str>,
        kind: Option<&str>,
        safety: bool,
        pair: Option<String>,
        note: Option<String>,
        host: Option<String>,
    ) -> PyResult<()> {
        use botrail_scene::iomap::{ChannelKind, DeclRole, IoDecl};
        let role = match role {
            None => None,
            Some(r) => Some(DeclRole::parse(r).ok_or_else(|| {
                PyValueError::new_err(format!(
                    "unknown role {r:?} (input, output, internal, exclude)"
                ))
            })?),
        };
        let kind = match kind {
            None => None,
            Some(k) => Some(ChannelKind::parse(k).ok_or_else(|| {
                PyValueError::new_err(format!(
                    "unknown channel kind {k:?} (di, do, ai, ao, safe_di, safe_do, word)"
                ))
            })?),
        };
        self.hub.declare_io(IoDecl {
            name: name.to_string(),
            role,
            kind,
            safety,
            pair,
            note,
            host,
        });
        Ok(())
    }

    fn undeclare_io(&self, name: &str) -> PyResult<()> {
        self.hub.undeclare_io(name).map_err(scene_err)
    }

    /// The assignment layer as authored — nodes, bindings, declarations.
    /// Pass it to `to_script(io=...)` to project a newer assignment onto
    /// a timeline baked earlier.
    fn io_map(&self) -> IoMap {
        IoMap {
            inner: self.hub.io_map(),
        }
    }

    /// Gives every unbound point a channel, deterministically: points in
    /// table order, channels in declaration order, on the point's host
    /// and the stations uplinked to it, first free channel of a compatible
    /// family (safety points prefer safety channels). Existing bindings
    /// are kept; `reassign=True` first drops the bindings an earlier run
    /// placed (hand bindings keep their channels). Points on an
    /// implicit host (`<cell>`, `<robot>`) are not placed — declare the
    /// node that runs their program. Returns the report afterwards.
    #[pyo3(signature = (sequences = None, reassign = false))]
    fn auto_assign_io(&self, sequences: Option<Vec<String>>, reassign: bool) -> PyResult<IoReport> {
        let names: Option<Vec<&str>> = sequences
            .as_ref()
            .map(|v| v.iter().map(String::as_str).collect());
        let report = self
            .hub
            .auto_assign_io(names.as_deref(), reassign)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(IoReport { inner: report })
    }

    /// The electrical topology as text: `format` is `"mermaid"` (a
    /// `flowchart LR` for Markdown), `"dot"` (Graphviz) or `"json"`.
    /// `layers` filters the edges — any of `"functional"`, `"io"`,
    /// `"network"`, `"wiring"`, `"safety"` (default: everything).
    /// Magazines stay out unless `include_cosmetic=True`.
    #[pyo3(signature = (format = "mermaid", sequences = None, layers = None, include_cosmetic = false))]
    fn io_topology(
        &self,
        format: &str,
        sequences: Option<Vec<String>>,
        layers: Option<Vec<String>>,
        include_cosmetic: bool,
    ) -> PyResult<String> {
        let d = self.derive_io(sequences)?;
        let scene = self.hub.authored_snapshot();
        let layers = parse_layers(layers)?;
        let t = botrail_scene::iomap::topology(&scene, &d, include_cosmetic);
        render_topology(&t, &layers, format)
    }

    /// Writes `io_topology` to `path`; the format follows the extension
    /// (`.mmd` / `.md` Mermaid, `.dot` / `.gv` Graphviz, `.json`).
    #[pyo3(signature = (path, sequences = None, layers = None, include_cosmetic = false))]
    fn export_topology(
        &self,
        path: PathBuf,
        sequences: Option<Vec<String>>,
        layers: Option<Vec<String>>,
        include_cosmetic: bool,
    ) -> PyResult<()> {
        let format = match path.extension().and_then(|e| e.to_str()) {
            Some("mmd") | Some("md") | Some("mermaid") => "mermaid",
            Some("dot") | Some("gv") => "dot",
            Some("json") => "json",
            other => {
                return Err(PyValueError::new_err(format!(
                    "export_topology: unknown extension {:?} — use .mmd, .dot or .json",
                    other.unwrap_or("")
                )))
            }
        };
        let text = self.io_topology(format, sequences, layers, include_cosmetic)?;
        std::fs::write(&path, text)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    /// Starts (or replaces) a PLC-style sequence and returns a builder:
    /// `scene.sequence("pick").step("run", actions=[bt.seq.motion("go")])`.
    fn sequence(slf: Py<Self>, py: Python<'_>, name: &str) -> PyResult<Py<PyAny>> {
        let module = py.import("botrail.seq")?;
        Ok(module
            .getattr("SequenceBuilder")?
            .call1((slf, name))?
            .unbind())
    }

    /// World pose of `link_name` at joint configuration `joints` — forward
    /// kinematics without moving the robot (its current joints and any
    /// connected studio are untouched). `bt.select.requirements` measures
    /// taught targets through this.
    #[pyo3(signature = (link_name, joints, robot = None))]
    fn link_pose_at(
        &self,
        link_name: &str,
        joints: Vec<f64>,
        robot: Option<&str>,
    ) -> PyResult<([f64; 3], [f64; 4])> {
        let index = self.resolve_robot(robot)?;
        self.hub
            .link_pose_at(index, link_name, &joints)
            .map_err(PyValueError::new_err)
    }

    /// The project (`.botrail` contents) as JSON without writing a file —
    /// the one read-out `bt.select` derives requirements through.
    fn _project_json(&self) -> String {
        self.hub.project_json()
    }

    fn _connection_plan_json(&self) -> String {
        self.hub.with_scene(|scene| {
            serde_json::to_string(scene.connection_plan()).expect("connection plan")
        })
    }

    fn _mounting_report_json(&self) -> String {
        self.hub.with_scene(|scene| {
            serde_json::to_string(&botrail_scene::mounting::report(scene)).expect("mounting report")
        })
    }

    fn _set_connection_plan_json(&self, json: &str) -> PyResult<()> {
        let plan = serde_json::from_str(json)
            .map_err(|e| PyValueError::new_err(format!("connection plan: {e}")))?;
        botrail_session::set_connection_plan(&*self.hub, plan).map_err(PyValueError::new_err)
    }

    fn _routing_plan_json(&self) -> String {
        self.hub
            .with_scene(|scene| serde_json::to_string(scene.routing_plan()).expect("routing plan"))
    }

    fn _set_routing_plan_json(&self, json: &str) -> PyResult<()> {
        let plan = serde_json::from_str(json)
            .map_err(|e| PyValueError::new_err(format!("routing plan: {e}")))?;
        botrail_session::set_routing_plan(&*self.hub, plan).map_err(PyValueError::new_err)
    }

    /// The cable list and the static route checks, as JSON.
    fn _routing_report_json(&self) -> String {
        self.hub.with_scene(|scene| {
            serde_json::to_string(&scene.routing_report()).expect("routing report")
        })
    }

    /// The moving spans of the routes over a baked cycle (`bt.routing`):
    /// the free length, stroke and twist the kinematics give, and — where
    /// `bt.routing.animate` replayed a span as a rope — its tightest bend,
    /// stretch, sag and nearest body, every finding with its time. The
    /// plan is this scene's (as it stands now); the motion is the cycle's.
    #[pyo3(signature = (timeline, dt = 0.05, sag_limit_m = 0.15))]
    fn _routing_timeline_report_json(
        &self,
        timeline: &SequenceTimeline,
        dt: f64,
        sag_limit_m: f64,
    ) -> PyResult<String> {
        let report = self
            .hub
            .with_scene(|scene| scene.routing_timeline_report(&timeline.inner, dt, sag_limit_m))
            .map_err(PyValueError::new_err)?;
        serde_json::to_string(&report).map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// The robot links a rope replaying span `k` of `route` collides with,
    /// and the holding links left out because their shape holds the held
    /// point, as JSON `{"collide": [[robot, link]…], "exempt": […]}`.
    fn _span_replay_links_json(&self, route: &str, k: usize, radius: f64) -> PyResult<String> {
        self.hub
            .with_scene(|scene| scene.span_replay_links(route, k, radius))
            .map(|(collide, exempt)| {
                serde_json::json!({ "collide": collide, "exempt": exempt }).to_string()
            })
            .map_err(PyValueError::new_err)
    }

    /// Which of the links (`[[robot, link]…]`, JSON) any of the points
    /// (`[[x, y, z]…]`, JSON) comes within `radius` of, as JSON.
    fn _points_near_links_json(
        &self,
        points_json: &str,
        radius: f64,
        links_json: &str,
    ) -> PyResult<String> {
        let points: Vec<[f64; 3]> =
            serde_json::from_str(points_json).map_err(|e| PyValueError::new_err(e.to_string()))?;
        let links: Vec<(String, String)> =
            serde_json::from_str(links_json).map_err(|e| PyValueError::new_err(e.to_string()))?;
        let near = self
            .hub
            .with_scene(|scene| scene.points_near_links(&points, radius, &links));
        Ok(serde_json::to_string(&near).expect("link names"))
    }

    /// The ways one route could take through the cell's ducts, best first
    /// (`Scene::route_candidates`), as JSON.
    fn _route_candidates_json(&self, name: &str) -> PyResult<String> {
        self.hub
            .with_scene(|scene| scene.route_candidates(name))
            .map(|c| serde_json::to_string(&c).expect("route candidates"))
            .map_err(PyValueError::new_err)
    }

    /// Replaces one route's way points (a JSON list of `Via`) and
    /// rebroadcasts the routes and the BOM.
    fn _set_route_via_json(&self, name: &str, via_json: &str) -> PyResult<()> {
        let via: Vec<botrail_scene::routing::Via> =
            serde_json::from_str(via_json).map_err(|e| PyValueError::new_err(e.to_string()))?;
        botrail_session::set_route_via(&*self.hub, name, via).map_err(PyValueError::new_err)
    }

    /// One route's derived geometry (centerline, anchors, spans, bends,
    /// lengths) at the current poses, as JSON.
    fn _route_geometry_json(&self, name: &str) -> PyResult<String> {
        self.hub
            .with_scene(|scene| scene.route_geometry(name))
            .map(|g| serde_json::to_string(&g).expect("route geometry"))
            .map_err(PyValueError::new_err)
    }

    #[pyo3(signature = (target, kind = None))]
    fn _part_target_kind(&self, target: &str, kind: Option<&str>) -> PyResult<String> {
        let kind = kind
            .map(|k| {
                botrail_scene::part::PartTargetKind::parse(k)
                    .ok_or_else(|| PyValueError::new_err(format!("unknown target kind: {k}")))
            })
            .transpose()?;
        self.hub
            .with_scene(|scene| scene.part_target_kind(target, kind))
            .map(|k| k.as_str().to_string())
            .map_err(scene_err)
    }

    /// Independent authored snapshot for the batch exporter. It retains
    /// the loaded models and colliders without a lossy save/load round trip.
    fn _snapshot(&self) -> Self {
        Self {
            hub: SceneHub::new(self.hub.authored_snapshot()),
            robot: self.robot.clone(),
        }
    }

    /// Local geometry inputs used by the loaded models and exporters.
    /// Resolve through the model, not raw URDF filenames (which can be relative).
    fn _asset_paths(&self) -> PyResult<Vec<PathBuf>> {
        use botrail_model::{Geometry, RobotSource};
        use std::collections::BTreeSet;
        fn source_paths(source: &RobotSource, paths: &mut BTreeSet<PathBuf>) -> PyResult<()> {
            match source {
                RobotSource::Usd { path, .. } => {
                    paths.extend(
                        botrail_usd::stage_dependencies(path, &[])
                            .map_err(|e| PyValueError::new_err(e.to_string()))?,
                    );
                }
                RobotSource::Catalog { inner, .. } => source_paths(inner, paths)?,
                RobotSource::Composite { base, tool, .. } => {
                    source_paths(base, paths)?;
                    source_paths(tool, paths)?;
                }
                RobotSource::UrdfXml(_) => {}
            }
            Ok(())
        }
        let scene = self.hub.authored_snapshot();
        let mut paths = BTreeSet::new();
        for robot in scene.robots() {
            source_paths(&robot.model.source, &mut paths)?;
            for shape in robot
                .model
                .links
                .iter()
                .flat_map(|l| l.visuals.iter().chain(&l.collisions))
            {
                if let Geometry::Mesh { path, .. } = &shape.geometry {
                    paths.insert(path.clone());
                }
            }
        }
        for obstacle in scene.obstacles() {
            if let Geometry::Mesh { path, .. } = &obstacle.geometry {
                paths.insert(path.clone());
            }
        }
        Ok(paths.into_iter().collect())
    }

    /// What every bill-of-materials line must be able to do, derived from
    /// the cell (payload from the tool and the grasped parts, reach from
    /// the taught targets, a beam's span, a conveyor's size and load, ...)
    /// and compared with what the chosen part says. Returns a
    /// `bt.select.Requirements` (rows, `findings()`, `to_markdown()`,
    /// `to_json()`); botrail derives and compares — it does not choose.
    #[pyo3(signature = (*, sequences = None, margin = 0.1, timeline = None, cable_slack_m = 1.0))]
    fn requirements(
        slf: Py<Self>,
        py: Python<'_>,
        sequences: Option<Vec<String>>,
        margin: f64,
        timeline: Option<Py<PyAny>>,
        cable_slack_m: f64,
    ) -> PyResult<Py<PyAny>> {
        let module = py.import("botrail.select")?;
        let kwargs = PyDict::new(py);
        kwargs.set_item("sequences", sequences)?;
        kwargs.set_item("margin", margin)?;
        kwargs.set_item("timeline", timeline)?;
        kwargs.set_item("cable_slack_m", cable_slack_m)?;
        Ok(module
            .getattr("requirements")?
            .call((slf,), Some(&kwargs))?
            .unbind())
    }

    /// Every static check in one report — the I/O lint, each sequence
    /// walked for dangling references, unidentified equipment lines and
    /// the requirement comparison (`spec_short` / `spec_unknown`). Returns
    /// a `bt.select.CheckReport` (`ok`, `findings`, `to_json()`,
    /// `to_markdown()`); `botrail check` prints the same thing.
    #[pyo3(signature = (*, sequences = None, timeline = None, cable_slack_m = 1.0, service_clearance_m = 0.9))]
    fn check(
        slf: Py<Self>,
        py: Python<'_>,
        sequences: Option<Vec<String>>,
        timeline: Option<Py<PyAny>>,
        cable_slack_m: f64,
        service_clearance_m: f64,
    ) -> PyResult<Py<PyAny>> {
        let module = py.import("botrail.select")?;
        let kwargs = PyDict::new(py);
        kwargs.set_item("sequences", sequences)?;
        kwargs.set_item("timeline", timeline)?;
        kwargs.set_item("cable_slack_m", cable_slack_m)?;
        kwargs.set_item("service_clearance_m", service_clearance_m)?;
        Ok(module
            .getattr("check")?
            .call((slf,), Some(&kwargs))?
            .unbind())
    }

    /// Adds or replaces a sequence from wire-format JSON (the
    /// `SequenceBuilder` sugar calls this).
    fn _upsert_sequence_json(&self, json: &str) -> PyResult<()> {
        self.hub
            .upsert_sequence_json(json)
            .map_err(PyValueError::new_err)
    }

    fn remove_sequence(&self, name: &str) -> PyResult<()> {
        self.hub.remove_sequence(name).map_err(scene_err)
    }

    #[getter]
    fn sequence_names(&self) -> Vec<String> {
        self.hub.sequence_names()
    }

    /// Marks contact between `link` (of `robot`) and `obstacle` as
    /// process-intended — a milling cutter in its stock, a chuck's jaws
    /// on the part they close on. The pair stops counting as a collision
    /// (checking, planning, `min_clearance`) wherever the obstacle is:
    /// standing in the cell, or carried — by this robot or by another
    /// machine, which is the moment of a hand-over (a casting still on
    /// the ejector as the jaws close on it). Toolpath *rapids*
    /// deliberately ignore the exemption — while not cutting, any
    /// contact is a crash.
    #[pyo3(signature = (link, obstacle, robot = None))]
    fn allow_link_obstacle_contact(
        &self,
        link: &str,
        obstacle: &str,
        robot: Option<&str>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        let model = self.hub.robot_model(index);
        let link_index = resolve_link(&model, Some(link))?;
        self.hub
            .allow_link_obstacle_contact(index, link_index, obstacle)
            .map_err(scene_err)
    }

    /// Removes an allowed-contact entry added by
    /// `allow_link_obstacle_contact`.
    #[pyo3(signature = (link, obstacle, robot = None))]
    fn disallow_link_obstacle_contact(
        &self,
        link: &str,
        obstacle: &str,
        robot: Option<&str>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        let model = self.hub.robot_model(index);
        let link_index = resolve_link(&model, Some(link))?;
        if !self
            .hub
            .disallow_link_obstacle_contact(index, link_index, obstacle)
        {
            return Err(PyValueError::new_err(format!(
                "no allowed contact for link `{link}` and obstacle `{obstacle}`"
            )));
        }
        Ok(())
    }

    /// Lets the obstacle `object`, while a robot carries it, meet
    /// `obstacle` without counting as a collision — the part being
    /// *fitted*: a cover set down on its housing and dowels, a screw in the
    /// hole it is driven into. Without `window` the pair may meet anywhere;
    /// with `window = (point, axis, radius, angle)` only while the carried
    /// object's origin lies within `radius` (m) of the line through `point`
    /// along `axis` and its own +Z within `angle` (rad) of that axis — the
    /// hole's axis and tolerance, so a screw off its hole is still a
    /// collision. Applies to checking, planning and `min_clearance`;
    /// toolpath rapids ignore every allowance. Re-declaring a pair replaces
    /// its window.
    ///
    /// Declared without a window, the pair stays excused where `obstacle`
    /// is carried as well — the fixture bolted to a machine's table that
    /// an arm sets its part down in, on its rests and pins — whichever of
    /// the two machines moves.
    #[pyo3(signature = (object, obstacle, window = None))]
    fn allow_object_obstacle_contact(
        &self,
        object: &str,
        obstacle: &str,
        window: Option<ContactWindowArg>,
    ) -> PyResult<()> {
        let window = match window {
            None => None,
            Some(((px, py, pz), (ax, ay, az), radius, angle)) => {
                let axis = nalgebra::Vector3::new(ax, ay, az);
                let norm = axis.norm();
                if !(norm.is_finite() && norm > 1e-12) {
                    return Err(PyValueError::new_err("window axis must not be zero"));
                }
                Some(botrail_scene::ContactWindow {
                    point: nalgebra::Point3::new(px, py, pz),
                    axis: nalgebra::Unit::new_normalize(axis),
                    radius,
                    angle,
                })
            }
        };
        self.hub
            .allow_object_obstacle_contact(object, obstacle, window)
            .map_err(scene_err)
    }

    /// Removes an allowed object contact added by
    /// `allow_object_obstacle_contact`.
    fn disallow_object_obstacle_contact(&self, object: &str, obstacle: &str) -> PyResult<()> {
        if !self.hub.disallow_object_obstacle_contact(object, obstacle) {
            return Err(PyValueError::new_err(format!(
                "no allowed contact for object `{object}` and obstacle `{obstacle}`"
            )));
        }
        Ok(())
    }

    /// Adds or replaces a toolpath (a continuous Cartesian process path,
    /// see `bt.toolpath`). `toolpath` is the dict built by
    /// `bt.toolpath.builder()` / `bt.toolpath.from_gcode()` — or its JSON
    /// string. Targets live in the part frame named by its `frame` key
    /// (resolved at bake time, so moving the frame re-solves the path).
    /// Declares a spray applicator under `name` — the dict
    /// `bt.paint.applicator(...)` builds — so brushes can refer to it.
    /// Validated now, not at bake time.
    fn define_applicator(
        &self,
        py: Python<'_>,
        name: &str,
        applicator: Bound<'_, PyAny>,
    ) -> PyResult<()> {
        let gun = applicator_from_py(py, applicator)?;
        self.hub
            .define_applicator(name, gun)
            .map_err(PyValueError::new_err)
    }

    /// Declares a brush: a named process setting a toolpath's strokes run
    /// with — `applicator` (a `define_applicator` name) at `flow` times
    /// its calibrated flow, opened `lead` seconds before each stroke with
    /// this brush begins and closed `lag` seconds after it ends. The
    /// program's own trigger, per stroke: pass the brush on
    /// `ToolpathBuilder.feed(...)` (or `bt.paint.strokes(brush=...)`), and
    /// the film integrator sprays each stroke with it; feed moves that
    /// name no brush in such a path run with the gun off.
    #[pyo3(signature = (name, applicator, flow = 1.0, lead = 0.0, lag = 0.0))]
    fn define_brush(
        &self,
        name: &str,
        applicator: &str,
        flow: f64,
        lead: f64,
        lag: f64,
    ) -> PyResult<()> {
        self.hub
            .define_brush(botrail_scene::coat::Brush {
                name: name.to_string(),
                applicator: applicator.to_string(),
                flow,
                lead,
                lag,
            })
            .map_err(PyValueError::new_err)
    }

    fn remove_applicator(&self, name: &str) -> PyResult<()> {
        if !self.hub.remove_applicator(name) {
            return Err(PyValueError::new_err(format!(
                "unknown applicator `{name}`"
            )));
        }
        Ok(())
    }

    fn remove_brush(&self, name: &str) -> PyResult<()> {
        if !self.hub.remove_brush(name) {
            return Err(PyValueError::new_err(format!("unknown brush `{name}`")));
        }
        Ok(())
    }

    #[getter]
    fn applicator_names(&self) -> Vec<String> {
        self.hub.applicator_names()
    }

    #[getter]
    fn brush_names(&self) -> Vec<String> {
        self.hub.brush_names()
    }

    /// `{"applicator", "flow", "lead", "lag"}` of a declared brush.
    fn brush<'py>(&self, py: Python<'py>, name: &str) -> PyResult<Bound<'py, pyo3::types::PyDict>> {
        let b = self
            .hub
            .brush(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown brush `{name}`")))?;
        let d = pyo3::types::PyDict::new(py);
        d.set_item("applicator", b.applicator)?;
        d.set_item("flow", b.flow)?;
        d.set_item("lead", b.lead)?;
        d.set_item("lag", b.lag)?;
        Ok(d)
    }

    fn add_toolpath(&self, py: Python<'_>, name: &str, toolpath: Bound<'_, PyAny>) -> PyResult<()> {
        let json: String = if let Ok(s) = toolpath.extract::<String>() {
            s
        } else {
            py.import("json")?
                .call_method1("dumps", (&toolpath,))?
                .extract()?
        };
        let mut msg: botrail_scene::toolpath::ToolpathMsg = serde_json::from_str(&json)
            .map_err(|e| PyValueError::new_err(format!("invalid toolpath JSON: {e}")))?;
        msg.name = name.to_string();
        let tp = botrail_scene::toolpath::toolpath_from_msg(&msg)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        self.hub.add_toolpath(tp);
        Ok(())
    }

    fn remove_toolpath(&self, name: &str) -> PyResult<()> {
        if !self.hub.remove_toolpath(name) {
            return Err(PyValueError::new_err(format!("unknown toolpath `{name}`")));
        }
        Ok(())
    }

    #[getter]
    fn toolpath_names(&self) -> Vec<String> {
        self.hub.toolpath_names()
    }

    // ---------------------------------------------------------- NC machines

    /// Declares robot `robot` as a machine tool's axes — its control, as
    /// far as running a part program needs it. `axes` names the joints of
    /// X, Y and Z: a joint's value is that axis's machine coordinate, its
    /// limits the travel, its velocity limit the rapid rate. `max_feed`
    /// (m/s) and `acceleration` (m/s², one figure or one per axis) are
    /// the rates the model does not carry; `junction_deviation` (m) is
    /// how far a cutting path may round a corner, which sets the speed
    /// the corner is taken at; `tool_change_s` the changer's tool-to-tool
    /// time; an `S` word past `spindle_max_rpm` is refused.
    ///
    /// `changer` — `(shuttle, carousel, pockets)` — names two more joints
    /// of the robot as an umbrella tool changer the control works at each
    /// tool change: the shuttle (prismatic: its lower limit is rest, its
    /// upper the spindle) runs in, the carousel (continuous: at 0 pocket 1
    /// is at the spindle's side, pocket `n` is `n - 1` pockets further
    /// round its positive turn) turns the next tool's pocket to the
    /// spindle, and the shuttle runs out, within `tool_change_s`. Tool `n`
    /// lives in pocket `n`. It is drawn, not checked.
    ///
    /// The robot stops being an arm: no controller on the bill, no reach
    /// on the layout sheet. Declaring it again replaces the control —
    /// with empty work-offset and tool tables.
    #[pyo3(signature = (robot, axes, max_feed, acceleration, tool_change_s = 0.0, junction_deviation = 5e-5, spindle_max_rpm = None, changer = None))]
    #[allow(clippy::too_many_arguments)]
    fn define_nc_machine(
        &self,
        robot: &str,
        axes: (String, String, String),
        max_feed: f64,
        acceleration: Bound<'_, PyAny>,
        tool_change_s: f64,
        junction_deviation: f64,
        spindle_max_rpm: Option<f64>,
        changer: Option<(String, String, u32)>,
    ) -> PyResult<()> {
        let acceleration: [f64; 3] = match acceleration.extract::<f64>() {
            Ok(a) => [a; 3],
            Err(_) => {
                let (x, y, z): (f64, f64, f64) = acceleration.extract().map_err(|_| {
                    PyValueError::new_err("acceleration is one figure or (x, y, z), in m/s²")
                })?;
                [x, y, z]
            }
        };
        self.hub
            .define_nc_machine(botrail_scene::nc::NcMachine {
                robot: robot.to_string(),
                axes: [axes.0, axes.1, axes.2],
                max_feed,
                acceleration,
                junction_deviation,
                tool_change_s,
                spindle_max_rpm,
                work_offsets: Default::default(),
                tools: Default::default(),
                m_codes: Default::default(),
                changer: changer.map(
                    |(shuttle, carousel, pockets)| botrail_scene::nc::NcChanger {
                        shuttle,
                        carousel,
                        pockets,
                    },
                ),
            })
            .map_err(PyValueError::new_err)
    }

    fn remove_nc_machine(&self, robot: &str) -> PyResult<()> {
        if !self.hub.remove_nc_machine(robot) {
            return Err(PyValueError::new_err(format!(
                "`{robot}` is not an NC machine"
            )));
        }
        Ok(())
    }

    /// The robots declared as NC machines.
    #[getter]
    fn nc_machine_names(&self) -> Vec<String> {
        self.hub.nc_machine_names()
    }

    /// A machine's control as a dict: `axes` (the X, Y, Z joints),
    /// `travel` (each axis's `(low, high)` in machine coordinates, m),
    /// `rapid` (m/s per axis), `max_feed`, `acceleration`,
    /// `junction_deviation`, `tool_change_s`, `spindle_max_rpm`, and the
    /// three tables — `work_offsets` (`{"G54": (x, y, z)}`), `tools`
    /// (`{number: {"length": …, "diameter": …}}`) and `m_codes`
    /// (`{180: "window open"}`: the M codes that are the machine's to
    /// carry out, see `set_nc_m_code`) — and `changer`, the tool changer
    /// the control works (`{"shuttle": …, "carousel": …, "pockets": …,
    /// "reach": (rest, at the spindle)}`), `None` without one.
    fn nc_machine<'py>(
        &self,
        py: Python<'py>,
        robot: &str,
    ) -> PyResult<Bound<'py, pyo3::types::PyDict>> {
        let machine = self
            .hub
            .nc_machine(robot)
            .ok_or_else(|| PyValueError::new_err(format!("`{robot}` is not an NC machine")))?;
        let (_, _, axes) = self.hub.nc_axes(&machine).map_err(PyValueError::new_err)?;
        let d = pyo3::types::PyDict::new(py);
        d.set_item(
            "axes",
            (&machine.axes[0], &machine.axes[1], &machine.axes[2]),
        )?;
        let travel: Vec<(f64, f64)> = (0..3).map(|i| (axes.lower[i], axes.upper[i])).collect();
        d.set_item("travel", (travel[0], travel[1], travel[2]))?;
        d.set_item("rapid", (axes.rapid[0], axes.rapid[1], axes.rapid[2]))?;
        d.set_item("max_feed", machine.max_feed)?;
        let a = machine.acceleration;
        d.set_item("acceleration", (a[0], a[1], a[2]))?;
        d.set_item("junction_deviation", machine.junction_deviation)?;
        d.set_item("tool_change_s", machine.tool_change_s)?;
        d.set_item("spindle_max_rpm", machine.spindle_max_rpm)?;
        let offsets = pyo3::types::PyDict::new(py);
        for (name, xyz) in &machine.work_offsets {
            offsets.set_item(name, (xyz[0], xyz[1], xyz[2]))?;
        }
        d.set_item("work_offsets", offsets)?;
        let tools = pyo3::types::PyDict::new(py);
        for (number, tool) in &machine.tools {
            let entry = pyo3::types::PyDict::new(py);
            entry.set_item("length", tool.length)?;
            entry.set_item("diameter", tool.diameter)?;
            let body = match &tool.body {
                Some(body) => json_to_py(
                    py,
                    &serde_json::to_value(body).expect("a tool body serializes"),
                )?,
                None => py.None(),
            };
            entry.set_item("body", body)?;
            tools.set_item(number, entry)?;
        }
        d.set_item("tools", tools)?;
        let m_codes = pyo3::types::PyDict::new(py);
        for (code, what) in &machine.m_codes {
            m_codes.set_item(code, what)?;
        }
        d.set_item("m_codes", m_codes)?;
        match (
            &machine.changer,
            self.hub
                .nc_changer(&machine)
                .map_err(PyValueError::new_err)?,
        ) {
            (Some(changer), Some((_, _, reach))) => {
                let entry = pyo3::types::PyDict::new(py);
                entry.set_item("shuttle", &changer.shuttle)?;
                entry.set_item("carousel", &changer.carousel)?;
                entry.set_item("pockets", changer.pockets)?;
                entry.set_item("reach", (reach[0], reach[1]))?;
                d.set_item("changer", entry)?;
            }
            _ => d.set_item("changer", py.None())?,
        }
        Ok(d)
    }

    /// Enters an M code in a machine's M-code table: a function that is
    /// the machine's to carry out, not the control's — a door, a vise, a
    /// relay that calls a robot and waits for its M-FIN — with `what` it
    /// does, in words. The control then stops at it instead of refusing
    /// it: the program is read in **blocks**, the stretches between two
    /// such codes (`nc_blocks`), and what happens at the code is a step of
    /// the machine's own program (`bt.nc.sequence` writes both). `None`
    /// clears the entry. The codes the control carries out itself (`M3`,
    /// `M6`, `M30`…) cannot be entered.
    #[pyo3(signature = (machine, code, what))]
    fn set_nc_m_code(&self, machine: &str, code: u32, what: Option<String>) -> PyResult<()> {
        self.hub
            .set_nc_m_code(machine, code, what)
            .map_err(PyValueError::new_err)
    }

    /// The blocks of part program `program` on `machine`: what its control
    /// runs on its own, in order, each ending on the machine function it
    /// stops at. One dict per block: `lines` — `(first, last)` source line
    /// of what it does, `None` when it does nothing (two machine functions
    /// in a row); `moves` — whether the axes move in it; `spindle` —
    /// whether the spindle turns at any time in it; `at` — where the axes
    /// stand as it ends (machine coordinates); and `end` — `"function"`
    /// (with `code` and `line`), `"end"` (`M30`), `"repeat"` (`M99`: the
    /// program starts over) or `"text"` (the text ran out). Read from the
    /// axes standing at `start` (the robot's joint vector; the scene's own
    /// when not given); what the control cannot read is a `ValueError`
    /// naming the line.
    #[pyo3(signature = (machine, program, start = None))]
    fn nc_blocks<'py>(
        &self,
        py: Python<'py>,
        machine: &str,
        program: &str,
        start: Option<Vec<f64>>,
    ) -> PyResult<Vec<Bound<'py, pyo3::types::PyDict>>> {
        use botrail_scene::nc::NcEnd;
        let blocks = self
            .hub
            .nc_outline(machine, program, start.as_deref())
            .map_err(PyValueError::new_err)?;
        blocks
            .iter()
            .map(|block| {
                let d = pyo3::types::PyDict::new(py);
                d.set_item("lines", block.lines.map(|[a, b]| (a, b)))?;
                d.set_item("moves", block.moves)?;
                d.set_item("spindle", block.spindle)?;
                d.set_item("at", (block.at[0], block.at[1], block.at[2]))?;
                let (end, code) = match block.ends {
                    NcEnd::Function { code, .. } => ("function", Some(code)),
                    NcEnd::End { .. } => ("end", None),
                    NcEnd::Repeat { .. } => ("repeat", None),
                    NcEnd::Text => ("text", None),
                };
                d.set_item("end", end)?;
                d.set_item("code", code)?;
                d.set_item("line", block.ends.line())?;
                Ok(d)
            })
            .collect()
    }

    /// Enters a work offset in a machine's table: `name` is `"G54"`…
    /// `"G59"` or `"G154 P<n>"`, `xyz` the machine coordinates of the
    /// work zero (m). `None` clears it.
    #[pyo3(signature = (machine, name, xyz))]
    fn set_work_offset(
        &self,
        machine: &str,
        name: &str,
        xyz: Option<(f64, f64, f64)>,
    ) -> PyResult<()> {
        self.hub
            .set_work_offset(machine, name, xyz.map(|(x, y, z)| [x, y, z]))
            .map_err(PyValueError::new_err)
    }

    /// Enters tool `number` in a machine's tool table: `length` is gauge
    /// line to tip (m) — what `G43 H<number>` adds to Z — and `diameter`
    /// the cutter's, where it is known. `body` is the tool that is
    /// actually in the pocket, as JSON (`cutter`: `flat` | `ball` |
    /// `bull_nose` | `drill`, `diameter`, `flute_length`, `length`, and
    /// optionally `corner_radius`, `shank_diameter`, `holder` =
    /// `[diameter, length]`) — what `bt.nc.set_tool` writes: what cuts the
    /// stock, and what must not touch it. Without `length` the entry is
    /// cleared.
    #[pyo3(signature = (machine, number, length = None, diameter = None, body = None))]
    fn set_nc_tool(
        &self,
        machine: &str,
        number: u32,
        length: Option<f64>,
        diameter: Option<f64>,
        body: Option<&str>,
    ) -> PyResult<()> {
        let body: Option<botrail_scene::nc::NcToolBody> = body
            .map(serde_json::from_str)
            .transpose()
            .map_err(|e| PyValueError::new_err(format!("tool {number}: body: {e}")))?;
        let tool = length.map(|length| botrail_scene::nc::NcTool {
            length,
            diameter,
            body,
        });
        self.hub
            .set_nc_tool(machine, number, tool)
            .map_err(PyValueError::new_err)
    }

    /// Adds or replaces a part program (keyed by name) — the text a CAM
    /// post writes. It is read when it runs (`bt.seq.run_program`) or is
    /// planned (`plan_nc_program`), against the machine it runs on.
    fn add_nc_program(&self, name: &str, text: &str) {
        self.hub.add_nc_program(botrail_scene::nc::NcProgram {
            name: name.to_string(),
            text: text.to_string(),
        });
    }

    fn remove_nc_program(&self, name: &str) -> PyResult<()> {
        if !self.hub.remove_nc_program(name) {
            return Err(PyValueError::new_err(format!(
                "unknown NC program `{name}`"
            )));
        }
        Ok(())
    }

    #[getter]
    fn nc_program_names(&self) -> Vec<String> {
        self.hub.nc_program_names()
    }

    /// The text of a part program.
    fn nc_program(&self, name: &str) -> PyResult<String> {
        self.hub
            .nc_program(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown NC program `{name}`")))
    }

    /// Reads part program `program` the way `machine`'s control would run
    /// it — against its work offsets and tool table, from the axes
    /// standing at `start` (the robot's joint vector; the scene's own
    /// when not given) — and times it by the machine's rates. Nothing in
    /// the scene moves. What the control cannot read is a `ValueError`
    /// that names the line: a word it does not know, an offset or a tool
    /// nobody entered, a point past an axis's travel.
    ///
    /// Returns a dict: `duration`, and its parts `cutting_time`,
    /// `rapid_time`, `pause_time` (dwells and tool changes);
    /// `cutting_distance`, `rapid_distance` (m); `tool_changes`; `lower`
    /// / `upper` (the box the axes sweep) and `end`, machine coordinates;
    /// `warnings`; `spans` — `(start, end, line)` per source line in
    /// order; `events` — `(t, line, what, value)` with `what` one of
    /// `"spindle"` (rev/min, negative counter-clockwise, 0 stopped),
    /// `"coolant"` (1 / 0), `"tool"` (the number), `"function"` (the M
    /// code of a machine function the program calls — nothing answers it
    /// here, so it takes no time) and `"end"`; and the motion itself as
    /// `times` and `positions` (X, Y, Z per waypoint).
    ///
    /// `block` reads one block of the program — what the control runs
    /// between two machine functions (`nc_blocks`), from where the axes
    /// stand.
    #[pyo3(signature = (machine, program, start = None, block = None))]
    fn plan_nc_program<'py>(
        &self,
        py: Python<'py>,
        machine: &str,
        program: &str,
        start: Option<Vec<f64>>,
        block: Option<usize>,
    ) -> PyResult<Bound<'py, pyo3::types::PyDict>> {
        use botrail_scene::nc::NcEvent;
        let planned = self
            .hub
            .plan_nc_program(machine, program, start.as_deref(), block)
            .map_err(PyValueError::new_err)?;
        let run = planned.run;
        let d = pyo3::types::PyDict::new(py);
        d.set_item("duration", run.duration())?;
        d.set_item("cutting_time", run.cutting_time)?;
        d.set_item("rapid_time", run.rapid_time)?;
        d.set_item("pause_time", run.pause_time)?;
        d.set_item("cutting_distance", run.cutting_distance)?;
        d.set_item("rapid_distance", run.rapid_distance)?;
        d.set_item("tool_changes", run.tool_changes)?;
        d.set_item("lower", (run.lower[0], run.lower[1], run.lower[2]))?;
        d.set_item("upper", (run.upper[0], run.upper[1], run.upper[2]))?;
        let end = run.trajectory.positions.last().cloned().unwrap_or_default();
        d.set_item("end", (end[0], end[1], end[2]))?;
        d.set_item("warnings", run.warnings.clone())?;
        let spans: Vec<(f64, f64, usize)> =
            run.spans.iter().map(|s| (s.start, s.end, s.line)).collect();
        d.set_item("spans", spans)?;
        let events: Vec<(f64, usize, &str, f64)> = run
            .events
            .iter()
            .map(|e| {
                let (what, value) = match &e.event {
                    NcEvent::Spindle { rpm, clockwise } => {
                        ("spindle", if *clockwise { *rpm } else { -*rpm })
                    }
                    NcEvent::SpindleStop => ("spindle", 0.0),
                    NcEvent::Coolant(on) => ("coolant", if *on { 1.0 } else { 0.0 }),
                    NcEvent::Tool(n) => ("tool", f64::from(*n)),
                    NcEvent::Function(code) => ("function", f64::from(*code)),
                    NcEvent::End => ("end", 0.0),
                };
                (e.t, e.line, what, value)
            })
            .collect();
        d.set_item("events", events)?;
        d.set_item("times", run.trajectory.times.clone())?;
        d.set_item("positions", run.trajectory.positions.clone())?;
        Ok(d)
    }

    /// Bakes a toolpath into one continuous trajectory: seed-continuous IK
    /// along the resampled path (5-DOF axis-aligned where the spin is
    /// free), collision-checked per sample, then time-parameterized in one
    /// piece with the commanded feed as a floor — the TCP holds the feed
    /// and slows only where joint limits force it. `segment_ends` on the
    /// result marks each move's completion time. The trajectory starts at
    /// the path's first target; author the approach separately.
    ///
    /// `spin` picks how the free rotation about the tool axis is chosen:
    /// `"greedy"` (seed-continuous, milliseconds) or `"optimize"`
    /// (Descartes-style global pass over a spin grid — spends spin early
    /// to stay solvable late; seconds). `axis_tolerance` (rad) permits
    /// lead/tilt deviation from the authored axis on spin-free samples.
    #[pyo3(signature = (name, robot = None, tcp_link = None, step_pos = 0.005, step_rot = 0.05, jump_threshold = 0.5, rapid_speed = None, axis_tolerance = 0.0, spin = "greedy"))]
    #[allow(clippy::too_many_arguments)]
    fn plan_toolpath(
        &self,
        name: &str,
        robot: Option<&str>,
        tcp_link: Option<&str>,
        step_pos: f64,
        step_rot: f64,
        jump_threshold: f64,
        rapid_speed: Option<f64>,
        axis_tolerance: f64,
        spin: &str,
    ) -> PyResult<Trajectory> {
        let index = self.resolve_robot(robot)?;
        let model = self.hub.robot_model(index);
        let tcp = tcp_link
            .map(|l| resolve_link(&model, Some(l)))
            .transpose()?;
        let options = botrail_scene::toolpath::ToolpathOptions {
            step_pos,
            step_rot,
            jump_threshold,
            rapid_speed,
            axis_tolerance,
            spin: spin_mode(spin)?,
        };
        let planned = self
            .hub
            .plan_toolpath(name, index, tcp, &options)
            .map_err(PyValueError::new_err)?;
        // Per-sample linear segments carrying their interval's commanded
        // speed: script export renders the polyline as a blended
        // movep/movel chain at the feed (`to_script(blend_radius=...)`).
        let segments = planned
            .path
            .windows(2)
            .zip(planned.samples.iter().skip(1))
            .map(|(w, sample)| botrail_scene::motion::PlannedSegment {
                kind: botrail_scene::motion::SegmentKind::CartesianLine,
                waypoints: w.to_vec(),
                tcp_speed: sample.feed.or(rapid_speed),
            })
            .collect();
        Ok(Trajectory {
            inner: planned.trajectory,
            joint_names: model
                .actuated_joint_names()
                .into_iter()
                .map(str::to_string)
                .collect(),
            segment_ends: planned.move_ends,
            segments,
            limits: hub::traj_limits(&model),
            feed_report: Some(planned.feed_report),
        })
    }

    /// Attempts every sample of a toolpath and reports all failures
    /// (unreachable / IK-branch jump / collision) without aborting — the
    /// pre-teach "which points can I not reach" face diagnosis.
    #[pyo3(signature = (name, robot = None, tcp_link = None, step_pos = 0.005, step_rot = 0.05, jump_threshold = 0.5, axis_tolerance = 0.0, spin = "greedy"))]
    #[allow(clippy::too_many_arguments)]
    fn check_toolpath(
        &self,
        name: &str,
        robot: Option<&str>,
        tcp_link: Option<&str>,
        step_pos: f64,
        step_rot: f64,
        jump_threshold: f64,
        axis_tolerance: f64,
        spin: &str,
    ) -> PyResult<ToolpathReport> {
        let index = self.resolve_robot(robot)?;
        let model = self.hub.robot_model(index);
        let tcp = tcp_link
            .map(|l| resolve_link(&model, Some(l)))
            .transpose()?;
        let options = botrail_scene::toolpath::ToolpathOptions {
            step_pos,
            step_rot,
            jump_threshold,
            rapid_speed: None,
            axis_tolerance,
            spin: spin_mode(spin)?,
        };
        let report = self
            .hub
            .check_toolpath(name, index, tcp, &options)
            .map_err(PyValueError::new_err)?;
        // The check leaves its marks on the path: the studio draws them
        // over the strokes, and a clean re-check wipes them.
        self.hub
            .set_toolpath_marks(name, reach_marks(&report))
            .map_err(PyValueError::new_err)?;
        Ok(ToolpathReport { inner: report })
    }

    /// Checks a toolpath as a spray program against obstacle `target`
    /// before anything is baked: every feed sample (rapids are not
    /// spraying) looks along its spray axis — the TCP's `-Z`, against
    /// the tool axis — and reports standoff and incidence, judged against
    /// `standoff` (acceptable band, meters) and `max_incidence` (steepest
    /// acceptable angle, radians). Pure geometry: no robot is involved,
    /// so this runs before one is chosen. `at` on the issues is meters
    /// along the path.
    ///
    /// Like `check_toolpath`, the findings are drawn on the path in the
    /// studio until the next check or edit of that path.
    #[pyo3(signature = (name, target, standoff = None, max_incidence = std::f64::consts::FRAC_PI_4, max_range = None, step_pos = 0.005, step_rot = 0.05))]
    #[allow(clippy::too_many_arguments)]
    fn check_paint(
        &self,
        name: &str,
        target: &str,
        standoff: Option<(f64, f64)>,
        max_incidence: f64,
        max_range: Option<f64>,
        step_pos: f64,
        step_rot: f64,
    ) -> PyResult<PaintReport> {
        let limits = paint_limits(standoff, max_incidence, max_range)?;
        let options = botrail_scene::toolpath::ToolpathOptions {
            step_pos,
            step_rot,
            ..botrail_scene::toolpath::ToolpathOptions::default()
        };
        let report = self
            .hub
            .check_paint(name, target, &limits, &options)
            .map_err(PyValueError::new_err)?;
        self.hub
            .set_toolpath_marks(name, paint_marks(&report))
            .map_err(PyValueError::new_err)?;
        Ok(PaintReport { inner: report })
    }

    /// Clears the marks a check left on toolpath `name`.
    fn clear_toolpath_marks(&self, name: &str) -> PyResult<()> {
        self.hub
            .set_toolpath_marks(name, Vec::new())
            .map_err(PyValueError::new_err)
    }

    /// Puts a film map in the picture: the coated target's own colour
    /// gives way to `film`'s heatmap mesh, registered as a display-only
    /// obstacle named `{target}_film` (disabled for collision, cheap
    /// collider) with its micron colour key attached, so the studio draws
    /// the legend beside the viewport. Collision and planning still see
    /// the original target; everything here is presentation. Returns the
    /// obstacle name; remove it and re-show the target to undo.
    #[pyo3(signature = (film, name = None))]
    fn show_film(&self, film: PyRef<'_, FilmCoat>, name: Option<&str>) -> PyResult<String> {
        let inner = &film.inner;
        let owned = format!("{}_film", inner.target);
        let name = name.unwrap_or(&owned);
        let dir = cache_base().join("film");
        let obj_path = write_cached_obj(&dir, &inner.mesh)?;
        // Panels take light like paint does.
        let material = botrail_scene::Material::new(0.1, 0.45);
        let legend = botrail_scene::Legend {
            title: film_legend_title(inner),
            stops: film_legend_stops(inner),
        };
        let name = self
            .hub
            .show_display_mesh(
                name,
                botrail_model::Geometry::Mesh {
                    path: obj_path,
                    scale: nalgebra::Vector3::new(1.0, 1.0, 1.0),
                },
                inner.pose,
                botrail_scene::ObstacleCollider::cuboid(mesh_half_extents(&inner.mesh)),
                material,
                Some(legend),
                Some(inner.target.as_str()),
            )
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(name)
    }

    /// Where a cloth's landmarks lie before anything moves it, as
    /// `[(name, (x, y, z))]` — what `bt.cloth.landmarks` wraps. `json` is
    /// the cloth's declaration.
    fn _cloth_landmarks_json(&self, json: &str) -> PyResult<Vec<(String, [f64; 3])>> {
        let decl = cloth::PassDecl::parse(json).map_err(PyValueError::new_err)?;
        let (spec, table_top) = decl
            .spec(&self.hub.snapshot())
            .map_err(PyValueError::new_err)?;
        botrail_cloth::rest_landmarks(&spec, table_top)
            .map(|landmarks| landmarks.into_iter().collect())
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Registers a cloth and its grippers on the cell (`bt.cloth.add`):
    /// every bake from here on is followed by the cloth's simulation.
    fn _cloth_add_json(&self, json: &str) -> PyResult<()> {
        let decl = cloth::PassDecl::parse(json).map_err(PyValueError::new_err)?;
        // Names are checked now, against the cell as it stands; the
        // signals are checked against each cycle.
        decl.resolve(&self.hub.snapshot())
            .map_err(PyValueError::new_err)?;
        self.hub.add_cloth(decl);
        Ok(())
    }

    /// Unregisters a cloth (`bt.cloth.remove`); false if it was not there.
    fn _cloth_remove(&self, name: &str) -> bool {
        self.hub.remove_cloth(name)
    }

    /// Names of the registered cloths.
    fn _cloth_names(&self) -> Vec<String> {
        self.hub.cloth_names()
    }

    /// Simulates one cloth against a baked cycle and returns the timeline
    /// with its track (`bt.cloth.animate`), re-broadcast like any bake.
    fn _animate_cloth_json(
        &self,
        timeline: PyRef<'_, SequenceTimeline>,
        json: &str,
    ) -> PyResult<SequenceTimeline> {
        let decl = cloth::PassDecl::parse(json).map_err(PyValueError::new_err)?;
        let pass = decl
            .resolve(&timeline.scene)
            .map_err(PyValueError::new_err)?;
        let track = botrail_cloth::pass::animate(&timeline.scene, &timeline.inner, &pass)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let mut augmented = timeline.inner.clone();
        augmented.cloths.retain(|c| c.name != track.name);
        augmented.cloths.push(track);
        self.hub.emit_timeline(&timeline.scene, &augmented);
        Ok(SequenceTimeline {
            inner: augmented,
            scene: timeline.scene.clone(),
        })
    }

    /// Several one-way rope passes against one bake, computed side by side
    /// (ropes do not interact) and installed together. Per pass: `None`,
    /// or why it did not run.
    fn _animate_ropes_json(
        &self,
        timeline: PyRef<'_, SequenceTimeline>,
        jsons: Vec<String>,
    ) -> PyResult<(SequenceTimeline, Vec<Option<String>>)> {
        use std::sync::atomic::{AtomicUsize, Ordering};
        let passes: Vec<Result<rope::Parsed, String>> =
            jsons.iter().map(|j| rope::Decl::parse(j)).collect();
        let scene = &timeline.scene;
        let inner = &timeline.inner;
        // Static passes whose laid lines come within reach of one another
        // are solved together, so the lines keep off each other; the rest,
        // and every replay, run on their own.
        let items = rope::work_items(&passes);
        let workers = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, items.len().max(1));
        let next = AtomicUsize::new(0);
        let slots: Vec<std::sync::Mutex<Option<Result<botrail_rope::RopeTrack, String>>>> = (0
            ..passes.len())
            .map(|_| std::sync::Mutex::new(None))
            .collect();
        std::thread::scope(|s| {
            for _ in 0..workers {
                s.spawn(|| loop {
                    let w = next.fetch_add(1, Ordering::Relaxed);
                    if w >= items.len() {
                        break;
                    }
                    for (i, result) in rope::run_item(scene, inner, &passes, &items[w]) {
                        *slots[i].lock().unwrap_or_else(|e| e.into_inner()) = Some(result);
                    }
                });
            }
        });
        let mut augmented = inner.clone();
        let mut errors = Vec::with_capacity(slots.len());
        for slot in slots {
            let result = slot
                .into_inner()
                .unwrap_or_else(|e| e.into_inner())
                .unwrap_or_else(|| Err("rope pass did not run".to_string()));
            match result {
                Ok(track) => {
                    botrail_rope::track::install_track(&mut augmented, track);
                    errors.push(None);
                }
                Err(e) => errors.push(Some(e)),
            }
        }
        self.hub.emit_timeline(&timeline.scene, &augmented);
        Ok((
            SequenceTimeline {
                inner: augmented,
                scene: timeline.scene.clone(),
            },
            errors,
        ))
    }

    /// An explicit one-way rope pass against a completed bake.
    fn _animate_rope_json(
        &self,
        timeline: PyRef<'_, SequenceTimeline>,
        json: &str,
    ) -> PyResult<SequenceTimeline> {
        let parsed = rope::Decl::parse(json).map_err(PyValueError::new_err)?;
        let track =
            rope::run(&timeline.scene, &timeline.inner, &parsed).map_err(PyValueError::new_err)?;
        let mut augmented = timeline.inner.clone();
        botrail_rope::track::install_track(&mut augmented, track);
        self.hub.emit_timeline(&timeline.scene, &augmented);
        Ok(SequenceTimeline {
            inner: augmented,
            scene: timeline.scene.clone(),
        })
    }

    /// Progressive material removal for a baked cycle: re-cuts the sweep
    /// in `stages` equal time slices (default: one slice per second of
    /// cycle, capped at 240 — the display lags the tool by at most one
    /// slice, so this keeps the lag around a second). The stock is kept as
    /// tiles; at the first cut every tile is registered as a display-only
    /// obstacle (grouped under `{stock}_cut/…`, cheap AABB colliders — they
    /// never collide), and afterwards only the tiles a slice changed get a
    /// new version, so idle stretches and untouched regions cost nothing.
    /// Returns the timeline with the visibility windows injected: during
    /// playback — studio, USD export, and a replayed recording alike — the
    /// stock disappears as it is cut instead of starting pre-cut. The stock
    /// keeps colliding unchanged; everything here is presentation.
    ///
    /// The cut is computed with mesh booleans (cutrail): `chord_tolerance`
    /// (m) is the polygonization of the cutter and `max_deviation` (m) how
    /// far a sampled TCP may stray from the segment it is folded into;
    /// `tile_size` (m) defaults to 2.5 cutter diameters. `voxel_size` is
    /// deprecated and ignored.
    ///
    /// A stock the bake moves — set down by a feeder, held in a hand
    /// against a cutter that stands still (`robot` is whichever holds the
    /// cutter) — is cut where it is at each instant, and its tiles ride
    /// its own track: the stock itself goes on being what is collided and
    /// gripped, unseen, with its uncut picture standing in for it until
    /// the first cut. `window = (t0, t1)` carves that stretch of the bake
    /// alone, in `stages` slices of it. `shape` is what the carve starts
    /// from where an earlier pass has already cut the stock (a
    /// `StockCarve`, or a mesh file in the stock's own frame): it is then
    /// what stands in for the stock until the first cut.
    #[pyo3(signature = (timeline, stock, stages = None, chord_tolerance = 1e-5, max_deviation = 1e-5, tile_size = None, cutter_radius = 0.004, cutter_length = 0.03, dt = 0.01, robot = None, tcp_link = None, voxel_size = None, window = None, shape = None))]
    #[allow(clippy::too_many_arguments)]
    fn animate_carve(
        &self,
        py: Python<'_>,
        timeline: PyRef<'_, SequenceTimeline>,
        stock: &str,
        stages: Option<usize>,
        chord_tolerance: f64,
        max_deviation: f64,
        tile_size: Option<f64>,
        cutter_radius: f64,
        cutter_length: f64,
        dt: f64,
        robot: Option<&str>,
        tcp_link: Option<&str>,
        voxel_size: Option<f64>,
        window: Option<(f64, f64)>,
        shape: Option<Bound<'_, PyAny>>,
    ) -> PyResult<SequenceTimeline> {
        warn_voxel_size_deprecated(py, voxel_size)?;
        let span = window.map_or(timeline.inner.duration, |(a, b)| (b - a).max(0.0));
        let stages = stages.unwrap_or_else(|| (span.ceil() as usize).clamp(1, 240));
        let (index, _) = timeline.track_for(robot)?;
        let model = &timeline.scene.robots()[index].model;
        let tcp = match tcp_link {
            Some(l) => resolve_link(&std::sync::Arc::clone(model), Some(l))?,
            None => model.default_tcp_link(),
        };
        let options = botrail_scene::carve::CarveOptions {
            chord_tolerance,
            max_deviation,
            tile_size,
            cutter_radius,
            cutter_length,
            dt,
            window,
            start: start_shape(shape.as_ref())?,
            ..botrail_scene::carve::CarveOptions::default()
        };
        let (carve, stage_list) = botrail_scene::carve::carve_stock_staged(
            &timeline.scene,
            &timeline.inner,
            stock,
            index,
            tcp,
            &options,
            stages,
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        if stage_list.is_empty() {
            return Err(PyValueError::new_err(format!(
                "the cycle never cuts `{stock}` — nothing to animate"
            )));
        }

        // Each tile is its own chain of versions. Stage meshes go to the
        // cache as OBJ + MTL (the format the studio and the USD export read
        // face colors back from), content-addressed so re-runs reuse files.
        let dir = cache_base().join("carve");
        let material = botrail_scene::Material::new(0.75, 0.35);
        let end = timeline.inner.duration;
        let handover = stage_list
            .iter()
            .map(|s| s.time)
            .fold(f64::INFINITY, f64::min);
        let mut chains: std::collections::BTreeMap<u32, Vec<&botrail_scene::carve::CarveStage>> =
            std::collections::BTreeMap::new();
        for stage in &stage_list {
            chains.entry(stage.cell).or_default().push(stage);
        }
        let mut entries: Vec<(
            String,
            botrail_model::Geometry,
            botrail_scene::ObstacleCollider,
        )> = Vec::new();
        // (entry index, from, to) of each version's visible window.
        let mut windows: Vec<(usize, f64, f64)> = Vec::new();
        for (cell, versions) in &chains {
            for (k, stage) in versions.iter().enumerate() {
                // An empty mesh is a tile cut away entirely: the previous
                // version's window already ends here.
                if stage.mesh.indices.is_empty() {
                    continue;
                }
                let to = versions.get(k + 1).map(|next| next.time).unwrap_or(end);
                let obj_path = write_cached_obj(&dir, &stage.mesh)?;
                // A cheap stand-in collider: the stage registers disabled, so
                // VHACD on it would be pure cost.
                entries.push((
                    format!("{stock}_cut/t{cell:03}_v{k:03}"),
                    botrail_model::Geometry::Mesh {
                        path: obj_path,
                        scale: nalgebra::Vector3::new(1.0, 1.0, 1.0),
                    },
                    botrail_scene::ObstacleCollider::cuboid(mesh_half_extents(&stage.mesh)),
                ));
                windows.push((entries.len() - 1, stage.time, to));
            }
        }

        // A stock the bake moves keeps its track and goes unseen: its
        // uncut picture rides that track until the first cut, the tiles
        // from there. So does one that starts from another shape than its
        // own: that shape is the picture until the first cut.
        let riding =
            options.start.is_some() || timeline.inner.objects.iter().any(|o| o.name == stock);
        if riding {
            let geometry = match &options.start {
                Some(shape) => {
                    // As it came — or, a shape without colours, as stock.
                    let mut shown = shape.clone();
                    if shown.face_colors.len() != shown.indices.len() {
                        shown.face_colors = vec![options.stock_color; shown.indices.len()];
                    }
                    botrail_model::Geometry::Mesh {
                        path: write_cached_obj(&dir, &shown)?,
                        scale: nalgebra::Vector3::new(1.0, 1.0, 1.0),
                    }
                }
                None => timeline
                    .scene
                    .obstacles()
                    .iter()
                    .find(|o| o.name == stock)
                    .ok_or_else(|| PyValueError::new_err(format!("unknown obstacle `{stock}`")))?
                    .geometry
                    .clone(),
            };
            entries.push((
                format!("{stock}_cut/raw"),
                geometry,
                botrail_scene::ObstacleCollider::cuboid(nalgebra::Vector3::new(0.01, 0.01, 0.01)),
            ));
            windows.push((entries.len() - 1, 0.0, handover));
        }

        // Register on the live scene (one broadcast) and on the
        // timeline's snapshot — the augmented timeline's own scene must
        // hold the stages for its USD export to include them.
        let mut snapshot = timeline.scene.clone();
        for (name, geometry, collider) in &entries {
            let _ = snapshot.remove_obstacle(name);
            let final_name = snapshot.add_obstacle_with_collider(
                name,
                geometry.clone(),
                carve.pose,
                collider.clone(),
            );
            let _ = snapshot.set_obstacle_enabled(&final_name, false);
            let _ = snapshot.set_obstacle_material(&final_name, Some(material));
        }
        let names = self.hub.add_carve_stages(entries, carve.pose, material);
        let windows: Vec<botrail_scene::stages::StageWindow> = windows
            .into_iter()
            .filter(|(_, from, to)| to > from)
            .map(|(i, from, to)| botrail_scene::stages::StageWindow {
                name: names[i].clone(),
                from,
                to,
            })
            .collect();

        let augmented = if riding {
            let _ = snapshot.set_obstacle_visible(stock, false);
            self.hub
                .set_obstacle_visible(stock, false)
                .map_err(scene_err)?;
            botrail_scene::stages::staged_timeline_riding(
                &timeline.inner,
                stock,
                carve.pose,
                &windows,
            )
        } else {
            botrail_scene::stages::staged_timeline_windows(
                &timeline.inner,
                stock,
                carve.pose,
                handover,
                &windows,
            )
        };
        self.hub.emit_timeline(&snapshot, &augmented);
        Ok(SequenceTimeline {
            inner: augmented,
            scene: snapshot,
        })
    }

    /// Progressive film build-up for a baked cycle: re-walks the coat in
    /// `stages` equal time slices (default: one slice per second of
    /// cycle, capped at 60 — the display lags the gun by at most one
    /// slice), registers one display-only obstacle per changed slice
    /// (grouped under `{target}_film/…`, cheap AABB colliders — they never
    /// collide) each carrying the film's colour key, and returns the
    /// timeline with the visibility windows injected: during playback —
    /// studio, USD export, and a replayed recording alike — the target's
    /// own colour gives way to the film building up on it. Optionally
    /// writes the effective spray trigger as signal `trigger_signal`
    /// (declare it first) for a timing lane and a spray-cone effect. The
    /// target keeps colliding unchanged; everything here is presentation.
    ///
    /// Stages walk at `patch_size` — coarser than a `spray_coat` for the
    /// numbers, since a mesh per stage is what a viewer has to carry —
    /// with the same trigger rules (`applicator`, `gate`, brushes) as
    /// `spray_coat`. Coloured by *amount* by default (a build-up is about
    /// how much paint is there: the ramp — in `paint_color`, if given —
    /// runs from a light wash to the full colour at the spec's high edge,
    /// or the final maximum without one), on the target's own colour;
    /// `style="spec"` colours every stage against the band instead.
    #[pyo3(signature = (timeline, target, applicator = None, stages = None, patch_size = 0.01, dt = 0.01, gate = None, spec = None, facing = None, facing_tolerance = std::f64::consts::FRAC_PI_3, occlusion = true, robot = None, tcp_link = None, trigger_signal = None, style = "amount", paint_color = None, substrate = None))]
    #[allow(clippy::too_many_arguments)]
    fn animate_paint(
        &self,
        py: Python<'_>,
        timeline: PyRef<'_, SequenceTimeline>,
        target: &str,
        applicator: Option<Bound<'_, PyAny>>,
        stages: Option<usize>,
        patch_size: f64,
        dt: f64,
        gate: Option<String>,
        spec: Option<(f64, f64)>,
        facing: Option<[f64; 3]>,
        facing_tolerance: f64,
        occlusion: bool,
        robot: Option<&str>,
        tcp_link: Option<&str>,
        trigger_signal: Option<&str>,
        style: &str,
        paint_color: Option<[f32; 3]>,
        substrate: Option<[f32; 3]>,
    ) -> PyResult<SequenceTimeline> {
        let stages =
            stages.unwrap_or_else(|| (timeline.inner.duration.ceil() as usize).clamp(1, 60));
        let (index, _) = timeline.track_for(robot)?;
        let model = &timeline.scene.robots()[index].model;
        let tcp = match tcp_link {
            Some(l) => resolve_link(&std::sync::Arc::clone(model), Some(l))?,
            None => model.default_tcp_link(),
        };
        let gun = applicator.map(|a| applicator_from_py(py, a)).transpose()?;
        let options = botrail_scene::coat::CoatOptions {
            patch_size,
            dt,
            gate: gate.clone(),
            spec,
            max_incidence: std::f64::consts::FRAC_PI_3,
            facing: facing.map(nalgebra::Vector3::from),
            facing_tolerance,
            occlusion,
            style: film_style(style)?,
            paint_color,
            substrate,
        };
        let (film, stage_list) = botrail_scene::coat::spray_coat_staged(
            &timeline.scene,
            &timeline.inner,
            target,
            index,
            tcp,
            gun.as_ref(),
            &options,
            stages,
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        if stage_list.is_empty() {
            return Err(PyValueError::new_err(format!(
                "the cycle never sprays `{target}` — nothing to animate"
            )));
        }

        // Stage meshes go to the cache as OBJ + MTL, content-addressed.
        // Every stage carries the same colour key; the studio collapses
        // identical keys into one card.
        let dir = cache_base().join("film");
        let material = botrail_scene::Material::new(0.1, 0.45);
        let legend = botrail_scene::Legend {
            title: film_legend_title(&film),
            stops: film_legend_stops(&film),
        };
        let mut entries: Vec<(
            String,
            botrail_model::Geometry,
            botrail_scene::ObstacleCollider,
        )> = Vec::with_capacity(stage_list.len());
        let mut times = Vec::with_capacity(stage_list.len());
        for (i, stage) in stage_list.iter().enumerate() {
            let obj_path = write_cached_obj(&dir, &stage.mesh)?;
            entries.push((
                format!("{target}_film/{i:03}"),
                botrail_model::Geometry::Mesh {
                    path: obj_path,
                    scale: nalgebra::Vector3::new(1.0, 1.0, 1.0),
                },
                botrail_scene::ObstacleCollider::cuboid(mesh_half_extents(&stage.mesh)),
            ));
            times.push(stage.time);
        }

        // Register on the live scene (one broadcast) and on the
        // timeline's snapshot — the augmented timeline's own scene must
        // hold the stages for its USD export to include them.
        let mut snapshot = timeline.scene.clone();
        for (name, geometry, collider) in &entries {
            let _ = snapshot.remove_obstacle(name);
            let final_name = snapshot.add_obstacle_with_collider(
                name,
                geometry.clone(),
                film.pose,
                collider.clone(),
            );
            let _ = snapshot.set_obstacle_enabled(&final_name, false);
            let _ = snapshot.set_obstacle_material(&final_name, Some(material));
            let _ = snapshot.set_obstacle_legend(&final_name, Some(legend.clone()));
        }
        let names = self
            .hub
            .add_display_stages(entries, film.pose, material, Some(legend));

        let mut augmented = botrail_scene::carve::staged_timeline(
            &timeline.inner,
            target,
            film.pose,
            &names,
            &times,
        );
        if let Some(name) = trigger_signal {
            let track = botrail_scene::coat::trigger_track(
                &timeline.scene,
                &timeline.inner,
                index,
                gate.as_deref(),
                name,
                dt,
            )
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
            augmented.signals.retain(|s| s.name != name);
            augmented.signals.push(track);
        }
        self.hub.emit_timeline(&snapshot, &augmented);
        Ok(SequenceTimeline {
            inner: augmented,
            scene: snapshot,
        })
    }

    /// A part program run on its machine as a timeline of its own — a dry
    /// run: the axes from where they stand (or from the joint vector
    /// `start`), `riders` (obstacles clamped to the link `carrier`: the
    /// fixture, the stock) going with that link from where they stand,
    /// everything else still. What reads a bake — `machine_stock`,
    /// playback, `export_usd` — reads it. Nothing in the scene moves.
    #[pyo3(signature = (machine, program, carrier, riders = Vec::new(), start = None))]
    fn nc_dry_run(
        &self,
        machine: &str,
        program: &str,
        carrier: &str,
        riders: Vec<String>,
        start: Option<Vec<f64>>,
    ) -> PyResult<SequenceTimeline> {
        let (timeline, scene) = self
            .hub
            .nc_dry_run(machine, program, carrier, &riders, start.as_deref())
            .map_err(PyValueError::new_err)?;
        Ok(SequenceTimeline {
            inner: timeline,
            scene,
        })
    }

    /// `SequenceTimeline.machine_stock` with the picture: the stock is
    /// shown as it is cut — a display mesh of the whole stock per stage,
    /// riding the stock's own track, so it is machined on the table that
    /// carries it and leaves in the gripper as the part — and, with
    /// `show_tools`, each tool with a body stands in the spindle while it
    /// is the one in it. The stock itself goes on being what is collided
    /// and gripped, unseen; everything added is display, out of collision
    /// (`{stock}_cut/…`, `{machine}/tool/T<n>/…`). Returns the timeline
    /// with the display injected, and the same report `machine_stock`
    /// gives.
    ///
    /// `shape` and `window` as in `machine_stock`. A stock an earlier pass
    /// already shows on this timeline — its first operation, cut on
    /// another machine — goes on being shown that way until this pass
    /// first cuts it, and from there as this pass's stages: one part, cut
    /// by one machine after the other.
    #[pyo3(signature = (timeline, stock, machine, spindle_link, fixtures = Vec::new(), design = None, tolerance = 5e-5, chord_tolerance = 1e-5, max_deviation = 1e-5, tile_size = None, dt = 0.01, stage_period = 2.0, max_stages = 40, show_tools = true, shape = None, window = None))]
    #[allow(clippy::too_many_arguments)]
    fn animate_machining<'py>(
        &self,
        py: Python<'py>,
        timeline: PyRef<'_, SequenceTimeline>,
        stock: &str,
        machine: &str,
        spindle_link: &str,
        fixtures: Vec<String>,
        design: Option<PathBuf>,
        tolerance: f64,
        chord_tolerance: f64,
        max_deviation: f64,
        tile_size: Option<f64>,
        dt: f64,
        stage_period: f64,
        max_stages: usize,
        show_tools: bool,
        shape: Option<Bound<'py, PyAny>>,
        window: Option<(f64, f64)>,
    ) -> PyResult<(SequenceTimeline, Bound<'py, PyDict>)> {
        use botrail_scene::rollout::{ObjectTrack, TrackSpan};
        use botrail_scene::stages::StageWindow;
        let args = MachiningArgs {
            tolerance,
            chord_tolerance,
            max_deviation,
            tile_size,
            dt,
            stage_period,
            max_stages,
            start: start_shape(shape.as_ref())?,
            window,
        };
        let (robot, spindle, result) = run_machining(
            &timeline.scene,
            &timeline.inner,
            stock,
            machine,
            spindle_link,
            &fixtures,
            design.as_deref(),
            args,
        )?;
        let report = machining_report(py, &result)?;
        let end = timeline.inner.duration;
        let mut snapshot = timeline.scene.clone();
        let mut augmented = timeline.inner.clone();

        // The stock as it is cut: the uncut picture until the first
        // stage, then each stage until the next, the last one to the end.
        // Where an earlier pass already shows this stock — its first
        // operation, on another machine — that picture goes on until this
        // pass's first cut and gives way there: no uncut picture, and the
        // stages are numbered on from the ones it has.
        if !result.stages.is_empty() {
            let dir = cache_base().join("carve");
            let material = botrail_scene::Material::new(0.75, 0.35);
            let prefix = format!("{stock}_cut/");
            let earlier: Vec<String> = timeline
                .scene
                .obstacles()
                .iter()
                .filter(|o| o.name.starts_with(&prefix))
                .map(|o| o.name.clone())
                .collect();
            let numbered = earlier
                .iter()
                .filter(|name| name[prefix.len()..].starts_with('s'))
                .count();
            let mut frames: Vec<(String, &botrail_mesh::MeshData, f64)> = Vec::new();
            if earlier.is_empty() {
                frames.push((format!("{stock}_cut/raw"), &result.raw, 0.0));
            }
            for (k, stage) in result.stages.iter().enumerate() {
                frames.push((
                    format!("{stock}_cut/s{:03}", numbered + k),
                    &stage.mesh,
                    stage.time,
                ));
            }
            let mut entries = Vec::new();
            let mut spans: Vec<(usize, f64, f64)> = Vec::new();
            for (k, (name, mesh, from)) in frames.iter().enumerate() {
                let to = frames.get(k + 1).map_or(end, |next| next.2);
                // Cut away entirely: nothing to show for this stretch.
                if mesh.indices.is_empty() || to <= *from {
                    continue;
                }
                entries.push((
                    name.clone(),
                    botrail_model::Geometry::Mesh {
                        path: write_cached_obj(&dir, mesh)?,
                        scale: nalgebra::Vector3::new(1.0, 1.0, 1.0),
                    },
                    botrail_scene::ObstacleCollider::cuboid(mesh_half_extents(mesh)),
                ));
                spans.push((entries.len() - 1, *from, to));
            }
            let pose = result.carve.pose;
            for (name, geometry, collider) in &entries {
                let _ = snapshot.remove_obstacle(name);
                let made = snapshot.add_obstacle_with_collider(
                    name,
                    geometry.clone(),
                    pose,
                    collider.clone(),
                );
                let _ = snapshot.set_obstacle_enabled(&made, false);
                let _ = snapshot.set_obstacle_material(&made, Some(material));
            }
            let _ = snapshot.set_obstacle_visible(stock, false);
            let names = self.hub.add_carve_stages(entries, pose, material);
            self.hub
                .set_obstacle_visible(stock, false)
                .map_err(scene_err)?;
            let windows: Vec<StageWindow> = spans
                .into_iter()
                .map(|(i, from, to)| StageWindow {
                    name: names[i].clone(),
                    from,
                    to,
                })
                .collect();
            if !earlier.is_empty() {
                augmented = botrail_scene::stages::stowed_from(
                    &augmented,
                    &earlier,
                    pose,
                    result.stages[0].time,
                );
            }
            augmented =
                botrail_scene::stages::staged_timeline_riding(&augmented, stock, pose, &windows);
        }

        // The tools: each one's holder, shank and flutes as cylinders on
        // the spindle nose for as long as it is the one in the spindle.
        if show_tools {
            let control = timeline.scene.nc_machine(machine).cloned();
            let nose = timeline
                .scene
                .fk_for(robot, timeline.scene.robots()[robot].joint_positions())
                .map_err(scene_err)?[spindle];
            // Where the machine has a tool changer, a tool that is not in
            // the spindle is in its pocket: on the carousel, where the
            // spindle nose stands from it with the head at the top, the
            // shuttle in and that pocket turned to the spindle — so a tool
            // goes from the one to the other without a jump.
            let nc_err = |e: botrail_scene::nc::NcError| PyValueError::new_err(e.to_string());
            let mut pockets: Option<(botrail_scene::nc::NcChanger, usize, Vec<f64>, usize)> = None;
            if let Some(control) = &control {
                let resolved = timeline.scene.nc_changer(control).map_err(nc_err)?;
                if let (Some(changer), Some((shuttle, carousel, reach))) =
                    (&control.changer, resolved)
                {
                    let (_, index, axes) = timeline.scene.nc_axes(control).map_err(nc_err)?;
                    let model = &timeline.scene.robots()[robot].model;
                    let link = model
                        .joint_index(&changer.carousel)
                        .map(|joint| model.joints[joint].child_link)
                        .expect("the carousel's joint was resolved");
                    let mut q = timeline.scene.robots()[robot].joint_positions().to_vec();
                    q[index[2]] = axes.upper[2];
                    q[shuttle] = reach[1];
                    pockets = Some((changer.clone(), link, q, carousel));
                }
            }
            let pocket = |tool: u32| -> PyResult<Option<(usize, nalgebra::Isometry3<f64>)>> {
                let Some((changer, link, q, carousel)) = &pockets else {
                    return Ok(None);
                };
                let Some(turn) = changer.pocket_turn(tool, 0.0) else {
                    return Ok(None);
                };
                let mut q = q.clone();
                q[*carousel] = turn;
                let links = timeline.scene.fk_for(robot, &q).map_err(scene_err)?;
                Ok(Some((*link, links[*link].inverse() * links[spindle])))
            };
            let here = timeline
                .scene
                .fk_for(robot, timeline.scene.robots()[robot].joint_positions())
                .map_err(scene_err)?;
            // The tools to draw: with pockets to keep them in, every one
            // that has a body; without, the ones that stood in the spindle.
            let mut shown: Vec<u32> = Vec::new();
            if pockets.is_some() {
                if let Some(control) = &control {
                    shown.extend(
                        control
                            .tools
                            .iter()
                            .filter(|(_, tool)| tool.body.is_some())
                            .map(|(number, _)| *number),
                    );
                }
            }
            for span in &result.tools {
                if !shown.contains(&span.tool) {
                    shown.push(span.tool);
                }
            }
            for number in shown {
                let Some(body) = control
                    .as_ref()
                    .and_then(|c| c.tools.get(&number))
                    .and_then(|t| t.body.as_ref())
                else {
                    continue;
                };
                let pocket = pocket(number)?;
                // In the spindle for every stretch this tool has it; with
                // a changer, from the moment its shuttle starts back out
                // to the moment it is in again for the next change.
                let mut held: Vec<[f64; 2]> = Vec::new();
                for stretch in result.tools.iter().filter(|s| s.tool == number) {
                    let (mut from, mut to) = (stretch.from, stretch.to);
                    if pocket.is_some() {
                        let ends_at = |t: f64| {
                            result
                                .changes
                                .iter()
                                .find(move |change| (change.end - t).abs() < 1e-6)
                        };
                        if let Some(change) = ends_at(from).filter(|change| change.tool == number) {
                            from = change.handover()[1];
                        }
                        if let Some(change) = ends_at(to).filter(|change| change.tool != number) {
                            to = change.handover()[0];
                        }
                    }
                    match held.last_mut() {
                        Some(last) if from <= last[1] + 1e-9 => last[1] = to,
                        _ => held.push([from, to]),
                    }
                }
                let holder = body.holder.map_or(0.0, |h| h[1]);
                let shank = body.length - body.flute_length - holder;
                // (piece, diameter, bottom and top above the tip, colour, metalness, roughness)
                let mut pieces = vec![(
                    "cutter",
                    body.diameter,
                    0.0,
                    body.flute_length,
                    [0.80f32, 0.80, 0.82],
                    0.9,
                    0.25,
                )];
                if shank > 1e-9 {
                    pieces.push((
                        "shank",
                        body.shank_diameter.unwrap_or(body.diameter),
                        body.flute_length,
                        body.flute_length + shank,
                        [0.55, 0.56, 0.58],
                        0.9,
                        0.35,
                    ));
                }
                if let Some([diameter, _]) = body.holder {
                    pieces.push((
                        "holder",
                        diameter,
                        body.length - holder,
                        body.length,
                        [0.16, 0.17, 0.19],
                        0.8,
                        0.45,
                    ));
                }
                for (piece, diameter, low, high, color, metalness, roughness) in pieces {
                    let name = format!("{machine}/tool/T{number}/{piece}");
                    // The cylinder's middle, from the nose: the tip is
                    // `length` down the spindle's -Z.
                    let offset = nalgebra::Isometry3::translation(
                        0.0,
                        0.0,
                        -body.length + (low + high) / 2.0,
                    );
                    let geometry = botrail_model::Geometry::Cylinder {
                        radius: diameter / 2.0,
                        length: high - low,
                    };
                    let collider = botrail_scene::ObstacleCollider::cuboid(nalgebra::Vector3::new(
                        diameter / 2.0,
                        diameter / 2.0,
                        (high - low) / 2.0,
                    ));
                    let material = botrail_scene::Material::new(metalness, roughness);
                    // Where it waits: in its pocket, or — a machine drawn
                    // without a changer — out of sight at the spindle.
                    let rest = match &pocket {
                        Some((link, seat)) => here[*link] * seat * offset,
                        None => nose * offset,
                    };
                    let away = |t0: f64, t1: f64| match &pocket {
                        Some((link, seat)) => TrackSpan::Follow {
                            t0,
                            t1,
                            robot,
                            link: *link,
                            offset: seat * offset,
                        },
                        None => TrackSpan::Stowed { t0, t1, pose: rest },
                    };
                    let _ = snapshot.remove_obstacle(&name);
                    let made = snapshot.add_obstacle_with_collider(
                        &name,
                        geometry.clone(),
                        rest,
                        collider.clone(),
                    );
                    let _ = snapshot.set_obstacle_enabled(&made, false);
                    let _ = snapshot.set_obstacle_material(&made, Some(material));
                    let _ = snapshot.set_obstacle_color(&made, Some(color));
                    let live = self
                        .hub
                        .add_carve_stages(vec![(name, geometry, collider)], rest, material)
                        .remove(0);
                    self.hub
                        .set_obstacle_color(&live, Some(color))
                        .map_err(scene_err)?;
                    let mut spans = Vec::new();
                    let mut at = 0.0;
                    for [from, to] in &held {
                        if *from > at {
                            spans.push(away(at, *from));
                        }
                        spans.push(TrackSpan::Follow {
                            t0: *from,
                            t1: *to,
                            robot,
                            link: spindle,
                            offset,
                        });
                        at = *to;
                    }
                    if at < end {
                        spans.push(away(at, end));
                    }
                    augmented.objects.retain(|track| track.name != made);
                    augmented.objects.push(ObjectTrack { name: made, spans });
                }
            }
        }

        self.hub.emit_timeline(&snapshot, &augmented);
        Ok((
            SequenceTimeline {
                inner: augmented,
                scene: snapshot,
            },
            report,
        ))
    }

    /// Shows `target` as another shape from each given time on: the part
    /// as each operation leaves it, on a timeline whose cutting is not
    /// played stage by stage — the many parts of a cell beside the one
    /// that is. `stages` is a list of `(time, shape)`, times rising: from
    /// each time `target` is drawn as that shape — what a carve left (a
    /// `StockCarve`: `Machining.part`, `carve_stock`) or a mesh file in
    /// the target's own frame — until the next one, the last to the end,
    /// riding the target's own track through the cell.
    ///
    /// A stage may say a colour too, `(time, shape, (r, g, b))` — linear
    /// RGB, painted over the shape's own — and `shape` may be `None`:
    /// the target's own shape. That is a part drawn by what it is at,
    /// not what it is: a casting in the colour of its temperature
    /// (`bt.casting.show_temperature`), and `(time, None, None)` back as
    /// it is. `legend=(title, [((r, g, b), label), …])` is the key the
    /// colours are read against, drawn beside the viewport.
    ///
    /// The target itself goes on being what is collided, clamped and
    /// gripped, unseen; until the first time it is drawn as it is. The
    /// shapes are display, out of collision (`{target}_cut/…`), and take
    /// over from whatever an earlier pass already shows of the target.
    /// Returns the timeline with the display injected.
    #[pyo3(signature = (timeline, target, stages, legend = None))]
    fn show_shapes(
        &self,
        timeline: PyRef<'_, SequenceTimeline>,
        target: &str,
        stages: Vec<Bound<'_, PyAny>>,
        legend: Option<(String, Vec<LegendStopArg>)>,
    ) -> PyResult<SequenceTimeline> {
        use botrail_scene::stages::StageWindow;
        if stages.is_empty() {
            return Err(PyValueError::new_err(
                "show_shapes: give at least one (time, shape)",
            ));
        }
        // (time, shape) or (time, shape, colour); a shape of None is the target's own.
        type Stage<'py> = (f64, Bound<'py, PyAny>, Option<[f32; 3]>);
        let mut parsed: Vec<Stage<'_>> = Vec::with_capacity(stages.len());
        for stage in &stages {
            let wrong = || {
                PyTypeError::new_err(
                    "show_shapes: a stage is (time, shape) or (time, shape, (r, g, b))",
                )
            };
            let tuple = stage
                .downcast::<pyo3::types::PyTuple>()
                .map_err(|_| wrong())?;
            if tuple.len() != 2 && tuple.len() != 3 {
                return Err(wrong());
            }
            let time: f64 = tuple.get_item(0)?.extract().map_err(|_| wrong())?;
            let color = if tuple.len() == 3 && !tuple.get_item(2)?.is_none() {
                let (r, g, b): (f32, f32, f32) =
                    tuple.get_item(2)?.extract().map_err(|_| wrong())?;
                Some([r, g, b])
            } else {
                None
            };
            parsed.push((time, tuple.get_item(1)?, color));
        }
        let rising = parsed.windows(2).all(|pair| pair[1].0 > pair[0].0);
        if !rising || !parsed.iter().all(|(t, _, _)| t.is_finite() && *t >= 0.0) {
            return Err(PyValueError::new_err(
                "show_shapes: the times must be non-negative and rising",
            ));
        }
        let legend = legend.map(|(title, stops)| botrail_scene::Legend {
            title,
            stops: stops
                .into_iter()
                .map(|((r, g, b), label)| botrail_scene::LegendStop {
                    color: [r, g, b],
                    label,
                })
                .collect(),
        });
        let obstacle = timeline
            .scene
            .obstacles()
            .iter()
            .find(|o| o.name == target)
            .ok_or_else(|| PyValueError::new_err(format!("unknown obstacle `{target}`")))?;
        let pose = obstacle.pose;
        let end = timeline.inner.duration;
        let dir = cache_base().join("carve");
        let material = botrail_scene::Material::new(0.75, 0.35);
        // A colour that means something is read off a matt surface: a
        // metal's reflections would tint it.
        let painted = botrail_scene::Material::new(0.0, 0.85);
        let small =
            || botrail_scene::ObstacleCollider::cuboid(nalgebra::Vector3::new(0.01, 0.01, 0.01));
        let prefix = format!("{target}_cut/");
        let earlier: Vec<String> = timeline
            .scene
            .obstacles()
            .iter()
            .filter(|o| o.name.starts_with(&prefix))
            .map(|o| o.name.clone())
            .collect();
        let numbered = earlier
            .iter()
            .filter(|name| name[prefix.len()..].starts_with('m'))
            .count();
        let first = parsed[0].0.min(end);
        let mut entries: Vec<botrail_session::ShapeStage> = Vec::new();
        let mut spans: Vec<(usize, f64, f64)> = Vec::new();
        // Until the first shape the target is drawn as it is — where
        // nothing shows it yet.
        if earlier.is_empty() && first > 0.0 {
            entries.push(botrail_session::ShapeStage {
                name: format!("{prefix}raw"),
                geometry: obstacle.geometry.clone(),
                collider: small(),
                material,
                color: None,
            });
            spans.push((0, 0.0, first));
        }
        for (k, (from, shape, color)) in parsed.iter().enumerate() {
            let to = parsed.get(k + 1).map_or(end, |next| next.0).min(end);
            if to <= *from {
                continue;
            }
            let (geometry, collider) = if shape.is_none() {
                (obstacle.geometry.clone(), small())
            } else {
                let (path, mesh) = match shape.downcast::<StockCarve>() {
                    Ok(carve) => {
                        let mesh = carve.get().inner.mesh.clone();
                        (write_cached_obj(&dir, &mesh)?, mesh)
                    }
                    Err(_) => {
                        let path: PathBuf = shape.extract().map_err(|_| {
                            PyTypeError::new_err(
                                "show_shapes: a shape is what a carve left (a StockCarve) or a mesh file \
                                 — or None, the target's own",
                            )
                        })?;
                        let mesh = botrail_mesh::load_path(&path).map_err(|e| {
                            PyValueError::new_err(format!("shape {}: {e}", path.display()))
                        })?;
                        (path, mesh)
                    }
                };
                (
                    botrail_model::Geometry::Mesh {
                        path,
                        scale: nalgebra::Vector3::new(1.0, 1.0, 1.0),
                    },
                    botrail_scene::ObstacleCollider::cuboid(mesh_half_extents(&mesh)),
                )
            };
            entries.push(botrail_session::ShapeStage {
                name: format!("{prefix}m{:03}", numbered + k),
                geometry,
                collider,
                material: if color.is_some() { painted } else { material },
                color: *color,
            });
            spans.push((entries.len() - 1, *from, to));
        }
        let mut snapshot = timeline.scene.clone();
        for stage in &entries {
            let _ = snapshot.remove_obstacle(&stage.name);
            let made = snapshot.add_obstacle_with_collider(
                &stage.name,
                stage.geometry.clone(),
                pose,
                stage.collider.clone(),
            );
            let _ = snapshot.set_obstacle_enabled(&made, false);
            let _ = snapshot.set_obstacle_material(&made, Some(stage.material));
            if stage.color.is_some() {
                let _ = snapshot.set_obstacle_color(&made, stage.color);
            }
            let _ = snapshot.set_obstacle_legend(&made, legend.clone());
        }
        let _ = snapshot.set_obstacle_visible(target, false);
        let names = self.hub.add_shape_stages(entries, pose, legend);
        self.hub
            .set_obstacle_visible(target, false)
            .map_err(scene_err)?;
        let windows: Vec<StageWindow> = spans
            .into_iter()
            .map(|(i, from, to)| StageWindow {
                name: names[i].clone(),
                from,
                to,
            })
            .collect();
        let mut augmented = timeline.inner.clone();
        if !earlier.is_empty() {
            augmented = botrail_scene::stages::stowed_from(&augmented, &earlier, pose, first);
        }
        augmented =
            botrail_scene::stages::staged_timeline_riding(&augmented, target, pose, &windows);
        self.hub.emit_timeline(&snapshot, &augmented);
        Ok(SequenceTimeline {
            inner: augmented,
            scene: snapshot,
        })
    }

    /// Wraps a planned trajectory as a single-robot `SequenceTimeline` so
    /// the timeline consumers — studio playback, `export_usd`,
    /// `min_clearance` — accept it without authoring a sequence. Other
    /// robots hold their current pose; objects stay static. Script export
    /// is not supported on the result.
    #[pyo3(signature = (trajectory, robot = None, label = "trajectory"))]
    fn timeline_from_trajectory(
        &self,
        trajectory: PyRef<'_, Trajectory>,
        robot: Option<&str>,
        label: &str,
    ) -> PyResult<SequenceTimeline> {
        let index = self.resolve_robot(robot)?;
        let (timeline, scene) = self
            .hub
            .timeline_from_trajectory(index, &trajectory.inner, label);
        Ok(SequenceTimeline {
            inner: timeline,
            scene,
        })
    }

    /// Rolls out a sequence with the PLC scan loop against a snapshot of
    /// this scene (motions plan at their step, grasped objects ride along)
    /// and returns the baked timeline. Also broadcasts the result to
    /// connected studio clients for playback.
    ///
    /// `scenario` applies a named initial-state delta (`add_scenario`) to
    /// the snapshot first — the live scene is never touched. `None` and
    /// `"baseline"` both mean the scene as it stands.
    #[pyo3(signature = (name, dt = 0.01, max_duration = 120.0, plan_resolution = None, scenario = None, toolpath_spin = None, physics = None, policies = None))]
    #[allow(clippy::too_many_arguments)]
    fn simulate_sequence(
        &self,
        name: &str,
        dt: f64,
        max_duration: f64,
        plan_resolution: Option<f64>,
        scenario: Option<&str>,
        toolpath_spin: Option<&str>,
        physics: Option<&Bound<'_, PyAny>>,
        policies: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<SequenceTimeline> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(PyValueError::new_err(format!(
                "dt must be positive, got {dt}"
            )));
        }
        let mut options = botrail_scene::rollout::RolloutOptions {
            dt,
            max_duration,
            ..Default::default()
        };
        if let Some(resolution) = plan_resolution {
            if !(resolution.is_finite() && resolution > 0.0) {
                return Err(PyValueError::new_err(format!(
                    "plan_resolution must be positive, got {resolution}"
                )));
            }
            options.plan.resolution = resolution;
        }
        if let Some(mode) = toolpath_spin {
            options.toolpath.spin = spin_mode(mode)?;
        }
        let backend = physics_bake(&mut options, physics)?;
        let (timeline, scene) = self
            .hub
            .simulate_sequences_driven(
                &[name],
                scenario,
                &options,
                backend,
                rl::policy_drivers(policies)?,
            )
            .map_err(PyValueError::new_err)?;
        Ok(SequenceTimeline {
            inner: timeline,
            scene,
        })
    }

    /// Rolls out several sequences **concurrently** — the PLC picture of a
    /// line: one program per station plus a transfer program, each a plain
    /// serial SFC, synchronized only through signals and sensors. One scan
    /// tick advances every program in list order, so the bake stays
    /// bit-identical run to run; the result is a single timeline whose
    /// step spans carry `program/step` names.
    ///
    /// Every robot, device, and written signal must be commanded by at
    /// most one of the programs — two programs driving one resource is
    /// rejected up front, like two PLC programs writing one coil.
    /// `plan_resolution` tightens the planner's edge-validity stride (rad,
    /// joint-space L2). The default 0.05 samples a big arm's sweep every
    /// ~10 cm of TCP travel — coarse enough to step across sheet metal, so
    /// cells full of 12 mm flanges pass 0.005.
    #[pyo3(signature = (names, dt = 0.01, max_duration = 120.0, plan_resolution = None, scenario = None, toolpath_spin = None, physics = None, policies = None))]
    #[allow(clippy::too_many_arguments)]
    fn simulate_sequences(
        &self,
        names: Vec<String>,
        dt: f64,
        max_duration: f64,
        plan_resolution: Option<f64>,
        scenario: Option<&str>,
        toolpath_spin: Option<&str>,
        physics: Option<&Bound<'_, PyAny>>,
        policies: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<SequenceTimeline> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(PyValueError::new_err(format!(
                "dt must be positive, got {dt}"
            )));
        }
        let mut options = botrail_scene::rollout::RolloutOptions {
            dt,
            max_duration,
            ..Default::default()
        };
        if let Some(resolution) = plan_resolution {
            if !(resolution.is_finite() && resolution > 0.0) {
                return Err(PyValueError::new_err(format!(
                    "plan_resolution must be positive, got {resolution}"
                )));
            }
            options.plan.resolution = resolution;
        }
        if let Some(mode) = toolpath_spin {
            options.toolpath.spin = spin_mode(mode)?;
        }
        let backend = physics_bake(&mut options, physics)?;
        let refs: Vec<&str> = names.iter().map(String::as_str).collect();
        let (timeline, scene) = self
            .hub
            .simulate_sequences_driven(
                &refs,
                scenario,
                &options,
                backend,
                rl::policy_drivers(policies)?,
            )
            .map_err(PyValueError::new_err)?;
        Ok(SequenceTimeline {
            inner: timeline,
            scene,
        })
    }

    /// Moves a camera: its `position` and `quaternion` (xyzw) in its
    /// mount frame (the world for a fixture, the link for a wrist
    /// camera) — a domain-randomisation hook for the picture channels.
    #[pyo3(signature = (name, position, quaternion = None))]
    fn set_camera_pose(
        &self,
        name: &str,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
    ) -> PyResult<()> {
        let mut camera = self
            .hub
            .snapshot()
            .cameras()
            .iter()
            .find(|c| c.name == name)
            .cloned()
            .ok_or_else(|| PyValueError::new_err(format!("unknown camera `{name}`")))?;
        let rotation = match quaternion {
            Some(q) => pose_from(position, Some(q)).rotation,
            None => camera.pose.rotation,
        };
        camera.pose = nalgebra::Isometry3::from_parts(
            nalgebra::Translation3::new(position[0], position[1], position[2]),
            rotation,
        );
        self.hub.upsert_camera(camera).map_err(scene_err)
    }

    /// The segmentation id of every body a depth picture can show, by
    /// name (obstacles as is, links as `robot/link`); background is 0.
    fn _segmentation_ids(&self) -> Vec<(String, i32)> {
        botrail_scene::raster::segmentation_ids(&self.hub.snapshot())
    }

    /// Widths per channel of a `botrail.rl` observation spec (JSON)
    /// resolved against this scene — what sizes the observation space
    /// before any rollout is opened (a LiDAR channel's width is the
    /// scanner's thinned beam count, known only to the scene).
    fn _observation_dims(&self, spec: &str) -> PyResult<Vec<usize>> {
        let snapshot = self.hub.snapshot();
        botrail_scene::rl::ObsSpec::from_json(spec, &snapshot)
            .map(|s| s.dims())
            .map_err(PyValueError::new_err)
    }

    /// Opens the cell as the **plant** of the controllers that run the
    /// programs on `external_hosts` (design-virtual-commissioning.md VC1):
    /// those programs are not scanned — their controllers write the host's
    /// inputs with `apply()` and read its outputs with `outputs()`, over
    /// the exchange `exchange(host)` — while every other program, the
    /// devices, sensors and physics run as in the batch bake. The rollout
    /// stands at `t = 0` with the world built and the sensors read; the
    /// first `tick()` is the first scan at `t = 0`, each later one a scan
    /// period on. Every input written is recorded (`input_log()`), so the
    /// same stream replays the same timeline.
    ///
    /// `loopback=True` keeps the external programs scanned by botrail,
    /// through the exchange — the reference that must equal the bake.
    /// `cycle=True` starts a program the plant scans over when it ends
    /// (the PLCopen `jumpStep`) — what a cycling controller outside
    /// needs from the machine programs inside.
    /// Without it, a host that is a robot's own controller is refused (the
    /// plant cannot move a robot whose program it does not run), and so is
    /// a program that commands a magazine (no coil; declare it an output).
    /// `bt.vc.Session` drives this loop.
    /// `joints=[robot, …]` names robots whose joints a controller outside
    /// streams in (`bt.vc.ursim`): the plant mirrors the stream
    /// (`command`) and takes the controller's word for the robot's idle
    /// (`report_idle`), so the robot's own controller may be the external
    /// host running the robot's program.
    #[pyo3(signature = (sequences, external_hosts, *, loopback = false, cycle = false, dt = 0.01, max_duration = 120.0, plan_resolution = None, scenario = None, physics = None, joints = None))]
    #[allow(clippy::too_many_arguments)]
    fn open_plant(
        &self,
        sequences: &Bound<'_, PyAny>,
        external_hosts: Vec<String>,
        loopback: bool,
        cycle: bool,
        dt: f64,
        max_duration: f64,
        plan_resolution: Option<f64>,
        scenario: Option<&str>,
        physics: Option<&Bound<'_, PyAny>>,
        joints: Option<Vec<String>>,
    ) -> PyResult<LiveRollout> {
        let names: Vec<String> = if let Ok(one) = sequences.extract::<String>() {
            vec![one]
        } else {
            sequences.extract::<Vec<String>>().map_err(|_| {
                PyValueError::new_err("sequences must be a sequence name or a list of names")
            })?
        };
        if !(dt.is_finite() && dt > 0.0) {
            return Err(PyValueError::new_err(format!(
                "dt must be positive, got {dt}"
            )));
        }
        let mut options = botrail_scene::rollout::RolloutOptions {
            dt,
            max_duration,
            ..Default::default()
        };
        if let Some(resolution) = plan_resolution {
            if !(resolution.is_finite() && resolution > 0.0) {
                return Err(PyValueError::new_err(format!(
                    "plan_resolution must be positive, got {resolution}"
                )));
            }
            options.plan.resolution = resolution;
        }
        let backend = physics_bake(&mut options, physics)?;
        let scenario = scenario
            .filter(|s| *s != botrail_scene::seq::BASELINE_SCENARIO)
            .map(str::to_string);
        let mut snapshot = self.hub.snapshot();
        if let Some(name) = &scenario {
            snapshot
                .apply_scenario(name)
                .map_err(|e| PyValueError::new_err(e.to_string()))?;
        }
        let refs: Vec<&str> = names.iter().map(String::as_str).collect();
        let hosts: Vec<&str> = external_hosts.iter().map(String::as_str).collect();
        let joints = joints.unwrap_or_default();
        let streamed: Vec<&str> = joints.iter().map(String::as_str).collect();
        let live = snapshot
            .open_plant(&refs, &options, backend, &hosts, loopback, cycle, &streamed)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(LiveRollout {
            inner: Some(live),
            scene: snapshot,
            hub: self.hub.clone(),
            label: format!(
                "{} (plant of {})",
                refs.join(" + "),
                external_hosts.join(", ")
            ),
            scenario,
            spec: None,
        })
    }

    /// Opens the rollout `simulate_sequences` would bake, stopped at
    /// `t = 0` with every program in its first step, for Python to
    /// advance one scan tick at a time (design-rl.md R0). Between ticks
    /// the `LiveRollout` reads the world — joints, link and object poses,
    /// object velocities, signals, this tick's contacts — and drives a
    /// robot's joints toward a rate-limited target; the PLC programs,
    /// devices, sensors and physics run exactly as in the batch bake.
    /// `sequences` is one name or a list. `finish()` yields the ordinary
    /// timeline (and broadcasts it to connected studios).
    #[pyo3(signature = (sequences, dt = 0.01, max_duration = 120.0, plan_resolution = None, scenario = None, toolpath_spin = None, physics = None))]
    #[allow(clippy::too_many_arguments)]
    fn open_rollout(
        &self,
        sequences: &Bound<'_, PyAny>,
        dt: f64,
        max_duration: f64,
        plan_resolution: Option<f64>,
        scenario: Option<&str>,
        toolpath_spin: Option<&str>,
        physics: Option<&Bound<'_, PyAny>>,
    ) -> PyResult<LiveRollout> {
        let names: Vec<String> = if let Ok(one) = sequences.extract::<String>() {
            vec![one]
        } else {
            sequences.extract::<Vec<String>>().map_err(|_| {
                PyValueError::new_err("sequences must be a sequence name or a list of names")
            })?
        };
        if !(dt.is_finite() && dt > 0.0) {
            return Err(PyValueError::new_err(format!(
                "dt must be positive, got {dt}"
            )));
        }
        let mut options = botrail_scene::rollout::RolloutOptions {
            dt,
            max_duration,
            ..Default::default()
        };
        if let Some(resolution) = plan_resolution {
            if !(resolution.is_finite() && resolution > 0.0) {
                return Err(PyValueError::new_err(format!(
                    "plan_resolution must be positive, got {resolution}"
                )));
            }
            options.plan.resolution = resolution;
        }
        if let Some(mode) = toolpath_spin {
            options.toolpath.spin = spin_mode(mode)?;
        }
        let backend = physics_bake(&mut options, physics)?;
        let scenario = scenario
            .filter(|s| *s != botrail_scene::seq::BASELINE_SCENARIO)
            .map(str::to_string);
        let mut snapshot = self.hub.snapshot();
        if let Some(name) = &scenario {
            snapshot
                .apply_scenario(name)
                .map_err(|e| PyValueError::new_err(e.to_string()))?;
        }
        let refs: Vec<&str> = names.iter().map(String::as_str).collect();
        // No program at all: the world under physics, ticked from outside
        // until `max_duration` — what the studio's live physics stream is,
        // and what a hand on a body (`drag`) needs a world for.
        let live = if refs.is_empty() {
            if backend.is_none() {
                return Err(PyValueError::new_err(
                    "a rollout with no program needs physics (physics=True or a bt.Physics)",
                ));
            }
            snapshot
                .open_physics_rollout(max_duration, &options, backend)
                .map_err(|e| PyValueError::new_err(e.to_string()))?
        } else {
            snapshot
                .open_rollout(&refs, &options, backend)
                .map_err(|e| PyValueError::new_err(e.to_string()))?
        };
        Ok(LiveRollout {
            inner: Some(live),
            scene: snapshot,
            hub: self.hub.clone(),
            label: if refs.is_empty() {
                "physics".to_string()
            } else {
                refs.join(" + ")
            },
            scenario,
            spec: None,
        })
    }

    /// Defines (or replaces) a scenario — a named initial-state delta the
    /// `simulate_*` calls can run under. Deltas only: `signals` overrides
    /// declared internal-signal initial values, `obstacles` maps names to
    /// a position or a `(position, quaternion)` pair, `joints` maps robot
    /// instances to start configurations, and `faults` pins inputs for
    /// the whole run — `bt.io.stuck("part_at_pick", False)` ignores the
    /// sensor's geometry (or a program's `set` on an internal signal),
    /// `bt.io.open("part_at_pick")` is a broken wire (input level low, so
    /// the value follows the binding's `invert`). `"baseline"` is the
    /// reserved name of the unmodified scene. Everything is validated when
    /// the scenario is *applied* (at simulate), so deltas may name things
    /// authored later.
    #[pyo3(signature = (name, signals = None, obstacles = None, joints = None, faults = None))]
    fn add_scenario(
        &self,
        name: &str,
        signals: Option<&Bound<'_, PyDict>>,
        obstacles: Option<&Bound<'_, PyDict>>,
        joints: Option<&Bound<'_, PyDict>>,
        faults: Option<Vec<Bound<'_, PyAny>>>,
    ) -> PyResult<()> {
        let mut scenario = botrail_scene::seq::Scenario {
            name: name.to_string(),
            signals: Vec::new(),
            obstacles: Vec::new(),
            joints: Vec::new(),
            faults: Vec::new(),
        };
        for fault in faults.unwrap_or_default() {
            scenario.faults.push(parse_fault(&fault)?);
        }
        if let Some(signals) = signals {
            for (key, value) in signals.iter() {
                scenario
                    .signals
                    .push((key.extract::<String>()?, value.extract::<bool>()?));
            }
        }
        if let Some(obstacles) = obstacles {
            for (key, value) in obstacles.iter() {
                let pose: ScenarioPose = value.extract()?;
                scenario
                    .obstacles
                    .push((key.extract::<String>()?, pose.into_iso()));
            }
        }
        if let Some(joints) = joints {
            for (key, value) in joints.iter() {
                scenario
                    .joints
                    .push((key.extract::<String>()?, value.extract::<Vec<f64>>()?));
            }
        }
        self.hub.add_scenario(scenario).map_err(scene_err)
    }

    fn remove_scenario(&self, name: &str) -> PyResult<()> {
        self.hub.remove_scenario(name).map_err(scene_err)
    }

    /// Defined scenario names, in authoring order (`baseline` — the
    /// unmodified scene — is implicit and never listed).
    #[getter]
    fn scenario_names(&self) -> Vec<String> {
        self.hub.scenario_names()
    }

    /// Rolls the same sequences under a set of scenarios — the cell's
    /// test-case matrix in one call. `scenarios=None` runs `baseline`
    /// plus every defined scenario. A scenario that fails (bad delta,
    /// plan failure, timeout) is *collected* into the result's `errors`
    /// rather than aborting the sweep — finding the failing scenario is
    /// the point. Each run is deterministic, so coverage and cycle times
    /// off the result are CI-assertable numbers.
    #[pyo3(signature = (names, scenarios = None, dt = 0.01, max_duration = 120.0,
        plan_resolution = None))]
    fn simulate_scenarios(
        &self,
        py: Python<'_>,
        names: Vec<String>,
        scenarios: Option<Vec<String>>,
        dt: f64,
        max_duration: f64,
        plan_resolution: Option<f64>,
    ) -> PyResult<ScenarioRuns> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(PyValueError::new_err(format!(
                "dt must be positive, got {dt}"
            )));
        }
        let mut options = botrail_scene::rollout::RolloutOptions {
            dt,
            max_duration,
            ..Default::default()
        };
        if let Some(resolution) = plan_resolution {
            if !(resolution.is_finite() && resolution > 0.0) {
                return Err(PyValueError::new_err(format!(
                    "plan_resolution must be positive, got {resolution}"
                )));
            }
            options.plan.resolution = resolution;
        }
        let set: Vec<String> = match scenarios {
            Some(list) => {
                for (i, name) in list.iter().enumerate() {
                    if list[..i].contains(name) {
                        return Err(PyValueError::new_err(format!(
                            "scenario `{name}` is listed twice"
                        )));
                    }
                }
                list
            }
            None => std::iter::once(botrail_scene::seq::BASELINE_SCENARIO.to_string())
                .chain(self.hub.scenario_names())
                .collect(),
        };
        let refs: Vec<&str> = names.iter().map(String::as_str).collect();
        let mut runs = Vec::new();
        let mut errors = Vec::new();
        for scenario in &set {
            match self.hub.simulate_sequences(&refs, Some(scenario), &options) {
                Ok((timeline, scene)) => runs.push((
                    scenario.clone(),
                    Py::new(
                        py,
                        SequenceTimeline {
                            inner: timeline,
                            scene,
                        },
                    )?,
                )),
                Err(e) => errors.push((scenario.clone(), e)),
            }
        }
        Ok(ScenarioRuns {
            runs,
            failures: errors,
            scene: self.hub.authored_snapshot(),
        })
    }

    /// Makes `timeline` the session's latest bake again — what a studio
    /// opened afterwards replays and downloads — after later bakes (a
    /// scenario matrix, a sweep) have taken its place. The timeline
    /// carries its own scene snapshot, so nothing is re-baked; connected
    /// studios receive it as a `sequence_result`.
    fn show_timeline(&self, timeline: PyRef<'_, SequenceTimeline>) {
        self.hub.publish_timeline(
            &timeline.scene,
            &timeline.inner,
            &botrail_session::bake_label(&timeline.inner.sequences),
        );
    }

    /// Colliding pairs at the current configuration, as
    /// `((kind, name), (kind, name))` tuples with kind `"link"`/`"obstacle"`.
    fn check_collisions(&self) -> Vec<((String, String), (String, String))> {
        self.hub.collision_pairs()
    }

    fn in_collision(&self) -> bool {
        !self.hub.collision_pairs().is_empty()
    }

    /// Minimum robot-obstacle distance (0 when colliding); `None` without
    /// obstacles. `to=[...]` measures against only those obstacles — each
    /// a name or a group it sits in (`"guard"` for every `guard/...`); a
    /// name that matches nothing raises.
    #[pyo3(signature = (*, to = None))]
    fn min_obstacle_distance(&self, to: Option<Vec<String>>) -> PyResult<Option<f64>> {
        match to {
            None => Ok(self.hub.min_obstacle_distance()),
            Some(to) => self
                .hub
                .min_obstacle_distance_to(&to)
                .map_err(PyValueError::new_err),
        }
    }

    /// Link shapes skipped for collision checking (e.g. meshes, until the
    /// mesh I/O crate lands).
    #[getter]
    fn collision_warnings(&self) -> Vec<String> {
        self.hub.collision_warnings()
    }

    /// Plans a collision-free, time-parameterized trajectory from the
    /// current configuration to `goal` (joint positions in DOF order).
    /// With `broadcast=True` (default) the result is also pushed to
    /// connected studio clients for preview playback.
    /// `group` names the arm to plan: only its joints are searched, every
    /// other joint holds. `goal` may then be given in the group's own joint
    /// order. A robot with one group needs no `group`.
    #[pyo3(signature = (goal, max_iters = 10_000, seed = None, broadcast = true, robot = None, group = None))]
    fn plan(
        &self,
        goal: Vec<f64>,
        max_iters: usize,
        seed: Option<u64>,
        broadcast: bool,
        robot: Option<&str>,
        group: Option<&str>,
    ) -> PyResult<Trajectory> {
        let index = self.resolve_robot(robot)?;
        let model = self.hub.robot_model(index);
        let (group, _) = resolve_group_link(&model, group, None)?;
        // A goal in the group's own joint order fills in around the
        // current configuration.
        let goal = match group.and_then(|g| model.groups().into_iter().nth(g)) {
            Some(g) if goal.len() == g.joints.len() && goal.len() != model.dof() => {
                let mut full = self.hub.joint_positions_for(index);
                for (k, &qi) in g.joints.iter().enumerate() {
                    full[qi] = goal[k];
                }
                full
            }
            _ => goal,
        };
        let mut options = botrail_plan::PlanOptions {
            max_iters,
            ..botrail_plan::PlanOptions::default()
        };
        if let Some(seed) = seed {
            options.seed = seed;
        }
        let result = if broadcast {
            self.hub
                .plan_and_broadcast_for(index, group, &goal, &options)
        } else {
            self.hub.plan_to_for(index, group, &goal, &options)
        };
        let (traj, path, _) = result.map_err(PyValueError::new_err)?;
        let model = self.hub.robot_model(index);
        Ok(Trajectory {
            inner: traj,
            segment_ends: Vec::new(),
            segments: vec![botrail_scene::motion::PlannedSegment {
                kind: botrail_scene::motion::SegmentKind::Joint,
                waypoints: path,
                tcp_speed: None,
            }],
            joint_names: model
                .actuated_joint_names()
                .into_iter()
                .map(str::to_string)
                .collect(),
            limits: hub::traj_limits(&model),
            feed_report: None,
        })
    }

    /// Appends a waypoint segment to `motion` (created when missing).
    /// `goal=None` captures the current configuration. Constraints:
    /// `orientation_cone=(axis_local, axis_world, angle_rad)` keeps the tool
    /// axis inside a cone; `position_box=(min, max)` keeps the TCP inside a
    /// world-aligned box. Both apply along the whole segment.
    /// `group` names the arm a new motion drives (an existing motion keeps
    /// its arm): only that arm's joints move, and goal components outside
    /// it are ignored. Omitted, the robot's sole group — or every joint of
    /// a robot with several.
    #[pyo3(signature = (motion, goal = None, kind = "joint", orientation_cone = None, position_box = None, robot = None, group = None))]
    #[allow(clippy::too_many_arguments)]
    fn add_segment(
        &self,
        motion: &str,
        goal: Option<Vec<f64>>,
        kind: &str,
        orientation_cone: Option<([f64; 3], [f64; 3], f64)>,
        position_box: Option<([f64; 3], [f64; 3])>,
        robot: Option<&str>,
        group: Option<&str>,
    ) -> PyResult<()> {
        let index = self.resolve_robot(robot)?;
        let kind = match kind {
            "joint" => botrail_scene::motion::SegmentKind::Joint,
            "cartesian_line" => botrail_scene::motion::SegmentKind::CartesianLine,
            other => {
                return Err(PyValueError::new_err(format!(
                    "kind must be \"joint\" or \"cartesian_line\", got {other:?}"
                )))
            }
        };
        let mut constraints = Vec::new();
        if let Some((axis_local, axis_world, angle)) = orientation_cone {
            constraints.push(botrail_scene::motion::Constraint::OrientationCone {
                axis_local: nalgebra::Vector3::new(axis_local[0], axis_local[1], axis_local[2]),
                axis_world: nalgebra::Vector3::new(axis_world[0], axis_world[1], axis_world[2]),
                angle,
            });
        }
        if let Some((min, max)) = position_box {
            constraints.push(botrail_scene::motion::Constraint::PositionBox {
                min: nalgebra::Vector3::new(min[0], min[1], min[2]),
                max: nalgebra::Vector3::new(max[0], max[1], max[2]),
            });
        }
        let segment = botrail_scene::motion::Segment {
            kind,
            goal_positions: goal.unwrap_or_else(|| self.hub.joint_positions_for(index)),
            constraints,
        };
        self.hub
            .add_segment_for(index, group, motion, segment)
            .map_err(PyValueError::new_err)
    }

    fn remove_segment(&self, motion: &str, index: usize) -> PyResult<()> {
        self.hub
            .remove_segment(motion, index)
            .map_err(PyValueError::new_err)
    }

    fn clear_motion(&self, motion: &str) -> PyResult<()> {
        self.hub.clear_motion(motion).map_err(PyValueError::new_err)
    }

    /// Removes the motion itself, name and all (`clear_motion` leaves an
    /// empty motion listed — and in the project and the hand-over set). A
    /// sequence that starts it stops validating (`unknown motion`) until a
    /// motion of that name is authored again.
    fn remove_motion(&self, motion: &str) -> PyResult<()> {
        self.hub
            .remove_motion(motion)
            .map_err(PyValueError::new_err)
    }

    #[getter]
    fn motion_names(&self) -> Vec<String> {
        self.hub.motion_names()
    }

    /// Segments of a motion as `(kind, goal_positions)` tuples.
    fn motion_segments(&self, name: &str) -> Vec<(String, Vec<f64>)> {
        self.hub.motion_segments(name)
    }

    /// Plans every segment of `motion` from the current configuration into
    /// one trajectory (rest-to-rest at segment boundaries). With
    /// `broadcast=True` the result is pushed to connected studios.
    #[pyo3(signature = (motion, seed = None, broadcast = true))]
    fn plan_motion(
        &self,
        motion: &str,
        seed: Option<u64>,
        broadcast: bool,
    ) -> PyResult<Trajectory> {
        let mut options = botrail_plan::PlanOptions::default();
        if let Some(seed) = seed {
            options.seed = seed;
        }
        let planned = if broadcast {
            self.hub
                .plan_motion_and_broadcast(motion, &options)
                .map(|(planned, _)| planned)
        } else {
            self.hub.plan_motion_snapshot(motion, &options)
        }
        .map_err(PyValueError::new_err)?;
        let owner = self.hub.motion_owner(motion).unwrap_or(0);
        let model = self.hub.robot_model(owner);
        Ok(Trajectory {
            inner: planned.trajectory,
            segment_ends: planned.segment_ends,
            segments: planned.segments,
            joint_names: model
                .actuated_joint_names()
                .into_iter()
                .map(str::to_string)
                .collect(),
            limits: hub::traj_limits(&model),
            feed_report: None,
        })
    }

    /// Saves the whole cell — robots (URDF embedded, USD by reference),
    /// joint state, obstacles, frames, motions, sequences, signals,
    /// sensors, and devices — as a `.botrail` project file. Plain JSON
    /// when everything is self-contained; a zip archive (`project.json` +
    /// `assets/`) when mesh files are referenced, so the file stays
    /// portable across machines.
    fn save_project(&self, py: Python<'_>, path: PathBuf) -> PyResult<()> {
        let io_err = |e: std::io::Error| PyIOError::new_err(format!("{}: {e}", path.display()));
        let mut project = self.hub.project();

        // Collect referenced assets and rewrite their urls to bundled names.
        let mut assets: Vec<(String, PathBuf)> = Vec::new();

        // Keep each source's relative layer/texture tree and visit composites
        // recursively. Equal sources share one package within the project.
        let mut stages = std::collections::HashMap::<String, String>::new();
        let mut bundle = |source: &mut String| -> PyResult<()> {
            if let Some(dest) = stages.get(source) {
                *source = dest.clone();
                return Ok(());
            }
            let pack = botrail_usd::stage_package(std::path::Path::new(source))
                .map_err(|e| PyValueError::new_err(e.to_string()))?;
            let dir = format!("assets/usd_{}", stages.len());
            for file in &pack.files {
                let rel = file
                    .strip_prefix(&pack.root)
                    .unwrap()
                    .to_string_lossy()
                    .replace('\\', "/");
                assets.push((format!("{dir}/{rel}"), file.clone()));
            }
            let rel = pack
                .stage
                .strip_prefix(&pack.root)
                .unwrap()
                .to_string_lossy()
                .replace('\\', "/");
            let dest = format!("{dir}/{rel}");
            stages.insert(source.clone(), dest.clone());
            *source = dest;
            Ok(())
        };
        for obstacle in &mut project.obstacles {
            if let Some(visual) = &mut obstacle.visual_asset {
                bundle(&mut visual.url)?;
            }
        }
        for robot in &mut project.robots {
            robot.source.visit_usd_paths_mut(&mut bundle)?;
        }

        // Both obstacle meshes and URDF sources need their OBJ sidecars and
        // relative texture trees. Equal sources share one package in the zip.
        let mut meshes = std::collections::HashMap::<String, String>::new();
        let mut bundle_mesh = |source: &str| -> Result<String, String> {
            if let Some(dest) = meshes.get(source) {
                return Ok(dest.clone());
            }
            let pack = || -> PyResult<(PathBuf, PathBuf, Vec<PathBuf>)> {
                py.import("botrail.catalog")?
                    .call_method1("_mesh_package", (source,))?
                    .extract()
            };
            let (root, mesh, files) = pack().map_err(|e| e.to_string())?;
            let dir = format!("assets/mesh_{}", meshes.len());
            let relative = |p: &std::path::Path| {
                p.strip_prefix(&root)
                    .unwrap()
                    .to_string_lossy()
                    .replace('\\', "/")
            };
            let dest = format!("{dir}/{}", relative(&mesh));
            for file in files {
                assets.push((format!("{dir}/{}", relative(&file)), file));
            }
            meshes.insert(source.to_string(), dest.clone());
            Ok(dest)
        };
        for obstacle in &mut project.obstacles {
            if let botrail_scene::wire::GeometryMsg::Mesh { url, .. } = &mut obstacle.geometry {
                *url = bundle_mesh(url).map_err(PyValueError::new_err)?;
            }
        }
        for robot in &mut project.robots {
            robot
                .source
                .visit_urdf_paths_mut(&mut bundle_mesh)
                .map_err(PyValueError::new_err)?;
        }

        if assets.is_empty() {
            return std::fs::write(&path, project.to_json()).map_err(io_err);
        }

        use std::io::Write as _;
        let file = std::fs::File::create(&path).map_err(io_err)?;
        let mut archive = zip::ZipWriter::new(file);
        let options = zip::write::SimpleFileOptions::default();
        let zip_err =
            |e: zip::result::ZipError| PyIOError::new_err(format!("{}: {e}", path.display()));
        archive
            .start_file("project.json", options)
            .map_err(zip_err)?;
        archive
            .write_all(project.to_json().as_bytes())
            .map_err(io_err)?;
        for (name, source) in assets {
            let bytes = std::fs::read(&source)
                .map_err(|e| PyIOError::new_err(format!("{}: {e}", source.display())))?;
            archive.start_file(name, options).map_err(zip_err)?;
            archive.write_all(&bytes).map_err(io_err)?;
        }
        archive.finish().map_err(zip_err)?;
        Ok(())
    }

    /// Loads a `.botrail` project file into a fresh scene (robots
    /// included). URDF robots rebuild from the embedded XML; USD robots
    /// re-import from the referenced stage path.
    #[staticmethod]
    fn load_project(path: PathBuf) -> PyResult<Self> {
        let bytes = std::fs::read(&path)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))?;
        let project = read_project(&bytes)
            .map_err(|e| PyValueError::new_err(format!("{}: {e}", path.display())))?;
        let import_usd = |path: &str, articulation_root: &str| {
            botrail_usd::import_robot(
                std::path::Path::new(path),
                &botrail_usd::RobotImportOptions {
                    articulation_root: Some(articulation_root.to_string()),
                    ..Default::default()
                },
            )
            .map(|imported| imported.model)
            .map_err(|e| e.to_string())
        };
        let mut models = Vec::with_capacity(project.robots.len());
        for robot_msg in &project.robots {
            let mut model =
                botrail_scene::project::model_from_source(&robot_msg.source, &import_usd)
                    .map_err(|e| PyValueError::new_err(e.to_string()))?;
            botrail_scene::project::apply_declared_groups(&mut model, robot_msg)
                .map_err(|e| PyValueError::new_err(e.to_string()))?;
            models.push(Arc::new(model));
        }
        let mut scene = botrail_scene::Scene::empty();
        for model in models {
            scene.add_robot(model, None, nalgebra::Isometry3::identity());
        }
        // apply_project restores instance names, bases, and joints.
        scene
            .apply_project(&project)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let robot = scene.robots().first().map(|sr| Robot {
            inner: sr.model.clone(),
        });
        Ok(Scene {
            hub: SceneHub::new(scene),
            robot,
        })
    }

    /// Generates a Python script that rebuilds this scene with the botrail
    /// API (same content as the studio's "Export Python").
    /// `embed_catalog=True` uses captured catalog sources without Hub access.
    /// Mesh/USD paths must exist; load a portable project first to extract them.
    #[pyo3(signature = (*, embed_catalog = false))]
    fn generate_python(&self, embed_catalog: bool) -> String {
        if embed_catalog {
            self.hub.with_scene(|scene| {
                botrail_scene::project::generate_python_embedded(&scene.to_project())
            })
        } else {
            self.hub.python_code()
        }
    }

    /// IK to the given pose, then plan to the found configuration. `group`
    /// names the arm (its tip is the default `link`, and only its joints
    /// move); a `link` alone names the arm it hangs off.
    #[pyo3(signature = (position, quaternion = None, link = None, max_iters = 10_000, seed = None, broadcast = true, robot = None, group = None))]
    #[allow(clippy::too_many_arguments)]
    fn plan_to_pose(
        &self,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
        link: Option<&str>,
        max_iters: usize,
        seed: Option<u64>,
        broadcast: bool,
        robot: Option<&str>,
        group: Option<&str>,
    ) -> PyResult<Trajectory> {
        let index = self.resolve_robot(robot)?;
        let model = self.hub.robot_model(index);
        let (group, link_index) = resolve_group_link(&model, group, link)?;
        let (target, mode) = ik_target(position, quaternion);
        // The target is world-frame; re-express it in the robot base frame
        // for the base-frame solver.
        let target = self.hub.robot_base_isometry_for(index).inverse() * target;
        let seed_q = self.hub.joint_positions_for(index);
        let options = botrail_kin::IkOptions {
            mode,
            joint_mask: group_joint_mask(&model, group),
            ..botrail_kin::IkOptions::default()
        };
        let ik = botrail_kin::solve_ik(&model, link_index, &target, &seed_q, &options)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        if !ik.converged {
            return Err(PyValueError::new_err(format!(
                "IK did not converge (pos_error={:.4}, rot_error={:.4})",
                ik.pos_error, ik.rot_error
            )));
        }
        let group_name = group
            .and_then(|g| model.groups().into_iter().nth(g))
            .map(|g| g.name);
        self.plan(
            ik.q,
            max_iters,
            seed,
            broadcast,
            robot,
            group_name.as_deref(),
        )
    }

    /// Solves IK toward the given pose (seeded from the current
    /// configuration), applies the best-effort result to the scene, and
    /// pushes it to connected studio clients. `quaternion=None` matches
    /// position only; `link` defaults to the TCP link.
    /// `group` names the arm (its tip is the default `link`; only its
    /// joints move); a `link` alone names the arm it hangs off.
    /// `centering` is how strongly a redundant arm's free joints are drawn
    /// toward mid-range once the pose is met (default 0.1): `0` leaves them
    /// where the current configuration has them, so the answer lands next
    /// to it — teaching a pose from a near one.
    #[pyo3(signature = (position, quaternion = None, link = None, max_iters = 100, robot = None, group = None, centering = None))]
    #[allow(clippy::too_many_arguments)]
    fn set_tcp_target(
        &self,
        position: [f64; 3],
        quaternion: Option<[f64; 4]>,
        link: Option<&str>,
        max_iters: usize,
        robot: Option<&str>,
        group: Option<&str>,
        centering: Option<f64>,
    ) -> PyResult<IkResult> {
        let index = self.resolve_robot(robot)?;
        let model = self.hub.robot_model(index);
        let (group, link_index) = resolve_group_link(&model, group, link)?;
        let group_name = group
            .and_then(|g| model.groups().into_iter().nth(g))
            .map(|g| g.name);
        let link_name = model.links[link_index].name.clone();
        let pose = botrail_scene::wire::PoseMsg {
            position,
            quaternion: quaternion.unwrap_or([0.0, 0.0, 0.0, 1.0]),
        };
        let mode = match quaternion {
            Some(_) => botrail_kin::IkMode::Pose,
            None => botrail_kin::IkMode::Position,
        };
        let defaults = botrail_kin::IkOptions::default();
        let options = botrail_kin::IkOptions {
            mode,
            max_iters,
            null_space_gain: centering_gain(centering, defaults.null_space_gain)?,
            ..defaults
        };
        let result = self
            .hub
            .set_tcp_target_for(index, &link_name, &pose, &options, group_name.as_deref())
            .map_err(PyValueError::new_err)?;
        Ok(IkResult { inner: result })
    }

    fn __repr__(&self) -> String {
        let names = self.hub.robot_names();
        match names.as_slice() {
            [single] => format!("Scene(robot='{single}')"),
            names => format!("Scene(robots={names:?})"),
        }
    }
}

/// The IK's null-space centering gain from a `centering=` argument.
fn centering_gain(centering: Option<f64>, default: f64) -> PyResult<f64> {
    match centering {
        None => Ok(default),
        Some(g) if g.is_finite() && g >= 0.0 => Ok(g),
        Some(g) => Err(PyValueError::new_err(format!(
            "centering must be a non-negative number, got {g}"
        ))),
    }
}

/// Parses project bytes: a zip archive (`project.json` + `assets/`, with
/// assets extracted to the cache and urls rewritten) or plain JSON.
fn read_project(bytes: &[u8]) -> Result<botrail_scene::project::ProjectFile, String> {
    use std::io::Read as _;
    if !bytes.starts_with(b"PK\x03\x04") {
        let json = std::str::from_utf8(bytes).map_err(|e| e.to_string())?;
        return botrail_scene::project::ProjectFile::from_json(json).map_err(|e| e.to_string());
    }

    let mut archive =
        zip::ZipArchive::new(std::io::Cursor::new(bytes)).map_err(|e| e.to_string())?;
    let mut json = String::new();
    archive
        .by_name("project.json")
        .map_err(|e| format!("project.json: {e}"))?
        .read_to_string(&mut json)
        .map_err(|e| e.to_string())?;
    let mut project =
        botrail_scene::project::ProjectFile::from_json(&json).map_err(|e| e.to_string())?;

    // Extract bundled assets to a content-addressed cache directory.
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    std::hash::Hash::hash(bytes, &mut hasher);
    let dir = cache_base()
        .join("projects")
        .join(format!("{:016x}", std::hash::Hasher::finish(&hasher)));
    let names: Vec<String> = archive
        .file_names()
        .filter(|n| n.starts_with("assets/") || n.starts_with("robot/") || n.starts_with("robot_"))
        .map(str::to_string)
        .collect();
    for name in &names {
        let target = dir.join(name);
        if target.exists() {
            continue;
        }
        if let Some(parent) = target.parent() {
            std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
        let mut data = Vec::new();
        archive
            .by_name(name)
            .map_err(|e| e.to_string())?
            .read_to_end(&mut data)
            .map_err(|e| e.to_string())?;
        std::fs::write(&target, data).map_err(|e| e.to_string())?;
    }

    // Point mesh urls and bundled robot stages at the extracted copies.
    for o in &mut project.obstacles {
        if let botrail_scene::wire::GeometryMsg::Mesh { url, .. } = &mut o.geometry {
            if url.starts_with("assets/") {
                *url = dir.join(&*url).display().to_string();
            }
        }
    }
    for obstacle in &mut project.obstacles {
        if let Some(visual) = &mut obstacle.visual_asset {
            if visual.url.starts_with("assets/") {
                visual.url = dir.join(&visual.url).display().to_string();
            }
        }
    }
    for robot in &mut project.robots {
        robot.source.visit_urdf_paths_mut(&mut |path| {
            Ok(if path.starts_with("assets/") {
                dir.join(path).display().to_string()
            } else {
                path.to_string()
            })
        })?;
        robot
            .source
            .visit_usd_paths_mut(&mut |path: &mut String| -> Result<(), String> {
                if path.starts_with("robot/")
                    || path.starts_with("robot_")
                    || path.starts_with("assets/")
                {
                    *path = dir.join(&*path).display().to_string();
                }
                Ok(())
            })?;
    }

    Ok(project)
}

/// `$BOTRAIL_CACHE_DIR`, else `~/.cache/botrail`, else the system temp dir.
/// `voxel_size` survived the move from the voxel carve to cutrail as an
/// ignored keyword: passing it warns once, so scripts keep running.
fn warn_voxel_size_deprecated(py: Python<'_>, voxel_size: Option<f64>) -> PyResult<()> {
    if voxel_size.is_some() {
        PyErr::warn(
            py,
            &py.get_type::<pyo3::exceptions::PyDeprecationWarning>(),
            c"voxel_size is ignored: the stock is carved with mesh booleans (cutrail); use chord_tolerance",
            2,
        )?;
    }
    Ok(())
}

fn cache_base() -> PathBuf {
    std::env::var_os("BOTRAIL_CACHE_DIR")
        .map(PathBuf::from)
        .or_else(|| {
            std::env::var_os("HOME").map(|home| PathBuf::from(home).join(".cache").join("botrail"))
        })
        .unwrap_or_else(|| std::env::temp_dir().join("botrail-cache"))
}

/// Writes `mesh` as OBJ + MTL into `dir` under a content-addressed name
/// (FNV-1a over the vertex/index bytes: stable across runs and Rust
/// versions, which is all a cache name needs), reusing an existing file.
/// OBJ + MTL because that is the one format the studio and the USD
/// export both read face colors back from. Returns the OBJ path.
fn write_cached_obj(dir: &Path, mesh: &botrail_mesh::MeshData) -> PyResult<PathBuf> {
    std::fs::create_dir_all(dir).map_err(|e| PyIOError::new_err(e.to_string()))?;
    let hash = {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        let mut eat = |bytes: &[u8]| {
            for b in bytes {
                h ^= *b as u64;
                h = h.wrapping_mul(0x1000_0000_01b3);
            }
        };
        for v in &mesh.vertices {
            for c in v {
                eat(&c.to_le_bytes());
            }
        }
        for t in &mesh.indices {
            for c in t {
                eat(&c.to_le_bytes());
            }
        }
        for c in &mesh.face_colors {
            for ch in c {
                eat(&ch.to_le_bytes());
            }
        }
        h
    };
    let obj_path = dir.join(format!("{hash:016x}.obj"));
    let mtl_name = format!("{hash:016x}.mtl");
    if !obj_path.exists() {
        let (obj, mtl) = botrail_mesh::to_obj_with_mtl(mesh, &mtl_name);
        std::fs::write(&obj_path, obj).map_err(|e| PyIOError::new_err(e.to_string()))?;
        std::fs::write(dir.join(&mtl_name), mtl).map_err(|e| PyIOError::new_err(e.to_string()))?;
    }
    Ok(obj_path)
}

/// Half extents of a mesh's local AABB — a stand-in collider for
/// display-only obstacles that never collide.
fn mesh_half_extents(mesh: &botrail_mesh::MeshData) -> nalgebra::Vector3<f64> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in &mesh.vertices {
        for a in 0..3 {
            lo[a] = lo[a].min(v[a]);
            hi[a] = hi[a].max(v[a]);
        }
    }
    nalgebra::Vector3::new(
        ((hi[0] - lo[0]) / 2.0).max(1e-6),
        ((hi[1] - lo[1]) / 2.0).max(1e-6),
        ((hi[2] - lo[2]) / 2.0).max(1e-6),
    )
}

/// The legend's title: what the map is coloured by.
fn film_legend_title(film: &botrail_scene::coat::FilmCoat) -> String {
    match film.palette.style {
        botrail_scene::coat::FilmStyle::Spec => "film vs spec [um]".to_string(),
        _ => "film [um]".to_string(),
    }
}

/// The colour key of a film map, as `Legend` stops.
fn film_legend_stops(film: &botrail_scene::coat::FilmCoat) -> Vec<botrail_scene::LegendStop> {
    botrail_scene::coat::film_legend(film)
        .into_iter()
        .map(|(color, label)| botrail_scene::LegendStop { color, label })
        .collect()
}

/// A planned, time-parameterized joint trajectory.
#[pyclass(frozen, module = "botrail._core")]
struct Trajectory {
    inner: botrail_traj::JointTrajectory,
    joint_names: Vec<String>,
    /// Time at which each motion segment ends (empty for single plans).
    segment_ends: Vec<f64>,
    /// Per-segment sparse planned paths (single plans hold one segment).
    segments: Vec<botrail_scene::motion::PlannedSegment>,
    /// Joint limits the trajectory was timed with (drive script speeds).
    limits: botrail_traj::Limits,
    /// Feed adherence of a toolpath bake (`None` for ordinary plans).
    feed_report: Option<botrail_scene::toolpath::FeedReport>,
}

impl Trajectory {
    /// Renders the sparse planned path as a vendor robot script.
    #[allow(clippy::too_many_arguments)]
    fn render_script(
        &self,
        dialect: &str,
        name: &str,
        speed_scale: f64,
        blend_radius: f64,
        tcp_speed: f64,
        tcp_accel: f64,
        move_to_start: bool,
    ) -> PyResult<String> {
        let backend = botrail_export::backend(dialect).ok_or_else(|| {
            PyValueError::new_err(format!(
                "unknown dialect {dialect:?} (available: {})",
                botrail_export::DIALECTS.join(", ")
            ))
        })?;
        let segments: Vec<botrail_export::PathSegment> = self
            .segments
            .iter()
            .map(|s| botrail_export::PathSegment {
                kind: match s.kind {
                    botrail_scene::motion::SegmentKind::Joint => botrail_export::PathKind::Joint,
                    botrail_scene::motion::SegmentKind::CartesianLine => {
                        botrail_export::PathKind::Linear
                    }
                },
                tcp_speed: s.tcp_speed,
                waypoints: s.waypoints.clone(),
            })
            .collect();
        let options = botrail_export::ProgramOptions {
            speed_scale,
            blend_radius,
            tcp_speed,
            tcp_accel,
            move_to_start,
            io_registers: false,
        };
        let program = botrail_export::build_program(
            name,
            &self.joint_names,
            &segments,
            &self.limits.velocity,
            &self.limits.acceleration,
            &options,
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        backend
            .emit(&program)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }
}

#[pymethods]
impl Trajectory {
    #[getter]
    fn joint_names(&self) -> Vec<String> {
        self.joint_names.clone()
    }

    /// Time at which each motion segment ends (empty for single plans).
    #[getter]
    fn segment_ends(&self) -> Vec<f64> {
        self.segment_ends.clone()
    }

    /// Feed adherence of a toolpath bake (`None` for ordinary plans).
    #[getter]
    fn feed_report(&self) -> Option<FeedReport> {
        self.feed_report.as_ref().map(|r| FeedReport {
            inner: r.clone(),
            joint_names: self.joint_names.clone(),
        })
    }

    /// Sparse planned path per segment, as `(kind, waypoints)` tuples with
    /// `kind` in `{"joint", "cartesian_line"}`. For joint segments these
    /// are the shortcut waypoints, for cartesian segments the IK follow
    /// points; both endpoints are included. This is the input for script
    /// exporters (one move command per waypoint), unlike `positions`,
    /// which is densified for time parameterization.
    #[getter]
    fn segments(&self) -> Vec<(String, Vec<Vec<f64>>)> {
        self.segments
            .iter()
            .map(|s| {
                let kind = match s.kind {
                    botrail_scene::motion::SegmentKind::Joint => "joint",
                    botrail_scene::motion::SegmentKind::CartesianLine => "cartesian_line",
                };
                (kind.to_string(), s.waypoints.clone())
            })
            .collect()
    }

    #[getter]
    fn times(&self) -> Vec<f64> {
        self.inner.times.clone()
    }

    #[getter]
    fn positions(&self) -> Vec<Vec<f64>> {
        self.inner.positions.clone()
    }

    #[getter]
    fn velocities(&self) -> Vec<Vec<f64>> {
        self.inner.velocities.clone()
    }

    #[getter]
    fn duration(&self) -> f64 {
        self.inner.duration()
    }

    /// Joint positions at time `t` (cubic Hermite, clamped to the span).
    fn sample(&self, t: f64) -> Vec<f64> {
        self.inner.sample(t)
    }

    /// Writes `{joint_names, times, positions, velocities}` as JSON.
    fn export_json(&self, path: PathBuf) -> PyResult<()> {
        let payload = serde_json::json!({
            "joint_names": self.joint_names,
            "times": self.inner.times,
            "positions": self.inner.positions,
            "velocities": self.inner.velocities,
        });
        std::fs::write(&path, serde_json::to_string_pretty(&payload).expect("json"))
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    /// Writes a CSV with header `t,<joint...>`. With `dt` the trajectory is
    /// resampled uniformly; otherwise the internal waypoints are written.
    #[pyo3(signature = (path, dt = None))]
    fn export_csv(&self, path: PathBuf, dt: Option<f64>) -> PyResult<()> {
        let (times, positions) = match dt {
            Some(dt) if dt > 0.0 => self.inner.resample(dt),
            Some(_) => return Err(PyValueError::new_err("dt must be positive")),
            None => (self.inner.times.clone(), self.inner.positions.clone()),
        };
        let mut out = String::new();
        out.push('t');
        for name in &self.joint_names {
            out.push(',');
            out.push_str(name);
        }
        out.push('\n');
        for (t, q) in times.iter().zip(&positions) {
            out.push_str(&format!("{t:.6}"));
            for v in q {
                out.push_str(&format!(",{v:.6}"));
            }
            out.push('\n');
        }
        std::fs::write(&path, out)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    /// Renders the planned motion as a vendor robot script and returns it
    /// as a string. The script replays the sparse planned waypoints as
    /// vendor move commands (`segments`); time parameterization is left to
    /// the robot controller. Speeds derive from the joint limits scaled by
    /// `speed_scale`; `blend_radius` (m) rounds intermediate waypoints
    /// (keep 0 unless verified on the controller — overlapping blends
    /// abort some controllers); linear-move speed is `tcp_speed` (m/s).
    /// With `move_to_start` the program begins with a joint move to the
    /// first waypoint. Currently supported dialects: "urscript".
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (dialect = "urscript", name = "botrail_program", speed_scale = 1.0,
                        blend_radius = 0.0, tcp_speed = 0.25, tcp_accel = 1.2,
                        move_to_start = true))]
    fn to_script(
        &self,
        dialect: &str,
        name: &str,
        speed_scale: f64,
        blend_radius: f64,
        tcp_speed: f64,
        tcp_accel: f64,
        move_to_start: bool,
    ) -> PyResult<String> {
        self.render_script(
            dialect,
            name,
            speed_scale,
            blend_radius,
            tcp_speed,
            tcp_accel,
            move_to_start,
        )
    }

    /// Writes `to_script` output to `path`. The program name defaults to
    /// the file stem (e.g. `pick.script` → `def pick():`).
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (path, dialect = "urscript", name = None, speed_scale = 1.0,
                        blend_radius = 0.0, tcp_speed = 0.25, tcp_accel = 1.2,
                        move_to_start = true))]
    fn export_script(
        &self,
        path: PathBuf,
        dialect: &str,
        name: Option<&str>,
        speed_scale: f64,
        blend_radius: f64,
        tcp_speed: f64,
        tcp_accel: f64,
        move_to_start: bool,
    ) -> PyResult<()> {
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let script = self.render_script(
            dialect,
            name.unwrap_or(&stem),
            speed_scale,
            blend_radius,
            tcp_speed,
            tcp_accel,
            move_to_start,
        )?;
        std::fs::write(&path, script)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    fn __repr__(&self) -> String {
        format!(
            "Trajectory(duration={:.3}s, waypoints={}, dof={})",
            self.inner.duration(),
            self.inner.times.len(),
            self.inner.dof()
        )
    }
}

/// Handle to a running studio server. Dropping it (or calling `stop`)
/// shuts the server down.
#[pyclass(module = "botrail._core")]
struct StudioServer {
    url: String,
    shutdown: Option<tokio::sync::oneshot::Sender<()>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

#[pymethods]
impl StudioServer {
    #[getter]
    fn url(&self) -> String {
        self.url.clone()
    }

    fn stop(&mut self) {
        if let Some(tx) = self.shutdown.take() {
            let _ = tx.send(());
        }
        if let Some(handle) = self.thread.take() {
            let _ = handle.join();
        }
    }

    fn __repr__(&self) -> String {
        format!("StudioServer(url='{}')", self.url)
    }
}

impl Drop for StudioServer {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Starts the studio server on a background thread and returns immediately.
/// `port = 0` picks a free port. `physics` is what the studio's physics
/// toggle bakes under: `None`/`True` the whole cell (`bt.Physics(world=True)`),
/// a `bt.Physics(...)` exactly that, `False` no physics on this host.
#[pyfunction]
#[pyo3(signature = (scene, studio_dir, host = "127.0.0.1", port = 0, physics = None))]
fn serve_studio(
    scene: &Scene,
    studio_dir: PathBuf,
    host: &str,
    port: u16,
    physics: Option<&Bound<'_, PyAny>>,
) -> PyResult<StudioServer> {
    let studio_physics = match physics {
        None => Some(botrail_scene::rollout::PhysicsOptions::world()),
        Some(v) => {
            if let Ok(on) = v.extract::<bool>() {
                on.then(botrail_scene::rollout::PhysicsOptions::world)
            } else if let Ok(p) = v.extract::<PyRef<'_, Physics>>() {
                Some(p.options())
            } else {
                return Err(PyValueError::new_err(
                    "physics must be a bool or bt.Physics(...)",
                ));
            }
        }
    };
    scene.hub.set_studio_physics(studio_physics);
    let listener = std::net::TcpListener::bind((host, port))
        .map_err(|e| PyIOError::new_err(format!("failed to bind {host}:{port}: {e}")))?;
    listener
        .set_nonblocking(true)
        .map_err(|e| PyIOError::new_err(e.to_string()))?;
    let addr = listener
        .local_addr()
        .map_err(|e| PyIOError::new_err(e.to_string()))?;

    let hub = scene.hub.clone();
    let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel::<()>();
    let thread = std::thread::Builder::new()
        .name("botrail-studio".to_string())
        .spawn(move || {
            let runtime = tokio::runtime::Builder::new_multi_thread()
                .worker_threads(2)
                .enable_all()
                .build()
                .expect("failed to build tokio runtime");
            runtime.block_on(async move {
                let listener = tokio::net::TcpListener::from_std(listener)
                    .expect("listener is already bound and non-blocking");
                let app = server::router(hub, studio_dir);
                let serve = axum::serve(listener, app).with_graceful_shutdown(async {
                    let _ = shutdown_rx.await;
                });
                if let Err(e) = serve.await {
                    eprintln!("botrail: studio server error: {e}");
                }
            });
        })
        .map_err(|e| PyIOError::new_err(e.to_string()))?;

    let display_host = if host == "0.0.0.0" { "127.0.0.1" } else { host };
    Ok(StudioServer {
        url: format!("http://{display_host}:{}", addr.port()),
        shutdown: Some(shutdown_tx),
        thread: Some(thread),
    })
}

/// The picture geometry a Python caller names.
fn render_geometry(name: &str) -> PyResult<botrail_scene::raster::RenderGeometry> {
    match name {
        "visual" => Ok(botrail_scene::raster::RenderGeometry::Visual),
        "collision" => Ok(botrail_scene::raster::RenderGeometry::Collision),
        other => Err(PyValueError::new_err(format!(
            "geometry must be \"visual\" or \"collision\", got {other:?}"
        ))),
    }
}

/// A rendered picture: `(depth (h, w) f32, ids (h, w) i32)`.
type Picture<'py> = (
    Bound<'py, numpy::PyArray2<f32>>,
    Bound<'py, numpy::PyArray2<i32>>,
);

/// A rollout advanced from Python one scan tick at a time — what
/// `Scene.open_rollout` returns. Between ticks, read the world and drive
/// a robot; `finish()` closes it into a `SequenceTimeline`.
#[pyclass(module = "botrail._core")]
struct LiveRollout {
    /// `None` once finished.
    inner: Option<botrail_scene::rollout::LiveRollout>,
    /// The pre-rollout snapshot the timeline is baked against.
    scene: botrail_scene::Scene,
    hub: Arc<SceneHub>,
    label: String,
    scenario: Option<String>,
    /// The channel list `observe()` packs, once `set_observation` bound one.
    spec: Option<botrail_scene::rl::ObsSpec>,
}

fn pose_arrays(pose: &nalgebra::Isometry3<f64>) -> hub::PoseArrays {
    let t = pose.translation;
    let q = pose.rotation.coords;
    ([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
}

impl LiveRollout {
    fn live(&self) -> PyResult<&botrail_scene::rollout::LiveRollout> {
        self.inner
            .as_ref()
            .ok_or_else(|| PyValueError::new_err("this rollout is finished"))
    }

    fn live_mut(&mut self) -> PyResult<&mut botrail_scene::rollout::LiveRollout> {
        self.inner
            .as_mut()
            .ok_or_else(|| PyValueError::new_err("this rollout is finished"))
    }

    /// Resolves `robot=` against the snapshot: `None` is the sole robot.
    fn robot(&self, robot: Option<&str>) -> PyResult<usize> {
        let robots = self.scene.robots();
        let names = || {
            robots
                .iter()
                .map(|r| format!("{:?}", r.name))
                .collect::<Vec<_>>()
                .join(", ")
        };
        match robot {
            Some(name) => self.scene.robot_index(name).ok_or_else(|| {
                PyValueError::new_err(format!("unknown robot `{name}` (have: {})", names()))
            }),
            None => match robots.len() {
                0 => Err(PyValueError::new_err("the scene has no robot")),
                1 => Ok(0),
                _ => Err(PyValueError::new_err(format!(
                    "the scene has several robots ({}); pass robot=",
                    names()
                ))),
            },
        }
    }

    fn link_pose_of(&self, robot: usize, link: usize) -> PyResult<hub::PoseArrays> {
        let poses = self
            .live()?
            .link_poses(robot)
            .ok_or_else(|| PyValueError::new_err("unknown robot"))?;
        Ok(pose_arrays(&poses[link]))
    }
}

#[pymethods]
impl LiveRollout {
    /// The rollout clock (seconds): ticks × dt.
    #[getter]
    fn t(&self) -> PyResult<f64> {
        Ok(self.live()?.t())
    }

    /// The scan period (seconds).
    #[getter]
    fn dt(&self) -> PyResult<f64> {
        Ok(self.live()?.dt())
    }

    /// Whether every program has run to its end. Ticking on is allowed:
    /// the world keeps advancing with no program left to react.
    #[getter]
    fn finished(&self) -> PyResult<bool> {
        Ok(self.live()?.finished())
    }

    /// Advances `n` scan ticks (PLC scan: outputs, world and physics,
    /// inputs, transitions) and returns the clock. The bake's own errors
    /// — a timeout past `max_duration`, a robot-vs-robot collision, a
    /// failed plan — raise `ValueError` as they would fail a batch bake.
    #[pyo3(signature = (n = 1))]
    fn tick(&mut self, n: usize) -> PyResult<f64> {
        let live = self.live_mut()?;
        for _ in 0..n {
            live.tick()
                .map_err(|e| PyValueError::new_err(e.to_string()))?;
        }
        Ok(live.t())
    }

    /// Hands a robot's joints — one arm's (`group`) or all of them — to
    /// Python: from now on `command()` sets their target and every tick
    /// moves them toward it by at most each joint's velocity limit (the
    /// model's, capped by `max_velocity` in rad/s or m/s when given).
    /// Refused while a motion or ramp drives any of those joints.
    #[pyo3(signature = (robot = None, group = None, max_velocity = None))]
    fn drive(
        &mut self,
        robot: Option<&str>,
        group: Option<&str>,
        max_velocity: Option<f64>,
    ) -> PyResult<()> {
        let r = self.robot(robot)?;
        let group = match group {
            Some(name) => Some(
                self.scene.robots()[r]
                    .model
                    .group_index(name)
                    .ok_or_else(|| PyValueError::new_err(format!("unknown group `{name}`")))?,
            ),
            None => None,
        };
        self.live_mut()?
            .drive(r, group, max_velocity)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Releases every drive on the robot; its joints stay where the
    /// driver left them.
    #[pyo3(signature = (robot = None))]
    fn undrive(&mut self, robot: Option<&str>) -> PyResult<()> {
        let r = self.robot(robot)?;
        self.live_mut()?.undrive(r);
        Ok(())
    }

    /// Sets the drive's joint target (full configuration; only the driven
    /// joints are read, each clamped to its position limits). The target
    /// holds across ticks until the next command.
    #[pyo3(signature = (q, robot = None))]
    fn command(&mut self, q: Vec<f64>, robot: Option<&str>) -> PyResult<()> {
        let r = self.robot(robot)?;
        self.live_mut()?
            .command(r, &q)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// What a streamed robot's controller says about itself — idle (no
    /// program running) or busy. The plant's `done` contact for the robot
    /// and every `robot_done` wait on it read this word; the mirror drive
    /// itself never ends (`open_plant(joints=[...])`).
    #[pyo3(signature = (robot = None, idle = true))]
    fn report_idle(&mut self, robot: Option<&str>, idle: bool) -> PyResult<()> {
        let r = self.robot(robot)?;
        self.live_mut()?
            .report_idle(r, idle)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// The robots whose joints a controller streams in.
    #[getter]
    fn streamed(&self) -> PyResult<Vec<String>> {
        let names: Vec<String> = self.scene.robots().iter().map(|r| r.name.clone()).collect();
        Ok(self
            .live()?
            .streamed_robots()
            .into_iter()
            .filter_map(|r| names.get(r).cloned())
            .collect())
    }

    /// A hand on a body — the mouse pick of a physics viewer: holds
    /// `name` (an obstacle, or a robot link as `"robot/link"`) at `point`
    /// in its own frame and pulls it toward `target` in the world with a
    /// critically damped spring, every tick until `release` (or until the
    /// next `drag` moves the hand). Any obstacle of a rigid unit — a
    /// tote's wall, a tray's insert — holds the whole unit at that point.
    /// Returns whether the body is the engine's to move: a bolted mirror
    /// or a part a program holds is not.
    #[pyo3(signature = (name, point, target))]
    fn drag(
        &mut self,
        name: &str,
        point: (f64, f64, f64),
        target: (f64, f64, f64),
    ) -> PyResult<bool> {
        self.live_mut()?
            .drag(
                name,
                nalgebra::Vector3::new(point.0, point.1, point.2),
                nalgebra::Vector3::new(target.0, target.1, target.2),
            )
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Lets go of whatever `drag` held.
    fn release(&mut self) -> PyResult<()> {
        self.live_mut()?.release();
        Ok(())
    }

    /// Puts driven joints of a dynamic robot under raw torques: `(joint
    /// index, torque)` pairs, N·m (N for a prismatic joint). Each joint's
    /// servo is off until a position `command` (or `undrive`) takes it
    /// back. With `gravity_compensation` the model's gravity torque
    /// (`gravity_torques`) is added on top every tick, capped at the
    /// joint's force limit — a torque interface whose firmware
    /// compensates. Refused unless the robot was declared dynamic
    /// (`Scene.set_robot_physics`) and the rollout runs physics — the
    /// `botrail.rl.Torque` control's path.
    #[pyo3(signature = (torques, robot = None, gravity_compensation = false))]
    fn command_torque(
        &mut self,
        torques: Vec<(usize, f64)>,
        robot: Option<&str>,
        gravity_compensation: bool,
    ) -> PyResult<()> {
        let r = self.robot(robot)?;
        self.live_mut()?
            .command_torque(r, &torques, gravity_compensation)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// The torque each joint needs to hold a dynamic robot still against
    /// gravity as the world stands: the simulated link masses about each
    /// joint axis, N·m (N for a prismatic joint), one value per joint.
    /// What a controller adds as gravity compensation; grasped parts are
    /// not the robot's mass and are not included. Refused for a robot
    /// that is not dynamic in this rollout.
    #[pyo3(signature = (robot = None))]
    fn gravity_torques(&self, robot: Option<&str>) -> PyResult<Vec<f64>> {
        let r = self.robot(robot)?;
        self.live()?.gravity_torques(r).ok_or_else(|| {
            PyValueError::new_err(
                "gravity torques need a dynamic robot (Scene.set_robot_physics) under physics",
            )
        })
    }

    /// Whether the robot runs as a dynamic body in this rollout.
    #[pyo3(signature = (robot = None))]
    fn is_dynamic(&self, robot: Option<&str>) -> PyResult<bool> {
        let r = self.robot(robot)?;
        Ok(self.live()?.view().is_dynamic(r).unwrap_or(false))
    }

    /// Joint positions after the last tick: the command for a kinematic
    /// robot, the physical state read back from the engine for a dynamic
    /// one.
    #[pyo3(signature = (robot = None))]
    fn joint_positions(&self, robot: Option<&str>) -> PyResult<Vec<f64>> {
        let r = self.robot(robot)?;
        Ok(self
            .live()?
            .joint_positions(r)
            .map(<[f64]>::to_vec)
            .unwrap_or_default())
    }

    /// Joint velocities over the last tick, `(q - q_prev) / dt`.
    #[pyo3(signature = (robot = None))]
    fn joint_velocities(&self, robot: Option<&str>) -> PyResult<Vec<f64>> {
        let r = self.robot(robot)?;
        Ok(self.live()?.joint_velocities(r).unwrap_or_default())
    }

    /// World pose `(position, quaternion xyzw)` of a link after the last
    /// tick.
    #[pyo3(signature = (link, robot = None))]
    fn link_pose(&self, link: &str, robot: Option<&str>) -> PyResult<hub::PoseArrays> {
        let r = self.robot(robot)?;
        let index = self.scene.robots()[r]
            .model
            .link_index(link)
            .ok_or_else(|| PyValueError::new_err(format!("unknown link `{link}`")))?;
        self.link_pose_of(r, index)
    }

    /// World pose of the robot's TCP link after the last tick.
    #[pyo3(signature = (robot = None))]
    fn tcp_pose(&self, robot: Option<&str>) -> PyResult<hub::PoseArrays> {
        let r = self.robot(robot)?;
        let tcp = self.scene.robots()[r].model.default_tcp_link();
        self.link_pose_of(r, tcp)
    }

    /// World pose of an obstacle after the last tick (a physics-dynamic
    /// body where the engine put it).
    fn object_pose(&self, name: &str) -> PyResult<hub::PoseArrays> {
        self.live()?
            .obstacle_pose(name)
            .map(|p| pose_arrays(&p))
            .ok_or_else(|| PyValueError::new_err(format!("unknown obstacle `{name}`")))
    }

    /// World-frame `(linear, angular)` velocity of a physics-dynamic
    /// obstacle, the engine's. Other obstacles have no engine velocity:
    /// difference their poses across ticks instead.
    fn object_velocity(&self, name: &str) -> PyResult<([f64; 3], [f64; 3])> {
        let v = self.live()?.obstacle_velocity(name).ok_or_else(|| {
            PyValueError::new_err(format!(
                "`{name}` is not a physics-dynamic obstacle of this rollout"
            ))
        })?;
        Ok((
            [v.linear.x, v.linear.y, v.linear.z],
            [v.angular.x, v.angular.y, v.angular.z],
        ))
    }

    /// Current level of a signal lane (an internal signal, a sensor, a
    /// device's running state).
    fn signal(&self, name: &str) -> PyResult<bool> {
        self.live()?
            .signal(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown signal `{name}`")))
    }

    /// A word lane's current value (`feed.encoder`, `reader.id`).
    fn word(&self, name: &str) -> PyResult<f64> {
        self.live()?
            .word(name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown word lane `{name}`")))
    }

    /// The body pairs in contact after the last tick, `(a, b, peak
    /// force N)` — physics rollouts only, empty otherwise. Links are
    /// named `robot/link`.
    fn contacts(&self) -> PyResult<Vec<(String, String, f64)>> {
        Ok(self
            .live()?
            .contacts()
            .iter()
            .map(|c| (c.a.clone(), c.b.clone(), c.force))
            .collect())
    }

    /// Collision pairs a driven robot stands in after the last tick —
    /// its links and what it carries, against itself and the scenery
    /// (physics-dynamic bodies excluded: pushing a part is physics, not
    /// a fault). A fact reported, never an error; empty when nothing is
    /// driven.
    fn collisions(&self) -> PyResult<Vec<(String, String)>> {
        Ok(self.live()?.collisions().to_vec())
    }

    /// Each program's `(sequence, step)`; `step` is `None` once it has
    /// finished.
    fn steps(&self) -> PyResult<Vec<(String, Option<String>)>> {
        Ok(self.live()?.current_steps())
    }

    /// The smallest distance (m) between any robot link — or what it
    /// carries — and any enabled obstacle after the last tick; `None`
    /// with nothing to measure against. Physics-dynamic parts count.
    fn clearance(&self) -> PyResult<Option<f64>> {
        Ok(self.live()?.clearance())
    }

    /// Binds the observation channels `observe()` packs: the JSON
    /// channel list `botrail.rl` lowers its `Task.observe` to
    /// (`[{"kind": "joints", "robot": ..., "velocities": true}, ...]`),
    /// resolved against this rollout's scene once. Returns the widths
    /// per channel.
    fn set_observation(&mut self, spec: &str) -> PyResult<Vec<usize>> {
        let spec = botrail_scene::rl::ObsSpec::from_json(spec, &self.scene)
            .map_err(PyValueError::new_err)?;
        let dims = spec.dims();
        self.spec = Some(spec);
        Ok(dims)
    }

    /// Binds the control `act()` goes through — the JSON control spec
    /// `botrail.rl` lowers a task's control to — for `robot` driven as
    /// `group`. Returns the action width.
    #[pyo3(signature = (spec, robot = None, group = None))]
    fn set_control(
        &mut self,
        spec: &str,
        robot: Option<&str>,
        group: Option<&str>,
    ) -> PyResult<usize> {
        let r = self.robot(robot)?;
        let group = match group {
            Some(name) => Some(
                self.scene.robots()[r]
                    .model
                    .group_index(name)
                    .ok_or_else(|| PyValueError::new_err(format!("unknown group `{name}`")))?,
            ),
            None => None,
        };
        self.live_mut()?
            .set_control(spec, r, group)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// One action through the bound control: the joint command it maps
    /// to (a `TcpDelta` integrates its setpoint and solves the IK here,
    /// in Rust) becomes the drive's target. Returns whether the IK
    /// converged (`True` for the joint controls); a failed step holds.
    #[pyo3(signature = (action, robot = None))]
    fn act(&mut self, action: Vec<f64>, robot: Option<&str>) -> PyResult<bool> {
        let r = self.robot(robot)?;
        self.live_mut()?
            .act_for(r, &action)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// The bound channels packed into one flat row (a 1-D ndarray), as
    /// the world stands — the same packing a `VecRollout` does per world.
    fn observe<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, numpy::PyArray1<f64>>> {
        let spec = self.spec.as_ref().ok_or_else(|| {
            PyValueError::new_err("no observation bound: call set_observation first")
        })?;
        let mut out = vec![0.0; spec.dim()];
        spec.fill(self.live()?.view(), &mut out);
        Ok(rl::row(py, out))
    }

    /// Sets the seed this world's sensor noise streams (LiDAR range
    /// noise) derive from; the tick is folded in per draw. Default 0.
    fn set_noise_seed(&mut self, seed: u64) -> PyResult<()> {
        self.live_mut()?.set_noise_seed(seed);
        Ok(())
    }

    /// Sets the light this world's colour pictures are lit by: `light`
    /// is a direction *toward* the light (world frame, any length),
    /// `ambient` the ambient share in [0, 1] — one directional light,
    /// flat Lambert; `shadows` casts hard shadows from it (a shadow map
    /// rendered per picture, about the cost of a second picture). A
    /// domain-randomisation hook (`Task.render`).
    #[pyo3(signature = (light, ambient = 0.35, shadows = false))]
    fn set_lighting(&mut self, light: [f64; 3], ambient: f64, shadows: bool) -> PyResult<()> {
        let lighting = botrail_scene::raster::Lighting::new(
            nalgebra::Vector3::new(light[0], light[1], light[2]),
            ambient,
        )
        .with_shadows(shadows);
        self.live_mut()?.set_lighting(lighting);
        Ok(())
    }

    /// Sets the cell size (m) visual meshes are decimated to in this
    /// world's pictures — vertex clustering, a cheap cut of a dense
    /// mesh's triangle count for a picture a policy reads at 64 pixels
    /// a side; `None` restores full detail. Takes effect on the next
    /// picture (the pictures' triangles are rebuilt).
    #[pyo3(signature = (cell))]
    fn set_render_decimate(&mut self, cell: Option<f64>) -> PyResult<()> {
        if let Some(c) = cell {
            if !(c.is_finite() && c > 0.0) {
                return Err(PyValueError::new_err(
                    "decimate cell must be positive (or None)",
                ));
            }
        }
        self.live_mut()?.set_render_decimate(cell);
        Ok(())
    }

    /// The triangle count this world's pictures of `geometry` are drawn
    /// from, once a picture has been rendered (`None` before) — what
    /// `set_render_decimate` cut.
    #[pyo3(signature = (geometry = "visual"))]
    fn render_triangles(&self, geometry: &str) -> PyResult<Option<usize>> {
        let geometry = render_geometry(geometry)?;
        Ok(self.live()?.view().render_triangles(geometry))
    }

    /// The flat-shaded colour picture of the named camera, `(h, w, 3)`
    /// uint8 (black background), lit by this world's lighting — the
    /// `botrail.rl.Rgb` channel's reading.
    #[pyo3(signature = (name, width, height, geometry = "visual"))]
    fn render_rgb<'py>(
        &self,
        py: Python<'py>,
        name: &str,
        width: usize,
        height: usize,
        geometry: &str,
    ) -> PyResult<Bound<'py, numpy::PyArray3<u8>>> {
        use numpy::{IntoPyArray, PyArrayMethods};
        let index = self
            .scene
            .cameras()
            .iter()
            .position(|c| c.name == name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown camera `{name}`")))?;
        let geometry = render_geometry(geometry)?;
        if width == 0 || height == 0 {
            return Err(PyValueError::new_err("width and height must be positive"));
        }
        let frame = self
            .live()?
            .view()
            .render_shaded(index, geometry, width, height)
            .ok_or_else(|| {
                PyValueError::new_err(format!("camera `{name}`: mount does not resolve"))
            })?;
        frame
            .rgb
            .unwrap_or_default()
            .into_pyarray(py)
            .reshape([height, width, 3])
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// The horizontal field of view (degrees) of the named camera.
    fn camera_fov(&self, name: &str) -> PyResult<f64> {
        self.scene
            .cameras()
            .iter()
            .find(|c| c.name == name)
            .map(|c| c.fov_deg)
            .ok_or_else(|| PyValueError::new_err(format!("unknown camera `{name}`")))
    }

    /// The world pose `(position, quaternion xyzw)` of the named camera
    /// as the world stands — its mount resolved (a link by FK, a
    /// vehicle at its current frame).
    fn camera_pose(&self, name: &str) -> PyResult<hub::PoseArrays> {
        let index = self
            .scene
            .cameras()
            .iter()
            .position(|c| c.name == name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown camera `{name}`")))?;
        self.live()?
            .view()
            .camera_pose(index)
            .map(|p| pose_arrays(&p))
            .ok_or_else(|| {
                PyValueError::new_err(format!("camera `{name}`: mount does not resolve"))
            })
    }

    /// The picture the named camera takes of the world as it stands, as
    /// `(depth, ids)`: `depth` an `(h, w)` float32 array of Z along the
    /// optical axis in meters (0 = no return / outside [near, far], row 0
    /// the top — the studio's z16 depth capture), `ids` an `(h, w)` int32
    /// segmentation (0 background; `Scene._segmentation_ids` names the
    /// rest). `geometry` is `"visual"` (default) or `"collision"`.
    #[pyo3(signature = (name, width, height, geometry = "visual"))]
    fn render<'py>(
        &self,
        py: Python<'py>,
        name: &str,
        width: usize,
        height: usize,
        geometry: &str,
    ) -> PyResult<Picture<'py>> {
        use numpy::{IntoPyArray, PyArrayMethods};
        let index = self
            .scene
            .cameras()
            .iter()
            .position(|c| c.name == name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown camera `{name}`")))?;
        let geometry = render_geometry(geometry)?;
        if width == 0 || height == 0 {
            return Err(PyValueError::new_err("width and height must be positive"));
        }
        let frame = self
            .live()?
            .view()
            .render(index, geometry, width, height)
            .ok_or_else(|| {
                PyValueError::new_err(format!("camera `{name}`: mount does not resolve"))
            })?;
        let depth = frame
            .depth
            .into_pyarray(py)
            .reshape([height, width])
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let ids = frame
            .id
            .into_pyarray(py)
            .reshape([height, width])
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok((depth, ids))
    }

    /// A sweep of the named LiDAR on the world as it stands: one range
    /// per beam (meters; a beam with no return reads the scanner's max
    /// range), every `stride`-th azimuth of `rings` (all by default),
    /// with Gaussian range noise `noise` (1σ m) drawn from this world's
    /// seed and the tick — the `botrail.rl.Lidar` channel's reading.
    /// `points` reads the hit points instead: `(beams, 3)` in the
    /// scanner frame, zeros for no return.
    #[pyo3(signature = (name, stride = 1, rings = None, noise = 0.0, points = false))]
    fn lidar<'py>(
        &self,
        py: Python<'py>,
        name: &str,
        stride: usize,
        rings: Option<Vec<u32>>,
        noise: f64,
        points: bool,
    ) -> PyResult<Bound<'py, PyAny>> {
        let live = self.live()?;
        let index = self
            .scene
            .lidars()
            .iter()
            .position(|l| l.name == name)
            .ok_or_else(|| PyValueError::new_err(format!("unknown lidar `{name}`")))?;
        let grid = botrail_scene::scan::ScanGrid {
            stride: stride.max(1),
            rings,
        };
        let max_range = self.scene.lidars()[index].range[1];
        let scan = live
            .view()
            .lidar_scan(index, &grid, noise)
            .ok_or_else(|| PyValueError::new_err(format!("unknown lidar `{name}`")))?;
        if points {
            use numpy::{IntoPyArray, PyArrayMethods};
            let beams = scan.ranges.len();
            let mut xyz = Vec::with_capacity(3 * beams);
            for k in 0..beams {
                let r = scan.ranges[k];
                if r > 0.0 {
                    let a = scan.angles[k].to_radians();
                    let e = scan.elevations[k].to_radians();
                    xyz.extend([r * e.cos() * a.cos(), r * e.cos() * a.sin(), r * e.sin()]);
                } else {
                    xyz.extend([0.0, 0.0, 0.0]);
                }
            }
            return xyz
                .into_pyarray(py)
                .reshape([beams, 3])
                .map(|a| a.into_any())
                .map_err(|e| PyValueError::new_err(e.to_string()));
        }
        let ranges: Vec<f64> = scan
            .ranges
            .iter()
            .map(|r| if *r > 0.0 { *r } else { max_range })
            .collect();
        Ok(rl::row(py, ranges).into_any())
    }

    /// The timeline so far — every track closed at the current tick, an
    /// open step's band run to it — without ending the rollout: a
    /// snapshot, of which `finish` is the last. What the studio's
    /// streaming bake sends window by window.
    fn timeline(&self) -> PyResult<SequenceTimeline> {
        let live = self
            .inner
            .as_ref()
            .ok_or_else(|| PyValueError::new_err("this rollout is finished"))?;
        let mut timeline = live.timeline();
        timeline.scenario = self.scenario.clone();
        Ok(SequenceTimeline {
            inner: timeline,
            scene: self.scene.clone(),
        })
    }

    /// Closes the rollout into the timeline the batch bake would have
    /// produced up to this tick, and (by default) broadcasts it to
    /// connected studios as the session's latest bake.
    #[pyo3(signature = (publish = true))]
    fn finish(&mut self, publish: bool) -> PyResult<SequenceTimeline> {
        let live = self
            .inner
            .take()
            .ok_or_else(|| PyValueError::new_err("this rollout is finished"))?;
        let mut timeline = live.finish();
        timeline.scenario = self.scenario.clone();
        if publish {
            self.hub
                .publish_timeline(&self.scene, &timeline, &self.label);
        }
        Ok(SequenceTimeline {
            inner: timeline,
            scene: self.scene.clone(),
        })
    }

    // ------------------------------------------------------ plant mode

    /// The external hosts of a plant rollout (`Scene.open_plant`), in the
    /// order given; empty for an ordinary rollout.
    #[getter]
    fn hosts(&self) -> PyResult<Vec<String>> {
        Ok(self.live()?.plant_hosts())
    }

    /// The exchange of an external host.
    fn exchange(&self, host: &str) -> PyResult<Exchange> {
        self.live()?
            .exchange(host)
            .map(|x| Exchange { inner: x.clone() })
            .ok_or_else(|| {
                PyValueError::new_err(format!("`{host}` is not an external host of this rollout"))
            })
    }

    /// The host's outputs as the world stands after the last tick — what
    /// its controller reads this scan: `{label: value}`.
    fn outputs<'py>(&self, py: Python<'py>, host: &str) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        for (id, value) in self
            .live()?
            .outputs(host)
            .map_err(|e| PyValueError::new_err(e.to_string()))?
        {
            out.set_item(id.label(), value_to_py(py, value)?)?;
        }
        Ok(out)
    }

    /// Hands the controller's writes to the plant, `{label: value}` over
    /// the host's inputs, to take effect at the host's slot in the next
    /// tick. Levels and words as they stand on the controller; a start
    /// or dispatch pulse as its level (the plant edges it). Unchanged
    /// values are harmless; an unknown label is refused by name.
    fn apply(&mut self, host: &str, inputs: &Bound<'_, PyDict>) -> PyResult<()> {
        let mut writes = Vec::with_capacity(inputs.len());
        {
            let live = self.live()?;
            let exchange = live.exchange(host).ok_or_else(|| {
                PyValueError::new_err(format!("`{host}` is not an external host of this rollout"))
            })?;
            for (key, value) in inputs.iter() {
                let label: String = key.extract()?;
                let point = exchange
                    .by_label(&label, botrail_scene::exchange::PlantSide::Input)
                    .ok_or_else(|| {
                        PyValueError::new_err(format!(
                            "`{label}` is not an input of host `{host}` (inputs: {})",
                            exchange
                                .inputs()
                                .map(|p| p.label())
                                .collect::<Vec<_>>()
                                .join(", ")
                        ))
                    })?;
                writes.push((point.id.clone(), value_from_py(&value)?));
            }
        }
        self.live_mut()?
            .apply(host, writes)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Pins a lane — a sensor, an internal signal, a device's running
    /// state — to `value` from now on (a PLC force): sensor geometry and
    /// program writes are dropped until `unforce`.
    fn force(&mut self, name: &str, value: bool) -> PyResult<()> {
        self.live_mut()?
            .force_lane(name, value)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Lets a forced lane follow the world again.
    fn unforce(&mut self, name: &str) -> PyResult<()> {
        self.live_mut()?
            .unforce_lane(name)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Pins a word lane to `value` until `unforce`: a register, or — on
    /// an analog input — what its transmitter measures (the current, the
    /// counts and the scaled value follow).
    fn force_word(&mut self, name: &str, value: f64) -> PyResult<()> {
        self.live_mut()?
            .force_word(name, value)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Writes a defined word once — a setpoint keyed in.
    fn write_word(&mut self, name: &str, value: f64) -> PyResult<()> {
        self.live_mut()?
            .write_word(name, value)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Injects a fault — `bt.io.stuck(name, value)`, `bt.io.open(name)`,
    /// `bt.io.node_down(node)` — resolved through the bindings like a
    /// scenario's: now (`at=None`), on a lane's rising edge
    /// (`at={"rising": name}`), or when a program the plant scans enters a
    /// step (`at={"program": p, "step": s}`). `bt.vc.rising` / `bt.vc.step`
    /// build the anchors.
    #[pyo3(signature = (fault, at = None))]
    fn inject(&mut self, fault: &Bound<'_, PyAny>, at: Option<&Bound<'_, PyAny>>) -> PyResult<()> {
        use botrail_scene::rollout::FaultAnchor;
        let fault = parse_fault(fault)?;
        let anchor = match at {
            None => FaultAnchor::Now,
            Some(at) => {
                let dict = at.downcast::<PyDict>().map_err(|_| {
                    PyValueError::new_err(
                        "at= is None, {\"rising\": lane} or {\"program\": p, \"step\": s}",
                    )
                })?;
                if let Some(name) = dict.get_item("rising")? {
                    FaultAnchor::Rising(name.extract()?)
                } else if let (Some(program), Some(step)) =
                    (dict.get_item("program")?, dict.get_item("step")?)
                {
                    FaultAnchor::Step {
                        program: program.extract()?,
                        step: step.extract()?,
                    }
                } else {
                    return Err(PyValueError::new_err(
                        "at= is None, {\"rising\": lane} or {\"program\": p, \"step\": s}",
                    ));
                }
            }
        };
        self.live_mut()?
            .inject(fault, anchor)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Every input written on the plant so far, `(t, host, label, value)`
    /// in order — the stream `bt.vc.replay` feeds back.
    fn input_log(&self, py: Python<'_>) -> PyResult<Vec<InputLogRow>> {
        self.live()?
            .input_log()
            .iter()
            .map(|r| Ok((r.t, r.host.clone(), r.id.label(), value_to_py(py, r.value)?)))
            .collect()
    }

    // ------------------------------------------------------ studio, live

    /// Sends the stretch after `sent` to the connected studios as one
    /// window of a live stream (the dock follows its head) and returns
    /// the clock it reached — the `sent` of the next call. With no studio
    /// connected nothing is built. `done` closes the stream.
    #[pyo3(signature = (sent, done = false))]
    fn broadcast(&self, sent: f64, done: bool) -> PyResult<f64> {
        let live = self.live()?;
        Ok(botrail_session::emit_live_window(
            &*self.hub,
            &self.scene,
            live,
            sent,
            done,
        ))
    }

    /// Whether a studio is connected to this scene's server.
    fn has_viewers(&self) -> bool {
        self.hub.has_listeners()
    }

    /// Tells the connected studios about the plant session: `status` is
    /// the `plant` message's status as JSON (`bt.vc.Session` builds it),
    /// or `None` when the session ends.
    #[pyo3(signature = (status = None))]
    fn publish_status(&self, status: Option<&str>) -> PyResult<()> {
        use botrail_scene::wire::{PlantStatusMsg, ServerMessage};
        let status = match status {
            None => None,
            Some(text) => Some(serde_json::from_str::<PlantStatusMsg>(text).map_err(|e| {
                PyValueError::new_err(format!("plant status is not a PlantStatusMsg: {e}"))
            })?),
        };
        if self.hub.has_listeners() {
            self.hub.emit(&ServerMessage::Plant { status });
        }
        Ok(())
    }

    /// The studio's commands for the plant session since the last call,
    /// each as the JSON of a `PlantCommandMsg` (`{"command": "pause"}`,
    /// `{"command": "force", "lane": …, "value": …}` …), in arrival order.
    fn take_studio_commands(&self) -> Vec<String> {
        self.hub
            .take_plant_commands()
            .iter()
            .map(|c| serde_json::to_string(c).expect("wire types serialize infallibly"))
            .collect()
    }

    /// The stretch `[start, end]` of the timeline so far (`end` defaults
    /// to now) as a timeline starting at zero: the clip a recording keeps.
    #[pyo3(signature = (start, end = None))]
    fn clip(&self, start: f64, end: Option<f64>) -> PyResult<SequenceTimeline> {
        let live = self.live()?;
        let mut timeline = live.timeline();
        timeline.scenario = self.scenario.clone();
        let end = end.unwrap_or(timeline.duration);
        Ok(SequenceTimeline {
            inner: timeline.clip(start, end),
            scene: self.scene.clone(),
        })
    }

    /// Broadcasts `timeline` — a clip of this rollout — to the connected
    /// studios as the session's latest bake (playable, exportable as USD).
    #[pyo3(signature = (timeline, label = None))]
    fn publish(&self, timeline: &SequenceTimeline, label: Option<&str>) {
        self.hub
            .publish_timeline(&self.scene, &timeline.inner, label.unwrap_or(&self.label));
    }
}

/// One cloth over a baked cycle: where every vertex was, on the cloth's
/// own clock (`times`), and which vertices a gripper held.
#[pyclass(frozen, module = "botrail._core")]
struct ClothTrack {
    inner: botrail_scene::cloth::ClothTrack,
}

#[pymethods]
impl ClothTrack {
    #[getter]
    fn name(&self) -> &str {
        &self.inner.name
    }

    /// Sample times (s): a step of the cloth solver apart while the cloth
    /// moves, the two ends only of a span in which it lies still.
    #[getter]
    fn times(&self) -> Vec<f64> {
        self.inner.times.clone()
    }

    /// Triangles over the vertex indices.
    #[getter]
    fn triangles(&self) -> Vec<(u32, u32, u32)> {
        self.inner
            .triangles
            .iter()
            .map(|t| (t[0], t[1], t[2]))
            .collect()
    }

    /// Landmark name to vertex index: a T-shirt's `cuff_left`,
    /// `hem_right`, `shoulder_left`…; a sheet's `corner_nw`, `edge_s`,
    /// `center`….
    #[getter]
    fn landmarks(&self) -> BTreeMap<String, u32> {
        self.inner.landmarks.clone()
    }

    /// `(time, reason)` when the simulation stopped before the end of the
    /// cycle — the track holds its last state from there — else `None`.
    #[getter]
    fn failure(&self) -> Option<(f64, String)> {
        self.inner.failure.clone()
    }

    /// What the pass noticed without stopping: a gripper that closed on
    /// nothing, a step it took in parts.
    #[getter]
    fn warnings(&self) -> Vec<String> {
        self.inner.warnings.clone()
    }

    /// World position of every vertex at `t`, blended between the samples
    /// around it.
    fn positions(&self, t: f64) -> Vec<(f32, f32, f32)> {
        self.inner
            .positions_at(t)
            .into_iter()
            .map(|p| (p[0], p[1], p[2]))
            .collect()
    }

    /// World position of one landmark at `t`.
    fn position(&self, landmark: &str, t: f64) -> PyResult<(f32, f32, f32)> {
        let vertex = *self.inner.landmarks.get(landmark).ok_or_else(|| {
            PyValueError::new_err(format!(
                "cloth `{}` has no landmark `{landmark}` (landmarks: {:?})",
                self.inner.name,
                self.inner.landmarks.keys().collect::<Vec<_>>()
            ))
        })?;
        let p = self.inner.positions_at(t)[vertex as usize];
        Ok((p[0], p[1], p[2]))
    }

    /// The vertices a gripper holds at `t`.
    fn held(&self, t: f64) -> Vec<u32> {
        self.inner.held_at(t).to_vec()
    }

    fn __repr__(&self) -> String {
        format!(
            "ClothTrack(name={:?}, vertices={}, samples={}{})",
            self.inner.name,
            self.inner.points.first().map_or(0, Vec::len),
            self.inner.times.len(),
            match &self.inner.failure {
                Some((t, _)) => format!(", stopped at {t:.2} s"),
                None => String::new(),
            }
        )
    }
}

/// A baked sequence rollout: per-robot joint tracks, grasped-object
/// motion, signal waveforms, and step spans (the timing chart).
#[pyclass(frozen, module = "botrail._core")]
struct SequenceTimeline {
    inner: botrail_scene::rollout::SequenceTimeline,
    /// The pre-rollout snapshot the timeline was baked against (FK model,
    /// base pose, obstacle geometry for USD export).
    scene: botrail_scene::Scene,
}

impl SequenceTimeline {
    /// Rejects a `group` the robot does not have.
    fn check_group(&self, index: usize, group: Option<&str>) -> PyResult<()> {
        if let Some(group) = group {
            let model = &self.scene.robots()[index].model;
            if model.group_index(group).is_none() {
                return Err(PyValueError::new_err(format!(
                    "unknown group `{group}`; groups: {:?}",
                    model
                        .groups()
                        .iter()
                        .map(|g| g.name.as_str())
                        .collect::<Vec<_>>()
                )));
            }
        }
        Ok(())
    }

    /// Resolves an optional robot name to `(scene index, track)`. `None`
    /// means the sole robot and is ambiguous when several exist.
    fn track_for(
        &self,
        robot: Option<&str>,
    ) -> PyResult<(usize, &botrail_scene::rollout::RobotTrack)> {
        let names = || {
            self.inner
                .robots
                .iter()
                .map(|r| format!("`{}`", r.name))
                .collect::<Vec<_>>()
                .join(", ")
        };
        match robot {
            Some(name) => self
                .inner
                .robots
                .iter()
                .position(|r| r.name == name)
                .map(|i| (i, &self.inner.robots[i]))
                .ok_or_else(|| {
                    PyValueError::new_err(format!("unknown robot `{name}` (robots: {})", names()))
                }),
            None if self.inner.robots.len() == 1 => Ok((0, &self.inner.robots[0])),
            None => Err(PyValueError::new_err(format!(
                "the timeline has {} robots; pass robot=<name> (one of: {})",
                self.inner.robots.len(),
                names()
            ))),
        }
    }

    /// Every robot's FK world poses at time `t`.
    fn all_poses_at(&self, t: f64) -> PyResult<Vec<Vec<nalgebra::Isometry3<f64>>>> {
        self.inner
            .robots
            .iter()
            .enumerate()
            .map(|(r, track)| {
                let q = track.trajectory.sample(t);
                // A robot riding a vehicle carries its base in the track.
                match botrail_scene::rollout::SequenceTimeline::base_pose(track, t) {
                    Some(base) => botrail_kin::forward_kinematics_with_base(
                        &self.scene.robots()[r].model,
                        &q,
                        &base,
                    )
                    .map_err(|e| PyValueError::new_err(e.to_string())),
                    None => self
                        .scene
                        .fk_for(r, &q)
                        .map_err(|e| PyValueError::new_err(e.to_string())),
                }
            })
            .collect()
    }
}

#[pymethods]
impl SequenceTimeline {
    /// Cycle time in seconds.
    #[getter]
    fn duration(&self) -> f64 {
        self.inner.duration
    }

    /// The stretch `[start, end]` (`end` defaults to the end) as a
    /// timeline of its own starting at zero: one cycle cut out of a long
    /// run, or the clip a live recording kept. Tracks are cut and
    /// re-timed with exact samples at both ends; the step bands, moves,
    /// lanes, decisions, grasps and touches are kept where they overlap,
    /// a lane's level at `start` becoming its initial level. The planned
    /// paths and gait tracks are left out, so a clip plays and exports
    /// but does not compile to a controller script.
    #[pyo3(signature = (start, end = None))]
    fn clip(&self, start: f64, end: Option<f64>) -> PyResult<SequenceTimeline> {
        if !(start.is_finite() && start >= 0.0) {
            return Err(PyValueError::new_err(format!(
                "start must be a time within the timeline, got {start}"
            )));
        }
        let end = end.unwrap_or(self.inner.duration);
        if !(end.is_finite() && end >= start) {
            return Err(PyValueError::new_err(format!(
                "end must be at or after start ({start}), got {end}"
            )));
        }
        Ok(SequenceTimeline {
            inner: self.inner.clip(start, end),
            scene: self.scene.clone(),
        })
    }

    /// Instance names of the robots on this timeline, in scene order.
    #[getter]
    fn robots(&self) -> Vec<String> {
        self.inner.robots.iter().map(|r| r.name.clone()).collect()
    }

    /// `(step name, start, end)` per step, in execution order.
    #[getter]
    fn step_spans(&self) -> Vec<(String, f64, f64)> {
        self.inner
            .step_spans
            .iter()
            .map(|s| (s.name.clone(), s.start, s.end))
            .collect()
    }

    /// Signal waveforms as `(name, [(time, value), ...])` edge lists.
    #[getter]
    fn signals(&self) -> Vec<(String, Vec<(f64, bool)>)> {
        self.inner
            .signals
            .iter()
            .map(|s| (s.name.clone(), s.edges.clone()))
            .collect()
    }

    /// Word lanes — encoders (`feed.encoder`), identification readers
    /// (`reader.id`) — as `(name, [(time, value), ...])` sample lists,
    /// each value holding until the next sample. Empty unless a device
    /// or sensor was asked to record one.
    #[getter]
    fn words(&self) -> Vec<(String, Vec<(f64, f64)>)> {
        self.inner
            .words
            .iter()
            .map(|w| (w.name.clone(), w.samples.clone()))
            .collect()
    }

    /// The named word lane.
    fn word(&self, name: &str) -> PyResult<WordTrack> {
        self.inner
            .words
            .iter()
            .find(|w| w.name == name)
            .map(|w| WordTrack {
                inner: w.clone(),
                duration: self.inner.duration,
            })
            .ok_or_else(|| {
                PyValueError::new_err(format!(
                    "unknown word lane `{name}` (lanes: {})",
                    self.inner
                        .words
                        .iter()
                        .map(|w| format!("`{}`", w.name))
                        .collect::<Vec<_>>()
                        .join(", ")
                ))
            })
    }

    /// A robot's joint positions at time `t` (clamped to the cycle).
    #[pyo3(signature = (t, robot = None))]
    fn sample(&self, t: f64, robot: Option<&str>) -> PyResult<Vec<f64>> {
        Ok(self.track_for(robot)?.1.trajectory.sample(t))
    }

    /// The steps a walking robot's legs took, as `(leg, lift, land,
    /// (x, y, z))` in landing order: the foot left its previous anchor at
    /// `lift` and has stood at the position since `land`. Empty unless the
    /// robot walks its vehicle (a `bt.Gait` on its mount).
    #[pyo3(signature = (robot = None))]
    fn footfalls(&self, robot: Option<&str>) -> PyResult<Vec<FootfallRow>> {
        Ok(self
            .track_for(robot)?
            .1
            .footfalls
            .iter()
            .map(|f| {
                (
                    f.leg.clone(),
                    f.lift,
                    f.land,
                    (f.position.x, f.position.y, f.position.z),
                )
            })
            .collect())
    }

    /// How a machine that is its vehicle's running gear took each drive,
    /// as `(start, end, mode, metres)` in time order: `mode` is `"walk"`
    /// or `"roll"`, and a wheel-legged machine's rows say where it changed
    /// gear (a turn travels no metres). Empty for a robot that is not
    /// mounted as legs or wheels.
    #[pyo3(signature = (robot = None))]
    fn locomotion(&self, robot: Option<&str>) -> PyResult<Vec<(f64, f64, String, f64)>> {
        Ok(self
            .track_for(robot)?
            .1
            .locomotion
            .iter()
            .map(|s| {
                let mode = match s.mode {
                    botrail_scene::gait::LegMode::Roll => "roll",
                    botrail_scene::gait::LegMode::Walk => "walk",
                };
                (s.t0, s.t1, mode.to_string(), s.distance)
            })
            .collect())
    }

    /// A robot's move intervals as `(label, start, end)` — the intervals a
    /// motion (by name) or ramp drove it. `group` keeps only the moves of
    /// one arm of a dual-arm robot.
    #[pyo3(signature = (robot = None, group = None))]
    fn moves(&self, robot: Option<&str>, group: Option<&str>) -> PyResult<Vec<(String, f64, f64)>> {
        let (index, track) = self.track_for(robot)?;
        self.check_group(index, group)?;
        Ok(track
            .moves
            .iter()
            .filter(|s| group.is_none() || s.group.as_deref() == group)
            .map(|s| (s.name.clone(), s.start, s.end))
            .collect())
    }

    /// Seconds a robot spent in motion (overlapping move intervals
    /// merged); `group` measures one arm of a dual-arm robot.
    #[pyo3(signature = (robot = None, group = None))]
    fn busy_seconds(&self, robot: Option<&str>, group: Option<&str>) -> PyResult<f64> {
        let (index, track) = self.track_for(robot)?;
        self.check_group(index, group)?;
        Ok(match group {
            Some(group) => botrail_scene::handshake::group_busy(&self.inner, &track.name, group)
                .map(|spans| spans.iter().map(|(s, e)| e - s).sum())
                .unwrap_or(0.0),
            None => self.inner.busy_seconds(&track.name).unwrap_or(0.0),
        })
    }

    /// Fraction of the cycle a robot spent moving, 0..1 — the
    /// line-balancing number. The bottleneck is whoever sits near 1, and
    /// this is what predicts where moving a spot lands the takt. `group`
    /// measures one arm of a dual-arm robot.
    #[pyo3(signature = (robot = None, group = None))]
    fn utilization(&self, robot: Option<&str>, group: Option<&str>) -> PyResult<f64> {
        let busy = self.busy_seconds(robot, group)?;
        Ok(if self.inner.duration > 0.0 {
            busy / self.inner.duration
        } else {
            0.0
        })
    }

    /// `{robot: utilization}` for every robot on the timeline.
    fn utilizations(&self) -> std::collections::HashMap<String, f64> {
        self.inner
            .robots
            .iter()
            .map(|r| {
                (
                    r.name.clone(),
                    self.inner.utilization(&r.name).unwrap_or(0.0),
                )
            })
            .collect()
    }

    /// Seconds the vehicle spent off its starting ground: every span that
    /// moves it, plus every hold above the altitude it started at — exact,
    /// the spans are closed form. For an aerial machine this is the
    /// motor-on time a declared `flight_time_min` must cover (hover at a
    /// station counts, waiting on the pad does not); for a ground machine
    /// it is simply its driving time. A vehicle that never drove flew 0 s.
    fn vehicle_airborne(&self, name: &str) -> PyResult<f64> {
        if let Some(seconds) = self.inner.vehicle_airborne(name) {
            return Ok(seconds);
        }
        let exists = self.scene.devices().iter().any(|d| {
            d.name == name && matches!(d.kind, botrail_scene::seq::DeviceKind::Vehicle { .. })
        });
        if exists {
            Ok(0.0)
        } else {
            Err(PyValueError::new_err(format!(
                "`{name}` is not a vehicle of this timeline's scene"
            )))
        }
    }

    /// Where a mounted robot's base was at time `t` — `None` for a robot
    /// bolted to the floor, whose base is a scene constant.
    #[pyo3(signature = (t, robot = None))]
    fn base_pose(&self, t: f64, robot: Option<&str>) -> PyResult<Option<([f64; 3], [f64; 4])>> {
        let (_, track) = self.track_for(robot)?;
        let Some(pose) = botrail_scene::rollout::SequenceTimeline::base_pose(track, t) else {
            return Ok(None);
        };
        let q = pose.rotation.coords;
        Ok(Some((
            [pose.translation.x, pose.translation.y, pose.translation.z],
            [q.x, q.y, q.z, q.w],
        )))
    }

    /// World pose of a grasped/tracked object at time `t`.
    fn object_pose(&self, name: &str, t: f64) -> PyResult<([f64; 3], [f64; 4])> {
        let track = self
            .inner
            .objects
            .iter()
            .find(|o| o.name == name)
            .ok_or_else(|| {
                PyValueError::new_err(format!("`{name}` is not tracked by this timeline"))
            })?;
        let poses = self.all_poses_at(t)?;
        let pose = botrail_scene::rollout::SequenceTimeline::object_pose(track, &poses, t)
            .ok_or_else(|| PyValueError::new_err("empty object track"))?;
        let q = pose.rotation.coords;
        Ok((
            [pose.translation.x, pose.translation.y, pose.translation.z],
            [q.x, q.y, q.z, q.w],
        ))
    }

    /// Whether a tracked object should be drawn at `t`. False only while
    /// it is stowed — waiting in a magazine, or taken off the line.
    fn object_visible(&self, name: &str, t: f64) -> PyResult<bool> {
        let track = self
            .inner
            .objects
            .iter()
            .find(|o| o.name == name)
            .ok_or_else(|| {
                PyValueError::new_err(format!("`{name}` is not tracked by this timeline"))
            })?;
        Ok(botrail_scene::rollout::SequenceTimeline::object_visible(
            track, t,
        ))
    }

    /// Names of the cloths simulated against this cycle (`bt.cloth`).
    #[getter]
    fn cloths(&self) -> Vec<String> {
        self.inner.cloths.iter().map(|c| c.name.clone()).collect()
    }

    #[getter]
    fn ropes(&self) -> Vec<String> {
        self.inner.ropes.iter().map(|r| r.name.clone()).collect()
    }

    /// The timeline as the studio is sent it — the playback message, as
    /// JSON. For measuring what a display costs on the wire, and for
    /// tests; the form is the studio's, not an API.
    fn _wire_json(&self) -> PyResult<String> {
        let msg = botrail_session::timeline_msg_for_studio(&self.scene, &self.inner);
        serde_json::to_string(&msg).map_err(|e| PyValueError::new_err(e.to_string()))
    }

    fn _rope_track_json(&self, name: &str) -> PyResult<String> {
        let track = self
            .inner
            .ropes
            .iter()
            .find(|r| r.name == name)
            .ok_or_else(|| PyValueError::new_err(format!("no rope track `{name}`")))?;
        serde_json::to_string(track).map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// The vertex track of a cloth simulated against this cycle.
    fn cloth(&self, name: &str) -> PyResult<ClothTrack> {
        self.inner
            .cloths
            .iter()
            .find(|c| c.name == name)
            .map(|track| ClothTrack {
                inner: track.clone(),
            })
            .ok_or_else(|| {
                PyValueError::new_err(format!(
                    "this timeline has no cloth `{name}` (cloths: {:?})",
                    self.cloths()
                ))
            })
    }

    /// What the part programs of the NC machine `machine` cut out of
    /// `stock` over this cycle, and what went wrong while they did. Every
    /// program run on the machine's track is read again from where its
    /// axes stood; the tool then in the spindle — its **body** out of the
    /// tool table, as long as it really is — is swept from the spindle
    /// nose (`spindle_link`: the link whose frame is on the nose, +Z up
    /// the tool) through the stock wherever the stock's own track has it.
    /// `fixtures` are obstacles a tool must not touch (the vise and its
    /// jaws). `design` is the finished part as designed — a closed mesh
    /// file in the stock's own frame — compared within `tolerance` (m).
    ///
    /// Returns a dict: `carve` (the machined part: mesh and volumes),
    /// `initial_volume` / `removed_volume` / `remaining_volume` (m³);
    /// `issues` — `(kind, program, line, tool, time, volume, what)` with
    /// `kind` one of `"rapid_into_stock"`, `"spindle_stopped"`,
    /// `"holder_into_stock"`, `"into_fixture"`; `lines` — `(program, line,
    /// tool, volume)`, the material each source line removed; `cut_span`
    /// (first and last cut, s); `tools` — `(tool, from, to)`, what stood
    /// in the spindle when; `unbodied` (tools called that have no body
    /// and so cut nothing); `stages` (how many states of the stock were
    /// kept); and `design` — `tolerance`, `excess_volume` (left outside
    /// the design), `gouge_volume` (missing inside it) and the box of
    /// each — or `None`.
    ///
    /// `shape` is what the cut starts from where an earlier pass has
    /// already cut the stock: what that pass left (its `carve`, a
    /// `StockCarve` — the colours of its cut faces carry over) or a mesh
    /// file in the stock's own frame. The obstacle goes on being what is
    /// collided and gripped. `window = (t0, t1)` takes only the program
    /// runs that begin in that stretch of the bake: the time this stock is
    /// on this machine, out of a cycle that brings it part after part.
    #[pyo3(signature = (stock, machine, spindle_link, fixtures = Vec::new(), design = None, tolerance = 5e-5, chord_tolerance = 1e-5, max_deviation = 1e-5, tile_size = None, dt = 0.01, stage_period = 2.0, max_stages = 40, shape = None, window = None))]
    #[allow(clippy::too_many_arguments)]
    fn machine_stock<'py>(
        &self,
        py: Python<'py>,
        stock: &str,
        machine: &str,
        spindle_link: &str,
        fixtures: Vec<String>,
        design: Option<PathBuf>,
        tolerance: f64,
        chord_tolerance: f64,
        max_deviation: f64,
        tile_size: Option<f64>,
        dt: f64,
        stage_period: f64,
        max_stages: usize,
        shape: Option<Bound<'py, PyAny>>,
        window: Option<(f64, f64)>,
    ) -> PyResult<Bound<'py, PyDict>> {
        let args = MachiningArgs {
            tolerance,
            chord_tolerance,
            max_deviation,
            tile_size,
            dt,
            stage_period,
            max_stages,
            start: start_shape(shape.as_ref())?,
            window,
        };
        let (_, _, result) = run_machining(
            &self.scene,
            &self.inner,
            stock,
            machine,
            spindle_link,
            &fixtures,
            design.as_deref(),
            args,
        )?;
        machining_report(py, &result)
    }

    /// Carves `stock` with the cutter swept along this cycle: the cutter's
    /// sweep subtracted from the stock with mesh booleans (cutrail) in the
    /// stock's frame, returning the machined part as one closed mesh plus
    /// removed/remaining volume. Presentation and numbers — the cut can
    /// never contradict the plan in a kinematic world.
    ///
    /// `chord_tolerance` (m) is the polygonization of the cutter (the cut
    /// geometry is exact to it), `max_deviation` (m) how far a sampled TCP
    /// may stray from the segment it is folded into, and `tile_size` (m)
    /// the tiles the stock is kept in (default 2.5 cutter diameters).
    /// `voxel_size` is deprecated and ignored.
    ///
    /// The stock is cut where the bake has it at each instant: a part a
    /// feeder set down, or one an arm holds against a cutter that stands
    /// still — `robot` is whichever holds the cutter (a spindle on a
    /// pedestal is a robot without joints). `window = (t0, t1)` carves
    /// that stretch of the bake alone: the time one part is at the
    /// cutter, out of a run that brings many. `shape` is what the carve
    /// starts from where an earlier pass has already cut the stock: what
    /// that pass left (a `StockCarve`) or a mesh file in the stock's own
    /// frame.
    #[pyo3(signature = (stock, robot = None, tcp_link = None, chord_tolerance = 1e-5, max_deviation = 1e-5, tile_size = None, cutter_radius = 0.004, cutter_length = 0.03, dt = 0.01, voxel_size = None, window = None, shape = None))]
    #[allow(clippy::too_many_arguments)]
    fn carve_stock(
        &self,
        py: Python<'_>,
        stock: &str,
        robot: Option<&str>,
        tcp_link: Option<&str>,
        chord_tolerance: f64,
        max_deviation: f64,
        tile_size: Option<f64>,
        cutter_radius: f64,
        cutter_length: f64,
        dt: f64,
        voxel_size: Option<f64>,
        window: Option<(f64, f64)>,
        shape: Option<Bound<'_, PyAny>>,
    ) -> PyResult<StockCarve> {
        warn_voxel_size_deprecated(py, voxel_size)?;
        let (index, _) = self.track_for(robot)?;
        let model = &self.scene.robots()[index].model;
        let tcp = match tcp_link {
            Some(l) => resolve_link(&std::sync::Arc::clone(model), Some(l))?,
            None => model.default_tcp_link(),
        };
        let options = botrail_scene::carve::CarveOptions {
            chord_tolerance,
            max_deviation,
            tile_size,
            cutter_radius,
            cutter_length,
            dt,
            window,
            start: start_shape(shape.as_ref())?,
            ..botrail_scene::carve::CarveOptions::default()
        };
        let inner = botrail_scene::carve::carve_stock(
            &self.scene,
            &self.inner,
            stock,
            index,
            tcp,
            &options,
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(StockCarve { inner })
    }

    /// Sprays `applicator` along this cycle and reports the film left on
    /// `target`: a thickness map as a colored mesh plus the numbers a
    /// paint engineer reads — in-spec area, holidays, paint used.
    ///
    /// What sprays comes from the program: a toolpath whose strokes name
    /// brushes (`scene.define_brush`) sprays each with that brush's
    /// applicator, flow and trigger timing, and `applicator` may be left
    /// out; one that names none sprays every feed move with `applicator`
    /// (the dict `bt.paint.applicator(...)` builds), which is then
    /// required. The applicator's footprint is *calibrated geometry, not
    /// fluid dynamics*: no air
    /// flow, no electrostatics, so the electrostatic wrap around edges is
    /// not modeled and the absolute micrometers are only as good as the
    /// pattern fed in. Relative structure — lap streaks, thick corners,
    /// the film left by a stroke that lost speed — is the robust part,
    /// because the walk runs on the *baked* trajectory.
    ///
    /// Two triggers decide when paint flows, and both must agree: `gate`
    /// names the PLC's enable signal (without one it is taken as always
    /// on), and the program's own trigger is the *feed* strokes of the
    /// toolpath the robot was running — rapids and the approach planned
    /// in from wherever the robot stood never spray, however the enable
    /// was authored. A timeline that ran no toolpath has no program to
    /// say when the process was on, so there the enable alone decides.
    /// `spec` is the acceptable film band in meters. `style` picks how the
    /// film map is coloured: `"amount"` (a sequential ramp, light to dark
    /// — how much paint; in `paint_color` if given, so it looks like the
    /// coat going on) or `"spec"` (diverging over the band: neutral on
    /// target, blue thin, red thick — the verdict); `"auto"` is `"spec"`
    /// when a spec was given. Bare patches wear `substrate`, or the
    /// target's own colour.
    ///
    /// Statistics run over the surface the gun *addressed* — in range and
    /// within `max_incidence` of square on. A part's back face is not a
    /// holiday, and neither is the rim of a panel sprayed from above,
    /// which would otherwise swamp the film map with one grazing band.
    /// Deposition ignores the limit, so paint stays conserved.
    ///
    /// `facing` names the job by the way it faces — a world direction,
    /// with only patches whose normal lies within `facing_tolerance` of
    /// it counted (`(0, 0, 1)` for "the top"). Without it the addressed
    /// set depends on the path: a rim swings into the mask as the gun
    /// turns around past the edge, so lengthening the overtravel quietly
    /// changes every denominator. Name the face for numbers that compare
    /// across programs.
    #[pyo3(signature = (target, applicator = None, robot = None, tcp_link = None, patch_size = 0.005, dt = 0.01, gate = None, spec = None, max_incidence = std::f64::consts::FRAC_PI_3, facing = None, facing_tolerance = std::f64::consts::FRAC_PI_3, occlusion = true, style = "auto", paint_color = None, substrate = None))]
    #[allow(clippy::too_many_arguments)]
    fn spray_coat(
        &self,
        py: Python<'_>,
        target: &str,
        applicator: Option<Bound<'_, PyAny>>,
        robot: Option<&str>,
        tcp_link: Option<&str>,
        patch_size: f64,
        dt: f64,
        gate: Option<String>,
        spec: Option<(f64, f64)>,
        max_incidence: f64,
        facing: Option<[f64; 3]>,
        facing_tolerance: f64,
        occlusion: bool,
        style: &str,
        paint_color: Option<[f32; 3]>,
        substrate: Option<[f32; 3]>,
    ) -> PyResult<FilmCoat> {
        let gun = applicator.map(|a| applicator_from_py(py, a)).transpose()?;
        if let Some((lo, hi)) = spec {
            if !(lo.is_finite() && hi.is_finite() && lo < hi) {
                return Err(PyValueError::new_err(format!(
                    "spec must be (low, high) with low < high, got ({lo}, {hi})"
                )));
            }
        }
        let (index, _) = self.track_for(robot)?;
        let model = &self.scene.robots()[index].model;
        let tcp = match tcp_link {
            Some(l) => resolve_link(&std::sync::Arc::clone(model), Some(l))?,
            None => model.default_tcp_link(),
        };
        let options = botrail_scene::coat::CoatOptions {
            patch_size,
            dt,
            gate,
            spec,
            max_incidence,
            facing: facing.map(nalgebra::Vector3::from),
            facing_tolerance,
            occlusion,
            style: film_style(style)?,
            paint_color,
            substrate,
        };
        let inner = botrail_scene::coat::spray_coat(
            &self.scene,
            &self.inner,
            target,
            index,
            tcp,
            gun.as_ref(),
            &options,
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(FilmCoat { inner })
    }

    /// Checks what the robot actually did against the teaching rules of a
    /// spray program: every `dt` while the gun was spraying — `gate` high
    /// (or no gate) *and* inside a feed stroke, the same two triggers
    /// `spray_coat` uses — the TCP's spray axis is cast at `target` and
    /// the standoff and incidence read off the hit. `standoff` is the
    /// acceptable band in meters, `max_incidence` the steepest acceptable
    /// angle in radians. `at` on the issues is timeline seconds.
    ///
    /// The baked twin of `Scene.check_paint`: that one checks the
    /// authored path before any robot is involved; this one includes
    /// whatever the solver did with the free spin and the tolerance it
    /// was given.
    #[pyo3(signature = (target, robot = None, tcp_link = None, gate = None, standoff = None, max_incidence = std::f64::consts::FRAC_PI_4, max_range = None, dt = 0.01))]
    #[allow(clippy::too_many_arguments)]
    fn paint_report(
        &self,
        target: &str,
        robot: Option<&str>,
        tcp_link: Option<&str>,
        gate: Option<&str>,
        standoff: Option<(f64, f64)>,
        max_incidence: f64,
        max_range: Option<f64>,
        dt: f64,
    ) -> PyResult<PaintReport> {
        let (index, _) = self.track_for(robot)?;
        let model = &self.scene.robots()[index].model;
        let tcp = match tcp_link {
            Some(l) => resolve_link(&std::sync::Arc::clone(model), Some(l))?,
            None => model.default_tcp_link(),
        };
        let limits = paint_limits(standoff, max_incidence, max_range)?;
        let inner = botrail_scene::coat::timeline_paint_report(
            &self.scene,
            &self.inner,
            target,
            index,
            tcp,
            gate,
            dt,
            &limits,
        )
        .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(PaintReport { inner })
    }

    /// The timeline with the effective spray trigger — the enable signal
    /// AND the program's own (feed strokes, brush lead/lag included) —
    /// written as signal `name`, replacing any lane of that name. What a
    /// timing chart shows as "spraying", and what a spray-cone effect
    /// (`scene.add_spray_cone`) should bind to; declare `name` with
    /// `scene.define_signal` first so the effect can be bound. Nothing
    /// else about the timeline changes.
    #[pyo3(signature = (name = "spraying", gate = None, robot = None, dt = 0.01))]
    fn with_trigger_signal(
        &self,
        name: &str,
        gate: Option<&str>,
        robot: Option<&str>,
        dt: f64,
    ) -> PyResult<SequenceTimeline> {
        let (index, _) = self.track_for(robot)?;
        let track =
            botrail_scene::coat::trigger_track(&self.scene, &self.inner, index, gate, name, dt)
                .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let mut inner = self.inner.clone();
        inner.signals.retain(|s| s.name != name);
        inner.signals.push(track);
        Ok(SequenceTimeline {
            inner,
            scene: self.scene.clone(),
        })
    }

    /// The `(start, end, brush)` intervals a robot's toolpath moves spent
    /// spraying — the program's own process trigger, as opposed to
    /// rapids, gun-off moves, and the approach planned in from wherever
    /// the robot stood; `brush` is `None` in a program that names none.
    /// Merged, in time order. Empty when the robot ran no toolpath: then
    /// there is no program to say when the process was on, and
    /// `spray_coat` / `paint_report` take the whole timeline as process
    /// time.
    #[pyo3(signature = (robot = None))]
    fn process_spans(&self, robot: Option<&str>) -> PyResult<Vec<(f64, f64, Option<String>)>> {
        let (index, _) = self.track_for(robot)?;
        Ok(self
            .inner
            .process_spans(index)
            .unwrap_or_default()
            .into_iter()
            .map(|s| (s.start, s.end, s.brush))
            .collect())
    }

    /// Feed adherence of a toolpath the cycle ran (`StartToolpath`).
    /// `toolpath=None` means the only one; name it when the cycle cuts
    /// several.
    #[pyo3(signature = (toolpath = None))]
    fn feed_report(&self, toolpath: Option<&str>) -> PyResult<FeedReport> {
        let mut found: Vec<(&str, usize, &botrail_scene::toolpath::FeedReport)> = Vec::new();
        for (r, track) in self.inner.robots.iter().enumerate() {
            for planned in &track.planned {
                if let (Some(name), Some(report)) = (&planned.motion, &planned.feed_report) {
                    if toolpath.is_none_or(|t| t == name) {
                        found.push((name, r, report));
                    }
                }
            }
        }
        match (found.len(), toolpath) {
            (0, Some(name)) => Err(PyValueError::new_err(format!(
                "the cycle ran no toolpath named `{name}`"
            ))),
            (0, None) => Err(PyValueError::new_err(
                "the cycle ran no toolpath (start one with bt.seq.toolpath)",
            )),
            (1, _) => {
                let (_, r, report) = found[0];
                Ok(FeedReport {
                    inner: report.clone(),
                    joint_names: self.scene.robots()[r]
                        .model
                        .actuated_joint_names()
                        .iter()
                        .map(|n| n.to_string())
                        .collect(),
                })
            }
            (_, None) => Err(PyValueError::new_err(format!(
                "the cycle ran {} toolpath moves; name one (candidates: {})",
                found.len(),
                found
                    .iter()
                    .map(|(n, _, _)| format!("`{n}`"))
                    .collect::<Vec<_>>()
                    .join(", ")
            ))),
            (_, Some(_)) => {
                // The same toolpath started twice: report the first run.
                let (_, r, report) = found[0];
                Ok(FeedReport {
                    inner: report.clone(),
                    joint_names: self.scene.robots()[r]
                        .model
                        .actuated_joint_names()
                        .iter()
                        .map(|n| n.to_string())
                        .collect(),
                })
            }
        }
    }

    /// A robot's cycle joint track as a [`Trajectory`] (CSV/JSON export,
    /// joint access). Step boundaries land in `segment_ends`.
    #[pyo3(signature = (robot = None, group = None))]
    fn robot_trajectory(&self, robot: Option<&str>, group: Option<&str>) -> PyResult<Trajectory> {
        let (index, track) = self.track_for(robot)?;
        let model = &self.scene.robots()[index].model;
        let names: Vec<String> = model
            .actuated_joint_names()
            .iter()
            .map(|n| n.to_string())
            .collect();
        let full_limits = crate::hub::traj_limits(model);
        let Some(group) = group else {
            return Ok(Trajectory {
                inner: track.trajectory.clone(),
                joint_names: names,
                segment_ends: self.inner.step_spans.iter().map(|s| s.end).collect(),
                segments: Vec::new(),
                feed_report: None,
                limits: full_limits,
            });
        };
        // One arm's slice of the cycle track: its joints, in q order.
        let g = model
            .groups()
            .into_iter()
            .find(|g| g.name == group)
            .ok_or_else(|| PyValueError::new_err(format!("unknown group `{group}`")))?;
        let pick = |v: &[f64]| g.joints.iter().map(|&qi| v[qi]).collect::<Vec<f64>>();
        Ok(Trajectory {
            inner: botrail_traj::JointTrajectory {
                times: track.trajectory.times.clone(),
                positions: track.trajectory.positions.iter().map(|q| pick(q)).collect(),
                velocities: track
                    .trajectory
                    .velocities
                    .iter()
                    .map(|v| pick(v))
                    .collect(),
            },
            joint_names: pick_names(&names, &g.joints),
            segment_ends: self.inner.step_spans.iter().map(|s| s.end).collect(),
            segments: Vec::new(),
            feed_report: None,
            limits: botrail_traj::Limits {
                velocity: pick(&full_limits.velocity),
                acceleration: pick(&full_limits.acceleration),
            },
        })
    }

    /// The sole robot's cycle track (see `robot_trajectory`; with several
    /// robots this is ambiguous — name one).
    #[getter]
    fn trajectory(&self) -> PyResult<Trajectory> {
        self.robot_trajectory(None, None)
    }

    /// Bakes the whole cycle to a USD animation layer (see
    /// `Scene.export_usd`): every robot + every obstacle, with grasped
    /// objects riding, releasing, resting — and handed over — exactly as
    /// simulated. A sole robot exports under the historical `Robot` prim;
    /// with several, each lands at `/World/<sanitized instance name>`.
    /// The extension picks the serialization: `.usda` text, `.usdc`/`.usd`
    /// binary crate at roughly half the size.
    ///
    /// `start`/`end` clip the export to a window of the cycle. A line's
    /// full run is mostly repetition — one steady-state takt carries the
    /// whole story at a fraction of the bytes, which is what makes a
    /// line recording shippable at all.
    #[pyo3(signature = (path, fps = 60.0, start = None, end = None))]
    fn export_usd(
        &self,
        path: PathBuf,
        fps: f64,
        start: Option<f64>,
        end: Option<f64>,
    ) -> PyResult<Vec<String>> {
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_else(|| "animation".to_string());
        let exported = botrail_session::usd::bake_timeline(
            &self.scene,
            &self.inner,
            &botrail_usd::export::ExportOptions {
                fps,
                ..Default::default()
            },
            start,
            end,
            &stem,
        )
        .map_err(PyValueError::new_err)?;
        botrail_usd::export::write_exported(&path, exported)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// The baked interval of the named step (assertion-friendly view of
    /// one `step_spans` row).
    fn step_span(&self, name: &str) -> PyResult<Span> {
        self.inner
            .step_spans
            .iter()
            .find(|s| s.name == name)
            .map(|s| Span {
                name: s.name.clone(),
                start: s.start,
                end: s.end,
            })
            .ok_or_else(|| {
                PyValueError::new_err(format!(
                    "unknown step `{name}` (steps: {})",
                    self.inner
                        .step_spans
                        .iter()
                        .map(|s| format!("`{}`", s.name))
                        .collect::<Vec<_>>()
                        .join(", ")
                ))
            })
    }

    /// The named waveform lane — an internal signal, a sensor, or a
    /// device's running state.
    fn signal(&self, name: &str) -> PyResult<SignalTrack> {
        self.inner
            .signals
            .iter()
            .find(|s| s.name == name)
            .map(|s| SignalTrack {
                inner: s.clone(),
                duration: self.inner.duration,
            })
            .ok_or_else(|| {
                PyValueError::new_err(format!(
                    "unknown signal `{name}` (lanes: {})",
                    self.inner
                        .signals
                        .iter()
                        .map(|s| format!("`{}`", s.name))
                        .collect::<Vec<_>>()
                        .join(", ")
                ))
            })
    }

    /// The tightest robot-to-environment approach over the cycle, sampled
    /// every `dt` seconds against the scene the timeline was baked from
    /// (carried and conveyed objects replay their baked motion; robot-robot
    /// contact is already a hard rollout error). Raises when the cell has
    /// nothing to measure.
    ///
    /// `to=[...]` measures against only those environment obstacles — each
    /// an obstacle's name or a group it sits in (`"guard"` for every
    /// `guard/...`): the clearance to a guard, apart from the fixture the
    /// tool is meant to approach. A name that matches nothing raises.
    #[pyo3(signature = (dt = 0.01, *, to = None))]
    fn min_clearance(&self, dt: f64, to: Option<Vec<String>>) -> PyResult<Clearance> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(PyValueError::new_err(format!(
                "dt must be positive, got {dt}"
            )));
        }
        if let Some(to) = &to {
            let unknown = self.scene.unmatched_obstacle_names(to);
            if !unknown.is_empty() {
                return Err(PyValueError::new_err(format!(
                    "to= names no obstacle: {}",
                    unknown.join(", ")
                )));
            }
        }
        self.scene
            .timeline_min_clearance_to(&self.inner, dt, to.as_deref())
            .map_err(|e| PyValueError::new_err(e.to_string()))?
            .map(|inner| Clearance { inner })
            .ok_or_else(|| {
                PyValueError::new_err(if to.is_some() {
                    "nothing to measure: no obstacle to= names is enabled with collision geometry"
                } else {
                    "nothing to measure: the cell has no enabled environment \
                     obstacle with collision geometry"
                })
            })
    }

    /// Names of the sequences this timeline was rolled from, in scan
    /// order — the programs `to_script` can export.
    #[getter]
    fn sequences(&self) -> Vec<String> {
        self.inner.sequences.clone()
    }

    /// Compares this bake with a controller trace (`bt.trace.load` — a
    /// CSV path / text, a `{name: [(t, value), ...]}` dict, or a `Trace`)
    /// edge by edge, by name: matched edges within `tolerance` seconds,
    /// missing ones (baked, never seen), extra ones (seen, never baked).
    /// `align_on=` names a signal whose first rising edge sets the trace's
    /// clock against the bake's; `signals=` picks the names to judge;
    /// `io=` renames binding tags to point names. Returns a
    /// `bt.trace.TraceDiff` (`ok`, `signals`, `findings()`, `to_markdown()`,
    /// `to_json()`) — the offline commissioning check.
    #[pyo3(signature = (trace, *, tolerance = 0.05, signals = None, align_on = None, io = None))]
    fn diff(
        slf: Py<Self>,
        py: Python<'_>,
        trace: Py<PyAny>,
        tolerance: f64,
        signals: Option<Vec<String>>,
        align_on: Option<String>,
        io: Option<Py<PyAny>>,
    ) -> PyResult<Py<PyAny>> {
        let module = py.import("botrail.trace")?;
        let kwargs = PyDict::new(py);
        kwargs.set_item("tolerance", tolerance)?;
        kwargs.set_item("signals", signals)?;
        kwargs.set_item("align_on", align_on)?;
        kwargs.set_item("io", io)?;
        Ok(module
            .getattr("diff")?
            .call((slf, trace), Some(&kwargs))?
            .unbind())
    }

    /// The scenario this bake ran under; `None` is the unmodified scene
    /// (`baseline`).
    #[getter]
    fn scenario(&self) -> Option<String> {
        self.inner.scenario.clone()
    }

    /// The physics engine this bake stepped under (`"rapier"`), or `None`
    /// for the purely kinematic bake. A physics bake is deterministic per
    /// machine and build — not the cross-platform bit-identity the
    /// kinematic bake guarantees.
    #[getter]
    fn physics(&self) -> Option<String> {
        self.inner.physics.clone()
    }

    /// What that physics bake lowered: `"declared"` (marked bodies only)
    /// or `"world"` (the whole cell, `bt.Physics(world=True)`); `None`
    /// on a kinematic bake.
    #[getter]
    fn physics_scope(&self) -> Option<&'static str> {
        self.inner.physics_scope.map(|scope| match scope {
            botrail_scene::rollout::PhysicsScope::Declared => "declared",
            botrail_scene::rollout::PhysicsScope::World => "world",
        })
    }

    /// Touch episodes of a physics bake, in opening order: dicts with
    /// `a`, `b` (scene names; `robot/link` for an arm part), `start`,
    /// `end` (s), `position` (world, where the touch began) and
    /// `peak_force` (N, the episode's largest total contact force).
    /// Empty on a kinematic bake. Only pairs involving a dynamic body
    /// are recorded — "part hit the stopper at t=5.6 s with 8 N" is one
    /// entry here.
    #[getter]
    fn contacts<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        self.inner
            .contacts
            .iter()
            .map(|c| {
                let d = PyDict::new(py);
                d.set_item("a", &c.a)?;
                d.set_item("b", &c.b)?;
                d.set_item("start", c.start)?;
                d.set_item("end", c.end)?;
                d.set_item("position", (c.position.x, c.position.y, c.position.z))?;
                d.set_item("peak_force", c.peak_force)?;
                Ok(d)
            })
            .collect()
    }

    /// When the object came to rest for good — the start of its trailing
    /// hold — or `None` while it was still moving (or held, or never
    /// tracked) at the horn. On a physics bake this is the moment the
    /// engine put the body to sleep for the last time.
    fn settled_at(&self, name: &str) -> Option<f64> {
        self.inner.settled_at(name)
    }

    /// Every analog input's chain at `t`: one dict per input — `name`,
    /// `unit`, `source` and `measured` (the word lane the transmitter
    /// measures and its value), `current` (mA, as the counts imply it),
    /// `raw` (the module's counts), `scaled` (what the programs read),
    /// `open` (the loop is broken) and `address` (the bound input).
    fn analog<'py>(&self, py: Python<'py>, t: f64) -> PyResult<Vec<Bound<'py, PyDict>>> {
        botrail_scene::rollout::analog_at(&self.scene, &self.inner, t)
            .into_iter()
            .map(|a| {
                let d = PyDict::new(py);
                d.set_item("name", a.name)?;
                d.set_item("unit", a.unit)?;
                d.set_item("source", a.source)?;
                d.set_item("measured", a.measured)?;
                d.set_item("current", a.current)?;
                d.set_item("raw", a.raw)?;
                d.set_item("scaled", a.scaled)?;
                d.set_item("open", a.open)?;
                d.set_item("address", a.address)?;
                Ok(d)
            })
            .collect()
    }

    /// This timeline with a controller's readings attached (the JSON of a
    /// `ReadingsMsg`: the I/O image as read from a log or by a monitor,
    /// and where it parted from the model), or with them removed
    /// (`None`). `bt.vc.monitor` attaches them; a studio shows them on
    /// the lanes and the tags.
    #[pyo3(signature = (readings = None))]
    fn with_readings(&self, readings: Option<&str>) -> PyResult<SequenceTimeline> {
        let readings = match readings {
            None => None,
            Some(text) => Some(
                serde_json::from_str::<botrail_scene::wire::ReadingsMsg>(text).map_err(|e| {
                    PyValueError::new_err(format!("readings are not a ReadingsMsg: {e}"))
                })?,
            ),
        };
        let mut inner = self.inner.clone();
        inner.readings = readings;
        Ok(SequenceTimeline {
            inner,
            scene: self.scene.clone(),
        })
    }

    /// The readings attached to this timeline as the JSON of a
    /// `ReadingsMsg`, or `None` — see `with_readings`.
    fn readings_json(&self) -> Option<String> {
        self.inner
            .readings
            .as_ref()
            .map(|r| serde_json::to_string(r).expect("wire types serialize infallibly"))
    }

    /// What every program waits on at `t`: one dict per program standing
    /// in a step — `program`, `step`, `flat` (the step's index on the SFC
    /// chart and the ladder), `since`, and `exits` in authored order, each
    /// `{condition, holds, unmet}` with the contacts that do not conduct:
    /// `{condition, kind, name, level, remaining, point, address}` (the
    /// I/O point the program reads there and its bound address). Programs
    /// not started or already ended are left out. Levels and timers are
    /// read from the recorded lanes; an edge conducts at the instant it
    /// fires.
    fn waiting<'py>(&self, py: Python<'py>, t: f64) -> PyResult<Vec<Bound<'py, PyDict>>> {
        botrail_scene::rollout::waiting_at(&self.scene, &self.inner, t)
            .into_iter()
            .map(|w| {
                let d = PyDict::new(py);
                d.set_item("program", w.program)?;
                d.set_item("step", w.step)?;
                d.set_item("flat", w.flat)?;
                d.set_item("since", w.since)?;
                let exits = w
                    .exits
                    .into_iter()
                    .map(|e| {
                        let x = PyDict::new(py);
                        x.set_item("condition", e.condition)?;
                        x.set_item("holds", e.holds)?;
                        let unmet = e
                            .unmet
                            .into_iter()
                            .map(|l| {
                                let c = PyDict::new(py);
                                c.set_item("condition", l.condition)?;
                                c.set_item("kind", l.kind)?;
                                c.set_item("name", l.name)?;
                                c.set_item("level", l.level)?;
                                c.set_item("remaining", l.remaining)?;
                                c.set_item("point", l.point)?;
                                c.set_item("address", l.address)?;
                                Ok(c)
                            })
                            .collect::<PyResult<Vec<_>>>()?;
                        x.set_item("unmet", unmet)?;
                        Ok(x)
                    })
                    .collect::<PyResult<Vec<_>>>()?;
                d.set_item("exits", exits)?;
                Ok(d)
            })
            .collect()
    }

    /// Every step's stay on the timeline, in order, with the exit that let
    /// the program on: dicts with `program`, `step`, `flat`, `start`,
    /// `end`, `waited` and `released_by` (the condition in PLC vocabulary
    /// — `↑part_at_pick`, `0.50s`, `done ▶to_pick` — or `None` when the
    /// run ended in the step). Summed per `released_by`, it is where the
    /// cycle's time went.
    fn waits<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        botrail_scene::rollout::wait_spans(&self.scene, &self.inner)
            .into_iter()
            .map(|w| {
                let d = PyDict::new(py);
                d.set_item("program", w.program)?;
                d.set_item("step", w.step)?;
                d.set_item("flat", w.flat)?;
                d.set_item("start", w.start)?;
                d.set_item("end", w.end)?;
                d.set_item("waited", w.end - w.start)?;
                d.set_item("released_by", w.released_by)?;
                Ok(d)
            })
            .collect()
    }

    /// Stretches where a running conveyor drove under a tracked object
    /// that made almost no progress along the belt — a queue seating
    /// against its stopper (by design) or a genuine jam (not): dicts
    /// with `object`, `device`, `start`, `end`. The detector reports
    /// arrest; only the author knows intent.
    fn conveyor_stalls<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, PyDict>>> {
        self.inner
            .conveyor_stalls(&self.scene)
            .into_iter()
            .map(|stall| {
                let d = PyDict::new(py);
                d.set_item("object", stall.object)?;
                d.set_item("device", stall.device)?;
                d.set_item("start", stall.start)?;
                d.set_item("end", stall.end)?;
                Ok(d)
            })
            .collect()
    }

    /// Every grasp this bake performed — one dict per attach…release
    /// stretch, annotated from the physics contact record and checked
    /// against what numbers are at hand. Fields: `object`, `robot`,
    /// `link`, `start`, `end`, `held_to_end`, `touched` (tool link →
    /// peak contact force N around the attach; empty on a kinematic
    /// bake), `released_touching` (the release happened inside the
    /// squeeze — author "open, then detach"), `mass_kg` (as the bake
    /// resolved it; `None` without physics authoring), `max_accel`
    /// (largest carry acceleration, m/s²), `slip_m` (how far the part
    /// strayed from riding its carrier — friction holds under a gripper
    /// drive only, `None` on welds), and `checks`:
    ///
    /// * `touch` — at least `min_touches` distinct tool links touching at
    ///   the attach (`skip` on a kinematic bake).
    /// * `release` — `warn` when released inside the squeeze.
    /// * `payload` — grasped mass ≤ `payload_kg`, when both are known.
    /// * `grip_force` — `grip_force_n × mu × touching surfaces ≥ mass ×
    ///   (g + max_accel) × safety_factor`, when force, mu, and mass are
    ///   known (on a kinematic bake two surfaces are assumed).
    /// * `hold` — a friction hold's measured `slip_m` stays within
    ///   `max_slip_m` (`skip` on welds and kinematic bakes).
    ///
    /// The numbers default from what the cell already knows: a catalog
    /// gripper welded on with `attach_tool` supplies `grip_force_n` (its
    /// `grip_force_min_n` — the weakest stated setting — else
    /// `grip_force_max_n`) and `payload_kg` from its own specs, and `mu`
    /// defaults to the most slippery authored pairing of the touching
    /// links' materials and the part's (min rule — conservative for a
    /// holding check). Explicit arguments always win; the values used are
    /// reported back as `grip_force_n` / `payload_limit_kg` / `mu`.
    #[pyo3(signature = (min_touches = 2, grip_force_n = None, mu = None, payload_kg = None, safety_factor = 2.0, max_slip_m = 0.01))]
    #[allow(clippy::too_many_arguments)]
    fn grasp_report<'py>(
        &self,
        py: Python<'py>,
        min_touches: usize,
        grip_force_n: Option<f64>,
        mu: Option<f64>,
        payload_kg: Option<f64>,
        safety_factor: f64,
        max_slip_m: f64,
    ) -> PyResult<Vec<Bound<'py, PyDict>>> {
        let physics = self.inner.physics.is_some();
        self.inner
            .grasp_episodes(&self.scene)
            .into_iter()
            .map(|ep| {
                let robot_index = self.scene.robots().iter().position(|r| r.name == ep.robot);
                let tool_specs = robot_index
                    .map(|r| botrail_scene::grasp::gripper_tool_specs(&self.scene, r))
                    .unwrap_or_default();
                let spec = |key: &str| {
                    tool_specs
                        .iter()
                        .find(|(name, _)| name == key)
                        .map(|(_, value)| *value)
                };
                let grip_force_n = grip_force_n
                    .or_else(|| spec("grip_force_min_n"))
                    .or_else(|| spec("grip_force_max_n"));
                let payload_kg = payload_kg.or_else(|| spec("payload_kg"));
                let mu = mu.or_else(|| {
                    if ep.touched.is_empty() {
                        return None;
                    }
                    let r = robot_index?;
                    let sr = &self.scene.robots()[r];
                    let part_mu = self
                        .scene
                        .resolved_body_props(&ep.object)
                        .map(|p| p.material.friction)
                        .unwrap_or(0.5);
                    let finger_mu = ep
                        .touched
                        .iter()
                        .map(|(link, _)| {
                            sr.model
                                .link_index(link)
                                .and_then(|i| self.scene.link_material(r, i))
                                .map(|m| m.friction)
                                .unwrap_or(0.5)
                        })
                        .fold(f64::INFINITY, f64::min);
                    Some(part_mu.min(finger_mu))
                });
                let d = PyDict::new(py);
                d.set_item("object", &ep.object)?;
                d.set_item("robot", &ep.robot)?;
                d.set_item("link", &ep.link)?;
                d.set_item("start", ep.start)?;
                d.set_item("end", ep.end)?;
                d.set_item("held_to_end", ep.held_to_end)?;
                let touched = PyDict::new(py);
                for (link, force) in &ep.touched {
                    touched.set_item(link, force)?;
                }
                d.set_item("touched", touched)?;
                d.set_item("released_touching", ep.released_touching)?;
                d.set_item("mass_kg", ep.mass_kg)?;
                d.set_item("max_accel", ep.max_accel)?;
                d.set_item("slip_m", ep.slip_max)?;
                // The numbers the checks actually used (argument, else
                // catalog/scene derived, else None = check skipped).
                d.set_item("grip_force_n", grip_force_n)?;
                d.set_item("payload_limit_kg", payload_kg)?;
                d.set_item("mu", mu)?;

                let checks = PyDict::new(py);
                checks.set_item(
                    "touch",
                    if !physics {
                        "skip"
                    } else if ep.touched.len() >= min_touches {
                        "pass"
                    } else {
                        "fail"
                    },
                )?;
                checks.set_item(
                    "release",
                    if ep.held_to_end {
                        "skip"
                    } else if ep.released_touching {
                        "warn"
                    } else {
                        "pass"
                    },
                )?;
                checks.set_item(
                    "payload",
                    match (payload_kg, ep.mass_kg) {
                        (Some(limit), Some(mass)) => {
                            if mass <= limit {
                                "pass"
                            } else {
                                "fail"
                            }
                        }
                        _ => "skip",
                    },
                )?;
                checks.set_item(
                    "grip_force",
                    match (grip_force_n, mu, ep.mass_kg) {
                        (Some(force), Some(mu), Some(mass)) => {
                            let surfaces = if physics { ep.touched.len() } else { 2 };
                            let held = force * mu * surfaces as f64;
                            let required = mass * (9.81 + ep.max_accel) * safety_factor;
                            if held >= required {
                                "pass"
                            } else {
                                "fail"
                            }
                        }
                        _ => "skip",
                    },
                )?;
                checks.set_item(
                    "hold",
                    match ep.slip_max {
                        Some(slip) if slip <= max_slip_m => "pass",
                        Some(_) => "fail",
                        None => "skip",
                    },
                )?;
                d.set_item("checks", checks)?;
                Ok(d)
            })
            .collect()
    }

    /// The path the bake took through branching steps, in resolution
    /// order: `(sequence, step name, arm index)`. Untaken arms have no
    /// spans — this is how a timeline says which way it went.
    #[getter]
    fn branches(&self) -> Vec<(String, String, usize)> {
        self.inner
            .branches
            .iter()
            .map(|b| (b.sequence.clone(), b.step.clone(), b.arm))
            .collect()
    }

    /// Renders one program of this timeline as a vendor robot script —
    /// the same steps that drove the simulation, with real I/O: `inputs`
    /// maps signal/device/robot names to digital input ports (level
    /// waits), `outputs` maps signal/device names to digital output ports
    /// (coil writes). Timers become sleeps; moves are the rollout's own
    /// planned sparse paths.
    ///
    /// The program is named after the sequence (`name` overrides). The
    /// sequence must drive exactly one robot — a multi-robot cell exports
    /// one script per program. Approximations (unmapped device commands,
    /// waits that ran beside a move in simulation) are raised as Python
    /// warnings; what cannot be expressed at all (`any_of` waits,
    /// conveyor tracking) raises `ValueError`. `rtde=True` addresses the
    /// I/O as the controller's general-purpose bit registers (UR:
    /// `read_input_boolean_register` / `write_output_boolean_register`,
    /// the registers a `bt.vc.ursim` link drives) instead of the standard
    /// digital I/O — the ports are then register indices
    /// (`bt.io.ur_registers()`).
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (sequence = None, dialect = "urscript", name = None,
        inputs = None, outputs = None, speed_scale = 1.0, blend_radius = 0.0,
        tcp_speed = 0.25, tcp_accel = 1.2, move_to_start = true, rtde = false, node = None, io = None,
        group = None))]
    fn to_script(
        &self,
        py: Python<'_>,
        sequence: Option<&str>,
        dialect: &str,
        name: Option<&str>,
        inputs: Option<std::collections::HashMap<String, u32>>,
        outputs: Option<std::collections::HashMap<String, u32>>,
        speed_scale: f64,
        blend_radius: f64,
        tcp_speed: f64,
        tcp_accel: f64,
        move_to_start: bool,
        rtde: bool,
        node: Option<&str>,
        io: Option<PyRef<'_, IoMap>>,
        group: Option<&str>,
    ) -> PyResult<String> {
        let backend = botrail_export::backend(dialect).ok_or_else(|| {
            PyValueError::new_err(format!(
                "unknown dialect {dialect:?} (available: {})",
                botrail_export::DIALECTS.join(", ")
            ))
        })?;
        let io = project_io(
            &self.scene,
            &self.inner,
            sequence,
            node,
            io.as_deref(),
            inputs,
            outputs,
        )?;
        let options = botrail_export::ProgramOptions {
            speed_scale,
            blend_radius,
            tcp_speed,
            tcp_accel,
            move_to_start,
            io_registers: rtde,
        };
        let out = botrail_scene::script::sequence_program(
            &self.scene,
            &self.inner,
            sequence,
            &io,
            &options,
            group,
        )
        .map_err(PyValueError::new_err)?;
        for warning in &out.warnings {
            let message = std::ffi::CString::new(warning.as_str())
                .unwrap_or_else(|_| std::ffi::CString::new("sequence export warning").unwrap());
            PyErr::warn(
                py,
                &py.get_type::<pyo3::exceptions::PyUserWarning>(),
                &message,
                2,
            )?;
        }
        let mut program = out.program;
        if let Some(name) = name {
            program.name = name.to_string();
        }
        backend
            .emit(&program)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Intervals a robot was driven by a motion, ramp or toolpath,
    /// merged where they touch — the "busy" contact a robot controller
    /// would show a PLC, synthesized from the bake (a robot has no signal
    /// lane). Robot defaults to the scene's first.
    #[pyo3(signature = (robot = None))]
    fn robot_busy(&self, robot: Option<&str>) -> PyResult<Vec<(f64, f64)>> {
        let (_, track) = self.track_for(robot)?;
        Ok(botrail_scene::handshake::robot_busy(&self.inner, &track.name).unwrap_or_default())
    }

    /// The handshake specification of this bake as Markdown: every line
    /// between controllers — handshake signals, robot start / done /
    /// program handshakes, device command and in-position lines — with
    /// direction, both ends (node and channel when bound), the steps that
    /// write and wait on it, and its waveform (high spans, or the robot's
    /// start pulses and busy spans). The draft of the robot ⇔ PLC
    /// interface sheet, per scenario. `io=` projects a newer assignment
    /// onto a bake made before the wiring.
    #[pyo3(signature = (io = None))]
    fn handshake_spec(&self, io: Option<PyRef<'_, IoMap>>) -> PyResult<String> {
        let owned;
        let scene = match io {
            Some(io) => {
                let mut s = self.scene.clone();
                s.set_io_map(io.inner.clone()).map_err(scene_err)?;
                owned = s;
                &owned
            }
            None => &self.scene,
        };
        botrail_scene::handshake::render_handshake_spec(scene, &self.inner)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Writes `handshake_spec()` to `path` (Markdown).
    #[pyo3(signature = (path, io = None))]
    fn export_handshake_spec(&self, path: PathBuf, io: Option<PyRef<'_, IoMap>>) -> PyResult<()> {
        let text = self.handshake_spec(io)?;
        std::fs::write(&path, text)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    /// Writes `to_script` output to `path` (see there for the semantics).
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (path, sequence = None, dialect = "urscript", name = None,
        inputs = None, outputs = None, speed_scale = 1.0, blend_radius = 0.0,
        tcp_speed = 0.25, tcp_accel = 1.2, move_to_start = true, rtde = false, node = None, io = None,
        group = None))]
    fn export_script(
        &self,
        py: Python<'_>,
        path: PathBuf,
        sequence: Option<&str>,
        dialect: &str,
        name: Option<&str>,
        inputs: Option<std::collections::HashMap<String, u32>>,
        outputs: Option<std::collections::HashMap<String, u32>>,
        speed_scale: f64,
        blend_radius: f64,
        tcp_speed: f64,
        tcp_accel: f64,
        move_to_start: bool,
        rtde: bool,
        node: Option<&str>,
        io: Option<PyRef<'_, IoMap>>,
        group: Option<&str>,
    ) -> PyResult<()> {
        let script = self.to_script(
            py,
            sequence,
            dialect,
            name,
            inputs,
            outputs,
            speed_scale,
            blend_radius,
            tcp_speed,
            tcp_accel,
            move_to_start,
            rtde,
            node,
            io,
            group,
        )?;
        std::fs::write(&path, script)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }
}

/// A scenario sweep's results: one deterministic timeline per scenario
/// that completed, per-scenario failures, and branch coverage over the
/// whole set — the cell's test-case matrix as one object.
#[pyclass(frozen, module = "botrail._core")]
struct ScenarioRuns {
    /// `(scenario, timeline)` in run order (`baseline` first by default).
    runs: Vec<(String, Py<SequenceTimeline>)>,
    failures: Vec<(String, String)>,
    /// Authored-content snapshot (sequences for coverage).
    scene: botrail_scene::Scene,
}

#[pymethods]
impl ScenarioRuns {
    /// Scenarios that completed, in run order.
    #[getter]
    fn names(&self) -> Vec<String> {
        self.runs.iter().map(|(name, _)| name.clone()).collect()
    }

    /// `{scenario: error}` for the runs that failed — a bad delta, a plan
    /// failure, or a timeout, with the rollout's own diagnosis.
    #[getter]
    fn errors<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        for (name, error) in &self.failures {
            out.set_item(name, error)?;
        }
        Ok(out)
    }

    /// `{scenario: cycle time}` for the completed runs.
    #[getter]
    fn durations<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        for (name, timeline) in &self.runs {
            out.set_item(name, timeline.borrow(py).inner.duration)?;
        }
        Ok(out)
    }

    fn __len__(&self) -> usize {
        self.runs.len()
    }

    fn __contains__(&self, name: &str) -> bool {
        self.runs.iter().any(|(n, _)| n == name)
    }

    fn __getitem__(&self, py: Python<'_>, name: &str) -> PyResult<Py<SequenceTimeline>> {
        if let Some((_, timeline)) = self.runs.iter().find(|(n, _)| n == name) {
            return Ok(timeline.clone_ref(py));
        }
        if let Some((_, error)) = self.failures.iter().find(|(n, _)| n == name) {
            return Err(pyo3::exceptions::PyKeyError::new_err(format!(
                "scenario `{name}` failed: {error}"
            )));
        }
        Err(pyo3::exceptions::PyKeyError::new_err(format!(
            "unknown scenario `{name}` (ran: {})",
            self.names().join(", ")
        )))
    }

    /// `(scenario, timeline)` pairs in run order.
    fn items(&self, py: Python<'_>) -> Vec<(String, Py<SequenceTimeline>)> {
        self.runs
            .iter()
            .map(|(name, timeline)| (name.clone(), timeline.clone_ref(py)))
            .collect()
    }

    /// Branch arms *no* run in this set took, as `(sequence, step, arm,
    /// condition)` rows in authoring order — empty means every authored
    /// path was exercised. The condition is the arm's guard in the
    /// authoring vocabulary, so each row says which scenario is missing.
    fn uncovered_arms(&self, py: Python<'_>) -> PyResult<Vec<(String, String, usize, String)>> {
        let borrowed: Vec<PyRef<'_, SequenceTimeline>> =
            self.runs.iter().map(|(_, t)| t.borrow(py)).collect();
        let timelines: Vec<&botrail_scene::rollout::SequenceTimeline> =
            borrowed.iter().map(|t| &t.inner).collect();
        let uncovered = botrail_scene::rollout::arm_coverage(&self.scene, &timelines)
            .map_err(PyValueError::new_err)?;
        Ok(uncovered
            .into_iter()
            .map(|u| (u.sequence, u.step, u.arm, u.condition))
            .collect())
    }

    /// `{scenario: Clearance}` — the tightest robot-to-environment
    /// approach of every completed run, so the whole matrix (skipped-arm
    /// paths included, via the scenarios that take them) gets margin
    /// checked, not just the happy path.
    #[pyo3(signature = (dt = 0.01))]
    fn min_clearances<'py>(&self, py: Python<'py>, dt: f64) -> PyResult<Bound<'py, PyDict>> {
        if !(dt.is_finite() && dt > 0.0) {
            return Err(PyValueError::new_err(format!(
                "dt must be positive, got {dt}"
            )));
        }
        let out = PyDict::new(py);
        for (name, timeline) in &self.runs {
            let timeline = timeline.borrow(py);
            let clearance = timeline
                .scene
                .timeline_min_clearance(&timeline.inner, dt)
                .map_err(|e| PyValueError::new_err(e.to_string()))?
                .map(|inner| Clearance { inner })
                .ok_or_else(|| {
                    PyValueError::new_err(
                        "nothing to measure: the cell has no enabled environment \
                         obstacle with collision geometry",
                    )
                })?;
            out.set_item(name, clearance.into_pyobject(py)?)?;
        }
        Ok(out)
    }

    /// Renders one program from the whole sweep as a vendor robot script
    /// — every branch arm included: the primary run (default: the first,
    /// i.e. `baseline`) supplies the shared path, and an arm it skipped
    /// is spliced in from the run that took it. That splice is refused
    /// when the donor reached the branch at a different configuration
    /// (the scenario changed the path *before* the branch), and a
    /// straight-line move right after arms that rejoin apart raises a
    /// warning — see `SequenceTimeline.to_script` for the I/O wiring and
    /// the rest of the semantics.
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (sequence = None, dialect = "urscript", name = None, primary = None,
        inputs = None, outputs = None, speed_scale = 1.0, blend_radius = 0.0,
        tcp_speed = 0.25, tcp_accel = 1.2, move_to_start = true, rtde = false, node = None, io = None,
        group = None))]
    fn to_script(
        &self,
        py: Python<'_>,
        sequence: Option<&str>,
        dialect: &str,
        name: Option<&str>,
        primary: Option<&str>,
        inputs: Option<std::collections::HashMap<String, u32>>,
        outputs: Option<std::collections::HashMap<String, u32>>,
        speed_scale: f64,
        blend_radius: f64,
        tcp_speed: f64,
        tcp_accel: f64,
        move_to_start: bool,
        rtde: bool,
        node: Option<&str>,
        io: Option<PyRef<'_, IoMap>>,
        group: Option<&str>,
    ) -> PyResult<String> {
        if self.runs.is_empty() {
            return Err(PyValueError::new_err(
                "no completed runs to export (every scenario failed — see .errors)",
            ));
        }
        let backend = botrail_export::backend(dialect).ok_or_else(|| {
            PyValueError::new_err(format!(
                "unknown dialect {dialect:?} (available: {})",
                botrail_export::DIALECTS.join(", ")
            ))
        })?;
        let lead = match primary {
            Some(primary) => self
                .runs
                .iter()
                .position(|(n, _)| n == primary)
                .ok_or_else(|| {
                    PyValueError::new_err(format!(
                        "unknown primary scenario `{primary}` (ran: {})",
                        self.names().join(", ")
                    ))
                })?,
            None => 0,
        };
        let borrowed: Vec<PyRef<'_, SequenceTimeline>> =
            self.runs.iter().map(|(_, t)| t.borrow(py)).collect();
        let io = project_io(
            &self.scene,
            &borrowed[lead].inner,
            sequence,
            node,
            io.as_deref(),
            inputs,
            outputs,
        )?;
        let options = botrail_export::ProgramOptions {
            speed_scale,
            blend_radius,
            tcp_speed,
            tcp_accel,
            move_to_start,
            io_registers: rtde,
        };
        let mut ordered: Vec<(&str, &botrail_scene::rollout::SequenceTimeline)> =
            vec![(self.runs[lead].0.as_str(), &borrowed[lead].inner)];
        for (i, (scenario, _)) in self.runs.iter().enumerate() {
            if i != lead {
                ordered.push((scenario.as_str(), &borrowed[i].inner));
            }
        }
        let out = botrail_scene::script::merged_sequence_program(
            &self.scene,
            &ordered,
            sequence,
            &io,
            &options,
            group,
        )
        .map_err(PyValueError::new_err)?;
        for warning in &out.warnings {
            let message = std::ffi::CString::new(warning.as_str())
                .unwrap_or_else(|_| std::ffi::CString::new("sequence export warning").unwrap());
            PyErr::warn(
                py,
                &py.get_type::<pyo3::exceptions::PyUserWarning>(),
                &message,
                2,
            )?;
        }
        let mut program = out.program;
        if let Some(name) = name {
            program.name = name.to_string();
        }
        backend
            .emit(&program)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// Writes `to_script` output to `path` (see there for the semantics).
    #[allow(clippy::too_many_arguments)]
    #[pyo3(signature = (path, sequence = None, dialect = "urscript", name = None,
        primary = None, inputs = None, outputs = None, speed_scale = 1.0,
        blend_radius = 0.0, tcp_speed = 0.25, tcp_accel = 1.2, move_to_start = true,
        rtde = false, node = None, io = None, group = None))]
    fn export_script(
        &self,
        py: Python<'_>,
        path: PathBuf,
        sequence: Option<&str>,
        dialect: &str,
        name: Option<&str>,
        primary: Option<&str>,
        inputs: Option<std::collections::HashMap<String, u32>>,
        outputs: Option<std::collections::HashMap<String, u32>>,
        speed_scale: f64,
        blend_radius: f64,
        tcp_speed: f64,
        tcp_accel: f64,
        move_to_start: bool,
        rtde: bool,
        node: Option<&str>,
        io: Option<PyRef<'_, IoMap>>,
        group: Option<&str>,
    ) -> PyResult<()> {
        let script = self.to_script(
            py,
            sequence,
            dialect,
            name,
            primary,
            inputs,
            outputs,
            speed_scale,
            blend_radius,
            tcp_speed,
            tcp_accel,
            move_to_start,
            rtde,
            node,
            io,
            group,
        )?;
        std::fs::write(&path, script)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    fn __repr__(&self) -> String {
        format!(
            "ScenarioRuns({} run{}, {} failure{})",
            self.runs.len(),
            if self.runs.len() == 1 { "" } else { "s" },
            self.failures.len(),
            if self.failures.len() == 1 { "" } else { "s" },
        )
    }
}

/// One step's baked interval on a timeline.
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct Span {
    name: String,
    start: f64,
    end: f64,
}

#[pymethods]
impl Span {
    /// Step name.
    #[getter]
    fn name(&self) -> String {
        self.name.clone()
    }

    /// Start time in seconds.
    #[getter]
    fn start(&self) -> f64 {
        self.start
    }

    /// End time in seconds.
    #[getter]
    fn end(&self) -> f64 {
        self.end
    }

    /// `end - start`.
    #[getter]
    fn duration(&self) -> f64 {
        self.end - self.start
    }

    fn __repr__(&self) -> String {
        format!(
            "Span('{}', {:.3}s..{:.3}s)",
            self.name, self.start, self.end
        )
    }
}

/// A signal/sensor/device waveform lane on a baked timeline.
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct SignalTrack {
    inner: botrail_scene::rollout::BoolTrack,
    duration: f64,
}

#[pymethods]
impl SignalTrack {
    /// Lane name.
    #[getter]
    fn name(&self) -> String {
        self.inner.name.clone()
    }

    /// Where the lane comes from: `"signal"` (internal relay, or a lane
    /// synthesized under a signal's name), `"sensor"` (input) or
    /// `"device"` (running / moving output).
    #[getter]
    fn kind(&self) -> String {
        self.inner.kind.as_str().to_string()
    }

    /// `(time, new value)` edges, starting with `(0, initial)`.
    #[getter]
    fn edges(&self) -> Vec<(f64, bool)> {
        self.inner.edges.clone()
    }

    /// The level at time `t`.
    fn value_at(&self, t: f64) -> bool {
        self.inner.value_at(t)
    }

    /// Times the lane turns ON (the initial level at 0 is not an edge).
    fn rising_edges(&self) -> Vec<f64> {
        self.inner
            .edges
            .windows(2)
            .filter(|w| !w[0].1 && w[1].1)
            .map(|w| w[1].0)
            .collect()
    }

    /// Times the lane turns OFF.
    fn falling_edges(&self) -> Vec<f64> {
        self.inner
            .edges
            .windows(2)
            .filter(|w| w[0].1 && !w[1].1)
            .map(|w| w[1].0)
            .collect()
    }

    /// `(start, end)` intervals the lane is ON; an interval still open at
    /// the cycle end closes at `duration`.
    fn high_spans(&self) -> Vec<(f64, f64)> {
        let mut spans = Vec::new();
        let mut on_since: Option<f64> = None;
        for &(t, v) in &self.inner.edges {
            match (on_since, v) {
                (None, true) => on_since = Some(t),
                (Some(t0), false) => {
                    spans.push((t0, t));
                    on_since = None;
                }
                _ => {}
            }
        }
        if let Some(t0) = on_since {
            spans.push((t0, self.duration));
        }
        spans
    }

    /// Total ON time over the cycle.
    fn high_total(&self) -> f64 {
        self.high_spans().iter().map(|(a, b)| b - a).sum()
    }

    fn __repr__(&self) -> String {
        format!(
            "SignalTrack('{}', {} rising, on {:.3}s of {:.3}s)",
            self.inner.name,
            self.rising_edges().len(),
            self.high_total(),
            self.duration
        )
    }
}

/// The `noise=`/`seed=` pair of the scan APIs as the scan engine's
/// setting — `0.0` is the noiseless engine path, negatives and NaN are
/// authoring mistakes worth naming.
fn scan_noise(noise: f64, seed: u64) -> PyResult<Option<botrail_scene::scan::ScanNoise>> {
    if noise < 0.0 || noise.is_nan() {
        return Err(PyValueError::new_err(format!(
            "noise is a 1-sigma range error in meters — need >= 0, got {noise}"
        )));
    }
    Ok((noise > 0.0).then_some(botrail_scene::scan::ScanNoise { sigma: noise, seed }))
}

/// One simulated laser sweep — the collider truth: one ray per beam
/// against the scene's collision shapes (obstacles and robot links), so
/// what it sees is exactly what the cell can hit. Deterministic and
/// headless (design/design-lidar.md 判断 L5).
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct ScanFrame {
    inner: botrail_scene::scan::LidarScan,
    lidar: String,
    min_range: f64,
    max_range: f64,
}

#[pymethods]
impl ScanFrame {
    /// The scanned lidar's name.
    #[getter]
    fn lidar(&self) -> String {
        self.lidar.clone()
    }

    /// Beam angles, degrees in the scan frame (0 = +X, CCW toward +Y).
    /// A multi-channel scanner is ring-major: the full azimuth grid of
    /// the lowest ring first, then the next ring up.
    #[getter]
    fn angles(&self) -> Vec<f64> {
        self.inner.angles.clone()
    }

    /// Beam elevations, degrees above the scan plane — all zero for a
    /// planar scanner, one value per ring for a 3D one (parallel to
    /// `angles`).
    #[getter]
    fn elevations(&self) -> Vec<f64> {
        self.inner.elevations.clone()
    }

    /// Nearest hit per beam, meters; `0.0` = no return (nothing inside
    /// the measuring band).
    #[getter]
    fn ranges(&self) -> Vec<f64> {
        self.inner.ranges.clone()
    }

    /// What each beam hit: an obstacle name, `"robot/link"` for a robot
    /// link, `None` for no return.
    #[getter]
    fn hits(&self) -> Vec<Option<String>> {
        self.inner.hits.clone()
    }

    /// Scanner world position at capture.
    #[getter]
    fn position(&self) -> (f64, f64, f64) {
        let t = self.inner.pose.translation;
        (t.x, t.y, t.z)
    }

    /// Scanner world orientation at capture (x, y, z, w).
    #[getter]
    fn quaternion(&self) -> (f64, f64, f64, f64) {
        let q = self.inner.pose.rotation.coords;
        (q.x, q.y, q.z, q.w)
    }

    /// The measuring band `[min, max]`, meters.
    #[getter]
    fn range(&self) -> (f64, f64) {
        (self.min_range, self.max_range)
    }

    /// The baked-cycle instant this sweep was taken at; `None` for a
    /// sweep of the scene as authored.
    #[getter]
    fn t(&self) -> Option<f64> {
        self.inner.t
    }

    /// Hit points of the valid beams, world frame (or the scan frame
    /// with `world=False`: the scan plane is z=0 there). `stride` thins
    /// the beams.
    #[pyo3(signature = (world = true, stride = 1))]
    fn points(&self, world: bool, stride: usize) -> Vec<(f64, f64, f64)> {
        self.inner
            .points(world, stride)
            .into_iter()
            .map(|p| (p.x, p.y, p.z))
            .collect()
    }

    /// Writes the valid hit points as a binary little-endian PLY (world
    /// frame) — the same shape the depth capture's point clouds use.
    #[pyo3(signature = (path, stride = 1))]
    fn save_ply(&self, path: std::path::PathBuf, stride: usize) -> PyResult<()> {
        use std::io::Write;
        let points = self.points(true, stride);
        let mut data = Vec::with_capacity(128 + points.len() * 12);
        write!(
            data,
            "ply\nformat binary_little_endian 1.0\nelement vertex {}\n\
             property float x\nproperty float y\nproperty float z\nend_header\n",
            points.len()
        )
        .expect("in-memory write");
        for (x, y, z) in &points {
            for v in [*x as f32, *y as f32, *z as f32] {
                data.extend_from_slice(&v.to_le_bytes());
            }
        }
        std::fs::write(&path, data)
            .map_err(|e| PyValueError::new_err(format!("write {}: {e}", path.display())))
    }

    fn __repr__(&self) -> String {
        let valid = self.inner.ranges.iter().filter(|r| **r > 0.0).count();
        // Ring-major layout: elevation changes exactly at ring seams.
        let rings = 1 + self
            .inner
            .elevations
            .windows(2)
            .filter(|w| w[0] != w[1])
            .count();
        if rings > 1 {
            format!(
                "ScanFrame('{}', {} rings x {} beams, {} returns)",
                self.lidar,
                rings,
                self.inner.ranges.len() / rings,
                valid
            )
        } else {
            format!(
                "ScanFrame('{}', {} beams, {} returns)",
                self.lidar,
                self.inner.ranges.len(),
                valid
            )
        }
    }
}

/// The tightest robot-to-environment approach on a timeline. Compares and
/// converts like its `distance`, so `assert tl.min_clearance() >= 0.005`
/// reads directly — and its repr names the time (and touching pair) when
/// the assertion fires.
/// A channel dict — flat (`{"id", "kind", "port", "address", "voltage",
/// "logic"}`, what `bt.io` templates build) or the serialized form with a
/// nested `electrical`.
fn channel_from_py(obj: &Bound<'_, PyAny>) -> PyResult<botrail_scene::iomap::IoChannel> {
    use botrail_scene::iomap::{ChannelKind, Electrical, IoChannel, Logic};
    let dict = obj.downcast::<PyDict>().map_err(|_| {
        PyValueError::new_err("channels= is a list of dicts (see bt.io.di8 / bt.io.ur_standard)")
    })?;
    let get = |key: &str| -> PyResult<Option<Bound<'_, PyAny>>> { dict.get_item(key) };
    let id: String = get("id")?
        .ok_or_else(|| PyValueError::new_err("channel dict needs an \"id\""))?
        .extract()?;
    let kind_s: String = get("kind")?
        .ok_or_else(|| PyValueError::new_err(format!("channel {id:?} needs a \"kind\"")))?
        .extract()?;
    let kind = ChannelKind::parse(&kind_s).ok_or_else(|| {
        PyValueError::new_err(format!(
            "channel {id:?}: unknown kind {kind_s:?} (di, do, ai, ao, safe_di, safe_do, word)"
        ))
    })?;
    let port: Option<u32> = match get("port")? {
        Some(v) if !v.is_none() => Some(v.extract()?),
        _ => None,
    };
    let address: Option<String> = match get("address")? {
        Some(v) if !v.is_none() => Some(v.extract()?),
        _ => None,
    };
    let (mut voltage, mut logic): (Option<f64>, Option<Logic>) = (None, None);
    if let Some(e) = get("electrical")? {
        if let Ok(e) = e.downcast::<PyDict>() {
            if let Some(v) = e.get_item("voltage")? {
                if !v.is_none() {
                    voltage = Some(v.extract()?);
                }
            }
            if let Some(l) = e.get_item("logic")? {
                if !l.is_none() {
                    let l: String = l.extract()?;
                    logic = Logic::parse(&l);
                }
            }
        }
    }
    if let Some(v) = get("voltage")? {
        if !v.is_none() {
            voltage = Some(v.extract()?);
        }
    }
    if let Some(l) = get("logic")? {
        if !l.is_none() {
            let l: String = l.extract()?;
            logic = Some(Logic::parse(&l).ok_or_else(|| {
                PyValueError::new_err(format!("channel {id:?}: unknown logic {l:?} (pnp, npn)"))
            })?);
        }
    }
    let electrical = if voltage.is_some() || logic.is_some() {
        Some(Electrical { voltage, logic })
    } else {
        None
    };
    let unit: Option<String> = match get("unit")? {
        Some(v) if !v.is_none() => {
            let u: String = v.extract()?;
            if botrail_scene::iomap::unit_scale(&u).is_none() {
                return Err(PyValueError::new_err(format!(
                    "channel {id:?}: unit {u:?} is not one the exchange can scale by (m, cm, mm, 0.1mm, 0.01mm, um, m/s, mm/s, mm/min, deg, 0.1deg)"
                )));
            }
            Some(u)
        }
        _ => None,
    };
    Ok(IoChannel {
        id,
        kind,
        port,
        address,
        electrical,
        unit,
    })
}

/// A word lane of a baked timeline: a number as a step function — an
/// encoder's travel (`feed.encoder`, REAL), an identification reader's
/// word (`reader.id`, INT).
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct WordTrack {
    inner: botrail_scene::rollout::WordTrack,
    duration: f64,
}

#[pymethods]
impl WordTrack {
    /// Lane label, `name.aspect`.
    #[getter]
    fn name(&self) -> String {
        self.inner.name.clone()
    }

    /// Where the lane comes from: `"sensor"` (a reader, an encoder).
    #[getter]
    fn kind(&self) -> String {
        self.inner.kind.as_str().to_string()
    }

    /// `True` for a count (an INT word), `False` for a measurement (REAL).
    #[getter]
    fn integer(&self) -> bool {
        self.inner.integer
    }

    /// `(time, value)` samples, starting with `(0, initial)`; each value
    /// holds until the next sample.
    #[getter]
    fn samples(&self) -> Vec<(f64, f64)> {
        self.inner.samples.clone()
    }

    /// The cycle time the lane spans.
    #[getter]
    fn duration(&self) -> f64 {
        self.duration
    }

    /// The value at time `t`.
    fn value_at(&self, t: f64) -> f64 {
        self.inner.value_at(t)
    }

    /// The last value of the cycle.
    fn final_value(&self) -> f64 {
        self.inner.samples.last().map(|s| s.1).unwrap_or(0.0)
    }

    /// The largest value over the cycle.
    fn max(&self) -> f64 {
        self.inner
            .samples
            .iter()
            .map(|s| s.1)
            .fold(f64::NEG_INFINITY, f64::max)
    }

    /// The first time the lane reaches `value` (within `tol`), if ever.
    #[pyo3(signature = (value, tol = 1e-9))]
    fn reaches(&self, value: f64, tol: f64) -> Option<f64> {
        self.inner
            .samples
            .iter()
            .find(|(_, v)| (v - value).abs() <= tol)
            .map(|(t, _)| *t)
    }

    fn __repr__(&self) -> String {
        format!(
            "WordTrack({:?}, {} samples, {})",
            self.inner.name,
            self.inner.samples.len(),
            if self.inner.integer { "INT" } else { "REAL" }
        )
    }
}

/// The assignment layer of a scene's I/O map (see `Scene.io_map`).
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct IoMap {
    inner: botrail_scene::iomap::IoMap,
}

#[pymethods]
impl IoMap {
    /// Node names, in declaration order.
    #[getter]
    fn nodes(&self) -> Vec<String> {
        self.inner.nodes.iter().map(|n| n.name.clone()).collect()
    }

    /// `(label, direction, node, channel)` per binding.
    #[getter]
    fn bindings(&self) -> Vec<(String, String, String, String)> {
        self.inner
            .bindings
            .iter()
            .map(|b| {
                (
                    b.point.label(),
                    b.point.direction.as_str().to_string(),
                    b.node.clone(),
                    b.channel.clone(),
                )
            })
            .collect()
    }

    /// Declared names.
    #[getter]
    fn decls(&self) -> Vec<String> {
        self.inner.decls.iter().map(|d| d.name.clone()).collect()
    }

    /// The layer as JSON — the same form the `.botrail` project stores.
    fn to_json(&self) -> String {
        serde_json::to_string_pretty(&self.inner).unwrap_or_default()
    }

    fn __repr__(&self) -> String {
        format!(
            "IoMap({} nodes, {} bindings, {} decls)",
            self.inner.nodes.len(),
            self.inner.bindings.len(),
            self.inner.decls.len()
        )
    }
}

/// The wiring a script export uses: explicit `inputs=` / `outputs=` dicts
/// win, the rest is projected from the bindings on the robot-controller
/// node (`node`, or the declared node driving the sequence's robot) —
/// against `io` when a newer assignment layer is handed over, else the
/// timeline's snapshot.
#[allow(clippy::too_many_arguments)]
fn project_io(
    scene: &botrail_scene::Scene,
    timeline: &botrail_scene::rollout::SequenceTimeline,
    sequence: Option<&str>,
    node: Option<&str>,
    io: Option<&IoMap>,
    inputs: Option<std::collections::HashMap<String, u32>>,
    outputs: Option<std::collections::HashMap<String, u32>>,
) -> PyResult<botrail_scene::script::SequenceIo> {
    let mut wired = botrail_scene::script::SequenceIo::from_ports(
        inputs.unwrap_or_default(),
        outputs.unwrap_or_default(),
    );
    let owned;
    let scene = match io {
        Some(io) => {
            let mut s = scene.clone();
            s.set_io_map(io.inner.clone()).map_err(scene_err)?;
            owned = s;
            &owned
        }
        None => scene,
    };
    let node = match node {
        Some(n) => {
            if scene.io_map().node(n).is_none() {
                return Err(PyValueError::new_err(format!("unknown I/O node `{n}`")));
            }
            Some(n.to_string())
        }
        None => {
            let robot = botrail_scene::script::driven_robot_name(scene, timeline, sequence)
                .map_err(PyValueError::new_err)?;
            scene
                .io_map()
                .robot_controller(&robot)
                .map(|n| n.name.clone())
        }
    };
    if let Some(node) = node {
        let names: Vec<&str> = timeline.sequences.iter().map(String::as_str).collect();
        let d = botrail_scene::iomap::derive(scene, Some(&names))
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        let (inputs, outputs) = botrail_scene::iomap::sequence_io(&d, scene.io_map(), &node)
            .map_err(PyValueError::new_err)?;
        for (k, v) in inputs {
            wired.inputs.entry(k).or_insert(v);
        }
        for (k, v) in outputs {
            wired.outputs.entry(k).or_insert(v);
        }
    }
    Ok(wired)
}

fn parse_layers(layers: Option<Vec<String>>) -> PyResult<Vec<botrail_scene::iomap::TopoLayer>> {
    layers
        .unwrap_or_default()
        .iter()
        .map(|l| {
            botrail_scene::iomap::TopoLayer::parse(l).ok_or_else(|| {
                PyValueError::new_err(format!(
                    "unknown topology layer {l:?} (functional, io, network, wiring, safety)"
                ))
            })
        })
        .collect()
}

fn render_topology(
    t: &botrail_scene::iomap::Topology,
    layers: &[botrail_scene::iomap::TopoLayer],
    format: &str,
) -> PyResult<String> {
    use botrail_scene::iomap::{render_dot, render_mermaid, render_topology_json};
    match format {
        "mermaid" | "mmd" => Ok(render_mermaid(t, layers)),
        "dot" | "graphviz" => Ok(render_dot(t, layers)),
        "json" => Ok(render_topology_json(t, layers)),
        other => Err(PyValueError::new_err(format!(
            "unknown topology format {other:?} (mermaid, dot, json)"
        ))),
    }
}

fn render_io(d: &botrail_scene::iomap::IoDerivation, format: &str) -> PyResult<String> {
    use botrail_scene::iomap::{render_comments, render_csv, render_json, render_markdown};
    match format {
        "csv" => Ok(render_csv(d)),
        "md" | "markdown" => Ok(render_markdown(d)),
        "json" => Ok(render_json(d)),
        "comments" => Ok(render_comments(d)),
        other => Err(PyValueError::new_err(format!(
            "unknown I/O list format {other:?} (csv, md, json, comments, analog)"
        ))),
    }
}

fn step_ref_tuple(s: &botrail_scene::iomap::StepRef) -> (String, usize, String) {
    (s.sequence.clone(), s.index, s.name.clone())
}

/// A `bt.io.stuck / open / node_down` dict as a fault.
fn parse_fault(fault: &Bound<'_, PyAny>) -> PyResult<botrail_scene::seq::Fault> {
    let dict = fault.downcast::<PyDict>().map_err(|_| {
        PyValueError::new_err("faults are bt.io.stuck(name, value) / bt.io.open(name) entries")
    })?;
    let target: String = dict
        .get_item("target")?
        .ok_or_else(|| PyValueError::new_err("a fault needs a `target`"))?
        .extract()?;
    let kind: String = dict
        .get_item("kind")?
        .ok_or_else(|| PyValueError::new_err("a fault needs a `kind`"))?
        .extract()?;
    let kind = match kind.as_str() {
        "stuck" => botrail_scene::seq::FaultKind::StuckAt(
            dict.get_item("value")?
                .ok_or_else(|| PyValueError::new_err("a stuck fault needs a `value`"))?
                .extract::<bool>()?,
        ),
        "open" => botrail_scene::seq::FaultKind::Open,
        "node_down" => botrail_scene::seq::FaultKind::NodeDown,
        other => {
            return Err(PyValueError::new_err(format!(
                "unknown fault kind {other:?} (stuck, open, node_down)"
            )))
        }
    };
    Ok(botrail_scene::seq::Fault { target, kind })
}

/// One row of `LiveRollout.input_log()`: `(t, host, label, value)`.
type InputLogRow = (f64, String, String, Py<PyAny>);

/// An exchanged value as a Python `bool`, `int` or `float`.
fn value_to_py(py: Python<'_>, v: botrail_scene::exchange::Value) -> PyResult<Py<PyAny>> {
    use botrail_scene::exchange::Value;
    Ok(match v {
        Value::Bool(b) => b.into_pyobject(py)?.to_owned().into_any().unbind(),
        Value::Int(i) => i.into_pyobject(py)?.into_any().unbind(),
        Value::Real(x) => x.into_pyobject(py)?.into_any().unbind(),
    })
}

/// A Python `bool`, `int` or `float` as an exchanged value (coerced to the
/// point's type where it lands).
fn value_from_py(obj: &Bound<'_, PyAny>) -> PyResult<botrail_scene::exchange::Value> {
    use botrail_scene::exchange::Value;
    if let Ok(b) = obj.downcast::<pyo3::types::PyBool>() {
        return Ok(Value::Bool(b.is_true()));
    }
    if let Ok(i) = obj.extract::<i64>() {
        return Ok(Value::Int(i));
    }
    if let Ok(x) = obj.extract::<f64>() {
        return Ok(Value::Real(x));
    }
    Err(PyValueError::new_err(format!(
        "{} is not a bool, int or float",
        obj.repr()?
    )))
}

/// The exchange of one controller host: the half of the I/O map it sees,
/// turned to the plant's side (see `Scene.exchange`).
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct Exchange {
    inner: botrail_scene::exchange::Exchange,
}

#[pymethods]
impl Exchange {
    /// The controller host the exchange belongs to.
    #[getter]
    fn host(&self) -> String {
        self.inner.host.clone()
    }

    /// The program set the exchange was derived over.
    #[getter]
    fn sequences(&self) -> Vec<String> {
        self.inner.sequences.clone()
    }

    /// The programs that run on this host.
    #[getter]
    fn programs(&self) -> Vec<String> {
        self.inner.programs.clone()
    }

    /// Relays written and read on this host only — never exchanged.
    #[getter]
    fn internal(&self) -> Vec<String> {
        self.inner.internal.clone()
    }

    /// The exchanged points, inputs and outputs of the plant.
    #[getter]
    fn points(&self) -> Vec<ExchangePoint> {
        self.inner
            .points
            .iter()
            .map(|p| ExchangePoint { inner: p.clone() })
            .collect()
    }

    /// The numbered robot commands `(robot, number, key, label)` a start
    /// pulse with the program word selects.
    #[getter]
    fn entries(&self) -> Vec<(String, u32, String, String)> {
        self.inner
            .entries
            .iter()
            .map(|e| (e.robot.clone(), e.number, e.key.clone(), e.label.clone()))
            .collect()
    }

    /// Device parameters the bus cannot carry live: `(device, name, value)`.
    #[getter]
    fn parameters(&self) -> Vec<(String, String, f64)> {
        self.inner
            .parameters
            .iter()
            .map(|p| (p.device.clone(), p.name.clone(), p.value))
            .collect()
    }

    #[getter]
    fn notes(&self) -> Vec<String> {
        self.inner.notes.clone()
    }

    fn to_json(&self) -> String {
        self.inner.to_json()
    }

    fn __repr__(&self) -> String {
        format!(
            "Exchange({} — {} inputs, {} outputs, {} robot entries)",
            self.inner.host,
            self.inner.inputs().count(),
            self.inner.outputs().count(),
            self.inner.entries.len()
        )
    }
}

/// One point of an exchange (see `Exchange.points`).
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct ExchangePoint {
    inner: botrail_scene::exchange::ExchangePoint,
}

#[pymethods]
impl ExchangePoint {
    #[getter]
    fn name(&self) -> String {
        self.inner.id.name.clone()
    }

    #[getter]
    fn aspect(&self) -> Option<String> {
        self.inner.id.aspect.map(|a| a.as_str().to_string())
    }

    /// `name` or `name.aspect` — the key `outputs()` / `apply()` use.
    #[getter]
    fn label(&self) -> String {
        self.inner.label()
    }

    /// The variable the PLCopen export declares for the point.
    #[getter]
    fn var(&self) -> String {
        self.inner.var.clone()
    }

    /// `"input"` or `"output"` from the controller's side (the I/O map's
    /// direction).
    #[getter]
    fn direction(&self) -> String {
        self.inner.id.direction.as_str().to_string()
    }

    /// `"input"` (the controller writes it, the plant reads) or `"output"`
    /// (the plant writes it, the controller reads) — from the plant's side.
    #[getter]
    fn side(&self) -> String {
        self.inner.side.as_str().to_string()
    }

    /// `"BOOL"`, `"INT"` or `"REAL"` — the IEC type of the variable.
    #[getter]
    fn value_type(&self) -> String {
        self.inner.value.as_str().to_string()
    }

    /// Channel type: `"DI"`, `"DO"`, `"Word"`, `"AO"`, ...
    #[getter]
    fn kind(&self) -> String {
        self.inner.kind.as_str().to_string()
    }

    /// The derivation rule behind the point (`"sensor"`, `"device:run"`,
    /// `"robot:start"`, ...).
    #[getter]
    fn source(&self) -> String {
        self.inner.source.as_str().to_string()
    }

    /// The value the point holds before anything is written.
    #[getter]
    fn initial(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        value_to_py(py, self.inner.initial)
    }

    #[getter]
    fn node(&self) -> Option<String> {
        self.inner.node.clone()
    }

    #[getter]
    fn channel(&self) -> Option<String> {
        self.inner.channel.clone()
    }

    /// The bound channel's PLC address (`"%IX0.2"`), when bound.
    #[getter]
    fn address(&self) -> Option<String> {
        self.inner.address.clone()
    }

    /// The bound channel's vendor port number, when it has one.
    #[getter]
    fn port(&self) -> Option<u32> {
        self.inner.port
    }

    /// The PLC tag the binding names, when any.
    #[getter]
    fn tag(&self) -> Option<String> {
        self.inner.tag.clone()
    }

    #[getter]
    fn invert(&self) -> bool {
        self.inner.invert
    }

    /// What the plant does with the point beyond the obvious: a coil a
    /// grasp follows says so here.
    #[getter]
    fn note(&self) -> Option<String> {
        self.inner.note.clone()
    }

    /// Register counts per SI unit when a measurement crosses a word
    /// channel with a unit (`1000.0` for `mm`); `1.0` otherwise.
    #[getter]
    fn scale(&self) -> f64 {
        self.inner.scale
    }

    /// The word channel's engineering unit the point is scaled to, if any.
    #[getter]
    fn unit(&self) -> Option<String> {
        self.inner.unit.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "ExchangePoint({} {} {} {}{})",
            self.inner.label(),
            self.inner.side.as_str(),
            self.inner.value.as_str(),
            self.inner.source.as_str(),
            self.inner
                .address
                .as_ref()
                .map(|a| format!(" @{a}"))
                .unwrap_or_default()
        )
    }
}

/// One derived I/O point of the cell (see `Scene.io_points`).
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct IoPoint {
    inner: botrail_scene::iomap::IoPoint,
}

#[pymethods]
impl IoPoint {
    /// The scene name the point belongs to (signal, sensor, device, robot).
    #[getter]
    fn name(&self) -> String {
        self.inner.id.name.clone()
    }

    /// The facet for device commands and robot handshakes (`"index"`,
    /// `"dispatch"`, `"station"`, `"position"`, `"speed"`, `"start"`,
    /// `"done"`, `"program"`), or None.
    #[getter]
    fn aspect(&self) -> Option<String> {
        self.inner.id.aspect.map(|a| a.as_str().to_string())
    }

    /// `name` or `name.aspect` — the label the tables use.
    #[getter]
    fn label(&self) -> String {
        self.inner.label()
    }

    /// `"input"` or `"output"`, from the host's side.
    #[getter]
    fn direction(&self) -> String {
        self.inner.id.direction.as_str().to_string()
    }

    /// Channel type: `"DI"`, `"DO"`, `"Word"`, `"AO"`, ...
    #[getter]
    fn kind(&self) -> String {
        self.inner.kind.as_str().to_string()
    }

    /// The derivation rule that produced it: `"sensor"`,
    /// `"signal:handshake"`, `"signal:internal"`, `"signal:write-only"`,
    /// `"signal:read-only"`, `"device:run"`, `"device:done"`,
    /// `"device:command"`, `"device:cosmetic"`, `"robot:start"`,
    /// `"robot:done"`, `"robot:program"`.
    #[getter]
    fn source(&self) -> String {
        self.inner.source.as_str().to_string()
    }

    /// The controller that owns the point: `"<cell>"`, `"<robot name>"`
    /// (implicit placement) or a declared node; None when nothing pins it.
    #[getter]
    fn host(&self) -> Option<String> {
        self.inner.host.clone()
    }

    #[getter]
    fn safety(&self) -> bool {
        self.inner.safety
    }

    /// `(sequence, flat step index, step name)` of the steps that write
    /// the point (coil writes, device commands, robot starts).
    #[getter]
    fn writers(&self) -> Vec<(String, usize, String)> {
        self.inner.writers.iter().map(step_ref_tuple).collect()
    }

    /// `(sequence, flat step index, step name)` of the steps that read it.
    #[getter]
    fn readers(&self) -> Vec<(String, usize, String)> {
        self.inner.readers.iter().map(step_ref_tuple).collect()
    }

    /// `"unbound"`, `"internal"` (a relay, no I/O), `"cosmetic"`
    /// (magazine), `"constant"` (a coil that is on from t = 0 and never
    /// commanded).
    #[getter]
    fn status(&self) -> String {
        self.inner.status.as_str().to_string()
    }

    fn __repr__(&self) -> String {
        format!(
            "IoPoint({} {} {} {} host={} {})",
            self.inner.label(),
            self.inner.id.direction.as_str(),
            self.inner.kind.as_str(),
            self.inner.source.as_str(),
            self.inner.host.as_deref().unwrap_or("-"),
            self.inner.status.as_str(),
        )
    }
}

/// One lint finding of the I/O map.
/// The interlock table `Scene.interlocks()` derives: `rows` are plain
/// dicts (`program`, `host`, `step`, `kind`, `target`, `output`,
/// `condition`, `after`, `inputs`); `to_markdown()` / `to_csv()` render
/// the same rows for people and spreadsheets.
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct InterlockTable {
    inner: botrail_scene::interlock::InterlockTable,
}

#[pymethods]
impl InterlockTable {
    /// The program set the table was taken over.
    #[getter]
    fn sequences(&self) -> Vec<String> {
        self.inner.sequences.clone()
    }

    /// One dict per output: `program`, `host`, `step`, `kind`, `target`,
    /// `output`, `condition`, `after` (the predecessor steps) and `inputs`
    /// (`name`, `kind`, `written_by`, `address`).
    #[getter]
    fn rows(&self, py: Python<'_>) -> PyResult<PyObject> {
        let value = serde_json::to_value(&self.inner.rows)
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        json_to_py(py, &value)
    }

    /// Why hosts and addresses are missing, when the I/O map could not be
    /// derived; `None` when it could.
    #[getter]
    fn io_error(&self) -> Option<String> {
        self.inner.io_error.clone()
    }

    fn to_markdown(&self) -> String {
        self.inner.to_markdown()
    }

    fn to_csv(&self) -> String {
        self.inner.to_csv()
    }

    fn to_json(&self) -> String {
        self.inner.to_json()
    }

    /// Writes the table to `path`; the format follows the extension
    /// (`.md`, `.csv`, `.json`) unless `format` says otherwise.
    #[pyo3(signature = (path, format = None))]
    fn save(&self, path: PathBuf, format: Option<&str>) -> PyResult<()> {
        let format = match format {
            Some(f) => f.to_string(),
            None => match path.extension().and_then(|e| e.to_str()) {
                Some("md") | Some("markdown") => "md".to_string(),
                Some("csv") => "csv".to_string(),
                Some("json") => "json".to_string(),
                other => {
                    return Err(PyValueError::new_err(format!(
                        "InterlockTable.save: unknown format {other:?} — use .md, .csv or .json"
                    )))
                }
            },
        };
        let text = match format.as_str() {
            "md" | "markdown" => self.inner.to_markdown(),
            "csv" => self.inner.to_csv(),
            "json" => self.inner.to_json(),
            other => {
                return Err(PyValueError::new_err(format!(
                    "InterlockTable.save: unknown format {other:?} — use md, csv or json"
                )))
            }
        };
        std::fs::write(&path, text)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    fn __len__(&self) -> usize {
        self.inner.rows.len()
    }
}

/// The cell report `Scene.cell_report()` gathers: robots, cycles, I/O,
/// scenarios, machines, BOM totals, footprint, deliverable digests. Every
/// section is a plain dict / list (JSON-shaped); `to_markdown()` renders
/// the same data for people.
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct CellReport {
    inner: botrail_scene::report::CellReport,
}

impl CellReport {
    fn section(&self, py: Python<'_>, key: &str) -> PyResult<PyObject> {
        let value =
            serde_json::to_value(&self.inner).map_err(|e| PyValueError::new_err(e.to_string()))?;
        json_to_py(py, value.get(key).unwrap_or(&serde_json::Value::Null))
    }
}

#[pymethods]
impl CellReport {
    #[getter]
    fn title(&self) -> String {
        self.inner.title.clone()
    }

    /// The robots: `name`, `dof`, `base`, and `catalog` / `manufacturer` /
    /// `model` / `reach` when the catalog knows them.
    #[getter]
    fn robots(&self, py: Python<'_>) -> PyResult<PyObject> {
        self.section(py, "robots")
    }

    /// The cycles passed in: `name`, `sequences`, `scenario`, `duration`,
    /// `steps` (`name`, `sequence`, `start`, `end`), `robots` (`robot`,
    /// `busy`, `utilization`), `clearance` (`distance`, `t`, `pair`) and
    /// `branches`.
    #[getter]
    fn cycles(&self, py: Python<'_>) -> PyResult<PyObject> {
        self.section(py, "cycles")
    }

    /// The I/O summary — `points`, `by_kind`, `bound`, `unbound`,
    /// `internal`, `safety`, `nodes`, `findings` — or `None` when the map
    /// could not be derived (see `io_error`).
    #[getter]
    fn io(&self, py: Python<'_>) -> PyResult<PyObject> {
        self.section(py, "io")
    }

    #[getter]
    fn io_error(&self) -> Option<String> {
        self.inner.io_error.clone()
    }

    /// The scenario matrix: `name`, `ok`, `duration`, `error`.
    #[getter]
    fn scenarios(&self, py: Python<'_>) -> PyResult<PyObject> {
        self.section(py, "scenarios")
    }

    /// The machine tools: `name`, `category`, `manufacturer`, `model`,
    /// `catalog`, `door` (`name`, `drive`, `stroke_mm`, `speed`, `lanes`,
    /// `driven`), `buttons`, `controller`, `programs`.
    #[getter]
    fn machines(&self, py: Python<'_>) -> PyResult<PyObject> {
        self.section(py, "machines")
    }

    /// BOM totals: `rows`, `unidentified`, `by_category`, `totals`.
    #[getter]
    fn bom(&self, py: Python<'_>) -> PyResult<PyObject> {
        self.section(py, "bom")
    }

    /// The plan-view footprint: `min`, `max`, `width`, `depth`, `area`,
    /// `height`.
    #[getter]
    fn footprint(&self, py: Python<'_>) -> PyResult<PyObject> {
        self.section(py, "footprint")
    }

    /// The contributed sections (`sections=`): `title`, `markdown`,
    /// `json`.
    #[getter]
    fn sections(&self, py: Python<'_>) -> PyResult<PyObject> {
        self.section(py, "sections")
    }

    /// The hashed deliverables: `path`, `sha256`, `bytes`.
    #[getter]
    fn deliverables(&self, py: Python<'_>) -> PyResult<PyObject> {
        self.section(py, "deliverables")
    }

    /// The cycle time of `name` (or of the first cycle), or `None`.
    #[pyo3(signature = (name = None))]
    fn cycle_time(&self, name: Option<&str>) -> Option<f64> {
        self.inner.cycle_time(name)
    }

    /// The tightest clearance over every cycle that measured one, or
    /// `None`.
    fn min_clearance(&self) -> Option<f64> {
        self.inner.min_clearance()
    }

    fn to_markdown(&self) -> String {
        self.inner.to_markdown()
    }

    fn to_json(&self) -> String {
        self.inner.to_json()
    }

    /// Writes the report to `path`; the format follows the extension
    /// (`.md`, `.json`) unless `format` says otherwise.
    #[pyo3(signature = (path, format = None))]
    fn save(&self, path: PathBuf, format: Option<&str>) -> PyResult<()> {
        let format = match format {
            Some(f) => f.to_string(),
            None => match path.extension().and_then(|e| e.to_str()) {
                Some("md") | Some("markdown") => "md".to_string(),
                Some("json") => "json".to_string(),
                other => {
                    return Err(PyValueError::new_err(format!(
                        "CellReport: unknown extension {:?} — use .md or .json (or pass format=)",
                        other.unwrap_or("")
                    )))
                }
            },
        };
        let text = match format.as_str() {
            "md" | "markdown" => self.inner.to_markdown(),
            "json" => self.inner.to_json(),
            other => {
                return Err(PyValueError::new_err(format!(
                    "CellReport: unknown format {other:?} — use \"md\" or \"json\""
                )))
            }
        };
        std::fs::write(&path, text)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    fn __repr__(&self) -> String {
        format!(
            "CellReport({:?}, {} cycle(s), footprint {:.2}×{:.2} m, BOM {} lines)",
            self.inner.title,
            self.inner.cycles.len(),
            self.inner.footprint.width,
            self.inner.footprint.depth,
            self.inner.bom.rows
        )
    }
}

/// The bill of materials `Scene.bom()` derives — one row per distinct
/// product, in scene order (per unit and product with `group_by="unit"`).
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct Bom {
    inner: botrail_scene::part::Bom,
}

#[pymethods]
impl Bom {
    /// The rows as dicts: `category`, `names` (the residents the row
    /// stands for), `manufacturer`, `model`, `catalog` (`id@revision`),
    /// `qty`, `description`, `attributes`, `targets` (the `kind` and
    /// `name` behind each of `names`) — and `unit` in a bill laid out by
    /// unit (`scene.bom(group_by="unit")`).
    #[getter]
    fn rows(&self, py: Python<'_>) -> PyResult<Vec<PyObject>> {
        self.inner
            .rows
            .iter()
            .map(|row| bom_row_dict(py, row))
            .collect()
    }

    /// Rows nothing identifies yet (no catalog reference, maker or
    /// model) — the purchasing to-do list.
    fn unidentified(&self, py: Python<'_>) -> PyResult<Vec<PyObject>> {
        self.inner
            .unidentified()
            .into_iter()
            .map(|row| bom_row_dict(py, row))
            .collect()
    }

    /// Σ qty × `key` over the rows carrying it as a number, or `None`
    /// when no row does (a missing figure must not read as zero).
    fn total(&self, key: &str) -> Option<f64> {
        self.inner.total(key)
    }

    /// Every attribute column any row carries, sorted.
    fn attribute_keys(&self) -> Vec<String> {
        self.inner.attribute_keys()
    }

    fn to_csv(&self) -> String {
        self.inner.to_csv()
    }

    fn to_markdown(&self) -> String {
        self.inner.to_markdown()
    }

    /// `{"rows": [...], "totals": {...}}`.
    fn to_json(&self) -> String {
        self.inner.to_json()
    }

    /// Writes the table to `path`; the format follows the extension
    /// (`.csv`, `.md`, `.json`) unless `format` says otherwise.
    #[pyo3(signature = (path, format = None))]
    fn save(&self, path: PathBuf, format: Option<&str>) -> PyResult<()> {
        let format = match format {
            Some(f) => f.to_string(),
            None => match path.extension().and_then(|e| e.to_str()) {
                Some("csv") => "csv".to_string(),
                Some("md") | Some("markdown") => "md".to_string(),
                Some("json") => "json".to_string(),
                other => {
                    return Err(PyValueError::new_err(format!(
                        "BOM: unknown extension {:?} — use .csv, .md or .json (or pass format=)",
                        other.unwrap_or("")
                    )))
                }
            },
        };
        let text = match format.as_str() {
            "csv" => self.inner.to_csv(),
            "md" | "markdown" => self.inner.to_markdown(),
            "json" => self.inner.to_json(),
            other => {
                return Err(PyValueError::new_err(format!(
                    "BOM: unknown format {other:?} — use \"csv\", \"md\" or \"json\""
                )))
            }
        };
        std::fs::write(&path, text)
            .map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))
    }

    fn __len__(&self) -> usize {
        self.inner.rows.len()
    }

    fn __repr__(&self) -> String {
        let unidentified = self.inner.unidentified().len();
        if unidentified == 0 {
            format!("Bom({} rows)", self.inner.rows.len())
        } else {
            format!(
                "Bom({} rows, {unidentified} unidentified)",
                self.inner.rows.len()
            )
        }
    }
}

#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct IoFinding {
    inner: botrail_scene::iomap::IoFinding,
}

#[pymethods]
impl IoFinding {
    /// `"error"`, `"warning"` or `"info"`.
    #[getter]
    fn severity(&self) -> String {
        self.inner.severity.as_str().to_string()
    }

    /// The finding code (`"name_clash"`, `"unreferenced"`,
    /// `"word_unexpressible"`, `"implicit_host"`, ...).
    #[getter]
    fn code(&self) -> String {
        self.inner.code.as_str().to_string()
    }

    #[getter]
    fn message(&self) -> String {
        self.inner.message.clone()
    }

    /// The steps the finding is attributed to, as `(sequence, flat step
    /// index, step name)`.
    #[getter]
    fn at(&self) -> Vec<(String, usize, String)> {
        self.inner.at.iter().map(step_ref_tuple).collect()
    }

    fn __str__(&self) -> String {
        self.inner.to_string()
    }

    fn __repr__(&self) -> String {
        format!("IoFinding({})", self.inner)
    }
}

/// The findings of `Scene.io_report()`.
#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct IoReport {
    inner: botrail_scene::iomap::IoReport,
}

#[pymethods]
impl IoReport {
    /// Every finding, most severe first.
    #[getter]
    fn findings(&self) -> Vec<IoFinding> {
        let mut all: Vec<IoFinding> = self
            .inner
            .findings
            .iter()
            .map(|f| IoFinding { inner: f.clone() })
            .collect();
        all.sort_by_key(|f| f.inner.severity);
        all
    }

    fn errors(&self) -> Vec<IoFinding> {
        self.inner
            .errors()
            .into_iter()
            .map(|f| IoFinding { inner: f.clone() })
            .collect()
    }

    fn warnings(&self) -> Vec<IoFinding> {
        self.inner
            .warnings()
            .into_iter()
            .map(|f| IoFinding { inner: f.clone() })
            .collect()
    }

    /// The findings as JSON: `{"ok": bool, "findings": [{"severity", "code",
    /// "message", "at": [[sequence, step index, step name], ...]}]}`.
    fn to_json(&self) -> String {
        let findings: Vec<serde_json::Value> = self
            .inner
            .findings
            .iter()
            .map(|f| {
                serde_json::json!({
                    "severity": f.severity.as_str(),
                    "code": f.code.as_str(),
                    "message": f.message,
                    "at": f.at.iter().map(step_ref_tuple).collect::<Vec<_>>(),
                })
            })
            .collect();
        serde_json::to_string_pretty(&serde_json::json!({
            "ok": self.inner.errors().is_empty(),
            "findings": findings,
        }))
        .expect("report serializes")
    }

    fn infos(&self) -> Vec<IoFinding> {
        self.inner
            .infos()
            .into_iter()
            .map(|f| IoFinding { inner: f.clone() })
            .collect()
    }

    /// True when there are no errors.
    #[getter]
    fn ok(&self) -> bool {
        self.inner.errors().is_empty()
    }

    fn __len__(&self) -> usize {
        self.inner.findings.len()
    }

    fn __str__(&self) -> String {
        self.inner.to_string()
    }

    fn __repr__(&self) -> String {
        format!(
            "IoReport({} errors, {} warnings, {} infos)",
            self.inner.errors().len(),
            self.inner.warnings().len(),
            self.inner.infos().len()
        )
    }
}

#[pyclass(frozen, module = "botrail._core")]
#[derive(Clone)]
struct Clearance {
    inner: botrail_scene::verify::Clearance,
}

#[pymethods]
impl Clearance {
    /// Distance in meters (0 while touching).
    #[getter]
    fn distance(&self) -> f64 {
        self.inner.distance
    }

    /// When it first happens (seconds on the timeline).
    #[getter]
    fn t(&self) -> f64 {
        self.inner.t
    }

    /// The touching `(robot side, obstacle)` names while in contact.
    #[getter]
    fn pair(&self) -> Option<(String, String)> {
        self.inner.pair.clone()
    }

    fn __float__(&self) -> f64 {
        self.inner.distance
    }

    fn __richcmp__(&self, other: &Bound<'_, PyAny>, op: pyo3::basic::CompareOp) -> PyResult<bool> {
        let value = if let Ok(c) = other.downcast::<Clearance>() {
            c.get().inner.distance
        } else {
            other.extract::<f64>()?
        };
        let ordering = self
            .inner
            .distance
            .partial_cmp(&value)
            .ok_or_else(|| PyValueError::new_err("cannot compare a NaN clearance"))?;
        Ok(op.matches(ordering))
    }

    fn __repr__(&self) -> String {
        match &self.inner.pair {
            Some((a, b)) => format!("Clearance(contact at t={:.3}s: {a} <-> {b})", self.inner.t),
            None if self.inner.distance <= 0.0 => {
                format!("Clearance(contact at t={:.3}s)", self.inner.t)
            }
            None => format!(
                "Clearance({:.4} m at t={:.3}s)",
                self.inner.distance, self.inner.t
            ),
        }
    }
}

fn spin_mode(name: &str) -> PyResult<botrail_scene::toolpath::SpinMode> {
    match name {
        "greedy" => Ok(botrail_scene::toolpath::SpinMode::Greedy),
        "optimize" => Ok(botrail_scene::toolpath::SpinMode::optimize()),
        other => Err(PyValueError::new_err(format!(
            "spin must be \"greedy\" or \"optimize\", got {other:?}"
        ))),
    }
}

/// A film-map colouring style by name.
fn film_style(name: &str) -> PyResult<botrail_scene::coat::FilmStyle> {
    use botrail_scene::coat::FilmStyle;
    match name {
        "auto" => Ok(FilmStyle::Auto),
        "amount" => Ok(FilmStyle::Amount),
        "spec" => Ok(FilmStyle::Spec),
        other => Err(PyValueError::new_err(format!(
            "style must be \"auto\", \"amount\" or \"spec\", got {other:?}"
        ))),
    }
}

/// An applicator as Python passes it: the dict `bt.paint.applicator`
/// builds, or its JSON.
fn applicator_from_py(
    py: Python<'_>,
    applicator: Bound<'_, PyAny>,
) -> PyResult<botrail_scene::coat::Applicator> {
    let json: String = if let Ok(s) = applicator.extract::<String>() {
        s
    } else {
        py.import("json")?
            .call_method1("dumps", (&applicator,))?
            .extract()?
    };
    serde_json::from_str(&json)
        .map_err(|e| PyValueError::new_err(format!("invalid applicator: {e}")))
}

/// The teaching rules of a spray program, validated. `max_range` defaults
/// to twice the far end of the standoff band (or a meter without one):
/// looking further than that finds scenery, not the part.
fn paint_limits(
    standoff: Option<(f64, f64)>,
    max_incidence: f64,
    max_range: Option<f64>,
) -> PyResult<botrail_scene::coat::PaintLimits> {
    if let Some((lo, hi)) = standoff {
        if !(lo.is_finite() && hi.is_finite() && 0.0 <= lo && lo < hi) {
            return Err(PyValueError::new_err(format!(
                "standoff must be (low, high) with 0 <= low < high, got ({lo}, {hi})"
            )));
        }
    }
    if !(max_incidence.is_finite() && max_incidence > 0.0) {
        return Err(PyValueError::new_err(format!(
            "max_incidence must be a positive angle in radians, got {max_incidence}"
        )));
    }
    let max_range = max_range.unwrap_or_else(|| standoff.map(|(_, hi)| hi * 2.0).unwrap_or(1.0));
    if !(max_range.is_finite() && max_range > 0.0) {
        return Err(PyValueError::new_err(format!(
            "max_range must be positive, got {max_range}"
        )));
    }
    Ok(botrail_scene::coat::PaintLimits {
        standoff,
        max_incidence,
        max_range,
    })
}

/// One legend swatch as Python passes it: `((r, g, b), label)`.
type LegendStopArg = ((f32, f32, f32), String);

/// Marks a face check leaves on its toolpath for the studio: one point per
/// flagged sample, tagged by kind.
fn reach_marks(report: &botrail_scene::toolpath::ToolpathReport) -> Vec<botrail_scene::PathMark> {
    use botrail_scene::toolpath::IssueKind;
    report
        .issues
        .iter()
        .map(|i| botrail_scene::PathMark {
            position: i.position,
            kind: match i.kind {
                IssueKind::Unreachable => "unreachable",
                IssueKind::ConfigJump => "config_jump",
                IssueKind::Collision => "collision",
            }
            .to_string(),
        })
        .collect()
}

fn paint_marks(report: &botrail_scene::coat::PaintReport) -> Vec<botrail_scene::PathMark> {
    report
        .issues
        .iter()
        .map(|i| botrail_scene::PathMark {
            position: i.position,
            kind: i.kind.as_str().to_string(),
        })
        .collect()
}

/// Face diagnosis of a spray program against a target: standoff and
/// incidence at every spraying sample, judged against the teaching
/// rules. Truthy iff clean (`ok`). `at` is meters along the path for
/// `Scene.check_paint`, timeline seconds for `SequenceTimeline.paint_report`.
#[pyclass(frozen, module = "botrail._core")]
struct PaintReport {
    inner: botrail_scene::coat::PaintReport,
}

#[pymethods]
impl PaintReport {
    /// True when the program met the target somewhere and, everywhere it
    /// did, kept the standoff band and the incidence limit. Off-target
    /// stretches (`no_target`) do not fail it — a raster's overtravel is
    /// supposed to run past the part; they are reported for the marks,
    /// `spans("no_target")`, and `on_target_ratio`.
    #[getter]
    fn ok(&self) -> bool {
        self.inner.ok()
    }

    /// Probes taken (spraying samples only).
    #[getter]
    fn total_samples(&self) -> usize {
        self.inner.probes.len()
    }

    /// Probes whose spray axis met the target.
    #[getter]
    fn hits(&self) -> usize {
        self.inner.hits
    }

    /// Of the probes that met the target, the fraction inside every rule
    /// — adherence to the teaching rules where they apply.
    #[getter]
    fn in_band_ratio(&self) -> f64 {
        self.inner.in_band_ratio
    }

    /// Fraction of all probes that met the target at all — how much of
    /// the spraying was pointed at the part. The rest is overspray, and
    /// where per-stroke triggering would earn its keep.
    #[getter]
    fn on_target_ratio(&self) -> f64 {
        self.inner.on_target_ratio
    }

    /// Standoff [m] over the hits (zero without any).
    #[getter]
    fn standoff_min(&self) -> f64 {
        self.inner.standoff_min
    }

    #[getter]
    fn standoff_max(&self) -> f64 {
        self.inner.standoff_max
    }

    #[getter]
    fn standoff_mean(&self) -> f64 {
        self.inner.standoff_mean
    }

    /// Steepest incidence [rad] seen over the hits.
    #[getter]
    fn incidence_max(&self) -> f64 {
        self.inner.incidence_max
    }

    /// One dict per flagged sample: `{sample, at, move, kind, position,
    /// value}` with `kind` in `"no_target" | "too_far" | "too_close" |
    /// "oblique"`, `position` the world gun-tip position, and `value` the
    /// offending standoff [m] or incidence [rad].
    #[getter]
    fn issues<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, pyo3::types::PyDict>>> {
        self.inner
            .issues
            .iter()
            .map(|i| {
                let d = pyo3::types::PyDict::new(py);
                d.set_item("sample", i.sample)?;
                d.set_item("at", i.at)?;
                d.set_item("move", i.move_index)?;
                d.set_item("kind", i.kind.as_str())?;
                d.set_item("position", (i.position.x, i.position.y, i.position.z))?;
                d.set_item("value", i.value)?;
                Ok(d)
            })
            .collect()
    }

    /// One dict per probe: `{at, move, position, standoff, incidence}`
    /// (`standoff`/`incidence` `None` when the target was missed) — the
    /// raw material for colouring a path by distance.
    #[getter]
    fn probes<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, pyo3::types::PyDict>>> {
        self.inner
            .probes
            .iter()
            .map(|p| {
                let d = pyo3::types::PyDict::new(py);
                d.set_item("at", p.at)?;
                d.set_item("move", p.move_index)?;
                d.set_item("position", (p.position.x, p.position.y, p.position.z))?;
                d.set_item("standoff", p.standoff)?;
                d.set_item("incidence", p.incidence)?;
                Ok(d)
            })
            .collect()
    }

    /// Runs of consecutive flagged samples of one kind, as `(at, at)`
    /// ranges: the stretches of the program to look at.
    fn spans(&self, kind: &str) -> PyResult<Vec<(f64, f64)>> {
        use botrail_scene::coat::PaintIssueKind;
        let kind = match kind {
            "no_target" => PaintIssueKind::NoTarget,
            "too_far" => PaintIssueKind::TooFar,
            "too_close" => PaintIssueKind::TooClose,
            "oblique" => PaintIssueKind::Oblique,
            other => {
                return Err(PyValueError::new_err(format!(
                    "kind must be one of no_target/too_far/too_close/oblique, got {other:?}"
                )))
            }
        };
        Ok(self.inner.spans(kind))
    }

    fn __bool__(&self) -> bool {
        self.inner.ok()
    }

    fn __repr__(&self) -> String {
        let n = self.inner.probes.len();
        use botrail_scene::coat::PaintIssueKind::*;
        let count = |k| self.inner.issues.iter().filter(|i| i.kind == k).count();
        let off = count(NoTarget);
        let on = if off > 0 {
            format!(", {} of {n} off target", off)
        } else {
            format!(", {n} samples")
        };
        if self.inner.ok() {
            format!(
                "PaintReport(ok{on}: standoff {:.0}-{:.0} mm, incidence <= {:.0} deg)",
                self.inner.standoff_min * 1e3,
                self.inner.standoff_max * 1e3,
                self.inner.incidence_max.to_degrees(),
            )
        } else if self.inner.hits == 0 {
            format!("PaintReport(never met the target in {n} samples)")
        } else {
            // Distinct samples: one can be both too far and oblique.
            let flagged = {
                let mut seen: Vec<usize> = self
                    .inner
                    .issues
                    .iter()
                    .filter(|i| i.kind != NoTarget)
                    .map(|i| i.sample)
                    .collect();
                seen.dedup();
                seen.len()
            };
            format!(
                "PaintReport({} of {} on-target samples flagged: {} too far, {} too close, {} oblique{on}; standoff {:.0}-{:.0} mm)",
                flagged,
                self.inner.hits,
                count(TooFar),
                count(TooClose),
                count(Oblique),
                self.inner.standoff_min * 1e3,
                self.inner.standoff_max * 1e3,
            )
        }
    }
}

/// How a bake held the commanded feed: the floors make `length / feed` a
/// hard lower bound, so joints can only slow a cut — this says where they
/// did, and which axis owned it.
#[pyclass(frozen, module = "botrail._core")]
struct FeedReport {
    inner: botrail_scene::toolpath::FeedReport,
    joint_names: Vec<String>,
}

#[pymethods]
impl FeedReport {
    /// Commanded cutting time / achieved; 1.0 = the feed was held
    /// everywhere.
    #[getter]
    fn hold_ratio(&self) -> f64 {
        self.inner.hold_ratio
    }

    #[getter]
    fn commanded_cut_seconds(&self) -> f64 {
        self.inner.commanded_cut_seconds
    }

    #[getter]
    fn achieved_cut_seconds(&self) -> f64 {
        self.inner.achieved_cut_seconds
    }

    /// One dict per slow stretch: `{start, end, move, commanded_feed,
    /// achieved_feed, limiting_joint}` — the joint name is the axis that
    /// ran closest to its velocity limit there.
    #[getter]
    fn slow_spans<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, pyo3::types::PyDict>>> {
        self.inner
            .slow_spans
            .iter()
            .map(|s| {
                let d = pyo3::types::PyDict::new(py);
                d.set_item("start", s.start)?;
                d.set_item("end", s.end)?;
                d.set_item("move", s.move_index)?;
                d.set_item("commanded_feed", s.commanded_feed)?;
                d.set_item("achieved_feed", s.achieved_feed)?;
                d.set_item(
                    "limiting_joint",
                    self.joint_names
                        .get(s.limiting_joint)
                        .cloned()
                        .unwrap_or_else(|| s.limiting_joint.to_string()),
                )?;
                Ok(d)
            })
            .collect()
    }

    fn __repr__(&self) -> String {
        format!(
            "FeedReport(hold {:.1}%, commanded {:.2}s / achieved {:.2}s, {} slow span{})",
            self.inner.hold_ratio * 100.0,
            self.inner.commanded_cut_seconds,
            self.inner.achieved_cut_seconds,
            self.inner.slow_spans.len(),
            if self.inner.slow_spans.len() == 1 {
                ""
            } else {
                "s"
            },
        )
    }
}

/// A carved stock: the machined part as a mesh plus the volume
/// bookkeeping. Presentation and numbers, not verification — in a
/// kinematic world the TCP follows the toolpath exactly.
#[pyclass(frozen, module = "botrail._core")]
struct StockCarve {
    inner: botrail_scene::carve::StockCarve,
}

#[pymethods]
impl StockCarve {
    #[getter]
    fn removed_volume(&self) -> f64 {
        self.inner.removed_volume
    }

    #[getter]
    fn remaining_volume(&self) -> f64 {
        self.inner.remaining_volume
    }

    #[getter]
    fn initial_volume(&self) -> f64 {
        self.inner.initial_volume
    }

    /// Chord tolerance (m) the cutter was polygonized with.
    #[getter]
    fn chord_tolerance(&self) -> f64 {
        self.inner.chord_tolerance
    }

    /// Deprecated alias of `chord_tolerance`: the carve no longer uses voxels.
    #[getter]
    fn voxel_size(&self) -> f64 {
        self.inner.chord_tolerance
    }

    #[getter]
    fn triangle_count(&self) -> usize {
        self.inner.mesh.indices.len()
    }

    /// World pose to place the mesh at (the stock's pose at carve time).
    #[getter]
    fn pose(&self) -> hub::PoseArrays {
        let t = self.inner.pose.translation;
        let q = self.inner.pose.rotation.coords;
        ([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
    }

    /// Writes the machined-part mesh as binary STL (stock-local
    /// coordinates; add it to the scene at `pose`). STL carries no
    /// colors — prefer `save_obj` for the cut-surface finish.
    fn save_stl(&self, path: std::path::PathBuf) -> PyResult<()> {
        std::fs::write(&path, botrail_mesh::to_stl_binary(&self.inner.mesh))
            .map_err(|e| PyIOError::new_err(e.to_string()))
    }

    /// Writes the machined part as OBJ plus a sibling `.mtl`, carrying
    /// the surface classing as face colors: the surviving skin in the
    /// stock color, cutter-made surfaces in the bright machined finish.
    /// The studio and the USD export both read face colors back from
    /// this format (add the obstacle *without* a `color=` override).
    fn save_obj(&self, path: std::path::PathBuf) -> PyResult<()> {
        let mtl_path = path.with_extension("mtl");
        let mtl_name = mtl_path
            .file_name()
            .map(|n| n.to_string_lossy().to_string())
            .ok_or_else(|| PyValueError::new_err("path has no file name"))?;
        let (obj, mtl) = botrail_mesh::to_obj_with_mtl(&self.inner.mesh, &mtl_name);
        std::fs::write(&path, obj).map_err(|e| PyIOError::new_err(e.to_string()))?;
        std::fs::write(&mtl_path, mtl).map_err(|e| PyIOError::new_err(e.to_string()))
    }

    fn __repr__(&self) -> String {
        format!(
            "StockCarve(removed {:.2} cm3 of {:.2} cm3, {} tris, chord {:.3} mm)",
            self.inner.removed_volume * 1e6,
            self.inner.initial_volume * 1e6,
            self.inner.mesh.indices.len(),
            self.inner.chord_tolerance * 1e3,
        )
    }
}

/// The film a cycle sprayed onto one target: a thickness map plus the
/// numbers. Thicknesses are meters (divide by 1e-6 for microns), volumes
/// cubic meters (1e6 for cc), areas square meters.
#[pyclass(frozen, module = "botrail._core")]
struct FilmCoat {
    inner: botrail_scene::coat::FilmCoat,
}

#[pymethods]
impl FilmCoat {
    /// Area-weighted mean film [m].
    #[getter]
    fn mean(&self) -> f64 {
        self.inner.mean
    }

    /// Thinnest patch [m] — zero whenever anything went uncoated.
    #[getter]
    fn min(&self) -> f64 {
        self.inner.min
    }

    /// Thickest patch [m]. Where runs and sags would start on a real part.
    #[getter]
    fn max(&self) -> f64 {
        self.inner.max
    }

    /// Area-weighted standard deviation of the film [m] — the number that
    /// moves when lap overlap changes.
    #[getter]
    fn sigma(&self) -> f64 {
        self.inner.sigma
    }

    /// Fraction of the target area inside the spec band, or `None` when
    /// `spray_coat` was called without one. The headline quality number.
    #[getter]
    fn in_spec_ratio(&self) -> Option<f64> {
        self.inner.in_spec_ratio
    }

    /// Area that never took any paint [m^2] — holidays. Resolution-bound:
    /// nothing smaller than a patch can be seen.
    #[getter]
    fn uncoated_area(&self) -> f64 {
        self.inner.uncoated_area
    }

    /// Area below / above the spec band [m^2]; zero without a spec.
    #[getter]
    fn thin_area(&self) -> f64 {
        self.inner.thin_area
    }

    #[getter]
    fn thick_area(&self) -> f64 {
        self.inner.thick_area
    }

    /// Area the gun worked over [m^2] — in range and facing it at some
    /// point. Every statistic above is over this, not over the target's
    /// whole skin: a part's back face is not a holiday.
    #[getter]
    fn total_area(&self) -> f64 {
        self.inner.total_area
    }

    /// Whole tessellated area of the target [m^2], worked or not.
    #[getter]
    fn surface_area(&self) -> f64 {
        self.inner.surface_area
    }

    /// Paint delivered while the gun was on [m^3].
    #[getter]
    fn sprayed_volume(&self) -> f64 {
        self.inner.sprayed_volume
    }

    /// Paint that landed on this target [m^3] — anywhere on it, including
    /// the grazing faces the incidence mask keeps out of the statistics.
    /// So this is a shade more than `mean * total_area`.
    #[getter]
    fn deposited_volume(&self) -> f64 {
        self.inner.deposited_volume
    }

    /// Deposited over sprayed. Below the applicator's nominal transfer
    /// efficiency by whatever overshot the part or landed elsewhere.
    #[getter]
    fn effective_transfer_efficiency(&self) -> f64 {
        self.inner.effective_transfer_efficiency()
    }

    #[getter]
    fn gun_on_time(&self) -> f64 {
        self.inner.gun_on_time
    }

    /// Seconds the gun spent closer to the surface than the pattern
    /// measurement can speak for. Nonzero means the film is under-reported
    /// there and the standoff wants looking at — not a rounding detail.
    #[getter]
    fn too_close_time(&self) -> f64 {
        self.inner.too_close_time
    }

    /// Paint that landed on *other* obstacles [m^3], as `{name: volume}`
    /// — the overspray, and where a masking leak shows: a fixture that
    /// took paint is a fixture that was not masked. Enabled obstacles
    /// only. From a ray quadrature of the footprint, so approximate at
    /// the percent level.
    fn overspray<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, pyo3::types::PyDict>> {
        let d = pyo3::types::PyDict::new(py);
        for (name, v) in &self.inner.overspray {
            d.set_item(name, *v)?;
        }
        Ok(d)
    }

    /// Paint that landed nowhere in the scene [m^3]: past every obstacle,
    /// plus the atomization loss (`1 - transfer_efficiency`) that never
    /// reaches any surface. `sprayed - deposited - sum(overspray)`.
    #[getter]
    fn lost_volume(&self) -> f64 {
        self.inner.lost_volume
    }

    /// Paint sprayed per brush [m^3], `{brush: volume}`; a program
    /// without brushes reports one entry named `""`.
    fn sprayed_by_brush<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, pyo3::types::PyDict>> {
        let d = pyo3::types::PyDict::new(py);
        for (name, v) in &self.inner.sprayed_by_brush {
            d.set_item(name, *v)?;
        }
        Ok(d)
    }

    /// Paint that landed on the target per brush [m^3], `{brush: volume}`.
    fn deposited_by_brush<'py>(
        &self,
        py: Python<'py>,
    ) -> PyResult<Bound<'py, pyo3::types::PyDict>> {
        let d = pyo3::types::PyDict::new(py);
        for (name, v) in &self.inner.deposited_by_brush {
            d.set_item(name, *v)?;
        }
        Ok(d)
    }

    #[getter]
    fn patch_count(&self) -> usize {
        self.inner.patch_count
    }

    #[getter]
    fn patch_size(&self) -> f64 {
        self.inner.patch_size
    }

    /// Per-patch film [m], aligned with the mesh triangles.
    #[getter]
    fn thickness(&self) -> Vec<f64> {
        self.inner.thickness.clone()
    }

    /// World pose to place the film map at (the target's pose at coat
    /// time).
    #[getter]
    fn pose(&self) -> hub::PoseArrays {
        let t = self.inner.pose.translation;
        let q = self.inner.pose.rotation.coords;
        ([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])
    }

    /// Writes the film map as OBJ plus a sibling `.mtl`: the thickness
    /// banded onto a sequential ramp as face colors, bare substrate in a
    /// dark neutral. The studio and the USD export both read face colors
    /// back from this format (add the obstacle *without* a `color=`
    /// override).
    fn save_obj(&self, path: std::path::PathBuf) -> PyResult<()> {
        let mtl_path = path.with_extension("mtl");
        let mtl_name = mtl_path
            .file_name()
            .map(|n| n.to_string_lossy().to_string())
            .ok_or_else(|| PyValueError::new_err("path has no file name"))?;
        let (obj, mtl) = botrail_mesh::to_obj_with_mtl(&self.inner.mesh, &mtl_name);
        std::fs::write(&path, obj).map_err(|e| PyIOError::new_err(e.to_string()))?;
        std::fs::write(&mtl_path, mtl).map_err(|e| PyIOError::new_err(e.to_string()))
    }

    fn __repr__(&self) -> String {
        let spec = match self.inner.in_spec_ratio {
            Some(r) => format!(", {:.1}% in spec", r * 100.0),
            None => String::new(),
        };
        format!(
            "FilmCoat({:.1} um mean, {:.1}-{:.1} um{}, {:.1} cc on target, {} patches)",
            self.inner.mean * 1e6,
            self.inner.min * 1e6,
            self.inner.max * 1e6,
            spec,
            self.inner.deposited_volume * 1e6,
            self.inner.patch_count,
        )
    }
}

/// Face diagnosis of a toolpath: every sample attempted, all failures
/// collected. Truthy iff clean (`ok`).
#[pyclass(frozen, module = "botrail._core")]
struct ToolpathReport {
    inner: botrail_scene::toolpath::ToolpathReport,
}

#[pymethods]
impl ToolpathReport {
    /// Number of resampled path points attempted.
    #[getter]
    fn total_samples(&self) -> usize {
        self.inner.total_samples
    }

    /// True when every sample solved, stayed on its IK branch, and was
    /// collision-free.
    #[getter]
    fn ok(&self) -> bool {
        self.inner.ok()
    }

    /// One dict per failing sample: `{sample, move, kind, position,
    /// detail}` with `kind` in `"unreachable" | "config_jump" |
    /// "collision"` and `position` the world target the sample aimed at.
    #[getter]
    fn issues<'py>(&self, py: Python<'py>) -> PyResult<Vec<Bound<'py, pyo3::types::PyDict>>> {
        use botrail_scene::toolpath::IssueKind;
        self.inner
            .issues
            .iter()
            .map(|i| {
                let d = pyo3::types::PyDict::new(py);
                d.set_item("sample", i.sample)?;
                d.set_item("move", i.move_index)?;
                d.set_item(
                    "kind",
                    match i.kind {
                        IssueKind::Unreachable => "unreachable",
                        IssueKind::ConfigJump => "config_jump",
                        IssueKind::Collision => "collision",
                    },
                )?;
                d.set_item("position", (i.position.x, i.position.y, i.position.z))?;
                d.set_item("detail", i.detail.clone())?;
                Ok(d)
            })
            .collect()
    }

    fn __bool__(&self) -> bool {
        self.inner.ok()
    }

    fn __repr__(&self) -> String {
        if self.inner.ok() {
            format!("ToolpathReport(ok, {} samples)", self.inner.total_samples)
        } else {
            let first = &self.inner.issues[0];
            format!(
                "ToolpathReport({} issues / {} samples, first at sample {}: {})",
                self.inner.issues.len(),
                self.inner.total_samples,
                first.sample,
                first.detail
            )
        }
    }
}

/// Parses a G-code subset into toolpath-move JSON:
/// `{"moves": [...], "warnings": [...]}`. `bt.toolpath.from_gcode` wraps
/// this — call that instead.
/// The JSON Schema (draft 2020-12) of the `.botrail` project file, as a
/// string — generated from the Rust types the loader reads, so it is
/// always the contract `Scene.load_project` enforces. Doc comments are
/// the descriptions. Write it out for an editor or hand it to an agent
/// that authors projects directly.
#[pyfunction]
fn project_schema() -> String {
    botrail_scene::project::ProjectFile::json_schema()
}

#[pyfunction]
#[pyo3(signature = (text, chord_tol = 1e-4))]
fn _parse_gcode_json(text: &str, chord_tol: f64) -> PyResult<String> {
    let parsed =
        botrail_scene::gcode::parse_gcode(text, &botrail_scene::gcode::GcodeOptions { chord_tol })
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
    let msg = botrail_scene::toolpath::toolpath_msg(&botrail_scene::toolpath::Toolpath {
        name: String::new(),
        frame: None,
        moves: parsed.moves,
    });
    Ok(serde_json::json!({
        "moves": msg.moves,
        "warnings": parsed.warnings,
    })
    .to_string())
}

/// Parses an APT/CL subset into toolpath-move JSON:
/// `{"moves": [...], "warnings": [...]}`. `bt.toolpath.from_apt` wraps
/// this — call that instead.
#[pyfunction]
fn _parse_apt_json(text: &str) -> PyResult<String> {
    let parsed =
        botrail_scene::apt::parse_apt(text).map_err(|e| PyValueError::new_err(e.to_string()))?;
    let msg = botrail_scene::toolpath::toolpath_msg(&botrail_scene::toolpath::Toolpath {
        name: String::new(),
        frame: None,
        moves: parsed.moves,
    });
    Ok(serde_json::json!({
        "moves": msg.moves,
        "warnings": parsed.warnings,
    })
    .to_string())
}

#[pymodule]
fn _core(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Robot>()?;
    m.add_class::<Scene>()?;
    m.add_class::<IkResult>()?;
    m.add_class::<Group>()?;
    m.add_class::<Trajectory>()?;
    m.add_class::<SequenceTimeline>()?;
    m.add_class::<ClothTrack>()?;
    m.add_class::<LiveRollout>()?;
    m.add_class::<rl::VecRollout>()?;
    m.add_class::<ScenarioRuns>()?;
    m.add_class::<Span>()?;
    m.add_class::<SignalTrack>()?;
    m.add_class::<WordTrack>()?;
    m.add_class::<ScanFrame>()?;
    m.add_class::<Clearance>()?;
    m.add_class::<IoPoint>()?;
    m.add_class::<Exchange>()?;
    m.add_class::<ExchangePoint>()?;
    m.add_class::<IoFinding>()?;
    m.add_class::<IoReport>()?;
    m.add_class::<IoMap>()?;
    m.add_class::<Bom>()?;
    m.add_class::<Physics>()?;
    m.add_class::<PhysicsPlan>()?;
    m.add_class::<InterlockTable>()?;
    m.add_class::<CellReport>()?;
    m.add_class::<ToolpathReport>()?;
    m.add_class::<FeedReport>()?;
    m.add_class::<StockCarve>()?;
    m.add_class::<FilmCoat>()?;
    m.add_class::<PaintReport>()?;
    m.add_class::<StudioServer>()?;
    m.add_function(wrap_pyfunction!(serve_studio, m)?)?;
    m.add_function(wrap_pyfunction!(catalog::catalog_package, m)?)?;
    m.add_function(wrap_pyfunction!(project_schema, m)?)?;
    m.add_function(wrap_pyfunction!(_parse_gcode_json, m)?)?;
    m.add_function(wrap_pyfunction!(_parse_apt_json, m)?)?;
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    Ok(())
}
