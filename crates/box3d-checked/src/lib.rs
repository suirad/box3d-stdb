//! Capsule shapes and spherical and revolute joints for bodies you hold only a [`BodyId`] for,
//! built from definitions that were checked first.
//!
//! The `box3d` 0.3.1 wrapper creates these only from `&Body` handles, and box3d itself checks its
//! arguments with debug asserts that release builds compile out. This crate fills both gaps: a
//! definition type can only be built from values box3d accepts, and a create call only reaches
//! box3d with live bodies. Every refusal is a [`Rejected`] value, never a panic, so the inputs
//! may come from an untrusted source such as a network row or a guest module.
//!
//! ```
//! use box3d::{BodyId, JointId, Quat, ShapeDef, Transform, Vec3};
//! use box3d_checked::{
//!     create_capsule, create_revolute_joint, CapsuleDef, Rejected, RevoluteJointDef,
//! };
//!
//! /// Gives two bodies a limb capsule each and hinges them like an elbow.
//! fn arm(upper: BodyId, lower: BodyId) -> Result<JointId, Rejected> {
//!     let limb = CapsuleDef::new(
//!         Vec3::new(0.0, -0.4, 0.0),
//!         Vec3::new(0.0, 0.4, 0.0),
//!         0.1,
//!         ShapeDef { density: 1.0, ..ShapeDef::default() },
//!     )?;
//!     create_capsule(upper, &limb)?;
//!     create_capsule(lower, &limb)?;
//!
//!     // The frames meet at the elbow, half a metre from each body's origin.
//!     let elbow = RevoluteJointDef::new(
//!         Transform::new(Vec3::new(0.0, -0.5, 0.0), Quat::IDENTITY),
//!         Transform::new(Vec3::new(0.0, 0.5, 0.0), Quat::IDENTITY),
//!     )?
//!     .angle_limit(0.0, 2.4)?;
//!     create_revolute_joint(upper, lower, &elbow)
//! }
//! ```
//!
//! # Threading
//!
//! box3d worlds are not thread-safe, and the wrapper's ids are `Send` and `Sync`. As with every
//! other id-tier call in the wrapper, call these functions from the thread that owns the world.
//! Called from inside a step (a contact or filter callback), a create call returns
//! [`Rejected::Refused`].

#![deny(missing_docs)]
#![deny(clippy::undocumented_unsafe_blocks)]

use core::f32::consts::{FRAC_PI_2, PI};
use core::fmt;

use box3d::{BodyId, JointId, Quat, ShapeDef, ShapeId, Transform, Vec3};
use box3d_sys as sys;

/// Largest magnitude a twist or hinge limit may have, in radians: box3d's own bound of 0.99 π.
pub const MAX_LIMIT_ANGLE: f32 = 0.99 * PI;

/// Largest cone half-angle a spherical joint may have, in radians: a quarter turn, the widest
/// cone box3d enforces.
pub const MAX_CONE_ANGLE: f32 = FRAC_PI_2;

/// Bound on a body's rotational inertia: a capsule is accepted only while every entry of the
/// body's inertia stays below this with the capsule added. Above it box3d's single-precision
/// inertia inversion overflows. The test is conservative, so a body within a small factor of the
/// bound may be refused as well.
pub const MAX_INERTIA: f32 = 1.0e12;

/// Why a definition or a create call was refused.
///
/// The `&'static str` names the offending field of the definition, as the constructor or setter
/// spells it (`"radius"`, `"frame_a.q"`, `"surface_material.friction"`).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[non_exhaustive]
pub enum Rejected {
    /// A value was NaN or infinite.
    NotFinite(&'static str),
    /// A value was finite but outside the range documented where it is set.
    OutOfRange(&'static str),
    /// A body id does not name a live body: it was destroyed, its world was, or it never
    /// existed.
    DeadBody,
    /// A joint was asked to connect a body to itself.
    SameBody,
    /// The two bodies of a joint live in different worlds.
    DifferentWorlds,
    /// Neither body of a joint is dynamic, so the joint could never act.
    NoDynamicBody,
    /// The shape would leave its body with a mass or rotational inertia box3d cannot simulate
    /// (see [`MAX_INERTIA`]).
    MassOutOfRange,
    /// box3d declined to create the object: its world is mid-step, or at its shape limit.
    Refused,
}

impl fmt::Display for Rejected {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotFinite(field) => write!(f, "{field} is not finite"),
            Self::OutOfRange(field) => write!(f, "{field} is out of range"),
            Self::DeadBody => f.write_str("body id does not name a live body"),
            Self::SameBody => f.write_str("a joint cannot connect a body to itself"),
            Self::DifferentWorlds => f.write_str("the joint's bodies are in different worlds"),
            Self::NoDynamicBody => f.write_str("neither of the joint's bodies is dynamic"),
            Self::MassOutOfRange => {
                f.write_str("the shape would give its body a mass box3d cannot simulate")
            }
            Self::Refused => f.write_str("box3d refused: the world is mid-step or full"),
        }
    }
}

impl std::error::Error for Rejected {}

/// Lets `?` carry a rejection out of code whose error type is `String`, such as a SpacetimeDB
/// reducer or a `box3d-stdb` world closure.
impl From<Rejected> for String {
    fn from(rejected: Rejected) -> Self {
        rejected.to_string()
    }
}

/// A capsule and its material, checked: build it with [`CapsuleDef::new`], attach it with
/// [`create_capsule`].
#[derive(Clone, Copy, Debug)]
pub struct CapsuleDef {
    center1: Vec3,
    center2: Vec3,
    radius: f32,
    shape: ShapeDef,
}

impl CapsuleDef {
    /// A capsule around the segment from `center1` to `center2`, in the body's local space.
    ///
    /// # Errors
    /// [`Rejected::NotFinite`] for any NaN or infinite value. [`Rejected::OutOfRange`] when:
    /// - a centre coordinate lies beyond box3d's world bound (100 km at the default length
    ///   unit);
    /// - `radius` is not positive, or exceeds that bound;
    /// - the segment (`"length"`) is not longer than 1 cm at the default length unit. Use a
    ///   sphere for that;
    /// - `shape.density`, `shape.friction`, or the friction, restitution or rolling resistance
    ///   of `shape.surface_material` is negative.
    pub fn new(
        center1: Vec3,
        center2: Vec3,
        radius: f32,
        shape: ShapeDef,
    ) -> Result<Self, Rejected> {
        let center1 = position(center1, "center1")?;
        let center2 = position(center2, "center2")?;
        let radius = finite(radius, "radius")?;
        if !(radius > 0.0 && radius <= huge()) {
            return Err(Rejected::OutOfRange("radius"));
        }
        let (dx, dy, dz) = (
            center2.x - center1.x,
            center2.y - center1.y,
            center2.z - center1.z,
        );
        // box3d silently builds a sphere when the segment is within its linear slop. Twice the
        // slop keeps this check clear of that comparison whatever the C compiler's rounding.
        let min_length = 2.0 * linear_slop();
        if dx * dx + dy * dy + dz * dz <= min_length * min_length {
            return Err(Rejected::OutOfRange("length"));
        }
        check_shape(&shape)?;
        Ok(Self {
            center1,
            center2,
            radius,
            shape,
        })
    }
}

/// A spherical (ball-and-socket) joint, checked: the origin of frame B on body B is pinned to
/// the origin of frame A on body A, and the bodies rotate freely about it unless limited.
///
/// Build it with [`SphericalJointDef::new`], narrow it with the limit and spring setters, and
/// create it with [`create_spherical_joint`]. Bodies joined by it do not collide with each other
/// unless [`collide_connected`](Self::collide_connected) says so.
#[derive(Clone, Copy, Debug)]
pub struct SphericalJointDef {
    frame_a: Transform,
    frame_b: Transform,
    cone: Option<f32>,
    twist: Option<(f32, f32)>,
    spring: Option<(f32, f32)>,
    collide_connected: bool,
}

impl SphericalJointDef {
    /// A free joint between `frame_a`, in body A's local space, and `frame_b`, in body B's.
    ///
    /// A rotation may be slightly off unit length (as after a few multiplications); it is
    /// normalized.
    ///
    /// # Errors
    /// [`Rejected::NotFinite`] for any NaN or infinite value. [`Rejected::OutOfRange`] when a
    /// position (`"frame_a.p"`) lies beyond box3d's world bound, or a rotation (`"frame_a.q"`)
    /// is not close to unit length, the zero quaternion included.
    pub fn new(frame_a: Transform, frame_b: Transform) -> Result<Self, Rejected> {
        Ok(Self {
            frame_a: frame(frame_a, "frame_a.p", "frame_a.q")?,
            frame_b: frame(frame_b, "frame_b.p", "frame_b.q")?,
            cone: None,
            twist: None,
            spring: None,
            collide_connected: false,
        })
    }

    /// Keeps frame B's z-axis within `angle` radians of frame A's z-axis.
    ///
    /// # Errors
    /// [`Rejected::NotFinite`], or [`Rejected::OutOfRange`] unless `angle` is within
    /// `0.0..=`[`MAX_CONE_ANGLE`].
    pub fn cone_limit(mut self, angle: f32) -> Result<Self, Rejected> {
        let angle = finite(angle, "cone_limit")?;
        if !(0.0..=MAX_CONE_ANGLE).contains(&angle) {
            return Err(Rejected::OutOfRange("cone_limit"));
        }
        self.cone = Some(angle);
        Ok(self)
    }

    /// Keeps the rotation about frame B's z-axis within `lower..=upper` radians.
    ///
    /// # Errors
    /// [`Rejected::NotFinite`], or [`Rejected::OutOfRange`] unless
    /// `-`[`MAX_LIMIT_ANGLE`]` <= lower <= upper <= `[`MAX_LIMIT_ANGLE`].
    pub fn twist_limit(mut self, lower: f32, upper: f32) -> Result<Self, Rejected> {
        self.twist = Some(angle_range(lower, upper, "twist_limit")?);
        Ok(self)
    }

    /// Adds a spring that pulls frame B's orientation towards frame A's, giving the joint
    /// stiffness. `hertz` is its frequency in cycles per second; `damping_ratio` is 1.0 for
    /// critical damping.
    ///
    /// # Errors
    /// [`Rejected::NotFinite`], or [`Rejected::OutOfRange`] when either value is negative.
    pub fn spring(mut self, hertz: f32, damping_ratio: f32) -> Result<Self, Rejected> {
        self.spring = Some(spring(hertz, damping_ratio)?);
        Ok(self)
    }

    /// Whether the two joined bodies collide with each other. Off by default.
    pub fn collide_connected(mut self, collide: bool) -> Self {
        self.collide_connected = collide;
        self
    }
}

/// A revolute (hinge) joint, checked: the origin of frame B on body B is pinned to the origin of
/// frame A on body A, and the bodies rotate only about the frames' shared z-axis.
///
/// Build it with [`RevoluteJointDef::new`], narrow it with the limit and spring setters, and
/// create it with [`create_revolute_joint`]. Bodies joined by it do not collide with each other
/// unless [`collide_connected`](Self::collide_connected) says so.
#[derive(Clone, Copy, Debug)]
pub struct RevoluteJointDef {
    frame_a: Transform,
    frame_b: Transform,
    limit: Option<(f32, f32)>,
    spring: Option<(f32, f32)>,
    collide_connected: bool,
}

impl RevoluteJointDef {
    /// A free hinge between `frame_a`, in body A's local space, and `frame_b`, in body B's. The
    /// hinge angle is zero when the two frames coincide.
    ///
    /// A rotation may be slightly off unit length (as after a few multiplications); it is
    /// normalized.
    ///
    /// # Errors
    /// [`Rejected::NotFinite`] for any NaN or infinite value. [`Rejected::OutOfRange`] when a
    /// position (`"frame_a.p"`) lies beyond box3d's world bound, or a rotation (`"frame_a.q"`)
    /// is not close to unit length, the zero quaternion included.
    pub fn new(frame_a: Transform, frame_b: Transform) -> Result<Self, Rejected> {
        Ok(Self {
            frame_a: frame(frame_a, "frame_a.p", "frame_a.q")?,
            frame_b: frame(frame_b, "frame_b.p", "frame_b.q")?,
            limit: None,
            spring: None,
            collide_connected: false,
        })
    }

    /// Keeps the hinge angle within `lower..=upper` radians.
    ///
    /// # Errors
    /// [`Rejected::NotFinite`], or [`Rejected::OutOfRange`] unless
    /// `-`[`MAX_LIMIT_ANGLE`]` <= lower <= upper <= `[`MAX_LIMIT_ANGLE`].
    pub fn angle_limit(mut self, lower: f32, upper: f32) -> Result<Self, Rejected> {
        self.limit = Some(angle_range(lower, upper, "angle_limit")?);
        Ok(self)
    }

    /// Adds a spring that pulls the hinge angle towards zero, giving the joint stiffness.
    /// `hertz` is its frequency in cycles per second; `damping_ratio` is 1.0 for critical
    /// damping.
    ///
    /// # Errors
    /// [`Rejected::NotFinite`], or [`Rejected::OutOfRange`] when either value is negative.
    pub fn spring(mut self, hertz: f32, damping_ratio: f32) -> Result<Self, Rejected> {
        self.spring = Some(spring(hertz, damping_ratio)?);
        Ok(self)
    }

    /// Whether the two joined bodies collide with each other. Off by default.
    pub fn collide_connected(mut self, collide: bool) -> Self {
        self.collide_connected = collide;
        self
    }
}

/// Attaches a capsule to `body` and updates the body's mass from it.
///
/// The shape belongs to the body and is destroyed with it; destroy it earlier with
/// [`ShapeId::destroy`].
///
/// # Errors
/// - [`Rejected::DeadBody`] when `body` is not live.
/// - [`Rejected::MassOutOfRange`] when the capsule's size and density would leave the body with
///   a non-finite mass or a rotational inertia past [`MAX_INERTIA`].
/// - [`Rejected::Refused`] when the world is mid-step or at box3d's shape limit.
pub fn create_capsule(body: BodyId, def: &CapsuleDef) -> Result<ShapeId, Rejected> {
    let raw_body = live_body(body)?;
    let raw_def = raw_shape_def(&def.shape);
    let capsule = sys::b3Capsule {
        center1: def.center1.into(),
        center2: def.center2.into(),
        radius: def.radius,
    };
    // Checked before the shape exists: box3d folds a shape's mass into the body as it creates
    // it, and a non-finite centre of mass does not come out again when the shape is destroyed.
    if !mass_stays_in_range(raw_body, &capsule, def.shape.density) {
        return Err(Rejected::MassOutOfRange);
    }
    // SAFETY: `raw_body` names a live body (`live_body`), which box3d requires and does not check
    // itself in release builds. Both pointers are to locals that outlive the call, and box3d
    // copies what it keeps. `raw_def` starts from `b3DefaultShapeDef`, so it carries box3d's
    // definition cookie and null name, user-data and material-array pointers. Every float in it
    // and in `capsule` is finite and in range (`CapsuleDef::new`).
    let shape = unsafe { sys::b3CreateCapsuleShape(raw_body, &raw_def, &capsule) };
    // SAFETY: `b3Shape_IsValid` accepts any id, the null id box3d returns on refusal included.
    if !unsafe { sys::b3Shape_IsValid(shape) } {
        return Err(Rejected::Refused);
    }
    Ok(ShapeId::from_bits(id_bits(
        shape.index1,
        shape.world0,
        shape.generation,
    )))
}

/// Joins `body_a` and `body_b` with a spherical joint. Sleeping bodies are woken.
///
/// The joint is destroyed with either body; destroy it earlier with [`JointId::destroy`].
///
/// # Errors
/// - [`Rejected::DeadBody`] when either body is not live.
/// - [`Rejected::SameBody`], [`Rejected::DifferentWorlds`] or [`Rejected::NoDynamicBody`] when
///   the pair cannot be joined.
/// - [`Rejected::Refused`] when the world is mid-step.
pub fn create_spherical_joint(
    body_a: BodyId,
    body_b: BodyId,
    def: &SphericalJointDef,
) -> Result<JointId, Rejected> {
    let (world, raw_a, raw_b) = joint_bodies(body_a, body_b)?;
    // SAFETY: no preconditions; returns a definition by value.
    let mut raw = unsafe { sys::b3DefaultSphericalJointDef() };
    fill_base(
        &mut raw.base,
        raw_a,
        raw_b,
        def.frame_a,
        def.frame_b,
        def.collide_connected,
    );
    if let Some(angle) = def.cone {
        raw.enableConeLimit = true;
        raw.coneAngle = angle;
    }
    if let Some((lower, upper)) = def.twist {
        raw.enableTwistLimit = true;
        raw.lowerTwistAngle = lower;
        raw.upperTwistAngle = upper;
    }
    if let Some((hertz, damping_ratio)) = def.spring {
        raw.enableSpring = true;
        raw.hertz = hertz;
        raw.dampingRatio = damping_ratio;
    }
    // SAFETY: `joint_bodies` returned a live world and two distinct live bodies in it, which
    // box3d requires and does not check itself in release builds. `raw` starts from
    // `b3DefaultSphericalJointDef`, so it carries box3d's definition cookie and a null user-data
    // pointer, and every value written into it is finite and in range (`SphericalJointDef`). The
    // pointer is to a local that outlives the call.
    joint_id(unsafe { sys::b3CreateSphericalJoint(world, &raw) })
}

/// Joins `body_a` and `body_b` with a revolute joint. Sleeping bodies are woken.
///
/// The joint is destroyed with either body; destroy it earlier with [`JointId::destroy`].
///
/// # Errors
/// - [`Rejected::DeadBody`] when either body is not live.
/// - [`Rejected::SameBody`], [`Rejected::DifferentWorlds`] or [`Rejected::NoDynamicBody`] when
///   the pair cannot be joined.
/// - [`Rejected::Refused`] when the world is mid-step.
pub fn create_revolute_joint(
    body_a: BodyId,
    body_b: BodyId,
    def: &RevoluteJointDef,
) -> Result<JointId, Rejected> {
    let (world, raw_a, raw_b) = joint_bodies(body_a, body_b)?;
    // SAFETY: no preconditions; returns a definition by value.
    let mut raw = unsafe { sys::b3DefaultRevoluteJointDef() };
    fill_base(
        &mut raw.base,
        raw_a,
        raw_b,
        def.frame_a,
        def.frame_b,
        def.collide_connected,
    );
    if let Some((lower, upper)) = def.limit {
        raw.enableLimit = true;
        raw.lowerAngle = lower;
        raw.upperAngle = upper;
    }
    if let Some((hertz, damping_ratio)) = def.spring {
        raw.enableSpring = true;
        raw.hertz = hertz;
        raw.dampingRatio = damping_ratio;
    }
    // SAFETY: as for `b3CreateSphericalJoint` in `create_spherical_joint`: a live world, two
    // distinct live bodies in it, a definition that starts from box3d's default and holds only
    // checked values (`RevoluteJointDef`), and a pointer to a local that outlives the call.
    joint_id(unsafe { sys::b3CreateRevoluteJoint(world, &raw) })
}

fn finite(value: f32, field: &'static str) -> Result<f32, Rejected> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(Rejected::NotFinite(field))
    }
}

fn non_negative(value: f32, field: &'static str) -> Result<f32, Rejected> {
    if finite(value, field)? >= 0.0 {
        Ok(value)
    } else {
        Err(Rejected::OutOfRange(field))
    }
}

fn length_units() -> f32 {
    // SAFETY: no preconditions; reads a global box3d initializes statically.
    unsafe { sys::b3GetLengthUnitsPerMeter() }
}

/// box3d's `B3_HUGE`: the bound past which it treats a coordinate as a bad value.
fn huge() -> f32 {
    1.0e5 * length_units()
}

/// box3d's `B3_LINEAR_SLOP`.
fn linear_slop() -> f32 {
    0.005 * length_units()
}

fn position(value: Vec3, field: &'static str) -> Result<Vec3, Rejected> {
    let huge = huge();
    for c in [value.x, value.y, value.z] {
        if finite(c, field)?.abs() > huge {
            return Err(Rejected::OutOfRange(field));
        }
    }
    Ok(value)
}

fn unit_quat(q: Quat, field: &'static str) -> Result<Quat, Rejected> {
    for c in [q.v.x, q.v.y, q.v.z, q.s] {
        finite(c, field)?;
    }
    let len_sq = q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z + q.s * q.s;
    // Finite components can still overflow the sum; the range test rejects that too.
    if !(0.999..=1.001).contains(&len_sq) {
        return Err(Rejected::OutOfRange(field));
    }
    let inv = 1.0 / len_sq.sqrt();
    Ok(Quat::new(
        Vec3::new(q.v.x * inv, q.v.y * inv, q.v.z * inv),
        q.s * inv,
    ))
}

fn frame(
    value: Transform,
    position_field: &'static str,
    rotation_field: &'static str,
) -> Result<Transform, Rejected> {
    Ok(Transform::new(
        position(value.p, position_field)?,
        unit_quat(value.q, rotation_field)?,
    ))
}

fn angle_range(lower: f32, upper: f32, field: &'static str) -> Result<(f32, f32), Rejected> {
    let (lower, upper) = (finite(lower, field)?, finite(upper, field)?);
    if -MAX_LIMIT_ANGLE <= lower && lower <= upper && upper <= MAX_LIMIT_ANGLE {
        Ok((lower, upper))
    } else {
        Err(Rejected::OutOfRange(field))
    }
}

fn spring(hertz: f32, damping_ratio: f32) -> Result<(f32, f32), Rejected> {
    Ok((
        non_negative(hertz, "spring.hertz")?,
        non_negative(damping_ratio, "spring.damping_ratio")?,
    ))
}

fn check_shape(def: &ShapeDef) -> Result<(), Rejected> {
    non_negative(def.density, "density")?;
    non_negative(def.friction, "friction")?;
    if let Some(material) = def.surface_material {
        non_negative(material.friction, "surface_material.friction")?;
        non_negative(material.restitution, "surface_material.restitution")?;
        non_negative(
            material.rolling_resistance,
            "surface_material.rolling_resistance",
        )?;
        let v = material.tangent_velocity;
        for c in [v.x, v.y, v.z] {
            finite(c, "surface_material.tangent_velocity")?;
        }
    }
    Ok(())
}

fn raw_shape_def(def: &ShapeDef) -> sys::b3ShapeDef {
    // SAFETY: no preconditions; returns a definition by value.
    let mut raw = unsafe { sys::b3DefaultShapeDef() };
    raw.density = def.density;
    raw.baseMaterial = match def.surface_material {
        Some(material) => material.into(),
        None => {
            // SAFETY: no preconditions; returns a material by value.
            let mut material = unsafe { sys::b3DefaultSurfaceMaterial() };
            material.friction = def.friction;
            material
        }
    };
    raw.filter = def.filter.into();
    raw.isSensor = def.is_sensor;
    raw.enableSensorEvents = def.enable_sensor_events;
    raw.enableContactEvents = def.enable_contact_events;
    raw.enableHitEvents = def.enable_hit_events;
    raw.enablePreSolveEvents = def.enable_pre_solve_events;
    raw.enableCustomFiltering = def.enable_custom_filtering;
    raw.invokeContactCreation = def.invoke_contact_creation;
    raw
}

fn fill_base(
    base: &mut sys::b3JointDef,
    body_a: sys::b3BodyId,
    body_b: sys::b3BodyId,
    frame_a: Transform,
    frame_b: Transform,
    collide_connected: bool,
) {
    base.bodyIdA = body_a;
    base.bodyIdB = body_b;
    base.localFrameA = frame_a.into();
    base.localFrameB = frame_b.into();
    base.collideConnected = collide_connected;
}

/// The wrapper's ids expose their raw fields only through `to_bits` and `from_bits`: index in the
/// high 32 bits, world in the next 16, generation in the low 16. The tests read created objects
/// back through box3d, so a wrapper release that moved these bits would fail them.
fn id_bits(index1: i32, world0: u16, generation: u16) -> u64 {
    ((index1 as u32 as u64) << 32) | (u64::from(world0) << 16) | u64::from(generation)
}

fn live_body(body: BodyId) -> Result<sys::b3BodyId, Rejected> {
    let bits = body.to_bits();
    let raw = sys::b3BodyId {
        index1: (bits >> 32) as i32,
        world0: (bits >> 16) as u16,
        generation: bits as u16,
    };
    // SAFETY: `b3Body_IsValid` accepts any id: it bounds-checks the world and body indices
    // before it reads either, then compares generations.
    if unsafe { sys::b3Body_IsValid(raw) } {
        Ok(raw)
    } else {
        Err(Rejected::DeadBody)
    }
}

fn joint_bodies(
    body_a: BodyId,
    body_b: BodyId,
) -> Result<(sys::b3WorldId, sys::b3BodyId, sys::b3BodyId), Rejected> {
    let raw_a = live_body(body_a)?;
    let raw_b = live_body(body_b)?;
    if body_a == body_b {
        return Err(Rejected::SameBody);
    }
    // box3d looks both bodies up in the one world it is handed, without checking they are in it.
    if raw_a.world0 != raw_b.world0 {
        return Err(Rejected::DifferentWorlds);
    }
    let is_dynamic = |raw| {
        // SAFETY: called only with `raw_a` and `raw_b`, both live (`live_body`).
        unsafe { sys::b3Body_GetType(raw) == sys::b3BodyType_b3_dynamicBody }
    };
    if !is_dynamic(raw_a) && !is_dynamic(raw_b) {
        return Err(Rejected::NoDynamicBody);
    }
    // SAFETY: `raw_a` is live, so the world it names is too.
    let world = unsafe { sys::b3Body_GetWorld(raw_a) };
    Ok((world, raw_a, raw_b))
}

fn joint_id(raw: sys::b3JointId) -> Result<JointId, Rejected> {
    // SAFETY: `b3Joint_IsValid` accepts any id, the null id box3d returns on refusal included.
    if unsafe { sys::b3Joint_IsValid(raw) } {
        Ok(JointId::from_bits(id_bits(
            raw.index1,
            raw.world0,
            raw.generation,
        )))
    } else {
        Err(Rejected::Refused)
    }
}

/// Whether `body` keeps a finite mass and an inertia within [`MAX_INERTIA`] once a capsule of
/// this `density` is added. The estimate bounds every entry of the combined inertia from above.
fn mass_stays_in_range(body: sys::b3BodyId, capsule: &sys::b3Capsule, density: f32) -> bool {
    // A sum, not a maximum: it carries NaN and infinity through to the comparison below.
    let magnitude = |m: sys::b3Matrix3| -> f32 {
        [m.cx, m.cy, m.cz]
            .iter()
            .flat_map(|c| [c.x, c.y, c.z])
            .map(f32::abs)
            .sum()
    };
    // SAFETY: a pure function of its arguments; the pointer is to a live reference.
    let added = unsafe { sys::b3ComputeCapsuleMass(capsule, density) };
    // SAFETY: callers pass a live body.
    let current = unsafe { sys::b3Body_GetMassData(body) };
    let total = current.mass + added.mass;
    // Parallel-axis term for moving both inertias to the combined centre of mass: the reduced
    // mass times the squared distance between the two centres.
    let (dx, dy, dz) = (
        added.center.x - current.center.x,
        added.center.y - current.center.y,
        added.center.z - current.center.z,
    );
    let shift = if total > 0.0 {
        current.mass * added.mass / total * (dx * dx + dy * dy + dz * dz)
    } else {
        0.0
    };
    // NaN fails both comparisons, so it is refused with the out-of-range values.
    total.is_finite()
        && magnitude(current.inertia) + magnitude(added.inertia) + shift <= MAX_INERTIA
}
