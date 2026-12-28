//! Native tests. Every test that touches box3d holds `BOX3D`: worlds share global C state, so
//! the tests take turns.

use std::f32::consts::{FRAC_PI_2, PI};
use std::sync::{Arc, Mutex, MutexGuard};

use box3d::{BodyDef, BodyId, Filter, Quat, ShapeDef, SurfaceMaterial, Transform, Vec3, World};
use box3d_checked::{
    create_capsule, create_revolute_joint, create_spherical_joint, CapsuleDef, Rejected,
    RevoluteJointDef, SphericalJointDef, MAX_CONE_ANGLE, MAX_LIMIT_ANGLE,
};
use box3d_sys as sys;

static BOX3D: Mutex<()> = Mutex::new(());

fn lock() -> MutexGuard<'static, ()> {
    BOX3D.lock().unwrap_or_else(|e| e.into_inner())
}

fn dense() -> ShapeDef {
    ShapeDef {
        density: 1.0,
        ..ShapeDef::default()
    }
}

fn limb() -> CapsuleDef {
    CapsuleDef::new(
        Vec3::new(0.0, -0.4, 0.0),
        Vec3::new(0.0, 0.4, 0.0),
        0.1,
        dense(),
    )
    .unwrap()
}

fn at(x: f32, y: f32, z: f32) -> Transform {
    Transform::new(Vec3::new(x, y, z), Quat::IDENTITY)
}

fn raw_body(id: BodyId) -> sys::b3BodyId {
    let bits = id.to_bits();
    sys::b3BodyId {
        index1: (bits >> 32) as i32,
        world0: (bits >> 16) as u16,
        generation: bits as u16,
    }
}

fn raw_shape(id: box3d::ShapeId) -> sys::b3ShapeId {
    let bits = id.to_bits();
    sys::b3ShapeId {
        index1: (bits >> 32) as i32,
        world0: (bits >> 16) as u16,
        generation: bits as u16,
    }
}

fn raw_joint(id: box3d::JointId) -> sys::b3JointId {
    let bits = id.to_bits();
    sys::b3JointId {
        index1: (bits >> 32) as i32,
        world0: (bits >> 16) as u16,
        generation: bits as u16,
    }
}

#[test]
fn capsule_def_rejects_what_box3d_would_not_check() {
    let _g = lock();
    let (a, b) = (Vec3::new(0.0, -0.4, 0.0), Vec3::new(0.0, 0.4, 0.0));
    let def = |c1, c2, r, shape| CapsuleDef::new(c1, c2, r, shape).err();

    assert_eq!(
        def(Vec3::new(f32::NAN, 0.0, 0.0), b, 0.1, dense()),
        Some(Rejected::NotFinite("center1"))
    );
    assert_eq!(
        def(a, Vec3::new(0.0, f32::INFINITY, 0.0), 0.1, dense()),
        Some(Rejected::NotFinite("center2"))
    );
    assert_eq!(
        def(a, Vec3::new(0.0, 2.0e5, 0.0), 0.1, dense()),
        Some(Rejected::OutOfRange("center2"))
    );
    assert_eq!(
        def(a, b, f32::NAN, dense()),
        Some(Rejected::NotFinite("radius"))
    );
    for radius in [0.0, -0.1, 2.0e5] {
        assert_eq!(
            def(a, b, radius, dense()),
            Some(Rejected::OutOfRange("radius"))
        );
    }
    // A segment box3d would quietly turn into a sphere.
    assert_eq!(
        def(a, a, 0.1, dense()),
        Some(Rejected::OutOfRange("length"))
    );
    assert_eq!(
        def(a, Vec3::new(0.0, -0.395, 0.0), 0.1, dense()),
        Some(Rejected::OutOfRange("length"))
    );

    let shape = |f: fn(&mut ShapeDef)| {
        let mut s = dense();
        f(&mut s);
        def(a, b, 0.1, s)
    };
    assert_eq!(
        shape(|s| s.density = -1.0),
        Some(Rejected::OutOfRange("density"))
    );
    assert_eq!(
        shape(|s| s.density = f32::INFINITY),
        Some(Rejected::NotFinite("density"))
    );
    assert_eq!(
        shape(|s| s.friction = f32::NAN),
        Some(Rejected::NotFinite("friction"))
    );
    let material = |f: fn(&mut SurfaceMaterial)| {
        let mut m = SurfaceMaterial::default();
        f(&mut m);
        def(
            a,
            b,
            0.1,
            ShapeDef {
                surface_material: Some(m),
                ..dense()
            },
        )
    };
    assert_eq!(
        material(|m| m.friction = -0.5),
        Some(Rejected::OutOfRange("surface_material.friction"))
    );
    assert_eq!(
        material(|m| m.restitution = -0.5),
        Some(Rejected::OutOfRange("surface_material.restitution"))
    );
    assert_eq!(
        material(|m| m.rolling_resistance = f32::NAN),
        Some(Rejected::NotFinite("surface_material.rolling_resistance"))
    );
    assert_eq!(
        material(|m| m.tangent_velocity.z = f32::NEG_INFINITY),
        Some(Rejected::NotFinite("surface_material.tangent_velocity"))
    );
    assert_eq!(material(|_| ()), None);
}

#[test]
fn rejection_converts_into_a_string_error() {
    fn reducer_like() -> Result<(), String> {
        let _g = lock();
        CapsuleDef::new(Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0), -1.0, dense())?;
        Ok(())
    }
    assert_eq!(reducer_like(), Err("radius is out of range".to_string()));
}

#[test]
fn joint_defs_reject_bad_frames_limits_and_springs() {
    let _g = lock();
    let ok = at(0.0, 0.5, 0.0);
    let quat = |x, y, z, s| Transform::new(Vec3::ZERO, Quat::new(Vec3::new(x, y, z), s));

    type Case = (Transform, Transform, Rejected);
    let frames: [Case; 6] = [
        (at(f32::NAN, 0.0, 0.0), ok, Rejected::NotFinite("frame_a.p")),
        (ok, at(0.0, -3.0e5, 0.0), Rejected::OutOfRange("frame_b.p")),
        (
            quat(0.0, 0.0, 0.0, 0.0),
            ok,
            Rejected::OutOfRange("frame_a.q"),
        ),
        (
            ok,
            quat(0.0, 0.0, 0.0, 2.0),
            Rejected::OutOfRange("frame_b.q"),
        ),
        (
            ok,
            quat(0.0, f32::NAN, 0.0, 1.0),
            Rejected::NotFinite("frame_b.q"),
        ),
        // Finite components whose squared length overflows.
        (
            quat(f32::MAX, f32::MAX, 0.0, 0.0),
            ok,
            Rejected::OutOfRange("frame_a.q"),
        ),
    ];
    for (a, b, want) in frames {
        assert_eq!(SphericalJointDef::new(a, b).err(), Some(want));
        assert_eq!(RevoluteJointDef::new(a, b).err(), Some(want));
    }

    let spherical = SphericalJointDef::new(ok, ok).unwrap();
    for angle in [-0.1, MAX_CONE_ANGLE + 0.01, PI] {
        assert_eq!(
            spherical.cone_limit(angle).err(),
            Some(Rejected::OutOfRange("cone_limit"))
        );
    }
    assert_eq!(
        spherical.cone_limit(f32::NAN).err(),
        Some(Rejected::NotFinite("cone_limit"))
    );
    assert!(spherical.cone_limit(0.0).is_ok());
    assert!(spherical.cone_limit(FRAC_PI_2).is_ok());

    let revolute = RevoluteJointDef::new(ok, ok).unwrap();
    for (lower, upper) in [(0.5, 0.4), (-PI, 0.0), (0.0, PI)] {
        assert_eq!(
            spherical.twist_limit(lower, upper).err(),
            Some(Rejected::OutOfRange("twist_limit"))
        );
        assert_eq!(
            revolute.angle_limit(lower, upper).err(),
            Some(Rejected::OutOfRange("angle_limit"))
        );
    }
    assert_eq!(
        spherical.twist_limit(f32::NAN, 0.0).err(),
        Some(Rejected::NotFinite("twist_limit"))
    );
    assert_eq!(
        revolute.angle_limit(0.0, f32::INFINITY).err(),
        Some(Rejected::NotFinite("angle_limit"))
    );
    assert!(spherical
        .twist_limit(-MAX_LIMIT_ANGLE, MAX_LIMIT_ANGLE)
        .is_ok());
    assert!(revolute.angle_limit(0.3, 0.3).is_ok());

    assert_eq!(
        spherical.spring(-1.0, 0.5).err(),
        Some(Rejected::OutOfRange("spring.hertz"))
    );
    assert_eq!(
        revolute.spring(5.0, -0.5).err(),
        Some(Rejected::OutOfRange("spring.damping_ratio"))
    );
    assert_eq!(
        revolute.spring(f32::NAN, 0.5).err(),
        Some(Rejected::NotFinite("spring.hertz"))
    );
    assert!(spherical.spring(0.0, 0.0).is_ok());
}

#[test]
fn capsule_is_created_as_defined() {
    let _g = lock();
    let world = World::new(Vec3::ZERO);
    let body = world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    let filter = Filter {
        category_bits: 0x2,
        mask_bits: 0x4,
        group_index: -3,
    };
    let def = CapsuleDef::new(
        Vec3::new(0.0, -0.4, 0.0),
        Vec3::new(0.0, 0.4, 0.0),
        0.1,
        ShapeDef {
            density: 2.0,
            friction: 0.25,
            filter,
            ..ShapeDef::default()
        },
    )
    .unwrap();

    let shape = create_capsule(body, &def).unwrap();

    assert!(shape.is_valid());
    let raw = raw_shape(shape);
    // SAFETY: `shape` is valid.
    let (kind, capsule, friction, got_filter, owner) = unsafe {
        (
            sys::b3Shape_GetType(raw),
            sys::b3Shape_GetCapsule(raw),
            sys::b3Shape_GetFriction(raw),
            sys::b3Shape_GetFilter(raw),
            sys::b3Shape_GetBody(raw),
        )
    };
    assert_eq!(kind, sys::b3ShapeType_b3_capsuleShape);
    assert_eq!(
        (capsule.center1.y, capsule.center2.y, capsule.radius),
        (-0.4, 0.4, 0.1)
    );
    assert_eq!(friction, 0.25);
    assert_eq!(Filter::from(got_filter), filter);
    assert_eq!(owner.index1, raw_body(body).index1);
    // density * (cylinder + sphere volume)
    let volume = PI * 0.1 * 0.1 * 0.8 + 4.0 / 3.0 * PI * 0.1 * 0.1 * 0.1;
    assert!((body.mass() - 2.0 * volume).abs() < 1e-5);
}

#[test]
fn dead_and_made_up_bodies_are_rejected() {
    let _g = lock();
    let world = World::new(Vec3::ZERO);
    let live = world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    let destroyed = world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    destroyed.destroy();
    let other_world = World::new(Vec3::ZERO);
    let orphan = other_world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    drop(other_world);

    let joint = SphericalJointDef::new(at(0.0, 0.0, 0.0), at(0.0, 0.0, 0.0)).unwrap();
    let hinge = RevoluteJointDef::new(at(0.0, 0.0, 0.0), at(0.0, 0.0, 0.0)).unwrap();
    for dead in [
        destroyed,
        orphan,
        BodyId::from_bits(0),
        BodyId::from_bits(u64::MAX),
        // A live world, a body index far past its body count.
        BodyId::from_bits(live.to_bits() | (0x7fff_0000 << 32)),
    ] {
        assert_eq!(
            create_capsule(dead, &limb()).err(),
            Some(Rejected::DeadBody)
        );
        assert_eq!(
            create_spherical_joint(dead, live, &joint).err(),
            Some(Rejected::DeadBody)
        );
        assert_eq!(
            create_revolute_joint(live, dead, &hinge).err(),
            Some(Rejected::DeadBody)
        );
    }
}

#[test]
fn capsule_that_would_break_the_mass_is_refused() {
    let _g = lock();
    let world = World::new(Vec3::ZERO);
    let body = world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    create_capsule(body, &limb()).unwrap();
    let mass = body.mass();

    // Both definitions are valid value by value; only the body they produce is not.
    let infinite_mass = CapsuleDef::new(
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        0.5,
        ShapeDef {
            density: f32::MAX,
            ..ShapeDef::default()
        },
    )
    .unwrap();
    let huge_inertia = CapsuleDef::new(
        Vec3::new(0.0, -5.0e4, 0.0),
        Vec3::new(0.0, 5.0e4, 0.0),
        1.0e3,
        dense(),
    )
    .unwrap();
    for def in [infinite_mass, huge_inertia] {
        assert_eq!(
            create_capsule(body, &def).err(),
            Some(Rejected::MassOutOfRange)
        );
        assert_eq!(body.mass(), mass);
        // SAFETY: `body` is live.
        assert_eq!(unsafe { sys::b3Body_GetShapeCount(raw_body(body)) }, 1);
    }

    // Large and heavy by game standards is still fine: a 10 m water tank.
    let tank = CapsuleDef::new(
        Vec3::new(0.0, -10.0, 0.0),
        Vec3::new(0.0, 10.0, 0.0),
        10.0,
        ShapeDef {
            density: 1000.0,
            ..ShapeDef::default()
        },
    )
    .unwrap();
    create_capsule(body, &tank).unwrap();

    world.step(1.0 / 60.0, 4);
    let p = body.transform().unwrap().p;
    assert!(p.x.is_finite() && p.y.is_finite() && p.z.is_finite());
}

#[test]
fn spherical_joint_is_created_as_defined() {
    let _g = lock();
    let world = World::new(Vec3::ZERO);
    let a = world.spawn_body(BodyDef::dynamic_at(Vec3::new(0.0, 1.0, 0.0)));
    let b = world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    // Off unit length by less than the tolerance: accepted and normalized.
    let tilted = Quat::new(Vec3::new(0.0, 0.0, 0.7074), 0.7074);
    let def = SphericalJointDef::new(
        Transform::new(Vec3::new(0.0, -0.5, 0.0), tilted),
        at(0.0, 0.5, 0.0),
    )
    .unwrap()
    .cone_limit(0.6)
    .unwrap()
    .twist_limit(-0.2, 0.3)
    .unwrap()
    .spring(4.0, 0.7)
    .unwrap();

    let joint = create_spherical_joint(a, b, &def).unwrap();

    assert!(joint.is_valid());
    let raw = raw_joint(joint);
    // SAFETY: `joint` is a valid spherical joint.
    unsafe {
        assert_eq!(
            sys::b3Joint_GetType(raw),
            sys::b3JointType_b3_sphericalJoint
        );
        assert_eq!(sys::b3Joint_GetBodyA(raw).index1, raw_body(a).index1);
        assert_eq!(sys::b3Joint_GetBodyB(raw).index1, raw_body(b).index1);
        assert!(!sys::b3Joint_GetCollideConnected(raw));
        let frame_a = sys::b3Joint_GetLocalFrameA(raw);
        assert_eq!(frame_a.p.y, -0.5);
        let q = frame_a.q;
        let len_sq = q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z + q.s * q.s;
        assert!((len_sq - 1.0).abs() < 1e-6, "{len_sq}");
        assert_eq!(sys::b3Joint_GetLocalFrameB(raw).p.y, 0.5);
        assert!(sys::b3SphericalJoint_IsConeLimitEnabled(raw));
        assert_eq!(sys::b3SphericalJoint_GetConeLimit(raw), 0.6);
        assert!(sys::b3SphericalJoint_IsTwistLimitEnabled(raw));
        assert_eq!(sys::b3SphericalJoint_GetLowerTwistLimit(raw), -0.2);
        assert_eq!(sys::b3SphericalJoint_GetUpperTwistLimit(raw), 0.3);
        assert!(sys::b3SphericalJoint_IsSpringEnabled(raw));
        assert_eq!(sys::b3SphericalJoint_GetSpringHertz(raw), 4.0);
        assert_eq!(sys::b3SphericalJoint_GetSpringDampingRatio(raw), 0.7);
        assert!(!sys::b3SphericalJoint_IsMotorEnabled(raw));
    }

    // The widest limits the definition accepts reach box3d unclamped.
    let widest = SphericalJointDef::new(at(0.0, 0.0, 0.0), at(0.0, 0.0, 0.0))
        .unwrap()
        .cone_limit(MAX_CONE_ANGLE)
        .unwrap()
        .twist_limit(-MAX_LIMIT_ANGLE, MAX_LIMIT_ANGLE)
        .unwrap()
        .collide_connected(true);
    let raw = raw_joint(create_spherical_joint(b, a, &widest).unwrap());
    // SAFETY: the joint was just created.
    unsafe {
        assert_eq!(sys::b3SphericalJoint_GetConeLimit(raw), MAX_CONE_ANGLE);
        assert_eq!(
            sys::b3SphericalJoint_GetLowerTwistLimit(raw),
            -MAX_LIMIT_ANGLE
        );
        assert_eq!(
            sys::b3SphericalJoint_GetUpperTwistLimit(raw),
            MAX_LIMIT_ANGLE
        );
        assert!(!sys::b3SphericalJoint_IsSpringEnabled(raw));
        assert!(sys::b3Joint_GetCollideConnected(raw));
    }
}

#[test]
fn revolute_joint_is_created_as_defined() {
    let _g = lock();
    let world = World::new(Vec3::ZERO);
    let a = world.spawn_body(BodyDef::static_at(Vec3::new(0.0, 1.0, 0.0)));
    let b = world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    let def = RevoluteJointDef::new(at(0.0, -0.5, 0.0), at(0.0, 0.5, 0.0))
        .unwrap()
        .angle_limit(-0.25, 1.5)
        .unwrap()
        .spring(3.0, 1.0)
        .unwrap();

    let joint = create_revolute_joint(a, b, &def).unwrap();

    assert!(joint.is_valid());
    let raw = raw_joint(joint);
    // SAFETY: `joint` is a valid revolute joint.
    unsafe {
        assert_eq!(sys::b3Joint_GetType(raw), sys::b3JointType_b3_revoluteJoint);
        assert_eq!(sys::b3Joint_GetBodyA(raw).index1, raw_body(a).index1);
        assert_eq!(sys::b3Joint_GetBodyB(raw).index1, raw_body(b).index1);
        assert!(sys::b3RevoluteJoint_IsLimitEnabled(raw));
        assert_eq!(sys::b3RevoluteJoint_GetLowerLimit(raw), -0.25);
        assert_eq!(sys::b3RevoluteJoint_GetUpperLimit(raw), 1.5);
        assert!(sys::b3RevoluteJoint_IsSpringEnabled(raw));
        assert_eq!(sys::b3RevoluteJoint_GetSpringHertz(raw), 3.0);
        assert_eq!(sys::b3RevoluteJoint_GetSpringDampingRatio(raw), 1.0);
        assert!(!sys::b3RevoluteJoint_IsMotorEnabled(raw));
    }

    let free = RevoluteJointDef::new(at(0.0, 0.0, 0.0), at(0.0, 0.0, 0.0)).unwrap();
    let raw = raw_joint(create_revolute_joint(b, a, &free).unwrap());
    // SAFETY: the joint was just created.
    unsafe {
        assert!(!sys::b3RevoluteJoint_IsLimitEnabled(raw));
        assert!(!sys::b3RevoluteJoint_IsSpringEnabled(raw));
    }
}

#[test]
fn pairs_that_cannot_be_joined_are_rejected() {
    let _g = lock();
    let world = World::new(Vec3::ZERO);
    let dynamic = world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    let fixed = world.spawn_body(BodyDef::static_at(Vec3::ZERO));
    let fixed2 = world.spawn_body(BodyDef::static_at(Vec3::ZERO));
    let kinematic = world.spawn_body(BodyDef::kinematic_at(Vec3::ZERO));
    let other_world = World::new(Vec3::ZERO);
    let elsewhere = other_world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));

    let ball = SphericalJointDef::new(at(0.0, 0.0, 0.0), at(0.0, 0.0, 0.0)).unwrap();
    let hinge = RevoluteJointDef::new(at(0.0, 0.0, 0.0), at(0.0, 0.0, 0.0)).unwrap();
    let both = |a, b| {
        let (s, r) = (
            create_spherical_joint(a, b, &ball).err(),
            create_revolute_joint(a, b, &hinge).err(),
        );
        assert_eq!(s, r);
        s
    };

    assert_eq!(both(dynamic, dynamic), Some(Rejected::SameBody));
    assert_eq!(both(dynamic, elsewhere), Some(Rejected::DifferentWorlds));
    assert_eq!(both(elsewhere, dynamic), Some(Rejected::DifferentWorlds));
    assert_eq!(both(fixed, fixed2), Some(Rejected::NoDynamicBody));
    assert_eq!(both(fixed, kinematic), Some(Rejected::NoDynamicBody));
    // SAFETY: both bodies are live.
    let joints = unsafe {
        sys::b3Body_GetJointCount(raw_body(dynamic)) + sys::b3Body_GetJointCount(raw_body(fixed))
    };
    assert_eq!(joints, 0);

    assert_eq!(both(fixed, dynamic), None);
    assert_eq!(both(dynamic, kinematic), None);
}

#[test]
fn creating_during_a_step_is_refused() {
    let _g = lock();
    let world = World::new(Vec3::ZERO);
    let a = world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    let b = world.spawn_body(BodyDef::dynamic_at(Vec3::new(0.05, 0.0, 0.0)));
    // Overlapping spheres with custom filtering: the filter callback runs inside the step.
    let filtered = ShapeDef {
        enable_custom_filtering: true,
        ..dense()
    };
    a.create_sphere(Vec3::ZERO, 0.5, filtered);
    b.create_sphere(Vec3::ZERO, 0.5, filtered);

    let seen = Arc::new(Mutex::new(Vec::new()));
    let sink = Arc::clone(&seen);
    world.set_custom_filter(move |_, _| {
        let ball = SphericalJointDef::new(at(0.0, 0.0, 0.0), at(0.0, 0.0, 0.0)).unwrap();
        let hinge = RevoluteJointDef::new(at(0.0, 0.0, 0.0), at(0.0, 0.0, 0.0)).unwrap();
        sink.lock().unwrap().push((
            create_capsule(a, &limb()).err(),
            create_spherical_joint(a, b, &ball).err(),
            create_revolute_joint(a, b, &hinge).err(),
        ));
        true
    });
    world.step(1.0 / 60.0, 4);
    world.clear_custom_filter();

    let seen = seen.lock().unwrap();
    assert!(!seen.is_empty(), "the filter callback never ran");
    for refusals in seen.iter() {
        assert_eq!(
            *refusals,
            (
                Some(Rejected::Refused),
                Some(Rejected::Refused),
                Some(Rejected::Refused)
            )
        );
    }
}

/// An arm hung from a fixed shoulder by a ball joint, with a forearm on a limited hinge: after
/// two simulated seconds the joints still hold the bodies together and the hinge is within its
/// limit.
#[test]
fn jointed_capsules_stay_together_and_within_limits() {
    let _g = lock();
    let world = World::new(Vec3::new(0.0, -10.0, 0.0));
    let shoulder = world.spawn_body(BodyDef::static_at(Vec3::new(0.0, 3.0, 0.0)));
    let upper = world.spawn_body(BodyDef::dynamic_at(Vec3::new(0.5, 3.0, 0.0)));
    let lower = world.spawn_body(BodyDef::dynamic_at(Vec3::new(1.5, 3.0, 0.0)));
    // Limbs lie along x, so they start horizontal and swing down.
    let limb = CapsuleDef::new(
        Vec3::new(-0.4, 0.0, 0.0),
        Vec3::new(0.4, 0.0, 0.0),
        0.1,
        dense(),
    )
    .unwrap();
    create_capsule(upper, &limb).unwrap();
    create_capsule(lower, &limb).unwrap();

    let ball = SphericalJointDef::new(at(0.0, 0.0, 0.0), at(-0.5, 0.0, 0.0))
        .unwrap()
        .cone_limit(MAX_CONE_ANGLE)
        .unwrap();
    let shoulder_joint = create_spherical_joint(shoulder, upper, &ball).unwrap();
    let (lo, hi) = (-0.5, 0.5);
    let hinge = RevoluteJointDef::new(at(0.5, 0.0, 0.0), at(-0.5, 0.0, 0.0))
        .unwrap()
        .angle_limit(lo, hi)
        .unwrap();
    let elbow = create_revolute_joint(upper, lower, &hinge).unwrap();

    let start = lower.transform().unwrap().p;
    for _ in 0..120 {
        world.step(1.0 / 60.0, 4);
        // SAFETY: both joints are valid for the whole test.
        let (gap_shoulder, gap_elbow, angle) = unsafe {
            (
                sys::b3Joint_GetLinearSeparation(raw_joint(shoulder_joint)),
                sys::b3Joint_GetLinearSeparation(raw_joint(elbow)),
                sys::b3RevoluteJoint_GetAngle(raw_joint(elbow)),
            )
        };
        assert!(
            gap_shoulder.abs() < 0.05,
            "shoulder came apart: {gap_shoulder}"
        );
        assert!(gap_elbow.abs() < 0.05, "elbow came apart: {gap_elbow}");
        assert!(
            (lo - 0.05..=hi + 0.05).contains(&angle),
            "elbow past its limit: {angle}"
        );
    }
    let end = lower.transform().unwrap().p;
    assert!(end.y < start.y - 0.5, "the arm never swung down: {end:?}");
    assert!(end.x.is_finite() && end.y.is_finite() && end.z.is_finite());
}
