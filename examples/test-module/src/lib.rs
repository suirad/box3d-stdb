//! Drops a sphere, steps the world, records where it lands.

use box3d::{BodyDef, Quat, ShapeDef, Vec3, World};
// Brings the `.b3_body()` accessor into scope; the mirror table lives in box3d-stdb.
use box3d_stdb::b3_body;
use spacetimedb::{ReducerContext, Table};

const DT: f32 = 1.0 / 60.0;
const SUBSTEPS: i32 = 4;

#[spacetimedb::table(accessor = drop_result, public)]
pub struct DropResult {
    #[primary_key]
    #[auto_inc]
    pub id: u64,
    pub steps: u32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub vz: f32,
    pub mass: f32,
    pub awake: bool,
    pub gravity_z: f32,
    pub awake_bodies: i32,
}

#[spacetimedb::reducer(init)]
pub fn init(_ctx: &ReducerContext) {
    // box3d warnings (b3Log) -> module log; without this they vanish.
    box3d_stdb::install_box3d_logging();
}

#[spacetimedb::table(accessor = bench_result, public)]
pub struct BenchResult {
    #[primary_key]
    #[auto_inc]
    pub id: u64,
    pub bodies: u32,
    pub steps: u32,
    /// Position checksum — cross-variant determinism probe.
    pub sum_x: f64,
    pub sum_y: f64,
    pub sum_z: f64,
    pub awake_bodies: i32,
}

#[spacetimedb::table(accessor = mem_probe, public)]
pub struct MemProbe {
    #[primary_key]
    #[auto_inc]
    pub id: u64,
    pub label: String,
    pub world_count: i32,
    pub byte_count: i32,
}

#[spacetimedb::reducer]
pub fn make_world(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    box3d_stdb::create_world(ctx, world_key, &box3d_stdb::WorldDef::default())
}

#[spacetimedb::reducer]
pub fn make_ephemeral(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    box3d_stdb::create_world(
        ctx,
        world_key,
        &box3d_stdb::WorldDef {
            persistence: box3d_stdb::Persistence::Ephemeral,
            ..Default::default()
        },
    )
}

#[spacetimedb::reducer]
pub fn step_world(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    box3d_stdb::with_world(ctx, world_key, DT, SUBSTEPS, |_w| Ok(()), |_w| Ok(())).map(|_| ())
}

#[spacetimedb::reducer]
pub fn probe_mem(ctx: &ReducerContext, label: String) {
    ctx.db.mem_probe().insert(MemProbe {
        id: 0,
        label,
        world_count: box3d::world_count(),
        byte_count: box3d_stdb::c_byte_count(),
    });
}

#[spacetimedb::reducer]
pub fn fail_rebuild(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |_| Err("intentional rebuild failure".into()),
        |_| Ok(()),
    )
    .map(|_| ())
}

#[spacetimedb::reducer]
pub fn poison_world(ctx: &ReducerContext, world_key: u64) {
    // Swallow the Err so the tx commits — the in-memory poison must persist for the next call.
    if let Err(e) = box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |_| Ok(()),
        |_| Err::<(), String>("intentional poison".into()),
    ) {
        log::warn!("poison_world {world_key}: {e}");
    }
}

#[spacetimedb::reducer]
pub fn remove_world(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    box3d_stdb::destroy_world(ctx, world_key)
}

/// Smoke test to verify everything works
#[spacetimedb::reducer]
pub fn drop_sphere(ctx: &ReducerContext, steps: u32) {
    let world = World::new(Vec3::new(0.0, 0.0, -10.0));
    let body = world.create_body(BodyDef::dynamic_at(Vec3::new(0.0, 0.0, 10.0)));
    // ShapeDef::default() is density 0.0 => zero-mass body that ignores gravity.
    let def = ShapeDef {
        density: 1.0,
        ..ShapeDef::default()
    };
    // Shape is RAII — dropping it destroys the C shape (and zeroes body mass),
    // so it must outlive the steps.
    let _sphere = body.create_sphere(Vec3::ZERO, 0.5, def);
    for _ in 0..steps {
        world.step(1.0 / 60.0, 4);
    }
    let p = body.position();
    let v = body.linear_velocity();
    ctx.db.drop_result().insert(DropResult {
        id: 0,
        steps,
        x: p.x,
        y: p.y,
        z: p.z,
        vz: v.z,
        mass: body.mass(),
        awake: body.is_awake(),
        gravity_z: world.gravity().z,
        awake_bodies: world.awake_body_count(),
    });
}

/// Runs the checked constructors inside the module: a jointed capsule arm that must hold together while it
/// swings, then the refusals, which must come back as errors (a panic here would trap the
/// module). `Err` names the first expectation that failed. The world is dropped at the end, so
/// the C heap must return to where it started.
#[spacetimedb::reducer]
pub fn checked_selftest(_ctx: &ReducerContext) -> Result<(), String> {
    use box3d::{BodyId, Transform};
    use box3d_stdb::{
        create_capsule, create_revolute_joint, create_spherical_joint, CapsuleDef, Rejected,
        RevoluteJointDef, SphericalJointDef,
    };

    fn expect(what: &str, ok: bool) -> Result<(), String> {
        if ok {
            Ok(())
        } else {
            Err(format!("checked_selftest: {what}"))
        }
    }
    let rejected = |e: Rejected| format!("checked_selftest: unexpected rejection: {e}");
    let at = |x: f32| Transform::new(Vec3::new(x, 0.0, 0.0), Quat::IDENTITY);
    let dense = ShapeDef {
        density: 1.0,
        ..ShapeDef::default()
    };

    let world = World::new(Vec3::new(0.0, 0.0, -10.0));
    let shoulder = world.spawn_body(BodyDef::static_at(Vec3::new(0.0, 0.0, 3.0)));
    let upper = world.spawn_body(BodyDef::dynamic_at(Vec3::new(0.5, 0.0, 3.0)));
    let lower = world.spawn_body(BodyDef::dynamic_at(Vec3::new(1.5, 0.0, 3.0)));
    let limb = CapsuleDef::new(
        Vec3::new(-0.4, 0.0, 0.0),
        Vec3::new(0.4, 0.0, 0.0),
        0.1,
        dense,
    )
    .map_err(rejected)?;
    let ball = SphericalJointDef::new(at(0.0), at(-0.5))
        .and_then(|d| d.cone_limit(1.5))
        .and_then(|d| d.twist_limit(-0.5, 0.5))
        .map_err(rejected)?;
    let hinge = RevoluteJointDef::new(at(0.5), at(-0.5))
        .and_then(|d| d.angle_limit(-0.5, 0.5))
        .and_then(|d| d.spring(2.0, 0.5))
        .map_err(rejected)?;

    let shape = create_capsule(upper, &limb).map_err(rejected)?;
    create_capsule(lower, &limb).map_err(rejected)?;
    let shoulder_joint = create_spherical_joint(shoulder, upper, &ball).map_err(rejected)?;
    let elbow = create_revolute_joint(upper, lower, &hinge).map_err(rejected)?;
    expect(
        "created ids are valid",
        shape.is_valid() && shoulder_joint.is_valid() && elbow.is_valid(),
    )?;
    expect("capsule gives mass", upper.mass() > 0.0)?;

    for _ in 0..120 {
        world.step(DT, SUBSTEPS);
    }
    let (Some(u), Some(l)) = (upper.transform(), lower.transform()) else {
        return Err("checked_selftest: bodies vanished".into());
    };
    let (dx, dy, dz) = (l.p.x - u.p.x, l.p.y - u.p.y, l.p.z - u.p.z);
    let apart = (dx * dx + dy * dy + dz * dz).sqrt();
    expect("arm swung down", l.p.z.is_finite() && l.p.z < 2.5)?;
    // The elbow keeps the two origins a limb apart; its limit lets that shrink only slightly.
    expect("elbow holds", (0.9..=1.05).contains(&apart))?;

    let nan = CapsuleDef::new(Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0), f32::NAN, dense);
    expect(
        "NaN radius",
        nan.err() == Some(Rejected::NotFinite("radius")),
    )?;
    expect(
        "zero rotation",
        SphericalJointDef::new(
            Transform::new(Vec3::ZERO, Quat::new(Vec3::ZERO, 0.0)),
            at(0.0),
        )
        .err()
            == Some(Rejected::OutOfRange("frame_a.q")),
    )?;
    let gone = world.spawn_body(BodyDef::dynamic_at(Vec3::ZERO));
    gone.destroy();
    for dead in [gone, BodyId::from_bits(0), BodyId::from_bits(u64::MAX)] {
        expect(
            "capsule on a dead body",
            create_capsule(dead, &limb).err() == Some(Rejected::DeadBody),
        )?;
        expect(
            "joint to a dead body",
            create_spherical_joint(dead, upper, &ball).err() == Some(Rejected::DeadBody)
                && create_revolute_joint(upper, dead, &hinge).err() == Some(Rejected::DeadBody),
        )?;
    }
    expect(
        "joint to itself",
        create_revolute_joint(upper, upper, &hinge).err() == Some(Rejected::SameBody),
    )?;
    let fixed = world.spawn_body(BodyDef::static_at(Vec3::ZERO));
    expect(
        "joint without a dynamic body",
        create_spherical_joint(shoulder, fixed, &ball).err() == Some(Rejected::NoDynamicBody),
    )?;
    let too_heavy = CapsuleDef::new(
        Vec3::ZERO,
        Vec3::new(0.0, 1.0, 0.0),
        0.5,
        ShapeDef {
            density: f32::MAX,
            ..ShapeDef::default()
        },
    )
    .map_err(rejected)?;
    let mass = upper.mass();
    expect(
        "capsule that breaks the mass",
        create_capsule(upper, &too_heavy).err() == Some(Rejected::MassOutOfRange)
            && upper.mass() == mass,
    )?;

    world.step(DT, SUBSTEPS);
    expect(
        "world still finite after the refusals",
        upper.transform().is_some_and(|t| t.p.z.is_finite()),
    )
}

#[spacetimedb::reducer]
pub fn mirror_spawn(
    ctx: &ReducerContext,
    world_key: u64,
    body_key: u64,
    z: f32,
) -> Result<(), String> {
    box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |_| Ok(()),
        |w| {
            let id = w.spawn(body_key, BodyDef::dynamic_at(Vec3::new(0.0, 0.0, z)))?;
            id.create_sphere(
                Vec3::ZERO,
                0.5,
                ShapeDef {
                    density: 1.0,
                    ..ShapeDef::default()
                },
            );
            Ok(())
        },
    )
    .map(|_| ())
}

/// create_world + a failing step in ONE tx: the abort rolls the row back but the busy slot
/// survives in memory — exercises with_world's missing-row orphan reconcile on the next call.
#[spacetimedb::reducer]
pub fn make_and_fail(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    box3d_stdb::create_world(ctx, world_key, &box3d_stdb::WorldDef::default())?;
    box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |_| Ok(()),
        |_| Err::<(), String>("intentional failure after create".into()),
    )
    .map(|_| ())
}

/// Game-closure Err PROPAGATED (unlike poison_world's swallow): tx aborts, slot stays poisoned.
#[spacetimedb::reducer]
pub fn fail_game(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |_| Ok(()),
        |_| Err::<(), String>("intentional game failure".into()),
    )
    .map(|_| ())
}

#[spacetimedb::reducer]
pub fn mirror_ground(ctx: &ReducerContext, world_key: u64, body_key: u64) -> Result<(), String> {
    box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |_| Ok(()),
        |w| {
            let id = w.spawn(body_key, BodyDef::static_at(Vec3::new(0.0, 0.0, -1.0)))?;
            id.create_box(Vec3::new(50.0, 50.0, 1.0), ShapeDef::default());
            Ok(())
        },
    )
    .map(|_| ())
}

#[spacetimedb::reducer]
pub fn mirror_teleport(
    ctx: &ReducerContext,
    world_key: u64,
    body_key: u64,
    z: f32,
) -> Result<(), String> {
    box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |_| Ok(()),
        |w| w.set_transform(body_key, Vec3::new(0.0, 0.0, z), Quat::IDENTITY),
    )
    .map(|_| ())
}

#[spacetimedb::reducer]
pub fn mirror_destroy(ctx: &ReducerContext, world_key: u64, body_key: u64) -> Result<(), String> {
    box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |_| Ok(()),
        |w| w.destroy(body_key),
    )
    .map(|_| ())
}

#[spacetimedb::table(accessor = settle_result, public)]
pub struct SettleResult {
    #[primary_key]
    #[auto_inc]
    pub id: u64,
    pub steps_taken: u32,
    pub fell_asleep: bool,
}

/// Steps until the spawned mirror body falls asleep or `max_steps` is hit; records how many steps
/// it took. Exercises the post-step delta commit (the mirror's `asleep` flag).
#[spacetimedb::reducer]
pub fn settle(ctx: &ReducerContext, world_key: u64, max_steps: u32) -> Result<(), String> {
    let mut steps = 0;
    let mut asleep = false;
    while steps < max_steps && !asleep {
        box3d_stdb::with_world(ctx, world_key, DT, SUBSTEPS, |_| Ok(()), |_| Ok(()))?;
        steps += 1;
        asleep = ctx
            .db
            .b3_body()
            .world_key()
            .filter(world_key)
            .any(|r| r.asleep);
    }
    ctx.db.settle_result().insert(SettleResult {
        id: 0,
        steps_taken: steps,
        fell_asleep: asleep,
    });
    Ok(())
}

/// Mirror-path bench: n³ keyed spheres over a ground box, `steps` with_world calls (one step +
/// delta commit each). Compare wall-clock against `bench` (raw world, no tables) from the CLI.
/// Re-running with the same `world_key` errors at create_world — `remove_world` between runs.
#[spacetimedb::reducer]
pub fn bench_mirror(
    ctx: &ReducerContext,
    world_key: u64,
    n: u32,
    steps: u32,
) -> Result<(), String> {
    // Body keys occupy [world_key*1e6, world_key*1e6 + n³]; past 1e6 they'd collide with the
    // next world's block (spawn would Err cleanly, but the bench would just fail).
    if u64::from(n).pow(3) >= 1_000_000 {
        return Err("n too large: n^3 must stay under 1,000,000".into());
    }
    box3d_stdb::create_world(ctx, world_key, &box3d_stdb::WorldDef::default())?;
    // Rebuild spawns the scene on the first call (cold world); warm iterations skip it.
    for _ in 0..steps {
        box3d_stdb::with_world(
            ctx,
            world_key,
            DT,
            SUBSTEPS,
            |w| spawn_scene_bench(w, world_key, n),
            |_| Ok(()),
        )?;
    }
    Ok(())
}

fn spawn_scene_bench(
    w: &mut box3d_stdb::WorldCtx<'_>,
    world_key: u64,
    n: u32,
) -> Result<(), String> {
    let g = w.spawn(
        world_key * 1_000_000,
        BodyDef::static_at(Vec3::new(0.0, 0.0, -1.0)),
    )?;
    g.create_box(Vec3::new(50.0, 50.0, 1.0), ShapeDef::default());
    let def = ShapeDef {
        density: 1.0,
        ..ShapeDef::default()
    };
    let spacing = 1.05;
    let off = (n as f32 - 1.0) * spacing * 0.5;
    let mut key = world_key * 1_000_000 + 1;
    for i in 0..n {
        for j in 0..n {
            for k in 0..n {
                let pos = Vec3::new(
                    i as f32 * spacing - off,
                    j as f32 * spacing - off,
                    1.0 + k as f32 * spacing,
                );
                let b = w.spawn(key, BodyDef::dynamic_at(pos))?;
                b.create_sphere(Vec3::ZERO, 0.5, def);
                key += 1;
            }
        }
    }
    Ok(())
}

/// bench_mirror's scene + stepping, but ephemeral: measures pure guard overhead (no mirror I/O).
#[spacetimedb::reducer]
pub fn bench_ephemeral(
    ctx: &ReducerContext,
    world_key: u64,
    n: u32,
    steps: u32,
) -> Result<(), String> {
    if u64::from(n).pow(3) >= 1_000_000 {
        return Err("n too large: n^3 must stay under 1,000,000".into());
    }
    box3d_stdb::create_world(
        ctx,
        world_key,
        &box3d_stdb::WorldDef {
            persistence: box3d_stdb::Persistence::Ephemeral,
            ..Default::default()
        },
    )?;
    for _ in 0..steps {
        box3d_stdb::with_world(
            ctx,
            world_key,
            DT,
            SUBSTEPS,
            |w| spawn_scene_bench(w, world_key, n),
            |_| Ok(()),
        )?;
    }
    Ok(())
}

/// Steps an existing bench world (create via bench_mirror/bench_ephemeral first). The rebuild
/// closure respawns the bench scene, so a cold call after a republish measures rebuild+overlay
/// at scale.
#[spacetimedb::reducer]
pub fn bench_continue(
    ctx: &ReducerContext,
    world_key: u64,
    n: u32,
    steps: u32,
) -> Result<(), String> {
    for _ in 0..steps {
        box3d_stdb::with_world(
            ctx,
            world_key,
            DT,
            SUBSTEPS,
            |w| spawn_scene_bench(w, world_key, n),
            |_| Ok(()),
        )?;
    }
    Ok(())
}

#[spacetimedb::table(accessor = bench_timer, scheduled(bench_tick))]
pub struct BenchTimer {
    #[primary_key]
    #[auto_inc]
    pub scheduled_id: u64,
    pub scheduled_at: spacetimedb::ScheduleAt,
    pub world_key: u64,
    pub n: u32,
}

/// 60 Hz paced tick for a bench world.
#[spacetimedb::reducer]
pub fn bench_tick(ctx: &ReducerContext, timer: BenchTimer) -> Result<(), String> {
    if ctx.sender() != ctx.database_identity() {
        return Err("bench_tick may only be called by the scheduler".into());
    }
    box3d_stdb::with_world_paced(
        ctx,
        timer.world_key,
        |w| spawn_scene_bench(w, timer.world_key, timer.n),
        |_| Ok(()),
    )
    .map(|_| ())
}

/// Create a bench world (mirrored or ephemeral) with an n³ scene and start ticking it at 60 Hz.
#[spacetimedb::reducer]
pub fn start_ticking(
    ctx: &ReducerContext,
    world_key: u64,
    n: u32,
    ephemeral: bool,
) -> Result<(), String> {
    if u64::from(n).pow(3) >= 1_000_000 {
        return Err("n too large: n^3 must stay under 1,000,000".into());
    }
    if ctx
        .db
        .bench_timer()
        .iter()
        .any(|t| t.world_key == world_key)
    {
        return Err(format!("world {world_key} already ticking"));
    }
    let def = if ephemeral {
        box3d_stdb::WorldDef {
            persistence: box3d_stdb::Persistence::Ephemeral,
            ..Default::default()
        }
    } else {
        box3d_stdb::WorldDef::default()
    };
    box3d_stdb::create_world(ctx, world_key, &def)?;
    ctx.db.bench_timer().insert(BenchTimer {
        scheduled_id: 0,
        scheduled_at: spacetimedb::ScheduleAt::Interval(spacetimedb::TimeDuration::from_micros(
            16_667,
        )),
        world_key,
        n,
    });
    Ok(())
}

/// Stop ticking and destroy a bench world.
#[spacetimedb::reducer]
pub fn stop_ticking(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    let stale: Vec<u64> = ctx
        .db
        .bench_timer()
        .iter()
        .filter(|t| t.world_key == world_key)
        .map(|t| t.scheduled_id)
        .collect();
    for id in stale {
        ctx.db.bench_timer().scheduled_id().delete(id);
    }
    box3d_stdb::destroy_world(ctx, world_key)
}

/// n³ spheres rain onto a ground box — contact/solver heavy.
#[spacetimedb::reducer]
pub fn bench(ctx: &ReducerContext, n: u32, steps: u32) {
    let world = World::new(Vec3::new(0.0, 0.0, -10.0));
    let ground = world.create_body(BodyDef::static_at(Vec3::new(0.0, 0.0, -1.0)));
    ground
        .id()
        .create_box(Vec3::new(50.0, 50.0, 1.0), ShapeDef::default());

    let def = ShapeDef {
        density: 1.0,
        ..ShapeDef::default()
    };
    let mut bodies = Vec::new();
    let spacing = 1.05; // just under 2r contact-free start, collides on landing
    let off = (n as f32 - 1.0) * spacing * 0.5;
    for i in 0..n {
        for j in 0..n {
            for k in 0..n {
                let pos = Vec3::new(
                    i as f32 * spacing - off,
                    j as f32 * spacing - off,
                    1.0 + k as f32 * spacing,
                );
                let body = world.create_body(BodyDef::dynamic_at(pos));
                body.id().create_sphere(Vec3::ZERO, 0.5, def);
                bodies.push(body);
            }
        }
    }

    for _ in 0..steps {
        world.step(1.0 / 60.0, 4);
    }

    let (mut sx, mut sy, mut sz) = (0.0f64, 0.0f64, 0.0f64);
    for b in &bodies {
        let p = b.position();
        sx += p.x as f64;
        sy += p.y as f64;
        sz += p.z as f64;
    }
    ctx.db.bench_result().insert(BenchResult {
        id: 0,
        bodies: n * n * n,
        steps,
        sum_x: sx,
        sum_y: sy,
        sum_z: sz,
        awake_bodies: world.awake_body_count(),
    });
}

// ---- Ragdoll: game-owned bone and joint tables, replayed through the keyed joint tier ----
//
// The glue mirrors where each bone *is*. What a bone and a joint *are* is the game's to store,
// here in two tables, and `build_ragdolls` turns the rows back into capsules and joints: once
// when a ragdoll is spawned, and again whenever the world is rebuilt.

/// One bone: a body with a capsule along its local z-axis.
#[spacetimedb::table(accessor = ragdoll_bone)]
pub struct RagdollBone {
    #[primary_key]
    pub body_key: u64,
    #[index(btree)]
    pub world_key: u64,
    /// Where the bone is spawned. The mirror row takes over from the first step.
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub half_length: f32,
    pub radius: f32,
    /// The hook a ragdoll hangs from: a static body without a shape.
    pub fixed: bool,
}

/// The joint that ties a bone to its parent. One per child keeps a ragdoll a tree.
#[spacetimedb::table(accessor = ragdoll_joint)]
pub struct RagdollJoint {
    #[primary_key]
    pub child_key: u64,
    #[index(btree)]
    pub world_key: u64,
    pub parent_key: u64,
    /// The joint's position in the parent's local space, then in the child's. Local positions
    /// stay right however the bones have moved since, which a rebuild relies on.
    pub px: f32,
    pub py: f32,
    pub pz: f32,
    pub cx: f32,
    pub cy: f32,
    pub cz: f32,
    /// A hinge (elbow, knee) limited to `lower..=upper`, or a ball joint (neck, shoulder, hip)
    /// whose cone half-angle is `upper`.
    pub hinge: bool,
    pub lower: f32,
    pub upper: f32,
}

#[spacetimedb::table(accessor = ragdoll_probe, public)]
pub struct RagdollProbe {
    #[primary_key]
    #[auto_inc]
    pub id: u64,
    pub label: String,
    pub bones: u32,
    /// Every bone is still within reach of the hook, which only the joints can explain: there
    /// is no ground, so a bone that came loose falls without end.
    pub hanging: bool,
}

/// Bones of one ragdoll, hook included; a ragdoll's keys are `base_key..base_key + RAGDOLL_BONES`.
const RAGDOLL_BONES: u64 = 11;
/// Farthest a bone's centre can be from the hook while the joints hold, with slack for stretch.
const RAGDOLL_REACH: f32 = 3.0;

/// Parent bone, centre (x, z) relative to the hook, half length, radius, hinge, lower, upper.
type BoneSpec = (u64, f32, f32, f32, f32, bool, f32, f32);

/// Bone 0 is the hook; the bones below hang straight down from it.
const SKELETON: [BoneSpec; 10] = [
    (0, 0.0, -0.25, 0.05, 0.12, false, 0.0, 1.2), // 1 head, from the hook
    (1, 0.0, -0.85, 0.30, 0.18, false, 0.0, 0.5), // 2 torso, by the neck
    (2, -0.3, -0.75, 0.15, 0.06, false, 0.0, 1.5), // 3 left upper arm, by the shoulder
    (2, 0.3, -0.75, 0.15, 0.06, false, 0.0, 1.5), // 4 right upper arm
    (3, -0.3, -1.20, 0.15, 0.05, true, 0.0, 2.4), // 5 left forearm, by the elbow
    (4, 0.3, -1.20, 0.15, 0.05, true, 0.0, 2.4),  // 6 right forearm
    (2, -0.1, -1.60, 0.20, 0.08, false, 0.0, 1.2), // 7 left thigh, by the hip
    (2, 0.1, -1.60, 0.20, 0.08, false, 0.0, 1.2), // 8 right thigh
    (7, -0.1, -2.15, 0.20, 0.07, true, -2.4, 0.0), // 9 left shin, by the knee
    (8, 0.1, -2.15, 0.20, 0.07, true, -2.4, 0.0), // 10 right shin
];

/// Build the world's ragdolls from their rows: every bone, then every joint. `only` limits it
/// to the ragdoll with that base key.
fn build_ragdolls(
    ctx: &ReducerContext,
    w: &mut box3d_stdb::WorldCtx<'_>,
    world_key: u64,
    only: Option<u64>,
) -> Result<(), String> {
    use box3d::{Filter, Transform};
    use box3d_stdb::{CapsuleDef, RevoluteJointDef, SphericalJointDef};

    let wanted = |key: u64| only.is_none_or(|base| (base..base + RAGDOLL_BONES).contains(&key));
    // A hinge turns about its frames' z-axis. This rotation points that axis along the bone's
    // x, so elbows and knees bend across the limb instead of twisting along it.
    let hinge_axis = Quat::new(Vec3::new(0.0, 0.70710677, 0.0), 0.70710677);

    // Sorted: the solver is sensitive to creation order, and a rebuild must repeat it exactly.
    let mut bones: Vec<_> = ctx
        .db
        .ragdoll_bone()
        .world_key()
        .filter(world_key)
        .filter(|b| wanted(b.body_key))
        .collect();
    bones.sort_by_key(|b| b.body_key);
    for bone in &bones {
        let at = Vec3::new(bone.x, bone.y, bone.z);
        if bone.fixed {
            w.spawn(bone.body_key, BodyDef::static_at(at))?;
            continue;
        }
        w.spawn(bone.body_key, BodyDef::dynamic_at(at))?;
        let capsule = CapsuleDef::new(
            Vec3::new(0.0, 0.0, -bone.half_length),
            Vec3::new(0.0, 0.0, bone.half_length),
            bone.radius,
            ShapeDef {
                density: 1.0,
                // One negative group for every bone: a ragdoll never collides with itself.
                // (Give each ragdoll its own group to let two of them collide.)
                filter: Filter {
                    group_index: -1,
                    ..Filter::default()
                },
                ..ShapeDef::default()
            },
        )?;
        w.capsule(bone.body_key, &capsule)?;
    }

    let mut joints: Vec<_> = ctx
        .db
        .ragdoll_joint()
        .world_key()
        .filter(world_key)
        .filter(|j| wanted(j.child_key))
        .collect();
    joints.sort_by_key(|j| j.child_key);
    for joint in &joints {
        let on_parent = Vec3::new(joint.px, joint.py, joint.pz);
        let on_child = Vec3::new(joint.cx, joint.cy, joint.cz);
        if joint.hinge {
            let def = RevoluteJointDef::new(
                Transform::new(on_parent, hinge_axis),
                Transform::new(on_child, hinge_axis),
            )?
            .angle_limit(joint.lower, joint.upper)?;
            w.revolute_joint(joint.parent_key, joint.child_key, &def)?;
        } else {
            let def = SphericalJointDef::new(
                Transform::new(on_parent, Quat::IDENTITY),
                Transform::new(on_child, Quat::IDENTITY),
            )?
            .cone_limit(joint.upper)?
            .twist_limit(-0.5, 0.5)?;
            w.spherical_joint(joint.parent_key, joint.child_key, &def)?;
        }
    }
    Ok(())
}

/// Store a ragdoll hanging from a hook at (x, y, z) and build it. Its bones take the keys
/// `base_key..base_key + 11`.
#[spacetimedb::reducer]
pub fn spawn_ragdoll(
    ctx: &ReducerContext,
    world_key: u64,
    base_key: u64,
    x: f32,
    y: f32,
    z: f32,
) -> Result<(), String> {
    ctx.db.ragdoll_bone().insert(RagdollBone {
        body_key: base_key,
        world_key,
        x,
        y,
        z,
        half_length: 0.0,
        radius: 0.0,
        fixed: true,
    });
    // Centre of bone `i` relative to the hook.
    let centre = |i: u64| match i {
        0 => (0.0, 0.0),
        i => (SKELETON[i as usize - 1].1, SKELETON[i as usize - 1].2),
    };
    for (i, &(parent, dx, dz, half_length, radius, hinge, lower, upper)) in
        (1u64..).zip(SKELETON.iter())
    {
        ctx.db.ragdoll_bone().insert(RagdollBone {
            body_key: base_key + i,
            world_key,
            x: x + dx,
            y,
            z: z + dz,
            half_length,
            radius,
            fixed: false,
        });
        // The joint sits at the bone's upper end.
        let top = half_length + radius;
        let (parent_dx, parent_dz) = centre(parent);
        ctx.db.ragdoll_joint().insert(RagdollJoint {
            child_key: base_key + i,
            world_key,
            parent_key: base_key + parent,
            px: dx - parent_dx,
            py: 0.0,
            pz: dz + top - parent_dz,
            cx: 0.0,
            cy: 0.0,
            cz: top,
            hinge,
            lower,
            upper,
        });
    }
    box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |w| build_ragdolls(ctx, w, world_key, None),
        // On a cold world the rebuild above has just built this ragdoll from its new rows.
        |w| match w.body_id(base_key) {
            Some(_) => Ok(()),
            None => build_ragdolls(ctx, w, world_key, Some(base_key)),
        },
    )
    .map(|_| ())
}

#[spacetimedb::reducer]
pub fn step_ragdolls(ctx: &ReducerContext, world_key: u64, steps: u32) -> Result<(), String> {
    for _ in 0..steps {
        box3d_stdb::with_world(
            ctx,
            world_key,
            DT,
            SUBSTEPS,
            |w| build_ragdolls(ctx, w, world_key, None),
            |_| Ok(()),
        )?;
    }
    Ok(())
}

/// Set a bone moving sideways at `speed`, so the ragdoll swings away from its spawn pose.
#[spacetimedb::reducer]
pub fn shove(
    ctx: &ReducerContext,
    world_key: u64,
    body_key: u64,
    speed: f32,
) -> Result<(), String> {
    box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |w| build_ragdolls(ctx, w, world_key, None),
        |w| {
            let impulse = w.mass(body_key)? * speed;
            w.apply_impulse_to_center(body_key, Vec3::new(impulse, 0.0, 0.0))
        },
    )
    .map(|_| ())
}

/// Make the cached world stale, as a restart or a move to another machine would: the next step
/// drops it and rebuilds from the tables. (A hand-bumped generation is the supported way to
/// force that.)
#[spacetimedb::reducer]
pub fn force_rebuild(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    use box3d_stdb::b3_world;
    let mut row = ctx
        .db
        .b3_world()
        .world_key()
        .find(world_key)
        .ok_or("no such world")?;
    row.generation += 1000;
    ctx.db.b3_world().world_key().update(row);
    Ok(())
}

#[spacetimedb::reducer]
pub fn probe_ragdoll(ctx: &ReducerContext, world_key: u64, label: String) {
    let bones: Vec<_> = ctx
        .db
        .ragdoll_bone()
        .world_key()
        .filter(world_key)
        .collect();
    let hanging = bones.iter().all(|bone| {
        let Some(hook) = bones
            .iter()
            .find(|h| h.fixed && (h.body_key..h.body_key + RAGDOLL_BONES).contains(&bone.body_key))
        else {
            return false;
        };
        ctx.db
            .b3_body()
            .body_key()
            .find(bone.body_key)
            .is_some_and(|row| {
                let (dx, dy, dz) = (row.px - hook.x, row.py - hook.y, row.pz - hook.z);
                (dx * dx + dy * dy + dz * dz).sqrt() <= RAGDOLL_REACH
            })
    });
    ctx.db.ragdoll_probe().insert(RagdollProbe {
        id: 0,
        label,
        bones: ctx.db.b3_body().world_key().filter(world_key).count() as u32,
        hanging,
    });
}

/// Delete a world's ragdoll rows and the world.
#[spacetimedb::reducer]
pub fn remove_ragdolls(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    let bones: Vec<u64> = ctx
        .db
        .ragdoll_bone()
        .world_key()
        .filter(world_key)
        .map(|b| b.body_key)
        .collect();
    for key in bones {
        ctx.db.ragdoll_bone().body_key().delete(key);
        ctx.db.ragdoll_joint().child_key().delete(key);
    }
    box3d_stdb::destroy_world(ctx, world_key)
}

/// The keyed capsule and joint tier on `WorldCtx`: successes return live ids, and an unknown
/// key or a pair that cannot be joined is an `Err`, without poisoning the world. `Err` names
/// the first expectation that failed.
#[spacetimedb::reducer]
pub fn keyed_selftest(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    use box3d::Transform;
    use box3d_stdb::{CapsuleDef, RevoluteJointDef, SphericalJointDef};

    box3d_stdb::create_world(
        ctx,
        world_key,
        &box3d_stdb::WorldDef {
            persistence: box3d_stdb::Persistence::Ephemeral,
            ..Default::default()
        },
    )?;
    let checks = box3d_stdb::with_world(
        ctx,
        world_key,
        DT,
        SUBSTEPS,
        |_| Ok(()),
        |w| {
            let (a, b, fixed, fixed2, unknown) = (1, 2, 3, 4, 99);
            w.spawn(a, BodyDef::dynamic_at(Vec3::ZERO))?;
            w.spawn(b, BodyDef::dynamic_at(Vec3::new(0.0, 0.0, -1.0)))?;
            w.spawn(fixed, BodyDef::static_at(Vec3::new(0.0, 0.0, 1.0)))?;
            w.spawn(fixed2, BodyDef::static_at(Vec3::new(5.0, 0.0, 1.0)))?;
            let limb = CapsuleDef::new(
                Vec3::new(0.0, 0.0, -0.4),
                Vec3::new(0.0, 0.0, 0.4),
                0.1,
                ShapeDef {
                    density: 1.0,
                    ..ShapeDef::default()
                },
            )?;
            let frame = |z: f32| Transform::new(Vec3::new(0.0, 0.0, z), Quat::IDENTITY);
            let ball = SphericalJointDef::new(frame(-0.5), frame(0.5))?.cone_limit(1.0)?;
            let hinge = RevoluteJointDef::new(frame(-0.5), frame(0.5))?.angle_limit(-1.0, 1.0)?;
            let names =
                |e: &String, needle: &str| e.starts_with("box3d-stdb: ") && e.contains(needle);
            Ok([
                ("capsule", w.capsule(a, &limb).is_ok_and(|s| s.is_valid())),
                ("capsule gives mass", w.mass(a)? > 0.0),
                (
                    "capsule on an unknown key",
                    w.capsule(unknown, &limb)
                        .is_err_and(|e| names(&e, "unknown body key 99")),
                ),
                (
                    "ball joint",
                    w.spherical_joint(fixed, a, &ball)
                        .is_ok_and(|j| j.is_valid()),
                ),
                (
                    "hinge",
                    w.revolute_joint(a, b, &hinge).is_ok_and(|j| j.is_valid()),
                ),
                (
                    "joint to an unknown key",
                    w.revolute_joint(a, unknown, &hinge)
                        .is_err_and(|e| names(&e, "unknown body key 99")),
                ),
                (
                    "joint to itself",
                    w.spherical_joint(a, a, &ball)
                        .is_err_and(|e| names(&e, "spherical joint 1-1 rejected")),
                ),
                (
                    "joint without a dynamic body",
                    w.revolute_joint(fixed, fixed2, &hinge)
                        .is_err_and(|e| names(&e, "revolute joint 3-4 rejected")),
                ),
            ])
        },
    )?
    .value;
    box3d_stdb::destroy_world(ctx, world_key)?;
    match checks.iter().find(|(_, ok)| !ok) {
        Some((what, _)) => Err(format!("keyed_selftest: {what}")),
        None => Ok(()),
    }
}

/// A body's first mirror row must carry what its `BodyDef` asked for, not only the position:
/// a static body never moves, so nothing later corrects its row, and a rebuild restores a body
/// from its row. Checks the row right after `spawn`, then that a tilted static body is still
/// tilted in the rebuilt world. `Err` names the first expectation that failed.
#[spacetimedb::reducer]
pub fn spawn_row_selftest(ctx: &ReducerContext, world_key: u64) -> Result<(), String> {
    use box3d_stdb::b3_world;

    const RAMP: u64 = 1;
    const BALL: u64 = 2;
    let tilt = Quat::new(Vec3::new(0.0, 0.70710677, 0.0), 0.70710677);
    let near = |a: f32, b: f32| (a - b).abs() < 1e-6;
    let tilted = |q: Quat| {
        near(q.v.x, tilt.v.x) && near(q.v.y, tilt.v.y) && near(q.v.z, 0.0) && near(q.s, tilt.s)
    };
    let ramp = |w: &mut box3d_stdb::WorldCtx<'_>| {
        w.spawn(
            RAMP,
            BodyDef::static_at(Vec3::new(0.0, 0.0, 1.0)).with_rotation(tilt),
        )
        .map(|_| ())
    };

    box3d_stdb::create_world(ctx, world_key, &box3d_stdb::WorldDef::default())?;
    let moving_row = box3d_stdb::with_world(ctx, world_key, DT, SUBSTEPS, ramp, |w| {
        w.spawn(
            BALL,
            BodyDef {
                linear_velocity: Vec3::new(3.0, 0.0, 0.0),
                angular_velocity: Vec3::new(0.0, 0.0, 2.0),
                ..BodyDef::dynamic_at(Vec3::new(5.0, 0.0, 5.0))
            },
        )?;
        // Read before the step: this is the row a rebuild would restore from if the world
        // were lost before the body's first committed move.
        let row = ctx.db.b3_body().body_key().find(BALL);
        Ok(row.is_some_and(|r| near(r.vx, 3.0) && near(r.wz, 2.0)))
    })?
    .value;
    let ramp_row = ctx
        .db
        .b3_body()
        .body_key()
        .find(RAMP)
        .is_some_and(|r| tilted(Quat::new(Vec3::new(r.qx, r.qy, r.qz), r.qw)));

    // Make the cached world stale, then let the rebuild respawn the ramp over its row.
    let mut world = ctx
        .db
        .b3_world()
        .world_key()
        .find(world_key)
        .ok_or("world row missing")?;
    world.generation += 1000;
    ctx.db.b3_world().world_key().update(world);
    let rebuilt = box3d_stdb::with_world(ctx, world_key, DT, SUBSTEPS, ramp, |w| {
        Ok(w.body_id(RAMP).and_then(|id| id.transform()))
    })?
    .value;

    box3d_stdb::destroy_world(ctx, world_key)?;
    let checks = [
        ("a new body's row has its velocities", moving_row),
        ("a new body's row has its rotation", ramp_row),
        (
            "a rotated static body keeps its rotation across a rebuild",
            rebuilt.is_some_and(|t| tilted(t.q)),
        ),
    ];
    match checks.iter().find(|(_, ok)| !ok) {
        Some((what, _)) => Err(format!("spawn_row_selftest: {what}")),
        None => Ok(()),
    }
}
