//! Rapier behind the car controller's `Physics` trait.
//!
//! Follows `demo/src/world.rs` of pe-car-controller. The differences: wheel
//! rays see only fixed ground (never a barrier, nor another car), and ground
//! colliders may have no rigid body at all.

use pe_car_controller::prelude::*;
use rapier3d::prelude as rp;

/// Collision group of barrier walls. Wheel rays ignore it, so a wheel never
/// stands on a wall (a car scraping a wall must not be lifted by its suspension).
pub const WALL_GROUP: rp::Group = rp::Group::GROUP_2;

/// The groups wheel rays (and [`RapierWorld::cast_fixed`]) test against: everything but walls.
fn ground_rays() -> rp::InteractionGroups {
    rp::InteractionGroups::new(
        rp::Group::GROUP_1,
        rp::Group::ALL.difference(WALL_GROUP),
        rp::InteractionTestMode::And,
    )
}

/// Collision groups for a barrier wall: hit by bodies, invisible to wheel rays.
pub fn wall_groups() -> rp::InteractionGroups {
    rp::InteractionGroups::new(WALL_GROUP, rp::Group::ALL, rp::InteractionTestMode::And)
}

/// m/s², down.
pub const GRAVITY: f32 = 9.81;

pub fn to_rp(v: Vec3) -> rp::Vector {
    rp::Vector::new(v.x, v.y, v.z)
}

pub fn from_rp(v: rp::Vector) -> Vec3 {
    vec3(v.x, v.y, v.z)
}

pub fn quat_from_rp(q: &rp::Rotation) -> Quat {
    Quat::new(q.x, q.y, q.z, q.w)
}

pub fn quat_to_rp(q: Quat) -> rp::Rotation {
    rp::Rotation::from_xyzw(q.x, q.y, q.z, q.w)
}

/// The controller's handle is a plain number; Rapier's is an index and a generation.
pub fn handle_of(body: rp::RigidBodyHandle) -> BodyHandle {
    let (index, generation) = body.into_raw_parts();
    BodyHandle((generation as u64) << 32 | index as u64)
}

pub fn rapier_handle(body: BodyHandle) -> rp::RigidBodyHandle {
    rp::RigidBodyHandle::from_raw_parts(body.0 as u32, (body.0 >> 32) as u32)
}

/// A Rapier world, with a surface per collider (indexed by the collider's `user_data`).
pub struct RapierWorld {
    pub bodies: rp::RigidBodySet,
    pub colliders: rp::ColliderSet,
    pub surfaces: Vec<Surface>,
    gravity: rp::Vector,
    parameters: rp::IntegrationParameters,
    pipeline: rp::PhysicsPipeline,
    islands: rp::IslandManager,
    broad_phase: rp::BroadPhaseBvh,
    narrow_phase: rp::NarrowPhase,
    impulse_joints: rp::ImpulseJointSet,
    multibody_joints: rp::MultibodyJointSet,
    soft_bodies: rp::SoftBodySet,
    ccd: rp::CCDSolver,
}

impl RapierWorld {
    pub fn new(dt: f32) -> Self {
        let parameters = rp::IntegrationParameters {
            dt,
            ..Default::default()
        };
        RapierWorld {
            bodies: rp::RigidBodySet::new(),
            colliders: rp::ColliderSet::new(),
            surfaces: vec![Surface::DRY_ASPHALT],
            gravity: rp::Vector::new(0.0, -GRAVITY, 0.0),
            parameters,
            pipeline: rp::PhysicsPipeline::new(),
            islands: rp::IslandManager::new(),
            broad_phase: rp::BroadPhaseBvh::new(),
            narrow_phase: rp::NarrowPhase::new(),
            impulse_joints: rp::ImpulseJointSet::new(),
            multibody_joints: rp::MultibodyJointSet::new(),
            soft_bodies: rp::SoftBodySet::new(),
            ccd: rp::CCDSolver::new(),
        }
    }

    /// Registers a surface and returns the `user_data` for its colliders.
    pub fn surface_id(&mut self, surface: Surface) -> u128 {
        if let Some(i) = self.surfaces.iter().position(|s| *s == surface) {
            return i as u128;
        }
        self.surfaces.push(surface);
        self.surfaces.len() as u128 - 1
    }

    pub fn add(
        &mut self,
        body: rp::RigidBodyBuilder,
        collider: rp::ColliderBuilder,
    ) -> rp::RigidBodyHandle {
        let handle = self.bodies.insert(body);
        self.colliders
            .insert_with_parent(collider, handle, &mut self.bodies);
        handle
    }

    /// A fixed collider with no body (ground, barriers).
    pub fn add_static(&mut self, collider: rp::ColliderBuilder) -> rp::ColliderHandle {
        self.colliders.insert(collider)
    }

    /// Rapier keeps every force and torque until it is reset. Call at the start of each step.
    pub fn reset_forces(&mut self) {
        for (_, body) in self.bodies.iter_mut() {
            if body.is_dynamic() {
                body.reset_forces(false);
                body.reset_torques(false);
            }
        }
    }

    /// One fixed step of the physics engine.
    pub fn step(&mut self) {
        self.pipeline.step(
            self.gravity,
            &self.parameters,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.soft_bodies,
            &mut self.ccd,
            &(),
            &(),
        );
    }

    pub fn pose(&self, body: rp::RigidBodyHandle) -> Pose {
        let b = &self.bodies[body];
        Pose::new(from_rp(b.translation()), quat_from_rp(b.rotation()))
    }

    /// Moves a body to a pose, at rest.
    pub fn teleport(&mut self, body: rp::RigidBodyHandle, pose: Pose) {
        let b = &mut self.bodies[body];
        b.set_translation(to_rp(pose.position), true);
        b.set_rotation(quat_to_rp(pose.rotation), true);
        b.set_linvel(rp::Vector::ZERO, true);
        b.set_angvel(rp::Vector::ZERO, true);
        b.reset_forces(true);
        b.reset_torques(true);
    }

    /// Nearest hit on fixed geometry along a ray (any direction), with the surface.
    pub fn cast_fixed(
        &self,
        origin: Vec3,
        direction: Vec3,
        max_distance: f32,
    ) -> Option<(f32, Vec3, Surface)> {
        let filter = rp::QueryFilter::only_fixed()
            .exclude_sensors()
            .groups(ground_rays());
        let query = self.broad_phase.as_query_pipeline(
            self.narrow_phase.query_dispatcher(),
            &self.bodies,
            &self.colliders,
            filter,
        );
        let ray = rp::Ray::new(to_rp(origin), to_rp(direction));
        let (handle, hit) = query.cast_ray_and_get_normal(&ray, max_distance, true)?;
        let surface = self
            .surfaces
            .get(self.colliders[handle].user_data as usize)
            .copied()
            .unwrap_or_default();
        Some((hit.time_of_impact, from_rp(hit.normal), surface))
    }
}

impl Physics for RapierWorld {
    fn position(&self, body: BodyHandle) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].translation())
    }

    fn rotation(&self, body: BodyHandle) -> Quat {
        quat_from_rp(self.bodies[rapier_handle(body)].rotation())
    }

    fn velocity(&self, body: BodyHandle) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].linvel())
    }

    fn angular_velocity(&self, body: BodyHandle) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].angvel())
    }

    fn center_of_mass(&self, body: BodyHandle) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].local_center_of_mass())
    }

    fn point_velocity(&self, body: BodyHandle, world_point: Vec3) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].velocity_at_point(to_rp(world_point)))
    }

    fn add_force_at_position(&mut self, body: BodyHandle, force: Vec3, world_point: Vec3) {
        self.bodies[rapier_handle(body)].add_force_at_point(to_rp(force), to_rp(world_point), true);
    }

    fn raycast(
        &self,
        origin: Vec3,
        direction: Vec3,
        max_distance: Real,
        ignore: BodyHandle,
    ) -> Option<RayHit> {
        // Wheels stand on fixed ground only: never on their own body, another car or a wall.
        let filter = rp::QueryFilter::only_fixed()
            .exclude_sensors()
            .exclude_rigid_body(rapier_handle(ignore))
            .groups(ground_rays());
        let query = self.broad_phase.as_query_pipeline(
            self.narrow_phase.query_dispatcher(),
            &self.bodies,
            &self.colliders,
            filter,
        );
        let ray = rp::Ray::new(to_rp(origin), to_rp(direction));
        let (handle, hit) = query.cast_ray_and_get_normal(&ray, max_distance, true)?;
        let collider = &self.colliders[handle];
        Some(RayHit {
            distance: hit.time_of_impact,
            point: origin + direction * hit.time_of_impact,
            normal: from_rp(hit.normal),
            body: None, // all ground is fixed
            surface: self
                .surfaces
                .get(collider.user_data as usize)
                .copied()
                .unwrap_or_default(),
        })
    }

    fn is_kinematic(&self, body: BodyHandle) -> bool {
        !self.bodies[rapier_handle(body)].is_dynamic()
    }

    fn gravity(&self) -> Vec3 {
        from_rp(self.gravity)
    }
}

impl RapierWorld {
    /// DEBUG-TMP: contacts on a body: (other is wall, deepest penetration, impulse vector on the body).
    pub fn dbg_contacts(&self, body: rp::RigidBodyHandle) -> Vec<(bool, f32, Vec3)> {
        let mut out = Vec::new();
        for &c in self.bodies[body].colliders() {
            for pair in self.narrow_phase.contact_pairs_with(c) {
                let Some(rigid) = pair.rigid() else { continue };
                let (other, sign) = if pair.collider1 == c { (pair.collider2, -1.0) } else { (pair.collider1, 1.0) };
                let wall = self.colliders[other].collision_groups().memberships == WALL_GROUP;
                let mut depth = 0.0f32;
                let mut impulse = Vec3::ZERO;
                for m in rigid.solver_manifolds() {
                    let n = from_rp(m.data.normal);
                    for p in &m.points {
                        depth = depth.max(-p.dist);
                        impulse = impulse + n * (p.data.impulse * sign);
                    }
                }
                if depth > 0.0 || impulse.length() > 0.0 {
                    out.push((wall, depth, impulse));
                }
            }
        }
        out
    }
}
