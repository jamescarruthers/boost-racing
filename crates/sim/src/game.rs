//! The race: world, cars, rules, AI and the views the renderer reads.

use crate::ai::{Ai, Other, Wish};
use crate::car;
use crate::physics::{from_rp, to_rp, wall_groups, RapierWorld};
use crate::track::{Location, Track, KERB_WIDTH, SIDES};
use crate::{CarView, Controls, GameConfig, Hud, MeshData, Phase};
use pe_car_controller::fixed_step::FixedStep;
use pe_car_controller::prelude::*;
use rapier3d::prelude as rp;

/// s of countdown before the lights go out.
pub const COUNTDOWN: f32 = 4.0;
/// Paint of the player's car (sRGB).
pub const PLAYER_COLOR: [f32; 3] = [0.80, 0.05, 0.05];
/// Paint of the opponents, in grid order.
pub const AI_COLORS: [[f32; 3]; 8] = [
    [0.95, 0.78, 0.05],
    [0.10, 0.10, 0.11],
    [0.90, 0.90, 0.92],
    [0.10, 0.25, 0.70],
    [0.62, 0.63, 0.66],
    [0.05, 0.35, 0.15],
    [0.95, 0.45, 0.05],
    [0.45, 0.10, 0.45],
];
/// Grip and rolling resistance of the grass: cutting a corner costs time.
pub const GRASS: Surface = Surface {
    grip: 0.55,
    rolling_resistance: 0.05,
};

/// Builds the physics world of a track: road and kerbs (asphalt), verges and
/// far ground (grass), barriers (low friction boxes).
pub fn track_world(track: &Track, dt: f32) -> RapierWorld {
    let mut world = RapierWorld::new(dt);
    let (asphalt, grass) = track.ground_geometry();
    let asphalt_id = world.surface_id(Surface::DRY_ASPHALT);
    let grass_id = world.surface_id(GRASS);
    let trimesh = |g: &crate::track::Geometry| {
        ground_trimesh(
            g.vertices.iter().map(|v| to_rp(*v)).collect(),
            g.triangles.clone(),
        )
    };
    world.add_static(trimesh(&asphalt).user_data(asphalt_id).friction(0.8));
    world.add_static(trimesh(&grass).user_data(grass_id).friction(0.6));
    let far_vertices: Vec<rp::Vector> = (0..track.far.nz)
        .flat_map(|j| (0..track.far.nx).map(move |i| (i, j)))
        .map(|(i, j)| {
            let v = track.far.vertex(i, j);
            rp::Vector::new(v[0], v[1], v[2])
        })
        .collect();
    world.add_static(
        ground_trimesh(far_vertices, track.far.triangles())
            .user_data(grass_id)
            .friction(0.6),
    );
    // Barriers. The face a car touches is one smooth mesh per side (Rapier's internal-edge
    // fix on), from 1 m below the road to 8 m above it, far taller than the drawn 1 m wall.
    // Separate boxes as the face made every joint a small step that a car sliding along
    // caught on, which stopped it dead and threw it up. Behind the face, recessed so a car
    // only meets them if it pushes into the face, thick boxes stop anything getting through.
    // Low friction so cars slide along. Wheel rays ignore walls (see `physics`).
    let wall = |collider: rp::ColliderBuilder| {
        collider
            .collision_groups(wall_groups())
            .user_data(asphalt_id)
            .friction(0.05)
            .friction_combine_rule(rp::CoefficientCombineRule::Min)
            .restitution(0.0)
            .restitution_combine_rule(rp::CoefficientCombineRule::Min)
    };
    let n = track.count();
    for (side, sign) in SIDES.iter().enumerate() {
        let mut vertices = Vec::new();
        let mut triangles = Vec::new();
        let mut ids: Vec<Option<[u32; 2]>> = Vec::with_capacity(n);
        for i in 0..n {
            ids.push(track.barrier_point(i, side).map(|p| {
                vertices.push(rp::Vector::new(p.x, p.y - WALL_BELOW, p.z));
                vertices.push(rp::Vector::new(p.x, p.y + WALL_HEIGHT, p.z));
                [vertices.len() as u32 - 2, vertices.len() as u32 - 1]
            }));
        }
        for i in 0..n {
            let j = (i + 1) % n;
            let (Some([a_low, a_high]), Some([b_low, b_high])) = (ids[i], ids[j]) else {
                continue;
            };
            // Facing the road: the side of the face the cars are on.
            let towards_road = to_rp(track.points[i].right * -*sign);
            for mut t in [[a_low, b_low, b_high], [a_low, b_high, a_high]] {
                let [p, q, r] = t.map(|k| vertices[k as usize]);
                if (q - p).cross(r - p).dot(towards_road) < 0.0 {
                    t.swap(1, 2);
                }
                triangles.push(t);
            }
        }
        if !triangles.is_empty() {
            world.add_static(wall(
                rp::ColliderBuilder::trimesh_with_flags(
                    vertices,
                    triangles,
                    rp::TriMeshFlags::FIX_INTERNAL_EDGES,
                )
                .expect("barrier face"),
            ));
        }
        for i in 0..n {
            let j = (i + 1) % n;
            let (Some(a), Some(b)) = (track.barrier_point(i, side), track.barrier_point(j, side))
            else {
                continue;
            };
            let outward = (track.points[i].right + track.points[j].right).normalize() * *sign;
            let along = b - a;
            let length = vec3(along.x, 0.0, along.z).length();
            if length < 0.05 {
                continue;
            }
            let thickness = wall_thickness(track, side, i, a, b, outward) - WALL_RECESS;
            let low = a.y.min(b.y) - WALL_BELOW;
            let high = a.y.max(b.y) + WALL_HEIGHT;
            let mid = (a + b) * 0.5 + outward * (WALL_RECESS + thickness * 0.5);
            let yaw = along.x.atan2(along.z);
            world.add_static(wall(
                rp::ColliderBuilder::cuboid(
                    thickness * 0.5,
                    (high - low) * 0.5,
                    length * 0.5 + WALL_OVERLAP,
                )
                .translation(rp::Vector::new(mid.x, (high + low) * 0.5, mid.z))
                .rotation(rp::Vector::new(0.0, yaw, 0.0)),
            ));
        }
    }
    world.step(); // fills the broad phase, so ray casts work before the first race step
    world
}

/// A ground collider from triangles: every triangle turned to face up, and
/// Rapier's internal-edge fix on. Without the fix a box sliding fast across the
/// flat mesh (a car on its side or roof) catches the edges between triangles and
/// gets contact normals tilted up to ~30°, which turn its speed along the ground
/// into a leap of 10 m or more.
fn ground_trimesh(vertices: Vec<rp::Vector>, mut triangles: Vec<[u32; 3]>) -> rp::ColliderBuilder {
    for t in &mut triangles {
        let [a, b, c] = t.map(|k| vertices[k as usize]);
        if (b - a).cross(c - a).y < 0.0 {
            t.swap(1, 2);
        }
    }
    rp::ColliderBuilder::trimesh_with_flags(
        vertices,
        triangles,
        rp::TriMeshFlags::FIX_INTERNAL_EDGES,
    )
    .expect("ground trimesh")
}

/// Height of the barrier collision walls above the road (the drawn barrier is 1 m).
pub const WALL_HEIGHT: f32 = 8.0;
/// How far the barrier collision walls reach below the road.
const WALL_BELOW: f32 = 1.0;
/// Thickness of a barrier collision wall behind its face, where there is room.
pub const WALL_THICKNESS: f32 = 3.0;
/// How far behind the barrier face the solid wall boxes start.
const WALL_RECESS: f32 = 0.3;
/// Each wall box reaches this far past each end of its segment.
const WALL_OVERLAP: f32 = 0.5;

/// The thickest wall (up to [`WALL_THICKNESS`]) whose back stays nearer its own
/// stretch of road than any other, so it never pokes out beyond the far side of
/// a barrier that faces another stretch.
fn wall_thickness(track: &Track, side: usize, own: usize, a: Vec3, b: Vec3, outward: Vec3) -> f32 {
    let n = track.count();
    // Where the verge runs on well behind the barrier, the space behind it is this stretch's own.
    let room = |i: usize| track.verge[i][side] - track.barrier[i][side].unwrap_or(f32::MAX);
    if room(own).min(room((own + 1) % n)) >= WALL_THICKNESS + 0.5 {
        return WALL_THICKNESS;
    }
    let reach = (60.0 / track.spacing) as usize;
    [WALL_THICKNESS, 2.0, 1.5]
        .into_iter()
        .find(|&t| {
            [a, (a + b) * 0.5, b].iter().all(|p| {
                let at = track.locate(*p + outward * t, None).index;
                let gap = at.abs_diff(own);
                gap.min(n - gap) <= reach
            })
        })
        .unwrap_or(1.0)
}

/// A pose on the track at a distance and lateral offset, the body origin on the road, facing along it.
pub fn pose_on_track(track: &Track, distance: f32, lateral: f32, lift: f32) -> Pose {
    let p = track.sample(distance);
    let up = vec3(-p.forward.x * p.forward.y, 1.0, -p.forward.z * p.forward.y).normalize();
    let rotation = Quat::look_rotation(p.forward, up);
    Pose::new(p.position + p.right * lateral + up * lift, rotation)
}

/// Lap and checkpoint bookkeeping for one car.
#[derive(Clone, Debug)]
pub struct LapState {
    /// m round the lap, last step.
    pub distance: f32,
    /// 0: behind the line; 1..3: the next checkpoint (quarter points); 4: the line, which completes a lap.
    pub next: u8,
    pub completed: u32,
}

impl LapState {
    pub fn new(distance: f32, length: f32) -> Self {
        // A car on the grid behind the line must first cross it.
        let next = if distance > length * 0.5 { 0 } else { 1 };
        LapState {
            distance,
            next,
            completed: 0,
        }
    }

    /// Advances with a new distance; returns true when a lap was completed.
    /// Large jumps (a teleport, a cut through the infield) count no crossing.
    pub fn advance(&mut self, distance: f32, length: f32) -> bool {
        let old = self.distance;
        let mut delta = distance - old;
        if delta > length * 0.5 {
            delta -= length;
        } else if delta < -length * 0.5 {
            delta += length;
        }
        self.distance = distance;
        if delta.abs() >= 30.0 {
            return false;
        }
        let checkpoint = |k: u8| length * k as f32 * 0.25;
        let end = old + delta;
        if delta > 0.0 {
            match self.next {
                0 if end >= length => self.next = 1,
                1..=3 if old < checkpoint(self.next) && end >= checkpoint(self.next) => {
                    self.next += 1
                }
                4 if end >= length => {
                    self.next = 1;
                    self.completed += 1;
                    return true;
                }
                _ => {}
            }
        } else if delta < 0.0 {
            match self.next {
                1 if end < 0.0 => self.next = 0,
                2..=4 if old >= checkpoint(self.next - 1) && end < checkpoint(self.next - 1) => {
                    self.next -= 1
                }
                _ => {}
            }
        }
        false
    }

    /// m covered in the race, for ordering cars.
    pub fn race_distance(&self, length: f32) -> f32 {
        let within = if self.next == 0 {
            self.distance - length
        } else {
            self.distance
        };
        self.completed as f32 * length + within
    }
}

struct Racer {
    body: rp::RigidBodyHandle,
    car: Vehicle,
    driver: KeyboardDriver,
    ai: Option<Ai>,
    color: [f32; 3],
    slot: usize,
    previous: Pose,
    current: Pose,
    location: Location,
    lap: LapState,
    lap_start: f32,
    last_lap: Option<f32>,
    best_lap: Option<f32>,
    lap_times: Vec<f32>,
    finished: bool,
    stuck: f32,
    flipped: f32,
    recoveries: u32,
}

pub struct Game {
    track: Track,
    world: RapierWorld,
    racers: Vec<Racer>,
    clock: FixedStep,
    phase: Phase,
    countdown: f32,
    race_time: f32,
    laps: u32,
    views: Vec<CarView>,
    scenery: Vec<MeshData>,
    outline: Vec<[f32; 2]>,
    bounds: ([f32; 3], [f32; 3]),
    slots: Vec<(f32, f32)>,
    finish_order: Vec<usize>,
    autopilot: Ai,
    max_rpm: f32,
    world_floor: f32,
}

impl Game {
    pub fn new(config: GameConfig) -> Game {
        let track = Track::silverstone();
        let clock = FixedStep::default();
        let mut world = track_world(&track, clock.step);
        let count = config.opponents + 1;
        // Two-wide staggered grid behind the line: 8 m between cars on one side, 4 m
        // between rows, each column 42 % of the half-width at the line out from the centre.
        let [left, right] = track.half_width_at(0.0);
        let slots: Vec<(f32, f32)> = (0..count)
            .map(|k| {
                (
                    -(5.0 + 4.0 * k as f32),
                    if k % 2 == 0 {
                        -0.42 * left
                    } else {
                        0.42 * right
                    },
                )
            })
            .collect();
        let scenery = track.scenery(&slots);
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        for mesh in &scenery {
            for p in &mesh.positions {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
        let outline = track.outline();

        let mut racers = Vec::with_capacity(count);
        for i in 0..count {
            // The player (index 0) starts at the back; the quickest opponents at the front.
            let slot = if i == 0 { count - 1 } else { i - 1 };
            let ai = if i == 0 {
                None
            } else {
                let pace = 0.93 - 0.13 * (i - 1) as f32 / (config.opponents.max(2) - 1) as f32;
                let bias = [0.0, 0.8, -0.8, 1.4, -1.4, 0.4, -0.4, 1.0][(i - 1) % 8];
                Some(Ai::new(&track, pace, bias))
            };
            let pose = pose_on_track(&track, slots[slot].0, slots[slot].1, 0.03);
            let (body, vehicle) = car::spawn(&mut world, pose);
            let location = track.locate(pose.position, None);
            racers.push(Racer {
                body,
                car: vehicle,
                driver: KeyboardDriver::new(),
                ai,
                color: if i == 0 {
                    PLAYER_COLOR
                } else {
                    AI_COLORS[(i - 1) % AI_COLORS.len()]
                },
                slot,
                previous: pose,
                current: pose,
                location,
                lap: LapState::new(location.distance, track.length),
                lap_start: 0.0,
                last_lap: None,
                best_lap: None,
                lap_times: Vec::new(),
                finished: false,
                stuck: 0.0,
                flipped: 0.0,
                recoveries: 0,
            });
        }
        let autopilot = Ai::new(&track, 1.0, 0.0);
        let max_rpm = car::engine().max_rpm;
        let world_floor = track.far.heights.iter().copied().fold(f32::MAX, f32::min) - 20.0;
        let mut game = Game {
            track,
            world,
            racers,
            clock,
            phase: Phase::Countdown,
            countdown: COUNTDOWN,
            race_time: 0.0,
            laps: config.laps.max(1),
            views: Vec::new(),
            scenery,
            outline,
            bounds: (lo, hi),
            slots,
            finish_order: Vec::new(),
            autopilot,
            max_rpm,
            world_floor,
        };
        game.refresh_views();
        game
    }

    /// Call once per rendered frame: runs the fixed steps the frame time holds
    /// (at most 0.25 s worth), then advances the visible wheels.
    pub fn update(&mut self, frame_time: f32, controls: Controls) {
        let frame_time = if frame_time.is_finite() {
            frame_time.clamp(0.0, 0.25)
        } else {
            0.0
        };
        let steps = self.clock.advance(frame_time);
        for _ in 0..steps {
            self.step(controls);
        }
        for r in &mut self.racers {
            r.car.update_visuals(frame_time);
        }
        self.refresh_views();
    }

    /// Back to the grid and the countdown.
    pub fn restart(&mut self) {
        for i in 0..self.racers.len() {
            let (d, lateral) = self.slots[self.racers[i].slot];
            let pose = pose_on_track(&self.track, d, lateral, 0.03);
            self.place(i, pose);
            let r = &mut self.racers[i];
            r.lap = LapState::new(r.location.distance, self.track.length);
            r.lap_start = 0.0;
            r.last_lap = None;
            r.best_lap = None;
            r.lap_times.clear();
            r.finished = false;
            r.stuck = 0.0;
            r.flipped = 0.0;
            r.recoveries = 0;
        }
        self.phase = Phase::Countdown;
        self.countdown = COUNTDOWN;
        self.race_time = 0.0;
        self.finish_order.clear();
        self.clock.accumulator = 0.0;
        self.refresh_views();
    }

    /// Puts the player's car back on the road, at rest, at the nearest
    /// centreline point, facing the right way. The race keeps running.
    pub fn recover(&mut self) {
        self.recover_car(0, 0.0);
        self.refresh_views();
    }

    fn recover_car(&mut self, i: usize, lateral: f32) {
        let here = self.world.pose(self.racers[i].body).position;
        let hint = Some(self.racers[i].location.index);
        let location = self.track.locate(here, hint);
        let pose = pose_on_track(&self.track, location.distance, lateral, 0.05);
        self.place(i, pose);
        self.racers[i].recoveries += 1;
    }

    /// Moves a car to a pose at rest and resets its controller.
    fn place(&mut self, i: usize, pose: Pose) {
        let r = &mut self.racers[i];
        self.world.teleport(r.body, pose);
        r.car.reset();
        r.driver.reset();
        r.previous = pose;
        r.current = pose;
        r.location = self.track.locate(pose.position, Some(r.location.index));
        r.stuck = 0.0;
        r.flipped = 0.0;
    }

    /// The cars as drawn this frame; index 0 is the player.
    pub fn cars(&self) -> &[CarView] {
        &self.views
    }

    pub fn track(&self) -> &Track {
        &self.track
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }

    pub fn race_time(&self) -> f32 {
        self.race_time
    }

    /// Completed lap times of a car (index as in `cars()`), s.
    pub fn lap_times(&self, car: usize) -> &[f32] {
        &self.racers[car].lap_times
    }

    /// Indices of cars in the order they finished.
    pub fn finish_order(&self) -> &[usize] {
        &self.finish_order
    }

    /// What the built-in AI would do with the player's car, as controls. For
    /// an attract mode, and for tests that drive the player headless.
    pub fn autopilot(&self) -> Controls {
        let r = &self.racers[0];
        let others = self.others(0);
        let velocity = from_rp(self.world.bodies[r.body].linvel());
        let wish = self.autopilot.wish(
            &self.track,
            &r.location,
            r.current,
            velocity,
            self.world.bodies[r.body].angvel().y,
            &others,
            r.car.settings().min_turn_radius(),
        );
        Controls {
            accelerator: wish.throttle,
            brake: wish.brake,
            handbrake: 0.0,
            steer: wish.steer,
        }
    }

    fn others(&self, me: usize) -> Vec<Other> {
        self.racers
            .iter()
            .enumerate()
            .filter(|(j, _)| *j != me)
            .map(|(_, o)| Other {
                position: o.current.position,
                velocity: from_rp(self.world.bodies[o.body].linvel()),
            })
            .collect()
    }

    fn step(&mut self, controls: Controls) {
        let dt = self.clock.step;
        if self.phase == Phase::Countdown {
            self.countdown -= dt;
            if self.countdown <= 0.0 {
                self.countdown = 0.0;
                self.phase = Phase::Racing;
                self.race_time = 0.0;
                for r in &mut self.racers {
                    r.lap_start = 0.0;
                    r.driver.reset();
                }
            }
        }
        let held = self.phase == Phase::Countdown;

        // Inputs, from the state of the last step.
        let mut wishes: Vec<Option<Wish>> = vec![None; self.racers.len()];
        if !held {
            for (i, wish) in wishes.iter_mut().enumerate() {
                let r = &self.racers[i];
                if let Some(ai) = &r.ai {
                    let velocity = from_rp(self.world.bodies[r.body].linvel());
                    let others = self.others(i);
                    *wish = Some(ai.wish(
                        &self.track,
                        &r.location,
                        r.current,
                        velocity,
                        self.world.bodies[r.body].angvel().y,
                        &others,
                        r.car.settings().min_turn_radius(),
                    ));
                }
            }
        }

        self.world.reset_forces(); // Rapier keeps forces until they are reset
        for (r, wish) in self.racers.iter_mut().zip(&wishes) {
            r.car.input = if held {
                VehicleInput {
                    brake: 1.0,
                    ..Default::default()
                }
            } else if let Some(w) = wish {
                VehicleInput {
                    throttle: w.throttle,
                    brake: w.brake,
                    steer: w.steer,
                    ..Default::default()
                }
            } else {
                let c = DriverControls {
                    accelerator: finite(controls.accelerator).clamp(0.0, 1.0),
                    brake: finite(controls.brake).clamp(0.0, 1.0),
                    handbrake: finite(controls.handbrake).clamp(0.0, 1.0),
                    steer: finite(controls.steer).clamp(-1.0, 1.0),
                };
                r.driver.update(c, &r.car, dt)
            };
            r.car.simulate(&mut self.world, dt);
        }
        self.world.step();

        if !held {
            self.race_time += dt;
        }
        let mut to_recover = Vec::new();
        for i in 0..self.racers.len() {
            let pose = self.world.pose(self.racers[i].body);
            let speed = from_rp(self.world.bodies[self.racers[i].body].linvel()).length();
            let r = &mut self.racers[i];
            r.previous = r.current;
            r.current = pose;
            r.location = self.track.locate(pose.position, Some(r.location.index));
            if !held && r.lap.advance(r.location.distance, self.track.length) {
                let lap_time = self.race_time - r.lap_start;
                r.lap_start = self.race_time;
                r.last_lap = Some(lap_time);
                r.best_lap = Some(r.best_lap.map_or(lap_time, |b: f32| b.min(lap_time)));
                r.lap_times.push(lap_time);
                if r.lap.completed >= self.laps && !r.finished {
                    r.finished = true;
                    self.finish_order.push(i);
                    if i == 0 {
                        self.phase = Phase::Finished;
                    }
                }
            }
            // Fallen out of the world: back on the road, whoever it is.
            if !pose.position.y.is_finite() || pose.position.y < self.world_floor {
                to_recover.push(i);
                continue;
            }
            if r.ai.is_some() && !held {
                r.flipped = if upside_down(pose) {
                    r.flipped + dt
                } else {
                    0.0
                };
                r.stuck = if speed < 1.0 { r.stuck + dt } else { 0.0 };
                if r.flipped > 2.0 || r.stuck > 4.0 {
                    to_recover.push(i);
                }
            }
        }
        for i in to_recover {
            // Out of the way of other cars: the clearest of three lanes.
            let here = self.racers[i].location;
            let lane = [0.0, -0.6 * here.half_width[0], 0.6 * here.half_width[1]]
                .into_iter()
                .map(|lane| {
                    let p = pose_on_track(&self.track, here.distance, lane, 0.0).position;
                    let clear = self
                        .racers
                        .iter()
                        .enumerate()
                        .filter(|(j, _)| *j != i)
                        .map(|(_, o)| (o.current.position - p).length())
                        .fold(f32::MAX, f32::min);
                    (lane, clear)
                })
                .fold(
                    (0.0, f32::MIN),
                    |best, c| if c.1 > best.1 { c } else { best },
                )
                .0;
            self.recover_car(i, lane);
        }
    }

    fn order(&self) -> Vec<usize> {
        let mut order: Vec<usize> = (0..self.racers.len()).collect();
        let key = |i: usize| -> (usize, f32) {
            match self.finish_order.iter().position(|&f| f == i) {
                Some(p) => (p, 0.0),
                None => (
                    usize::MAX,
                    -self.racers[i].lap.race_distance(self.track.length),
                ),
            }
        };
        order.sort_by(|&a, &b| {
            let (ka, kb) = (key(a), key(b));
            ka.0.cmp(&kb.0)
                .then(ka.1.partial_cmp(&kb.1).unwrap_or(std::cmp::Ordering::Equal))
        });
        order
    }

    fn refresh_views(&mut self) {
        let alpha = self.clock.alpha();
        let order = self.order();
        let length = self.track.length;
        self.views = self
            .racers
            .iter()
            .enumerate()
            .map(|(i, r)| {
                let body = Pose::interpolate(r.previous, r.current, alpha);
                let poses = r.car.wheel_poses(body);
                let mut wheels = [body; 4];
                for (w, p) in wheels.iter_mut().zip(poses) {
                    *w = p;
                }
                CarView {
                    body,
                    wheels,
                    color: r.color,
                    speed_kmh: r.car.speed_kmh().abs(),
                    is_player: i == 0,
                    braking: r.car.input.brake > 0.05 || r.car.report.input.brake > 0.05,
                    position: order.iter().position(|&o| o == i).unwrap_or(0) as u32 + 1,
                    lap: (r.lap.completed + 1).min(self.laps),
                    progress: (r.lap.distance / length).clamp(0.0, 1.0),
                    finished: r.finished,
                }
            })
            .collect();
    }

    pub fn hud(&self) -> Hud {
        let r = &self.racers[0];
        let car = &r.car;
        let view = self.views.first();
        let velocity = from_rp(self.world.bodies[r.body].linvel());
        let tangent = self.track.sample(r.location.distance).forward;
        let wrong_way = self.phase != Phase::Countdown && velocity.dot(tangent) < -2.0;
        // Wheel centres beyond the road edge (kerbs count as road).
        let mut off_track = false;
        for (axle, s) in car.axles.iter().zip(&car.settings().axles) {
            for w in [&axle.left, &axle.right] {
                let centre = r
                    .current
                    .transform_point(w.local_mount - Vec3::UP * w.spring_length);
                let loc = self.track.locate(centre, Some(r.location.index));
                let side = if loc.lateral < 0.0 { 0 } else { 1 };
                let kerb = self.track.kerb[loc.index][side];
                if loc.lateral.abs() > loc.half_width[side] + kerb.min(KERB_WIDTH) {
                    off_track = true;
                }
                let _ = s;
            }
        }
        let mut wheel_slip = [0.0; 4];
        for (slip, w) in wheel_slip.iter_mut().zip(car.wheels()) {
            if w.is_grounded {
                let along = ((w.shown_slip_speed().abs() - 1.0) / 6.0).clamp(0.0, 1.0);
                let across = ((w.side_speed.abs() - 2.5) / 6.0).clamp(0.0, 1.0);
                *slip = along.max(across);
            }
        }
        let racing = self.phase != Phase::Countdown;
        Hud {
            phase: self.phase,
            countdown: if self.phase == Phase::Countdown {
                self.countdown.max(0.0)
            } else {
                0.0
            },
            speed_kmh: car.speed_kmh().abs(),
            rpm: car.rpm(),
            max_rpm: self.max_rpm,
            gear: car.gear(),
            throttle: car.report.input.throttle,
            brake: car.report.input.brake,
            steer: car.report.steer,
            lap: (r.lap.completed + 1).min(self.laps),
            total_laps: self.laps,
            lap_time: if racing && !r.finished {
                self.race_time - r.lap_start
            } else {
                r.last_lap.filter(|_| r.finished).unwrap_or(0.0)
            },
            last_lap: r.last_lap,
            best_lap: r.best_lap,
            race_time: self.race_time,
            position: view.map_or(1, |v| v.position),
            car_count: self.racers.len() as u32,
            progress: (r.lap.distance / self.track.length).clamp(0.0, 1.0),
            off_track,
            wrong_way,
            wheel_slip,
            finished_position: self
                .finish_order
                .iter()
                .position(|&f| f == 0)
                .map(|p| p as u32 + 1),
        }
    }

    pub fn scenery(&self) -> &[MeshData] {
        &self.scenery
    }

    pub fn track_outline(&self) -> &[[f32; 2]] {
        &self.outline
    }

    pub fn track_bounds(&self) -> ([f32; 3], [f32; 3]) {
        self.bounds
    }

    /// On the start line, centre of the road, facing the way of the race.
    pub fn start_pose(&self) -> Pose {
        pose_on_track(&self.track, 0.0, 0.0, 0.0)
    }

    /// The physics world, for tests and tools.
    pub fn world(&self) -> &RapierWorld {
        &self.world
    }

    /// The vehicle of a car (index as in `cars()`), for tests and tools.
    pub fn vehicle(&self, car: usize) -> &Vehicle {
        &self.racers[car].car
    }

    /// Where a car is on the track (index as in `cars()`).
    pub fn location(&self, car: usize) -> Location {
        self.racers[car].location
    }

    /// How often a car has been put back on the road (by `recover` or automatically).
    pub fn recoveries(&self, car: usize) -> u32 {
        self.racers[car].recoveries
    }

    /// Completed laps of a car.
    pub fn completed_laps(&self, car: usize) -> u32 {
        self.racers[car].lap.completed
    }

    /// Simulation pose of a car body.
    pub fn body_pose(&self, car: usize) -> Pose {
        self.racers[car].current
    }

    /// Teleports a car (for tests): body at rest at the pose.
    pub fn place_car(&mut self, car: usize, pose: Pose) {
        self.place(car, pose);
        self.refresh_views();
    }

    /// Sets a car's velocity (for tests).
    pub fn set_car_velocity(&mut self, car: usize, velocity: Vec3) {
        self.world.bodies[self.racers[car].body].set_linvel(to_rp(velocity), true);
    }

    /// Whether the game counts a car as on its side or roof (the test an AI car's
    /// automatic recovery uses, after 2 s of it).
    pub fn upside_down(&self, car: usize) -> bool {
        upside_down(self.world.pose(self.racers[car].body))
    }

    /// A car's mechanical energy, J: kinetic (moving and turning) plus potential
    /// (height of its centre of mass above y = 0). The suspension's springs are not included.
    pub fn car_energy(&self, car: usize) -> f32 {
        let body = &self.world.bodies[self.racers[car].body];
        body.kinetic_energy() + body.mass() * crate::physics::GRAVITY * body.center_of_mass().y
    }
}

/// The body's up points less than this far up (its y): on its side or roof.
const UPSIDE_DOWN_UP: f32 = 0.3;

fn upside_down(pose: Pose) -> bool {
    pose.rotation.rotate(Vec3::UP).y < UPSIDE_DOWN_UP
}

fn finite(v: f32) -> f32 {
    if v.is_finite() {
        v
    } else {
        0.0
    }
}
