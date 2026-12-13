//! The Ferrari F40-style car: settings, drive and its Rapier body.
//!
//! Geometry comes from the render model (assets/car/F40_Round.glb): origin on
//! the ground under the middle of the car, front is +z. Everything marked
//! "estimate" is a guess, not a published figure.

use crate::physics::{from_rp, handle_of, to_rp, RapierWorld, GRAVITY};
use pe_car_controller::curve::{key, key_slope, Curve};
use pe_car_controller::prelude::*;
use rapier3d::prelude as rp;

pub const FRONT_AXLE_Z: f32 = 1.124;
pub const REAR_AXLE_Z: f32 = -1.326;
pub const TRACK_WIDTH: f32 = 1.594;
pub use crate::{WHEEL_RADIUS_FRONT, WHEEL_RADIUS_REAR};
/// kg: F40 about 1100 kg dry; plus fluids, fuel and a driver (estimate).
pub const MASS: f32 = 1250.0;
/// Share of the weight on the front axle (estimate; mid-engined, about 42:58).
pub const FRONT_WEIGHT: f32 = 0.42;
/// m, height of the centre of mass (estimate).
pub const COM_HEIGHT: f32 = 0.45;
/// m, suspension travel (estimate: a low, stiff road racer).
pub const TRAVEL: f32 = 0.22;

/// Half extents and centre of the chassis collider: roughly the body, raised
/// off the ground so that only the wheels' rays carry the car.
pub const BODY_HALF: Vec3 = vec3(0.98, 0.42, 2.12);
pub const BODY_CENTER: Vec3 = vec3(0.0, 0.68, 0.0);

/// The F40's engine: 2.9 l twin-turbo V8, 352 kW at 7000 rpm, 577 N·m at 4000 rpm.
/// Curve shape and the rev range are estimates fitted to those two figures.
pub fn engine() -> EngineSettings {
    let idle = 1000.0;
    let max = 7750.0;
    let t = |rpm: f32| (rpm - idle) / (max - idle);
    EngineSettings {
        max_torque: 577.0,
        torque_curve: Curve::new([
            key_slope(0.0, 0.45, 2.0),
            key(t(4000.0), 1.0),
            key_slope(t(5500.0), 0.95, -0.4),
            // 352 kW at 7000 rpm is 480 N·m, 0.83 of the peak.
            key_slope(t(7000.0), 0.83, -0.8),
            key_slope(1.0, 0.0, -30.0),
        ]),
        idle_rpm: idle,
        max_rpm: max,
        engine_brake_torque: 60.0, // estimate
        inertia: 0.18,             // estimate
    }
}

/// Five-speed manual, run as an automatic. Ratios close to the F40's; the final
/// drive is an estimate chosen so fifth reaches about 7000 rpm at 324 km/h.
pub fn gearbox() -> GearboxSettings {
    GearboxSettings {
        gear_ratios: vec![2.77, 1.74, 1.24, 0.97, 0.80],
        reverse_ratio: 2.7,
        final_drive_ratio: 3.4,
        shift_up_rpm: 7300.0,
        shift_down_rpm: 4000.0,
    }
}

/// Static compression of one spring at rest, m.
fn rest_compression(axle_share: f32, spring_rate: f32) -> f32 {
    MASS * GRAVITY * axle_share * 0.5 / spring_rate
}

/// The vehicle settings, built from the `supercar` preset.
pub fn settings() -> VehicleSettings {
    let mut s = VehicleSettings::supercar();
    s.mass = MASS;
    let wheelbase = FRONT_AXLE_Z - REAR_AXLE_Z;
    s.center_of_mass = vec3(0.0, COM_HEIGHT, REAR_AXLE_Z + FRONT_WEIGHT * wheelbase);
    s.turning_circle = 11.5; // estimate (preset)
    s.turn_center = REAR_AXLE_Z;
    s.max_brake_torque = 4500.0; // N·m per wheel, estimate
    s.max_handbrake_torque = 8000.0;
    s.speed_limit = 0.0;
    // m², tuned so the top speed comes out near the F40's 324 km/h. The real Cd·A
    // is nearer 0.63, but the controller's tyres pass on less drive at high speed
    // than the force balance predicts (pe-car-controller docs/testing.md, "Top speed").
    s.drag_area = 0.42;

    // Springs (estimates): about 8 cm of the 22 cm travel used at rest.
    let springs = [32_000.0, 44_000.0];
    let shares = [FRONT_WEIGHT, 1.0 - FRONT_WEIGHT];
    let radii = [WHEEL_RADIUS_FRONT, WHEEL_RADIUS_REAR];
    let positions = [FRONT_AXLE_Z, REAR_AXLE_Z];
    let anti_roll = [14_000.0, 9_000.0]; // estimates
                                         // The F40 runs far wider tyres at the rear (335 mm against 245 mm): more
                                         // grip at the back keeps the mid-engined car stable under power (estimate).
    let tires = [
        TireSettings::ultra_high_performance(),
        TireSettings::with_peak_grip(1.24, 0.012),
    ];
    for (i, axle) in s.axles.iter_mut().enumerate() {
        axle.position = positions[i];
        axle.track_width = TRACK_WIDTH;
        axle.wheel_radius = radii[i];
        axle.wheel_mass = if i == 0 { 20.0 } else { 24.0 }; // estimates
        axle.suspension_travel = TRAVEL;
        axle.spring_rate = springs[i];
        axle.damper_rate = springs[i] / 10.0;
        axle.anti_roll_rate = anti_roll[i];
        // At rest with the body origin on the ground, the wheel centre sits at its radius.
        axle.mount_height = radii[i] + TRAVEL - rest_compression(shares[i], springs[i]);
        axle.tire = tires[i].clone();
    }
    s.axles[0].drive_share = 0.0;
    s.axles[1].drive_share = 1.0;
    s.axles[1].limited_slip = 0.5;
    s.axles[0].brake_share = 1.0;
    s.axles[1].brake_share = 0.65;
    s
}

pub fn new_drive() -> Box<dyn VehicleDrive> {
    Box::new(CombustionDrive::new(engine(), gearbox()))
}

/// Adds a car body to the world at a pose and returns it with its controller.
pub fn spawn(world: &mut RapierWorld, pose: Pose) -> (rp::RigidBodyHandle, Vehicle) {
    let settings = settings();
    let h = BODY_HALF;
    let k = settings.mass / 3.0;
    let inertia = rp::Vector::new(
        k * (h.y * h.y + h.z * h.z),
        k * (h.x * h.x + h.z * h.z),
        k * (h.x * h.x + h.y * h.y),
    );
    let rotation = crate::physics::quat_to_rp(pose.rotation);
    let body = world.add(
        rp::RigidBodyBuilder::dynamic()
            .pose(rp::Pose::from_parts(to_rp(pose.position), rotation))
            .additional_mass_properties(rp::MassProperties::new(
                to_rp(settings.center_of_mass),
                settings.mass,
                inertia,
            ))
            .can_sleep(false)
            .ccd_enabled(true),
        rp::ColliderBuilder::cuboid(h.x, h.y, h.z)
            .translation(to_rp(BODY_CENTER))
            .density(0.0)
            .friction(0.2)
            .restitution(0.05),
    );
    let mut car = Vehicle::new(handle_of(body), settings, Some(new_drive()));
    car.assists = AssistSettings::FULL;
    (body, car)
}

/// Fastest roll and pitch rate (rad/s) a car body may have. Ordinary driving stays
/// well under 1 rad/s; a hard hit on a wall or another car can give much more.
pub const MAX_TIP_RATE: f32 = 1.5;
/// Tilt from upright (rad) beyond which the car is eased back upright.
pub const MAX_TILT: f32 = 0.3;
/// Fastest upward speed (m/s) a car body may have. No bump on this flat track
/// needs more; it stops a hit from launching a car into the air.
pub const MAX_RISE_SPEED: f32 = 3.0;

/// The arcade stabiliser, applied after each physics step: limits the roll and
/// pitch rate and the upward speed of a car body, and eases it back upright
/// past [`MAX_TILT`], so that no collision can flip a car or throw it over a
/// barrier. Yaw (spins) is left alone. Ordinary driving never reaches the limits.
pub fn stabilise(world: &mut RapierWorld, body: rp::RigidBodyHandle) {
    let b = &mut world.bodies[body];
    let up = crate::physics::quat_from_rp(b.rotation()).rotate(Vec3::UP);
    let w = from_rp(b.angvel());
    let yaw = up * w.dot(up);
    let mut tip = w - yaw;
    let tilt = up.y.clamp(-1.0, 1.0).acos();
    if tilt > MAX_TILT {
        // Turning about this axis brings the car's up towards the world's up.
        let axis = up.cross(Vec3::UP);
        if axis.length() > 1e-4 {
            let axis = axis.normalize();
            let along = tip.dot(axis);
            let righting = ((tilt - MAX_TILT) * 4.0).min(MAX_TIP_RATE);
            tip += axis * (righting - along).max(0.0);
        }
    }
    let rate = tip.length();
    if rate > MAX_TIP_RATE {
        tip = tip * (MAX_TIP_RATE / rate);
    }
    let mut v = from_rp(b.linvel());
    v.y = v.y.min(MAX_RISE_SPEED);
    b.set_angvel(to_rp(yaw + tip), true);
    b.set_linvel(to_rp(v), true);
}
