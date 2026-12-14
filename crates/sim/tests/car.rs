//! The car on its own: at rest on the grid, and flat out on a long straight.

use boost_sim::car;
use boost_sim::physics::{to_rp, RapierWorld};
use boost_sim::{vec3, Controls, Game, GameConfig, Phase, Pose, Quat};
use pe_car_controller::prelude::*;
use rapier3d::prelude as rp;

const DT: f32 = 0.02;

#[test]
fn car_at_rest_on_the_grid_settles_and_stays() {
    let mut game = Game::new(GameConfig::default());
    // Settle for a second, then watch for three (the countdown holds the cars).
    for _ in 0..50 {
        game.update(DT, Controls::default());
    }
    let start: Vec<Pose> = (0..game.cars().len()).map(|i| game.body_pose(i)).collect();
    let mut worst_move = 0.0f32;
    let mut worst_turn = 0.0f32;
    for _ in 0..150 {
        game.update(DT, Controls::default());
        assert_eq!(game.phase(), Phase::Countdown);
        for (i, s) in start.iter().enumerate() {
            let p = game.body_pose(i);
            worst_move = worst_move.max((p.position - s.position).length());
            let dot = (p.rotation.x * s.rotation.x
                + p.rotation.y * s.rotation.y
                + p.rotation.z * s.rotation.z
                + p.rotation.w * s.rotation.w)
                .abs();
            worst_turn = worst_turn.max(2.0 * dot.min(1.0).acos().to_degrees());
            let v = game.vehicle(i);
            assert!(
                v.wheels().all(|w| w.is_grounded),
                "car {i} has a wheel in the air"
            );
        }
    }
    println!("at rest: moved {worst_move:.4} m, turned {worst_turn:.3}°");
    assert!(worst_move < 0.03, "moved {worst_move} m");
    assert!(worst_turn < 0.5, "turned {worst_turn}°");

    // Wheels sit in the arches: wheel centres at their radius above the road, under the body origin.
    let v = game.vehicle(0);
    let pose = game.body_pose(0);
    let road = game.location(0).height;
    println!("body origin {:.3} m above the road", pose.position.y - road);
    assert!(
        (pose.position.y - road).abs() < 0.03,
        "body origin {} m above the road",
        pose.position.y - road
    );
    for (w, s) in v
        .wheels()
        .zip(v.settings().axles.iter().flat_map(|a| [a, a]))
    {
        let local_height = w.local_mount.y - w.spring_length;
        assert!(
            (local_height - s.wheel_radius).abs() < 0.03,
            "wheel centre at {local_height}, radius {}",
            s.wheel_radius
        );
    }
}

fn flat_world() -> RapierWorld {
    let mut world = RapierWorld::new(DT);
    let id = world.surface_id(Surface::DRY_ASPHALT);
    world.add_static(
        rp::ColliderBuilder::cuboid(200.0, 0.5, 6000.0)
            .translation(rp::Vector::new(0.0, -0.5, 5800.0))
            .user_data(id),
    );
    world.step();
    world
}

#[test]
fn top_speed_and_acceleration() {
    let mut world = flat_world();
    let (body, mut vehicle) =
        car::spawn(&mut world, Pose::new(vec3(0.0, 0.03, 0.0), Quat::IDENTITY));
    let mut driver = KeyboardDriver::new();
    let step = |world: &mut RapierWorld,
                vehicle: &mut Vehicle,
                driver: &mut KeyboardDriver,
                accelerator: f32| {
        world.reset_forces();
        vehicle.input = driver.update(
            DriverControls {
                accelerator,
                brake: 0.0,
                handbrake: 0.0,
                steer: 0.0,
            },
            vehicle,
            DT,
        );
        vehicle.simulate(world, DT);
        world.step();
    };
    for _ in 0..100 {
        step(&mut world, &mut vehicle, &mut driver, 0.0);
    }
    let mut time = 0.0;
    let mut to_100 = None;
    let mut to_200 = None;
    let mut top = 0.0f32;
    let mut top_rpm = 0.0;
    let mut top_gear = 0;
    while time < 90.0 {
        step(&mut world, &mut vehicle, &mut driver, 1.0);
        time += DT;
        let kmh = vehicle.speed_kmh();
        if to_100.is_none() && kmh >= 100.0 {
            to_100 = Some(time);
        }
        if to_200.is_none() && kmh >= 200.0 {
            to_200 = Some(time);
        }
        if kmh > top {
            top = kmh;
            top_rpm = vehicle.rpm();
            top_gear = vehicle.gear();
        }
        assert!(world.pose(body).position.y.is_finite());
    }
    let to_100 = to_100.expect("never reached 100 km/h");
    println!(
        "0-100 km/h {to_100:.2} s, 0-200 km/h {:.2} s, top speed {top:.1} km/h at {top_rpm:.0} rpm in gear {top_gear}",
        to_200.unwrap_or(f32::NAN)
    );
    assert!((3.5..=5.5).contains(&to_100), "0-100 in {to_100} s");
    assert!((300.0..=335.0).contains(&top), "top speed {top} km/h");
    let _ = to_rp;
}

/// Constant speed, steer ramped up slowly: the highest steady lateral g (v × yaw rate).
#[test]
#[ignore]
fn lateral_grip_survey() {
    for speed in [20.0f32, 30.0, 45.0] {
        for assists in [AssistSettings::FULL, AssistSettings::OFF] {
            let mut world = flat_world();
            let (body, mut vehicle) =
                car::spawn(&mut world, Pose::new(vec3(0.0, 0.03, 0.0), Quat::IDENTITY));
            vehicle.assists = assists;
            let mut best = (0.0f32, 0.0f32, 0.0f32);
            let mut t = 0.0f32;
            let mut smooth = 0.0f32;
            while t < 60.0 {
                let v = vehicle.speed_forward;
                let steer = if t < 15.0 {
                    0.0
                } else {
                    ((t - 15.0) / 45.0).min(1.0)
                };
                let err = speed - v;
                world.reset_forces();
                vehicle.input = VehicleInput {
                    throttle: (0.3 + err * 0.3).clamp(0.0, 1.0),
                    brake: (-err * 0.2 - 0.2).clamp(0.0, 1.0),
                    steer,
                    ..Default::default()
                };
                vehicle.simulate(&mut world, DT);
                world.step();
                t += DT;
                let yaw = world.bodies[body].angvel().y;
                smooth += (v * yaw / 9.81 - smooth) * 0.05;
                if smooth > best.0 && (v - speed).abs() < 1.5 {
                    best = (smooth, steer, vehicle.slide_angle());
                }
            }
            println!(
                "{speed} m/s, assists {}: best {:.2} g at steer {:.2}, slide {:.1}",
                assists.steering, best.0, best.1, best.2
            );
        }
    }
}

/// A flat pad big enough for steady circles at 220 km/h.
fn pad() -> RapierWorld {
    let mut world = RapierWorld::new(DT);
    let id = world.surface_id(Surface::DRY_ASPHALT);
    world.add_static(
        rp::ColliderBuilder::cuboid(4000.0, 0.5, 4000.0)
            .translation(rp::Vector::new(0.0, -0.5, 0.0))
            .user_data(id),
    );
    world.step();
    world
}

/// What one full-steer run measured.
#[derive(Debug, Default, Clone, Copy)]
pub struct Corner {
    /// g, steady (v × yaw rate / g), averaged over the last second.
    g: f32,
    radius: f32,
    /// deg, mean of each axle's two wheels.
    slip_front: f32,
    slip_rear: f32,
    /// share of the tyre's peak lateral grip used, per axle.
    use_front: f32,
    use_rear: f32,
    /// what reached the wheels, -1..1, after the assist.
    steer: f32,
    /// s from the key press to 90 % of the steady yaw rate.
    turn_in: f32,
    /// deg, body slip at the end.
    slide: f32,
    kmh: f32,
    spun: bool,
}

/// Through the player's path (KeyboardDriver, the car's assists): accelerate
/// straight to `kmh`, then hold the full steer key for 6 s with the accelerator
/// worked to keep the speed.
fn full_steer(kmh: f32, assists: AssistSettings) -> Corner {
    let mut world = pad();
    let (body, mut vehicle) = car::spawn(
        &mut world,
        Pose::new(vec3(0.0, 0.03, -3500.0), Quat::IDENTITY),
    );
    // On: the game's own settings (`car::spawn`). Off: all off.
    if assists.steering == 0.0 {
        vehicle.assists = assists;
    }
    let mut driver = KeyboardDriver::new();
    let target = kmh / 3.6;
    let mut t = 0.0f32;
    let mut steering_from = None;
    let mut yaw_trace = Vec::new();
    let mut sums = [0.0f32; 8];
    let mut samples = 0.0f32;
    let mut spun = false;
    while t < 120.0 {
        let v = vehicle.speed_forward;
        let steer = match steering_from {
            Some(from) if t >= from => 1.0,
            _ => 0.0,
        };
        let accelerator = ((target - v) * 0.5 + 0.3).clamp(0.0, 1.0);
        world.reset_forces();
        vehicle.input = driver.update(
            DriverControls {
                accelerator,
                brake: if v > target + 3.0 { 0.3 } else { 0.0 },
                handbrake: 0.0,
                steer,
            },
            &vehicle,
            DT,
        );
        vehicle.simulate(&mut world, DT);
        world.step();
        t += DT;
        if steering_from.is_none() {
            if (v - target).abs() < 0.5 && t > 3.0 {
                steering_from = Some(t + 1.0);
            }
            continue;
        }
        let since = t - steering_from.unwrap();
        if since < 0.0 {
            continue;
        }
        let since = since + DT; // the key was down for this step
        let yaw = world.bodies[body].angvel().y;
        yaw_trace.push((since, yaw));
        if vehicle.slide_angle() > 30.0 {
            spun = true;
        }
        if since > 5.0 {
            let w: Vec<&pe_car_controller::wheel::Wheel> = vehicle.wheels().collect();
            let slip = |a: usize| (w[a].slip_angle_deg.abs() + w[a + 1].slip_angle_deg.abs()) * 0.5;
            let used = |a: usize| {
                (w[a].lateral_grip.abs() / w[a].lateral_peak_grip.max(1e-3)
                    + w[a + 1].lateral_grip.abs() / w[a + 1].lateral_peak_grip.max(1e-3))
                    * 0.5
            };
            let speed = vehicle.speed_forward;
            for (s, x) in sums.iter_mut().zip([
                speed * yaw / 9.81,
                speed / yaw.abs().max(1e-3),
                slip(0),
                slip(2),
                used(0),
                used(2),
                vehicle.report.steer,
                speed * 3.6,
            ]) {
                *s += x;
            }
            samples += 1.0;
        }
        if since > 6.0 {
            break;
        }
    }
    let m = |i: usize| sums[i] / samples.max(1.0);
    let steady_yaw = m(0) * 9.81 / (m(7) / 3.6).max(1.0);
    let turn_in = yaw_trace
        .iter()
        .find(|(_, y)| *y >= 0.9 * steady_yaw)
        .map_or(f32::NAN, |(s, _)| *s);
    Corner {
        g: m(0),
        radius: m(1),
        slip_front: m(2),
        slip_rear: m(3),
        use_front: m(4),
        use_rear: m(5),
        steer: m(6),
        turn_in,
        slide: vehicle.slide_angle(),
        kmh: m(7),
        spun,
    }
}

/// The car's own limit, without the steering assist: at `kmh`, steer eased in
/// slowly (0.01 a second); the highest lateral g held for a second, and the
/// steer it took. Assists off, so nothing caps the steer.
pub fn tyre_limit(kmh: f32) -> (f32, f32, f32, f32, bool) {
    let mut world = pad();
    let (body, mut vehicle) = car::spawn(
        &mut world,
        Pose::new(vec3(0.0, 0.03, -3500.0), Quat::IDENTITY),
    );
    vehicle.assists = AssistSettings {
        steering: 0.0,
        ..AssistSettings::FULL
    };
    let mut driver = KeyboardDriver::new();
    let target = kmh / 3.6;
    let (mut t, mut from) = (0.0f32, None);
    let mut window: Vec<f32> = Vec::new();
    let mut best = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
    let mut spun = false;
    while t < 150.0 {
        let v = vehicle.speed_forward;
        let steer = from.map_or(0.0, |f: f32| ((t - f) / 100.0).min(0.6));
        world.reset_forces();
        vehicle.input = driver.update(
            DriverControls {
                accelerator: ((target - v) * 0.5 + 0.3).clamp(0.0, 1.0),
                brake: 0.0,
                handbrake: 0.0,
                steer,
            },
            &vehicle,
            DT,
        );
        vehicle.simulate(&mut world, DT);
        world.step();
        t += DT;
        if from.is_none() {
            if (v - target).abs() < 0.5 && t > 3.0 {
                from = Some(t);
            }
            continue;
        }
        if vehicle.slide_angle() > 12.0 {
            spun = true;
            break;
        }
        window.push(v * world.bodies[body].angvel().y / 9.81);
        if window.len() > 50 {
            window.remove(0);
            let g = window.iter().sum::<f32>() / 50.0;
            let spread = window.iter().fold(0.0f32, |m, x| m.max((x - g).abs()));
            if g > best.0 && (v - target).abs() < 1.5 && spread < 0.03 {
                let w: Vec<&pe_car_controller::wheel::Wheel> = vehicle.wheels().collect();
                let used = |a: usize| {
                    (w[a].lateral_grip.abs() / w[a].lateral_peak_grip.max(1e-3)
                        + w[a + 1].lateral_grip.abs() / w[a + 1].lateral_peak_grip.max(1e-3))
                        * 0.5
                };
                best = (g, steer, used(0), used(2));
            }
        }
    }
    (best.0, best.1, best.2, best.3, spun)
}

/// Throttle-on exit: steady in a full-steer turn at `kmh` with part throttle,
/// then the accelerator floored for 2 s. Returns (gear, radius before, radius
/// after, highest body slip angle, deg).
fn power_exit(kmh: f32) -> (i32, f32, f32, f32) {
    let mut world = pad();
    let (body, mut vehicle) = car::spawn(
        &mut world,
        Pose::new(vec3(0.0, 0.03, -3500.0), Quat::IDENTITY),
    );
    let mut driver = KeyboardDriver::new();
    let target = kmh / 3.6;
    let mut t = 0.0f32;
    let mut phase_at = None;
    let (mut r0, mut gear, mut worst_slide) = (0.0, 0, 0.0f32);
    loop {
        let v = vehicle.speed_forward;
        let since = phase_at.map(|p| t - p);
        let (steer, accelerator) = match since {
            None => (0.0, ((target - v) * 0.5 + 0.3).clamp(0.0, 1.0)),
            Some(s) if s < 4.0 => (1.0, ((target - v) * 0.5 + 0.3).clamp(0.0, 1.0)),
            Some(_) => (1.0, 1.0),
        };
        world.reset_forces();
        vehicle.input = driver.update(
            DriverControls {
                accelerator,
                brake: 0.0,
                handbrake: 0.0,
                steer,
            },
            &vehicle,
            DT,
        );
        vehicle.simulate(&mut world, DT);
        world.step();
        t += DT;
        let yaw = world.bodies[body].angvel().y.abs().max(1e-3);
        match since {
            None => {
                if (v - target).abs() < 0.5 && t > 3.0 {
                    phase_at = Some(t);
                }
            }
            Some(s) if s < 4.0 => {
                r0 = v / yaw;
                gear = vehicle.gear();
            }
            Some(s) => {
                worst_slide = worst_slide.max(vehicle.slide_angle());
                if s > 6.0 {
                    return (gear, r0, v / yaw, worst_slide);
                }
            }
        }
        assert!(t < 120.0);
    }
}

/// A full steer key held for `hold` s at `kmh`, then let go (a lane change on
/// the keyboard). Returns the highest body slip angle, deg, over the next 4 s.
fn steer_tap(kmh: f32, hold: f32) -> f32 {
    let mut world = pad();
    let (_, mut vehicle) = car::spawn(
        &mut world,
        Pose::new(vec3(0.0, 0.03, -3500.0), Quat::IDENTITY),
    );
    let mut driver = KeyboardDriver::new();
    let target = kmh / 3.6;
    let (mut t, mut from, mut worst) = (0.0f32, None, 0.0f32);
    while t < 150.0 {
        let v = vehicle.speed_forward;
        let since = from.map(|f: f32| t - f);
        let steer = match since {
            Some(s) if s < hold => 1.0,
            _ => 0.0,
        };
        world.reset_forces();
        vehicle.input = driver.update(
            DriverControls {
                accelerator: if since.is_some() {
                    1.0
                } else {
                    ((target - v) * 0.5 + 0.3).clamp(0.0, 1.0)
                },
                brake: 0.0,
                handbrake: 0.0,
                steer,
            },
            &vehicle,
            DT,
        );
        vehicle.simulate(&mut world, DT);
        world.step();
        t += DT;
        match since {
            None => {
                if (v - target).abs() < 0.5 && t > 3.0 {
                    from = Some(t);
                }
            }
            Some(s) => {
                worst = worst.max(vehicle.slide_angle());
                if s > hold + 4.0 {
                    break;
                }
            }
        }
    }
    worst
}

/// The handling survey: full steer key through the player's path at fixed
/// speeds, with the assists on and off, and throttle-on corner exits.
#[test]
#[ignore]
fn handling_survey() {
    println!("km/h assists |    g  radius m | slip F/R deg | grip used F/R | steer | turn-in s | slide | spun");
    for assists in [AssistSettings::FULL, AssistSettings::OFF] {
        for kmh in [60.0f32, 100.0, 140.0, 180.0, 220.0] {
            let c = full_steer(kmh, assists);
            println!(
                "{:4.0} {:7} | {:4.2} {:8.1} | {:5.1} {:5.1} | {:5.2} {:5.2} | {:5.2} | {:9.2} | {:5.1} | {}",
                c.kmh,
                if assists.steering > 0.0 { "game" } else { "OFF" },
                c.g,
                c.radius,
                c.slip_front,
                c.slip_rear,
                c.use_front,
                c.use_rear,
                c.steer,
                c.turn_in,
                c.slide,
                c.spun
            );
        }
    }
    for kmh in [60.0f32, 100.0, 140.0, 180.0, 220.0] {
        let (g, steer, front, rear, spun) = tyre_limit(kmh);
        println!(
            "{kmh} km/h: the car's limit, steering assist off, steer eased in: {g:.2} g at steer {steer:.3}, grip used F/R {front:.2}/{rear:.2}, past it the car {}",
            if spun { "spins (oversteer)" } else { "runs wide (understeer)" }
        );
    }
    for kmh in [150.0f32, 220.0, 260.0] {
        for hold in [0.3f32, 1.0] {
            println!(
                "steer key tapped for {hold} s at {kmh} km/h, full throttle: body slip up to {:.1} deg",
                steer_tap(kmh, hold)
            );
        }
    }
    for kmh in [60.0f32, 100.0, 140.0] {
        let (gear, before, after, slide) = power_exit(kmh);
        println!(
            "power exit from {kmh} km/h in gear {gear}: radius {before:.1} m -> {after:.1} m, body slip up to {slide:.1} deg"
        );
    }
}

/// The balance guard: the full steer key through the player's path takes the
/// car to at least 90 % of what its tyres hold (measured with the steering
/// assist off and the steer eased in), with the front reaching its grip before
/// the rear (mild understeer), and without a spin.
#[test]
fn full_steer_reaches_the_grip_limit() {
    for kmh in [100.0f32, 160.0] {
        let c = full_steer(kmh, car::ASSISTS);
        let (limit, _, _, _, _) = tyre_limit(kmh);
        println!(
            "{kmh} km/h: full steer key {:.2} g, the car's limit {limit:.2} g ({:.0} %); grip used F/R {:.2}/{:.2}; turn-in {:.2} s; slide {:.1}°",
            c.g,
            100.0 * c.g / limit,
            c.use_front,
            c.use_rear,
            c.turn_in,
            c.slide
        );
        assert!(limit > 1.0, "{kmh} km/h: the tyres hold only {limit:.2} g");
        assert!(c.g >= 0.9 * limit, "{kmh} km/h: {:.2} g of {limit:.2}", c.g);
        assert!(!c.spun && c.slide < 8.0, "{kmh} km/h: slid {:.1}°", c.slide);
        assert!(
            c.use_front > c.use_rear,
            "{kmh} km/h: the rear lets go first"
        );
        assert!(c.turn_in < 0.5, "{kmh} km/h: turn-in {:.2} s", c.turn_in);
    }
}
