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
