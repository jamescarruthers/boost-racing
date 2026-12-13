//! Whole races, headless: the player driven by the AI through `Controls`.

use boost_sim::game::pose_on_track;
use boost_sim::{vec3, Controls, Game, GameConfig, Phase, Quat, Vec3};

const FRAME: f32 = 0.02;

fn mmss(t: f32) -> String {
    format!("{}:{:06.3}", (t / 60.0) as u32, t % 60.0)
}

#[test]
fn full_race_with_the_player_on_autopilot() {
    let mut game = Game::new(GameConfig::default());
    let (lo, hi) = game.track_bounds();
    let cars = game.cars().len();
    assert_eq!(cars, 6);
    assert_eq!(game.hud().phase, Phase::Countdown);
    assert!(game.hud().countdown > 3.9);
    // The player starts at the back of the grid.
    assert_eq!(game.cars()[0].position, cars as u32);

    let mut time = 0.0;
    let mut player_done_at = None;
    let mut positions_seen = Vec::new();
    let mut stuck = 0.0;
    loop {
        let controls = game.autopilot();
        game.update(FRAME, controls);
        time += FRAME;
        let hud = game.hud();
        // Like a human player: press "recover" when stuck against something.
        stuck = if hud.phase == Phase::Racing && hud.speed_kmh < 3.0 {
            stuck + FRAME
        } else {
            0.0
        };
        if stuck > 3.0 {
            game.recover();
            stuck = 0.0;
        }
        for v in game.cars() {
            let finite = [
                v.body.position.x,
                v.body.position.y,
                v.body.position.z,
                v.body.rotation.w,
                v.speed_kmh,
            ]
            .iter()
            .chain(
                v.wheels
                    .iter()
                    .flat_map(|w| [w.position.x, w.position.y, w.position.z])
                    .collect::<Vec<_>>()
                    .iter(),
            )
            .all(|x| x.is_finite());
            assert!(finite, "NaN in a car view at {time} s");
            assert!(
                v.body.position.y > lo[1] - 5.0 && v.body.position.y < hi[1] + 10.0,
                "car left the world: {:?}",
                v.body.position
            );
            assert!(
                v.body.position.x > lo[0]
                    && v.body.position.x < hi[0]
                    && v.body.position.z > lo[2]
                    && v.body.position.z < hi[2]
            );
        }
        assert!(hud.speed_kmh.is_finite() && hud.rpm.is_finite());
        if (time / FRAME).round() as i32 % 500 == 0 {
            positions_seen.push(hud.position);
        }
        if hud.phase == Phase::Finished && player_done_at.is_none() {
            player_done_at = Some(time);
            assert!(hud.finished_position.is_some());
        }
        let all_done = (0..cars).all(|i| game.completed_laps(i) >= 3);
        if all_done {
            break;
        }
        if let Some(t) = player_done_at {
            assert!(
                time - t < 150.0,
                "AI cars did not finish within 150 s of the player"
            );
        }
        assert!(
            time < 1500.0,
            "race did not finish; phase {:?}, laps {:?}",
            hud.phase,
            (0..cars)
                .map(|i| game.completed_laps(i))
                .collect::<Vec<_>>()
        );
    }
    let hud = game.hud();
    println!(
        "player finished in position {:?} after {}",
        hud.finished_position,
        mmss(player_done_at.unwrap() - 4.0)
    );
    println!("player position over the race (every 10 s): {positions_seen:?}");
    for (place, &i) in game.finish_order().iter().enumerate() {
        let laps: Vec<String> = game.lap_times(i).iter().map(|t| mmss(*t)).collect();
        println!(
            "{}. car {i}{}: laps {:?}, recovered {} times",
            place + 1,
            if i == 0 { " (player)" } else { "" },
            laps,
            game.recoveries(i)
        );
    }
    assert_eq!(game.finish_order().len(), cars);
    assert_eq!(hud.phase, Phase::Finished);
    assert_eq!(
        hud.best_lap,
        game.lap_times(0).iter().copied().reduce(f32::min)
    );
}

fn backwards(pose: boost_sim::Pose) -> boost_sim::Pose {
    boost_sim::Pose::new(
        pose.position,
        pose.rotation * Quat::axis_angle(Vec3::UP, 180.0),
    )
}

fn run(game: &mut Game, seconds: f32, controls: impl Fn(&Game) -> Controls) {
    let mut t = 0.0;
    while t < seconds {
        let c = controls(game);
        game.update(FRAME, c);
        t += FRAME;
    }
}

#[test]
fn lap_counting_ignores_wrong_way_crossings_and_recover_works() {
    let mut game = Game::new(GameConfig {
        opponents: 0,
        laps: 2,
    });
    let length = game.track().length;
    let throttle = |_: &Game| Controls {
        accelerator: 1.0,
        ..Default::default()
    };
    run(&mut game, 4.2, |_| Controls::default());
    assert_eq!(game.hud().phase, Phase::Racing);

    // Over the line the right way: lap 1 begins, nothing completed.
    while game.location(0).distance > length * 0.5 || game.location(0).distance < 40.0 {
        let c = game.autopilot();
        game.update(FRAME, c);
    }
    assert_eq!(game.completed_laps(0), 0);
    assert_eq!(game.hud().lap, 1);

    // Facing the wrong way just past the line, and drive backwards over it.
    let pose = backwards(pose_on_track(game.track(), 20.0, 0.0, 0.03));
    game.place_car(0, pose);
    let mut wrong_way_seen = false;
    let mut t = 0.0;
    while !(game.location(0).distance > length - 60.0 && game.location(0).distance < length - 30.0)
    {
        game.update(FRAME, throttle(&game));
        wrong_way_seen |= game.hud().wrong_way;
        t += FRAME;
        assert!(
            t < 30.0,
            "did not get back over the line: {:?}",
            game.location(0)
        );
    }
    assert!(wrong_way_seen, "wrong way not flagged");
    assert_eq!(
        game.completed_laps(0),
        0,
        "a wrong-way crossing counted a lap"
    );

    // Turn round (place it facing the right way where it is) and cross the line forwards again.
    let here = game.location(0).distance;
    game.place_car(0, pose_on_track(game.track(), here, 0.0, 0.03));
    run(&mut game, 6.0, throttle);
    assert!(game.location(0).distance > 30.0 && game.location(0).distance < 400.0);
    assert_eq!(
        game.completed_laps(0),
        0,
        "re-crossing after going backwards counted a lap"
    );

    // A short cut: jump from early in the lap to just before the line, then cross it.
    game.place_car(0, pose_on_track(game.track(), length - 25.0, 0.0, 0.03));
    run(&mut game, 3.0, throttle);
    assert!(game.location(0).distance < 200.0);
    assert_eq!(game.completed_laps(0), 0, "a cut lap counted");

    // An honest lap counts.
    let mut t = 0.0;
    while game.completed_laps(0) < 1 {
        let c = game.autopilot();
        game.update(FRAME, c);
        t += FRAME;
        assert!(
            t < 400.0,
            "honest lap not counted; at {:?}",
            game.location(0)
        );
    }
    assert_eq!(game.hud().lap, 2);
    assert!(game.hud().last_lap.is_some());

    // Recover: from the grass, turned sideways and moving, back onto the road facing forwards, at rest.
    let off = pose_on_track(game.track(), 1500.0, 13.0, 0.5);
    game.place_car(
        0,
        boost_sim::Pose::new(
            off.position,
            off.rotation * Quat::axis_angle(Vec3::UP, 110.0),
        ),
    );
    game.set_car_velocity(0, vec3(5.0, 0.0, 3.0));
    run(&mut game, 0.5, |_| Controls::default());
    game.recover();
    let location = game.location(0);
    let pose = game.body_pose(0);
    let tangent = game.track().sample(location.distance).forward;
    let facing = pose.rotation.rotate(Vec3::FORWARD);
    println!(
        "recovered to {:.1} m, lateral {:.2} m, facing {:.4}",
        location.distance,
        location.lateral,
        facing.dot(tangent)
    );
    assert!((location.distance - 1500.0).abs() < 20.0);
    assert!(location.lateral.abs() < 0.1);
    assert!(facing.dot(tangent) > 0.99);
    assert!(game.cars()[0].speed_kmh < 0.5);
    run(&mut game, 2.0, |_| Controls::default());
    assert!(game.vehicle(0).wheels().all(|w| w.is_grounded));
    assert!(
        game.cars()[0].speed_kmh < 1.0,
        "creeps after recover: {}",
        game.cars()[0].speed_kmh
    );
    assert!((game.body_pose(0).position.y - game.location(0).height).abs() < 0.05);
    assert_eq!(game.completed_laps(0), 1);

    // Restart: back on the grid, in the countdown.
    game.restart();
    assert_eq!(game.hud().phase, Phase::Countdown);
    assert_eq!(game.completed_laps(0), 0);
    assert!(game.location(0).distance > length - 40.0);
}

#[test]
fn barriers_hold_a_car_that_hits_them_at_speed() {
    let mut game = Game::new(GameConfig {
        opponents: 0,
        laps: 1,
    });
    run(&mut game, 4.2, |_| Controls::default());
    for (distance, angle, speed) in [
        (150.0, 25.0, 60.0),
        (700.0, -40.0, 75.0),
        (2050.0, 60.0, 50.0),
        (3300.0, -25.0, 85.0),
        // The widened right side at the hairpin exit.
        (2800.0, 50.0, 45.0),
    ] {
        let start = pose_on_track(game.track(), distance, 0.0, 0.03);
        let pose = boost_sim::Pose::new(
            start.position,
            start.rotation * Quat::axis_angle(Vec3::UP, angle),
        );
        game.place_car(0, pose);
        game.set_car_velocity(0, pose.rotation.rotate(Vec3::FORWARD) * speed);
        let mut widest = 0.0f32;
        let mut barrier = f32::MAX;
        for _ in 0..200 {
            game.update(
                FRAME,
                Controls {
                    accelerator: 1.0,
                    ..Default::default()
                },
            );
            let l = game.location(0);
            let side = if l.lateral < 0.0 { 0 } else { 1 };
            let face = game.track().barrier[l.index][side].unwrap_or(f32::MAX);
            // Track the deepest the car got relative to the barrier face where it was.
            if l.lateral.abs() - face > widest - barrier || barrier == f32::MAX {
                widest = l.lateral.abs();
                barrier = face;
            }
            assert!(game.body_pose(0).position.y.is_finite());
        }
        println!("hit at {distance} m, {angle}°, {speed} m/s: widest {widest:.2} m (barrier face there at {barrier:.2} m)");
        assert!(widest < barrier, "went through the barrier: {widest} m");
    }
}
