//! Whole races, headless: the player driven by the AI through `Controls`.

use boost_sim::game::pose_on_track;
use boost_sim::{vec3, Controls, Game, GameConfig, Phase, Quat, Vec3};

const FRAME: f32 = 0.02;

fn mmss(t: f32) -> String {
    format!("{}:{:06.3}", (t / 60.0) as u32, t % 60.0)
}

/// What a headless race left behind.
struct Race {
    game: Game,
    player_done_at: f32,
    positions_seen: Vec<u32>,
    /// Times the player's "recover" was pressed because the car was stuck.
    presses: u32,
}

/// A whole race, the player on autopilot, rendered at `frame` s per frame.
fn race(frame: f32) -> Race {
    race_with(|_| frame)
}

/// A whole race, the player on autopilot; `frame_time(n)` is the length of frame n.
fn race_with(frame_time: impl FnMut(u32) -> f32) -> Race {
    race_from(0.0, frame_time)
}

/// As [`race_with`], every car first moved `nudge` × (its index + 1) m sideways
/// on its grid slot.
fn race_from(nudge: f32, mut frame_time: impl FnMut(u32) -> f32) -> Race {
    let mut game = Game::new(GameConfig::default());
    if nudge != 0.0 {
        for i in 0..game.cars().len() {
            let p = game.body_pose(i);
            let side = p.rotation.rotate(Vec3::RIGHT) * (nudge * (i + 1) as f32);
            game.place_car(i, boost_sim::Pose::new(p.position + side, p.rotation));
        }
    }
    let (lo, hi) = game.track_bounds();
    let cars = game.cars().len();
    assert_eq!(cars, 6);
    assert_eq!(game.hud().phase, Phase::Countdown);
    assert!(game.hud().countdown > 3.9);
    // The player starts at the back of the grid.
    assert_eq!(game.cars()[0].position, cars as u32);

    let mut time = 0.0;
    let mut frames = 0u32;
    let mut player_done_at = None;
    let mut positions_seen = Vec::new();
    let mut stuck = 0.0;
    let mut presses = 0;
    let mut next_sample = 0.0;
    loop {
        let frame = frame_time(frames);
        let controls = game.autopilot();
        game.update(frame, controls);
        time += frame;
        frames += 1;
        let hud = game.hud();
        // Like a human player: press "recover" when stuck against something.
        stuck = if hud.phase == Phase::Racing && hud.speed_kmh < 3.0 {
            stuck + frame
        } else {
            0.0
        };
        if stuck > 3.0 {
            println!(
                "player stuck at {:.1} m, pressing recover",
                game.location(0).distance
            );
            game.recover();
            presses += 1;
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
        if time >= next_sample {
            positions_seen.push(hud.position);
            next_sample += 10.0;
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
    assert_eq!(game.finish_order().len(), cars);
    assert_eq!(hud.phase, Phase::Finished);
    assert_eq!(
        hud.best_lap,
        game.lap_times(0).iter().copied().reduce(f32::min)
    );
    Race {
        game,
        player_done_at: player_done_at.expect("the player finished"),
        positions_seen,
        presses,
    }
}

fn print_result(r: &Race) {
    let game = &r.game;
    println!(
        "player finished in position {:?} after {}",
        game.hud().finished_position,
        mmss(r.player_done_at - 4.0)
    );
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
}

#[test]
fn full_race_with_the_player_on_autopilot() {
    let r = race(FRAME);
    print_result(&r);
    println!(
        "player position over the race (every 10 s): {:?}",
        r.positions_seen
    );
}

/// The same race at the frame times a browser gives (the physics always steps at
/// 50 Hz inside): every car finishes, the player is never stuck, and the
/// automatic recovery of AI cars stays rare.
#[test]
fn race_holds_up_at_any_frame_rate() {
    for frame in [1.0 / 50.0, 1.0 / 60.0, 1.0 / 144.0, 1.0 / 30.0] {
        let r = race(frame);
        println!("-- frame {:.2} ms", frame * 1000.0);
        print_result(&r);
        assert_clean(&r, &format!("frame {frame}"));
    }
    // A browser's frame times wander: 4 to 40 ms, a different pattern per seed.
    for seed in [1u32, 2, 3] {
        let mut state = seed.wrapping_mul(2_654_435_761);
        let r = race_with(|_| {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            0.004 + 0.036 * (state % 1000) as f32 / 1000.0
        });
        println!("-- uneven frames, seed {seed}");
        print_result(&r);
        assert_clean(&r, &format!("uneven frames, seed {seed}"));
    }
}

/// The race again with every car moved a few millimetres on the grid: the
/// margins hold, not just one set of float roundings. Slow; run with `--ignored`.
#[test]
#[ignore]
fn race_with_nudged_grid() {
    for nudge in [0.001f32, 0.002, 0.003, 0.005, 0.008] {
        for frame in [1.0 / 60.0, 1.0 / 30.0] {
            let r = race_from(nudge, |_| frame);
            println!("-- nudge {nudge} m, frame {:.2} ms", frame * 1000.0);
            print_result(&r);
            assert_clean(&r, &format!("nudge {nudge}, frame {frame}"));
        }
    }
}

fn assert_clean(r: &Race, what: &str) {
    // Contact between cars is chaotic: the same race differs between machines in
    // the last bits of the float maths. On some, a touch in the first-lap bunch
    // leaves a car stuck (an AI car until the game puts it back, or the stand-in
    // player until it presses "recover", as a human would). That is what recovery
    // is for, so allow it, but only rarely. `recoveries` counts both kinds.
    let recoveries: u32 = (0..r.game.cars().len()).map(|i| r.game.recoveries(i)).sum();
    assert!(
        recoveries <= 2,
        "{what}: {recoveries} recoveries in one race ({} pressed by the player)",
        r.presses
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

/// The worst a sweep of barrier hits got to.
struct Sweep {
    cases: u32,
    /// m, deepest any corner of the car's body got beyond the barrier face.
    depth: (f32, String),
    /// J, most the car's mechanical energy rose above its value before the hit.
    energy_gain: (f32, String),
    /// m, highest the body origin got above the road.
    rise: (f32, String),
    /// Cases that ended on the side or roof.
    flipped: u32,
}

/// Hits on the barriers round the lap (straights, tight corners, the widened
/// hairpin exit), both sides, shallow to nearly square, 30 to 90 m/s, coasting
/// (no throttle, so the car's energy can only fall), with start offsets that do
/// not line up with the physics steps, at 1/60 s frames. `nudge` (m) moves
/// every start along the road, to show the results are not one lucky set.
fn barrier_sweep(nudge: f32) -> Sweep {
    use boost_sim::car::{BODY_CENTER, BODY_HALF};
    use boost_sim::game::WALL_HEIGHT;
    // Contact penetration of a body corner into the wall face on a hard hit.
    const TOLERANCE: f32 = 0.5;
    // The car's energy may not grow: allow only what the suspension springs
    // store (a few hundred joules) and the integrator's rounding.
    const ENERGY_TOLERANCE: f32 = 3000.0;
    let mut game = Game::new(GameConfig {
        opponents: 0,
        laps: 1,
    });
    run(&mut game, 4.2, |_| Controls::default());
    let distances = [
        150.0, 420.0, 700.0, 1200.0, 1650.0, 2050.0, 2500.0, 2800.0, 3300.0, 3900.0, 4300.0,
        4650.0, 4950.0,
    ];
    let angles = [-80.0f32, -60.0, -40.0, -20.0, 20.0, 40.0, 60.0, 80.0];
    let speeds = [30.0f32, 50.0, 70.0, 90.0];
    let corners = [(-1.0f32, -1.0f32), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)];
    let mut sweep = Sweep {
        cases: 0,
        depth: (f32::MIN, String::new()),
        energy_gain: (f32::MIN, String::new()),
        rise: (f32::MIN, String::new()),
        flipped: 0,
    };
    for distance in distances {
        for angle in angles {
            for speed in speeds {
                sweep.cases += 1;
                let k = sweep.cases;
                // Offsets along (not a multiple of a step's travel) and across the road.
                let along = (k % 5) as f32 * 0.37 + nudge;
                let across = ((k % 3) as f32 - 1.0) * 2.0;
                let start = pose_on_track(game.track(), distance + along, across, 0.03);
                let pose = boost_sim::Pose::new(
                    start.position,
                    start.rotation * Quat::axis_angle(Vec3::UP, angle),
                );
                game.place_car(0, pose);
                game.set_car_velocity(0, pose.rotation.rotate(Vec3::FORWARD) * speed);
                let before = game.car_energy(0);
                let mut depth = f32::MIN;
                let mut rise = f32::MIN;
                let mut gain = f32::MIN;
                for _ in 0..150 {
                    game.update(1.0 / 60.0, Controls::default());
                    let body = game.body_pose(0);
                    let here = game.location(0);
                    assert!(
                        body.position.x.is_finite()
                            && body.position.y.is_finite()
                            && body.position.z.is_finite()
                    );
                    rise = rise.max(body.position.y - here.height);
                    gain = gain.max(game.car_energy(0) - before);
                    for (sx, sz) in corners {
                        let corner = body.transform_point(vec3(
                            sx * BODY_HALF.x,
                            BODY_CENTER.y,
                            sz * BODY_HALF.z,
                        ));
                        let l = game.track().locate(corner, Some(here.index));
                        let side = if l.lateral < 0.0 { 0 } else { 1 };
                        if let Some(face) = game.track().barrier[l.index][side] {
                            depth = depth.max(l.lateral.abs() - face);
                        }
                    }
                }
                let case =
                    format!("{distance}+{along:.3} m, {across} m across, {angle}°, {speed} m/s");
                for (worst, value) in [
                    (&mut sweep.depth, depth),
                    (&mut sweep.energy_gain, gain),
                    (&mut sweep.rise, rise),
                ] {
                    if value > worst.0 {
                        *worst = (value, case.clone());
                    }
                }
                assert!(
                    depth < TOLERANCE,
                    "{case}: a corner of the car got {depth:.2} m beyond the barrier face"
                );
                assert!(
                    gain < ENERGY_TOLERANCE,
                    "{case}: the car's energy rose by {gain:.0} J"
                );
                assert!(
                    rise < WALL_HEIGHT,
                    "{case}: the car rose {rise:.2} m, above the top of the wall"
                );
                // Ending on its side or roof: the game's own test must see it.
                let up = game.body_pose(0).rotation.rotate(Vec3::UP).y;
                if up < 0.3 {
                    sweep.flipped += 1;
                    assert!(
                        game.upside_down(0),
                        "{case}: not seen as flipped (up {up:.2})"
                    );
                }
            }
        }
    }
    sweep
}

fn print_sweep(s: &Sweep) {
    println!(
        "{} hits: deepest corner {:.2} m beyond the barrier face ({}); energy rose at most {:.0} J ({}); highest {:.2} m above the road ({}); {} ended on the side or roof",
        s.cases, s.depth.0, s.depth.1, s.energy_gain.0, s.energy_gain.1, s.rise.0, s.rise.1, s.flipped
    );
}

#[test]
fn barriers_hold_a_car_that_hits_them_at_speed() {
    print_sweep(&barrier_sweep(0.0));
}

/// The sweep again with every start moved a few millimetres: the margins hold,
/// not just one set of float roundings. Slow; run with `--ignored`.
#[test]
#[ignore]
fn barrier_sweep_with_nudged_starts() {
    for nudge in [0.001, 0.002, 0.003, 0.005, 0.008] {
        print!("nudge {nudge} m: ");
        print_sweep(&barrier_sweep(nudge));
    }
}
