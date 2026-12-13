//! An AI-driven car alone on the track: it must complete laps, stay on the
//! road, and lap in a believable time.

use boost_sim::ai::Ai;
use boost_sim::car;
use boost_sim::game::{pose_on_track, track_world, LapState};
use boost_sim::track::{Track, HALF_WIDTH, KERB_WIDTH};
use pe_car_controller::prelude::*;

const DT: f32 = 0.02;

/// Drives one lap from a standing start just behind the line, then a flying
/// lap. Returns (standing lap, flying lap, widest |lateral| of the body origin).
fn drive(track: &Track, pace: f32) -> (f32, f32, f32) {
    let mut world = track_world(track, DT);
    let pose = pose_on_track(track, -5.0, 0.0, 0.03);
    let (body, mut vehicle) = car::spawn(&mut world, pose);
    let ai = Ai::new(track, pace, 0.0);
    let mut location = track.locate(pose.position, None);
    let mut lap = LapState::new(location.distance, track.length);
    let mut time = 0.0;
    let mut laps = Vec::new();
    let mut last = 0.0;
    let mut widest = 0.0f32;
    while laps.len() < 2 {
        assert!(
            time < 600.0,
            "no lap after {time} s; at {} m, lateral {}",
            location.distance,
            location.lateral
        );
        let current = world.pose(body);
        let velocity = boost_sim::physics::from_rp(world.bodies[body].linvel());
        let wish = ai.wish(
            track,
            &location,
            current,
            velocity,
            &[],
            vehicle.settings().min_turn_radius(),
        );
        world.reset_forces();
        vehicle.input = VehicleInput {
            throttle: wish.throttle,
            brake: wish.brake,
            steer: wish.steer,
            ..Default::default()
        };
        vehicle.simulate(&mut world, DT);
        world.step();
        time += DT;
        let pose = world.pose(body);
        assert!(pose.position.y.is_finite());
        location = track.locate(pose.position, Some(location.index));
        widest = widest.max(location.lateral.abs());
        let side = if location.lateral < 0.0 { 0 } else { 1 };
        assert!(
            location.lateral.abs() < track.verge[location.index][side],
            "left the verge at {} m: lateral {}",
            location.distance,
            location.lateral
        );
        assert!(
            pose.rotation.rotate(Vec3::UP).y > 0.8,
            "rolled over at {} m",
            location.distance
        );
        if lap.advance(location.distance, track.length) {
            laps.push(time - last);
            last = time;
        }
    }
    (laps[0], laps[1], widest)
}

fn mmss(t: f32) -> String {
    format!("{}:{:06.3}", (t / 60.0) as u32, t % 60.0)
}

#[test]
fn ai_car_alone_laps_on_the_road_in_a_believable_time() {
    let track = Track::silverstone();
    for pace in [1.0, 0.88] {
        let plan: f32 = Ai::new(&track, pace, 0.0)
            .speed
            .iter()
            .map(|v| track.spacing / v)
            .sum();
        println!("pace {pace}: the speed plan alone gives {}", mmss(plan));
        let (standing, flying, widest) = drive(&track, pace);
        println!(
            "pace {pace}: standing lap {}, flying lap {}, widest {widest:.2} m from the centreline (road edge {HALF_WIDTH}, kerb to {})",
            mmss(standing),
            mmss(flying),
            HALF_WIDTH + KERB_WIDTH
        );
        assert!(flying > 115.0 && flying < 160.0, "flying lap {flying} s");
        assert!(
            widest < HALF_WIDTH + KERB_WIDTH + 1.5,
            "ran wide: {widest} m"
        );
    }
}
