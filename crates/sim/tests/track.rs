//! Track sanity: closed, clockwise, the right length, no overlaps, and the
//! ground under the centreline where the centreline says.

use boost_sim::game::track_world;
use boost_sim::track::{Track, HALF_WIDTH, SIDES};
use boost_sim::{vec3, Game, GameConfig};

#[test]
fn track_is_closed_clockwise_and_the_right_length() {
    let track = Track::silverstone();
    let n = track.count();
    println!(
        "lap length {:.1} m, {} points at {:.3} m",
        track.length, n, track.spacing
    );
    assert!(
        track.length > 4900.0 && track.length < 5200.0,
        "length {}",
        track.length
    );

    // Closed: the last point is one spacing from the first.
    let gap = (track.points[n - 1].position - track.points[0].position).length();
    assert!(gap < track.spacing * 1.2, "gap {gap}");

    // Clockwise seen from above (x right, z forward): turning right adds up to +360°.
    let total: f32 = track
        .points
        .iter()
        .map(|p| p.curvature * track.spacing)
        .sum();
    println!("total turning {:.1}°", total.to_degrees());
    assert!(
        (total.to_degrees() - 360.0).abs() < 5.0,
        "total turning {}",
        total.to_degrees()
    );
    let xz: Vec<[f64; 2]> = track
        .points
        .iter()
        .map(|p| [p.position.x as f64, p.position.z as f64])
        .collect();
    assert!(boost_sim::track::signed_area_xz(&xz) < 0.0);

    // Smooth: no kinks; tightest radius about 22 m.
    let tightest = track
        .points
        .iter()
        .map(|p| p.curvature.abs())
        .fold(0.0, f32::max);
    println!("tightest radius {:.1} m", 1.0 / tightest);
    assert!(1.0 / tightest > 15.0 && 1.0 / tightest < 35.0);
    for i in 0..n {
        let a = track.points[i].forward;
        let b = track.points[(i + 1) % n].forward;
        let angle = a.dot(b).clamp(-1.0, 1.0).acos().to_degrees();
        assert!(angle < 8.0, "kink of {angle}° at {i}");
    }
    let (lo, hi) = track
        .points
        .iter()
        .fold((f32::MAX, f32::MIN), |(lo, hi), p| {
            (lo.min(p.position.y), hi.max(p.position.y))
        });
    println!("height range {:.2} m", hi - lo);
    for i in 0..n {
        let dy = (track.points[(i + 1) % n].position.y - track.points[i].position.y).abs();
        assert!(dy < 0.2, "step of {dy} m at {i}");
    }
    // Centred near the origin.
    let c = track
        .points
        .iter()
        .fold(vec3(0.0, 0.0, 0.0), |c, p| c + p.position)
        * (1.0 / n as f32);
    assert!(c.x.abs() < 300.0 && c.z.abs() < 300.0, "centre {c:?}");
}

#[test]
fn barriers_and_verges_keep_clear_of_every_stretch() {
    let track = Track::silverstone();
    let n = track.count();
    let mut closest = f32::MAX;
    let mut barrier_points = 0;
    for i in 0..n {
        for s in 0..2 {
            if let Some(b) = track.barrier_point(i, s) {
                barrier_points += 1;
                let d = track.distance_to_centreline(b);
                closest = closest.min(d);
                assert!(
                    d >= HALF_WIDTH + 2.0,
                    "barrier point {i}/{s} only {d} m from the centreline"
                );
            }
        }
    }
    println!("{barrier_points} barrier points, nearest {closest:.2} m from any centreline");
    assert!(barrier_points > n, "too few barriers: {barrier_points}");
    // Verge edges: nearer their own stretch than any other (no grass on another road).
    for i in (0..n).step_by(3) {
        for (s, side) in SIDES.iter().enumerate() {
            let p = track.points[i];
            let edge = p.position + p.right * (side * track.verge[i][s]);
            let d = track.distance_to_centreline(edge);
            assert!(
                d >= HALF_WIDTH + 2.0 && d > track.verge[i][s] - 1.5,
                "verge {i}/{s}: {d} m from a centreline, offset {}",
                track.verge[i][s]
            );
        }
    }
}

#[test]
fn ground_lies_under_every_centreline_point() {
    let track = Track::silverstone();
    let world = track_world(&track, 0.02);
    let mut worst = 0.0f32;
    // Every centreline sample, and across the road between samples (a ray
    // exactly on a shared triangle edge can slip between the two triangles).
    let mut probes = Vec::new();
    for p in &track.points {
        probes.push((p.position, p.right, 0.0));
        let mid = track.sample(p.distance + track.spacing * 0.5);
        for lateral in [-6.5, -3.0, 3.0, 6.5] {
            probes.push((mid.position, mid.right, lateral));
        }
    }
    for (centre, right, lateral) in probes {
        let at = centre + right * lateral;
        let (distance, normal, surface) = world
            .cast_fixed(at + vec3(0.0, 50.0, 0.0), vec3(0.0, -1.0, 0.0), 100.0)
            .expect("no ground under the road");
        let height = at.y + 50.0 - distance;
        worst = worst.max((height - at.y).abs());
        assert!(
            (height - at.y).abs() < 0.03,
            "ground at {} m, road at {} m (lateral {lateral})",
            height,
            at.y
        );
        assert!(normal.y > 0.95);
        assert_eq!(surface, pe_car_controller::prelude::Surface::DRY_ASPHALT);
    }
    println!("worst ground height error {worst:.4} m");
}

#[test]
fn scenery_meshes_are_sound() {
    let game = Game::new(GameConfig::default());
    let meshes = game.scenery();
    assert_eq!(meshes.len(), 6);
    for (k, m) in meshes.iter().enumerate() {
        assert!(!m.positions.is_empty(), "mesh {k} empty");
        assert_eq!(m.positions.len(), m.normals.len());
        assert_eq!(m.positions.len(), m.colors.len());
        assert_eq!(m.indices.len() % 3, 0);
        assert!(m.indices.iter().all(|&i| (i as usize) < m.positions.len()));
        assert!(m
            .positions
            .iter()
            .flatten()
            .chain(m.normals.iter().flatten())
            .all(|v| v.is_finite()));
        println!(
            "mesh {k}: {} vertices, {} triangles",
            m.positions.len(),
            m.indices.len() / 3
        );
    }
    // Ground normals point up.
    for (k, mesh) in meshes.iter().enumerate().take(5) {
        assert!(
            mesh.normals.iter().all(|n| n[1] > 0.5),
            "mesh {k} has a normal not pointing up"
        );
    }
    let outline = game.track_outline();
    assert_eq!(outline.first(), outline.last());
    println!(
        "outline {} points; bounds {:?}",
        outline.len(),
        game.track_bounds()
    );
}
