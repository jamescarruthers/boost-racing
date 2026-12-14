//! AI drivers: follow a racing line with look-ahead steering, and a speed
//! profile from the curvature ahead.

use crate::track::{Location, Track};
use pe_car_controller::prelude::{Pose, Vec3};

/// m/s², gravity used for the speed profile.
const G: f32 = 9.81;
/// Lateral grip the profile plans with at pace 1 (the tyres peak at about 1.16).
const LATERAL_GRIP: f32 = 1.0;
/// Braking the profile plans with at pace 1, in g.
const BRAKING_GRIP: f32 = 0.8;
/// Extra steer per unit of missing yaw rate (as a share of the kinematic steer for it).
const YAW_GAIN: f32 = 1.5;
/// m/s, highest planned speed.
const TOP_SPEED: f32 = 95.0;

/// What a driver wants this step.
#[derive(Clone, Copy, Debug, Default)]
pub struct Wish {
    pub throttle: f32,
    pub brake: f32,
    /// −1..1, curvature share, + right.
    pub steer: f32,
}

/// Another car, as an AI sees it.
#[derive(Clone, Copy, Debug)]
pub struct Other {
    pub position: Vec3,
    pub velocity: Vec3,
}

#[derive(Clone, Debug)]
pub struct Ai {
    /// 0..1-ish share of the limit the driver uses.
    pub pace: f32,
    /// m, shifts the whole racing line to the right (negative left).
    pub bias: f32,
    /// Lateral offset of the racing line at each track point, m (+ right).
    pub line: Vec<f32>,
    /// Target speed at each track point, m/s.
    pub speed: Vec<f32>,
}

/// −1, 0 or +1 (0 at 0, unlike `f32::signum`).
fn sign(v: f32) -> f32 {
    if v > 0.0 {
        1.0
    } else if v < 0.0 {
        -1.0
    } else {
        0.0
    }
}

fn smooth_closed(values: &[f32], half_window: usize) -> Vec<f32> {
    let n = values.len();
    let w = half_window as isize;
    (0..n)
        .map(|i| {
            let sum: f32 = (-w..=w)
                .map(|o| values[(i as isize + o).rem_euclid(n as isize) as usize])
                .sum();
            sum / (2 * w + 1) as f32
        })
        .collect()
}

impl Ai {
    pub fn new(track: &Track, pace: f32, bias: f32) -> Ai {
        let n = track.count();
        let ds = track.spacing;
        let raw: Vec<f32> = track.points.iter().map(|p| p.curvature).collect();
        // Racing line: towards the inside of each bend, wide on the way in and out.
        let wide = smooth_closed(&raw, (35.0 / ds) as usize);
        let line: Vec<f32> = wide.iter().map(|k| 4.2 * (k * 110.0).tanh()).collect();
        // Kept 1.6 m inside each edge (the extra width at the hairpin exit is usable).
        let line: Vec<f32> = smooth_closed(&line, (20.0 / ds) as usize)
            .iter()
            .zip(&track.half_width)
            .map(|(l, w)| (l + bias).clamp(-(w[0] - 1.6), w[1] - 1.6))
            .collect();

        // Speed: v = sqrt(a / |k|) on the curvature of the line, then a backward pass for braking.
        let local = smooth_closed(&raw, (8.0 / ds) as usize);
        let a_lat = LATERAL_GRIP * G * pace;
        let a_brake = BRAKING_GRIP * G * pace;
        let mut speed: Vec<f32> = local
            .iter()
            .map(|k| {
                let k = k.abs().max(1e-5);
                (a_lat / k).sqrt().min(TOP_SPEED)
            })
            .collect();
        for _ in 0..2 {
            for i in (0..n).rev() {
                let next = speed[(i + 1) % n];
                let reachable = (next * next + 2.0 * a_brake * ds).sqrt();
                if reachable < speed[i] {
                    speed[i] = reachable;
                }
            }
        }
        Ai {
            pace,
            bias,
            line,
            speed,
        }
    }

    fn line_at(&self, track: &Track, distance: f32) -> f32 {
        let f = track.wrap(distance) / track.spacing;
        let i = f.floor() as usize % self.line.len();
        let t = f - f.floor();
        self.line[i] + (self.line[(i + 1) % self.line.len()] - self.line[i]) * t
    }

    fn speed_at(&self, track: &Track, distance: f32) -> f32 {
        let i = (track.wrap(distance) / track.spacing) as usize % self.speed.len();
        self.speed[i]
    }

    /// The driver's wishes. `velocity` m/s (world), `yaw_rate` rad/s (+ turning
    /// right), `min_turn_radius` the car's tightest radius.
    #[allow(clippy::too_many_arguments)]
    pub fn wish(
        &self,
        track: &Track,
        location: &Location,
        pose: Pose,
        velocity: Vec3,
        yaw_rate: f32,
        others: &[Other],
        min_turn_radius: f32,
    ) -> Wish {
        let forward = pose.rotation.rotate(Vec3::FORWARD);
        let v = velocity.dot(forward);
        let speed = v.max(0.0);

        // Traffic. A car alongside: keep a car's width away. A car ahead that we
        // are catching: pull out to pass, and hold its speed once close.
        let mut dodge = 0.0f32;
        let mut limit = f32::MAX;
        for o in others {
            let local = pose.inverse_transform_point(o.position);
            if local.z.abs() < 6.0 && local.x.abs() < 4.2 {
                dodge -= sign(local.x) * (4.2 - local.x.abs()) * 0.8;
                continue;
            }
            if local.z <= 0.0 || local.z > 35.0 || local.x.abs() > 2.6 {
                continue;
            }
            let their = o.velocity.dot(forward);
            let closing = speed - their;
            if closing <= 0.0 {
                continue;
            }
            dodge -= sign(local.x) * 3.0;
            let gap = local.z - 5.0;
            if gap < 2.0 + closing * 1.2 {
                limit = limit.min(their - 0.5 + gap.max(0.0) * 0.3);
            }
        }
        let dodge = dodge.clamp(-4.0, 4.0);

        // Steering: pure pursuit on the racing line.
        let look = (10.0 + 0.75 * speed).clamp(12.0, 60.0);
        let target_d = location.distance + look;
        let p = track.sample(target_d);
        let [left, right] = track.half_width_at(target_d);
        let lateral = (self.line_at(track, target_d) + dodge).clamp(-(left - 1.6), right - 1.6);
        let target = p.position + p.right * lateral;
        let local = pose.inverse_transform_point(target);
        let d2 = (local.x * local.x + local.z * local.z).max(1.0);
        let curvature = 2.0 * local.x / d2;
        let steer = if v < -0.5 {
            0.0
        } else {
            // The path's curvature as steer, plus a correction on the yaw rate:
            // the tyres need slip to turn, so the car yaws less than its wheels
            // point, the more so at speed. Steer on until it yaws as fast as asked.
            let missing_yaw = curvature * speed - yaw_rate;
            let correction = YAW_GAIN * missing_yaw * min_turn_radius / speed.max(5.0);
            (curvature * min_turn_radius + correction).clamp(-1.0, 1.0)
        };

        // Speed: the lowest target over the next half second, so braking starts in time.
        let mut target_speed = self.speed_at(track, location.distance);
        let horizon = (speed * 0.3).max(4.0);
        let mut d = 0.0;
        while d <= horizon {
            target_speed = target_speed.min(self.speed_at(track, location.distance + d));
            d += track.spacing;
        }
        // Off the line: a little slower, so there is grip left to get back to it.
        let line_error = (location.lateral - self.line_at(track, location.distance)).abs();
        target_speed *= 1.0 - ((line_error - 3.0) / 25.0).clamp(0.0, 0.25);
        target_speed = target_speed.min(limit);

        let error = target_speed - speed;
        let (throttle, brake) = if error >= 0.0 {
            ((0.35 + error * 0.35).clamp(0.0, 1.0), 0.0)
        } else if error > -1.5 {
            ((0.35 + error * 0.25).clamp(0.0, 1.0), 0.0)
        } else {
            // Hard braking takes the grip the tyres need to turn: brake less while far off the line.
            let most = if line_error > 2.0 { 0.6 } else { 1.0 };
            (0.0, (0.25 + (-error - 1.5) * 0.25).clamp(0.0, most))
        };
        // Sliding: ease off so the rear tyres find their grip again.
        let slide = Self::slide_angle(pose, velocity);
        let throttle = if speed > 5.0 {
            throttle * (1.0 - (slide - 4.0) / 8.0).clamp(0.0, 1.0)
        } else {
            throttle
        };
        // A slower driver is also a little gentler on the throttle.
        let throttle = throttle.min(0.5 + 0.5 * self.pace);
        Wish {
            throttle,
            brake,
            steer,
        }
    }

    /// Degrees between where the car points and where it goes.
    fn slide_angle(pose: Pose, velocity: Vec3) -> f32 {
        let local = pose.inverse_rotate(velocity);
        if local.z.abs() < 1.0 {
            return 0.0;
        }
        local.x.atan2(local.z.abs()).abs().to_degrees()
    }
}
