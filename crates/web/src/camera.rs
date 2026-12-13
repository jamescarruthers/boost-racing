//! Cameras: chase (default), bonnet and TV, with frame-rate-independent
//! smoothing. Left-handed view and reversed-Z infinite projection.

use boost_sim::{CarView, Hud, Phase};
use glam::{Mat4, Quat, Vec3};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u32)]
pub enum CameraMode {
    Chase = 0,
    Bonnet = 1,
    Tv = 2,
}

impl CameraMode {
    pub fn from_index(i: u32) -> CameraMode {
        match i % 3 {
            1 => CameraMode::Bonnet,
            2 => CameraMode::Tv,
            _ => CameraMode::Chase,
        }
    }
}

pub struct View {
    pub view_proj: Mat4,
    pub eye: Vec3,
    pub draw_player: bool,
}

pub struct CameraRig {
    pub mode: CameraMode,
    fresh: bool,
    heading: Vec3,
    height: f32,
    fov: f32,
    eye: Vec3,
    look: Vec3,
    hood_y: f32,
    hood_z: f32,
    tv_spots: Vec<Vec3>,
    tv_current: usize,
}

const NEAR: f32 = 0.3;

/// Fraction to move towards a target this frame for a given rate (1/s).
fn damp(rate: f32, dt: f32) -> f32 {
    1.0 - (-rate * dt).exp()
}

impl CameraRig {
    pub fn new(outline: &[[f32; 2]], hood_y: f32, hood_z: f32) -> CameraRig {
        // TV cameras: every ~140 m along the track, set off to alternate sides.
        let mut tv_spots = Vec::new();
        let mut along = 0.0;
        let n = outline.len();
        for i in 0..n {
            let a = Vec3::new(outline[i][0], 0.0, outline[i][1]);
            let b = Vec3::new(outline[(i + 1) % n][0], 0.0, outline[(i + 1) % n][1]);
            let seg = b - a;
            along += seg.length();
            if along >= 140.0 {
                along = 0.0;
                let dir = seg.normalize_or_zero();
                let side = Vec3::new(dir.z, 0.0, -dir.x);
                let s = if tv_spots.len() % 2 == 0 { 1.0 } else { -1.0 };
                tv_spots.push(a + side * 24.0 * s + Vec3::Y * 9.0);
            }
        }
        CameraRig {
            mode: CameraMode::Chase,
            fresh: true,
            heading: Vec3::Z,
            height: 0.0,
            fov: 60f32.to_radians(),
            eye: Vec3::new(0.0, 5.0, -10.0),
            look: Vec3::ZERO,
            hood_y,
            hood_z,
            tv_spots,
            tv_current: 0,
        }
    }

    /// Snap to the target on the next update instead of easing.
    pub fn reset(&mut self) {
        self.fresh = true;
    }

    pub fn update(&mut self, dt: f32, player: Option<&CarView>, hud: &Hud, aspect: f32) -> View {
        let Some(car) = player else {
            // Nothing to follow: look at the origin from above.
            return self.finish(
                Vec3::new(0.0, 60.0, -120.0),
                Vec3::ZERO,
                60f32.to_radians(),
                aspect,
                true,
            );
        };
        let pos = Vec3::new(
            car.body.position.x,
            car.body.position.y,
            car.body.position.z,
        );
        let r = car.body.rotation;
        let q = Quat::from_xyzw(r.x, r.y, r.z, r.w);
        let q = if q.length_squared() > 1e-6 {
            q.normalize()
        } else {
            Quat::IDENTITY
        };
        if !pos.is_finite() {
            return self.finish(self.eye, self.look, self.fov, aspect, true);
        }
        let fwd = q * Vec3::Z;
        let flat = Vec3::new(fwd.x, 0.0, fwd.z).normalize_or(self.heading);
        let snap = self.fresh;
        let speed = car.speed_kmh.abs();

        match self.mode {
            CameraMode::Chase => {
                if snap {
                    self.heading = flat;
                    self.height = pos.y;
                } else {
                    let h = self.heading.lerp(flat, damp(4.5, dt));
                    self.heading = h.normalize_or(flat);
                    self.height += (pos.y - self.height) * damp(6.0, dt);
                }
                let mut dist = 6.4;
                let mut up = 2.1;
                let mut back = -self.heading;
                if hud.phase == Phase::Countdown {
                    // Slow orbit that ends right behind the car as the lights go out.
                    let angle = (hud.countdown * 0.55).min(std::f32::consts::PI);
                    back = Quat::from_rotation_y(angle) * back;
                    let k = (hud.countdown / 3.0).clamp(0.0, 1.0);
                    dist += 2.5 * k;
                    up += 1.4 * k;
                }
                let base = Vec3::new(pos.x, self.height, pos.z);
                let mut eye = base + back * dist + Vec3::Y * up;
                // Never below the ground the car stands on.
                eye.y = eye.y.max(pos.y + 0.6);
                let look = base - back * 3.0 + Vec3::Y * 0.9;
                let fov_target = (58.0 + speed.min(320.0) / 320.0 * 14.0f32).to_radians();
                self.fov = if snap {
                    fov_target
                } else {
                    self.fov + (fov_target - self.fov) * damp(3.0, dt)
                };
                self.fresh = false;
                self.finish(eye, look, self.fov, aspect, true)
            }
            CameraMode::Bonnet => {
                let m = Mat4::from_rotation_translation(q, pos);
                let eye = m.transform_point3(Vec3::new(0.0, self.hood_y + 0.18, self.hood_z));
                let look =
                    m.transform_point3(Vec3::new(0.0, self.hood_y + 0.05, self.hood_z + 20.0));
                let fov = (66.0 + speed.min(320.0) / 320.0 * 8.0f32).to_radians();
                self.fresh = false;
                self.finish(eye, look, fov, aspect, true)
            }
            CameraMode::Tv => {
                let eye = if self.tv_spots.is_empty() {
                    pos + Vec3::new(30.0, 40.0, -30.0)
                } else {
                    let d = |i: usize| self.tv_spots[i].distance(pos);
                    let best = (0..self.tv_spots.len())
                        .min_by(|&a, &b| d(a).total_cmp(&d(b)))
                        .unwrap_or(0);
                    if snap || d(best) + 25.0 < d(self.tv_current) {
                        self.tv_current = best;
                    }
                    let mut e = self.tv_spots[self.tv_current];
                    e.y += pos.y;
                    e
                };
                let look_target = pos + Vec3::Y * 0.6;
                self.look = if snap {
                    look_target
                } else {
                    self.look.lerp(look_target, damp(10.0, dt))
                };
                let dist = eye.distance(self.look).max(1.0);
                // Zoom so the car keeps a similar size on screen.
                let fov = (2.0 * (9.0 / dist).atan()).clamp(8f32.to_radians(), 65f32.to_radians());
                self.fresh = false;
                self.finish(eye, self.look, fov, aspect, true)
            }
        }
    }

    fn finish(&mut self, eye: Vec3, look: Vec3, fov: f32, aspect: f32, draw_player: bool) -> View {
        self.eye = eye;
        self.look = look;
        let dir = (look - eye).normalize_or(Vec3::Z);
        let up = if dir.y.abs() > 0.99 { Vec3::Z } else { Vec3::Y };
        let view = Mat4::look_at_lh(eye, eye + dir, up);
        // On tall screens keep at least the horizontal view of a 4:3 one.
        let aspect = aspect.max(0.1);
        let min_aspect = 4.0 / 3.0;
        let fov = if aspect < min_aspect {
            (2.0 * ((fov * 0.5).tan() * min_aspect / aspect).atan()).min(110f32.to_radians())
        } else {
            fov
        };
        let proj = Mat4::perspective_infinite_reverse_lh(fov, aspect, NEAR);
        View {
            view_proj: proj * view,
            eye,
            draw_player,
        }
    }
}
