//! The wasm-bindgen entry: [`App`] owns the simulation, renderer and camera.

use crate::camera::{CameraMode, CameraRig};
use crate::glb;
use crate::glb::Vertex;
use crate::render::{self, CarDraw, Frame, Renderer};
use boost_sim::{CarView, Controls, Game, GameConfig, Phase, Pose};
use glam::{Mat4, Quat, Vec3};
use wasm_bindgen::prelude::*;

static CAR_GLB: &[u8] = include_bytes!("../../../assets/car/F40_Round.glb");

/// Wheel radius used to find the ground under a car for its shadow.
const WHEEL_RADIUS: f32 = 0.33;

/// Layout of the array [`App::hud`] returns; main.js mirrors it.
pub mod hud_index {
    pub const PHASE: usize = 0; // 0 countdown, 1 racing, 2 finished
    pub const COUNTDOWN: usize = 1;
    pub const SPEED: usize = 2;
    pub const RPM: usize = 3;
    pub const MAX_RPM: usize = 4;
    pub const GEAR: usize = 5;
    pub const THROTTLE: usize = 6;
    pub const BRAKE: usize = 7;
    pub const STEER: usize = 8;
    pub const LAP: usize = 9;
    pub const TOTAL_LAPS: usize = 10;
    pub const LAP_TIME: usize = 11;
    pub const LAST_LAP: usize = 12; // −1: none
    pub const BEST_LAP: usize = 13; // −1: none
    pub const RACE_TIME: usize = 14;
    pub const POSITION: usize = 15;
    pub const CAR_COUNT: usize = 16;
    pub const PROGRESS: usize = 17;
    pub const OFF_TRACK: usize = 18;
    pub const WRONG_WAY: usize = 19;
    pub const SLIP: usize = 20; // four values
    pub const FINISHED_POSITION: usize = 24; // 0: not finished
    pub const CAMERA: usize = 25;
    pub const LEN: usize = 26;
}

/// Floats per car in [`App::cars`]: x, z, heading (radians), flags (1 player,
/// 2 finished), race position.
pub const CAR_STRIDE: usize = 5;

#[wasm_bindgen(start)]
pub fn main_js() {
    console_error_panic_hook::set_once();
}

fn v3(v: boost_sim::Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

fn pose_matrix(p: &Pose) -> Mat4 {
    let q = Quat::from_xyzw(p.rotation.x, p.rotation.y, p.rotation.z, p.rotation.w);
    let q = if q.length_squared() > 1e-6 {
        q.normalize()
    } else {
        Quat::IDENTITY
    };
    Mat4::from_rotation_translation(q, v3(p.position))
}

fn srgb_to_linear(c: f32) -> f32 {
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

/// Picks a shader material from an sRGB scenery colour: grass and asphalt
/// get procedural detail.
fn scenery_material(c: [f32; 3]) -> f32 {
    let max = c[0].max(c[1]).max(c[2]);
    let min = c[0].min(c[1]).min(c[2]);
    let lum = (c[0] + c[1] + c[2]) / 3.0;
    if c[1] > c[0] * 1.08 && c[1] > c[2] * 1.1 && c[1] > 0.15 {
        glb::mat::GRASS
    } else if max - min < 0.08 && lum > 0.08 && lum < 0.5 {
        glb::mat::ASPHALT
    } else {
        glb::mat::PLAIN
    }
}

#[wasm_bindgen]
pub struct App {
    game: Game,
    renderer: Renderer,
    rig: CameraRig,
    controls: Controls,
    hud: Vec<f32>,
    car_buf: Vec<f32>,
    draws: Vec<CarDraw>,
    time: f32,
    css_size: (f32, f32),
    dpr: f32,
}

#[wasm_bindgen]
impl App {
    /// Creates the renderer on `canvas` and builds the race. With
    /// `allow_webgpu` false only WebGL2 is tried (a canvas that once had a
    /// WebGPU context cannot get a WebGL one, so the page retries on a fresh
    /// canvas).
    pub async fn start(
        canvas: web_sys::HtmlCanvasElement,
        allow_webgpu: bool,
    ) -> Result<App, JsValue> {
        console_error_panic_hook::set_once();
        let css_size = (
            canvas.client_width().max(1) as f32,
            canvas.client_height().max(1) as f32,
        );
        let mut renderer = Renderer::new(canvas, allow_webgpu)
            .await
            .map_err(|e| JsValue::from_str(&e))?;

        // The car.
        let parts = glb::load(CAR_GLB).map_err(|e| JsValue::from_str(&e))?;
        let find = |name: &str| parts.iter().position(|p| p.name == name);
        let mut body = find("F40_Body")
            .map(|i| parts[i].vertices.clone())
            .unwrap_or_default();
        glb::classify_body(&mut body);
        let body_idx = find("F40_Body")
            .map(|i| parts[i].indices.clone())
            .unwrap_or_default();
        let wheel = |name: &str| match find(name) {
            Some(i) => (&parts[i].vertices[..], &parts[i].indices[..]),
            None => (&[][..], &[][..]),
        };
        renderer.set_car([
            (&body, &body_idx),
            wheel("Wheel_FL"),
            wheel("Wheel_FR"),
            wheel("Wheel_RL"),
            wheel("Wheel_RR"),
        ]);
        // Hood height for the bonnet camera.
        let hood_z = 1.2;
        let hood_y = body
            .iter()
            .filter(|v| v.position[0].abs() < 0.5 && (v.position[2] - hood_z).abs() < 0.3)
            .map(|v| v.position[1])
            .fold(0.0f32, f32::max);

        let game = Game::new(GameConfig::default());

        // The world, merged into one buffer.
        let scenery = game.scenery();
        let total_v: usize = scenery.iter().map(|m| m.positions.len()).sum();
        let total_i: usize = scenery.iter().map(|m| m.indices.len()).sum();
        let mut vertices = Vec::with_capacity(total_v);
        let mut indices = Vec::with_capacity(total_i);
        for m in scenery {
            let base = vertices.len() as u32;
            let n = m.positions.len() as u32;
            for (i, p) in m.positions.iter().enumerate() {
                let c = m.colors.get(i).copied().unwrap_or([0.5, 0.5, 0.5]);
                vertices.push(Vertex {
                    position: *p,
                    normal: m.normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]),
                    color: [
                        srgb_to_linear(c[0]),
                        srgb_to_linear(c[1]),
                        srgb_to_linear(c[2]),
                    ],
                    material: scenery_material(c),
                });
            }
            for tri in m.indices.chunks_exact(3) {
                if tri.iter().all(|&k| k < n) {
                    indices.extend(tri.iter().map(|&k| k + base));
                }
            }
        }
        renderer.set_scenery(&vertices, &indices);
        drop(vertices);
        drop(indices);

        let outline = game.track_outline().to_vec();
        let rig = CameraRig::new(&outline, hood_y, hood_z);

        Ok(App {
            game,
            renderer,
            rig,
            controls: Controls::default(),
            hud: vec![0.0; hud_index::LEN],
            car_buf: Vec::new(),
            draws: Vec::new(),
            time: 0.0,
            css_size,
            dpr: 1.0,
        })
    }

    /// Debugging and tests: runs the race for `seconds` without drawing,
    /// with the built-in AI driving the player's car if `autopilot`.
    pub fn debug_run(&mut self, seconds: f32, autopilot: bool) {
        let step = 1.0 / 60.0;
        let mut t = 0.0;
        while t < seconds {
            let c = if autopilot {
                self.game.autopilot()
            } else {
                self.controls
            };
            self.game.update(step, c);
            t += step;
        }
    }

    /// "WebGpu" or "Gl".
    pub fn backend(&self) -> String {
        self.renderer.backend.clone()
    }

    pub fn msaa(&self) -> u32 {
        self.renderer.sample_count()
    }

    pub fn set_input(&mut self, accelerator: f32, brake: f32, handbrake: f32, steer: f32) {
        self.controls = Controls {
            accelerator: accelerator.clamp(0.0, 1.0),
            brake: brake.clamp(0.0, 1.0),
            handbrake: handbrake.clamp(0.0, 1.0),
            steer: steer.clamp(-1.0, 1.0),
        };
    }

    /// Canvas size in CSS pixels and the device pixel ratio (capped at 2).
    pub fn resize(&mut self, width: f32, height: f32, dpr: f32) {
        self.css_size = (width.max(1.0), height.max(1.0));
        self.dpr = dpr.clamp(0.5, 2.0);
        self.renderer.resize(
            (self.css_size.0 * self.dpr).round() as u32,
            (self.css_size.1 * self.dpr).round() as u32,
        );
    }

    pub fn restart(&mut self) {
        self.game.restart();
        self.rig.reset();
    }

    pub fn recover(&mut self) {
        self.game.recover();
    }

    /// 0 chase, 1 bonnet, 2 TV.
    pub fn set_camera(&mut self, mode: u32) {
        self.rig.mode = CameraMode::from_index(mode);
        self.rig.reset();
    }

    pub fn cycle_camera(&mut self) -> u32 {
        self.set_camera((self.rig.mode as u32 + 1) % 3);
        self.rig.mode as u32
    }

    /// Steps the race by `dt` seconds and draws a frame. `dt` 0 just redraws.
    pub fn frame(&mut self, dt: f32) {
        let dt = if dt.is_finite() {
            dt.clamp(0.0, 0.1)
        } else {
            0.0
        };
        self.time += dt;
        if dt > 0.0 {
            self.game.update(dt, self.controls);
        }
        let hud = self.game.hud();
        let cars = self.game.cars();

        self.draws.clear();
        for car in cars.iter().take(render::MAX_CARS) {
            self.draws.push(car_draw(car));
        }

        let (w, h) = self.renderer.size();
        let aspect = w as f32 / h.max(1) as f32;
        let player = cars.first();
        let view = self.rig.update(dt, player, &hud, aspect);
        self.renderer.render(
            &Frame {
                view_proj: view.view_proj,
                camera: view.eye,
                draw_player: view.draw_player,
            },
            &self.draws,
            Vec3::new(-0.45, 0.72, 0.38).normalize(),
        );
    }

    /// HUD values, laid out as in `hud_index` (see main.js).
    pub fn hud(&mut self) -> js_sys::Float32Array {
        use hud_index::*;
        let h = self.game.hud();
        let o = &mut self.hud;
        o[PHASE] = match h.phase {
            Phase::Countdown => 0.0,
            Phase::Racing => 1.0,
            Phase::Finished => 2.0,
        };
        o[COUNTDOWN] = h.countdown;
        o[SPEED] = h.speed_kmh;
        o[RPM] = h.rpm;
        o[MAX_RPM] = h.max_rpm;
        o[GEAR] = h.gear as f32;
        o[THROTTLE] = h.throttle;
        o[BRAKE] = h.brake;
        o[STEER] = h.steer;
        o[LAP] = h.lap as f32;
        o[TOTAL_LAPS] = h.total_laps as f32;
        o[LAP_TIME] = h.lap_time;
        o[LAST_LAP] = h.last_lap.unwrap_or(-1.0);
        o[BEST_LAP] = h.best_lap.unwrap_or(-1.0);
        o[RACE_TIME] = h.race_time;
        o[POSITION] = h.position as f32;
        o[CAR_COUNT] = h.car_count as f32;
        o[PROGRESS] = h.progress;
        o[OFF_TRACK] = h.off_track as u8 as f32;
        o[WRONG_WAY] = h.wrong_way as u8 as f32;
        o[SLIP..SLIP + 4].copy_from_slice(&h.wheel_slip);
        o[FINISHED_POSITION] = h.finished_position.unwrap_or(0) as f32;
        o[CAMERA] = self.rig.mode as u32 as f32;
        js_sys::Float32Array::from(&o[..])
    }

    /// Per car: x, z, heading, flags (1 player, 2 finished), position.
    pub fn cars(&mut self) -> js_sys::Float32Array {
        self.car_buf.clear();
        for c in self.game.cars() {
            let q = Quat::from_xyzw(
                c.body.rotation.x,
                c.body.rotation.y,
                c.body.rotation.z,
                c.body.rotation.w,
            );
            let f = q * Vec3::Z;
            self.car_buf.extend_from_slice(&[
                c.body.position.x,
                c.body.position.z,
                f.x.atan2(f.z),
                (c.is_player as u8 + 2 * c.finished as u8) as f32,
                c.position as f32,
            ]);
        }
        js_sys::Float32Array::from(&self.car_buf[..])
    }

    /// The track centreline as x, z pairs (closed polyline). Call once.
    pub fn track_outline(&self) -> js_sys::Float32Array {
        let flat: Vec<f32> = self
            .game
            .track_outline()
            .iter()
            .flat_map(|p| [p[0], p[1]])
            .collect();
        js_sys::Float32Array::from(&flat[..])
    }

    /// min x, min z, max x, max z.
    pub fn track_bounds(&self) -> js_sys::Float32Array {
        let (lo, hi) = self.game.track_bounds();
        js_sys::Float32Array::from(&[lo[0], lo[2], hi[0], hi[2]][..])
    }
}

fn car_draw(car: &CarView) -> CarDraw {
    let body = pose_matrix(&car.body);
    let wheels = [
        pose_matrix(&car.wheels[0]),
        pose_matrix(&car.wheels[1]),
        pose_matrix(&car.wheels[2]),
        pose_matrix(&car.wheels[3]),
    ];
    let c = car.color;
    // Shadow: under the body, on the plane through the wheels' contact points.
    let ground_y = car.wheels.iter().map(|w| w.position.y).sum::<f32>() / 4.0 - WHEEL_RADIUS;
    let pos = v3(car.body.position);
    let fwd = body.transform_vector3(Vec3::Z);
    let right = body.transform_vector3(Vec3::X);
    let shadow = if pos.is_finite() && fwd.is_finite() {
        Some((
            Vec3::new(pos.x, ground_y + 0.06, pos.z),
            fwd * 2.45,
            right * 1.2,
        ))
    } else {
        None
    };
    CarDraw {
        body,
        wheels,
        paint: [
            srgb_to_linear(c[0]),
            srgb_to_linear(c[1]),
            srgb_to_linear(c[2]),
        ],
        braking: car.braking,
        shadow,
    }
}
