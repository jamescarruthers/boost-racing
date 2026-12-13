//! Track, cars, physics and race rules for Boost Racing. No rendering.
//!
//! Frame: left-handed, x right, y up, z forward (the car controller's frame).
//! Metres, seconds. Steer +1 = right.

pub use pe_car_controller::prelude::{vec3, Pose, Quat, Vec3};

/// Triangle mesh with a colour per vertex. Colours are sRGB-encoded 0..1.
/// The renderer draws scenery without back-face culling. Normals are right (up for ground).
#[derive(Clone, Default)]
pub struct MeshData {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
}

/// Player input: accelerator 0..1, brake 0..1, handbrake 0..1, steer −1..1 (+ right).
#[derive(Clone, Copy, Default, Debug)]
pub struct Controls {
    pub accelerator: f32,
    pub brake: f32,
    pub handbrake: f32,
    pub steer: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Countdown,
    Racing,
    Finished,
}

#[derive(Clone, Copy, Debug)]
pub struct CarView {
    /// Interpolated render pose of the body origin.
    pub body: Pose,
    /// FL, FR, RL, RR: interpolated world pose of each wheel centre, with steer/camber/spin.
    pub wheels: [Pose; 4],
    /// sRGB paint colour.
    pub color: [f32; 3],
    pub speed_kmh: f32,
    pub is_player: bool,
    pub braking: bool,
    /// Race position, 1 = leading.
    pub position: u32,
    /// Lap now being driven, 1-based.
    pub lap: u32,
    /// 0..1 round the lap.
    pub progress: f32,
    pub finished: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct Hud {
    pub phase: Phase,
    pub countdown: f32,
    pub speed_kmh: f32,
    pub rpm: f32,
    pub max_rpm: f32,
    pub gear: i32,
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    pub lap: u32,
    pub total_laps: u32,
    pub lap_time: f32,
    pub last_lap: Option<f32>,
    pub best_lap: Option<f32>,
    pub race_time: f32,
    pub position: u32,
    pub car_count: u32,
    pub progress: f32,
    pub off_track: bool,
    pub wrong_way: bool,
    pub wheel_slip: [f32; 4],
    pub finished_position: Option<u32>,
}

pub struct GameConfig {
    pub opponents: usize,
    pub laps: u32,
}

impl Default for GameConfig {
    fn default() -> Self {
        GameConfig { opponents: 5, laps: 3 }
    }
}

pub struct Game {
    cars: Vec<CarView>,
    scenery: Vec<MeshData>,
    outline: Vec<[f32; 2]>,
    laps: u32,
}

impl Game {
    pub fn new(config: GameConfig) -> Game {
        Game { cars: Vec::new(), scenery: Vec::new(), outline: Vec::new(), laps: config.laps }
    }
    pub fn update(&mut self, _frame_time: f32, _controls: Controls) {}
    pub fn restart(&mut self) {}
    pub fn recover(&mut self) {}
    pub fn cars(&self) -> &[CarView] {
        &self.cars
    }
    pub fn hud(&self) -> Hud {
        Hud {
            phase: Phase::Countdown,
            countdown: 4.0,
            speed_kmh: 0.0,
            rpm: 0.0,
            max_rpm: 7750.0,
            gear: 0,
            throttle: 0.0,
            brake: 0.0,
            steer: 0.0,
            lap: 1,
            total_laps: self.laps,
            lap_time: 0.0,
            last_lap: None,
            best_lap: None,
            race_time: 0.0,
            position: 1,
            car_count: 1,
            progress: 0.0,
            off_track: false,
            wrong_way: false,
            wheel_slip: [0.0; 4],
            finished_position: None,
        }
    }
    pub fn scenery(&self) -> &[MeshData] {
        &self.scenery
    }
    pub fn track_outline(&self) -> &[[f32; 2]] {
        &self.outline
    }
    pub fn track_bounds(&self) -> ([f32; 3], [f32; 3]) {
        ([-1000.0, -10.0, -1000.0], [1000.0, 20.0, 1000.0])
    }
    pub fn start_pose(&self) -> Pose {
        Pose::default()
    }
}

/// Dimensions the renderer needs to line the model up; these come from the F40 model.
pub const WHEEL_RADIUS_FRONT: f32 = 0.325;
pub const WHEEL_RADIUS_REAR: f32 = 0.334;
