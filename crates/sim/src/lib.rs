//! Track, cars, physics and race rules for Boost Racing. No rendering.
//!
//! Frame: left-handed, x right, y up, z forward (the car controller's frame).
//! Metres, seconds. Steer +1 = right.
//!
//! The renderer's view of it is [`Game`]: call [`Game::update`] once per
//! rendered frame, then read [`Game::cars`] and [`Game::hud`].
//!
//! [`Game::scenery`] returns six meshes, built once, in this order:
//! 0 far ground (a 25 m grid under and around everything), 1 grass verges,
//! 2 road, 3 kerbs (red/white), 4 painted lines (edge lines, chequered start
//! line, grid boxes; lifted 2–2.5 cm above the road, so a small depth bias or
//! drawing them after the road avoids z-fighting), 5 barriers (walls 1 m high,
//! 0.5 m thick). Triangle winding is not consistent; normals are (ground: up).
//! The road is about 13.2 m wide (6.58 m each side of the centreline, from the data's
//! per-point widths; the right side widens to about 14.2 m at the exit of the hairpin
//! near 2.8 km); the lowest road point is at y = 0 and the highest about 10.4 m.
//!
//! [`Game::track_outline`] is closed: its last point repeats the first.

pub mod ai;
pub mod car;
pub mod game;
pub mod physics;
pub mod track;

pub use game::Game;
pub use pe_car_controller::prelude::{vec3, Pose, Quat, Vec3};
pub use track::{Location, Track, TrackPoint};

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
    /// Seconds until the lights go out (Countdown only), else 0.
    pub countdown: f32,
    pub speed_kmh: f32,
    pub rpm: f32,
    pub max_rpm: f32,
    /// −1 reverse, 0 neutral, 1.. forward gears.
    pub gear: i32,
    /// What reaches the car after ramps and assists: throttle −1..1 (negative in reverse), brake 0..1, steer −1..1.
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    /// Lap now being driven, 1-based (stays at `total_laps` once finished).
    pub lap: u32,
    pub total_laps: u32,
    /// Current lap, s (the last lap's time once finished).
    pub lap_time: f32,
    pub last_lap: Option<f32>,
    pub best_lap: Option<f32>,
    /// s since the lights went out.
    pub race_time: f32,
    pub position: u32,
    pub car_count: u32,
    /// 0..1 round the lap.
    pub progress: f32,
    /// Any wheel centre beyond the road edge (a kerb counts as road).
    pub off_track: bool,
    pub wrong_way: bool,
    /// 0..1 per wheel FL FR RL RR, for tyre squeal and smoke.
    pub wheel_slip: [f32; 4],
    pub finished_position: Option<u32>,
}

pub struct GameConfig {
    /// AI opponents, default 5.
    pub opponents: usize,
    /// Laps in the race, default 3.
    pub laps: u32,
}

impl Default for GameConfig {
    fn default() -> Self {
        GameConfig {
            opponents: 5,
            laps: 3,
        }
    }
}

/// Dimensions the renderer needs to line the model up; these come from the F40 model.
pub const WHEEL_RADIUS_FRONT: f32 = 0.325;
pub const WHEEL_RADIUS_REAR: f32 = 0.334;
