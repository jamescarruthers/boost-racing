//! Boost Racing: the wgpu renderer and browser front end.
//!
//! JavaScript owns the page, the requestAnimationFrame loop, input, the DOM
//! HUD and audio. It calls [`App::frame`] once per frame; this crate steps the
//! simulation, moves the camera and draws.

pub mod glb;

#[cfg(target_arch = "wasm32")]
mod app;
#[cfg(target_arch = "wasm32")]
mod camera;
#[cfg(target_arch = "wasm32")]
pub mod render;

#[cfg(target_arch = "wasm32")]
pub use app::*;
