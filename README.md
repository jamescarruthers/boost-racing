# Boost Racing

An F40 racing five AI opponents over three laps of Silverstone, in the browser.
The physics, race rules and AI are Rust (`crates/sim`); the renderer and page
glue are Rust too (`crates/web`, wgpu), compiled to WebAssembly. The game uses
WebGPU where the browser has it and falls back to WebGL2 elsewhere. The site is
fully static: no fonts, scripts or other files from the network.

## Controls

| Key | Action |
| --- | --- |
| ↑ / W | accelerate |
| ↓ / S | brake; reverse when stopped |
| ← → / A D | steer |
| Space | handbrake |
| R | back onto the track |
| C | camera: chase, bonnet, TV |
| Enter / Backspace | restart the race |
| P / Esc | pause |
| M | sound on / off |

Gamepad (standard mapping): left stick steers, RT accelerates, LT brakes,
A handbrake, Y recover, RB camera, Start pause, Back restart. On touch screens,
on-screen buttons steer, accelerate and brake.

## Build and run locally

You need Rust with the `wasm32-unknown-unknown` target and the `wasm-bindgen`
command at the version the crate pins:

```sh
rustup target add wasm32-unknown-unknown
cargo install wasm-bindgen-cli --version 0.2.130 --locked
./build.sh
python3 -m http.server --directory web 8080
```

Then open <http://localhost:8080/>. `build.sh` builds the `boost-racing` crate
in release mode and writes the JavaScript bindings and `.wasm` to `web/pkg/`;
everything the site needs is then in `web/`.

Tests: `cargo test --release -p boost-sim` (simulation) and
`cargo test -p boost-racing` (model loader).

## Deployment

`.github/workflows/pages.yml` runs on every push to `main`, on pull requests and
by hand. It runs the simulation tests, builds the site with `./build.sh`, and on
`main` publishes `web/` to GitHub Pages. In the repository's settings, Pages
must be set to deploy from GitHub Actions. All paths in the site are relative,
so it works under `/boost-racing/`.

## Layout

- `crates/sim`: track, cars, physics, AI and race rules; no rendering.
- `crates/web`: wgpu renderer, cameras, glTF loader and the `wasm-bindgen` API
  the page calls (`App::start`, `frame`, `set_input`, `hud`, …).
- `web/`: `index.html`, `style.css`, `main.js` (loop, input, HUD, minimap) and
  `audio.js` (engine and tyre sounds with WebAudio).

## Credits

- Track centreline: decoded Silverstone circuit data supplied by the repository
  owner (`assets/track/`).
- Car model: the owner's F40 model (`assets/car/F40_Round.glb`).
- Physics: [pe-car-controller](https://github.com/jamescarruthers/pe-car-controller)
  on the [Rapier](https://rapier.rs) physics engine.
