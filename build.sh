#!/usr/bin/env bash
# Builds the game's WebAssembly into web/pkg. The site is then all of web/.
#
# Needs the wasm target and the wasm-bindgen command, once:
#   rustup target add wasm32-unknown-unknown
#   cargo install wasm-bindgen-cli --version 0.2.130 --locked
set -euo pipefail
cd "$(dirname "$0")"
cargo build --release --target wasm32-unknown-unknown -p boost-racing
wasm-bindgen --target web --no-typescript --out-dir web/pkg \
  target/wasm32-unknown-unknown/release/boost_racing.wasm
echo "Built web/pkg ($(du -h web/pkg/boost_racing_bg.wasm | cut -f1)). Serve it with: python3 -m http.server --directory web 8080"
