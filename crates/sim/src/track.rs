//! Silverstone: centreline, road cross-section, scenery meshes and the ground
//! geometry for physics.
//!
//! The centreline comes from `assets/track/silverstone.csv` (1037 points, raw
//! game units). Horizontal scale: 128 raw units = 16 ft = 4.8768 m, so 26.2467
//! raw units per metre. Raw y is in finer units: metres = y / 16 / 26.2467.
//!
//! Road width comes from the CSV's `base_half_width` (left side) and
//! `current_half_width` (right side: at Silverstone the game's width commands
//! widen only the right, at the hairpin exit). The centreline stays where it
//! is; only the right edge moves out.

// Per-point and per-side data live in parallel arrays; indexing reads clearer than zips here.
#![allow(clippy::needless_range_loop)]

use crate::MeshData;
use pe_car_controller::prelude::{vec3, Vec3};

/// Raw half-width units per raw position unit. ESTIMATE: the CSV's half-widths
/// are read as tenths of a position unit, so metres = raw / 10 / 26.2467
/// (base 1728 → 6.58 m). Change this one number if that reading proves wrong.
pub const WIDTH_UNITS_PER_POSITION_UNIT: f64 = 10.0;
/// m, width of a kerb strip beyond the road edge.
pub const KERB_WIDTH: f32 = 1.2;
/// m between centreline samples.
pub const SPACING: f32 = 2.0;
/// m from the road edge to the inner face of a barrier, where there is room.
pub const BARRIER_SETBACK: f32 = 11.0;
/// m, the farthest a grass verge reaches beyond the road edge.
pub const VERGE_WIDTH_MAX: f32 = 25.0;
/// m, height of a barrier above the road.
pub const BARRIER_HEIGHT: f32 = 1.0;
/// m, thickness of a barrier as drawn.
pub const BARRIER_THICKNESS: f32 = 0.5;
/// Curvature (1/m) above which a stretch gets kerbs: radius under 300 m.
pub const KERB_CURVATURE: f32 = 1.0 / 300.0;
/// m the far ground lies below the lowest nearby road.
pub const FAR_GROUND_DROP: f32 = 0.4;

const UNITS_PER_METRE: f64 = 26.2467;
const CSV: &str = include_str!("../../../assets/track/silverstone.csv");

/// One point on the centreline.
#[derive(Clone, Copy, Debug)]
pub struct TrackPoint {
    /// Centre of the road surface.
    pub position: Vec3,
    /// Unit vector along the road, with its slope.
    pub forward: Vec3,
    /// Horizontal unit vector to the right of the road.
    pub right: Vec3,
    /// m from the start line.
    pub distance: f32,
    /// 1/m, positive turning right.
    pub curvature: f32,
}

/// Where a position is relative to the track.
#[derive(Clone, Copy, Debug)]
pub struct Location {
    /// Index of the centreline segment (sample `index` to `index + 1`).
    pub index: usize,
    /// m from the start line, 0..length.
    pub distance: f32,
    /// m to the right of the centreline (negative left), horizontal.
    pub lateral: f32,
    /// Height of the road surface there.
    pub height: f32,
    /// Horizontal distance to the centreline, m.
    pub off_centre: f32,
    /// Road half-width there, [left, right], m.
    pub half_width: [f32; 2],
}

/// One side of the road: 0 = left, 1 = right.
pub const SIDES: [f32; 2] = [-1.0, 1.0];

pub struct Track {
    /// Centreline at `spacing` m, closed (the last joins the first).
    pub points: Vec<TrackPoint>,
    /// m, lap length.
    pub length: f32,
    /// m between points (length / count).
    pub spacing: f32,
    /// Road half-width at each point, [left, right], m from the centreline to the edge.
    pub half_width: Vec<[f32; 2]>,
    /// Kerb width at each point and side (0 = no kerb), m.
    pub kerb: Vec<[f32; 2]>,
    /// Offset of the verge's outer edge at each point and side, m from the centreline.
    pub verge: Vec<[f32; 2]>,
    /// Offset of the barrier's inner face at each point and side, if there is a barrier.
    pub barrier: Vec<[Option<f32>; 2]>,
    /// The far ground: a grid of heights.
    pub far: FarGround,
}

/// A coarse height grid under and around the whole circuit.
pub struct FarGround {
    pub origin: [f32; 2],
    pub cell: f32,
    pub nx: usize,
    pub nz: usize,
    pub heights: Vec<f32>,
}

impl FarGround {
    fn h(&self, i: usize, j: usize) -> f32 {
        self.heights[j * self.nx + i]
    }

    /// Height at (x, z), on the same two triangles per cell as the mesh.
    pub fn height(&self, x: f32, z: f32) -> f32 {
        let fx = ((x - self.origin[0]) / self.cell).clamp(0.0, (self.nx - 1) as f32 - 1e-3);
        let fz = ((z - self.origin[1]) / self.cell).clamp(0.0, (self.nz - 1) as f32 - 1e-3);
        let (i, j) = (fx as usize, fz as usize);
        let (u, v) = (fx - i as f32, fz - j as f32);
        let (h00, h10, h01, h11) = (
            self.h(i, j),
            self.h(i + 1, j),
            self.h(i, j + 1),
            self.h(i + 1, j + 1),
        );
        // Triangles (00, 10, 11) and (00, 11, 01).
        if u >= v {
            h00 + (h10 - h00) * u + (h11 - h10) * v
        } else {
            h00 + (h11 - h01) * u + (h01 - h00) * v
        }
    }

    pub fn vertex(&self, i: usize, j: usize) -> [f32; 3] {
        [
            self.origin[0] + i as f32 * self.cell,
            self.h(i, j),
            self.origin[1] + j as f32 * self.cell,
        ]
    }

    pub fn triangles(&self) -> Vec<[u32; 3]> {
        let mut out = Vec::new();
        for j in 0..self.nz - 1 {
            for i in 0..self.nx - 1 {
                let a = (j * self.nx + i) as u32;
                let b = a + 1;
                let c = a + self.nx as u32 + 1;
                let d = a + self.nx as u32;
                out.push([a, b, c]);
                out.push([a, c, d]);
            }
        }
        out
    }
}

type P3 = [f64; 3];

/// Raw rows: position in metres, and the two half-widths in metres.
struct RawPoint {
    position: P3,
    base_half_width: f64,
    current_half_width: f64,
}

fn parse_csv() -> Vec<RawPoint> {
    let mut lines = CSV.lines();
    let header: Vec<&str> = lines
        .next()
        .unwrap_or("")
        .split(',')
        .map(|h| h.trim())
        .collect();
    let column = |name: &str| header.iter().position(|h| *h == name);
    let (cx, cy, cz) = (
        column("x").unwrap_or(1),
        column("y").unwrap_or(2),
        column("z").unwrap_or(3),
    );
    let (cb, cc) = (column("base_half_width"), column("current_half_width"));
    let width = |raw: f64| raw / WIDTH_UNITS_PER_POSITION_UNIT / UNITS_PER_METRE;
    let mut out = Vec::new();
    for line in lines {
        if line.trim().is_empty() {
            continue;
        }
        let f: Vec<&str> = line.split(',').collect();
        let num = |c: Option<usize>| -> Option<f64> {
            c.and_then(|c| f.get(c)).and_then(|v| v.trim().parse().ok())
        };
        let base = num(cb).unwrap_or(1728.0);
        let current = num(cc).unwrap_or(base);
        out.push(RawPoint {
            position: [
                num(Some(cx)).unwrap_or(0.0) / UNITS_PER_METRE,
                num(Some(cy)).unwrap_or(0.0) / 16.0 / UNITS_PER_METRE,
                num(Some(cz)).unwrap_or(0.0) / UNITS_PER_METRE,
            ],
            base_half_width: width(base),
            current_half_width: width(current),
        });
    }
    out
}

/// Signed area of the (x, z) polygon: positive when anticlockwise seen from
/// above with x right and z up the page (as on a map of the game world).
pub fn signed_area_xz(points: &[[f64; 2]]) -> f64 {
    let n = points.len();
    let mut a = 0.0;
    for i in 0..n {
        let p = points[i];
        let q = points[(i + 1) % n];
        a += p[0] * q[1] - q[0] * p[1];
    }
    a * 0.5
}

/// Circular smoothing with weights 1/4, 1/2, 1/4 on one coordinate.
fn smooth_closed(values: &mut [f64], passes: usize) {
    let n = values.len();
    for _ in 0..passes {
        let old = values.to_vec();
        for i in 0..n {
            values[i] = 0.25 * old[(i + n - 1) % n] + 0.5 * old[i] + 0.25 * old[(i + 1) % n];
        }
    }
}

/// Centripetal Catmull–Rom between p1 and p2 at t in 0..1.
fn catmull_rom(p0: P3, p1: P3, p2: P3, p3: P3, t: f64) -> P3 {
    let knot = |a: P3, b: P3| {
        let d = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        d.sqrt().max(1e-6)
    };
    let t0 = 0.0;
    let t1 = t0 + knot(p0, p1);
    let t2 = t1 + knot(p1, p2);
    let t3 = t2 + knot(p2, p3);
    let u = t1 + (t2 - t1) * t;
    let lerp = |a: P3, b: P3, ta: f64, tb: f64| -> P3 {
        let w = (u - ta) / (tb - ta);
        [
            a[0] + (b[0] - a[0]) * w,
            a[1] + (b[1] - a[1]) * w,
            a[2] + (b[2] - a[2]) * w,
        ]
    };
    let a1 = lerp(p0, p1, t0, t1);
    let a2 = lerp(p1, p2, t1, t2);
    let a3 = lerp(p2, p3, t2, t3);
    let b1 = lerp(a1, a2, t0, t2);
    let b2 = lerp(a2, a3, t1, t3);
    lerp(b1, b2, t1, t2)
}

fn wrap_angle(a: f32) -> f32 {
    let mut a = a;
    while a > std::f32::consts::PI {
        a -= 2.0 * std::f32::consts::PI;
    }
    while a < -std::f32::consts::PI {
        a += 2.0 * std::f32::consts::PI;
    }
    a
}

/// Spatial hash of the centreline points, for nearest-distance queries.
struct Grid {
    cell: f32,
    map: std::collections::BTreeMap<(i32, i32), Vec<usize>>,
}

impl Grid {
    fn new(points: &[TrackPoint], cell: f32) -> Self {
        let mut map: std::collections::BTreeMap<(i32, i32), Vec<usize>> =
            std::collections::BTreeMap::new();
        for (i, p) in points.iter().enumerate() {
            map.entry((
                (p.position.x / cell).floor() as i32,
                (p.position.z / cell).floor() as i32,
            ))
            .or_default()
            .push(i);
        }
        Grid { cell, map }
    }

    /// Horizontal distance from (x, z) to the nearest point, searching up to `radius` (returns at most `radius`).
    fn nearest(&self, points: &[TrackPoint], x: f32, z: f32, radius: f32) -> f32 {
        let r = (radius / self.cell).ceil() as i32;
        let (cx, cz) = (
            (x / self.cell).floor() as i32,
            (z / self.cell).floor() as i32,
        );
        let mut best = radius * radius;
        for gx in cx - r..=cx + r {
            for gz in cz - r..=cz + r {
                if let Some(list) = self.map.get(&(gx, gz)) {
                    for &i in list {
                        let p = points[i].position;
                        let d = (p.x - x).powi(2) + (p.z - z).powi(2);
                        if d < best {
                            best = d;
                        }
                    }
                }
            }
        }
        best.sqrt()
    }
}

impl Track {
    /// Builds the circuit from the embedded CSV.
    pub fn silverstone() -> Track {
        let rows = parse_csv();
        let mut raw: Vec<P3> = rows.iter().map(|r| r.position).collect();
        // Clockwise seen from above in the game's frame (x right, z forward).
        let xz: Vec<[f64; 2]> = raw.iter().map(|p| [p[0], p[2]]).collect();
        if signed_area_xz(&xz) > 0.0 {
            for p in &mut raw {
                p[0] = -p[0];
            }
        }
        // Centre near the origin; lowest road at height 0.
        let (mut min, mut max) = ([f64::MAX; 3], [f64::MIN; 3]);
        for p in &raw {
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }
        let centre = [(min[0] + max[0]) * 0.5, min[1], (min[2] + max[2]) * 0.5];
        for p in &mut raw {
            for k in 0..3 {
                p[k] -= centre[k];
            }
        }
        // Smooth: a little in plan (the raw points are on an integer grid), more in height.
        let mut xs: Vec<f64> = raw.iter().map(|p| p[0]).collect();
        let mut ys: Vec<f64> = raw.iter().map(|p| p[1]).collect();
        let mut zs: Vec<f64> = raw.iter().map(|p| p[2]).collect();
        smooth_closed(&mut xs, 2);
        smooth_closed(&mut zs, 2);
        smooth_closed(&mut ys, 12);
        let n = raw.len();
        let pts: Vec<P3> = (0..n).map(|i| [xs[i], ys[i], zs[i]]).collect();

        // Dense Catmull–Rom, closed (the short last segment joins the loop).
        const SUB: usize = 16;
        let mut dense: Vec<P3> = Vec::with_capacity(n * SUB + 1);
        for i in 0..n {
            let (p0, p1, p2, p3) = (
                pts[(i + n - 1) % n],
                pts[i],
                pts[(i + 1) % n],
                pts[(i + 2) % n],
            );
            for s in 0..SUB {
                dense.push(catmull_rom(p0, p1, p2, p3, s as f64 / SUB as f64));
            }
        }
        dense.push(dense[0]);
        let mut cumulative = vec![0.0f64; dense.len()];
        for i in 1..dense.len() {
            let (a, b) = (dense[i - 1], dense[i]);
            cumulative[i] =
                cumulative[i - 1] + ((b[0] - a[0]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        }
        let length = *cumulative.last().unwrap();
        let count = (length / SPACING as f64).round() as usize;
        let ds = length / count as f64;
        let mut resampled: Vec<P3> = Vec::with_capacity(count);
        let mut j = 0;
        for i in 0..count {
            let d = i as f64 * ds;
            while cumulative[j + 1] < d {
                j += 1;
            }
            let w = (d - cumulative[j]) / (cumulative[j + 1] - cumulative[j]).max(1e-9);
            let (a, b) = (dense[j], dense[j + 1]);
            resampled.push([
                a[0] + (b[0] - a[0]) * w,
                a[1] + (b[1] - a[1]) * w,
                a[2] + (b[2] - a[2]) * w,
            ]);
        }

        // Half-widths: each raw row sits at the start of its spline segment;
        // interpolate along the resampled line, then smooth a little.
        let raw_distance: Vec<f64> = (0..=n)
            .map(|i| cumulative[(i * SUB).min(n * SUB)])
            .collect();
        let mut widths = [vec![0.0f64; count], vec![0.0f64; count]];
        let mut j = 0;
        for i in 0..count {
            let d = i as f64 * ds;
            while j + 1 < n && raw_distance[j + 1] <= d {
                j += 1;
            }
            let w = ((d - raw_distance[j]) / (raw_distance[j + 1] - raw_distance[j]).max(1e-9))
                .clamp(0.0, 1.0);
            let (a, b) = (&rows[j], &rows[(j + 1) % n]);
            widths[0][i] = a.base_half_width + (b.base_half_width - a.base_half_width) * w;
            widths[1][i] = a.current_half_width + (b.current_half_width - a.current_half_width) * w;
        }
        smooth_closed(&mut widths[0], 2);
        smooth_closed(&mut widths[1], 2);
        let half_width: Vec<[f32; 2]> = (0..count)
            .map(|i| [widths[0][i] as f32, widths[1][i] as f32])
            .collect();

        // Frames and curvature.
        let ds32 = ds as f32;
        let at = |i: usize| -> Vec3 {
            let p = resampled[i % count];
            vec3(p[0] as f32, p[1] as f32, p[2] as f32)
        };
        let mut headings = vec![0.0f32; count];
        let mut points = Vec::with_capacity(count);
        for i in 0..count {
            let (prev, next) = (at(i + count - 1), at(i + 1));
            let d = next - prev;
            let horizontal = vec3(d.x, 0.0, d.z).normalize();
            headings[i] = horizontal.x.atan2(horizontal.z);
            let slope = d.y / (2.0 * ds32);
            let forward = vec3(horizontal.x, slope, horizontal.z).normalize();
            let right = vec3(horizontal.z, 0.0, -horizontal.x);
            points.push(TrackPoint {
                position: at(i),
                forward,
                right,
                distance: i as f32 * ds32,
                curvature: 0.0,
            });
        }
        let mut curvature: Vec<f32> = (0..count)
            .map(|i| {
                wrap_angle(headings[(i + 1) % count] - headings[(i + count - 1) % count])
                    / (2.0 * ds32)
            })
            .collect();
        {
            let mut k: Vec<f64> = curvature.iter().map(|&c| c as f64).collect();
            smooth_closed(&mut k, 2);
            curvature = k.iter().map(|&c| c as f32).collect();
        }
        for (p, k) in points.iter_mut().zip(&curvature) {
            p.curvature = *k;
        }

        let mut track = Track {
            points,
            length: length as f32,
            spacing: ds32,
            half_width,
            kerb: vec![[0.0; 2]; count],
            verge: vec![[0.0; 2]; count],
            barrier: vec![[None; 2]; count],
            far: FarGround {
                origin: [0.0; 2],
                cell: 1.0,
                nx: 2,
                nz: 2,
                heights: vec![0.0; 4],
            },
        };
        track.build_kerbs();
        track.build_verges();
        track.build_far_ground();
        track
    }

    pub fn count(&self) -> usize {
        self.points.len()
    }

    pub fn wrap(&self, distance: f32) -> f32 {
        distance.rem_euclid(self.length)
    }

    fn build_kerbs(&mut self) {
        let n = self.count();
        let reach = (10.0 / self.spacing).round() as isize;
        let corner: Vec<bool> = self
            .points
            .iter()
            .map(|p| p.curvature.abs() > KERB_CURVATURE)
            .collect();
        for i in 0..n {
            let on =
                (-reach..=reach).any(|o| corner[(i as isize + o).rem_euclid(n as isize) as usize]);
            if on {
                self.kerb[i] = [KERB_WIDTH; 2];
            }
        }
    }

    /// Verges and barriers: as wide as wanted, but never so wide that they
    /// come nearer another stretch of road (or the far side of a tight corner)
    /// than their own.
    fn build_verges(&mut self) {
        let n = self.count();
        let grid = Grid::new(&self.points, 16.0);
        let mut allowed = vec![[0.0f32; 2]; n];
        for i in 0..n {
            let p = self.points[i];
            for (s, side) in SIDES.iter().enumerate() {
                let edge = self.half_width[i][s];
                let most = edge + VERGE_WIDTH_MAX;
                let mut o = edge;
                let mut good = edge;
                while o <= most {
                    let q = p.position + p.right * (side * o);
                    let d = grid.nearest(&self.points, q.x, q.z, o + 2.0);
                    if d < o - 0.75 {
                        break;
                    }
                    good = o;
                    o += 0.5;
                }
                allowed[i][s] = if o > most {
                    most
                } else {
                    (good - 0.5).max(edge)
                };
            }
        }
        // Smooth without ever exceeding the allowed offset: a running minimum, then a mean.
        let window_min = (24.0 / self.spacing).round() as isize;
        let window_mean = (12.0 / self.spacing).round() as isize;
        for s in 0..2 {
            let mins: Vec<f32> = (0..n)
                .map(|i| {
                    (-window_min..=window_min)
                        .map(|o| allowed[(i as isize + o).rem_euclid(n as isize) as usize][s])
                        .fold(f32::MAX, f32::min)
                })
                .collect();
            for i in 0..n {
                let sum: f32 = (-window_mean..=window_mean)
                    .map(|o| mins[(i as isize + o).rem_euclid(n as isize) as usize])
                    .sum();
                let verge = sum / (2 * window_mean + 1) as f32;
                let edge = self.half_width[i][s];
                self.verge[i][s] = verge.max(edge + self.kerb[i][s] + 0.5);
                let barrier = (edge + BARRIER_SETBACK).min(verge - 1.5);
                self.barrier[i][s] = if barrier >= edge + 3.0 {
                    Some(barrier)
                } else {
                    None
                };
            }
        }
    }

    fn build_far_ground(&mut self) {
        let (mut min, mut max) = ([f32::MAX; 2], [f32::MIN; 2]);
        for p in &self.points {
            min[0] = min[0].min(p.position.x);
            min[1] = min[1].min(p.position.z);
            max[0] = max[0].max(p.position.x);
            max[1] = max[1].max(p.position.z);
        }
        let margin = 500.0;
        let cell = 25.0;
        let origin = [min[0] - margin, min[1] - margin];
        let nx = ((max[0] - min[0] + 2.0 * margin) / cell).ceil() as usize + 1;
        let nz = ((max[1] - min[1] + 2.0 * margin) / cell).ceil() as usize + 1;
        let grid = Grid::new(&self.points, 25.0);
        let coarse: Vec<&TrackPoint> = self.points.iter().step_by(5).collect();
        let radius = 75.0f32;
        let mut heights = Vec::with_capacity(nx * nz);
        for j in 0..nz {
            for i in 0..nx {
                let (x, z) = (origin[0] + i as f32 * cell, origin[1] + j as f32 * cell);
                // Lowest road within the radius, so the far ground never pokes through the road.
                let r = (radius / grid.cell).ceil() as i32;
                let (cx, cz) = (
                    (x / grid.cell).floor() as i32,
                    (z / grid.cell).floor() as i32,
                );
                let mut lowest = f32::MAX;
                for gx in cx - r..=cx + r {
                    for gz in cz - r..=cz + r {
                        if let Some(list) = grid.map.get(&(gx, gz)) {
                            for &k in list {
                                let p = self.points[k].position;
                                if (p.x - x).powi(2) + (p.z - z).powi(2) < radius * radius {
                                    lowest = lowest.min(p.y);
                                }
                            }
                        }
                    }
                }
                if lowest == f32::MAX {
                    // Far away: the height of the nearest road.
                    let mut best = f32::MAX;
                    for p in &coarse {
                        let d = (p.position.x - x).powi(2) + (p.position.z - z).powi(2);
                        if d < best {
                            best = d;
                            lowest = p.position.y;
                        }
                    }
                }
                heights.push(lowest - FAR_GROUND_DROP);
            }
        }
        self.far = FarGround {
            origin,
            cell,
            nx,
            nz,
            heights,
        };
    }

    /// The centreline at a distance (wrapped), interpolated.
    pub fn sample(&self, distance: f32) -> TrackPoint {
        let d = self.wrap(distance);
        let f = d / self.spacing;
        let i = (f.floor() as usize).min(self.count() - 1);
        let t = f - i as f32;
        let a = self.points[i];
        let b = self.points[(i + 1) % self.count()];
        TrackPoint {
            position: a.position.lerp(b.position, t),
            forward: a.forward.lerp(b.forward, t).normalize(),
            right: a.right.lerp(b.right, t).normalize(),
            distance: d,
            curvature: a.curvature + (b.curvature - a.curvature) * t,
        }
    }

    /// Road half-width at a distance (wrapped), [left, right], interpolated.
    pub fn half_width_at(&self, distance: f32) -> [f32; 2] {
        let f = self.wrap(distance) / self.spacing;
        let i = (f.floor() as usize).min(self.count() - 1);
        let t = f - i as f32;
        let (a, b) = (self.half_width[i], self.half_width[(i + 1) % self.count()]);
        [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
    }

    fn project(&self, j: usize, x: f32, z: f32) -> (f32, f32) {
        let a = self.points[j].position;
        let b = self.points[(j + 1) % self.count()].position;
        let (dx, dz) = (b.x - a.x, b.z - a.z);
        let len2 = (dx * dx + dz * dz).max(1e-9);
        let t = (((x - a.x) * dx + (z - a.z) * dz) / len2).clamp(0.0, 1.0);
        let (px, pz) = (a.x + dx * t, a.z + dz * t);
        ((px - x).powi(2) + (pz - z).powi(2), t)
    }

    /// Where a position is on the track. `hint` (the index found last time)
    /// keeps the search local, so a car is not handed to a nearby stretch.
    pub fn locate(&self, position: Vec3, hint: Option<usize>) -> Location {
        let n = self.count();
        let (x, z) = (position.x, position.z);
        let mut best = (f32::MAX, 0usize, 0.0f32);
        if let Some(h) = hint {
            let reach = (60.0 / self.spacing) as isize;
            for o in -reach..=reach {
                let j = (h as isize + o).rem_euclid(n as isize) as usize;
                let (d2, t) = self.project(j, x, z);
                if d2 < best.0 {
                    best = (d2, j, t);
                }
            }
        }
        if best.0 > 35.0 * 35.0 {
            for j in 0..n {
                let (d2, t) = self.project(j, x, z);
                if d2 < best.0 {
                    best = (d2, j, t);
                }
            }
        }
        let (_, j, t) = best;
        let a = self.points[j];
        let b = self.points[(j + 1) % n];
        let centre = a.position.lerp(b.position, t);
        let right = a.right.lerp(b.right, t).normalize();
        let offset = vec3(x - centre.x, 0.0, z - centre.z);
        let (wa, wb) = (self.half_width[j], self.half_width[(j + 1) % n]);
        Location {
            index: j,
            distance: self.wrap(a.distance + t * self.spacing),
            lateral: offset.dot(right),
            height: centre.y,
            off_centre: offset.length(),
            half_width: [wa[0] + (wb[0] - wa[0]) * t, wa[1] + (wb[1] - wa[1]) * t],
        }
    }

    /// Point on the barrier's inner face at ground level, if any.
    pub fn barrier_point(&self, i: usize, side: usize) -> Option<Vec3> {
        let p = self.points[i];
        self.barrier[i][side].map(|o| p.position + p.right * (SIDES[side] * o))
    }

    /// Horizontal distance from a point to the centreline polyline (brute force).
    pub fn distance_to_centreline(&self, position: Vec3) -> f32 {
        (0..self.count())
            .map(|j| self.project(j, position.x, position.z).0)
            .fold(f32::MAX, f32::min)
            .sqrt()
    }

    /// How far a point lies outside the road (negative: on it), measured
    /// against every stretch of the circuit with that stretch's own width on
    /// that side (brute force).
    pub fn distance_outside_road(&self, position: Vec3) -> f32 {
        let n = self.count();
        let mut best = f32::MAX;
        for j in 0..n {
            let (d2, t) = self.project(j, position.x, position.z);
            let a = self.points[j];
            let b = self.points[(j + 1) % n];
            let centre = a.position.lerp(b.position, t);
            let right = a.right.lerp(b.right, t);
            let lateral = (position - centre).dot(right);
            let (wa, wb) = (self.half_width[j], self.half_width[(j + 1) % n]);
            let s = if lateral < 0.0 { 0 } else { 1 };
            let width = wa[s] + (wb[s] - wa[s]) * t;
            best = best.min(d2.sqrt() - width);
        }
        best
    }

    /// Cross-section offsets at a point for one side: road edge, kerb edge,
    /// end of the flat verge, outer edge of the verge.
    fn section(&self, i: usize, s: usize) -> [f32; 4] {
        let edge = self.half_width[i][s];
        let kerb_edge = edge + self.kerb[i][s];
        let verge = self.verge[i][s];
        let flat = match self.barrier[i][s] {
            Some(b) => (b + BARRIER_THICKNESS + 1.0).min(verge - 0.5),
            None => (verge - 3.0).max(kerb_edge),
        }
        .max(kerb_edge);
        [edge, kerb_edge, flat, verge.max(flat)]
    }

    fn surface_point(&self, i: usize, lateral: f32, lift: f32) -> Vec3 {
        let p = self.points[i];
        p.position + p.right * lateral + vec3(0.0, lift, 0.0)
    }

    fn up_normal(&self, i: usize) -> [f32; 3] {
        let p = self.points[i];
        let n = vec3(-p.forward.x * p.forward.y, 1.0, -p.forward.z * p.forward.y).normalize();
        [n.x, n.y, n.z]
    }

    /// Triangles of the ground by kind, for physics: (asphalt: road and
    /// kerbs, grass: verges). Vertices and triangle indices.
    pub fn ground_geometry(&self) -> (Geometry, Geometry) {
        let n = self.count();
        let mut asphalt = Geometry::default();
        let mut grass = Geometry::default();
        // Road: one strip across the full width, plus the kerb bands.
        let road_ids: Vec<[u32; 4]> = (0..n)
            .map(|i| {
                let l = self.section(i, 0);
                let r = self.section(i, 1);
                [
                    asphalt.vertex(self.surface_point(i, -l[1], 0.0)),
                    asphalt.vertex(self.surface_point(i, -l[0], 0.0)),
                    asphalt.vertex(self.surface_point(i, r[0], 0.0)),
                    asphalt.vertex(self.surface_point(i, r[1], 0.0)),
                ]
            })
            .collect();
        for i in 0..n {
            let (a, b) = (road_ids[i], road_ids[(i + 1) % n]);
            for k in 0..3 {
                asphalt.quad(a[k], a[k + 1], b[k + 1], b[k]);
            }
        }
        // Grass, each side: kerb edge, flat end, outer edge (dropping to the far ground).
        for s in 0..2 {
            let side = SIDES[s];
            let mut ids: Vec<[u32; 3]> = Vec::with_capacity(n);
            for i in 0..n {
                let c = self.section(i, s);
                let outer = self.surface_point(i, side * c[3], 0.0);
                let outer = vec3(outer.x, self.far.height(outer.x, outer.z) + 0.05, outer.z);
                ids.push([
                    grass.vertex(self.surface_point(i, side * c[1], 0.0)),
                    grass.vertex(self.surface_point(i, side * c[2], 0.0)),
                    grass.vertex(outer),
                ]);
            }
            for i in 0..n {
                let (a, b) = (ids[i], ids[(i + 1) % n]);
                for k in 0..2 {
                    grass.quad(a[k], a[k + 1], b[k + 1], b[k]);
                }
            }
        }
        (asphalt, grass)
    }

    /// Barrier segments for physics: (start, end) of the inner face at ground
    /// level, and the outward direction.
    pub fn barrier_segments(&self) -> Vec<(Vec3, Vec3, Vec3)> {
        let n = self.count();
        let mut out = Vec::new();
        for s in 0..2 {
            for i in 0..n {
                let j = (i + 1) % n;
                if let (Some(a), Some(b)) = (self.barrier_point(i, s), self.barrier_point(j, s)) {
                    let outward =
                        (self.points[i].right + self.points[j].right).normalize() * SIDES[s];
                    out.push((a, b, outward));
                }
            }
        }
        out
    }

    /// The static scenery as coloured meshes:
    /// 0 far ground, 1 grass verges, 2 road, 3 kerbs, 4 painted lines (start
    /// line, grid boxes, edge lines; lifted 2 cm), 5 barriers.
    pub fn scenery(&self, grid_slots: &[(f32, f32)]) -> Vec<MeshData> {
        let n = self.count();
        const ASPHALT: [f32; 3] = [0.24, 0.24, 0.26];
        const GRASS: [f32; 3] = [0.30, 0.52, 0.20];
        const GRASS_FAR: [f32; 3] = [0.27, 0.45, 0.19];
        const WHITE: [f32; 3] = [0.93, 0.93, 0.93];
        const RED: [f32; 3] = [0.80, 0.08, 0.08];
        const BLACK: [f32; 3] = [0.06, 0.06, 0.06];

        // Far ground.
        let mut far = MeshData::default();
        for j in 0..self.far.nz {
            for i in 0..self.far.nx {
                far.positions.push(self.far.vertex(i, j));
                far.colors.push(GRASS_FAR);
            }
        }
        far.indices = self.far.triangles().into_iter().flatten().collect();
        compute_up_normals(&mut far);

        // Road.
        let mut road = MeshData::default();
        for i in 0..=n {
            let k = i % n;
            for lateral in [-self.half_width[k][0], self.half_width[k][1]] {
                let p = self.surface_point(k, lateral, 0.0);
                road.positions.push([p.x, p.y, p.z]);
                road.normals.push(self.up_normal(k));
                road.colors.push(ASPHALT);
            }
            if i > 0 {
                let b = (2 * i) as u32;
                road.indices
                    .extend_from_slice(&[b - 2, b - 1, b + 1, b - 2, b + 1, b]);
            }
        }

        // Grass verges, from the physics geometry.
        let (_, grass_geometry) = self.ground_geometry();
        let mut grass = MeshData {
            positions: grass_geometry
                .vertices
                .iter()
                .map(|v| [v.x, v.y, v.z])
                .collect(),
            normals: Vec::new(),
            colors: vec![GRASS; grass_geometry.vertices.len()],
            indices: grass_geometry.triangles.iter().flatten().copied().collect(),
        };
        compute_up_normals(&mut grass);

        // Kerbs: red and white blocks 3 m long; separate vertices per block.
        let mut kerbs = MeshData::default();
        let stripe = (3.0 / self.spacing).round().max(1.0) as usize;
        for s in 0..2 {
            let side = SIDES[s];
            for i in 0..n {
                let j = (i + 1) % n;
                if self.kerb[i][s] <= 0.0 && self.kerb[j][s] <= 0.0 {
                    continue;
                }
                let color = if (i / stripe).is_multiple_of(2) {
                    RED
                } else {
                    WHITE
                };
                let (ei, ej) = (self.half_width[i][s], self.half_width[j][s]);
                let quad = [
                    self.surface_point(i, side * ei, 0.0),
                    self.surface_point(i, side * (ei + self.kerb[i][s]), 0.0),
                    self.surface_point(j, side * (ej + self.kerb[j][s]), 0.0),
                    self.surface_point(j, side * ej, 0.0),
                ];
                push_quad(&mut kerbs, quad, self.up_normal(i), color);
            }
        }

        // Painted lines.
        let mut lines = MeshData::default();
        let lift = 0.02;
        for s in 0..2 {
            let side = SIDES[s];
            for i in 0..n {
                let j = (i + 1) % n;
                let (ei, ej) = (self.half_width[i][s], self.half_width[j][s]);
                let quad = [
                    self.surface_point(i, side * (ei - 0.45), lift),
                    self.surface_point(i, side * (ei - 0.2), lift),
                    self.surface_point(j, side * (ej - 0.2), lift),
                    self.surface_point(j, side * (ej - 0.45), lift),
                ];
                push_quad(&mut lines, quad, self.up_normal(i), WHITE);
            }
        }
        // Chequered start line: two rows of 0.5 m squares across the road.
        let [left, right] = self.half_width_at(0.0);
        let columns = ((left + right) / 0.5).round() as i32;
        let square = (left + right) / columns as f32;
        for row in 0..2 {
            for col in 0..columns {
                let color = if (row + col) % 2 == 0 { WHITE } else { BLACK };
                let (d0, d1) = (-square + row as f32 * square, row as f32 * square);
                let (l0, l1) = (
                    -left + col as f32 * square,
                    -left + (col + 1) as f32 * square,
                );
                push_quad(
                    &mut lines,
                    self.patch(d0, d1, l0, l1, lift + 0.005),
                    [0.0, 1.0, 0.0],
                    color,
                );
            }
        }
        // Grid boxes: a bar in front of each slot and short lines at its sides.
        for &(d, lateral) in grid_slots {
            let front = d + 2.7;
            push_quad(
                &mut lines,
                self.patch(front, front + 0.3, lateral - 1.3, lateral + 1.3, lift),
                [0.0, 1.0, 0.0],
                WHITE,
            );
            for side in [-1.0, 1.0] {
                let x = lateral + side * 1.3;
                push_quad(
                    &mut lines,
                    self.patch(front - 1.5, front + 0.3, x - 0.12, x + 0.12, lift),
                    [0.0, 1.0, 0.0],
                    WHITE,
                );
            }
        }

        // Barriers: inner face, top, outer face.
        let mut barriers = MeshData::default();
        const FACE: [f32; 3] = [0.82, 0.83, 0.86];
        const TOP: [f32; 3] = [0.55, 0.56, 0.60];
        const BACK: [f32; 3] = [0.62, 0.63, 0.66];
        const STRIPE: [f32; 3] = [0.15, 0.30, 0.75];
        for s in 0..2 {
            let side = SIDES[s];
            for i in 0..n {
                let j = (i + 1) % n;
                let (Some(bi), Some(bj)) = (self.barrier[i][s], self.barrier[j][s]) else {
                    continue;
                };
                let (pi, pj) = (self.points[i], self.points[j]);
                let at = |p: TrackPoint, o: f32, h: f32| {
                    p.position + p.right * (side * o) + vec3(0.0, h, 0.0)
                };
                let inward = pi.right * -side;
                let face = if (i / (6.0 / self.spacing).round().max(1.0) as usize).is_multiple_of(2)
                {
                    FACE
                } else {
                    STRIPE
                };
                let t = BARRIER_THICKNESS;
                push_quad(
                    &mut barriers,
                    [
                        at(pi, bi, -0.3),
                        at(pi, bi, BARRIER_HEIGHT),
                        at(pj, bj, BARRIER_HEIGHT),
                        at(pj, bj, -0.3),
                    ],
                    [inward.x, 0.0, inward.z],
                    face,
                );
                push_quad(
                    &mut barriers,
                    [
                        at(pi, bi, BARRIER_HEIGHT),
                        at(pi, bi + t, BARRIER_HEIGHT),
                        at(pj, bj + t, BARRIER_HEIGHT),
                        at(pj, bj, BARRIER_HEIGHT),
                    ],
                    [0.0, 1.0, 0.0],
                    TOP,
                );
                push_quad(
                    &mut barriers,
                    [
                        at(pi, bi + t, BARRIER_HEIGHT),
                        at(pi, bi + t, -0.6),
                        at(pj, bj + t, -0.6),
                        at(pj, bj + t, BARRIER_HEIGHT),
                    ],
                    [-inward.x, 0.0, -inward.z],
                    BACK,
                );
            }
        }

        vec![far, grass, road, kerbs, lines, barriers]
    }

    /// A quad on the road between two distances and two lateral offsets.
    fn patch(&self, d0: f32, d1: f32, l0: f32, l1: f32, lift: f32) -> [Vec3; 4] {
        let at = |d: f32, l: f32| {
            let p = self.sample(d);
            p.position + p.right * l + vec3(0.0, lift, 0.0)
        };
        [at(d0, l0), at(d0, l1), at(d1, l1), at(d1, l0)]
    }

    /// The centreline at about 10 m spacing as (x, z), closed: the last point repeats the first.
    pub fn outline(&self) -> Vec<[f32; 2]> {
        let step = (10.0 / self.spacing).round().max(1.0) as usize;
        let mut out: Vec<[f32; 2]> = self
            .points
            .iter()
            .step_by(step)
            .map(|p| [p.position.x, p.position.z])
            .collect();
        out.push(out[0]);
        out
    }
}

/// Vertices and triangles, for a physics collider.
#[derive(Default)]
pub struct Geometry {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

impl Geometry {
    fn vertex(&mut self, v: Vec3) -> u32 {
        self.vertices.push(v);
        self.vertices.len() as u32 - 1
    }

    fn quad(&mut self, a: u32, b: u32, c: u32, d: u32) {
        for t in [[a, b, c], [a, c, d]] {
            let [p, q, r] = t.map(|k| self.vertices[k as usize]);
            if (q - p).cross(r - p).length() > 1e-6 {
                self.triangles.push(t); // skip zero-width (no kerb) slivers
            }
        }
    }
}

fn push_quad(mesh: &mut MeshData, q: [Vec3; 4], normal: [f32; 3], color: [f32; 3]) {
    let base = mesh.positions.len() as u32;
    for v in q {
        mesh.positions.push([v.x, v.y, v.z]);
        mesh.normals.push(normal);
        mesh.colors.push(color);
    }
    mesh.indices
        .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
}

/// Smooth vertex normals from the faces, each face turned to point up.
fn compute_up_normals(mesh: &mut MeshData) {
    let mut normals = vec![[0.0f32; 3]; mesh.positions.len()];
    for t in mesh.indices.chunks(3) {
        let [a, b, c] = [
            mesh.positions[t[0] as usize],
            mesh.positions[t[1] as usize],
            mesh.positions[t[2] as usize],
        ];
        let u = vec3(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        let v = vec3(c[0] - a[0], c[1] - a[1], c[2] - a[2]);
        let mut n = u.cross(v);
        if n.y < 0.0 {
            n = n * -1.0;
        }
        for &k in t {
            let m = &mut normals[k as usize];
            m[0] += n.x;
            m[1] += n.y;
            m[2] += n.z;
        }
    }
    mesh.normals = normals
        .into_iter()
        .map(|m| {
            let n = vec3(m[0], m[1], m[2]);
            if n.length() > 1e-9 {
                let n = n.normalize();
                [n.x, n.y, n.z]
            } else {
                [0.0, 1.0, 0.0]
            }
        })
        .collect();
}
