//! A small reader for the car model: a binary glTF with one node per part,
//! each with POSITION, NORMAL, COLOR_0 and indices.
//!
//! The game is left-handed (x right, y up, z forward); glTF is right-handed
//! with +z forward, so its +x is the car's left. Every part is mirrored in x
//! here (positions, normals and node translations), so the rest of the
//! renderer never thinks about it. See `load` for the triangle winding.

use bytemuck::{Pod, Zeroable};

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Debug, Default)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    /// Linear colour.
    pub color: [f32; 3],
    pub material: f32,
}

/// Material ids carried in each vertex; the shader keys effects off them.
pub mod mat {
    pub const PLAIN: f32 = 0.0;
    /// Car paint: replaced by the per-car colour.
    pub const PAINT: f32 = 1.0;
    /// Rear lamp: glows while braking.
    pub const BRAKE_LIGHT: f32 = 2.0;
    pub const GRASS: f32 = 3.0;
    pub const ASPHALT: f32 = 4.0;
    /// Glass and chrome-ish bits: a little extra specular.
    pub const GLOSS: f32 = 5.0;
}

pub struct Part {
    pub name: String,
    /// Node translation, already mirrored.
    pub translation: [f32; 3],
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
}

fn json_err(what: &str) -> String {
    format!("car model: {what}")
}

/// Reads `count` elements of `n` components each as f32, whatever the stored
/// component type (float, or normalised u8/u16).
fn read_floats(json: &Json, bin: &[u8], accessor: usize, n: usize) -> Result<Vec<f32>, String> {
    let acc = json.get("accessors").idx(accessor);
    let view = json.get("bufferViews").idx(
        acc.get("bufferView")
            .as_usize()
            .ok_or_else(|| json_err("accessor without bufferView"))?,
    );
    let count = acc
        .get("count")
        .as_usize()
        .ok_or_else(|| json_err("accessor count"))?;
    let ctype = acc.get("componentType").as_usize().unwrap_or(5126);
    let comps = match acc.get("type").as_str() {
        Some("SCALAR") => 1,
        Some("VEC2") => 2,
        Some("VEC3") => 3,
        Some("VEC4") => 4,
        _ => return Err(json_err("accessor type")),
    };
    let normalized = acc.get("normalized").as_bool().unwrap_or(false);
    let csize = match ctype {
        5126 | 5125 => 4,
        5123 | 5122 => 2,
        5121 | 5120 => 1,
        _ => return Err(json_err("component type")),
    };
    let base = view.get("byteOffset").as_usize().unwrap_or(0)
        + acc.get("byteOffset").as_usize().unwrap_or(0);
    let stride = view.get("byteStride").as_usize().unwrap_or(csize * comps);
    let mut out = Vec::with_capacity(count * n);
    for i in 0..count {
        for c in 0..n {
            if c >= comps {
                // Missing alpha / component: 1 for colour alpha, else 0.
                out.push(if c == 3 { 1.0 } else { 0.0 });
                continue;
            }
            let o = base + i * stride + c * csize;
            let b = bin
                .get(o..o + csize)
                .ok_or_else(|| json_err("accessor out of range"))?;
            let v = match ctype {
                5126 => f32::from_le_bytes([b[0], b[1], b[2], b[3]]),
                5125 => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f32,
                5123 => {
                    let v = u16::from_le_bytes([b[0], b[1]]) as f32;
                    if normalized || accessor_is_color(n) {
                        v / 65535.0
                    } else {
                        v
                    }
                }
                5122 => {
                    i16::from_le_bytes([b[0], b[1]]) as f32 / if normalized { 32767.0 } else { 1.0 }
                }
                5121 => {
                    let v = b[0] as f32;
                    if normalized || accessor_is_color(n) {
                        v / 255.0
                    } else {
                        v
                    }
                }
                _ => (b[0] as i8) as f32 / if normalized { 127.0 } else { 1.0 },
            };
            out.push(v);
        }
    }
    Ok(out)
}

/// Only colours are read as 4-wide; integer colours are always normalised.
fn accessor_is_color(n: usize) -> bool {
    n == 4
}

fn read_indices(json: &Json, bin: &[u8], accessor: usize) -> Result<Vec<u32>, String> {
    let acc = json.get("accessors").idx(accessor);
    let view = json.get("bufferViews").idx(
        acc.get("bufferView")
            .as_usize()
            .ok_or_else(|| json_err("index view"))?,
    );
    let count = acc
        .get("count")
        .as_usize()
        .ok_or_else(|| json_err("index count"))?;
    let ctype = acc.get("componentType").as_usize().unwrap_or(5125);
    let base = view.get("byteOffset").as_usize().unwrap_or(0)
        + acc.get("byteOffset").as_usize().unwrap_or(0);
    let size = match ctype {
        5125 => 4,
        5123 => 2,
        5121 => 1,
        _ => return Err(json_err("index type")),
    };
    (0..count)
        .map(|i| {
            let o = base + i * size;
            let b = bin
                .get(o..o + size)
                .ok_or_else(|| json_err("index out of range"))?;
            Ok(match size {
                4 => u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
                2 => u16::from_le_bytes([b[0], b[1]]) as u32,
                _ => b[0] as u32,
            })
        })
        .collect()
}

/// Parses the GLB and returns every mesh node, mirrored into the game frame.
/// Vertex colours are glTF linear colours, kept linear.
pub fn load(data: &[u8]) -> Result<Vec<Part>, String> {
    if data.len() < 20 || &data[0..4] != b"glTF" {
        return Err(json_err("not a GLB"));
    }
    let json_len = u32::from_le_bytes([data[12], data[13], data[14], data[15]]) as usize;
    let json_text =
        std::str::from_utf8(&data[20..20 + json_len]).map_err(|_| json_err("json utf8"))?;
    let json = Json::parse(json_text).ok_or_else(|| json_err("json parse"))?;
    let bin_start = 20 + json_len + 8;
    let bin = data
        .get(bin_start..)
        .ok_or_else(|| json_err("no BIN chunk"))?;

    let mut parts = Vec::new();
    let nodes = json.get("nodes");
    for i in 0..nodes.count() {
        let node = nodes.idx(i);
        let Some(mesh_index) = node.get("mesh").as_usize() else {
            continue;
        };
        let name = node.get("name").as_str().unwrap_or("").to_string();
        let t = node.get("translation");
        let translation = [
            -(t.idx(0).as_f32().unwrap_or(0.0)),
            t.idx(1).as_f32().unwrap_or(0.0),
            t.idx(2).as_f32().unwrap_or(0.0),
        ];
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        let prims = json.get("meshes").idx(mesh_index).get("primitives");
        for p in 0..prims.count() {
            let prim = prims.idx(p);
            let attrs = prim.get("attributes");
            let pos_acc = attrs
                .get("POSITION")
                .as_usize()
                .ok_or_else(|| json_err("no POSITION"))?;
            let pos = read_floats(&json, bin, pos_acc, 3)?;
            let nrm = match attrs.get("NORMAL").as_usize() {
                Some(a) => read_floats(&json, bin, a, 3)?,
                None => [0.0, 1.0, 0.0].repeat(pos.len() / 3),
            };
            let col = match attrs.get("COLOR_0").as_usize() {
                Some(a) => read_floats(&json, bin, a, 4)?,
                None => [0.6, 0.6, 0.6, 1.0].repeat(pos.len() / 3),
            };
            let first = vertices.len() as u32;
            for v in 0..pos.len() / 3 {
                vertices.push(Vertex {
                    position: [-pos[v * 3], pos[v * 3 + 1], pos[v * 3 + 2]],
                    normal: [-nrm[v * 3], nrm[v * 3 + 1], nrm[v * 3 + 2]],
                    color: [col[v * 4], col[v * 4 + 1], col[v * 4 + 2]],
                    material: mat::PLAIN,
                });
            }
            let idx = match prim.get("indices").as_usize() {
                Some(a) => read_indices(&json, bin, a)?,
                None => (0..(pos.len() / 3) as u32).collect(),
            };
            // Mirroring flips handedness, and so does going from the
            // right-handed glTF frame to the left-handed view/projection:
            // the two cancel, so the original order stays counter-clockwise
            // on screen for outward faces (wgpu's default front face).
            indices.extend(idx.iter().map(|&k| first + k));
        }
        parts.push(Part {
            name,
            translation,
            vertices,
            indices,
        });
    }
    Ok(parts)
}

/// Marks the body's paint and brake-light vertices. Paint is the most common
/// saturated colour; brake lights are bright red vertices at the very back.
pub fn classify_body(vertices: &mut [Vertex]) {
    use std::collections::HashMap;
    let key = |c: [f32; 3]| {
        [
            (c[0] * 1000.0) as i32,
            (c[1] * 1000.0) as i32,
            (c[2] * 1000.0) as i32,
        ]
    };
    let saturation = |c: [f32; 3]| {
        let max = c[0].max(c[1]).max(c[2]);
        let min = c[0].min(c[1]).min(c[2]);
        if max <= 0.0 {
            0.0
        } else {
            (max - min) / max
        }
    };
    let mut counts: HashMap<[i32; 3], usize> = HashMap::new();
    for v in vertices.iter() {
        if saturation(v.color) > 0.5 && v.color.iter().cloned().fold(0.0, f32::max) > 0.15 {
            *counts.entry(key(v.color)).or_default() += 1;
        }
    }
    let Some((&paint, _)) = counts.iter().max_by_key(|(_, &n)| n) else {
        return;
    };
    let min_z = vertices
        .iter()
        .map(|v| v.position[2])
        .fold(f32::MAX, f32::min);
    for v in vertices.iter_mut() {
        let c = v.color;
        if key(c) == paint {
            v.material = mat::PAINT;
        } else if c[0] > 0.9 && c[1] < 0.15 && c[2] < 0.15 && v.position[2] < min_z + 0.15 {
            v.material = mat::BRAKE_LIGHT;
        } else if c[2] > c[0] && c[2] > 0.08 {
            // Bluish dark tints: glass.
            v.material = mat::GLOSS;
        }
    }
}

// ---------------------------------------------------------------------------
// A minimal JSON reader, enough for a glTF header.

#[derive(Debug, Clone)]
pub(crate) enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

static NULL: Json = Json::Null;

impl Json {
    pub fn parse(s: &str) -> Option<Json> {
        let mut p = Parser {
            b: s.as_bytes(),
            i: 0,
        };
        let v = p.value()?;
        Some(v)
    }
    pub fn get(&self, k: &str) -> &Json {
        match self {
            Json::Obj(m) => m
                .iter()
                .find(|(key, _)| key == k)
                .map(|(_, v)| v)
                .unwrap_or(&NULL),
            _ => &NULL,
        }
    }
    pub fn idx(&self, i: usize) -> &Json {
        match self {
            Json::Arr(a) => a.get(i).unwrap_or(&NULL),
            _ => &NULL,
        }
    }
    pub fn count(&self) -> usize {
        match self {
            Json::Arr(a) => a.len(),
            _ => 0,
        }
    }
    pub fn as_f32(&self) -> Option<f32> {
        match self {
            Json::Num(n) => Some(*n as f32),
            _ => None,
        }
    }
    pub fn as_usize(&self) -> Option<usize> {
        match self {
            Json::Num(n) if *n >= 0.0 => Some(*n as usize),
            _ => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Json::Str(s) => Some(s),
            _ => None,
        }
    }
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Json::Bool(b) => Some(*b),
            _ => None,
        }
    }
}

struct Parser<'a> {
    b: &'a [u8],
    i: usize,
}

impl Parser<'_> {
    fn ws(&mut self) {
        while self.i < self.b.len() && (self.b[self.i] as char).is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn value(&mut self) -> Option<Json> {
        self.ws();
        match *self.b.get(self.i)? {
            b'{' => {
                self.i += 1;
                let mut m = Vec::new();
                loop {
                    self.ws();
                    if self.b.get(self.i)? == &b'}' {
                        self.i += 1;
                        return Some(Json::Obj(m));
                    }
                    let Json::Str(k) = self.value()? else {
                        return None;
                    };
                    self.ws();
                    if self.b.get(self.i)? != &b':' {
                        return None;
                    }
                    self.i += 1;
                    let v = self.value()?;
                    m.push((k, v));
                    self.ws();
                    if self.b.get(self.i)? == &b',' {
                        self.i += 1;
                    }
                }
            }
            b'[' => {
                self.i += 1;
                let mut a = Vec::new();
                loop {
                    self.ws();
                    if self.b.get(self.i)? == &b']' {
                        self.i += 1;
                        return Some(Json::Arr(a));
                    }
                    a.push(self.value()?);
                    self.ws();
                    if self.b.get(self.i)? == &b',' {
                        self.i += 1;
                    }
                }
            }
            b'"' => {
                self.i += 1;
                let mut s = String::new();
                loop {
                    let c = *self.b.get(self.i)?;
                    self.i += 1;
                    match c {
                        b'"' => return Some(Json::Str(s)),
                        b'\\' => {
                            let e = *self.b.get(self.i)?;
                            self.i += 1;
                            match e {
                                b'n' => s.push('\n'),
                                b't' => s.push('\t'),
                                b'u' => {
                                    let h = std::str::from_utf8(self.b.get(self.i..self.i + 4)?)
                                        .ok()?;
                                    self.i += 4;
                                    s.push(
                                        char::from_u32(u32::from_str_radix(h, 16).ok()?)
                                            .unwrap_or('?'),
                                    );
                                }
                                other => s.push(other as char),
                            }
                        }
                        _ => {
                            // Copy UTF-8 bytes through unchanged.
                            let start = self.i - 1;
                            let mut end = self.i;
                            while end < self.b.len() && self.b[end] & 0xC0 == 0x80 {
                                end += 1;
                            }
                            s.push_str(std::str::from_utf8(&self.b[start..end]).ok()?);
                            self.i = end;
                        }
                    }
                }
            }
            b't' => {
                self.i += 4;
                Some(Json::Bool(true))
            }
            b'f' => {
                self.i += 5;
                Some(Json::Bool(false))
            }
            b'n' => {
                self.i += 4;
                Some(Json::Null)
            }
            _ => {
                let start = self.i;
                while self.i < self.b.len()
                    && matches!(
                        self.b[self.i],
                        b'-' | b'+' | b'.' | b'e' | b'E' | b'0'..=b'9'
                    )
                {
                    self.i += 1;
                }
                std::str::from_utf8(&self.b[start..self.i])
                    .ok()?
                    .parse()
                    .ok()
                    .map(Json::Num)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn car_model_is_mirrored_into_the_game_frame() {
        let parts = load(include_bytes!("../../../assets/car/F40_Round.glb")).unwrap();
        let get = |n: &str| parts.iter().find(|p| p.name == n).unwrap();
        assert_eq!(parts.len(), 5);
        // Front-left sits on the left (−x) and at the front (+z).
        assert!((get("Wheel_FL").translation[0] + 0.797).abs() < 1e-4);
        assert!(get("Wheel_FL").translation[2] > 1.0);
        assert!(get("Wheel_RR").translation[0] > 0.7);
        let mut body = get("F40_Body").vertices.clone();
        classify_body(&mut body);
        let paint = body.iter().filter(|v| v.material == mat::PAINT).count();
        let brake = body
            .iter()
            .filter(|v| v.material == mat::BRAKE_LIGHT)
            .count();
        assert!(paint > 500, "paint {paint}");
        assert!(brake > 0, "brake {brake}");
        // Winding: outward faces must be counter-clockwise on screen. With
        // left-handed view and projection (an even number of axis flips from
        // world to the screen's x right, y up), that means the numeric cross
        // product (b−a)×(c−a) points away from the outward normal.
        let b = get("F40_Body");
        let mut agree = 0;
        let tris = b.indices.len() / 3;
        for t in b.indices.chunks_exact(3) {
            let p = |i: u32| glam::Vec3::from(b.vertices[i as usize].position);
            let n = (p(t[1]) - p(t[0])).cross(p(t[2]) - p(t[0]));
            if (-n).dot(glam::Vec3::from(b.vertices[t[0] as usize].normal)) > 0.0 {
                agree += 1;
            }
        }
        assert!(agree * 10 > tris * 9, "{agree} of {tris}");
    }
}
