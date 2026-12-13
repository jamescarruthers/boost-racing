// Boost Racing shaders: lit meshes (scenery and cars), sky, blob shadows.
// All colours in here are linear; the surface (or its view) is sRGB.

struct Globals {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    camera: vec4<f32>,        // xyz position, w time
    sun_dir: vec4<f32>,       // xyz towards the sun, w fog density
    sun_color: vec4<f32>,
    horizon: vec4<f32>,
    zenith: vec4<f32>,
    ground: vec4<f32>,        // hemisphere ground bounce colour
    output: vec4<f32>,        // x = 1: encode sRGB here (target is not sRGB)
};

@group(0) @binding(0) var<uniform> g: Globals;

fn encode(c: vec3<f32>) -> vec4<f32> {
    if (g.output.x < 0.5) {
        return vec4<f32>(c, 1.0);
    }
    let x = max(c, vec3<f32>(0.0));
    let lo = x * 12.92;
    let hi = 1.055 * pow(x, vec3<f32>(1.0 / 2.4)) - 0.055;
    return vec4<f32>(select(hi, lo, x <= vec3<f32>(0.0031308)), 1.0);
}

struct VsIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
    @location(3) material: f32,
    // Instance: model matrix columns, then paint colour (w = brake lights on).
    @location(4) m0: vec4<f32>,
    @location(5) m1: vec4<f32>,
    @location(6) m2: vec4<f32>,
    @location(7) m3: vec4<f32>,
    @location(8) tint: vec4<f32>,
};

struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec3<f32>,
    @location(3) @interpolate(flat) material: u32,
    @location(4) @interpolate(flat) brake: f32,
};

@vertex
fn vs_mesh(v: VsIn) -> VsOut {
    let model = mat4x4<f32>(v.m0, v.m1, v.m2, v.m3);
    let world = model * vec4<f32>(v.position, 1.0);
    var o: VsOut;
    o.clip = g.view_proj * world;
    o.world = world.xyz;
    o.normal = (model * vec4<f32>(v.normal, 0.0)).xyz;
    let mat = u32(v.material + 0.5);
    o.material = mat;
    o.color = select(v.color, v.tint.rgb, mat == 1u);
    o.brake = v.tint.w;
    return o;
}

fn hash2(p: vec2<f32>) -> f32 {
    let q = fract(p * vec2<f32>(0.1031, 0.1030));
    let r = q + dot(q, q.yx + 33.33);
    return fract((r.x + r.y) * r.x);
}

fn value_noise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash2(i);
    let b = hash2(i + vec2<f32>(1.0, 0.0));
    let c = hash2(i + vec2<f32>(0.0, 1.0));
    let d = hash2(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

fn fog_color(dir: vec3<f32>) -> vec3<f32> {
    let s = max(dot(dir, g.sun_dir.xyz), 0.0);
    return g.horizon.rgb + g.sun_color.rgb * 0.18 * pow(s, 8.0);
}

fn apply_fog(color: vec3<f32>, world: vec3<f32>) -> vec3<f32> {
    let d = world - g.camera.xyz;
    let dist = length(d);
    let f = 1.0 - exp(-pow(dist * g.sun_dir.w, 1.6));
    return mix(color, fog_color(d / max(dist, 0.001)), clamp(f, 0.0, 1.0));
}

@fragment
fn fs_mesh(i: VsOut) -> @location(0) vec4<f32> {
    var n = normalize(i.normal);
    let view_vec = g.camera.xyz - i.world;
    let dist = length(view_vec);
    let view_dir = view_vec / max(dist, 0.001);
    // Scenery and the car are drawn without culling: light the side we see.
    if (dot(n, view_dir) < 0.0 && i.material != 3u && i.material != 4u) {
        n = -n;
    }
    var albedo = i.color;

    // Procedural detail on the ground, faded out with distance.
    let detail = clamp(1.0 - dist / 160.0, 0.0, 1.0);
    if (i.material == 3u) {
        let p = i.world.xz;
        let big = value_noise(p * 0.04) - 0.5;
        let mid = value_noise(p * 0.5) - 0.5;
        let fine = value_noise(p * 4.0) - 0.5;
        // Mowing stripes, 8 m wide, with soft edges.
        let stripe = (smoothstep(0.42, 0.58, abs(fract((p.x + p.y) / 16.0) - 0.5) * 2.0) - 0.5) * 0.09;
        albedo = albedo * (1.0 + big * 0.3 + stripe + (mid * 0.16 + fine * 0.14) * detail);
    } else if (i.material == 4u) {
        let p = i.world.xz;
        let big = value_noise(p * 0.07) - 0.5;
        let grain = value_noise(p * 7.0) - 0.5;
        let mid = value_noise(p * 1.1) - 0.5;
        let fine_fade = clamp(1.0 - dist / 45.0, 0.0, 1.0);
        albedo = albedo * (1.0 + big * 0.16 + mid * 0.12 * detail + grain * 0.2 * fine_fade);
    }

    let l = g.sun_dir.xyz;
    let ndl = dot(n, l);
    let wrap = max(ndl * 0.8 + 0.2, 0.0);
    let hemi = mix(g.ground.rgb, g.zenith.rgb * 0.9 + vec3<f32>(0.08), n.y * 0.5 + 0.5);
    var color = albedo * (g.sun_color.rgb * wrap + hemi * 0.75);

    // Highlights on paint and glass.
    if (i.material == 1u || i.material == 5u || i.material == 2u) {
        let h = normalize(l + view_dir);
        let spec = pow(max(dot(n, h), 0.0), select(40.0, 90.0, i.material == 5u));
        let fres = pow(1.0 - max(dot(n, view_dir), 0.0), 4.0);
        color = color + g.sun_color.rgb * spec * select(0.35, 0.8, i.material == 5u) * step(0.0, ndl);
        color = color + fog_color(reflect(-view_dir, n)) * fres * 0.25;
    }
    if (i.material == 2u) {
        color = color + albedo * select(0.25, 3.0, i.brake > 0.5);
    }
    color = apply_fog(color, i.world);
    return encode(color);
}

// --- Sky: one full-screen triangle, drawn first without depth. ---

struct SkyOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) ndc: vec2<f32>,
};

@vertex
fn vs_sky(@builtin(vertex_index) vi: u32) -> SkyOut {
    let x = f32(i32(vi) / 2) * 4.0 - 1.0;
    let y = f32(i32(vi) % 2) * 4.0 - 1.0;
    var o: SkyOut;
    o.clip = vec4<f32>(x, y, 0.0, 1.0);
    o.ndc = vec2<f32>(x, y);
    return o;
}

@fragment
fn fs_sky(i: SkyOut) -> @location(0) vec4<f32> {
    let far = g.inv_view_proj * vec4<f32>(i.ndc, 0.0001, 1.0);
    let dir = normalize(far.xyz / far.w - g.camera.xyz);
    let up = max(dir.y, 0.0);
    var color = mix(g.horizon.rgb, g.zenith.rgb, pow(up, 0.55));
    // Below the horizon (rarely seen): fade to a darker haze.
    color = mix(color, g.horizon.rgb * 0.8, clamp(-dir.y * 4.0, 0.0, 1.0));
    let s = max(dot(dir, g.sun_dir.xyz), 0.0);
    color = color + g.sun_color.rgb * (0.25 * pow(s, 12.0) + 0.6 * pow(s, 400.0) + 4.0 * smoothstep(0.9995, 0.9998, s));
    return encode(color);
}

// --- Blob shadows: alpha-blended quads on the ground. ---

struct ShadowIn {
    @location(0) position: vec3<f32>,
    @location(1) uv: vec2<f32>,
};

struct ShadowOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_shadow(v: ShadowIn) -> ShadowOut {
    var o: ShadowOut;
    o.clip = g.view_proj * vec4<f32>(v.position, 1.0);
    o.uv = v.uv;
    return o;
}

@fragment
fn fs_shadow(i: ShadowOut) -> @location(0) vec4<f32> {
    // Rounded-rectangle falloff: dark under the car, soft at the edges.
    let q = abs(i.uv);
    let d = length(max(q - vec2<f32>(0.55, 0.7), vec2<f32>(0.0))) / 0.45;
    let a = (1.0 - smoothstep(0.0, 1.0, d)) * 0.62;
    return vec4<f32>(0.0, 0.0, 0.0, a);
}
