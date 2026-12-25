// Montre la lumière en direct, avec la profondeur de la scène, pour que l'aperçu
// d'une pose passe derrière ce qui le cache.

struct Show {
    view_projection: mat4x4<f32>,
    eye: vec4<f32>,
    forward: vec4<f32>,
    right: vec4<f32>,
    up: vec4<f32>,
    // Taille de l'image calculée, puis de la fenêtre.
    size: vec4<f32>,
}

struct Pixel {
    point: vec3<f32>,
    id: u32,
    light: vec3<f32>,
    count: f32,
    tint: vec3<f32>,
    moment: f32,
}

struct Guide {
    normal: u32,
    id: u32,
    reach: f32,
    first: f32,
}

@group(0) @binding(0) var<uniform> show: Show;
@group(0) @binding(1) var<storage, read> pixels: array<Pixel>;
@group(0) @binding(2) var<storage, read> guides: array<Guide>;
@group(0) @binding(3) var<storage, read> light: array<vec4<f32>>;

@vertex
fn vertex(@builtin(vertex_index) index: u32) -> @builtin(position) vec4<f32> {
    let x = f32(i32(index & 1u) * 4 - 1);
    let y = f32(i32(index >> 1u) * 4 - 1);
    return vec4<f32>(x, y, 0.5, 1.0);
}

struct Output {
    @location(0) color: vec4<f32>,
    @builtin(frag_depth) depth: f32,
}

fn slot(at: vec2<f32>) -> u32 {
    let p = vec2<u32>(clamp(at, vec2<f32>(0.0), show.size.xy - 1.0));
    return p.y * u32(show.size.x) + p.x;
}

fn colour(at: vec2<f32>) -> vec3<f32> {
    let i = slot(at);
    return min(pixels[i].tint * light[i].xyz, vec3<f32>(1.0));
}

@fragment
fn fragment(@builtin(position) position: vec4<f32>) -> Output {
    let part = position.xy / show.size.zw;
    let at = part * show.size.xy - 0.5;
    let corner = floor(at);
    let f = at - corner;
    let top = mix(colour(corner), colour(corner + vec2<f32>(1.0, 0.0)), f.x);
    let bottom = mix(colour(corner + vec2<f32>(0.0, 1.0)), colour(corner + 1.0), f.x);
    var out: Output;
    out.color = vec4<f32>(mix(top, bottom, f.y), 1.0);
    let look = show.forward.xyz + (2.0 * part.x - 1.0) * show.right.xyz
        + (1.0 - 2.0 * part.y) * show.up.xyz;
    let first = min(guides[slot(round(at))].first, 700.0);
    let clip = show.view_projection * vec4<f32>(show.eye.xyz + first * look, 1.0);
    out.depth = clamp(clip.z / clip.w, 0.0, 1.0);
    return out;
}
