@group(0) @binding(0) var image: texture_2d<f32>;
@group(0) @binding(1) var smooth_image: sampler;

struct Corner {
    @builtin(position) position: vec4<f32>,
    @location(0) at: vec2<f32>,
}

// Un seul triangle, qui dépasse de l'écran.
@vertex
fn vertex(@builtin(vertex_index) index: u32) -> Corner {
    let x = f32(i32(index & 1u) * 4 - 1);
    let y = f32(i32(index >> 1u) * 4 - 1);
    return Corner(vec4<f32>(x, y, 0.5, 1.0), vec2<f32>(0.5 + 0.5 * x, 0.5 - 0.5 * y));
}

@fragment
fn fragment(corner: Corner) -> @location(0) vec4<f32> {
    return textureSampleLevel(image, smooth_image, corner.at, 0.0);
}
