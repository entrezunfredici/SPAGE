struct Globals {
    view_projection: mat4x4<f32>,
    // Direction unitaire vers le soleil, puis côté d'un pixel des ombres, en m
    // (0 : pas d'ombres).
    sun: vec4<f32>,
    // La scène vue du soleil.
    light: mat4x4<f32>,
};

@group(0) @binding(0) var<uniform> globals: Globals;
@group(0) @binding(1) var shadows: texture_depth_2d;
@group(0) @binding(2) var nearer: sampler_comparison;

struct Input {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    // Transformation de l'objet, par colonnes, puis sa couleur.
    @location(2) m0: vec4<f32>,
    @location(3) m1: vec4<f32>,
    @location(4) m2: vec4<f32>,
    @location(5) m3: vec4<f32>,
    // `a` : 0 corps, 0,25 morceau d'un objet, 1 damier du sol, 2 texte sans éclairage, 3 aperçu en trame,
    // négatif : corps transparent d'opacité `-a`, ou sans éclairage, d'opacité `-a - 1`.
    @location(6) color: vec4<f32>,
};

struct Output {
    @builtin(position) clip: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) world: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) local: vec3<f32>,
};

@vertex
fn vertex(input: Input) -> Output {
    let model = mat4x4<f32>(input.m0, input.m1, input.m2, input.m3);
    let world = model * vec4<f32>(input.position, 1.0);
    // Échelles non uniformes : diviser par le carré des échelles.
    let scale = vec3<f32>(
        dot(input.m0.xyz, input.m0.xyz),
        dot(input.m1.xyz, input.m1.xyz),
        dot(input.m2.xyz, input.m2.xyz),
    );
    let normal = mat3x3<f32>(input.m0.xyz, input.m1.xyz, input.m2.xyz) * (input.normal / scale);
    var out: Output;
    out.clip = globals.view_projection * world;
    out.normal = normal;
    out.world = world.xyz;
    out.color = input.color;
    out.local = input.position;
    return out;
}

// Image vue du soleil : seuls les corps opaques (`a` de 0 à 0,5) y sont.
@vertex
fn shade_caster(input: Input) -> @builtin(position) vec4<f32> {
    if (input.color.a < 0.0 || input.color.a > 0.5) {
        return vec4<f32>(2.0, 2.0, 2.0, 1.0);
    }
    let model = mat4x4<f32>(input.m0, input.m1, input.m2, input.m3);
    return globals.light * (model * vec4<f32>(input.position, 1.0));
}

// Part du soleil qui arrive en ce point, de 0 à 1.
fn sunlit(world: vec3<f32>, normal: vec3<f32>) -> f32 {
    let texel = globals.sun.w;
    if (texel == 0.0) {
        return 1.0;
    }
    // Un peu devant la face, pour qu'elle ne se fasse pas d'ombre à elle-même.
    let seen = globals.light * vec4<f32>(world + 2.0 * texel * normal, 1.0);
    if (max(abs(seen.x), abs(seen.y)) >= 1.0) {
        return 1.0;
    }
    let at = vec2<f32>(0.5 + 0.5 * seen.x, 0.5 - 0.5 * seen.y);
    let pixel = 1.0 / vec2<f32>(textureDimensions(shadows));
    // Plus loin que tous les corps : comparé à la limite de l'image.
    let depth = clamp(seen.z, 0.0, 0.99999);
    var sum = 0.0;
    for (var i = -1; i <= 1; i++) {
        for (var j = -1; j <= 1; j++) {
            let beside = at + pixel * vec2<f32>(f32(i), f32(j));
            sum += textureSampleCompareLevel(shadows, nearer, beside, depth);
        }
    }
    return sum / 9.0;
}

@fragment
fn fragment(input: Output) -> @location(0) vec4<f32> {
    let normal = normalize(input.normal);
    let facing = max(dot(normal, globals.sun.xyz), 0.0);
    // Les couleurs sont données en sRVB ; l'éclairage se calcule en linéaire.
    var color = pow(input.color.rgb, vec3<f32>(2.2));
    if (input.color.a < -1.0) {
        return vec4<f32>(color, -input.color.a - 1.0);
    }
    if (input.color.a > 2.5) {
        // Un pixel sur deux : on voit à travers l'aperçu.
        let cell = u32(input.clip.x) + u32(input.clip.y);
        if (cell % 2u == 0u) {
            discard;
        }
        // Clair et sans ombrage, pour ressortir sur le décor.
        return vec4<f32>(mix(color, vec3<f32>(1.0), 0.55), 1.0);
    } else if (input.color.a > 1.5) {
        return vec4<f32>(color, 1.0);
    }
    if (input.color.a > 0.5 && input.color.a < 1.5) {
        // Damier d'un mètre.
        let cell = floor(input.world.x) + floor(input.world.y);
        let even = abs(cell - 2.0 * floor(cell / 2.0)) < 0.5;
        color = color * select(0.8, 1.0, even);
    } else if (input.color.a >= 0.0 && input.color.a < 0.1) {
        // Une bande sombre rend la rotation visible.
        if (abs(input.local.x) < 0.12 && input.local.z > 0.0) {
            color = color * 0.55;
        }
    }
    let diffuse = facing * sunlit(input.world, normal);
    let opacity = select(1.0, -input.color.a, input.color.a < 0.0);
    return vec4<f32>(color * (0.35 + 0.65 * diffuse), opacity);
}
