// Parcours de la lumière sur la carte graphique : même modèle que `physics-optics`,
// en `f32`. Toute différence de règle avec `scene.rs` est notée ici.

struct Params {
    eye: vec4<f32>,
    forward: vec4<f32>,
    right: vec4<f32>,
    up: vec4<f32>,
    // Direction du soleil, cosinus de son demi-angle.
    sun: vec4<f32>,
    // Luminances rouge, verte, bleue ; `sun_light.w` : angle solide du soleil.
    sun_light: vec4<f32>,
    sky: vec4<f32>,
    // Largeur, hauteur, première passe, nombre de passes.
    size: vec4<u32>,
    // Première ligne ; pièces sans limite, en tête ; arbre des autres : première case
    // de `numbers` et nombre de boîtes (`zones.rs`).
    span: vec4<u32>,
}

struct Piece {
    // Centre, rayon de la boule qui contient la pièce (négatif : sans limite).
    center: vec4<f32>,
    rotation: vec4<f32>,
    // Demi-hauteur et rayon ; maillage : première case et nombre de boîtes de son arbre.
    size: vec4<f32>,
    // Forme, première case de `numbers`, nombre de faces, corps.
    kind: vec4<u32>,
}

struct Body {
    // Indice, puis absorption, extinction ou part réfléchie, par couleur.
    index: vec4<f32>,
    second: vec4<f32>,
    rotation: vec4<f32>,
    // Pentes des facettes le long du brossage et en travers.
    finish: vec4<f32>,
    kind: vec4<u32>,
}

@group(0) @binding(0) var<uniform> params: Params;
@group(0) @binding(1) var<storage, read> pieces: array<Piece>;
@group(0) @binding(2) var<storage, read> bodies: array<Body>;
@group(0) @binding(3) var<storage, read> numbers: array<vec4<f32>>;
@group(0) @binding(4) var<storage, read_write> total: array<vec4<f32>>;

const SPHERE = 0u;
const CYLINDER = 1u;
const FACES = 2u;
const MESH = 3u;
const TRANSPARENT = 0u;
const METAL = 1u;
const MATTE = 2u;
const NOTHING = 0xffffffffu;
const FAR = 1e30;
const PI = 3.14159265;
// Le processeur va jusqu'à 1000 rencontres ; au-delà de celles-ci, le rayon est noir.
const MAX_EVENTS = 64u;

var<private> state: u32;

fn hash(value: u32) -> u32 {
    let x = value * 747796405u + 2891336453u;
    let word = ((x >> ((x >> 28u) + 4u)) ^ x) * 277803737u;
    return (word >> 22u) ^ word;
}

// Dans ]0, 1[.
fn uniform_draw() -> f32 {
    state = state * 747796405u + 2891336453u;
    let word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (f32(((word >> 22u) ^ word) >> 9u) + 0.5) / 8388608.0;
}

fn turn(q: vec4<f32>, v: vec3<f32>) -> vec3<f32> {
    let t = 2.0 * cross(q.xyz, v);
    return v + q.w * t + cross(q.xyz, t);
}

fn turn_back(q: vec4<f32>, v: vec3<f32>) -> vec3<f32> {
    return turn(vec4<f32>(-q.xyz, q.w), v);
}

fn perpendicular(v: vec3<f32>) -> vec3<f32> {
    let axis = select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 1.0, 0.0), abs(v.x) > 0.7);
    return normalize(cross(v, axis));
}

// Écart sous lequel deux surfaces sont confondues : 200 000 fois celui du processeur.
fn skin_at(p: vec3<f32>) -> f32 {
    return 2e-5 * (1.0 + max(abs(p.x), max(abs(p.y), abs(p.z))));
}

struct Span {
    enter: f32,
    exit: f32,
    // Face d'entrée et de sortie.
    first: u32,
    last: u32,
}

const EMPTY = Span(FAR, -FAR, 0u, 0u);

fn round_span(o: vec3<f32>, d: vec3<f32>, radius: f32) -> Span {
    let along = dot(o, d);
    let nearest = o - along * d;
    let square = radius * radius - dot(nearest, nearest);
    if square <= 0.0 {
        return EMPTY;
    }
    let half = sqrt(square);
    return Span(-along - half, -along + half, 0u, 0u);
}

// Portion de la droite dans la pièce qui contient l'instant `after`, ou la suivante.
fn span_of(piece: Piece, origin: vec3<f32>, direction: vec3<f32>, after: f32) -> Span {
    let from_center = origin - piece.center.xyz;
    let reach = piece.center.w;
    if reach >= 0.0 {
        let along = dot(from_center, direction);
        let nearest = from_center - along * direction;
        if dot(nearest, nearest) > reach * reach || reach - along < after {
            return EMPTY;
        }
    }
    let kind = piece.kind.x;
    if kind == SPHERE {
        return round_span(from_center, direction, piece.size.y);
    }
    let o = turn_back(piece.rotation, from_center);
    let d = turn_back(piece.rotation, direction);
    var span = Span(-FAR, FAR, 0u, 0u);
    if kind == CYLINDER {
        let speed = length(d.xy);
        if speed < 1e-6 {
            if length(o.xy) >= piece.size.y {
                return EMPTY;
            }
        } else {
            let wall = round_span(vec3<f32>(o.xy, 0.0), vec3<f32>(d.xy / speed, 0.0), piece.size.y);
            span = Span(wall.enter / speed, wall.exit / speed, 0u, 0u);
        }
        if abs(d.z) < 1e-9 {
            if abs(o.z) >= piece.size.x {
                return EMPTY;
            }
        } else {
            let a = (-piece.size.x - o.z) / d.z;
            let b = (piece.size.x - o.z) / d.z;
            if min(a, b) > span.enter {
                span.enter = min(a, b);
                span.first = 1u;
            }
            if max(a, b) < span.exit {
                span.exit = max(a, b);
                span.last = 1u;
            }
        }
        return span;
    }
    let first = piece.kind.y;
    if kind == FACES {
        for (var i = first; i < first + piece.kind.z; i++) {
            let face = numbers[i];
            let slope = dot(d, face.xyz);
            let height = dot(o, face.xyz) - face.w;
            if slope == 0.0 {
                if height > 0.0 {
                    return EMPTY;
                }
                continue;
            }
            let t = -height / slope;
            if slope < 0.0 {
                if t > span.enter {
                    span.enter = t;
                    span.first = i;
                }
            } else if t < span.exit {
                span.exit = t;
                span.last = i;
            }
            if span.enter >= span.exit {
                return EMPTY;
            }
        }
        return span;
    }
    // Triangles : première entrée et première sortie après `after`.
    var enter = FAR;
    var exit = FAR;
    let tree = u32(piece.size.z);
    let boxes = u32(piece.size.w);
    let safe = select(d, vec3<f32>(1e-20), abs(d) < vec3<f32>(1e-20));
    var node = 0u;
    // Sans arbre : tous les triangles, comme une seule feuille.
    var i = first;
    var end = select(first, first + 4u * piece.kind.z, boxes == 0u);
    loop {
        if i >= end {
            if node >= boxes {
                break;
            }
            let low = numbers[tree + 2u * node];
            let high = numbers[tree + 2u * node + 1u];
            let one = (low.xyz - o) / safe;
            let two = (high.xyz - o) / safe;
            let near = min(one, two);
            let far = max(one, two);
            let into = max(near.x, max(near.y, near.z));
            let out = min(far.x, min(far.y, far.z));
            if into > out || out <= after || into > min(enter, exit) {
                node = u32(low.w);
                continue;
            }
            node += 1u;
            // Une feuille : huit fois le premier triangle, plus leur nombre.
            let leaf = u32(high.w);
            i = first + 4u * (leaf / 8u);
            end = i + 4u * (leaf % 8u);
            continue;
        }
        let k = i;
        i += 4u;
        let a = numbers[k].xyz;
        let ab = numbers[k + 1u].xyz;
        let ac = numbers[k + 2u].xyz;
        let p = cross(d, ac);
        let determinant = dot(ab, p);
        if determinant == 0.0 {
            continue;
        }
        let s = (o - a) / determinant;
        let q = cross(s, ab);
        let u = dot(s, p);
        let v = dot(d, q);
        let t = dot(ac, q);
        if u < 0.0 || v < 0.0 || u + v > 1.0 || t <= after {
            continue;
        }
        if dot(numbers[k + 3u].xyz, d) < 0.0 {
            if t < enter {
                enter = t;
                span.first = k + 3u;
            }
        } else if t < exit {
            exit = t;
            span.last = k + 3u;
        }
    }
    if exit < enter {
        return Span(-FAR, exit, span.first, span.last);
    }
    if enter == FAR {
        return EMPTY;
    }
    // La sortie qui suit cette entrée est au-delà : sa place exacte ne sert pas.
    return Span(enter, FAR, span.first, span.last);
}

fn normal_at(piece: Piece, point: vec3<f32>, face: u32) -> vec3<f32> {
    let from_center = point - piece.center.xyz;
    if piece.kind.x == SPHERE {
        return normalize(from_center);
    }
    var normal = numbers[face].xyz;
    if piece.kind.x == CYLINDER {
        let p = turn_back(piece.rotation, from_center);
        normal = vec3<f32>(normalize(p.xy + vec2<f32>(1e-30, 0.0)), 0.0);
        if face == 1u {
            normal = vec3<f32>(0.0, 0.0, sign(p.z));
        }
    }
    return normalize(turn(piece.rotation, normal));
}

// Parcours des pièces qu'un rayon peut toucher : celles sans limite, puis celles des
// boîtes traversées. Une boîte évitée fait sauter tout ce qu'elle contient.
struct Walk {
    origin: vec3<f32>,
    inverse: vec3<f32>,
    // Une boîte quittée avant cet instant ne compte pas.
    after: f32,
    node: u32,
    // Pièces en cours.
    piece: u32,
    end: u32,
}

fn walk(origin: vec3<f32>, direction: vec3<f32>, after: f32) -> Walk {
    // Jamais zéro : `0 × ∞` n'aurait pas de valeur.
    let safe = select(direction, vec3<f32>(1e-20), abs(direction) < vec3<f32>(1e-20));
    return Walk(origin, 1.0 / safe, after, 0u, 0u, params.span.y);
}

// Pièce suivante, ou NOTHING. Les boîtes atteintes après `limit` sont évitées.
fn advance(walk: ptr<function, Walk>, limit: f32) -> u32 {
    while (*walk).piece >= (*walk).end {
        if (*walk).node >= params.span.w {
            return NOTHING;
        }
        let row = params.span.z + 2u * (*walk).node;
        let low = numbers[row];
        let high = numbers[row + 1u];
        let a = (low.xyz - (*walk).origin) * (*walk).inverse;
        let b = (high.xyz - (*walk).origin) * (*walk).inverse;
        let near = min(a, b);
        let far = max(a, b);
        let enter = max(near.x, max(near.y, near.z));
        let exit = min(far.x, min(far.y, far.z));
        if enter > exit || exit <= (*walk).after || enter > limit {
            (*walk).node = u32(low.w);
            continue;
        }
        (*walk).node += 1u;
        // Une feuille : huit fois la première pièce, plus leur nombre.
        let leaf = u32(high.w);
        (*walk).piece = leaf / 8u;
        (*walk).end = leaf / 8u + leaf % 8u;
    }
    (*walk).piece += 1u;
    return (*walk).piece - 1u;
}

struct Crossing {
    // Corps où se trouve le départ, et corps rencontré ; NOTHING : milieu ambiant.
    here: u32,
    beyond: u32,
    t: f32,
    normal: vec3<f32>,
}

// Corps de plus petit numéro qui contient l'instant `t`.
fn medium_after(origin: vec3<f32>, direction: vec3<f32>, t: f32, skin: f32) -> u32 {
    var found = NOTHING;
    var path = walk(origin, direction, t + skin);
    for (var i = advance(&path, t + skin); i != NOTHING; i = advance(&path, t + skin)) {
        let body = pieces[i].kind.w;
        if body < found {
            let span = span_of(pieces[i], origin, direction, t + skin);
            if span.enter <= t + skin && span.exit > t + skin {
                found = body;
            }
        }
    }
    return found;
}

fn next(origin: vec3<f32>, direction: vec3<f32>) -> Crossing {
    let skin = skin_at(origin);
    var hit = Crossing(NOTHING, NOTHING, FAR, vec3<f32>(0.0));
    var piece = 0u;
    var face = 0u;
    var path = walk(origin, direction, skin);
    for (var i = advance(&path, hit.t + skin); i != NOTHING; i = advance(&path, hit.t + skin)) {
        let span = span_of(pieces[i], origin, direction, skin);
        let body = pieces[i].kind.w;
        if span.enter > span.exit || span.exit <= skin {
            continue;
        }
        if span.enter <= skin {
            hit.here = min(hit.here, body);
        } else if span.enter < hit.t - skin || (span.enter < hit.t + skin && body < hit.beyond) {
            hit.t = span.enter;
            hit.beyond = body;
            piece = i;
            face = span.first;
        }
    }
    if hit.here != NOTHING && bodies[hit.here].kind.x == TRANSPARENT {
        // Dans un corps transparent : sa sortie, ou l'entrée dans un corps de plus
        // petit numéro, qui l'emporte.
        hit.t = FAR;
        hit.beyond = NOTHING;
        var leaving = true;
        path = walk(origin, direction, skin);
        for (var i = advance(&path, hit.t); i != NOTHING; i = advance(&path, hit.t)) {
            let body = pieces[i].kind.w;
            if body > hit.here {
                continue;
            }
            let span = span_of(pieces[i], origin, direction, skin);
            if span.enter > span.exit || span.exit <= skin {
                continue;
            }
            if body == hit.here && span.enter <= skin && span.exit < hit.t {
                hit.t = span.exit;
                piece = i;
                face = span.last;
                leaving = true;
            } else if body < hit.here && span.enter > skin && span.enter < hit.t {
                hit.t = span.enter;
                hit.beyond = body;
                piece = i;
                face = span.first;
                leaving = false;
            }
        }
        if leaving && hit.t < FAR {
            hit.beyond = medium_after(origin, direction, hit.t, skin);
        }
    }
    if hit.t < FAR {
        let normal = normal_at(pieces[piece], origin + hit.t * direction, face);
        hit.normal = select(normal, -normal, dot(normal, direction) > 0.0);
    }
    return hit;
}

// Vrai si rien n'arrête la lumière dans cette direction.
fn open_sky(origin: vec3<f32>, direction: vec3<f32>) -> bool {
    let skin = skin_at(origin);
    var path = walk(origin, direction, skin);
    for (var i = advance(&path, FAR); i != NOTHING; i = advance(&path, FAR)) {
        let span = span_of(pieces[i], origin, direction, skin);
        if span.enter <= span.exit && span.exit > skin {
            return false;
        }
    }
    return true;
}

// Racine de partie réelle positive, sans perte de précision ; `z.y` positif ou nul.
fn complex_sqrt(z: vec2<f32>) -> vec2<f32> {
    let modulus = length(z);
    if modulus == 0.0 {
        return vec2<f32>(0.0);
    }
    if z.x >= 0.0 {
        let re = sqrt(0.5 * (modulus + z.x));
        return vec2<f32>(re, 0.5 * z.y / re);
    }
    let im = sqrt(0.5 * (modulus - z.x));
    return vec2<f32>(0.5 * z.y / im, im);
}

fn contrast(a: vec2<f32>, b: vec2<f32>) -> f32 {
    return dot(a - b, a - b) / dot(a + b, a + b);
}

// Fresnel, moyenne des deux polarisations.
fn mirror(cosine: f32, before: f32, index: f32, extinction: f32) -> f32 {
    let square = vec2<f32>(index * index - extinction * extinction, 2.0 * index * extinction);
    let tangential = before * before * (1.0 - cosine * cosine);
    let through = complex_sqrt(vec2<f32>(square.x - tangential, square.y));
    let s = contrast(vec2<f32>(before * cosine, 0.0), through);
    let p = contrast(square * cosine, through * before);
    return 0.5 * (s + p);
}

struct Facets {
    axes: mat3x3<f32>,
    finish: vec2<f32>,
    viewer: vec3<f32>,
    // Indice du milieu, indice et extinction du métal.
    optics: vec3<f32>,
}

fn facets_at(direction: vec3<f32>, normal: vec3<f32>, body: u32, optics: vec3<f32>) -> Facets {
    let rotation = bodies[body].rotation;
    var along = turn(rotation, vec3<f32>(1.0, 0.0, 0.0));
    along -= dot(along, normal) * normal;
    if dot(along, along) < 0.01 {
        along = turn(rotation, vec3<f32>(0.0, 0.0, 1.0));
        along -= dot(along, normal) * normal;
    }
    along = normalize(along);
    let axes = mat3x3<f32>(along, cross(normal, along), normal);
    var viewer = -direction * axes;
    viewer.z = max(viewer.z, 1e-5);
    return Facets(axes, bodies[body].finish.xy, viewer, optics);
}

fn hidden(finish: vec2<f32>, w: vec3<f32>) -> f32 {
    let slope = finish * w.xy / w.z;
    return 0.5 * (sqrt(1.0 + dot(slope, slope)) - 1.0);
}

fn facet_mirror(f: Facets, m: vec3<f32>) -> f32 {
    return mirror(clamp(dot(f.viewer, m), 0.0, 1.0), f.optics.x, f.optics.y, f.optics.z);
}

// Direction renvoyée et probabilité ; nulle si le rayon est perdu.
fn facet_scatter(f: Facets) -> vec4<f32> {
    let v = f.viewer;
    let up = normalize(vec3<f32>(f.finish * v.xy, v.z));
    var first = vec3<f32>(1.0, 0.0, 0.0);
    if dot(up.xy, up.xy) > 1e-12 {
        first = normalize(vec3<f32>(-up.y, up.x, 0.0));
    }
    let second = cross(up, first);
    let radius = sqrt(uniform_draw());
    let angle = 2.0 * PI * uniform_draw();
    let x = radius * cos(angle);
    let edge = sqrt(max(1.0 - x * x, 0.0));
    let y = mix(edge, radius * sin(angle), 0.5 * (1.0 + up.z));
    let z = sqrt(max(1.0 - x * x - y * y, 0.0));
    let n = x * first + y * second + z * up;
    let m = normalize(vec3<f32>(f.finish * n.xy, max(n.z, 1e-6)));
    let out = reflect(-v, m);
    if out.z <= 1e-6 {
        return vec4<f32>(0.0);
    }
    let seen = 1.0 + hidden(f.finish, v);
    let chance = facet_mirror(f, m) * seen / (seen + hidden(f.finish, out));
    return vec4<f32>(normalize(f.axes * out), chance);
}

// Part renvoyée par stéradian vers `w`, cosinus compris, et densité du tirage.
fn facet_toward(f: Facets, toward: vec3<f32>) -> vec2<f32> {
    let w = toward * f.axes;
    if w.z <= 0.0 {
        return vec2<f32>(0.0);
    }
    let m = normalize(f.viewer + w);
    let slope = m.xy / f.finish;
    let square = dot(slope, slope) + m.z * m.z;
    let density = 1.0 / (PI * f.finish.x * f.finish.y * square * square);
    let facets = density / (4.0 * f.viewer.z);
    let seen = 1.0 + hidden(f.finish, f.viewer);
    return vec2<f32>(facets * facet_mirror(f, m) / (seen + hidden(f.finish, w)), facets / seen);
}

// Un solide transparent posé ne colle pas à son support : un film d'air les sépare.
fn filmed(hit: Crossing) -> bool {
    return hit.here != NOTHING && bodies[hit.here].kind.y != 0u
        && hit.beyond != NOTHING && bodies[hit.beyond].kind.x != TRANSPARENT;
}

// Direction renvoyée par une surface mate, également dans toutes les directions.
fn lambert(normal: vec3<f32>) -> vec3<f32> {
    let z = 2.0 * uniform_draw() - 1.0;
    let angle = 2.0 * PI * uniform_draw();
    let r = sqrt(max(1.0 - z * z, 0.0));
    let out = normal + vec3<f32>(r * cos(angle), r * sin(angle), z);
    return select(normal, normalize(out), dot(out, out) > 1e-8);
}

struct Film {
    direction: vec3<f32>,
    kept: vec3<f32>,
}

// Depuis le film d'air, la lumière d'une surface mate rentre dans le corps d'indice
// `index`, après d'éventuels retours sur elle (quatre au plus, le processeur sans limite).
fn through_film(out: vec3<f32>, normal: vec3<f32>, index: f32, albedo: vec3<f32>) -> Film {
    var direction = out;
    var kept = vec3<f32>(1.0);
    for (var back = 0u; back < 4u; back++) {
        let cosine = clamp(dot(direction, normal), 0.0, 1.0);
        if uniform_draw() >= mirror(cosine, 1.0, index, 0.0) {
            break;
        }
        kept *= albedo;
        direction = lambert(normal);
    }
    return Film(refract(direction, -normal, 1.0 / index), kept);
}

fn toward_sun() -> vec3<f32> {
    let z = 1.0 - uniform_draw() * params.sun_light.w / (2.0 * PI);
    let angle = 2.0 * PI * uniform_draw();
    let side = perpendicular(params.sun.xyz);
    let across = cos(angle) * side + sin(angle) * cross(params.sun.xyz, side);
    return normalize(z * params.sun.xyz + sqrt(max(1.0 - z * z, 0.0)) * across);
}

// Part de lumière portée par le parcours, et nombre de pertes déjà comptées ainsi.
var<private> weight: f32;
var<private> losses: u32;

// Perte d'une surface qui renvoie la part `kept` : la première, et les faibles,
// allègent le parcours au lieu de l'arrêter au hasard comme sur le processeur. Même
// moyenne, moins de bruit. Faux si le parcours s'arrête.
fn survives(kept: f32) -> bool {
    if losses == 0u || kept > 0.5 {
        losses += select(1u, 0u, kept > 0.5);
        weight *= kept;
        return kept > 0.0;
    }
    return uniform_draw() < kept;
}

// Luminance reçue pour une couleur : voir `Scene::radiance` et `Scene::walk`.
fn radiance(eye: vec3<f32>, look: vec3<f32>, colour: u32) -> f32 {
    var origin = eye;
    var direction = look;
    var lit = 0.0;
    // Part du soleil déjà comptée par visée depuis le dernier départ.
    var rough = false;
    var last: Facets;
    var counted = 0.0;
    let solid = params.sun_light.w;
    weight = 1.0;
    losses = 0u;
    for (var event = 0u; event < MAX_EVENTS; event++) {
        let hit = next(origin, direction);
        var inside = 1.0;
        if hit.here != NOTHING {
            if bodies[hit.here].kind.x != TRANSPARENT {
                return lit;
            }
            inside = bodies[hit.here].index[colour];
            let absorption = bodies[hit.here].second[colour];
            weight *= exp(-absorption * min(hit.t, 1e6));
        }
        if hit.t >= FAR {
            var sun = 0.0;
            if dot(direction, params.sun.xyz) >= params.sun.w {
                if rough {
                    counted = 1.0 / (1.0 + facet_toward(last, direction).y * solid);
                }
                sun = (1.0 - counted) * params.sun_light[colour];
            }
            return lit + weight * (sun + params.sky[colour]);
        }
        let point = origin + hit.t * direction;
        let normal = hit.normal;
        let skin = skin_at(point);
        let cosine = clamp(-dot(direction, normal), 0.0, 1.0);
        rough = false;
        counted = 0.0;
        if filmed(hit) && uniform_draw() < mirror(cosine, inside, 1.0, 0.0) {
            direction = normalize(reflect(direction, normal));
        } else if hit.beyond != NOTHING && bodies[hit.beyond].kind.x == MATTE {
            let albedo = bodies[hit.beyond].second[colour];
            let sun = toward_sun();
            let slope = dot(normal, sun);
            if slope > 0.0 && hit.here == NOTHING && open_sky(point + skin * normal, sun) {
                lit += weight * params.sun_light[colour] * solid * albedo * slope / PI;
            }
            if !survives(albedo) {
                return lit;
            }
            counted = 1.0;
            direction = lambert(normal);
            if filmed(hit) {
                let film = through_film(direction, normal, inside, vec3<f32>(albedo));
                weight *= film.kept.x;
                direction = film.direction;
            }
        } else if hit.beyond != NOTHING && bodies[hit.beyond].kind.x == METAL {
            let index = bodies[hit.beyond].index[colour];
            let extinction = bodies[hit.beyond].second[colour];
            if bodies[hit.beyond].finish.x > 0.0 {
                last = facets_at(direction, normal, hit.beyond, vec3<f32>(inside, index, extinction));
                rough = true;
                let sun = toward_sun();
                let share = facet_toward(last, sun);
                if share.x > 0.0 && hit.here == NOTHING && open_sky(point + skin * normal, sun) {
                    lit += weight * params.sun_light[colour] * solid * share.x / (1.0 + share.y * solid);
                }
                let out = facet_scatter(last);
                if !survives(out.w) {
                    return lit;
                }
                direction = out.xyz;
            } else {
                if !survives(mirror(cosine, inside, index, extinction)) {
                    return lit;
                }
                direction = normalize(reflect(direction, normal));
            }
        } else {
            var beyond = 1.0;
            if hit.beyond != NOTHING {
                beyond = bodies[hit.beyond].index[colour];
            }
            let through = refract(direction, normal, inside / beyond);
            if dot(through, through) > 0.0 && uniform_draw() >= mirror(cosine, inside, beyond, 0.0) {
                direction = normalize(through);
            } else {
                direction = normalize(reflect(direction, normal));
            }
        }
        // Départ du bon côté de la surface.
        origin = point + select(-skin, skin, dot(direction, normal) > 0.0) * normal;
    }
    return lit;
}

@compute @workgroup_size(8, 8)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
    let pixel = vec2<u32>(id.x, id.y + params.span.x);
    if pixel.x >= params.size.x || pixel.y >= params.size.y {
        return;
    }
    let slot = pixel.y * params.size.x + pixel.x;
    var sum = vec3<f32>(0.0);
    for (var pass_index = params.size.z; pass_index < params.size.z + params.size.w; pass_index++) {
        // Mêmes points dans le pixel que sur le processeur.
        let shift = fract(0.5 + vec2<f32>(0.7548777, 0.5698403) * f32(pass_index));
        let at = (vec2<f32>(pixel) + shift) / vec2<f32>(params.size.xy);
        let look = normalize(params.forward.xyz + (2.0 * at.x - 1.0) * params.right.xyz
            + (1.0 - 2.0 * at.y) * params.up.xyz);
        for (var colour = 0u; colour < 3u; colour++) {
            state = hash(slot + hash(pass_index * 3u + colour));
            sum[colour] += radiance(params.eye.xyz, look, colour);
        }
    }
    total[slot] += vec4<f32>(sum, 0.0);
}
