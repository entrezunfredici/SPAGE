// Lumière en direct : un parcours par pixel et par image, puis débruitage dans le
// temps et dans l'espace. Se lit après `tracer.wgsl`, dont il reprend les parcours.

struct Live {
    // Point de vue de l'image précédente.
    eye: vec4<f32>,
    forward: vec4<f32>,
    right: vec4<f32>,
    up: vec4<f32>,
    // Images gardées en mémoire au plus, amplitude du décalage dans le pixel,
    // plafond d'un parcours, angle d'un pixel.
    rule: vec4<f32>,
}

// Pose actuelle et précédente d'un corps ; `old_at.w` : ancien numéro.
struct Motion {
    at: vec4<f32>,
    turn: vec4<f32>,
    old_at: vec4<f32>,
    old_turn: vec4<f32>,
}

// Mémoire d'un pixel.
struct Pixel {
    point: vec3<f32>,
    id: u32,
    // Lumière moyenne, divisée par `tint`.
    light: vec3<f32>,
    count: f32,
    tint: vec3<f32>,
    // Moyenne du carré de la luminance.
    moment: f32,
}

// Ce que montre le pixel, une fois suivis les miroirs et les verres.
struct Guide {
    normal: u32,
    id: u32,
    // Longueur du trajet et distance de la première surface, comptées le long de
    // l'axe de la caméra.
    reach: f32,
    first: f32,
}

@group(1) @binding(0) var<uniform> live: Live;
@group(1) @binding(1) var<storage, read> motions: array<Motion>;
@group(1) @binding(2) var<storage, read> old: array<Pixel>;
@group(1) @binding(3) var<storage, read_write> pixels: array<Pixel>;
@group(1) @binding(4) var<storage, read_write> guides: array<Guide>;
@group(1) @binding(5) var<storage, read> light_in: array<vec4<f32>>;
@group(1) @binding(6) var<storage, read_write> light_out: array<vec4<f32>>;
@group(1) @binding(7) var<uniform> spacing: vec4<u32>;

// Distance donnée au ciel.
const SKY_REACH = 1000.0;
const NO_BODY = 0xffffu;
// Sous cette teinte, la lumière n'est plus divisée : trop peu en revient.
const DARKEST = 0.02;
// Erreur estimée qui ne se voit pas.
const INVISIBLE = 0.002;
// Sous cette part de la lumière de départ, un parcours peut s'arrêter.
const WEAK = 0.5;
// Images en mémoire à partir desquelles un point n'est refait qu'une image sur `TURNS`.
const KNOWN = 8.0;
const TURNS = 4u;

fn luminance(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.2126, 0.7152, 0.0722));
}

fn pack_normal(n: vec3<f32>) -> u32 {
    var p = n.xy / (abs(n.x) + abs(n.y) + abs(n.z));
    if n.z < 0.0 {
        p = (1.0 - abs(p.yx)) * select(vec2<f32>(-1.0), vec2<f32>(1.0), p >= vec2<f32>(0.0));
    }
    return pack2x16snorm(p);
}

fn unpack_normal(bits: u32) -> vec3<f32> {
    let p = unpack2x16snorm(bits);
    var n = vec3<f32>(p, 1.0 - abs(p.x) - abs(p.y));
    if n.z < 0.0 {
        let side = select(vec2<f32>(-1.0), vec2<f32>(1.0), p >= vec2<f32>(0.0));
        n = vec3<f32>((1.0 - abs(p.yx)) * side, n.z);
    }
    return normalize(n);
}

// Direction vue à cet endroit de l'image, de longueur 1 le long de l'axe.
fn look_through(at: vec2<f32>) -> vec3<f32> {
    let part = at / vec2<f32>(params.size.xy);
    return params.forward.xyz + (2.0 * part.x - 1.0) * params.right.xyz
        + (1.0 - 2.0 * part.y) * params.up.xyz;
}

struct Seen {
    point: vec3<f32>,
    normal: vec3<f32>,
    tint: vec3<f32>,
    first: f32,
    reach: f32,
    first_body: u32,
    body: u32,
}

// Suit le trajet le plus probable à travers miroirs et verres, jusqu'à une surface
// qui disperse la lumière.
fn see(eye: vec3<f32>, look: vec3<f32>) -> Seen {
    var origin = eye;
    var direction = look;
    var seen = Seen(eye, -look, vec3<f32>(1.0), FAR, 0.0, NO_BODY, NO_BODY);
    for (var event = 0u; event < 8u; event++) {
        let hit = next(origin, direction);
        if hit.t >= FAR {
            seen.point = origin + SKY_REACH * direction;
            seen.normal = -direction;
            seen.reach += SKY_REACH;
            seen.body = NO_BODY;
            return seen;
        }
        var inside = 1.0;
        if hit.here != NOTHING {
            if bodies[hit.here].kind.x != TRANSPARENT {
                return seen;
            }
            inside = bodies[hit.here].index.y;
            seen.tint *= exp(-bodies[hit.here].second.xyz * hit.t);
        }
        let point = origin + hit.t * direction;
        let normal = hit.normal;
        let cosine = clamp(-dot(direction, normal), 0.0, 1.0);
        let body = select(hit.beyond, hit.here, hit.beyond == NOTHING);
        seen.point = point;
        seen.normal = normal;
        seen.reach += hit.t;
        seen.body = min(body, NO_BODY - 1u);
        if event == 0u {
            seen.first = hit.t;
            seen.first_body = seen.body;
        }
        // Film d'air en réflexion surtout : le trajet repart sans voir le support.
        let mirrored = filmed(hit) && mirror(cosine, inside, 1.0, 0.0) >= 0.5;
        var beyond = 1.0;
        if hit.beyond != NOTHING && !mirrored {
            let found = bodies[hit.beyond];
            if found.kind.x == MATTE {
                seen.tint *= found.second.xyz;
                return seen;
            }
            if found.kind.x == METAL {
                for (var c = 0u; c < 3u; c++) {
                    seen.tint[c] *= mirror(cosine, inside, found.index[c], found.second[c]);
                }
                if found.finish.x > 0.0 {
                    return seen;
                }
            }
            beyond = found.index.y;
        }
        var out = reflect(direction, normal);
        if hit.beyond == NOTHING || bodies[hit.beyond].kind.x == TRANSPARENT {
            let through = refract(direction, normal, inside / beyond);
            if dot(through, through) > 0.0 && mirror(cosine, inside, beyond, 0.0) < 0.5 {
                out = through;
            }
        }
        direction = normalize(out);
        let skin = skin_at(point);
        origin = point + select(-skin, skin, dot(direction, normal) > 0.0) * normal;
    }
    return seen;
}

// Où était ce point du corps à l'image précédente.
fn before(body: u32, point: vec3<f32>) -> vec3<f32> {
    if body == NO_BODY {
        return point;
    }
    let m = motions[body];
    return m.old_at.xyz + turn(m.old_turn, turn_back(m.turn, point - m.at.xyz));
}

fn old_number(body: u32) -> u32 {
    if body == NO_BODY {
        return NO_BODY;
    }
    return u32(motions[body].old_at.w);
}

fn see_through(body: u32) -> bool {
    return body < NO_BODY && bodies[body].kind.x == TRANSPARENT;
}

// Part renvoyée par un miroir, pour les trois couleurs.
fn mirrors(cosine: f32, before: f32, index: vec3<f32>, extinction: vec3<f32>) -> vec3<f32> {
    return vec3<f32>(
        mirror(cosine, before, index.x, extinction.x),
        mirror(cosine, before, index.y, extinction.y),
        mirror(cosine, before, index.z, extinction.z),
    );
}

// Luminance reçue pour les trois couleurs à la fois : même moyenne que trois appels à
// `radiance`, pour un seul parcours. Au premier verre rencontré, une seule couleur
// tirée au hasard continue, comptée trois fois : elles n'y suivent plus le même chemin.
fn radiance_together(eye: vec3<f32>, look: vec3<f32>) -> vec3<f32> {
    var origin = eye;
    var direction = look;
    var lit = vec3<f32>(0.0);
    var carried = vec3<f32>(1.0);
    var lost = false;
    // Couleur qui continue seule ; 3 : toutes.
    var alone = 3u;
    // Densité avec laquelle la direction du soleil a pu être tirée.
    var counted = 0.0;
    let solid = params.sun_light.w;
    for (var event = 0u; event < MAX_EVENTS; event++) {
        let hit = next(origin, direction);
        var inside = 1.0;
        if hit.here != NOTHING {
            if bodies[hit.here].kind.x != TRANSPARENT {
                return lit;
            }
            inside = bodies[hit.here].index[min(alone, 2u)];
            carried *= exp(-bodies[hit.here].second.xyz * min(hit.t, 1e6));
        }
        if hit.t >= FAR {
            var sun = vec3<f32>(0.0);
            if dot(direction, params.sun.xyz) >= params.sun.w {
                sun = (1.0 - counted) * params.sun_light.xyz;
            }
            return lit + carried * (sun + params.sky.xyz);
        }
        let point = origin + hit.t * direction;
        let normal = hit.normal;
        let skin = skin_at(point);
        let cosine = clamp(-dot(direction, normal), 0.0, 1.0);
        counted = 0.0;
        var kept = vec3<f32>(1.0);
        if filmed(hit) && uniform_draw() < mirror(cosine, inside, 1.0, 0.0) {
            direction = normalize(reflect(direction, normal));
        } else if hit.beyond != NOTHING && bodies[hit.beyond].kind.x == MATTE {
            kept = bodies[hit.beyond].second.xyz;
            let sun = toward_sun();
            let slope = dot(normal, sun);
            if slope > 0.0 && hit.here == NOTHING && open_sky(point + skin * normal, sun) {
                lit += carried * params.sun_light.xyz * solid * kept * slope / PI;
            }
            counted = 1.0;
            direction = lambert(normal);
            if filmed(hit) {
                let film = through_film(direction, normal, inside, bodies[hit.beyond].second.xyz);
                kept *= film.kept;
                direction = film.direction;
            }
        } else if hit.beyond != NOTHING && bodies[hit.beyond].kind.x == METAL {
            let metal = bodies[hit.beyond];
            if metal.finish.x > 0.0 {
                // Facettes à miroir parfait : la part de chaque couleur vient après.
                var facets = facets_at(direction, normal, hit.beyond, vec3<f32>(inside, 0.0, 1e6));
                let sun = toward_sun();
                let share = facet_toward(facets, sun);
                if share.x > 0.0 && hit.here == NOTHING && open_sky(point + skin * normal, sun) {
                    let m = normalize(facets.viewer + sun * facets.axes);
                    let part = mirrors(clamp(dot(facets.viewer, m), 0.0, 1.0), inside, metal.index.xyz, metal.second.xyz);
                    lit += carried * params.sun_light.xyz * solid * share.x * part / (1.0 + share.y * solid);
                }
                let out = facet_scatter(facets);
                if out.w <= 0.0 {
                    return lit;
                }
                let m = normalize(facets.viewer + out.xyz * facets.axes);
                kept = out.w * mirrors(clamp(dot(facets.viewer, m), 0.0, 1.0), inside, metal.index.xyz, metal.second.xyz);
                direction = out.xyz;
                if dot(direction, params.sun.xyz) >= params.sun.w {
                    counted = 1.0 / (1.0 + facet_toward(facets, direction).y * solid);
                }
            } else {
                kept = mirrors(cosine, inside, metal.index.xyz, metal.second.xyz);
                direction = normalize(reflect(direction, normal));
            }
        } else {
            if alone == 3u {
                alone = min(u32(3.0 * uniform_draw()), 2u);
                var only = vec3<f32>(0.0);
                only[alone] = 3.0;
                carried *= only;
                if hit.here != NOTHING {
                    inside = bodies[hit.here].index[alone];
                }
            }
            var beyond = 1.0;
            if hit.beyond != NOTHING {
                beyond = bodies[hit.beyond].index[alone];
            }
            let through = refract(direction, normal, inside / beyond);
            if dot(through, through) > 0.0 && uniform_draw() >= mirror(cosine, inside, beyond, 0.0) {
                direction = normalize(through);
            } else {
                direction = normalize(reflect(direction, normal));
            }
        }
        carried *= kept;
        // La première perte allège le parcours sans l'arrêter ; ensuite, il s'arrête au
        // hasard d'autant plus qu'il porte peu. La moyenne reste la même.
        let strongest = max(carried.x, max(carried.y, carried.z));
        if strongest <= 0.0 {
            return lit;
        }
        if any(kept < vec3<f32>(1.0)) {
            if lost && strongest < WEAK {
                if uniform_draw() * WEAK >= strongest {
                    return lit;
                }
                carried *= WEAK / strongest;
            }
            lost = true;
        }
        // Départ du bon côté de la surface.
        origin = point + select(-skin, skin, dot(direction, normal) > 0.0) * normal;
    }
    return lit;
}

@compute @workgroup_size(8, 8)
fn trace(@builtin(global_invocation_id) id: vec3<u32>) {
    let size = params.size.xy;
    if id.x >= size.x || id.y >= size.y {
        return;
    }
    let slot = id.y * size.x + id.x;
    let frame = params.size.z;
    let center = vec2<f32>(id.xy) + 0.5;
    let eye = params.eye.xyz;
    let axis = look_through(center);
    let look = normalize(axis);
    let seen = see(eye, look);
    let tint = max(seen.tint, vec3<f32>(DARKEST));

    // Mémoire : où se voyait ce point à l'image précédente.
    let direct = seen.first == seen.reach || seen.first == FAR;
    let point = before(seen.body, seen.point);
    var target_point = point;
    if !direct {
        target_point = before(seen.first_body, eye + seen.reach * look);
    }
    let from_eye = target_point - live.eye.xyz;
    let depth = dot(from_eye, live.forward.xyz);
    let id_before = old_number(seen.body) | (old_number(seen.first_body) << 16u);
    var kept = vec4<f32>(0.0);
    var moment = 0.0;
    var weight_kept = 0.0;
    if depth > 0.0 && live.rule.x > 0.0 {
        let screen = vec2<f32>(
            dot(from_eye, live.right.xyz) / dot(live.right.xyz, live.right.xyz),
            -dot(from_eye, live.up.xyz) / dot(live.up.xyz, live.up.xyz),
        ) / depth;
        var place = (0.5 * screen + 0.5) * vec2<f32>(size) - 0.5;
        // Image immobile : le même pixel, sans mélange avec ses voisins.
        place = select(place, round(place), abs(place - round(place)) < vec2<f32>(0.01));
        let corner = floor(place);
        let part = place - corner;
        let old_normal = normalize(before(seen.body, seen.point + seen.normal) - point);
        let allowed = live.rule.w * seen.reach;
        for (var i = 0u; i < 4u; i++) {
            let offset = vec2<f32>(f32(i & 1u), f32(i >> 1u));
            let at = corner + offset;
            if any(at < vec2<f32>(0.0)) || any(at >= vec2<f32>(size)) {
                continue;
            }
            let share = mix(1.0 - part, part, offset);
            let known = old[u32(at.y) * size.x + u32(at.x)];
            let gap = known.point - point;
            // Le même endroit : dans le même plan si on le voit directement.
            let far_off = select(length(gap) / 3.0, abs(dot(gap, old_normal)), direct);
            if known.id != id_before || known.count == 0.0 || far_off > allowed {
                continue;
            }
            let w = share.x * share.y;
            kept += w * vec4<f32>(known.light, known.count);
            moment += w * known.moment;
            weight_kept += w;
        }
    }
    let ids = seen.body | (seen.first_body << 16u);
    let along = 1.0 / length(axis);
    let first = select(seen.first * along, FAR, seen.first == FAR);
    guides[slot] = Guide(pack_normal(seen.normal), ids, seen.reach * along, first);
    // Mémoire assez longue : ce carré attend son tour. Par carrés entiers, car la carte
    // calcule un carré à la vitesse de son point le plus lent.
    let tile = id.xy / 8u;
    if weight_kept > 0.01 && kept.w >= KNOWN * weight_kept
        && (tile.x + 2u * (tile.y % 2u) + tile.y / 2u + frame) % TURNS != 0u {
        kept /= weight_kept;
        pixels[slot] = Pixel(seen.point, ids, kept.xyz, min(kept.w, live.rule.x), tint, moment / weight_kept);
        return;
    }

    let shift = fract(0.5 + vec2<f32>(0.7548777, 0.5698403) * f32(frame % 4096u)) - 0.5;
    let ray = normalize(look_through(center + live.rule.y * shift));
    var light = vec3<f32>(0.0);
    if seen.first < FAR && see_through(seen.first_body) {
        // Le verre sépare les couleurs : un parcours pour chacune.
        for (var colour = 0u; colour < 3u; colour++) {
            // Même tirage pour les trois couleurs : le grain est gris, moins visible.
            state = hash(slot + hash(frame));
            light[colour] = radiance(eye, ray, colour);
        }
    } else {
        state = hash(slot + hash(frame));
        light = radiance_together(eye, ray);
    }

    // Un éclat rare laisserait une tache : plafonné, mais de moins en moins quand la
    // mémoire s'allonge et qu'il pèse moins.
    let strongest = max(max(tint.x, max(tint.y, tint.z)), 0.3);
    let old_count = select(0.0, min(kept.w / weight_kept, live.rule.x), weight_kept > 0.01);
    light = min(light, vec3<f32>(live.rule.z * strongest * max(1.0, old_count / 16.0))) / tint;
    let bright = luminance(light);
    var count = 1.0;
    if weight_kept > 0.01 {
        kept /= weight_kept;
        moment /= weight_kept;
        count = min(kept.w, live.rule.x) + 1.0;
        light = mix(kept.xyz, light, 1.0 / count);
        moment = mix(moment, bright * bright, 1.0 / count);
    } else {
        moment = bright * bright;
    }
    pixels[slot] = Pixel(seen.point, ids, light, count, tint, moment);
}

// Position vue par ce pixel, comme si miroirs et verres étaient des fenêtres.
fn position(at: vec2<i32>, reach: f32) -> vec3<f32> {
    return look_through(vec2<f32>(at) + 0.5) * reach;
}

fn inside_image(at: vec2<i32>) -> bool {
    return all(at >= vec2<i32>(0)) && all(at < vec2<i32>(params.size.xy));
}

// Ressemblance de deux pixels, sans regarder leur lumière.
fn alike(at: vec2<i32>, near: Guide, normal: vec3<f32>, here: vec3<f32>, q: vec2<i32>) -> f32 {
    let other = guides[u32(q.y) * params.size.x + u32(q.x)];
    if other.id != near.id {
        return 0.0;
    }
    let steps = f32(max(abs(q.x - at.x), abs(q.y - at.y)));
    let footprint = live.rule.w * near.reach * steps + 1e-4;
    var apart = abs(other.reach - near.reach);
    if near.first == near.reach {
        apart = abs(dot(normal, position(q, other.reach) - here));
    }
    let same = max(dot(normal, unpack_normal(other.normal)), 0.0);
    return pow(same, 64.0) * exp(-apart / footprint);
}

// Lumière et variance de sa moyenne.
@compute @workgroup_size(8, 8)
fn variance(@builtin(global_invocation_id) id: vec3<u32>) {
    if any(id.xy >= params.size.xy) {
        return;
    }
    let slot = id.y * params.size.x + id.x;
    let known = pixels[slot];
    let near = guides[slot];
    if near.first == FAR {
        light_out[slot] = vec4<f32>(known.light, 0.0);
        return;
    }
    let mean = luminance(known.light);
    var spread = max(known.moment - mean * mean, 0.0);
    // Trop peu d'images : les pixels voisins renseignent mieux.
    if known.count < 8.0 {
        let at = vec2<i32>(id.xy);
        let normal = unpack_normal(near.normal);
        let here = position(at, near.reach);
        var sum = vec3<f32>(0.0);
        for (var y = -2; y <= 2; y++) {
            for (var x = -2; x <= 2; x++) {
                let q = at + vec2<i32>(x, y);
                if !inside_image(q) {
                    continue;
                }
                let w = alike(at, near, normal, here, q);
                if w > 0.0 {
                    let other = pixels[u32(q.y) * params.size.x + u32(q.x)];
                    sum += w * vec3<f32>(luminance(other.light), other.moment, 1.0);
                }
            }
        }
        sum /= max(sum.z, 1e-6);
        spread = max(spread, sum.y - sum.x * sum.x);
    }
    light_out[slot] = vec4<f32>(known.light, spread / known.count);
}

// Un tour du filtre à trous : moyenne des voisins semblables, de plus en plus loin.
@compute @workgroup_size(8, 8)
fn smooth_light(@builtin(global_invocation_id) id: vec3<u32>) {
    if any(id.xy >= params.size.xy) {
        return;
    }
    let slot = id.y * params.size.x + id.x;
    let center = light_in[slot];
    let near = guides[slot];
    if near.first == FAR {
        light_out[slot] = center;
        return;
    }
    let at = vec2<i32>(id.xy);
    let normal = unpack_normal(near.normal);
    let here = position(at, near.reach);
    let bright = luminance(center.xyz);
    // Variance lissée : elle est elle-même bruitée.
    var spread = 0.0;
    var total_weight = 0.0;
    for (var y = -1; y <= 1; y++) {
        for (var x = -1; x <= 1; x++) {
            let q = at + vec2<i32>(x, y);
            if inside_image(q) {
                let w = f32((2 - abs(x)) * (2 - abs(y)));
                spread += w * light_in[u32(q.y) * params.size.x + u32(q.x)].w;
                total_weight += w;
            }
        }
    }
    let error = sqrt(spread / total_weight);
    // Moins d'un niveau d'écran sur 255 : plus rien à lisser.
    if error < INVISIBLE {
        light_out[slot] = center;
        return;
    }
    let tolerance = 4.0 * error + 1e-4;
    var kernel = array<f32, 3>(0.375, 0.25, 0.0625);
    var sum = center * vec4<f32>(vec3<f32>(kernel[0] * kernel[0]), pow(kernel[0], 4.0));
    var weight = kernel[0] * kernel[0];
    for (var y = -2; y <= 2; y++) {
        for (var x = -2; x <= 2; x++) {
            let q = at + vec2<i32>(x, y) * i32(spacing.x);
            if (x == 0 && y == 0) || !inside_image(q) {
                continue;
            }
            let other = light_in[u32(q.y) * params.size.x + u32(q.x)];
            let w = kernel[abs(x)] * kernel[abs(y)] * alike(at, near, normal, here, q)
                * exp(-abs(luminance(other.xyz) - bright) / tolerance);
            sum += other * vec4<f32>(vec3<f32>(w), w * w);
            weight += w;
        }
    }
    light_out[slot] = vec4<f32>(sum.xyz / weight, sum.w / (weight * weight));
}
