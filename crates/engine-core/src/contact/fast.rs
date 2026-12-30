//! Contacts **rapides** : sous-pas et contacts souples, une seule détection.
//! Voir « Contacts rapides » dans `.agents/knowledge/physics/mechanics/contacts.md`.

use super::*;

/// Sous-pas d'un pas. À 8, un pilier de 100 m intact se fendait sous son poids.
const SUBSTEPS: usize = 16;
/// Fréquence du ressort qui résorbe un recouvrement (Hz), doublée contre un corps
/// fixe, et son amortissement réduit.
const STIFFNESS: f64 = 120.0;
const DAMPING: f64 = 10.0;
/// Vitesse d'écartement au plus (m/s).
const PUSH_OUT: f64 = 3.0;
/// Marge de détection autour d'une pièce, relative à sa taille (1 m au plus).
const MARGIN: f64 = 2e-3;

/// Un point de contact pendant les sous-pas.
struct Touch {
    constraint: Constraint,
    key: Key,
    /// Écart au début du pas.
    gap: f64,
    /// Masses effectives, normale et tangente.
    mass: f64,
    slide_mass: f64,
    /// Impulsions du sous-pas courant, départ à chaud du suivant.
    push: f64,
    drag: DVec3,
    /// Vitesse de rapprochement au moment du choc.
    hit: f64,
    impact: bool,
    fixed: bool,
}

/// Un corps pendant les sous-pas.
struct Moving {
    velocity: DVec3,
    angular: DVec3,
    /// Chemin depuis le début du pas.
    shift: DVec3,
    turn: DQuat,
    inverse_mass: f64,
    inverse_inertia: DMat3,
    /// Ce que les forces ajoutent aux vitesses à chaque sous-pas.
    gain: DVec3,
    spin_gain: DVec3,
}

/// Coefficients d'un contact souple : vitesse d'écartement par mètre de
/// recouvrement, part de la masse effective, part de l'impulsion relâchée.
#[derive(Clone, Copy)]
struct Soft {
    rate: f64,
    mass: f64,
    relax: f64,
}

impl Soft {
    fn new(hertz: f64, step: f64) -> Self {
        let pulse = std::f64::consts::TAU * hertz;
        let reach = 2.0 * DAMPING + step * pulse;
        let scale = step * pulse * reach;
        Self {
            rate: pulse / reach,
            mass: scale / (1.0 + scale),
            relax: 1.0 / (1.0 + scale),
        }
    }
}

fn apply(bodies: &mut [Moving], c: &Constraint, impulse: DVec3) {
    let a = &mut bodies[c.a];
    a.velocity += impulse * a.inverse_mass;
    a.angular += a.inverse_inertia * c.arm_a.cross(impulse);
    let b = &mut bodies[c.b];
    b.velocity -= impulse * b.inverse_mass;
    b.angular -= b.inverse_inertia * c.arm_b.cross(impulse);
}

fn relative(bodies: &[Moving], c: &Constraint) -> DVec3 {
    let (a, b) = (&bodies[c.a], &bodies[c.b]);
    a.velocity + a.angular.cross(c.arm_a) - b.velocity - b.angular.cross(c.arm_b)
}

/// Une passe sur tous les points. `soft` donne les ressorts qui résorbent les
/// recouvrements (corps mobiles, corps fixe) ; sans eux, seules les vitesses de
/// rapprochement sont annulées.
fn pass(bodies: &mut [Moving], touches: &mut [Touch], step: f64, soft: Option<(Soft, Soft)>) {
    for touch in touches {
        let c = &touch.constraint;
        let (a, b) = (&bodies[c.a], &bodies[c.b]);
        let moved = a.shift + a.turn * c.arm_a - c.arm_a - b.shift - (b.turn * c.arm_b - c.arm_b);
        let gap = touch.gap + moved.dot(c.normal);
        let (mut target, mut mass, mut relax) = (0.0, 1.0, 0.0);
        if gap > 0.0 {
            // Pas encore touché : ne freiner que ce qui dépasserait.
            target = gap / step;
        } else if let Some((moving, still)) = soft {
            let spring = if touch.fixed { still } else { moving };
            target = (spring.rate * gap).max(-PUSH_OUT);
            (mass, relax) = (spring.mass, spring.relax);
        }
        let speed = relative(bodies, c).dot(c.normal);
        let push = touch.push - touch.mass * mass * (speed + target) - relax * touch.push;
        let push = push.max(0.0);
        let change = push - touch.push;
        touch.push = push;
        if change != 0.0 {
            apply(bodies, c, c.normal * change);
        }
        let limit = c.friction * touch.push;
        if limit > 0.0 || touch.drag != DVec3::ZERO {
            let velocity = relative(bodies, c);
            let slide = velocity - c.normal * velocity.dot(c.normal);
            let mut drag = touch.drag - slide * touch.slide_mass;
            let size = drag.length();
            if size > limit {
                drag *= limit / size;
            }
            let change = drag - touch.drag;
            touch.drag = drag;
            apply(bodies, c, change);
        }
    }
}

/// Points de contact du pas, cherchés une fois, avec la marge du chemin de chacun.
fn detect(solids: &[Solid], h: f64, cache: &Cache, gaps: &mut Gaps) -> Vec<Touch> {
    let colliders: Vec<Collider> = solids.iter().map(|s| s.collider.clone()).collect();
    let items = pieces(solids, &colliders);
    // Chemin que la rotation peut faire faire à un point du corps.
    let swing: Vec<f64> = solids
        .iter()
        .zip(reaches(&items, solids.len()))
        .map(|(s, radius)| s.angular.length().max(s.previous_angular.length()) * radius * h)
        .collect();
    let boxes: Vec<Bounds> = items
        .iter()
        .map(|item| {
            let s = &solids[item.body];
            let extra = swing[item.body] + MARGIN * item.bounds.size().min(1.0);
            item.bounds.swept(s.start, s.start + s.velocity * h, extra)
        })
        .collect();
    let pairs = candidates(&items, solids, &boxes);
    let found = gaps.compute().map_from(32, pairs.len(), |k| {
        let (p, q) = (items[pairs[k].0], items[pairs[k].1]);
        let (a, b) = (&solids[p.body], &solids[q.body]);
        let (on_a, on_b) = (p.at(a.start, a.orientation), q.at(b.start, b.orientation));
        let margin = (a.velocity - b.velocity).length() * h
            + swing[p.body]
            + swing[q.body]
            + MARGIN * geometry::scale(p.size, q.size).min(1.0);
        // Plus loin que tout leur chemin du pas : deux supports le montrent souvent.
        if gaps.ways().apart(on_a, on_b, margin) {
            return None;
        }
        geometry::gap(on_a, on_b)
            .map(|gap| passing(gap, (&p, &q), solids, h))
            .and_then(|gap| manifold(gap, on_a, on_b, margin))
    });
    let mut touches = Vec::new();
    for (&(first, second), found) in pairs.iter().zip(found) {
        let Some(found) = found else { continue };
        let (p, q) = (items[first], items[second]);
        let (a, b) = (&solids[p.body], &solids[q.body]);
        let gain = (a.velocity - a.previous)
            .length()
            .max((b.velocity - b.previous).length());
        let restitution = a.collider.restitution.min(b.collider.restitution);
        let key = [a.id, p.part, b.id, q.part];
        for point in found.points {
            let mut c = Constraint::new(
                solids,
                (p.body, q.body),
                point.position,
                (a.start, b.start),
                found.normal,
            );
            c.touch(solids, (p.part, q.part));
            let approach = -c.relative(solids).dot(c.normal);
            // Vitesse au moment du choc : celle de fin de pas rendrait un rebond trop
            // haut de ce que la pesanteur ajoute après lui.
            let before = a.previous + a.previous_angular.cross(c.arm_a)
                - b.previous
                - b.previous_angular.cross(c.arm_b);
            let before = -before.dot(c.normal);
            let path = 0.5 * (before + approach) * h;
            let share = if path > 0.0 {
                (point.gap / path).clamp(0.0, 1.0)
            } else {
                1.0
            };
            let impact = approach > RESTING * gain;
            c.restitution = if impact { restitution } else { 0.0 };
            let (push, drag) =
                recall(&cache.resting, &key, &c, (p, q)).unwrap_or((0.0, DVec3::ZERO));
            let (u, v) = c.normal.any_orthonormal_pair();
            touches.push(Touch {
                key,
                gap: point.gap,
                mass: 1.0 / c.response(solids, c.normal),
                slide_mass: 1.0 / c.response(solids, u).max(c.response(solids, v)),
                push,
                drag,
                hit: before + (approach - before) * share,
                impact,
                fixed: a.inverse_mass == 0.0 || b.inverse_mass == 0.0,
                constraint: c,
            });
        }
    }
    // Les corps fixes en dernier : le dernier contact traité est le mieux tenu.
    touches.sort_by_key(|touch| touch.fixed);
    touches
}

/// Remplace [`solve`] quand beaucoup de corps se touchent : les contacts sont
/// cherchés une fois, puis le pas est découpé en [`SUBSTEPS`] sous-pas d'une passe
/// chacun. Les impulsions sont approchées, et des recouvrements restent, que
/// [`separate`] réduit ; l'appelant doit tenir le bilan d'énergie.
///
/// `None`, sans rien changer, si deux corps mobiles en contact ont des masses dans un
/// rapport de plus de `ratio` : le lourd chasserait peu à peu le léger sous lui, quel
/// que soit le nombre de sous-pas.
pub(crate) fn solve_fast(
    solids: &mut [Solid],
    (time_step, ratio): (f64, f64),
    cache: &Cache,
    gaps: &mut Gaps,
    log: &mut Log,
) -> Option<Cache> {
    let mut touches = detect(solids, time_step, cache, gaps);
    if touches.is_empty() {
        return Some(Cache::default());
    }
    let uneven = |touch: &Touch| {
        let c = &touch.constraint;
        let (a, b) = (solids[c.a].inverse_mass, solids[c.b].inverse_mass);
        !touch.fixed && a.max(b) > ratio * a.min(b)
    };
    if touches.iter().any(uneven) {
        return None;
    }
    let parts = SUBSTEPS as f64;
    let step = time_step / parts;
    let mut bodies: Vec<Moving> = solids
        .iter()
        .map(|s| Moving {
            velocity: s.previous,
            angular: s.previous_angular,
            shift: DVec3::ZERO,
            turn: DQuat::IDENTITY,
            inverse_mass: s.inverse_mass,
            inverse_inertia: s.inverse_inertia,
            gain: (s.velocity - s.previous) / parts,
            spin_gain: (s.angular - s.previous_angular) / parts,
        })
        .collect();
    // Un ressort plus rapide que le sous-pas ne serait pas suivi.
    let hertz = STIFFNESS.min(0.25 / step);
    let soft = (Soft::new(hertz, step), Soft::new(2.0 * hertz, step));
    for _ in 0..SUBSTEPS {
        for body in bodies.iter_mut().filter(|b| b.inverse_mass > 0.0) {
            body.velocity += body.gain;
            body.angular += body.spin_gain;
        }
        for touch in touches.iter().filter(|t| t.push > 0.0) {
            let c = &touch.constraint;
            apply(&mut bodies, c, c.normal * touch.push + touch.drag);
        }
        pass(&mut bodies, &mut touches, step, Some(soft));
        for body in bodies.iter_mut().filter(|b| b.inverse_mass > 0.0) {
            body.shift += body.velocity * step;
            body.turn = (DQuat::from_scaled_axis(body.angular * step) * body.turn).normalize();
        }
        // La vitesse d'écartement ne doit pas rester après le déplacement.
        pass(&mut bodies, &mut touches, step, None);
        for touch in &mut touches {
            touch.constraint.push += touch.push;
            touch.constraint.drag += touch.drag;
        }
    }
    // Rebond, une fois, sur les chocs qui ont porté.
    for touch in &mut touches {
        let c = &mut touch.constraint;
        if c.restitution > 0.0 && c.push > 0.0 {
            let speed = relative(&bodies, c).dot(c.normal);
            let change = touch.mass * (c.restitution * touch.hit - speed);
            let change = change.max(-touch.push);
            touch.push += change;
            c.push += change;
            let impulse = c.normal * change;
            apply(&mut bodies, c, impulse);
        }
    }

    let mut kept = Impulses::new();
    let mut touched = vec![false; solids.len()];
    let (mut rest, mut hits) = (Vec::new(), Vec::new());
    for touch in touches {
        let c = touch.constraint;
        if c.push <= 0.0 {
            continue;
        }
        (touched[c.a], touched[c.b]) = (true, true);
        if touch.push > 0.0 {
            let known = (c.arm_a, touch.push, touch.drag);
            kept.entry(touch.key).or_default().push(known);
        }
        if touch.impact {
            hits.push(c);
        } else {
            rest.push(c);
        }
    }
    log.record(solids, &rest, false);
    log.record(solids, &hits, true);
    for ((solid, body), touched) in solids.iter_mut().zip(bodies).zip(touched) {
        if touched && solid.inverse_mass > 0.0 {
            solid.velocity = body.velocity;
            solid.angular = body.angular;
            solid.end = solid.start + body.shift;
            solid.turned = Some((body.turn * solid.orientation).normalize());
        }
    }
    Some(Cache {
        resting: kept,
        jammed: Impulses::new(),
    })
}
