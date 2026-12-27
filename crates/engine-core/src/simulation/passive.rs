//! Bilan d'énergie des contacts rapides ([`Simulation::use_fast_contacts`]).
//!
//! L'écartement des recouvrements soulève des corps sans que rien ne fournisse ce
//! travail. Ici chaque groupe de corps liés le paie en entier : aucun ne finit le
//! pas avec plus d'énergie qu'en vol libre. Sa vitesse paie d'abord ; reprendre
//! l'écartement en premier laissait des recouvrements de plusieurs centimètres sous
//! un pilier de 300 t.

use super::*;

/// Un groupe est presque immobile si sa vitesse est de l'ordre de ce que les forces
/// donnent en ce nombre de pas.
const QUIET_STEPS: f64 = 4.0;
/// Impulsion retirée par le paiement, en part de celle des forces du pas, à partir de
/// laquelle les efforts de ce groupe sont trop faux. Sans ce contrôle, une pile de
/// 25 cubes annonçait trois fois son poids au sol, et s'endormait ainsi. À 0,02, le
/// calcul exact était presque toujours refait.
const LOAD_ERROR: f64 = 1.0;

/// Ce que devient un groupe qui avait créé de l'énergie.
#[derive(Debug)]
pub(super) struct Payment {
    pub(super) members: Vec<usize>,
    /// Part de l'écartement gardée.
    pub(super) shift: f64,
    /// Vitesses, relatives au mouvement d'ensemble `drift`, multipliées par `speed`.
    pub(super) drift: DVec3,
    pub(super) speed: f64,
    /// Le paiement fausse les efforts d'un groupe presque immobile ([`LOAD_ERROR`]).
    pub(super) unfair: bool,
    /// Rien d'autre ne peut payer : pose du début du pas, déplacée de ceci.
    pub(super) back: Option<DVec3>,
}

/// Paiements des groupes en excès. `shifts` donne l'écartement subi par chaque corps
/// et `links` les corps qui se sont poussés, un rang d'au moins `motions.len()`
/// désignant un corps fixe. `starts` : positions au début du pas, de durée `h`.
pub(super) fn settle(
    motions: &[Motion],
    starts: &[DVec3],
    shifts: &[DVec3],
    links: &[(usize, usize)],
    h: f64,
) -> Vec<Payment> {
    let mut payments = Vec::new();
    for (members, anchored) in balance::groups(motions.len(), links, |_| false) {
        let sum = |value: &dyn Fn(usize) -> f64| members.iter().map(|&i| value(i)).sum::<f64>();
        let excess = sum(&|i| {
            let m = &motions[i];
            balance::excess(m, m.position, m.velocity, m.rotation) - m.actuator
        });
        if excess <= 0.0 {
            continue;
        }
        let mass = sum(&|i| motions[i].mass);
        let mean = |value: &dyn Fn(usize) -> DVec3| -> DVec3 {
            let total = members.iter().map(|&i| value(i) * motions[i].mass);
            total.sum::<DVec3>() / mass
        };
        // Sans appui fixe, le mouvement d'ensemble du groupe est conservé.
        let drift = if anchored {
            DVec3::ZERO
        } else {
            mean(&|i| motions[i].velocity)
        };
        let available = sum(&|i| {
            let m = &motions[i];
            0.5 * m.mass * (m.velocity - drift).length_squared() + m.rotation
        });
        let lift = sum(&|i| -motions[i].force.dot(shifts[i])).max(0.0);
        let taken = excess.min(available);
        let undone = (excess - taken).min(lift);
        // Au vol libre du centre de masse, ou au départ si un corps fixe le tient :
        // sans vitesse relative, cet état n'a pas d'excès.
        let back = (excess - taken > undone).then(|| {
            if anchored {
                DVec3::ZERO
            } else {
                mean(&|i| motions[i].free_position - starts[i])
            }
        });
        let speed = if available > 0.0 {
            (1.0 - taken / available).max(0.0).sqrt()
        } else {
            1.0
        };
        let one_step = sum(&|i| 0.5 * (motions[i].force * h).length_squared() / motions[i].mass);
        let pull = sum(&|i| motions[i].force.length() * h);
        let removed = sum(&|i| motions[i].mass * (motions[i].velocity - drift).length());
        let unfair = available <= QUIET_STEPS.powi(2) * one_step
            && (1.0 - speed) * removed > LOAD_ERROR * pull;
        payments.push(Payment {
            unfair,
            shift: if lift > 0.0 { 1.0 - undone / lift } else { 1.0 },
            drift,
            speed,
            back,
            members,
        });
    }
    payments
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Corps de 2 kg en chute (`20 N`) écarté de `lift` m vers le haut, parti de
    /// `z = 0`, qui serait sinon resté au vol libre.
    fn lifted(speed: f64, lift: f64) -> (Motion, DVec3) {
        let velocity = DVec3::X * speed;
        let motion = Motion {
            mass: 2.0,
            force: DVec3::NEG_Z * 20.0,
            free_position: DVec3::ZERO,
            free_velocity: velocity,
            free_rotation: 0.0,
            position: DVec3::Z * lift,
            velocity,
            rotation: 0.0,
            actuator: 0.0,
        };
        (motion, DVec3::Z * lift)
    }

    /// Excès du corps une fois le paiement appliqué.
    fn left(motion: &Motion, shift: DVec3, payment: &Payment) -> f64 {
        let position = payment
            .back
            .unwrap_or(motion.position - shift * (1.0 - payment.shift));
        let velocity = payment.drift + (motion.velocity - payment.drift) * payment.speed;
        balance::excess(motion, position, velocity, 0.0)
    }

    #[test]
    fn a_fast_group_pays_with_its_speed() {
        // 9 J de vitesse, 0,2 J de levée.
        let (motion, shift) = lifted(3.0, 0.01);
        let paid = settle(&[motion], &[DVec3::ZERO], &[shift], &[(0, 1)], 1.0 / 120.0);
        assert_eq!((paid[0].shift, paid[0].back), (1.0, None));
        let (motion, _) = lifted(3.0, 0.01);
        assert!(left(&motion, shift, &paid[0]).abs() < 1e-12);
    }

    #[test]
    fn a_still_group_gives_its_shift_back() {
        // 0,01 J de vitesse, 0,2 J de levée.
        let (motion, shift) = lifted(0.1, 0.01);
        let paid = settle(&[motion], &[DVec3::ZERO], &[shift], &[(0, 1)], 1.0 / 120.0);
        // La vitesse paie 0,01 J ; l'écartement rend le reste.
        assert!((paid[0].shift - 0.05).abs() < 1e-12, "{:?}", paid[0]);
        assert_eq!(paid[0].speed, 0.0);
        let (motion, _) = lifted(0.1, 0.01);
        assert!(left(&motion, shift, &paid[0]).abs() < 1e-12);
    }

    #[test]
    fn what_nothing_can_pay_is_undone() {
        // Le même excès, mais dû à la résolution et non à l'écartement.
        let (motion, _) = lifted(0.0, 0.01);
        let paid = settle(
            &[motion],
            &[DVec3::ZERO],
            &[DVec3::ZERO],
            &[(0, 1)],
            1.0 / 120.0,
        );
        assert_eq!(paid[0].back, Some(DVec3::ZERO));
    }

    #[test]
    fn free_flight_and_losses_cost_nothing() {
        let (mut motion, _) = lifted(3.0, 0.0);
        assert!(
            settle(
                &[motion],
                &[DVec3::ZERO],
                &[DVec3::ZERO],
                &[(0, 1)],
                1.0 / 120.0
            )
            .is_empty()
        );
        (motion, _) = lifted(3.0, 0.0);
        motion.velocity *= 0.5;
        assert!(
            settle(
                &[motion],
                &[DVec3::ZERO],
                &[DVec3::ZERO],
                &[(0, 1)],
                1.0 / 120.0
            )
            .is_empty()
        );
    }
}
