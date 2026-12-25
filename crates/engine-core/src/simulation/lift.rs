//! Travail de la séparation des recouvrements : qui le paie.
//! Voir `.agents/knowledge/physics/mechanics/contacts.md`.
//!
//! Écarter deux corps peut soulever tout ce qui repose dessus. Personne ne fournit
//! ce travail : il est pris sur la vitesse du groupe de corps poussés ensemble ; un
//! groupe qui n'a pas de quoi payer reprend sa pose du début du pas, qui ne se
//! recouvrait pas et dont l'énergie est connue.

use super::*;

/// Une facture au plus égale à ce que la force du pas donne en un pas à un corps
/// immobile (`F² h² / 2 m`, soit `0,3 mm` de levée à 120 Hz), et qui dépasse cette
/// part de l'énergie du groupe, n'est payée qu'à hauteur de ce que le groupe a gagné
/// pendant le pas entier : sinon une pièce qui commence à basculer, presque sans
/// vitesse, resterait figée.
const NEGLIGIBLE: f64 = 1e-2;
/// Part de cette même borne qui n'est que de l'arrondi (`0,3 nm` de levée à 120 Hz) :
/// une pile au repos ne doit pas être défaite pour si peu.
const ROUNDING: f64 = 1e-6;

/// Un corps mobile, son énergie cinétique et ce que sa séparation a coûté.
pub(super) struct Lifted {
    pub(super) mass: f64,
    pub(super) force: DVec3,
    pub(super) velocity: DVec3,
    pub(super) rotation: f64,
    /// Travail contre les forces, moins ce que le corps a déjà payé (J) ; négatif
    /// pour un corps descendu.
    pub(super) bill: f64,
    /// Énergie gagnée par rapport au vol libre, contacts compris, moteurs exclus (J).
    pub(super) gain: f64,
}

/// Ce que devient un groupe de corps poussés ensemble.
pub(super) enum Outcome {
    /// Vitesses, relatives au mouvement d'ensemble `drift`, multipliées par `factor`.
    Slowed { drift: DVec3, factor: f64 },
    /// De quoi payer manque : pose du début du pas. `anchored` : un corps fixe en est.
    Undone { anchored: bool },
}

/// Règle les factures, groupe par groupe. `links` relie les corps poussés l'un par
/// l'autre ; `fixed(i)` est vrai pour un corps qui ne bouge pas, `kept(i)` pour un
/// corps dont la pose ne peut pas être reprise. `h` est la durée du pas.
pub(super) fn charge(
    bodies: &[Lifted],
    links: &[(usize, usize)],
    fixed: impl Fn(usize) -> bool,
    kept: impl Fn(usize) -> bool,
    h: f64,
) -> Vec<(Vec<usize>, Outcome)> {
    let mut settled = Vec::new();
    for (members, anchored) in balance::groups(bodies.len(), links, fixed) {
        let mut bill: f64 = members.iter().map(|&i| bodies[i].bill).sum();
        let small: f64 = members
            .iter()
            .filter(|&&i| bodies[i].bill > 0.0)
            .map(|&i| 0.5 * bodies[i].force.length_squared() * h * h / bodies[i].mass)
            .sum();
        if bill <= ROUNDING * small {
            continue;
        }
        let mass: f64 = members.iter().map(|&i| bodies[i].mass).sum();
        // Sans appui fixe, le mouvement d'ensemble du groupe est conservé.
        let drift = if anchored {
            DVec3::ZERO
        } else {
            members
                .iter()
                .map(|&i| bodies[i].velocity * (bodies[i].mass / mass))
                .sum()
        };
        let available: f64 = members
            .iter()
            .map(|&i| {
                let body = &bodies[i];
                0.5 * body.mass * (body.velocity - drift).length_squared() + body.rotation
            })
            .sum();
        if bill <= small && bill > NEGLIGIBLE * available {
            bill = bill.min(members.iter().map(|&i| bodies[i].gain).sum());
            if bill <= ROUNDING * small {
                continue;
            }
        }
        let outcome = if bill <= available {
            let factor = (1.0 - bill / available).sqrt();
            Outcome::Slowed { drift, factor }
        } else if members.iter().any(|&i| kept(i)) {
            // Tout ce qui peut l'être est payé.
            Outcome::Slowed { drift, factor: 0.0 }
        } else {
            Outcome::Undone { anchored }
        };
        settled.push((members, outcome));
    }
    settled
}

#[cfg(test)]
mod tests {
    use super::*;

    const H: f64 = 1.0 / 120.0;

    fn body(mass: f64, velocity: DVec3, bill: f64, gain: f64) -> Lifted {
        Lifted {
            mass,
            force: -9.81 * mass * DVec3::Z,
            velocity,
            rotation: 0.0,
            bill,
            gain,
        }
    }

    fn settle(bodies: &[Lifted], links: &[(usize, usize)]) -> Vec<(Vec<usize>, Outcome)> {
        charge(bodies, links, |_| false, |_| false, H)
    }

    /// Posé sur un corps fixe (rang 2), un groupe paie toute sa facture, et le corps
    /// descendu en couvre une partie.
    #[test]
    fn a_moving_group_pays_exactly_its_bill() {
        let bodies = [
            body(10.0, DVec3::new(3.0, 0.0, 0.0), 12.0, 12.0),
            body(5.0, DVec3::new(0.0, 2.0, 0.0), -2.0, -2.0),
        ];
        let settled = settle(&bodies, &[(0, 1), (0, 2)]);
        let [(members, Outcome::Slowed { drift, factor })] = settled.as_slice() else {
            panic!("un seul groupe, ralenti");
        };
        assert_eq!((members.as_slice(), *drift), (&[0, 1][..], DVec3::ZERO));
        let before = 0.5 * 10.0 * 9.0 + 0.5 * 5.0 * 4.0;
        assert!((before * (1.0 - factor * factor) - 10.0).abs() < 1e-9);
    }

    /// Sans appui fixe, seule la vitesse relative paie : la quantité de mouvement
    /// est conservée.
    #[test]
    fn a_flying_group_keeps_its_momentum() {
        let bodies = [
            body(1.0, DVec3::new(9.0, 0.0, 0.0), 3.0, 3.0),
            body(2.0, DVec3::new(3.0, 0.0, 0.0), 0.0, 0.0),
        ];
        let settled = settle(&bodies, &[(0, 1)]);
        let [(_, Outcome::Slowed { drift, factor })] = settled.as_slice() else {
            panic!("un seul groupe, ralenti");
        };
        let after = |b: &Lifted| *drift + (b.velocity - *drift) * *factor;
        let momentum: DVec3 = bodies.iter().map(|b| after(b) * b.mass).sum();
        assert!((momentum.x - 15.0).abs() < 1e-12);
        let kinetic: f64 = bodies
            .iter()
            .map(|b| 0.5 * b.mass * (b.velocity.length_squared() - after(b).length_squared()))
            .sum();
        assert!((kinetic - 3.0).abs() < 1e-9, "{kinetic} J payés");
    }

    /// Une levée que rien ne peut payer est défaite.
    #[test]
    fn a_group_at_rest_cannot_be_lifted() {
        let settled = settle(&[body(100.0, DVec3::ZERO, 40.0, 40.0)], &[(0, 1)]);
        assert!(matches!(
            settled.as_slice(),
            [(_, Outcome::Undone { anchored: true })]
        ));
    }

    /// Un basculement naissant ne gagne pas d'énergie sur le pas : il n'est pas
    /// figé. La même petite levée, si elle en crée, est défaite.
    #[test]
    fn a_small_lift_is_free_only_if_no_energy_appears() {
        // Moins que `m g² h² / 2 = 0,33 J`.
        let slow = DVec3::new(1e-3, 0.0, 0.0);
        assert!(settle(&[body(100.0, slow, 0.1, -1e-3)], &[(0, 1)]).is_empty());
        assert!(matches!(
            settle(&[body(100.0, slow, 0.1, 0.1)], &[(0, 1)]).as_slice(),
            [(_, Outcome::Undone { .. })]
        ));
    }
}
