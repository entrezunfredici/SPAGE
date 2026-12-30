//! Le syndrome d'irradiation aiguë dans le temps : des nausées, un répit, puis la
//! maladie. Les plages viennent de la page des CDC *Acute Radiation Syndrome* ; la
//! valeur retenue dans chaque plage est un **choix** du jeu, d'autant plus tôt que
//! la dose est forte.

const MINUTE: f64 = 60.0;
const HOUR: f64 = 3600.0;
const DAY: f64 = 86_400.0;

/// Dose au-delà de laquelle le syndrome apparaît, Sv.
pub const THRESHOLD: f64 = 0.7;

/// Dates d'une maladie, en secondes depuis l'irradiation.
struct Course {
    nausea: f64,
    respite: f64,
    sickness: f64,
    end: f64,
    fatal: bool,
}

/// Où en est le malade, avec le temps avant l'étape suivante, s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Stage {
    Well,
    Waiting(f64),
    Nausea(f64),
    Respite(f64),
    Sick,
    Recovered,
    Dead,
}

fn course(dose: f64) -> Course {
    if dose < 10.0 {
        // Moelle : nausées entre 1 h et 2 jours, répit de 1 à 6 semaines.
        let t = (dose / THRESHOLD).ln() / (10.0 / THRESHOLD).ln();
        let nausea = 2.0 * DAY * (1.0_f64 / 48.0).powf(t);
        let respite = nausea + DAY;
        let sickness = respite + 6.0 * 7.0 * DAY * (1.0_f64 / 6.0).powf(t);
        Course {
            nausea,
            respite,
            sickness,
            end: sickness + 6.0 * 7.0 * DAY,
            fatal: dose >= 4.0,
        }
    } else if dose < 50.0 {
        // Tube digestif : mort en moins de deux semaines.
        Course {
            nausea: 2.0 * HOUR,
            respite: 2.0 * DAY,
            sickness: 6.0 * DAY,
            end: 14.0 * DAY,
            fatal: true,
        }
    } else {
        // Système nerveux : mort en moins de trois jours.
        Course {
            nausea: 10.0 * MINUTE,
            respite: 2.0 * HOUR,
            sickness: 5.5 * HOUR,
            end: 3.0 * DAY,
            fatal: true,
        }
    }
}

/// Étape atteinte `since` secondes après une dose de `dose` Sv.
pub fn stage(dose: f64, since: f64) -> Stage {
    if dose < THRESHOLD {
        return Stage::Well;
    }
    let course = course(dose);
    if since < course.nausea {
        Stage::Waiting(course.nausea - since)
    } else if since < course.respite {
        Stage::Nausea(course.respite - since)
    } else if since < course.sickness {
        Stage::Respite(course.sickness - since)
    } else if since < course.end {
        Stage::Sick
    } else if course.fatal {
        Stage::Dead
    } else {
        Stage::Recovered
    }
}

/// Ce qu'une dose fera.
pub fn outlook(dose: f64) -> &'static str {
    match dose {
        d if d < 0.1 => "AUCUN EFFET VISIBLE",
        d if d < THRESHOLD => "PRISE DE SANG ANORMALE, RISQUE DE CANCER AUGMENTE",
        d if d < 4.0 => "ATTEINTE DE LA MOELLE",
        d if d < 10.0 => "ATTEINTE DE LA MOELLE, MORTELLE SANS SOINS LOURDS",
        d if d < 50.0 => "ATTEINTE DIGESTIVE, MORTELLE",
        _ => "ATTEINTE DU SYSTEME NERVEUX, MORTELLE",
    }
}

/// Ce qui reste de vitesse au malade, de 0 à 1.
pub fn vigor(dose: f64, since: f64) -> f64 {
    let severity = match dose {
        d if d < 1.0 => 0.8,
        d if d < 4.0 => 0.6,
        d if d < 8.0 => 0.3,
        _ => 0.1,
    };
    match stage(dose, since) {
        Stage::Nausea(_) => f64::max(severity, 0.3),
        Stage::Sick => severity,
        Stage::Dead => 0.05,
        _ => 1.0,
    }
}

fn duration(seconds: f64) -> String {
    match seconds {
        s if s >= 2.0 * 7.0 * DAY => format!("{:.0} SEMAINES", s / (7.0 * DAY)),
        s if s >= 2.0 * DAY => format!("{:.0} JOURS", s / DAY),
        s if s >= 2.0 * HOUR => format!("{:.0} H", s / HOUR),
        s if s >= MINUTE => format!("{:.0} MIN", s / MINUTE),
        s => format!("{s:.0} S"),
    }
}

/// La ligne à afficher, s'il y a lieu.
pub fn line(dose: f64, since: f64) -> Option<String> {
    Some(match stage(dose, since) {
        Stage::Well => return None,
        Stage::Waiting(left) => format!("IRRADIE : NAUSEES DANS {}", duration(left)),
        Stage::Nausea(left) => format!("NAUSEES ET VOMISSEMENTS, ENCORE {}", duration(left)),
        Stage::Respite(left) => {
            format!(
                "REPIT APPARENT : LA MALADIE REVIENT DANS {}",
                duration(left)
            )
        }
        Stage::Sick => "MALADIE DECLAREE : VOUS MARCHEZ AU RALENTI".into(),
        Stage::Recovered => "GUERISON".into(),
        Stage::Dead => "DOSE MORTELLE : A CE STADE VOUS SERIEZ MORT".into(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_illness_comes_later_and_sooner_with_dose() {
        // Rien de suite : la dose n'agit qu'après des heures.
        assert_eq!(vigor(2.0, 60.0), 1.0);
        assert!(matches!(stage(2.0, 60.0), Stage::Waiting(_)));
        // Nausées dans la plage des CDC, 1 h à 2 jours.
        for dose in [0.7, 2.0, 6.0, 9.9] {
            let nausea = course(dose).nausea;
            assert!(
                (HOUR - 1.0..=2.0 * DAY).contains(&nausea),
                "{dose} {nausea}"
            );
        }
        assert!(course(6.0).nausea < course(2.0).nausea);
        assert!(course(6.0).sickness < course(2.0).sickness);
        // Guérison sous 4 Sv, mort au-delà.
        assert_eq!(stage(2.0, 200.0 * DAY), Stage::Recovered);
        assert_eq!(stage(6.0, 200.0 * DAY), Stage::Dead);
        assert_eq!(stage(20.0, 15.0 * DAY), Stage::Dead);
        assert_eq!(stage(80.0, 4.0 * DAY), Stage::Dead);
        assert_eq!(stage(0.5, DAY), Stage::Well);
    }
}
