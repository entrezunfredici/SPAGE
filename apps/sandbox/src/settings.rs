//! Réglages choisis par le joueur : mode, précision et affichage.

use physics_structures::Detail;

/// Comment on se sert de la simulation
/// ([ADR 0007](../../../.agents/design/adr/0007-reference-frames-and-simulation-modes.md)).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Play {
    /// Optimix : en temps réel, avec des simplifications.
    Game,
    /// SimulMax : précision d'abord, même plus lent que le temps réel.
    Lab,
}

impl Play {
    pub fn name(self) -> &'static str {
        match self {
            Self::Game => "JEU (OPTIMIX)",
            Self::Lab => "LABORATOIRE (SIMULMAX)",
        }
    }

    /// Précision proposée à l'entrée dans ce mode.
    pub fn precision(self) -> Precision {
        match self {
            Self::Game => Precision::default(),
            Self::Lab => Precision::new(Precision::LEVELS),
        }
    }
}

/// Effort consacré au calcul à un niveau de précision.
#[derive(Debug, Clone, Copy)]
pub struct Effort {
    /// Itérations au plus pour les appuis.
    pub iterations: usize,
    /// Tours au plus pour écarter les recouvrements.
    pub separations: usize,
    /// Recouvrement toléré, relatif à la taille des pièces.
    pub slop: f64,
    /// Les groupes immobiles cessent d'être calculés.
    pub sleeping: bool,
    /// Finesse de la casse des pièces sollicitées.
    pub detail: Detail,
}

/// Curseur entre rapidité (1) et précision (5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Precision(u8);

impl Precision {
    pub const LEVELS: u8 = 5;

    pub fn new(level: u8) -> Self {
        Self(level.clamp(1, Self::LEVELS))
    }

    pub fn level(self) -> u8 {
        self.0
    }

    /// Niveau voisin, sans dépasser les extrémités.
    pub fn step(self, notches: i32) -> Self {
        let level = i32::from(self.0).saturating_add(notches);
        Self::new(level.clamp(1, i32::from(Self::LEVELS)) as u8)
    }

    pub fn name(self) -> &'static str {
        match self.0 {
            1 => "TRES RAPIDE",
            2 => "RAPIDE",
            3 => "EQUILIBREE",
            4 => "PRECISE",
            _ => "MAXIMALE",
        }
    }

    pub fn effort(self) -> Effort {
        let (iterations, separations, slop) = match self.0 {
            1 => (60, 8, 1e-4),
            2 => (100, 12, 3e-5),
            // 60 tours : à 20, un tas de 125 cubes gardait `0,5 mm` de recouvrement.
            3 => (150, 60, 1e-5),
            4 => (600, 120, 1e-7),
            // Les valeurs par défaut du moteur.
            _ => (4_000, 200, 1e-9),
        };
        Effort {
            iterations,
            separations,
            slop,
            sleeping: self.0 < Self::LEVELS,
            detail: match self.0 {
                1..=3 => Detail::STANDARD,
                4 => Detail {
                    positions: 16,
                    thinnest: 0.03,
                    oblique: false,
                },
                _ => Detail {
                    positions: 16,
                    thinnest: 0.02,
                    oblique: true,
                },
            },
        }
    }
}

impl Default for Precision {
    fn default() -> Self {
        Self(3)
    }
}

/// Vitesse du temps au jeu. Le pas de calcul ne change pas : il y en a moins par
/// seconde réelle, donc plus de temps pour chacun.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Speed {
    #[default]
    Real,
    Half,
    Quarter,
}

impl Speed {
    const ALL: [Self; 3] = [Self::Quarter, Self::Half, Self::Real];

    pub fn percent(self) -> u8 {
        match self {
            Self::Real => 100,
            Self::Half => 50,
            Self::Quarter => 25,
        }
    }

    /// Temps simulé par seconde réelle.
    pub fn factor(self) -> f64 {
        f64::from(self.percent()) / 100.0
    }

    /// Vitesse voisine, sans dépasser les extrémités.
    pub fn step(self, notches: i32) -> Self {
        let rank = Self::ALL.iter().position(|&s| s == self).unwrap_or(0) as i32;
        Self::ALL[(rank + notches).clamp(0, Self::ALL.len() as i32 - 1) as usize]
    }
}

/// Tout ce que le menu des paramètres règle.
#[derive(Debug, Clone, Copy)]
pub struct Settings {
    pub play: Play,
    pub precision: Precision,
    /// Vitesse du temps, au jeu seulement.
    pub speed: Speed,
    /// Ralenti et caméra sur les explosions et les écroulements, au jeu seulement.
    pub spectacle: bool,
    pub help: bool,
    /// Pièces colorées selon leurs efforts.
    pub stress: bool,
    /// Une pièce à poser se colle à ses voisines et s'aligne sur leurs bords.
    pub magnet: bool,
    /// Mode éco, choisi par le joueur ; il ne s'applique qu'au jeu.
    pub eco: bool,
    /// Les pièces chauffent à leur vraie vitesse, et non bien plus vite.
    pub true_heat: bool,
    /// Lumière en direct (`live.rs`) à la place de l'affichage ordinaire.
    pub live: bool,
    /// Volume du son, de 0 (coupé) à [`Self::LOUDEST`].
    pub sound: u8,
}

impl Settings {
    pub const LOUDEST: u8 = 5;

    /// Le mode éco agit : au jeu seulement, le laboratoire reste exact.
    pub fn eco_active(&self) -> bool {
        self.eco && self.play == Play::Game
    }
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            play: Play::Game,
            precision: Precision::default(),
            speed: Speed::default(),
            spectacle: false,
            help: true,
            stress: false,
            magnet: true,
            eco: false,
            true_heat: false,
            live: false,
            sound: 3,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_higher_level_never_computes_less() {
        for level in 2..=Precision::LEVELS {
            let (less, more) = (
                Precision::new(level - 1).effort(),
                Precision::new(level).effort(),
            );
            assert!(more.iterations > less.iterations && more.separations > less.separations);
            assert!(more.slop < less.slop);
        }
        assert_eq!(Precision::default().step(9).level(), Precision::LEVELS);
        assert_eq!(Precision::default().step(-9).level(), 1);
        assert!(!Play::Lab.precision().effort().sleeping);
        assert!(Play::Game.precision().effort().sleeping);
    }

    #[test]
    fn time_runs_at_full_speed_unless_slowed() {
        assert_eq!(Settings::default().speed.factor(), 1.0);
        assert_eq!(Speed::Real.step(1), Speed::Real);
        assert_eq!(Speed::Real.step(-1).percent(), 50);
        assert_eq!(Speed::Real.step(-2).percent(), 25);
        assert_eq!(Speed::Quarter.step(-1), Speed::Quarter);
    }

    #[test]
    fn eco_is_off_by_default_and_never_in_the_lab() {
        let mut settings = Settings::default();
        assert!(!settings.eco_active());
        settings.eco = true;
        assert!(settings.eco_active());
        settings.play = Play::Lab;
        assert!(!settings.eco_active());
    }
}
