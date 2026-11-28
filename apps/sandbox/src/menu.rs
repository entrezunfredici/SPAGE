//! Menus d'accueil et des paramètres : leur contenu et ce que font les choix.
//! Aucun code de fenêtre, pour se tester seul. Un nouveau paramètre est une
//! entrée de plus dans [`Choice`].

use crate::settings::{Play, Precision, Settings};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Page {
    Home,
    Settings,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Choice {
    Start(Play),
    Precision,
    Help,
    Stress,
    Resume,
    Home,
    Quit,
}

/// Ce que l'application doit faire après un choix.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// Rester dans le menu.
    Stay,
    /// Entrer dans ce mode, scène neuve.
    Start(Play),
    /// La précision a changé : l'appliquer à la scène.
    Precision,
    Resume,
    Home,
    Quit,
}

/// Lignes du titre, avant la première entrée.
const HEADER: usize = 2;

#[derive(Debug, Clone, Copy)]
pub struct Menu {
    pub page: Page,
    selected: usize,
}

impl Menu {
    pub fn new(page: Page) -> Self {
        Self { page, selected: 0 }
    }

    fn choices(self) -> &'static [Choice] {
        match self.page {
            Page::Home => &[
                Choice::Start(Play::Game),
                Choice::Start(Play::Lab),
                Choice::Quit,
            ],
            Page::Settings => &[
                Choice::Precision,
                Choice::Help,
                Choice::Stress,
                Choice::Resume,
                Choice::Home,
                Choice::Quit,
            ],
        }
    }

    /// Entrée voisine, en boucle.
    pub fn move_by(&mut self, steps: i32) {
        let count = self.choices().len() as i32;
        self.selected = (self.selected as i32 + steps).rem_euclid(count) as usize;
    }

    /// Sélectionne l'entrée écrite sur cette ligne, s'il y en a une.
    pub fn point(&mut self, line: usize) -> bool {
        let found = line
            .checked_sub(HEADER)
            .filter(|&index| index < self.choices().len());
        if let Some(index) = found {
            self.selected = index;
        }
        found.is_some()
    }

    /// Flèches gauche et droite : règle l'entrée sélectionnée.
    pub fn adjust(&self, notches: i32, settings: &mut Settings) -> Outcome {
        match self.choices()[self.selected] {
            Choice::Precision => {
                let next = settings.precision.step(notches);
                if next == settings.precision {
                    return Outcome::Stay;
                }
                settings.precision = next;
                Outcome::Precision
            }
            Choice::Help => {
                settings.help = !settings.help;
                Outcome::Stay
            }
            Choice::Stress => {
                settings.stress = !settings.stress;
                Outcome::Stay
            }
            _ => Outcome::Stay,
        }
    }

    /// Entrée ou clic sur l'entrée sélectionnée.
    pub fn activate(&self, settings: &mut Settings) -> Outcome {
        match self.choices()[self.selected] {
            Choice::Start(play) => Outcome::Start(play),
            // Au bout du curseur, on repart du début.
            Choice::Precision if settings.precision.level() == Precision::LEVELS => {
                settings.precision = Precision::new(1);
                Outcome::Precision
            }
            Choice::Precision | Choice::Help | Choice::Stress => self.adjust(1, settings),
            Choice::Resume => Outcome::Resume,
            Choice::Home => Outcome::Home,
            Choice::Quit => Outcome::Quit,
        }
    }

    /// Texte à l'écran, dans les seuls caractères de la police.
    pub fn lines(&self, settings: &Settings) -> Vec<String> {
        let title = match self.page {
            Page::Home => "SPAGE : CHOISIR UN MODE".to_string(),
            Page::Settings => format!("PARAMETRES - {}", settings.play.name()),
        };
        let yes = |value: bool| if value { "OUI" } else { "NON" };
        let mut lines = vec![title, String::new()];
        for (index, &choice) in self.choices().iter().enumerate() {
            let text = match choice {
                Choice::Start(play) => play.name().to_string(),
                Choice::Precision => {
                    let level = settings.precision.level();
                    let bar: String = (1..=Precision::LEVELS)
                        .map(|i| if i <= level { '=' } else { '-' })
                        .collect();
                    format!(
                        "PRECISION: < [{bar}] > {level}/{} {}",
                        Precision::LEVELS,
                        settings.precision.name()
                    )
                }
                Choice::Help => format!("AIDE AFFICHEE: {}", yes(settings.help)),
                Choice::Stress => format!("EFFORTS EN COULEUR: {}", yes(settings.stress)),
                Choice::Resume => "REPRENDRE".to_string(),
                Choice::Home => "MENU PRINCIPAL".to_string(),
                Choice::Quit => "QUITTER".to_string(),
            };
            let mark = if index == self.selected { ">" } else { " " };
            lines.push(format!("{mark} {text}"));
        }
        lines.push(String::new());
        match self.choices()[self.selected] {
            Choice::Start(Play::Game) => {
                lines.push("TEMPS REEL, AVEC DES SIMPLIFICATIONS".into());
            }
            Choice::Start(Play::Lab) => {
                lines.push("PRECISION MAXIMALE, MEME PLUS LENT QUE LE TEMPS REEL".into());
                lines.push("CONSTRUIRE EN PAUSE, PUIS P POUR LANCER LE CALCUL".into());
            }
            Choice::Precision => {
                lines.push("BASSE: PLUS FLUIDE, LES PIECES PEUVENT TREMBLER".into());
                lines.push("HAUTE: PLUS FIDELE, PLUS LENT".into());
            }
            _ => {}
        }
        lines.push(String::new());
        lines.push("FLECHES: CHOISIR ET REGLER   ENTREE OU CLIC: VALIDER".into());
        lines
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_home_page_starts_either_mode() {
        let mut settings = Settings::default();
        let mut menu = Menu::new(Page::Home);
        assert_eq!(menu.activate(&mut settings), Outcome::Start(Play::Game));
        menu.move_by(1);
        assert_eq!(menu.activate(&mut settings), Outcome::Start(Play::Lab));
        // La ligne cliquée est celle où le nom est écrit.
        for (line, text) in menu.lines(&settings).iter().enumerate() {
            if text.contains("JEU (OPTIMIX)") {
                assert!(menu.point(line));
            }
        }
        assert_eq!(menu.activate(&mut settings), Outcome::Start(Play::Game));
        assert!(!menu.point(0) && !menu.point(99));
        menu.move_by(-1);
        assert_eq!(menu.activate(&mut settings), Outcome::Quit);
    }

    #[test]
    fn the_precision_cursor_moves_and_reports_changes() {
        let mut settings = Settings::default();
        let menu = Menu::new(Page::Settings);
        assert_eq!(menu.adjust(1, &mut settings), Outcome::Precision);
        assert_eq!(settings.precision.level(), 4);
        assert_eq!(menu.adjust(1, &mut settings), Outcome::Precision);
        // Au bout : rien ne change, un clic revient au début.
        assert_eq!(menu.adjust(1, &mut settings), Outcome::Stay);
        assert_eq!(menu.activate(&mut settings), Outcome::Precision);
        assert_eq!(settings.precision.level(), 1);
    }
}
