//! Menus d'accueil, des paramètres et des sauvegardes : leur contenu et ce que font les choix.
//! Aucun code de fenêtre, pour se tester seul. Un nouveau paramètre est une
//! entrée de plus dans [`Choice`].

use crate::settings::{Play, Precision, Settings};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Page {
    Home,
    Settings,
    /// Liste des sauvegardes à ouvrir.
    Files,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Choice {
    Start(Play),
    Precision,
    Help,
    Stress,
    Eco,
    Live,
    Sound,
    SaveScenario,
    SaveReplay,
    /// Voir les sauvegardes.
    Browse,
    /// La sauvegarde de ce rang.
    File(usize),
    Back,
    Resume,
    Home,
    Quit,
}

/// Ce que l'application doit faire après un choix.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    /// Rester dans le menu.
    Stay,
    /// Entrer dans ce mode, scène neuve.
    Start(Play),
    /// La précision a changé : l'appliquer à la scène.
    Precision,
    /// Le mode éco a changé : l'appliquer à la scène.
    Eco,
    SaveScenario,
    SaveReplay,
    Browse,
    /// Ouvrir cette sauvegarde.
    Open(String),
    Back,
    Resume,
    Home,
    Quit,
}

/// Lignes du titre, avant la première entrée.
const HEADER: usize = 2;
/// Sauvegardes proposées au plus : les plus récentes.
const SHOWN: usize = 12;

#[derive(Debug, Clone)]
pub struct Menu {
    pub page: Page,
    selected: usize,
    files: Vec<String>,
    /// Réponse à la dernière demande, affichée sous la liste.
    pub note: String,
}

impl Menu {
    pub fn new(page: Page) -> Self {
        Self {
            page,
            selected: 0,
            files: Vec::new(),
            note: String::new(),
        }
    }

    /// La liste des sauvegardes, la plus récente d'abord.
    pub fn files(mut files: Vec<String>) -> Self {
        files.truncate(SHOWN);
        Self {
            files,
            ..Self::new(Page::Files)
        }
    }

    fn choices(&self) -> Vec<Choice> {
        match self.page {
            Page::Home => vec![
                Choice::Start(Play::Game),
                Choice::Start(Play::Lab),
                Choice::Browse,
                Choice::Quit,
            ],
            Page::Settings => vec![
                Choice::Precision,
                Choice::Help,
                Choice::Stress,
                Choice::Eco,
                Choice::Live,
                Choice::Sound,
                Choice::SaveScenario,
                Choice::SaveReplay,
                Choice::Browse,
                Choice::Resume,
                Choice::Home,
                Choice::Quit,
            ],
            Page::Files => (0..self.files.len())
                .map(Choice::File)
                .chain([Choice::Back])
                .collect(),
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
            Choice::Live => {
                settings.live = !settings.live;
                Outcome::Stay
            }
            Choice::Sound => {
                let level = i32::from(settings.sound) + notches;
                settings.sound = level.clamp(0, i32::from(Settings::LOUDEST)) as u8;
                Outcome::Stay
            }
            Choice::Eco => {
                settings.eco = !settings.eco;
                Outcome::Eco
            }
            _ => Outcome::Stay,
        }
    }

    /// Entrée ou clic sur l'entrée sélectionnée.
    pub fn activate(&self, settings: &mut Settings) -> Outcome {
        match self.choices()[self.selected] {
            Choice::Start(play) => Outcome::Start(play),
            Choice::SaveScenario => Outcome::SaveScenario,
            Choice::SaveReplay => Outcome::SaveReplay,
            Choice::Browse => Outcome::Browse,
            Choice::File(rank) => Outcome::Open(self.files[rank].clone()),
            Choice::Back => Outcome::Back,
            // Au bout du curseur, on repart du début.
            Choice::Precision if settings.precision.level() == Precision::LEVELS => {
                settings.precision = Precision::new(1);
                Outcome::Precision
            }
            Choice::Sound if settings.sound == Settings::LOUDEST => {
                settings.sound = 0;
                Outcome::Stay
            }
            Choice::Precision
            | Choice::Help
            | Choice::Stress
            | Choice::Eco
            | Choice::Live
            | Choice::Sound => self.adjust(1, settings),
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
            Page::Files if self.files.is_empty() => "AUCUNE SAUVEGARDE".to_string(),
            Page::Files => "OUVRIR UNE SAUVEGARDE".to_string(),
        };
        let yes = |value: bool| if value { "OUI" } else { "NON" };
        let mut lines = vec![title, String::new()];
        for (index, choice) in self.choices().into_iter().enumerate() {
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
                Choice::Eco if settings.play == Play::Lab => {
                    "MODE ECO: NON (AU JEU SEULEMENT)".to_string()
                }
                Choice::Eco => format!("MODE ECO: {}", yes(settings.eco)),
                Choice::Live => format!("LUMIERE EN DIRECT: {}", yes(settings.live)),
                Choice::Sound if settings.sound == 0 => "SON: COUPE".to_string(),
                Choice::Sound => format!("SON: {}/{}", settings.sound, Settings::LOUDEST),
                Choice::SaveScenario => "SAUVEGARDER LE SCENARIO DE DEPART".to_string(),
                Choice::SaveReplay => "SAUVEGARDER LE REPLAY".to_string(),
                Choice::Browse => "OUVRIR UNE SAUVEGARDE".to_string(),
                Choice::File(rank) => self.files[rank].to_uppercase(),
                Choice::Back => "RETOUR".to_string(),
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
            Choice::Live => {
                lines.push("VRAIES OMBRES ET REFLETS, UN PEU DE GRAIN".into());
                lines.push("DEMANDE BEAUCOUP A LA CARTE GRAPHIQUE".into());
            }
            Choice::Sound => {
                lines.push("CHOCS ET CASSURES, AU JEU SEULEMENT".into());
            }
            Choice::Eco => {
                lines.push("MOINS DE CALCUL POUR LES TAS DE DEBRIS".into());
                lines.push("LES DEBRIS FINISSENT UN PEU AILLEURS".into());
            }
            _ => {}
        }
        if !self.note.is_empty() {
            lines.push(self.note.clone());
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
    fn the_file_page_opens_the_chosen_save() {
        let mut settings = Settings::default();
        let mut menu = Menu::files(vec!["replay-01.spr".into(), "scenario-02.spg".into()]);
        menu.move_by(1);
        assert_eq!(
            menu.activate(&mut settings),
            Outcome::Open("scenario-02.spg".into())
        );
        menu.move_by(1);
        assert_eq!(menu.activate(&mut settings), Outcome::Back);
        assert_eq!(
            Menu::files(Vec::new()).activate(&mut settings),
            Outcome::Back
        );
        let many = (0..40).map(|i| format!("replay-{i}.spr")).collect();
        assert_eq!(
            Menu::files(many).lines(&settings).len(),
            HEADER + (SHOWN + 1) + 3
        );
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

    #[test]
    fn the_volume_stays_in_range_and_wraps_on_enter() {
        let mut settings = Settings::default();
        let mut menu = Menu::new(Page::Settings);
        menu.move_by(5);
        for _ in 0..9 {
            menu.adjust(1, &mut settings);
        }
        assert_eq!(settings.sound, Settings::LOUDEST);
        menu.activate(&mut settings);
        assert_eq!(settings.sound, 0);
        menu.adjust(-1, &mut settings);
        assert_eq!(settings.sound, 0);
        assert!(menu.lines(&settings).iter().any(|l| l == "> SON: COUPE"));
    }

    #[test]
    fn the_eco_switch_toggles_and_says_it_is_for_the_game() {
        let mut settings = Settings::default();
        let mut menu = Menu::new(Page::Settings);
        menu.move_by(3);
        assert_eq!(menu.activate(&mut settings), Outcome::Eco);
        assert!(settings.eco);
        assert!(menu.lines(&settings).iter().any(|l| l == "> MODE ECO: OUI"));
        settings.play = Play::Lab;
        assert!(
            menu.lines(&settings)
                .iter()
                .any(|l| l.contains("AU JEU SEULEMENT"))
        );
        assert_eq!(menu.adjust(1, &mut settings), Outcome::Eco);
        assert!(!settings.eco);
    }
}
