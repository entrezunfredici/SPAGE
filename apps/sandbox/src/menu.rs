//! Menus d'accueil, des paramètres et des sauvegardes : leur contenu et ce que font les choix.
//! Aucun code de fenêtre, pour se tester seul. Un nouveau paramètre est une
//! entrée de plus dans [`Choice`].

use crate::scene::Kind;
use crate::settings::{Play, Precision, Settings, Speed};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Page {
    Home,
    Settings,
    /// Liste des sauvegardes à ouvrir.
    Files,
    /// Inventaire d'objets.
    Objects,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Choice {
    Start(Play),
    Scene,
    /// Aller aux paramètres.
    Settings,
    Precision,
    Speed,
    Spectacle,
    Help,
    Stress,
    Magnet,
    Eco,
    Heat,
    Live,
    Sound,
    SaveScenario,
    SaveReplay,
    /// Voir les sauvegardes.
    Browse,
    /// La sauvegarde de ce rang.
    File(usize),
    /// Faire un objet de la construction visée.
    Capture,
    /// L'objet de ce rang.
    Object(usize),
    /// Modéliser et assembler des pièces.
    Workshop,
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
    /// Passer à cette scène.
    Scene(Kind),
    /// La précision a changé : l'appliquer à la scène.
    Precision,
    /// Le mode éco a changé : l'appliquer à la scène.
    Eco,
    /// La vitesse de chauffe a changé : l'appliquer à la scène.
    Heat,
    SaveScenario,
    SaveReplay,
    Browse,
    /// Ouvrir les paramètres.
    Settings,
    /// Ouvrir cette sauvegarde.
    Open(String),
    Capture,
    /// Prendre l'objet de ce rang.
    Take(usize),
    /// Effacer l'objet de ce rang.
    Discard(usize),
    Workshop,
    Back,
    Resume,
    Home,
    Quit,
}

/// Lignes du titre, avant la première entrée.
const HEADER: usize = 2;
/// Sauvegardes proposées au plus : les plus récentes.
const SHOWN: usize = 12;
/// Objets montrés à la fois.
const WINDOW: usize = 18;

/// Une ligne de l'inventaire d'objets.
#[derive(Debug, Clone)]
pub struct Item {
    pub family: &'static str,
    pub name: String,
    pub about: String,
    /// Fait par le joueur, qui peut l'effacer.
    pub own: bool,
}

#[derive(Debug, Clone)]
pub struct Menu {
    pub page: Page,
    selected: usize,
    /// La scène choisie.
    scene: Kind,
    /// Une partie est en cours ; sinon les paramètres s'ouvrent de l'accueil.
    playing: bool,
    files: Vec<String>,
    objects: Vec<Item>,
    /// Première entrée affichée d'une longue liste.
    top: usize,
    /// Objet à effacer si on le demande une seconde fois.
    doomed: Option<usize>,
    /// Réponse à la dernière demande, affichée sous la liste.
    pub note: String,
}

impl Menu {
    pub fn new(page: Page) -> Self {
        Self {
            page,
            selected: 0,
            scene: Kind::Site,
            playing: true,
            files: Vec::new(),
            objects: Vec::new(),
            top: 0,
            doomed: None,
            note: String::new(),
        }
    }

    pub fn with_scene(mut self, scene: Kind) -> Self {
        self.scene = scene;
        self
    }

    pub fn with_playing(mut self, playing: bool) -> Self {
        self.playing = playing;
        self
    }

    /// La liste des sauvegardes, la plus récente d'abord.
    pub fn files(mut files: Vec<String>) -> Self {
        files.truncate(SHOWN);
        Self {
            files,
            ..Self::new(Page::Files)
        }
    }

    /// L'inventaire d'objets.
    pub fn objects(objects: Vec<Item>) -> Self {
        Self {
            objects,
            // Sur le premier objet : la première ligne enregistre.
            selected: 1,
            ..Self::new(Page::Objects)
        }
    }

    /// Demande d'effacer l'objet sélectionné : faite deux fois, elle est exécutée.
    pub fn discard(&mut self) -> Outcome {
        let Choice::Object(rank) = self.choices()[self.selected] else {
            return Outcome::Stay;
        };
        if !self.objects[rank].own {
            self.note = "CET OBJET EST FOURNI: IL NE S EFFACE PAS".into();
            return Outcome::Stay;
        }
        if self.doomed == Some(rank) {
            return Outcome::Discard(rank);
        }
        self.doomed = Some(rank);
        self.note = "SUPPR ENCORE POUR EFFACER CET OBJET POUR TOUJOURS".into();
        Outcome::Stay
    }

    fn choices(&self) -> Vec<Choice> {
        match self.page {
            Page::Home => vec![
                Choice::Start(Play::Game),
                Choice::Start(Play::Lab),
                Choice::Scene,
                Choice::Browse,
                Choice::Workshop,
                Choice::Settings,
                Choice::Quit,
            ],
            // Le mode choisi ensuite fixe la précision ; la scène est à l'accueil.
            Page::Settings if !self.playing => vec![
                Choice::Speed,
                Choice::Spectacle,
                Choice::Help,
                Choice::Stress,
                Choice::Eco,
                Choice::Heat,
                Choice::Live,
                Choice::Sound,
                Choice::Magnet,
                Choice::Back,
            ],
            Page::Settings => vec![
                Choice::Precision,
                Choice::Speed,
                Choice::Spectacle,
                Choice::Help,
                Choice::Stress,
                Choice::Eco,
                Choice::Heat,
                Choice::Live,
                Choice::Sound,
                Choice::Magnet,
                Choice::Scene,
                Choice::SaveScenario,
                Choice::SaveReplay,
                Choice::Browse,
                Choice::Workshop,
                Choice::Resume,
                Choice::Home,
                Choice::Quit,
            ],
            Page::Files => (0..self.files.len())
                .map(Choice::File)
                .chain([Choice::Back])
                .collect(),
            Page::Objects => [Choice::Capture]
                .into_iter()
                .chain((0..self.objects.len()).map(Choice::Object))
                .chain([Choice::Resume])
                .collect(),
        }
    }

    /// Entrée voisine, en boucle.
    pub fn move_by(&mut self, steps: i32) {
        let count = self.choices().len() as i32;
        self.select((self.selected as i32 + steps).rem_euclid(count) as usize);
        if self.page == Page::Objects {
            // La fenêtre suit la sélection.
            let least = (self.selected + 1).saturating_sub(WINDOW);
            self.top = self.top.clamp(least, self.selected);
        }
    }

    fn select(&mut self, index: usize) {
        if index != self.selected && self.doomed.take().is_some() {
            self.note.clear();
        }
        self.selected = index;
    }

    /// Sélectionne l'entrée écrite sur cette ligne, s'il y en a une.
    pub fn point(&mut self, line: usize) -> bool {
        let found = line
            .checked_sub(HEADER)
            .filter(|&row| self.page != Page::Objects || row < WINDOW)
            .map(|row| row + self.top)
            .filter(|&index| index < self.choices().len());
        if let Some(index) = found {
            self.select(index);
        }
        found.is_some()
    }

    /// Flèches gauche et droite : règle l'entrée sélectionnée.
    pub fn adjust(&mut self, notches: i32, settings: &mut Settings) -> Outcome {
        match self.choices()[self.selected] {
            Choice::Scene => {
                let count = Kind::ALL.len() as i32;
                let rank = Kind::ALL.iter().position(|&k| k == self.scene).unwrap_or(0) as i32;
                self.scene = Kind::ALL[(rank + notches).rem_euclid(count) as usize];
                Outcome::Scene(self.scene)
            }
            Choice::Precision => {
                let next = settings.precision.step(notches);
                if next == settings.precision {
                    return Outcome::Stay;
                }
                settings.precision = next;
                Outcome::Precision
            }
            Choice::Speed => {
                settings.speed = settings.speed.step(notches);
                Outcome::Stay
            }
            Choice::Spectacle => {
                settings.spectacle = !settings.spectacle;
                Outcome::Stay
            }
            Choice::Help => {
                settings.help = !settings.help;
                Outcome::Stay
            }
            Choice::Stress => {
                settings.stress = !settings.stress;
                Outcome::Stay
            }
            Choice::Magnet => {
                settings.magnet = !settings.magnet;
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
            Choice::Heat => {
                settings.true_heat = !settings.true_heat;
                Outcome::Heat
            }
            _ => Outcome::Stay,
        }
    }

    /// Entrée ou clic sur l'entrée sélectionnée.
    pub fn activate(&mut self, settings: &mut Settings) -> Outcome {
        match self.choices()[self.selected] {
            Choice::Start(play) => Outcome::Start(play),
            Choice::SaveScenario => Outcome::SaveScenario,
            Choice::SaveReplay => Outcome::SaveReplay,
            Choice::Browse => Outcome::Browse,
            Choice::Settings => Outcome::Settings,
            Choice::File(rank) => Outcome::Open(self.files[rank].clone()),
            Choice::Capture => Outcome::Capture,
            Choice::Object(rank) => Outcome::Take(rank),
            Choice::Workshop => Outcome::Workshop,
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
            // Du plus rapide au plus lent, puis de nouveau à 100 %.
            Choice::Speed if settings.speed == Speed::Quarter => {
                settings.speed = Speed::Real;
                Outcome::Stay
            }
            Choice::Speed => self.adjust(-1, settings),
            Choice::Scene
            | Choice::Precision
            | Choice::Spectacle
            | Choice::Help
            | Choice::Stress
            | Choice::Magnet
            | Choice::Eco
            | Choice::Heat
            | Choice::Live
            | Choice::Sound => self.adjust(1, settings),
            Choice::Resume => Outcome::Resume,
            Choice::Home => Outcome::Home,
            Choice::Quit => Outcome::Quit,
        }
    }

    /// Les réglages du jeu n'agissent pas : une partie de laboratoire est en cours.
    fn lab(&self, settings: &Settings) -> bool {
        self.playing && settings.play == Play::Lab
    }

    /// Texte à l'écran, dans les seuls caractères de la police.
    pub fn lines(&self, settings: &Settings) -> Vec<String> {
        let title = match self.page {
            Page::Home => "SPAGE : CHOISIR UN MODE".to_string(),
            Page::Settings if !self.playing => "PARAMETRES".to_string(),
            Page::Settings => format!("PARAMETRES - {}", settings.play.name()),
            Page::Files if self.files.is_empty() => "AUCUNE SAUVEGARDE".to_string(),
            Page::Files => "OUVRIR UNE SAUVEGARDE".to_string(),
            Page::Objects => "INVENTAIRE D OBJETS".to_string(),
        };
        let yes = |value: bool| if value { "OUI" } else { "NON" };
        let mut lines = vec![title, String::new()];
        let shown = if self.page == Page::Objects {
            WINDOW
        } else {
            usize::MAX
        };
        let choices = self.choices().into_iter().enumerate();
        for (index, choice) in choices.skip(self.top).take(shown) {
            let text = match choice {
                Choice::Start(play) => play.name().to_string(),
                Choice::Scene => format!("SCENE: < {} >", self.scene.name().to_uppercase()),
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
                Choice::Settings => "PARAMETRES".to_string(),
                Choice::Speed if self.lab(settings) => {
                    "VITESSE DU TEMPS: AU JEU SEULEMENT".to_string()
                }
                Choice::Speed => format!("VITESSE DU TEMPS: < {} % >", settings.speed.percent()),
                Choice::Spectacle if self.lab(settings) => {
                    "MODE SPECTACULAIRE: AU JEU SEULEMENT".to_string()
                }
                Choice::Spectacle => format!("MODE SPECTACULAIRE: {}", yes(settings.spectacle)),
                Choice::Help => format!("AIDE AFFICHEE: {}", yes(settings.help)),
                Choice::Stress => format!("EFFORTS EN COULEUR: {}", yes(settings.stress)),
                Choice::Magnet => format!("ATTRACTION DES PIECES: {}", yes(settings.magnet)),
                Choice::Eco if self.lab(settings) => "MODE ECO: NON (AU JEU SEULEMENT)".to_string(),
                Choice::Eco => format!("MODE ECO: {}", yes(settings.eco)),
                Choice::Heat if settings.true_heat => "CHAUFFE DES PIECES: VITESSE REELLE".into(),
                Choice::Heat => "CHAUFFE DES PIECES: ACCELEREE 30 FOIS".into(),
                Choice::Live => format!("LUMIERE EN DIRECT: {}", yes(settings.live)),
                Choice::Sound if settings.sound == 0 => "SON: COUPE".to_string(),
                Choice::Sound => format!("SON: {}/{}", settings.sound, Settings::LOUDEST),
                Choice::SaveScenario => "SAUVEGARDER LE SCENARIO DE DEPART".to_string(),
                Choice::SaveReplay => "SAUVEGARDER LE REPLAY".to_string(),
                Choice::Browse => "OUVRIR UNE SAUVEGARDE".to_string(),
                Choice::File(rank) => self.files[rank].to_uppercase(),
                Choice::Capture => "ENREGISTRER LA CONSTRUCTION VISEE COMME OBJET".to_string(),
                Choice::Object(rank) => {
                    let item = &self.objects[rank];
                    format!("{:<12}{}", item.family, item.name)
                }
                Choice::Workshop => "ATELIER: MODELISER ET ASSEMBLER".to_string(),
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
            Choice::Scene => {
                lines.push("EAU, LAVE, AIR, FEU, PETROLE, EXPLOSION...".into());
            }
            Choice::Precision => {
                lines.push("BASSE: PLUS FLUIDE, LES PIECES PEUVENT TREMBLER".into());
                lines.push("HAUTE: PLUS FIDELE, PLUS LENT".into());
            }
            Choice::Speed => {
                lines.push("PLUS LENT: PLUS DE TEMPS POUR LES CALCULS".into());
                lines.push("LE CORPS DU JOUEUR RALENTIT AUSSI, PAS LA CAMERA LIBRE".into());
            }
            Choice::Spectacle => {
                lines.push("RALENTI ET CAMERA SUR LES EXPLOSIONS ET LES EFFONDREMENTS".into());
                lines.push("UNE TOUCHE OU UN CLIC POUR REPRENDRE LA MAIN".into());
            }
            Choice::Magnet => {
                lines.push("UNE PIECE POSEE SE COLLE A SES VOISINES".into());
                lines.push("ET S ALIGNE SUR LEURS BORDS   (E EN JEU)".into());
            }
            Choice::Heat => {
                lines.push("VITESSE REELLE: UNE PLAQUE EPAISSE MET DES MINUTES".into());
                lines.push("A CHAUFFER, COMME EN VRAI".into());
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
            Choice::Object(rank) => {
                let item = &self.objects[rank];
                lines.push(item.about.clone());
                lines.push(if item.own {
                    "ENTREE: LE PRENDRE EN MAIN   SUPPR: L EFFACER".into()
                } else {
                    "ENTREE: LE PRENDRE EN MAIN".into()
                });
            }
            Choice::Capture => {
                lines.push("LA PIECE VISEE ET TOUT CE QUI LA TOUCHE, DE PROCHE EN PROCHE".into());
                lines.push("PIECES, TROUS, FIXATIONS, MOTEURS ET EAU ENFERMEE".into());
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
    fn the_inventory_takes_captures_scrolls_and_erases_only_when_asked_twice() {
        let mut settings = Settings::default();
        let item = |rank: usize| Item {
            name: format!("OBJET {rank}"),
            own: rank >= 30,
            family: "MACHINES",
            about: String::new(),
        };
        let mut menu = Menu::objects((0..32).map(item).collect());
        assert_eq!(menu.activate(&mut settings), Outcome::Take(0));
        // Fourni : il ne s'efface pas.
        assert_eq!(menu.discard(), Outcome::Stay);
        assert_eq!(menu.discard(), Outcome::Stay);
        menu.move_by(-1);
        assert_eq!(menu.activate(&mut settings), Outcome::Capture);
        for rank in 0..32 {
            menu.move_by(1);
            assert_eq!(menu.activate(&mut settings), Outcome::Take(rank));
            // L'objet choisi reste visible, et se clique où il est écrit.
            let lines = menu.lines(&settings);
            let name = format!("OBJET {rank}");
            let line = lines.iter().position(|l| l.contains(&name)).unwrap();
            assert!(lines[line].starts_with('>'), "{}", lines[line]);
            assert!(menu.point(line));
            assert_eq!(menu.activate(&mut settings), Outcome::Take(rank));
        }
        assert_eq!(menu.discard(), Outcome::Stay);
        // Changer d'objet annule la demande.
        menu.move_by(-1);
        assert_eq!(menu.discard(), Outcome::Stay);
        assert_eq!(menu.discard(), Outcome::Discard(30));
    }

    #[test]
    fn the_precision_cursor_moves_and_reports_changes() {
        let mut settings = Settings::default();
        let mut menu = Menu::new(Page::Settings);
        assert_eq!(menu.adjust(1, &mut settings), Outcome::Precision);
        assert_eq!(settings.precision.level(), 4);
        assert_eq!(menu.adjust(1, &mut settings), Outcome::Precision);
        // Au bout : rien ne change, un clic revient au début.
        assert_eq!(menu.adjust(1, &mut settings), Outcome::Stay);
        assert_eq!(menu.activate(&mut settings), Outcome::Precision);
        assert_eq!(settings.precision.level(), 1);
    }

    #[test]
    fn speed_and_spectacle_are_set_in_game_and_from_the_home_page() {
        for playing in [true, false] {
            let mut settings = Settings::default();
            let mut menu = Menu::new(Page::Settings).with_playing(playing);
            let line = |menu: &Menu, settings: &Settings, text: &str| {
                let lines = menu.lines(settings);
                lines.iter().position(|l| l.contains(text)).unwrap()
            };
            assert!(menu.point(line(&menu, &settings, "VITESSE DU TEMPS: < 100 % >")));
            for percent in [50, 25, 100] {
                menu.activate(&mut settings);
                assert_eq!(settings.speed.percent(), percent);
            }
            menu.adjust(-1, &mut settings);
            line(&menu, &settings, "< 50 % >");
            assert!(menu.point(line(&menu, &settings, "MODE SPECTACULAIRE: NON")));
            menu.activate(&mut settings);
            assert!(settings.spectacle);
        }
        let mut home = Menu::new(Page::Home);
        home.move_by(-2);
        assert_eq!(home.activate(&mut Settings::default()), Outcome::Settings);
        let mut menu = Menu::new(Page::Settings).with_playing(false);
        menu.move_by(-1);
        assert_eq!(menu.activate(&mut Settings::default()), Outcome::Back);
    }

    #[test]
    fn every_scene_is_reached_from_the_menu() {
        let mut settings = Settings::default();
        for page in [Page::Home, Page::Settings] {
            let mut menu = Menu::new(page).with_scene(Kind::Wall);
            let lines = menu.lines(&settings);
            let line = lines.iter().position(|l| l.contains("SCENE: < MUR >"));
            assert!(menu.point(line.unwrap()));
            for kind in Kind::ALL.into_iter().skip(1).chain([Kind::Wall]) {
                assert_eq!(menu.adjust(1, &mut settings), Outcome::Scene(kind));
            }
        }
    }

    #[test]
    fn the_volume_stays_in_range_and_wraps_on_enter() {
        let mut settings = Settings::default();
        let mut menu = Menu::new(Page::Settings);
        menu.move_by(8);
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
        menu.move_by(5);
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
