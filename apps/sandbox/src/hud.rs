//! Texte et viseur à l'écran, faits de petits rectangles : une police 5 × 7.

use physics_structures::Family;

use crate::build::{Brush, Form, Mode, metres};
use crate::scene::{Pending, View};
use crate::sizes::Sizes;

/// Rectangle en pixels, origine en haut à gauche.
#[derive(Debug, Clone, Copy)]
pub struct Quad {
    pub x: f32,
    pub y: f32,
    pub width: f32,
    pub height: f32,
    pub color: [f32; 3],
}

/// Sept lignes de cinq points, de haut en bas ; le bit de poids fort est à
/// gauche. Les caractères absents sont laissés vides.
fn glyph(c: char) -> [u8; 7] {
    match c {
        'A' => [14, 17, 17, 31, 17, 17, 17],
        'B' => [30, 17, 17, 30, 17, 17, 30],
        'C' => [14, 17, 16, 16, 16, 17, 14],
        'D' => [30, 17, 17, 17, 17, 17, 30],
        'E' => [31, 16, 16, 30, 16, 16, 31],
        'F' => [31, 16, 16, 30, 16, 16, 16],
        'G' => [14, 17, 16, 23, 17, 17, 14],
        'H' => [17, 17, 17, 31, 17, 17, 17],
        'I' => [14, 4, 4, 4, 4, 4, 14],
        'J' => [7, 2, 2, 2, 2, 18, 12],
        'K' => [17, 18, 20, 24, 20, 18, 17],
        'L' => [16, 16, 16, 16, 16, 16, 31],
        'M' => [17, 27, 21, 21, 17, 17, 17],
        'N' => [17, 25, 25, 21, 19, 19, 17],
        'O' => [14, 17, 17, 17, 17, 17, 14],
        'P' => [30, 17, 17, 30, 16, 16, 16],
        'Q' => [14, 17, 17, 17, 21, 18, 13],
        'R' => [30, 17, 17, 30, 20, 18, 17],
        'S' => [15, 16, 16, 14, 1, 1, 30],
        'T' => [31, 4, 4, 4, 4, 4, 4],
        'U' => [17, 17, 17, 17, 17, 17, 14],
        'V' => [17, 17, 17, 17, 17, 10, 4],
        'W' => [17, 17, 17, 21, 21, 27, 17],
        'X' => [17, 17, 10, 4, 10, 17, 17],
        'Y' => [17, 17, 10, 4, 4, 4, 4],
        'Z' => [31, 1, 2, 4, 8, 16, 31],
        '0' => [14, 17, 19, 21, 25, 17, 14],
        '1' => [4, 12, 4, 4, 4, 4, 14],
        '2' => [14, 17, 1, 2, 4, 8, 31],
        '3' => [30, 1, 1, 14, 1, 1, 30],
        '4' => [2, 6, 10, 18, 31, 2, 2],
        '5' => [31, 16, 30, 1, 1, 17, 14],
        '6' => [6, 8, 16, 30, 17, 17, 14],
        '7' => [31, 1, 2, 4, 8, 8, 8],
        '8' => [14, 17, 17, 14, 17, 17, 14],
        '9' => [14, 17, 17, 15, 1, 2, 12],
        '.' => [0, 0, 0, 0, 0, 12, 12],
        ':' => [0, 12, 12, 0, 12, 12, 0],
        '-' => [0, 0, 0, 31, 0, 0, 0],
        '[' => [14, 8, 8, 8, 8, 8, 14],
        ']' => [14, 2, 2, 2, 2, 2, 14],
        '/' => [1, 1, 2, 4, 8, 16, 16],
        '(' => [2, 4, 8, 8, 8, 4, 2],
        ')' => [8, 4, 2, 2, 2, 4, 8],
        '%' => [25, 26, 2, 4, 8, 11, 19],
        '>' => [8, 4, 2, 1, 2, 4, 8],
        '<' => [2, 4, 8, 16, 8, 4, 2],
        '+' => [0, 4, 4, 31, 4, 4, 0],
        ';' => [0, 12, 12, 0, 12, 4, 8],
        ',' => [0, 0, 0, 0, 12, 4, 8],
        '=' => [0, 0, 31, 0, 31, 0, 0],
        _ => [0; 7],
    }
}

/// Taille d'un point de la police, en pixels.
const DOT: f32 = 2.0;
const ADVANCE: f32 = 6.0 * DOT;
const LINE: f32 = 10.0 * DOT;
const PANEL: [f32; 3] = [0.09, 0.10, 0.12];

fn write(quads: &mut Vec<Quad>, x: f32, y: f32, text: &str) {
    if text.is_empty() {
        return;
    }
    // Fond sombre : lisible sur le ciel comme sur le sol.
    quads.push(Quad {
        x: x - 2.0 * DOT,
        y: y - 1.5 * DOT,
        width: text.chars().count() as f32 * ADVANCE + 3.0 * DOT,
        height: LINE,
        color: PANEL,
    });
    for (index, c) in text.chars().enumerate() {
        let left = x + index as f32 * ADVANCE;
        for (row, bits) in glyph(c).into_iter().enumerate() {
            // Les points voisins d'une ligne forment un seul rectangle.
            let mut column = 0;
            while column < 5 {
                let start = column;
                while column < 5 && bits & (16 >> column) != 0 {
                    column += 1;
                }
                if column > start {
                    quads.push(Quad {
                        x: left + start as f32 * DOT,
                        y: y + row as f32 * DOT,
                        width: (column - start) as f32 * DOT,
                        height: DOT,
                        color: [1.0, 1.0, 1.0],
                    });
                }
                column += 1;
            }
        }
    }
}

/// Ce que l'affichage doit savoir de l'état du joueur.
pub struct Status<'a> {
    pub brush: &'a Brush,
    pub mode: Mode,
    /// Le pinceau perce au lieu de poser.
    pub drilling: bool,
    /// La liste des modes est ouverte (Tab maintenu).
    pub choosing: bool,
    /// Pose dont les fixations sont en cours de choix.
    pub placing: Option<&'a Pending>,
    /// Le clic de la pose est encore tenu.
    pub holding: bool,
    /// Objet en main : son nom, ses pièces et son angle en degrés.
    pub carried: Option<(&'a str, usize, f64)>,
    /// Nom en cours de saisie pour un objet.
    pub naming: Option<&'a str>,
    /// Dimensions en cours de saisie.
    pub sizes: Option<&'a Sizes>,
    pub message: &'a str,
    pub help: bool,
    pub stress: bool,
}

pub fn lines(scene: &View, status: &Status<'_>) -> Vec<String> {
    let brush = status.brush;
    let volume = brush.model().map_or(0.0, |m| m.volume);
    let size = brush.size;
    let mut shape = format!("FORME: {}", brush.form.name());
    if matches!(brush.form, Form::Prism | Form::Pyramid) {
        shape += &format!(" {} COTES", brush.sides);
    }
    shape += &match brush.form {
        Form::Block | Form::Custom => format!(
            "   X {}  Y {}  Z {} M",
            metres(size.x),
            metres(size.y),
            metres(size.z)
        ),
        Form::Sphere => format!("   DIAMETRE {} M", metres(size.x)),
        _ => format!(
            "   DIAMETRE {}  HAUTEUR {} M",
            metres(size.x),
            metres(size.z)
        ),
    };
    if brush.is_fixed() {
        shape += " (TAILLE FIXE)";
    }
    let turn = brush.angles * 180.0 / std::f64::consts::PI;
    shape += &format!(
        "   ROTATION X {:.0}  Y {:.0}  Z {:.0}",
        turn.x, turn.y, turn.z
    );
    let material = brush.material;
    let estimated = if material.estimated {
        "  (RESISTANCE ESTIMEE)"
    } else {
        ""
    };
    let consumed: Vec<String> = Family::ALL
        .into_iter()
        // `+ 0.0` évite « -0.000 » pour une somme vide.
        .map(|f| format!("{} {:.3}", f.name(), scene.consumed(f) + 0.0))
        .collect();
    let mut lines = Vec::new();
    if let Some(name) = status.naming {
        lines.push(format!("NOM DE L OBJET: {name}-"));
        lines.push("ECRIRE LE NOM   ENTREE: ENREGISTRER   ECHAP: ANNULER".into());
        lines.push(status.message.to_string());
        return lines;
    }
    if let Some((name, count, degrees)) = status.carried {
        lines.push(format!(
            "OBJET: {name}   ({count} PIECES, TOURNE DE {degrees:.0})"
        ));
        lines.push("CLIC DROIT: POSER   MOLETTE: TOURNER   Y: EN CHANGER   ECHAP: RANGER".into());
        lines.extend_from_slice(scene.notes());
        lines.push(status.message.to_string());
        return lines;
    }
    // Une scène de démonstration ne montre que ses lignes, pour laisser voir le
    // dessin ; poser et bouger restent possibles.
    if scene.showcase() && status.placing.is_none() && status.sizes.is_none() {
        lines.extend_from_slice(scene.notes());
        lines.push(status.message.to_string());
        lines.push("CLIC DROIT: POSER   ZQSD: BOUGER   O: MENU".into());
        return lines;
    }
    if status.drilling {
        lines.push("MODE TROU: CLIC DROIT PERCE, HAUTEUR = PROFONDEUR   (B: QUITTER)".into());
    }
    lines.extend([
        format!(
            "MOLETTE: {}   (TAB MAINTENU POUR CHANGER)",
            status.mode.name()
        ),
        shape,
        format!(
            "MATIERE: {} ({}){estimated}",
            material.name,
            material.family.name()
        ),
        format!(
            "RHO {:.0} KG/M3   VOLUME {volume:.4} M3   MASSE {:.1} KG",
            material.density,
            brush.mass(volume)
        ),
    ]);
    // Trois familles par ligne, pour tenir dans une petite fenêtre.
    lines.extend(
        consumed
            .chunks(3)
            .map(|some| format!("POSE EN M3 : {}", some.join("  "))),
    );
    if status.stress {
        lines.push("EFFORTS: VERT = FAIBLE, ROUGE = PRES DE CEDER".into());
    }
    if let Some(warming) = scene.warming() {
        lines.push(format!("BLOC MOU: ECHAUFFEMENT MAX {warming:.5} K"));
    }
    lines.extend_from_slice(scene.notes());
    if let Some(pending) = status.placing {
        lines.push(String::new());
        if status.holding {
            lines.push("FLECHES: DEPLACER DE 1 CM   (CTRL: 1 MM)".into());
        }
        lines.extend(pending.lines());
    } else if let Some(sizes) = status.sizes {
        lines.push(String::new());
        lines.extend(sizes.lines());
    } else if status.choosing {
        lines.push(String::new());
        lines.extend(Mode::ALL.map(|m| {
            let mark = if m == status.mode { ">" } else { " " };
            format!("{mark} {}", m.name())
        }));
    }
    lines.push(status.message.to_string());
    let free = status.placing.is_none() && status.sizes.is_none();
    if status.help && free && !status.choosing {
        lines.extend(
            [
                "CLIC DROIT: POSER   CLIC GAUCHE: RETIRER   CLIC MOLETTE: PIPETTE",
                "CLIC DROIT MAINTENU + FLECHES: AJUSTER LA PIECE A POSER",
                "TAB MAINTENU + MOLETTE: CHOISIR LE REGLAGE   MOLETTE: REGLER",
                "T: ECRIRE LES DIMENSIONS   C: DESSINER UNE FORME   B: PERCER",
                "X: VOIR LES EFFORTS   F: LANCER UNE BOULE",
                "K: CHALUMEAU (CHAUFFER, ALLUMER)   N: EXPLOSION AU POINT VISE",
                "U: MOTEUR SUR UNE PIECE RONDE OU PERCEE   (AXE: PERCER, PUIS CYLINDRE)",
                "Y: INVENTAIRE D OBJETS, ET ENREGISTRER LES SIENS",
                "J MAINTENU: JET D EAU   E: ATTRACTION ENTRE PIECES   G: GRILLE",
                "L: LUMIERE EN DIRECT   I: PHOTO CALCULEE   O: SON, REGLAGES",
                "ZQSD ESPACE MAJ: BOUGER   CTRL: COURIR   V: CORPS OU CAMERA",
                "1 A 9, 0 ET SUIVANTES: SCENES   (EAU: 6, OU PAR LE MENU: O)",
                "RETOUR ARRIERE: RECOMMENCER   P: PAUSE   H: MASQUER",
                "O OU ECHAP: PARAMETRES   LABORATOIRE: P LANCER, R REVOIR",
            ]
            .map(String::from),
        );
    } else if !status.help {
        lines.push("H: AIDE".into());
    }
    lines
}

/// Ligne de texte à cette hauteur de la fenêtre, en pixels.
pub fn line_at(y: f32) -> usize {
    ((y - 12.0 + 1.5 * DOT) / LINE).max(0.0) as usize
}

/// Texte en haut à gauche d'un écran de cette taille et, avec `crosshair`, le
/// viseur au centre.
pub fn layout(lines: &[String], width: f32, height: f32, crosshair: bool) -> Vec<Quad> {
    let mut quads = Vec::new();
    for (index, line) in lines.iter().enumerate() {
        write(&mut quads, 12.0, 12.0 + index as f32 * LINE, line);
    }
    if !crosshair {
        return quads;
    }
    let (x, y) = (width / 2.0, height / 2.0);
    for (w, h) in [(18.0, 2.0), (2.0, 18.0)] {
        quads.push(Quad {
            x: x - w / 2.0,
            y: y - h / 2.0,
            width: w,
            height: h,
            color: [1.0, 1.0, 1.0],
        });
    }
    quads
}

#[cfg(test)]
mod tests {
    use engine_core::DVec3;
    use physics_structures::{Fixing, MATERIALS};

    use super::*;
    use crate::build::FORMS;
    use crate::menu::{Menu, Page};
    use crate::replay::{Playback, Recording};
    use crate::scene::{Kind, Scene};
    use crate::settings::{Play, Precision, Settings};

    #[test]
    fn every_character_of_the_replay_has_a_glyph() {
        let mut playback = Playback::default();
        for _ in 0..2 {
            for line in playback.lines(&Recording::default(), playback.playing) {
                for c in line.chars() {
                    assert!(c == ' ' || glyph(c) != [0; 7], "{c:?} dans {line}");
                }
            }
            playback.playing = false;
            playback.faster(-3);
        }
    }

    #[test]
    fn every_character_of_the_photo_has_a_glyph() {
        let scene = Scene::new(Kind::Site).unwrap().view();
        let camera = crate::camera::Camera::new();
        let compute = engine_core::Compute::serial();
        let photo = crate::photo::Photo::new(
            &[],
            scene.fragments(),
            &camera,
            (2, 2),
            crate::photo::Engine::Processor,
            compute,
        )
        .unwrap();
        for c in photo.lines().join("").chars() {
            assert!(c == ' ' || glyph(c) != [0; 7], "{c:?}");
        }
    }

    #[test]
    fn every_character_of_the_menus_has_a_glyph() {
        let mut settings = Settings::default();
        let files = Menu::files(vec!["scenario-01.spg".into(), "replay-09.spr".into()]);
        let early = Menu::new(Page::Settings).with_playing(false);
        for mut menu in [
            Menu::new(Page::Home),
            Menu::new(Page::Settings),
            early,
            files,
        ] {
            for level in 1..=Precision::LEVELS {
                settings.precision = Precision::new(level);
                for play in [Play::Game, Play::Lab] {
                    settings.play = play;
                    for _ in 0..20 {
                        menu.move_by(1);
                        for line in menu.lines(&settings) {
                            for c in line.chars() {
                                assert!(c == ' ' || glyph(c) != [0; 7], "{c:?} dans {line}");
                            }
                        }
                    }
                }
            }
        }
        // La hauteur d'une ligne écrite donne son rang.
        for line in 0..12 {
            let y = 12.0 + line as f32 * LINE + 3.0 * DOT;
            assert_eq!(line_at(y), line);
        }
    }

    #[test]
    fn every_character_of_the_display_has_a_glyph() {
        let scene = Scene::new(Kind::Site).unwrap();
        let mut brush = Brush {
            snap: false,
            ..Brush::default()
        };
        // Un pavé posé au sol contre un premier : deux contacts.
        let mut site = Scene::new(Kind::Site).unwrap();
        let prepare = |site: &Scene, target: DVec3| {
            let eye = DVec3::new(-2.0, -2.0, 1.0);
            let ready = site.prepare(&brush, eye, (target - eye).normalize());
            ready.unwrap().unwrap_or_else(|r| panic!("{r:?}"))
        };
        let first = prepare(&site, DVec3::new(-2.0, 0.0, 0.0));
        site.confirm(first).unwrap();
        let mut pending = prepare(&site, DVec3::new(-2.0, -0.2, 0.2));
        assert!(pending.lines().iter().any(|l| l.starts_with("2 CONTACTS")));
        let sizes = Sizes::new(&brush);
        let check = |brush: &Brush, placing: Option<&Pending>, choosing| {
            let status = Status {
                brush,
                mode: Mode::Scale,
                drilling: true,
                choosing,
                placing,
                carried: None,
                naming: None,
                holding: true,
                sizes: Some(&sizes),
                message: "RUPTURE: COLLE (123 %)",
                help: true,
                stress: true,
            };
            for line in lines(&scene.view(), &status) {
                for c in line.chars() {
                    assert!(c == ' ' || glyph(c) != [0; 7], "{c:?} dans {line}");
                }
            }
        };
        for line in crate::sketch::Drawing::new(&brush).lines() {
            assert!(
                line.chars().all(|c| c == ' ' || glyph(c) != [0; 7]),
                "{line}"
            );
        }
        for _ in 0..FORMS.len() {
            check(&brush, None, false);
            check(&brush, None, true);
            check(&brush, Some(&pending), false);
            pending.next_contact();
            brush.adjust(Mode::Form, 1);
        }
        for c in Fixing::ALL.iter().flat_map(|f| f.name().chars()) {
            assert!(c == ' ' || glyph(c) != [0; 7], "{c:?}");
        }
        // Tous les noms de matière.
        for material in MATERIALS {
            brush.material = material;
            check(&brush, None, false);
        }
    }
}
