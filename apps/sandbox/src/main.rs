//! Bac à sable 3D : premier affichage de la simulation, base du futur jeu.

mod app;
mod build;
mod camera;
mod hud;
mod menu;
mod mesh;
mod outline;
mod physics;
mod player;
mod ray;
mod render;
mod replay;
mod scene;
mod screenshot;
mod settings;
mod sizes;
mod storage;

use std::path::PathBuf;
use std::process::ExitCode;

use build::Brush;
use camera::Camera;
use scene::{Kind, Scene, TIME_STEP};

const USAGE: &str = "\
Usage : sandbox [mur | tour | formes | chantier | mou] [options]

La fenêtre s'ouvre sur le choix du mode : jeu ou laboratoire.

Commandes dans la fenêtre :
  O ou Échap      paramètres (précision, affichage, menu principal)
  P puis R        laboratoire : lancer le calcul, puis revoir ce qui est calculé
  clic            capturer la souris, puis regarder autour
  ZQSD            se déplacer (WASD sur un clavier anglais)
  Espace / Maj    monter / descendre
  clic droit      poser, puis choisir la fixation à la molette et valider
                  (Tab : passer d'un contact à l'autre pour les régler à part)
  clic gauche     retirer la pièce visée
  clic molette    reprendre les réglages de la pièce visée
  molette         régler ; Tab maintenu : choisir le réglage
  T               écrire les dimensions (Tab : suivante, Entrée : valider,
                  Échap : annuler)
  C               dessiner le contour d'une forme sur mesure
  X G F           efforts en couleur, grille, lancer une boule
  Ctrl gauche     courir, pour percuter
  V               corps physique (pousse) ou caméra libre (traverse)
  1 2 3 4 5       scènes mur, tour, formes, chantier, mou
  Retour / P / H  recommencer / pause / aide

Options :
  --screenshot <fichier.png>  image sans ouvrir de fenêtre
  --seconds <s>               temps simulé avant la capture (défaut 0)
  --frames <n>                fermer après n images
";

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let mut kind = Kind::Site;
    let (mut image, mut seconds, mut frames) = (None::<PathBuf>, 0.0_f64, None::<u64>);
    while let Some(arg) = args.next() {
        let ok = match arg.as_str() {
            "-h" | "--help" => {
                print!("{USAGE}");
                return ExitCode::SUCCESS;
            }
            "mur" => {
                kind = Kind::Wall;
                true
            }
            "tour" => {
                kind = Kind::Tower;
                true
            }
            "formes" => {
                kind = Kind::Shapes;
                true
            }
            "chantier" => {
                kind = Kind::Site;
                true
            }
            "mou" => {
                kind = Kind::Soft;
                true
            }
            "--screenshot" => {
                image = args.next().map(PathBuf::from);
                image.is_some()
            }
            "--seconds" => args
                .next()
                .and_then(|value| value.parse().ok())
                .map(|value| seconds = value)
                .is_some(),
            "--frames" => {
                frames = args.next().and_then(|value| value.parse().ok());
                frames.is_some()
            }
            _ => false,
        };
        if !ok {
            eprintln!("erreur : argument {arg}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    }

    let result = match image {
        Some(path) => Scene::new(kind).map_err(Into::into).and_then(|mut scene| {
            for _ in 0..(seconds / TIME_STEP).round() as u64 {
                scene.step()?;
            }
            screenshot::save(
                &scene.view(),
                &Camera::new(),
                &Brush::default(),
                true,
                &path,
            )
        }),
        None => app::run(kind, frames),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("erreur : {error}");
            ExitCode::FAILURE
        }
    }
}
