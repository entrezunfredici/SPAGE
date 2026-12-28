//! Bac à sable 3D : premier affichage de la simulation, base du futur jeu.

mod app;
mod backdrop;
mod build;
mod camera;
mod enlarge;
mod glide;
mod hud;
mod live;
mod menu;
mod mesh;
mod outline;
mod pace;
mod photo;
mod physics;
mod player;
mod ray;
mod render;
mod replay;
mod scene;
mod screenshot;
mod settings;
mod shadow;
mod sizes;
mod sketch;
mod sound;
mod spectacle;
mod storage;
mod sun;
mod tracer;
mod zones;

use std::path::PathBuf;
use std::process::ExitCode;

use build::Brush;
use camera::Camera;
use scene::{Kind, Scene, TIME_STEP};

const USAGE: &str = "\
Usage : sandbox [mur | tour | formes | chantier | mou | eau | lave | air | etats | fonte | ebullition
                | feu | petrole | explosion] [options]

La fenêtre s'ouvre sur le choix du mode : jeu ou laboratoire.

Commandes dans la fenêtre :
  O ou Échap      paramètres (précision, vitesse du temps, mode spectaculaire,
                  affichage, menu principal)
  P puis R        laboratoire : lancer le calcul, puis revoir ce qui est calculé
  clic            capturer la souris, puis regarder autour
  ZQSD            se déplacer (WASD sur un clavier anglais)
  Espace / Maj    monter / descendre
  clic droit      poser, puis choisir la fixation à la molette et valider
                  (Tab : passer d'un contact à l'autre pour les régler à part) ;
                  maintenu, les flèches déplacent la pièce de 1 cm (Ctrl : 1 mm)
  clic gauche     retirer la pièce visée
  clic molette    reprendre les réglages de la pièce visée
  molette         régler ; Tab maintenu : choisir le réglage
  T               écrire les dimensions (Tab : suivante, Entrée : valider,
                  Échap : annuler)
  C               dessiner une forme sur mesure, face par face : points, arcs,
                  stylo, cercles, trous (1 à 5, molette : face suivante)
  B               percer : le clic droit creuse un trou de la forme choisie,
                  de la profondeur de sa hauteur
  X G F           efforts en couleur, grille, lancer une boule
  K               chalumeau : chauffer la pièce visée, allumer le bois ou le
                  combustible
  J maintenu      jet d'eau, dans toutes les scènes : arroser, remplir, éteindre
  N               faire exploser un nuage d'essence au point visé
  E               attraction : la pièce à poser se colle aux voisines et
                  s'aligne sur leurs bords (active au départ)
  Ctrl gauche     courir, pour percuter
  I               photo : lumière calculée rayon par rayon, scène figée
                  (Entrée : enregistrer en PNG, I ou Échap : fermer)
  V               corps physique (pousse) ou caméra libre (traverse)
  L               lumière en direct : ombres et reflets calculés, ou affichage
                  ordinaire
  1 à 9           scènes mur, tour, formes, chantier, mou, eau, lave, air, etats
  0 et suivantes  scènes fonte, ebullition, feu, petrole et explosion
                  (toutes sont aussi dans le menu, ligne SCENE)
  flèches         scène etats : température (gauche, droite), pression (haut, bas) ;
                  fonte et ebullition : chaleur du fond (haut, bas)
  Retour / P / H  recommencer / pause / aide

Options :
  --screenshot <fichier.png>  image sans ouvrir de fenêtre
  --photo <fichier.png>       photo sans ouvrir de fenêtre (960 x 540)
  --passes <n>                passes de la photo (défaut 64)
  --processeur                photo calculée sans la carte graphique
  --seconds <s>               temps simulé avant la capture (défaut 0)
  --son <fichier.wav>         son des chocs pendant --seconds, sans fenêtre
  --direct                    commencer avec la lumière en direct
  --frames <n>                fermer après n images
";

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let mut kind = Kind::Site;
    let mut track = None::<PathBuf>;
    let (mut picture, mut passes) = (None::<PathBuf>, 64_u32);
    let mut live = false;
    let mut engine = photo::Engine::Card;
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
            "eau" => {
                kind = Kind::Water;
                true
            }
            "lave" => {
                kind = Kind::Lava;
                true
            }
            "air" => {
                kind = Kind::Air;
                true
            }
            "etats" => {
                kind = Kind::States;
                true
            }
            "fonte" => {
                kind = Kind::Melting;
                true
            }
            "ebullition" => {
                kind = Kind::Boiling;
                true
            }
            "feu" => {
                kind = Kind::Fire;
                true
            }
            "petrole" => {
                kind = Kind::Oil;
                true
            }
            "explosion" => {
                kind = Kind::Blast;
                true
            }
            "--screenshot" => {
                image = args.next().map(PathBuf::from);
                image.is_some()
            }
            "--photo" => {
                picture = args.next().map(PathBuf::from);
                picture.is_some()
            }
            "--son" => {
                track = args.next().map(PathBuf::from);
                track.is_some()
            }
            "--passes" => args
                .next()
                .and_then(|value| value.parse().ok())
                .filter(|&value| value > 0)
                .map(|value| passes = value)
                .is_some(),
            "--direct" => {
                live = true;
                true
            }
            "--processeur" => {
                engine = photo::Engine::Processor;
                true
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

    let result = if image.is_none() && picture.is_none() && track.is_none() {
        app::run(kind, frames, live)
    } else {
        Scene::new(kind).map_err(Into::into).and_then(|mut scene| {
            let camera = Camera::new();
            if let Some(path) = track {
                sound::save(&mut scene, &camera, seconds, &path)?;
            } else {
                for _ in 0..(seconds / TIME_STEP).round() as u64 {
                    scene.step()?;
                }
            }
            let view = scene.view();
            if let Some(path) = image {
                screenshot::save(&view, &camera, &Brush::default(), true, &path)?;
            }
            if let Some(path) = picture {
                photo::save(&view, &camera, passes, engine, &path)?;
            }
            Ok(())
        })
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("erreur : {error}");
            ExitCode::FAILURE
        }
    }
}
