//! Bac à sable 3D : premier affichage de la simulation, base du futur jeu.

mod app;
mod backdrop;
mod build;
mod camera;
mod creations;
mod enlarge;
mod glide;
mod hud;
mod live;
mod menu;
mod mesh;
mod objects;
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
mod workshop;
mod zones;

use std::path::PathBuf;
use std::process::ExitCode;

use build::Brush;
use camera::Camera;
use scene::{Kind, Scene, TIME_STEP};

const USAGE: &str = "\
Usage : sandbox [mur | tour | formes | chantier | mou | eau | lave | air | etats | fonte | ebullition
                | feu | petrole | explosion | machine | pile | sodium
                | gravitation | relativite | radioactivite | reacteur | fusion | plasma | molecule
                | chicago | instabilite
                | rouille | melange | piston | vapeur | moteur | mecanismes
                | circuit | aimant | bobine | roue] [options]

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
                  combustible ; l'air enfermé dans une boîte étanche chauffe avec
                  elle et pousse ses parois, et l'eau versée dedans y bout
                  (scènes piston et vapeur : viser le fond)
  U               moteur : fait tourner la pièce ronde ou percée visée ; encore : l'inverse,
                  puis le retire. Un pivot se fait en perçant (B) une pièce, puis en
                  visant le trou avec un cylindre : il s'y centre et reste libre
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
                  (toutes sont aussi dans le menu, ligne SCENE, avec
                  machine, pile, sodium, rouille, melange, piston,
                  vapeur, moteur, mecanismes, circuit, aimant,
                  bobine, roue, diode, transistor, puce, solaire,
                  gravitation, relativite, radioactivite, reacteur,
                  fusion, plasma, chicago, instabilite et molecule)
  flèches         scène etats : température (gauche, droite), pression (haut, bas) ;
                  fonte et ebullition : chaleur du fond (haut, bas) ;
                  machine : cycle (gauche, droite), source chaude (haut, bas) ;
                  pile : métaux (gauche, droite), lampe, générateur ou four (haut, bas) ;
                  sodium : essai (gauche, droite), température de l'eau (haut, bas) ;
                  rouille : air ou eau (gauche, droite), années par seconde (haut, bas) ;
                  melange : mélange (gauche, droite), ce qu'on verse (haut, bas) ;
                  moteur : brûleur (haut, bas) ;
                  gravitation : essai (gauche, droite), vitesse de départ (haut, bas) ;
                  relativite : essai (gauche, droite), réglage (haut, bas) ;
                  radioactivite : source (gauche, droite), temps (haut, bas) ;
                  reacteur, chicago : barres (gauche, droite), temps (haut, bas) ;
                  instabilite : essai (gauche, droite), vitesse du temps (haut, bas) ;
                  fusion : machine (gauche, droite), densité (haut, bas) ;
                  plasma : plasma (gauche, droite), température (haut, bas) ;
                  molecule : atome (gauche, droite), élément (haut, bas), puis
                  N accrocher, F atome libre, B liaison, V marquer, L lier,
                  X retirer, T température, G modèle, C vider, U charge,
                  E hydrogènes d'office, R réactions, Entrée créer la matière
  Y               inventaire d'objets : poser un objet, enregistrer les siens
                  L'atelier (menu, ligne ATELIER) modélise des pièces et les
                  assemble en objets ; ses commandes sont écrites à l'écran
  Retour / P / H  recommencer / pause / aide

Options :
  --screenshot <fichier.png>  image sans ouvrir de fenêtre
  --photo <fichier.png>       photo sans ouvrir de fenêtre (960 x 540)
  --passes <n>                passes de la photo (défaut 64)
  --processeur                photo calculée sans la carte graphique
  --objet <nom>               pose cet objet de l'inventaire avant la capture
  --seconds <s>               temps simulé avant la capture (défaut 0)
  --son <fichier.wav>         son des chocs pendant --seconds, sans fenêtre
  --atelier                   ouvrir l'atelier : modéliser et assembler des pièces
  --direct                    commencer avec la lumière en direct
  --frames <n>                fermer après n images
";

fn main() -> ExitCode {
    // Les matières créées d’abord : les sauvegardes les désignent par leur nom.
    creations::load(std::path::Path::new(creations::FOLDER));
    let mut args = std::env::args().skip(1);
    let mut kind = Kind::Site;
    let mut track = None::<PathBuf>;
    let (mut picture, mut passes) = (None::<PathBuf>, 64_u32);
    let mut live = false;
    let mut atelier = false;
    let mut wanted = None::<String>;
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
            "molecule" => {
                kind = Kind::Molecule;
                true
            }
            "gravitation" => {
                kind = Kind::Gravitation;
                true
            }
            "relativite" => {
                kind = Kind::Relativity;
                true
            }
            "radioactivite" => {
                kind = Kind::Radioactivity;
                true
            }
            "reacteur" => {
                kind = Kind::Reactor;
                true
            }
            "chicago" => {
                kind = Kind::Chicago;
                true
            }
            "instabilite" => {
                kind = Kind::Instability;
                true
            }
            "fusion" => {
                kind = Kind::Fusion;
                true
            }
            "plasma" => {
                kind = Kind::Plasma;
                true
            }
            "machine" => {
                kind = Kind::Machine;
                true
            }
            "pile" => {
                kind = Kind::Cell;
                true
            }
            "sodium" => {
                kind = Kind::Alkali;
                true
            }
            "rouille" => {
                kind = Kind::Rust;
                true
            }
            "melange" => {
                kind = Kind::Mixture;
                true
            }
            "piston" => {
                kind = Kind::Piston;
                true
            }
            "vapeur" => {
                kind = Kind::Steam;
                true
            }
            "moteur" => {
                kind = Kind::Engine;
                true
            }
            "mecanismes" => {
                kind = Kind::Mechanisms;
                true
            }
            "circuit" => {
                kind = Kind::Circuit;
                true
            }
            "aimant" => {
                kind = Kind::Magnets;
                true
            }
            "bobine" => {
                kind = Kind::Coil;
                true
            }
            "roue" => {
                kind = Kind::Wheel;
                true
            }
            "diode" => {
                kind = Kind::Diode;
                true
            }
            "transistor" => {
                kind = Kind::Transistor;
                true
            }
            "puce" => {
                kind = Kind::Chip;
                true
            }
            "solaire" => {
                kind = Kind::Solar;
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
            "--objet" => {
                wanted = args.next().map(|name| objects::clean(&name));
                wanted.is_some()
            }
            "--passes" => args
                .next()
                .and_then(|value| value.parse().ok())
                .filter(|&value| value > 0)
                .map(|value| passes = value)
                .is_some(),
            "--atelier" => {
                atelier = true;
                true
            }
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
                .filter(|value: &f64| value.is_finite() && *value >= 0.0)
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
        app::run(kind, frames, live, atelier)
    } else {
        Scene::new(kind).map_err(Into::into).and_then(|mut scene| {
            let camera = Camera::for_scene(kind);
            if let Some(name) = wanted {
                let mine = storage::objects(storage::OBJECTS.as_ref());
                let gadget = (objects::catalog().into_iter().map(|entry| entry.gadget))
                    .chain(mine.into_iter().map(|(_, gadget)| gadget.into()))
                    .find(|gadget| gadget.name == name)
                    .ok_or("objet inconnu")?;
                scene
                    .place_gadget(&gadget, (0.0, true), camera.eye, camera.forward())?
                    .map_err(|refusal| refusal.message().to_lowercase())?;
            }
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
