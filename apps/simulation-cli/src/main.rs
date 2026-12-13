//! Exécute un scénario de translation et exporte ses états en CSV.

use std::error::Error;
use std::f64::consts::TAU;
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{
    Collider, Cuboid, DQuat, DVec3, ForceModel, Integrator, Particle, Plane, ReferenceFrame, Shape,
    Simulation, SimulationError, Sphere,
};
use physics_dynamics::{
    Buoyancy, Density, DynamicViscosity, FloatingSphere, Fluid, LinearSpring, QuadraticDrag,
    QuadraticDragCoefficient, SphereDrag, Stiffness, SurfaceHeight, UniformGravity,
};

const USAGE: &str = "\
Usage : simulation-cli <scénario> [options]

Scénarios :
  free-motion   force nulle
  free-fall     chute sans vitesse initiale depuis 30 m
  projectile    lancer sans traînée
  oscillator    ressort de période 1 s pour 1 kg, depuis x = 1 m
  quadratic-drag  chute depuis 30 m, traînée quadratique c = 0.1 kg/m
  sphere-drag     balle de ping-pong dans l'air depuis 30 m (2.7 g, 4 cm),
                  traînée selon le nombre de Reynolds
  water-sink      bille de 1 cm (2650 kg/m³) coulant dans l'eau
  float           sphère de 10 cm à demi-densité, lâchée 2 cm au-dessus de
                  son équilibre (sans amortissement)

  drop-race       trois corps lâchés de 30 m : sans traînée, traînée
                  quadratique, balle de ping-pong (colonne `body` en plus)
  bounce          balle de 20 cm lâchée à 1 m sur un sol, restitution 0.8
  stack           trois cubes de 20 cm lâchés en colonne sur un sol
                  (colonne `body` en plus)
  tumble          pavé lancé en tournant sur un sol avec frottement
                  (colonnes d'orientation et de vitesse angulaire en plus)
  carousel        mouvement libre vu d'un repère tournant à 1 rad/s autour de
                  z : départ de l'origine à 1 m/s selon x

Options :
  --dt <s>         pas de temps fixe
  --steps <n>      nombre de pas
  --mass <kg>      masse (un seul corps ; défaut propre au scénario)
  --integrator <m> euler, semi-implicit ou verlet (défaut)
  --out <fichier>  fichier CSV, écrasé s'il existe (sortie standard par défaut)
  -h, --help       cette aide
";

const HEADER: &str = "step,time_s,x_m,y_m,z_m,vx_m_per_s,vy_m_per_s,vz_m_per_s";
const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY);
/// Volume d'une bille de 1 cm de diamètre, en m³.
const BEAD_VOLUME: f64 = std::f64::consts::PI / 6.0 * 1e-6;

/// Lois actives d'un scénario.
#[derive(Clone, Copy)]
enum Forces {
    None,
    Gravity,
    Spring,
    GravityAndQuadraticDrag,
    GravityAndSphereDrag,
    SphereDragOnly,
    QuadraticDragOnly,
    SinkingInWater,
    Floating,
}

fn gravity() -> Result<Box<dyn ForceModel>, SimulationError> {
    Ok(Box::new(UniformGravity::new(Acceleration(GRAVITY))?))
}

/// Traînée dans l'air ; le diamètre est celui de la forme du corps.
fn air_drag() -> Result<Box<dyn ForceModel>, SimulationError> {
    let air = Fluid {
        density: Density(1.2),
        viscosity: DynamicViscosity(1.8e-5),
    };
    Ok(Box::new(SphereDrag::new(air)?))
}

impl Forces {
    fn models(self) -> Result<Vec<Box<dyn ForceModel>>, SimulationError> {
        Ok(match self {
            Self::None => Vec::new(),
            Self::Gravity => vec![gravity()?],
            Self::GravityAndQuadraticDrag => vec![
                gravity()?,
                Box::new(QuadraticDrag::new(QuadraticDragCoefficient(0.1))?),
            ],
            Self::GravityAndSphereDrag => vec![gravity()?, air_drag()?],
            Self::SphereDragOnly => vec![air_drag()?],
            Self::QuadraticDragOnly => {
                vec![Box::new(QuadraticDrag::new(QuadraticDragCoefficient(0.1))?)]
            }
            Self::SinkingInWater => {
                let water = Fluid {
                    density: Density(1000.0),
                    viscosity: DynamicViscosity(1.0e-3),
                };
                vec![
                    gravity()?,
                    Box::new(Buoyancy::new(water.density, Acceleration(GRAVITY))?),
                    Box::new(SphereDrag::new(water)?),
                ]
            }
            Self::Floating => vec![
                gravity()?,
                Box::new(FloatingSphere::new(
                    Density(1000.0),
                    SurfaceHeight(0.0),
                    Acceleration(GRAVITY),
                )?),
            ],
            Self::Spring => vec![Box::new(LinearSpring::new(
                Position(DVec3::ZERO),
                Stiffness(TAU * TAU),
            )?)],
        })
    }
}

impl Forces {
    /// Rayon de la sphère dont les lois lisent les dimensions.
    fn radius(self) -> Option<f64> {
        match self {
            Self::GravityAndSphereDrag | Self::SphereDragOnly => Some(0.02),
            Self::SinkingInWater => Some(0.005),
            Self::Floating => Some(0.05),
            _ => None,
        }
    }
}

fn sphere(radius: f64) -> Result<Arc<dyn Shape>, SimulationError> {
    Ok(Arc::new(Sphere::new(radius)?))
}

struct Config {
    position: DVec3,
    velocity: DVec3,
    forces: Forces,
    mass: f64,
    time_step: f64,
    steps: u64,
    integrator: Integrator,
    out: Option<PathBuf>,
    /// Corps ajoutés au premier : masse et lois propres, mêmes conditions
    /// initiales. La gravité est alors un champ commun.
    others: Vec<(f64, Forces)>,
    /// Rayon du premier corps et restitution, avec un sol fixe en `z = 0`.
    bounce: Option<(f64, f64)>,
    /// Empilement de cubes autour du premier corps.
    stack: bool,
    /// Pavé en rotation ; l'export ajoute l'orientation.
    tumble: bool,
    /// Vitesse angulaire du repère de la simulation, en rad/s.
    frame_spin: DVec3,
}

/// Conditions initiales des cas de référence.
fn scenario(name: &str) -> Option<Config> {
    if name == "drop-race" {
        return Some(Config {
            position: DVec3::new(0.0, 0.0, 30.0),
            velocity: DVec3::ZERO,
            forces: Forces::None,
            mass: 1.0,
            time_step: 0.01,
            steps: 200,
            integrator: Integrator::default(),
            out: None,
            others: vec![
                (1.0, Forces::QuadraticDragOnly),
                (0.0027, Forces::SphereDragOnly),
            ],
            bounce: None,
            stack: false,
            tumble: false,
            frame_spin: DVec3::ZERO,
        });
    }
    if name == "stack" {
        return Some(Config {
            position: DVec3::new(0.0, 0.0, 0.15),
            velocity: DVec3::ZERO,
            forces: Forces::Gravity,
            mass: 1.0,
            time_step: 0.001,
            steps: 1000,
            integrator: Integrator::default(),
            out: None,
            others: Vec::new(),
            bounce: None,
            stack: true,
            tumble: false,
            frame_spin: DVec3::ZERO,
        });
    }
    if name == "tumble" {
        return Some(Config {
            position: DVec3::new(0.0, 0.0, 1.0),
            velocity: DVec3::X,
            forces: Forces::Gravity,
            mass: 1.0,
            time_step: 0.001,
            steps: 2000,
            integrator: Integrator::default(),
            out: None,
            others: Vec::new(),
            bounce: None,
            stack: false,
            tumble: true,
            frame_spin: DVec3::ZERO,
        });
    }
    if name == "bounce" {
        return Some(Config {
            position: DVec3::new(0.0, 0.0, 1.0),
            velocity: DVec3::ZERO,
            forces: Forces::Gravity,
            mass: 1.0,
            time_step: 0.001,
            steps: 2000,
            integrator: Integrator::default(),
            out: None,
            others: Vec::new(),
            bounce: Some((0.1, 0.8)),
            stack: false,
            tumble: false,
            frame_spin: DVec3::ZERO,
        });
    }
    if name == "carousel" {
        return Some(Config {
            position: DVec3::ZERO,
            velocity: DVec3::X,
            forces: Forces::None,
            mass: 1.0,
            time_step: 0.01,
            steps: 300,
            integrator: Integrator::default(),
            out: None,
            others: Vec::new(),
            bounce: None,
            stack: false,
            tumble: false,
            frame_spin: DVec3::Z,
        });
    }
    let (position, velocity, forces, time_step, steps) = match name {
        "free-motion" => (
            DVec3::new(1.0, -2.0, 3.0),
            DVec3::new(-2.0, 0.5, 4.0),
            Forces::None,
            0.02,
            50,
        ),
        "free-fall" => (
            DVec3::new(0.0, 0.0, 30.0),
            DVec3::ZERO,
            Forces::Gravity,
            0.01,
            200,
        ),
        "projectile" => (
            DVec3::new(1.0, 2.0, 10.0),
            DVec3::new(4.0, -3.0, 5.0),
            Forces::Gravity,
            0.01,
            100,
        ),
        "oscillator" => (DVec3::X, DVec3::ZERO, Forces::Spring, 0.01, 100),
        "quadratic-drag" => (
            DVec3::new(0.0, 0.0, 30.0),
            DVec3::ZERO,
            Forces::GravityAndQuadraticDrag,
            0.01,
            200,
        ),
        "sphere-drag" => (
            DVec3::new(0.0, 0.0, 30.0),
            DVec3::ZERO,
            Forces::GravityAndSphereDrag,
            0.01,
            200,
        ),
        "water-sink" => (
            DVec3::ZERO,
            DVec3::ZERO,
            Forces::SinkingInWater,
            0.001,
            1000,
        ),
        "float" => (
            DVec3::new(0.0, 0.0, 0.02),
            DVec3::ZERO,
            Forces::Floating,
            0.001,
            1000,
        ),
        _ => return None,
    };
    let mass = match forces {
        Forces::GravityAndSphereDrag => 0.0027,
        Forces::SinkingInWater => 2650.0 * BEAD_VOLUME,
        // Moitié de la masse d'eau d'une sphère de 10 cm.
        Forces::Floating => 500.0 * std::f64::consts::PI / 6.0 * 1e-3,
        _ => 1.0,
    };
    Some(Config {
        position,
        velocity,
        forces,
        mass,
        time_step,
        steps,
        integrator: Integrator::default(),
        out: None,
        others: Vec::new(),
        bounce: None,
        stack: false,
        tumble: false,
        frame_spin: DVec3::ZERO,
    })
}

/// Retourne `None` quand l'aide est demandée.
fn parse(mut args: impl Iterator<Item = String>) -> Result<Option<Config>, String> {
    let name = args.next().ok_or("scénario manquant")?;
    if name == "-h" || name == "--help" {
        return Ok(None);
    }
    let mut config = scenario(&name).ok_or_else(|| format!("scénario inconnu : {name}"))?;

    while let Some(option) = args.next() {
        if option == "-h" || option == "--help" {
            return Ok(None);
        }
        if !["--dt", "--steps", "--mass", "--integrator", "--out"].contains(&option.as_str()) {
            return Err(format!("option inconnue : {option}"));
        }
        let value = args
            .next()
            .ok_or_else(|| format!("valeur manquante après {option}"))?;
        let invalid = || format!("valeur invalide pour {option} : {value}");
        match option.as_str() {
            "--dt" => config.time_step = value.parse().map_err(|_| invalid())?,
            "--steps" => config.steps = value.parse().map_err(|_| invalid())?,
            "--mass" if !config.others.is_empty() => {
                return Err("--mass ne s'applique qu'aux scénarios à un seul corps".into());
            }
            "--mass" => config.mass = value.parse().map_err(|_| invalid())?,
            "--integrator" => {
                config.integrator = match value.as_str() {
                    "euler" => Integrator::ExplicitEuler,
                    "semi-implicit" => Integrator::SemiImplicitEuler,
                    "verlet" => Integrator::VelocityVerlet,
                    _ => return Err(invalid()),
                }
            }
            _ => config.out = Some(PathBuf::from(value)),
        }
    }
    Ok(Some(config))
}

/// Écrit l'état de chaque corps. La colonne `body` n'existe qu'à plusieurs corps.
fn write_rows(
    output: &mut dyn Write,
    simulation: &Simulation,
    several: bool,
    turning: bool,
) -> io::Result<()> {
    for id in simulation.bodies() {
        let Some(particle) = simulation.body(id) else {
            continue;
        };
        let (r, v) = (particle.position().0, particle.velocity().0);
        write!(output, "{},", simulation.step())?;
        if several {
            write!(output, "{},", id.index())?;
        }
        // `{}` écrit assez de chiffres pour relire exactement chaque `f64`.
        write!(
            output,
            "{},{},{},{},{},{},{}",
            simulation.time().0,
            r.x,
            r.y,
            r.z,
            v.x,
            v.y,
            v.z
        )?;
        if turning && let Some(rotation) = simulation.rotation(id) {
            let (q, w) = (rotation.orientation, rotation.angular_velocity);
            write!(
                output,
                ",{},{},{},{},{},{},{}",
                q.w, q.x, q.y, q.z, w.x, w.y, w.z
            )?;
        }
        writeln!(output)?;
    }
    Ok(())
}

/// Un sol rugueux et le premier corps, un pavé lancé en tournant.
fn build_tumble(simulation: &mut Simulation) -> Result<(), Box<dyn Error>> {
    let rough = |shape: Arc<dyn Shape>| Collider::new(shape, 0.3)?.with_friction(0.5);
    let floor = rough(Arc::new(Plane::new(DVec3::Z)?))?;
    simulation.add_static(Position(DVec3::ZERO), floor)?;
    let first = simulation.bodies().next().ok_or("aucun corps")?;
    let block = rough(Arc::new(Cuboid::new(DVec3::new(0.2, 0.15, 0.1))?))?;
    simulation.set_collider(first, block)?;
    simulation.set_rotation(first, DQuat::IDENTITY, DVec3::new(3.0, -2.0, 1.0))?;
    Ok(())
}

/// Un sol, le cube déjà créé et deux autres au-dessus, sans rebond.
fn build_stack(simulation: &mut Simulation, mass: f64) -> Result<(), Box<dyn Error>> {
    let floor = Collider::new(Arc::new(Plane::new(DVec3::Z)?), 0.0)?.with_friction(0.5)?;
    simulation.add_static(Position(DVec3::ZERO), floor)?;
    let cube = Collider::new(Arc::new(Cuboid::new(DVec3::splat(0.1))?), 0.0)?.with_friction(0.5)?;
    let first = simulation.bodies().next().ok_or("aucun corps")?;
    simulation.set_collider(first, cube.clone())?;
    for height in [0.4, 0.65] {
        let position = Position(DVec3::new(0.0, 0.0, height));
        let particle = Particle::new(position, Velocity(DVec3::ZERO), Mass(mass))?;
        let id = simulation.add_body(particle, vec![gravity()?])?;
        simulation.set_collider(id, cube.clone())?;
    }
    Ok(())
}

fn run(config: Config) -> Result<(), Box<dyn Error>> {
    // Valider les entrées avant de créer, donc d'écraser, le fichier de sortie.
    let particle = Particle::new(
        Position(config.position),
        Velocity(config.velocity),
        Mass(config.mass),
    )?;
    let mut simulation =
        Simulation::new(particle, config.forces.models()?, Time(config.time_step))?
            .with_integrator(config.integrator);
    simulation.set_reference_frame(ReferenceFrame::new(
        Acceleration(DVec3::ZERO),
        config.frame_spin,
        DVec3::ZERO,
    )?);
    if let Some((radius, restitution)) = config.bounce {
        let floor = Collider::new(Arc::new(Plane::new(DVec3::Z)?), restitution)?;
        simulation.add_static(Position(DVec3::ZERO), floor)?;
        let ball = Collider::new(Arc::new(Sphere::new(radius)?), restitution)?;
        let first = simulation.bodies().next().ok_or("aucun corps")?;
        simulation.set_collider(first, ball)?;
    }
    if let Some(radius) = config.forces.radius() {
        let first = simulation.bodies().next().ok_or("aucun corps")?;
        simulation.set_shape(first, sphere(radius)?)?;
    }
    if config.stack {
        build_stack(&mut simulation, config.mass)?;
    }
    if config.tumble {
        build_tumble(&mut simulation)?;
    }
    let several = config.stack || !config.others.is_empty();
    if !config.others.is_empty() {
        simulation.add_field(gravity()?)?;
    }
    for &(mass, forces) in &config.others {
        let body = Particle::new(
            Position(config.position),
            Velocity(config.velocity),
            Mass(mass),
        )?;
        let id = simulation.add_body(body, forces.models()?)?;
        if let Some(radius) = forces.radius() {
            simulation.set_shape(id, sphere(radius)?)?;
        }
    }

    let mut output: Box<dyn Write> = match &config.out {
        Some(path) => {
            if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
                fs::create_dir_all(parent)?;
            }
            Box::new(BufWriter::new(File::create(path)?))
        }
        None => Box::new(BufWriter::new(io::stdout().lock())),
    };

    if several {
        writeln!(output, "{}", HEADER.replacen("step,", "step,body,", 1))?;
    } else {
        let extra = if config.tumble {
            ",qw,qx,qy,qz,wx_rad_per_s,wy_rad_per_s,wz_rad_per_s"
        } else {
            ""
        };
        writeln!(output, "{HEADER}{extra}")?;
    }
    write_rows(&mut output, &simulation, several, config.tumble)?;
    for _ in 0..config.steps {
        simulation.advance()?;
        write_rows(&mut output, &simulation, several, config.tumble)?;
    }
    output.flush()?;
    Ok(())
}

fn main() -> ExitCode {
    let config = match parse(std::env::args().skip(1)) {
        Ok(Some(config)) => config,
        Ok(None) => {
            print!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Err(message) => {
            eprintln!("erreur : {message}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    match run(config) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("erreur : {error}");
            ExitCode::FAILURE
        }
    }
}
