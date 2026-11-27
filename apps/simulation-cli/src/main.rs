//! Exécute un scénario de translation et exporte ses états en CSV.

use std::error::Error;
use std::f64::consts::TAU;
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::PathBuf;
use std::process::ExitCode;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{DVec3, ForceModel, Integrator, Particle, Simulation, SimulationError};
use physics_dynamics::{
    Buoyancy, Density, Diameter, DynamicViscosity, FloatingSphere, Fluid, LinearSpring,
    QuadraticDrag, QuadraticDragCoefficient, SphereDrag, Stiffness, SurfaceHeight, UniformGravity,
    Volume,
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

Options :
  --dt <s>         pas de temps fixe
  --steps <n>      nombre de pas
  --mass <kg>      masse (un seul corps ; défaut propre au scénario)
  --integrator <m> euler, semi-implicit (défaut) ou verlet
  --out <fichier>  fichier CSV, écrasé s'il existe (sortie standard par défaut)
  -h, --help       cette aide
";

const HEADER: &str = "step,time_s,x_m,y_m,z_m,vx_m_per_s,vy_m_per_s,vz_m_per_s";
const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, -9.81);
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

/// Traînée dans l'air d'une balle de 4 cm.
fn ping_pong_drag() -> Result<Box<dyn ForceModel>, SimulationError> {
    let air = Fluid {
        density: Density(1.2),
        viscosity: DynamicViscosity(1.8e-5),
    };
    Ok(Box::new(SphereDrag::new(air, Diameter(0.04))?))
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
            Self::GravityAndSphereDrag => vec![gravity()?, ping_pong_drag()?],
            Self::SphereDragOnly => vec![ping_pong_drag()?],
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
                    Box::new(Buoyancy::new(
                        water.density,
                        Volume(BEAD_VOLUME),
                        Acceleration(GRAVITY),
                    )?),
                    Box::new(SphereDrag::new(water, Diameter(0.01))?),
                ]
            }
            Self::Floating => vec![
                gravity()?,
                Box::new(FloatingSphere::new(
                    Density(1000.0),
                    Diameter(0.1),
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
fn write_rows(output: &mut dyn Write, simulation: &Simulation, several: bool) -> io::Result<()> {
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
        writeln!(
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
    let several = !config.others.is_empty();
    if several {
        simulation.add_field(gravity()?);
    }
    for &(mass, forces) in &config.others {
        let body = Particle::new(
            Position(config.position),
            Velocity(config.velocity),
            Mass(mass),
        )?;
        simulation.add_body(body, forces.models()?);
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
        writeln!(output, "{HEADER}")?;
    }
    write_rows(&mut output, &simulation, several)?;
    for _ in 0..config.steps {
        simulation.advance()?;
        write_rows(&mut output, &simulation, several)?;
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
