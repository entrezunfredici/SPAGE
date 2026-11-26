//! Exécute un scénario de translation et exporte ses états en CSV.

use std::error::Error;
use std::f64::consts::TAU;
use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::PathBuf;
use std::process::ExitCode;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{DVec3, ForceModel, Particle, Simulation, SimulationError};
use physics_dynamics::{LinearSpring, Stiffness, UniformGravity};

const USAGE: &str = "\
Usage : simulation-cli <scénario> [options]

Scénarios :
  free-motion   force nulle
  free-fall     chute sans vitesse initiale depuis 30 m
  projectile    lancer sans traînée
  oscillator    ressort de période 1 s pour 1 kg, depuis x = 1 m

Options :
  --dt <s>         pas de temps fixe
  --steps <n>      nombre de pas
  --mass <kg>      masse (1 par défaut)
  --out <fichier>  fichier CSV, écrasé s'il existe (sortie standard par défaut)
  -h, --help       cette aide
";

const HEADER: &str = "step,time_s,x_m,y_m,z_m,vx_m_per_s,vy_m_per_s,vz_m_per_s";
const GRAVITY: DVec3 = DVec3::new(0.0, 0.0, -9.81);

/// Lois actives d'un scénario.
#[derive(Clone, Copy)]
enum Forces {
    None,
    Gravity,
    Spring,
}

impl Forces {
    fn models(self) -> Result<Vec<Box<dyn ForceModel>>, SimulationError> {
        Ok(match self {
            Self::None => Vec::new(),
            Self::Gravity => vec![Box::new(UniformGravity::new(Acceleration(GRAVITY))?)],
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
    out: Option<PathBuf>,
}

/// Conditions initiales des cas de référence.
fn scenario(name: &str) -> Option<Config> {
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
        _ => return None,
    };
    Some(Config {
        position,
        velocity,
        forces,
        mass: 1.0,
        time_step,
        steps,
        out: None,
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
        if !["--dt", "--steps", "--mass", "--out"].contains(&option.as_str()) {
            return Err(format!("option inconnue : {option}"));
        }
        let value = args
            .next()
            .ok_or_else(|| format!("valeur manquante après {option}"))?;
        let invalid = || format!("valeur invalide pour {option} : {value}");
        match option.as_str() {
            "--dt" => config.time_step = value.parse().map_err(|_| invalid())?,
            "--steps" => config.steps = value.parse().map_err(|_| invalid())?,
            "--mass" => config.mass = value.parse().map_err(|_| invalid())?,
            _ => config.out = Some(PathBuf::from(value)),
        }
    }
    Ok(Some(config))
}

fn write_row(output: &mut dyn Write, simulation: &Simulation) -> io::Result<()> {
    let r = simulation.particle().position().0;
    let v = simulation.particle().velocity().0;
    // `{}` écrit assez de chiffres pour relire exactement chaque `f64`.
    writeln!(
        output,
        "{},{},{},{},{},{},{},{}",
        simulation.step(),
        simulation.time().0,
        r.x,
        r.y,
        r.z,
        v.x,
        v.y,
        v.z
    )
}

fn run(config: Config) -> Result<(), Box<dyn Error>> {
    // Valider les entrées avant de créer, donc d'écraser, le fichier de sortie.
    let particle = Particle::new(
        Position(config.position),
        Velocity(config.velocity),
        Mass(config.mass),
    )?;
    let mut simulation =
        Simulation::new(particle, config.forces.models()?, Time(config.time_step))?;

    let mut output: Box<dyn Write> = match &config.out {
        Some(path) => {
            if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
                fs::create_dir_all(parent)?;
            }
            Box::new(BufWriter::new(File::create(path)?))
        }
        None => Box::new(BufWriter::new(io::stdout().lock())),
    };

    writeln!(output, "{HEADER}")?;
    write_row(&mut output, &simulation)?;
    for _ in 0..config.steps {
        simulation.advance()?;
        write_row(&mut output, &simulation)?;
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
