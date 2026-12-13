//! Mesure le coût d'un pas selon le nombre de corps.
//!
//! `cargo run --release -p physics-dynamics --example throughput`

use std::sync::Arc;
use std::time::Instant;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{Collider, DVec3, Particle, Plane, Simulation, Sphere};
use physics_dynamics::UniformGravity;

const RUNS: usize = 5;

/// `count` sphères de rayon 0.1 m sur une grille espacée, au-dessus d'un sol.
fn scene(count: usize, collisions: bool) -> Simulation {
    let place = |index: usize| {
        let side = 32;
        let position = DVec3::new((index % side) as f64, (index / side) as f64, 1.0);
        Particle::new(Position(position), Velocity(DVec3::ZERO), Mass(1.0)).unwrap()
    };
    let mut simulation = Simulation::new(place(0), Vec::new(), Time(0.001)).unwrap();
    for index in 1..count {
        simulation.add_body(place(index), Vec::new()).unwrap();
    }
    let field = Acceleration(DVec3::new(0.0, 0.0, -engine_core::EARTH_GRAVITY));
    simulation
        .add_field(Box::new(UniformGravity::new(field).unwrap()))
        .unwrap();
    if collisions {
        let ball = Collider::new(Arc::new(Sphere::new(0.1).unwrap()), 0.5).unwrap();
        for id in simulation.bodies() {
            simulation.set_collider(id, ball.clone()).unwrap();
        }
        let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 0.5).unwrap();
        simulation.add_static(Position(DVec3::ZERO), floor).unwrap();
    }
    simulation
}

fn main() {
    println!("corps,contacts,ms_par_pas_min,mediane,max");
    for count in [10, 100, 1000] {
        for collisions in [false, true] {
            let steps = if count < 1000 { 1000 } else { 20 };
            let mut times: Vec<f64> = (0..RUNS)
                .map(|_| {
                    let mut simulation = scene(count, collisions);
                    let start = Instant::now();
                    for _ in 0..steps {
                        simulation.advance().unwrap();
                    }
                    start.elapsed().as_secs_f64() * 1e3 / f64::from(steps)
                })
                .collect();
            times.sort_by(f64::total_cmp);
            println!(
                "{count},{collisions},{:.4},{:.4},{:.4}",
                times[0],
                times[RUNS / 2],
                times[RUNS - 1]
            );
        }
    }
}
