use super::*;

fn close(a: f64, b: f64, tolerance: f64) {
    assert!((a / b - 1.0).abs() <= tolerance, "{a} {b}");
}

/// Facteurs de milieu infini publiés avec les jeux (LA-13511).
#[test]
fn infinite_media_match_the_benchmark() {
    close(Medium::water_core().k_infinite(), 1.631_452, 1e-5);
    close(Medium::plutonium_239().k_infinite(), 2.683_767, 1e-5);
    close(Medium::uranium_235().k_infinite(), 2.216_349, 1e-5);
}

/// Une grille dont toutes les faces extérieures n'ont pas de poids ne fuit pas.
#[test]
fn a_mirrored_grid_is_an_infinite_medium() {
    let mut core = Core::new([4, 4, 4], 0.02, vec![Medium::water_core()]);
    core.fill(|_| {
        Some(Cell {
            medium: 0,
            normal: [0.0; 3],
        })
    });
    let flux = core.solve(None).unwrap();
    close(flux.k, 1.631_452, 1e-4);
    close(flux.fissions.iter().sum(), 1.0, 1e-9);
    assert_eq!(flux.leakage, [0.0; 2]);
}

fn sphere(medium: Medium, radius: f64, reflector: f64, cells: usize) -> Flux {
    let outer = radius + reflector;
    let side = 2.0 * outer / cells as f64;
    let mut core = Core::new([cells; 3], side, vec![medium, Medium::water()]);
    core.fill(|at| {
        let from = at.map(|a| a - outer);
        let r = from.iter().map(|a| a * a).sum::<f64>().sqrt();
        (r < outer).then(|| Cell {
            medium: usize::from(r >= radius),
            normal: from.map(|a| a / r.max(1e-12)),
        })
    });
    core.solve(None).unwrap()
}

/// Sphères nues au rayon critique exact du benchmark (transport). La diffusion s'en
/// écarte d'autant plus que la sphère est petite devant le libre parcours.
#[test]
fn bare_spheres_are_nearly_critical_at_the_benchmark_radii() {
    let water = sphere(Medium::water_core(), 0.160_498_36, 0.0, 24);
    let metal = sphere(Medium::plutonium_239(), 0.052_315_667, 0.0, 24);
    println!("coeur à eau k = {}, plutonium k = {}", water.k, metal.k);
    close(water.k, 1.0, 0.02);
    close(metal.k, 1.0, 0.09);
}

#[test]
fn size_and_a_reflector_raise_the_multiplication() {
    let core = Medium::water_core();
    let small = sphere(core, 0.10, 0.0, 20);
    let large = sphere(core, 0.18, 0.0, 20);
    let wrapped = sphere(core, 0.10, 0.10, 20);
    assert!(small.k < 1.0 && large.k > 1.0, "{} {}", small.k, large.k);
    assert!(wrapped.k > small.k + 0.1, "{} {}", wrapped.k, small.k);
}

/// Période d'une petite réactivité : l'équation de Nordheim (« des heures
/// inverses ») `ρ = Λ ω + Σ βᵢ ω / (ω + λᵢ)`.
#[test]
fn a_small_reactivity_grows_with_the_inhour_period() {
    let generation = 5e-5;
    let rho = 0.001;
    let mut kinetics = Kinetics::steady(Fuel::Uranium, 1e6, generation);
    for _ in 0..3000 {
        kinetics.advance(rho, generation, 0.0, 0.1);
    }
    let before = kinetics.rate;
    for _ in 0..1000 {
        kinetics.advance(rho, generation, 0.0, 0.1);
    }
    let omega = (kinetics.rate / before).ln() / 100.0;
    let decay = [0.0127, 0.0317, 0.1156, 0.311, 1.397, 3.872];
    let share = [0.038, 0.213, 0.188, 0.407, 0.128, 0.026];
    let inhour: f64 = generation * omega
        + (0..6)
            .map(|i| share[i] * 0.0065 * omega / (omega + decay[i]))
            .sum::<f64>();
    close(inhour, rho, 0.02);
}

/// Saut prompt : juste après un échelon, `n / n₀ = β / (β − ρ)`.
#[test]
fn a_step_makes_the_prompt_jump() {
    let generation = 2e-5;
    let mut kinetics = Kinetics::steady(Fuel::Uranium, 1.0, generation);
    kinetics.advance(0.003, generation, 0.0, 0.05);
    close(kinetics.rate, 0.0065 / 0.0035, 0.05);
}

#[test]
fn above_prompt_critical_the_power_explodes() {
    let generation = 1e-8;
    let mut kinetics = Kinetics::steady(Fuel::Plutonium, 1.0, generation);
    let rho = 0.003;
    kinetics.advance(rho, generation, 0.0, 2e-4);
    // `e^{(ρ−β) t / Λ}` avec ρ − β = 0,0009.
    assert!(kinetics.rate > 1e6, "{}", kinetics.rate);
}

/// Sans rien pour la nourrir, une source dans un cœur sous-critique donne
/// `n = S Λ / (−ρ)`.
#[test]
fn a_source_is_multiplied_below_critical() {
    let generation = 5e-5;
    let mut kinetics = Kinetics::new(Fuel::Uranium);
    for _ in 0..20_000 {
        kinetics.advance(-0.05, generation, 100.0 / generation, 0.1);
    }
    close(kinetics.rate, 100.0 / 0.05, 0.01);
}

#[test]
fn fission_products_keep_heating() {
    let mut heat = DecayHeat::default();
    let start = heat.advance(1e9, 1.0);
    let mut later = start;
    for _ in 0..3600 {
        later = heat.advance(0.0, 1.0);
    }
    close(start, 0.0132 * 1e9, 1e-9);
    close(later, 0.0132 * 1e9 * 3600.0_f64.powf(-1.2), 0.01);
}

/// Deux cubes de plutonium face à face, séparés par `gap` mailles de vide.
fn two_cubes(gap: usize) -> Flux {
    let (cube, side) = (6, 0.01);
    let mut core = Core::new(
        [2 * cube + gap, cube, cube],
        side,
        vec![Medium::plutonium_239()],
    );
    core.fill(|at| {
        let x = (at[0] / side) as usize;
        (x < cube || x >= cube + gap).then_some(Cell {
            medium: 0,
            normal: [1.0; 3],
        })
    });
    core.solve(None).unwrap()
}

/// Des blocs séparés par du vide s'influencent, d'autant moins qu'ils sont loin,
/// et ce qui manque aux fuites se retrouve dans la réaction.
#[test]
fn separate_blocks_see_each_other_across_a_void() {
    let [touching, near, far, away] = [0, 1, 6, 60].map(two_cubes);
    println!("k : {} {} {} {}", touching.k, near.k, far.k, away.k);
    assert!(
        near.k > far.k + 0.01 && far.k > away.k,
        "{} {}",
        near.k,
        far.k
    );
    assert!((near.k / touching.k - 1.0).abs() < 0.1);
    assert!(near.leakage[0] < away.leakage[0]);
}

/// Des billes d'uranium naturel dans du graphite multiplient ; finement mélangé, le
/// même métal ne le peut pas.
#[test]
fn lumped_natural_uranium_in_graphite_multiplies() {
    let graphite = Medium::estimated(&[(Nucleus::GRAPHITE, 1700.0 / (12.0 * 1.660_539e-27))]);
    // Billes de 6 cm, puis poussière de 0,1 mm : S/M = 6 / (D ρ).
    let lattice = |diameter: f64| {
        let metal = Medium::natural_uranium(18_900.0, 6.0 / (diameter * 18_900.0));
        Medium::mixed(metal.shielded(diameter / 2.0), graphite, 1.0 / 61.0).k_infinite()
    };
    let (lumps, dust) = (lattice(0.06), lattice(1e-4));
    println!("k infini : billes {lumps}, poussière {dust}");
    assert!((1.07..1.15).contains(&lumps), "{lumps}");
    assert!(dust < 0.9, "{dust}");
}

/// À flux élevé, le xénon d'équilibre prend quelques pour cent, et il monte encore
/// après l'arrêt avant de disparaître.
#[test]
fn xenon_peaks_after_shutdown() {
    // 3×10¹⁷ fissions/s dans un flux de 3×10¹⁷ m⁻² s⁻¹.
    let (rate, flux) = (3e17, 3e17);
    let mut xenon = Xenon::default();
    xenon.advance(rate, flux, 30.0 * 86_400.0);
    let steady = xenon.xenon;
    let decay = std::f64::consts::LN_2 / (9.14 * 3600.0);
    close(steady, 0.064 * rate / (decay + 2.65e-22 * flux), 0.01);
    let worth = xenon.worth(flux / rate);
    assert!((0.01..0.03).contains(&worth), "{worth}");
    xenon.advance(0.0, 0.0, 8.0 * 3600.0);
    assert!(xenon.xenon > 1.5 * steady, "{}", xenon.xenon / steady);
    xenon.advance(0.0, 0.0, 6.0 * 86_400.0);
    assert!(xenon.xenon < 0.01 * steady);
}
