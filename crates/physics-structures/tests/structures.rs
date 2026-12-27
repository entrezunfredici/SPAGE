//! Cas « Structures » de `.agents/validation/reference-cases.md`.

use std::sync::Arc;

use engine_core::quantities::{Acceleration, Mass, Position, Time, Velocity};
use engine_core::{Collider, Cuboid, DQuat, DVec3, Particle, Plane, Shape, Simulation, Sphere};
use physics_dynamics::UniformGravity;
use physics_structures::{Broken, Fixing, Fracture, Material, PartId, Placed, Structures, Support};

const G: f64 = engine_core::EARTH_GRAVITY;
const H: f64 = 1.0 / 120.0;

struct World {
    simulation: Simulation,
    structures: Structures,
    fractures: Vec<Fracture>,
}

impl World {
    fn new() -> Self {
        // Un corps témoin lointain : la simulation en exige un au départ.
        let far = Particle::new(
            Position(DVec3::new(0.0, 0.0, 1e3)),
            Velocity(DVec3::ZERO),
            Mass(1.0),
        )
        .unwrap();
        let mut simulation = Simulation::new(far, Vec::new(), Time(H)).unwrap();
        let witness = simulation.bodies().next().unwrap();
        simulation.remove_body(witness);
        let field = DVec3::new(0.0, 0.0, -G);
        simulation
            .add_field(Box::new(UniformGravity::new(Acceleration(field)).unwrap()))
            .unwrap();
        let floor = Collider::new(Arc::new(Plane::new(DVec3::Z).unwrap()), 0.2)
            .unwrap()
            .with_friction(0.5)
            .unwrap();
        simulation.add_static(Position(DVec3::ZERO), floor).unwrap();
        Self {
            simulation,
            structures: Structures::new(field, 0.2, 0.5),
            fractures: Vec::new(),
        }
    }

    /// Pose un pavé de demi-côtés `half` et le fixe à ce qu'il touche.
    fn block(&mut self, at: DVec3, half: DVec3, material: &str, fixing: Fixing) -> PartId {
        self.place(Arc::new(Cuboid::new(half).unwrap()), at, material, fixing)
    }

    fn place(
        &mut self,
        shape: Arc<dyn Shape>,
        at: DVec3,
        material: &str,
        fixing: Fixing,
    ) -> PartId {
        let material = Material::named(material).unwrap();
        let mass = material.density * shape.volume().unwrap();
        // Les pavés peuvent se fendre : leurs huit coins.
        let mut vertices = shape.feature(DVec3::X);
        vertices.extend(shape.feature(-DVec3::X));
        if vertices.len() != 8 {
            vertices.clear();
        }
        let touches =
            self.structures
                .touching(&self.simulation, shape.as_ref(), at, DQuat::IDENTITY);
        self.structures
            .add(
                &mut self.simulation,
                Placed {
                    shape,
                    position: at,
                    orientation: DQuat::IDENTITY,
                    velocity: DVec3::ZERO,
                    material,
                    mass,
                    vertices,
                },
                &touches,
                fixing,
            )
            .unwrap()
    }

    /// Avance et retourne les fixations rompues ; les fentes s'accumulent.
    fn run(&mut self, steps: u32) -> Vec<Broken> {
        let mut broken = Vec::new();
        for _ in 0..steps {
            let report = self.structures.step(&mut self.simulation).unwrap();
            broken.extend(report.broken);
            self.fractures.extend(report.fractures);
        }
        broken
    }

    fn position(&self, id: PartId) -> DVec3 {
        self.structures.pose(&self.simulation, id).unwrap().0
    }
}

/// Socle ancré de 1 × 1 × 0,4 m, puis un plateau de 2 × 1 × 0,1 m décalé de
/// `offset` posé dessus.
fn plate_on_base(material: &str, fixing: Fixing, offset: f64) -> (World, PartId, PartId) {
    let mut world = World::new();
    let base = world.block(
        DVec3::new(0.0, 0.0, 0.201),
        DVec3::new(0.5, 0.5, 0.2),
        material,
        Fixing::Anchor,
    );
    let plate = world.block(
        DVec3::new(offset, 0.0, 0.452),
        DVec3::new(1.0, 0.5, 0.05),
        material,
        fixing,
    );
    (world, base, plate)
}

#[test]
fn a_welded_overhang_holds_and_its_stress_matches_statics() {
    // Plateau d'acier de 780 kg, centre à 0,8 m : hors de l'appui (0,5 m).
    let (mut world, base, plate) = plate_on_base("ACIER", Fixing::Weld, 0.8);
    assert!(world.structures.anchored(plate));
    assert_eq!(world.run(240), []);
    assert!((world.position(plate).z - 0.452).abs() <= 1e-9);

    // Section commune : x de -0,2 à 0,5, soit 0,7 m × 1 m, centrée en x = 0,15.
    // Poids P au bras 0,65 m ; côté comprimé, le plus chargé : P/A + 6 M / (b h²).
    let weight = 7800.0 * 2.0 * 1.0 * 0.1 * G;
    let (area, moment) = (0.7, weight * 0.65);
    let squeezed = weight / area + 6.0 * moment / (1.0 * 0.7 * 0.7);
    let expected = squeezed / 400e6;
    let found = world.structures.stress(plate).unwrap();
    assert!(
        (found / expected - 1.0).abs() <= 0.05,
        "{found} au lieu de {expected}"
    );
    assert!(world.structures.stress(base).is_some());
}

#[test]
fn a_glued_overhang_breaks_when_it_is_too_long() {
    // Colle 0,7 MPa : tient à 0,55 m de décalage, cède avec un porte-à-faux de
    // 1,4 m sur une section de 10 cm.
    let (mut world, _, plate) = plate_on_base("ACIER", Fixing::Glue, 0.55);
    assert_eq!(world.run(240), []);
    assert!(world.position(plate).z > 0.45);

    let (mut world, _, plate) = plate_on_base("ACIER", Fixing::Glue, 1.4);
    let broken = world.run(240);
    // La colle cède d'abord ; la plaque qui tombe peut ensuite arracher le socle.
    assert_eq!(broken[0].fixing, Fixing::Glue, "{broken:?}");
    assert!(!world.structures.anchored(plate));
    assert!(world.position(plate).z < 0.4, "{}", world.position(plate));
}

#[test]
fn without_fixing_the_overhang_simply_falls() {
    let (mut world, _, plate) = plate_on_base("ACIER", Fixing::Resting, 0.8);
    assert_eq!(world.structures.joints(), 1);
    assert_eq!(world.run(240), []);
    assert!(world.position(plate).z < 0.4);
}

#[test]
fn an_anchor_tears_out_under_a_tall_lever() {
    // Mât de pin de 3 m ancré, puis un bloc d'acier d'une tonne en porte-à-faux.
    let mut world = World::new();
    let mast = world.block(
        DVec3::new(0.0, 0.0, 1.501),
        DVec3::new(0.1, 0.1, 1.5),
        "PIN",
        Fixing::Anchor,
    );
    world.run(60);
    assert!(world.structures.anchored(mast));
    world.block(
        DVec3::new(0.35, 0.0, 3.302),
        DVec3::new(0.4, 0.4, 0.3),
        "ACIER",
        Fixing::Glue,
    );
    let broken = world.run(30);
    assert!(
        broken.iter().any(|b| b.support == Support::Ground),
        "{broken:?}"
    );
    assert!(!world.structures.anchored(mast));
}

#[test]
fn free_fall_does_not_stress_a_joint() {
    let mut world = World::new();
    let low = world.block(
        DVec3::new(0.0, 0.0, 50.0),
        DVec3::splat(0.2),
        "GRANITE",
        Fixing::Resting,
    );
    let high = world.block(
        DVec3::new(0.0, 0.0, 50.401),
        DVec3::splat(0.2),
        "GRANITE",
        Fixing::Mortar,
    );
    assert_eq!(world.structures.group(low), [low, high]);
    assert_eq!(world.run(120), []);
    assert!(world.structures.stress(high).unwrap() <= 1e-6);
}

#[test]
fn a_mortared_wall_stands_and_moves_as_one() {
    let mut world = World::new();
    let first = world.block(
        DVec3::new(0.0, 0.0, 0.101),
        DVec3::new(0.2, 0.1, 0.1),
        "BRIQUE",
        Fixing::Resting,
    );
    for level in 1..5 {
        let z = 0.101 + 0.201 * f64::from(level);
        world.block(
            DVec3::new(0.0, 0.0, z),
            DVec3::new(0.2, 0.1, 0.1),
            "BRIQUE",
            Fixing::Mortar,
        );
    }
    assert_eq!(world.structures.group(first).len(), 5);
    assert_eq!(world.run(600), []);
    for id in world.structures.group(first) {
        assert!(world.position(id).truncate().length() <= 1e-3);
        assert!(world.structures.stress(id).unwrap() < 0.1);
    }
}

#[test]
fn a_hard_hit_breaks_a_glued_wall() {
    let mut world = World::new();
    let mut ids = vec![world.block(
        DVec3::new(0.0, 0.0, 0.201),
        DVec3::new(0.2, 0.1, 0.2),
        "ACIER",
        Fixing::Anchor,
    )];
    ids.push(world.block(
        DVec3::new(0.0, 0.0, 0.602),
        DVec3::new(0.2, 0.1, 0.2),
        "ACIER",
        Fixing::Glue,
    ));
    world.run(60);
    // Boulet d'acier à 25 m/s sur le bloc du haut d'un mur ancré en acier (des
    // blocs de pin se fendraient eux-mêmes). Un mur libre,
    // lui, s'envolerait d'un bloc : son inertie ne suffit pas à casser la colle.
    let steel = Material::named("ACIER").unwrap();
    let shape: Arc<dyn Shape> = Arc::new(Sphere::new(0.15).unwrap());
    let mass = steel.density * shape.volume().unwrap();
    let ball = Placed {
        shape,
        position: DVec3::new(0.0, -2.0, 0.65),
        orientation: DQuat::IDENTITY,
        velocity: DVec3::new(0.0, 25.0, 0.0),
        material: steel,
        mass,
        vertices: Vec::new(),
    };
    world
        .structures
        .add(&mut world.simulation, ball, &[], Fixing::Resting)
        .unwrap();
    let broken = world.run(60);
    assert!(
        broken.iter().any(|b| b.fixing == Fixing::Glue),
        "{broken:?}"
    );
    assert_eq!(world.structures.group(ids[0]).len(), 1);
}

#[test]
fn removing_a_part_frees_what_it_held() {
    let mut world = World::new();
    let base = world.block(
        DVec3::new(0.0, 0.0, 0.201),
        DVec3::splat(0.2),
        "GRANITE",
        Fixing::Anchor,
    );
    let top = world.block(
        DVec3::new(0.0, 0.0, 0.602),
        DVec3::splat(0.2),
        "GRANITE",
        Fixing::Mortar,
    );
    let arm = world.block(
        DVec3::new(0.401, 0.0, 0.602),
        DVec3::splat(0.2),
        "GRANITE",
        Fixing::Mortar,
    );
    assert_eq!(world.structures.group(base).len(), 3);
    assert_eq!(world.run(120), []);

    assert!(world.structures.remove(&mut world.simulation, top).unwrap());
    assert_eq!(world.structures.group(base), [base]);
    assert_eq!(world.structures.group(arm), [arm]);
    world.run(120);
    assert!(world.position(arm).z < 0.45, "{}", world.position(arm));
}

#[test]
fn choices_depend_on_what_is_touched() {
    let mut world = World::new();
    world.block(
        DVec3::new(0.0, 0.0, 0.201),
        DVec3::splat(0.2),
        "PIN",
        Fixing::Resting,
    );
    let cube = Cuboid::new(DVec3::splat(0.2)).unwrap();
    let choices = |at: DVec3, material: &str| {
        let touches = world
            .structures
            .touching(&world.simulation, &cube, at, DQuat::IDENTITY);
        world
            .structures
            .choices(Material::named(material).unwrap(), &touches)
    };
    use Fixing::{Anchor, Bolts, Glue, Nails, Resting};
    // Sur le bloc de bois, au sol à côté, puis en l'air.
    assert_eq!(
        choices(DVec3::new(0.0, 0.0, 0.602), "ACIER"),
        [Resting, Glue, Nails, Bolts]
    );
    assert_eq!(
        choices(DVec3::new(2.0, 0.0, 0.201), "ACIER"),
        [Resting, Anchor]
    );
    assert_eq!(choices(DVec3::new(2.0, 0.0, 3.0), "ACIER"), [Resting]);
}

#[test]
fn parts_resting_on_the_ground_are_carried_by_it() {
    // Rangée de huit briques liées au mortier, une seule ancrée : le sol porte
    // les autres, l'ancrage n'est presque pas sollicité.
    let mut world = World::new();
    let half = DVec3::new(0.2, 0.1, 0.1);
    let first = world.block(DVec3::new(0.0, 0.0, 0.101), half, "BRIQUE", Fixing::Anchor);
    for column in 1..8 {
        let at = DVec3::new(0.401 * f64::from(column), 0.0, 0.101);
        world.block(at, half, "BRIQUE", Fixing::Mortar);
    }
    assert_eq!(world.structures.group(first).len(), 8);
    assert_eq!(world.run(120), []);
    for id in world.structures.group(first) {
        assert!(world.structures.stress(id).unwrap() < 0.2);
    }
}

// ---- Casse des pièces ----

/// Deux cales de granite au sol et une dalle de 1,8 × 0,2 × 0,1 m posée dessus.
fn bridge(material: &str) -> (World, PartId) {
    let mut world = World::new();
    for x in [-0.8, 0.8] {
        world.block(
            DVec3::new(x, 0.0, 0.101),
            DVec3::new(0.1, 0.1, 0.1),
            "GRANITE",
            Fixing::Resting,
        );
    }
    let beam = world.block(
        DVec3::new(0.0, 0.0, 0.252),
        DVec3::new(0.9, 0.1, 0.05),
        material,
        Fixing::Resting,
    );
    (world, beam)
}

#[test]
fn a_beam_on_two_supports_carries_its_own_weight_as_in_statics() {
    let (mut world, beam) = bridge("GRANITE");
    world.run(240);
    assert!(world.fractures.is_empty(), "{:?}", world.fractures);
    // Portée entre les milieux des cales : 1,6 m, avec 10 cm de débord. Au
    // milieu : M = q (L² / 8 - c² / 2) ; σ = 6 M / (b h²).
    let per_metre = 2700.0 * 0.2 * 0.1 * G;
    let moment = per_metre * (1.6_f64.powi(2) / 8.0 - 0.1_f64.powi(2) / 2.0);
    let expected = 6.0 * moment / (0.2 * 0.1 * 0.1) / 4.8e6;
    let found = world.structures.section_stress(beam).unwrap();
    assert!(
        (found / expected - 1.0).abs() <= 0.15,
        "{found} au lieu de {expected}"
    );
}

#[test]
fn a_loaded_stone_beam_snaps_in_the_middle_and_a_steel_one_holds() {
    for (material, snaps) in [
        ("GRANITE", true),
        ("ACIER", false),
        ("SEL GEMME", true),
        ("VERRE", false),
        ("RUBIS", false),
    ] {
        let (mut world, beam) = bridge(material);
        world.run(120);
        // Bloc d'acier de 500 kg au milieu : environ 7 MPa en traction, pour
        // 4,8 MPa de granite, 3,9 de sel, 41 de verre, 300 de rubis et
        // 400 d'acier.
        world.block(
            DVec3::new(0.0, 0.0, 0.503),
            DVec3::splat(0.2),
            "ACIER",
            Fixing::Resting,
        );
        world.run(120);
        let fracture = world.fractures.iter().find(|f| f.part == beam);
        assert_eq!(fracture.is_some(), snaps, "{material}");
        if let Some(fracture) = fracture {
            // Au milieu, en deux moitiés.
            let [a, b] = fracture.fragments.as_slice() else {
                panic!("{} morceaux", fracture.fragments.len());
            };
            assert!((a.volume - b.volume).abs() <= 0.3 * (a.volume + b.volume));
            assert!((a.volume + b.volume - 1.8 * 0.2 * 0.1).abs() <= 1e-9);
            assert!(world.structures.pose(&world.simulation, beam).is_none());
        }
    }
}

/// Deux murs de béton en coin, et une dalle de béton de 2 m de côté tenue
/// seulement contre leurs faces, avec une fixation par mur.
fn slab_in_a_corner(on_a: Fixing, on_b: Fixing) -> (World, [PartId; 3], usize) {
    let mut world = World::new();
    let a = world.block(
        DVec3::new(-0.1, 1.1, 1.001),
        DVec3::new(0.1, 1.1, 1.0),
        "BETON",
        Fixing::Anchor,
    );
    let b = world.block(
        DVec3::new(1.001, 0.1, 1.001),
        DVec3::new(1.0, 0.1, 1.0),
        "BETON",
        Fixing::Cement,
    );
    let half = DVec3::new(1.0, 1.0, 0.075);
    let at = DVec3::new(1.001, 1.201, 1.875);
    let shape: Arc<dyn Shape> = Arc::new(Cuboid::new(half).unwrap());
    let mut vertices = shape.feature(DVec3::X);
    vertices.extend(shape.feature(-DVec3::X));
    let material = Material::named("BETON").unwrap();
    let contacts: Vec<_> = world
        .structures
        .touching(&world.simulation, shape.as_ref(), at, DQuat::IDENTITY)
        .into_iter()
        .map(|touch| {
            let on_first = touch.support == Support::Part(a);
            (touch, if on_first { on_a } else { on_b })
        })
        .collect();
    assert_eq!(contacts.len(), 2);
    let before = world.structures.joints();
    let placed = Placed {
        mass: material.density * shape.volume().unwrap(),
        shape,
        position: at,
        orientation: DQuat::IDENTITY,
        velocity: DVec3::ZERO,
        material,
        vertices,
    };
    let slab = world
        .structures
        .add_each(&mut world.simulation, placed, &contacts)
        .unwrap();
    let added = world.structures.joints() - before;
    (world, [a, b, slab], added)
}

#[test]
fn a_slab_in_a_corner_is_held_by_the_fixing_of_each_wall() {
    use Fixing::{Cement, Mortar, Resting, Weld};
    // Cimentée aux deux murs, elle tient.
    let (mut world, [.., slab], added) = slab_in_a_corner(Cement, Cement);
    let z = world.position(slab).z;
    assert_eq!(added, 2);
    assert!(world.run(240).is_empty());
    assert_eq!(world.structures.group(slab).len(), 3);
    assert!((world.position(slab).z - z).abs() <= 1e-9);
    // Au mortier des deux côtés, un joint de la dalle cède.
    let (mut world, [.., slab], added) = slab_in_a_corner(Mortar, Mortar);
    assert_eq!(added, 2);
    let broken = world.run(240);
    let first = broken.first().expect("le mortier aurait dû céder");
    assert_eq!((first.part, first.fixing), (slab, Mortar));
    // Mélange : chaque mur garde la sienne, et c'est le mortier qui cède.
    let (mut world, [_, b, slab], added) = slab_in_a_corner(Cement, Mortar);
    assert_eq!(added, 2);
    let broken = world.run(240);
    let first = broken.first().expect("le mortier aurait dû céder");
    assert_eq!((first.part, first.fixing), (slab, Mortar));
    assert_eq!(first.support, Support::Part(b));
    // Un seul mur fixé, ou une fixation impossible : une seule liaison.
    assert_eq!(slab_in_a_corner(Cement, Resting).2, 1);
    assert_eq!(slab_in_a_corner(Cement, Weld).2, 1);
}

#[test]
fn a_slab_lying_flat_is_not_broken_by_a_weight() {
    // Même dalle et même charge, mais portée sur toute sa longueur.
    let mut world = World::new();
    let slab = world.block(
        DVec3::new(0.0, 0.0, 0.051),
        DVec3::new(0.9, 0.1, 0.05),
        "GRANITE",
        Fixing::Resting,
    );
    world.run(60);
    world.block(
        DVec3::new(0.0, 0.0, 0.303),
        DVec3::splat(0.2),
        "ACIER",
        Fixing::Resting,
    );
    world.run(180);
    assert!(
        world.fractures.iter().all(|f| f.part != slab),
        "{:?}",
        world.fractures
    );
}

#[test]
fn a_dropped_stone_or_glass_slab_breaks() {
    for material in ["CALCAIRE", "VERRE"] {
        a_dropped_slab_breaks(material);
    }
}

fn a_dropped_slab_breaks(material: &str) {
    let mut world = World::new();
    // Dalle lâchée de 8 m sur une cale placée en son milieu.
    world.block(
        DVec3::new(0.0, 0.0, 0.101),
        DVec3::new(0.1, 0.3, 0.1),
        "GRANITE",
        Fixing::Anchor,
    );
    let slab = world.block(
        DVec3::new(0.0, 0.0, 8.0),
        DVec3::new(0.9, 0.2, 0.05),
        material,
        Fixing::Resting,
    );
    world.run(60);
    // En chute libre, aucune section n'est sollicitée.
    assert!(world.fractures.is_empty());
    assert!(world.structures.section_stress(slab).is_none());
    world.run(240);
    assert!(
        world.fractures.iter().any(|f| f.part == slab),
        "la dalle n'a pas cassé : {material}"
    );
}

#[test]
fn a_broken_tempered_pane_shatters_into_annealed_shards() {
    // Vitre sur deux cales, avec un bloc de bois collé près d'un bout.
    let (mut world, pane) = bridge("VERRE TREMPE");
    world.block(
        DVec3::new(0.7, 0.0, 0.353),
        DVec3::splat(0.05),
        "PIN",
        Fixing::Glue,
    );
    world.run(60);
    assert!(world.fractures.is_empty(), "{:?}", world.fractures);
    assert_eq!(world.structures.joints(), 1);
    throw_down(&mut world, DVec3::new(0.0, 0.0, 1.0), 80.0);
    world.run(10);
    let fracture = world
        .fractures
        .iter()
        .find(|f| f.part == pane)
        .expect("la vitre devait éclater");
    assert_eq!(fracture.fragments.len(), 32);
    let volume: f64 = fracture.fragments.iter().map(|f| f.volume).sum();
    assert!((volume - 1.8 * 0.2 * 0.1).abs() <= 1e-9);
    for shard in &fracture.fragments {
        // Un éclat a pu se refendre depuis.
        if let Some(material) = world.structures.material(shard.id) {
            assert_eq!(material.name, "VERRE");
        }
    }
    assert_eq!(world.structures.joints(), 0);
}

/// Bille d'acier de 20 cm de diamètre lancée vers le bas.
fn throw_down(world: &mut World, from: DVec3, speed: f64) {
    let ball = Sphere::new(0.1).unwrap();
    let steel = Material::named("ACIER").unwrap();
    let mass = steel.density * ball.volume().unwrap();
    world
        .structures
        .add(
            &mut world.simulation,
            Placed {
                shape: Arc::new(ball),
                position: from,
                orientation: DQuat::IDENTITY,
                velocity: DVec3::NEG_Z * speed,
                material: steel,
                mass,
                vertices: Vec::new(),
            },
            &[],
            Fixing::Resting,
        )
        .unwrap();
}

#[test]
fn a_struck_fluorite_slab_breaks_on_its_octahedral_planes() {
    let (mut world, slab) = bridge("FLUORITE");
    world.run(60);
    throw_down(&mut world, DVec3::new(0.0, 0.0, 1.0), 80.0);
    world.run(10);
    let fracture = world
        .fractures
        .iter()
        .find(|f| f.part == slab)
        .expect("la dalle devait se cliver");
    // La face créée n'est parallèle à aucune face du pavé : les sommets d'un
    // morceau n'ont plus seulement deux hauteurs selon chaque axe.
    let [piece, _] = fracture.fragments.as_slice() else {
        panic!("deux morceaux attendus");
    };
    let mut xs: Vec<f64> = piece.vertices.iter().map(|v| v.x).collect();
    xs.sort_by(f64::total_cmp);
    xs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    assert!(xs.len() > 2, "{xs:?}");
}

// ---- Mur frappé (V0.5) ----

/// Mur de `columns × rows` briques de 0,4 × 0,2 × 0,2 m, liées entre elles au
/// mortier, la rangée du bas ancrée au sol. Retourne les briques, rangée par
/// rangée.
fn mortared_wall(columns: u32, rows: u32, base: Fixing) -> (World, Vec<PartId>) {
    let mut world = World::new();
    let mut bricks = Vec::new();
    for row in 0..rows {
        for column in 0..columns {
            let at = DVec3::new(
                (f64::from(column) - 0.5 * f64::from(columns - 1)) * 0.401,
                0.0,
                0.101 + 0.201 * f64::from(row),
            );
            let fixing = if row == 0 { base } else { Fixing::Mortar };
            bricks.push(world.block(at, DVec3::new(0.2, 0.1, 0.1), "BRIQUE", fixing));
        }
    }
    (world, bricks)
}

/// Boulet d'acier de `radius` m lancé à `speed` m/s contre le mur, à mi-hauteur,
/// depuis 2 m. Retourne son identifiant et sa masse.
fn throw_steel_ball(world: &mut World, radius: f64, speed: f64, height: f64) -> (PartId, f64) {
    let steel = Material::named("ACIER").unwrap();
    let shape: Arc<dyn Shape> = Arc::new(Sphere::new(radius).unwrap());
    let mass = steel.density * shape.volume().unwrap();
    let ball = Placed {
        shape,
        position: DVec3::new(0.0, -2.0, height),
        orientation: DQuat::IDENTITY,
        velocity: DVec3::new(0.0, speed, 0.0),
        material: steel,
        mass,
        vertices: Vec::new(),
    };
    let id = world
        .structures
        .add(&mut world.simulation, ball, &[], Fixing::Resting)
        .unwrap();
    (id, mass)
}

/// Pièces regroupées, sans le boulet : taille de chaque groupe, du plus petit au
/// plus grand.
fn group_sizes(world: &World, ball: Option<PartId>) -> Vec<usize> {
    let mut seen = std::collections::BTreeSet::new();
    let mut sizes = Vec::new();
    for id in world.structures.parts().filter(|&id| Some(id) != ball) {
        if seen.contains(&id) {
            continue;
        }
        let group = world.structures.group(id);
        seen.extend(group.iter().copied());
        sizes.push(group.len());
    }
    sizes.sort_unstable();
    sizes
}

/// Démonstration de la V0.5 : un boulet de 17 kg à 12 m/s frappe un mur libre de
/// 20 briques (608 kg) liées au mortier. Le mur se brise **aux liaisons** : les
/// briques restent entières, les joints cèdent là où le choc passe et le reste
/// du mur tient en blocs. Le mur est trop lourd pour être projeté : il reste en
/// place, en morceaux.
///
/// `cargo test -p physics-structures --test structures struck_mortared --
/// --nocapture` affiche le bilan.
#[test]
fn a_struck_mortared_wall_breaks_at_its_joints() {
    let (mut world, bricks) = mortared_wall(5, 4, Fixing::Resting);
    let joints = world.structures.joints();
    let mass = bricks.len() as f64 * Material::named("BRIQUE").unwrap().density * 0.4 * 0.2 * 0.2;
    // Avant le choc, rien ne cède et le mur ne fait qu'un.
    assert_eq!(world.run(30), []);
    assert_eq!(group_sizes(&world, None), [20]);
    let homes: Vec<DVec3> = bricks.iter().map(|&id| world.position(id)).collect();

    let (ball, ball_mass) = throw_steel_ball(&mut world, 0.08, 12.0, 0.5);
    let broken = world.run(90);
    let sizes = group_sizes(&world, Some(ball));
    let remaining = world.structures.joints();
    let shift = bricks
        .iter()
        .zip(&homes)
        .map(|(&id, home)| (world.position(id) - *home).length())
        .fold(0.0, f64::max);
    println!(
        "mur de {} briques ({mass:.0} kg), {joints} liaisons ; boulet de {ball_mass:.1} kg à 12 m/s",
        bricks.len()
    );
    println!(
        "{} liaisons rompues, {remaining} restent, groupes {sizes:?}, {} fentes, déplacement maximal {shift:.3} m",
        broken.len(),
        world.fractures.len(),
    );

    // Les briques sont entières : ce sont les liaisons qui ont cédé.
    assert!(
        world.fractures.is_empty(),
        "{} fentes",
        world.fractures.len()
    );
    assert_eq!(world.structures.parts().count(), bricks.len() + 1);
    assert!(
        broken.iter().all(|b| b.fixing == Fixing::Mortar),
        "{broken:?}"
    );
    assert!(broken.len() >= 10, "{} joints rompus", broken.len());
    // Pas tout le mur : des liaisons tiennent encore, des briques sont détachées.
    assert_eq!(remaining + broken.len(), joints);
    assert!(remaining >= 5, "{remaining} liaisons restantes");
    assert!(sizes.len() >= 5, "{sizes:?}");
    let largest = *sizes.last().unwrap();
    assert!((2..bricks.len()).contains(&largest), "{sizes:?}");
    // 17 kg contre 608 kg : le mur ne part pas.
    assert!(shift <= 0.1, "déplacement {shift} m");
}

/// Un mur **ancré** n'absorbe pas le choc comme un sol : les briques qui cèdent
/// reçoivent l'élan du boulet, qui rebondit moins qu'il ne le ferait sur une
/// masse infinie (avant : il repartait à `2.5 m/s`, les briques libérées restaient
/// sur place).
#[test]
fn an_anchored_wall_passes_the_impact_to_the_bricks_it_frees() {
    let (mut world, bricks) = mortared_wall(5, 4, Fixing::Anchor);
    assert_eq!(world.run(30), []);
    let homes: Vec<DVec3> = bricks.iter().map(|&id| world.position(id)).collect();
    let (ball, _) = throw_steel_ball(&mut world, 0.08, 12.0, 0.5);
    let broken = world.run(90);
    assert!(broken.len() >= 10, "{} liaisons rompues", broken.len());
    assert!(world.fractures.is_empty());
    let thrown = bricks
        .iter()
        .zip(&homes)
        .filter(|&(&id, home)| (world.position(id) - *home).length() > 0.2)
        .count();
    assert!(thrown >= 2, "{thrown} briques projetées");
    let farthest = bricks
        .iter()
        .zip(&homes)
        .map(|(&id, home)| (world.position(id) - *home).length())
        .fold(0.0, f64::max);
    assert!(farthest >= 1.0, "brique la plus loin : {} m", farthest);
    // Le boulet ne repart pas comme d'un sol : il reste près du mur (avant : à 2,5 m).
    assert!(world.position(ball).y > -1.5, "{}", world.position(ball).y);
}

/// Dalle de béton lâchée sur une cale d'acier : volumes des morceaux de la dalle, et
/// le sien.
fn dropped_slab(most: Option<u32>) -> (Vec<f64>, f64) {
    let mut world = World::new();
    world.structures.set_fragments(most);
    let (wedge, half) = (DVec3::new(0.3, 0.3, 0.1), DVec3::new(1.6, 1.6, 0.125));
    let low = DVec3::new(0.0, 0.0, 0.101);
    world.block(low, wedge, "ACIER", Fixing::Anchor);
    let high = DVec3::new(0.2, 0.1, 6.0);
    let slab = world.block(high, half, "BETON", Fixing::Resting);
    world.run(240);
    let whole = 8.0 * half.x * half.y * half.z;
    // La cale peut casser aussi : seuls comptent les morceaux issus de la dalle.
    let mut pieces = vec![(slab, whole)];
    for fracture in &world.fractures {
        if let Some(rank) = pieces.iter().position(|&(id, _)| id == fracture.part) {
            pieces.swap_remove(rank);
            pieces.extend(fracture.fragments.iter().map(|f| (f.id, f.volume)));
        }
    }
    (
        pieces.into_iter().map(|(_, volume)| volume).collect(),
        whole,
    )
}

/// Écart de la casse moins fine ([`Structures::set_fragments`]) : un objet libre donne
/// au plus le nombre de morceaux demandé, sans perdre de volume, et casse encore.
#[test]
fn a_loose_object_breaks_into_a_bounded_number_of_pieces() {
    let (free, whole) = dropped_slab(None);
    let (few, _) = dropped_slab(Some(4));
    println!("{} morceaux sans limite, {} avec", free.len(), few.len());
    assert!(free.len() > 4, "{} morceaux sans limite", free.len());
    assert!((2..=4).contains(&few.len()), "{} morceaux", few.len());
    assert!((few.iter().sum::<f64>() - whole).abs() < 1e-6 * whole);
    assert!(few.iter().all(|&v| v >= whole / 4.0 * (1.0 - 1e-6)));
}

/// Ce qui tient encore à autre chose n'est pas limité : même interdite de tout
/// morceau, une poutre de pierre scellée surchargée se rompt.
#[test]
fn a_held_beam_still_breaks_whatever_the_limit() {
    let broken = |most: Option<u32>| {
        let mut world = World::new();
        world.structures.set_fragments(most);
        let post = DVec3::new(0.2, 0.2, 0.5);
        world.block(DVec3::new(0.0, 0.0, 0.5), post, "GRANITE", Fixing::Anchor);
        let beam = DVec3::new(5.0, 0.2, 0.05);
        world.block(DVec3::new(4.8, 0.0, 1.05), beam, "GRANITE", Fixing::Cement);
        world.run(20);
        world.fractures.len()
    };
    let free = broken(None);
    assert!(free > 0, "la poutre tient");
    assert!(broken(Some(1)) > 0, "la limite a empêché la rupture");
}

/// Bloc d'acier de 31 t lâché de `drop` sur une dalle de béton de 2 × 1 × 0,1 m
/// de même emprise, posée sur des blocs de granite `(centre, demi-longueur)`.
/// Rend le nombre de dalles et de morceaux fendus.
fn pressed_slab(blocks: &[(f64, f64)], drop: f64) -> usize {
    let mut world = World::new();
    for &(x, half) in blocks {
        world.block(
            DVec3::new(x, 0.0, 0.201),
            DVec3::new(half, 0.5, 0.2),
            "GRANITE",
            Fixing::Resting,
        );
    }
    let slab = DVec3::new(1.0, 0.5, 0.05);
    world.block(DVec3::new(0.0, 0.0, 0.452), slab, "BETON", Fixing::Resting);
    world.run(60);
    world.block(
        DVec3::new(0.0, 0.0, 1.503 + drop),
        DVec3::new(1.0, 0.5, 1.0),
        "ACIER",
        Fixing::Resting,
    );
    world.run(30);
    world.fractures.len()
}

#[test]
fn a_slab_under_a_full_load_holds_on_a_flat_base_and_breaks_across_a_gap() {
    // Serrée entre deux faces, 0,15 MPa de compression ; entre deux murs, elle
    // fléchit, même sous une charge qui la couvre entièrement.
    assert_eq!(pressed_slab(&[(0.0, 1.0)], 0.02), 0);
    assert!(pressed_slab(&[(-0.8, 0.2), (0.8, 0.2)], 0.02) > 0);
}

#[test]
fn a_melting_block_shrinks_where_it_is_and_an_assembly_does_not() {
    let mut yard = World::new();
    let half = DVec3::new(0.2, 0.15, 0.1);
    let alone = yard.block(DVec3::Z, half, "ALUMINIUM", Fixing::Resting);
    yard.structures.step(&mut yard.simulation).unwrap();
    let body = yard.structures.body(alone).unwrap();
    let before = yard.simulation.body(body).unwrap();
    let shrunk = yard.structures.shrink(&mut yard.simulation, alone, 0.5);
    assert!(shrunk.unwrap());
    assert_eq!(yard.structures.body(alone), Some(body));
    let after = yard.simulation.body(body).unwrap();
    assert_eq!(after.position(), before.position());
    assert_eq!(after.velocity(), before.velocity());
    assert!((after.mass().0 / before.mass().0 - 0.125).abs() < 1e-12);
    let volume = yard.simulation.shape(body).unwrap().volume().unwrap();
    assert!(
        (volume / (half.x * half.y * half.z) - 1.0).abs() < 1e-12,
        "{volume}"
    );

    let low = yard.block(
        DVec3::new(3.0, 0.0, 1.0),
        half,
        "ALUMINIUM",
        Fixing::Resting,
    );
    let at = DVec3::new(3.0, 0.0, 1.2);
    yard.block(at, half, "ALUMINIUM", Fixing::Weld);
    assert!(
        !yard
            .structures
            .shrink(&mut yard.simulation, low, 0.5)
            .unwrap()
    );
}
