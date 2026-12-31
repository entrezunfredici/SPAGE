# Architecture actuelle

Un scénario avance à pas fixe et produit une série d'états exportables.

| Élément | Responsabilité |
| --- | --- |
| `crates/engine-core` | Moteur central : grandeurs partagées, particule, contrat `ForceModel`, intégrateur, temps, propriété de l'état et validation du pas |
| `crates/physics-dynamics` | Lois de translation (gravité uniforme, ressort linéaire, traînées, poussée, flottaison, masse ajoutée) et leurs grandeurs propres |
| `crates/physics-structures` | Matériaux, fixations, efforts et rupture ([ADR 0019](adr/0019-structures.md)) |
| `crates/physics-waves` | Ondes linéaires scalaires sur grille, indépendantes des corps ([ADR 0025](adr/0025-scalar-waves.md)) |
| `crates/physics-optics` | Lumière en rayons : puissances absorbées et luminance vue, sans rendu ([ADR 0027](adr/0027-geometrical-optics.md)) |
| `crates/physics-acoustics` | Vibrations d'un corps frappé et son émis, sans carte son ([ADR 0028](adr/0028-impact-sound.md)) |
| `crates/physics-chemistry` | Espèces, réactions, équilibre, vitesses, oxydoréduction, piles, mélanges et corrosion, sans grille ni corps ([ADR 0038](adr/0038-fire-explosions-and-chemistry.md), [0042](adr/0042-redox-from-formation-energies.md), [0043](adr/0043-mixtures-corrosion-and-alkali-blasts.md)) |
| `crates/physics-electromagnetism` | Conducteurs, contacts, batterie, courants, aimants et forces magnétiques, sans grille ni corps ([ADR 0047](adr/0047-current-through-touching-parts.md), [0048](adr/0048-magnetism-without-special-parts.md), [0049](adr/0049-coils-eddies-and-wheel.md), [0050](adr/0050-arcs-memory-and-fast-braking.md)) |
| `crates/physics-thermal` | États d'une substance pure, fusion et ébullition, sans grille ni corps ([ADR 0036](adr/0036-states-of-matter.md), [ADR 0037](adr/0037-melting-bodies-and-boiling.md)), machines et gaz enfermé ([0041](adr/0041-two-laws-and-heat-engines.md), [0044](adr/0044-gas-enclosed-by-parts.md)) |
| `crates/physics-molecular` | Atomes et molécules dans leur propre repère : électrons en sous-couches, champ de forces UFF et charges, dynamique, réactions, vibrations, stabilité et fiche du corps ([ADR 0059](adr/0059-molecules-in-their-own-frame.md)) |
| `crates/physics-fluids` | Écoulement incompressible sur grille, avec chaleur ([ADR 0034](adr/0034-slow-warm-air.md), [ADR 0035](adr/0035-expanding-gas-and-bodies-in-air.md)) ou en nappe peu profonde ([ADR 0039](adr/0039-shallow-water.md)), ou avec surface libre, qui peut fondre, durcir et bouillir ([ADR 0036](adr/0036-states-of-matter.md), [ADR 0037](adr/0037-melting-bodies-and-boiling.md)), et corps rigides plongés ([ADR 0029](adr/0029-grid-projection-for-flows.md), [ADR 0030](adr/0030-volume-of-fluid-for-free-surfaces.md), [ADR 0031](adr/0031-coupled-pressure-for-floating-bodies.md), [ADR 0033](adr/0033-viscosity-and-surface-tension.md)), et second liquide plus léger ([ADR 0040](adr/0040-two-liquids-and-poured-tanks.md)) |
| `apps/simulation-cli` | Choix du scénario, paramètres, déclenchement des pas et export |
| `apps/sandbox` | Fenêtre, caméra, entrées, rendu `wgpu` et scènes interactives ([ADR 0018](adr/0018-engine-then-game.md)) |

Les corps sont rangés dans un ECS, `hecs`, isolé dans `engine-core/src/world.rs` ([ADR 0015](adr/0015-ecs-and-open-shapes.md)). Pour le remplacer, seul ce module change. Les lois voient un `BodyState` : translation, forme, orientation et vitesse angulaire.

`sandbox` dépend du moteur, jamais l'inverse. Les dépendances vont de `simulation-cli` vers `physics-dynamics` et `engine-core`, et de `physics-dynamics` vers `engine-core`. Les principes sont fixés par l'[ADR 0006](adr/0006-central-engine.md).

Le **noyau** désigne la partie qui possède l'état courant, compte le temps et valide les pas : `Simulation`, dans `engine-core`.

Chaque corps subit les **champs** communs, puis ses propres modèles. Un pas est tout ou rien pour l'ensemble des corps. Pour chaque corps, à chaque pas, le noyau vérifie que chaque modèle est dans son domaine de validité ([ADR 0009](adr/0009-drag-and-validity.md)), additionne leurs forces et leurs masses ajoutées ([ADR 0010](adr/0010-added-mass.md)), puis l'intégrateur choisi avance la particule, Verlet vitesse par défaut ([ADR 0012](adr/0012-integrators.md)). Les vecteurs viennent de `glam` ([ADR 0004](adr/0004-math-library.md)). L'export est un CSV avec les unités dans l'en-tête.

Après l'intégration, les contacts sont appliqués aux états proposés, puis les corps tournent ([ADR 0016](adr/0016-contacts.md), [ADR 0017](adr/0017-rotation-and-friction.md)) : `shape.rs` et `mass.rs` décrivent les formes, `geometry.rs` et `manifold.rs` les distances et les points, `solver.rs` les impulsions, `contact.rs` l'enchaînement, `rotation.rs` la rotation. Il existe des corps fixes et le retrait de corps.

Limites : pas fixe, détection continue en translation seule, tas denses coûteux. Les forces à distance entre corps demanderont d'évaluer leurs états intermédiaires ensemble.

Voir la [boucle de simulation](simulation-loop.md), les [frontières des couches](../rules/architecture.md) et la [décision headless](adr/0002-headless-first.md).
