# Documentation de travail de SPAGE

Cette documentation guide la réalisation et la validation du premier moteur physique headless. Le [README du dépôt](../README.md) présente le projet. [AGENTS.md](../AGENTS.md) fixe les règles transversales.

| Pour travailler sur… | Consulter |
| --- | --- |
| Le périmètre et la prochaine étape | [État actuel](project/current-state.md), [feuille de route](project/roadmap.md), [vision](project/vision.md) |
| Les jalons et décisions durables | [Historique](project/history.md), [registre des décisions](DECISIONS.md), [choix de Rust](design/adr/0001-rust.md), [priorité au moteur headless](design/adr/0002-headless-first.md) |
| Les changements dans les consignes | [Journal des consignes](CHANGELOG_AGENTS.md) |
| Le code Rust et ses dépendances | [Règles Rust](rules/rust.md), [frontières des couches](rules/architecture.md), [architecture V0.1](design/architecture.md) |
| Le temps et l'ordre d'un pas | [Boucle de simulation](design/simulation-loop.md), [intégration temporelle](knowledge/physics/numerical-methods/time-integration.md) |
| Les échelles et les formes | [Réflexion en cours](design/scales-and-shapes.md) |
| La recherche et les sources | [Règles de recherche](rules/research.md) |
| Les modèles mécaniques | [Lois de Newton](knowledge/physics/mechanics/newton-laws.md), [chute libre et projectile](knowledge/physics/mechanics/free-fall.md), [oscillateur harmonique](knowledge/physics/mechanics/harmonic-oscillator.md), [traînée](knowledge/physics/mechanics/drag.md), [poussée d'Archimède et flottaison](knowledge/physics/mechanics/buoyancy.md), [contacts](knowledge/physics/mechanics/contacts.md), [rotation](knowledge/physics/mechanics/rotation.md), [référentiels](knowledge/physics/mechanics/reference-frames.md), [sommeil](knowledge/physics/mechanics/sleeping.md), [débris](knowledge/physics/mechanics/debris.md), [structures](knowledge/physics/mechanics/structures.md) |
| Les fluides | [Écoulement incompressible](knowledge/physics/fluid-dynamics/incompressible-flow.md), [air chauffé](knowledge/physics/fluid-dynamics/natural-convection.md), [gaz dilatable et corps dans l'air](knowledge/physics/fluid-dynamics/air-and-bodies.md), [surface libre](knowledge/physics/fluid-dynamics/free-surface.md), [corps flottants](knowledge/physics/fluid-dynamics/floating-bodies.md), [étude des méthodes](knowledge/physics/fluid-dynamics/method-study.md) |
| La chaleur et les états | [États de la matière](knowledge/physics/thermodynamics/states-of-matter.md), [liquide qui fond et durcit](knowledge/physics/thermodynamics/melting-liquid.md), [liquide qui bout](knowledge/physics/thermodynamics/boiling-liquid.md), [trempe](knowledge/physics/thermodynamics/quenching.md) |
| Le feu, les explosions et la chimie | [Réactions](knowledge/physics/chemistry/reactions.md), [feu](knowledge/physics/chemistry/fire.md), [souffle](knowledge/physics/fluid-dynamics/blast-waves.md) |
| L'eau versée au sol et sur les toits | [Nappe peu profonde](knowledge/physics/fluid-dynamics/shallow-water.md) |
| Pétrole sur l'eau, eau versée dans un bassin | [Deux liquides](knowledge/physics/fluid-dynamics/two-liquids.md) |
| Travail, entropie, transformations d'un gaz, moteurs et réfrigérateurs | [Machines thermiques](knowledge/physics/thermodynamics/heat-engines.md) |
| Air enfermé qui chauffe, pousse un piston et fuit | [Gaz enfermé](knowledge/physics/thermodynamics/enclosed-gas.md) |
| Pivot, glissière, bielle, engrenage, came | [Liaisons par contacts](knowledge/physics/mechanics/contact-joints.md) |
| Inventaire d'objets, soupape, volumes qui communiquent | [ADR 0046](design/adr/0046-object-inventory-and-linked-chambers.md) |
| Oxydoréduction, piles, lithium et sodium dans l'eau | [Oxydoréduction](knowledge/physics/chemistry/redox.md) |
| Acides, bases, précipités, gaz, métaux qui brûlent | [Mélanges](knowledge/physics/chemistry/mixtures.md) |
| Rouille de l'acier et du zinc | [Corrosion](knowledge/physics/chemistry/corrosion.md) |
| Courant dans les pièces, batterie, contacts, fusible, bobine et étincelle | [Circuits](knowledge/physics/electromagnetism/circuits.md) |
| Jonction P-N, DEL, cellule solaire, transistor | [Semi-conducteurs](knowledge/physics/electromagnetism/semiconductors.md) |
| Microcontrôleur, microprocesseur, mémoires, condensateur | [Puces](knowledge/physics/electromagnetism/chips.md) |
| Radioactivité : chaînes, chaleur, écrans | [Radioactivité](knowledge/physics/nuclear/radioactivity.md) |
| Neutrons en flux, fission, criticité | [Neutrons et fission](knowledge/physics/nuclear/neutronics.md) |
| Plasmas, fusion thermonucléaire | [Plasmas et fusion](knowledge/physics/plasma/plasmas-and-fusion.md) |
| Aimants, fer attiré, freinage, moteur et générateur | [Magnétisme](knowledge/physics/electromagnetism/magnetism.md) |
| Les ondes, la lumière et le son | [Ondes linéaires scalaires](knowledge/physics/waves/linear-waves.md), [optique géométrique](knowledge/physics/waves/geometrical-optics.md), [son des chocs](knowledge/physics/waves/impact-sound.md) |
| Les tests et la précision | [Règles de test](rules/testing.md), [précision numérique](rules/numerical-accuracy.md), [cas de référence](validation/reference-cases.md) |
| Le profilage et les mesures | [Règles de performance](rules/performance.md) |
| La marche à suivre pour contribuer | [Implémenter une fonctionnalité](workflows/implement-feature.md), [ajouter un modèle physique](workflows/add-physics-model.md) |

L'[état actuel](project/current-state.md) suit les étapes micro ; le reste de cette documentation évolue aux étapes macro, selon les définitions qu'il donne. Consigner dans un ADR les décisions qui modifient durablement l'architecture. Lorsqu'un modèle ou une méthode change, mettre à jour sa fiche et les cas de référence concernés.
