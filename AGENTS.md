# AGENTS.md — Guide des agents de développement de SPAGE

> Ce fichier décrit l'organisation du dépôt et les règles de travail pour les assistants de développement (Claude, Codex, etc.). Il complète le [`README.md`](README.md), qui présente la vision du projet.

**Nom de travail :** SPAGE — *Simulation, Physics and Graphics Engine*.  
**État :** première version headless. Les arborescences ci-dessous sont des **cibles** : elles ne prouvent pas que les fichiers existent. Voir [l'état actuel](.agents/project/current-state.md).  
**Priorité :** créer d'abord un moteur physique Rust **headless**, correctement testé, avant de commencer le rendu 3D.

## 1. Où trouver les consignes

- `AGENTS.md` : consignes transversales et carte du dépôt.
- `CLAUDE.md` : point d'entrée Claude Code, qui renvoie à ces règles sans les dupliquer.
- `.agents/project/` : vision détaillée, feuille de route, état actuel et historique utile.
- `.agents/rules/` : conventions contraignantes de code, de physique, de tests et de performances.
- `.agents/knowledge/physics/` : fiches de modèles physiques, équations, hypothèses, unités et sources.
- `.agents/design/` : architecture, interfaces et décisions ADR.
- `.agents/workflows/` : procédures de développement et de vérification.
- `.agents/validation/` : scénarios de référence, critères d'acceptation et tolérances.
- `.claude/agents/` : éventuels sous-agents spécialisés de Claude Code ; **ne pas confondre avec** `.agents/`, qui contient la documentation du projet.

**Attention :** les documents de `.agents/` ne sont pas tous lus automatiquement par Claude. Avant une tâche, consulter explicitement les fichiers pertinents indiqués par `CLAUDE.md` ou par les consignes de cette tâche.

## 2. Arborescence de départ — MVP moteur physique

Cette structure est la **cible du premier jalon**. Ne créer un fichier que lorsqu'il apporte une fonction ou une décision utile.

```text
spage/
├── README.md                         # Présentation globale et feuille de route
├── AGENTS.md                         # Ce fichier : carte du projet et règles communes
├── CLAUDE.md                         # Point d'entrée des instructions Claude Code
├── Cargo.toml                        # Workspace Rust
├── Cargo.lock                        # Versions verrouillées des dépendances
├── rust-toolchain.toml               # Version de Rust retenue
├── .gitignore
│
├── .github/
│   └── workflows/
│       └── ci.yml                    # Formatage, lint, compilation, tests
│
├── .agents/                          # Base documentaire versionnée
│   ├── README.md                     # Index des documents et règles de consultation
│   ├── DECISIONS.md                  # Registre des décisions
│   ├── CHANGELOG_AGENTS.md           # Changements dans les consignes
│   ├── project/
│   │   ├── vision.md                 # Périmètre et objectifs
│   │   ├── roadmap.md                # Étapes et priorités
│   │   ├── current-state.md          # Ce qui existe réellement et ce qui reste à faire
│   │   └── history.md                # Décisions et événements importants
│   ├── rules/
│   │   ├── rust.md                   # Style, API, erreurs, unsafe, dépendances
│   │   ├── architecture.md           # Frontières et dépendances entre modules
│   │   ├── testing.md                # Stratégie de tests et critères d'acceptation
│   │   ├── numerical-accuracy.md     # Unités, tolérances, convergence, stabilité
│   │   ├── performance.md            # Benchmark, profiling, allocations
│   │   └── research.md               # Recherche et citation de sources académiques
│   ├── knowledge/
│   │   └── physics/
│   │       ├── mechanics/
│   │       │   ├── newton-laws.md
│   │       │   ├── free-fall.md
│   │       │   ├── harmonic-oscillator.md
│   │       │   ├── drag.md
│   │       │   ├── buoyancy.md
│   │       │   ├── contacts.md
│   │       │   ├── rotation.md
│   │       │   ├── reference-frames.md
│   │       │   ├── sleeping.md
│   │       │   ├── debris.md
│   │       │   └── structures.md
│   │       └── numerical-methods/
│   │           └── time-integration.md
│   ├── design/
│   │   ├── architecture.md           # Architecture actuelle
│   │   ├── simulation-loop.md        # Gestion du temps et ordre des systèmes
│   │   ├── scales-and-shapes.md      # Réflexion sur les échelles et les formes
│   │   └── adr/
│   │       ├── 0001-rust.md
│   │       ├── 0002-headless-first.md
│   │       ├── 0003-start-with-two-crates.md
│   │       ├── 0004-math-library.md
│   │       ├── 0005-rendering-and-light.md
│   │       ├── 0006-central-engine.md
│   │       ├── 0007-reference-frames-and-simulation-modes.md
│   │       ├── 0008-procedural-world.md
│   │       ├── 0009-drag-and-validity.md
│   │       ├── 0010-added-mass.md
│   │       ├── 0011-fluid-simulation.md
│   │       ├── 0012-integrators.md
│   │       ├── 0013-transformable-matter.md
│   │       ├── 0014-body-representation.md
│   │       ├── 0015-ecs-and-open-shapes.md
│   │       ├── 0016-contacts.md
│   │       ├── 0017-rotation-and-friction.md
│   │       ├── 0018-engine-then-game.md
│   │       └── 0019-structures.md
│   ├── workflows/
│   │   ├── implement-feature.md      # Processus de réalisation d'une fonctionnalité
│   │   └── add-physics-model.md      # Ajout et validation d'un nouveau modèle
│   └── validation/
│       └── reference-cases.md        # Chute libre et autres cas analytiques
│
├── crates/
│   ├── engine-core/                  # Grandeurs, particule, contrats, intégrateur, temps et état
│   │   ├── Cargo.toml
│   │   └── src/lib.rs
│   └── physics-dynamics/             # Lois de la dynamique et leurs grandeurs
│       ├── Cargo.toml
│       └── src/lib.rs
│
├── apps/
│   └── simulation-cli/               # Exécutable headless et export de résultats
│       ├── Cargo.toml
│       └── src/main.rs
│
├── tests/
│   └── reference-data/              # Données analytiques ou jeux d'essai versionnés
└── benchmarks/                       # Comparaisons de performance reproductibles
```

Les tests Rust de chaque crate sont placés de préférence près de leur implémentation (`#[cfg(test)]`) ou dans le dossier `tests/` de la crate. Le dossier racine `tests/reference-data/` sert aux **données** de validation, pas à des tests Cargo automatiquement découverts.

## 3. Extensions prévues — à ajouter progressivement

Les modules ci-dessous **ne doivent pas être créés vides dès le premier commit**.

```text
crates/
├── foundation/                      # Types partagés, à extraire au besoin (ADR 0003)
├── physics-collision/               # Détection et résolution des contacts
├── physics-constraints/             # Articulations et contraintes mécaniques
├── physics-materials/               # Propriétés des matériaux
├── physics-thermal/                 # Échanges thermiques et énergie interne
├── physics-fluids/                  # Modèles de fluides
├── physics-electromagnetism/         # Électricité et magnétisme
├── physics-relativity/              # Modèles relativistes spécialisés
├── physics-coupling/                # Interactions entre solveurs
├── render-core/                     # Abstractions et état graphique
├── render-wgpu/                     # Implémentation de rendu GPU maison
├── scene/                           # Scènes et sérialisation
├── assets/                          # Chargement de ressources
└── gameplay/                        # Systèmes de jeu

apps/
├── sandbox/                          # Démonstrations 3D interactives
└── editor/                           # Éditeur de scènes

.agents/knowledge/physics/
├── mechanics/
├── thermodynamics/
├── fluid-dynamics/
├── materials/
├── electromagnetism/
├── relativity/
└── numerical-methods/

.claude/
├── rules/                            # Règles Claude à portée ciblée
└── agents/                           # Sous-agents de revue spécialisés
```

## 4. Règles impératives de développement

1. **La simulation ne dépend pas du rendu.** Ne jamais importer `render-*`, `winit` ou `wgpu` dans une crate de physique.
2. **Physique = modèle explicite.** Documenter les équations, unités SI, hypothèses, conditions aux limites et domaines de validité.
3. **Calculs physiques en `f64` par défaut.** Toute conversion en `f32` (par exemple pour le GPU) doit être explicite et justifiée.
4. **Ne pas confondre compilation et exactitude.** Chaque nouveau solveur doit avoir des tests analytiques ou des références numériques indépendantes.
5. **Pas de surarchitecture.** Ne pas créer de crates, traits génériques, mécanismes ECS complexes ou abstractions sans besoin vérifié.
6. **Pas d'optimisation spéculative.** Mesurer avant et après ; consigner les benchmarks pertinents.
7. **Pas de contournement du borrow checker par réflexe.** `clone`, `Arc<Mutex<_>>`, allocations ou `unsafe` nécessitent une justification lorsqu'ils servent seulement à contourner un problème de conception.
8. **Pas de code `unsafe` sans décision explicite**, audit du contrat de sûreté et tests adaptés.
9. **Éviter les dépendances circulaires.** Les couches de plus haut niveau utilisent les couches fondamentales, pas l'inverse.
10. **Documenter au bon niveau.** Étape micro : seulement `current-state.md`. Étape macro (jalon terminé ou décision durable) : aussi la documentation générale. Une équation, une hypothèse physique ou une tolérance modifiée est corrigée immédiatement. Définitions dans [`current-state.md`](.agents/project/current-state.md).
11. **Se renseigner auprès de sources académiques et les citer**, y compris pour ce que ces règles ne couvrent pas. Voir [`research.md`](.agents/rules/research.md).

## 5. Ordre de travail recommandé pour chaque tâche

1. Lire `README.md`, puis `.agents/project/current-state.md` et les règles applicables.
2. Consulter les fiches scientifiques et ADR concernés ; signaler les ambiguïtés et hypothèses nouvelles.
3. Proposer la modification **la plus petite qui satisfasse l'objectif**.
4. Implémenter et écrire les tests pertinents ; ne pas inventer de résultats physiques.
5. Exécuter, lorsque l'environnement le permet :

   ```bash
   cargo fmt --all -- --check
   cargo clippy --workspace --all-targets -- -D warnings
   cargo test --workspace
   ```

6. Effectuer les comparaisons analytiques et les benchmarks applicables ; consigner les tolérances.
7. Mettre à jour `.agents/project/current-state.md` ; à une étape macro, aussi la documentation générale et les ADR.
8. Résumer précisément les fichiers modifiés, les commandes réellement exécutées et les limites restantes.

**Ne jamais prétendre avoir exécuté une commande ou vérifié un résultat si cela n'a pas été fait.**

## 6. Modèle de fiche physique

Chaque fiche dans `.agents/knowledge/physics/` doit, autant que possible, comprendre :

- **Phénomène et objectif** ;
- **Équations** avec définition de chaque symbole ;
- **Unités et conventions** (SI, axes, référentiel) ;
- **Hypothèses / limites** du modèle ;
- **Conditions initiales et aux limites** ;
- **Méthode numérique** et exigences de stabilité ;
- **Cas de référence** et tolérances ;
- **Sources** identifiables (ouvrage, article, documentation de référence) ;
- **Module Rust concerné** et état d'implémentation.

Exemple : pour une chute libre verticale sans résistance de l'air, comparer à `z(t) = z0 + v0*t - 0.5*g*t²` dans les conventions retenues ; tester également des pas de temps décroissants afin de vérifier la convergence.

## 7. Gestion des décisions et de l'historique

- **Git** est la référence pour l'historique détaillé du code.
- `.agents/project/history.md` consigne seulement les jalons et enseignements importants.
- `.agents/design/adr/` consigne les décisions ayant une portée architecturale : problème, options, décision, compromis et date.
- `.agents/project/current-state.md` suit les étapes micro du jalon en cours et décrit **ce qui est effectivement implémenté**, avec les tests connus ; une case n'est cochée qu'après vérification.

## 8. Priorité immédiate

La V0.1 headless est livrée. Le jalon en cours et ses étapes sont dans [`current-state.md`](.agents/project/current-state.md).

**Ne pas commencer le renderer, les fluides, la thermodynamique ou la relativité tant que ce socle n'est pas fonctionnel et testé**, sauf décision explicite modifiant la feuille de route.
