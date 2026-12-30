# SPAGE — Simulation, Physics and Graphics Engine

> **Un moteur de simulation multiphysique et de jeu 3D développé en Rust, avec un moteur physique et un moteur de rendu conçus sur mesure.**

> **Nom provisoire :** SPAGE. Son adoption définitive reste à confirmer.

**État :** première version headless (translation d'une particule). Aucun module graphique.  
**Langage :** Rust.  
**Méthode :** développement incrémental, assisté par IA, avec validation humaine et tests automatisés.  
**Première priorité :** un moteur de simulation physique fonctionnant **sans rendu graphique** (*headless*).

## 1. Présentation

SPAGE est un projet de moteur 3D construit autour d'une idée : **les phénomènes physiques doivent constituer le cœur de la simulation**, et non un simple ensemble d'effets visuels.

Le projet vise à faire évoluer progressivement un noyau de simulation capable de représenter des objets, leur mouvement et leurs interactions, puis de coupler plusieurs domaines : mécanique, chaleur, fluides, déformations, électromagnétisme et, à beaucoup plus long terme, certains modèles relativistes.

Un moteur graphique conçu spécialement pour SPAGE permettra ensuite de visualiser les scènes et de développer des jeux ou des environnements interactifs. Il sera **séparé du moteur physique** : une même simulation pourra être exécutée en ligne de commande, vérifiée automatiquement ou affichée en 3D.

SPAGE n'a pas vocation à simuler « toute la physique » avec un modèle universel. Chaque domaine possédera ses **hypothèses, échelles, méthodes numériques, limites et critères de validité**.

## 2. Objectifs

- Concevoir **notre propre moteur physique**, depuis les premiers intégrateurs jusqu'aux couplages multiphysiques.
- Concevoir **notre propre moteur de rendu** : scènes 3D, géométrie, caméras, matériaux, éclairage et techniques de lancer de rayons à terme.
- Proposer un **noyau modulaire** réutilisable dans un jeu, une sandbox ou un outil de simulation scientifique.
- Rechercher des **performances mesurées** sur CPU, puis exploiter le parallélisme et le GPU lorsque cela se justifie.
- Garantir une **qualité vérifiable** : tests logiciels, tests physiques, benchmarks et documentation des approximations.
- Construire une **base documentaire versionnée** pour guider les développeurs et les assistants IA.

## 3. Principes fondateurs

### Physique avant graphisme

La première version sera une simulation **headless**, avec résultats exportables et comparables à des solutions analytiques. Le rendu 3D sera ajouté après la validation des premières lois du mouvement.

### Séparation des responsabilités

Le noyau du moteur, les solveurs physiques, le rendu, les ressources et le gameplay seront séparés. **La physique ne dépendra jamais de l'API graphique.** Le rendu consommera des instantanés de l'état simulé.

### Modularité sans fragmentation prématurée

Le projet utilisera un **Cargo Workspace**. Les crates seront créées au fur et à mesure : on évitera les dizaines de modules vides et les interfaces abstraites sans usage concret.

### Rigueur scientifique

Une simulation crédible à l'écran n'est pas forcément scientifiquement correcte. Les modèles indiqueront leurs unités SI, leurs domaines de validité, leurs méthodes numériques et leur erreur estimée ou mesurée. Les conservations de masse, d'énergie et de quantité de mouvement seront vérifiées **lorsqu'elles s'appliquent** au système considéré.

### Deux modes de simulation (prévus)

**SimulMax** calculera tout, avec la meilleure fidélité que permettent les modèles. **Optimix** ne calculera que l'essentiel, en jugeant la distance et l'influence des objets : il restera proche de SimulMax, avec un écart borné et mesuré. Voir l'[ADR 0007](.agents/design/adr/0007-reference-frames-and-simulation-modes.md). Pour les fluides, SimulMax résoudra l'écoulement et Optimix procédera par paliers de modèles ([ADR 0011](.agents/design/adr/0011-fluid-simulation.md)).

### Performance fondée sur les mesures

Rust permet un contrôle fin des données et des ressources, mais ne garantit pas à lui seul la rapidité. Les optimisations seront guidées par le profilage et les benchmarks.

## 4. Domaines physiques envisagés

| Domaine | Exemples de fonctionnalités | Horizon |
| --- | --- | --- |
| Mécanique newtonienne | Forces, positions, vitesses, rotations, gravité | Initial |
| Collisions et contraintes | Contacts, frottements, rebonds, articulations | Court terme |
| Matériaux et déformations | Élasticité, plasticité, fracture | Progressif |
| Thermodynamique | Énergie interne, conduction, convection, dilatation | Progressif |
| Mécanique des fluides | Pression, viscosité, écoulements, interactions solide-fluide | Avancé |
| Électromagnétisme | Charges et champs électriques/magnétiques | Avancé |
| Gravitation et relativité | Problème à N corps, modèles relativistes spécialisés | Première version : orbites, relativité restreinte, trou noir sans rotation |

**Couplage multiphysique :** les solveurs devront pouvoir échanger des grandeurs physiques et, lorsque nécessaire, effectuer plusieurs itérations pour obtenir une solution cohérente.

**Précision :** les modèles relativistes ne seront pas assimilés à un simple remplacement de la gravité newtonienne. Ils nécessiteront leurs propres conventions et solveurs.

## 5. Architecture cible

```text
Applications : simulation-cli / sandbox / editor / game
                          │
                     Engine Core
             entités • temps • ressources
                          │
               Physics Orchestrator
       ordonnanceur • échanges • couplages
           ┌──────────────┴──────────────┐
      Modèles physiques             Solveurs numériques
  mécanique • thermique • fluides   intégration • contraintes
           └──────────────┬──────────────┘
                    État du monde
                          │
                Extraction de rendu
                          │
                   Renderer maison
                géométrie • shaders
                          │
                 API GPU bas niveau
```

**La flèche entre état physique et renderer est conceptuellement à sens unique :** le renderer lit les résultats, mais ne commande pas les lois physiques. Les entrées de l'utilisateur passent par l'application et le noyau.

### Technologies envisagées

- **Rust** et **Cargo Workspace** : langage et organisation du dépôt.
- **winit** : fenêtres et événements système, quand une interface sera nécessaire.
- **wgpu** : accès bas niveau portable au GPU ; les pipelines et shaders resteront développés par le projet.
- **Bibliothèques mathématiques Rust** : à sélectionner après comparaison et documenter dans une décision d'architecture.
- **Tests Rust, Clippy, rustfmt, outils de benchmark** : contrôle qualité.

Le projet n'utilisera pas un moteur de jeu existant (Unity, Unreal, Godot, Bevy) pour implémenter ses systèmes fondamentaux. Les dépendances d'infrastructure restent autorisées lorsqu'elles sont justifiées.

## 6. Feuille de route

### Phase 0 — Fondations documentaires et techniques

- Initialiser le dépôt, le Cargo Workspace et l'intégration continue.
- Écrire `AGENTS.md`, `CLAUDE.md` et la documentation de référence dans `.agents/`.
- Fixer les conventions : unités, types numériques, erreurs, interfaces et validations.

**Livrable :** un projet compilable et une chaîne de qualité opérationnelle.

### Phase 1 — Physique sans affichage (MVP)

- Définir le temps simulé et les conditions initiales.
- Implémenter vecteurs, état dynamique, forces et intégration temporelle.
- Simuler une particule en chute libre puis un projectile.
- Comparer les trajectoires aux solutions analytiques et mesurer les erreurs.
- Exporter les états simulés en format exploitable.

**Livrable :** un simulateur CLI reproductible sur des scénarios de référence.

### Phase 2 — Corps rigides et collisions

- Mouvements 3D, orientations, moments d'inertie.
- Collisions simples (sphères, plans, boîtes), puis contraintes.
- Tests de stabilité et bilans physiques appropriés.

### Phase 3 — Rendu 3D maison

- Fenêtre, surface GPU, pipeline minimal, caméra, maillages et shaders.
- Visualisation d'objets issus de la simulation.
- Outils de débogage : forces, vitesses, normales, contacts.

### Phase 4 — Sandbox interactive

- Gestion des scènes, contrôles, sauvegarde, réglage des paramètres physiques.
- Séparation claire entre pas de simulation et fréquence d'affichage.

### Phase 5 — Multiphysique et moteur de jeu

- Matériaux, thermique, fluides et couplages validés progressivement.
- Gameplay, édition, rendu avancé et autres modèles scientifiques.

Ces phases sont des **orientations**, pas des fonctionnalités promises ni un calendrier figé.

## 7. Développement assisté par IA

Claude et d'autres assistants peuvent contribuer à l'architecture, au code, aux tests et à la documentation. Ils doivent suivre les consignes de `AGENTS.md` et `CLAUDE.md`, consulter les documents de `.agents/` pertinents pour la tâche et **ne jamais considérer une compilation réussie comme une preuve de correction scientifique**.

La documentation distingue :

- **Règles** de code et d'architecture ;
- **Connaissances scientifiques** avec formules, hypothèses et références ;
- **Décisions de conception** historisées (ADR) ;
- **État du projet**, historique utile et prochaines étapes ;
- **Validation** : tests analytiques, numériques et benchmarks.

## 8. Définition de « terminé » pour une fonctionnalité physique

Une fonctionnalité n'est considérée comme terminée que si :

1. Son modèle, ses unités et ses hypothèses sont explicités.
2. Son code compile, est formaté et passe les contrôles statiques applicables.
3. Les tests unitaires et au moins un cas physique de référence passent.
4. Les tolérances d'erreur et les limites connues sont documentées.
5. Aucun changement architectural ou de performance majeur n'est laissé sans justification.
6. La documentation et l'historique technique utiles sont mis à jour.

## 9. État actuel

**V0.1 headless implémentée** : une particule sous gravité uniforme ou sans force, à pas fixe, avec export CSV. La V0.2 et la V0.3 sont terminées : forces diverses, trois intégrateurs, plusieurs corps de formes quelconques, chocs, empilements, rotation et frottement. La V0.4 ajoute les référentiels accélérés ou en rotation (`cargo run -p simulation-cli -- carousel`). La V0.5 ajoute les piles hautes (20 cubes), les rotules et charnières (pendule comparé à la référence) et la casse d'un mur aux liaisons. Un premier bac à sable 3D se lance avec `cargo run --release -p sandbox` (clic pour capturer la souris, ZQSD pour se déplacer, clic droit pour poser puis choisir la fixation, clic gauche pour retirer, molette pour régler, `Tab` maintenu pour choisir le réglage, `X` pour voir les efforts, `I` pour une photo à la lumière calculée, `H` pour toute l'aide). Les pièces fixées entre elles peuvent casser. Les autres modules décrits ci-dessus restent une cible. Le détail est dans [l'état actuel](.agents/project/current-state.md).

```sh
cargo test --workspace
cargo run -p simulation-cli -- free-fall --out output/free-fall.csv
cargo run -p simulation-cli -- --help
```

Pour l'organisation du dépôt, l'arborescence cible et les règles destinées aux agents de développement, voir **[`AGENTS.md`](AGENTS.md)**.
