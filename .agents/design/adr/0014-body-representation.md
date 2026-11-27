# ADR 0014 — Représentation des corps et du monde

- **Statut** — accepté, remplacé en partie par l'[ADR 0015](0015-ecs-and-open-shapes.md)
- **Date** — 27 novembre 2026

## Contexte

La V0.2 simule une seule particule, et chaque modèle de force reçoit ses propres dimensions. La V0.3 demande plusieurs corps qui se touchent. La suite demande des référentiels, des niveaux de détail ([ADR 0007](0007-reference-frames-and-simulation-modes.md)) et une matière transformable ([ADR 0013](0013-transformable-matter.md)).

## Options examinées

- **Liste de corps avec identifiants stables** — simple ; suffisante tant que les corps se ressemblent.
- **ECS complet** — très souple, mais une complexité sans besoin vérifié aujourd'hui.
- **Objets polymorphes** (un type par sorte de corps) — mal adaptés en Rust et aux changements d'état.

## Proposition

```text
World
├── corps : liste ordonnée, identifiants stables jamais réutilisés
├── champs : lois qui agissent sur chaque corps (gravité, fluide)
└── temps, intégrateur

Body
├── mouvement : Dynamic { position, vitesse, masse } ou Static { position }
├── forme     : enum Shape { Sphere { rayon }, Plane { normale } }
├── matériau  : restitution (rebond), puis autres propriétés au besoin
└── référentiel : un seul, « monde », en V0.3
```

1. **La forme appartient au corps.** Traînée, poussée et masse ajoutée la lisent au lieu de recevoir leur propre diamètre.
2. **Liste fermée de formes.** Le compilateur signale les paires de contact non traitées.
3. **Corps statiques** pour le sol et les murs fixes : pas de masse infinie.
4. **Compatibilité des modèles** : un modèle déclare les formes qu'il accepte ; une association impossible est refusée à la construction.
5. **Ordre de calcul fixe** (ordre des identifiants), pour des résultats reproductibles à programme et machine identiques.
6. **Ajout et retrait de corps** possibles entre deux pas, pour la future rupture ; la conservation de la masse est vérifiée par l'opération qui les demande.
7. **Un pas est tout ou rien** pour le monde entier : une erreur laisse tous les corps inchangés.

## Non inclus en V0.3

Orientation et rotation (V0.4), liaisons (V0.5), plusieurs référentiels, niveaux de détail et matière interne. La structure laisse la place de les ajouter, sans les coder d'avance.

## Conséquences

`Particle` et l'interface de `ForceModel` changeront ; les cas de référence de la V0.2 devront rester identiques. Les forces entre paires de corps (contacts, puis gravitation mutuelle) demandent un second contrat, à définir avec les contacts. Verlet évalue des états intermédiaires de tous les corps à la fois.

## À valider

- Cette structure, en particulier la liste fermée de formes et les corps statiques.
- Le modèle de contact fera l'objet d'une étude de sources et d'un ADR séparé.
