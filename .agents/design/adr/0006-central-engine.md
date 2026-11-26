# ADR 0006 — Moteur central, grandeurs typées, traits et composition

- **Statut** — accepté
- **Date** — 26 novembre 2026
- **Remplace** — la partie de l'[ADR 0003](0003-start-with-two-crates.md) qui reportait la création de `engine-core`

## Contexte

Plusieurs lois physiques devront agir ensemble sur les mêmes objets, et de nouveaux domaines devront apporter leurs lois et leurs grandeurs sans modifier le code des autres. La V0.1 ne connaissait qu'un vecteur de gravité.

## Options examinées

- **Surcharge et héritage** — Rust n'a ni héritage de structures ni surcharge de fonctions, et une loi qui en remplace une autre ne permet pas de les cumuler.
- **`enum` des forces** — simple, mais chaque nouvelle loi modifie le noyau.
- **Traits et composition** — chaque domaine implémente un contrat ; les effets s'additionnent.
- **Grandeurs** — types maison, dimensions SI calculées par le compilateur, ou bibliothèque `uom`.

## Décision

1. **Moteur central** `engine-core` : grandeurs partagées, particule, contrats, intégrateur, temps et état.
2. **Domaines** (`physics-*`) : leurs lois et leurs grandeurs propres. Ils dépendent du moteur central, pas les uns des autres.
3. **Traits** pour les lois (`ForceModel`), avec des comportements par défaut redéfinissables. Les forces actives s'additionnent.
4. **Composition** pour les objets : un objet possède des propriétés, sans hiérarchie de types. Une propriété est ajoutée quand un modèle l'utilise.
5. **Grandeurs en types maison**, déclarées dans le code. Une grandeur utilisée par plusieurs domaines va dans le moteur central. Seules les opérations écrites existent.

## Conséquences

Les erreurs d'unités entre grandeurs distinctes sont refusées à la compilation. Chaque opération permise s'écrit à la main ; réévaluer (macro, dimensions calculées) si les répétitions deviennent lourdes. Les champs des grandeurs sont publics : leur contenu reste modifiable sans contrôle, la validation se fait dans les constructeurs de la particule, des modèles et de la simulation. Les forces passent par un appel dynamique ; mesurer avant d'optimiser.

## Questions ouvertes

- Représentation de plusieurs corps, à décider avant la V0.3.
- Référentiels et modes de simulation : principe décidé dans l'[ADR 0007](0007-reference-frames-and-simulation-modes.md).
