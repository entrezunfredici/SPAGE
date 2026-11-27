# Architecture actuelle

Un scénario avance à pas fixe et produit une série d'états exportables.

| Élément | Responsabilité |
| --- | --- |
| `crates/engine-core` | Moteur central : grandeurs partagées, particule, contrat `ForceModel`, intégrateur, temps, propriété de l'état et validation du pas |
| `crates/physics-dynamics` | Lois de translation (gravité uniforme, ressort linéaire, traînées, poussée, flottaison, masse ajoutée) et leurs grandeurs propres |
| `apps/simulation-cli` | Choix du scénario, paramètres, déclenchement des pas et export |

Les dépendances vont de `simulation-cli` vers `physics-dynamics` et `engine-core`, et de `physics-dynamics` vers `engine-core`. Les principes sont fixés par l'[ADR 0006](adr/0006-central-engine.md).

Le **noyau** désigne la partie qui possède l'état courant, compte le temps et valide les pas : `Simulation`, dans `engine-core`.

À chaque pas, le noyau vérifie que chaque modèle est dans son domaine de validité ([ADR 0009](adr/0009-drag-and-validity.md)), additionne leurs forces et leurs masses ajoutées ([ADR 0010](adr/0010-added-mass.md)), puis l'intégrateur choisi avance la particule, Euler semi-implicite par défaut ([ADR 0012](adr/0012-integrators.md)). Les vecteurs viennent de `glam` ([ADR 0004](adr/0004-math-library.md)). L'export est un CSV avec les unités dans l'en-tête.

Limites : une seule particule et un pas fixe.

Voir la [boucle de simulation](simulation-loop.md), les [frontières des couches](../rules/architecture.md) et la [décision headless](adr/0002-headless-first.md).
