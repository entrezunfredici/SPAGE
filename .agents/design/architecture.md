# Architecture de la V0.1

Le premier chemin d'exécution part d'un scénario de translation newtonienne, avance à pas fixe et produit une série d'états exportables. Les responsabilités ci-dessous indiquent les frontières à préserver pendant l'implémentation.

| Élément | Responsabilité |
| --- | --- |
| `crates/physics-dynamics` | État d'une particule, forces ou accélérations, intégrateur, temps simulé, propriété de l'état courant et validation du pas |
| `apps/simulation-cli` | Choix du scénario, paramètres, déclenchement des pas et export |

La dépendance va de `simulation-cli` vers `physics-dynamics`. Les crates `foundation` et `engine-core` seront extraites quand un usage le demandera, selon l'[ADR 0003](adr/0003-start-with-two-crates.md).

Dans les autres documents, le **noyau** désigne la partie qui possède l'état courant, compte le temps et valide les pas. En V0.1, c'est un module de `physics-dynamics`.

L'état minimal contient la position, la vitesse et la masse d'une particule. Le scénario définit les conditions initiales et le champ appliqué. Le noyau avance vers l'état suivant avec une méthode concrète. Le CLI lit les états et gère l'entrée-sortie.

Les principaux points d'entrée publics sont `Particle`, `Simulation` et `semi_implicit_euler`. Les vecteurs viennent de `glam` ([ADR 0004](adr/0004-math-library.md)). La méthode est Euler semi-implicite et l'export un CSV avec les unités dans l'en-tête.

Voir la [boucle de simulation](simulation-loop.md), les [frontières des couches](../rules/architecture.md) et la [décision headless](adr/0002-headless-first.md).
