# Règles de performance

- Mesurer un cas représentatif avant de modifier les structures de données, les allocations ou le parallélisme. Séparer, lorsque le cas le permet, le coût du solveur de la préparation et des entrées-sorties.
- Comparer à travail identique. Consigner le scénario, le nombre d'objets et de pas, la commande, le profil de compilation, la révision, le matériel et la dispersion des mesures.
- Vérifier après optimisation les cas physiques concernés et signaler toute variation d'arrondi, de mémoire ou de reproductibilité qui affecte les critères du projet.
- Versionner un benchmark dès qu'un objectif de mesure concret le justifie. Les tests d'exactitude restent dans leurs crates.

## Tout nouveau système physique du jeu

Ces règles valent pour ce qui tourne en temps réel. Un calcul réservé au mode laboratoire en est dispensé, à condition que sa fiche le dise.

1. **Budget.** Fixer avant l'implémentation un temps de calcul maximal par pas et la charge pour laquelle il vaut, puis les écrire dans la fiche. À 120 Hz, un pas dispose de `8,33 ms` pour **tous** les systèmes ensemble.
2. **Repos et distance.** Un système au repos ou loin du joueur ne coûte presque rien. Le mesurer.
3. **Version simplifiée.** Prévoir ce qui remplace le modèle quand le budget est dépassé ou au loin, avec son domaine de validité et l'écart au modèle complet ([ADR 0007](../design/adr/0007-reference-frames-and-simulation-modes.md), [ADR 0024](../design/adr/0024-simulmax-and-optimix-as-settings.md)). Ne la coder que lorsqu'une mesure ou le jalon en cours la demande.
4. **Scène de charge.** Ajouter une scène représentative à `game_load` (`apps/sandbox/src/scene/load.rs`) quand le système arrive dans le bac à sable. S'il y a des chocs, jouer au moins cinq départs légèrement décalés et retenir le pire moment, pas seulement la moyenne.
5. **Avant et après.** Comparer en alternant les deux exécutables sur la même machine. Vérifier aussi l'énergie et le recouvrement : un gain de vitesse qui les dégrade au-delà des tolérances est refusé.

Commande : `cargo test --release -p sandbox game_load -- --ignored --nocapture`.

L'objectif du jeu est au moins 90 % de la vitesse réelle au pire quart de seconde. `game_load` l'affiche sans échouer quand il est manqué ; les résultats mesurés sont dans l'[état actuel](../project/current-state.md). La trajectoire correcte et vérifiable reste prioritaire sur la vitesse.
