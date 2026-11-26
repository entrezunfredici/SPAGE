# Règles de performance

- Mesurer un cas représentatif avant de modifier les structures de données, les allocations ou le parallélisme. Séparer, lorsque le cas le permet, le coût du solveur de la préparation et des entrées-sorties.
- Comparer à travail identique. Consigner le scénario, le nombre d'objets et de pas, la commande, le profil de compilation, la révision, le matériel et la dispersion des mesures.
- Vérifier après optimisation les cas physiques concernés et signaler toute variation d'arrondi, de mémoire ou de reproductibilité qui affecte les critères du projet.
- Versionner un benchmark dès qu'un objectif de mesure concret le justifie. Les tests d'exactitude restent dans leurs crates.

La V0.1 priorise la trajectoire correcte et vérifiable. Aucun seuil de débit ni résultat de benchmark n'est défini à ce stade.
