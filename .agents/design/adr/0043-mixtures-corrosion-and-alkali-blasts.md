# ADR 0043 — Mélanges, corrosion, batteries et explosions des métaux alcalins

- **Statut** — acceptée : le responsable a demandé les explosions du sodium et du lithium, au contact de l'eau ou de l'humidité, puis « tout ce qu'il manque »
- **Date** — 28 décembre 2026

## Contexte

Après l'[ADR 0042](0042-redox-from-formation-energies.md), l'explosion du sodium n'était qu'un dessin, aucune pièce ne rouillait, et ni batterie, ni acide, ni précipité n'étaient calculés.

## Options examinées

**Explosions**

- **Calculer l'emballement** — écarté comme dans l'ADR 0042.
- **Délai mesuré, puis souffle calculé** — l'énergie vient d'un rendement mesuré ; l'onde de choc est celle des autres explosions.

**Mélanges**

- **Une formule par réaction** — simple, mais faux dès que deux réactions se gênent.
- **Équilibre général** — un seul calcul pour tous les mélanges connus.

**Rouille**

- **Diffusion de l'oxygène dans la rouille** — pas de données pour la caler.
- **Loi des normes ISO** — mesurée, par type d'atmosphère.

## Décision

1. Rendement de 8 % : le plus grand mesuré, comme le nuage d'essence, qui est aussi un majorant.
2. Souffle de ces explosions sur des mailles de 12,5 cm : à 25 cm, une boîte de 20 cm n'est pas poussée correctement.
3. `Change` décrit toute réaction équilibrée ; `Redox` s'en sert. `Solution` cherche l'équilibre.
4. `Couple::with_ion` suffit aux batteries : `Cell` ne change pas.
5. `scene/attack.rs` suit les pièces attaquées, comme le feu suit celles qui brûlent.

Détails : fiches [oxydoréduction](../../knowledge/physics/chemistry/redox.md), [mélanges](../../knowledge/physics/chemistry/mixtures.md) et [corrosion](../../knowledge/physics/chemistry/corrosion.md).

## Conséquences

- Une réaction inconnue de la liste n'a pas lieu : il faut ajouter ses composés.
- Un gros bloc de sodium explose en plusieurs fois, et la scène s'arrête une fraction de seconde à chaque souffle.

## Complément du 28 décembre 2026

Le responsable a rappelé qu'un métal ne prend en général pas feu, et demandé le reste de ce qui manquait.

- **Quels métaux brûlent** : un bilan de chaleur décide, plutôt qu'une liste. Lithium, sodium et magnésium passent ; fer, cuivre, zinc et aluminium non.
- **Vitesses** : `Dissolving` pour les solides en poudre seulement ; les réactions entre corps dissous restent immédiates.
- **Corrosion dans l'eau** : table de l'EN 1993-5, pour l'acier.
- **Batteries** : échauffement, et usure publiée pour le lithium-fer-phosphate.
- **Souffle** : maillages plus fins essayés, sans convergence régulière ; le maillage de 12,5 cm est gardé.

## Second complément du 28 décembre 2026

Le responsable a demandé de lever les limites listées. La conséquence « une réaction inconnue de la liste n'a pas lieu » est remplacée.

- **Réactions déduites** : le solveur les tire d'une table de 153 composés, par bilan des atomes et des charges, au lieu d'une liste écrite à la main. Il faut toujours ajouter un composé absent, mais plus ses réactions.
- **Métaux dans l'eau** : seuils de pH choisis, car l'équilibre seul dissout le fer dans l'eau pure.
- **Emballement des batteries** : modèle publié à quatre décompositions, plutôt qu'une température de déclenchement fixée.
- **Poudres et eau sur le magnésium** : bilans de chaleur, comme pour les blocs.
