# ADR 0022 — Orchestrateur multiphysique

- **Statut** — brouillon, non décidé
- **Date** — 14 décembre 2026

## Contexte

Proposition : ajouter dans le cœur un orchestrateur multiphysique qui fournirait :

- une horloge commune ;
- l'échange de forces, d'énergie et de matière ;
- les dépendances entre solveurs ;
- la convergence du système couplé ;
- l'annulation d'un pas en cas d'erreur.

État du dépôt :

- `physics-coupling` existe déjà ([architecture](../architecture.md), `AGENTS.md` § 3). `Coupling::advance` orchestre un seul couple, `Simulation` ↔ `Solid` : lecture des corps, avance du solide avec point fixe d'Anderson, impulsion rendue aux corps, avance de la simulation.
- Le seul autre couplage est thermique → mécanique, à sens unique et appelé à la main (`set_temperatures`).
- Aucun solveur ne gère encore de matière ni d'énergie échangée. Fluides, électromagnétisme et chimie n'existent pas.
- Un pas de `Solid::step` qui échoue est « sans effet ». `Simulation` n'a pas de contrat de retour en arrière.
- La feuille de route place le couplage multiphysique à l'horizon long : « échange entre deux solveurs déjà validés ».

## Options examinées

- **A. Orchestrateur dans `engine-core`** — rejeté. Le cœur est la couche basse : il ne doit pas connaître les solveurs qui en dépendent. Un trait de solveur dans le cœur obligerait les crates de physique à s'y conformer avant que leurs besoins soient connus (règle 5 d'`AGENTS.md`).
- **B. Orchestrateur générique maintenant, dans `physics-coupling`** — rejeté pour l'instant. Écrit à partir d'un seul cas (rigide ↔ déformable), il serait faux pour le suivant. Les réglages de convergence actuels sont propres à ce cas : départ à chaud pendant `WARM_PASSES` passes, critère en vitesse à `1e-6` relatif, plafond de raideur `0,25 m / h²`.
- **C. Statu quo, couplages écrits à la main, extraction à la demande** — retenu.

## Décision proposée

1. Pas d'orchestrateur dans `engine-core`, ni maintenant ni plus tard. S'il existe, il vit dans `physics-coupling` (ou une crate au-dessus), qui dépend des solveurs et non l'inverse.
2. Pas d'abstraction générique tant qu'il n'existe pas **deux couplages réels validés**, par exemple :
   - thermique ↔ mécanique dans les deux sens (chaleur de déformation et de frottement, propriétés dépendant de la température au cours d'une dynamique) ;
   - fluide ↔ corps rigide (F3 de la feuille de route).
3. À ce moment, extraire de `physics-coupling` ce qui est commun aux deux, avec un nouvel ADR. Ce brouillon sert alors de liste de besoins. Chaque point sera tranché sur les cas réels :

| Besoin | Ce qui existe | Ce qu'il faut savoir avant de généraliser |
| --- | --- | --- |
| Horloge commune | Un pas `h` imposé à `Simulation` et `Solid` | Sous-pas par solveur ? Rapport de pas entre solveurs (thermique lent, contact rapide) ? |
| Échange de forces | Impulsion par corps inscrit | Forme de l'échange : impulsion, force, flux ? Qui l'intègre ? |
| Échange d'énergie | Aucun (thermique à sens unique) | Bilan global vérifiable : l'énergie sortie d'un solveur égale l'énergie entrée dans l'autre |
| Échange de matière | Aucun | Dépend des fluides et de la chimie ; ne pas spécifier avant |
| Dépendances | Ordre fixe écrit dans `advance` | Graphe statique ou ordre fixé par l'appelant ? Un ordre fixe suffit-il ? |
| Convergence | Point fixe d'Anderson, critère propre au cas | Critère commun ou par couplage ? Nombre de passes maximal ? Que faire en cas de non-convergence ? |
| Annulation d'un pas | `Solid::step` échoue sans effet ; rien pour `Simulation` | Voir ci-dessous |

## Travail préparatoire (utile sans l'orchestrateur)

- **Instantané et restauration d'état** pour `Solid` et `Simulation`, avec test : restaurer puis rejouer le pas redonne le même état au bit près. C'est le prérequis de l'annulation d'un pas ; il sert aussi aux essais de pas rejetés par le point fixe. À mesurer : coût de la copie pour les gros maillages (24 576 tétraèdres) et les grandes scènes.
- Rendre explicite, dans la documentation de chaque solveur, ce qui est modifié par un pas qui échoue.

## Conséquences

- Aucun code ajouté par cet ADR. Le seul coût est la limite connue : chaque nouveau couplage est écrit à la main, avec son propre point fixe.
- Risque accepté : une extraction tardive peut obliger à réécrire `Coupling`. Il est jugé plus faible que celui d'une abstraction prématurée.

## Sources

Aucune lue pour ce brouillon. À consulter avant la décision, pour les schémas de couplage (explicite, implicite par point fixe ou Newton, sous-cyclage) : Felippa, Park et Farhat, *Partitioned analysis of coupled mechanical systems* (2001) ; Farhat et Lesoinne (2000) sur les schémas décalés. Cités de mémoire, non vérifiés.
