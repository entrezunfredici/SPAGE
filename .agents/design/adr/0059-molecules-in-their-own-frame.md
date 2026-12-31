# ADR 0059 — Atomes et molécules dans leur propre référentiel

Date : 31 décembre 2026. Statut : accepté (demande du responsable), implémenté.

## Problème

Le responsable a demandé de pouvoir créer des molécules (physique atomique), calculées **seulement dans le référentiel atomique et moléculaire**. L'[ADR 0007](0007-reference-frames-and-simulation-modes.md) rappelle que ce niveau n'est pas envisageable à l'échelle d'une construction.

## Options

1. Brancher les atomes sur `Simulation`, comme des corps de plus.
2. Une crate autonome, avec son état dans le repère de la molécule, et une scène.

Pour les forces : un potentiel par molécule préparée à la main ; un champ de forces universel (UFF) ; la mécanique quantique.

## Décision

Option 2, comme la gravitation et la relativité ([ADR 0053](0053-gravitation-and-relativity.md)) : `physics-molecular`, origine au centre de masse, sans couplage. Champ de forces **UFF**, qui construit ses paramètres à partir des seuls éléments : une molécule quelconque se calcule sans réglage. La mécanique quantique n'est pas faite : des électrons, seuls le nombre et les sous-couches servent.

## Suite, le même jour : créer des matières

Le responsable a demandé de corriger les limites, sauf les 60 atomes, et a fixé le but : **ce mode sert à créer de nouveaux matériaux**, avec une stabilité calculée et un comportement défini.

Décidé : la molécule reste calculée dans son repère ; seule sa **fiche** (`analyse`, `matter`) passe dans le monde. Un solide devient une `Material` inscrite à l'exécution (`Material::register`), sans nouvelle famille : les lois existantes (rupture, courant, rayonnement, feu) s'appliquent d'elles-mêmes. Les propriétés sont recalculées à la lecture, seule la molécule est enregistrée.

## Suite : la matière créée dans le monde

Une matière créée reprend aussi ce que la chaleur lui fait, par les mécanismes existants et sans nouveau solveur :

- **fusion** (incombustible) : la surface qui atteint la fusion part, avec la chaleur latente, par la loi de la pyrolyse ; le métal fondu disparaît, il ne coule pas ;
- **combustible** : il s'allume dès la première des deux températures, fusion ou rupture de liaison, comme une bougie ;
- **explosif** : la pièce entière détone à la température de rupture, et le souffle est celui d'un gaz à 100 bar portant l'énergie de décomposition ;
- **liquide** : il passe dans la lance, avec sa masse volumique et la viscosité de l'eau. Il porte et pousse les pièces mais ne les mouille pas, n'entre pas dans les bassins et ne se mélange pas à l'eau. Il n'est pas gardé sur disque.

Restent hors du monde : les gaz, la solubilité, l'inflammation d'un liquide versé, la détonation par choc.

## Conséquences

- Les réactions existent mais restent grossières ; la chimie des quantités de matière reste dans `physics-chemistry`, sans lien avec cette crate.
- Les propriétés des corps sont des **estimations** (Joback, Kapustinskii, moyennes), signalées comme telles à l'écran.
- La mécanique quantique n'est toujours pas faite : ce serait un solveur à part.
- Un liquide ou un gaz créé ne se verse pas encore dans le monde.
- Toutes les paires d'atomes sont calculées : 60 atomes au plus.
- Détails et limites : [fiche](../../knowledge/physics/molecular/molecules.md).
