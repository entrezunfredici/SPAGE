# ADR 0009 — Choix de la loi de traînée et domaines de validité

- **Statut** — accepté
- **Date** — 27 novembre 2026

## Contexte

Une loi quadratique à coefficient constant est mal adaptée aux petits objets et aux faibles vitesses. La bonne loi dépend du nombre de Reynolds.

## Options examinées

- **Une seule loi quadratique** — simple, fausse en régime visqueux.
- **Basculer entre loi linéaire et quadratique à un seuil** — la force saute au seuil et le régime intermédiaire reste mal décrit.
- **Corrélation `C_D(Re)`** — continue sur tous les régimes, comme dans la pratique d'ingénierie, mais empirique et limitée à une forme.

## Décision

1. Pour une sphère lisse, utiliser la corrélation de Clift et Gauvin (`SphereDrag`). Voir la [fiche](../../knowledge/physics/mechanics/drag.md).
2. Garder `QuadraticDrag` pour les objets dont le coefficient est connu.
3. Un modèle peut déclarer sa limite par `ForceModel::check_validity`. Le noyau la contrôle avant chaque pas et renvoie une erreur sans modifier l'état.

## Conséquences

Chaque nouveau modèle doit déclarer ses limites quand il en a. Le contrôle porte sur l'état de départ du pas : le dernier état d'une série peut dépasser la limite sans avoir été signalé. La stabilité numérique n'est pas contrôlée. Le diamètre appartient pour l'instant au modèle de force ; il devra devenir une propriété de l'objet quand il y aura plusieurs corps (V0.3).
