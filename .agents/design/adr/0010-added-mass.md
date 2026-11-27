# ADR 0010 — Un modèle peut ajouter de l'inertie

- **Statut** — accepté
- **Date** — 27 novembre 2026

## Contexte

Accélérer un corps dans un fluide accélère aussi du fluide. Cet effet n'est pas une force calculable à partir de la position et de la vitesse : il dépend de l'accélération recherchée.

## Options examinées

- **Traiter la masse ajoutée comme une force** avec l'accélération du pas précédent — instable pour les corps légers.
- **Augmenter la masse de la particule** — fausserait le poids.
- **Déclarer une inertie supplémentaire** dans le contrat des modèles.

## Décision

`ForceModel::added_mass` (nulle par défaut) déclare une inertie. Le noyau calcule `a = ΣF / (m + Σ m_a)` et compte `m_a` dans l'énergie cinétique.

## Conséquences

La masse ajoutée est un scalaire : elle convient à la sphère. Une forme quelconque demande un tenseur, et couple translation et rotation ; ce contrat devra évoluer avec les formes et les corps rigides. Le nom `ForceModel` devient étroit pour un modèle sans force.
