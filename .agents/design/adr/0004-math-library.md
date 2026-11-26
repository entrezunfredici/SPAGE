# ADR 0004 — Bibliothèque vectorielle

- **Statut** — accepté avec le premier code
- **Date** — 26 novembre 2026

## Contexte

La physique a besoin de vecteurs 3D en `f64`, puis de matrices et de quaternions pour les corps rigides. Le projet développe ses solveurs et son rendu ; les bibliothèques d'infrastructure restent autorisées lorsqu'elles sont justifiées.

## Options examinées

- **`glam`** — petite, types concrets (`DVec3`, `DQuat`, `DMat3`), adaptée au graphisme et à la simulation temps réel. Peu d'algèbre linéaire générale.
- **`nalgebra`** — algèbre linéaire générale et grandes dimensions, utile pour de futurs solveurs ; API plus générique et compilation plus lourde.
- **Types maison** — contrôle total, mais du code à écrire et à tester sans lien avec la physique.

## Décision

Utiliser `glam` avec ses types `f64`. Réévaluer si un solveur demande des systèmes linéaires de grande taille (contraintes, déformations, fluides). Version retenue : 0.34.3, licence MIT ou Apache-2.0, avec les seules fonctionnalités `std` et `f64`.
