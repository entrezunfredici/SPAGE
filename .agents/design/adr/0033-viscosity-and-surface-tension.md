# ADR 0033 — Viscosité et tension de surface des liquides

- **Statut** — acceptée : demandées par le responsable pour compléter les liquides
- **Date** — 26 décembre 2026

## Contexte

`FreeSurfaceFlow` ignorait la viscosité et la tension de surface : ni miel, ni lave, ni goutte. La fusion, prévue avec les états de la matière, demande un liquide visqueux.

## Options examinées

- **Viscosité explicite** — simple, mais le pas s'effondre pour un liquide épais.
- **Viscosité implicite, composante par composante** — rapide, mais elle freine à tort une masse qui tourne.
- **Viscosité implicite écrite comme un minimum** (Batty et Bridson, 2008) — la surface sans frottement et la rotation libre en découlent ; matrice symétrique, mais les composantes sont liées.
- **Viscosité et pression résolues ensemble** — plus exact pour les liquides très épais, système plus lourd et non défini positif. Non retenu.
- **Tension comme force étalée sur quelques mailles** — demande une phase d'air ou un lissage.
- **Tension comme pression imposée à la surface** — s'ajoute à la condition déjà en place.

## Décision

1. Viscosité : formulation de Batty et Bridson, après l'étape sans viscosité, puis seconde projection. La pression due au frottement est gardée d'un pas à l'autre : un écoulement établi ne dépend pas du pas.
2. Tension : pression `σ κ` à la surface, courbure par hauteurs de colonnes, paraboloïde ajusté en repli.
3. Deux réglages, désactivés par défaut : `with_viscosity` et `with_surface_tension`. `with_viscosity` **remplace** `with_drag` : l'un calcule le frottement, l'autre l'estime. Pour de l'eau à l'échelle du mètre, garder `with_drag` : la couche freinée est plus fine que les mailles.
4. En direct, `Floating::with_stride` n'avance le liquide qu'un pas sur plusieurs. Un par défaut.

## Conséquences

- La lave et la fusion ont leur mouvement ; il leur manque la chaleur et une viscosité qui en dépend (uniforme ici).
- Précision d'ordre 1 en temps pour le frottement.
- L'adhérence au fond n'explique que peu l'avance du front dans la colonne carrée de Martin et Moyce ([mesures](../../validation/reference-cases.md)).
