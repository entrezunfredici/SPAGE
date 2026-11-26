# ADR 0002 — Valider la physique en headless

- **Statut** — accepté, d'après la priorité définie dans le README
- **Date de formalisation** — 26 novembre 2026

## Contexte

Les premiers modèles doivent être contrôlables sur leurs états numériques. Une application graphique initiale fournirait un retour visuel rapide et ajouterait la gestion de la fenêtre, du GPU et de la fréquence d'affichage au premier jalon.

## Options examinées

Une première démo graphique facilite l'inspection visuelle des trajectoires. Un CLI headless permet d'exécuter et d'automatiser les mêmes cas de référence sur des environnements sans affichage.

## Décision et conséquences

Livrer d'abord un moteur physique headless, avec un CLI et des comparaisons analytiques. Les crates de simulation et de physique restent indépendantes du rendu. Plus tard, le rendu lira des instantanés et l'application transmettra les commandes au noyau.

Le retour initial passe par les résultats exportés et les tests. L'inspection visuelle interactive arrive avec le jalon de rendu.

Voir la [feuille de route](../../project/roadmap.md) et les [cas de référence](../../validation/reference-cases.md).
