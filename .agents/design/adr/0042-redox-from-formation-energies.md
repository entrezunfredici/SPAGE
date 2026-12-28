# ADR 0042 — Oxydoréduction déduite des énergies de formation

- **Statut** — acceptée : le responsable a demandé l'oxydoréduction, puis le lithium et le sodium dans l'eau
- **Date** — 28 décembre 2026

## Contexte

`physics-chemistry` ([ADR 0038](0038-fire-explosions-and-chemistry.md)) ne connaissait que des gaz neutres faits de C, H, O et N : ni ion, ni métal, ni électron.

## Options examinées

**Données**

- **Table de potentiels standard** — directe, mais ne donne pas la chaleur, et rien ne garantit l'accord avec les autres données.
- **Enthalpie et enthalpie libre de formation** — potentiels, chaleurs et effet de la température sortent des mêmes nombres.

**Sodium dans l'eau**

- **Calculer l'emballement** — la thèse de référence y consacre un solveur complet et conclut que le mécanisme réel est plus complexe.
- **Vitesse mesurée, explosion d'après les essais** — simple, et fidèle dans le domaine mesuré.

## Décision

1. `Compound` (métaux, ions, eau) à côté de `Species` (gaz à température variable) : leurs données n'ont pas la même forme.
2. `Couple` équilibre la demi-réaction ; `Redox` combine deux couples.
3. `Cell` sert de pile, d'accumulateur et d'électrolyseur : seul le circuit change.
4. `MetalInWater` suit une loi mesurée ; `explosion_delay` rend le délai observé, sans le présenter comme un calcul.
5. Scènes `pile` et `sodium` dans le bac à sable, sans lien avec les corps du moteur.

Détails : [fiche](../../knowledge/physics/chemistry/redox.md).

## Conséquences

- Ajouter un métal demande deux nombres de la table NBS.
- La corrosion des pièces peut s'appuyer sur ces couples ; il manque la vitesse et l'apport d'oxygène.
- L'explosion du sodium est dessinée : elle ne pousse pas les pièces.
