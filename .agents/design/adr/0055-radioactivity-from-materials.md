# ADR 0055 — Radioactivité portée par les matières

Date : 30 décembre 2026. Statut : accepté (demande du responsable), implémenté.

## Problème

Le responsable a demandé la radioactivité.

## Options

1. Une scène autonome avec ses sources dessinées, comme `gravitation`.
2. La radioactivité comme propriété des matières : toute pièce posée d'uranium, de radium, etc. irradie et chauffe, et les autres pièces font écran.

## Décision

Option 2, dans le même esprit que les métaux alcalins et les circuits : le comportement vient de la matière, sans pièce spéciale. La physique est dans `physics-radioactivity`, sans dépendance au moteur. Trois matières isotopiques sont ajoutées (`COBALT 60`, `CESIUM 137`, `STRONTIUM 90`). La scène `radioactivite` montre les écrans.

Dose en faisceau étroit : les facteurs d'accumulation (ANSI/ANS-6.4.3) n'ont pas été consultés, et aucun n'est codé de mémoire. Un calcul de transport par tirage au hasard les donnerait ; il n'est pas fait. **Dépassé** par l'[ADR 0057](0057-neutron-flux-fission-plasmas.md) : ce tirage existe maintenant.

## Conséquences

Voir les limites de la [fiche](../../knowledge/physics/nuclear/radioactivity.md). Des cubes de matières très actives de la taille d'une pièce posée dégagent des mégawatts : c'est la physique, pas un réglage.
