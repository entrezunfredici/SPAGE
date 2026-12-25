# ADR 0027 — La lumière par l'optique géométrique

- **Statut** — acceptée (validée par le responsable le 24 décembre 2026, avec le mode photo comme étape suivante)
- **Date** — 24 décembre 2026

## Contexte

Après les ondes ([ADR 0025](0025-scalar-waves.md)), le responsable demande la lumière : émission, propagation, réflexion, réfraction. Il envisage qu'elle remplace un jour le rendu actuel. L'[ADR 0005](0005-rendering-and-light.md) prévoit un solveur de lumière physique, indépendant du renderer, et un « path tracing » de qualité à côté de la rastérisation.

## Options examinées

- **Réutiliser le solveur d'ondes** — exact, mais il faudrait plusieurs nœuds par `0,5 µm` : impossible à l'échelle d'un objet.
- **Radiosité** — bien pour les surfaces mates, pas pour le verre et les miroirs.
- **Suivi de rayons Monte-Carlo** — toutes les surfaces, énergie conservée, erreur statistique connue ; bruité.

## Décision

1. Une crate headless `physics-optics`, qui dépend seulement d'`engine-core`. Aucun GPU, aucune caméra, aucune image dans la crate ; l'image de contrôle est un exemple.
2. **Un seul parcours de la lumière, utilisé dans les deux sens** : vers les corps (`illuminate`) et vers l'observateur (`radiance`). Un rendu et un échauffement ne peuvent donc pas se contredire.
3. Les propriétés optiques sont physiques (indice, extinction, absorption, part réfléchie, selon `λ`), distinctes des couleurs de présentation du bac à sable.

## Remplacer le rendu actuel ?

Mesure (processeur, 16 fils, 6 corps, 640 × 400, trois couleurs) : 0,03 s pour 1 parcours par pixel, 0,51 s pour 16, 3,35 s pour 100, avec un bruit encore visible à 100 (une mesure chacun). Le processeur peut donc suivre en temps réel une petite image très bruitée, pas une image propre ; et le coût croît avec le nombre de corps.

Étapes ; le remplacement du rendu reste à décider :

1. **Mode photo** dans le bac à sable (fait le 24 décembre 2026) : la scène figée se précise image après image, calculée sur le processeur. Le rendu actuel reste pour jouer. Un soleil provisoire, commun aux deux affichages, tient lieu d'astre jusqu'aux planètes (`apps/sandbox/src/sun.rs`, demande du responsable).
2. Structure d'accélération et visée directe des lampes (faite pour le soleil seulement), à mesurer.
3. **Portage du parcours sur la carte graphique** (`wgpu`), validé contre `physics-optics` : fait pour la photo le 24 décembre 2026 (`apps/sandbox/src/tracer.wgsl`), sans structure d'accélération. Mesuré, 960 × 540, 12 corps, carte AMD Radeon intégrée : 7 ms par passe, contre 65 ms sur le processeur. 
4. **Lumière en direct avec débruitage** (faite le 25 décembre 2026, demande du responsable) : affichage en option dans le bac à sable, à côté de l'actuel. Sur la même carte, en 960 × 540 : 21 ms par image pour 12 corps, 38 pour 48, 97 pour 192. La taille de l'image calculée s'adapte pour rester vers 20 ms. Le responsable compare en jouant avant de décider du remplacement ; une structure d'accélération serait nécessaire pour les scènes de plus de 50 corps environ.

## Conséquences

- La géométrie des rayons vit dans `physics-optics`. Elle sera extraite quand un second usage existera (ADR 0005).
- `apps/sandbox/src/ray.rs` garde son propre lancer de rayon pour la souris.
