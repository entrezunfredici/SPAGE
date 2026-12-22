# SPAGE — Audit technique et recommandations

**Date :** 22 décembre 2026  
**Dépôt :** [entrezunfredici/SPAGE](https://github.com/entrezunfredici/SPAGE)  
**Branche :** `main`  
**Commit analysé :** [`381481b`](https://github.com/entrezunfredici/SPAGE/commit/381481b516eecf67130674bf08c6797c217d924c)

Depuis mon précédent audit, tu as ajouté quatre commits. La [CI GitHub](https://github.com/entrezunfredici/SPAGE/actions/runs/51090885764) passe sous Windows et Linux.

**Mon avis général : ton moteur évolue dans la bonne direction, mais il arrive à un stade où la fiabilité des interactions entre les différents solveurs devient aussi importante que la précision de chaque solveur pris individuellement.**

## 1. État de l'architecture

| Domaine | Mon appréciation |
|---|---|
| Architecture des crates | Très bonne |
| Rigueur physique | Très bonne |
| Validation numérique | Très bonne |
| Performances des corps rigides | Bonnes, encore perfectibles |
| Performances des déformables | À améliorer |
| Couplage multiphysique | Prometteur, mais fragile par endroits |
| Maintenabilité | Dette technique grandissante |
| Préparation au temps réel à grande échelle | Encore insuffisante |

Tu as notamment une très bonne démarche expérimentale : tu mesures, tu compares les résultats à des références et tu sais abandonner une optimisation lorsqu'elle détériore la physique.

## 2. Les problèmes de code que je corrigerais en priorité

### P0 — Sécuriser la synchronisation temporelle

Dans [`physics-coupling/src/lib.rs`](https://github.com/entrezunfredici/SPAGE/blob/381481b516eecf67130674bf08c6797c217d924c/crates/physics-coupling/src/lib.rs#L94-L114), `Coupling` possède son propre `time_step`, indépendamment de celui de `Simulation`.

Tu vérifies que les intégrateurs sont compatibles, mais je ne vois pas de vérification de l'égalité des pas de temps.

Il serait donc possible d'avoir :

- Une simulation rigide à 5 ms.
- Une simulation déformable à 10 ms.
- Un couplage qui ne signale pas cette incohérence.

Les impulsions échangées risqueraient alors de devenir physiquement incorrectes.

**Solution :** faire de l'horloge de la simulation la source de vérité, ou refuser explicitement les pas incompatibles.

C'est particulièrement important lorsque tu ajouteras les fluides et les échanges thermiques.

### P0 — Améliorer le mécanisme de rollback

Dans [`simulation.rs`](https://github.com/entrezunfredici/SPAGE/blob/381481b516eecf67130674bf08c6797c217d924c/crates/engine-core/src/simulation.rs#L442-L463), `snapshot()` sauvegarde les positions, les vitesses et les rotations.

En revanche, la restauration ne rétablit pas :

- Les états de sommeil.
- Le cache des contacts.
- Les compteurs de simulation.
- Les impulsions mémorisées.
- Les diagnostics du solveur.

Le code précise d'ailleurs qu'un corps réveillé entre-temps reste éveillé après restauration.

Or `Coupling::advance()` annonce un fonctionnement « tout ou rien ».

Il existe donc une différence entre le contrat annoncé et le comportement réel.

Je mettrais en place deux mécanismes distincts :

- `BodySnapshot` : sauvegarde légère de certains corps.
- `SimulationCheckpoint` : restauration complète de la simulation.

Le test de validation serait simple : sauvegarder, avancer, restaurer, puis rejouer le même pas et vérifier l'identité des résultats au bit près.

Ce besoin est déjà identifié dans ton ADR 0022. Il devient maintenant pertinent de le concrétiser.

### P1 — Consolider le nouveau `preview_support()`

Le principe est très intéressant : calculer les appuis avant d'avancer la simulation, afin de mieux transmettre les charges aux solides déformables.

Cependant, dans [`simulation.rs:676`](https://github.com/entrezunfredici/SPAGE/blob/381481b516eecf67130674bf08c6797c217d924c/crates/engine-core/src/simulation.rs#L676-L725), je vois plusieurs cas limites :

- Un corps tenu et endormi pourrait être ajouté deux fois aux obstacles.
- Les corps endormis restent immobiles dans l'aperçu, alors qu'un véritable pas pourrait les réveiller.
- Les articulations impliquant un corps tenu ne sont pas nécessairement reproduites fidèlement.
- Les impulsions du cache précédent peuvent ne plus correspondre aux conditions du nouveau problème.

Je rajouterais des tests pour chacun de ces cas.

En revanche, **je suis d'accord avec ta décision de ne pas activer ce mode par défaut** : tes propres mesures indiquent qu'il coûte une résolution supplémentaire sans systématiquement améliorer la précision par rapport à une référence à pas fin.

### P1 — Vérifier les bilans énergétiques des systèmes motorisés

Dans [`simulation.rs`](https://github.com/entrezunfredici/SPAGE/blob/381481b516eecf67130674bf08c6797c217d924c/crates/engine-core/src/simulation.rs#L1022-L1050), les moteurs de charnières sont appliqués avant la correction du bilan énergétique des contacts.

Je vérifierais qu'en cas de rebond, le mécanisme de correction énergétique ne dissipe pas une partie de l'énergie légitimement fournie par le moteur.

C'est un risque identifié par lecture du code, pas un bug que j'ai reproduit.

Pour ton futur jeu d'ingénierie, c'est essentiel. Une machine motorisée doit pouvoir injecter de l'énergie dans le système.

Le moteur devrait progressivement distinguer :

- Travail des forces extérieures.
- Travail des actionneurs.
- Dissipation par frottement.
- Amortissement.
- Énergie de rupture.
- Énergie thermique.
- Erreur numérique.

## 3. Les optimisations de performances que je recommande

### A. Optimiser les calculs des éléments finis

Ton ADR sur le GPU rapporte actuellement **187 ms par pas pour 24 576 tétraèdres sur 16 threads**.

À une fréquence cible de 120 Hz, tu disposes de seulement 8,33 ms pour un pas physique complet.

| Mesure | Temps par pas |
|---|---:|
| Budget à 120 Hz | 8,33 ms |
| 24 576 tétraèdres (16 threads) | 187 ms |

*Comparaison indicative à partir des mesures documentées dans le dépôt.*

**Le temps de calcul dépasse d'environ 22,4 fois le budget d'un pas complet.**

Je chercherais donc à :

- Pré-calculer les données constantes des éléments.
- Réutiliser les buffers de calcul entre les pas.
- Réduire les allocations dans les itérations de Newton et du gradient conjugué.
- Mesurer l'efficacité des préconditionneurs.
- Réutiliser les assemblages qui n'ont pas changé.

Dans [`thermal.rs`](https://github.com/entrezunfredici/SPAGE/blob/381481b516eecf67130674bf08c6797c217d924c/crates/physics-deformable/src/thermal.rs#L104-L127), les gradients géométriques sont notamment recalculés à chaque application de l'opérateur thermique alors qu'ils proviennent du maillage de référence.

C'est une première piste concrète d'optimisation.

### B. Accélérer la détection des contacts des déformables

Dans [`physics-deformable/src/contact.rs`](https://github.com/entrezunfredici/SPAGE/blob/381481b516eecf67130674bf08c6797c217d924c/crates/physics-deformable/src/contact.rs#L471-L557), tu as ajouté un raffinement adaptatif des faces.

C'est une bonne amélioration : elle permet de détecter des objets beaucoup plus petits que les mailles.

Cependant, les surfaces candidates sont parcourues à chaque subdivision, puis à chaque point d'échantillonnage.

Avec des centaines d'obstacles autour d'un solide déformable, cela pourrait devenir très coûteux.

Je testerais une **hiérarchie de volumes englobants (BVH)** pour limiter les obstacles examinés à ceux qui sont effectivement proches de chaque face.

Autres pistes :

- Réutilisation des subdivisions d'un pas à l'autre.
- Mise à jour locale des zones de contact.
- Raffinement uniquement dans les régions actives.
- Test spécifique avec plusieurs petits objets sur une même surface.

### C. Améliorer le sommeil partiel des corps

C'est toujours l'une de mes plus fortes recommandations pour Optimix.

Actuellement, un ensemble de corps en contact peut rester actif à cause de quelques objets qui bougent.

```text
Sommeil par groupe                 Sommeil partiel
    A                              A
    A A                            A A
   A A A                          A A A
  A A A A                        S S S S
 A A A A A                      S S S S S

A = corps actif ; S = corps endormi
```

- **Sommeil par groupe :** tout le tas reste actif.
- **Sommeil partiel :** seule la région perturbée reste active.

L'implémentation est délicate, car il faut garantir la propagation des charges et le réveil en cas de perturbation. Mais pour des villes, des usines ou des bâtiments complexes, le potentiel est important.

### D. Ne pas passer immédiatement au GPU

Je partage la décision de ton [ADR 0023](https://github.com/entrezunfredici/SPAGE/blob/381481b516eecf67130674bf08c6797c217d924c/.agents/design/adr/0023-gpu-for-physics.md).

Passer immédiatement au GPU risquerait de complexifier le moteur, sans garantie d'amélioration sur ton matériel actuel.

Quand tu y viendras, je commencerais par les éléments finis plutôt que par le solveur des contacts rigides.

## 4. La maintenabilité du code

Certains fichiers commencent à devenir très volumineux.

| Fichier | Nombre de lignes |
|---|---:|
| `engine-core/contact.rs` | 2 005 |
| `engine-core/simulation.rs` | 1 390 |
| `engine-core/solver.rs` | 1 354 |
| `physics-deformable/contact.rs` | 1 308 |
| `physics-deformable/solve.rs` | 757 |

Ce n'est pas nécessairement un signe de mauvaise qualité, mais les responsabilités commencent à s'accumuler.

Je découperais progressivement `engine-core/contact.rs` de cette façon :

```text
contact/
├── mod.rs
├── broad_phase.rs
├── resting.rs
├── continuous.rs
├── impact.rs
├── settling.rs
├── separation.rs
└── jamming.rs
```

Je conserverais cependant la même crate et les mêmes algorithmes.

**Je ne ferais surtout pas une réécriture complète du moteur.** Un refactoring structurel avec comparaison des empreintes numériques avant et après est largement préférable.

## 5. Améliorer la validation automatique

Ton système de benchmarks est déjà excellent dans son principe : moyenne, médiane, p95, p99, pire pas, énergie, recouvrement et empreinte numérique.

Il manque néanmoins quelques éléments que j'ajouterais :

- Export automatique des benchmarks en JSON.
- Historique des performances par commit.
- Mesure du recouvrement maximal sur toute la simulation, pas seulement à la fin.
- Mesure de la création énergétique maximale pendant un pas.
- Tests aléatoires reproductibles sur plusieurs graines.
- Exécution périodique des tests longs actuellement ignorés.
- Tests des interactions entre moteurs, articulations, contacts, rupture et déformation.

Ton expérience en développement de tests et validation logicielle peut réellement devenir un avantage pour ce projet.

## 6. Préparer Optimix et SimulMax

Je pense que tu devrais bientôt concrétiser la distinction entre les deux modes au niveau architectural.

```mermaid
flowchart TD
    A["SPAGE — Modèle physique commun<br/>Matériaux, géométrie, propriétés et lois physiques"]
    A --> B["Optimix — Simulation temps réel"]
    A --> C["SimulMax — Simulation haute fidélité"]
    B --> D["Survie et bac à sable"]
    C --> E["Mode laboratoire"]
```

| Optimix | SimulMax |
|---|---|
| Simulation temps réel | Simulation haute fidélité |
| Maillages simplifiés | Maillages détaillés |
| Sommeil partiel | Convergence contrôlée |
| Précision adaptative | Sous-pas adaptatifs |
| Budgets de calcul | Analyse des erreurs |
| Survie et bac à sable | Mode laboratoire |

L'objectif n'est pas d'avoir deux moteurs indépendants, mais deux stratégies de simulation exploitant les mêmes modèles physiques, avec différents niveaux de résolution et de précision.

## 7. Ma feuille de route recommandée

| Priorité | Chantier | Impact attendu |
|---|---|---|
| P0 | Synchronisation temporelle des solveurs | Fiabilité |
| P0 | Rollback complet | Fiabilité |
| P1 | Bilan énergétique multiphysique | Réalisme |
| P1 | Refactoring des contacts | Maintenabilité |
| P1 | Optimisation des éléments finis | Performances |
| P1 | Sommeil partiel | Passage à grande échelle |
| P2 | Accélération spatiale des contacts déformables | Performances |
| P2 | Formalisation d'Optimix et SimulMax | Architecture |
| P2 | Couplage thermomécanique bidirectionnel | Réalisme |
| P3 | Calcul physique sur GPU | Potentiel futur |

## Mon avis final

Je continuerais clairement le développement de SPAGE.

Sa plus grande force est que tu ne cherches pas simplement à obtenir une physique visuellement crédible : tu cherches à construire une physique exploitable pour de véritables expériences d'ingénierie.

Son plus grand risque est de vouloir atteindre une précision parfaite sur chaque phénomène avant d'avancer sur les autres domaines.

Je consacrerais donc le prochain cycle de développement à **consolider le socle multiphysique et ses garanties numériques**, puis je reprendrais l'ajout de nouvelles capacités physiques, sans chercher à résoudre immédiatement tous les cas pathologiques.

---

*Limite de mon audit : j'ai examiné les fichiers sources, les tests, les décisions architecturales et les résultats de la CI GitHub. Je n'ai pas exécuté moi-même les benchmarks ni reproduit expérimentalement les nouveaux risques identifiés. Aucune modification n'a été apportée au dépôt.*
