# ADR 0051 — Plaques isolées, freinage de groupe et contacts rouillés

- **Statut** — acceptée : le responsable a demandé de corriger les limites restantes de l'électricité et du magnétisme
- **Date** — 29 décembre 2026

## Contexte

Après l'[ADR 0050](0050-arcs-memory-and-fast-braking.md), un courant variable ne faisait rien dans une plaque isolée, le freinage rapide était deux fois trop fort à grande vitesse, et un second aimant près d'une plaque déjà freinée recevait une force fausse.

## Options examinées

- **Mailles plus fines pour le freinage rapide** — il en faut quatre à huit fois plus. Écarté : le champ que chaque maille ajoute en son centre suffit.
- **Fer coupé plus finement** — l'écart passe de 15 à 31 % à 10 à 18 %, pour deux à trois fois plus de blocs et jusqu'à deux fois plus de temps. Écarté : le temps réel d'abord.
- **Contacts cherchés par plusieurs fils** — la simulation ne se partage pas entre fils sans modifier `engine-core`. Écarté.

## Décision

1. Un courant voisin qui change crée des courants dans une plaque isolée, calculés en fin de pas et suivis jusqu'à leur extinction. Leur effet en retour sur le circuit est négligé.
2. Le champ propre d'un métal balayé compte aussi la variation du courant à l'intérieur de chaque maille.
3. Les corps qui se freinent sont résolus ensemble, jusqu'à quatre couples aimant et métal, second aimant immobile compris. Au-delà, chacun est freiné à part.
4. Une boule ou un cylindre couché touche par un point ou une ligne : l'aimant y tire de toute sa force. Une arête garde la limite.
5. L'arc dépend des métaux. Une rouille que la tension ne perce pas isole un simple contact.
6. Un freinage de moins de 0,1 m/s² n'est pas calculé.

## Conséquences

- Coûts en release, pour un pas de 8,3 ms : `aimant` 4 ms, `roue` 9 à 10 ms, tas de quarante pièces 14 à 17 ms. La vitesse n'a donc pas progressé.
- Un circuit à batterie refait parce qu'une pièce bouge est recalculé dans le même pas. Il restait sans courant jusqu'à 12 pas, et une barre lente s'arrêtait sur ses rails.
- `engine-core` n'est pas modifié.
- Limites chiffrées et laissées telles quelles : une chaleur d'hystérésis d'un millième de degré par cycle, et un condensateur de 1 m² sous 12 V qui garderait 14 µJ.
