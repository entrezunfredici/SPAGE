# ADR 0016 — Contacts, formes quelconques et lois lisant la forme

- **Statut** — accepté, révisable
- **Date** — 27 novembre 2026 (révisé le même jour, avant tout commit, quand la première version s'est révélée trop limitée)

## Contexte

La première version ne traitait que sphères et plans, détectait les contacts en fin de pas et les résolvait un par un : les corps rapides se traversaient, les empilements ne tenaient pas, et les lois répétaient les dimensions de la forme. La demande : corriger ces trois points et permettre à toutes les formes de se toucher, en s'appuyant sur la physique et sur la pratique des moteurs de jeu.

## Options examinées

- **Détection** : en fin de pas (traversée) ; trajectoires balayées (retenu).
- **Résolution** : chocs un par un (exact pour des chocs isolés, échoue sur les appuis) ; toutes les contraintes ensemble (tient les piles, perd l'instant des chocs). Retenu : **les deux**, selon le rapprochement.
- **Formes** : liste fermée de paires ; fonction support avec GJK et EPA (retenu, ouvert à toute forme convexe) ; bibliothèque externe (parry, non essayée).

## Décision

1. Formes convexes par fonction support, formes creuses par assemblage, plans fixes ([fiche](../../knowledge/physics/mechanics/contacts.md)).
2. Appuis résolus ensemble, chocs balayés dans l'ordre du temps, groupes trop serrés résolus d'un bloc, recouvrements écartés.
3. Géométrie écrite dans le projet.
4. **Les lois lisent leurs dimensions dans la forme** (`BodyState`), comme le prévoyait l'[ADR 0014](0014-body-representation.md). Le diamètre et le volume ne sont plus des paramètres des lois. Un corps peut avoir une forme sans heurter les autres (`set_shape`).
5. La masse ajoutée compte aussi dans les chocs.
6. Corps fixes, retrait de corps entre deux pas, association impossible refusée, erreurs de pas désignant le corps.
7. Ce qui n'est pas résolu exactement est compté (`ContactReport`).

## Conséquences

L'interface de `ForceModel` a changé. Une forme manquante n'est refusée qu'au premier pas. Rotation et frottement manquent : les contacts devront alors fournir des points de contact, pas seulement une normale. Les tas denses sont coûteux ; les remèdes habituels (sous-pas, contraintes souples, mise en sommeil, calcul parallèle) sont à mesurer avant d'être ajoutés.
