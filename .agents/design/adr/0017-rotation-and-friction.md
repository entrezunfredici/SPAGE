# ADR 0017 — Rotation et frottement

- **Statut** — accepté, révisable
- **Date** — 27 novembre 2026

## Contexte

Les corps gardaient leur orientation et ne frottaient pas. La demande : ajouter rotations et frottements, puis retrouver la précision des rebonds.

## Décision

1. Chaque corps dont la forme a des propriétés de masse tourne. L'état conservé est l'orientation et le **moment cinétique**.
2. La forme fournit volume et inertie ; la position d'un corps est son centre de masse.
3. Contacts par points, impulsions successives avec **frottement de Coulomb** et **rebond de Poisson** ([contacts](../../knowledge/physics/mechanics/contacts.md), [rotation](../../knowledge/physics/mechanics/rotation.md)).
4. La détection continue reste en translation, comme l'architecture précédente.
5. Les lois peuvent fournir un couple (`ForceModel::torque`).
6. Rebonds précis : **Verlet** est le défaut ([ADR 0012](0012-integrators.md), révisé). L'erreur venait de l'intégrateur en vol libre, pas du choc.
7. Un **bilan d'énergie** par groupe interdit aux contacts d'en créer.

## Options écartées

- Solveur entièrement spéculatif, sans balayage : plus simple, mais perd l'instant exact des chocs.
- Restitution de Newton point par point : créait de l'énergie à plusieurs points.
- Correction des recouvrements avec rotation : jusqu'à `+26 %` d'énergie dans un test.

## Conséquences

Le coût des contacts a nettement augmenté, surtout dans les tas denses. Pistes à mesurer avant adoption : sous-pas, contraintes souples, mise en sommeil, moins d'itérations, plusieurs cœurs. Restent : détection continue en rotation, frottement de roulement, articulations (V0.5).
