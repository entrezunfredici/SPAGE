# ADR 0047 — Le courant passe par les pièces qui se touchent

- **Statut** — acceptée : le responsable a demandé l'électricité, puis le champ magnétique, et a validé de commencer par les circuits
- **Date** — 28 décembre 2026

## Contexte

La scène `pile` dessine un circuit, mais aucune pièce posée ne conduit. Le responsable veut des mécanismes qui viennent des lois et des contacts, sans pièces spéciales ([ADR 0045](0045-joints-made-of-contacts.md)).

## Options examinées

- **Éditeur de circuit** (fils et composants à relier) — simple à calculer, mais étranger aux pièces du jeu.
- **Champ électrique dans tout le volume des pièces** — exact pour toute forme, mais trop lourd en temps réel pour un gain faible sur des barres.
- **Un réseau tiré des contacts** — une pièce est une barre, un contact une résistance.

## Décision

1. Le réseau est tiré des contacts, dans toutes les scènes, dès qu'une batterie est posée.
2. Aucun composant programmé : une lampe est une barre fine, un fusible une barre de plomb, un interrupteur une pièce qu'on enlève.
3. La batterie est une matière, `BATTERIE` : c'est la seule source. Sa taille fixe sa résistance et sa charge, sa tension vient de la chimie.
4. Le courant n'agit que par sa chaleur, donnée aux pièces par le suivi qui sert déjà au feu.
5. `physics-electromagnetism` ne dépend d'aucune autre crate ; le bac à sable assemble.

## Conséquences

- Coût nul sans batterie.
- Des pièces de quelques centimètres ont des résistances de l'ordre du milliohm : les courants se comptent en centaines d'ampères, comme dans un démarreur.
- Suite : champ magnétique des courants et des aimants, force sur un conducteur, puis moteur et générateur qui en découlent.

## Complément du 29 décembre 2026

Les pièces sont calculées dans leur volume, l'eau conduit, la chaleur passe par les contacts et le joueur peut être électrisé. Le courant agit aussi par sa force, et la crate dépend d'`engine-core` ([ADR 0048](0048-magnetism-without-special-parts.md)).
