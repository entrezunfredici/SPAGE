# ADR 0028 — Le son calculé par les vibrations des corps

- **Statut** — acceptée (validée par le responsable le 25 décembre 2026)
- **Date** — 25 décembre 2026

## Contexte

Le responsable demande les bruits. Le moteur connaît déjà la forme, la matière et l'impulsion de chaque choc.

## Options examinées

- **Sons enregistrés** — simple et réaliste, mais un fichier par matière et par forme, sans lien avec la physique.
- **Solveur d'ondes 3D** ([ADR 0025](0025-scalar-waves.md)) — échos et obstacles, mais une grille de quelques millimètres pour l'aigu : hors de portée en jeu.
- **Modes propres de chaque corps** — quelques millisecondes par forme, puis réutilisables ; son selon la matière, la taille et le point frappé.

## Décision

1. Une crate headless `physics-acoustics`, qui dépend seulement d'`engine-core` : vibrations, choc, pression à 1 m. Ni carte son, ni scène.
2. Les propriétés élastiques sont dans `physics-structures`, avec ce qui est estimé marqué comme tel.
3. La sortie son (`cpal`, licence Apache-2.0) reste dans le bac à sable, sur un fil à part. Le son écoute la simulation et ne la change jamais.
4. Le son n'existe qu'au jeu : le laboratoire ne suit pas l'horloge.

## Conséquences

- La part d'énergie qui part en vibration et en son n'est pas retirée du bilan d'énergie du choc.
- Une dépendance de plus, propre à chaque système ; seule la sortie de Windows a été ouverte.
- Faits ensuite le 25 décembre 2026, dans l'ordre validé par le responsable : étouffement par les appuis, glissement, échos, puis obstacles qui assourdissent (contournement et loi de masse, `Passage`).
- Les échos ne passent pas par le solveur d'ondes, trop fin pour le jeu, mais par des sources images (`Room`) : exactes sur des faces planes, quelques millisecondes pour 200 briques.
- Suites possibles, à décider : longue réverbération, crissement et roulement, étouffement par les soudures et la colle, son dans les relectures.
