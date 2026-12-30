# Puces programmables, mémoires et condensateur

## Phénomène et objectif

Donner au joueur des composants qui exécutent du code et agissent sur un circuit. **Les transistors d'une puce ne sont pas simulés** : seuls le sont ses instructions, ses broches et ce qu'elle consomme.

## Matières

| Matière | Rôle |
| --- | --- |
| `MICROCONTROLEUR` | 1 MHz, programme et 256 cases de mémoire à lui |
| `MICROPROCESSEUR` | 4 MHz, ni programme ni mémoire |
| `MEMOIRE FLASH` | donne son programme au microprocesseur qu'elle touche |
| `MEMOIRE RAM` | 4096 cases pour la puce qu'elle touche ; effacée quand la puce n'est plus alimentée |
| `CONDENSATEUR` | 500 F par m³, 0,1 Ω en série |
| `CARBONE` | résistance, 0,1 Ω·m |

## Brochage

Une puce est un pavé. Sa grande longueur porte l'alimentation : `+` au bout du côté positif de l'axe, `−` à l'autre bout. Les huit broches sont sur les deux grands côtés, quatre de chaque : 0 à 3 d'un côté, 4 à 7 de l'autre, dans le sens de l'axe. Ailleurs, le boîtier isole. Un condensateur a deux bornes, à ses bouts.

## Équations

- Alimentation : 1000 Ω entre `+` et `−`.
- Broche en sortie : 25 Ω vers `+` (1) ou vers `−` (0).
- Broche en entrée : 1 MΩ vers `−`. Elle vaut 1 au-delà de la moitié de l'alimentation.
- Condensateur, Euler implicite au pas `Δt` : branche de résistance `Δt/C + r` et de force électromotrice `v₀` ; puis `v = v₀ + (u − v₀) (Δt/C) / (Δt/C + r)`, `u` étant la tension à ses bornes.

## Alimentation

La puce marche de 3 à 16 V et grille au-delà. Sans alimentation, elle repart du début et sa mémoire s'efface.

## Langage

Une instruction par ligne, un cycle chacune. `#` commente.

| Instruction | Effet |
| --- | --- |
| `nom:` | étiquette |
| `x = a` ou `x = a op b` | un seul opérateur : `+ - * / % < > <= >= == != et ou` |
| `entree p` | niveau de la broche `p`, 0 ou 1 |
| `tension p` | tension de la broche `p`, en V |
| `sortie p v` | met la broche à 1 si `v` n'est pas nul |
| `memoire[a] = v`, `x = memoire[a]` | écrit, lit |
| `attendre s` | attend `s` secondes |
| `afficher v` | montre `v` à l'écran |
| `aller nom`, `si a op b aller nom` | saut |

Les mots sont séparés par des espaces. Une division par zéro donne 0.

Programmes fournis : `CLIGNOTANT`, `BOUTON`, `COMPTEUR`, `VOLTMETRE`. Les fichiers `programmes/*.txt` du dossier de lancement s'ajoutent à la liste ; un fichier refusé est signalé avec sa première ligne fautive. La touche `U`, en visant un microcontrôleur ou une flash, passe au programme suivant.

## Hypothèses et limites

- La puce avance d'un pas de simulation à la fois (1/120 s) : un signal plus rapide ne sort pas, et une broche change au calcul suivant.
- Le temps d'une instruction ne dépend pas de l'instruction.
- La mémoire est reliée par simple contact, sans bus ; la RAM n'a pas d'alimentation à elle.
- La consommation ne dépend ni de la fréquence ni du programme. La puce ne chauffe pas en s'abîmant avant de griller.
- Fréquences, capacité, résistances, plage d'alimentation (proche de la série CMOS 4000) et résistivité du carbone sont des ordres de grandeur **écrits de mémoire**, sans source consultée.

## Cas de référence

| Cas | Attendu | Tolérance |
| --- | --- | --- |
| Somme de 1 à 100 en boucle, gardée en mémoire | 5050 | exact |
| Puce qui fait clignoter deux DEL | en alternance | — |
| Microprocesseur sans puis avec flash | pas de programme, puis le compteur | — |
| Condensateur chargé à travers du carbone sous 12,7 V | `12,7 (1 − e⁻¹)` après `R C`, 12,7 V après six fois ce temps | 0,3 V ; 0,2 V |

## Modules

`apps/sandbox/src/scene/chip.rs` (langage), `scene/circuit.rs` (broches, mémoires, condensateur). Scène `puce`.
