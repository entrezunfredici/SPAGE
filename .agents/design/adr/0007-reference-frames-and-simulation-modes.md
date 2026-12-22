# ADR 0007 — Référentiels et modes de simulation

- **Statut** — principe accepté ; référentiel implémenté (V0.4) ; première forme des modes dans le bac à sable
- **Date** — 26 novembre 2026

## Contexte

De très grandes scènes coûtent trop cher à calculer partout avec le même détail.

## Options examinées

- **Tout simuler au même niveau** — le plus fidèle, mais le coût croît avec la scène.
- **Ne simuler que le référentiel de l'utilisateur** — économique, mais les influences extérieures disparaissent.
- **Chunks chargés autour de l'utilisateur** — le lointain n'est pas calculé.
- **Niveaux de détail de simulation** — tout reste simulé, avec moins de détail au loin.

## Décision

1. Un **référentiel** définit le repère dans lequel positions et vitesses sont exprimées. Un référentiel accéléré ou en rotation impose les forces fictives correspondantes.
2. Mode **SimulMax**, le moteur de **réalisme maximal** : tout est simulé au niveau de détail complet. Il sert aussi de référence pour mesurer les erreurs de l'autre mode. C'est le seul mode tant qu'Optimix n'existe pas.
3. Mode **Optimix**, le moteur **temps réel** : seul l'essentiel est calculé. Le niveau de détail dépend de la distance **et de l'influence** de l'objet sur ce qui est observé. Un objet proche est simulé en détail ; un objet lointain mais influent (étoile, planète) dans les grandes lignes ; un objet lointain à l'influence négligeable (un caillou à un million de kilomètres) n'est pas simulé.
4. Les deux modes visent le réalisme. SimulMax est le plus fidèle que permettent les modèles ; il garde leurs hypothèses et des erreurs numériques. Optimix admet un écart supplémentaire, **borné et mesuré** par rapport à SimulMax.

## Critère d'influence

L'influence se juge par effet physique. Pour la gravité, l'accélération `G M / d²` exercée sur la zone observée donne un premier ordre de grandeur. Elle ne suffit pas seule :

- de nombreux objets négligeables un à un peuvent compter ensemble (ceinture d'astéroïdes) : les regrouper avant de les écarter ;
- un petit objet rapide qui se dirige vers la zone observée doit être suivi ;
- chaque domaine (rayonnement, chaleur, électromagnétisme) a son propre critère.

Un objet non simulé doit pouvoir être retrouvé dans un état plausible s'il redevient pertinent.

Le temps réel est un objectif, pas une garantie : une scène trop lourde avance moins vite que l'horloge. Le pas physique ne dépend pas de la vitesse de la machine. Sans affichage, une simulation peut aussi tourner aussi vite que possible.

Le découpage en chunks n'est pas retenu comme décision. Un découpage spatial pourra servir à trouver ce qui est proche, s'il se justifie.

## À résoudre avant d'implémenter Optimix

- **Modèle simplifié** — à définir par domaine : pas plus grand, corps regroupés, solution analytique, valeurs moyennes.
- **Transitions** — passer d'un niveau à l'autre doit conserver ce qui doit l'être (masse, quantité de mouvement, énergie), sans créer de saut ni osciller à la frontière.
- **Reproductibilité** — le résultat peut dépendre du trajet de l'observateur.
- **Erreur admise** — fixer l'écart toléré avec SimulMax, sur des scénarios de référence.
- **Seuils** — fixer ceux du critère d'influence, avec une marge qui évite les bascules répétées.
- **Interactions** — entre objets de niveaux différents.

## Conséquences

La représentation de plusieurs corps (avant la V0.3) doit permettre de les regrouper par référentiel et de leur attribuer un niveau de détail, sans implémenter ces mécanismes d'avance.

## Mise en œuvre des référentiels (28 novembre 2026)

Une simulation s'exprime dans **un** repère au mouvement imposé ([fiche](../../knowledge/physics/mechanics/reference-frames.md)). Plusieurs référentiels dans un même monde et le passage d'un corps de l'un à l'autre restent à concevoir.

## Les modes dans le bac à sable (28 novembre 2026)

Décisions de l'auteur :

1. À l'ouverture, un menu fait choisir entre le **jeu** (Optimix) et le **laboratoire** (SimulMax). Un menu de paramètres, extensible, s'ouvre en cours de route.
2. La **précision** se règle (curseur à cinq crans) et sera à terme **adaptative** : fine seulement là où ça casse ou se déforme.
3. Le laboratoire ne vise pas le temps réel : on construit un scénario, on lance le calcul, puis on le **revoit**, y compris pendant qu'il continue.

**Implémenté.** Les crans règlent l'effort des contacts (itérations, tours de correction des recouvrements, recouvrement toléré) et le sommeil ; le cran 5 reprend les valeurs par défaut du moteur, sans sommeil. Les crans 4 et 5 cassent plus finement, de façon **adaptative** : plans supplémentaires pour les seules pièces sollicitées ([fiche](../../knowledge/physics/mechanics/structures.md)). Scénarios de départ et relectures se sauvegardent dans `sauvegardes/`. Le pas de temps et les modèles physiques sont les mêmes dans les deux modes : le laboratoire réduit des erreurs numériques et casse plus finement, il n'ajoute pas de phénomène. Le critère d'influence et les niveaux de détail décrits plus haut ne sont pas faits.

**À faire.** La **déformation**, prochain chantier, pour les deux modes (décision de l'auteur). Puis pas de temps réglable, précision qui s'adapte au retard de calcul, fissures plus fidèles. Le niveau moléculaire n'est pas envisageable à l'échelle d'une construction (de l'ordre de 10²⁸ molécules par mètre cube de béton).

**Écart admis** entre les deux modes : toujours à fixer.

## Mise en œuvre des modes (22 décembre 2026)

Précisée par l'[ADR 0024](0024-simulmax-and-optimix-as-settings.md) : un seul moteur, dont les valeurs par défaut sont SimulMax ; Optimix compose des approximations déclarées une à une, chacune avec un écart mesuré.
