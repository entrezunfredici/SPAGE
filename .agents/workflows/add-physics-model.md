# Ajouter un modèle physique

0. Se renseigner auprès de sources académiques selon les [règles de recherche](../rules/research.md).
1. Fixer le phénomène, le référentiel, les unités SI, les échelles pertinentes, les hypothèses et le domaine de validité. Définir les conditions initiales et aux limites.
2. Documenter les équations et chaque symbole dans une fiche sous `knowledge/physics/`. Lier les sources et identifier le module qui portera le modèle.
3. Choisir la représentation numérique, l'ordre des opérations et le pas ou son contrôle. Identifier les risques d'instabilité, les quantités dont la conservation est applicable et les erreurs d'entrée à gérer. Pour un modèle temps réel, fixer aussi son budget de calcul et sa version simplifiée ([règles de performance](../rules/performance.md)).
4. Choisir avant l'implémentation une référence analytique ou numérique indépendante. Fixer les entrées, les instants de mesure, les grandeurs mesurées et les tolérances. Ajouter un essai de convergence lorsque le modèle s'y prête.
5. Implémenter et exécuter les tests, puis comparer les résultats à la référence. Si un écart dépasse le budget, diagnostiquer le modèle, la discrétisation ou le test avant de modifier la tolérance. Mesurer ensuite le coût en charge et au repos, et le comparer au budget de calcul.
6. Mettre à jour la fiche, les cas de référence et l'état actuel avec les résultats obtenus, le coût mesuré et les limites observées.

La [chute libre](../knowledge/physics/mechanics/free-fall.md), les [règles de précision](../rules/numerical-accuracy.md) et les [cas de référence](../validation/reference-cases.md) servent d'exemples.
