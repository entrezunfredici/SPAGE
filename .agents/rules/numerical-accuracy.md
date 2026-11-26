# Précision numérique

Utiliser des valeurs `f64` et les unités SI. Les premiers modèles utilisent un repère cartésien direct, avec `+z` vers le haut et `x` et `y` dans le plan horizontal. Indiquer les unités dans les formats qui franchissent une frontière, par exemple dans les en-têtes d'export.

Comparer les résultats à temps simulé égal. Pour une grandeur scalaire, une tolérance peut combiner un seuil absolu et un seuil relatif selon `|mesuré - référence| ≤ tol_abs + tol_rel × |référence|`. Employer un seuil absolu explicite près de zéro. Pour un vecteur, préciser si le seuil porte sur ses composantes ou sur sa norme.

Séparer le budget d'erreur de discrétisation de la marge liée aux arrondis. Une tolérance se justifie par les échelles du cas, la méthode et le comportement attendu. Lors d'un test de convergence, réduire le pas en gardant les mêmes conditions initiales et le même horizon. Vérifier la décroissance au-dessus du bruit d'arrondi.

Évaluer la stabilité sur le modèle effectivement intégré. Les trajectoires sous accélération constante servent à contrôler l'ordre et les signes. Pour un futur système oscillant ou raide, choisir un cas qui met en évidence ses contraintes de stabilité.

Voir les [tolérances de la V0.1](../validation/reference-cases.md).
