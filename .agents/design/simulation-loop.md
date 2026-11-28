# Boucle de simulation à pas fixe

## Temps et état

La simulation démarre à l'état `S₀` au temps `t₀ = 0 s`. La V0.1 utilise un pas fini `h > 0` en secondes et un nombre entier `N` de pas. Pour l'état `Sₙ`, le temps publié est `tₙ = n × h`. Le compteur entier donne l'ordre des états et évite d'accumuler le temps par additions successives. L'horloge réelle sert aux mesures de performance.

## Ordre d'un pas

1. Lire l'état courant, vérifier le domaine de validité de chaque modèle, additionner les forces des modèles actifs au début du pas et diviser par la masse augmentée des masses ajoutées pour obtenir l'accélération. Dans un [référentiel non inertiel](../knowledge/physics/mechanics/reference-frames.md), ajouter les accélérations fictives.
2. Avancer la vitesse et la position selon la [méthode choisie](../knowledge/physics/numerical-methods/time-integration.md), Verlet vitesse par défaut.
3. Si la méthode demande une autre évaluation, répéter le point 1 sur l'état intermédiaire.
4. Ajouter les couples au moment cinétique, appliquer les contacts (appuis, chocs, groupes serrés), faire tourner les corps puis écarter les recouvrements ([détail](../knowledge/physics/mechanics/contacts.md)). Valider le résultat de **tous** les corps, puis avancer ensemble leurs états et le compteur. Si le calcul échoue, le noyau conserve le dernier état complet et renvoie une erreur.
5. Laisser le CLI lire et écrire l'état produit. Une erreur d'écriture doit être signalée par le CLI. Si un pas échoue en cours d'exécution, le CLI renvoie une erreur et le fichier produit est incomplet.

## Export CSV

À plusieurs corps, une colonne `body` suit `step`, avec une ligne par corps et par pas, soit `(N + 1) × corps` lignes.

Écrire en CSV une ligne initiale à l'indice 0, puis une ligne par pas réussi. Une exécution complète de `N` pas produit `N + 1` lignes de données. Utiliser un point décimal et assez de chiffres significatifs pour relire les valeurs `f64` avec la précision attendue.

```text
step,time_s,x_m,y_m,z_m,vx_m_per_s,vy_m_per_s,vz_m_per_s
```

Vérifier ce format via le [cas d'export](../validation/reference-cases.md).
