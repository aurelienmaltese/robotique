____________________________________________________________________________________
TP N°02 de robotique : optimisation des algorithmes de recherche de chemin
           (Dijkstra classique vs. Dijkstra bidirectionnel avec heuristique)
____________________________________________________________________________________

Les fichiers contenus dans ce projet :
- Q1.py
- Q1_amelioration.py
- Q2_casA.py
- Q2_casB.py
- Q2_casC.py
- Q3_CasA.py
- Q3_CasB.py
- Q3_casC.py
- Q4_tout_les_cas.py
- Q5.py
- Compte_rendu_Mickael_Aurelien.docx

Q1.py
    Implémentation de l'algorithme Dijkstra bidirectionnel sur une grille 2D (labyrinthe).
    Retourne le chemin optimal entre un point de départ et un point d'arrivée.
    Comparaison avec l'approche classique unidirectionnelle.

Q1_amelioration.py
    Version optimisée et améliorée de Q1.
    Contient les améliorations apportées au code initial.

Q2_casA.py / Q2_casB.py / Q2_casC.py
    Implémentation de Dijkstra bidirectionnel sur des graphes générés aléatoirement.
    Trois cas différents selon les caractéristiques du graphe :
    - cas A : graphe avec caractéristiques spécifiques
    - cas B : graphe avec caractéristiques différentes
    - cas C : cas limite ou graphe plus complexe
    Ces fichiers permettent de tester l'algorithme sur différentes topologies de graphes.

Q3_CasA.py / Q3_CasB.py / Q3_casC.py
    Implémentation personnalisée de l'algorithme Dijkstra bidirectionnel.
    Version modifiée ou optimisée de l'algorithme avec des ajustements spécifiques.
    Testée sur les trois mêmes cas de graphes que Q2.

Q4_tout_les_cas.py
    Comparaison complète et synthèse de tous les algorithmes testés :
    - Dijkstra classique (unidirectionnel)
    - Dijkstra bidirectionnel
    - Dijkstra bidirectionnel personnalisé (Q3)
    - Exécution sur différents types de graphes et mesure des performances
    - Production de résultats et graphiques de comparaison

Q5.py
    Implémentation avec heuristique (A* bidirectionnel ou améliorations avec distance euclidienne).
    Optimisation de la recherche en utilisant une heuristique pour guider l'exploration.
    Comparaison des performances avec les approches précédentes.

CR.docx
    Document contenant le rapport d'analyse et les conclusions du TP.
