#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>

/* SECTION 1 — STRUCTURE DE DONNÉES
 Chaque drone est représenté par une structure hétérogène
 contenant son identifiant et ses coordonnées spatiales 3D.
 Taille en mémoire : sizeof(int) + 3*sizeof(float) = 16 octets */
struct Drone {
    int   id;   /* Identifiant unique du drone (0 à N-1)     */
    float x;    /* Coordonnée spatiale sur l'axe X (en m)    */
    float y;    /* Coordonnée spatiale sur l'axe Y (en m)    */
    float z;    /* Coordonnée spatiale sur l'axe Z (altitude) */
};

/*  SECTION 2 — PARAMÈTRES GLOBAUX */
#define N_DRONES  10000   /* Nombre total de drones dans l'essaim     */
#define FENETRE   15      /* Taille de la fenêtre glissante (voisins) */
#define ESPACE_XY 1000.0f /* Étendue spatiale horizontale en mètres   */
#define ESPACE_Z  500.0f  /* Étendue spatiale verticale en mètres     */


/*  SECTION 3 — FONCTION : DISTANCE AU CARRÉ
   Calcule le carré de la distance euclidienne 3D entre deux drones.
   On travaille avec d² pour éviter sqrt() dans la boucle critique.
   sqrt() n'est appliqué qu'une seule fois à la fin, pour l'affichage.
 
   Formule : d² = (x2-x1)² + (y2-y1)² + (z2-z1)²
 
   Paramètres :
     a — pointeur vers le premier drone
     b — pointeur vers le second drone
   Retour :
     Le carré de la distance euclidienne (float) */
float distance_carree(struct Drone *a, struct Drone *b)
{
    float dx = a->x - b->x;
    float dy = a->y - b->y;
    float dz = a->z - b->z;
    return dx*dx + dy*dy + dz*dz;
}


/*  SECTION 4 — FONCTION : COMPARATEUR POUR QSORT
   Fonction de comparaison passée à qsort() pour trier les drones
   par coordonnée X croissante.
 
   qsort() passe des pointeurs génériques (void*).
   On les caste en (struct Drone*) pour accéder au champ x.
 
   Retour :
     -1 si d1->x < d2->x  (d1 vient avant d2)
      1 si d1->x > d2->x  (d1 vient après d2)
      0 si égalité */
int comparateur_x(const void *p1, const void *p2)
{
    struct Drone *d1 = (struct Drone *)p1;
    struct Drone *d2 = (struct Drone *)p2;

    if (d1->x < d2->x) return -1;
    if (d1->x > d2->x) return  1;
    return 0;
}


/*  SECTION 5 — PROGRAMME PRINCIPAL */
int main(void)
{
    /*  ÉTAPE 1 : Allocation dynamique du tableau de drones
      ----------------------------------------------------------
       malloc() réserve un bloc mémoire CONTINU dans le tas (heap).
       Taille totale : N_DRONES * sizeof(struct Drone) octets.
     
       Le pointeur "essaim" pointe vers le premier drone.
       Adresse du drone k : essaim + k  (jamais essaim[k]) */
    struct Drone *essaim = (struct Drone *)malloc(N_DRONES * sizeof(struct Drone));

    /* Vérification de l'allocation*/
    if (essaim == NULL) {
        fprintf(stderr, "ERREUR CRITIQUE : allocation mémoire échouée.\n");
        return 1;
    }

    /* ÉTAPE 2 : Initialisation des drones via pointeurs purs
      
       On déclare un pointeur "curseur" qu'on incrémente à chaque
       itération. "fin" est la borne de fin du bloc mémoire. */
    
       srand((unsigned int)time(NULL));  /* Graine aléatoire */

    struct Drone *curseur = essaim;           /* Pointeur de navigation */
    struct Drone *fin     = essaim + N_DRONES; /* Borne de fin du bloc  */
    int compteur = 0;

    while (curseur < fin) {
        curseur->id = compteur;
        curseur->x  = ((float)rand() / RAND_MAX) * ESPACE_XY;
        curseur->y  = ((float)rand() / RAND_MAX) * ESPACE_XY;
        curseur->z  = ((float)rand() / RAND_MAX) * ESPACE_Z;
        curseur++;    /* Avance d'un struct Drone en mémoire */
        compteur++;
    }

    /* ÉTAPE 3 : Tri du tableau par coordonnée X
       qsort() trie le bloc mémoire en place
     
      Arguments :
         essaim      — adresse de début du bloc
         N_DRONES    — nombre d'éléments
         sizeof(...)  — taille d'un élément
         comparateur_x — fonction de comparaison
     
       Après le tri, les drones proches en X sont voisins
       dans le tableau. Cela est la clé de la fenêtre glissante.
     
       Complexité : O(n log n) */
    qsort(essaim, N_DRONES, sizeof(struct Drone), comparateur_x);

    /*  ÉTAPE 4 : Recherche de la paire minimale par fenêtre glissante
       Pour chaque drone i (pointeur drone_i), on compare
       uniquement avec les FENETRE drones suivants (drone_j).
     
       Optimisation supplémentaire : si l'écart en X seul
       dépasse déjà dist_min, les drones suivants dans la
       fenêtre seront encore plus loin → on sort de la boucle.
     
       Complexité : O(n * FENETRE) = O(n) */
    float dist_min   = -1.0f;  /* -1 signifie "non encore initialisé" */
    int   id_drone_a = -1;     /* ID du premier drone de la paire      */
    int   id_drone_b = -1;     /* ID du second drone de la paire       */

    struct Drone *drone_i;     /* Pointeur sur le drone courant        */
    struct Drone *drone_j;     /* Pointeur sur le drone comparé        */
    struct Drone *borne_fenetre; /* Borne de la fenêtre courante       */

    drone_i = essaim;

    while (drone_i < fin) {

        /* drone_j commence juste après drone_i */
        drone_j = drone_i + 1;

        /* La fenêtre ne dépasse jamais la fin du tableau */
        borne_fenetre = drone_i + 1 + FENETRE;
        if (borne_fenetre > fin) borne_fenetre = fin;

        while (drone_j < borne_fenetre) {

            /* --- Optimisation : court-circuit sur l'axe X --- */
            /* Après le tri, drone_j->x >= drone_i->x toujours  */
            /* Si (écart X)² > dist_min, inutile d'aller plus   */
            /* loin dans la fenêtre : tous les suivants sont     */
            /* encore plus éloignés en X.                        */
            float ecart_x = drone_j->x - drone_i->x;
            if (dist_min >= 0.0f && ecart_x * ecart_x > dist_min) {
                break;
            }

            /* --- Calcul de la distance au carré --- */
            float d2 = distance_carree(drone_i, drone_j);

            /* --- Mise à jour du minimum global --- */
            if (dist_min < 0.0f || d2 < dist_min) {
                dist_min   = d2;
                id_drone_a = drone_i->id;
                id_drone_b = drone_j->id;
            }

            drone_j++;  /* Passer au voisin suivant dans la fenêtre */
        }

        drone_i++;  /* Avancer la fenêtre d'un cran vers la droite */
    }

    /*  ÉTAPE 5 : Affichage du résultat */
    printf("\n=== RÉSULTAT — DÉTECTION DE COLLISION ===\n");
    printf("Paire la plus proche : Drone #%d  <-->  Drone #%d\n",
           id_drone_a, id_drone_b);
    printf("Distance euclidienne : %.4f mètres\n\n", sqrtf(dist_min));

    /* Affichage des coordonnées des deux drones concernés */
    curseur = essaim;
    while (curseur < fin) {
        if (curseur->id == id_drone_a || curseur->id == id_drone_b) {
            printf("  Drone #%-5d  x = %8.2f m  y = %8.2f m  z = %8.2f m\n",
                   curseur->id, curseur->x, curseur->y, curseur->z);
        }
        curseur++;
    }
    
    free(essaim);
    essaim = NULL;

    return 0;
}
