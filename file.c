#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <math.h>
#include <float.h>
#include <time.h>
#include <string.h>

#define N_DRONES          10000
#define BASE_CASE_LIMIT   10
#define SKY_WIDTH_M       10000.0f
#define SKY_HEIGHT_M      10000.0f
#define SKY_ALTITUDE_M     1000.0f

typedef struct {
    int   id;
    float x;
    float y;
    float z;
} Drone;

typedef struct {
    int           id_a;
    int           id_b;
    double        distance;
    const Drone  *drone_a;
    const Drone  *drone_b;
} ClosestPair;

static inline Drone *ptr_drone(Drone *base, ptrdiff_t i)
{
    return base + i;
}

static inline Drone **ptr_pptr(Drone **base, ptrdiff_t i)
{
    return base + i;
}

static inline Drone *read_pptr(Drone **base, ptrdiff_t i)
{
    return *(base + i);
}

static inline void write_pptr(Drone **base, ptrdiff_t i, Drone *val)
{
    *(base + i) = val;
}

static inline double dist_sq(const Drone *a, const Drone *b)
{
    double dx = (double)a->x - (double)b->x;
    double dy = (double)a->y - (double)b->y;
    double dz = (double)a->z - (double)b->z;
    return dx*dx + dy*dy + dz*dz;
}

static inline double dist_euclid(const Drone *a, const Drone *b)
{
    return sqrt(dist_sq(a, b));
}

static void merge_drones_by_x(Drone *arr, Drone *tmp,
                               size_t left, size_t mid, size_t right)
{
    size_t i = left, j = mid, k = left;

    while (i < mid && j < right) {
        if (ptr_drone(arr, (ptrdiff_t)i)->x
            <= ptr_drone(arr, (ptrdiff_t)j)->x)
        {
            *(ptr_drone(tmp, (ptrdiff_t)k)) = *(ptr_drone(arr, (ptrdiff_t)i));
            ++i; ++k;
        } else {
            *(ptr_drone(tmp, (ptrdiff_t)k)) = *(ptr_drone(arr, (ptrdiff_t)j));
            ++j; ++k;
        }
    }

    while (i < mid) {
        *(ptr_drone(tmp, (ptrdiff_t)k)) = *(ptr_drone(arr, (ptrdiff_t)i));
        ++i; ++k;
    }
    while (j < right) {
        *(ptr_drone(tmp, (ptrdiff_t)k)) = *(ptr_drone(arr, (ptrdiff_t)j));
        ++j; ++k;
    }

    memcpy(ptr_drone(arr, (ptrdiff_t)left),
           ptr_drone(tmp, (ptrdiff_t)left),
           (right - left) * sizeof(Drone));
}

static void merge_sort_by_x(Drone *arr, Drone *tmp,
                             size_t left, size_t right)
{
    if (right - left <= 1) return;

    size_t mid = left + (right - left) / 2;

    merge_sort_by_x(arr, tmp, left, mid);
    merge_sort_by_x(arr, tmp, mid,  right);
    merge_drones_by_x(arr, tmp, left, mid, right);
}

static void merge_ptrs_by_y(Drone **arr, Drone **tmp,
                             size_t left, size_t mid, size_t right)
{
    size_t i = left, j = mid, k = left;

    while (i < mid && j < right) {
        if (read_pptr(arr, (ptrdiff_t)i)->y
            <= read_pptr(arr, (ptrdiff_t)j)->y)
        {
            write_pptr(tmp, (ptrdiff_t)k, read_pptr(arr, (ptrdiff_t)i));
            ++i; ++k;
        } else {
            write_pptr(tmp, (ptrdiff_t)k, read_pptr(arr, (ptrdiff_t)j));
            ++j; ++k;
        }
    }
    while (i < mid) {
        write_pptr(tmp, (ptrdiff_t)k, read_pptr(arr, (ptrdiff_t)i));
        ++i; ++k;
    }
    while (j < right) {
        write_pptr(tmp, (ptrdiff_t)k, read_pptr(arr, (ptrdiff_t)j));
        ++j; ++k;
    }

    memcpy(ptr_pptr(arr, (ptrdiff_t)left),
           ptr_pptr(tmp, (ptrdiff_t)left),
           (right - left) * sizeof(Drone *));
}

static void merge_sort_by_y(Drone **arr, Drone **tmp,
                             size_t left, size_t right)
{
    if (right - left <= 1) return;
    size_t mid = left + (right - left) / 2;
    merge_sort_by_y(arr, tmp, left, mid);
    merge_sort_by_y(arr, tmp, mid,  right);
    merge_ptrs_by_y(arr, tmp, left, mid, right);
}

static ClosestPair brute_force(const Drone *arr, size_t n)
{
    ClosestPair best;
    best.drone_a  = ptr_drone((Drone *)arr, 0);
    best.drone_b  = ptr_drone((Drone *)arr, 1);
    best.id_a     = ptr_drone((Drone *)arr, 0)->id;
    best.id_b     = ptr_drone((Drone *)arr, 1)->id;
    best.distance = DBL_MAX;

    double best_sq = DBL_MAX;

    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            double d_sq = dist_sq(arr + i, arr + j);
            if (d_sq < best_sq) {
                best_sq       = d_sq;
                best.drone_a  = arr + i;
                best.drone_b  = arr + j;
                best.id_a     = (arr + i)->id;
                best.id_b     = (arr + j)->id;
                best.distance = sqrt(d_sq);
            }
        }
    }
    return best;
}

static ClosestPair closest_pair_rec(Drone  *arr,
                                    size_t  n,
                                    Drone **strip,
                                    Drone **strip_tmp)
{
    if (n <= (size_t)BASE_CASE_LIMIT) {
        return brute_force(arr, n);
    }

    size_t mid   = n / 2;
    float  mid_x = ptr_drone(arr, (ptrdiff_t)mid)->x;

    ClosestPair left_best  = closest_pair_rec(arr,              mid,     strip, strip_tmp);
    ClosestPair right_best = closest_pair_rec(arr + mid,        n - mid, strip, strip_tmp);

    ClosestPair best = (left_best.distance <= right_best.distance)
                     ? left_best
                     : right_best;
    double delta = best.distance;

    size_t strip_n = 0;
    for (size_t i = 0; i < n; ++i) {
        double dx = fabs((double)ptr_drone(arr, (ptrdiff_t)i)->x
                         - (double)mid_x);
        if (dx < delta) {
            write_pptr(strip, (ptrdiff_t)strip_n, ptr_drone(arr, (ptrdiff_t)i));
            ++strip_n;
        }
    }

    if (strip_n > 1) {
        merge_sort_by_y(strip, strip_tmp, 0, strip_n);
    }

    for (size_t i = 0; i < strip_n; ++i) {
        for (size_t j = i + 1; j < strip_n; ++j) {

            Drone *pi = read_pptr(strip, (ptrdiff_t)i);
            Drone *pj = read_pptr(strip, (ptrdiff_t)j);

            double dy = fabs((double)pj->y - (double)pi->y);
            if (dy >= delta) break;

            double d = dist_euclid(pi, pj);
            if (d < delta) {
                delta         = d;
                best.distance = d;
                best.id_a     = pi->id;
                best.id_b     = pj->id;
                best.drone_a  = pi;
                best.drone_b  = pj;
            }
        }
    }

    return best;
}

static void init_swarm(Drone *essaim, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        ptr_drone(essaim, (ptrdiff_t)i)->id = (int)i;
        ptr_drone(essaim, (ptrdiff_t)i)->x  =
            (float)rand() / (float)RAND_MAX * SKY_WIDTH_M;
        ptr_drone(essaim, (ptrdiff_t)i)->y  =
            (float)rand() / (float)RAND_MAX * SKY_HEIGHT_M;
        ptr_drone(essaim, (ptrdiff_t)i)->z  =
            (float)rand() / (float)RAND_MAX * SKY_ALTITUDE_M;
    }
}

static int validate_sample(const Drone *essaim, size_t n,
                            size_t k, const ClosestPair *result)
{
    size_t limit = (k < n) ? k : n;
    double min_found = DBL_MAX;
    int    va = -1, vb = -1;

    for (size_t i = 0; i < limit; ++i) {
        for (size_t j = i + 1; j < limit; ++j) {
            double d = dist_euclid(essaim + i, essaim + j);
            if (d < min_found) {
                min_found = d;
                va = (essaim + i)->id;
                vb = (essaim + j)->id;
            }
        }
    }

    (void)va; (void)vb;
    if (result->distance <= min_found + 1e-4) return 1;
    return 0;
}

int main(void)
{
    printf("║   SYSTÈME DE DÉTECTION DE COLLISION — ESSAIM UAV            ║\n");
    printf("║   Algorithme : Diviser-pour-Régner Closest Pair 3D          ║\n");
    printf("║   N = %-5d drones   |   Complexité : O(n log²n)            ║\n",
           N_DRONES);


    Drone *essaim = (Drone *)malloc(N_DRONES * sizeof(Drone));
    if (!essaim) {
        fprintf(stderr,
                "[ERREUR FATALE] malloc essaim échoué (%zu octets requis)\n",
                N_DRONES * sizeof(Drone));
        return EXIT_FAILURE;
    }

    Drone *sort_buf = (Drone *)malloc(N_DRONES * sizeof(Drone));
    if (!sort_buf) {
        fprintf(stderr, "[ERREUR FATALE] malloc sort_buf échoué\n");
        free(essaim);
        return EXIT_FAILURE;
    }

    Drone **strip     = (Drone **)malloc(N_DRONES * sizeof(Drone *));
    Drone **strip_tmp = (Drone **)malloc(N_DRONES * sizeof(Drone *));
    if (!strip || !strip_tmp) {
        fprintf(stderr, "[ERREUR FATALE] malloc strip échoué\n");
        free(essaim); free(sort_buf); free(strip); free(strip_tmp);
        return EXIT_FAILURE;
    }

    printf("[MÉMOIRE]  Entrepôt alloué : %zu Ko sur le Tas\n",
           N_DRONES * sizeof(Drone) / 1024);
    printf("[MÉMOIRE]  Adresse base    : %p\n", (void *)essaim);
    printf("[MÉMOIRE]  Adresse fin     : %p\n",
           (void *)(essaim + N_DRONES));
    printf("[MÉMOIRE]  Taille struct   : %zu octets (Drone)\n\n",
           sizeof(Drone));

    srand((unsigned int)time(NULL));
    init_swarm(essaim, N_DRONES);
    printf("[INIT]     %d drones initialisés (positions aléatoires 3D)\n\n",
           N_DRONES);

    struct timespec t0, t1, t2;

    clock_gettime(CLOCK_MONOTONIC, &t0);
    merge_sort_by_x(essaim, sort_buf, 0, N_DRONES);
    clock_gettime(CLOCK_MONOTONIC, &t1);

    double t_sort_ms = (t1.tv_sec  - t0.tv_sec) * 1000.0
                     + (t1.tv_nsec - t0.tv_nsec) / 1.0e6;
    printf("[TRI]      Merge Sort par X terminé en %.3f ms\n", t_sort_ms);

    ClosestPair result = closest_pair_rec(essaim, N_DRONES, strip, strip_tmp);
    clock_gettime(CLOCK_MONOTONIC, &t2);

    double t_dc_ms    = (t2.tv_sec  - t1.tv_sec) * 1000.0
                      + (t2.tv_nsec - t1.tv_nsec) / 1.0e6;
    double t_total_ms = t_sort_ms + t_dc_ms;

    printf("║                   RÉSULTAT — ALERTE COLLISION               ║\n");
    printf("║  Drone A  : ID=%-6d  Pos(%.1f, %.1f, %.1f) m\n",
           result.id_a,
           result.drone_a->x, result.drone_a->y, result.drone_a->z);
    printf("║  Drone B  : ID=%-6d  Pos(%.1f, %.1f, %.1f) m\n",
           result.id_b,
           result.drone_b->x, result.drone_b->y, result.drone_b->z);
    printf("║  Distance : %.6f mètres                              \n",
           result.distance);
    printf("║                   MÉTRIQUES DE PERFORMANCE                  ║\n");
  
    printf("║  Tri Merge Sort   [O(n log n)]   : %8.3f ms             \n",
           t_sort_ms);
    printf("║  D&C Closest Pair [O(n log²n)]   : %8.3f ms             \n",
           t_dc_ms);
    printf("║  TEMPS TOTAL                     : %8.3f ms             \n",
           t_total_ms);
    

    long long ops_naive   = (long long)N_DRONES * (N_DRONES - 1) / 2;
    long long ops_dc_est  = (long long)(N_DRONES
                          * (int)(log2(N_DRONES) * log2(N_DRONES)));
    printf("║  Opérations naïves O(n²)         : %10lld              \n",
           ops_naive);
    printf("║  Opérations D&C  O(n log²n) ≈    : %10lld              \n",
           ops_dc_est);
    printf("║  Facteur d'accélération ≈         :    x%-6lld             \n",
           ops_naive / (ops_dc_est + 1));
    

    int valid = validate_sample(essaim, N_DRONES, 500, &result);
    printf("\n[VALIDATION] Échantillon 500 drones : %s\n",
           valid ? "COHÉRENT ✓" : "ANOMALIE DÉTECTÉE ✗");

    free(strip_tmp);
    free(strip);
    free(sort_buf);
    free(essaim);

    printf("[MÉMOIRE]  Toutes les ressources libérées. Aucune fuite.\n\n");
    return EXIT_SUCCESS;
}