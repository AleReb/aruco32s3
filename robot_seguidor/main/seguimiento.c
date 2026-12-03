#include "seguimiento.h"

#include <math.h>

enum {
    ANCHO_IMAGEN = 320,
    BANDA_CENTRAL_PX = 20,
    DESVIO_PIVOTE_PX = 65,
    DESVIO_GIRO_COMPLETO_PX = 110,
    LADO_FRENADO_PX = 28,
    LADO_PARADA_PX = 96,
    LADO_REANUDAR_PX = 86,
    LADO_SIN_BUSQUEDA_PX = 76,
    PASOS_POR_LADO = 4,
};

// El área proyectada permite comparar tamaños incluso con el marcador rotado.
static double area_px2(const apriltag_detection_t *d)
{
    double ax = d->p[2][0] - d->p[0][0], ay = d->p[2][1] - d->p[0][1];
    double bx = d->p[3][0] - d->p[1][0], by = d->p[3][1] - d->p[1][1];
    return 0.5 * fabs(ax * by - ay * bx);
}

mando_t decidir_movimiento(seguimiento_t *estado, const zarray_t *detecciones, const ajuste_robot_t *ajuste)
{
    const apriltag_detection_t *mejor = NULL;
    double mayor_area = 0;
    for (int i = 0; i < zarray_size(detecciones); ++i) {
        apriltag_detection_t *d;
        zarray_get(detecciones, i, &d);
        if (d->hamming != 0 && d->decision_margin < 20.0f) continue;
        bool preferido = d->id == estado->objetivo_id;
        bool conservado = mejor && mejor->id == estado->objetivo_id;
        double area = area_px2(d);
        if (!mejor || (preferido && !conservado) || (preferido == conservado && area > mayor_area)) {
            mejor = d;
            mayor_area = area;
        }
    }
    if (mejor) {
        const float lado = sqrtf((float)mayor_area);
        const bool mismo_id = estado->objetivo_id == mejor->id;
        estado->objetivo_id = mejor->id;
        estado->ausentes = 0;
        estado->paso_busqueda = 0;
        estado->parada_cerca = lado >= LADO_PARADA_PX ||
                              (mismo_id && estado->parada_cerca && lado >= LADO_REANUDAR_PX);
        estado->perdida_cerca = lado >= LADO_SIN_BUSQUEDA_PX;
        if (estado->parada_cerca) return (mando_t){.lado_px = lado};

        const float error = (float)mejor->c[0] - ANCHO_IMAGEN / 2;
        const float desvio = fabsf(error);
        const float distancia = fminf(1.0f, (LADO_PARADA_PX - lado) / (LADO_PARADA_PX - LADO_FRENADO_PX));
        if (desvio <= BANDA_CENTRAL_PX) {
            const unsigned minimo = (ajuste->avance_ms + 1) / 2;
            return (mando_t){
                .movimiento = AVANZAR, .izquierdo = 1, .derecho = 1, .lado_px = lado,
                .duracion_ms = minimo + lroundf(distancia * distancia * (ajuste->avance_ms - minimo)),
            };
        }

        const bool izquierda = error < 0.0f;
        const int rueda_interior = desvio >= DESVIO_PIVOTE_PX ? -1 : 0;
        const float giro = fminf(1.0f, (desvio - BANDA_CENTRAL_PX) /
                                      (DESVIO_GIRO_COMPLETO_PX - BANDA_CENTRAL_PX));
        const unsigned minimo = (2 * ajuste->giro_ms + 2) / 3;
        return (mando_t){
            .movimiento = izquierda ? ALINEAR_IZQUIERDA : ALINEAR_DERECHA,
            .izquierdo = izquierda ? rueda_interior : 1,
            .derecho = izquierda ? 1 : rueda_interior,
            .duracion_ms = minimo + lroundf(giro * distancia * (ajuste->giro_ms - minimo)),
            .lado_px = lado,
        };
    }

    // Una imagen vacía corta inmediatamente el avance. Dos inician el barrido.
    if (estado->ausentes < 2) ++estado->ausentes;
    if (estado->ausentes < 2 || estado->perdida_cerca) return (mando_t){0};
    // Parte del centro hacia la izquierda y luego recorre el ancho completo del barrido.
    unsigned paso = estado->paso_busqueda;
    estado->paso_busqueda = (paso + 1) % (4 * PASOS_POR_LADO);
    if (paso < PASOS_POR_LADO || paso >= 3 * PASOS_POR_LADO) {
        return (mando_t){.movimiento = BUSCAR_IZQUIERDA, .izquierdo = -1, .derecho = 1,
                         .duracion_ms = ajuste->giro_ms};
    }
    return (mando_t){.movimiento = BUSCAR_DERECHA, .izquierdo = 1, .derecho = -1,
                     .duracion_ms = ajuste->giro_ms};
}
