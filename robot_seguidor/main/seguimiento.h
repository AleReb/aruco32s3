#pragma once

#include <stdint.h>

#include "apriltag.h"

typedef enum {
    DETENIDO,
    AVANZAR,
    ALINEAR_IZQUIERDA,
    ALINEAR_DERECHA,
    BUSCAR_IZQUIERDA,
    BUSCAR_DERECHA,
} movimiento_t;

typedef struct {
    movimiento_t movimiento;
    int izquierdo;
    int derecho;
    unsigned duracion_ms;
    float lado_px;
} mando_t;

typedef struct {
    uint16_t avance_ms;
    uint16_t giro_ms;
    uint16_t pausa_ms;
} ajuste_robot_t;

typedef struct {
    int objetivo_id;          // -1 hasta la primera lectura
    unsigned ausentes;
    unsigned paso_busqueda;
    bool parada_cerca;
    bool perdida_cerca;
} seguimiento_t;

mando_t decidir_movimiento(seguimiento_t *estado, const zarray_t *detecciones, const ajuste_robot_t *ajuste);
