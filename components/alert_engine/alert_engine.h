/* ====================================================================
 * alert_engine.h — Tabla de despacho de alertas (Command Table)
 *
 * Patron Command Table / Data-Driven Design (analogo a cmd_table[]):
 *   Cada regla: { nombre, predicado, bit_evento, alert_flag }
 *   Agregar alerta = agregar fila. No modificar el evaluador.
 * ==================================================================== */
#pragma once
#include "nodo2_types.h"

typedef struct {
    const char  *name;
    bool       (*condition)(const Nodo2Packet_t *pkt);
    EventBits_t  event_bit;
    uint8_t      alert_flag;
} AlertRule_t;

/* Evalua la tabla sobre pkt, publica bits, retorna alert_flag */
uint8_t AlertEngine_Evaluate(Nodo2Packet_t *pkt);
