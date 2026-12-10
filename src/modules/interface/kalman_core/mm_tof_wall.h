/**
 * Measurement model: perpendicular distance from the body origin to a fixed
 * vertical wall, measured by the VL53L8CX multizone ToF deck (PCA/RANSAC
 * plane fit). Producer: src/deck/drivers/src/tof_ekf.c.
 */
#pragma once

#include "kalman_core.h"

// Scalar update of X/Y with the distance to one wall plane.
void kalmanCoreUpdateWithTofWall(kalmanCoreData_t *this, const tofWallMeasurement_t *wall);

// Number of wall updates applied / rejected by the innovation gate (since boot).
uint32_t mmTofWallGetAcceptedCount(void);
uint32_t mmTofWallGetRejectedCount(void);
