/**
 * Measurement model: distance to a fixed vertical wall from the VL53L8CX
 * multizone ToF deck.
 *
 * The wall is the world-frame plane  n . q = offset  with a horizontal unit
 * normal n = (nx, ny, 0) pointing from the drone towards the wall. The plane
 * fit in tof_odometry.c returns the perpendicular distance from the BODY ORIGIN
 * to the plane, so for a drone at (X, Y)
 *
 *     h(x) = offset - (nx * X + ny * Y),     H = [-nx, -ny, 0, 0 ... 0]
 *
 * exactly, whatever the attitude (rotating about the body origin does not
 * change the distance from it). The wall itself (n, offset) is latched by
 * tof_ekf.c when the measurement is switched on.
 */
#include "mm_tof_wall.h"

#include <math.h>
#include "log.h"

static uint32_t acceptedCount = 0;
static uint32_t rejectedCount = 0;
static float lastInnovation = 0.0f;

void kalmanCoreUpdateWithTofWall(kalmanCoreData_t *this, const tofWallMeasurement_t *wall)
{
  float h[KC_STATE_DIM] = {0};
  arm_matrix_instance_f32 H = {1, KC_STATE_DIM, h};

  const float predicted = wall->offset - (wall->nx * this->S[KC_STATE_X] + wall->ny * this->S[KC_STATE_Y]);
  const float innovation = wall->distance - predicted;
  lastInnovation = innovation;

  if (!isfinite(innovation) || (wall->maxInnovation > 0.0f && fabsf(innovation) > wall->maxInnovation)) {
    rejectedCount++;
    return;
  }

  h[KC_STATE_X] = -wall->nx;
  h[KC_STATE_Y] = -wall->ny;
  kalmanCoreScalarUpdate(this, &H, innovation, wall->stdDev);
  acceptedCount++;
}

uint32_t mmTofWallGetAcceptedCount(void) { return acceptedCount; }
uint32_t mmTofWallGetRejectedCount(void) { return rejectedCount; }

/**
 * Wall-distance updates applied to the Kalman filter.
 */
LOG_GROUP_START(mmTofWall)
/** @brief Updates applied since boot */
LOG_ADD(LOG_UINT32, nAcc, &acceptedCount)
/** @brief Updates rejected by the innovation gate since boot */
LOG_ADD(LOG_UINT32, nRej, &rejectedCount)
/** @brief Innovation of the last wall measurement (measured - predicted) [m] */
LOG_ADD(LOG_FLOAT, innov, &lastInnovation)
LOG_GROUP_STOP(mmTofWall)
