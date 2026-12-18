#include "vl53l8cx_deck.h"

#include <inttypes.h>
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "debug.h"
#include "deck.h"
#include "led.h"
#include "log.h"
#include "param.h"
#include "static_mem.h"
#include "system.h"
#include "task.h"
#include "tof_odometry.h"
#include "tof_wall_angle.h"
#include "vl53l8cx_api.h"
/* Deck SPI and GPIO APIs */
#include "deck_constants.h"
#include "deck_digital.h"
#include "deck_spi.h"
#include "stm32f4xx_spi.h" /* For SPI_BaudRatePrescaler_* definitions */

#ifndef vl53l8cx_USE_CCM
#define vl53l8cx_USE_CCM 1
#endif
#ifndef vl53l8cx_DEFAULT_RATE_HZ
#define vl53l8cx_DEFAULT_RATE_HZ 10
#endif

/* Extern-only declarations of the ULD blobs. Must be defined exactly once elsewhere. */
#include "platform_vl53l8cx.h"
#include "vl53l8cx_buffers.h"

static TaskHandle_t g_task = NULL;
/* Per-sensor average of the valid zone distances (64 zones) [mm]. Updated in Gget_Ranging() (system.c). */
float vl53l8cxToFAvg[vl53l8cx_NUM_SENSORS] = {0};
/* Per-sensor raw distance [mm] and target_status of each of the 64 zones
 * (8x8, index = row * 8 + col). Updated in Gget_Ranging() (system.c).
 * NOTE: vl53l8cxToFStatus is not filled at the moment (commented out there). */
int16_t vl53l8cxToFDist[vl53l8cx_NUM_SENSORS][VL53L8CX_NB_ZONES] = {{0}};
uint8_t vl53l8cxToFStatus[vl53l8cx_NUM_SENSORS][VL53L8CX_NB_ZONES] = {{0}};
/* Incremented once per completed ranging sweep in Gget_Ranging() (system.c).
 * The odometry task uses it to process each frame exactly once. */
volatile uint32_t vl53l8cxFrameSeq = 0;
/* Incremented each time THIS sensor actually delivers new ranging data.
 * A sweep only reads the sensors whose interrupt fired, so without this the
 * odometry would silently re-use the previous sweep's distances. */
volatile uint32_t vl53l8cxSensorSeq[vl53l8cx_NUM_SENSORS] = {0};
/* Per-sensor timing of the latest frame, set in Gget_Ranging() (system.c). */
uint32_t vl53l8cxRdyUs[vl53l8cx_NUM_SENSORS] = {0};
uint32_t vl53l8cxPrvUs[vl53l8cx_NUM_SENSORS] = {0};
uint32_t vl53l8cxReadUs[vl53l8cx_NUM_SENSORS] = {0};
uint8_t vl53l8cxStreamCnt[vl53l8cx_NUM_SENSORS] = {0};
/* Active configuration from Kconfig (see vl53l8cx_api.h), exposed as logs. */
static const uint16_t vl53l8cxSensorMask = VL53L8CX_SENSOR_MASK;
static const uint8_t vl53l8cxActiveZones = VL53L8CX_ACTIVE_ZONES;
static const uint8_t vl53l8cxFreqHz = VL53L8CX_FREQ_HZ;
static const uint8_t vl53l8cxReadHz = VL53L8CX_READ_HZ;

/* ONE shared configuration + ONE shared results */
// NO_DMA_CCM_SAFE_ZERO_INIT static VL53L8CX_Configuration g_dev;
#ifdef vl53l8cx_USE_CCM
__attribute__((section(".ccmram")))
#endif
uint8_t ReStart[11] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
uint8_t NumRdy[11] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};



static void vl53l8cxTask(void* arg)
{
    (void)arg;
    systemWaitStart();

    /* (64-zone mode) ToF odometry (translation / yaw increment), wall-plane
     * fitting and wall-angle estimation are switched OFF: they are written
     * for the 4x4 (16-zone) geometry and would misread the 8x8 frames.
     * Re-enable only after porting tof_odometry.c / tof_wall_angle.c to 8x8.
     * While off, tofWallAngleIsValid() stays false and tofwall / tofodo logs
     * stay at their initial values. */
    // tofOdometryInit();
// #if TOF_WALL_ANGLE_ENABLED
//     tofWallAngleInit();
// #endif
    uint32_t lastSeq = vl53l8cxFrameSeq;

    while (1)
    {
        uint32_t seq = vl53l8cxFrameSeq;
        if (seq != lastSeq)
        {
            lastSeq = seq;
            // tofOdometryUpdate();
// #if TOF_WALL_ANGLE_ENABLED
//             tofWallAngleUpdate();
// #endif
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    vTaskDelete(NULL);
}

/* ===== Deck glue ===== */
static void vl53l8cxInit(DeckInfo* info)
{
    (void)info;
    /* 768 words: PCA/RANSAC/Kabsch の再帰しない呼び出し鎖で ~700B 使う */
    xTaskCreate(vl53l8cxTask, "vl53l8cx", 768, NULL, tskIDLE_PRIORITY + 2, &g_task);
}

static const DeckDriver bcVL53L8CX11 = {.name = "bcVL53L8CX11", .init = vl53l8cxInit};
DECK_DRIVER(bcVL53L8CX11);

/* ===== Logs: per-sensor averaged ToF distance [mm] ===== */
LOG_GROUP_START(vl53l8cx)
LOG_ADD(LOG_UINT16, mask, &vl53l8cxSensorMask)
LOG_ADD(LOG_UINT8, zones, &vl53l8cxActiveZones)
LOG_ADD(LOG_UINT8, freqHz, &vl53l8cxFreqHz)
LOG_ADD(LOG_UINT8, readHz, &vl53l8cxReadHz)
LOG_ADD(LOG_FLOAT, s0, &vl53l8cxToFAvg[0])
LOG_ADD(LOG_FLOAT, s1, &vl53l8cxToFAvg[1])
LOG_ADD(LOG_FLOAT, s2, &vl53l8cxToFAvg[2])
LOG_ADD(LOG_FLOAT, s3, &vl53l8cxToFAvg[3])
LOG_ADD(LOG_FLOAT, s4, &vl53l8cxToFAvg[4])
LOG_ADD(LOG_FLOAT, s5, &vl53l8cxToFAvg[5])
LOG_ADD(LOG_FLOAT, s6, &vl53l8cxToFAvg[6])
LOG_ADD(LOG_FLOAT, s7, &vl53l8cxToFAvg[7])
LOG_ADD(LOG_FLOAT, s8, &vl53l8cxToFAvg[8])
LOG_ADD(LOG_FLOAT, s9, &vl53l8cxToFAvg[9])
LOG_ADD(LOG_FLOAT, s10, &vl53l8cxToFAvg[10])
LOG_GROUP_STOP(vl53l8cx)

/* ===== Logs: per-zone raw distance [mm], 64 zones (8x8, d<row*8+col>),
 * for sensors 0, 1, 2, 5, 6, 7. For uSD use the event triggers tof64s<N>
 * (system.c) so each record is one fresh frame. ===== */
LOG_GROUP_START(vl53l8cx_s0)
LOG_ADD(LOG_INT16, d0, &vl53l8cxToFDist[0][0])
LOG_ADD(LOG_INT16, d1, &vl53l8cxToFDist[0][1])
LOG_ADD(LOG_INT16, d2, &vl53l8cxToFDist[0][2])
LOG_ADD(LOG_INT16, d3, &vl53l8cxToFDist[0][3])
LOG_ADD(LOG_INT16, d4, &vl53l8cxToFDist[0][4])
LOG_ADD(LOG_INT16, d5, &vl53l8cxToFDist[0][5])
LOG_ADD(LOG_INT16, d6, &vl53l8cxToFDist[0][6])
LOG_ADD(LOG_INT16, d7, &vl53l8cxToFDist[0][7])
LOG_ADD(LOG_INT16, d8, &vl53l8cxToFDist[0][8])
LOG_ADD(LOG_INT16, d9, &vl53l8cxToFDist[0][9])
LOG_ADD(LOG_INT16, d10, &vl53l8cxToFDist[0][10])
LOG_ADD(LOG_INT16, d11, &vl53l8cxToFDist[0][11])
LOG_ADD(LOG_INT16, d12, &vl53l8cxToFDist[0][12])
LOG_ADD(LOG_INT16, d13, &vl53l8cxToFDist[0][13])
LOG_ADD(LOG_INT16, d14, &vl53l8cxToFDist[0][14])
LOG_ADD(LOG_INT16, d15, &vl53l8cxToFDist[0][15])
LOG_ADD(LOG_INT16, d16, &vl53l8cxToFDist[0][16])
LOG_ADD(LOG_INT16, d17, &vl53l8cxToFDist[0][17])
LOG_ADD(LOG_INT16, d18, &vl53l8cxToFDist[0][18])
LOG_ADD(LOG_INT16, d19, &vl53l8cxToFDist[0][19])
LOG_ADD(LOG_INT16, d20, &vl53l8cxToFDist[0][20])
LOG_ADD(LOG_INT16, d21, &vl53l8cxToFDist[0][21])
LOG_ADD(LOG_INT16, d22, &vl53l8cxToFDist[0][22])
LOG_ADD(LOG_INT16, d23, &vl53l8cxToFDist[0][23])
LOG_ADD(LOG_INT16, d24, &vl53l8cxToFDist[0][24])
LOG_ADD(LOG_INT16, d25, &vl53l8cxToFDist[0][25])
LOG_ADD(LOG_INT16, d26, &vl53l8cxToFDist[0][26])
LOG_ADD(LOG_INT16, d27, &vl53l8cxToFDist[0][27])
LOG_ADD(LOG_INT16, d28, &vl53l8cxToFDist[0][28])
LOG_ADD(LOG_INT16, d29, &vl53l8cxToFDist[0][29])
LOG_ADD(LOG_INT16, d30, &vl53l8cxToFDist[0][30])
LOG_ADD(LOG_INT16, d31, &vl53l8cxToFDist[0][31])
LOG_ADD(LOG_INT16, d32, &vl53l8cxToFDist[0][32])
LOG_ADD(LOG_INT16, d33, &vl53l8cxToFDist[0][33])
LOG_ADD(LOG_INT16, d34, &vl53l8cxToFDist[0][34])
LOG_ADD(LOG_INT16, d35, &vl53l8cxToFDist[0][35])
LOG_ADD(LOG_INT16, d36, &vl53l8cxToFDist[0][36])
LOG_ADD(LOG_INT16, d37, &vl53l8cxToFDist[0][37])
LOG_ADD(LOG_INT16, d38, &vl53l8cxToFDist[0][38])
LOG_ADD(LOG_INT16, d39, &vl53l8cxToFDist[0][39])
LOG_ADD(LOG_INT16, d40, &vl53l8cxToFDist[0][40])
LOG_ADD(LOG_INT16, d41, &vl53l8cxToFDist[0][41])
LOG_ADD(LOG_INT16, d42, &vl53l8cxToFDist[0][42])
LOG_ADD(LOG_INT16, d43, &vl53l8cxToFDist[0][43])
LOG_ADD(LOG_INT16, d44, &vl53l8cxToFDist[0][44])
LOG_ADD(LOG_INT16, d45, &vl53l8cxToFDist[0][45])
LOG_ADD(LOG_INT16, d46, &vl53l8cxToFDist[0][46])
LOG_ADD(LOG_INT16, d47, &vl53l8cxToFDist[0][47])
LOG_ADD(LOG_INT16, d48, &vl53l8cxToFDist[0][48])
LOG_ADD(LOG_INT16, d49, &vl53l8cxToFDist[0][49])
LOG_ADD(LOG_INT16, d50, &vl53l8cxToFDist[0][50])
LOG_ADD(LOG_INT16, d51, &vl53l8cxToFDist[0][51])
LOG_ADD(LOG_INT16, d52, &vl53l8cxToFDist[0][52])
LOG_ADD(LOG_INT16, d53, &vl53l8cxToFDist[0][53])
LOG_ADD(LOG_INT16, d54, &vl53l8cxToFDist[0][54])
LOG_ADD(LOG_INT16, d55, &vl53l8cxToFDist[0][55])
LOG_ADD(LOG_INT16, d56, &vl53l8cxToFDist[0][56])
LOG_ADD(LOG_INT16, d57, &vl53l8cxToFDist[0][57])
LOG_ADD(LOG_INT16, d58, &vl53l8cxToFDist[0][58])
LOG_ADD(LOG_INT16, d59, &vl53l8cxToFDist[0][59])
LOG_ADD(LOG_INT16, d60, &vl53l8cxToFDist[0][60])
LOG_ADD(LOG_INT16, d61, &vl53l8cxToFDist[0][61])
LOG_ADD(LOG_INT16, d62, &vl53l8cxToFDist[0][62])
LOG_ADD(LOG_INT16, d63, &vl53l8cxToFDist[0][63])
LOG_GROUP_STOP(vl53l8cx_s0)

LOG_GROUP_START(vl53l8cx_s1)
LOG_ADD(LOG_INT16, d0, &vl53l8cxToFDist[1][0])
LOG_ADD(LOG_INT16, d1, &vl53l8cxToFDist[1][1])
LOG_ADD(LOG_INT16, d2, &vl53l8cxToFDist[1][2])
LOG_ADD(LOG_INT16, d3, &vl53l8cxToFDist[1][3])
LOG_ADD(LOG_INT16, d4, &vl53l8cxToFDist[1][4])
LOG_ADD(LOG_INT16, d5, &vl53l8cxToFDist[1][5])
LOG_ADD(LOG_INT16, d6, &vl53l8cxToFDist[1][6])
LOG_ADD(LOG_INT16, d7, &vl53l8cxToFDist[1][7])
LOG_ADD(LOG_INT16, d8, &vl53l8cxToFDist[1][8])
LOG_ADD(LOG_INT16, d9, &vl53l8cxToFDist[1][9])
LOG_ADD(LOG_INT16, d10, &vl53l8cxToFDist[1][10])
LOG_ADD(LOG_INT16, d11, &vl53l8cxToFDist[1][11])
LOG_ADD(LOG_INT16, d12, &vl53l8cxToFDist[1][12])
LOG_ADD(LOG_INT16, d13, &vl53l8cxToFDist[1][13])
LOG_ADD(LOG_INT16, d14, &vl53l8cxToFDist[1][14])
LOG_ADD(LOG_INT16, d15, &vl53l8cxToFDist[1][15])
LOG_ADD(LOG_INT16, d16, &vl53l8cxToFDist[1][16])
LOG_ADD(LOG_INT16, d17, &vl53l8cxToFDist[1][17])
LOG_ADD(LOG_INT16, d18, &vl53l8cxToFDist[1][18])
LOG_ADD(LOG_INT16, d19, &vl53l8cxToFDist[1][19])
LOG_ADD(LOG_INT16, d20, &vl53l8cxToFDist[1][20])
LOG_ADD(LOG_INT16, d21, &vl53l8cxToFDist[1][21])
LOG_ADD(LOG_INT16, d22, &vl53l8cxToFDist[1][22])
LOG_ADD(LOG_INT16, d23, &vl53l8cxToFDist[1][23])
LOG_ADD(LOG_INT16, d24, &vl53l8cxToFDist[1][24])
LOG_ADD(LOG_INT16, d25, &vl53l8cxToFDist[1][25])
LOG_ADD(LOG_INT16, d26, &vl53l8cxToFDist[1][26])
LOG_ADD(LOG_INT16, d27, &vl53l8cxToFDist[1][27])
LOG_ADD(LOG_INT16, d28, &vl53l8cxToFDist[1][28])
LOG_ADD(LOG_INT16, d29, &vl53l8cxToFDist[1][29])
LOG_ADD(LOG_INT16, d30, &vl53l8cxToFDist[1][30])
LOG_ADD(LOG_INT16, d31, &vl53l8cxToFDist[1][31])
LOG_ADD(LOG_INT16, d32, &vl53l8cxToFDist[1][32])
LOG_ADD(LOG_INT16, d33, &vl53l8cxToFDist[1][33])
LOG_ADD(LOG_INT16, d34, &vl53l8cxToFDist[1][34])
LOG_ADD(LOG_INT16, d35, &vl53l8cxToFDist[1][35])
LOG_ADD(LOG_INT16, d36, &vl53l8cxToFDist[1][36])
LOG_ADD(LOG_INT16, d37, &vl53l8cxToFDist[1][37])
LOG_ADD(LOG_INT16, d38, &vl53l8cxToFDist[1][38])
LOG_ADD(LOG_INT16, d39, &vl53l8cxToFDist[1][39])
LOG_ADD(LOG_INT16, d40, &vl53l8cxToFDist[1][40])
LOG_ADD(LOG_INT16, d41, &vl53l8cxToFDist[1][41])
LOG_ADD(LOG_INT16, d42, &vl53l8cxToFDist[1][42])
LOG_ADD(LOG_INT16, d43, &vl53l8cxToFDist[1][43])
LOG_ADD(LOG_INT16, d44, &vl53l8cxToFDist[1][44])
LOG_ADD(LOG_INT16, d45, &vl53l8cxToFDist[1][45])
LOG_ADD(LOG_INT16, d46, &vl53l8cxToFDist[1][46])
LOG_ADD(LOG_INT16, d47, &vl53l8cxToFDist[1][47])
LOG_ADD(LOG_INT16, d48, &vl53l8cxToFDist[1][48])
LOG_ADD(LOG_INT16, d49, &vl53l8cxToFDist[1][49])
LOG_ADD(LOG_INT16, d50, &vl53l8cxToFDist[1][50])
LOG_ADD(LOG_INT16, d51, &vl53l8cxToFDist[1][51])
LOG_ADD(LOG_INT16, d52, &vl53l8cxToFDist[1][52])
LOG_ADD(LOG_INT16, d53, &vl53l8cxToFDist[1][53])
LOG_ADD(LOG_INT16, d54, &vl53l8cxToFDist[1][54])
LOG_ADD(LOG_INT16, d55, &vl53l8cxToFDist[1][55])
LOG_ADD(LOG_INT16, d56, &vl53l8cxToFDist[1][56])
LOG_ADD(LOG_INT16, d57, &vl53l8cxToFDist[1][57])
LOG_ADD(LOG_INT16, d58, &vl53l8cxToFDist[1][58])
LOG_ADD(LOG_INT16, d59, &vl53l8cxToFDist[1][59])
LOG_ADD(LOG_INT16, d60, &vl53l8cxToFDist[1][60])
LOG_ADD(LOG_INT16, d61, &vl53l8cxToFDist[1][61])
LOG_ADD(LOG_INT16, d62, &vl53l8cxToFDist[1][62])
LOG_ADD(LOG_INT16, d63, &vl53l8cxToFDist[1][63])
LOG_GROUP_STOP(vl53l8cx_s1)

LOG_GROUP_START(vl53l8cx_s2)
LOG_ADD(LOG_INT16, d0, &vl53l8cxToFDist[2][0])
LOG_ADD(LOG_INT16, d1, &vl53l8cxToFDist[2][1])
LOG_ADD(LOG_INT16, d2, &vl53l8cxToFDist[2][2])
LOG_ADD(LOG_INT16, d3, &vl53l8cxToFDist[2][3])
LOG_ADD(LOG_INT16, d4, &vl53l8cxToFDist[2][4])
LOG_ADD(LOG_INT16, d5, &vl53l8cxToFDist[2][5])
LOG_ADD(LOG_INT16, d6, &vl53l8cxToFDist[2][6])
LOG_ADD(LOG_INT16, d7, &vl53l8cxToFDist[2][7])
LOG_ADD(LOG_INT16, d8, &vl53l8cxToFDist[2][8])
LOG_ADD(LOG_INT16, d9, &vl53l8cxToFDist[2][9])
LOG_ADD(LOG_INT16, d10, &vl53l8cxToFDist[2][10])
LOG_ADD(LOG_INT16, d11, &vl53l8cxToFDist[2][11])
LOG_ADD(LOG_INT16, d12, &vl53l8cxToFDist[2][12])
LOG_ADD(LOG_INT16, d13, &vl53l8cxToFDist[2][13])
LOG_ADD(LOG_INT16, d14, &vl53l8cxToFDist[2][14])
LOG_ADD(LOG_INT16, d15, &vl53l8cxToFDist[2][15])
LOG_ADD(LOG_INT16, d16, &vl53l8cxToFDist[2][16])
LOG_ADD(LOG_INT16, d17, &vl53l8cxToFDist[2][17])
LOG_ADD(LOG_INT16, d18, &vl53l8cxToFDist[2][18])
LOG_ADD(LOG_INT16, d19, &vl53l8cxToFDist[2][19])
LOG_ADD(LOG_INT16, d20, &vl53l8cxToFDist[2][20])
LOG_ADD(LOG_INT16, d21, &vl53l8cxToFDist[2][21])
LOG_ADD(LOG_INT16, d22, &vl53l8cxToFDist[2][22])
LOG_ADD(LOG_INT16, d23, &vl53l8cxToFDist[2][23])
LOG_ADD(LOG_INT16, d24, &vl53l8cxToFDist[2][24])
LOG_ADD(LOG_INT16, d25, &vl53l8cxToFDist[2][25])
LOG_ADD(LOG_INT16, d26, &vl53l8cxToFDist[2][26])
LOG_ADD(LOG_INT16, d27, &vl53l8cxToFDist[2][27])
LOG_ADD(LOG_INT16, d28, &vl53l8cxToFDist[2][28])
LOG_ADD(LOG_INT16, d29, &vl53l8cxToFDist[2][29])
LOG_ADD(LOG_INT16, d30, &vl53l8cxToFDist[2][30])
LOG_ADD(LOG_INT16, d31, &vl53l8cxToFDist[2][31])
LOG_ADD(LOG_INT16, d32, &vl53l8cxToFDist[2][32])
LOG_ADD(LOG_INT16, d33, &vl53l8cxToFDist[2][33])
LOG_ADD(LOG_INT16, d34, &vl53l8cxToFDist[2][34])
LOG_ADD(LOG_INT16, d35, &vl53l8cxToFDist[2][35])
LOG_ADD(LOG_INT16, d36, &vl53l8cxToFDist[2][36])
LOG_ADD(LOG_INT16, d37, &vl53l8cxToFDist[2][37])
LOG_ADD(LOG_INT16, d38, &vl53l8cxToFDist[2][38])
LOG_ADD(LOG_INT16, d39, &vl53l8cxToFDist[2][39])
LOG_ADD(LOG_INT16, d40, &vl53l8cxToFDist[2][40])
LOG_ADD(LOG_INT16, d41, &vl53l8cxToFDist[2][41])
LOG_ADD(LOG_INT16, d42, &vl53l8cxToFDist[2][42])
LOG_ADD(LOG_INT16, d43, &vl53l8cxToFDist[2][43])
LOG_ADD(LOG_INT16, d44, &vl53l8cxToFDist[2][44])
LOG_ADD(LOG_INT16, d45, &vl53l8cxToFDist[2][45])
LOG_ADD(LOG_INT16, d46, &vl53l8cxToFDist[2][46])
LOG_ADD(LOG_INT16, d47, &vl53l8cxToFDist[2][47])
LOG_ADD(LOG_INT16, d48, &vl53l8cxToFDist[2][48])
LOG_ADD(LOG_INT16, d49, &vl53l8cxToFDist[2][49])
LOG_ADD(LOG_INT16, d50, &vl53l8cxToFDist[2][50])
LOG_ADD(LOG_INT16, d51, &vl53l8cxToFDist[2][51])
LOG_ADD(LOG_INT16, d52, &vl53l8cxToFDist[2][52])
LOG_ADD(LOG_INT16, d53, &vl53l8cxToFDist[2][53])
LOG_ADD(LOG_INT16, d54, &vl53l8cxToFDist[2][54])
LOG_ADD(LOG_INT16, d55, &vl53l8cxToFDist[2][55])
LOG_ADD(LOG_INT16, d56, &vl53l8cxToFDist[2][56])
LOG_ADD(LOG_INT16, d57, &vl53l8cxToFDist[2][57])
LOG_ADD(LOG_INT16, d58, &vl53l8cxToFDist[2][58])
LOG_ADD(LOG_INT16, d59, &vl53l8cxToFDist[2][59])
LOG_ADD(LOG_INT16, d60, &vl53l8cxToFDist[2][60])
LOG_ADD(LOG_INT16, d61, &vl53l8cxToFDist[2][61])
LOG_ADD(LOG_INT16, d62, &vl53l8cxToFDist[2][62])
LOG_ADD(LOG_INT16, d63, &vl53l8cxToFDist[2][63])
LOG_GROUP_STOP(vl53l8cx_s2)

LOG_GROUP_START(vl53l8cx_s5)
LOG_ADD(LOG_INT16, d0, &vl53l8cxToFDist[5][0])
LOG_ADD(LOG_INT16, d1, &vl53l8cxToFDist[5][1])
LOG_ADD(LOG_INT16, d2, &vl53l8cxToFDist[5][2])
LOG_ADD(LOG_INT16, d3, &vl53l8cxToFDist[5][3])
LOG_ADD(LOG_INT16, d4, &vl53l8cxToFDist[5][4])
LOG_ADD(LOG_INT16, d5, &vl53l8cxToFDist[5][5])
LOG_ADD(LOG_INT16, d6, &vl53l8cxToFDist[5][6])
LOG_ADD(LOG_INT16, d7, &vl53l8cxToFDist[5][7])
LOG_ADD(LOG_INT16, d8, &vl53l8cxToFDist[5][8])
LOG_ADD(LOG_INT16, d9, &vl53l8cxToFDist[5][9])
LOG_ADD(LOG_INT16, d10, &vl53l8cxToFDist[5][10])
LOG_ADD(LOG_INT16, d11, &vl53l8cxToFDist[5][11])
LOG_ADD(LOG_INT16, d12, &vl53l8cxToFDist[5][12])
LOG_ADD(LOG_INT16, d13, &vl53l8cxToFDist[5][13])
LOG_ADD(LOG_INT16, d14, &vl53l8cxToFDist[5][14])
LOG_ADD(LOG_INT16, d15, &vl53l8cxToFDist[5][15])
LOG_ADD(LOG_INT16, d16, &vl53l8cxToFDist[5][16])
LOG_ADD(LOG_INT16, d17, &vl53l8cxToFDist[5][17])
LOG_ADD(LOG_INT16, d18, &vl53l8cxToFDist[5][18])
LOG_ADD(LOG_INT16, d19, &vl53l8cxToFDist[5][19])
LOG_ADD(LOG_INT16, d20, &vl53l8cxToFDist[5][20])
LOG_ADD(LOG_INT16, d21, &vl53l8cxToFDist[5][21])
LOG_ADD(LOG_INT16, d22, &vl53l8cxToFDist[5][22])
LOG_ADD(LOG_INT16, d23, &vl53l8cxToFDist[5][23])
LOG_ADD(LOG_INT16, d24, &vl53l8cxToFDist[5][24])
LOG_ADD(LOG_INT16, d25, &vl53l8cxToFDist[5][25])
LOG_ADD(LOG_INT16, d26, &vl53l8cxToFDist[5][26])
LOG_ADD(LOG_INT16, d27, &vl53l8cxToFDist[5][27])
LOG_ADD(LOG_INT16, d28, &vl53l8cxToFDist[5][28])
LOG_ADD(LOG_INT16, d29, &vl53l8cxToFDist[5][29])
LOG_ADD(LOG_INT16, d30, &vl53l8cxToFDist[5][30])
LOG_ADD(LOG_INT16, d31, &vl53l8cxToFDist[5][31])
LOG_ADD(LOG_INT16, d32, &vl53l8cxToFDist[5][32])
LOG_ADD(LOG_INT16, d33, &vl53l8cxToFDist[5][33])
LOG_ADD(LOG_INT16, d34, &vl53l8cxToFDist[5][34])
LOG_ADD(LOG_INT16, d35, &vl53l8cxToFDist[5][35])
LOG_ADD(LOG_INT16, d36, &vl53l8cxToFDist[5][36])
LOG_ADD(LOG_INT16, d37, &vl53l8cxToFDist[5][37])
LOG_ADD(LOG_INT16, d38, &vl53l8cxToFDist[5][38])
LOG_ADD(LOG_INT16, d39, &vl53l8cxToFDist[5][39])
LOG_ADD(LOG_INT16, d40, &vl53l8cxToFDist[5][40])
LOG_ADD(LOG_INT16, d41, &vl53l8cxToFDist[5][41])
LOG_ADD(LOG_INT16, d42, &vl53l8cxToFDist[5][42])
LOG_ADD(LOG_INT16, d43, &vl53l8cxToFDist[5][43])
LOG_ADD(LOG_INT16, d44, &vl53l8cxToFDist[5][44])
LOG_ADD(LOG_INT16, d45, &vl53l8cxToFDist[5][45])
LOG_ADD(LOG_INT16, d46, &vl53l8cxToFDist[5][46])
LOG_ADD(LOG_INT16, d47, &vl53l8cxToFDist[5][47])
LOG_ADD(LOG_INT16, d48, &vl53l8cxToFDist[5][48])
LOG_ADD(LOG_INT16, d49, &vl53l8cxToFDist[5][49])
LOG_ADD(LOG_INT16, d50, &vl53l8cxToFDist[5][50])
LOG_ADD(LOG_INT16, d51, &vl53l8cxToFDist[5][51])
LOG_ADD(LOG_INT16, d52, &vl53l8cxToFDist[5][52])
LOG_ADD(LOG_INT16, d53, &vl53l8cxToFDist[5][53])
LOG_ADD(LOG_INT16, d54, &vl53l8cxToFDist[5][54])
LOG_ADD(LOG_INT16, d55, &vl53l8cxToFDist[5][55])
LOG_ADD(LOG_INT16, d56, &vl53l8cxToFDist[5][56])
LOG_ADD(LOG_INT16, d57, &vl53l8cxToFDist[5][57])
LOG_ADD(LOG_INT16, d58, &vl53l8cxToFDist[5][58])
LOG_ADD(LOG_INT16, d59, &vl53l8cxToFDist[5][59])
LOG_ADD(LOG_INT16, d60, &vl53l8cxToFDist[5][60])
LOG_ADD(LOG_INT16, d61, &vl53l8cxToFDist[5][61])
LOG_ADD(LOG_INT16, d62, &vl53l8cxToFDist[5][62])
LOG_ADD(LOG_INT16, d63, &vl53l8cxToFDist[5][63])
LOG_GROUP_STOP(vl53l8cx_s5)

LOG_GROUP_START(vl53l8cx_s6)
LOG_ADD(LOG_INT16, d0, &vl53l8cxToFDist[6][0])
LOG_ADD(LOG_INT16, d1, &vl53l8cxToFDist[6][1])
LOG_ADD(LOG_INT16, d2, &vl53l8cxToFDist[6][2])
LOG_ADD(LOG_INT16, d3, &vl53l8cxToFDist[6][3])
LOG_ADD(LOG_INT16, d4, &vl53l8cxToFDist[6][4])
LOG_ADD(LOG_INT16, d5, &vl53l8cxToFDist[6][5])
LOG_ADD(LOG_INT16, d6, &vl53l8cxToFDist[6][6])
LOG_ADD(LOG_INT16, d7, &vl53l8cxToFDist[6][7])
LOG_ADD(LOG_INT16, d8, &vl53l8cxToFDist[6][8])
LOG_ADD(LOG_INT16, d9, &vl53l8cxToFDist[6][9])
LOG_ADD(LOG_INT16, d10, &vl53l8cxToFDist[6][10])
LOG_ADD(LOG_INT16, d11, &vl53l8cxToFDist[6][11])
LOG_ADD(LOG_INT16, d12, &vl53l8cxToFDist[6][12])
LOG_ADD(LOG_INT16, d13, &vl53l8cxToFDist[6][13])
LOG_ADD(LOG_INT16, d14, &vl53l8cxToFDist[6][14])
LOG_ADD(LOG_INT16, d15, &vl53l8cxToFDist[6][15])
LOG_ADD(LOG_INT16, d16, &vl53l8cxToFDist[6][16])
LOG_ADD(LOG_INT16, d17, &vl53l8cxToFDist[6][17])
LOG_ADD(LOG_INT16, d18, &vl53l8cxToFDist[6][18])
LOG_ADD(LOG_INT16, d19, &vl53l8cxToFDist[6][19])
LOG_ADD(LOG_INT16, d20, &vl53l8cxToFDist[6][20])
LOG_ADD(LOG_INT16, d21, &vl53l8cxToFDist[6][21])
LOG_ADD(LOG_INT16, d22, &vl53l8cxToFDist[6][22])
LOG_ADD(LOG_INT16, d23, &vl53l8cxToFDist[6][23])
LOG_ADD(LOG_INT16, d24, &vl53l8cxToFDist[6][24])
LOG_ADD(LOG_INT16, d25, &vl53l8cxToFDist[6][25])
LOG_ADD(LOG_INT16, d26, &vl53l8cxToFDist[6][26])
LOG_ADD(LOG_INT16, d27, &vl53l8cxToFDist[6][27])
LOG_ADD(LOG_INT16, d28, &vl53l8cxToFDist[6][28])
LOG_ADD(LOG_INT16, d29, &vl53l8cxToFDist[6][29])
LOG_ADD(LOG_INT16, d30, &vl53l8cxToFDist[6][30])
LOG_ADD(LOG_INT16, d31, &vl53l8cxToFDist[6][31])
LOG_ADD(LOG_INT16, d32, &vl53l8cxToFDist[6][32])
LOG_ADD(LOG_INT16, d33, &vl53l8cxToFDist[6][33])
LOG_ADD(LOG_INT16, d34, &vl53l8cxToFDist[6][34])
LOG_ADD(LOG_INT16, d35, &vl53l8cxToFDist[6][35])
LOG_ADD(LOG_INT16, d36, &vl53l8cxToFDist[6][36])
LOG_ADD(LOG_INT16, d37, &vl53l8cxToFDist[6][37])
LOG_ADD(LOG_INT16, d38, &vl53l8cxToFDist[6][38])
LOG_ADD(LOG_INT16, d39, &vl53l8cxToFDist[6][39])
LOG_ADD(LOG_INT16, d40, &vl53l8cxToFDist[6][40])
LOG_ADD(LOG_INT16, d41, &vl53l8cxToFDist[6][41])
LOG_ADD(LOG_INT16, d42, &vl53l8cxToFDist[6][42])
LOG_ADD(LOG_INT16, d43, &vl53l8cxToFDist[6][43])
LOG_ADD(LOG_INT16, d44, &vl53l8cxToFDist[6][44])
LOG_ADD(LOG_INT16, d45, &vl53l8cxToFDist[6][45])
LOG_ADD(LOG_INT16, d46, &vl53l8cxToFDist[6][46])
LOG_ADD(LOG_INT16, d47, &vl53l8cxToFDist[6][47])
LOG_ADD(LOG_INT16, d48, &vl53l8cxToFDist[6][48])
LOG_ADD(LOG_INT16, d49, &vl53l8cxToFDist[6][49])
LOG_ADD(LOG_INT16, d50, &vl53l8cxToFDist[6][50])
LOG_ADD(LOG_INT16, d51, &vl53l8cxToFDist[6][51])
LOG_ADD(LOG_INT16, d52, &vl53l8cxToFDist[6][52])
LOG_ADD(LOG_INT16, d53, &vl53l8cxToFDist[6][53])
LOG_ADD(LOG_INT16, d54, &vl53l8cxToFDist[6][54])
LOG_ADD(LOG_INT16, d55, &vl53l8cxToFDist[6][55])
LOG_ADD(LOG_INT16, d56, &vl53l8cxToFDist[6][56])
LOG_ADD(LOG_INT16, d57, &vl53l8cxToFDist[6][57])
LOG_ADD(LOG_INT16, d58, &vl53l8cxToFDist[6][58])
LOG_ADD(LOG_INT16, d59, &vl53l8cxToFDist[6][59])
LOG_ADD(LOG_INT16, d60, &vl53l8cxToFDist[6][60])
LOG_ADD(LOG_INT16, d61, &vl53l8cxToFDist[6][61])
LOG_ADD(LOG_INT16, d62, &vl53l8cxToFDist[6][62])
LOG_ADD(LOG_INT16, d63, &vl53l8cxToFDist[6][63])
LOG_GROUP_STOP(vl53l8cx_s6)

LOG_GROUP_START(vl53l8cx_s7)
LOG_ADD(LOG_INT16, d0, &vl53l8cxToFDist[7][0])
LOG_ADD(LOG_INT16, d1, &vl53l8cxToFDist[7][1])
LOG_ADD(LOG_INT16, d2, &vl53l8cxToFDist[7][2])
LOG_ADD(LOG_INT16, d3, &vl53l8cxToFDist[7][3])
LOG_ADD(LOG_INT16, d4, &vl53l8cxToFDist[7][4])
LOG_ADD(LOG_INT16, d5, &vl53l8cxToFDist[7][5])
LOG_ADD(LOG_INT16, d6, &vl53l8cxToFDist[7][6])
LOG_ADD(LOG_INT16, d7, &vl53l8cxToFDist[7][7])
LOG_ADD(LOG_INT16, d8, &vl53l8cxToFDist[7][8])
LOG_ADD(LOG_INT16, d9, &vl53l8cxToFDist[7][9])
LOG_ADD(LOG_INT16, d10, &vl53l8cxToFDist[7][10])
LOG_ADD(LOG_INT16, d11, &vl53l8cxToFDist[7][11])
LOG_ADD(LOG_INT16, d12, &vl53l8cxToFDist[7][12])
LOG_ADD(LOG_INT16, d13, &vl53l8cxToFDist[7][13])
LOG_ADD(LOG_INT16, d14, &vl53l8cxToFDist[7][14])
LOG_ADD(LOG_INT16, d15, &vl53l8cxToFDist[7][15])
LOG_ADD(LOG_INT16, d16, &vl53l8cxToFDist[7][16])
LOG_ADD(LOG_INT16, d17, &vl53l8cxToFDist[7][17])
LOG_ADD(LOG_INT16, d18, &vl53l8cxToFDist[7][18])
LOG_ADD(LOG_INT16, d19, &vl53l8cxToFDist[7][19])
LOG_ADD(LOG_INT16, d20, &vl53l8cxToFDist[7][20])
LOG_ADD(LOG_INT16, d21, &vl53l8cxToFDist[7][21])
LOG_ADD(LOG_INT16, d22, &vl53l8cxToFDist[7][22])
LOG_ADD(LOG_INT16, d23, &vl53l8cxToFDist[7][23])
LOG_ADD(LOG_INT16, d24, &vl53l8cxToFDist[7][24])
LOG_ADD(LOG_INT16, d25, &vl53l8cxToFDist[7][25])
LOG_ADD(LOG_INT16, d26, &vl53l8cxToFDist[7][26])
LOG_ADD(LOG_INT16, d27, &vl53l8cxToFDist[7][27])
LOG_ADD(LOG_INT16, d28, &vl53l8cxToFDist[7][28])
LOG_ADD(LOG_INT16, d29, &vl53l8cxToFDist[7][29])
LOG_ADD(LOG_INT16, d30, &vl53l8cxToFDist[7][30])
LOG_ADD(LOG_INT16, d31, &vl53l8cxToFDist[7][31])
LOG_ADD(LOG_INT16, d32, &vl53l8cxToFDist[7][32])
LOG_ADD(LOG_INT16, d33, &vl53l8cxToFDist[7][33])
LOG_ADD(LOG_INT16, d34, &vl53l8cxToFDist[7][34])
LOG_ADD(LOG_INT16, d35, &vl53l8cxToFDist[7][35])
LOG_ADD(LOG_INT16, d36, &vl53l8cxToFDist[7][36])
LOG_ADD(LOG_INT16, d37, &vl53l8cxToFDist[7][37])
LOG_ADD(LOG_INT16, d38, &vl53l8cxToFDist[7][38])
LOG_ADD(LOG_INT16, d39, &vl53l8cxToFDist[7][39])
LOG_ADD(LOG_INT16, d40, &vl53l8cxToFDist[7][40])
LOG_ADD(LOG_INT16, d41, &vl53l8cxToFDist[7][41])
LOG_ADD(LOG_INT16, d42, &vl53l8cxToFDist[7][42])
LOG_ADD(LOG_INT16, d43, &vl53l8cxToFDist[7][43])
LOG_ADD(LOG_INT16, d44, &vl53l8cxToFDist[7][44])
LOG_ADD(LOG_INT16, d45, &vl53l8cxToFDist[7][45])
LOG_ADD(LOG_INT16, d46, &vl53l8cxToFDist[7][46])
LOG_ADD(LOG_INT16, d47, &vl53l8cxToFDist[7][47])
LOG_ADD(LOG_INT16, d48, &vl53l8cxToFDist[7][48])
LOG_ADD(LOG_INT16, d49, &vl53l8cxToFDist[7][49])
LOG_ADD(LOG_INT16, d50, &vl53l8cxToFDist[7][50])
LOG_ADD(LOG_INT16, d51, &vl53l8cxToFDist[7][51])
LOG_ADD(LOG_INT16, d52, &vl53l8cxToFDist[7][52])
LOG_ADD(LOG_INT16, d53, &vl53l8cxToFDist[7][53])
LOG_ADD(LOG_INT16, d54, &vl53l8cxToFDist[7][54])
LOG_ADD(LOG_INT16, d55, &vl53l8cxToFDist[7][55])
LOG_ADD(LOG_INT16, d56, &vl53l8cxToFDist[7][56])
LOG_ADD(LOG_INT16, d57, &vl53l8cxToFDist[7][57])
LOG_ADD(LOG_INT16, d58, &vl53l8cxToFDist[7][58])
LOG_ADD(LOG_INT16, d59, &vl53l8cxToFDist[7][59])
LOG_ADD(LOG_INT16, d60, &vl53l8cxToFDist[7][60])
LOG_ADD(LOG_INT16, d61, &vl53l8cxToFDist[7][61])
LOG_ADD(LOG_INT16, d62, &vl53l8cxToFDist[7][62])
LOG_ADD(LOG_INT16, d63, &vl53l8cxToFDist[7][63])
LOG_GROUP_STOP(vl53l8cx_s7)

/* ===== Logs: timing of the latest frame per sensor (see vl53l8cx_api.h) =====
 * rdyN : us, poll at which sensor N's new frame was detected
 * prvN : us, previous poll (the frame finished ranging in (prvN, rdyN])
 * rdN  : us, when the frame was copied into vl53l8cx_sN.dK
 * seqN : sensor's own frame counter (streamcount), detects skipped frames */
LOG_GROUP_START(vl53l8cx_t)
LOG_ADD(LOG_UINT32, rdy0, &vl53l8cxRdyUs[0])
LOG_ADD(LOG_UINT32, prv0, &vl53l8cxPrvUs[0])
LOG_ADD(LOG_UINT32, rd0, &vl53l8cxReadUs[0])
LOG_ADD(LOG_UINT8, seq0, &vl53l8cxStreamCnt[0])
LOG_ADD(LOG_UINT32, rdy1, &vl53l8cxRdyUs[1])
LOG_ADD(LOG_UINT32, prv1, &vl53l8cxPrvUs[1])
LOG_ADD(LOG_UINT32, rd1, &vl53l8cxReadUs[1])
LOG_ADD(LOG_UINT8, seq1, &vl53l8cxStreamCnt[1])
LOG_ADD(LOG_UINT32, rdy2, &vl53l8cxRdyUs[2])
LOG_ADD(LOG_UINT32, prv2, &vl53l8cxPrvUs[2])
LOG_ADD(LOG_UINT32, rd2, &vl53l8cxReadUs[2])
LOG_ADD(LOG_UINT8, seq2, &vl53l8cxStreamCnt[2])
LOG_ADD(LOG_UINT32, rdy3, &vl53l8cxRdyUs[3])
LOG_ADD(LOG_UINT32, prv3, &vl53l8cxPrvUs[3])
LOG_ADD(LOG_UINT32, rd3, &vl53l8cxReadUs[3])
LOG_ADD(LOG_UINT8, seq3, &vl53l8cxStreamCnt[3])
LOG_ADD(LOG_UINT32, rdy4, &vl53l8cxRdyUs[4])
LOG_ADD(LOG_UINT32, prv4, &vl53l8cxPrvUs[4])
LOG_ADD(LOG_UINT32, rd4, &vl53l8cxReadUs[4])
LOG_ADD(LOG_UINT8, seq4, &vl53l8cxStreamCnt[4])
LOG_ADD(LOG_UINT32, rdy5, &vl53l8cxRdyUs[5])
LOG_ADD(LOG_UINT32, prv5, &vl53l8cxPrvUs[5])
LOG_ADD(LOG_UINT32, rd5, &vl53l8cxReadUs[5])
LOG_ADD(LOG_UINT8, seq5, &vl53l8cxStreamCnt[5])
LOG_ADD(LOG_UINT32, rdy6, &vl53l8cxRdyUs[6])
LOG_ADD(LOG_UINT32, prv6, &vl53l8cxPrvUs[6])
LOG_ADD(LOG_UINT32, rd6, &vl53l8cxReadUs[6])
LOG_ADD(LOG_UINT8, seq6, &vl53l8cxStreamCnt[6])
LOG_ADD(LOG_UINT32, rdy7, &vl53l8cxRdyUs[7])
LOG_ADD(LOG_UINT32, prv7, &vl53l8cxPrvUs[7])
LOG_ADD(LOG_UINT32, rd7, &vl53l8cxReadUs[7])
LOG_ADD(LOG_UINT8, seq7, &vl53l8cxStreamCnt[7])
LOG_ADD(LOG_UINT32, rdy8, &vl53l8cxRdyUs[8])
LOG_ADD(LOG_UINT32, prv8, &vl53l8cxPrvUs[8])
LOG_ADD(LOG_UINT32, rd8, &vl53l8cxReadUs[8])
LOG_ADD(LOG_UINT8, seq8, &vl53l8cxStreamCnt[8])
LOG_GROUP_STOP(vl53l8cx_t)
