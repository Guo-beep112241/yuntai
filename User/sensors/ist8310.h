#ifndef __IST8310_H__
#define __IST8310_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ========================================================================
 * IST8310 register definitions
 * ======================================================================== */

#define IST8310_I2C_ADDR_7BIT        0x0CU

#define IST8310_REG_WIA              0x00U
#define IST8310_WIA_VALUE            0x10U

#define IST8310_REG_STAT1            0x02U
#define IST8310_STAT1_DRDY_MASK      0x01U

#define IST8310_REG_DATAXL           0x03U
#define IST8310_REG_DATAXH           0x04U
#define IST8310_REG_DATAYL           0x05U
#define IST8310_REG_DATAYH           0x06U
#define IST8310_REG_DATAZL           0x07U
#define IST8310_REG_DATAZH           0x08U

#define IST8310_REG_CNTL1            0x0AU
#define IST8310_REG_CNTL2            0x0BU
#define IST8310_CNTL2_SRST           0x01U

#define IST8310_REG_AVGCNT           0x41U

#define IST8310_DATA_LENGTH          6U
#define IST8310_SENSITIVITY_UT_LSB   0.3f

/* ========================================================================
 * Enumerations
 * ======================================================================== */

typedef enum {
    IST8310_OK = 0,
    IST8310_ERROR,
    IST8310_ID_MISMATCH,
    IST8310_TIMEOUT
} Ist8310_Status;

/* ========================================================================
 * Data structures
 * ======================================================================== */

typedef struct {
    float x;
    float y;
    float z;
} Ist8310_MagData;

/* ========================================================================
 * Public API (singleton pattern)
 * ======================================================================== */

Ist8310_Status Ist8310_Init(void);
Ist8310_Status Ist8310_Read(Ist8310_MagData *data);
Ist8310_Status Ist8310_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* __IST8310_H__ */
