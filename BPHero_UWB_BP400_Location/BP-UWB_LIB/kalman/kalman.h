#ifndef _KALMAN_H
#define _KALMAN_H

#include <stdint.h>

#define N 500
#define SEED 1567

//===========================================================================================================//
//==  Important Note:  A_COLUMN == X_ROW   C_COLUMN == X_ROW
//==                   These dimensions must match
//===========================================================================================================//
#define SYS_ORDER 2

#define A_ROW 2           //  Number of rows in matrix A
#define A_COLUMN 2        //  Number of columns in matrix A
#define A_LENGTH 4        //  Total number of elements in matrix A (A_ROW * A_COLUMN)
                          //  Initial values for matrix A
                          //  Matrix A represents the state transition
#define A_VALUE {1, -0.01, 0, 1}

#define B_ROW 1           //  Number of rows in matrix B
#define B_COLUMN 2        //  Number of columns in matrix B
#define B_LENGTH 2        //  Total number of elements in matrix B (B_ROW * B_COLUMN)
                          //  Initial values for matrix B
                          //  Matrix B is used for control input (typically not used)
#define B_VALUE {0.01, 0}

#define C_ROW 1           //  Number of rows in matrix C
#define C_COLUMN 2        //  Number of columns in matrix C
#define C_LENGTH 2        //  Total number of elements in matrix C (C_ROW * C_COLUMN)
                          //  Initial values for matrix C: C transforms state space to measurement space
#define C_VALUE {1, 0}

#define I_ROW 2           //  Number of rows in identity matrix I
#define I_COLUMN 2        //  Number of columns in identity matrix I
#define I_LENGTH 4        //  Total number of elements in identity matrix I (I_ROW * I_COLUMN)
                          //  Initial values for identity matrix I
#define I_VALUE {1, 0, 0, 1}

#define K_ROW 2           //  Number of rows in Kalman gain matrix K
#define K_COLUMN 1        //  Number of columns in Kalman gain matrix K
#define K_LENGTH 2        //  Total number of elements in Kalman gain matrix K (K_ROW * K_COLUMN)
                          //  Initial values for Kalman gain matrix K
                          //  K represents the Kalman gain, it is calculated during the filter process
#define K_VALUE {0, 0}

#define P_ROW 2           //  Number of rows in covariance matrix P
#define P_COLUMN 2        //  Number of columns in covariance matrix P
#define P_LENGTH 4        //  Total number of elements in covariance matrix P (P_ROW * P_COLUMN)
                          //  Initial values for covariance matrix P: Initial uncertainty in state estimate
#define P_VALUE {10, 0, 0, 10}

#define Q_ROW 2           //  Number of rows in process noise covariance matrix Q
#define Q_COLUMN 2        //  Number of columns in process noise covariance matrix Q
#define Q_LENGTH 4        //  Total number of elements in process noise covariance matrix Q (Q_ROW * Q_COLUMN)
                          //  Initial values for process noise covariance matrix Q
                          //  Q represents the process noise covariance
#define Q_VALUE {0.01, 0, 0, 0}

#define R_ROW 1           //  Number of rows in measurement noise covariance matrix R
#define R_COLUMN 1        //  Number of columns in measurement noise covariance matrix R
#define R_LENGTH 1        //  Total number of elements in measurement noise covariance matrix R (R_ROW * R_COLUMN)
                          //  Initial values for measurement noise covariance matrix R
                          //  R represents the measurement noise covariance
#define R_VALUE {0.4}

#define X_ROW 2           //  Number of rows in state vector X
#define X_COLUMN 1        //  Number of columns in state vector X
#define X_LENGTH 2        //  Total number of elements in state vector X (X_ROW * X_COLUMN)
                          //  Initial values for state vector X: Initial state estimate
#define X_VALUE {1, 0}

#define Y_ROW 1           //  Number of rows in measurement vector Y
#define Y_COLUMN 1        //  Number of columns in measurement vector Y
#define Y_LENGTH 1        //  Total number of elements in measurement vector Y (Y_ROW * Y_COLUMN)
                          //  Initial values for measurement vector Y
#define Y_VALUE {0}

extern float Y[Y_LENGTH];          // Measurement vector
extern float I[I_LENGTH];          // Identity matrix
extern float X[X_LENGTH];          // State vector
extern float P[P_LENGTH];          // Covariance matrix
extern float K[K_LENGTH];          // Kalman gain matrix
extern float Temp1[1];             // Temporary storage
extern float A[A_LENGTH];          // State transition matrix
extern float B[B_LENGTH];          // Control input matrix
extern float Q[Q_LENGTH];          // Process noise covariance
extern float C[C_LENGTH];          // Measurement matrix
extern float R[R_LENGTH];          // Measurement noise covariance
extern float Temp2[X_LENGTH];      // Temporary storage, also used to initialize tOpt.XPreOpt[]
extern float Temp22[X_LENGTH];     // Temporary storage
extern float Temp4[P_LENGTH];      // Temporary storage, also used to initialize tCov.PPreOpt[]

/* ---- Per-pair Kalman state (Phase 1 — Mesh preparation) ----------------- */

/**
 * @brief  Per-pair Kalman filter state.
 * @details Each node pair gets its own state so that measurements from
 *          different Tags/nodes do not interfere with each other.
 *          Fields mirror the global tOptimal/tCovariance structs.
 */
typedef struct {
    float x[X_LENGTH];   /**< State estimate [position, velocity].        */
    float p[P_LENGTH];   /**< Covariance matrix 2x2 (flattened).          */
    uint8_t initialized; /**< 0 = needs init on first call, 1 = running.  */
} KalmanState_t;

/* Legacy API (global state — backward compatible with Star mode) */
extern float KalMan(float input);
extern void  KalMan_Init(void);

/* Per-pair API (each pair gets independent filtering) */
extern void  KalMan_Init_State(KalmanState_t *state);
extern float KalMan_Update(KalmanState_t *state, float measurement);

#endif
