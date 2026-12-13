#include  "kalman.h"
#include  <stdint.h>
#include  "stdlib.h"
#include  "math.h"
#include  "matrix.h"


/*==============================================================================
1. Predict state
   X(k|k-1) = A(k,k-1) * X(k-1|k-1)                 // Initial control input is zero

2. Predict covariance
   P(k|k-1) = A(k,k-1) * P(k-1|k-1) * A(k,k-1)' + Q(k)
   Q(k) = U(k) * U(k)'

3. Calculate Kalman gain
   K(k) = P(k|k-1) * C(k)' / (C(k) * P(k|k-1) * C(k)' + R(k))
   R(k) = N(k) * N(k)'

4. Update estimate with measurement
   X(k|k) = X(k|k-1) + K(k) * (Y(k) - C(k) * X(k|k-1))

5. Update covariance estimate
   P(k|k) = (I - K(k) * C(k)) * P(k|k-1)

6. Final estimate

A(k,k-1):     State transition matrix
B(k,k-1):     Control input matrix
C(k):         Measurement matrix
X(k|k-1):     Predicted state estimate at time k given observations up to k-1
X(k-1|k-1):   State estimate at time k-1
P(k|k-1):     Predicted covariance at time k
P(k-1|k-1):   Covariance at time k-1
Q(k):         Process noise covariance
R(k):         Measurement noise covariance
Y(k):         Measurement at time k
K(k):         Kalman gain
U(k):         Process noise
N(k):         Measurement noise

Example: 
    System state X represents the actual state
    System matrix A represents the state transition
    Control input matrix B (typically unused)
    Measurement Y represents the observed values
    Measurement matrix C represents the transformation from state space to measurement space
    Process noise covariance Q represents uncertainty in the process
    Measurement noise covariance R represents uncertainty in the measurements

Process:
    First, predict the state and covariance based on the previous state.
    Second, use the predicted state and covariance to calculate the Kalman gain.
    Third, update the state estimate using the measurements.
    Fourth, update the covariance estimate.
    The Kalman filter cycles through these steps, iteratively refining the state estimate.
==============================================================================*/
//================================================//
//==             State Covariance Struct          ==//
//================================================//
typedef struct _tCovariance
{
    float PNowOpt[P_LENGTH];
    float PPreOpt[P_LENGTH];
} tCovariance;

//================================================//
//==               State Optimal Struct           ==//
//================================================//
typedef struct _tOptimal
{
    float XNowOpt[X_LENGTH];
    float XPreOpt[X_LENGTH];
} tOptimal;

tOptimal tOpt;                                   // Optimal state struct
tCovariance tCov;                                // Covariance struct
float Y[Y_LENGTH] = Y_VALUE;                     // Measurement vector
float I[I_LENGTH] = I_VALUE;                     // Identity matrix
float X[X_LENGTH] = X_VALUE;                     // State prediction
float P[P_LENGTH] = P_VALUE;                     // Covariance prediction
float K[K_LENGTH] = K_VALUE;                     // Kalman gain
float Temp1[1] = {0};                            // Temporary storage

//============================================================================//
//==                Kalman Filter Constants and Variables                   ==//
//============================================================================//
float A[A_LENGTH] = A_VALUE;                      // State transition matrix
float B[B_LENGTH] = B_VALUE;                      // Control input matrix
float Q[Q_LENGTH] = Q_VALUE;                      // Process noise covariance
float C[C_LENGTH] = C_VALUE;                      // Measurement matrix
float R[R_LENGTH] = R_VALUE;                      // Measurement noise covariance
float Temp2[X_LENGTH] = X_VALUE;                  // Temporary storage, initialized to X_VALUE
float Temp22[X_LENGTH] = X_VALUE;                 // Temporary storage
float Temp4[P_LENGTH] = P_VALUE;                  // Temporary storage, initialized to P_VALUE

//============================================================================//
//==                      Kalman Filter Initialization                      ==//
//============================================================================//
void KalMan_Init(void)
{
    unsigned char i;
    for (i = 0; i < X_LENGTH; i++)
    {
        tOpt.XPreOpt[i] = Temp2[i];           // Initialize state prediction
    }
    for (i = 0; i < P_LENGTH; i++)
    {
        tCov.PPreOpt[i] = Temp4[i];           // Initialize covariance prediction
    }
}

//============================================================================//
//==                      Kalman Filter Function                            ==//
//============================================================================//
float KalMan(float input)
{
    unsigned char i;

    Y[0] = input; // Update measurement

    // Predict state: X(k|k-1) = A * X(k-1|k-1)
    MatrixMul(A, tOpt.XPreOpt, X, A_ROW, X_ROW, X_COLUMN);

    // Predict covariance: P(k|k-1) = A * P(k-1|k-1) * A' + Q
    MatrixCal1(A, tCov.PPreOpt, Temp4, SYS_ORDER);
    MatrixAdd(Temp4, Q, P, P_ROW, P_COLUMN);

    // Update Kalman gain: K(k) = P(k|k-1) * C' / (C * P(k|k-1) * C' + R)
    MatrixCal2(C, P, Temp1, C_ROW, C_COLUMN);
    MatrixAdd(Temp1, R, Temp1, R_ROW, R_COLUMN);
    Gauss_Jordan(Temp1, C_ROW);
    MatrixTrans(C, Temp2, C_ROW, C_COLUMN);
    MatrixMul(P, Temp2, Temp22, P_ROW, C_COLUMN, C_ROW);
    MatrixMul(Temp22, Temp1, K, P_ROW, C_ROW, C_ROW);

    // Update state estimate: X(k|k) = X(k|k-1) + K * (Y(k) - C * X(k|k-1))
    MatrixMul(C, X, Temp1, C_ROW, X_ROW, X_COLUMN);
    MatrixMinus(Y, Temp1, Temp1, Y_ROW, Y_COLUMN);
    MatrixMul(K, Temp1, Temp2, K_ROW, Y_ROW, Y_COLUMN);
    MatrixAdd(X, Temp2, tOpt.XNowOpt, X_ROW, X_COLUMN);

    // Update covariance estimate: P(k|k) = (I - K * C) * P(k|k-1)
    MatrixMul(K, C, Temp4, K_ROW, C_ROW, C_COLUMN);
    MatrixMinus(I, Temp4, Temp4, I_ROW, I_COLUMN);
    MatrixMul(Temp4, P, tCov.PNowOpt, I_ROW, P_ROW, P_COLUMN);

    // Prepare for next iteration
    for (i = 0; i < X_LENGTH; i++)
    {
        tOpt.XPreOpt[i] = tOpt.XNowOpt[i];
    }
    for (i = 0; i < P_LENGTH; i++)
    {
        tCov.PPreOpt[i] = tCov.PNowOpt[i];
    }

    return tOpt.XNowOpt[0]; // Return the current state estimate
}

//============================================================================//
//==              Per-pair Kalman API (Phase 1 — Mesh preparation)          ==//
//============================================================================//

/** @brief Initial state values used by KalMan_Init_State. */
static const float x_init[X_LENGTH] = X_VALUE;
static const float p_init[P_LENGTH] = P_VALUE;

void KalMan_Init_State(KalmanState_t *state)
{
    unsigned char i;
    for (i = 0; i < X_LENGTH; i++)
        state->x[i] = x_init[i];
    for (i = 0; i < P_LENGTH; i++)
        state->p[i] = p_init[i];
    state->initialized = 0;  /* will be set to 1 on first valid measurement */
}

/** @brief Maximum valid distance (metres). Anything beyond this is rejected. */
#define KALMAN_MAX_VALID_DIST  100.0f

float KalMan_Update(KalmanState_t *state, float measurement)
{
    unsigned char i;

    /* Reject obviously invalid measurements (negative or >100m) */
    if (measurement < 0.0f || measurement > KALMAN_MAX_VALID_DIST)
    {
        if (state->initialized)
            return state->x[0];  /* return last good estimate */
        else
            return 0.0f;         /* no estimate yet */
    }

    /* First valid measurement: seed state from it, skip filtering */
    if (!state->initialized)
    {
        state->x[0] = measurement;  /* position = actual measurement */
        state->x[1] = 0.0f;         /* velocity = 0 (stationary) */
        for (i = 0; i < P_LENGTH; i++)
            state->p[i] = p_init[i]; /* reset covariance */
        state->initialized = 1;
        return measurement;
    }

    /* Load per-pair state into global work area */
    for (i = 0; i < X_LENGTH; i++)
        tOpt.XPreOpt[i] = state->x[i];
    for (i = 0; i < P_LENGTH; i++)
        tCov.PPreOpt[i] = state->p[i];

    Y[0] = measurement;

    /* 1. Predict state: X(k|k-1) = A * X(k-1|k-1) */
    MatrixMul(A, tOpt.XPreOpt, X, A_ROW, X_ROW, X_COLUMN);

    /* 2. Predict covariance: P(k|k-1) = A * P(k-1|k-1) * A' + Q */
    MatrixCal1(A, tCov.PPreOpt, Temp4, SYS_ORDER);
    MatrixAdd(Temp4, Q, P, P_ROW, P_COLUMN);

    /* 3. Kalman gain: K = P * C' / (C * P * C' + R) */
    MatrixCal2(C, P, Temp1, C_ROW, C_COLUMN);
    MatrixAdd(Temp1, R, Temp1, R_ROW, R_COLUMN);
    Gauss_Jordan(Temp1, C_ROW);
    MatrixTrans(C, Temp2, C_ROW, C_COLUMN);
    MatrixMul(P, Temp2, Temp22, P_ROW, C_COLUMN, C_ROW);
    MatrixMul(Temp22, Temp1, K, P_ROW, C_ROW, C_ROW);

    /* 4. Update state: X(k|k) = X(k|k-1) + K * (Y - C * X(k|k-1)) */
    MatrixMul(C, X, Temp1, C_ROW, X_ROW, X_COLUMN);
    MatrixMinus(Y, Temp1, Temp1, Y_ROW, Y_COLUMN);
    MatrixMul(K, Temp1, Temp2, K_ROW, Y_ROW, Y_COLUMN);
    MatrixAdd(X, Temp2, tOpt.XNowOpt, X_ROW, X_COLUMN);

    /* 5. Update covariance: P(k|k) = (I - K * C) * P(k|k-1) */
    MatrixMul(K, C, Temp4, K_ROW, C_ROW, C_COLUMN);
    MatrixMinus(I, Temp4, Temp4, I_ROW, I_COLUMN);
    MatrixMul(Temp4, P, tCov.PNowOpt, I_ROW, P_ROW, P_COLUMN);

    /* Save results back to per-pair state */
    for (i = 0; i < X_LENGTH; i++)
        state->x[i] = tOpt.XNowOpt[i];
    for (i = 0; i < P_LENGTH; i++)
        state->p[i] = tCov.PNowOpt[i];

    return tOpt.XNowOpt[0];
}

//============================================================================//
//==                  Gaussian Noise Generation Functions                   ==//
//============================================================================//

// Generate Gaussian noise
void Random(unsigned long Num, float *S, float mu, float sigma)
{
    unsigned long j;
    unsigned int Temp;
    float r;

    for (j = 0; j < Num; j++)
    {
        Temp = rand();
        r = (Temp + 0.00) / 1073741823.00;
        S[j] = sqrt(-2 * log(r)) * cos(2 * 3.14159265 * rand()) * sigma + mu;
    }
}

// Generate a single Gaussian noise value
float Random1(float mu, float sigma)
{
    unsigned int Temp;
    float r;
    float Ret;

    Temp = rand();
    r = (Temp + 0.00) / 1073741823.00;
    Ret = sqrt(-2 * log(r)) * cos(2 * 3.14159265 * rand()) * sigma + mu;

    return Ret;
}
