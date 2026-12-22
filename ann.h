#ifndef ANN_H_          /* -------- include-guard start ---------------- */
#define ANN_H_

#include <stdint.h>
#include <stdbool.h>

/* ---------- constants ------------------------------------------------ */
#define ANN_DMAX_CM        30.0f   /* mapping limit for ann_prox        */
#define ANN_BIAS          -0.05f
#define ANN_W_RIGHT        0.10f
#define ANN_W_MIDDLE       0.60f
#define ANN_W_LEFT         1.00f


/* ---------- cm  ->  proximity score (0 … 1) ------------------------- */
static inline float ann_prox(float d_cm)
{
    if (d_cm < 0)            return 1.0f;                 /* timeout */
    if (d_cm > ANN_DMAX_CM)  return 0.0f;                 /* far     */
    return 1.0f - d_cm / ANN_DMAX_CM;
}

/* ---------- perceptron  (0 = forward, 1 = brake/turn) --------------- */
static inline uint8_t ann_predict(float dR, float dM, float dL)
{
    float z =
          ANN_W_RIGHT  * ann_prox(dR)   /* right  */
        + ANN_W_MIDDLE * ann_prox(dM)   /* middle */
        + ANN_W_LEFT   * ann_prox(dL)   /* left   */
        + ANN_BIAS;

    return (z > 0.0f);                  /* 1 ? obstacle too close */
}

/* optional non-inline prototype
   uint8_t ann_predict(float dR, float dM, float dL);
*/

#endif /* ANN_H_ */     /* -------- include-guard end ------------------ */
