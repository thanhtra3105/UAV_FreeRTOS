/*
 * kalman.h
 *
 *  Created on: Jun 30, 2026
 *      Author: lethanhtra
 */

#ifndef INC_KALMAN_H_
#define INC_KALMAN_H_

#include <stdint.h>

extern float KalmanAngleRoll;
extern float KalmanUncertaintyAngleRoll;
extern float KalmanAnglePitch;
extern float KalmanUncertaintyAnglePitch;
extern float Kalman1DOutput[];  // [0]: Góc, [1]: Sai số
/* Nhieu qua trinh / do cua Kalman filter - TUNE theo thuc te bay */
static const float KF_Q_ACCEL = 0.35f; // do "tin" gia toc IMU (nhieu qua trinh tren accel, don vi (m/s^2)^2 * s ap dung don gian)
static const float KF_R_BASE = 0.05f; // nhieu do co ban cua van toc do tu optical flow (m/s)^2, quality=255

void Kalman1D_Compute(float KalmanState, float KalmanUncertainty,
		float KalmanInput, float KalmanMeasurement, float dt);

#endif /* INC_KALMAN_H_ */
