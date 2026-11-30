/*
 * kalman.c
 *
 *  Created on: Jun 30, 2026
 *      Author: lethanhtra
 */

#include "kalman.h"

float KalmanAngleRoll = 0;
float KalmanUncertaintyAngleRoll = 2 * 2;
float KalmanAnglePitch = 0;
float KalmanUncertaintyAnglePitch = 2 * 2;
float Kalman1DOutput[] = { 0, 0 };  // [0]: Góc, [1]: Sai số

void Kalman1D_Compute(float KalmanState, float KalmanUncertainty,
		float KalmanInput, float KalmanMeasurement, float dt) {
	// Dự đoán trạng thái mới dựa trên vận tốc góc (Gyro) và thời gian thực dt
	KalmanState = KalmanState + dt * KalmanInput;
	// Cập nhật sai số dự đoán (4*4 là phương sai Gyro - có thể chỉnh để lọc mượt hơn)
	KalmanUncertainty = KalmanUncertainty + dt * dt * 4 * 4;

	// Tính toán Kalman Gain (3*3 là phương sai Accelerometer)
	float KalmanGain = KalmanUncertainty * 1 / (1 * KalmanUncertainty + 3 * 3);

	// Cập nhật trạng thái bằng phép đo từ Gia tốc kế
	KalmanState = KalmanState + KalmanGain * (KalmanMeasurement - KalmanState);
	// Cập nhật sai số sau khi đã hiệu chỉnh
	KalmanUncertainty = (1 - KalmanGain) * KalmanUncertainty;

	Kalman1DOutput[0] = KalmanState;
	Kalman1DOutput[1] = KalmanUncertainty;
}
