/*
 * Magdwick.cpp
 *
 * Etape 3a.2 du fil "Code Vario restructuration" (07/12/2026).
 * MagdwickUpdateIMU deplacee a l'identique depuis sensor.cpp
 * (version etape 3a, lignes 793 a 863), sans modification.
 * <math.h> doit fournir sqrt() avec la meme surcharge que dans sensor.cpp ;
 * a verifier par comparer_fonctions.py.
 */

#include <math.h>
#include "Attitude.h"

void MagdwickUpdateIMU(	float dt, float Beta, float gx, float gy, float gz, float ax, float ay, float az, float &AccelGravModule ) {

	float  recipNorm;
	float s0, s1, s2, s3;
	float qDot1, qDot2, qDot3, qDot4;
	float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2, _8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

	// Rate of change of quaternion from gyroscope
	qDot1 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz);
	qDot2 = 0.5 * (q0 * gx + q2 * gz - q3 * gy);
	qDot3 = 0.5 * (q0 * gy - q1 * gz + q3 * gx);
	qDot4 = 0.5 * (q0 * gz + q1 * gy - q2 * gx);

	// Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
	AccelGravModule = sqrt(ax * ax + ay * ay + az * az);
	if ( AccelGravModule != 0.0 ) {
		recipNorm = 1.0 / AccelGravModule;
		// Normalise accelerometer measurement
		ax = ax * recipNorm;
		ay = ay * recipNorm;
		az = az * recipNorm;
		// Auxiliary variables to avoid repeated arithmetic
		_2q0 = 2.0 * q0;
		_2q1 = 2.0 * q1;
		_2q2 = 2.0 * q2;
		_2q3 = 2.0 * q3;
		_4q0 = 4.0 * q0;
		_4q1 = 4.0 * q1;
		_4q2 = 4.0 * q2;
		_8q1 = 8.0 * q1;
		_8q2 = 8.0 * q2;
		q0q0 = q0 * q0;
		q1q1 = q1 * q1;
		q2q2 = q2 * q2;
		q3q3 = q3 * q3;
		// Gradient decent algorithm corrective step
		s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
		s1 = _4q1 * q3q3 - _2q3 * ax + 4.0 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
		s2 = 4.0 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
		s3 = 4.0 * q1q1 * q3 - _2q1 * ax + 4.0 * q2q2 * q3 - _2q2 * ay;
		if ( (s0 + s1 + s2 + s3) != 0 ) {
			// normalise step magnitude
			recipNorm = 1.0 / sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
			s0 = s0 * recipNorm;
			s1 = s1 * recipNorm;
			s2 = s2 * recipNorm;
			s3 = s3 * recipNorm;
		}
		// Apply feedback step
		qDot1 = qDot1 - Beta * s0;
		qDot2 = qDot2 - Beta * s1;
		qDot3 = qDot3 - Beta * s2;
		qDot4 = qDot4 - Beta * s3;
	}
	// Integrate rate of change of quaternion
	q0 = q0 + qDot1 * dt;
	q1 = q1 + qDot2 * dt;
	q2 = q2 + qDot3 * dt;
	q3 = q3 + qDot4 * dt;

	// Normalise quaternion*/
	if ( (q0 * q1 * q2 * q3) != 0 ) {
		recipNorm = 1.0 / sqrt( q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3 );
	} else {
		recipNorm = 1.0;
	}
	q0 = q0 * recipNorm;
	q1 = q1 * recipNorm;
	q2 = q2 * recipNorm;
	q3 = q3 * recipNorm;
}
