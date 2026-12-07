/*
 * Mahony.cpp
 *
 * Etape 3a.2 du fil "Code Vario restructuration" (07/12/2026).
 * MahonyUpdateIMU deplacee a l'identique depuis sensor.cpp
 * (version etape 3a, lignes 866 a 951), sans modification.
 * Variables propres a Mahony deplacees avec elle (lignes 212 et 235-237) :
 * dynKp reste global (comme avant), integralFBx/y/z restent static.
 * <math.h> doit fournir sqrt() avec la meme surcharge que dans sensor.cpp ;
 * a verifier par comparer_fonctions.py.
 */

#include <math.h>
#include "Attitude.h"

float dynKp = 0.1;
static float integralFBx = 0.0;
static float integralFBy = 0.0;
static float integralFBz = 0.0;

void MahonyUpdateIMU(float dt, float gxraw, float gyraw, float gzraw, float ax, float ay, float az, float &AccelGravModule ) {

#define Nlimit 0.15 // stability criteria for gravity estimation from accels in m/s²

#define Gyroprimlimit 0.3

float gx, gy, gz;
float QuatModule, recipNorm;
float halfvx = 0.0;
float halfvy = 0.0;
float halfvz = 0.0;
float halfex = 0.0;
float halfey = 0.0;
float halfez = 0.0;
float qa, qb, qc;
float dynKi = dynKp/10;

	// Estimate direction of gravity from IMU quaternion
	halfvx = q1 * q3 - q0 * q2;
	halfvy = q0 * q1 + q2 * q3;
	halfvz = q0 * q0 - 0.5 + q3 * q3;

	// Update IMU quaternion
	// IMU quaternion is updated by integrating rate of change (gyro)
	// gyros are corrected using estimated bias and estimaded error with vertical from accelerometer (gravity)
	//
	// correct raw gyro with estimated gyro bias
	gx = gxraw;// + Bias_Gx; // error on x should be added to gyro
	gy = gyraw;// + Bias_Gy; // error on y should be added to gyro
	gz = gzraw;// + Bias_Gz; // error on z should be added to gyro
	
	// Compute feedback error only if accelerometer measurement is valid (avoids NaN in accelerometer normalisation)
	AccelGravModule = sqrt( ax * ax + ay * ay + az * az );
	if ( AccelGravModule != 0.0) {
		// gyro should be corrected using error between vertical from IMU quaternion and observered vertical from accels.
		// gyro correction is performed with PI feedback using Kp and Ki (proportional & integral) coefficients.

		dynKp = Mahonykp; 
		dynKi = Mahonykp/10;
		
		// Normalise accelerometer measurement
		recipNorm = 1.0 / AccelGravModule;
		ax *=recipNorm;
		ay *=recipNorm;
		az *=recipNorm;
		// Estimate error between vertical from IMU quaternion and vertical from accels. Error is sum of cross product between Quaternion and accels gravity estimations
		halfex = (ay * halfvz - az * halfvy);
		halfey = (az * halfvx - ax * halfvz);
		halfez = (ax * halfvy - ay * halfvx);
		// integral feedback
		integralFBx = integralFBx + dynKi * halfex * dt;
		integralFBy = integralFBy + dynKi * halfey * dt;
		integralFBz = integralFBz + dynKi * halfez * dt;
		// apply integral feedback to gyros
		gx = gx + integralFBx; 
		gy = gy + integralFBy;
		// gz = gz + integralFBz; // do not integrate error on the z axis
		// Apply proportional feedback to gyros
		gx = gx + dynKp * halfex;
		gy = gy + dynKp * halfey;
		gz = gz + dynKp * halfez;
	}

	// Integrate rate of change of IMU quaternion
	gx = gx * 0.5 * dt;
	gy = gy * 0.5 * dt;
	gz = gz * 0.5 * dt;
	qa = q0;
	qb = q1;
	qc = q2;
	q0 +=(-qb * gx - qc * gy - q3 * gz);
	q1 += (qa * gx + qc * gz - q3 * gy);
	q2 += (qa * gy - qb * gz + q3 * gx);
	q3 += (qa * gz + qb * gy - qc * gx);

	// Normalise IMU quaternion
	QuatModule = sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
	if ( QuatModule != 0.0) {	
		recipNorm = 1.0 / QuatModule;	
		q0 *= recipNorm;
		q1 *= recipNorm;
		q2 *= recipNorm;
		q3 *= recipNorm;
	}

}
