/*
 * Attitude.h
 *
 * Etape 3a.2 du fil "Code Vario restructuration" (07/12/2026).
 * Declarations communes aux deux algorithmes d'attitude, choisis en vol par
 * processIMU (Mahony si Mahonykp != 0, Madgwick sinon) :
 *   - MagdwickUpdateIMU, deplacee a l'identique dans Magdwick.cpp ;
 *   - MahonyUpdateIMU, deplacee a l'identique dans Mahony.cpp ;
 *   - quaternion q0..q3, defini dans sensor.cpp (partage avec processIMU).
 * Aucun #include : les types utilises sont des float.
 */

#ifndef ATTITUDE_H
#define ATTITUDE_H

// quaternion d'attitude, defini dans sensor.cpp
//extern float q0; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float & q0;
//extern float q1; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float & q1;
//extern float q2; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float & q2;
//extern float q3; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float & q3;

// gain de Mahony, defini dans sensor.cpp (deja declare dans sensor.h)
//extern float Mahonykp; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float & Mahonykp;

void MagdwickUpdateIMU(	float dt, float Beta, float gx, float gy, float gz, float ax, float ay, float az, float &AccelGravModule );
void MahonyUpdateIMU(float dt, float gxraw, float gyraw, float gzraw, float ax, float ay, float az, float &AccelGravModule );

#endif // ATTITUDE_H
