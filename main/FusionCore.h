/*
 * FusionCore.h
 *
 * Etape 3a.3.1 du fil "Code Vario restructuration" (09/12/2026).
 * Calcul de processIMU (40 Hz) deplace a l'identique depuis sensor.cpp (version 6a2c557) :
 *   - FusionImuInit()  : initialisations faites avant la boucle (lignes 807-830, 835-938, 961-962) ;
 *   - FusionImuGyro()  : traitement d'une mesure gyro valide (lignes 973-1012) ;
 *   - FusionImuAccel() : traitement d'une mesure accel valide (lignes 1019-1032) ;
 *   - FusionImuStep()  : modules, attitude, baro-inertiel, biais et gravite sol, calibration (lignes 1035-1436).
 * processIMU (sensor.cpp) garde la lecture du MPU, les trames $I/$S1/$S2/$S3 et la cadence.
 * Etape 3a.3.2 (09/12/2026) : calcul de readSensors (10 Hz) deplace de meme depuis sensor.cpp (db03a56) :
 *   - FusionAirInit()  : variables et filtres initialises avant la boucle (lignes 1250-1285, 1287-1335) ;
 *   - FusionAirStep()  : Rho, CAS, TAS, ALT, Vzbaro, AoA, AoB, vitesses body, ALTbi, Vztotbi, vent (lignes 1464-1710).
 * readSensors (sensor.cpp) garde la lecture des pressions, du GNSS, l'affichage, l'audio et la cadence.
 *
 * Ce fichier n'inclut volontairement aucun en-tete, comme FusionFilters.h : il est inclus
 * apres les memes #include que sensor.cpp (types mpud, AlphaBeta, SetGet, LowPassFilter).
 * Les variables restent definies dans sensor.cpp ; elles sont seulement declarees ici.
 */

#ifndef FUSIONCORE_H
#define FUSIONCORE_H

// deplace depuis sensor.cpp (ligne 539)
#define GYRO_FS (mpud::GYRO_FS_250DPS)

// Etape 3c.1 (09/12/2026) : parametres de la fusion (installation, calibration accel, reglages,
// constantes planeur), regroupes dans une structure. Valeurs initiales identiques aux
// anciennes definitions de sensor.cpp. Les anciens noms restent valables : ce sont des
// references sur les membres de fusParams (definies dans FusionCore.cpp).
struct FusionParams {
#ifdef LS6
	float CLA = 5.75;
	float KAoB = -3.5; // MOD#1 Latest signs
	float KGx = 4.1;
#endif
#ifdef VENTUS3
	float CLA = 5.98;
	float KAoB = -2.97; // MOD#1 Latest signs
	float KGx = 12.0;
#endif
	float WingLoad = 40.0;
	mpud::float_axes_t currentAccelBias;
	mpud::float_axes_t currentAccelGain;
	float DistCGVario = 0.0; // distance from CG to vario
	float S_S = 0.0; // sinus Sway
	float S_T = 0.0; // sinus Tilt
	float C_S = 1.0; // cos Sway
	float C_T = 1.0; // cos tilt
	float STmultSS = 0.0; // ST * SS
	float STmultCS = 0.0; // ST * CS
	float SSmultCT = 0.0; // SS * CT
	float CTmultCS = 1.0; // CT * CS
	float opt_TE = 1;
	float Mahonykp = 0.05;
	float MagdwickBeta = 0.002;
	float PeriodVelbi = 8.0;
	float LastPeriodVelbi = 7.0;
	float ALTbiN = 7.0;
	float TASbiN = 10.0;
	float VztotbiN = 10.0;
	bool NALTbiTASbiChanged = true;
	bool VztotbiNChanged = true;
};
extern FusionParams fusParams;

// Etape 3c.2 (09/12/2026) : entrees de la fusion regroupees dans deux structures.
// FusionImuIn : mesures IMU en unites physiques et datation (calculees a l'entree de
// FusionImuGyro / FusionImuAccel). FusionAirIn : pressions, periodes, temperature et
// vitesses GNSS ecrites par la partie acquisition de readSensors et par readTemp.
// Valeurs initiales identiques aux anciennes definitions de sensor.cpp. Les anciens noms
// restent valables : references sur les membres (definies dans FusionCore.cpp).
struct FusionImuIn {
	mpud::float_axes_t accelG;
	mpud::float_axes_t gyroDPS;
	int64_t gyroTime; // time stamp for gyros
	int64_t prevgyroTime;
	float dtGyr = PERIOD40HZ; // period between last gyro samples
};
extern FusionImuIn fusImuIn;
struct FusionAirIn {
	float dtStat = PERIOD10HZ;
	float dtdynP = PERIOD10HZ;
	AlphaBeta GnssVx;
	AlphaBeta GnssVy;
	AlphaBeta GnssVz;
	AlphaBeta PSerr;
	LowPassFilter temperatureLP;
	SetGet statP;
	SetGet dynP;
};
extern FusionAirIn fusAirIn;

// Variables de sensor.cpp utilisees par FusionCore.cpp.
// Celles deja declarees dans sensor.h ou Attitude.h ne sont pas repetees.
extern float              AccelGravModuleFilt;  // static retire dans sensor.cpp
extern float              BiasQuatGx;  // static retire dans sensor.cpp
extern float              BiasQuatGy;  // static retire dans sensor.cpp
extern float              BiasQuatGz;  // static retire dans sensor.cpp
extern float              GRAVITY;  // static retire dans sensor.cpp
extern float              GravityModule;  // static retire dans sensor.cpp
extern float              Pitch;  // static retire dans sensor.cpp
extern float              Rhocorr;  // static retire dans sensor.cpp
extern float              Roll;  // static retire dans sensor.cpp
extern float              RollModule;  // static retire dans sensor.cpp
extern float              RollModuleLevel;  // static retire dans sensor.cpp
extern float              TASbiSquare;  // static retire dans sensor.cpp
extern float              Ubi;  // static retire dans sensor.cpp
extern float              UbiPrim;  // static retire dans sensor.cpp
extern float              UiPrim;  // static retire dans sensor.cpp
extern float              Vbi;  // static retire dans sensor.cpp
extern float              VbiPrim;  // static retire dans sensor.cpp
extern float              ViPrim;  // static retire dans sensor.cpp
extern float              Wbi;  // static retire dans sensor.cpp
extern float              WbiPrim;  // static retire dans sensor.cpp
extern float              WiPrim;  // static retire dans sensor.cpp
extern float              Yaw;  // static retire dans sensor.cpp
extern float              cosPitch;  // static retire dans sensor.cpp
extern float              cosRoll;  // static retire dans sensor.cpp
//extern float              dtGyr;  // static retire dans sensor.cpp // remplace par une reference sur fusImuIn (etape 3c.2, 09/12/2026)
extern float &             dtGyr;  // static retire dans sensor.cpp
//extern int64_t            gyroTime;  // static retire dans sensor.cpp // remplace par une reference sur fusImuIn (etape 3c.2, 09/12/2026)
extern int64_t &           gyroTime;  // static retire dans sensor.cpp
extern int32_t            gyrobiastemptimer;  // static retire dans sensor.cpp
//extern int64_t            prevgyroTime;  // static retire dans sensor.cpp // remplace par une reference sur fusImuIn (etape 3c.2, 09/12/2026)
extern int64_t &           prevgyroTime;  // static retire dans sensor.cpp
extern float              sinPitch;  // static retire dans sensor.cpp
extern float              sinRoll;  // static retire dans sensor.cpp
extern char               str[500];  // static retire dans sensor.cpp
extern AlphaBeta          AccelModule;
extern float              AccelModulePrimLevel;
extern SetGet             AoA;
extern SetGet             AoB;
extern uint16_t           BIAS_Init;
extern AlphaBeta          CAS;
//extern float              CTmultCS; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             CTmultCS;
//extern float              C_S; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             C_S;
//extern float              C_T; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             C_T;
extern float              CurrentBeta;
//extern float              DistCGVario; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             DistCGVario;
extern float              DynPeriodVelbi;
extern float              GnssTrack;
//extern AlphaBeta          GnssVx; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern AlphaBeta &         GnssVx;
//extern AlphaBeta          GnssVy; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern AlphaBeta &         GnssVy;
extern mpud::float_axes_t GravIMU;
extern float              GravModuleLP;
extern mpud::float_axes_t GroundGyroBias;
extern LowPassFilter      GyroBiasx;
extern LowPassFilter      GyroBiasy;
extern LowPassFilter      GyroBiasz;
extern AlphaBeta          GyroModule;
extern float              GyroModulePrimLevel;
extern mpud::float_axes_t NewGroundGyroBias;
extern AlphaBeta          PitchAHRS;
extern mpud::float_axes_t PrevaccelISUNEDMPU;
extern mpud::float_axes_t PrevgyroRPS;
extern float              PseudoHeadingPrim;
extern AlphaBeta          RollAHRS;
//extern float              SSmultCT; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             SSmultCT;
//extern float              STmultCS; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             STmultCS;
//extern float              STmultSS; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             STmultSS;
//extern float              S_S; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             S_S;
//extern float              S_T; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             S_T;
extern SetGet             TAS;
extern SetGet             TASbi;
extern AlphaBeta          Ub;
extern AlphaBeta          UiPrimF;
extern AlphaBeta          Vb;
extern AlphaBeta          ViPrimF;
extern AlphaBeta          Wb;
extern AlphaBeta          WiPrimF;
extern mpud::float_axes_t accelISUNEDBODY;
extern AlphaBeta          accelNEDBODYx;
extern AlphaBeta          accelNEDBODYy;
extern AlphaBeta          accelNEDBODYz;
//extern mpud::float_axes_t currentAccelBias; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern mpud::float_axes_t & currentAccelBias;
//extern mpud::float_axes_t currentAccelGain; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern mpud::float_axes_t & currentAccelGain;
extern float              fcVelbi1;
extern float              fcVelbi2;
extern float              fcVelbi_v_1;
extern float              fcVelbi_v_2;
extern float              fcVelbi_w_1;
extern float              fcVelbi_w_2;
extern mpud::float_axes_t gravISUNEDBODY;
extern mpud::float_axes_t gyroCorr;
extern SetGet             gyroCorrx;
extern mpud::float_axes_t gyroISUNEDBODY;
extern mpud::float_axes_t gyroISUNEDMPU;
extern AlphaBeta          gyroNEDx;
extern AlphaBeta          gyroNEDy;
extern AlphaBeta          gyroNEDz;
extern mpud::float_axes_t gyroRPS;

// Etape 3a.3.2 : variables de sensor.cpp utilisees en plus par FusionAirInit() et FusionAirStep()
extern AlphaBeta     ALT;
extern float         ALTbi;  // static retire dans sensor.cpp
extern AlphaBeta     ALTbiEnergy;
extern LowPassFilter ALTbiLP;
extern LowPassFilter AverageTotalEnergy;
extern LowPassFilter BiasAoB;
extern float         Bias_AoB;
//extern float         CLA; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &        CLA;
extern float         DHeading;  // static retire dans sensor.cpp
//extern AlphaBeta     GnssVz; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern AlphaBeta &    GnssVz;
//extern float         KAoB; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &        KAoB;
//extern float         KGx; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &        KGx;
//extern AlphaBeta     PSerr; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern AlphaBeta &    PSerr;
extern float         Rho;  // static retire dans sensor.cpp
extern AlphaBeta     TASbiEnergy;
extern LowPassFilter TASbiLP;
extern float         Vh;  // static retire dans sensor.cpp
extern float         Vxbi;  // static retire dans sensor.cpp
extern float         Vybi;  // static retire dans sensor.cpp
extern float         Vzbaro;  // static retire dans sensor.cpp
extern float         Vzbi;  // static retire dans sensor.cpp
extern AlphaBeta     Vztotbi;
//extern float         WingLoad; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &        WingLoad;
extern float         cosDHeading;  // static retire dans sensor.cpp
//extern float         dtStat;  // static retire dans sensor.cpp // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern float &        dtStat;  // static retire dans sensor.cpp
//extern float         dtdynP;  // static retire dans sensor.cpp // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern float &        dtdynP;  // static retire dans sensor.cpp
//extern SetGet        dynP; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern SetGet &       dynP;
extern float         sinDHeading;  // static retire dans sensor.cpp
//extern SetGet        statP; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern SetGet &       statP;
//extern LowPassFilter temperatureLP; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern LowPassFilter & temperatureLP;

// copie identique de sensor.cpp (ligne 407), utilisee par FusionAirStep() ;
// une redefinition identique d'une macro est permise en C++.
#define RhoSLISA 1.225

// Ancienne variable locale de processIMU, definie dans FusionCore.cpp ;
// processIMU l'ecrit toujours dans les trames $S1.
extern float NAccel;

void FusionImuInit();
void FusionImuGyro( const mpud::raw_axes_t &gyroRaw );
void FusionImuAccel( const mpud::raw_axes_t &accelRaw );
void FusionImuStep();
void FusionAirInit(); // etape 3a.3.2
void FusionAirStep(); // etape 3a.3.2

#endif // FUSIONCORE_H
