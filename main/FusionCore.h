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
//	int64_t gyroTime; // time stamp for gyros // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	int64_t gyroTime = 0; // time stamp for gyros
//	int64_t prevgyroTime; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	int64_t prevgyroTime = 0;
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

// copie identique de sensor.cpp (ligne 413), utilisee par FusionAirStep() et par la valeur
// initiale de FusionState::Rhocorr ; une redefinition identique d'une macro est permise en C++.
// Remonte ici depuis la fin du fichier (etape 3c.3b, 10/12/2026).
#define RhoSLISA 1.225

// Etape 3c.3a (10/12/2026) : etat IMU de la fusion (filtres, attitude, quaternion, vitesses
// baro-inertielles, biais et gravite sol) regroupe dans une structure. L'etat Air y sera
// ajoute en 3c.3b. Valeurs initiales identiques aux anciennes definitions de sensor.cpp.
// Les anciens noms restent valables : references sur les membres (definies dans FusionCore.cpp).
struct FusionState {
	float GyroModulePrimLevel = 0.0;
	float AccelModulePrimLevel = 0.0;
	float DynPeriodVelbi = 8.0;
	float GravModuleLP = 0.0;
	mpud::float_axes_t PrevaccelISUNEDMPU;
	mpud::float_axes_t accelISUNEDBODY;
	mpud::float_axes_t gyroRPS;
	mpud::float_axes_t PrevgyroRPS;
	mpud::float_axes_t gyroISUNEDMPU;
	mpud::float_axes_t gyroISUNEDBODY;
	mpud::float_axes_t gyroCorr;
	float GravityModule = 0.0;
	float AccelGravModuleFilt = 0.0;
	int32_t gyrobiastemptimer = 0;
	float Pitch = 0.0;
	float Roll = 0.0;
	float RollModule = 0.0;
	float RollModuleLevel = 0.0;
	float Yaw = 0.0;
	float q0 = 1.0;
	float q1 = 0.0;
	float q2 = 0.0;
	float q3 = 0.0;
	float BiasQuatGx = 0.0;
	float BiasQuatGy = 0.0;
	float BiasQuatGz = 0.0;
	float cosRoll = 1.0;
	float sinRoll = 0.0;
	float cosPitch = 1.0;
	float sinPitch = 0.0;
	float UiPrim = 0.0;
	float ViPrim = 0.0;
	float WiPrim = 0.0;
	float TASbiSquare = 0.0;
//	float GnssTrack; // MOD#4 gyro bias // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	float GnssTrack = 0.0; // MOD#4 gyro bias
//	float PseudoHeadingPrim; // MOD#4 gyro bias // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	float PseudoHeadingPrim = 0.0; // MOD#4 gyro bias
	mpud::float_axes_t GravIMU;
	mpud::float_axes_t gravISUNEDBODY;
	mpud::float_axes_t GroundGyroBias;
	mpud::float_axes_t NewGroundGyroBias;
	float UbiPrim = 0.0;
	float VbiPrim = 0.0;
	float WbiPrim = 0.0;
//	float CurrentBeta; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	float CurrentBeta = 0.0;
	uint16_t BIAS_Init = 0; // Bias initialization status (0= no init, n = nth bias calculation
	float GRAVITY = 9.807;
//	float fcVelbi1; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	float fcVelbi1 = 0.0;
//	float fcVelbi2; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	float fcVelbi2 = 1.0;
//	float fcVelbi_v_1; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	float fcVelbi_v_1 = 0.0;
//	float fcVelbi_v_2; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	float fcVelbi_v_2 = 1.0;
//	float fcVelbi_w_1; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	float fcVelbi_w_1 = 0.0;
//	float fcVelbi_w_2; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
	float fcVelbi_w_2 = 1.0;
	float Ubi = 0.0;
	float Vbi = 0.0;
	float Wbi = 0.0;
	AlphaBeta gyroNEDx;
	AlphaBeta gyroNEDy;
	AlphaBeta gyroNEDz;
	AlphaBeta accelNEDBODYx;
	AlphaBeta accelNEDBODYy;
	AlphaBeta accelNEDBODYz;
//	float accelNEDBODYzNorm; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
//	float accelNEDBODYzNorm = 9.81; // facteur de charge en g et non en m/s2 (etape 3c.4, 10/12/2026)
	float accelNEDBODYzNorm = 1.0;
	AlphaBeta GyroModule;
	AlphaBeta AccelModule;
	AlphaBeta RollAHRS;
	AlphaBeta PitchAHRS;
	AlphaBeta UiPrimF;
	AlphaBeta ViPrimF;
	AlphaBeta WiPrimF;
	LowPassFilter GyroBiasx;
	LowPassFilter GyroBiasy;
	LowPassFilter GyroBiasz;
	SetGet TASbi;
	SetGet gyroCorrx;
	// etat Air de la fusion (vitesses air et baro-inertielles, altitudes, energie totale,
	// densite, incidence et derapage), ajoute a l'etape 3c.3b (10/12/2026)
	float Vh = 0.0;
	float DHeading = 0.0;
	float cosDHeading = 1.0;
	float sinDHeading = 0.0;
	float Bias_AoB = 0.0;
//	float Rho; // valeur 0 explicite : plus de constructeur global (etape 3c.3c, 10/12/2026)
//	float Rho = 1.226; // coherence avec RhoSLISA (etape 3c.4, 10/12/2026)
	float Rho = RhoSLISA;
	float Rhocorr = RhoSLISA;
	float Vzbaro = 0.0;
	float Vxbi = 0.0;
	float Vybi = 0.0;
	float Vzbi = 0.0;
	float ALTbi = 0.0;
	AlphaBeta ALTbiEnergy;
	AlphaBeta TASbiEnergy;
	AlphaBeta CAS;
	AlphaBeta ALT;
	AlphaBeta Ub;
	AlphaBeta Vb;
	AlphaBeta Wb;
	LowPassFilter AverageTotalEnergy;
	LowPassFilter BiasAoB;
	AlphaBeta Vztotbi;
	LowPassFilter ALTbiLP;
	LowPassFilter TASbiLP;
	SetGet TAS;
	SetGet AoA;
	SetGet AoB;
};
extern FusionState fusState;

// Etape 3c.4 (10/12/2026) : variables de travail de la fusion regroupees dans deux structures.
// Ce sont les anciennes variables locales de processIMU et de readSensors, devenues static
// dans FusionCore.cpp aux etapes 3a.3.1 et 3a.3.2 ; elles y gardent leur nom par des
// references static. Valeur 0 explicite (static mises a zero) : pas de constructeur global.
struct FusionImuWork {
	mpud::float_axes_t RawaccelISUNEDMPU; // xyz[3] = {0} dans axes_t
	float accelMaxx = 0.0;
	float accelMaxy = 0.0;
	float accelMaxz = 0.0;
	float accelMinx = 0.0;
	float accelMiny = 0.0;
	float accelMinz = 0.0;
	float accelAvgx = 0.0;
	float accelAvgy = 0.0;
	float accelAvgz = 0.0;
	int16_t gyromodulestable = 0;
	float GyrxzAmplitudeBIdyn = 0.0;
	int16_t gyrostable = 0;
	int16_t averagecount = 0;
	float GxBias = 0.0;
	float GyBias = 0.0;
	float GzBias = 0.0;
	float Gravx = 0.0;
	float Gravy = 0.0;
	float Gravz = 0.0;
	float PitchInit = 0.0;
	float RollInit = 0.0;
	float YawInit = 0.0;
	int16_t AttitudeInit = 0;
	float NAccel = 0.0;
	float PitchPrim = 0.0;
	float RollPrim = 0.0;
};
extern FusionImuWork fusImuWork;
struct FusionAirWork {
	float CL = 0.0;
	float prevCL = 0.0;
	float dAoA = 0.0;
	float AoARaw = 0.0;
	float AccelzFiltAoA = 0.0;
	float Vgx = 0.0;
	float Vgy = 0.0;
	float VgxPrev = 0.0;
	float VgyPrev = 0.0;
	float Vgxpast[15] = {};
	float Vgypast[15] = {};
	float Vhbipast[15] = {};
	float DeltaVgx = 0.0;
	float DeltaVgy = 0.0;
	float SegmentSquare = 0.0;
	float Segment = 0.0;
	float MidSegmentx = 0.0;
	float MidSegmenty = 0.0;
	float Median = 0.0;
	float MedianDirx = 0.0;
	float MedianDiry = 0.0;
	float Windx = 0.0;
	float Windy = 0.0;
	float Windxalt = 0.0;
	float Windyalt = 0.0;
	float fcWind = 0.0;
	float fcWind1 = 0.0;
	float fcWind2 = 0.0;
	float FilteredWindx = 0.0;
	float FilteredWindy = 0.0;
	float VhPrev = 0.0;
	float VhAvg = 0.0;
	float VhHeading = 0.0;
	bool ALTbiFirstPass = false;
	int16_t tickDSR = 0;
};
extern FusionAirWork fusAirWork;

// Variables de sensor.cpp utilisees par FusionCore.cpp.
// Celles deja declarees dans sensor.h ou Attitude.h ne sont pas repetees.
//extern float              AccelGravModuleFilt;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             AccelGravModuleFilt;  // static retire dans sensor.cpp
//extern float              BiasQuatGx;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             BiasQuatGx;  // static retire dans sensor.cpp
//extern float              BiasQuatGy;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             BiasQuatGy;  // static retire dans sensor.cpp
//extern float              BiasQuatGz;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             BiasQuatGz;  // static retire dans sensor.cpp
//extern float              GRAVITY;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             GRAVITY;  // static retire dans sensor.cpp
//extern float              GravityModule;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             GravityModule;  // static retire dans sensor.cpp
//extern float              Pitch;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             Pitch;  // static retire dans sensor.cpp
//extern float              Rhocorr;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &             Rhocorr;  // static retire dans sensor.cpp
//extern float              Roll;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             Roll;  // static retire dans sensor.cpp
//extern float              RollModule;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             RollModule;  // static retire dans sensor.cpp
//extern float              RollModuleLevel;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             RollModuleLevel;  // static retire dans sensor.cpp
//extern float              TASbiSquare;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             TASbiSquare;  // static retire dans sensor.cpp
//extern float              Ubi;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             Ubi;  // static retire dans sensor.cpp
//extern float              UbiPrim;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             UbiPrim;  // static retire dans sensor.cpp
//extern float              UiPrim;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             UiPrim;  // static retire dans sensor.cpp
//extern float              Vbi;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             Vbi;  // static retire dans sensor.cpp
//extern float              VbiPrim;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             VbiPrim;  // static retire dans sensor.cpp
//extern float              ViPrim;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             ViPrim;  // static retire dans sensor.cpp
//extern float              Wbi;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             Wbi;  // static retire dans sensor.cpp
//extern float              WbiPrim;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             WbiPrim;  // static retire dans sensor.cpp
//extern float              WiPrim;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             WiPrim;  // static retire dans sensor.cpp
//extern float              Yaw;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             Yaw;  // static retire dans sensor.cpp
//extern float              cosPitch;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             cosPitch;  // static retire dans sensor.cpp
//extern float              cosRoll;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             cosRoll;  // static retire dans sensor.cpp
//extern float              dtGyr;  // static retire dans sensor.cpp // remplace par une reference sur fusImuIn (etape 3c.2, 09/12/2026)
extern float &             dtGyr;  // static retire dans sensor.cpp
//extern int64_t            gyroTime;  // static retire dans sensor.cpp // remplace par une reference sur fusImuIn (etape 3c.2, 09/12/2026)
extern int64_t &           gyroTime;  // static retire dans sensor.cpp
//extern int32_t            gyrobiastemptimer;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern int32_t &           gyrobiastemptimer;  // static retire dans sensor.cpp
//extern int64_t            prevgyroTime;  // static retire dans sensor.cpp // remplace par une reference sur fusImuIn (etape 3c.2, 09/12/2026)
extern int64_t &           prevgyroTime;  // static retire dans sensor.cpp
//extern float              sinPitch;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             sinPitch;  // static retire dans sensor.cpp
//extern float              sinRoll;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             sinRoll;  // static retire dans sensor.cpp
extern char               str[500];  // static retire dans sensor.cpp
//extern AlphaBeta          AccelModule; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         AccelModule;
//extern float              AccelModulePrimLevel; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             AccelModulePrimLevel;
//extern SetGet             AoA; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern SetGet &            AoA;
//extern SetGet             AoB; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern SetGet &            AoB;
//extern uint16_t           BIAS_Init; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern uint16_t &          BIAS_Init;
//extern AlphaBeta          CAS; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern AlphaBeta &         CAS;
//extern float              CTmultCS; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             CTmultCS;
//extern float              C_S; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             C_S;
//extern float              C_T; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             C_T;
//extern float              CurrentBeta; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             CurrentBeta;
//extern float              DistCGVario; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &             DistCGVario;
//extern float              DynPeriodVelbi; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             DynPeriodVelbi;
//extern float              GnssTrack; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             GnssTrack;
//extern AlphaBeta          GnssVx; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern AlphaBeta &         GnssVx;
//extern AlphaBeta          GnssVy; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern AlphaBeta &         GnssVy;
//extern mpud::float_axes_t GravIMU; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & GravIMU;
//extern float              GravModuleLP; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             GravModuleLP;
//extern mpud::float_axes_t GroundGyroBias; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & GroundGyroBias;
//extern LowPassFilter      GyroBiasx; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern LowPassFilter &     GyroBiasx;
//extern LowPassFilter      GyroBiasy; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern LowPassFilter &     GyroBiasy;
//extern LowPassFilter      GyroBiasz; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern LowPassFilter &     GyroBiasz;
//extern AlphaBeta          GyroModule; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         GyroModule;
//extern float              GyroModulePrimLevel; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             GyroModulePrimLevel;
//extern mpud::float_axes_t NewGroundGyroBias; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & NewGroundGyroBias;
//extern AlphaBeta          PitchAHRS; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         PitchAHRS;
//extern mpud::float_axes_t PrevaccelISUNEDMPU; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & PrevaccelISUNEDMPU;
//extern mpud::float_axes_t PrevgyroRPS; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & PrevgyroRPS;
//extern float              PseudoHeadingPrim; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             PseudoHeadingPrim;
//extern AlphaBeta          RollAHRS; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         RollAHRS;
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
//extern SetGet             TAS; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern SetGet &            TAS;
//extern SetGet             TASbi; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern SetGet &            TASbi;
//extern AlphaBeta          Ub; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern AlphaBeta &         Ub;
//extern AlphaBeta          UiPrimF; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         UiPrimF;
//extern AlphaBeta          Vb; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern AlphaBeta &         Vb;
//extern AlphaBeta          ViPrimF; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         ViPrimF;
//extern AlphaBeta          Wb; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern AlphaBeta &         Wb;
//extern AlphaBeta          WiPrimF; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         WiPrimF;
//extern mpud::float_axes_t accelISUNEDBODY; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & accelISUNEDBODY;
//extern AlphaBeta          accelNEDBODYx; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         accelNEDBODYx;
//extern AlphaBeta          accelNEDBODYy; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         accelNEDBODYy;
//extern AlphaBeta          accelNEDBODYz; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         accelNEDBODYz;
//extern mpud::float_axes_t currentAccelBias; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern mpud::float_axes_t & currentAccelBias;
//extern mpud::float_axes_t currentAccelGain; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern mpud::float_axes_t & currentAccelGain;
//extern float              fcVelbi1; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             fcVelbi1;
//extern float              fcVelbi2; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             fcVelbi2;
//extern float              fcVelbi_v_1; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             fcVelbi_v_1;
//extern float              fcVelbi_v_2; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             fcVelbi_v_2;
//extern float              fcVelbi_w_1; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             fcVelbi_w_1;
//extern float              fcVelbi_w_2; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern float &             fcVelbi_w_2;
//extern mpud::float_axes_t gravISUNEDBODY; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & gravISUNEDBODY;
//extern mpud::float_axes_t gyroCorr; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & gyroCorr;
//extern SetGet             gyroCorrx; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern SetGet &            gyroCorrx;
//extern mpud::float_axes_t gyroISUNEDBODY; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & gyroISUNEDBODY;
//extern mpud::float_axes_t gyroISUNEDMPU; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & gyroISUNEDMPU;
//extern AlphaBeta          gyroNEDx; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         gyroNEDx;
//extern AlphaBeta          gyroNEDy; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         gyroNEDy;
//extern AlphaBeta          gyroNEDz; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern AlphaBeta &         gyroNEDz;
//extern mpud::float_axes_t gyroRPS; // remplace par une reference sur fusState (etape 3c.3a, 10/12/2026)
extern mpud::float_axes_t & gyroRPS;

// Etape 3a.3.2 : variables de sensor.cpp utilisees en plus par FusionAirInit() et FusionAirStep()
//extern AlphaBeta     ALT; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern AlphaBeta &    ALT;
//extern float         ALTbi;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        ALTbi;  // static retire dans sensor.cpp
//extern AlphaBeta     ALTbiEnergy; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern AlphaBeta &    ALTbiEnergy;
//extern LowPassFilter ALTbiLP; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern LowPassFilter & ALTbiLP;
//extern LowPassFilter AverageTotalEnergy; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern LowPassFilter & AverageTotalEnergy;
//extern LowPassFilter BiasAoB; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern LowPassFilter & BiasAoB;
//extern float         Bias_AoB; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        Bias_AoB;
//extern float         CLA; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &        CLA;
//extern float         DHeading;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        DHeading;  // static retire dans sensor.cpp
//extern AlphaBeta     GnssVz; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern AlphaBeta &    GnssVz;
//extern float         KAoB; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &        KAoB;
//extern float         KGx; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &        KGx;
//extern AlphaBeta     PSerr; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern AlphaBeta &    PSerr;
//extern float         Rho;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        Rho;  // static retire dans sensor.cpp
//extern AlphaBeta     TASbiEnergy; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern AlphaBeta &    TASbiEnergy;
//extern LowPassFilter TASbiLP; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern LowPassFilter & TASbiLP;
//extern float         Vh;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        Vh;  // static retire dans sensor.cpp
//extern float         Vxbi;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        Vxbi;  // static retire dans sensor.cpp
//extern float         Vybi;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        Vybi;  // static retire dans sensor.cpp
//extern float         Vzbaro;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        Vzbaro;  // static retire dans sensor.cpp
//extern float         Vzbi;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        Vzbi;  // static retire dans sensor.cpp
//extern AlphaBeta     Vztotbi; // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern AlphaBeta &    Vztotbi;
//extern float         WingLoad; // remplace par une reference sur fusParams (etape 3c.1, 09/12/2026)
extern float &        WingLoad;
//extern float         cosDHeading;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        cosDHeading;  // static retire dans sensor.cpp
//extern float         dtStat;  // static retire dans sensor.cpp // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern float &        dtStat;  // static retire dans sensor.cpp
//extern float         dtdynP;  // static retire dans sensor.cpp // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern float &        dtdynP;  // static retire dans sensor.cpp
//extern SetGet        dynP; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern SetGet &       dynP;
//extern float         sinDHeading;  // static retire dans sensor.cpp // remplace par une reference sur fusState (etape 3c.3b, 10/12/2026)
extern float &        sinDHeading;  // static retire dans sensor.cpp
//extern SetGet        statP; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern SetGet &       statP;
//extern LowPassFilter temperatureLP; // remplace par une reference sur fusAirIn (etape 3c.2, 09/12/2026)
extern LowPassFilter & temperatureLP;

// #define RhoSLISA deplace avant struct FusionState (etape 3c.3b, 10/12/2026)

// Ancienne variable locale de processIMU, definie dans FusionCore.cpp ;
// processIMU l'ecrit toujours dans les trames $S1.
//extern float NAccel; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
extern float & NAccel;

void FusionImuInit();
void FusionImuGyro( const mpud::raw_axes_t &gyroRaw );
void FusionImuAccel( const mpud::raw_axes_t &accelRaw );
void FusionImuStep();
void FusionAirInit(); // etape 3a.3.2
void FusionAirStep(); // etape 3a.3.2

#endif // FUSIONCORE_H
