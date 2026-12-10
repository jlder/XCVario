/*
 * FusionCore.cpp
 *
 * Etape 3a.3.1 du fil "Code Vario restructuration" (09/12/2026).
 * Calcul de processIMU deplace a l'identique depuis sensor.cpp (version 6a2c557).
 * Les lignes sont celles de sensor.cpp, sans modification, sauf :
 *   - les anciennes variables locales de processIMU qui gardent leur valeur d'une iteration
 *     a l'autre sont declarees ici, en static (NAccel globale, car ecrite dans $S1) ;
 *     leur ancienne declaration est en commentaire dans FusionImuInit(), suivie de
 *     l'affectation de la valeur initiale quand il y en avait une ;
 *   - opt_TE est lu a la fin de FusionImuInit(), donc avant (et non apres) le choix des
 *     trames dans processIMU : ces deux groupes d'affectations sont independants.
 * Etape 3a.3.2 (09/12/2026) : calcul de readSensors ajoute de la meme facon (FusionAirInit,
 * FusionAirStep). Les tableaux Vgxpast, Vgypast et Vhbipast sont remis a zero par une boucle,
 * a la place de l'initialisation {0.0, ...} de leur ancienne declaration.
 * Les #include sont ceux de sensor.cpp (lignes 4 a 80), dans le meme ordre, pour que
 * abs(), sqrt() et pow() soient resolus vers les memes surcharges qu'avant.
 */

#include "sensor.h"

#include "Cipher.h"
#include "BME280_ESP32_SPI.h"
#include <driver/adc.h>
#include <driver/gpio.h>
#include "mcp3221.h"
#include "mcp4018.h"
#include "ESP32NVS.h"
#include "MP5004DP.h"
#include "MS4525DO.h"
#include "ABPMRR.h"
#include "BMPVario.h"
#include "BTSender.h"
#include "Protocols.h"
#include "DS18B20.h"
#include "Setup.h"
#include "ESPAudio.h"
#include "SetupMenu.h"
#include "ESPRotary.h"
#include "AnalogInput.h"
#include "Atmosphere.h"
#include "IpsDisplay.h"
#include "S2F.h"
#include "Version.h"
#include "Polars.h"
#include "Flarm.h"
#include "Blackboard.h"
#include "SetupMenuValFloat.h"

#include <SPI.h>
#include <AdaptUGC.h>
#include <OTA.h>
#include "SetupNG.h"
#include "Switch.h"
#include "AverageVario.h"

#include "MPU.hpp"        // main file, provides the class itself
#include "mpu/math.hpp"   // math helper for dealing with MPU data
#include "mpu/types.hpp"  // MPU data types and definitions
#include "I2Cbus.hpp"
#include "KalmanMPU6050.h"
#include "WifiApp.h"
#include "WifiClient.h"
#include "Serial.h"
#include "LeakTest.h"
#include "Units.h"
#include "Flap.h"
#include "SPL06-007.h"
#include "StraightWind.h"
#include "CircleWind.h"
#include <coredump_to_server.h>
#include "canbus.h"
#include "Router.h"

#include "UbloxGNSSdecode.h"

#include "sdkconfig.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_task_wdt.h>
#include <esp_log.h>
#include <esp32/rom/miniz.h>
#include <esp32-hal-adc.h> // needed for adc pin reset
#include <soc/sens_reg.h> // needed for adc pin reset
#include <esp_sleep.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <nvs_flash.h>
#include <string>
#include <cstdio>
#include <cstring>
#include "DataMonitor.h"
#include "AdaptUGC.h"
#include "CenterAid.h"
#include "MPU.hpp"

#include "FusionFilters.h"
#include "Attitude.h"
#include "FusionCore.h"

// Etape 3c.1 (09/12/2026) : instance unique des parametres de fusion, et references qui
// gardent les anciens noms (declarees extern dans sensor.h, FusionCore.h et Attitude.h).
FusionParams fusParams;
float & CLA = fusParams.CLA;
float & KAoB = fusParams.KAoB;
float & KGx = fusParams.KGx;
float & WingLoad = fusParams.WingLoad;
mpud::float_axes_t & currentAccelBias = fusParams.currentAccelBias;
mpud::float_axes_t & currentAccelGain = fusParams.currentAccelGain;
float & DistCGVario = fusParams.DistCGVario;
float & S_S = fusParams.S_S;
float & S_T = fusParams.S_T;
float & C_S = fusParams.C_S;
float & C_T = fusParams.C_T;
float & STmultSS = fusParams.STmultSS;
float & STmultCS = fusParams.STmultCS;
float & SSmultCT = fusParams.SSmultCT;
float & CTmultCS = fusParams.CTmultCS;
float & opt_TE = fusParams.opt_TE;
float & Mahonykp = fusParams.Mahonykp;
float & MagdwickBeta = fusParams.MagdwickBeta;
float & PeriodVelbi = fusParams.PeriodVelbi;
float & LastPeriodVelbi = fusParams.LastPeriodVelbi;
float & ALTbiN = fusParams.ALTbiN;
float & TASbiN = fusParams.TASbiN;
float & VztotbiN = fusParams.VztotbiN;
bool & NALTbiTASbiChanged = fusParams.NALTbiTASbiChanged;
bool & VztotbiNChanged = fusParams.VztotbiNChanged;

// Etape 3c.2 (09/12/2026) : instances uniques des entrees de la fusion, et references qui
// gardent les anciens noms (declarees extern dans sensor.h et FusionCore.h).
FusionImuIn fusImuIn;
mpud::float_axes_t & accelG = fusImuIn.accelG;
mpud::float_axes_t & gyroDPS = fusImuIn.gyroDPS;
int64_t & gyroTime = fusImuIn.gyroTime;
int64_t & prevgyroTime = fusImuIn.prevgyroTime;
float & dtGyr = fusImuIn.dtGyr;
FusionAirIn fusAirIn;
float & dtStat = fusAirIn.dtStat;
float & dtdynP = fusAirIn.dtdynP;
AlphaBeta & GnssVx = fusAirIn.GnssVx;
AlphaBeta & GnssVy = fusAirIn.GnssVy;
AlphaBeta & GnssVz = fusAirIn.GnssVz;
AlphaBeta & PSerr = fusAirIn.PSerr;
LowPassFilter & temperatureLP = fusAirIn.temperatureLP;
SetGet & statP = fusAirIn.statP;
SetGet & dynP = fusAirIn.dynP;

// Etape 3c.3a (10/12/2026) : instance unique de l'etat de la fusion, et references qui
// gardent les anciens noms (declarees extern dans sensor.h, FusionCore.h et Attitude.h).
FusionState fusState;
float & GyroModulePrimLevel = fusState.GyroModulePrimLevel;
float & AccelModulePrimLevel = fusState.AccelModulePrimLevel;
float & DynPeriodVelbi = fusState.DynPeriodVelbi;
float & GravModuleLP = fusState.GravModuleLP;
mpud::float_axes_t & PrevaccelISUNEDMPU = fusState.PrevaccelISUNEDMPU;
mpud::float_axes_t & accelISUNEDBODY = fusState.accelISUNEDBODY;
mpud::float_axes_t & gyroRPS = fusState.gyroRPS;
mpud::float_axes_t & PrevgyroRPS = fusState.PrevgyroRPS;
mpud::float_axes_t & gyroISUNEDMPU = fusState.gyroISUNEDMPU;
mpud::float_axes_t & gyroISUNEDBODY = fusState.gyroISUNEDBODY;
mpud::float_axes_t & gyroCorr = fusState.gyroCorr;
float & GravityModule = fusState.GravityModule;
// etat Air, ajoute a fusState (etape 3c.3b, 10/12/2026)
float & Vh = fusState.Vh;
float & DHeading = fusState.DHeading;
float & cosDHeading = fusState.cosDHeading;
float & sinDHeading = fusState.sinDHeading;
float & Bias_AoB = fusState.Bias_AoB;
float & Rho = fusState.Rho;
float & Rhocorr = fusState.Rhocorr;
float & Vzbaro = fusState.Vzbaro;
float & Vxbi = fusState.Vxbi;
float & Vybi = fusState.Vybi;
float & Vzbi = fusState.Vzbi;
float & ALTbi = fusState.ALTbi;
AlphaBeta & ALTbiEnergy = fusState.ALTbiEnergy;
AlphaBeta & TASbiEnergy = fusState.TASbiEnergy;
AlphaBeta & CAS = fusState.CAS;
AlphaBeta & ALT = fusState.ALT;
AlphaBeta & Ub = fusState.Ub;
AlphaBeta & Vb = fusState.Vb;
AlphaBeta & Wb = fusState.Wb;
LowPassFilter & AverageTotalEnergy = fusState.AverageTotalEnergy;
LowPassFilter & BiasAoB = fusState.BiasAoB;
AlphaBeta & Vztotbi = fusState.Vztotbi;
LowPassFilter & ALTbiLP = fusState.ALTbiLP;
LowPassFilter & TASbiLP = fusState.TASbiLP;
SetGet & TAS = fusState.TAS;
SetGet & AoA = fusState.AoA;
SetGet & AoB = fusState.AoB;
float & AccelGravModuleFilt = fusState.AccelGravModuleFilt;
int32_t & gyrobiastemptimer = fusState.gyrobiastemptimer;
float & Pitch = fusState.Pitch;
float & Roll = fusState.Roll;
float & RollModule = fusState.RollModule;
float & RollModuleLevel = fusState.RollModuleLevel;
float & Yaw = fusState.Yaw;
float & q0 = fusState.q0;
float & q1 = fusState.q1;
float & q2 = fusState.q2;
float & q3 = fusState.q3;
float & BiasQuatGx = fusState.BiasQuatGx;
float & BiasQuatGy = fusState.BiasQuatGy;
float & BiasQuatGz = fusState.BiasQuatGz;
float & cosRoll = fusState.cosRoll;
float & sinRoll = fusState.sinRoll;
float & cosPitch = fusState.cosPitch;
float & sinPitch = fusState.sinPitch;
float & UiPrim = fusState.UiPrim;
float & ViPrim = fusState.ViPrim;
float & WiPrim = fusState.WiPrim;
float & TASbiSquare = fusState.TASbiSquare;
float & GnssTrack = fusState.GnssTrack;
float & PseudoHeadingPrim = fusState.PseudoHeadingPrim;
mpud::float_axes_t & GravIMU = fusState.GravIMU;
mpud::float_axes_t & gravISUNEDBODY = fusState.gravISUNEDBODY;
mpud::float_axes_t & GroundGyroBias = fusState.GroundGyroBias;
mpud::float_axes_t & NewGroundGyroBias = fusState.NewGroundGyroBias;
float & UbiPrim = fusState.UbiPrim;
float & VbiPrim = fusState.VbiPrim;
float & WbiPrim = fusState.WbiPrim;
float & CurrentBeta = fusState.CurrentBeta;
uint16_t & BIAS_Init = fusState.BIAS_Init;
float & GRAVITY = fusState.GRAVITY;
float & fcVelbi1 = fusState.fcVelbi1;
float & fcVelbi2 = fusState.fcVelbi2;
float & fcVelbi_v_1 = fusState.fcVelbi_v_1;
float & fcVelbi_v_2 = fusState.fcVelbi_v_2;
float & fcVelbi_w_1 = fusState.fcVelbi_w_1;
float & fcVelbi_w_2 = fusState.fcVelbi_w_2;
float & Ubi = fusState.Ubi;
float & Vbi = fusState.Vbi;
float & Wbi = fusState.Wbi;
AlphaBeta & gyroNEDx = fusState.gyroNEDx;
AlphaBeta & gyroNEDy = fusState.gyroNEDy;
AlphaBeta & gyroNEDz = fusState.gyroNEDz;
AlphaBeta & accelNEDBODYx = fusState.accelNEDBODYx;
AlphaBeta & accelNEDBODYy = fusState.accelNEDBODYy;
AlphaBeta & accelNEDBODYz = fusState.accelNEDBODYz;
float & accelNEDBODYzNorm = fusState.accelNEDBODYzNorm;
AlphaBeta & GyroModule = fusState.GyroModule;
AlphaBeta & AccelModule = fusState.AccelModule;
AlphaBeta & RollAHRS = fusState.RollAHRS;
AlphaBeta & PitchAHRS = fusState.PitchAHRS;
AlphaBeta & UiPrimF = fusState.UiPrimF;
AlphaBeta & ViPrimF = fusState.ViPrimF;
AlphaBeta & WiPrimF = fusState.WiPrimF;
LowPassFilter & GyroBiasx = fusState.GyroBiasx;
LowPassFilter & GyroBiasy = fusState.GyroBiasy;
LowPassFilter & GyroBiasz = fusState.GyroBiasz;
SetGet & TASbi = fusState.TASbi;
SetGet & gyroCorrx = fusState.gyroCorrx;

// Etape 3c.4 (10/12/2026) : instances uniques des variables de travail de la fusion, et references
// qui gardent les anciens noms (static, sauf NAccel declaree extern dans FusionCore.h).
FusionImuWork fusImuWork;
FusionAirWork fusAirWork;

// Anciennes variables locales de processIMU (etape 3a.3.1), initialisees par FusionImuInit()
//static mpud::float_axes_t RawaccelISUNEDMPU; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static mpud::float_axes_t & RawaccelISUNEDMPU = fusImuWork.RawaccelISUNEDMPU;
//static float accelMaxx; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & accelMaxx = fusImuWork.accelMaxx;
//static float accelMaxy; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & accelMaxy = fusImuWork.accelMaxy;
//static float accelMaxz; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & accelMaxz = fusImuWork.accelMaxz;
//static float accelMinx; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & accelMinx = fusImuWork.accelMinx;
//static float accelMiny; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & accelMiny = fusImuWork.accelMiny;
//static float accelMinz; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & accelMinz = fusImuWork.accelMinz;
//static float accelAvgx; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & accelAvgx = fusImuWork.accelAvgx;
//static float accelAvgy; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & accelAvgy = fusImuWork.accelAvgy;
//static float accelAvgz; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & accelAvgz = fusImuWork.accelAvgz;
//static int16_t gyromodulestable; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static int16_t & gyromodulestable = fusImuWork.gyromodulestable;
//static float GyrxzAmplitudeBIdyn; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & GyrxzAmplitudeBIdyn = fusImuWork.GyrxzAmplitudeBIdyn;
//static int16_t gyrostable; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static int16_t & gyrostable = fusImuWork.gyrostable;
//static int16_t averagecount; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static int16_t & averagecount = fusImuWork.averagecount;
//static float GxBias; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & GxBias = fusImuWork.GxBias;
//static float GyBias; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & GyBias = fusImuWork.GyBias;
//static float GzBias; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & GzBias = fusImuWork.GzBias;
//static float Gravx; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & Gravx = fusImuWork.Gravx;
//static float Gravy; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & Gravy = fusImuWork.Gravy;
//static float Gravz; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & Gravz = fusImuWork.Gravz;
//static float PitchInit; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & PitchInit = fusImuWork.PitchInit;
//static float RollInit; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & RollInit = fusImuWork.RollInit;
//static float YawInit; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & YawInit = fusImuWork.YawInit;
//static int16_t AttitudeInit; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static int16_t & AttitudeInit = fusImuWork.AttitudeInit;
//float NAccel;  // declare dans FusionCore.h : ecrit dans les trames $S1 par processIMU // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
float & NAccel = fusImuWork.NAccel;
//static float PitchPrim; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & PitchPrim = fusImuWork.PitchPrim;
//static float RollPrim; // remplace par une reference sur fusImuWork (etape 3c.4, 10/12/2026)
static float & RollPrim = fusImuWork.RollPrim;

// Anciennes variables locales de readSensors (etape 3a.3.2), initialisees par FusionAirInit()
//static float CL; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & CL = fusAirWork.CL;
//static float prevCL; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & prevCL = fusAirWork.prevCL;
//static float dAoA; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & dAoA = fusAirWork.dAoA;
//static float AoARaw; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & AoARaw = fusAirWork.AoARaw;
//static float AccelzFiltAoA; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & AccelzFiltAoA = fusAirWork.AccelzFiltAoA;
//static float Vgx; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & Vgx = fusAirWork.Vgx;
//static float Vgy; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & Vgy = fusAirWork.Vgy;
//static float VgxPrev; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & VgxPrev = fusAirWork.VgxPrev;
//static float VgyPrev; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & VgyPrev = fusAirWork.VgyPrev;
//static float Vgxpast[15]; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float (&Vgxpast)[15] = fusAirWork.Vgxpast;
//static float Vgypast[15]; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float (&Vgypast)[15] = fusAirWork.Vgypast;
//static float Vhbipast[15]; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float (&Vhbipast)[15] = fusAirWork.Vhbipast;
//static float DeltaVgx; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & DeltaVgx = fusAirWork.DeltaVgx;
//static float DeltaVgy; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & DeltaVgy = fusAirWork.DeltaVgy;
//static float SegmentSquare; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & SegmentSquare = fusAirWork.SegmentSquare;
//static float Segment; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & Segment = fusAirWork.Segment;
//static float MidSegmentx; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & MidSegmentx = fusAirWork.MidSegmentx;
//static float MidSegmenty; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & MidSegmenty = fusAirWork.MidSegmenty;
//static float Median; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & Median = fusAirWork.Median;
//static float MedianDirx; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & MedianDirx = fusAirWork.MedianDirx;
//static float MedianDiry; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & MedianDiry = fusAirWork.MedianDiry;
//static float Windx; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & Windx = fusAirWork.Windx;
//static float Windy; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & Windy = fusAirWork.Windy;
//static float Windxalt; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & Windxalt = fusAirWork.Windxalt;
//static float Windyalt; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & Windyalt = fusAirWork.Windyalt;
//static float fcWind; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & fcWind = fusAirWork.fcWind;
//static float fcWind1; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & fcWind1 = fusAirWork.fcWind1;
//static float fcWind2; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & fcWind2 = fusAirWork.fcWind2;
//static float FilteredWindx; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & FilteredWindx = fusAirWork.FilteredWindx;
//static float FilteredWindy; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & FilteredWindy = fusAirWork.FilteredWindy;
//static float VhPrev; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & VhPrev = fusAirWork.VhPrev;
//static float VhAvg; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & VhAvg = fusAirWork.VhAvg;
//static float VhHeading; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static float & VhHeading = fusAirWork.VhHeading;
//static bool ALTbiFirstPass; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static bool & ALTbiFirstPass = fusAirWork.ALTbiFirstPass;
//static int16_t tickDSR; // remplace par une reference sur fusAirWork (etape 3c.4, 10/12/2026)
static int16_t & tickDSR = fusAirWork.tickDSR;

void FusionImuInit()
{
	// MPU data
//	mpud::float_axes_t RawaccelISUNEDMPU; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	mpud::float_axes_t deltaGyroRPS;
	mpud::float_axes_t GyroRPSPrim;
	mpud::float_axes_t GyroRPSFilt;
	GyroRPSPrim.x = 0.0;
	GyroRPSFilt.x = 0.0;
	GyroRPSPrim.y = 0.0;
	GyroRPSFilt.y = 0.0;
	GyroRPSPrim.z = 0.0;
	GyroRPSFilt.z = 0.0;

	mpud::float_axes_t deltaaccelISUNEDMPU;
	mpud::float_axes_t accelISUNEDMPUPrim;
	mpud::float_axes_t accelISUNEDMPU;
	accelISUNEDMPUPrim.x = 0.0;
	accelISUNEDMPU.x = 0.0;
	accelISUNEDMPUPrim.y = 0.0;
	accelISUNEDMPU.y = 0.0;
	accelISUNEDMPUPrim.z = 0.0;
	accelISUNEDMPU.z = -9.807;

	#define GroundAccelprimlimit 2.5 // m/s3
	#define	GroundGyroprimlimit 0.55// rad/s2
	// variables for accel calibration
//	float accelMaxx = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	accelMaxx = 0.0;
//	float accelMaxy = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	accelMaxy = 0.0;
//	float accelMaxz = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	accelMaxz = 0.0;
//	float accelMinx = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	accelMinx = 0.0;
//	float accelMiny = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	accelMiny = 0.0;
//	float accelMinz = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	accelMinz = 0.0;
//	float accelAvgx = 0.0;	 // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	accelAvgx = 0.0;	
//	float accelAvgy = 0.0;	 // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	accelAvgy = 0.0;	
//	float accelAvgz = 0.0;	 // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	accelAvgz = 0.0;	
//	int16_t gyromodulestable = 8; // MOD#6 improve accel calibration // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	gyromodulestable = 8; // MOD#6 improve accel calibration
//	float GyrxzAmplitudeBIdyn = 0.0;	 // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	GyrxzAmplitudeBIdyn = 0.0;	

	GravIMU.x = 0.0;
	GravIMU.y = 0.0;
	GravIMU.z = 0.0;
	
	// variables for bias estimation
//	int16_t gyrostable = 0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	gyrostable = 0;
//	int16_t averagecount = 0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	averagecount = 0;
//	float GxBias = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	GxBias = 0.0;
//	float GyBias = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	GyBias = 0.0;
//	float GzBias = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	GzBias = 0.0;
	// variables for gravity estimation
//	float Gravx = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	Gravx = 0.0;
//	float Gravy = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	Gravy = 0.0;
//	float Gravz = 0.0;	 // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	Gravz = 0.0;	
	// variables for Euler/quaternion initialisation
//	float PitchInit = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	PitchInit = 0.0;
//	float RollInit = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	RollInit = 0.0;
//	float YawInit = 0.0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	YawInit = 0.0;
//	int16_t AttitudeInit = 0; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	AttitudeInit = 0;
	
	// initialize prevgyrotime
	prevgyroTime = esp_timer_get_time()/1000.0;
	PrevgyroRPS.x = 0.0;
	PrevgyroRPS.y = 0.0;
	PrevgyroRPS.z = 0.0;
	PrevaccelISUNEDMPU.x = 0.0;
	PrevaccelISUNEDMPU.y = 0.0;
	PrevaccelISUNEDMPU.z = -9.807;
	
	// alpha beta gyros parameters
	#define NGyro 5 //  AB Filter parameter
	#define Gyrodt 0.025 // typical Gyro dt	
	#define GyroOutlier 4.0 // 4 rad/s maximum variation sample to sample
	#define Gyromin -4.0
	#define Gyromax 4.0
	//gyroRPSx.ABinit( NGyro, Gyrodt, GyroOutlier, Gyromin, Gyromax );
	//gyroRPSy.ABinit( NGyro, Gyrodt, GyroOutlier, Gyromin, Gyromax );
	//gyroRPSz.ABinit( NGyro, Gyrodt, GyroOutlier, Gyromin, Gyromax );
	gyroNEDx.ABinit( NGyro, Gyrodt, GyroOutlier, Gyromin, Gyromax );
	gyroNEDy.ABinit( NGyro, Gyrodt, GyroOutlier, Gyromin, Gyromax );
	gyroNEDz.ABinit( NGyro, Gyrodt, GyroOutlier, Gyromin, Gyromax );	

	// alpha beta accels parameters
//	float NAccel = 5.0; //  AB Filter N parameter // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	NAccel = 5.0; //  AB Filter N parameter
	#define Accdt 0.025 // typical Acc dt	
	#define AccelOutlier 60.0 // 60 m/s² maximum variation sample to sample
	#define Accelmin -60.0
	#define Accelmax 60.0
	accelNEDBODYx.ABinit( NAccel, Accdt, AccelOutlier, Accelmin, Accelmax );
	accelNEDBODYy.ABinit( NAccel, Accdt, AccelOutlier, Accelmin, Accelmax );	
	accelNEDBODYz.ABinit( NAccel, Accdt, AccelOutlier, Accelmin, Accelmax );	
	
	// alpha beta gyro and accel module parameters
	#define NModule 4 //  AB Filter parameter
	#define Moduledt 0.025 // typical Module dt	
	GyroModule.ABinit( NModule, Moduledt );
	AccelModule.ABinit( NModule, Moduledt );

	// alpha beta AHRS parameters
	#define NAHRS 5 //  AB Filter parameter
	#define AHRSdt 0.025 // typical AHRS dt	
	#define AHRSOutliers 1.0 // remove outiliers 1.0 rad away from signal sample to sample
	#define AHRSmin -4.0
	#define AHRSmax 4.0
	RollAHRS.ABinit( NAHRS, AHRSdt, AHRSOutliers, AHRSmin, AHRSmax );
	PitchAHRS.ABinit( NAHRS, AHRSdt, AHRSOutliers, AHRSmin, AHRSmax );
	
	// alpha beta parameters for kinetic accels
	#define NIPRIM 10
	#define IPrimdt 0.025
	UiPrimF.ABinit( NIPRIM, IPrimdt );
	ViPrimF.ABinit( NIPRIM, IPrimdt );
	WiPrimF.ABinit( NIPRIM, IPrimdt );
	
	// LP filter initialization
	#define GyroCutoffPeriod 1200 //  very long term average ~1200 seconds
	GyroBiasx.LPinit( GyroCutoffPeriod, Gyrodt ); // LP period GyroCutoffPeriod seconds and sample period Gyrodt second
	GyroBiasy.LPinit( GyroCutoffPeriod, Gyrodt ); // LP period GyroCutoffPeriod seconds and sample period Gyrodt second
	GyroBiasz.LPinit( GyroCutoffPeriod, Gyrodt ); // LP period GyroCutoffPeriod seconds and sample period Gyrodt second
//	float PitchPrim; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
//	float RollPrim; // [3a.3.1] declaration deplacee en tete de FusionCore.cpp
	
	// compute once the filter parameters in functions of values in FLASH
	PeriodVelbi = velbi_period.get(); // period in second for baro/inertial velocity. period long enough to reduce effect of baro wind gradients
	LastPeriodVelbi = PeriodVelbi;
	
	Mahonykp = kp_Mahony.get(); // get last kp value from NV memory
	MagdwickBeta = Beta_Magdwick.get(); // get last ki value from NV memory
	ALTbiN = ALTbi_N.get(); // get last N for ALTbi A/B filter from NV memory
	TASbiN = TASbi_N.get(); // get last N for ALTbi A/B filter from NV memory	
	VztotbiN = Vztotbi_N.get(); // get last N for Vztotbi AB filter rom NV memory
	
	// use opt_TE as a switch to use the estimated gyro biais
	opt_TE = te_opt.get(); // get last d(TE)/dt calculation option
}

void FusionImuGyro( const mpud::raw_axes_t &gyroRaw )
{
			// compute precise dt between current and previous samples
			prevgyroTime = gyroTime;
			gyroTime = esp_timer_get_time()/1000.0; // record time of gyro measurement in milli second
			dtGyr = (gyroTime - prevgyroTime) / 1000.0; // period between last two valid samples in second
			// If dtGyr is negative or abnormaly high, skip filters and baro inertial and AHRS updates using dtGyr = 0
			if (dtGyr < 0.0 or dtGyr > 0.075) dtGyr = 0.0;
			gyroDPS = mpud::gyroDegPerSec(gyroRaw, GYRO_FS); // For compatibility with Eckhard code only. Convert raw gyro to Gyro_FS full scale in degre per second 
			gyroRPS = mpud::gyroRadPerSec(gyroRaw, GYRO_FS); // convert raw gyro to Gyro_FS full scale in radians per second
			// convert gyro coordinates to ISU : rad/s NED MPU and remove bias
			// TODO just for flight test. If Magdwick Beta and Mahonykp are set to zero for gyro drift analysis, do not apply bias estimation to gyro values
			if ( MagdwickBeta != 0.0 || Mahonykp != 0.0 ) {
				// if opt_TE = 1 no bias correction. if opt_TE = 2 bias correction
				if ( opt_TE == 1 ) {
					gyroISUNEDMPU.x = -(gyroRPS.z - GroundGyroBias.z);
					gyroISUNEDMPU.y = -(gyroRPS.y - GroundGyroBias.y);
					gyroISUNEDMPU.z = -(gyroRPS.x - GroundGyroBias.x);
				} else {
					gyroISUNEDMPU.x = -(gyroRPS.z - (GroundGyroBias.z - BiasQuatGx) );
					gyroISUNEDMPU.y = -(gyroRPS.y - (GroundGyroBias.y - BiasQuatGy) );
					gyroISUNEDMPU.z = -(gyroRPS.x - (GroundGyroBias.x - BiasQuatGz) );			
				}
			} else {
				gyroISUNEDMPU.x = -gyroRPS.z;
				gyroISUNEDMPU.y = -gyroRPS.y;
				gyroISUNEDMPU.z = -gyroRPS.x;
			}
			
			// convert NEDMPU to NEDBODY and apply bias estimation
			gyroISUNEDBODY.x = C_T * gyroISUNEDMPU.x + STmultSS * gyroISUNEDMPU.y + STmultCS * gyroISUNEDMPU.z; // + BiasQuatGx;
			gyroISUNEDBODY.y = C_S * gyroISUNEDMPU.y - S_S * gyroISUNEDMPU.z; //+ BiasQuatGy;
			gyroISUNEDBODY.z = -S_T * gyroISUNEDMPU.x + SSmultCT  * gyroISUNEDMPU.y + CTmultCS * gyroISUNEDMPU.z; // + BiasQuatGz;
			// update gyro filters
			gyroNEDx.ABupdate(dtGyr, gyroISUNEDBODY.x );
			gyroNEDy.ABupdate(dtGyr, gyroISUNEDBODY.y );			
			gyroNEDz.ABupdate(dtGyr, gyroISUNEDBODY.z );			
			// apply gyro filters
			gyroCorr.x = gyroNEDx.ABfilt();
			gyroCorrx.Set( gyroCorr.x );
			gyroCorr.y = gyroNEDy.ABfilt();
			gyroCorr.z = gyroNEDz.ABfilt();
}

void FusionImuAccel( const mpud::raw_axes_t &accelRaw )
{
			accelG = mpud::accelGravity(accelRaw, mpud::ACCEL_FS_8G);  // For compatibility with Eckhard code only. Convert raw data to to 8G full scale
			// convert accels coordinates to ISU : m/s² NED MPU
			RawaccelISUNEDMPU.x = ((-accelG.z*9.807) - currentAccelBias.x ) * currentAccelGain.x;
			RawaccelISUNEDMPU.y = ((-accelG.y*9.807) - currentAccelBias.y ) * currentAccelGain.y;
			RawaccelISUNEDMPU.z = ((-accelG.x*9.807) - currentAccelBias.z ) * currentAccelGain.z;

			// convert from MPU to BODY and filter with A/B
			accelISUNEDBODY.x = C_T * RawaccelISUNEDMPU.x + STmultSS * RawaccelISUNEDMPU.y + STmultCS * RawaccelISUNEDMPU.z + ( gyroCorr.y * gyroCorr.y + gyroCorr.z * gyroCorr.z ) * DistCGVario ;
			accelNEDBODYx.ABupdate( dtGyr, accelISUNEDBODY.x );
			accelISUNEDBODY.y = C_S * RawaccelISUNEDMPU.y - S_S * RawaccelISUNEDMPU.z;
			accelNEDBODYy.ABupdate( dtGyr, accelISUNEDBODY.y  );
			accelISUNEDBODY.z = -S_T * RawaccelISUNEDMPU.x + SSmultCT * RawaccelISUNEDMPU.y + CTmultCS * RawaccelISUNEDMPU.z ;
			accelNEDBODYz.ABupdate( dtGyr, accelISUNEDBODY.z );
			accelNEDBODYzNorm = -accelNEDBODYz.ABfilt() / GRAVITY;
}

void FusionImuStep()
{
		// compute acceleration module variation using unfiltered accels
		// update accel module filter
		AccelModule.ABupdate(dtGyr, sqrt(RawaccelISUNEDMPU.x * RawaccelISUNEDMPU.x + RawaccelISUNEDMPU.y * RawaccelISUNEDMPU.y + RawaccelISUNEDMPU.z * RawaccelISUNEDMPU.z ) );
		// asysmetric filter with fast raise and slow decay
		#define fcAccelLevel 3.0 // 3Hz low pass to filter 
		#define fcAL1 (40.0/(40.0+fcAccelLevel))
		#define fcAL2 (1.0-fcAL1)		
		if ( AccelModulePrimLevel < abs(AccelModule.ABprim()) ) {
			AccelModulePrimLevel = abs(AccelModule.ABprim());
		} else {
			AccelModulePrimLevel = fcAL1 * AccelModulePrimLevel +  fcAL2 * abs(AccelModule.ABprim());
		}
		// Adjust Accel A/B filter N value in function of accel module prim level
		// asysmetric filter with fast rise ~0.5 second and slow decay ~3 seconds period
		#define fcNRAccel 10.0 // 10.0Hz rise low pass to filter 
		#define fcNRA1 (40.0/(40.0+fcNRAccel))
		#define fcNRA2 (1.0-fcNRA1)
		#define fcNDAccel 1.0 // 1.0Hz decay low pass to filter 
		#define fcNDA1 (40.0/(40.0+fcNDAccel))
		#define fcNDA2 (1.0-fcNDA1)
		float NAccelupdt = AccelModulePrimLevel / 3.0;
		if (NAccelupdt < 6.0 ) NAccelupdt = 6.0;
		if (NAccelupdt > 30.0 ) NAccelupdt = 30.0;		
		if ( NAccel < NAccelupdt ) {
			NAccel = fcNRA1 * NAccel +  fcNRA2 * NAccelupdt;
		} else {
			NAccel = fcNDA1 * NAccel +  fcNDA2 * NAccelupdt;
		}		
		accelNEDBODYx.ABNupdt( NAccel );
		accelNEDBODYy.ABNupdt( NAccel );	
		accelNEDBODYz.ABNupdt( NAccel );		
		
		// compute gyro module variation using unfiltered gyros
		// update gyro module filter
		GyroModule.ABupdate( dtGyr, sqrt(gyroISUNEDMPU.x * gyroISUNEDMPU.x + gyroISUNEDMPU.y * gyroISUNEDMPU.y + gyroISUNEDMPU.z * gyroISUNEDMPU.z ) );
		// asymetric filter with fast raise and slow decay
		#define fcGyroLevel 3.0 // 3Hz low pass to filter 
		#define fcGL1 (40.0/(40.0+fcGyroLevel))
		#define fcGL2 (1.0-fcGL1)		
		if ( GyroModulePrimLevel < abs(GyroModule.ABprim()) ) {
			GyroModulePrimLevel = abs(GyroModule.ABprim());
		} else {
			GyroModulePrimLevel = fcGL1 * GyroModulePrimLevel +  fcGL2 * abs(GyroModule.ABprim());
		}

		// attitude initialization when XCVario starts during first 100 iterations 
		if ( AttitudeInit <= 100 ) { // initialize quaternions at xcvario start using first 100 samples
			if ( AttitudeInit >= 50 ) { // skip first 49 samples before calculating attitude from accels
				if ( AttitudeInit == 50 ) {
					RollInit = atan2(-accelNEDBODYy.ABfilt(), -accelNEDBODYz.ABfilt());
					PitchInit = asin( accelNEDBODYx.ABfilt()/ sqrt(accelNEDBODYx.ABfilt()* accelNEDBODYx.ABfilt()+ accelNEDBODYy.ABfilt()* accelNEDBODYy.ABfilt()+ accelNEDBODYz.ABfilt() * accelNEDBODYz.ABfilt() ));
					YawInit   = 0.0;
				} else {
					RollInit = RollInit + atan2(-accelNEDBODYy.ABfilt(), -accelNEDBODYz.ABfilt());
					PitchInit = PitchInit + asin( accelNEDBODYx.ABfilt()/ sqrt(accelNEDBODYx.ABfilt()* accelNEDBODYx.ABfilt()+ accelNEDBODYy.ABfilt()* accelNEDBODYy.ABfilt()+ accelNEDBODYz.ABfilt() * accelNEDBODYz.ABfilt() ));
					if ( AttitudeInit == 100 ) {
						RollInit = RollInit / 50.0;
						PitchInit = PitchInit / 50.0;
						q0=((cos(RollInit/2.0)*cos(PitchInit/2.0)*cos(YawInit/2.0)+sin(RollInit/2.0)*sin(PitchInit/2.0)*sin(YawInit/2.0)));
						q1=((sin(RollInit/2.0)*cos(PitchInit/2.0)*cos(YawInit/2.0)-cos(RollInit/2.0)*sin(PitchInit/2.0)*sin(YawInit/2.0)));
						q2=((cos(RollInit/2.0)*sin(PitchInit/2.0)*cos(YawInit/2.0)+sin(RollInit/2.0)*cos(PitchInit/2.0)*sin(YawInit/2.0)));
						q3=((cos(RollInit/2.0)*cos(PitchInit/2.0)*sin(YawInit/2.0)-sin(RollInit/2.0)*sin(PitchInit/2.0)*cos(YawInit/2.0)));						
					}
				}					
			}
			AttitudeInit++;			
		} else { // after xcvario is started and quaternion attitude initialized perform normal calculations
			if (!CALstream) { // if not in calibration mode MOD#8
				if ( TAS.Get() > 15.0 ) {	// Update IMU, only consider centrifugal forces if TAS > 15 m/s
					// estimate gravity in body frame taking into account centrifugal corrections
					//xSemaphoreTake( dataMutex, 3/portTICK_PERIOD_MS ); // prevent data conflicts for 3ms max.
					gravISUNEDBODY.x = accelNEDBODYx.ABfilt()- gyroCorr.y * TAS.Get() * AoA.Get() + gyroCorr.z * TAS.Get() * AoB.Get() - Rhocorr * CAS.ABprim();
					gravISUNEDBODY.y = accelNEDBODYy.ABfilt()- gyroCorr.z * TAS.Get() + gyroCorr.x * TAS.Get() * AoA.Get();
					gravISUNEDBODY.z = accelNEDBODYz.ABfilt()+ gyroCorr.y * TAS.Get() - gyroCorr.x * TAS.Get() * AoB.Get();
					//xSemaphoreGive( dataMutex );
				} else {
					// estimate gravity in body frame using accels only
					gravISUNEDBODY.x = accelNEDBODYx.ABfilt();
					gravISUNEDBODY.y = accelNEDBODYy.ABfilt();
					gravISUNEDBODY.z = accelNEDBODYz.ABfilt();
				}

				// Update quaternions
				if ( Mahonykp != 0.0 ) {
					MahonyUpdateIMU( dtGyr, gyroCorr.x, gyroCorr.y, gyroCorr.z, -gravISUNEDBODY.x, -gravISUNEDBODY.y, -gravISUNEDBODY.z, GravityModule );								
				} else {
					// Compute dynamic Beta
					if ( TAS.Get() > 15.0 ) {	// Compute dynamic Beta only when centrifugal forces are active, TAS > 15 m/s
						#define BetaRollMax 0.12 // Roll max to consider Beta increase 0.012 rad ~7°
						#define BetaRollx10 0.0 // Roll at which Beta is 10 times MagdwickBeta
						#define BetaGain  (BetaRollMax - BetaRollx10)
						#define MaxGravityError 0.12					
						GravModuleLP = 0.9 * GravModuleLP  + 0.1 * abs( GravityModule - GRAVITY );					
						if ( (RollModuleLevel < BetaRollMax) && ( GravModuleLP < MaxGravityError ) ) {
							CurrentBeta = MagdwickBeta * pow( 10.0, (BetaRollMax - RollModuleLevel) / BetaGain );
						} else {
							CurrentBeta = MagdwickBeta;
						}
					} else {
						// When static use higher Beta = 0.003 to let AHRS synchronize with accels attitude faster
						CurrentBeta = 0.003;
					}
					MagdwickUpdateIMU( dtGyr, CurrentBeta, gyroCorr.x, gyroCorr.y, gyroCorr.z, -gravISUNEDBODY.x, -gravISUNEDBODY.y, -gravISUNEDBODY.z, GravityModule );
				}	

				// Compute Euler angles from IMU quaternion
				if ( abs(q1 * q3 - q0 * q2) < 0.5 ) {
					Pitch = asin(-2.0 * (q1 * q3 - q0 * q2));
				} else {
					Pitch = M_PI / 2.0 * signbit((q0 * q2 - q1 * q3 ));
				}
				Roll = atan2((q0 * q1 + q2 * q3), (0.5 - q1 * q1 - q2 * q2));
				Yaw = atan2(2.0 * (q1 * q2 + q0 * q3), (q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3));
				if (Yaw < 0.0 ) Yaw = Yaw + 2.0 * M_PI;
				if (Yaw > 2.0 * M_PI) Yaw = Yaw - 2.0 * M_PI;

				// compute & filter RollModule
				RollModule = 0.8 * RollModule + 0.2 * abs( atan2(-gravISUNEDBODY.y, -gravISUNEDBODY.z) );
				// asysmetric filter with fast raise and slow decay
				#define fcRollModuleDn 1.0 // 1Hz low pass slow decay to filter noise and fast pilot roll variations
				#define fcRMD1 (40.0/(40.0+fcRollModuleDn))
				#define fcRMD2 (1.0-fcRMD1)	
				#define fcRollModuleUp 3.0 // 3.0Hz low pass fast decay
				#define fcRMU1 (40.0/(40.0+fcRollModuleUp))
				#define fcRMU2 (1.0-fcRMU1)					
				if ( RollModuleLevel < RollModule ) {
					RollModuleLevel = fcRMU1 * RollModuleLevel +  fcRMU2 * RollModule;
				} else {
					RollModuleLevel = fcRMD1 * RollModuleLevel +  fcRMD2 * RollModule;
				}				
				
				// Update roll and pitch alpha beta filter. This provides Roll and Pitch derivatives for bias analysis 
				RollAHRS.ABupdate( dtGyr, Roll );// MOD#4 gyro bias
				PitchAHRS.ABupdate( dtGyr, Pitch );// MOD#4 gyro bias
				
				#ifdef COMPUTEBIAS
				// gyro bias estimation when using Magdwick i.e. Mahonykp = 0.0
				// When TAS below 15 m/s and roll and pitch are below respective thresholds, 
				// x and y gyros biases are computed by long term average of the gyro values minus corresponding axis attitude variation
				// z gyro bias is computed by long term average of gyro value minus heading variation estimation
				#define RollLimit 0.175 // max lateral gravity acceleration (normalized acceleration) for 10° roll
				#define PitchLimit 0.175 // max longitudinal gravity acceleration (normalized acceleration) for 10° pitch
				#define HeadingPrimLimit 0.175 // max heading variation to avoid outliers,0.175 rad/s ~ 10°/s
				#define GMaxBias 0.005 // limit biais correction to 5 mrad/s
				if ( (TAS.Get() > 15.0) && (abs(Roll) < RollLimit)  && (abs(Pitch) < PitchLimit) ) {
					// When there is no outliers from d(roll)/dt and d(pitch)/dt, compute bias as Gx - d(roll)/dt and Gy - d(pitch)/dt long term average.
					RollPrim = RollAHRS.ABprim();
					if ( abs(RollPrim) < RollLimit ) GyroBiasx.LPupdate( gyroCorr.x - RollPrim );
					PitchPrim = PitchAHRS.ABprim();
					if ( abs(PitchPrim) < PitchLimit ) GyroBiasy.LPupdate( gyroCorr.y - PitchPrim );					
					// compute pseudo heading from GNSS
					GnssTrack = atan2( GnssVy.ABfilt(), GnssVx.ABfilt() );
					PseudoHeadingPrim = ( GnssVy.ABprim() * cos(GnssTrack) - GnssVx.ABprim() * sin(GnssTrack) ) / TASbi.Get();
					// compute Gz - pseudo heading variation long term average.		
					if ( abs(PseudoHeadingPrim) < HeadingPrimLimit ) GyroBiasz.LPupdate( gyroCorr.z - PseudoHeadingPrim );
					// update gyros biases variables
					BiasQuatGx = GyroBiasx.LowPass2();
					BiasQuatGy = GyroBiasy.LowPass2();
					BiasQuatGz = GyroBiasz.LowPass2();		
					// limit bias estimation	
					if ( abs(BiasQuatGx) > GMaxBias ) BiasQuatGx = copysign( GMaxBias, BiasQuatGx);
					if ( abs(BiasQuatGy) > GMaxBias ) BiasQuatGy = copysign( GMaxBias, BiasQuatGy);		
					if ( abs(BiasQuatGz) > GMaxBias ) BiasQuatGz = copysign( GMaxBias, BiasQuatGz);		
				}
				#endif		
				
				// compute sin and cos for Roll and Pitch from IMU quaternion since they are used in multiple calculations
				cosRoll = cos( Roll );
				sinRoll = sin( Roll );
				cosPitch = cos( Pitch );
				sinPitch = sin( Pitch );

				// compute kinetic acceleration from accels, gravity from IMU and centrifugal forces from accels and baro inertial speeds
				// compute gravity estimation using IMU quaternion
				GravIMU.x = -GRAVITY * 2.0 * (q1 * q3 - q0 * q2);
				GravIMU.y = -GRAVITY * 2.0 * (q2 * q3 + q0 * q1);
				GravIMU.z = -GRAVITY * (q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3);
				
				// compute kinetic accelerations using accelerations, corrected with gravity and centrifugal accels
				//xSemaphoreTake( dataMutex, 3/portTICK_PERIOD_MS ); // prevent data conflicts for 3ms max.
				UiPrim = accelNEDBODYx.ABfilt()- GravIMU.x - gyroCorr.y * TASbi.Get() * AoA.Get() + gyroCorr.z * TASbi.Get() * AoB.Get();
				ViPrim = accelNEDBODYy.ABfilt()- GravIMU.y - gyroCorr.z * TASbi.Get() + gyroCorr.x * TASbi.Get() * AoA.Get();			
				WiPrim = accelNEDBODYz.ABfilt()- GravIMU.z + gyroCorr.y * TASbi.Get() - gyroCorr.x * TASbi.Get() * AoB.Get();
				//xSemaphoreGive( dataMutex );			
				
				// alternate kinetic accel solution using 3D baro inertial speeds
				// UiPrim = accelNEDBODYx.ABfilt()- GravIMU.x - gyroCorr.y * Wbi + gyroCorr.z * Vbi;
				// ViPrim = accelNEDBODYy.ABfilt()- GravIMU.y - gyroCorr.z * Ubi + gyroCorr.x * Wbi;			
				// WiPrim = accelNEDBODYz.ABfilt()- GravIMU.z + gyroCorr.y * Ubi - gyroCorr.x * Vbi;			

				// Kinectic accels alpha/beta short filter
				UiPrimF.ABupdate( dtGyr, UiPrim );
				ViPrimF.ABupdate( dtGyr, ViPrim );
				WiPrimF.ABupdate( dtGyr, WiPrim );

				// Compute baro interial acceleration in body frame
				// Compute dynamic period for baro inertiel filter
				#define PeriodVelbiGain 2.0
				#define GyrAmplitudeLimit 0.4
				// Gyro x and z amplitude used to adjust Baro Inertial filter
				GyrxzAmplitudeBIdyn = abs(gyroCorr.x)*0.9 + abs(gyroCorr.z)*0.4;			
				if ( GyrxzAmplitudeBIdyn < GyrAmplitudeLimit ) {
					//DynPeriodVelbi = 0.95 * DynPeriodVelbi + 0.05 * PeriodVelbi / ( 1 + GyrxzAmplitudeBIdyn / (GyrAmplitudeLimit/PeriodVelbiGain) );
					DynPeriodVelbi = 0.95 * DynPeriodVelbi + 0.05 * PeriodVelbi / ( 1 + GyrxzAmplitudeBIdyn * (PeriodVelbiGain - 1.0) / GyrAmplitudeLimit );					
				} else {
					DynPeriodVelbi = 0.95 * DynPeriodVelbi + 0.05 * PeriodVelbi / PeriodVelbiGain;
				}
				fcVelbi1 = ( DynPeriodVelbi / ( DynPeriodVelbi + dtGyr ));
				fcVelbi2 = ( 1.0 - fcVelbi1 );
				
				#define VelbiLow_v 1.0
				fcVelbi_v_1 = ( VelbiLow_v / ( VelbiLow_v + dtGyr ));
				fcVelbi_v_2 = ( 1.0 - fcVelbi_v_1 );
				#define VelbiLow_w 0.5
				fcVelbi_w_1 = ( VelbiLow_w / ( VelbiLow_w + dtGyr ));
				fcVelbi_w_2 = ( 1.0 - fcVelbi_w_1 );				
				
				// Compute baro interial acceleration ( complementary filter between inertial accel derivatives and baro accels )
				UbiPrim = fcVelbi1 * ( UbiPrim + UiPrimF.ABprim() * dtGyr ) + fcVelbi2 * Ub.ABprim();
				VbiPrim = fcVelbi_v_1 * ( VbiPrim + ViPrimF.ABprim() * dtGyr ) + fcVelbi_v_2 * Vb.ABprim();			
				WbiPrim = fcVelbi_w_1 * ( WbiPrim + WiPrimF.ABprim() * dtGyr ) + fcVelbi_w_2 * Wb.ABprim();					
				
				// Compute baro interial velocity ( complementary filter between baro inertial acceleration and baro speed )
				Ubi = fcVelbi1 * ( Ubi + UbiPrim * dtGyr ) + fcVelbi2 * Ub.ABfilt();
				Vbi = fcVelbi_v_1 * ( Vbi + VbiPrim * dtGyr ) + fcVelbi_v_2 * Vb.ABfilt();
				Wbi = fcVelbi_w_1 * ( Wbi + WbiPrim * dtGyr ) + fcVelbi_w_2 * Wb.ABfilt();
			
				TASbiSquare = Ubi * Ubi + Vbi * Vbi + Wbi * Wbi;

				TASbi.Set( sqrt( TASbiSquare ) );
			}
			
			// Gyro bias and local gravity estimates when TAS < 15 m/s and the vario is considered potentially stable on ground
			if ( TAS.Get() < 15.0 ) {
				// Estimate gyro bias and gravity, except if doing Lab test then only one estimation is performed
				if ( (!LABtest) || (BIAS_Init < 1 ) ) {
					// When MPU temperature is controled and temperature is locked   or   when there is no temperature control
					if ( (HAS_MPU_TEMP_CONTROL && (MPU.getSiliconTempStatus() == MPU_T_LOCKED)) || !HAS_MPU_TEMP_CONTROL ) {
						// count cycles when temperature is locked
						gyrobiastemptimer++;
						// detect if gyro and accel variations is below stability threshold using an alpha/beta filter to estimate variation over short period of time
						// if temperature conditions has been stable for more than 30 seconds (1200 = 30x40hz) and there is very little angular and acceleration variation
						if ( (gyrobiastemptimer > 1200) && (GyroModulePrimLevel < GroundGyroprimlimit) && (AccelModulePrimLevel < GroundAccelprimlimit) ) {
							gyrostable++;
							// during first 2.5 seconds, initialize gyro and gravity data
							if ( gyrostable < 100 ) {
								GxBias = gyroRPS.x;
								GyBias = gyroRPS.y;
								GzBias = gyroRPS.z;							
								Gravx = RawaccelISUNEDMPU.x;
								Gravy = RawaccelISUNEDMPU.y;
								Gravz = RawaccelISUNEDMPU.z;
								averagecount = 1;
							} else {
								// between 2.5 seconds and 22.5 seconds, accumulate gyro and gravity data
								if ( gyrostable <900 ) {
									GxBias += gyroRPS.x;
									GyBias += gyroRPS.y;
									GzBias += gyroRPS.z;
									Gravx += RawaccelISUNEDMPU.x;
									Gravy += RawaccelISUNEDMPU.y;
									Gravz += RawaccelISUNEDMPU.z;
									averagecount++;
								} else {
									// wait for 2.5 seconds (900 to 1000) before updating bias and gravity (just in case glider starts to move, discard previous bias/gravity assesment)
									// then compute updated bias/gravity
									if ( gyrostable > 1000 ) {
										NewGroundGyroBias.x = GxBias / averagecount;
										NewGroundGyroBias.y = GyBias / averagecount;
										NewGroundGyroBias.z = GzBias / averagecount;
										Gravx /= averagecount;
										Gravy /= averagecount;
										Gravz /= averagecount;
										GRAVITY = sqrt(Gravx*Gravx+Gravy*Gravy+Gravz*Gravz);
										AccelGravModuleFilt = GRAVITY;
										BIAS_Init++;
										//sprintf(str,"$BIAS,%lld,%.6f,%.6f,%.6f,%.6f\r\n", gyroTime, NewGroundGyroBias.z, NewGroundGyroBias.y, NewGroundGyroBias.x, GRAVITY );					
										//Router::sendXCV(str);										
										// Store bias and gravity in non volatile memory if:
										// - they have been identified for the first time
										// - or every 10 times up to the first 100 bias identifications 
										if ( BIAS_Init == 1 || ( (BIAS_Init < 100) && (BIAS_Init % 10 ) ) ) {
											if ( MagdwickBeta != 0.0 || Mahonykp != 0.0 ) {											
												gyro_bias.set(NewGroundGyroBias);
												gravity.set(GRAVITY);
											}
										}								
										gyrostable = 0; // reset stability counter when bias/gravity have been obtained
									}
								} 
							}
							//sprintf(str,"gyrostable = %d, average count = %d, number of bias estimates = %d \r\n", gyrostable, averagecount, BIAS_Init );					
							//Router::sendXCV(str);	
						} else {
							gyrostable = 0; // reset gyro stability counter if temperature not stable or movement detected
						}
					}
				}
				// Adjust progressively ground gyro bias with new ground bias estimate
				if ( MagdwickBeta != 0.0 || Mahonykp != 0.0 ) {
					if ( abs(GroundGyroBias.x - NewGroundGyroBias.x) > 0.00001 ) GroundGyroBias.x = 0.995 * GroundGyroBias.x + 0.005 * NewGroundGyroBias.x;
					if ( abs(GroundGyroBias.y - NewGroundGyroBias.y) > 0.00001 ) GroundGyroBias.y = 0.995 * GroundGyroBias.y + 0.005 * NewGroundGyroBias.y;	
					if ( abs(GroundGyroBias.z - NewGroundGyroBias.z) > 0.00001 ) GroundGyroBias.z = 0.995 * GroundGyroBias.z + 0.005 * NewGroundGyroBias.z;			
				} 				
				// Only for laboratory calibration of the accelerometers
				// stream accel data and compute offsts/gains
				if ( CALstream ) {
					if ( CALfirstpass ) {
						accelMaxx = 0.0;
						accelMinx = 0.0;
						accelMaxy = 0.0;
						accelMiny = 0.0;
						accelMaxz = 0.0;
						accelMinz = 0.0;
						gyromodulestable = 8;						
						CALfirstpass = false;
					}
					// If gyro are stable
					if ( GyroModulePrimLevel < GroundGyroprimlimit  &&  AccelModulePrimLevel < GroundAccelprimlimit) { //MOD#6 improve calibration process
						if ( gyromodulestable > 5 ) gyromodulestable--;  
						if ( gyromodulestable == 5 ) {
							accelAvgx = -accelG.z*9.807;
							accelAvgy = -accelG.y*9.807;
							accelAvgz = -accelG.x*9.807;
							gyromodulestable = 4;
						}
						if ( gyromodulestable < 5 ) {
							accelAvgx = 0.8 * accelAvgx + 0.2 * (-accelG.z*9.807);
							accelAvgy = 0.8 * accelAvgy + 0.2 * (-accelG.y*9.807);
							accelAvgz = 0.8 * accelAvgz + 0.2 * (-accelG.x*9.807);
							if ( gyromodulestable > 1 ) gyromodulestable--;
						}					
						// store max and min with a short ~10 Hz low pass // MOD#9
						if ( gyromodulestable == 1 ) {
							if ( accelAvgx > accelMaxx ) accelMaxx = accelMaxx*0.5 + accelAvgx*0.5;
							if ( accelAvgy > accelMaxy ) accelMaxy = accelMaxy*0.5 + accelAvgy*0.5;
							if ( accelAvgz > accelMaxz ) accelMaxz = accelMaxz*0.5 + accelAvgz*0.5;
							if ( accelAvgx < accelMinx ) accelMinx = accelMinx*0.5 + accelAvgx*0.5;
							if ( accelAvgy < accelMiny ) accelMiny = accelMiny*0.5 + accelAvgy*0.5;
							if ( accelAvgz < accelMinz ) accelMinz = accelMinz*0.5 + accelAvgz*0.5;
						}
					} else {
						gyromodulestable = 8;
					}
					/*
					CAL data
					$CAL,
					time in ms,
					Gyro x in rad/s,
					Gyro y in rad/s,
					Gyro z in rad/s,
					Gyromodule prim in unit,
					Gyro module prim limit in unit,
					Acceleration in X-Axis in m/s²,
					Acceleration max in X-Axis in m/s²,
					Acceleration min in X-Axis in m/s²,				
					Acceleration in Y-Axis in m/s²,
					Acceleration max in Y-Axis in m/s²,
					Acceleration min in Y-Axis in  m/s²,				
					Acceleration in Z-Axis in m/s²,
					Acceleration max in Z-Axis in m/s²,
					Acceleration min in Z-Axis in m/s²,
					Acceleration bias x in m/s²,
					Acceleration bias y in m/s²
					Acceleration bias z in m/s²	
					Acceleration gain x in m/s²,
					Acceleration gain y in m/s²
					Acceleration gain z in m/s²				
					<CR><LF>	
					*/
					if ( gyromodulestable == 1 ) {
						if( gflags.gload_alarm ) {
							Audio::alarm( false );
							gflags.gload_alarm = false;
						}					
						sprintf(str,"$CAL,%lld,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\r\n",
							gyroTime, gyroCorr.x, gyroCorr.y, gyroCorr.z, GyroModulePrimLevel, GroundGyroprimlimit,
							accelAvgx, accelMaxx, accelMinx, accelAvgy, accelMaxy, accelMiny, accelAvgz, accelMaxz, accelMinz,
							(accelMaxx+accelMinx)/2, (accelMaxy+accelMiny)/2, (accelMaxz+accelMinz)/2,
							localGravity /((accelMaxx-accelMinx)/2), localGravity /((accelMaxy-accelMiny)/2), localGravity/((accelMaxz-accelMinz)/2) );
					} else {
						if( !gflags.gload_alarm ) {
							Audio::alarm( true );
							gflags.gload_alarm = true;
						}
						sprintf(str,"$CAL,%lld,%.4f,%.4f,%.4f,%.4f,%.4f, - , - , - , - , - , - , - , - , - ,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\r\n",
							gyroTime, gyroCorr.x, gyroCorr.y, gyroCorr.z, GyroModulePrimLevel, GroundGyroprimlimit,
							(accelMaxx+accelMinx)/2, (accelMaxy+accelMiny)/2, (accelMaxz+accelMinz)/2,
							localGravity /((accelMaxx-accelMinx)/2), localGravity /((accelMaxy-accelMiny)/2), localGravity/((accelMaxz-accelMinz)/2) );					
					}
					Router::sendXCV(str);
					Router::routeXCV();					
				}	
			} else {
				// if moving ( TAS > 15 m/s )
				// if bias and gravtity have been estimated more than once, store last available bias and gravity in FLASH
				if ( BIAS_Init > 1  ) {
					gyro_bias.set(NewGroundGyroBias);
					gravity.set(GRAVITY);
				}
			}	
		}
}

void FusionAirInit()
{
//	float CL = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	CL = 0.0;
//	float prevCL = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	prevCL = 0.0;
//	float dAoA = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	dAoA = 0.0;
//	float AoARaw = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	AoARaw = 0.0;
//	float AccelzFiltAoA = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	AccelzFiltAoA = 0.0;

	// Wind speed variables
//	float Vgx = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	Vgx = 0.0;
//	float Vgy = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	Vgy = 0.0;
//	float VgxPrev = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	VgxPrev = 0.0;
//	float VgyPrev = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	VgyPrev = 0.0;
//	float Vgxpast[15] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	for ( int i = 0; i < 15; i++ ) Vgxpast[i] = 0.0; // [3a.3.2] remplace l'initialisation {0.0, ...}
//	float Vgypast[15] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };	 // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	for ( int i = 0; i < 15; i++ ) Vgypast[i] = 0.0; // [3a.3.2] remplace l'initialisation {0.0, ...}
//	float Vhbipast[15] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	for ( int i = 0; i < 15; i++ ) Vhbipast[i] = 0.0; // [3a.3.2] remplace l'initialisation {0.0, ...}
//	float DeltaVgx; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
//	float DeltaVgy; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
//	float SegmentSquare; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
//	float Segment = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	Segment = 0.0;
//	float MidSegmentx; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
//	float MidSegmenty; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
//	float Median = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	Median = 0.0;
//	float MedianDirx; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
//	float MedianDiry; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
//	float Windx = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	Windx = 0.0;
//	float Windy = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	Windy = 0.0;
//	float Windxalt; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
//	float Windyalt; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
//	float fcWind = 1.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	fcWind = 1.0;
//	float fcWind1 = 1.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	fcWind1 = 1.0;
//	float fcWind2 = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	fcWind2 = 0.0;
//	float FilteredWindx = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	FilteredWindx = 0.0;
//	float FilteredWindy = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	FilteredWindy = 0.0;
//	float VhPrev = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	VhPrev = 0.0;
//	float VhAvg = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	VhAvg = 0.0;
//	float VhHeading = 0.0; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	VhHeading = 0.0;
//	bool ALTbiFirstPass = true; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	ALTbiFirstPass = true;
	
	
	// alpha beta GNSS parameters
	#define NGNSS 4 //  Filter parameter
	#define GNSSdt 0.25 // typical GNSS dt
	#define GNSSOutliers 30.0 // 30 m/s maximum variation sample to sample
	#define Vgnssmin -100.0
	#define Vgnssmax 100.0
	GnssVx.ABinit( NGNSS, GNSSdt, GNSSOutliers, Vgnssmin, Vgnssmax );
	GnssVy.ABinit( NGNSS, GNSSdt, GNSSOutliers, Vgnssmin, Vgnssmax );
	GnssVz.ABinit( NGNSS, GNSSdt, GNSSOutliers, Vgnssmin, Vgnssmax );

	// alpha beta parameters for CAS, TAS and ALT
	#define NCAS 6 // CAS alpha/beta filter coeff
	#define CASdt 0.1 // average CAS dt	
	#define SpeedOutliers 30.0 // 30 m/s maximum variation sample to sample
	#define CASmin 0.0
	#define CASmax 100.0
	#define CASPrimmin -30.0
	#define CASPrimmax 30.0
	CAS.ABinit( NCAS, CASdt, SpeedOutliers, CASmin, CASmax, CASPrimmin, CASPrimmax );
	#define NALT 6 // ALT alpha/beta coeff
	#define ALTdt 0.1 // average ALT dt	
	#define AltitudeOutliers 30.0 // 30 m maximum variation sample to sample
	#define Altmin -500.0
	#define Altmax 12000
	ALT.ABinit( NALT, ALTdt, AltitudeOutliers, Altmin, Altmax );
	
	// alpha beta parameters for Ub, Vb and Wb
	#define NUVWB 8 // CAS alpha/beta filter coeff
	#define UVWdt 0.1 // average CAS dt	
	#define UVWOutliers 30.0 // 30 m/s maximum variation sample to sample
	Ub.ABinit( NUVWB, UVWdt, SpeedOutliers );	
	Vb.ABinit( NUVWB, UVWdt, SpeedOutliers );	
	Wb.ABinit( NUVWB, UVWdt, SpeedOutliers );

	// alpha beta parameters for PSerr
	#define NPSERR 6 // PSerr alpha/beta filter coeff
	#define PSERRdt 0.1 // average PSerr dt	
	#define PSERROutliers 1000.0 // 100 Pa maximum variation sample to sample
	#define PSERRmin -500.0 // -500 Pa min
	#define PSERRmax 500.0 // +500 Pa max
	PSerr.ABinit( NPSERR, PSERRdt, PSERROutliers, PSERRmin, PSERRmax );	

	// LP filter initialization
	BiasAoB.LPinit( 200.0, 0.1 ); // bias AoB LP filter initialization with 200 seconds filter period and 0.1 second sample period
	AverageTotalEnergy.LPinit( 20.0, 0.1 ); // average total energy initialization with 20 seconds filter period and 0.1 second sample period

	#define DSR 15 // maximum number of samples spacing to compute wind.
//	int16_t tickDSR = 1; // [3a.3.2] declaration deplacee en tete de FusionCore.cpp
	tickDSR = 1;
}

void FusionAirStep()
{
		// compute CAS, ALT and Vzbaro using alpha/beta filters.  TODO consider using atmospher.h functions
		
		// compute Rho at current pressure and OAT
		if (statP.Get() > 500.0) {
			Rho = (100.0 * statP.Get() / 287.058 / (273.15 + temperatureLP.LowPass1()));
		} else {
			Rho = RhoSLISA;
		}

		// update CAS filter
		CAS.ABupdate( dtdynP, sqrt(2 * dynP.Get() / RhoSLISA) );
		
		// update TAS filter
		Rhocorr = sqrt(RhoSLISA/Rho);
		TAS.Set( Rhocorr * CAS.ABfilt() );

		// update altitude filter
		ALT.ABupdate( dtStat, (1.0 - pow( (statP.Get()-(QNH.get()-1013.25)) * 0.000986923 , 0.1902891634 ) ) * (273.15 + 15) * 153.846153846 );
		
		// Initialize ALTbi
		if (ALTbiFirstPass) {
			ALTbi = ALT.ABfilt();
			ALTbiFirstPass = false;
		}	
		// update Vz baro
		// in glider operation, gaining altitude and energy is considered positive. However in NED representation vertical axis is positive pointing down.
		// therefore Vzbaro in NED is the opposite of altitude variation.
		Vzbaro = -ALT.ABprim();
		
		// compute AoA (Angle of attack) and AoB (Angle od slip)
		#define FreqAlpha 0.66 // Hz
		#define fcAoA1 (10.0/(10.0+FreqAlpha))
		#define fcAoA2 (1.0-fcAoA1)
		#define FreqBeta 0.66 // Hz
		#define fcAoB1 (10.0/(10.0+FreqBeta))
		#define fcAoB2 (1.0-fcAoB1)
		#define AoAmin -0.25 // ~ -15°
		#define AoAmax  0.25 // ~ +15°
		WingLoad = gross_weight.get() / polar_wingarea.get();  // should be only computed when pilot change weight settings in XCVario
		//xSemaphoreTake( dataMutex, 3/portTICK_PERIOD_MS ); // prevent data conflicts for 3ms max.		
		if ( (dynP.Get()>100.0) && (CAS.ABfilt() >10.0) && (TAS.Get()>10.0) && (abs(accelNEDBODYz.ABfilt()) > 1.0) ) { // compute AoA and AoB only when dynamic pressure is above 100 Pa, CAS & TAS abobe 10m/s and accel z above 1 m/s²
			AccelzFiltAoA = 0.8 * AccelzFiltAoA + 0.2 * accelNEDBODYz.ABfilt(); // simple ~3 Hz low pass on accel z
			CL = -AccelzFiltAoA * 2 / RhoSLISA * WingLoad / CAS.ABfilt() / CAS.ABfilt();
			dAoA = ( CL - prevCL ) / CLA;
			prevCL = CL;
			float AoAfilt;			
			if (abs(AccelzFiltAoA) > 1.0) { //when not close to Az=0, hybridation of aoa from drag & aoa from lift
				AoARaw = -(accelNEDBODYx.ABfilt()/ accelNEDBODYz.ABfilt()) - Speed2Fly.cw( CAS.ABfilt() ) / Speed2Fly.getN();
				AoAfilt = fcAoA1 * ( AoA.Get() + dAoA ) + fcAoA2 * AoARaw;
				if ( AoAfilt < AoAmin ) AoAfilt = AoAmin;
				if ( AoAfilt > AoAmax ) AoAfilt = AoAmax;
				AoA.Set( AoAfilt );
			}  else { //when  close to Az=0, only aoa from lift considered
				AoAfilt = AoA.Get() + dAoA;
				if ( AoAfilt < AoAmin ) AoAfilt = AoAmin;
				if ( AoAfilt > AoAmax ) AoAfilt = AoAmax;			
                AoA.Set( AoAfilt ) ;
            }			
			AoB.Set( fcAoB1 * AoB.Get() + fcAoB2 * ( KAoB * WingLoad * accelNEDBODYy.ABfilt()/ dynP.Get() - KGx * gyroCorrx.Get() / TAS.Get()) - Bias_AoB );	
		} else {
			AoA.Set( 0.0 );
			AoB.Set( 0.0 );
		}
		//xSemaphoreGive( dataMutex );
		#ifdef COMPUTEBIAS
			// if TAS > ~110 km/h and bank is less than ~4.5°, long term average of AoB to detect bias
			#define RollLimitAoB 0.08 // max roll for AoB bias estimation
			#define MinTASAoB 30.0 // minimum speed to evaluate AoB bias
			#define AoBMaxBias 0.1 // limit biais correction to 100 mrad/s
			if ( ( TAS.Get() > MinTASAoB ) && ( abs(Roll) < RollLimitAoB ) ) {
				BiasAoB.LPupdate( AoB.Get() );
				Bias_AoB = BiasAoB.LowPass2();
				if ( abs(Bias_AoB) > AoBMaxBias ) Bias_AoB = copysign( AoBMaxBias, Bias_AoB);
			}
		#endif
		
		// Compute trajectory pneumatic speeds components in body frame NEDBODY
		// Vh corresponds to the trajectory horizontal speed and Vzbaro corresponds to the vertical speed in earth frame
		Vh = TAS.Get() * cos( Pitch - cosRoll * AoA.Get() - sinRoll * AoB.Get() ); // MOD#1 Latest signs
		// Pitch and Roll correspond to the attitude of the glider and DHeading corresponds to the heading deviation due to the Beta and Alpha.
		DHeading = -(AoB.Get() * cosRoll - AoA.Get() * sinRoll ) / ( cosPitch + AoB.Get() * sinPitch * sinRoll + AoA.Get() * sinPitch * cosRoll ); // MOD#1 Latest signs
		cosDHeading = cos( DHeading );
		sinDHeading = sin( DHeading );
		// applying DCM from earth to body frame (using Pitch, Roll and DHeading Yaw angles) to Vh and Vzbaro trajectory components in earth frame to reproject speed in TE referential onto body axis. 
		Ub.ABupdate( dtStat, cosPitch * cosDHeading * Vh - sinPitch * Vzbaro );
		Vb.ABupdate( dtStat, (sinRoll * sinPitch * cosDHeading - cosRoll * sinDHeading ) * Vh + sinRoll * cosPitch * Vzbaro );
		Wb.ABupdate( dtStat, ( cosRoll * sinPitch * cosDHeading + sinRoll * sinDHeading ) * Vh + cosRoll * cosPitch * Vzbaro );

		// baro interial speed in earth frame
		Vxbi = cosPitch * Ubi + sinRoll * sinPitch * Vbi + cosRoll * sinPitch * Wbi;
		Vybi = cosRoll * Vbi - sinRoll * Wbi;
		Vzbi = -sinPitch * Ubi + sinRoll * cosPitch * Vbi + cosRoll * cosPitch * Wbi;

		// baro inertial altitude
		// ALTbi is computed using a complementary filter with baro altitude and baro inertial vertical speed in earth frame
		#define PeriodAltbi 0.5 // period in second for baro/inertial altitude. Baro/inertial velocity improves baro sensor response
		#define fcAltbi1 ( PeriodAltbi / ( PeriodAltbi + PERIOD10HZ ))
		#define fcAltbi2 ( 1.0 - fcAltbi1 )		
		ALTbi = fcAltbi1 * ( ALTbi - Vzbi * dtStat ) + fcAltbi2	* ALT.ABfilt();

		// TODO only use second solution to compute total energy variation
		// energy variation calculation d(E/mg)/dt = d(ALT)/dt + d(1/2 1/g TAS²)/dt
		// compute and filter with AB using different N value both terms of equation
		// check if A/B filters N has changed and update
		if ( NALTbiTASbiChanged ) {
			#define ALTbiTASbiEnergdt 0.1 // average Energy dt
			#define ALTbiTASbiEnergyOutliers 10.0 // 10 m/s maximum variation sample to sample
			#define ALTbiTASbiEnergyPrimMin -50.0
			#define ALTbiTASbiEnergyPrimMax 50.0
			ALTbiEnergy.ABinit(  ALTbiN,  ALTbiTASbiEnergdt, ALTbiTASbiEnergyOutliers, 0.0, 0.0, ALTbiTASbiEnergyPrimMin, ALTbiTASbiEnergyPrimMax );
			TASbiEnergy.ABinit(  ALTbiN + TASbiN,  ALTbiTASbiEnergdt, ALTbiTASbiEnergyOutliers, 0.0, 0.0, ALTbiTASbiEnergyPrimMin, ALTbiTASbiEnergyPrimMax );
			NALTbiTASbiChanged = false;
		}
		ALTbiEnergy.ABupdate( dtStat, ALTbi );
		TASbiEnergy.ABupdate( dtStat, ( TASbiSquare / GRAVITY / 2.0 ) );			
		// Total Energy is sum of both potential and kinetic energies variations with small Low Pass TODO chnage to real Low Pass.
		if ( VztotbiNChanged ) {
			#define Vztotbidt 0.1 // average Energy dt
			#define VztotbiOutliers 10.0 // 10 m/s maximum variation sample to sample
			#define VztotbiPrimMin -50.0
			#define VztotbiPrimMax 50.0
			Vztotbi.ABinit( VztotbiN, Vztotbidt, VztotbiOutliers, 0.0, 0.0, VztotbiPrimMin, VztotbiPrimMax );
			ALTbiLP.LPinit( VztotbiN / 20, Vztotbidt );
			TASbiLP.LPinit( VztotbiN / 20, Vztotbidt );			
			VztotbiNChanged = false;
		}
		ALTbiLP.LPupdate( ALTbiEnergy.ABprim() );
		TASbiLP.LPupdate( TASbiEnergy.ABprim() );
		Vztotbi.ABupdate( dtStat, ALTbiLP.LowPass1() + TASbiLP.LowPass1() );

		// long term average filter
		AverageTotalEnergy.LPupdate( Vztotbi.ABfilt() );		

		#ifdef COMPUTEWIND1
		// TODO test and optimze wind calculation
		// compute wind speed using GNSS and horizontal true airspeed
		Vgx = 0.5 * Vgx + 0.5 * GnssVx.ABfilt(); // GNSS x coordinate with short low pass to reduce noise
		Vgy = 0.5 * Vgy + 0.5 * GnssVy.ABfilt(); // GNSS y coordinate with short low pass to reduce noise
		DeltaVgx = Vgx-VgxPrev; // Variation of x speed coordinate
		DeltaVgy = Vgy-VgyPrev; // Variation of y speed coordinate
		SegmentSquare = DeltaVgx*DeltaVgx+DeltaVgy*DeltaVgy; // squared module of segment between speed vectors extremities
		Segment = sqrt(SegmentSquare); // module of segment
		float Vhbi = sqrt( Vxbi * Vxbi + Vybi * Vybi ); // Vhbi baro inertiel horizontal speed in earth frame
		VhAvg = ( Vhbi + VhPrev ) / 2; // average horizontal speed
		if ( (Segment > 0.75) && (VhAvg > Segment/2) && (VgxPrev != 0.0) && (VgyPrev != 0.0) && (DeltaVgx != 0.0) && (DeltaVgy != 0.0) ) {
			MidSegmentx = (Vgx+VgxPrev)/2; // mid segment x
			MidSegmenty = (Vgy+VgyPrev)/2; // mid segment y
			Median = sqrt(VhAvg*VhAvg-SegmentSquare/4); // module of median between segment center and true airspedd origin (usinf average of current and previous true airspeed
			MedianDirx = -DeltaVgy/Segment; // direction of median x
			MedianDiry = DeltaVgx/Segment; // direction of median y
			Windx = MidSegmentx + Median * MedianDirx; // wind x coordinate
			Windy = MidSegmenty + Median * MedianDiry; // wind y coordinate
			Windxalt = MidSegmentx - Median * MedianDirx; // alternate wind x coordinate
			Windyalt = MidSegmenty - Median * MedianDiry; // alternate wind y coordinate
			if ( (Windx*Windx+Windy*Windy) > (Windxalt*Windxalt+Windyalt*Windyalt) ) { // Pick wind coordinates closest to GNSS vectors origin.
				Windx = Windxalt;
				Windy = Windyalt;
			}				
			fcWind = 0.02 * 17.0 / Segment * Median; // fc low pass filter
			fcWind1 = fcWind / (fcWind + 0.1); 
			fcWind2 = 1 - fcWind1;
			FilteredWindx = fcWind1 * FilteredWindx + fcWind2 * Windx;
			FilteredWindy = fcWind1 * FilteredWindy + fcWind2 * Windy;
			VhHeading = M_PI + atan2(Vgx-Windx, Vgy-Windy);
			if ( VhHeading < 0 ) VhHeading = VhHeading + 2.0 * M_PI;
			VhHeading = VhHeading * 180.0 / M_PI;
			VgxPrev = Vgx;
			VgyPrev = Vgy;
			VhPrev = Vhbi;
		} else {				
			tickDSR++;
			if ( tickDSR > DSR ) {
				VgxPrev = Vgx;
				VgyPrev = Vgy;
				VhPrev = Vhbi;
				tickDSR = 1;
			}
		}
		#endif
	
		#ifdef COMPUTEWIND2
		// compute wind speed using GNSS and horizontal baro inertial true airspeed

		float Vhbi; // horizontal baro inertial true airspeed
		float VhbiAvg;
		bool gotwind = false;
		#define MINSEGMENT 0.75 // minimum segment size , i.e. minimu GNSS speed variation

		// very short low pass filter on GNSS speed to reduce noise
		Vgx = 0.5 * Vgx + 0.5 * GnssVx.ABfilt();
		Vgy = 0.5 * Vgy + 0.5 * GnssVy.ABfilt();

		// compute Vhbi baro inertial horizontal speed in earth frame
		Vhbi = sqrt( Vxbi * Vxbi + Vybi * Vybi );

		// consider last 15 samples to verify if speed variation is significant enough and compute wind as soon as condition is met
		for ( int i=0; i<15 ; i++ ) {
			if ( !gotwind ) {
				// compute wind variation coordinates
				DeltaVgx = Vgx-Vgxpast[i];
				DeltaVgy = Vgy-Vgypast[i];
				// compute segment length corresponding to GNSS speed variation ( segment square and segment)
				SegmentSquare = DeltaVgx*DeltaVgx+DeltaVgy*DeltaVgy; // squared module of segment between gnss speed vectors
				Segment = sqrt(SegmentSquare); // module of segment between gnss speed vectors
				// algorithm expects horizontal true airspeed to be constant but average is used to reduce error
				VhbiAvg = ( Vhbi + Vhbipast[i] ) / 2; // average horizontal baro inertial speed
				// test if no wind yet and long enough segment and conditions met to avoid calc errors
				if ( (Segment > MINSEGMENT ) && (VhbiAvg > Segment/2) && (Vgxpast[i] != 0.0) && (Vgypast[i] != 0.0) && (DeltaVgx != 0.0) && (DeltaVgy != 0.0) ) {
					MidSegmentx = (Vgx+Vgxpast[i])/2; // mid segment x
					MidSegmenty = (Vgy+Vgypast[i])/2; // mid segment y
					Median = sqrt(VhbiAvg*VhbiAvg-SegmentSquare/4); // module of median between segment center and true airspedd origin (usinf average of current and previous true airspeed
					MedianDirx = -DeltaVgy/Segment; // direction of median x
					MedianDiry = DeltaVgx/Segment; // direction of median y
					// There are two solutions to the problem
					Windx = MidSegmentx + Median * MedianDirx; // wind x coordinate
					Windy = MidSegmenty + Median * MedianDiry; // wind y coordinate
					Windxalt = MidSegmentx - Median * MedianDirx; // alternate wind x coordinate
					Windyalt = MidSegmenty - Median * MedianDiry; // alternate wind y coordinate
					// find the solution which is on the good side of the GNSS vectors origin.
					if ( (Windx*Windx+Windy*Windy) > (Windxalt*Windxalt+Windyalt*Windyalt) ) { // Pick wind coordinates closest to GNSS vectors origin.
						Windx = Windxalt;
						Windy = Windyalt;
					}
					// low pass filter on wind in function of segment and median size. Larger segment and median size increase filter cutoff frequency                                               
					fcWind = 0.02 * 17.0 / Segment * Median; // fc low pass filter
					fcWind1 = fcWind / (fcWind + 0.1); 
					fcWind2 = 1 - fcWind1;
					FilteredWindx = fcWind1 * FilteredWindx + fcWind2 * Windx;
					FilteredWindy = fcWind1 * FilteredWindy + fcWind2 * Windy;
					// using GNSS speed and wind speed, compute Vh = TAS heading
					VhHeading = M_PI + atan2(Vgx-Windx, Vgy-Windy);
					if ( VhHeading < 0 ) VhHeading = VhHeading + 2.0 * M_PI;
					VhHeading = VhHeading * 180.0 / M_PI;
					gotwind = true;
				}
			}
			// slide/update  samples window
			if ( i <14 ) {
				Vgxpast[i+1] = Vgxpast[i];
				Vgypast[i+1] = Vgypast[i];
				Vhbipast[i+1] = Vhbipast[i];
			}
			Vgxpast[0] = Vgx;
			Vgypast[0] = Vgy;
			Vhbipast[0] = Vhbi;
		}                                            
		#endif
}
