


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


//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
//
// glider specific parameters
//
//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
//
#ifdef LS6
	float KP0 = -0.01; 
	float KPa2 = 2.28;
	float Aoa2 = 0.0;
	// float CLA deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
	// float KAoB deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
	// float KGx deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
 	float SURFACE = 10.53;
	float WEIGHT = 273;
	float WINGLOAD = WEIGHT / SURFACE;
	float SPEED1 = 90;
	float SINK1 = -0.6;
	float SPEED2 = 145;
	float SINK2 = -1.21;
	float SPEED3 = 180;
	float SINK3 = -1.91;
	float MAXBALLAST = 120.0;
#endif

#ifdef VENTUS3
	float KP0 = -0.058; 
	float KPa2 = 1.29;
	float Aoa2 = 0.0052;
	// float CLA deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
	// float KAoB deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
	// float KGx deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
 	float SURFACE = 10.5;
	float WEIGHT = 408;
	float WINGLOAD = WEIGHT / SURFACE;
	float SPEED1 = 27.2 * 3.6;
	float SINK1 = -0.52;
	float SPEED2 = 38.3 * 3.6;
	float SINK2 = -0.75;
	float SPEED3 = 55.0 * 3.6;
	float SINK3 = -2.0;
	float MAXBALLAST = 120.0;
#endif

// #include "sound.h"

/*
BMP:
    SCK - This is the SPI Clock pin, its an input to the chip
    SDO - this is the Serial Data Out / Master In Slave Out pin (MISO), for data sent from the BMP183 to your processor
    SDI - this is the Serial Data In / Master Out Slave In pin (MOSI), for data sent from your processor to the BME280
    CS - this is the Chip Select pin, drop it low to start an SPI transaction. Its an input to the chip
 */

#define CS_bme280BA GPIO_NUM_26   // before CS pin 33
#define CS_bme280TE GPIO_NUM_33   // before CS pin 26
#define FREQ_BMP_SPI 13111111/2
#define SPL06_007_BARO 0x77
#define SPL06_007_TE   0x76

#define MGRPS 360

#define DegToRad (M_PI / 180.0)

MCP3221 *MCP=0;
DS18B20  ds18b20( GPIO_NUM_23 );  // GPIO_NUM_23 standard, alternative  GPIO_NUM_17

AirspeedSensor *asSensor=0;
StraightWind theWind;

xSemaphoreHandle xMutex=NULL;
xSemaphoreHandle spiMutex=NULL;

xSemaphoreHandle BTMutex=NULL;
xSemaphoreHandle I2CMutex=NULL;
xSemaphoreHandle dataMutex=NULL;

S2F Speed2Fly;
Protocols OV( &Speed2Fly );

AnalogInput Battery( (22.0+1.2)/1200, ADC_ATTEN_DB_0, ADC_CHANNEL_7, ADC_UNIT_1 );

// Fligth Test
TaskHandle_t mpid = NULL;
// Fligth Test

TaskHandle_t apid = NULL;
TaskHandle_t bpid = NULL;
TaskHandle_t tpid = NULL;
TaskHandle_t dpid = NULL;

e_wireless_type wireless;

PressureSensor *baroSensor = 0;
PressureSensor *teSensor = 0;

AdaptUGC *MYUCG = 0;  // ( SPI_DC, CS_Display, RESET_Display );
IpsDisplay *display = 0;
CenterAid  *centeraid = 0;

bool topDown = false;

OTA *ota = 0;

ESPRotary Rotary;
SetupMenu  *Menu = 0;
DataMonitor DM;

// Gyro and acceleration sensor
I2C_t& i2c = i2c1;  // i2c0 or i2c1
I2C_t& i2c_0 = i2c0;  // i2c0 or i2c1
MPU_t MPU;         // create an object
// mpud::float_axes_t accelG deplace dans FusionImuIn (FusionCore.h), instance fusImuIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)
// mpud::float_axes_t gyroDPS deplace dans FusionImuIn (FusionCore.h), instance fusImuIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)
mpud::float_axes_t accelG_Prev;
mpud::float_axes_t gyroDPS_Prev; 

#define MaxGyroVariation 1.0 // TDB if need to change for other gliders, in particular for motor gliders
#define MaxAccelVariation 10.0 // TDB if need to change for other gliders, in particular for motor gliders

// Fligth Test
float deltaGyroModule = 0.0;	// gyro module alfa/beta filter for gyro stability test
float GyroModulePrimFilt = 0.0;
float GyroModuleFilt = 0.0;
// float GyroModulePrimLevel deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
float deltaAccelModule = 0.0;	// accel module alfa/beta filter for gyro stability test
float AccelModulePrimFilt = 0.0;
float AccelModuleFilt = 0.0;
// float AccelModulePrimLevel deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// dynKp deplace dans Mahony.cpp (etape 3a.2, 07/12/2026)
// float DynPeriodVelbi deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
float DynPeriodVelbiLow = 2.0;
// float WingLoad deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float GravModuleLP deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)


// Magnetic sensor / compass
Compass *compass = 0;
BTSender btsender;

// IMU variables	
mpud::float_axes_t accelISUNEDMPU;
// mpud::float_axes_t PrevaccelISUNEDMPU deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// mpud::float_axes_t accelISUNEDBODY deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// mpud::float_axes_t gyroRPS deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// mpud::float_axes_t PrevgyroRPS deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// mpud::float_axes_t gyroISUNEDMPU deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// mpud::float_axes_t gyroISUNEDBODY deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// mpud::float_axes_t gyroCorr deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float GravityModule = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float GravityModule deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float AccelGravModuleFilt = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float AccelGravModuleFilt deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static int32_t gyrobiastemptimer = 0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// int32_t gyrobiastemptimer deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// integralFBx, integralFBy, integralFBz deplaces dans Mahony.cpp (etape 3a.2, 07/12/2026)
//static float Pitch = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float Pitch deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float Roll = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float Roll deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float RollModule = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float RollModule deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float RollModuleLevel = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float RollModuleLevel deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float Yaw = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float Yaw deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float q0 = 1.0; // static retire : partage avec Magdwick.cpp et Mahony.cpp (etape 3a.2, 07/12/2026)
// float q0 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float q1 = 0.0; // static retire : partage avec Magdwick.cpp et Mahony.cpp (etape 3a.2, 07/12/2026)
// float q1 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float q2 = 0.0; // static retire : partage avec Magdwick.cpp et Mahony.cpp (etape 3a.2, 07/12/2026)
// float q2 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float q3 = 0.0; // static retire : partage avec Magdwick.cpp et Mahony.cpp (etape 3a.2, 07/12/2026)
// float q3 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float BiasQuatGx = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float BiasQuatGx deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float BiasQuatGy = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float BiasQuatGy deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float BiasQuatGz = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float BiasQuatGz deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float cosRoll = 1.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float cosRoll deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float sinRoll = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float sinRoll deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float cosPitch = 1.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float cosPitch deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float sinPitch = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float sinPitch deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float Vh = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float Vh deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
//static float DHeading = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float DHeading deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
//static float cosDHeading = 1.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float cosDHeading deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
//static float sinDHeading = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float sinDHeading deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
//static float UiPrim = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float UiPrim deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float ViPrim = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float ViPrim deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float WiPrim = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float WiPrim deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float TASbiSquare = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float TASbiSquare deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// float GnssTrack deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// float PseudoHeadingPrim deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// variables for gravity estimation
// mpud::float_axes_t GravIMU deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// mpud::float_axes_t gravISUNEDBODY deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// installation and calibration variables
// mpud::float_axes_t currentAccelBias deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// mpud::float_axes_t currentAccelGain deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// mpud::float_axes_t GroundGyroBias deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// mpud::float_axes_t NewGroundGyroBias deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// get installation parameters tilt, sway, distCG
// compute trigonometry
// float DistCGVario deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
float Sway = 0.0; // vario installation roll angle
float Tilt = 0.0; // vario installation pitch angle
// float S_S deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float S_T deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float C_S deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float C_T deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float STmultSS deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float STmultCS deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float SSmultCT deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float CTmultCS deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)


//static char str[500]; 	// string for flight test message broadcast on wireless // TODO reduce size // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
char str[500]; 	// string for flight test message broadcast on wireless // TODO reduce size
static int64_t ProcessTimeIMU = 0.0;
static int64_t ProcessTimeSensors = 0.0;
//static int64_t gyroTime;  // time stamp for gyros // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// int64_t gyroTime deplace dans FusionImuIn (FusionCore.h), instance fusImuIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)
//static int64_t prevgyroTime; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// int64_t prevgyroTime deplace dans FusionImuIn (FusionCore.h), instance fusImuIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)
//static float dtGyr = PERIOD40HZ; // period between last gyro samples // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float dtGyr deplace dans FusionImuIn (FusionCore.h), instance fusImuIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)
static int64_t statTime; // time stamp for statP
static int64_t prevstatTime;
//static float dtStat = PERIOD10HZ; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float dtStat deplace dans FusionAirIn (FusionCore.h), instance fusAirIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)
static float Prevp = 0.0;
static int64_t dynPTime;
static int64_t prevdynPTime;
//static float dtdynP = PERIOD10HZ; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float dtdynP deplace dans FusionAirIn (FusionCore.h), instance fusAirIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)
static float PrevdynP=0.0;
static float MPUtempcel; // MPU chip temperature
static float GNSSRouteraw;
static float deltaUbS = 0.0;
static float UbPrimS = 0.0;
static float UbFS = 0.0;
static float deltaVbS = 0.0;
static float VbPrimS = 0.0;
static float VbFS = 0.0;
static float deltaWbS = 0.0;
static float WbPrimS = 0.0;
static float WbFS = 0.0;
//static float UbiPrim = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float UbiPrim deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float VbiPrim = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float VbiPrim deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float WbiPrim = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float WbiPrim deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// float opt_TE deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)

// float Mahonykp deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float MagdwickBeta deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float CurrentBeta deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

static int32_t cur_gyro_bias[3];

bool IMUstream = false; // IMU FT stream
bool SENstream = false; // Sensors FT stream
bool SENDataReady = false; // test SEN data readiness
bool SEN50DataReady = false; // test SEN data readiness
bool CALstream = false; // accel calibration stream
bool CALfirstpass = true; // reset accel calibration data
bool TSTstream = false; // Test stream
bool AHRSstream = false; // stream to test AHRS

// MOD#2 add RTK begin
double RTKtime;
double prevRTKtime;
float dtRTKtime = 0.125;
float RTKEvel = 0.0;
float RTKNvel = 0.0;
float RTKUvel = 0.0;
char RTKmode ='N';
float RTKage = 9.999;
float RTKratio = 0.0;
float RTKEproj = 0.0;
float RTKNproj= 0.0;
float RTKUproj = 0.0;
float RTKheading = 0.0;
// MOD#2 add RTK end

// MOD#5 add Allystar TAU1201 velocity
float dtAllytime = 0.1;
double prevAllytime = 0.1;
double Allytime = 0.0;
float AllyvelN;
float AllyvelE;
float AllyvelU;
float Allyvel3D = 0.0;
float Allyvel2D;
// MOD#5 add Allystar TAU1201 velocity

bool LABtest = false; // LAB switch to limit to one ground bias evaluation
float localGravity = 9.807; // local gravity used during accel calibration. Value is entered using BT $CAL command
// uint16_t BIAS_Init deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// float Bias_AoB deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)

//static float GRAVITY = 9.807; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float GRAVITY deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

float DPraw = 0.0;
float PSraw = 0.0;

static float dynamicP; // filtered dynamic pressure
static float baroP=0; // barometric pressure
static float temperature=15.0;
static float XCVTemp=15.0;//External temperature for MPU temp control

#define RhoSLISA 1.225
//static float Rho; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float Rho deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
//static float CASraw;
//static float deltaCAS;
//static float CASprim = 0.0;
// static float CAS = 0.0;
//static float Rhocorr = RhoSLISA; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float Rhocorr deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
//static float Vzbaro = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float Vzbaro deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
// static float ALT = 0.0;
// static float EnergyFilt = 0.0;
// static float deltaTE;
// static float TEPrim = 0.0;
//static float TEFilt = 0.0;

float LPEnergy = 1.0;
bool LPEnergyChanged = true;
float alphaEnergy;
float betaEnergy;
// float PeriodVelbi deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float LastPeriodVelbi deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float fcVelbi1 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// float fcVelbi2 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// float fcVelbi_v_1 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// float fcVelbi_v_2 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// float fcVelbi_w_1 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// float fcVelbi_w_2 deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// float ALTbiN deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float TASbiN deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// float VztotbiN deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// bool NALTbiTASbiChanged deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)
// bool VztotbiNChanged deplace dans FusionParams (FusionCore.h), instance fusParams dans FusionCore.cpp (etape 3c.1, 09/12/2026)


//static float Ubi = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float Ubi deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float Vbi = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float Vbi deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float Wbi = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.1, 09/12/2026)
// float Wbi deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//static float Vxbi = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float Vxbi deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
//static float Vybi = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float Vybi deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
//static float Vzbi = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float Vzbi deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
//static float ALTbi = 0.0; // static retire : partage avec FusionCore.cpp (etape 3a.3.2, 09/12/2026)
// float ALTbi deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)

// TODO event counter
int16_t Event = 0;
bool EventFlag = false;
int16_t EventHoldTime = 0;

static float battery=0.0;

float slipAngle = 0.0;

// global color variables for adaptable display variant
uint8_t g_col_background=255; // black
uint8_t g_col_highlight=0;
uint8_t g_col_header_r=101+g_col_background/5;
uint8_t g_col_header_g=108+g_col_background/5;
uint8_t g_col_header_b=g_col_highlight;
uint8_t g_col_header_light_r=161-g_col_background/4;
uint8_t g_col_header_light_g=168-g_col_background/3;
uint8_t g_col_header_light_b=g_col_highlight;
uint16_t gear_warning_holdoff = 0;
uint8_t gyro_flash_savings=0;

t_global_flags gflags = { true, false, false, false, false, false, false, false, false, false, false, false, false, false };

int  ccp=60;
float tas = 0;
float cas = 0;
float aTE = 0;
float alt_external;
float altSTD;
float netto = 0;
float as2f = 0;
float s2f_delta = 0;
float polar_sink = 0;

gnss_data_t *chosenGnss;
float GNSSstatus=0.0;

float      stall_alarm_off_kmh=0;
uint16_t   stall_alarm_off_holddown=0;

int count=0;
int countIMU=0;
int flarm_alarm_holdtime=0;
int the_can_mode = CAN_MODE_MASTER;
int active_screen = 0;  // 0 = Vario

float mpu_target_temp=45.0;

static int mtick = 0; //counter to schedule specific tasks within a function*

AdaptUGC *egl = 0;

// Fligth Test
extern UbloxGnssDecoder s1UbloxGnssDecoder;
extern UbloxGnssDecoder s2UbloxGnssDecoder;

// AlphaBeta, LowPassFilter et SetGet deplacees dans FusionFilters.h (etape 3a, 07/12/2026)
#include "FusionFilters.h"
// AverageTotalEnergy, Vztotbi, TAS : lu(s) par la tache d'affichage avant #include "FusionCore.h" ; references sur fusState (etape 3c.3b, 10/12/2026)
extern LowPassFilter & AverageTotalEnergy;
extern AlphaBeta & Vztotbi;
extern SetGet & TAS;

// alpha beta class for gyros
// AlphaBeta gyroNEDx, gyroNEDy, gyroNEDz deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// alpha beta class for accels
// AlphaBeta accelNEDBODYx, accelNEDBODYy, accelNEDBODYz deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
// float accelNEDBODYzNorm deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// alpha beta class for gyro and accel module
// AlphaBeta GyroModule, AccelModule deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// alpha beta filters classes for AHRS roll and pitch
// AlphaBeta RollAHRS, PitchAHRS deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// alpha beta class for kinetic accels
// AlphaBeta UiPrimF, ViPrimF, WiPrimF deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// alpha beta filters classes for GNSS vector coordinates
// AlphaBeta GnssVx, GnssVy, GnssVz deplace dans FusionAirIn (FusionCore.h), instance fusAirIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)

// alpha beta filters for Energy and average Energy calculations
// AlphaBeta ALTbiEnergy, TASbiEnergy deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)

// declare alpha beta for CAS and ALT
// AlphaBeta CAS, ALT deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)

// declare alpha beta for PSerr
// AlphaBeta PSerr deplace dans FusionAirIn (FusionCore.h), instance fusAirIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)

// declare alpha beta for Ub, Vb and Wb
// AlphaBeta Ub, Vb, Wb deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)

// Outside temp alpha beta class 
AlphaBeta OATemp;

// declare low pass for TotalEnergy and AverageTotalEnergy
//LowPassFilter TotalEnergy, AverageTotalEnergy; // AverageTotalEnergy (fusState) deplace(s) dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
LowPassFilter TotalEnergy;

// declare low pass filter for GyroBiasx,y and z
// LowPassFilter GyroBiasx, GyroBiasy, GyroBiasz deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3a, 10/12/2026)

// declare low pass filters for motor glider
LowPassFilter AccelMotor1, AccelMotor2;

// declare low pass for outside temperature
// LowPassFilter temperatureLP deplace dans FusionAirIn (FusionCore.h), instance fusAirIn dans FusionCore.cpp (etape 3c.2, 09/12/2026)

// declare low pass for AoB bias
// LowPassFilter BiasAoB deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)

// declare AB filter for total energy Vztotbi
// AlphaBeta Vztotbi deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
// declare LP filter to pre filter d(ALTbi)/dt and d(TASbi)/dt before Vztotbi AB 
// LowPassFilter ALTbiLP, TASbiLP deplace dans FusionState (FusionCore.h), instance fusState dans FusionCore.cpp (etape 3c.3b, 10/12/2026)


// declare SetGet class to reduce read write conflicts between tasks
//SetGet statP, teP, dynP, TAS, TASbi, AoA, AoB, gyroCorrx; // statP (fusAirIn), dynP (fusAirIn) deplace(s) dans FusionCore.cpp (etape 3c.2, 09/12/2026)
//SetGet teP, TAS, TASbi, AoA, AoB, gyroCorrx; // TASbi (fusState), gyroCorrx (fusState) deplace(s) dans FusionCore.cpp (etape 3c.3a, 10/12/2026)
//SetGet teP, TAS, AoA, AoB; // TAS (fusState), AoA (fusState), AoB (fusState) deplace(s) dans FusionCore.cpp (etape 3c.3b, 10/12/2026)
SetGet teP;

// [3a.3.1] #define GYRO_FS deplace dans FusionCore.h (09/12/2026)


float getTAS() { return tas; };

bool do_factory_reset() {
	return( SetupCommon::factoryReset() );
}

void drawDisplay(void *pvParameters){
	while (1) {
		if( Flarm::bincom ) {
			if( gflags.flarmDownload == false ) {
				gflags.flarmDownload = true;
				display->clear();
				Flarm::drawDownloadInfo();
			}
			// Flarm IGC download is running, display will be blocked, give Flarm
			// download all cpu power.
			vTaskDelay(20/portTICK_PERIOD_MS);
			continue;
		}
		else if( gflags.flarmDownload == true ) {
			gflags.flarmDownload = false;
			display->clear();
		}
		// TickType_t dLastWakeTime = xTaskGetTickCount();
		if( gflags.inSetup != true ) {
			float t=OAT.get();
			if( gflags.validTemperature == false )
				t = DEVICE_DISCONNECTED_C;
			float airspeed = 0;
			if( airspeed_mode.get() == MODE_IAS )
				airspeed = ias.get();
			else if( airspeed_mode.get() == MODE_TAS )
				airspeed = tas;
			else if( airspeed_mode.get() == MODE_CAS )
				airspeed = cas;
			else
				airspeed = ias.get();

			// Stall Warning Screen
			if( stall_warning.get() && gload_mode.get() != GLOAD_ALWAYS_ON ){  // In aerobatics stall warning is contra productive, we concentrate on G-Load Display if permanent enabled
				if( gflags.stall_warning_armed ){
					float acceleration=accelG[0];
					if( acceleration < 0.3 )
						acceleration = 0.3;  // limit acceleration effect to minimum 30% of 1g
					float acc_stall= stall_speed.get() * sqrt( acceleration + ( ballast.get()/100));  // accelerated and ballast(ed) stall speed
					if( ias.get() < acc_stall && ias.get() > acc_stall*0.7 ){
						if( !gflags.stall_warning_active ){
							Audio::alarm( true );
							display->drawWarning( "! STALL !", true );
							gflags.stall_warning_active = true;
						}
					}
					else{
						if( gflags.stall_warning_active ){
							Audio::alarm( false );
							display->clear();
							gflags.stall_warning_active = false;
						}
					}
					if( ias.get() < stall_alarm_off_kmh ){
						stall_alarm_off_holddown++;
						if( stall_alarm_off_holddown > 1200 ){  // ~30 seconds holddown
							gflags.stall_warning_armed = false;
							stall_alarm_off_holddown=0;
						}
					}
					else{
						stall_alarm_off_holddown=0;
					}
				}
				else{
					if( ias.get() > stall_speed.get() ){
						gflags.stall_warning_armed = true;
						stall_alarm_off_holddown=0;
					}
				}
			}
			if( gear_warning.get() ){
				if( !gear_warning_holdoff ){
					int gw = 0;
					if( gear_warning.get() == GW_EXTERNAL ){
						gw = gflags.gear_warn_external;
					}else{
						gw = digitalRead( SetupMenu::getGearWarningIO() );
						if( gear_warning.get() == GW_FLAP_SENSOR_INV || gear_warning.get() == GW_S2_RS232_RX_INV ){
							gw = !gw;
						}
					}
					if( gw ){
						if( ESPRotary::readSwitch() ){   // Acknowledge Warning -> Warning OFF
							gear_warning_holdoff = 25000;  // 5 min
							Audio::alarm( false );
							display->clear();
							gflags.gear_warning_active = false;
							SetupMenu::catchFocus( false );
						}
						else if( !gflags.gear_warning_active && !gflags.stall_warning_active ){
							Audio::alarm( true );
							display->drawWarning( "! GEAR !", false );
							gflags.gear_warning_active = true;
							SetupMenu::catchFocus( true );
						}
					}
					else{
						if( gflags.gear_warning_active ){
							SetupMenu::catchFocus( false );
							Audio::alarm( false );
							display->clear();
							gflags.gear_warning_active = false;
						}
					}
				}
				else{
					gear_warning_holdoff--;
				}
			}

			// Flarm Warning Screen
			if( flarm_warning.get() && !gflags.stall_warning_active && Flarm::alarmLevel() >= flarm_warning.get() ){ // 0 -> Disable
				// ESP_LOGI(FNAME,"Flarm::alarmLevel: %d, flarm_warning.get() %d", Flarm::alarmLevel(), flarm_warning.get() );
				if( !gflags.flarmWarning ) {
					gflags.flarmWarning = true;
					delay(100);
					display->clear();
					flarm_alarm_holdtime = 250;
				}
			}
			else{
				if( gflags.flarmWarning && (flarm_alarm_holdtime == 0) ){
					gflags.flarmWarning = false;
					display->clear();
					Audio::alarm( false );
				}
			}
			if( gflags.flarmWarning )
				Flarm::drawFlarmWarning();
			// G-Load Display
			// ESP_LOGI(FNAME,"Active Screen = %d", active_screen );
			if( (((float)accelG[0] > gload_pos_thresh.get() || (float)accelG[0] < gload_neg_thresh.get()) && gload_mode.get() == GLOAD_DYNAMIC ) ||
					( gload_mode.get() == GLOAD_ALWAYS_ON ) || ((active_screen << SCREEN_GMETER) & 1)  )
			{
				if( !gflags.gLoadDisplay ){
					gflags.gLoadDisplay = true;
				}
			}
			else{
				if( gflags.gLoadDisplay ) {
					gflags.gLoadDisplay = false;
				}
			}
			if( gflags.gLoadDisplay ) {
				display->drawLoadDisplay( (float)accelG[0] );
			}
			// G-Load Alarm when limits reached
			if( gload_mode.get() != GLOAD_OFF  ){
				if( (float)accelG[0] > gload_pos_limit.get() || (float)accelG[0] < gload_neg_limit.get()  ){
					if( !gflags.gload_alarm ) {
						Audio::alarm( true );
						gflags.gload_alarm = true;
					}
				}else
				{
					if( gflags.gload_alarm ) {
						Audio::alarm( false );
						gflags.gload_alarm = false;
					}
				}
			}
			
		// TODO event counter
		if ( ESPRotary::readLongPressed()) {
			if ( !EventFlag ) {
				Event++;
				EventHoldTime = 5;
				EventFlag = true;
				display->drawWarning( "! EVENT !", true );
			}
		} else {
			if ( EventFlag && (EventHoldTime == 0) ) {
				display->clear();
				EventFlag = false;
			}
		}
		if ( EventHoldTime > 0 ) EventHoldTime--;

			
			// Vario Screen
			if( !(gflags.stall_warning_active || gflags.gear_warning_active || gflags.flarmWarning || gflags.gLoadDisplay || EventFlag )  ) {
				// ESP_LOGI(FNAME,"TE=%2.3f", te_vario.get() );
// modif gfm affichage d'une tension batterie nulle tant que les biais gyros n'ont pas été initialisés
				if (  (BIAS_Init > 0)  || (TAS.Get() > 15.0) ){
					display->drawDisplay( airspeed, Vztotbi.ABfilt() /*te_vario.get()*/, AverageTotalEnergy.LowPass1()/*aTE*/, polar_sink, altitude.get(), t, battery, s2f_delta, as2f, average_climb.get(), Switch::getCruiseState(), gflags.standard_setting, flap_pos.get() );
				}	
				else {
					display->drawDisplay( airspeed,  Vztotbi.ABfilt() /*te_vario.get()*/, AverageTotalEnergy.LowPass1() /*aTE*/, polar_sink, altitude.get(), t, 0.0, s2f_delta, as2f, average_climb.get(), Switch::getCruiseState(), gflags.standard_setting, flap_pos.get() );
				}
// fin modif gfm
				}
			if( screen_centeraid.get() ){
				if( centeraid ){
					centeraid->tick();
				}
			}
		}
		if( flarm_alarm_holdtime )
			flarm_alarm_holdtime--;
//		drawDisplayTime = (esp_timer_get_time()/1000.0) - drawDisplayTime;
//		ESP_LOGI(FNAME,"drawDisplay: %0.1f  / %0.1f", drawDisplayTime, 20.0 );
		vTaskDelay(20/portTICK_PERIOD_MS);
		if( uxTaskGetStackHighWaterMark( dpid ) < 512  )
			ESP_LOGW(FNAME,"Warning drawDisplay stack low: %d bytes", uxTaskGetStackHighWaterMark( dpid ) );
	}
}

// depending on mode calculate value for Audio and set values accordingly
void doAudio(){
	polar_sink = Speed2Fly.sink( ias.get() );
	float netto = Vztotbi.ABfilt() /*te_vario.get()*/ - polar_sink; // TODO clean new energt calcul / audio
	as2f = Speed2Fly.speed( netto, !Switch::getCruiseState() );
	s2f_delta = s2f_delta + ((as2f - ias.get()) - s2f_delta)* (1/(s2f_delay.get()*10)); // low pass damping moved to the correct place
	// ESP_LOGI( FNAME, "te: %f, polar_sink: %f, netto %f, s2f: %f  delta: %f", aTES2F, polar_sink, netto, as2f, s2f_delta );
	if( vario_mode.get() == VARIO_NETTO || (Switch::getCruiseState() &&  (vario_mode.get() == CRUISE_NETTO)) ){
		if( netto_mode.get() == NETTO_RELATIVE )
			Audio::setValues( Vztotbi.ABfilt() /*te_vario.get()*/ - polar_sink + Speed2Fly.circlingSink( ias.get() ), s2f_delta );// TODO clean new energt calcul / audio
		else if( netto_mode.get() == NETTO_NORMAL )
			Audio::setValues( Vztotbi.ABfilt() /*te_vario.get()*/ - polar_sink, s2f_delta );// TODO clean new energt calcul / audio
	}
	else {
		Audio::setValues( Vztotbi.ABfilt() /*te_vario.get()*/, s2f_delta ); // TODO add 1.5 factor to vario audio to make sound more "nervous"
	}
}


void audioTask(void *pvParameters){
	while (1)
	{
		TickType_t xLastWakeTime = xTaskGetTickCount();
		if( Flarm::bincom ) {
			// Flarm IGC download is running, audio will be blocked, give Flarm
			// download all cpu power.
			vTaskDelayUntil(&xLastWakeTime, 100/portTICK_PERIOD_MS);
			continue;
		}
		doAudio();
		Router::routeXCV();
//		audioTaskTime = (esp_timer_get_time()/1000.0) - audioTaskTime;
//		ESP_LOGI(FNAME,"audioTask: %0.1f  / %0.1f", audioTaskTime, 100.0 );
		if( uxTaskGetStackHighWaterMark( apid )  < 512 )
			ESP_LOGW(FNAME,"Warning audio task stack low: %d", uxTaskGetStackHighWaterMark( apid ) );
		vTaskDelayUntil(&xLastWakeTime, 100/portTICK_PERIOD_MS);
	}
}

// MagdwickUpdateIMU deplacee dans Magdwick.cpp, MahonyUpdateIMU dans Mahony.cpp (etape 3a.2, 07/12/2026)
#include "Attitude.h"
#include "FusionCore.h" // etape 3a.3.1 (09/12/2026) : calcul de processIMU deplace dans FusionCore.cpp

static void processIMU(void *pvParameters)
{
// processIMU process reads all sensors information required for processing total energy calculation, including attitude estimation
// it is also able to stream flight test data to BT which is used in post processing to validate algorithms.
// This process gets following information:
// - MPU, converts accels and gyros to NED frame in International System Units : m/s² for accels and rad/s for rotation rates.
// - Sensors data, static, TE, dynamic pressure, OAT and MPU temp
// - Ublox GNSS data. 

	// [3a.3.1] (6a2c557) lignes 807 a 830 (variables locales et #define) deplacees dans FusionCore.cpp : FusionImuInit() (09/12/2026)
	
	mpud::raw_axes_t accelRaw;
	mpud::raw_axes_t gyroRaw;
	
	// [3a.3.1] (6a2c557) lignes 835 a 938 deplacees dans FusionCore.cpp : FusionImuInit() (09/12/2026)
	FusionImuInit();
	
	
	SENDataReady = false;
	SEN50DataReady = false;
	
	if( nmea_streams.get() & FT_IMU ) {
		IMUstream = true;
		AHRSstream = false;
	} else
		IMUstream = false;
	if( nmea_streams.get() & FT_SENSOR ) {
		SENstream = true;
		AHRSstream = false;
	} else
		SENstream = false;
	if( nmea_streams.get() & FT_AHRS ) {
		IMUstream = false;
		SENstream = false;
		AHRSstream = true;
	} else
		AHRSstream = false;
	
	// [3a.3.1] (6a2c557) lignes 961 et 962 (opt_TE) deplacees a la fin de FusionImuInit() dans FusionCore.cpp (09/12/2026)
	
	while (1) {
		countIMU++;
		TickType_t xLastWakeTime_mpu =xTaskGetTickCount();
		
		// get raw gyro data
		xSemaphoreTake( I2CMutex, 3/portTICK_PERIOD_MS ); // prevent I2C conflicts for 3ms max.		
		esp_err_t errMPU = MPU.rotation(&gyroRaw);// read raw gyro data
		xSemaphoreGive( I2CMutex );		
 		if( errMPU == ESP_OK ){ 
			// [3a.3.1] (6a2c557) lignes 973 a 1012 deplacees dans FusionCore.cpp : FusionImuGyro() (09/12/2026)
			FusionImuGyro( gyroRaw );
		}
		// get accel data
		xSemaphoreTake( I2CMutex, 3/portTICK_PERIOD_MS ); // prevent I2C conflicts for 3ms max.		
		errMPU = MPU.acceleration(&accelRaw);// read raw gyro data
		xSemaphoreGive( I2CMutex );			
		if( errMPU == ESP_OK ){ // read raw acceleration
			// [3a.3.1] (6a2c557) lignes 1019 a 1032 deplacees dans FusionCore.cpp : FusionImuAccel() (09/12/2026)
			FusionImuAccel( accelRaw );
		}

		// [3a.3.1] (6a2c557) lignes 1035 a 1436 deplacees dans FusionCore.cpp : FusionImuStep() (09/12/2026)
		FusionImuStep();
		
		/*
			// $I sentence, sent at 40Hz. 7 ccommas in complete sentence. Beside $I only valid characters are in ",-0123456789"
			$I,
			gyroTime MPU time divide by 1000 to get seconds,
			accelISUNEDBODY.x in BODY X-Axis divide by 10000 to get m/s²,
			accelISUNEDBODY.y in BODY Y-Axis divide by 10000 to get m/s²,
			accelISUNEDBODY.z in BODU Z-Axis divide by 10000 to get m/s²,				
			gyroISUNEDBODY.x in BODY X-Axis divide by 100000 to get rad/s,
			gyroISUNEDBODY.y in Y-Axis divide by 100000 to get rad/s,
			gyroISUNEDBODY.z in Z-Axis divide by 100000 to get rad/s
			<CR><LF>	
		*/
		/* 
			// $S1 sentence, sensor data at 10 Hz. 22 commas in complete sentence. Beside $S1 only valid characters are in ",-0123456789"
			$S1,			
			statTime time divide by 1000 to get seconds,
			PSraw static pressure in Pa,
			teP TE pressure in Pa,
			DPraw Dynamic differential pressure divide by 10 to get Pa,
			GNSStime divide by 1000 to get seconds,
			GNSSspeedx or north divide by 100 to get m/s,
			GNSSspeedy or east divide by 100 to get m/s,
			GNSSspeedz or down divide by 100 to get m/s,
			Pitch divide by 1000 to get rad,
			Roll divide by 1000 to get rad,
			Yaw divide by 1000 to get rad,
			Vzbaro divide by 100 to get m/s,
			AoA angle divide by 1000 to get rad,
			AoB  angle divide by 1000 to get rad,
			Ubi divide by 100 to get m/s,
			Vbi divide by 100 to get m/s,
			Wbi divide by 100 to get m/s,
			Vzbi divide by 100 to get m/s,			
			Vztotbi divide by 100 to get m/s,
			CurrentBeta divide by 10000 to get value,
			NAccel divide by 10 to get value,
			DynPeriodVelbi divide by 1000 to get second
			<CR><LF>		
		*/

		/*  
			// $S2 vario data, at 0.2 Hz. 17 commas in complete sentence. Beside $S2 only valid characters are in ",-0123456789"
			$S2,
			OAT Outside Air Temperature divide by 10 to get °C,
			MPUtempcel temperature divide by 10 to get °C,
			GNSSfix 0 to 6   3=3D   4= 3D diff  5= RTK Float  6 = RTK integer,
			GNSSnumSV number of satelites used  or  (RTK ratio divide by 10 to get value), 
			NewGroundGyroBias.x New MPU Ground Gyro bias x divide by 100000 to get rad/s,
			NewGroundGyroBias.y New Ground Gyro bias y divide by 100000 to get rad/s,
			NewGroundGyroBias.z New Ground Gyro bias z divide by 100000 to get rad/s,			
			BiasQuatGx Gyro BODY bias x divide by 100000 to get rad/s,
			BiasQuatGy Gyro BODY bias y divide by 100000 to get rad/s,
			BiasQuatGz Gyro BODY bias z divide by 100000 to get rad/s,
			XCVtemp (temperature inside vario) divide by 10 to get °C,
			PeriodVelbi Baro Inertial period divide by 10 to get seconds),
			VztotbiN Vztotbi N A/B filter divide by 10 to get value,
			MagdwickBeta divide by 10000 to get value,
			ALTbiN ALTbi N A/B filter divide by 10 to get value,
			TASbiN TASbi N A/B filter divide by 10 to get value,
			Bias_AoB divide by 1000 to get rad				
		*/
		
		/* 
			// $S3 Vario data sentence, at 10 Hz. 15 commas in complete sentence. Beside $S3 only valid characters are in ",-0123456789"
			$S3,
			UiPrim divide by 100 to get m/s²,
			ViPrim divide by 100 to get m/s²,
			Wiprim divide by 100 to get m/s²,
			UbiPrim divide by 100 to get m/s²,
			VbiPrim divide by 100 to get m/s²,
			WbiPrim divide by 100 to get m/s²,
			RTKNproj divide by 1000 to get m,
			RTKEproj divide by 1000 to get m,
			RTKDproj divide by 1000 to get m, in fact -RTKUproj is sent
			RTKheading divide by 10 to get degre,
			ALTbi divide by 100 to get m,
			DHeading divide by 1000 to get rad,
			PSerr.ABfilt() in tenth Pa,
			PseudoHeadingPrim divide by 100000 to get rad/s,
			Event event counter direct value			
		*/	
		
		if ( IMUstream ) {
			if ( !SENDataReady && !SEN50DataReady ) {			
				// Send $I
				sprintf(str,"$I,%lld,%i,%i,%i,%i,%i,%i\r\n",
					gyroTime,
					(int32_t)(accelISUNEDBODY.x*10000.0), (int32_t)(accelISUNEDBODY.y*10000.0), (int32_t)(accelISUNEDBODY.z*10000.0),
					(int32_t)(gyroISUNEDBODY.x*100000.0), (int32_t)(gyroISUNEDBODY.y*100000.0),(int32_t)(gyroISUNEDBODY.z*100000.0)
				);						
				xSemaphoreTake( BTMutex, 2/portTICK_PERIOD_MS ); // prevent BT conflicts for 2ms max.
				Router::sendXCV(str);
				Router::routeXCV();	
				xSemaphoreGive( BTMutex );
			} else {
				if ( SEN50DataReady ) {
					SEN50DataReady = false;
					// send $I, $S1 and $S2 every 50 cycles = 5 seconds
					sprintf(str,"$I,%lld,%i,%i,%i,%i,%i,%i\r\n$S1,%lld,%i,%i,%i,%lld,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n$S3,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n$S2,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n",				
						// $I stream
						(int64_t)(gyroTime),
						(int32_t)(accelISUNEDBODY.x*10000.0), (int32_t)(accelISUNEDBODY.y*10000.0), (int32_t)(accelISUNEDBODY.z*10000.0),
						(int32_t)(gyroISUNEDBODY.x*100000.0), (int32_t)(gyroISUNEDBODY.y*100000.0),(int32_t)(gyroISUNEDBODY.z*100000.0),				
						// $S1 stream
						(int64_t)(statTime), (int32_t)(PSraw*100.0),(int32_t)(teP.Get()*100.0), (int32_t)(DPraw*10), 
						(int64_t)(chosenGnss->time*1000.0), (int32_t)(chosenGnss->speed.x*100), (int32_t)(chosenGnss->speed.y*100), (int32_t)(chosenGnss->speed.z*100),
						(int32_t)(Pitch*1000.0), (int32_t)(Roll*1000.0), (int32_t)(Yaw*1000.0),
						(int32_t)(Vzbaro*100),
						(int32_t)(AoA.Get()*1000), (int32_t)(AoB.Get()*1000),
						(int32_t)(Ubi*100), (int32_t)(Vbi*100),(int32_t)(Wbi*100), (int32_t)(Vzbi*100),				
						(int32_t)(Vztotbi.ABfilt()*100),
						(int32_t)(CurrentBeta*10000), 
						(int32_t)(NAccel * 10),
						(int32_t)(DynPeriodVelbi*1000),
						// $S3 stream
						(int32_t)(UiPrim*100),(int32_t)(ViPrim*100),(int32_t)(WiPrim*100),
						(int32_t)(UbiPrim*100), (int32_t)(VbiPrim*100),(int32_t)(WbiPrim*100),
						(int32_t)(RTKNproj*1000),(int32_t)(RTKEproj*1000),(int32_t)(-RTKUproj*1000),(int32_t)(RTKheading*10),(int32_t)(ALTbi*100),
						(int32_t)(DHeading*1000),
						(int32_t)(PSerr.ABfilt()*10),
						(int32_t)(PseudoHeadingPrim*100000),
						(int32_t) Event,
						// $S2 stream
						(int32_t)(temperatureLP.LowPass1()*10.0), (int32_t)(MPUtempcel*10.0), (int32_t)(chosenGnss->fix), (int32_t)(chosenGnss->numSV),
						(int32_t)(NewGroundGyroBias.x*100000.0), (int32_t)(NewGroundGyroBias.y*100000.0), (int32_t)(NewGroundGyroBias.z*100000.0),				
						(int32_t)(BiasQuatGx*100000.0), (int32_t)(BiasQuatGy*100000.0), (int32_t)(BiasQuatGz*100000.0),
						(int32_t)(XCVTemp*10.0), (int32_t) (PeriodVelbi*10),
						(int32_t)(VztotbiN*10),(int32_t)(MagdwickBeta*10000), (int32_t)(ALTbiN*10), (int32_t)(TASbiN*10),
						(int32_t)(Bias_AoB*1000)					
					);
					xSemaphoreTake( BTMutex, 2/portTICK_PERIOD_MS );				
					Router::sendXCV(str);
					Router::routeXCV();
					xSemaphoreGive( BTMutex );
				} else {
					if ( SENDataReady ) {
						SENDataReady = false;
						sprintf(str,"$I,%lld,%i,%i,%i,%i,%i,%i\r\n$S1,%lld,%i,%i,%i,%lld,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n$S3,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n",
							// $I stream
							(int64_t)(gyroTime),
							(int32_t)(accelISUNEDBODY.x*10000.0), (int32_t)(accelISUNEDBODY.y*10000.0), (int32_t)(accelISUNEDBODY.z*10000.0),
							(int32_t)(gyroISUNEDBODY.x*100000.0), (int32_t)(gyroISUNEDBODY.y*100000.0),(int32_t)(gyroISUNEDBODY.z*100000.0),
							// $S1 stream
							(int64_t)(statTime), (int32_t)(PSraw*100.0),(int32_t)(teP.Get()*100.0), (int16_t)(DPraw*10), 
							(int64_t)(chosenGnss->time*1000.0), (int16_t)(chosenGnss->speed.x*100), (int16_t)(chosenGnss->speed.y*100), (int16_t)(chosenGnss->speed.z*100),
							(int32_t)(Pitch*1000.0), (int32_t)(Roll*1000.0), (int32_t)(Yaw*1000.0),
							(int32_t)(Vzbaro*100),
							(int32_t)(AoA.Get()*1000), (int32_t)(AoB.Get()*1000),
							(int32_t)(Ubi*100), (int32_t)(Vbi*100),(int32_t)(Wbi*100), (int32_t)(Vzbi*100),				
							(int32_t)(Vztotbi.ABfilt()*100),
							(int32_t)(CurrentBeta*10000), 
							(int32_t)NAccel * 10,
							(int32_t)(DynPeriodVelbi*1000),
							// $S3 stream
							(int32_t)(UiPrim*100),(int32_t)(ViPrim*100),(int32_t)(WiPrim*100),
							(int32_t)(UbiPrim*100), (int32_t)(VbiPrim*100),(int32_t)(WbiPrim*100),
							(int32_t)(RTKNproj*1000),(int32_t)(RTKEproj*1000),(int32_t)(-RTKUproj*1000),(int32_t)(RTKheading*10),(int32_t)(ALTbi*100),
							(int32_t)(DHeading*1000),
							(int32_t)(PSerr.ABfilt()*10),
							(int32_t)(PseudoHeadingPrim*100000),
							(int32_t) Event
						);
						xSemaphoreTake( BTMutex, 2/portTICK_PERIOD_MS );				
						Router::sendXCV(str);
						Router::routeXCV();
						xSemaphoreGive( BTMutex );
					}
				}
			}				
		} else {
			if ( SEN50DataReady ) {
				SEN50DataReady = false;
				// send $S1 and $S2 every 50 cycles = 5 seconds
				sprintf(str,"$S1,%lld,%i,%i,%i,%lld,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n$S3,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n$S2,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n",				
					// $S1 stream
					(int64_t)(statTime), (int32_t)(PSraw*100.0),(int32_t)(teP.Get()*100.0), (int32_t)(DPraw*10), 
					(int64_t)(chosenGnss->time*1000.0), (int32_t)(chosenGnss->speed.x*100), (int32_t)(chosenGnss->speed.y*100), (int32_t)(chosenGnss->speed.z*100),
					(int32_t)(Pitch*1000.0), (int32_t)(Roll*1000.0), (int32_t)(Yaw*1000.0),
					(int32_t)(Vzbaro*100),
					(int32_t)(AoA.Get()*1000), (int32_t)(AoB.Get()*1000),
					(int32_t)(Ubi*100), (int32_t)(Vbi*100),(int32_t)(Wbi*100), (int32_t)(Vzbi*100),				
					(int32_t)(Vztotbi.ABfilt()*100),
					(int32_t)(CurrentBeta*10000), 
					(int32_t)(NAccel * 10),
					(int32_t)(DynPeriodVelbi*1000),
					// $S3 stream
					(int32_t)(UiPrim*100),(int32_t)(ViPrim*100),(int32_t)(WiPrim*100),
					(int32_t)(UbiPrim*100), (int32_t)(VbiPrim*100),(int32_t)(WbiPrim*100),
					(int32_t)(RTKNproj*1000),(int32_t)(RTKEproj*1000),(int32_t)(-RTKUproj*1000),(int32_t)(RTKheading*10),(int32_t)(ALTbi*100),
					(int32_t)(DHeading*1000),
					(int32_t)(PSerr.ABfilt()*10),
					(int32_t)(PseudoHeadingPrim*100000),
					(int32_t) Event,
					// $S2 stream
					(int32_t)(temperatureLP.LowPass1()*10.0), (int32_t)(MPUtempcel*10.0), (int32_t)(chosenGnss->fix), (int32_t)(chosenGnss->numSV),
					(int32_t)(NewGroundGyroBias.x*100000.0), (int32_t)(NewGroundGyroBias.y*100000.0), (int32_t)(NewGroundGyroBias.z*100000.0),				
					(int32_t)(BiasQuatGx*100000.0), (int32_t)(BiasQuatGy*100000.0), (int32_t)(BiasQuatGz*100000.0),
					(int32_t)(XCVTemp*10.0), (int32_t) (PeriodVelbi*10),
					(int32_t)(VztotbiN*10),(int32_t)(MagdwickBeta*10000), (int32_t)(ALTbiN*10), (int32_t)(TASbiN*10),
					(int32_t)(Bias_AoB*1000)					
				);
				xSemaphoreTake( BTMutex, 2/portTICK_PERIOD_MS );				
				Router::sendXCV(str);
				Router::routeXCV();
				xSemaphoreGive( BTMutex );
			} else {
				if ( SENDataReady ) {
					SENDataReady = false;
					sprintf(str,"$S1,%lld,%i,%i,%i,%lld,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n$S3,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i,%i\r\n",
						// $S1 stream
						(int64_t)(statTime), (int32_t)(PSraw*100.0),(int32_t)(teP.Get()*100.0), (int16_t)(DPraw*10), 
						(int64_t)(chosenGnss->time*1000.0), (int16_t)(chosenGnss->speed.x*100), (int16_t)(chosenGnss->speed.y*100), (int16_t)(chosenGnss->speed.z*100),
						(int32_t)(Pitch*1000.0), (int32_t)(Roll*1000.0), (int32_t)(Yaw*1000.0),
						(int32_t)(Vzbaro*100),
						(int32_t)(AoA.Get()*1000), (int32_t)(AoB.Get()*1000),
						(int32_t)(Ubi*100), (int32_t)(Vbi*100),(int32_t)(Wbi*100), (int32_t)(Vzbi*100),				
						(int32_t)(Vztotbi.ABfilt()*100),
						(int32_t)(CurrentBeta*10000), 
						(int32_t)NAccel * 10,
						(int32_t)(DynPeriodVelbi*1000),
						// $S3 stream
						(int32_t)(UiPrim*100),(int32_t)(ViPrim*100),(int32_t)(WiPrim*100),
						(int32_t)(UbiPrim*100), (int32_t)(VbiPrim*100),(int32_t)(WbiPrim*100),
						(int32_t)(RTKNproj*1000),(int32_t)(RTKEproj*1000),(int32_t)(-RTKUproj*1000),(int32_t)(RTKheading*10),(int32_t)(ALTbi*100),
						(int32_t)(DHeading*1000),
						(int32_t)(PSerr.ABfilt()*10),
						(int32_t)(PseudoHeadingPrim*100000),
						(int32_t) Event
					);
					xSemaphoreTake( BTMutex, 2/portTICK_PERIOD_MS );				
					Router::sendXCV(str);
					Router::routeXCV();
					xSemaphoreGive( BTMutex );
				}
			}			
		}		
		
		ProcessTimeIMU = (esp_timer_get_time()/1000.0) - gyroTime;
		if ( ProcessTimeIMU > 8 && TAS.Get() < 15.0 ) {
			ESP_LOGI(FNAME,"processIMU: %i / 25", (int16_t)(ProcessTimeIMU) );
		}		
		mtick++;
		vTaskDelayUntil(&xLastWakeTime_mpu, 25/portTICK_PERIOD_MS);  // 25 ms = 40 Hz loop
		if( (mtick % 40) == 0) {  // test stack every second
			if( uxTaskGetStackHighWaterMark( mpid ) < 1024 && TAS.Get() < 15.0 )
				 ESP_LOGW(FNAME,"Warning MPU and sensor task stack low: %d bytes", uxTaskGetStackHighWaterMark( mpid ) );
		}
	}		
}			


static void lazyNvsCommit()
{
	uint16_t dummy;
	if ( xQueueReceive(SetupCommon::commitSema, &dummy, 0) ) {
		SetupCommon::commitNow();
	}
}

static void toyFeed()
{
	xSemaphoreTake(xMutex,portMAX_DELAY );
	// reduce also messages from 10 per second to 5 per second to reduce load in XCSoar
	// maybe just 1 or 2 per second
	static char lb[150];

	if( ahrs_rpyl_dataset.get() ){
		OV.sendNMEA( P_AHRS_RPYL, lb, baroP, dynamicP, te_vario.get(), OAT.get(), ias.get(), tas, MC.get(), bugs.get(), ballast.get(), Switch::getCruiseState(), altitude.get(), gflags.validTemperature,
				-accelG[2], accelG[1],accelG[0], gyroDPS.x, gyroDPS.y, gyroDPS.z );
		OV.sendNMEA( P_AHRS_APENV1, lb, baroP, dynamicP, te_vario.get(), OAT.get(), ias.get(), tas, MC.get(), bugs.get(), ballast.get(), Switch::getCruiseState(), altitude.get(), gflags.validTemperature,
				-accelG[2], accelG[1],accelG[0], gyroDPS.x, gyroDPS.y, gyroDPS.z );
	}
	if( nmea_protocol.get() == BORGELT ) {
		OV.sendNMEA( P_BORGELT, lb, baroP, dynamicP, te_vario.get(), OAT.get(), ias.get(), tas, MC.get(), bugs.get(), ballast.get(), Switch::getCruiseState(), altSTD, gflags.validTemperature  );
		OV.sendNMEA( P_GENERIC, lb, baroP, dynamicP, te_vario.get(), OAT.get(), ias.get(), tas, MC.get(), bugs.get(), ballast.get(), Switch::getCruiseState(), altSTD, gflags.validTemperature  );
	}
	else if( nmea_protocol.get() == OPENVARIO ){
		OV.sendNMEA( P_OPENVARIO, lb, baroP, dynamicP, te_vario.get(), OAT.get(), ias.get(), tas, MC.get(), bugs.get(), ballast.get(), Switch::getCruiseState(), altitude.get(), gflags.validTemperature  );
	}
	else if( nmea_protocol.get() == CAMBRIDGE ){
		OV.sendNMEA( P_CAMBRIDGE, lb, baroP, dynamicP, te_vario.get(), OAT.get(), ias.get(), tas, MC.get(), bugs.get(), ballast.get(), Switch::getCruiseState(), altitude.get(), gflags.validTemperature  );
	}
	else if( nmea_protocol.get() == XCVARIO ) {
		OV.sendNMEA( P_XCVARIO, lb, baroP, dynamicP, te_vario.get(), OAT.get(), ias.get(), tas, MC.get(), bugs.get(), ballast.get(), Switch::getCruiseState(), altitude.get(), gflags.validTemperature,
				-accelG[2], accelG[1],accelG[0], gyroDPS.x, gyroDPS.y, gyroDPS.z );
	}
	else if( nmea_protocol.get() == NMEA_OFF ) {
		;
	}
	else
		ESP_LOGE(FNAME,"Protocol %d not supported error", nmea_protocol.get() );
	xSemaphoreGive(xMutex);
}


void clientLoop(void *pvParameters)
{
	int ccount = 0;
	gflags.validTemperature = true;
	while (true)
	{
		TickType_t xLastWakeTime = xTaskGetTickCount();
		ccount++;
		aTE += (te_vario.get() - aTE)* (1/(10*vario_av_delay.get()));

		if( !(ccount%5) )
		{
			double tmpalt = altitude.get(); // get pressure from altitude
			if( (fl_auto_transition.get() == 1) && ((int)( Units::meters2FL( altitude.get() )) + (int)(gflags.standard_setting) > transition_alt.get() ) ) {
				ESP_LOGI(FNAME,"Above transition altitude");
				baroP = baroSensor->calcPressure(1013.25, tmpalt); // above transition altitude
			}
			else {
				baroP = baroSensor->calcPressure( QNH.get(), tmpalt);
			}
			dynamicP = Atmosphere::kmh2pascal(ias.get());
			tas = Atmosphere::TAS2( ias.get(), altitude.get(), OAT.get() );
			if( airspeed_mode.get() == MODE_CAS )
				cas = Atmosphere::CAS( dynamicP );
			XCVTemp = bmpVario.bmpTemp;
			if( gflags.haveMPU && HAS_MPU_TEMP_CONTROL ){
				MPU.temp_control( ccount,XCVTemp );
			}
			if( accelG[0] > gload_pos_max.get() ){
				gload_pos_max.set( (float)accelG[0] );
			}else if( accelG[0] < gload_neg_max.get() ){
				gload_neg_max.set(  (float)accelG[0] );
			}
			toyFeed();
			Router::routeXCV();
			if( true && !(ccount%5) ) { // todo need a mag_hdm.valid() flag
				if( compass_nmea_hdm.get() ) {
					xSemaphoreTake( xMutex, portMAX_DELAY );
					OV.sendNmeaHDM( mag_hdm.get() );
					xSemaphoreGive( xMutex );
				}

				if( compass_nmea_hdt.get() ) {
					xSemaphoreTake( xMutex, portMAX_DELAY );
					OV.sendNmeaHDT( mag_hdt.get() );
					xSemaphoreGive( xMutex );
				}
			}
			lazyNvsCommit();
			esp_task_wdt_reset();
			if( uxTaskGetStackHighWaterMark( bpid ) < 512 )
				ESP_LOGW(FNAME,"Warning client task stack low: %d bytes", uxTaskGetStackHighWaterMark( bpid ) );
		}
//		clientLoopTime = (esp_timer_get_time()/1000.0) - clientLoopTime;
//		ESP_LOGI(FNAME,"clientLoop: %0.1f  / %0.1f", clientLoopTime, 100.0 );
		vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(100));
	}
}

void readSensors(void *pvParameters){
	
	// [3a.3.2] (db03a56) lignes 1250 a 1285 (variables locales) deplacees dans FusionCore.cpp : FusionAirInit() (09/12/2026)

	// [3a.3.2] (db03a56) lignes 1287 a 1335 deplacees dans FusionCore.cpp : FusionAirInit() (09/12/2026)
	FusionAirInit();
	
	statTime = (esp_timer_get_time()/1000) - 25 ; // initialize statTime to get a 25ms dtStat at startup

	SENDataReady = false;
	SEN50DataReady = false;

	while (1)
	{ 
		count++;

		TickType_t xLastWakeTime = xTaskGetTickCount();
		
		ProcessTimeSensors = (esp_timer_get_time()/1000.0);
		
		// get raw static pressure
		bool ok=false;
		Prevp = statP.Get();
		PSraw = baroSensor->readPressure(ok);
		if ( ok ) {			
			prevstatTime = statTime;
			statTime = esp_timer_get_time()/1000; // record static time in milli second
			dtStat = (statTime - prevstatTime) / 1000.0; // period between last two valid static pressure samples in second	
			if (dtStat == 0) dtStat = PERIOD10HZ;
			PSerr.ABupdate( dtStat, dynP.Get() * ( KP0 + KPa2 * ( AoA.Get() - Aoa2 ) * ( AoA.Get() - Aoa2 ) ) ); // PSerr en Pa
			statP.Set( PSraw + PSerr.ABfilt() / 100.0 ); // add PS error converted to hPa
			baroP = PSraw;	// for compatibility with Eckhard code
		} else {
			statP.Set( Prevp );
			baroP = Prevp;
		}
		
		// get raw te pressure
		float p = 0.0;		
		p = teSensor->readPressure(ok);
		if ( ok ) {
			teP.Set( p );
			// not sure what is required for compatibility with Eckhard code
		}
		
		// get raw dynamic pressure
		if( asSensor ) {
			PrevdynP = dynP.Get();
			xSemaphoreTake( I2CMutex, 3/portTICK_PERIOD_MS ); // prevent I2C conflicts for 3ms max.		
			DPraw =  asSensor->readPascal(0, ok);
			xSemaphoreGive( I2CMutex );
		}
		if( ok ) {			
			prevdynPTime = dynPTime;
			dynPTime = esp_timer_get_time()/1000.0; // record dynPTimeTE time in milli second		
			dtdynP = (dynPTime - prevdynPTime) / 1000.0; // period between last two valid dynamic pressure samples in second
			if (dtdynP == 0) dtdynP = PERIOD10HZ;
			dynP.Set( DPraw - PSerr.ABfilt() );
		}
		else {
			dynamicP = PrevdynP;
			dynP.Set( PrevdynP );
		}
		if ( dynP.Get() <= 0.0 ) dynP.Set( 0.0 );
		dynamicP = dynP.Get(); // for compatibility with Eckhard code
		if ( dynamicP < 60.0 ) dynamicP = 0.0;
		
		// get MPU temp
		MPUtempcel = MPU.getTemperature();
		
		// get Ublox GNSS data
		// when GNSS receiver is connected to S1 interface
		gnss_data_t *gnss1 = s1UbloxGnssDecoder.getGNSSData(1);
		// when GNSS receiver is connected to S2 interface
		gnss_data_t *gnss2 = s2UbloxGnssDecoder.getGNSSData(2);
		// select gnss with better fix
		chosenGnss = (gnss2->fix >= gnss1->fix) ? gnss2 : gnss1;
		GNSSRouteraw = chosenGnss->route;
		
		// MOD#2 add RTK begin
		#ifdef RTK
		if ( RTKtime >= 0 ) {
			if ( RTKmode != 'N' ) {
				if (RTKmode == 'A' ) chosenGnss->fix = 3; // GNSS 3D
				if (RTKmode == 'D' ) chosenGnss->fix = 4; // GNSS 3D diff
				if (RTKmode == 'F' ) chosenGnss->fix = 5; // GNSS RTK float
				if (RTKmode == 'R' ) chosenGnss->fix = 6; // GNSS RTK Real Time Kinematic
				GNSSstatus = chosenGnss->fix;
				chosenGnss->numSV = RTKratio * 10;
				chosenGnss->time = RTKtime;
				chosenGnss->speed.x = RTKNvel;
				chosenGnss->speed.y = RTKEvel;
				chosenGnss->speed.z = -RTKUvel;
				dtRTKtime = RTKtime - prevRTKtime;
				prevRTKtime = RTKtime;
				if ( dtRTKtime > 0.0 ) {
					GnssVx.ABupdate( dtRTKtime, chosenGnss->speed.x );
					GnssVy.ABupdate( dtRTKtime, chosenGnss->speed.y );		
					GnssVz.ABupdate( dtRTKtime, chosenGnss->speed.z );
				} 				
				GNSSRouteraw = atan2(GnssVy.ABfilt(),GnssVx.ABfilt());			
			} else {
				chosenGnss->fix = 0;
			}
		} else {
			chosenGnss->fix = 8; // GNSS RTK checksum error or bad time			
			chosenGnss->time = -1;
		}			
		#endif
		// MOD#2 add RTK end

		
		// MOD#5 add Allystar TAU1201 begin
		#ifdef ALLYSTAR
		if ( Allytime >= 0 ) {
			chosenGnss->fix = 7; // GNSS Allystar TAU1301 fix	
			chosenGnss->time = Allytime;
			dtAllytime = Allytime - prevAllytime;
			prevAllytime = Allytime;
			chosenGnss->speed.x = AllyvelN;
			chosenGnss->speed.y = AllyvelE;
			chosenGnss->speed.z = -AllyvelU;
			if ( dtAllytime > 0.0 ) {
				GnssVx.ABupdate( dtAllytime, chosenGnss->speed.x );
				GnssVy.ABupdate( dtAllytime, chosenGnss->speed.y );		
				GnssVz.ABupdate( dtAllytime, chosenGnss->speed.z );
			} 
			GNSSRouteraw = atan2(GnssVy.ABfilt(),GnssVx.ABfilt());
		} else {
			chosenGnss->fix = 8; // GNSS Allystar TAU1301 checksum error or bad time			
			chosenGnss->time = -1;
		}
		#endif
		
		// [3a.3.2] (db03a56) lignes 1464 a 1710 deplacees dans FusionCore.cpp : FusionAirStep() (09/12/2026)
		FusionAirStep();
				
		//
		// Eckhard code
		//

		/* // TODO replace Eckhard code with flight test values
		float iasraw = Atmosphere::pascal2kmh( dynamicP );

		float T = OATemp;
		float tasraw = 0;
		if( baroP != 0 )
			tasraw =  Atmosphere::TAS( iasraw , baroP, T);  // True airspeed in km/h

		if( airspeed_mode.get() == MODE_CAS ){
			float casraw=Atmosphere::CAS( dynamicP );
			cas += (casraw-cas)*0.25;       // low pass filter
			// ESP_LOGI(FNAME,"IAS=%f, TAS=%f CAS=%f baro=%f", iasraw, tasraw, cas, baroP );
		}
		static float new_ias = 0;
		new_ias = ias.get() + (iasraw - ias.get())*0.25;
		if( (int( ias.get()+0.5 ) != int( new_ias+0.5 ) ) || !(count%20) ){
			ias.set( new_ias );  // low pass filter
		}
		if( airspeed_max.get() < ias.get() ){
			airspeed_max.set( ias.get() );
		}
		// ESP_LOGI("FNAME","P: %f  IAS:%f IASF: %d", dynamicP, iasraw, ias );
		if( !compass || !(compass->externalData()) ){
			tas += (tasraw-tas)*0.25;       // low pass filter
		}
		// ESP_LOGI(FNAME,"IAS=%f, T=%f, TAS=%f baroP=%f", ias, T, tas, baroP );

		// Slip angle estimation
		float as = tas/3.6;                  // tas in m/s
		const float K = 4000 * 180/M_PI;      // airplane constant and Ay correction factor
		if( tas > 25.0 ){
			slipAngle += ((accelG[1]*K / (as*as)) - slipAngle)*0.09;   // with atan(x) = x for small x
			// ESP_LOGI(FNAME,"AS: %f m/s, CURSL: %f°, SLIP: %f", as, -accelG[1]*K / (as*as), slipAngle );
		} */ // TODO replace Eckhard code with flight test values

		cas = CAS.ABfilt() * 3.6;
		if ( cas < 15.0 ) cas = 0.0;
		if( (int( ias.get()+0.5 ) != int( cas+0.5 ) ) || !(count%20) ){
			ias.set( cas );  // low pass filter
		}		
		
		// TODO remove unecessary code for flgiht test
		xSemaphoreTake(xMutex,portMAX_DELAY );

		float te = bmpVario.readTE( TAS.Get() );
		if( (int( te_vario.get()*20 +0.5 ) != int( te*20 +0.5)) || !(count%10) ){  // a bit more fine granular updates than 0.1 m/s as of sound
			te_vario.set( te );  // max 10x per second
		}
		xSemaphoreGive(xMutex);
		// TODO remove unecessary code for flgiht test
		
		// ESP_LOGI(FNAME,"count %d ccp %d", count, ccp );
		if( !(count % ccp) ) {
			AverageVario::recalcAvgClimb();
		}
		 /* if (FLAP) { FLAP->progress(); }		*/ // TODO remove unecessary code for flgiht test
		 
		// TODO remove unecessary code for flgiht test
		//xSemaphoreTake(xMutex,portMAX_DELAY );
		//baroP = baroSensor->readPressure(ok);   // 10x per second
		//xSemaphoreGive(xMutex);
		// ESP_LOGI(FNAME,"Baro Pressure: %4.3f", baroP );
		float altSTD = 0;
		if( Flarm::validExtAlt() && alt_select.get() == AS_EXTERNAL )
			altSTD = alt_external;
		else
			altSTD = baroSensor->calcAVGAltitudeSTD( baroP );
		float new_alt = 0;
		if( alt_select.get() == AS_TE_SENSOR ) // TE
			new_alt = bmpVario.readAVGalt();
		else if( alt_select.get() == AS_BARO_SENSOR  || alt_select.get() == AS_EXTERNAL ){ // Baro or external
			if(  alt_unit.get() == ALT_UNIT_FL ) { // FL, always standard
				new_alt = altSTD;
				gflags.standard_setting = true;
				// ESP_LOGI(FNAME,"au: %d", alt_unit.get() );
			}else if( (fl_auto_transition.get() == 1) && ((int)Units::meters2FL( altSTD ) + (int)(gflags.standard_setting) > transition_alt.get() ) ) { // above transition altitude
				new_alt = altSTD;
				gflags.standard_setting = true;
				ESP_LOGI(FNAME,"auto:%d alts:%f ss:%d ta:%f", fl_auto_transition.get(), altSTD, gflags.standard_setting, transition_alt.get() );
			}
			else {
				if( Flarm::validExtAlt() && alt_select.get() == AS_EXTERNAL )
					new_alt = altSTD + ( QNH.get()- 1013.25)*8.2296;  // correct altitude according to ISA model = 27ft / hPa
				else
					new_alt = baroSensor->calcAVGAltitude( QNH.get(), baroP );
				gflags.standard_setting = false;
				// ESP_LOGI(FNAME,"QNH %f baro: %f alt: %f SS:%d", QNH.get(), baroP, alt, gflags.standard_setting  );
			}
		}
		if( (int( new_alt +0.5 ) != int( altitude.get() +0.5 )) || !(count%20) ){
			// ESP_LOGI(FNAME,"New Altitude: %.1f", new_alt );
			altitude.set( new_alt );
		}

		/* aTE = bmpVario.readAVGTE(); */ // TODO remove unecessary code for flgiht test
		doAudio();

		if( !Flarm::bincom && ((count % 2) == 0 ) ){
			toyFeed();
			vTaskDelay(2/portTICK_PERIOD_MS);
		}

		// ESP_LOGI(FNAME,"Compass, have sensor=%d  hdm=%d ena=%d", compass->haveSensor(),  compass_nmea_hdt.get(),  compass_enable.get() );
		if( compass ){
			if( !Flarm::bincom && ! compass->calibrationIsRunning() ) {
				// Trigger heading reading and low pass filtering. That job must be
				// done periodically.
				bool ok;
				float heading = compass->getGyroHeading( &ok );
				if(ok){
					if( (int)heading != (int)mag_hdm.get() && !(count%10) ){
						mag_hdm.set( heading );
					}
					if( !(count%5) && compass_nmea_hdm.get() == true ) {
						xSemaphoreTake( xMutex, portMAX_DELAY );
						OV.sendNmeaHDM( heading );
						xSemaphoreGive( xMutex );
					}
				}
				else{
					if( mag_hdm.get() != -1 )
						mag_hdm.set( -1 );
				}
				float theading = compass->filteredTrueHeading( &ok );
				if(ok){
					if( (int)theading != (int)mag_hdt.get() && !(count%10) ){
						mag_hdt.set( theading );
					}
					if( !(count%5) && ( compass_nmea_hdt.get() == true )  ) {
						xSemaphoreTake( xMutex, portMAX_DELAY );
						OV.sendNmeaHDT( theading );
						xSemaphoreGive( xMutex );
					}
				}
				else{
					if( mag_hdt.get() != -1 )
						mag_hdt.set( -1 );
				}
			}
		}
		if( accelG[0] > gload_pos_max.get() ){
			gload_pos_max.set( (float)accelG[0] );
		}else if( accelG[0] < gload_neg_max.get() ){
			gload_neg_max.set(  (float)accelG[0] );
		}
		
		/* // TODO remove unecessary code for flgiht test
		// Check on new clients connecting
		if ( CAN && CAN->GotNewClient() ) { // todo use also for Wifi client?!
			while( client_sync_dataIdx < SetupCommon::numEntries() ) {
				if ( SetupCommon::syncEntry(client_sync_dataIdx++) ) {
					break; // Hit entry to actually sync and send data
				}
			}
			if ( client_sync_dataIdx >= SetupCommon::numEntries() ) {
				// Synch complete
				client_sync_dataIdx = 0;
				CAN->ResetNewClient();
			}
		}
		 */ // TODO remove unecessary code for flgiht test
		lazyNvsCommit();
		XCVTemp = bmpVario.bmpTemp;
		if( gflags.haveMPU && HAS_MPU_TEMP_CONTROL ){
			// ESP_LOGI(FNAME,"MPU temp control; T=%.2f", MPU.getTemperature() );
			MPU.temp_control( count,XCVTemp);
		}
				
		if ( SENstream ) {
			// see definition of $S1, $S2, $S3 in IMU section
			if ( !(count % 50) ) { 
				// send $S1, $S2, $S3 stream
				SEN50DataReady = true;
				SENDataReady = false;
				
			} else {
				// send $S1 and $S3 only every 100ms
				SENDataReady = true;
				SEN50DataReady = false;
			}
		}

		ProcessTimeSensors = (esp_timer_get_time()/1000.0) - ProcessTimeSensors;
		if ( ProcessTimeSensors > 30 && TAS.Get() < 15.0 ) {
			ESP_LOGI(FNAME,"readSensors: %i / 100", (int16_t)(ProcessTimeSensors) );
		}		
		esp_task_wdt_reset();
		if( uxTaskGetStackHighWaterMark( bpid ) < 512 && TAS.Get() < 15.0)
			ESP_LOGW(FNAME,"Warning sensor task stack low: %d bytes", uxTaskGetStackHighWaterMark( bpid ) );
		vTaskDelayUntil(&xLastWakeTime, 100/portTICK_PERIOD_MS);
	}
}

static int ttick = 0;
static float temp_prev = -3000;

void readTemp(void *pvParameters){
	
	temperatureLP.LPinit( 4.0, 1.0 ); // Init LP filter with 4 second period and 1 second update rate

	while (1) {
		TickType_t xLastWakeTime = xTaskGetTickCount();
		float t=15.0;
		battery = Battery.get();
		// ESP_LOGI(FNAME,"Battery=%f V", battery );
		if( !SetupCommon::isClient() ) {  // client Vario will get Temperature info from main Vario
			t = ds18b20.getTemp();
			if( t ==  DEVICE_DISCONNECTED_C ) {
				if( gflags.validTemperature == true ) {
					//ESP_LOGI(FNAME,"Temperatur Sensor disconnected or out of realistic range , please plug Temperature Sensor or check sensor");
					gflags.validTemperature = false;
				}
			}
			else
			{
				if( gflags.validTemperature == false ) {
					//ESP_LOGI(FNAME,"Temperatur Sensor connected, temperature valid");
					gflags.validTemperature = true;
				}
				// ESP_LOGI(FNAME,"temperature=%2.1f", temperature );
				OATemp.ABupdate( 1.0, t );
				temperature =  OATemp.ABfilt();
				if( temperature > 65.0 )
					temperature = 20 - ALT.ABfilt() * .0065;  // if temperature error, switch to standard ISA + 5
				temperatureLP.LPupdate( temperature );
				if( abs(temperatureLP.LowPass1() - temp_prev) > 0.1 ){
					OAT.set( std::round(temperatureLP.LowPass1()*10)/10 );
					//ESP_LOGI(FNAME,"NEW temperature=%2.1f, prev T=%2.1f", temperatureLP.LowPass1(), temp_prev );
					temp_prev = temperatureLP.LowPass1();
				}
			}
			//ESP_LOGV(FNAME,"temperature=%f", temperature );
			Flarm::tick();
			if( compass )
				compass->tick();
		}else{
			if( (OAT.get() > -45.0) && (OAT.get() < 65.0) )
				gflags.validTemperature = true;
		}
		theWind.tick();
		CircleWind::tick();
		Flarm::progress();
//		readTempTime = (esp_timer_get_time()/1000.0) - readTempTime;
//		ESP_LOGI(FNAME,"readTemp: %0.1f  / %0.1f", readTempTime, 1000.0 );
		vTaskDelayUntil(&xLastWakeTime, 1000/portTICK_PERIOD_MS);
		esp_task_wdt_reset();
		if( (ttick++ % 5) == 0) {
			//ESP_LOGI(FNAME,"Free Heap: %d bytes", heap_caps_get_free_size(MALLOC_CAP_8BIT) );
			if( uxTaskGetStackHighWaterMark( tpid ) < 256 )
				ESP_LOGW(FNAME,"Warning temperature task stack low: %d bytes", uxTaskGetStackHighWaterMark( tpid ) );
			if( heap_caps_get_free_size(MALLOC_CAP_8BIT) < 20000 )
				ESP_LOGW(FNAME,"Warning heap_caps_get_free_size getting low: %d", heap_caps_get_free_size(MALLOC_CAP_8BIT));
		}
	}
}

static esp_err_t _coredump_to_server_begin_cb(void * priv)
{
	ets_printf("================= CORE DUMP START =================\r\n");
	return ESP_OK;
}

static esp_err_t _coredump_to_server_end_cb(void * priv)
{
	ets_printf("================= CORE DUMP END ===================\r\n");
	return ESP_OK;
}

static esp_err_t _coredump_to_server_write_cb(void * priv, char const * const str)
{
	ets_printf("%s\r\n", str);
	return ESP_OK;
}

void register_coredump() {
	coredump_to_server_config_t coredump_cfg = {
			.start = _coredump_to_server_begin_cb,
			.end = _coredump_to_server_end_cb,
			.write = _coredump_to_server_write_cb,
			.priv = NULL,
	};
	if( coredump_to_server(&coredump_cfg) != ESP_OK ){  // Dump to console and do not clear (will done after fetched from Webserver)
		//ESP_LOGI( FNAME, "+++ All green, no coredump found in FLASH +++");
	}
}


// Sensor board init method. Herein all functions that make the XCVario are launched and tested.
void system_startup(void *args){
	accelG[0] = 1;  // earth gravity default = 1 g
	accelG[1] = 0;
	accelG[2] = 0;
	gyroDPS.x = 0;
	gyroDPS.y = 0;
	gyroDPS.z = 0;
	cur_gyro_bias[0] = 0;
	cur_gyro_bias[1] = 0;
	cur_gyro_bias[2] = 0;

	bool selftestPassed=true;
	int line = 1;
	ESP_LOGI( FNAME, "Now setup I2C bus IO 21/22");
	i2c.begin(GPIO_NUM_21, GPIO_NUM_22, 100000 ); // TODO check optimum frequency. Reduce from 400khz to original 100khz just in case it helps solving vario stability.
	Router::begin();
	theWind.begin();

	MCP = new MCP3221();
	MCP->setBus( &i2c );
	gpio_set_drive_capability(GPIO_NUM_23, GPIO_DRIVE_CAP_1);

	esp_wifi_set_mode(WIFI_MODE_NULL);
	spiMutex = xSemaphoreCreateMutex();
	Menu = new SetupMenu();
	// esp_log_level_set("*", ESP_LOG_INFO);
	ESP_LOGI( FNAME, "Log level set globally to INFO %d; Max Prio: %d Wifi: %d",  ESP_LOG_INFO, configMAX_PRIORITIES, ESP_TASKD_EVENT_PRIO-5 );
	esp_chip_info_t chip_info;
	esp_chip_info(&chip_info);
	ESP_LOGI( FNAME,"This is ESP32 chip with %d CPU cores, WiFi%s%s, ",
			chip_info.cores,
			(chip_info.features & CHIP_FEATURE_BT) ? "/BT" : "",
					(chip_info.features & CHIP_FEATURE_BLE) ? "/BLE" : "");
	ESP_LOGI( FNAME,"Silicon revision %d, ", chip_info.revision);
	ESP_LOGI( FNAME,"%dMB %s flash\n", spi_flash_get_chip_size() / (1024 * 1024),
			(chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "embedded" : "external");
	ESP_LOGI(FNAME, "QNH.get() %.1f hPa", QNH.get() );
	NVS.begin();
	register_coredump();
	Polars::begin();

	the_can_mode = can_mode.get(); // initialize variable for CAN mode
	if( hardwareRevision.get() == HW_UNKNOWN ){  // per default we assume there is XCV-20
		ESP_LOGI( FNAME, "Hardware Revision unknown, set revision 2 (XCV-20)");
		hardwareRevision.set(XCVARIO_20);
	}

	if( display_orientation.get() ){
		ESP_LOGI( FNAME, "TopDown display mode flag set");
		topDown = true;
	}

	wireless = (e_wireless_type)(wireless_type.get()); // we cannot change this on the fly, so get that on boot
	AverageVario::begin();
	stall_alarm_off_kmh = stall_speed.get()/3;

	Battery.begin();  // for battery voltage
	xMutex=xSemaphoreCreateMutex();
	xSemaphoreTake(spiMutex,portMAX_DELAY );
	ccp = (int)(core_climb_period.get()*10);
	SPI.begin( SPI_SCLK, SPI_MISO, SPI_MOSI, CS_bme280BA );
	xSemaphoreGive(spiMutex);

	egl = new AdaptUGC();
	egl->begin();
	xSemaphoreTake(spiMutex,portMAX_DELAY );
	ESP_LOGI( FNAME, "setColor" );
	egl->setColor( 0, 255, 0 );
	ESP_LOGI( FNAME, "drawLine" );
	egl->drawLine( 20,20, 20,80 );
	ESP_LOGI( FNAME, "finish Draw" );
	xSemaphoreGive(spiMutex);

	MYUCG = egl; // new AdaptUGC( SPI_DC, CS_Display, RESET_Display );
	display = new IpsDisplay( MYUCG );
	Flarm::setDisplay( MYUCG );
	DM.begin( MYUCG );
	display->begin();
	display->bootDisplay();

	// int valid;
	String logged_tests;
	logged_tests += "\n\n\n";
	Version V;
	std::string ver( " Ver.: " );
	ver += V.version();
	char hw[24];
	sprintf( hw,", XCV-%d", hardwareRevision.get()+18);  // plus 18, e.g. 2 = XCVario-20
	std::string hwrev( hw );
	ver += hwrev;
	display->writeText(line++, ver.c_str() );
	sleep(1);
	bool doUpdate = software_update.get();
	if( Rotary.readSwitch() ){
		doUpdate = true;
		ESP_LOGI(FNAME,"Rotary pressed: Do Software Update");
	}
	if( doUpdate ) {
		if( hardwareRevision.get() == XCVARIO_20) { // only XCV-20 uses this GPIO for Rotary
			ESP_LOGI( FNAME,"Hardware Revision detected 2");
			Rotary.begin( GPIO_NUM_4, GPIO_NUM_2, GPIO_NUM_0);
		}
		else  {
			ESP_LOGI( FNAME,"Hardware Revision detected 3");
			Rotary.begin( GPIO_NUM_36, GPIO_NUM_39, GPIO_NUM_0);
			gpio_pullup_en( GPIO_NUM_34 );
			if( gflags.haveMPU && HAS_MPU_TEMP_CONTROL && !gflags.mpu_pwm_initalized  ){ // series 2023 does not have slope support on CAN bus but MPU temperature control
				MPU.pwm_init();
				gflags.mpu_pwm_initalized = true;
			//gpio_set_level(GPIO_NUM_34,0);
			}
		}
		ota = new OTA();
		ota->begin();
		ota->doSoftwareUpdate( display );
	}
	esp_err_t err=ESP_ERR_NOT_FOUND;
	MPU.setBus(i2c);  // set communication bus, for SPI -> pass 'hspi'
	MPU.setAddr(mpud::MPU_I2CADDRESS_AD0_LOW);  // set address or handle, for SPI -> pass 'mpu_spi_handle'
	err = MPU.reset();
	ESP_LOGI( FNAME,"MPU Probing returned %d MPU enable: %d ", err, attitude_indicator.get() );
	if( err == ESP_OK ){
		if( hardwareRevision.get() < XCVARIO_21 ){
			ESP_LOGI( FNAME,"MPU avail, increase hardware revision to 3 (XCV-21)");
			hardwareRevision.set(XCVARIO_21);  // there is MPU6050 gyro and acceleration sensor, at least we got an XCV-21
		}
		gflags.haveMPU = true;
		// TODO just for flight test. If Magdwick Beta and Mahony Kp are set to zero for gyro drift analysis, diasble MPU temperature control.
		if ( Beta_Magdwick.get() != 0.0  ||  kp_Mahony.get() != 0.0 ) {
			mpu_target_temp = mpu_temperature.get();
		} else {
			mpu_target_temp = -1;
		}
		ESP_LOGI( FNAME,"MPU initialize");
		MPU.initialize();  // this will initialize the chip and set default configurations
		MPU.setSampleRate(400);  // in (Hz)
		MPU.setAccelFullScale(mpud::ACCEL_FS_8G);
		MPU.setGyroFullScale( GYRO_FS );
		MPU.setDigitalLowPassFilter(mpud::DLPF_42HZ);  // smoother data
		
		// clear gyro and accel MPU offsets, just in case
		mpud::raw_axes_t zeroBias;
		zeroBias.x = 0.0;
		zeroBias.y = 0.0;
		zeroBias.z = 0.0;
		MPU.setGyroOffset(zeroBias);
		MPU.setAccelOffset(zeroBias);
	
		mpud::raw_axes_t accelRaw;
		delay( 50 );
		
		// TODO set data for Flight Test gliders only. To be removed later in final code using XCVario setup
		polar_wingload.set( WINGLOAD );
		polar_speed1.set( SPEED1 );
		polar_sink1.set( SINK1 );
		polar_speed2.set( SPEED2 );
		polar_sink2.set( SINK2 );
		polar_speed3.set( SPEED3 );
		polar_sink3.set( SINK3 );
		polar_max_ballast.set( MAXBALLAST );
		polar_wingarea.set( SURFACE );
		empty_weight.set( WEIGHT );

		// check GRAVITY and accels offset/gain 
		GRAVITY = gravity.get();
		if(abs(GRAVITY-9.807) > 0.5 ) GRAVITY = 9.807;
		currentAccelBias = accl_bias.get();
		currentAccelGain = accl_gain.get();	
		// Check value just in case FLASH is not correct to reset to neutral values (OK range is +- 2 m/s² for bias and +-20% on gain)
		if ( abs(currentAccelBias.x)>2.0 || abs(currentAccelBias.y)>2.0 || abs(currentAccelBias.z)>2.0 || 
			abs(currentAccelGain.x-1.0)>0.2 || abs(currentAccelGain.y-1.0)>0.2 || abs(currentAccelGain.z-1.0)>0.2 ){
				currentAccelBias.x = 0.0;
				currentAccelBias.y = 0.0;
				currentAccelBias.z = 0.0;
				currentAccelGain.x = 1.0;
				currentAccelGain.y = 1.0;
				currentAccelGain.z = 1.0;
		}
				// TODO just for flight test. If Magdwick Beta and Mahony Kp are set to zero for gyro drift analysis, diasble MPU temperature control.
		if ( Beta_Magdwick.get() != 0.0  ||  kp_Mahony.get() != 0.0 ) {
			// get last known ground gyro biases
			GroundGyroBias = gyro_bias.get();
			// Check value just in case FLASH is not correct to reset to neutral values (OK range is +-0.2 rad/s)
			if ( abs(GroundGyroBias.x)>0.2 || abs(GroundGyroBias.y)>0.2 || abs(GroundGyroBias.z)>0.2 ) {
					GroundGyroBias.x = 0.0;
					GroundGyroBias.y = 0.0;
					GroundGyroBias.z = 0.0;
			}
			NewGroundGyroBias = GroundGyroBias;
		} else {
			GroundGyroBias.x = 0.0;
			GroundGyroBias.y = 0.0;
			GroundGyroBias.z = 0.0;
			NewGroundGyroBias = GroundGyroBias;
			gyro_bias.set(NewGroundGyroBias);		
		}
		// get installation parameters tilt, sway, distCG
		DistCGVario = distCG.get();
		// Check value just in case FLASH is not correct to reset to neutral values (OK range is dist from CG to XCV between 0 an 3 meters and sway and tilt +-0.4 rad)
		if ( DistCGVario < 0.0 || DistCGVario > 3.0 ) DistCGVario = 0.0;
		Sway = sway.get();
		Tilt = tilt.get();
		if ( abs(Sway) > 0.4 || abs(Tilt) > 0.4 ) {
			Sway = 0.0;
			Tilt = 0.0;
		}
		// compute trigonometry
		S_S = sin(Sway);
		C_S = cos(Sway);
		S_T = sin(Tilt);
		C_T = cos(Tilt);
		STmultSS = S_T * S_S;
		STmultCS = S_T * C_S;
		SSmultCT = S_S * C_T;
		CTmultCS = C_T * C_S;
		
		// create mutex for BT synchronization
		BTMutex = xSemaphoreCreateMutex();	
		// create mutex for data synchronization between processIMU and readSensors
		dataMutex = xSemaphoreCreateMutex();
		// create mutex for I2C
		I2CMutex = xSemaphoreCreateMutex();
	
		char ahrs[50];
		float accel = 0;
		for( auto i=0; i<11; i++ ){
			esp_err_t err = MPU.acceleration(&accelRaw);  // fetch raw data from the registers
			if( err != ESP_OK )
				ESP_LOGE(FNAME, "AHRS acceleration I2C read error");
			accelG = mpud::accelGravity(accelRaw, mpud::ACCEL_FS_8G);  // raw data to gravity
			ESP_LOGI( FNAME,"MPU %.2f", accelG[0] );
			delay( 5 );
			if( i>0 )
				accel += sqrt(accelG[0]*accelG[0]+accelG[1]*accelG[1]+accelG[2]*accelG[2]);
		}
		sprintf( ahrs,"AHRS Sensor: OK (%.2f g)", accel/10 );
		display->writeText( line++, ahrs );
		logged_tests += "MPU6050 AHRS test: PASSED\n";
		IMU::init();
		IMU::read();
		// TODO not compatible with flight test code( FNAME,"MPU current offsets accl:%d/%d/%d gyro:%d/%d/%d ZERO:%d", ab.x, ab.y, ab.z, gb.x,gb.y,gb.z, gb.isZero() );
	}
	else{
		ESP_LOGI( FNAME,"MPU reset failed, check HW revision: %d",hardwareRevision.get() );
		if( hardwareRevision.get() >= XCVARIO_21 ) {
			ESP_LOGI( FNAME,"hardwareRevision detected = 3, XCVario-21+");
			display->writeText( line++, "AHRS Sensor: NOT FOUND");
			logged_tests += "MPU6050 AHRS test: NOT FOUND\n";
		}
	}
	char id[16] = { 0 };
	strcpy( id, custom_wireless_id.get().id );
	ESP_LOGI(FNAME,"Custom Wirelss-ID from Flash: %s len: %d", id, strlen(id) );
	if( strlen( id ) == 0 ){
		custom_wireless_id.set( SetupCommon::getDefaultID() ); // Default ID created from MAC address CRC
		ESP_LOGI(FNAME,"Empty ID: Initialize empty Wirelss-ID: %s", custom_wireless_id.get().id );
	}
	ESP_LOGI(FNAME,"Custom Wirelss-ID: %s", custom_wireless_id.get().id );

	String wireless_id;
	if( wireless == WL_BLUETOOTH ) {
		wireless_id="BT ID: ";
		btsender.begin();
	}
	else
		wireless_id="WLAN SID: ";
	wireless_id += SetupCommon::getID();
	display->writeText(line++, wireless_id.c_str() );
	Cipher::begin();
	if( Cipher::checkKeyAHRS() ){
		ESP_LOGI( FNAME, "AHRS key valid=%d", gflags.ahrsKeyValid );
	}else{
		ESP_LOGI( FNAME, "AHRS key invalid=%d, disable AHRS Sensor", gflags.ahrsKeyValid );
		if( attitude_indicator.get() )
			attitude_indicator.set(0);
	}

	ESP_LOGI(FNAME,"Airspeed sensor init..  type configured: %d", airspeed_sensor_type.get() );
	int offset;
	bool found = false;
	if( hardwareRevision.get() >= XCVARIO_21 ){ // autodetect new type of sensors
		ESP_LOGI(FNAME," HW revision 3, check configured airspeed sensor");
		bool valid_config=true;
		switch( airspeed_sensor_type.get() ){
		case PS_TE4525:
			asSensor = new MS4525DO();
			ESP_LOGI(FNAME,"MS4525DO configured");
			break;
		case PS_ABPMRR:
			asSensor = new ABPMRR();
			ESP_LOGI(FNAME,"ABPMRR configured");
			break;
		case PS_MP3V5004:
			asSensor = new MP5004DP();
			ESP_LOGI(FNAME,"PS_MP3V5004 configured");
			break;
		default:
			valid_config = false;
			ESP_LOGI(FNAME,"No valid config found");
			break;
		}
		if( valid_config ){
			ESP_LOGI(FNAME,"There is valid config for airspeed sensor: check this one..");
			asSensor->setBus( &i2c );
			if( asSensor->selfTest( offset ) ){
				ESP_LOGI(FNAME,"Selftest for configured sensor OKAY");
				found = true;
			}
			else
				delete asSensor;
		}
		if( !found ){   // behaves same as above, so we can't detect this, needs to be setup in factory
			ESP_LOGI(FNAME,"Configured sensor not found");
			asSensor = new MS4525DO();
			asSensor->setBus( &i2c );
			ESP_LOGI(FNAME,"Try MS4525");
			if( asSensor->selfTest( offset ) ){
				airspeed_sensor_type.set( PS_ABPMRR );
				found = true;
			}
			else
				delete asSensor;
		}
		if( !found ){
			ESP_LOGI(FNAME,"MS4525 sensor not found");
			asSensor = new ABPMRR();
			asSensor->setBus( &i2c );
			ESP_LOGI(FNAME,"Try ABPMRR");
			if( asSensor->selfTest( offset ) ){
				airspeed_sensor_type.set( PS_ABPMRR );
				found = true;
			}
			else
				delete asSensor;
		}
		if( !found ){
			ESP_LOGI(FNAME,"ABPMRR sensor not found");
			ESP_LOGI(FNAME,"Try MP5004DP");
			asSensor = new MP5004DP();
			if( asSensor->selfTest( offset ) ){
				ESP_LOGI(FNAME,"MP5004DP selfTest OK");
				airspeed_sensor_type.set( PS_MP3V5004 );
				found = true;
			}
			else
				delete asSensor;
		}
	}
	else {
		ESP_LOGI(FNAME,"HW revision 2");
		ESP_LOGI(FNAME,"Aispeed sensor set MP3V5004" );
		if( airspeed_sensor_type.get() != PS_MP3V5004 )
			airspeed_sensor_type.set( PS_MP3V5004 );
		asSensor = new MP5004DP();
		if( asSensor->selfTest( offset ) ){
			ESP_LOGI(FNAME,"MP5004DP selfTest OK");
			airspeed_sensor_type.set( PS_MP3V5004 );
			found = true;
		}
		else
			ESP_LOGI(FNAME,"MP5004DP selfTest FAILED");
	}
	if( found ){
		ESP_LOGI(FNAME,"AS Speed sensors self test PASSED, offset=%d", offset);
		asSensor->doOffset();
		bool offset_plausible = asSensor->offsetPlausible( offset );
		bool ok=false;
		float p=asSensor->readPascal(60, ok);
		if( ok )
			dynamicP = p;
		ias.set( Atmosphere::pascal2kmh( dynamicP ) );
		ESP_LOGI(FNAME,"Aispeed sensor current speed=%f", ias.get() );
		if( !offset_plausible && ( ias.get() < 50 ) ){
			ESP_LOGE(FNAME,"Error: air speed presure sensor offset out of bounds, act value=%d", offset );
			display->writeText( line++, "AS Sensor: NEED ZERO" );
			logged_tests += "AS Sensor offset test: FAILED\n";
			selftestPassed = false;
		}
		else {
			ESP_LOGI(FNAME,"air speed offset test PASSED, readout value in bounds=%d", offset );
			char s[40];
			if( ias.get() > 50 ) {
				sprintf(s, "AS Sensor: %d km/h", (int)(ias.get()+0.5) );
				display->writeText( line++, s );
			}
			else
				display->writeText( line++, "AS Sensor: OK" );
			logged_tests += "AS Sensor offset test: PASSED\n";
		}
	}
	else{
		ESP_LOGE(FNAME,"Error with air speed pressure sensor, no working sensor found!");
		display->writeText( line++, "AS Sensor: NOT FOUND");
		logged_tests += "AS Sensor: NOT FOUND\n";
		selftestPassed = false;
		asSensor = 0;
	}
	
	ESP_LOGI(FNAME,"Now start T sensor test");
	// Temp Sensor test
	if( !SetupCommon::isClient()  ) {
		ESP_LOGI(FNAME,"Now start T sensor test");
		if ( ds18b20.begin() ) {
			// OAT alpha beta filter parameters
			#define NOAT 6 // Outside Temp AB filter coeff
			#define OATdt 1.0 // average OAT dt		
			#define TempOutliers 20 // 20° maximum variation sample to sample 
			OATemp.ABinit( NOAT, OATdt, TempOutliers );
			temperature = ds18b20.getTemp();
			if( temperature == DEVICE_DISCONNECTED_C ) {
				ESP_LOGE(FNAME,"Error: Self test Temperatur Sensor failed; returned T=%2.2f", temperature );
				display->writeText( line++, "Temp Sensor: NOT FOUND");
				gflags.validTemperature = false;
				logged_tests += "External Temperature Sensor: NOT FOUND\n";
			} else {
				OATemp.ABupdate( 0.1, temperature );
				// read OAT sensor multiple times until temperature is within range and stable
				for ( int nbsample = 0; nbsample < 20 && !OATemp.Stable(); nbsample++ ) {
					temperature = ds18b20.getTemp();
					// if temperature out of range, re-init the filter
					if ( temperature < -45.0 || temperature > 65.0 ) OATemp.ABinit( NOAT, OATdt, TempOutliers ); else OATemp.ABupdate( 0.1, temperature );
					delay( 100 );
				}
				if ( OATemp.Stable() ) {
					ESP_LOGI(FNAME,"Self test Temperature Sensor PASSED; returned T=%2.2f", temperature );
					display->writeText( line++, "Temp Sensor: OK");
					gflags.validTemperature = true;
					logged_tests += "External Temperature Sensor:PASSED\n";
					OAT.set( OATemp.ABfilt() ); 
				} else {
					ESP_LOGI(FNAME,"Self test Temperatur Sensor FAILED; not stable returned T=%2.2f", temperature );
					display->writeText( line++, "Temp Sensor: FAILED use 15°C");
					gflags.validTemperature = true;
					logged_tests += "External Temperature Sensor:UNSTABLE use 15°C\n";
					OAT.set( 15.0 );
				}
			}
		} else {
			OAT.set( 15.0 );
			ESP_LOGI(FNAME,"Temp sensor failed,  OAT set to 15°");
			display->writeText( line++, "OAT sensor failed 15° used");
			gflags.validTemperature = true;
			logged_tests += "External Temperature Sensor: NOT FOUND\n";			
		}
		ESP_LOGI(FNAME,"End T sensor test");
	}
	
	ESP_LOGI(FNAME,"Absolute pressure sensors init, detect type of sensor type..");

	float ba_t, ba_p, te_t, te_p;
	SPL06_007 *splBA = new SPL06_007( SPL06_007_BARO );
	SPL06_007 *splTE = new SPL06_007( SPL06_007_TE );
	splBA->setBus( &i2c );
	splTE->setBus( &i2c );
	bool baok =  splBA->begin();
	bool teok =  splTE->begin();
	if( baok || teok ){
		ESP_LOGI(FNAME,"SPL06_007 type detected");
		i2c.begin(GPIO_NUM_21, GPIO_NUM_22, 100000 );  // higher speed, we have 10K pullups on that board
		baroSensor = splBA;
		teSensor = splTE;
	}
	else{
		delete splBA;
		ESP_LOGI(FNAME,"No SPL06_007 chip detected, now check BMP280");
		BME280_ESP32_SPI *bmpBA = new BME280_ESP32_SPI();
		BME280_ESP32_SPI *bmpTE= new BME280_ESP32_SPI();
		bmpBA->setSPIBus(SPI_SCLK, SPI_MOSI, SPI_MISO, CS_bme280BA, FREQ_BMP_SPI);
		bmpTE->setSPIBus(SPI_SCLK, SPI_MOSI, SPI_MISO, CS_bme280TE, FREQ_BMP_SPI);
		bmpTE->begin();
		bmpBA->begin();
		baroSensor = bmpBA;
		teSensor = bmpTE;
		gpio_set_pull_mode(CS_bme280BA, GPIO_PULLUP_ONLY );
		gpio_set_pull_mode(CS_bme280TE, GPIO_PULLUP_ONLY );

	}
	bool tetest=true;
	bool batest=true;
	delay(200);

	if( !baroSensor->selfTest( ba_t, ba_p)  ) {
		ESP_LOGE(FNAME,"HW Error: Self test Barometric Pressure Sensor failed!");
		display->writeText( line++, "Baro Sensor: NOT FOUND");
		selftestPassed = false;
		batest=false;
		logged_tests += "Baro Sensor Test: NOT FOUND\n";
	}
	else {
		ESP_LOGI(FNAME,"Baro Sensor test OK, T=%f P=%f", ba_t, ba_p);
		display->writeText( line++, "Baro Sensor: OK");
		logged_tests += "Baro Sensor Test: PASSED\n";
	}
	if( !teSensor->selfTest(te_t, te_p) ) {
		ESP_LOGE(FNAME,"HW Error: Self test TE Pressure Sensor failed!");
		display->writeText( line++, "TE Sensor: NOT FOUND");
		selftestPassed = false;
		tetest=false;
		logged_tests += "TE Sensor Test: NOT FOUND\n";
	}
	else {
		ESP_LOGI(FNAME,"TE Sensor test OK,   T=%f P=%f", te_t, te_p);
		display->writeText( line++, "TE Sensor: OK");
		logged_tests += "TE Sensor Test: PASSED\n";
	}
	if( tetest && batest ) {
		ESP_LOGI(FNAME,"Both absolute pressure sensor TESTs SUCCEEDED, now test deltas");
		if( (abs(ba_t - te_t) >4.0)  && ( ias.get() < 50 ) ) {   // each sensor has deviations, and new PCB has more heat sources
			selftestPassed = false;
			ESP_LOGE(FNAME,"Severe T delta > 4 °C between Baro and TE sensor: °C %f", abs(ba_t - te_t) );
			display->writeText( line++, "TE/Baro Temp: Unequal");
			logged_tests += "TE/Baro Sensor T diff. <4°C: FAILED\n";
		}
		else{
			ESP_LOGI(FNAME,"Abs p sensors temp. delta test PASSED, delta: %f °C",  abs(ba_t - te_t));
			// display->writeText( line++, "TE/Baro Temp: OK");
			logged_tests += "TE/Baro Sensor T diff. <2°C: PASSED\n";
		}
		float delta = 2.5; // in factory we test at normal temperature, so temperature change is ignored.
		if( abs(factory_volt_adjust.get() - 0.00815) < 0.00001 )
			delta += 1.8; // plus 1.5 Pa per Kelvin, for 60K T range = 90 Pa or 0.9 hPa per Sensor, for both there is 2.5 plus 1.8 hPa to consider
		if( (abs(ba_p - te_p) >delta)  && ( ias.get() < 50 ) ) {
			selftestPassed = false;
			ESP_LOGI(FNAME,"Abs p sensors deviation delta > 2.5 hPa between Baro and TE sensor: %f", abs(ba_p - te_p) );
			display->writeText( line++, "TE/Baro P: Unequal");
			logged_tests += "TE/Baro Sensor P diff. <2hPa: FAILED\n";
		}
		else
			ESP_LOGI(FNAME,"Abs p sensor deta test PASSED, delta: %f hPa", abs(ba_p - te_p) );
		// display->writeText( line++, "TE/Baro P: OK");
		logged_tests += "TE/Baro Sensor P diff. <2hPa: PASSED\n";

	}
	else
		ESP_LOGI(FNAME,"Absolute pressure sensor TESTs failed");

	bmpVario.begin( teSensor, baroSensor, &Speed2Fly );
	bmpVario.setup();
	esp_task_wdt_reset();
	ESP_LOGI(FNAME,"Audio begin");
	Audio::begin( DAC_CHANNEL_1 );
	ESP_LOGI(FNAME,"Poti and Audio test");
	if( !Audio::selfTest() ) {
		ESP_LOGE(FNAME,"Error: Digital potentiomenter selftest failed");
		display->writeText( line++, "Digital Poti: Failure");
		selftestPassed = false;
		logged_tests += "Digital Audio Poti test: FAILED\n";
	}
	else{
		ESP_LOGI(FNAME,"Digital potentiometer test PASSED");
		logged_tests += "Digital Audio Poti test: PASSED\n";
		display->writeText( line++, "Digital Poti: OK");
	}

	// 2021 series 3, or 2022 model with new digital poti CAT5171 also features CAN bus
	String resultCAN;
	if( Audio::haveCAT5171() ) // todo && CAN configured
	{
		CAN = new CANbus();
		if( CAN->selfTest(false) ){  // series 2023 has fixed slope control, prio slope bit for AHRS temperature control
			resultCAN = "OK";
			ESP_LOGE(FNAME,"CAN Bus selftest (no RS): OK");
			logged_tests += "CAN Interface: OK\n";
			if( hardwareRevision.get() != XCVARIO_23 ){
				ESP_LOGI(FNAME,"CAN Bus selftest without RS control OK: set hardwareRevision 5 (XCV-23)");
				hardwareRevision.set(XCVARIO_23);  // XCV-23, including AHRS temperature control
			}
		}
		else{
			if( CAN->selfTest(true) ){  // if slope bit is to be handled, there is no temperature control
				resultCAN = "OK";
				ESP_LOGE(FNAME,"CAN Bus selftest RS: OK");
				logged_tests += "CAN Interface: OK\n";
				if( hardwareRevision.get() != XCVARIO_22 ){
					hardwareRevision.set(XCVARIO_22);  // XCV-22, CAN but no AHRS temperature control
				}
			}
			else{
				resultCAN = "FAIL";
				logged_tests += "CAN Bus selftest: FAILED\n";
				ESP_LOGE(FNAME,"Error: CAN Interface failed");
			}
		}
	}

	float bat = Battery.get(true);
	if( bat < 1 || bat > 28.0 ){
		ESP_LOGE(FNAME,"Error: Battery voltage metering out of bounds, act value=%f", bat );
		if( resultCAN.length() )
			display->writeText( line++, "Bat Meter/CAN: ");
		else
			display->writeText( line++, "Bat Meter/CAN: Fail/" + resultCAN );
		logged_tests += "Battery Voltage Sensor: FAILED\n";
		selftestPassed = false;
	}
	else{
		ESP_LOGI(FNAME,"Battery voltage metering test PASSED, act value=%f", bat );
		if( resultCAN.length() )
			display->writeText( line++, "Bat Meter/CAN: OK/"+ resultCAN );
		else
			display->writeText( line++, "Bat Meter: OK");
		logged_tests += "Battery Voltage Sensor: PASSED\n";
	}

	Serial::begin();
	// Factory test for serial interface plus cable
	String result("Serial ");
	if( Serial::selfTest( 1 ) )
		result += "S1 OK";
	else
		result += "S1 FAIL";
	if( (hardwareRevision.get() >= XCVARIO_21) && serial2_speed.get() ){
		if( Serial::selfTest( 2 ) )
			result += ",S2 OK";
		else
			result += ",S2 FAIL";
	}
	if( abs(factory_volt_adjust.get() - 0.00815) < 0.00001 ){
		display->writeText( line++, result.c_str() );
	}
	Serial::taskStart();

	if( wireless == WL_BLUETOOTH ) {
		if( btsender.selfTest() ){
			display->writeText( line++, "Bluetooth: OK");
			logged_tests += "Bluetooth test: PASSED\n";
		}
		else{
			display->writeText( line++, "Bluetooth: FAILED");
			logged_tests += "Bluetooth test: FAILED\n";
		}
	}else if ( wireless == WL_WLAN_MASTER || wireless == WL_WLAN_STANDALONE ){
		WifiApp::wifi_init_softap();
	}
	// 2021 series 3, or 2022 model with new digital poti CAT5171 also features CAN bus
	if(  can_speed.get() != CAN_SPEED_OFF && (resultCAN == "OK") && CAN )
	{
		ESP_LOGI(FNAME, "Now start CAN Bus Interface");
		CAN->begin();  // start CAN tasks and driver
	}

	if( compass_enable.get() == CS_CAN ){
		ESP_LOGI( FNAME, "Magnetic sensor type CAN");
		compass = new Compass( 0 );  // I2C addr 0 -> instantiate without I2C bus and local sensor
	}
	else if( compass_enable.get() == CS_I2C ){
		ESP_LOGI( FNAME, "Magnetic sensor type I2C");
		compass = new Compass( 0x0D, ODR_50Hz, RANGE_2GAUSS, OSR_512, &i2c_0 );
	}
	// magnetic sensor / compass selftest
	if( compass ) {
		compass->begin();
		ESP_LOGI( FNAME, "Magnetic sensor enabled: initialize");
		err = compass->selfTest();
		if( err == ESP_OK )		{
			// Activate working of magnetic sensor
			ESP_LOGI( FNAME, "Magnetic sensor selftest: OKAY");
			display->writeText( line++, "Compass: OK");
			logged_tests += "Compass test: OK\n";
		}
		else{
			ESP_LOGI( FNAME, "Magnetic sensor selftest: FAILED");
			display->writeText( line++, "Compass: FAILED");
			logged_tests += "Compass test: FAILED\n";
			selftestPassed = false;
		}
		compass->start();  // start task
	}

	Speed2Fly.begin();
	Version myVersion;
	ESP_LOGI(FNAME,"Program Version %s", myVersion.version() );
	ESP_LOGI(FNAME,"%s", logged_tests.c_str());
	if( !selftestPassed )
	{
		ESP_LOGI(FNAME,"\n\n\nSelftest failed, see above LOG for Problems\n\n\n");
		display->writeText( line++, "Selftest FAILED");
		if( !Rotary.readSwitch() )
			sleep(4);
	}
	else{
		ESP_LOGI(FNAME,"\n\n\n*****  Selftest PASSED  ********\n\n\n");
		display->writeText( line++, "Selftest PASSED");
		if( !Rotary.readSwitch() )
			sleep(2);
	}
	if( Rotary.readSwitch() )
	{
		LeakTest::start( baroSensor, teSensor, asSensor );
	}
	Menu->begin( display, baroSensor, &Battery );

	if ( wireless == WL_WLAN_CLIENT || the_can_mode == CAN_MODE_CLIENT ){
		ESP_LOGI(FNAME,"Client Mode");
	}
	else if( ias.get() < 50.0 ){
		ESP_LOGI(FNAME,"Master Mode: QNH Autosetup, IAS=%3f (<50 km/h)", ias.get() );
		// QNH autosetup
		float ae = elevation.get();
		float qnh_best = QNH.get();
		bool ok;
		baroP = baroSensor->readPressure(ok);
		if( ae > 0 ) {
			float step=10.0; // 80 m
			float min=1000.0;
			for( float qnh = 870; qnh< 1085; qnh+=step ) {
				float alt = 0;
				if( Flarm::validExtAlt() && alt_select.get() == AS_EXTERNAL )
					alt = alt_external + (qnh  - 1013.25) * 8.2296;  // correct altitude according to ISA model = 27ft / hPa
				else
					alt = baroSensor->readAltitude( qnh, ok);
				float diff = alt - ae;
				// ESP_LOGI(FNAME,"Alt diff=%4.2f  abs=%4.2f", diff, abs(diff) );
				if( abs( diff ) < 100 )
					step=1.0;  // 8m
				if( abs( diff ) < 10 )
					step=0.05;  // 0.4 m
				if( abs( diff ) < abs(min) ) {
					min = diff;
					qnh_best = qnh;
					// ESP_LOGI(FNAME,"New min=%4.2f", min);
				}
				if( diff > 1.0 ) // we are ready, values get already positive
					break;
				delay(50);
			}
			ESP_LOGI(FNAME,"Auto QNH=%4.2f\n", qnh_best);
			QNH.set( qnh_best );
		}
		display->clear();
		if( NEED_VOLTAGE_ADJUST ){
			ESP_LOGI(FNAME,"Do Factory Voltmeter adj");
			SetupMenuValFloat::showMenu( 0.0, SetupMenuValFloat::meter_adj_menu );
		}else{
			SetupMenuValFloat *qnh_menu = SetupMenu::createQNHMenu();
			SetupMenuValFloat::showMenu( qnh_best, qnh_menu );
		}
	}
	else
	{
		gflags.inSetup = false;
		display->clear();
	}

	if ( flap_enable.get() ) {
		Flap::init(MYUCG);
	}
	if( hardwareRevision.get() == XCVARIO_20 ){
		Rotary.begin( GPIO_NUM_4, GPIO_NUM_2, GPIO_NUM_0);  // XCV-20 uses GPIO_2 for Rotary
	}
	else {
		Rotary.begin( GPIO_NUM_36, GPIO_NUM_39, GPIO_NUM_0);
		gpio_pullup_en( GPIO_NUM_34 );
		if( gflags.haveMPU && HAS_MPU_TEMP_CONTROL && !gflags.mpu_pwm_initalized  ){ // series 2023 does not have slope support on CAN bus but MPU temperature control
			MPU.pwm_init();
			gflags.mpu_pwm_initalized = true;
			///gpio_set_level(GPIO_NUM_34,0);

		}

	}
	delay( 100 );



	if ( SetupCommon::isClient() ){
		if( wireless == WL_WLAN_CLIENT ){
			display->clear();

			int line=1;
			display->writeText( line++, "Wait for WiFi Master" );
			char mxcv[30] = "";
			if( master_xcvario.get() != 0 ){
				sprintf( mxcv+strlen(mxcv), "XCVario-%d", (int) master_xcvario.get() );
				display->writeText( line++, mxcv );
			}
			line++;
			std::string ssid = WifiClient::scan( master_xcvario.get() );
			if( ssid.length() ){
				display->writeText( line++, "Master XCVario found" );
				char id[30];
				sprintf( id, "Wifi ID: %s", ssid.c_str() );
				display->writeText( line++, id );
				display->writeText( line++, "Now start, sync" );
				WifiClient::start();
				delay( 5000 );
				gflags.inSetup = false;
				display->clear();
			}
			else{
				display->writeText( 3, "Abort Wifi Scan" );
			}
		}
		else if( the_can_mode == CAN_MODE_CLIENT ){
			display->clear();
			display->writeText( 1, "Wait for CAN Master" );
			while( 1 ) {
				if( CAN && CAN->connectedXCV() ){
					display->writeText( 3, "Master XCVario found" );
					display->writeText( 4, "Now start, sync" );
					delay( 5000 );
					gflags.inSetup = false;
					display->clear();
					break;
				}
				delay( 100 );
				if( Rotary.readSwitch() ){
					display->writeText( 3, "Abort CAN bus wait" );
					break;
				}
			}
		}
	}
	if( screen_centeraid.get() ){
		centeraid = new CenterAid( MYUCG );
	}
	
	xTaskCreatePinnedToCore(&processIMU, "processIMU", 5120, NULL, 15, &mpid, 0);
	
	if( SetupCommon::isClient() ){
		xTaskCreatePinnedToCore(&clientLoop, "clientLoop", 4096, NULL, 11, &bpid, 0);
		xTaskCreatePinnedToCore(&audioTask, "audioTask", 4096, NULL, 11, &apid, 0);
	}
	else {
		xTaskCreatePinnedToCore(&readSensors, "readSensors", 6144, NULL, 14, &bpid, 0);

	}
	xTaskCreatePinnedToCore(&readTemp, "readTemp", 3000, NULL, 5, &tpid, 0);       // increase stack by 500 byte
	xTaskCreatePinnedToCore(&drawDisplay, "drawDisplay", 6144, NULL, 7, &dpid, 0); // increase stack by 1K

	Audio::startAudio();
}

extern "C" void  app_main(void)
{
	// Init timer infrastructure
	esp_timer_init();

	Audio::boot();
	ESP_LOGI(FNAME,"app_main" );
	ESP_LOGI(FNAME,"Now init all Setup elements");
	bool setupPresent;
	SetupCommon::initSetup( setupPresent );
	Cipher::begin();
	if( !setupPresent ){
		if( Cipher::init() )
			attitude_indicator.set(1);
	}
	else
		ESP_LOGI(FNAME,"Setup already present");
	esp_log_level_set("*", ESP_LOG_INFO);

	system_startup( 0 );
	vTaskDelete( NULL );
}
