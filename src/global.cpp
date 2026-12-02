/*
 * CRRCsim - the Charles River Radio Control Club Flight Simulator Project
 *
 * Copyright (C) 2006 - 2009 Jan Reucker (original author)
 * Copyright (C) 2006 Todd Templeton
 * Copyright (C) 2007, 2008, 2010 Jens Wilhelm Wulf
 * Copyright (C) 2008 Olivier Bordes
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2
 * as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330,
 * Boston, MA 02111-1307, USA.
 *
 */
  

/** \file global.cpp
 *
 *  Initialization of the global variables.
 */
 
#include <limits>
#include "global.h"
#include <stdlib.h>

int               Global::training_mode = 0;
int               Global::nVerbosity = 0;
int               Global::HUDCompass = 0;
int               Global::windVectors = 0;
int               Global::modelView = 0;
int               Global::testmode = 0;
int               Global::wind_mode = 2;
int               Global::slowMotion = 0;
float             Global::dt;
float             Global::slowTimeScale = 2.0;
std::string       Global::verboseString;
SimStateHandler*  Global::Simulation = NULL;
Scenery*          Global::scenery = NULL;
CGUIMain*         Global::gui = NULL;
CRRCAudioServer*  Global::soundserver = NULL;
T_GameHandler*    Global::gameHandler = NULL;
TSimInputs        Global::inputs;
T_TX_Interface*   Global::TXInterface; 
TInputDev*        Global::inputDev;
Aircraft*         Global::aircraft;
FlightRecorder*   Global::recorder;
Robots*           Global::robots;

// VARIATIONS1: Entry and wind direction offsets (defaults = no variation)
double            Global::entryHeadingOffset = 0.0;
double            Global::entryRollOffset = 0.0;
double            Global::entryPitchOffset = 0.0;
double            Global::entrySpeedFactor = 1.0;
double            Global::windDirectionOffset = 0.0;
double            Global::gustLengthScale = 1.0;       // 043 t4
double            Global::thermalStrengthScale = 1.0;  // 043 t4
int               Global::thermalCountMaxTarget = 0;   // 043 t4
double            Global::thermalCountRamp = 1.0;      // 043 t4

// Entry position offsets (defaults = no offset)
double            Global::entryNorthOffset = 0.0;
double            Global::entryEastOffset = 0.0;
double            Global::entryAltOffset = 0.0;

// 034 US4 — craft variation carriers (defaults = no variation; additive
// deltas at 0.0 and the thrust multiplier at 1.0 leave the FDM nominal).
double            Global::craftCGDelta = 0.0;
double            Global::craftDragDelta = 0.0;
double            Global::craftTrimDelta = 0.0;
double            Global::craftThrustScale = 1.0;
double            Global::craftPitchEffDelta = 0.0;
double            Global::craftRollEffDelta = 0.0;

// 037 actuator dynamics (operator decision: in-FDM, substep dt). Defaults =
// nominal centers (see craft_variation.h kCraft*Center): a no-craft run runs
// the nominal lag model rather than a bypassed pass-through.
double            Global::servoSlew = 24.0;   // /s (autoc [-1,1] command units, v2 center ~24.2)
double            Global::thrustTau = 0.150;  // s
bool              Global::servoModelEnabled = false;  // 037 servo v2 switch (WorkerInit)
double            Global::servoPwmPhase = 0.0;        // s, per-scenario PWM latch phase

// 043 US5 -- pitch damping + IMU imperfection carriers. Defaults = nominal so a
// no-craft / sigma=0 run is a bit-identical no-op.
double            Global::craftCmQ = std::numeric_limits<double>::quiet_NaN(); // 043 t6: UNSET until inputdev_autoc sets it per scenario; the FDM then keeps the model xml's Cm_q (was a hard-coded -4.2 that silently overrode the xml in every non-autoc run, e.g. the step test)
double            Global::craftClP = std::numeric_limits<double>::quiet_NaN(); // 044 FR-006: UNSET until inputdev_autoc sets it per scenario; the FDM then keeps the model xml's Cl_p/Cl_da pair
double            Global::craftImuMisalignRoll = 0.0;
double            Global::craftImuMisalignPitch = 0.0;
double            Global::craftImuMisalignYaw = 0.0;
double            Global::craftGyroScaleX = 1.0;
double            Global::craftGyroScaleY = 1.0;
double            Global::craftGyroScaleZ = 1.0;
double            Global::craftAccelScaleX = 1.0;
double            Global::craftAccelScaleY = 1.0;
double            Global::craftAccelScaleZ = 1.0;
double            Global::craftAccelBiasX = 0.0;
double            Global::craftAccelBiasY = 0.0;
double            Global::craftAccelBiasZ = 0.0;

// 045 simNoise parity upgrade — gyro bias (rad/s) & compass yaw offset (rad).
double            Global::craftGyroBiasRadSX = 0.0;
double            Global::craftGyroBiasRadSY = 0.0;
double            Global::craftGyroBiasRadSZ = 0.0;
double            Global::craftCompassYawRad = 0.0;

autoc::control::CachedImuTransform Global::cachedImu{};

void Global::rebuildCachedImu()
{
  autoc::control::ImuImperfections imp;
  imp.misalignRollDeg  = craftImuMisalignRoll;
  imp.misalignPitchDeg = craftImuMisalignPitch;
  imp.misalignYawDeg   = craftImuMisalignYaw;
  imp.gyroScaleX       = craftGyroScaleX;
  imp.gyroScaleY       = craftGyroScaleY;
  imp.gyroScaleZ       = craftGyroScaleZ;
  imp.gyroBiasRadS[0]  = craftGyroBiasRadSX;
  imp.gyroBiasRadS[1]  = craftGyroBiasRadSY;
  imp.gyroBiasRadS[2]  = craftGyroBiasRadSZ;
  imp.accelScaleX      = craftAccelScaleX;
  imp.accelScaleY      = craftAccelScaleY;
  imp.accelScaleZ      = craftAccelScaleZ;
  imp.accelBiasX       = craftAccelBiasX;
  imp.accelBiasY       = craftAccelBiasY;
  imp.accelBiasZ       = craftAccelBiasZ;
  cachedImu.build(imp, craftCompassYawRad);
}
