/*
 * CRRCsim - the Charles River Radio Control Club Flight Simulator Project
 *
 * Copyright (C) 2006-2009 Jan Reucker (original author)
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
  

/** \file global.h
 *
 *  Global variables used in CRRCsim.
 */

#ifndef GLOBAL_H
#define GLOBAL_H

#include <string>
#include "mod_fdm/fdm_inputs.h"
#include "mod_inputdev/inputdev.h"
#include "mouse_kbd.h"

// needed to make LOG() work without add. headers
#include "mod_main/EventDispatcher.h"
#include "autoc/control/inav_fw_rate.h"

// There's no need to pull in the full headers here.
// Just declare the classes and leave the responsibility
// to the files that really need the single variables.
class SimStateHandler;
class CGUIMain;
class CRRCAirplane;
class CRRCAudioServer;
class ModFDMInterface;
class Scenery;
class T_GameHandler;
class T_TX_Interface;
class TInputDev;
class Aircraft;
class FlightRecorder;
class Robots;

class Global
{
  public:
    static int              training_mode;  ///< Draw thermals in the sky?
    static int              nVerbosity;     ///< How much info in the HUD?
    static int              HUDCompass;     ///< Draw azimuth/elevation in the HUD?
    static int              windVectors;    ///< Draw wind vectors in the sky?
    static int              modelView;      ///< Draw model-view window?
    static int              testmode;       ///< Test mode?
    static int              wind_mode;      ///< Wind estimation mode
    static int              slowMotion;     ///< Active slow-motion mode?
    static float            dt;             ///< time interval of integration of EOMs
    static float            slowTimeScale;  ///< Slow-motion time scale
    static std::string      verboseString;  ///< Informational line of text
    static SimStateHandler* Simulation;     ///< The simulation's main state machine.
    static Scenery*         scenery;        ///< The scenery.
    static CGUIMain*        gui;            ///< The GUI.
    static CRRCAudioServer* soundserver;    ///< The sound server.
    static T_GameHandler*   gameHandler;    ///< The active game mode.
    static TSimInputs       inputs;         ///< Control input values.
    static T_TX_Interface*  TXInterface; 
    static TInputDev*       inputDev;
    static Aircraft*        aircraft;       ///< A complete Aircraft (model & FDM).
    static FlightRecorder*  recorder;
    static Robots*          robots;

    // VARIATIONS1: Entry and wind direction offsets from ScenarioMetadata
    // Set by inputdev_autoc when scenario changes, applied by init code
    static double entryHeadingOffset;    ///< radians, offset from config heading
    static double entryRollOffset;       ///< radians, initial roll attitude
    static double entryPitchOffset;      ///< radians, offset from config pitch
    static double entrySpeedFactor;      ///< multiplier on config velocity
    static double windDirectionOffset;   ///< radians, offset from config wind dir
    // 043 t4 (T087a/T087b/T088) -- per-scenario wind-envelope realizations, set by
    // inputdev_autoc BEFORE Simulation->reset(). Defaults = no change.
    static double gustLengthScale;       ///< x Dryden L_u/L_v/L_w (windfield.cpp calculate_gust)
    static double thermalStrengthScale;  ///< x arena-thermal strength_mean/sigma at spawn
    static int    thermalCountMaxTarget; ///< 0 = keep XML count_max; else ramp XML->target
    static double thermalCountRamp;      ///< variationScale used for the count ramp [0..1]

    // Entry position offsets (see specs/005-entry-fitness-ramp, 045 F-05).
    // Converted from ScenarioMetadata NED meters to CRRCSim NED feet by inputdev_autoc.
    static double entryNorthOffset;      ///< feet, NED North position offset (+North -> +posX)
    static double entryEastOffset;       ///< feet, NED East position offset (+East -> +posY)
    static double entryAltOffset;        ///< feet, NED Down altitude offset (+Down -> -Altitude)

    // 034 US4 — craft variation parameters from ScenarioMetadata.craft*
    // (AFTER worker-side applyVariationScale ramping). Set by inputdev_autoc
    // at the per-scenario reset hook, consumed in fdm_larcsim init/engine.
    // CG/trim/drag/pitch-eff/roll-eff are additive deltas (0.0 = nominal);
    // craftThrustScale is a multiplier (1.0 = nominal).
    static double craftCGDelta;          ///< dimensionless CG arm offset (CRRCSim XML units, e.g. hb1_streamer nominal ≈ 0.28)
    static double craftDragDelta;        ///< fraction, CD_prof multiplier delta
    static double craftTrimDelta;        ///< radians, Cm_0 trim offset
    static double craftThrustScale;      ///< multiplier on engine maxThrust
    static double craftPitchEffDelta;    ///< fraction, pitch-authority multiplier delta
    static double craftRollEffDelta;     ///< fraction, roll-authority multiplier delta

    // 037 actuator dynamics (operator decision: in-FDM, substep dt).
    // Absolute physical parameters for the in-FDM actuator filter (servo slew
    // on aileron/elevator, first-order thrust lag). Set per-scenario by
    // inputdev_autoc AFTER worker-side applyVariationScale ramping; consumed
    // each FDM substep in fdm_larcsim. Defaults = nominal centers so a
    // no-craft run still runs the nominal model. (servo first-order tau
    // removed 2026-06-12 — v2 PWM-latch+slew has no lag term.)
    static double servoSlew;             ///< /s, servo slew-rate limit in autoc [-1,1] command units (full span = 2.0 units; v2 center ≈24.2 from the DSM-44 transit — see autoc craft_variation.h)
    static double thrustTau;             ///< s, thrust first-order lag time constant (center 0.150)

    // 037 servo v2 (operator 2026-06-11, post-t6/t7 A/B): datasheet-shaped
    // servo = 50 Hz PWM command LATCH (per-scenario phase = the 0-20 ms
    // dead-time) + pure slew toward the latched target. Gated by
    // servoModelEnabled (WorkerInit.servoModelEnabled <- ServoModelEnabled
    // ini knob) so A/B run pairs differ by ini only.
    static bool servoModelEnabled;       ///< master switch for the in-FDM servo block
    static double servoPwmPhase;         ///< s, per-scenario PWM latch phase, [0, 0.020)

    // 043 US5 -- pitch-damping (absolute Cm_q; consumed in fdm_larcsim
    // initAirplaneState) + IMU imperfection axes (misalignment / scale / bias;
    // consumed in the NN observation path). Set per-scenario by inputdev_autoc.
    // Defaults = nominal (Cm_q = -4.2 = hb1_streamer XML nominal; misalign 0,
    // scale 1, bias 0) so a no-craft / sigma=0 run is a bit-identical no-op.
    static double craftCmQ;              ///< pitch-damping coefficient (absolute; NaN = unset → model xml)
    static double craftClP;              ///< 044 roll-damping coefficient (absolute; NaN = unset → model xml)
    static double craftImuMisalignRoll;  ///< deg, IMU mount roll error
    static double craftImuMisalignPitch; ///< deg, IMU mount pitch error
    static double craftImuMisalignYaw;   ///< deg, IMU mount yaw error
    static double craftGyroScaleX;       ///< per-axis gyro scale (1.0 = nominal)
    static double craftGyroScaleY;
    static double craftGyroScaleZ;
    static double craftAccelScaleX;      ///< per-axis accel scale (1.0 = nominal)
    static double craftAccelScaleY;
    static double craftAccelScaleZ;
    static double craftAccelBiasX;       ///< g, per-axis accel bias
    static double craftAccelBiasY;
    static double craftAccelBiasZ;

    // 045 simNoise parity upgrade — per-scenario gyro bias (rad/s) and
    // compass/yaw world-Z heading offset (rad), drawn from ClassSubSeeds::simNoise.
    static double craftGyroBiasRadSX;    ///< rad/s, constant zero-rate gyro bias X
    static double craftGyroBiasRadSY;    ///< rad/s, constant zero-rate gyro bias Y
    static double craftGyroBiasRadSZ;    ///< rad/s, constant zero-rate gyro bias Z
    static double craftCompassYawRad;    ///< rad, world-Z (NED Down) yaw offset on qObs only

    // 045 perf #5 — precomputed per-scenario IMU rotation matrix + quaternions.
    // Rebuilt once per scenario reset via rebuildCachedImu().
    static autoc::control::CachedImuTransform cachedImu;
    static void rebuildCachedImu();
};


/** This macro logs a line of text to the console */
#define LOG(_x)     do{                                               \
                        LogMessageEvent msg(_x);                      \
                        EventDispatcher::getInstance()->raise(&msg);  \
                      }while(0)

#endif //GLOBAL_H
