// -*- mode: c; mode: fold -*-
/*
 * CRRCsim - the Charles River Radio Control Club Flight Simulator Project
 *   Copyright (C) 2005, 2006, 2008, 2009 - Jens Wilhelm Wulf (original author)
 *   Copyright (C) 2006 - 2009 - Jan Reucker
 *   Copyright (C) 2006 - Todd Templeton
 *
 * This file is partially based on work by
 *   Jan Kansky
 *   Bruce Jackson
 * The respective methods have a header containing more details, see below.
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
#include <cmath>
#include "fdm_larcsim.h"

#include <math.h>
#include <algorithm>        // 037 std::min for the in-FDM actuator lag blend
#include "../../global.h"   // 034 US4 — Global::craft* per-scenario carriers
#include "autoc/control/inav_fw_rate.h"  // 045 F-08 — stepFirstOrderLag
#include "autoc/eval/craft_variation.h"  // 044 FR-006 — craftRollCoefficients (Cl_p / Cl_da)
#include <iostream>

#include "../../mod_misc/ls_constants.h"
#include "../ls_geodesy.h"
#include "../../mod_misc/SimpleXMLTransfer.h"
#include "../../mod_misc/lib_conversions.h"
#include "../../mod_misc/crrc_rand.h"
#include "../xmlmodelfile.h"
#include "../../mod_cntrl/controller.h"   // 043 US2 — model-local controllers
#include "../../global.h"
#include "../../SimStateHandler.h"

// 0, 1, 2
#define EOM_TEST 0

// 043 t6 (T111/T112a) -- sub-step latency hook from inputdev_autoc: applies the pending NN
// command at the sub-step whose start time passes its ready time. No-op outside autoc mode.
extern "C" void autoc_apply_pending_substep(double subStepTimeMsec, TSimInputs* inputs);
// 044 FR-008 -- FC sensor-filter hook: steps the per-scenario gyro/accel filters
// on each sub-step's integrated state. No-op outside autoc mode.
extern "C" void autoc_sensor_substep(double dtSec);

// Forward declaration of physics trace capture function from inputdev_autoc
extern "C" void capturePhysicsTrace(
    uint32_t step, double simTimeMsec, double dtSec,
    int32_t workerId, int32_t workerPid, int32_t evalCounter,
    const double* pos, const double* vel, const double* acc, const double* accPast,
    const double* quat, const double* quatDotPast,
    const double* omegaBody, const double* omegaDotBody,
    const double* rate, const double* ratePast,
    double alpha, double beta, double vRelWind,
    const double* velRelGround, const double* velRelAir,
    const double* vLocal, const double* vLocalDot,
    double cosAlpha, double sinAlpha, double cosBeta,
    double CL, double CD,
    double CL_left, double CL_cent, double CL_right, double CL_wing,
    double Cl, double Cm, double Cn, double QS,
    const double* forceBody, const double* momentBody,
    const double* wind, const double* localAirmass, const double* gustBody,
    double density, double gravity,
    double geocentricLat, double geocentricLon, double geocentricR,
    double pitchCommand, double rollCommand, double throttleCommand,
    double elevator, double aileron, double rudder, double throttle,
    uint16_t rngState16, uint32_t rngState32,
    int32_t pathIndex);

// Global counter for physics timesteps (for trace capture)
// Externally visible so inputdev_autoc can reset it at path start
extern "C" uint32_t gPhysicsStepCounter = 0;
static const uint32_t MAX_TRACE_STEPS = 35;  // Capture first 35 steps (~105ms) to get just past 100ms GP eval and identify RNG divergence point

// Worker identity globals (set by inputdev_autoc, accessed here for trace capture)
// These are externally visible so inputdev_autoc can set them
extern "C" {
  int32_t gTraceWorkerId = -1;
  int32_t gTraceWorkerPid = 0;
  int32_t gTraceEvalCounter = 0;
  int32_t gTracePathIndex = 0;
  bool gTraceIsEliteReeval = false;  // Only collect trace when true (saves CPU)
}

/**
 * *****************************************************************************
 */

void CRRC_AirplaneSim_Larcsim::initAirplaneState(double dRelVel,
                                                 double dPhi,
                                                 double dTheta,
                                                 double dPsi,
                                                 double X,
                                                 double Y,
                                                 double Z,
                                                 double R_X,
                                                 double R_Y,
                                                 double R_Z)
{
  float flVelocity = dRelVel * getTrimmedFlightVelocity();

  // 034 US4 — apply per-scenario craft variations from Global::craft*
  // carriers (set by inputdev_autoc per-scenario reset, already ramp-scaled
  // by the autoc-side applyVariationScale pipeline). Additive deltas on
  // CG/trim/drag/pitch-eff/roll-eff; multiplicative on thrust (handled in
  // engine()). All-zero deltas (default / σ=0) collapse to nominal_X
  // exactly, so a zero-σ run is bit-identical to a pre-034 LOAD-only run.
  CG_arm  = nominal_CG_arm  + static_cast<SCALAR>(Global::craftCGDelta);
  CD_prof = nominal_CD_prof * (static_cast<SCALAR>(1.0) + static_cast<SCALAR>(Global::craftDragDelta));
  Cm_0    = nominal_Cm_0    + static_cast<SCALAR>(Global::craftTrimDelta);
  Cm_de   = nominal_Cm_de   * (static_cast<SCALAR>(1.0) + static_cast<SCALAR>(Global::craftPitchEffDelta));
  CL_de   = nominal_CL_de   * (static_cast<SCALAR>(1.0) + static_cast<SCALAR>(Global::craftPitchEffDelta));
  // 044 FR-006 — roll damping is a craft class (absolute Cl_p) and aileron
  // authority scales with it, so the steady roll rate per aileron is the model's
  // for every draw; craftRollEffDelta applies on top. One helper owns the formula
  // (unit-tested in craft_variation_tests); NaN craftClP keeps the xml pair.
  {
    const autoc::eval::RollCoefficients rc = autoc::eval::craftRollCoefficients(
        Global::craftClP, Global::craftRollEffDelta,
        static_cast<double>(nominal_Cl_p), static_cast<double>(nominal_Cl_da));
    Cl_p  = static_cast<SCALAR>(rc.Cl_p);
    Cl_da = static_cast<SCALAR>(rc.Cl_da);
  }
  // 043 US5 (FR-052b) — craftCmQ is an ABSOLUTE pitch-damping coefficient (not
  // a delta), already center+clamped autoc-side to [-2.0, -0.2] (043 t6; was [-5.0, -3.6]). Default -1.0 ==
  // hb1_streamer.xml nominal Cm_q, so a σ=0 run overwrites Cm_q with the same
  // value it was loaded with — bit-identical no-op. This is the DYNAMIC
  // pitch-damping side; the static-margin side is craftCGDelta above.
  Cm_q    = std::isnan(Global::craftCmQ) ? nominal_Cm_q : static_cast<SCALAR>(Global::craftCmQ);   // 043 t6: xml value unless autoc set the carrier

  // 043 US2 — reset model-local controller state (integrators, filter states,
  // I-lock timers) at every scenario init. ⛔ Determinism: without this, a
  // worker's second scenario would start from the previous scenario's loop
  // state and the run would not be replayable.
  for (unsigned int n = 0; n < controllers.size(); n++)
    controllers[n]->Reset();

  // 037 actuator dynamics (operator decision: in-FDM, substep dt). Reset the
  // persistent actuator-filter state at scenario reset so a fresh scenario
  // starts from neutral surfaces and full commanded thrust, not the previous
  // flight's state. Servo surfaces + latches start neutral (0.0); the thrust
  // lag state starts at 1.0 (full applied scale) so the very first lag step
  // is a no-op until power->step produces a commanded thrust.
  //
  // 037 servo v2: the PWM timer starts at (frame - phase) so the FIRST latch
  // lands exactly `phase` seconds into the scenario (phase = per-scenario
  // craft draw, uniform [0, 20) ms — the engage episode's alignment within
  // the 50 Hz command frame), then every 20 ms after. Deterministic: phase
  // is scenario-static, dt arithmetic only.
  servoStateAileron    = static_cast<SCALAR>(0.0);
  servoStateElevator   = static_cast<SCALAR>(0.0);
  servoLatchedAileron  = static_cast<SCALAR>(0.0);
  servoLatchedElevator = static_cast<SCALAR>(0.0);
  servoPwmTimerSec     = static_cast<SCALAR>(0.020)
      - static_cast<SCALAR>(Global::servoPwmPhase);
  thrustThrottleState  = static_cast<SCALAR>(0.0);

  Phi       = dPhi;         // bank/roll angle  [rad]
  Theta     = dTheta;       // pitch attitude angle [rad]
  Psi       = dPsi;         // heading angle [rad]

  Alpha     = 0;            // angle of attack            [rad]
  Beta      = 0;            // sideslip angle             [rad]

  {
    // see ls_aux(): 'determine location in runway coordinates'
    double slr, dummy;
    ls_geod_to_geoc( 0, 0, &slr, &dummy);

    Latitude  = X/slr;
    Longitude = Y/slr;
    Altitude  = -1*Z;
  }

  {
    // horizontal velocity
    float flVHor = flVelocity * cos(dTheta);
    // horizontal velocity has to be upwind:
    v_V_local(0)  = cos(Psi)*flVHor;      // local x-velocity (north)   [ft/s]
    v_V_local(1)  = sin(Psi)*flVHor;      // local y-velocity (east)    [ft/s]
    
    v_V_local_rel_ground(1) = v_V_local(1);
  }
  v_V_local(2)         = flVelocity * sin(-dTheta);          // local z-velocity (down)     [ft/s]
  
  v_R_omega_body    = CRRCMath::Vector3(R_X, R_Y, R_Z); // body rate   [rad/s]  
  v_V_dot_local     = CRRCMath::Vector3::Zero(); // local acceleration   [ft/s^2]

  // 045 F-11: CD_stall is loaded from model XML (LoadFromXML, default 0.05 in
  // constructor); do NOT overwrite it with 0.05 on scenario reset so
  // hb1_streamer.xml's CD_stall="0.10" survives resets.

  ls_step_init();
  
  power->InitStates(v_V_wind_body * FT_TO_M);  
}


// Global for tracking sub-frame timing during multiloop iterations
extern "C" double gSubFrameTime = 0.0;

void CRRC_AirplaneSim_Larcsim::update(TSimInputs* inputs,
                                      double      dt,
                                      int         multiloop)
{
  CRRCMath::Vector3 v_V_local_airmass;
  CRRCMath::Vector3 v_V_gust_body, v_R_omega_gust_body;
  CRRCMath::Matrix33 m_V_local_airmass_grad;

  CRRCMath::Vector3 v_F_aero, v_F_engine, v_F_gear; // Force x/y/z
  CRRCMath::Vector3 v_M_aero, v_M_engine, v_M_gear; // l/m/n <-> roll/pitch/yaw

  int nAircraftOutsideWindfieldSim =
    env->CalculateWind(v_P_CG_Rwy(0),        v_P_CG_Rwy(1),        v_P_CG_Rwy(2),
                       v_V_local_airmass(0), v_V_local_airmass(1), v_V_local_airmass(2));

  /**
   * Using a length of about roughly one half of the aircraft's
   * span to calculate wind gradients. 0.1 foot had been used before,
   * which leads to very high or zero gradients.
   */
  double delta_space = 0.5*getWingspan();

  nAircraftOutsideWindfieldSim |=
    env->CalculateWindGrad(v_P_CG_Rwy(0), v_P_CG_Rwy(1), v_P_CG_Rwy(2), delta_space,
                           m_V_local_airmass_grad);

  if (nAircraftOutsideWindfieldSim)
  {
    env->AddLogMsg("Error: aircraft outside windfield simulation");
  }

  // Reset sub-frame time at start of each update() call
  gSubFrameTime = 0.0;

  // 043 t6 -- SimStateHandler::idle() advances the sim clock by the whole frame BEFORE
  // calling update(), so the clock already reads the END of this frame; the start of
  // sub-step n is therefore (now - frame) + n*dt. The NN staged its command (ready =
  // stage time + compute latency) at the previous frame's end == this frame's start.
  const double frameEndMsec   = static_cast<double>(Global::Simulation->getSimulationTimeSinceReset());
  const double frameStartMsec = frameEndMsec - 1000.0 * dt * multiloop;

  for (int n=0; n<multiloop; n++)
  {
    autoc_apply_pending_substep(frameStartMsec + 1000.0 * dt * n, inputs);
    logNewline();
    
#if FDM_LOG_POS != 0
    logVal(v_P_CG_Rwy(0));
    logVal(v_P_CG_Rwy(1));
    logVal(v_P_CG_Rwy(2));
    logVal(getPhi());    
    logVal(getTheta());
    logVal(getPsi());    
#endif
#if FDM_LOG_WIND_IN != 0
    logVal(v_V_local_airmass);
    logVal(m_V_atmo_rwy);
#endif
            
    ls_step(dt);

    // Increment sub-frame time tracker AFTER physics integration step completes
    // This ensures aero() captures the time corresponding to the integrated state
    gSubFrameTime += dt;

    // update wind turbulence linear & rotational velocities
    env->CalculateWindGust(dt, getAlt(), v_V_local_rel_airmass.norm(), getWingspan(),
                           v_V_local_airmass, LocalToBody,
                           v_V_gust_body, v_R_omega_gust_body);

    // Store gust vectors in member variables for physics trace access
    dbg_V_gust_body = v_V_gust_body;
    dbg_R_omega_gust_body = v_R_omega_gust_body;

    ls_aux(v_V_local_airmass, v_V_gust_body);

    env->ControllerCallback(dt, this, inputs, &myInputs);

    // 043 US2 — MODEL-LOCAL controllers (the INAV fw ACRO rate loop), after the
    // global ones and BEFORE the 037 servo model below, so servo lag lands
    // INSIDE the rate loop. Each controller gets a stable snapshot of the
    // current inputs and writes into myInputs, so a chain composes and no
    // controller has to be alias-safe.
    for (unsigned int n = 0; n < controllers.size(); n++)
    {
      TSimInputs ctrlIn;
      ctrlIn.CopyFrom(&myInputs);
      controllers[n]->Calc(dt, this, &ctrlIn, &myInputs);
    }

    // 037 servo model v2 (operator 2026-06-11, post-t6/t7 A/B — see
    // specs/037-20hz-control-loop/outcome.md + the DSM-44 datasheet check in
    // finding.md). The v1 lag-dominant filter (tau 20 ms + slew 3–9/s, shaded
    // slow vs the datasheet) capped tracking entirely; v1 history is in git
    // (removed here, was the #if 0 block from the t7 A/B). v2 is
    // datasheet-shaped, two components:
    //
    //   1. PWM command LATCH: the servo samples its command pulse once per
    //      50 Hz frame (20 ms). The latch fires when the per-substep timer
    //      crosses the frame boundary; the per-scenario phase
    //      (Global::servoPwmPhase, uniform [0,20) ms, craft-class draw) is
    //      the engage episode's arbitrary alignment within the frame — the
    //      operator's "0–20 ms PWM lag jitter". Between latches the target
    //      is FROZEN (true dead-time: delays, does not smooth).
    //   2. Pure SLEW toward the latched target, from the measured transit
    //      (~55 ms per 60° on a ~90° span ⇒ center ≈12.1 full-throw/s,
    //      per-scenario draw clamped 8–16). No first-order lag in v2 —
    //      a digital micro's small-signal settle is sub-frame; the latch
    //      supplies the delay, the slew supplies the transit.
    //
    // Gated on Global::servoModelEnabled (ServoModelEnabled ini knob via
    // WorkerInit) so A/B pairs (t8 off / t9 on) differ by ini only.
    // Deterministic: pure dt arithmetic + per-scenario state reset in
    // initAirplaneState; no PRNG here.
    //
    // UNITS (operator 2026-06-12, post-t8 audit): Global::servoSlew is in
    // AUTOC command units/s — the [-1, +1] NN/INAV span, full range = 2.0
    // units = the full mechanical span (DSM-44 90°). TSimInputs surfaces are
    // [-0.5, +0.5] = command/2, so the platform translation to a per-substep
    // surface-unit slew cap is 0.5 * servoSlew * dt. (The 2×-slow t6/t8 bug
    // was NOT this factor — it was the autoc-side center being derived in
    // spans/s, half the autoc-unit number; fixed in craft_variation.h,
    // center ≈24.2 units/s = 82.5 ms full-span transit. See finding.md
    // §t8-final.)
    if (Global::servoModelEnabled)
    {
      const SCALAR kCommandToSurface = static_cast<SCALAR>(0.5);  // autoc [-1,1] -> surface [-0.5,0.5]
      const SCALAR kPwmFrameSec = static_cast<SCALAR>(0.020);  // 50 Hz command frame
      const SCALAR slewCap = kCommandToSurface
          * static_cast<SCALAR>(Global::servoSlew) * static_cast<SCALAR>(dt);

      // PWM latch: timer was initialized to (frame - phase) at scenario
      // reset, so the FIRST latch lands `phase` seconds in; thereafter every
      // 20 ms. Until the first latch the servo holds neutral (the reset
      // state) — commands are coast-zero during the engage window anyway.
      servoPwmTimerSec += static_cast<SCALAR>(dt);
      while (servoPwmTimerSec >= kPwmFrameSec) {
        servoLatchedAileron  = myInputs.aileron;
        servoLatchedElevator = myInputs.elevator;
        servoPwmTimerSec -= kPwmFrameSec;
      }

      // Aileron channel: slew toward the LATCHED target.
      {
        SCALAR step = servoLatchedAileron - servoStateAileron;
        if (step >  slewCap) step =  slewCap;
        if (step < -slewCap) step = -slewCap;
        servoStateAileron += step;
        myInputs.aileron = servoStateAileron;
      }
      // Elevator channel: slew toward the LATCHED target.
      {
        SCALAR step = servoLatchedElevator - servoStateElevator;
        if (step >  slewCap) step =  slewCap;
        if (step < -slewCap) step = -slewCap;
        servoStateElevator += step;
        myInputs.elevator = servoStateElevator;
      }
    }

    aero(&myInputs, m_V_local_airmass_grad, v_R_omega_gust_body, v_F_aero, v_M_aero);

#if FDM_LOG_AERO_OUT != 0
    logVal(v_F_aero);
    logVal(v_M_aero);
#endif

    engine(dt, &myInputs, v_F_engine, v_M_engine);

    // Skip gear physics if disabled (e.g., for gliders/flying wings in flight)
    if (gearEnabled_) {
      gear(&myInputs, v_F_gear, v_M_gear);
    } else {
      v_F_gear = CRRCMath::Vector3::Zero();
      v_M_gear = CRRCMath::Vector3::Zero();
    }

    // Only a fraction of the total rolling torque is not cancelled
    // by the aero effect of the prop wash on fuselage, wing and tail
    v_M_engine(0) *= effectivePropellerTorqueFactor;

    // Sum forces and moments at reference point (center of gravity)
    ls_accel(v_F_aero + v_F_engine + v_F_gear, v_M_aero + v_M_engine + v_M_gear);

    // 044 FR-008 + 045 F-13c -- sample and filter the FC IMU AFTER ls_accel()
    // so v_V_dot_local (a_world) and q/omega share the exact same substep
    // timestamp (previously ran before ls_accel(), leaving a_world 5 ms stale).
    autoc_sensor_substep(dt);
  }
}


CRRC_AirplaneSim_Larcsim::CRRC_AirplaneSim_Larcsim(const char* filename, FDMEnviroment* myEnv, SimpleXMLTransfer* cfg) : EOM01("fdm_larcsim.dat", myEnv)
{
  // Previously there has been code to load an old-style .air-file. 
  // This has been removed as CRRCSim includes an automatic converter.
  SimpleXMLTransfer* fileinmemory = new SimpleXMLTransfer(filename);
  
  power = 0;
  CD_stall = 0.05;
  Cn_r2 = 0.0;
  LoadFromXML(fileinmemory, cfg->getInt("airplane.verbosity", 5));
  
  delete fileinmemory;
}


CRRC_AirplaneSim_Larcsim::CRRC_AirplaneSim_Larcsim(SimpleXMLTransfer* xml, FDMEnviroment* myEnv, SimpleXMLTransfer* cfg) : EOM01("fdm_larcsim.dat", myEnv)
{
  power = 0;
  CD_stall = 0.05;
  Cn_r2 = 0.0;
  LoadFromXML(xml, cfg->getInt("airplane.verbosity", 5));
}

void CRRC_AirplaneSim_Larcsim::LoadFromXML(SimpleXMLTransfer* xml, int nVerbosity)
{
  SimpleXMLTransfer* i;
  SimpleXMLTransfer* cfg = XMLModelFile::getConfig(xml);
  SimpleXMLTransfer* aero;
  
  // File format extension: an aero section inside of config takes
  // precedence over the general aero section.
  {
    int i = cfg->indexOfChild("aero");
    if (i >= 0)
      aero = cfg->getChildAt(i);
    else
      aero = xml->getChild("aero");
  }
  
  {
    double to_ft;
    
    switch (aero->getInt("units"))
    {
     case 0:
      to_ft = 1;
      break;
     case 1:
      to_ft = M_TO_FT;
      break;
     default:
      {
        throw std::runtime_error("Unknown units in aero");
      }
      break;
    }
    i = aero->getChild("ref");
    C_ref = i->getDouble("chord") * to_ft;
    B_ref = i->getDouble("span") * to_ft;
    S_ref = i->getDouble("area") * to_ft * to_ft;
    U_ref = i->getDouble("speed") * to_ft;
  }
    
  i = aero->getChild("misc");
  Alpha_0  = i->getDouble("Alpha_0");
  eta_loc  = i->getDouble("eta_loc");
  CG_arm   = i->getDouble("CG_arm");
  span_eff = i->getDouble("span_eff");
  
  i = aero->getChild("m");
  Cm_0  = i->getDouble("Cm_0");
  Cm_a  = i->getDouble("Cm_a");
  Cm_q  = i->getDouble("Cm_q");
  Cm_de = i->getDouble("Cm_de");
  
  i = aero->getChild("lift");
  CL_0    = i->getDouble("CL_0");
  CL_max  = i->getDouble("CL_max");
  CL_min  = i->getDouble("CL_min");
  CL_a    = i->getDouble("CL_a");
  CL_q    = i->getDouble("CL_q");
  CL_de   = i->getDouble("CL_de");
  CL_drop = i->getDouble("CL_drop");
  CL_CD0  = i->getDouble("CL_CD0");
  
  i = aero->getChild("drag");
  CD_prof  = i->getDouble("CD_prof");
  Uexp_CD  = i->getDouble("Uexp_CD");
  CD_stall = i->getDouble("CD_stall", 0.05);
  CD_CLsq  = i->getDouble("CD_CLsq");
  CD_AIsq  = i->getDouble("CD_AIsq");
  CD_ELsq  = i->getDouble("CD_ELsq");
  
  i = aero->getChild("Y");
  CY_b  = i->getDouble("CY_b");
  CY_p  = i->getDouble("CY_p");
  CY_r  = i->getDouble("CY_r");
  CY_dr = i->getDouble("CY_dr");
  CY_da = i->getDouble("CY_da");
  
  i = aero->getChild("l");
  Cl_b  = i->getDouble("Cl_b");
  Cl_p  = i->getDouble("Cl_p");
  Cl_r  = i->getDouble("Cl_r");
  Cl_dr = i->getDouble("Cl_dr");
  Cl_da = i->getDouble("Cl_da");
  
  i = aero->getChild("n");
  Cn_b  = i->getDouble("Cn_b");
  Cn_p  = i->getDouble("Cn_p");
  Cn_r  = i->getDouble("Cn_r");
  Cn_r2 = i->getDouble("Cn_r2", 0.0);
  Cn_dr = i->getDouble("Cn_dr");
  Cn_da = i->getDouble("Cn_da");

  // 034 US4 — cache the nominal aero/CG values so per-scenario craft
  // variation deltas (applied in initAirplaneState from Global::craft*)
  // can perturb consistently from a fixed reference. Setting them here
  // means a worker that ever runs WITHOUT craft variations (all Global
  // craft fields at default) sees identical aero behavior to a pre-034
  // build — initAirplaneState's `nominal_X + 0.0` / `nominal_X * 1.0`
  // simplify to `X = nominal_X`.
  nominal_Cm_0    = Cm_0;
  nominal_Cm_de   = Cm_de;
  nominal_Cm_q    = Cm_q;    // 043 t6
  nominal_CL_de   = CL_de;
  nominal_CD_prof = CD_prof;
  nominal_CG_arm  = CG_arm;
  nominal_Cl_da   = Cl_da;
  nominal_Cl_p    = Cl_p;    // 044 FR-006

  // 037 actuator dynamics (operator decision: in-FDM, substep dt). Initialize
  // the persistent actuator-filter state at LOAD so any pre-scenario trim call
  // (trimAirplaneState -> engine(0,...)) sees defined state; it is RE-reset to
  // these same values at every initAirplaneState (scenario reset).
  servoStateAileron   = static_cast<SCALAR>(0.0);
  servoStateElevator  = static_cast<SCALAR>(0.0);
  thrustThrottleState = static_cast<SCALAR>(0.0);

  flap_drag      = aero->getDouble("flap.drag", 0);
  flap_lift      = aero->getDouble("flap.lift", 0);
  flap_moment    = aero->getDouble("flap.moment", 0);
  flap_eff_ratio = aero->getDouble("flap.eff_ratio", 1.0);
  
  spoiler_drag   = aero->getDouble("spoiler.drag", 0);
  spoiler_lift   = aero->getDouble("spoiler.lift", 0);
  spoiler_moment = aero->getDouble("spoiler.moment", 0);
  
  retract_drag = aero->getDouble("retract.drag", 0);
  retract_lift = aero->getDouble("retract.lift", 0);
  
  effectivePropellerTorqueFactor = aero->getDouble("prop.torquefactor", 0.25);
  
  {
    double to_slug;
    double to_slug_ft_ft;
    
    i = cfg->getChild("mass_inertia");
    switch (i->getInt("units"))
    {
     case 0:    
      to_slug       = 1;
      to_slug_ft_ft = 1;
      break;
     case 1:
      to_slug       = KG_TO_SLUG;
      to_slug_ft_ft = KG_M_M_TO_SLUG_FT_FT;
      break;
     default:
      {
        throw std::runtime_error("Unknown units in mass_inertia");
      }
      break;
    }
    Mass  = i->getDouble("Mass") * to_slug;
    I_xx  = i->getDouble("I_xx") * to_slug_ft_ft;
    I_yy  = i->getDouble("I_yy") * to_slug_ft_ft;
    I_zz  = i->getDouble("I_zz") * to_slug_ft_ft;
    I_xz  = i->getDouble("I_xz") * to_slug_ft_ft;
  }
  
  wheels.init(xml, B_ref);

  // Check if gear physics should be enabled (default: true for backwards compatibility)
  // Set <wheels enabled="0"> in aircraft XML to disable for aircraft without landing gear
  {
    SimpleXMLTransfer* wheelsXml = xml->getChild("wheels");
    gearEnabled_ = (wheelsXml->getInt("enabled", 1) != 0);
    if (!gearEnabled_) {
      std::cout << "Gear physics disabled for this aircraft" << std::endl;
    }
  }

  // calculate velocity in trimmed flight,
  // approximately since Gravity & Density are yet unknown.
  // TrimmedFlightVelocity is used to initialise airplane state
  // and program crash if velocity is not reasonable
  // (e.g. trimmed CL <= 0)
{
    // crrc_aero says: Cm = Cm_0 + Cm_a*(Alpha-Alpha_0)
    // So Cm is zero at
    float alpha = ((Cm_a * Alpha_0) - Cm_0 ) / Cm_a;
    // crrc_aero says: CL  = CL_0 + CL_a*(Alpha - Alpha_0);
    float cl = CL_0 + CL_a * (alpha - Alpha_0);
    
    // sanity check, to avoid extreme (or negative) launch speed.
    // E.g. Cm_a data for biplane2.air is most likely wrong (should be < 0!)
    // so the equilibrium is achieved for a negative cl.
    if (cl < 0.1)
    {
      cl = 0.1;
      printf("airplane: Cm_a=%f   Alpha_0=%f  Cm_0=%f\n", Cm_a, Alpha_0, Cm_0);
      printf("airplane: CL_a=%f               CL_0=%f\n", CL_a,          CL_0);
      printf("airplane: alpha=%f  C_L=%f\n", alpha, cl);
    }
    
    // Gravity & Density yet not initialised: assume 0 height
    float Gravity = env->GetG(0.0);
    float Density = env->GetRho(0.0);
    
    // v = sqrt(m * g * 2 / (S * CL * rho))
    trimmedFlightVelocity = sqrt(Mass * Gravity * 2.0 / (S_ref * cl * Density));
  }
  
  // possibly there is no power description:
  if (power == 0)
  {
    if (cfg->indexOfChild("power") < 0)
    {
      power = new Power::Power();
    }
    else
    {
      power = new Power::Power(cfg, nVerbosity);
    }
  }
  else if (cfg->indexOfChild("power") >= 0)
    power->ReloadParams(cfg, nVerbosity);    

  // 043 US2 — MODEL-LOCAL controllers, from THIS airplane's <config><controllers>
  // (the fdm_mcopter01 pattern). Rebuilt from scratch so ReloadParams cannot
  // duplicate or leak the previous list.
  //
  // The node is OPTIONAL: every stock crrcsim model has none, and "no
  // controllers" is their correct, pre-043 behaviour (direct stick→surface) —
  // not a silent fallback default. But for a model that is SUPPOSED to have an
  // inner loop, a missing/malformed node would silently fly MANUAL, so the
  // outcome is logged either way and a parse failure is FATAL rather than
  // warn-and-continue (Constitution VII).
  for (unsigned int n = 0; n < controllers.size(); n++)
    delete controllers[n];
  controllers.clear();
  if (cfg->indexOfChild("controllers") >= 0)
  {
    Controller::LoadList(cfg->getChild("controllers"), controllers);
    if (controllers.empty())
    {
      // LoadList swallows an XMLException and can also silently skip an
      // unknown controller name; either way the node was present but produced
      // nothing, which would fly MANUAL without saying so.
      throw std::runtime_error(
        "fdm_larcsim: model has a <controllers> node but no controller was "
        "constructed — unknown controller name, or a missing/misspelled gain "
        "key (Controller::LoadList prints the XMLException above).");
    }
    std::cerr << "[FDM] model-local controllers loaded: " << controllers.size()
              << std::endl;
  }
  else
  {
    std::cerr << "[FDM] model-local controllers: none "
                 "(no <config><controllers> node) — direct stick→surface"
              << std::endl;
  }

  if (nVerbosity > 1)
  {
    std::cout << "--- Airplane description: ---------------------------------------\n";
    std::cout << "  Wingspan:                   " << (B_ref*FT_TO_M) << " m\n";
    std::cout << "  Mass:                       " << (Mass*SLUG_TO_KG) << " kg\n";
    std::cout << "  Velocity in trimmed flight: " << (trimmedFlightVelocity*FT_TO_M) << " m/s\n";
    std::cout << "-----------------------------------------------------------------\n";
  }
}

CRRC_AirplaneSim_Larcsim::~CRRC_AirplaneSim_Larcsim()
{
  delete power;
  // 043 US2 — model-local controllers are owned here.
  for (unsigned int n = 0; n < controllers.size(); n++)
    delete controllers[n];
  controllers.clear();
}

/** \brief Calculate influence of gear and hardpoints
 *
 *  This method calculates the forces and moments on
 *  the airplane's body caused by the gear or other
 *  hardpoints touching the ground.
 *
 *  \param inputs   Current control inputs
 */
void CRRC_AirplaneSim_Larcsim::gear(TSimInputs* inputs, CRRCMath::Vector3& v_F, CRRCMath::Vector3& v_M)
{
  wheels.update(inputs,
                env,
                LocalToBody,
                v_P_CG_Rwy,
                v_R_omega_body,
                v_V_local_rel_ground,
                getPsi());

  v_F = wheels.getForces();
  v_M = wheels.getMoments();
}


void CRRC_AirplaneSim_Larcsim::engine( SCALAR dt, TSimInputs* inputs, CRRCMath::Vector3& v_F, CRRCMath::Vector3& v_M)
{
  v_F = CRRCMath::Vector3::Zero();
  v_M = CRRCMath::Vector3::Zero();

  // 045 F-08 + perf #5: apply first-order throttle/thrust spool lag (tau = Global::thrustTau)
  // to the commanded throttle BEFORE power->step(), caching alpha = 1 - exp(-dt / tau)
  // across constant-dt/tau substeps (100% bitwise identical to stepFirstOrderLag).
  TSimInputs engineInputs;
  engineInputs.CopyFrom(inputs);
  engineInputs.pitch = 1;
  const double dtD = static_cast<double>(dt);
  const double tauD = Global::thrustTau;
  if (tauD <= 0.0) {
    thrustThrottleState = static_cast<SCALAR>(inputs->throttle);
  } else if (dtD > 0.0) {
    if (dtD != thrustLagCachedDt_ || tauD != thrustLagCachedTau_) {
      thrustLagCachedDt_ = dtD;
      thrustLagCachedTau_ = tauD;
      thrustLagCachedAlpha_ = 1.0 - std::exp(-dtD / tauD);
    }
    const double cur = static_cast<double>(thrustThrottleState);
    const double tgt = static_cast<double>(inputs->throttle);
    thrustThrottleState = static_cast<SCALAR>(cur + (tgt - cur) * thrustLagCachedAlpha_);
  }
  engineInputs.throttle = static_cast<float>(thrustThrottleState);
  power->step(dt, &engineInputs, v_V_wind_body*FT_TO_M, &v_F, &v_M);

  // 034 US4 -- scale propeller thrust and shaft counter-torque by the
  // per-scenario craftThrustScale factor (1.0 = nominal).
  const SCALAR thrustScale = static_cast<SCALAR>(Global::craftThrustScale);
  v_F *= thrustScale;
  v_M *= thrustScale;

  // Convert SI to that other buggy system.
  v_F *= N_TO_LBF;
  v_M *= NM_TO_LBFFT;
}


/**
 * This method is based on crrc_aero.c in the initial version of CRRCSim. 
 * It did not contain a copyright or author note and was committed to CVS 
 * by Jan Kansky.
 * 
 * Calculate forces and moments for the current time step.
 */
void CRRC_AirplaneSim_Larcsim::aero(TSimInputs* inputs,
                                    CRRCMath::Matrix33 m_V_atmo_rwy,
                                    CRRCMath::Vector3 v_R_omega_gust_body,
                                    CRRCMath::Vector3& v_F, CRRCMath::Vector3& v_M)
{
  SCALAR elevator, aileron, rudder, flap, spoiler, gear_ext;
  SCALAR flap_eff_factor;
  SCALAR Phat, Qhat, Rhat; // dimensionless rotation rates
  SCALAR CL_left, CL_cent, CL_right; // CL values across the span
  SCALAR dCL_left,dCL_cent,dCL_right; // stall-induced CL changes
  SCALAR dCD_left,dCD_cent,dCD_right; // stall-induced CD changes
  SCALAR dCl,dCn,dCl_stall,dCn_stall; // stall-induced roll,yaw moments
  SCALAR dCm_stall; // Stall induced pitching moment.
  SCALAR CL_flap_offset, CL_offset, CL_wing, CD_all, CD_scaled, Cl_w;
  SCALAR Cl_r_mod,Cn_p_mod;
  SCALAR CL,CD,Cl,Cm,Cn;
  SCALAR QS;

  CRRCMath::Vector3 C_xyz;

  CRRCMath::Vector3 v_R_omega_atmo;

  CRRCMath::Matrix33 m_V_body;

  SCALAR Cos_alpha, Sin_alpha, Cos_beta;

  Cos_alpha = cos(Alpha);
  Sin_alpha = sin(Alpha);
  Cos_beta  = cos(Beta);

  elevator = inputs->elevator;
  aileron  = inputs->aileron;
  rudder   = inputs->rudder;
  flap     = inputs->flap;
  spoiler  = inputs->spoiler;
  
  /* To simulate the non linearity of flap effectiveness for large flap
   * deflections (e.g. landing flap) a flap effectiveness ratio can be
   * defined, giving the ratio R of flap derivatives at full deflection
   * (i.e. flap = 0.5) vs at zero deflection. 
   * R=1 for standard constant effectiveness (linear behaviour).
   * The resulting flap effectiveness factor for the current deflection
   * is then computed as k = 1 - (1 - R)*flap
   */
  flap_eff_factor = 1. - (1. - flap_eff_ratio)*flap; 
   
  /* The retract input is 0.0 for fully extended gear, 1.0 for fully
   * retracted gear.
   */
  gear_ext = 1.0 - inputs->retract;

  /* transform wind velocity gradient from local to body frame */
  m_V_body = LocalToBody * (m_V_atmo_rwy * LocalToBody.transpose());
  
  /* set rotation rates of airmass motion includin wind turbulence effect */
  v_R_omega_atmo(0) =  m_V_body(2,1) + v_R_omega_gust_body(0);
  v_R_omega_atmo(1) = -m_V_body(2,0) + v_R_omega_gust_body(1);
  v_R_omega_atmo(2) =  m_V_body(1,0) + v_R_omega_gust_body(2);

  if (V_rel_wind != 0)
  {
    /* set net effective dimensionless rotation rates */
    // jww: the comment above is misleading. The unit of those values must be rad!
    Phat = (v_R_omega_body(0) - v_R_omega_atmo(0)) * B_ref / (2.0*V_rel_wind);
    Qhat = (v_R_omega_body(1) - v_R_omega_atmo(1)) * C_ref / (2.0*V_rel_wind);
    Rhat = (v_R_omega_body(2) - v_R_omega_atmo(2)) * B_ref / (2.0*V_rel_wind);
  }
  else
  {
    Phat=0;
    Qhat=0;
    Rhat=0;
  }

  /* compute local CL at three spanwise locations */
  CL_flap_offset = flap_lift*flap_eff_factor*flap;
  CL_offset = CL_flap_offset + spoiler_lift*spoiler + retract_lift*gear_ext;
  CL_left   = CL_0 + CL_a*(Alpha - Alpha_0 - Phat*eta_loc) + CL_offset;
  CL_cent   = CL_0 + CL_a*(Alpha - Alpha_0               ) + CL_offset;
  CL_right  = CL_0 + CL_a*(Alpha - Alpha_0 + Phat*eta_loc) + CL_offset;

  /* set CL-limit changes */
  dCL_left  = 0.;
  dCL_cent  = 0.;
  dCL_right = 0.;

  // careful treatment of both positive and negative stall.
  // The CL_max & CL_min values specified in input must be those of a clean
  // wing, i.e. for flap=spoiler=gear_ext=0.
  // The effect of flap is to add an offset to the lift, (i.e. change the 
  // zero-lift angle of attack) but the CL_max & CL_min are not offset by 
  // a similar amount: a crude approximation is that they are only offset
  // by half of the amount.  
  stalling=0;
  {
    SCALAR CL_max_flap = CL_max + 0.5*CL_flap_offset;
    SCALAR CL_min_flap = CL_min + 0.5*CL_flap_offset;
    
    if (CL_left  > CL_max_flap)
    {
      dCL_left  = CL_max_flap - CL_left - CL_drop;
      stalling=1;
    }
    if (CL_cent  > CL_max_flap)
    {
      dCL_cent  = CL_max_flap - CL_cent - CL_drop;
      stalling=1;
    }
    if (CL_right > CL_max_flap)
    {
      dCL_right = CL_max_flap - CL_right - CL_drop;
      stalling=1;
    }
    if (CL_left  < CL_min_flap)
    {
      dCL_left  = CL_min_flap - CL_left - CL_drop*CL_min/CL_max;
      stalling=1;
    }
    if (CL_cent  < CL_min_flap)
    {
      dCL_cent  = CL_min_flap - CL_cent - CL_drop*CL_min/CL_max;
      stalling=1;
    }
    if (CL_right < CL_min_flap)
    {
      dCL_right  = CL_min_flap - CL_right - CL_drop*CL_min/CL_max;
      stalling=1;
    }
  }
  
  /* set average wing CL */
  CL_wing = 0.5*(CL_cent + dCL_cent)
    + 0.25*(CL_left + dCL_left) + 0.25*(CL_right + dCL_right);

  /* total CL, with pitch rate and control contributions */
  CL = (CL_wing + CL_q*Qhat 
    + CL_de*elevator
    )*Cos_alpha;
  
  /* save flight CL for public access */
  flight_CL = CL;
  
  /* correct profile CD for CL dependence and controls dependence */
  // Note quadratic effect of flap deflection
  CD_all = CD_prof
    + CD_CLsq*(CL_wing-CL_CD0)*(CL_wing-CL_CD0)
    + CD_AIsq*aileron*aileron
    + CD_ELsq*elevator*elevator
    + flap_drag*flap_eff_factor*flap*flap
    + spoiler_drag*spoiler
    + retract_drag*gear_ext;
  
  /* scale profile CD with Reynolds number via simple power law */
  // 045 perf #7 + 047: fast-path Uexp_CD == 0.0, +0.5, and -0.5 (avoids pow() on every substep).
  if (V_rel_wind > 0.1)
  {
    if (Uexp_CD == 0.0)
      CD_scaled = CD_all;
    else if (Uexp_CD == 0.5)
      CD_scaled = CD_all * sqrt((double)V_rel_wind / (double)U_ref);
    else if (Uexp_CD == -0.5)
      CD_scaled = CD_all * sqrt((double)U_ref / (double)V_rel_wind);
    else
      CD_scaled = CD_all * pow(((double)V_rel_wind / (double)U_ref), Uexp_CD);
  }
  else
  {
    CD_scaled = CD_all;
  }

  /* Scale lateral cross-coupling derivatives with wing CL */
  Cl_r_mod = Cl_r*CL_wing/CL_0;
  Cn_p_mod = Cn_p*CL_wing/CL_0;

  /* stall-caused CD */
  // CD_stall is max delta CD due to a (deep) stall, assumed to be one
  // which causes a drop of 0.4 (e.g.) from linear CL curve.
  // The harder the stall (that is CL_drop) the quicker this drag level
  // is approached.
  // 045 perf #7: skip exp(0) when panel is not stalling (dCL == 0 -> dCD == 0).
  dCD_left  = (dCL_left  != 0.) ? CD_stall*(1.0 - exp(-4.0*fabs(dCL_left )/0.4)) : 0.;
  dCD_cent  = (dCL_cent  != 0.) ? CD_stall*(1.0 - exp(-4.0*fabs(dCL_cent )/0.4)) : 0.;
  dCD_right = (dCL_right != 0.) ? CD_stall*(1.0 - exp(-4.0*fabs(dCL_right)/0.4)) : 0.;

  /* asymetric stall will cause roll and yaw moments */
  dCl = -0.25*(dCL_right - dCL_left)*eta_loc;
  dCn =  0.25*(dCD_right - dCD_left)*eta_loc;

  /* stall-caused moments in body axes */
  dCl_stall = dCl*Cos_alpha - dCn*Sin_alpha;
  dCn_stall = dCl*Sin_alpha + dCn*Cos_alpha;

  /* stall-caused pitching moment in body axes */
  dCm_stall = (0.25*dCL_left + 0.5*dCL_cent + 0.25*dCL_right)*CG_arm;

  /* roll moment due to wing only */
  Cl_w = Cl_b*Beta  + Cl_p*Phat + Cl_r_mod*Rhat
    + dCl_stall  + Cl_da*aileron;

  /* total CD, with induced and stall contributions */
  // Roll moment is due to asymmetric lift contributions
  // adding to induced drag. Approximately |Cl_w| = 0.5*|dCL|
  const SCALAR cl_ind = fabs(CL) + fabs(2.0*Cl_w);
  CD = CD_scaled
    + (cl_ind * cl_ind)*S_ref/(B_ref*B_ref*M_PI*span_eff)
      + 0.25*dCD_left + 0.5*dCD_cent + 0.25*dCD_right;

  /* total forces in body axes */
  C_xyz(0) = -CD*Cos_alpha + CL*Sin_alpha*Cos_beta*Cos_beta;
  C_xyz(2) = -CD*Sin_alpha - CL*Cos_alpha*Cos_beta*Cos_beta;
  C_xyz(1) = CY_b*Beta  + CY_p*Phat + CY_r*Rhat + CY_dr*rudder;

  /* total moments in body axes */
  // Flap contribution to Cm zeroed if stalling, since major
  // effect is coming from lift variation rather than airfoil cm
  Cl = Cl_b*Beta + Cl_p*Phat + Cl_r_mod*Rhat
    + Cl_dr*rudder + Cl_da*aileron
    + dCl_stall;
  Cn = Cn_b*Beta + Cn_p_mod*Phat + Cn_r*Rhat
    + Cn_dr*rudder + Cn_da*aileron
    + dCn_stall;
  Cm = Cm_0 + Cm_a*(Alpha-Alpha_0) + Cm_q*Qhat 
    + Cm_de*elevator
    + dCm_stall
    + flap_moment*flap_eff_factor*flap*(1.0 - stalling)
    + spoiler_moment*spoiler;

  /* set dimensional forces and moments */
  QS = 0.5*Density*V_rel_wind*V_rel_wind * S_ref;

  v_F = C_xyz * QS;

  v_M(0) = Cl * QS * B_ref;
  v_M(1) = Cm * QS * C_ref;
  v_M(2) = Cn * QS * B_ref;
  if (Cn_r2 != 0.0)
  {
    // 047 FR-002: Singularity-free dimensional quadratic yaw damping:
    //   Cn_r2 * Rhat * |Rhat| * QS * B_ref
    //     = Cn_r2 * (0.125 * Density * S_ref * B_ref^3) * r_rel * |r_rel|
    // V_rel_wind^2 cancels identically so deep-stall flat spins stay bounded
    // and non-singular even as V_rel_wind -> 0.
    const SCALAR r_rel = v_R_omega_body(2) - v_R_omega_atmo(2);
    v_M(2) += Cn_r2 * (0.125 * Density * S_ref * B_ref * B_ref * B_ref) * r_rel * fabs(r_rel);
  }

  // Capture physics trace for first N steps (045 perf #8: gate pre-extraction on elite reeval)
  if (gTraceIsEliteReeval && gPhysicsStepCounter < MAX_TRACE_STEPS) {
    // Extract state from EOM01 base class
    CRRCMath::Vector3 pos = getPos();
    CRRCMath::Vector3 vel = getVel();
    CRRCMath::Vector3 acc = getAccel();
    CRRCMath::Vector3 accPast = getAccelPast();

    double quat[4] = {getQuatX(), getQuatY(), getQuatZ(), getQuatW()};
    double quatDotPast_arr[4];
    getQuatDotPast(quatDotPast_arr);

    CRRCMath::Vector3 omegaBody = getOmegaBody();
    CRRCMath::Vector3 omegaDotBody = getOmegaDot();
    CRRCMath::Vector3 pqr = getPQR();  // rate
    CRRCMath::Vector3 omegaDotPast = getOmegaDotPast();  // ratePast

    CRRCMath::Vector3 velRelGround = getVelRelGroundVec();
    CRRCMath::Vector3 velRelAir = getVelRelAirmassVec();
    CRRCMath::Vector3 vLocal = getVLocal();
    CRRCMath::Vector3 vLocalDot = getVLocalDot();

    // Wind and environment from passed parameters and EOM
    CRRCMath::Vector3 wind = getWindBody();
    CRRCMath::Vector3 localAirmass = getLastLocalAirmass();
    // Capture BOTH linear and rotational gust components (6 values total)
    double gustData[6] = {
      dbg_V_gust_body(0), dbg_V_gust_body(1), dbg_V_gust_body(2),
      dbg_R_omega_gust_body(0), dbg_R_omega_gust_body(1), dbg_R_omega_gust_body(2)
    };

    // Use actual simulation time since reset (not sub-frame time which resets each update())
    // This gives us the true simulation timestamp for each physics step
    double simTimeMsec = static_cast<double>(Global::Simulation->getSimulationTimeSinceReset());

    // Call capture function with all physics state
    capturePhysicsTrace(
        gPhysicsStepCounter,
        simTimeMsec,
        0.0,  // dt not available here, will be 0
        gTraceWorkerId,
        gTraceWorkerPid,
        gTraceEvalCounter,
        pos.data(), vel.data(), acc.data(), accPast.data(),
        quat, quatDotPast_arr,
        omegaBody.data(), omegaDotBody.data(),
        pqr.data(), omegaDotPast.data(),
        getAlpha(), getBeta(), getVRelWind(),
        velRelGround.data(), velRelAir.data(),
        vLocal.data(), vLocalDot.data(),
        Cos_alpha, Sin_alpha, Cos_beta,
        flight_CL, CD,
        CL_left, CL_cent, CL_right, CL_wing,
        Cl, Cm, Cn, QS,
        v_F.data(), v_M.data(),
        wind.data(), localAirmass.data(), gustData,
        getDensity(), getGravity(),
        getLatGeocentric(), getLonGeocentric(), getRadiusToVehicle(),
        static_cast<double>(inputs->elevator),  // 045 F-16: pitchCommand (was inputs->pitch)
        static_cast<double>(inputs->aileron),   // 045 F-16: rollCommand (was inputs->elevator)
        static_cast<double>(inputs->throttle),
        elevator, aileron, rudder,
        static_cast<double>(inputs->throttle),
        CRRC_Random::getState16(), CRRC_Random::getState32(),
        gTracePathIndex
    );

    gPhysicsStepCounter++;
  }

#if (EOM_TEST == 1)
  {
    double ele = 0.8*(-inputs->elevator);
    double ail = 0.8*(inputs->aileron);
    double rud = 0.8*(0.5*inputs->aileron);
   
    v_F = CRRCMath::Vector3::Zero();
    v_M = CRRCMath::Vector3(ail, ele, rud);
    stalling = 0;
  }
#endif  
  
}


void CRRC_AirplaneSim_Larcsim::ls_step_init()
{
  CRRCMath::Vector3 v_F_aero, v_F_engine, v_F_gear; // Force x/y/z
  CRRCMath::Vector3 v_M_aero, v_M_engine, v_M_gear; // l/m/n <-> roll/pitch/yaw
  
  TSimInputs ZeroInput = TSimInputs();
  
  EOM01::ls_step_init();
  
  /*    Initialize vehicle model                        */
  ls_aux(CRRCMath::Vector3::Zero(), CRRCMath::Vector3::Zero());

  aero(&ZeroInput, CRRCMath::Matrix33::Zero(), CRRCMath::Vector3::Zero(), v_F_aero, v_M_aero);
  engine(0, &ZeroInput, v_F_engine, v_M_engine);
  gear(&ZeroInput, v_F_gear, v_M_gear);

  /*    Calculate initial accelerations */
  ls_accel(v_F_aero + v_F_engine + v_F_gear, v_M_aero + v_M_engine + v_M_gear);

  /* Initialize auxiliary variables */
  ls_aux(CRRCMath::Vector3::Zero(), CRRCMath::Vector3::Zero());
}


double CRRC_AirplaneSim_Larcsim::getPropFreq() 
{
  return(power->getPropFreq());
}


int CRRC_AirplaneSim_Larcsim::ReloadParams(SimpleXMLTransfer* xml,
                                           SimpleXMLTransfer* cfg)
{
  LoadFromXML(xml, cfg->getInt("airplane.verbosity", 5));
  
  return(1);
}
