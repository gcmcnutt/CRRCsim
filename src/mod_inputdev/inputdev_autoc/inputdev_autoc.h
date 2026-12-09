/*
 * CRRCsim - the Charles River Radio Control Club Flight Simulator Project
 *   Copyright (C) 2006, 2008 - Todd Templeton (original author)
 *   Copyright (C) 2008 - Jens Wilhelm Wulf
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
// Created 11/09/06 Todd R. Templeton <ttemplet@eecs.berkeley.edu>
// Based on tx_serial2.h

#ifndef TX_INTERFACE_AUTOC_H
#define TX_INTERFACE_AUTOC_H

#include "../inputdev.h"
#include "../../mod_misc/SimpleXMLTransfer.h"

#include "autoc/rpc/protocol.h"
#include "autoc/autoc.h"
#include "autoc/nn/evaluator.h"
#include "autoc/nn/serialization.h"
#include "autoc/eval/envelope_state.h"
#include "autoc/eval/sensor_math.h"
#include "autoc/nn/nn_input_computation.h"
#include "autoc/eval/variation_generator.h"
#include "autoc/eval/sensor_lpf.h"   // 044 FR-008 FcSensorFilterChain
#include "autoc/eval/fitness_decomposition.h"  // 045 perf #1 ScoringParams + computeSingleScenarioScore
#include "autoc/util/scenario_prng.h"          // 045 simNoise ClassPRNG
#include "autoc/util/socket_wrapper.h"

#include "crrcsim_tracker_helper.h"   // 030 M11.preA

class FDMBase;
class EOM01;
class Cntrl_InavFwRate;

#include <stdio.h>
#include <iostream>
#include <cmath>
#include <array>
#include <memory>
#include <optional>
#include <unistd.h>

using namespace std;

// #define DETAILED_LOGGING 1

#define FEET_TO_METERS 0.3048
// 037 T001 -- no EVAL_UPDATE_INTERVAL_MSEC_DEFAULT: the NN/sensor cadence has no
// default. It is the single-source ControlIntervalMsec, validated by the autoc
// parent and delivered via WorkerInit priming (see inputdev_autoc.cpp init()).
// 043 §6 (2026-09-05) — RE-MEASURED IN FLIGHT, and the old value was 3x high.
// The 30 ms came from a bench measurement predating the current firmware
// ("fetch 12 + eval 5 + send 12"). The 2026-09-05 bench on the flight article
// measured fetch 2.9 / eval 1.6 / send 5.4 = TOTAL 9.9 ms avg, after
// setpoint_kalman_enabled was turned OFF (which alone took the MSP round-trip
// from 13.0 to 2.9 ms by freeing F722 CPU). A policy trained against 30 ms of
// latency and flown with 10 ms is trained on a sluggish plant and flown on a
// snappier one -- under-damped, which is the 2-5 Hz problem 043 exists to fix.
// ⚠️ This is a DETERMINISM-AFFECTING constant: changing it changes every bake.
#define COMPUTE_LATENCY_MSEC_DEFAULT 10         // Flight-measured 2026-09-05: fetch(2.9)+eval(1.6)+send(5.4)=9.9ms
#define ENGAGE_DELAY_MSEC_DEFAULT 750           // Measured INAV MANUAL→autoc handoff delay (2026-04-07 flight)

// Settable at runtime (see inputdev_autoc.cpp).
extern unsigned long gEvalUpdateIntervalMsec;
extern unsigned long gComputeLatencyMsec;

class T_TX_InterfaceAUTOC : public T_TX_Interface
{
public:
  T_TX_InterfaceAUTOC();
  virtual ~T_TX_InterfaceAUTOC();

  /**
   * Get input method
   */
  virtual int inputMethod() { return (T_TX_Interface::eIM_autoc); };

  /**
   * Initialize interface. Read further config data from a file, if necessary.
   */
  int init(SimpleXMLTransfer *config);

  /**
   * Write configuration back
   */
  virtual void putBackIntoCfg(SimpleXMLTransfer *config);

  /**
   * Set current input data. If some value is not available, the value
   * is not overwritten.
   */
  void getInputData(TSimInputs *inputs);
  // 043 t6 (T111/T112a) -- apply the pending NN command at PHYSICS SUB-STEP resolution.
  // Called by fdm_larcsim::update() at the top of every sub-step with the absolute sim
  // time of that sub-step; when it passes readyTimeMsec the command is written into the
  // frame's TSimInputs (and cached) right there, so a 10 ms compute latency is honoured
  // as 10 ms. Before this the apply ran only at frame top, so every latency < 50 ms was
  // silently one full tick and the gyro saw a command two ticks after the sample that
  // produced it (flight: ~one). No-op when nothing is pending.
  void applyPendingSubstep(double subStepTimeMsec, TSimInputs *inputs);
  // 044 FR-008 -- step the flight controller's sensor filters on this sub-step's
  // integrated state (called by fdm_larcsim::update() after every 5 ms sub-step).
  // The 20 Hz gather reads the filtered gyro / specific force -- filter at the FC
  // rate, then sample, as the real chain does (see sensor_lpf.h).
  void sensorSubstep(double dtSec);

private:
  // 044 FR-008 -- per-scenario FC sensor filters; constructed on the first
  // sub-step (its dt), reset at every scenario start, seeded by the first sample.
  std::optional<autoc::eval::FcSensorFilterChain> fcSensors_;
  double fcSensorsDtSec_ = 0.0;
  // Raw body rates (rad/s) and body specific force (g) from the FDM, the inputs
  // to fcSensors_ (shared by the sub-step hook and the gather's seed path).
  bool rawImuSample(gp_vec3& gyroRadS, gp_vec3& specificForceG) const;

  unsigned short int callbackPort;
  TcpSocket *socket_ = nullptr;

  unsigned long lastUpdateTimeMsec = 0;
  unsigned long cycleCounter = 0;
  unsigned long framesPerEval = 0;   // set in init(); NN eval fires every framesPerEval-th outer frame
  bool isHeadless = false;           // set in init() from video.enabled — diagnostic only (both modes use the same cadence path)
  bool simCrashed = false;

  // 046 Phase 5B: per-scenario frozen horizontal wind snapshot (NED, m/s, z=0)
  // for all-attitude estimated airspeed (slot #50 AIRSPEED / vel).
  bool windSnapshotCaptured_ = false;
  gp_vec3 windSnapshotErrorNed_ = gp_vec3::Zero();
  gp_vec3 windSnapshotNed_ = gp_vec3::Zero();

  gp_scalar pitchCommand = 0;
  gp_scalar rollCommand = 0;
  gp_scalar throttleCommand = 0;

  // diagnostics ring buffer
  static constexpr int DIAG_BUFFER_SIZE = 15;
  std::array<unsigned long, DIAG_BUFFER_SIZE> diagBuffer{};
  int diagIndex = 0;
  int diagCount = 0;

  // here's the work to do and results
  bool evalDataEmpty = true;
  int priorPathSelector = -1;
  int pathSelector = 0;
  int pathIndex = 0;
  gp_scalar rabbitOdometer = 0.0f;
  gp_scalar crrcsimRabbitSpeed = 0.0f;   // Set from speed profile at path start — 0 = uninitialized
  std::vector<RabbitSpeedPoint> rabbitSpeedProfile;  // Time-varying profile (generated per path)
  RabbitSpeedConfig rabbitSpeedConfig = RabbitSpeedConfig::defaultConfig();
  // 030 V1 priming (2026-05-08) — once-per-worker payload received right
  // after socket_ connects; carries scenario-static configs (mode, source
  // library, camera, beacons, airframe, flight arena, pre-roll, crash hull
  // radius, trail distance). Per-eval EvalData no longer carries them, so
  // tracker training scales without OOM at pop=5000. See specs/BACKLOG.md
  // "Worker-side scenario priming" entry.
  WorkerInit init_;
  EvalData evalData;
  EvalResults evalResults;
  // 045 perf #1: compact worker-scored RPC response used when evalData.liteResults == true.
  EvalResultsLite evalResultsLite_;
  ScoringParams scoringParams_;
  std::vector<EvalTick> liteScratchTicks_;
  // 045 simNoise parity upgrade: per-scenario PRNG stream (ClassSubSeeds::simNoise)
  // for gyro bias, compass yaw offset, and per-tick compute latency jitter.
  autoc::util::ClassPRNG simNoisePRNG_{autoc::util::kSeedZeroSentinel};
  // 045 perf #8: cached FDM / EOM01 / ACRO controller pointers (avoids per-tick
  // dynamic_cast and controller vector scan).
  mutable FDMBase* cachedFdm_ = nullptr;
  mutable EOM01* cachedEom01_ = nullptr;
  mutable const Cntrl_InavFwRate* cachedRateCtrl_ = nullptr;
  void refreshFdmCache() const;
  std::vector<AircraftState> aircraftStates;
  // 041 T035 (FR-018a) — the per-tick step score and envelope accumulator,
  // computed IN the tick path so the reward and the observation are the same
  // number. Appended at the same site as the aircraftStates tick push, one line
  // apart, single producer.
  //
  // ⚠️ Yes, these are parallel buffers — the shape US1 just retired, one scope
  // inward. The clean fix is making this whole buffer a std::vector<EvalTick>
  // (which would also absorb trackerCameraViewSteps_ / trackerTargetSampleSteps_
  // below); that is filed in specs/BACKLOG.md as "Reorganise EvalResults BY
  // TIME" and is deliberately not being done inside the A1 bundle.
  // Index convention matches aircraftStates: [0] is the pre-loop initial state.
  std::vector<float> stepScoreSteps_;      // raw-ok: recorded per-tick scalar
  std::vector<float> envelopeSecsSteps_;   // raw-ok: recorded per-tick scalar
  // Rolling state for the two computations above, reset per scenario.
  gp_vec3 stepScorePrevTangent_ = gp_vec3::UnitX();
  // 041 T037 — M1 envelope accumulator. Same type the M2 path uses, so the two
  // modes cannot drift on reset condition, units, or normalization; only the
  // source of the per-tick flag differs (M1 step score vs M2 perception).
  autoc::eval::EnvelopeState envelope_{};

  std::vector<DebugSample> debugSamplesCurrentPath;
  double quatDotPast[4] = {0,0,0,0};
  int workerIndex = -1;
  int workerPid = 0;

  int evalCounter = 0;  // Total evaluations this worker has processed

  // Engage delay window — simulates INAV handoff delay (NN runs but stick
  // is held at {0,0,cruise_throttle} for the first N ticks of each scenario).
  int engageDelayTicksRemaining = 0;
  unsigned long engageDelayMsec = ENGAGE_DELAY_MSEC_DEFAULT;
  gp_scalar engageCoastThrottle = 0.0f;  // set per-scenario from entrySpeedFactor

  // NN controller. `nnController_` is re-seeded each time a fresh
  // nnGenome arrives; the backend holds recurrent hidden state across
  // ticks within a span, and reset() is called on span start (spec 027).
  // std::unique_ptr so we can rebuild when the genome changes without
  // needing a default-constructed NNControllerBackend.
  NNGenome nnGenome;
  std::unique_ptr<NNControllerBackend> nnController_;
  // Points directly into init_.pathList[pathSelector] (no per-scenario vector copy).
  const std::vector<Path>* activePath_ = nullptr;

  // 030 M11.preA — Tracker-mode helper (active when evalData.mode == "tracker").
  // Encapsulates source-cursor + beacon history + crash hull + per-tick
  // beacon projection / NN forward. Pathgen mode never touches this.
  CrrcsimTrackerHelper trackerHelper_;

  // 030 M11.preA — Per-path tracker-mode buffers, populated each NN tick
  // from helper's lastCameraView/lastTargetSample. Pushed into
  // evalResults.cameraViewList/targetTrajectoryList at path-end (mirrors
  // minisim's M8b dmp output convention; keeps M2 dmp format identical
  // across minisim/crrcsim per operator routing 2026-05-08).
  std::vector<CameraViewSample> trackerCameraViewSteps_;
  std::vector<CopiedTargetSample> trackerTargetSampleSteps_;
};

#endif
