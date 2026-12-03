/*
 * CRRCsim - the Charles River Radio Control Club Flight Simulator Project
 *   Copyright (C) 2006, 2008 - Todd Templeton (original author)
 *   Copyright (C) 2008 - Jan Reucker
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

#include "../../crrc_main.h"
#include "../../global.h"
#include "../../aircraft.h"
#include "../../SimStateHandler.h"
#include "../../mod_fdm/fdm.h"
#include "../../mod_fdm/eom01/eom01.h"
#include "../../mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.h" // 045 #9 — active ACRO effective max rates
#include "../../mod_misc/crrc_rand.h"
#include "../../mod_misc/ls_constants.h"     // 045 F-16 — SLUG_TO_KG, LBF_TO_N, SCF_TO_KCM
#include "../../mod_windfield/windfield.h"
#include "inputdev_autoc.h"
#include "autoc/control/inav_fw_rate.h"      // 045 F-03/F-08 — IMU imperfections, INAV throttle curve
#include "autoc/eval/scenario_meta_apply.h"  // 030 V1.5 — applyVariationScale
#include "autoc/eval/wind_variation.h"       // 043 t4 — per-scenario wind envelope
#include "autoc/eval/specific_force.h"
#include "autoc/eval/variation_generator.h"
#include "autoc/util/scenario_prng.h"        // 033 — deriveClassSubSeeds
#include "autoc/eval/fitness_computer.h"     // 041 T035 — score the tick in the tick path
#include "autoc/eval/arena.h"                // 041 P2-3 — ONE arena, both modes
#include "autoc/eval/craft_observations.h"   // 041 P2-2 — Es + boundary closure, producer side
#include <algorithm>
#include <chrono>
#include <stdio.h>
#include <cstdlib>
#include <sstream>

using namespace std::chrono;
using namespace std;


// DETAILED_LOGGING controls noisy RNG trace output - leave undefined for normal use

namespace {

// Runtime-configurable intervals (sim time)
unsigned long parseIntervalFromEnv(const char* name, unsigned long fallback) {
  const char* env = std::getenv(name);
  if (!env || *env == '\0') {
    return fallback;
  }
  char* endptr = nullptr;
  unsigned long val = strtoul(env, &endptr, 10);
  if (endptr == env || val == 0) {
    return fallback;
  }
  // clamp to a sane range (5ms .. 1000ms)
  if (val < 5) val = 5;
  if (val > 1000) val = 1000;
  return val;
}

// 030 V1.5 (2026-05-08) — build the per-eval ScenarioMetadata for
// scenario index idx by copying the cached base meta from
// init.scenarioMetaList[idx], overriding the per-eval fields
// (scenarioSequence, enableDeterministicLogging) from EvalData, then
// applying per-eval variation_scale. Mirrors minisim's makePerEvalMeta;
// byte-equivalent to the legacy autoc-side populateVariationOffsets path
// so the determinism contract is preserved.
ScenarioMetadata makePerEvalMeta(const WorkerInit& init,
                                 const EvalData& evalData,
                                 size_t idx) {
  ScenarioMetadata meta;
  if (idx < init.scenarioMetaList.size()) {
    meta = init.scenarioMetaList[idx];
  } else {
    meta.pathVariantIndex = static_cast<int>(idx);
  }
  meta.scenarioSequence = evalData.scenarioSequence;
  meta.bakeoffSequence = 0;
  meta.enableDeterministicLogging = evalData.isEliteReeval;
  autoc::eval::applyVariationScale(meta, evalData.variationScale, init.flightArena);
  return meta;
}

// 045 F-03 + perf #5 + compass/yaw heading offset: apply per-scenario compass
// heading offset (WORLD-Z NED Down LEFT-multiply) and FC board-alignment
// misalignment (body-frame RIGHT-multiply) to the observed attitude quaternion:
//   qObs = q_z(compassYawRad) * qTrue * qBodyFromImu
// Uses the precomputed Global::cachedImu (rebuilt once per scenario reset).
// Zero board misalignment + zero compass yaw is a bit-exact identity pass-through.
gp_quat applyBoardAlignToQuat(const gp_quat& qTrue) {
  if (Global::cachedImu.rotIsIdentity && !Global::cachedImu.hasCompassYaw) {
    return qTrue;
  }
  double ow = 1.0, ox = 0.0, oy = 0.0, oz = 0.0;
  Global::cachedImu.applyObservedAttitudeWxyz(
      static_cast<double>(qTrue.w()),
      static_cast<double>(qTrue.x()),
      static_cast<double>(qTrue.y()),
      static_cast<double>(qTrue.z()),
      ow, ox, oy, oz);
  return gp_quat(static_cast<gp_scalar>(ow),
                 static_cast<gp_scalar>(ox),
                 static_cast<gp_scalar>(oy),
                 static_cast<gp_scalar>(oz));
}

} // namespace

// Global intervals used by AUTOC input (declared in header)
// 037 T001 -- 0 = unset; the real cadence is assigned in init() from the primed
// WorkerInit.controlIntervalMsec (single source of truth). No silent default.
unsigned long gEvalUpdateIntervalMsec = 0;   // sensor/NN cadence (set from WorkerInit)
unsigned long gComputeLatencyMsec = COMPUTE_LATENCY_MSEC_DEFAULT;
           // simulated NN compute latency (sensor→output)

static bool gInDeterministicTest = false;

// Global aircraftState used by NN evaluation (was in autoc-eval.cc)
AircraftState aircraftState;

// Raw→virtual origin offset for current path. Captured at path start from FDM position.
// Used to convert raw FDM position to virtual coordinates for AircraftState.
gp_vec3 pathOriginOffset = gp_vec3::Zero();

// crashReasonToString is now inline in include/autoc/rpc/crash_reason.h
// (2026-05-11 — was duplicated across minisim.cc + this file).

// Physics trace buffer for collecting detailed FDM state
// Cleared at start of each evaluation, sent back with EvalResults only for elite reeval
std::vector<PhysicsTraceEntry> gCurrentPhysicsTrace;

// Extern globals defined in fdm_larcsim.cpp for trace capture
// We set these so the FDM can access worker identity when capturing traces
extern "C" {
  extern int32_t gTraceWorkerId;
  extern int32_t gTraceWorkerPid;
  extern int32_t gTraceEvalCounter;
  extern int32_t gTracePathIndex;
  extern uint32_t gPhysicsStepCounter;
  extern bool gTraceIsEliteReeval;  // Only collect trace when true
}

// Helper function to capture current FDM state into physics trace
// Called from FDM code (fdm_larcsim::update) to log detailed physics state
// Declared extern "C" to make it easily callable from FDM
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
    int32_t pathIndex) {
  // Only collect trace for elite reeval to save CPU
  if (!gTraceIsEliteReeval) {
    return;
  }
  PhysicsTraceEntry entry;
  entry.step = step;
  entry.simTimeMsec = simTimeMsec;
  entry.dtSec = dtSec;
  entry.workerId = workerId;
  entry.workerPid = workerPid;
  entry.evalCounter = evalCounter;

  memcpy(entry.pos, pos, 3 * sizeof(double));
  memcpy(entry.vel, vel, 3 * sizeof(double));
  memcpy(entry.acc, acc, 3 * sizeof(double));
  memcpy(entry.accPast, accPast, 3 * sizeof(double));
  memcpy(entry.quat, quat, 4 * sizeof(double));
  memcpy(entry.quatDotPast, quatDotPast, 4 * sizeof(double));
  memcpy(entry.omegaBody, omegaBody, 3 * sizeof(double));
  memcpy(entry.omegaDotBody, omegaDotBody, 3 * sizeof(double));
  memcpy(entry.rate, rate, 3 * sizeof(double));
  memcpy(entry.ratePast, ratePast, 3 * sizeof(double));

  entry.alpha = alpha;
  entry.beta = beta;
  entry.vRelWind = vRelWind;
  memcpy(entry.velRelGround, velRelGround, 3 * sizeof(double));
  memcpy(entry.velRelAir, velRelAir, 3 * sizeof(double));
  memcpy(entry.vLocal, vLocal, 3 * sizeof(double));
  memcpy(entry.vLocalDot, vLocalDot, 3 * sizeof(double));

  entry.cosAlpha = cosAlpha;
  entry.sinAlpha = sinAlpha;
  entry.cosBeta = cosBeta;
  entry.CL = CL;
  entry.CD = CD;
  entry.CL_left = CL_left;
  entry.CL_cent = CL_cent;
  entry.CL_right = CL_right;
  entry.CL_wing = CL_wing;
  entry.Cl = Cl;
  entry.Cm = Cm;
  entry.Cn = Cn;
  entry.QS = QS;

  memcpy(entry.forceBody, forceBody, 3 * sizeof(double));
  memcpy(entry.momentBody, momentBody, 3 * sizeof(double));
  memcpy(entry.wind, wind, 3 * sizeof(double));
  memcpy(entry.localAirmass, localAirmass, 3 * sizeof(double));
  memcpy(entry.gustBody, gustBody, 6 * sizeof(double));  // Now 6 elements: v_V_gust + v_R_omega_gust

  entry.density = density;
  entry.gravity = gravity;
  entry.geocentricLat = geocentricLat;
  entry.geocentricLon = geocentricLon;
  entry.geocentricR = geocentricR;

  entry.pitchCommand = pitchCommand;
  entry.rollCommand = rollCommand;
  entry.throttleCommand = throttleCommand;
  entry.elevator = elevator;
  entry.aileron = aileron;
  entry.rudder = rudder;
  entry.throttle = throttle;

  entry.rngState16 = rngState16;
  entry.rngState32 = rngState32;
  entry.pathIndex = pathIndex;

  gCurrentPhysicsTrace.push_back(entry);
}

// Single pending command to model compute latency between sensor sample and applied outputs
struct PendingCommand {
  bool valid = false;
  unsigned long readyTimeMsec = 0;
  gp_scalar pitch = 0;
  gp_scalar roll = 0;
  gp_scalar throttle = 0;
};
static PendingCommand gPendingCommand;
// 043 t6 -- the live interface, so the FDM's sub-step hook (a C shim, see the bottom of
// this file) can reach the pending command and the cached outputs without the FDM
// including this header. Set in the constructor; there is exactly one instance.
static T_TX_InterfaceAUTOC* gAutocInterface = nullptr;


#ifdef DETAILED_LOGGING
char *get_iso8601_timestamp(char *buf, size_t len)
{
  auto now = system_clock::now();

  // Get the time since the epoch
  auto now_ms = duration_cast<milliseconds>(now.time_since_epoch());

  // Extract seconds and milliseconds
  auto sec = duration_cast<seconds>(now_ms);
  auto ms = now_ms - sec;

  auto itt = std::chrono::system_clock::to_time_t(now);

  std::strftime(buf, len, "%FT%T", std::gmtime(&itt));

  char ms_str[5]; // ".mmm"
  std::snprintf(ms_str, sizeof(ms_str), ".%03ld", ms.count());

  std::strcat(buf, ms_str);
  std::strcat(buf, "Z");

  return buf;
}
#endif

T_TX_InterfaceAUTOC::T_TX_InterfaceAUTOC()
  : callbackPort(0)  // Initialize to safe default
{
#if DEBUG_TX_INTERFACE > 0
  printf("T_TX_InterfaceAUTOC::T_TX_InterfaceAUTOC()\n");
#endif
  workerPid = static_cast<int>(getpid());
  workerIndex = 0;
  gAutocInterface = this;   // 043 t6 -- sub-step latency hook target
}

T_TX_InterfaceAUTOC::~T_TX_InterfaceAUTOC()
{
#if DEBUG_TX_INTERFACE > 0
  printf("T_TX_InterfaceAUTOC::~T_TX_InterfaceAUTOC()\n");
#endif
  delete socket_;
  socket_ = nullptr;
}

int T_TX_InterfaceAUTOC::init(SimpleXMLTransfer *config)
{
#if DEBUG_TX_INTERFACE > 0
  printf("int T_TX_InterfaceAUTOC::init(SimpleXMLTransfer* config)\n");
#endif
  // Engage delay: coast time before NN outputs reach surfaces (models INAV handoff)
  {
    const char* env = std::getenv("AUTOC_ENGAGE_DELAY_MSEC");
    if (env && *env != '\0') {
      engageDelayMsec = strtoul(env, nullptr, 10);
    }
    std::cerr << "[AUTOC] EngageDelayMsec=" << engageDelayMsec << std::endl;
  }

  T_TX_Interface::init(config);

  socket_ = new TcpSocket();
  socket_->connect("127.0.0.1", cfg->callback_port);

  // 030 V1 priming (2026-05-08) — phone home is the TCP connect above;
  // autoc's ThreadPool sends the once-per-worker WorkerInit immediately
  // after its accept(). Cache locally for all subsequent eval ticks.
  // Loud-fail if priming RPC fails — no fallback. Mirrors minisim's
  // SimProcess ctor priming receive (tools/minisim.cc).
  init_ = receiveRPC<WorkerInit>(*socket_);
  std::cerr << "[AUTOC] crrcsim worker primed mode=" << modeToString(init_.mode)
            << " sourceList=" << init_.sourceList.size() << " scenarios"
            << std::endl;

  // 045 latency/jitter/gyro-bias/compass-yaw priming + perf #1 worker scoring params.
  // WorkerInit.computeLatencyMsec is the configured mean; AUTOC_COMPUTE_LATENCY_MSEC
  // env var still overrides it if explicitly set.
  {
    const unsigned long initLatency = (init_.computeLatencyMsec > 0)
        ? static_cast<unsigned long>(init_.computeLatencyMsec)
        : COMPUTE_LATENCY_MSEC_DEFAULT;
    gComputeLatencyMsec = parseIntervalFromEnv("AUTOC_COMPUTE_LATENCY_MSEC", initLatency);
    if (!std::isfinite(init_.inavRcExpo) || init_.inavRcExpo < 0.0 || init_.inavRcExpo > 100.0) {
      std::cerr << "[AUTOC] FATAL: WorkerInit.inavRcExpo=" << init_.inavRcExpo
                << " out of valid INAV range [0, 100]." << std::endl;
      std::exit(1);
    }
    scoringParams_ = ScoringParams::fromWorkerInit(init_);
    std::cerr << "[AUTOC] simNoise: computeLatencyMsec=" << gComputeLatencyMsec
              << " (WorkerInit=" << init_.computeLatencyMsec << ")"
              << " jitterSigmaMsec=" << init_.computeLatencyJitterSigmaMsec
              << " gyroBiasSigmaDps=" << init_.craftGyroBiasSigmaDps
              << " compassYawSigmaDeg=" << init_.craftCompassYawSigmaDeg
              << " inavRcExpo=" << init_.inavRcExpo
              << std::endl;
    // If aircraft/FDM is already loaded, immediately validate XML rcExpo parity;
    // otherwise refreshFdmCache() validates on first FDM bind after loadAirplane().
    refreshFdmCache();
  }

  // 037 T001 -- take the control cadence from the primed WorkerInit. The autoc
  // parent already validated it (> 0 and == SIM_TIME_STEP_MSEC at .ini load).
  // Fail loud on the 0 sentinel: a worker must never silently default a rate.
  if (init_.controlIntervalMsec == 0) {
    std::cerr << "[AUTOC] FATAL: WorkerInit.controlIntervalMsec == 0 -- parent "
              << "did not set the cadence (ControlIntervalMsec). No silent "
              << "fallback." << std::endl;
    std::exit(1);
  }
  gEvalUpdateIntervalMsec = init_.controlIntervalMsec;

  // 037 servo v2 -- take the in-FDM servo-model switch from the primed
  // WorkerInit (ServoModelEnabled ini knob on the parent).
  Global::servoModelEnabled = init_.servoModelEnabled;
  std::cerr << "[AUTOC] servoModelEnabled="
            << (Global::servoModelEnabled ? "true" : "false") << std::endl;

  // Compute frame-counter cadence triple and enforce integrality at startup.
  // Constraint: outer cycleLength_ms must divide gEvalUpdateIntervalMsec
  // exactly. CTime already rounds cycleLength to a multiple of
  // (Global::dt * 1000). See spec 024 WI4. (Runs after priming now that the
  // cadence arrives via WorkerInit rather than the environment.)
  {
    isHeadless = (config->getInt("video.enabled", 1) == 0);
    SimpleXMLTransfer* video = config->getChild("video", true);
    const int fps = video->attributeAsInt("fps", 0);
    const double dtMs = 1000.0 * static_cast<double>(Global::dt);
    const unsigned long cycleLengthMs =
      (fps > 0 && dtMs > 0.0)
        ? static_cast<unsigned long>(static_cast<int>(1000.0 / fps / dtMs) * dtMs + 0.5)
        : 0UL;
    if (cycleLengthMs == 0 || gEvalUpdateIntervalMsec % cycleLengthMs != 0) {
      std::cerr << "[AUTOC] FATAL: cadence triple not integral. "
                << "video.fps=" << fps
                << " Global::dt=" << Global::dt
                << " cycleLengthMs=" << cycleLengthMs
                << " gEvalUpdateIntervalMsec=" << gEvalUpdateIntervalMsec
                << " — evalInterval must be an integer multiple of cycleLength."
                << std::endl;
      std::exit(1);
    }
    framesPerEval = gEvalUpdateIntervalMsec / cycleLengthMs;
    std::cerr << "[AUTOC] cadence: video.fps=" << fps
              << " dt=" << Global::dt
              << " cycleLengthMs=" << cycleLengthMs
              << " evalIntervalMsec=" << gEvalUpdateIntervalMsec
              << " framesPerEval=" << framesPerEval
              << " headless=" << (isHeadless ? "true" : "false")
              << std::endl;
  }
  return (0);
}

void T_TX_InterfaceAUTOC::putBackIntoCfg(SimpleXMLTransfer *config)
{
#if DEBUG_TX_INTERFACE > 0
  printf("int T_TX_InterfaceAUTOC::putBackIntoCfg(SimpleXMLTransfer* config)\n");
#endif
}

void T_TX_InterfaceAUTOC::getInputData(TSimInputs *inputs)
{
#if DEBUG_TX_INTERFACE > 1
  printf("void T_TX_InterfaceAUTOC::getInputData(TSimInputs* inputs)\n");
#endif
  constexpr size_t DEBUG_SAMPLE_LIMIT = 64;
  // occasionally ask for a model update?
  unsigned long simTimeMsec = Global::Simulation->getSimulationTimeSinceReset();

  // Always emit the last cached commands each frame; eval only on cadence
  diagBuffer[diagIndex] = simTimeMsec;
  diagIndex = (diagIndex + 1) % DIAG_BUFFER_SIZE;
  if (diagCount < DIAG_BUFFER_SIZE) diagCount++;

  // Apply pending commands when latency expires (no slew rate limiting —
  // matches hardware path where Xiao writes NN outputs directly to
  // MSP_SET_RAW_RC). 037 T017 FIX: this apply MUST run BEFORE the eval
  // staging below. It used to sit at the end of this function, which worked
  // at framesPerEval=2 (the eval frame staged, the in-between frame
  // applied) but silently broke at framesPerEval=1 (20 Hz): every frame
  // re-staged gPendingCommand — pushing readyTimeMsec forward — before the
  // apply check could fire, so NN commands NEVER reached the surfaces and
  // every genome flew the same ballistic coast (caught by the t4 basic-m1
  // smoke run: 3000 identical fitnesses). Applying at frame top is
  // behavior-identical at 10 Hz (the apply still lands on the t+50 frame).
  if (gPendingCommand.valid && simTimeMsec >= gPendingCommand.readyTimeMsec) {
    pitchCommand    = gPendingCommand.pitch;
    rollCommand     = gPendingCommand.roll;
    throttleCommand = gPendingCommand.throttle;
    gPendingCommand.valid = false;
  }

  // Frame-counter cadence (both headless and video):
  //  - Outer frame is a fixed cycleLength_ms (CTime). framesPerEval was
  //    validated at init to divide gEvalUpdateIntervalMsec exactly, so every
  //    framesPerEval-th outer frame fires eval with zero drift.
  //  - simTimeMsec is stamped into diagBuffer for drift logging in video mode.
  //  - A "way late" stall (wall-clock pause in video mode, computer hiccup,
  //    etc.) shows up as a simTime leap > SIM_MAX_INTERVAL_MSEC and is caught
  //    by the jump reset below, which clears counters and bookkeeping.
  bool shouldEval = (++cycleCounter >= framesPerEval);
  if (shouldEval)
  {
#ifdef DETAILED_LOGGING
    {
      char tbuf[100];
      printf("%s: updater: cycleCount[%ld] simState[%d] simTimeMsec[%ld] lastUpdateTimeMsec[%ld]\n",
             get_iso8601_timestamp(tbuf, sizeof(tbuf)), cycleCounter, Global::Simulation->getState(), simTimeMsec, lastUpdateTimeMsec);

      // dump out the buffer time steps
      printf("  buffer: ");
      int start = (diagCount < DIAG_BUFFER_SIZE) ? 0 : diagIndex;
      unsigned long last = diagBuffer[start % DIAG_BUFFER_SIZE];
      for (int i = 0; i < diagCount; i++) {
        unsigned long t = diagBuffer[(start + i) % DIAG_BUFFER_SIZE];
        printf("%ld(%ld) ", t, t - last);
        last = t;
      }
      printf("\n");
    }
#endif

    // ok, if we have seen some large jump in simTimeMsec (computer pause, etc), let's restart this run
    if (simTimeMsec > lastUpdateTimeMsec + SIM_MAX_INTERVAL_MSEC) {
#ifdef DETAILED_LOGGING
      {
        char tbuf[100];
        printf("%s: simTimeJump: %ld  resetting...\n", get_iso8601_timestamp(tbuf, sizeof(tbuf)), simTimeMsec);
      }
#endif

      priorPathSelector = -1;
      lastUpdateTimeMsec = simTimeMsec;
      cycleCounter = 0;
      gPendingCommand = PendingCommand{};
      return;
    }

    // Compute dt before updating lastUpdateTimeMsec (used for rabbit odometer advancement)
    gp_scalar evalDtSec = static_cast<gp_scalar>(simTimeMsec - lastUpdateTimeMsec) / 1000.0f;
    lastUpdateTimeMsec = simTimeMsec;
    cycleCounter = 0;

    // reload from the NN code?
    if (evalDataEmpty)
    {
      evalData = receiveRPC<EvalData>(*socket_);
      const uint64_t localGpHash = hashByteVector(evalData.gp);
      if (evalData.gpHash == 0) {
        evalData.gpHash = localGpHash;
      }

      // 030 V1.5 — scenario library is worker-resident in init_; per-eval
      // EvalData no longer carries pathList / scenarioList. Use cached
      // pathList from priming and reconstruct per-eval metas via
      // makePerEvalMeta(init_, evalData, idx).
      gInDeterministicTest = evalData.isEliteReeval;

      evalDataEmpty = false;
      priorPathSelector = -1;
      pathSelector = 0;
      gPendingCommand = PendingCommand{};
      activePath_ = &init_.pathList.at(pathSelector);

      if (evalData.liteResults) {
        // 045 perf #1: lite mode skips copying giant pathList/gp/tick vectors
        // and computes ScenarioScore in-worker via computeSingleScenarioScore.
        evalResultsLite_.clear();
        evalResultsLite_.scenarioScores.reserve(init_.pathList.size());
        evalResultsLite_.gpHash = evalData.gpHash;
        evalResultsLite_.workerId = workerIndex;
        evalResultsLite_.workerPid = workerPid;
        evalResultsLite_.workerEvalCounter = evalCounter;
      } else {
        evalResults.tickList.clear();
        evalResults.crashReasonList.clear();

        // Paths stay at canonical origin (Z=0). Aircraft position stored as virtual
        // (raw - pathOriginOffset). Origin offset captured at FDM reset per path.
        evalResults.pathList = init_.pathList;  // 030 V1.5 — copy from cached library
        evalResults.gp = evalData.gp;
        evalResults.gpHash = evalData.gpHash;
        if (evalResults.gpHash == 0 && !evalResults.gp.empty()) {
          evalResults.gpHash = hashByteVector(evalResults.gp);
        }
        // First per-eval meta (scenario 0) for the EvalResults summary slot.
        evalResults.scenario = makePerEvalMeta(init_, evalData, 0);
        evalResults.scenarioList.clear();
        evalResults.scenarioList.reserve(init_.pathList.size());
        evalResults.debugSamples.clear();
        evalResults.physicsTrace.clear();
        evalResults.workerId = workerIndex;
        evalResults.workerPid = workerPid;
        evalResults.workerEvalCounter = evalCounter;
      }

#ifdef DETAILED_LOGGING
      {
        const auto& firstScenario = evalResults.scenario;
        std::cerr << "AUTOC deterministic scenarioSeed=0x" << std::hex
                  << firstScenario.scenarioSeed << std::dec
                  << " pathVariant=" << firstScenario.pathVariantIndex
                  << " windVariant=" << firstScenario.windVariantIndex << std::endl;
      }
#endif
      aircraftStates.clear();
      debugSamplesCurrentPath.clear();

      // Deserialize NN genome
      if (!nn_deserialize(reinterpret_cast<const uint8_t*>(evalData.gp.data()),
                          evalData.gp.size(), nnGenome)) {
        std::cerr << "Error deserializing NN genome" << std::endl;
        return;
      }

      // Build/rebuild the NN controller for the new genome. Recurrent
      // hidden state (spec 027) lives inside the backend and is reset
      // per-span below.
      // 038 P0-D FR-P0H (B): the backend carries the config FlightArena so the
      // pathgen (M1) evaluate() path can populate the arena-awareness inputs.
      // init_.flightArena is primed once per worker from the parent's ini.
      nnController_ = std::make_unique<NNControllerBackend>(nnGenome, init_.flightArena);

      // 041 T049 — the ablation mask, primed once per worker alongside the
      // arena. Empty in every training run; set only by the ablation
      // instrument. setInputMask fail-louds on a wrong-length mask, so a mask
      // built against the other mode's slot count dies here rather than
      // silently zeroing the wrong columns for a whole run.
      nnController_->setInputMask(
          init_.nnInputMask,
          (init_.mode == Mode::TRACKER) ? TRACKER_NN_INPUT_COUNT : NN_INPUT_COUNT);

      // Cache quat dot past reset
      quatDotPast[0] = quatDotPast[1] = quatDotPast[2] = quatDotPast[3] = 0.0;
      return;
    }

    // ok, if we are on to a new path, reset the simulator
    if (priorPathSelector != pathSelector)
    {
      priorPathSelector = pathSelector;
      ScenarioMetadata activeScenario = makePerEvalMeta(init_, evalData, static_cast<size_t>(pathSelector));

      // VARIATIONS1: Set entry and wind variation offsets from scenario
      // These are read by initialize_flight_model() and windfield during reset
      Global::entryHeadingOffset = activeScenario.entryHeadingOffset;
      Global::entryRollOffset = activeScenario.entryRollOffset;
      Global::entryPitchOffset = activeScenario.entryPitchOffset;
      Global::entrySpeedFactor = activeScenario.entrySpeedFactor;
      Global::windDirectionOffset = activeScenario.windDirectionOffset;

      // 030 V1.5 + 045 F-05 + Unified Surface 2 — tracker mode places chase
      // 1.5 × effectiveTrail_m NORTH (+X) of source[0]=origin, where
      // effectiveTrail_m = trailDistance + max(0, -fitGoalAlong). When
      // TrailDistance=0.0 and FitGoalAlong=-3.0, chase starts 4.5 m behind
      // target (1.5 m behind the -3.0 m peak, well clear of the 1 m crash hull).
      const gp_scalar effectiveTrail_m =
          init_.trailDistance + static_cast<gp_scalar>(std::max(0.0, -init_.fitGoalAlong));
      const gp_scalar trackerInitBiasNorth_m = (init_.mode == Mode::TRACKER)
          ? static_cast<gp_scalar>(1.5) * effectiveTrail_m
          : static_cast<gp_scalar>(0.0);

      // Entry position offsets (see specs/005-entry-fitness-ramp)
      // Scenario offsets are NED meters; CRRCSim operates in feet
      Global::entryNorthOffset = (activeScenario.entryNorthOffset + trackerInitBiasNorth_m) / FEET_TO_METERS;
      Global::entryEastOffset = activeScenario.entryEastOffset / FEET_TO_METERS;
      Global::entryAltOffset = activeScenario.entryAltOffset / FEET_TO_METERS;

      // 034 US4 — craft variation parameters from ScenarioMetadata. These
      // arrive in this metadata block AFTER autoc-side applyVariationScale
      // (worker calls applyVariationScale before this method runs), so the
      // values are already ramp-scaled per-eval. FDM init reads them once
      // at airplane reset (initAirplaneState) and engine maxThrust scaling.
      // raw-ok: gp_scalar→double cast at the autoc→crrcsim type-domain
      // boundary (Global::* members are double for CRRCSim FDM native math
      // per Constitution VI whitelist).
      Global::craftCGDelta       = static_cast<double>(activeScenario.craftCGDelta);
      Global::craftDragDelta     = static_cast<double>(activeScenario.craftDragDelta);
      Global::craftTrimDelta     = static_cast<double>(activeScenario.craftTrimDelta);
      Global::craftThrustScale   = static_cast<double>(activeScenario.craftThrustScale);
      Global::craftPitchEffDelta = static_cast<double>(activeScenario.craftPitchEffDelta);
      Global::craftRollEffDelta  = static_cast<double>(activeScenario.craftRollEffDelta);
      // 037 actuator dynamics (operator decision: in-FDM, substep dt).
      // Absolute physical actuator-filter params (already ramp-scaled toward
      // their nominal centers per-eval by applyVariationScale). Consumed in
      // the fdm_larcsim per-substep update (servo slew, thrust lag).
      // (servo first-order tau removed 2026-06-12 — v2 has no lag term.)
      Global::servoSlew          = static_cast<double>(activeScenario.craftServoSlew);
      Global::thrustTau          = static_cast<double>(activeScenario.craftThrustTau);
      // 037 servo v2 -- per-scenario PWM latch phase (the 0-20 ms command
      // dead-time); consumed by the fdm_larcsim latch when
      // Global::servoModelEnabled.
      Global::servoPwmPhase      = static_cast<double>(activeScenario.craftServoPwmPhase);
      // 043 US5 -- pitch damping (absolute Cm_q, consumed in fdm_larcsim) + IMU
      // imperfection axes (consumed in the NN observation path). NOT ramped
      // (FR-055), so these are the full-magnitude draws.
      Global::craftCmQ             = static_cast<double>(activeScenario.craftCmQ);
      // 044 FR-006 -- roll damping (absolute Cl_p; fdm_larcsim scales Cl_da with it).
      Global::craftClP             = static_cast<double>(activeScenario.craftClP);
      // 044 FR-008 -- FC sensor filters start fresh each scenario; the first
      // sample seeds them (no transient, no memory of the previous scenario).
      if (fcSensors_) fcSensors_->reset();
      Global::craftImuMisalignRoll  = static_cast<double>(activeScenario.craftImuMisalignRoll);
      Global::craftImuMisalignPitch = static_cast<double>(activeScenario.craftImuMisalignPitch);
      Global::craftImuMisalignYaw   = static_cast<double>(activeScenario.craftImuMisalignYaw);
      Global::craftGyroScaleX      = static_cast<double>(activeScenario.craftGyroScaleX);
      Global::craftGyroScaleY      = static_cast<double>(activeScenario.craftGyroScaleY);
      Global::craftGyroScaleZ      = static_cast<double>(activeScenario.craftGyroScaleZ);
      Global::craftAccelScaleX     = static_cast<double>(activeScenario.craftAccelScaleX);
      Global::craftAccelScaleY     = static_cast<double>(activeScenario.craftAccelScaleY);
      Global::craftAccelScaleZ     = static_cast<double>(activeScenario.craftAccelScaleZ);
      Global::craftAccelBiasX      = static_cast<double>(activeScenario.craftAccelBiasX);
      Global::craftAccelBiasY      = static_cast<double>(activeScenario.craftAccelBiasY);
      Global::craftAccelBiasZ      = static_cast<double>(activeScenario.craftAccelBiasZ);

#ifdef DETAILED_LOGGING
      std::cerr << "VARIATIONS1: heading=" << (Global::entryHeadingOffset * 180.0/M_PI)
                << "° roll=" << (Global::entryRollOffset * 180.0/M_PI)
                << "° pitch=" << (Global::entryPitchOffset * 180.0/M_PI)
                << "° speed=" << Global::entrySpeedFactor
                << "x wind=" << (Global::windDirectionOffset * 180.0/M_PI) << "°"
                << " posN=" << Global::entryNorthOffset
                << "ft posE=" << Global::entryEastOffset
                << "ft alt=" << Global::entryAltOffset << "ft" << std::endl;
#endif

      // 033 cleanup — derive wind-class seed for CRRC_Random from
      // meta.scenarioSeed. ClassPRNG(windSubSeed).next() is the
      // operational wire-format value per contracts/scenario_prng_chain.md.
      // Identical chain to autoc-side prefetch (same windPRNG init) →
      // deterministic across processes for the same scenarioSeed.
      //
      // 034 Phase 7 — when EnableWindVariations=0, the per-scenario
      // randomization here was breaking the craft-isolation experiment:
      // all scenarios saw different gust/thermal sequences even though
      // the autoc-side meta.windDirectionOffset was zeroed. Now we draw
      // the per-scenario seed regardless (draw-and-discard: preserves
      // cross-class determinism if the flag is toggled) but feed the sim
      // a fixed kDisabledWindSeed when the master enable is off — so
      // every scenario flies through identical wind/gusts.
      static constexpr uint32_t kDisabledWindSeed = 0xC0FFEEu;
      const auto subseeds =
          autoc::util::deriveClassSubSeeds(activeScenario.scenarioSeed);

      // 045 simNoise parity upgrade — seed independent per-scenario noise stream
      // (slot 5) and draw frozen-order per-scenario gyro zero-rate bias (3x) +
      // world-Z compass/yaw heading offset (1x) BEFORE per-tick latency jitter.
      simNoisePRNG_ = autoc::util::ClassPRNG(subseeds.simNoise);
      {
        const double gyroBiasSigmaRadS = init_.craftGyroBiasSigmaDps * (M_PI / 180.0);
        Global::craftGyroBiasRadSX = simNoisePRNG_.nextGaussian(gyroBiasSigmaRadS);
        Global::craftGyroBiasRadSY = simNoisePRNG_.nextGaussian(gyroBiasSigmaRadS);
        Global::craftGyroBiasRadSZ = simNoisePRNG_.nextGaussian(gyroBiasSigmaRadS);
        const double compassYawSigmaRad = init_.craftCompassYawSigmaDeg * (M_PI / 180.0);
        Global::craftCompassYawRad = simNoisePRNG_.nextGaussian(compassYawSigmaRad);
        Global::rebuildCachedImu();
      }

      autoc::util::ClassPRNG windPRNG(subseeds.wind);
      const uint32_t drawnWindSeed = windPRNG.next();
      const uint32_t windSimSeed = init_.enableWindVariations
          ? drawnWindSeed : kDisabledWindSeed;

      // 043 t4 (T087/T087a/T087b/T088) — per-scenario WIND ENVELOPE. The four
      // draws are taken from the SAME wind-class PRNG, strictly AFTER
      // drawnWindSeed, so the thermal/gust seed above is byte-identical to
      // pre-t4 whether or not any envelope key is set (draw-and-discard).
      // With every WorkerInit range at its default the realization IS the
      // sim's base wind — that is what keeps t3's tier0 bitwise. Applied BEFORE
      // Simulation->reset() so thermal spawn/drift, scenery wind and Dryden σ
      // (= 0.1·V) all see the per-scenario speed through T_Wind's single global.
      // Base values are captured once: setVelocity() is absolute, never cumulative.
      {
        static bool   windBaseCaptured = false;
        static double windBaseFtps = 0.0;   // T_Wind stores ft/s with no conversion
        static double windBaseTurb = 1.0;
        if (!windBaseCaptured) {
          windBaseFtps = cfg->wind->getVelocity();
          windBaseTurb = cfg->wind->getTurbulence();
          windBaseCaptured = true;
        }
        const auto draws = autoc::eval::drawWindVariation(windPRNG);
        const auto wr = autoc::eval::realizeWindVariation(
            init_.windVariation, draws,
            windBaseFtps * FEET_TO_METERS, windBaseTurb,
            static_cast<double>(evalData.variationScale),
            init_.enableWindVariations);
        cfg->wind->setVelocity(wr.windSpeedMps / FEET_TO_METERS);
        cfg->wind->setTurbulence(wr.turbIntensity);
        Global::gustLengthScale       = wr.gustLengthScale;
        Global::thermalStrengthScale  = wr.thermalStrengthScale;
        Global::thermalCountMaxTarget = wr.thermalCountMaxTarget;
        Global::thermalCountRamp      = wr.rampScale;
      }

      Global::Simulation->reset(windSimSeed);
      simCrashed = false;
      lastUpdateTimeMsec = 0;
      pathIndex = 0;
      rabbitOdometer = 0.0f;
      rabbitSpeedConfig = evalData.rabbitSpeedConfig;
      gPendingCommand = PendingCommand{};
      aircraftStates.clear();
      // 030 M11.preA — clear per-path tracker buffers (no-op in pathgen mode)
      trackerCameraViewSteps_.clear();
      trackerTargetSampleSteps_.clear();
      // 030 M11.preA — Mode-aware scenario bookkeeping. Pathgen needs the
      // rabbit-speed profile, engage-delay timing, and cruise throttle for
      // INAV-handoff fidelity. Tracker mode uses none of these (no synthetic
      // rabbit, NN commands fire from tick 0). 2026-05-08 fix: previously
      // generateSpeedProfile ran unconditionally and the result was
      // discarded in tracker mode — wasted CPU + memory. Moved into else.
      const bool trackerModeActive = (init_.mode == Mode::TRACKER);
      if (trackerModeActive) {
        engageDelayTicksRemaining = 0;  // Chase commands fire from tick 0
        engageCoastThrottle = static_cast<gp_scalar>(0.0);
        rabbitSpeedProfile.clear();
        crrcsimRabbitSpeed = 0.0f;
      } else {
        // Pathgen mode (existing): generate per-scenario rabbit-speed profile
        // from the RABBIT-class sub-PRNG (033 cleanup — was activeScenario.
        // rabbitSpeedSeed pre-cleanup; field removed). Same scenarioSeed →
        // same rabbit-class seed → same speed profile across runs.
        // `subseeds` was derived above for the wind path; reuse it here.
        {
          unsigned int seed = subseeds.rabbit;
          double totalDurationSec = SIM_TOTAL_TIME_MSEC / 1000.0;
          rabbitSpeedProfile = generateSpeedProfile(seed, rabbitSpeedConfig, totalDurationSec);
          crrcsimRabbitSpeed = static_cast<gp_scalar>(
              getSpeedAtTime(rabbitSpeedProfile, 0.0));
        }
        // 037 T020 -- shared rate-independent ceil helper (aircraft_state.h);
        // same arithmetic as the former inline expression (bitwise no-op).
        engageDelayTicksRemaining = engageDelayTicks(engageDelayMsec, gEvalUpdateIntervalMsec);
        engageCoastThrottle = static_cast<gp_scalar>(
            CLAMP_DEF(2.0 * (activeScenario.entrySpeedFactor - 1.0), -1.0, 1.0));
      }
      // Zero recurrent NN state at span start (spec 027 Q4: h_t resets
      // on new scenario; no-op for feedforward genomes).
      if (nnController_) nnController_->reset();
      gCurrentPhysicsTrace.clear();  // Clear physics trace for new path

      // Set worker identity globals for FDM trace capture
      gTraceWorkerId = workerIndex;
      gTraceWorkerPid = workerPid;
      gTraceEvalCounter = evalCounter;
      gTracePathIndex = pathSelector;
      gPhysicsStepCounter = 0;  // Reset step counter for new path
      gTraceIsEliteReeval = evalData.isEliteReeval;  // Only collect trace for elite reeval

#ifdef DETAILED_LOGGING
      // Start ordered event logging for this path (noisy RNG trace)
      RandGaussTrace::startEventLog(1000);
      std::cerr << "AUTOC deterministic path start pathSelector=" << pathSelector
                << " pathVariant=" << activeScenario.pathVariantIndex
                << " windVariant=" << activeScenario.windVariantIndex
                << " scenarioSeed=0x" << std::hex << activeScenario.scenarioSeed
                << std::dec << std::endl;  // 033: windSeed removed → scenarioSeed
#endif

      // Record initial aircraft state at time 0 to match path start
      const std::vector<Path>& path = *activePath_;
      gp_vec3 initialPos{static_cast<gp_scalar>(Global::aircraft->getPos()(0) * FEET_TO_METERS),
                                static_cast<gp_scalar>(Global::aircraft->getPos()(1) * FEET_TO_METERS),
                                static_cast<gp_scalar>(Global::aircraft->getPos()(2) * FEET_TO_METERS)};

      refreshFdmCache();
      EOM01* eom01 = cachedEom01_;
      gp_quat initialQuat;
      if (eom01) {
        initialQuat = gp_quat(eom01->getQuatW(), eom01->getQuatX(), eom01->getQuatY(), eom01->getQuatZ());
      } else {
        initialQuat = gp_quat::Identity();
      }
      initialQuat.normalize();

      CRRCMath::Vector3 fdm_velocity = Global::aircraft->getFDM()->getVel();
      gp_vec3 initialVel{
          static_cast<gp_scalar>(fdm_velocity(0) * FEET_TO_METERS),
          static_cast<gp_scalar>(fdm_velocity(1) * FEET_TO_METERS),
          static_cast<gp_scalar>(fdm_velocity(2) * FEET_TO_METERS)
      };
      gp_scalar initialSpeed = initialVel.norm();

      // Canonical raw→virtual origin offset (NOT the actual FDM start position).
      // Entry variations intentionally start the craft off-target — that offset
      // must be visible to the fitness function as the aircraft's deviation from
      // the path origin, not absorbed into pathOriginOffset.
      pathOriginOffset = gp_vec3(0.0f, 0.0f, SIM_INITIAL_ALTITUDE);

      // Virtual initial position = entry-variation deviation from canonical start.
      // Without variations: (0,0,0). With variations: (entryNorth, entryEast, entryAlt).
      // 045 F-03: in M1, the policy observes the FC board-aligned quaternion
      // q_sensed = q_true * q_{body<-imu} (consistent with rotated gyro/accel);
      // tracker mode keeps q_true so camera_variation owns mount error cleanly.
      const gp_quat observedInitialQuat =
          trackerModeActive ? initialQuat : applyBoardAlignToQuat(initialQuat);
      gp_vec3 virtualInitialPos = initialPos - pathOriginOffset;
      AircraftState initialState{0, initialSpeed, initialVel, observedInitialQuat, virtualInitialPos,
                                 static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f), static_cast<gp_scalar>(0.0f), 0};
      initialState.setRabbitPosition(path[0].start);
      initialState.setRabbitSpeed(crrcsimRabbitSpeed);

      // Copy initial state to the global aircraftState BEFORE history pre-fill
      // so resetHistory() uses the correct position/orientation (not leftover
      // from the previous scenario).
      aircraftState = initialState;

      // Pre-fill history buffer with initial geometry so the NN starts with
      // consistent direction cosines instead of zeros (pathgen-mode only;
      // tracker mode uses TrackerHistoryWindow inside trackerHelper_ instead).
      {
        gp_vec3 tangent;
        if (path.size() > 1)
          tangent = path[1].start - path[0].start;
        else
          tangent = gp_vec3::UnitX();
        double tn = tangent.norm();
        if (tn > 1e-6) tangent = tangent / tn;
        else tangent = gp_vec3::UnitX();
        aircraftState.resetHistory(path[0].start, tangent);
      }

      // 030 M11.preA — Tracker-mode helper scenario init (after chase
      // pose is built from FDM post-reset state). Pre-fills 6-slot beacon
      // history with source[0] projection × 6, seeds crash hull PRNG,
      // resets NN recurrent state. No-op when mode != "tracker".
      // 030 V1 priming — source library lives on the worker-resident
      // init_; pathSelector indexes into init_.sourceList with modulo
      // wraparound (matching minisim's mapping and the prior autoc-side
      // sourceList[i % gSourceTrajectoryList.size()] behavior in
      // buildEvalData pre-priming).
      if (trackerModeActive
          && !init_.sourceList.empty()
          && nnController_) {
        const size_t srcIdx = static_cast<size_t>(pathSelector) % init_.sourceList.size();
        const auto& source = init_.sourceList.at(srcIdx);
        if (!source.samples.empty()) {
          trackerHelper_.initScenario(source, activeScenario, init_,
                                      aircraftState, *nnController_);
        }
      }

      aircraftStates.push_back(aircraftState);
      // 041 T035 — slot 0 mirrors the pre-loop initial state, which is NOT a
      // scored tick. Kept index-aligned with aircraftStates so the zip at
      // scenario end is a straight walk; the value is never read (the initial
      // state becomes ScenarioTicks::initialState, which has no score).
      stepScoreSteps_.push_back(0.0f);
      envelopeSecsSteps_.push_back(0.0f);
      stepScorePrevTangent_ = gp_vec3::UnitX();
      envelope_.reset();
      // 045 perf #8: only populate debugSamples for elite reeval
      if (evalData.isEliteReeval && debugSamplesCurrentPath.empty()) {
        DebugSample sample;
        sample.pathIndex = pathSelector;
        sample.stepIndex = 0;
        sample.simTimeMsec = static_cast<gp_scalar>(0.0f);
        sample.dtSec = static_cast<gp_scalar>(Global::dt);
        sample.simSteps = static_cast<gp_scalar>(Global::Simulation->getSimulationTimeSinceReset() / 1000.0);
        sample.velRelGround = initialVel;
        sample.velRelAirmass = gp_vec3::Zero();
        sample.position = initialPos;
        sample.velocity = initialVel;
        sample.acceleration = gp_vec3::Zero();
        sample.accelPast = gp_vec3::Zero();
        sample.angularRates = gp_vec3::Zero();
        sample.angularAccelPast = gp_vec3::Zero();
        sample.quatDotPast = gp_quat::Identity();
        sample.windBody = gp_vec3::Zero();
        sample.orientation = initialQuat;
        sample.pitchCommand = static_cast<gp_scalar>(0.0f);
        sample.rollCommand = static_cast<gp_scalar>(0.0f);
        sample.throttleCommand = static_cast<gp_scalar>(0.0f);
        sample.elevatorSim = static_cast<gp_scalar>(0.0f);
        sample.aileronSim = static_cast<gp_scalar>(0.0f);
        sample.throttleSim = static_cast<gp_scalar>(0.0f);
        sample.massKg = static_cast<gp_scalar>(eom01 ? eom01->getMass() * SLUG_TO_KG : 0.0f);
        sample.density = static_cast<gp_scalar>(eom01 ? eom01->getDensity() * SCF_TO_KCM : 0.0f);
        sample.gravity = static_cast<gp_scalar>(eom01 ? eom01->getGravity() * FEET_TO_METERS : 0.0f);
        sample.alpha = static_cast<gp_scalar>(eom01 ? eom01->getAlpha() : 0.0f);
        sample.beta = static_cast<gp_scalar>(eom01 ? eom01->getBeta() : 0.0f);
        sample.vRelWind = static_cast<gp_scalar>(eom01 ? eom01->getVRelWind() * FEET_TO_METERS : 0.0f);
        if (eom01) {
          CRRCMath::Vector3 vLocal = eom01->getVLocal();
          sample.vLocal = gp_vec3{
              static_cast<gp_scalar>(vLocal(0) * FEET_TO_METERS),
              static_cast<gp_scalar>(vLocal(1) * FEET_TO_METERS),
              static_cast<gp_scalar>(vLocal(2) * FEET_TO_METERS)};
          CRRCMath::Vector3 vLocalDot = eom01->getVLocalDot();
          sample.vLocalDot = gp_vec3{
              static_cast<gp_scalar>(vLocalDot(0) * FEET_TO_METERS),
              static_cast<gp_scalar>(vLocalDot(1) * FEET_TO_METERS),
              static_cast<gp_scalar>(vLocalDot(2) * FEET_TO_METERS)};
          CRRCMath::Vector3 omegaBody = eom01->getOmegaBody();
          sample.omegaBody = gp_vec3{
              static_cast<gp_scalar>(omegaBody(0)),
              static_cast<gp_scalar>(omegaBody(1)),
              static_cast<gp_scalar>(omegaBody(2))};
          CRRCMath::Vector3 omegaDotBody = eom01->getOmegaDot();
          sample.omegaDotBody = gp_vec3{
              static_cast<gp_scalar>(omegaDotBody(0)),
              static_cast<gp_scalar>(omegaDotBody(1)),
              static_cast<gp_scalar>(omegaDotBody(2))};
          sample.latGeoc = static_cast<gp_scalar>(eom01->getLatGeocentric());
          sample.lonGeoc = static_cast<gp_scalar>(eom01->getLonGeocentric());
          sample.radiusToVehicle = static_cast<gp_scalar>(eom01->getRadiusToVehicle() * FEET_TO_METERS);
        } else {
          sample.vLocal = gp_vec3::Zero();
          sample.vLocalDot = gp_vec3::Zero();
          sample.omegaBody = gp_vec3::Zero();
          sample.omegaDotBody = gp_vec3::Zero();
          sample.latGeoc = static_cast<gp_scalar>(0.0f);
          sample.lonGeoc = static_cast<gp_scalar>(0.0f);
          sample.radiusToVehicle = static_cast<gp_scalar>(0.0f);
        }
        sample.latDotPast = static_cast<gp_scalar>(eom01 ? eom01->getLatDotPast() : 0.0f);
        sample.lonDotPast = static_cast<gp_scalar>(eom01 ? eom01->getLonDotPast() : 0.0f);
        sample.radiusDotPast = static_cast<gp_scalar>(eom01 ? eom01->getRadiusDotPast() * FEET_TO_METERS : 0.0f);
        sample.rngState16 = CRRC_Random::getState16();
        sample.rngState32 = CRRC_Random::getState32();
        debugSamplesCurrentPath.push_back(sample);
      }

      // Increment evaluation counter BEFORE any logging (needed for warmup check)
      evalCounter++;

      // reset commands to default (045 F-17: inputs->elevator, not prop inputs->pitch)
      inputs->elevator = pitchCommand = 0;
      inputs->aileron = rollCommand = 0;
      inputs->throttle = throttleCommand = 0;
      return;
    }

    // get actual velocity vector from FDM (in feet/s, convert to m/s) - ground speed
    CRRCMath::Vector3 fdm_velocity = Global::aircraft->getFDM()->getVel();
    gp_vec3 velocity_vector{
        fdm_velocity(0) * FEET_TO_METERS,  // North
        fdm_velocity(1) * FEET_TO_METERS,  // East
        fdm_velocity(2) * FEET_TO_METERS   // Down
    };
    if (isnan(velocity_vector[0]) || isnan(velocity_vector[1]) || isnan(velocity_vector[2]))
    {
      velocity_vector = gp_vec3::Zero();
    }

    // compute ground speed magnitude (consistent with velocity vector)
    gp_scalar v = velocity_vector.norm();
    if (isnan(v) || isinf(v))
    {
      v = 0.0f;
    }

    // Access native quaternion from EOM01 FDM instead of reconstructing from Euler angles
    const std::vector<Path>& path = *activePath_;
    gp_quat q;

    // 045 perf #8: use cached EOM01* pointer instead of per-tick dynamic_cast
    refreshFdmCache();
    EOM01* eom01 = cachedEom01_;
    if (eom01) {
      // Use native quaternion components from EOM01 (w, x, y, z format)
      q = gp_quat(eom01->getQuatW(), eom01->getQuatX(), eom01->getQuatY(), eom01->getQuatZ());
    } else {
      // ERROR: We must use native quaternion for consistency - no fallback allowed
      std::cerr << "FATAL ERROR: FDM is not EOM01 type - cannot access native quaternion!" << std::endl;
      exit(1);
    }
    q.normalize();

    // position — raw FDM coordinates (sim altitude ~-25m NED)
    gp_vec3 p{static_cast<gp_scalar>(Global::aircraft->getPos()(0) * FEET_TO_METERS),
              static_cast<gp_scalar>(Global::aircraft->getPos()(1) * FEET_TO_METERS),
              static_cast<gp_scalar>(Global::aircraft->getPos()(2) * FEET_TO_METERS)};
    if (isnan(p[0]) || isnan(p[1]) || isnan(p[2]))
    {
      p = gp_vec3::Zero();
    }

    // Advance rabbit odometer each eval tick (using dt computed before lastUpdateTimeMsec was updated)
    // 030 M11.preA — Rabbit odometer + path index advancement is pathgen-
    // specific. In tracker mode the source-cursor inside trackerHelper_
    // drives target progression instead.
    const bool trackerActiveTick = (init_.mode == Mode::TRACKER);
    if (!trackerActiveTick) {
      // Pathgen mode (existing): advance rabbit odometer + walk path.
      if (evalDtSec > 0.0f && evalDtSec < 1.0f) {  // Guard against huge jumps
        double simTimeSec = simTimeMsec / 1000.0;
        crrcsimRabbitSpeed = static_cast<gp_scalar>(
            getSpeedAtTime(rabbitSpeedProfile, simTimeSec));
        rabbitOdometer += crrcsimRabbitSpeed * evalDtSec;
      }
      while (pathIndex < static_cast<int>(path.size()) - 2 &&
             path.at(pathIndex).distanceFromStart < rabbitOdometer) {
        pathIndex++;
      }
    }

    // Update sim state in AircraftState in-place to preserve temporal history
    aircraftState.setThisPathIndex(pathIndex);
    aircraftState.setRelVel(v);
    aircraftState.setVelocity(velocity_vector);
    aircraftState.setOrientation(
        trackerActiveTick ? q : applyBoardAlignToQuat(q));
    aircraftState.setPosition(p - pathOriginOffset);  // store virtual position
    // NN controller reads previous commands as feedback inputs — preserve them.
    aircraftState.setSimTimeMsec(simTimeMsec);
    // 038 P0-D-3: record the steady wind (local airmass, NED, m/s) the FDM
    // applied this tick, so realized gusty wind is auditable in the dmp
    // (previously never set → zeros). getLastLocalAirmass() is NED ft/s;
    // convert to m/s exactly like velocity_vector above. eom01 is non-null here
    // (checked at the quaternion access above).
    {
      CRRCMath::Vector3 windLocalFtps = eom01->getLastLocalAirmass();  // NED, ft/s
      gp_vec3 windNed{
          static_cast<gp_scalar>(windLocalFtps(0) * FEET_TO_METERS),  // North
          static_cast<gp_scalar>(windLocalFtps(1) * FEET_TO_METERS),  // East
          static_cast<gp_scalar>(windLocalFtps(2) * FEET_TO_METERS)   // Down
      };
      if (isnan(windNed[0]) || isnan(windNed[1]) || isnan(windNed[2])) {
        windNed = gp_vec3::Zero();
      }
      aircraftState.setWindVelocity(windNed);
    }
    aircraftState.setRabbitOdometer(rabbitOdometer);
    aircraftState.setRabbitSpeed(crrcsimRabbitSpeed);

    // Body angular rates (rad/s, standard aerospace RHR) AS THE FC DELIVERS THEM:
    // 044 FR-008 -- the 25 Hz gyro PT1 runs at the 5 ms FDM sub-step
    // (sensorSubstep) and this 20 Hz gather READS it -- filter at the FC rate,
    // then sample. (Filtering here, at 20 Hz, was the 2026-09-07 Nyquist failure.)
    // Before the first sub-step of a scenario the chain is seeded from the raw
    // sample, so the first read is the raw value, never zero.
    if (eom01) {
      if (!fcSensors_) { fcSensors_.emplace(Global::dt); fcSensorsDtSec_ = Global::dt; }
      if (!fcSensors_->seeded()) {
        gp_vec3 g0, sf0;
        if (rawImuSample(g0, sf0)) fcSensors_->step(g0, sf0);
      }
      aircraftState.setGyroRates(fcSensors_->gyro());
    }

    CrashReason crashReason = CrashReason::None;

    // 041 P2-3 — ONE arena. Pathgen used to terminate on a hardcoded
    // 70 / 7 / 120 envelope (SIM_PATH_RADIUS_LIMIT + SIM_MIN/MAX_ELEVATION)
    // while telling its own network about FlightArena's 80 / 5 / 100. Both
    // modes now use `checkArenaBounds` against `init_.flightArena` — the same
    // struct the gather reads — so what the policy is told and what ends the
    // scenario are the same cylinder. Tracker still routes through
    // helper.tick(), which calls the same function plus the hull-strike check.
    //
    // ⚠️ VIRTUAL position, not the raw FDM one. The old check used raw `p`
    // because its constants were raw-frame; checkArenaBounds does the
    // SIM_INITIAL_ALTITUDE conversion itself, from the state.
    if (!trackerActiveTick) {
      if (autoc::eval::checkArenaBounds(aircraftState, init_.flightArena) !=
          autoc::eval::ArenaEgressKind::NONE) {
        crashReason = CrashReason::Eval;
      }
    }

    // sim crashed? — applies in BOTH modes (FDM-physics-NaN propagation, etc.)
    if (Global::Simulation->getState() == STATE_CRASHED)
    {
      crashReason = CrashReason::Sim;
    }

    // Time limit applies in both modes.
    if (simTimeMsec > SIM_TOTAL_TIME_MSEC)
    {
      crashReason = CrashReason::TimeLimit;
    }

    if (!trackerActiveTick) {
      // Pathgen RabbitComplete (chase walked path to end).
      if (pathIndex >= path.size() - 3) {
        crashReason = CrashReason::RabbitComplete;
      }
    } else {
      // Tracker source-exhaustion = "out of source samples" — semantically
      // equivalent to RabbitComplete (scenario ran to end without crash).
      if (trackerHelper_.sourceExhausted()) {
        crashReason = CrashReason::RabbitComplete;
      }
    }

    // 030 V1.5 fix (2026-05-08) — bug in M11.preA: tracker arena egress /
    // hull strike from helper.tick() was set on `crashReason` but the
    // function had ALREADY passed this early-exit (helper.tick() runs
    // later in the function), so the egress was silently ignored.
    // Symptom: chase craft flew well outside the 80 m arena (max
    // dhome=758 m observed) without recording a crash.
    //
    // Refactor: hoist the save+send+return body into a lambda
    // (`finalizeScenarioOnCrash`) callable from BOTH the external-crash
    // checkpoint here and a NEW post-NN-tick checkpoint below. Returns
    // true when crash handled (caller must `return;`); false when the
    // current tick is non-crash and execution should continue.
    auto finalizeScenarioOnCrash = [&]() -> bool {
      if (crashReason == CrashReason::None) return false;
#ifdef DETAILED_LOGGING
      std::cout << "sim: " << crashReasonToString(crashReason) << " time: " << simTimeMsec << " idx: " << pathIndex << " size: " << path.size() << std::endl;
#endif

      if (evalData.liteResults) {
        // 045 perf #1: in-worker scoring path for non-elite training evals.
        // Builds the exact same EvalTick zip into a reusable scratch buffer,
        // runs computeSingleScenarioScore (shared single source of truth with
        // parent-side computeScenarioScores), and skips populating giant
        // EvalResults tick/path/debug/physics vectors (~5000x wire cut).
        liteScratchTicks_.clear();
        if (aircraftStates.size() > 1) {
          liteScratchTicks_.reserve(aircraftStates.size() - 1);
          for (size_t k = 1; k < aircraftStates.size(); ++k) {
            EvalTick tick(aircraftStates[k]);
            const size_t j = k - 1;
            if (j < trackerCameraViewSteps_.size())   tick.cameraView   = trackerCameraViewSteps_[j];
            if (j < trackerTargetSampleSteps_.size()) tick.targetSample = trackerTargetSampleSteps_[j];
            if (k < stepScoreSteps_.size())    tick.stepScore    = stepScoreSteps_[k];
            if (k < envelopeSecsSteps_.size()) tick.envelopeSecs = envelopeSecsSteps_[k];
            liteScratchTicks_.push_back(std::move(tick));
          }
        }
        ScenarioScore sc = computeSingleScenarioScore(
            path, liteScratchTicks_, crashReason, scoringParams_);
        evalResultsLite_.scenarioScores.push_back(std::move(sc));
        evalResultsLite_.totalTicks += liteScratchTicks_.size();

        aircraftStates.clear();
        stepScoreSteps_.clear();
        envelopeSecsSteps_.clear();
        trackerCameraViewSteps_.clear();
        trackerTargetSampleSteps_.clear();
        debugSamplesCurrentPath.clear();
        gCurrentPhysicsTrace.clear();

#ifdef DETAILED_LOGGING
        RandGaussTrace::dumpAndClearEventLog();
#endif

        if (++pathSelector < static_cast<int>(init_.pathList.size())) {
          activePath_ = &init_.pathList.at(pathSelector);
        } else {
          sendRPC(*socket_, evalResultsLite_);
          evalDataEmpty = true;
          evalResultsLite_.clear();
        }
        return true;
      }

      // Full EvalResults path (EliteReeval and EvaluateMode=1): unchanged schema.
      // save the crash state
      evalResults.crashReasonList.push_back(crashReason);

      // save the results list (with origin offset for renderer raw reconstruction)
      ScenarioMetadata pathMeta = makePerEvalMeta(init_, evalData, static_cast<size_t>(pathSelector));
      pathMeta.originOffset = pathOriginOffset;
      evalResults.scenarioList.push_back(pathMeta);

      // 041 T021 — emit the GROUPED record. `aircraftStates` still carries the
      // pre-loop initial state at slot 0 (pushed once before the tick loop);
      // that state now goes into its OWN NAMED FIELD and the stepped ticks
      // become the series. This is the push site where the offset was born:
      // the state list was pushed with slot 0 while the camera/target buffers
      // were not, so they started one tick apart and every consumer had to
      // know it. There is nothing left to know.
      ScenarioTicks scenarioTicks;
      if (!aircraftStates.empty()) {
        scenarioTicks.initialState = aircraftStates.front();
        scenarioTicks.ticks.reserve(aircraftStates.size() - 1);
        for (size_t k = 1; k < aircraftStates.size(); ++k) {
          EvalTick tick(aircraftStates[k]);
          // Tracker members ride WITH their tick. Both buffers are appended
          // once per stepped tick, so index k-1 is this tick's sample; in
          // pathgen they are empty and the members stay absent.
          const size_t j = k - 1;
          if (j < trackerCameraViewSteps_.size())   tick.cameraView   = trackerCameraViewSteps_[j];
          if (j < trackerTargetSampleSteps_.size()) tick.targetSample = trackerTargetSampleSteps_[j];
          // 041 T035 — these two ARE index-aligned with aircraftStates (slot 0
          // is the initial state in both), so they index by k, not k-1.
          if (k < stepScoreSteps_.size())    tick.stepScore    = stepScoreSteps_[k];
          if (k < envelopeSecsSteps_.size()) tick.envelopeSecs = envelopeSecsSteps_[k];
          scenarioTicks.ticks.push_back(std::move(tick));
        }
      }
      evalResults.tickList.push_back(std::move(scenarioTicks));
      aircraftStates.clear();
      stepScoreSteps_.clear();
      envelopeSecsSteps_.clear();

      trackerCameraViewSteps_.clear();
      trackerTargetSampleSteps_.clear();
      // Per-scenario telemetry counters (M7d.b). hullStrikeCount = hull
      // p_crash fires this scenario; arenaEgressCount = 1 if scenario
      // terminated via Eval (arena egress) else 0.
      evalResults.hullStrikeCount.push_back(
          (init_.mode == Mode::TRACKER) ? trackerHelper_.hullFiredCount() : 0);
      evalResults.arenaEgressCount.push_back(
          (crashReason == CrashReason::Eval) ? 1 : 0);
      // Only send physics trace data for elite reeval (expensive, only needed for divergence analysis)
      if (evalData.isEliteReeval) {
        if (!debugSamplesCurrentPath.empty()) {
          evalResults.debugSamples.push_back(debugSamplesCurrentPath);
        } else {
          evalResults.debugSamples.emplace_back();
        }
        if (!gCurrentPhysicsTrace.empty()) {
          evalResults.physicsTrace.push_back(gCurrentPhysicsTrace);
        } else {
          evalResults.physicsTrace.emplace_back();
        }
      }
      // Always clear trace buffers (whether sent or not)
      debugSamplesCurrentPath.clear();
      gCurrentPhysicsTrace.clear();

#ifdef DETAILED_LOGGING
      // Dump ordered RandGauss event log for this path (noisy)
      RandGaussTrace::dumpAndClearEventLog();
#endif

      // prepare for the next path if any
      if (++pathSelector < static_cast<int>(init_.pathList.size()))
      {
        activePath_ = &init_.pathList.at(pathSelector);
      }
      else
      {
        // send the results back
#ifdef DETAILED_LOGGING
        evalResults.dump(std::cout);
#endif
        sendRPC(*socket_, evalResults);
        evalDataEmpty = true;
        evalResults.pathList.clear();
        evalResults.tickList.clear();
        evalResults.crashReasonList.clear();
        evalResults.scenarioList.clear();
        evalResults.arenaEgressCount.clear();
        evalResults.hullStrikeCount.clear();
        evalResults.debugSamples.clear();
        evalResults.physicsTrace.clear();
      }
      return true;
    };

    // First crash checkpoint: external conditions set crashReason above
    // (FDM STATE_CRASHED, TimeLimit, RabbitComplete, pathgen-mode raw OOB).
    // Tracker arena egress / hull strike fire LATER (in helper.tick());
    // they are caught at the second checkpoint after the NN tick block.
    if (finalizeScenarioOnCrash()) return;

    // 041 T037/T039 (FR-018a) — SCORE THE TICK, HERE, ONCE, BEFORE THE NN.
    //
    // Moved above the eval at T037. The ordering question that made this look
    // hard is SOLVED, and the answer is that it was never a real asymmetry:
    // pathgen's rabbit is `path[pathIndex]` and the tracker's target is
    // `source_->samples[cursor_]` — both are LOOKUPS into a preloaded
    // trajectory, so the tick's geometry is knowable before the policy acts in
    // BOTH modes. No tick k−1 fallback anywhere.
    //
    // Why it has to be before: `IN_ENVELOPE` must describe the tick the policy
    // is DECIDING. Scored after the forward pass it would describe the tick the
    // policy already decided — a value that looks correct in the dmp and was
    // never available to the controller.
    //
    // Why the value does not change by moving: the NN eval writes only
    // pitch/roll/throttle COMMANDS; position, orientation and the target lookup
    // are all fixed before it runs. This is a relocation, and T036's
    // determinism + materially-same gate is what proves it stayed one.
    {
      const FitnessComputer scorer(
          init_.fitDistScaleBehind, init_.fitDistScaleAhead, init_.fitConeAngleDeg,
          init_.fitStreakThreshold,
          std::max(1, static_cast<int>(init_.fitStreakRampSec /
                                       (gEvalUpdateIntervalMsec / 1000.0))),
          1.0 /* multiplier unused: raw step score only */,
          init_.fitCoreRadius, init_.fitApexOffset, init_.fitGoalAlong,
          init_.fitCoreAngleDeg, init_.fitStreakDecayRatio);

      gp_vec3 rabbitPosition = gp_vec3::Zero();
      gp_vec3 tangent = stepScorePrevTangent_;
      bool haveGeometry = false;

      if (init_.mode == Mode::TRACKER) {
        gp_vec3 targetVel = gp_vec3::Zero();
        if (trackerHelper_.peekTargetGeometry(init_, rabbitPosition, targetVel)) {
          const double vn = targetVel.norm();
          if (vn > 0.01) { tangent = targetVel / vn; stepScorePrevTangent_ = tangent; }
          haveGeometry = true;
        }
      } else if (!path.empty()) {
        const int pathIndex = std::clamp(aircraftState.getThisPathIndex(), 0,
                                         static_cast<int>(path.size()) - 1);
        rabbitPosition = path.at(pathIndex).start;
        if (pathIndex + 1 < static_cast<int>(path.size())) {
          gp_vec3 t = path.at(pathIndex + 1).start - path.at(pathIndex).start;
          const double tn = t.norm();
          if (tn > 0.01) { tangent = t / tn; stepScorePrevTangent_ = tangent; }
        }
        haveGeometry = true;
      }

      float stepScore = 0.0f;
      gp_vec3 scoreGradBody = gp_vec3::Zero();
      if (haveGeometry) {
        const gp_vec3 offset = aircraftState.getPosition() - rabbitPosition;
        const double along = offset.dot(tangent);
        const double lateralDist = (offset - along * tangent).norm();
        const auto terms = scorer.decomposeStepScore(along, lateralDist);
        stepScore = static_cast<float>(terms.score);

        // 041 P2-2 (FR-039) — SCORE_GRAD_*: the improvement direction, from the
        // SAME geometry and the SAME FitnessComputer instance that just
        // produced the score. Computed here rather than in the gather for the
        // producer/copier reason that governs every other new slot, and
        // computed from `terms`' own inputs so the two can never describe
        // different ticks.
        //
        // Weighted by the streak multiplier the tick would earn, because the
        // gradient's DECISION value scales with how much reward is at stake:
        // the same 0.1/m uphill matters five times more mid-streak than cold.
        //
        // ⚠️ `scorer` is constructed with multiplier 1.0 (raw step score only)
        // and its streak state is not advanced here, so the multiplier is taken
        // from the envelope accumulator that IS advanced below — one streak
        // counter for the tick, not two.
        const gp_vec3 gradWorld = scorer.scoreGradientWorld(offset, tangent);
        // world → body, the same convention as inwardBodyDirection.
        scoreGradBody = aircraftState.getOrientation().inverse() * gradWorld;
      }

      // The envelope accumulator. Mechanics are shared with M2
      // (autoc/eval/envelope_state.h) — reset on envelope EXIT only, wall-clock
      // milliseconds so a cadence change re-derives rather than silently
      // rescales, LINEAR normalization against FitStreakRampSec.
      envelope_.advance(stepScore >= static_cast<float>(init_.fitStreakThreshold),
                        static_cast<double>(gEvalUpdateIntervalMsec),
                        init_.fitStreakRampSec,
                        init_.fitStreakDecayRatio);
      const float envelopeSecs =
          static_cast<float>(envelope_.normalizedSecs(init_.fitStreakRampSec));

      // 041 P2-2 — the streak multiplier this tick earns, from the SAME
      // accumulator, using the SAME ramp the objective uses
      // (FitnessComputer::applyStreak: 1 + (max−1)·count/stepsToMax, and
      // envelopeSecs is already count/stepsToMax normalized and clamped).
      // Derived from the one accumulator rather than a second streak counter —
      // two counters that agree today is exactly the shape T036 was about.
      const double scoreGradMultiplier =
          1.0 + (init_.fitStreakMultiplierMax - 1.0) * static_cast<double>(envelopeSecs);

      // M1 only. In tracker mode the flag is NOT the step score — it is the
      // direct-perception estimate, produced inside trackerHelper_.tick() from
      // what the camera actually returned (T038). Writing the exact geometric
      // answer here would hand M2 an oracle it has no way to compute in the
      // air, which is the whole distinction the two tasks exist to preserve.
      //
      // ⚠️ 041 P2-2: IN_ENVELOPE and ENVELOPE_SECS are no longer NN INPUTS —
      // ablation showed zeroing IN_ENVELOPE *improves* path-5 score by 0.3% and
      // ENVELOPE_SECS costs 0.2%, both inside noise, for two slots. The state
      // below is still carried and still RECORDED: M2's perception estimator is
      // built on the same accumulator, and the envelope trace is what the
      // tracking metrics are read from.
      if (init_.mode != Mode::TRACKER) {
        aircraftState.setInEnvelope(envelope_.in_envelope);
        aircraftState.setEnvelopeSecs(static_cast<gp_scalar>(envelopeSecs));
      }

      // 041 P2-2 — the score gradient, M1's exact closed form. Zero when there
      // is no geometry this tick, which is the honest answer: no target, no
      // uphill direction.
      aircraftState.setScoreGradBody(
          scoreGradBody * static_cast<gp_scalar>(scoreGradMultiplier));

      // 041 P2-2 — Es and the boundary closure rate, mode-agnostic, both
      // gathers copy them. Written from the SAME `init_.flightArena` the gather
      // reads and the termination check enforces, so the energy datum and the
      // containment floor cannot be two different heights.
      autoc::eval::writeCraftObservations(aircraftState, init_.flightArena);

      // Body-frame SPECIFIC FORCE (T039) — mode-agnostic, both gathers copy it.
      // Computed here, worker-side, because this is where FDM gravity is in
      // scope; on hardware the equivalent value arrives finished over MSP and
      // the gather likewise only copies.
      //
      // ⚠️ ft-based throughout: `getAccel()` is v_V_dot_local in ft/s² and
      // `getGravity()` is the FDM's own gravity in ft/s². Dividing one by the
      // other makes the result unit-free, so no ft→m conversion happens here
      // and none can be forgotten.
      if (init_.enableAccelInputs != 0 && eom01) {
        // 044 FR-008 -- the FC's 15 Hz accel biquad (~15 ms group delay) runs at
        // the sub-step with the gyro filter; this gather reads it (seeded above).
        aircraftState.setSpecificForceG(fcSensors_->accel());
      }

      // ⚠️ Recording is UNCONDITIONAL — the ablation gates above suppress the
      // NN INPUT, never the recorded column. An ablation run must still produce
      // a truthful envelope trace, or the T068 matrix would be comparing arms
      // it can no longer measure.
      stepScoreSteps_.push_back(stepScore);
      envelopeSecsSteps_.push_back(envelopeSecs);
    }

    // 030 M11.preA — Mode-aware NN evaluation block.
    //   Tracker mode: helper.tick() projects beacons + shifts history,
    //     gathers TrackerInputs (45 floats including arena-distance), runs
    //     evaluateTracker, returns per-tick crash signal (HullStrike or
    //     arena egress).
    //   Pathgen mode (existing): direction-cosine target-history capture,
    //     nnController_->evaluate against rabbit-odometer-driven path.
    if (init_.mode == Mode::TRACKER) {
      if (nnController_) {
        CrashReason trackerCrash =
            trackerHelper_.tick(aircraftState, *nnController_, init_,
                                evalData.pCrashThisGen);
        if (trackerCrash != CrashReason::None && crashReason == CrashReason::None) {
          crashReason = trackerCrash;
        }
      }
      // Per-tick M2 dmp recording — push helper's lastCameraView /
      // lastTargetSample into per-path buffers in lockstep with the
      // aircraftStates push below. Pushed into evalResults at path-end.
      trackerCameraViewSteps_.push_back(trackerHelper_.lastCameraView());
      trackerTargetSampleSteps_.push_back(trackerHelper_.lastTargetSample());
    } else {
      // Pathgen mode (unchanged): capture temporal history (direction
      // cosines, 023) before NN evaluation.
      {
        VectorPathProvider pathProvider(path, aircraftState.getThisPathIndex());
        gp_vec3 targetPos = getInterpolatedTargetPosition(
            pathProvider, rabbitOdometer, 0.0f);
        gp_vec3 craftToTarget = targetPos - aircraftState.getPosition();
        gp_vec3 target_local = aircraftState.getOrientation().inverse() * craftToTarget;
        float distance = static_cast<float>(target_local.norm());

        // Path tangent for singularity fallback
        gp_vec3 posAhead = getInterpolatedTargetPosition(pathProvider, rabbitOdometer, 0.5f);
        gp_vec3 tangent = posAhead - targetPos;
        double tn = tangent.norm();
        gp_vec3 tangent_body = (tn > 1e-6)
            ? aircraftState.getOrientation().inverse() * (tangent / tn)
            : gp_vec3::UnitX();

        gp_vec3 dir = computeTargetDir(target_local, distance, tangent_body);
        aircraftState.setRabbitPosition(targetPos);
        aircraftState.recordErrorHistory(dir, distance, simTimeMsec,
                                         aircraftState.craftSampleNow());  // 044 FR-002
      }

      // Evaluate pathgen NN controller. Use the per-span member
      // `nnController_` so recurrent hidden state (spec 027) persists
      // across ticks. Fired on NN-eval cadence only — the `shouldEval`
      // gate above enforces this.
      if (nnController_) {
        VectorPathProvider pathProvider(path, aircraftState.getThisPathIndex());
        nnController_->evaluate(aircraftState, pathProvider);
      }
    }

    // Save post-eval state for results
    aircraftStates.push_back(aircraftState);

    // 030 V1.5 fix (2026-05-08) — second crash checkpoint. helper.tick()
    // above may have set crashReason from arena egress (FR-016) or hull
    // strike (FR-008b); finalize the scenario here so the egress tick is
    // recorded (aircraftStates.push_back above already captured it,
    // matching minisim's stepOnce-then-push pattern). Pre-fix: tracker
    // egress was silently ignored, chase craft flew unbounded.
    if (finalizeScenarioOnCrash()) return;
    // 045 perf #8: only populate debugSamples for elite reeval
    if (evalData.isEliteReeval && debugSamplesCurrentPath.size() < DEBUG_SAMPLE_LIMIT) {
      DebugSample sample;
      sample.pathIndex = pathSelector;
      sample.stepIndex = static_cast<int>(aircraftStates.size() - 1);
      sample.simTimeMsec = static_cast<gp_scalar>(simTimeMsec);
      sample.dtSec = static_cast<gp_scalar>(Global::dt);
      sample.simSteps = static_cast<gp_scalar>(Global::Simulation->getSimulationTimeSinceReset() / 1000.0);
      if (eom01) {
        CRRCMath::Vector3 vGround = eom01->getVelRelGroundVec();
        sample.velRelGround = gp_vec3{
            static_cast<gp_scalar>(vGround(0) * FEET_TO_METERS),
            static_cast<gp_scalar>(vGround(1) * FEET_TO_METERS),
            static_cast<gp_scalar>(vGround(2) * FEET_TO_METERS)};
        CRRCMath::Vector3 vAir = eom01->getVelRelAirmassVec();
        sample.velRelAirmass = gp_vec3{
            static_cast<gp_scalar>(vAir(0) * FEET_TO_METERS),
            static_cast<gp_scalar>(vAir(1) * FEET_TO_METERS),
            static_cast<gp_scalar>(vAir(2) * FEET_TO_METERS)};
      } else {
        sample.velRelGround = velocity_vector;
        sample.velRelAirmass = gp_vec3::Zero();
      }
      sample.position = p;
      sample.velocity = velocity_vector;
      if (eom01) {
        CRRCMath::Vector3 accelFdm = eom01->getAccel();
        sample.acceleration = gp_vec3{
            static_cast<gp_scalar>(accelFdm(0) * FEET_TO_METERS),
            static_cast<gp_scalar>(accelFdm(1) * FEET_TO_METERS),
            static_cast<gp_scalar>(accelFdm(2) * FEET_TO_METERS)};
        CRRCMath::Vector3 accelPast = eom01->getAccelPast();
        sample.accelPast = gp_vec3{
            static_cast<gp_scalar>(accelPast(0) * FEET_TO_METERS),
            static_cast<gp_scalar>(accelPast(1) * FEET_TO_METERS),
            static_cast<gp_scalar>(accelPast(2) * FEET_TO_METERS)};
        CRRCMath::Vector3 pqr = eom01->getPQR();
        sample.angularRates = gp_vec3{
            static_cast<gp_scalar>(pqr(0)),
            static_cast<gp_scalar>(pqr(1)),
            static_cast<gp_scalar>(pqr(2))};
        CRRCMath::Vector3 omegaDotPast = eom01->getOmegaDotPast();
        sample.angularAccelPast = gp_vec3{
            static_cast<gp_scalar>(omegaDotPast(0)),
            static_cast<gp_scalar>(omegaDotPast(1)),
            static_cast<gp_scalar>(omegaDotPast(2))};
        double quatDotArr[4]; eom01->getQuatDotPast(quatDotArr);
        sample.quatDotPast = gp_quat(
            static_cast<gp_scalar>(quatDotArr[0]),
            static_cast<gp_scalar>(quatDotArr[1]),
            static_cast<gp_scalar>(quatDotArr[2]),
            static_cast<gp_scalar>(quatDotArr[3]));
        CRRCMath::Vector3 windBodyFdm = eom01->getWindBody();
        sample.windBody = gp_vec3{
            static_cast<gp_scalar>(windBodyFdm(0) * FEET_TO_METERS),
            static_cast<gp_scalar>(windBodyFdm(1) * FEET_TO_METERS),
            static_cast<gp_scalar>(windBodyFdm(2) * FEET_TO_METERS)};
        sample.massKg = static_cast<gp_scalar>(eom01->getMass() * SLUG_TO_KG);
        sample.density = static_cast<gp_scalar>(eom01->getDensity() * SCF_TO_KCM);
        sample.gravity = static_cast<gp_scalar>(eom01->getGravity() * FEET_TO_METERS);
        sample.alpha = static_cast<gp_scalar>(eom01->getAlpha());
        sample.beta = static_cast<gp_scalar>(eom01->getBeta());
        sample.vRelWind = static_cast<gp_scalar>(eom01->getVRelWind() * FEET_TO_METERS);
        CRRCMath::Vector3 vLocal = eom01->getVLocal();
        sample.vLocal = gp_vec3{
            static_cast<gp_scalar>(vLocal(0) * FEET_TO_METERS),
            static_cast<gp_scalar>(vLocal(1) * FEET_TO_METERS),
            static_cast<gp_scalar>(vLocal(2) * FEET_TO_METERS)};
        CRRCMath::Vector3 vLocalDot = eom01->getVLocalDot();
        sample.vLocalDot = gp_vec3{
            static_cast<gp_scalar>(vLocalDot(0) * FEET_TO_METERS),
            static_cast<gp_scalar>(vLocalDot(1) * FEET_TO_METERS),
            static_cast<gp_scalar>(vLocalDot(2) * FEET_TO_METERS)};
        CRRCMath::Vector3 omegaBody = eom01->getOmegaBody();
        sample.omegaBody = gp_vec3{
            static_cast<gp_scalar>(omegaBody(0)),
            static_cast<gp_scalar>(omegaBody(1)),
            static_cast<gp_scalar>(omegaBody(2))};
        CRRCMath::Vector3 omegaDotBody = eom01->getOmegaDot();
        sample.omegaDotBody = gp_vec3{
            static_cast<gp_scalar>(omegaDotBody(0)),
            static_cast<gp_scalar>(omegaDotBody(1)),
            static_cast<gp_scalar>(omegaDotBody(2))};
        sample.latGeoc = static_cast<gp_scalar>(eom01->getLatGeocentric());
        sample.lonGeoc = static_cast<gp_scalar>(eom01->getLonGeocentric());
        sample.radiusToVehicle = static_cast<gp_scalar>(eom01->getRadiusToVehicle() * FEET_TO_METERS);
        CRRCMath::Vector3 localAirmass = eom01->getLastLocalAirmass();
        sample.localAirmass = gp_vec3{
            static_cast<gp_scalar>(localAirmass(0) * FEET_TO_METERS),
            static_cast<gp_scalar>(localAirmass(1) * FEET_TO_METERS),
            static_cast<gp_scalar>(localAirmass(2) * FEET_TO_METERS)};
        CRRCMath::Vector3 gustBody = eom01->getLastGustBody();
        sample.gustBody = gp_vec3{
            static_cast<gp_scalar>(gustBody(0) * FEET_TO_METERS),
            static_cast<gp_scalar>(gustBody(1) * FEET_TO_METERS),
            static_cast<gp_scalar>(gustBody(2) * FEET_TO_METERS)};
        CRRCMath::Vector3 forceBody = eom01->getLastForceBody();
        sample.forceBody = gp_vec3{
            static_cast<gp_scalar>(forceBody(0) * LBF_TO_N),
            static_cast<gp_scalar>(forceBody(1) * LBF_TO_N),
            static_cast<gp_scalar>(forceBody(2) * LBF_TO_N)};
        CRRCMath::Vector3 momentBody = eom01->getLastMomentBody();
        constexpr double LBFFT_TO_NM = LBF_TO_N * FEET_TO_METERS;
        sample.momentBody = gp_vec3{
            static_cast<gp_scalar>(momentBody(0) * LBFFT_TO_NM),
            static_cast<gp_scalar>(momentBody(1) * LBFFT_TO_NM),
            static_cast<gp_scalar>(momentBody(2) * LBFFT_TO_NM)};
        sample.latDotPast = static_cast<gp_scalar>(eom01->getLatDotPast());
        sample.lonDotPast = static_cast<gp_scalar>(eom01->getLonDotPast());
        sample.radiusDotPast = static_cast<gp_scalar>(eom01->getRadiusDotPast() * FEET_TO_METERS);
      } else {
        sample.acceleration = gp_vec3::Zero();
        sample.accelPast = gp_vec3::Zero();
        sample.angularRates = gp_vec3::Zero();
        sample.angularAccelPast = gp_vec3::Zero();
        sample.quatDotPast = gp_quat::Identity();
        sample.windBody = gp_vec3::Zero();
        sample.massKg = static_cast<gp_scalar>(0.0f);
        sample.density = static_cast<gp_scalar>(0.0f);
        sample.gravity = static_cast<gp_scalar>(0.0f);
        sample.alpha = static_cast<gp_scalar>(0.0f);
        sample.beta = static_cast<gp_scalar>(0.0f);
        sample.vRelWind = static_cast<gp_scalar>(0.0f);
        sample.localAirmass = gp_vec3::Zero();
        sample.gustBody = gp_vec3::Zero();
        sample.forceBody = gp_vec3::Zero();
        sample.momentBody = gp_vec3::Zero();
        sample.vLocal = gp_vec3::Zero();
        sample.vLocalDot = gp_vec3::Zero();
        sample.omegaBody = gp_vec3::Zero();
        sample.omegaDotBody = gp_vec3::Zero();
        sample.latGeoc = static_cast<gp_scalar>(0.0f);
        sample.lonGeoc = static_cast<gp_scalar>(0.0f);
        sample.radiusToVehicle = static_cast<gp_scalar>(0.0f);
        sample.latDotPast = static_cast<gp_scalar>(0.0f);
        sample.lonDotPast = static_cast<gp_scalar>(0.0f);
        sample.radiusDotPast = static_cast<gp_scalar>(0.0f);
      }
      sample.orientation = q;
      sample.pitchCommand = aircraftState.getPitchCommand();
      sample.rollCommand = aircraftState.getRollCommand();
      sample.throttleCommand = aircraftState.getThrottleCommand();
      // 037 actuator dynamics: the *Sim columns below record the PRE-FDM
      // surface COMMAND (the controller output mapped into surface units), NOT
      // the lagged/slew-limited surface the aircraft actually flew. The servo
      // lag+slew and thrust lag live inside the FDM (fdm_larcsim.cpp, per
      // substep) and operate on a copy (myInputs); the actuated surface is a
      // physics detail and is intentionally NOT surfaced here. Recording stays
      // command-honest (NN output), unchanged from pre-037.
      sample.elevatorSim = static_cast<gp_scalar>(-pitchCommand / 2.0);
      sample.aileronSim = static_cast<gp_scalar>(rollCommand / 2.0);
      sample.throttleSim = static_cast<gp_scalar>(autoc::control::inavThrottleCurve(throttleCommand));
      sample.rngState16 = CRRC_Random::getState16();
      sample.rngState32 = CRRC_Random::getState32();
      debugSamplesCurrentPath.push_back(sample);
    }

    // Stage commands to be applied after compute latency.
    // During engage delay window: hold stick centered (pitch/roll=0) with
    // cruise throttle derived from entry speed variation — aircraft coasts
    // on momentum, matching real handoff.
    if (engageDelayTicksRemaining > 0) {
      gPendingCommand.pitch = 0.0f;
      gPendingCommand.roll = 0.0f;
      gPendingCommand.throttle = engageCoastThrottle;
      engageDelayTicksRemaining--;
    } else {
      gPendingCommand.pitch = aircraftState.getPitchCommand();
      gPendingCommand.roll = aircraftState.getRollCommand();
      gPendingCommand.throttle = aircraftState.getThrottleCommand();
    }
    // 045 latency + jitter: per-tick draw from simNoisePRNG_, 2.5σ clamped,
    // hard-clamped to [5, 45] ms so single-slot gPendingCommand never overwrites
    // across 50 ms control frames, quantized to nearest 5 ms physics substep.
    const unsigned long tickLatencyMsec =
        autoc::control::sampleComputeLatencyMsec(
            gComputeLatencyMsec, init_.computeLatencyJitterSigmaMsec, simNoisePRNG_);
    gPendingCommand.readyTimeMsec = simTimeMsec + tickLatencyMsec;
    gPendingCommand.valid = true;

#ifdef DETAILED_LOGGING
    // Log key sensor values that NN can access for diagnostics
    {
      char tbuf[100];
      gp_vec3 velocity_body = aircraftState.getOrientation().inverse() * aircraftState.getVelocity();
      gp_scalar alpha = std::atan2(-velocity_body.z(), velocity_body.x());
      gp_scalar beta = std::atan2(velocity_body.y(), velocity_body.x());
      gp_scalar vel = aircraftState.getRelVel();
      gp_scalar dhome = aircraftState.getPosition().norm();  // distance from virtual origin

      gp_vec3 euler = aircraftState.getOrientation().toRotationMatrix().eulerAngles(2, 1, 0);
      gp_scalar roll_rad = euler[2];
      gp_scalar pitch_rad = euler[1];

      printf("%s: nn_sensors: vel=%8.2f alpha_deg=%8.2f beta_deg=%8.2f dhome=%8.2f velx=%8.2f vely=%8.2f velz=%8.2f roll_rad=%8.4f pitch_rad=%8.4f\n",
             get_iso8601_timestamp(tbuf, sizeof(tbuf)),
             vel, alpha * 180.0/M_PI, beta * 180.0/M_PI, dhome,
             aircraftState.getVelocity().x(), aircraftState.getVelocity().y(), aircraftState.getVelocity().z(),
             roll_rad, pitch_rad);
    }
#endif
  }

  // (037: pending-command apply moved to the TOP of this function — see the
  // framesPerEval=1 staging-overwrite fix comment there.)

  // Observational diagnostic capture for ACRO rate commands (045 F-16 / #9:
  // rates sourced directly from the active Cntrl_InavFwRate controller so
  // diagnostic logs can never silently drift from hb1_streamer.xml).
  // 045 perf #1 + #8: skipped in liteResults mode (unused by computeSingleScenarioScore)
  // and uses cached EOM01* / Cntrl_InavFwRate* pointers instead of dynamic_cast/scan.
  if (!evalData.liteResults && !aircraftStates.empty()) {
    refreshFdmCache();
    if (cachedEom01_) {
      CRRCMath::Vector3 omega = cachedEom01_->getOmegaBody();
      const double maxRollRadS  = cachedRateCtrl_ ? (cachedRateCtrl_->effectiveMaxRollRateDps()  * M_PI / 180.0) : 0.0;
      const double maxPitchRadS = cachedRateCtrl_ ? (cachedRateCtrl_->effectiveMaxPitchRateDps() * M_PI / 180.0) : 0.0;
      const double rollExpo  = cachedRateCtrl_ ? cachedRateCtrl_->rollRcExpo()  : 0.0;
      const double pitchExpo = cachedRateCtrl_ ? cachedRateCtrl_->pitchRcExpo() : 0.0;
      PidInternals pid;
      pid.rateCmdP = static_cast<float>(autoc::control::applyInavRcExpo(rollCommand,  rollExpo)  * maxRollRadS);
      pid.rateCmdQ = static_cast<float>(autoc::control::applyInavRcExpo(pitchCommand, pitchExpo) * maxPitchRadS);
      pid.rateAchP = static_cast<float>(omega(0));
      pid.rateAchQ = static_cast<float>(omega(1));
      pid.ffP = static_cast<float>(rollCommand);
      pid.ffQ = static_cast<float>(pitchCommand);
      pid.sat = (std::abs(pitchCommand) >= 1.0 ? 0x1 : 0)
              | (std::abs(rollCommand)  >= 1.0 ? 0x2 : 0);
      aircraftStates.back().setPidInternals(pid);
    }
  }

  // convert cached values to crrcsim scales and return every frame
  inputs->elevator = -pitchCommand / 2.0;         // invert from -1:1 to -0.5:0.5 (crrcsim convention)
  inputs->aileron = rollCommand / 2.0;            // from -1:1 to -0.5:0.5
  // 045 F-08: INAV throttle curve (min_check=1100 / motorstop_on_low=ON / idle=5%)
  inputs->throttle = static_cast<float>(autoc::control::inavThrottleCurve(throttleCommand));

#ifdef DETAILED_LOGGING
  {
    char tbuf[1000];
    printf("%s: final_inputs: elevator:%8.2f aileron:%8.2f throttle:%8.2f (from pitch:%8.2f roll:%8.2f throttle:%8.2f) simTime:%ld eval:%s pending:%s\n",
           get_iso8601_timestamp(tbuf, sizeof(tbuf)),
           inputs->elevator, inputs->aileron, inputs->throttle,
           pitchCommand, rollCommand, throttleCommand,
           simTimeMsec, shouldEval ? "Y" : "N", gPendingCommand.valid ? "Y" : "N");
  }
#endif
}

// 043 t6 (T111/T112a) -- see the header. Identical scaling to getInputData() above.
void T_TX_InterfaceAUTOC::applyPendingSubstep(double subStepTimeMsec, TSimInputs *inputs)
{
  if (!gPendingCommand.valid) return;
  if (subStepTimeMsec + 1e-6 < static_cast<double>(gPendingCommand.readyTimeMsec)) return;
  pitchCommand    = gPendingCommand.pitch;
  rollCommand     = gPendingCommand.roll;
  throttleCommand = gPendingCommand.throttle;
  gPendingCommand.valid = false;
  if (inputs) {
    inputs->elevator = -pitchCommand / 2.0;
    inputs->aileron  = rollCommand / 2.0;
    inputs->throttle = static_cast<float>(autoc::control::inavThrottleCurve(throttleCommand));
  }
}

extern "C" void autoc_apply_pending_substep(double subStepTimeMsec, TSimInputs *inputs)
{
  if (gAutocInterface) gAutocInterface->applyPendingSubstep(subStepTimeMsec, inputs);
}

// 045 perf #8 -- cache EOM01* and Cntrl_InavFwRate* pointers keyed on FDMBase*
// so hot-path ticks and 5 ms sensor substeps avoid dynamic_cast and vector scans.
void T_TX_InterfaceAUTOC::refreshFdmCache() const
{
  FDMBase* fdm = Global::aircraft ? Global::aircraft->getFDM() : nullptr;
  if (fdm == cachedFdm_) return;
  cachedFdm_ = fdm;
  cachedEom01_ = dynamic_cast<EOM01*>(fdm);
  cachedRateCtrl_ = nullptr;
  if (fdm) {
    if (const auto* ctrls = fdm->getControllers()) {
      for (const Controller* c : *ctrls) {
        if (const auto* r = dynamic_cast<const Cntrl_InavFwRate*>(c)) {
          cachedRateCtrl_ = r;
          break;
        }
      }
    }
  }
  // 045 Phase 0d (Constitution VII) — fail-loud if hb1_streamer.xml's rcExpo
  // disagrees with WorkerInit.inavRcExpo (post-expo control_effort scorer).
  if (cachedRateCtrl_) {
    const double rollExpo  = cachedRateCtrl_->rollRcExpo();
    const double pitchExpo = cachedRateCtrl_->pitchRcExpo();
    if (std::abs(rollExpo  - init_.inavRcExpo) > 1e-6 ||
        std::abs(pitchExpo - init_.inavRcExpo) > 1e-6) {
      std::cerr << "[AUTOC] FATAL: Cntrl_InavFwRate XML rcExpo (roll=" << rollExpo
                << ", pitch=" << pitchExpo << ") disagrees with WorkerInit.inavRcExpo ("
                << init_.inavRcExpo << ", InavRcExpo in .ini) by > 1e-6. "
                << "Sim XML and post-expo control_effort scorer must agree (Constitution VII)."
                << std::endl;
      std::exit(1);
    }
  }
}

// 044 FR-008 + 045 F-03 + perf #5 + gyro bias -- the raw IMU the FC would
// sample: FDM body rates and body specific force (unit-free g: FDM accel / FDM
// gravity, both ft/s^2), transformed by the precomputed per-scenario FC IMU
// imperfections (board misalignment 3x3 matrix, per-axis gyro/accel scale,
// gyro bias, accel bias) BEFORE the 25 Hz / 15 Hz FC filters.
// Uses EOM01's LocalToBody (= q_eb.inverse().toRotationMatrix()) directly to
// avoid reconstructing + normalizing gp_quat every 5 ms substep.
bool T_TX_InterfaceAUTOC::rawImuSample(gp_vec3& gyroRadS, gp_vec3& specificForceG) const
{
  refreshFdmCache();
  EOM01* eom01 = cachedEom01_;
  if (!eom01) return false;
  const CRRCMath::Vector3 omega = eom01->getOmegaBody();
  const double g = eom01->getGravity();
  double sfX = 0.0, sfY = 0.0, sfZ = 0.0;
  if (g > 0.0) {
    const CRRCMath::Vector3 aLocal = eom01->getAccel();
    const double axw = aLocal(0);
    const double ayw = aLocal(1);
    const double azw = aLocal(2) - g;
    const CRRCMath::Matrix33& L = eom01->getLocalToBody();
    const double invG = 1.0 / g;
    sfX = (L(0, 0) * axw + L(0, 1) * ayw + L(0, 2) * azw) * invG;
    sfY = (L(1, 0) * axw + L(1, 1) * ayw + L(1, 2) * azw) * invG;
    sfZ = (L(2, 0) * axw + L(2, 1) * ayw + L(2, 2) * azw) * invG;
  }

  double gx = 0.0, gy = 0.0, gz = 0.0;
  Global::cachedImu.applyGyro(omega(0), omega(1), omega(2), gx, gy, gz);
  double ax = 0.0, ay = 0.0, az = 0.0;
  Global::cachedImu.applyAccel(sfX, sfY, sfZ, ax, ay, az);
  gyroRadS = gp_vec3(static_cast<gp_scalar>(gx),
                     static_cast<gp_scalar>(gy),
                     static_cast<gp_scalar>(gz));
  specificForceG = gp_vec3(static_cast<gp_scalar>(ax),
                           static_cast<gp_scalar>(ay),
                           static_cast<gp_scalar>(az));
  return true;
}

void T_TX_InterfaceAUTOC::sensorSubstep(double dtSec)
{
  if (!fcSensors_) {
    fcSensors_.emplace(dtSec);
    fcSensorsDtSec_ = dtSec;
  } else if (dtSec != fcSensorsDtSec_) {
    std::cerr << "FATAL: FDM sub-step dt changed (" << fcSensorsDtSec_ << " -> " << dtSec
              << " s); the FC sensor filters are configured for one dt" << std::endl;
    exit(1);
  }
  gp_vec3 gyro, sf;
  if (rawImuSample(gyro, sf)) fcSensors_->step(gyro, sf);
}

extern "C" void autoc_sensor_substep(double dtSec)
{
  if (gAutocInterface) gAutocInterface->sensorSubstep(dtSec);
}
