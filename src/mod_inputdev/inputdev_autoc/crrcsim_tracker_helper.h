// 030 M11.preA — CRRCSim tracker-mode helper class.
//
// Mirror of minisim's TrackerStepper at the per-tick logic level, adapted
// for crrcsim's mod_inputdev calling convention. Encapsulates the source-
// trajectory cursor, beacon history window, crash hull state, beacon
// projection per tick, gather_tracker_inputs, and evaluateTracker NN forward.
//
// Design choices (per specs/030-tracker-mode/m11_prea_plan.md):
// - Helper class, NOT a strategy interface — keeps pathgen body in
//   inputdev_autoc.cpp strictly untouched (regression-tight bitwise gate)
// - Chase init NOT shifted by trail_distance (unlike minisim M9.preB) —
//   crrcsim FDM defaults hb1 to ~13 m/s cruise, no need to defeat the
//   minisim 20-m/s init spike
// - All per-tick primitives reused from autoc_common: projectBeacon,
//   gather_tracker_inputs, computeTrailRabbit (via the tick body),
//   CrashHull, FlightArena
// - Determinism: zero wall-clock / thread-id state. PRNG seeded from
//   the rabbit class sub-PRNG derived from scenarioMetadata.scenarioSeed
//   via autoc::util::deriveClassSubSeeds (033 cleanup; pre-cleanup used
//   meta.windSeed which has been removed). Stable across training-eval
//   and elite-reeval of the same scenario index.

#pragma once

#include <cstdint>

#include "autoc/eval/aircraft_state.h"
#include "autoc/eval/beacon_config.h"
#include "autoc/eval/camera_config.h"
#include "autoc/eval/camera_projection.h"
#include "autoc/eval/crash_hull.h"
#include "autoc/eval/source_trajectory.h"
#include "autoc/eval/tracker_tick_rule.h"  // 040 -- PerceptionCarryState
#include "autoc/nn/evaluator.h"
#include "autoc/rpc/protocol.h"

class CrrcsimTrackerHelper {
public:
    // Called at scenario boundary (analogous to TrackerStepper::initScenario):
    // - Cursor = 0
    // - PRNG seeded from rabbit-class sub-seed derived from
    //   scenarioMetadata.scenarioSeed (033; see TU comment above)
    // - Crash hull initialized from WorkerInit (030 V1 priming —
    //   crashHullRadius lives on the once-per-worker WorkerInit, not in
    //   per-eval EvalData).
    // - History window pre-filled with source[0] projection replicated 6× so
    //   the NN sees a coherent stationary-source history at first tick
    //
    // chaseState is FDM-initialized by the caller before this is called
    // (the M1-style scenario reset path in inputdev_autoc.cpp populates
    // initial chase pose from the FDM post-reset state).
    void initScenario(const SourceScenarioTrajectory& source,
                      const ScenarioMetadata& meta,
                      const WorkerInit& init,
                      AircraftState& chaseState,
                      const gp_quat& chaseTrueOrientation,
                      NNControllerBackend& nn,
                      bool liteMode = false);

    // Per-NN-tick body. chaseState is post-FDM-step (caller has just
    // updated it from FDM). Returns:
    //   - CrashReason::HullStrike if didCrashFire fires this tick
    //   - CrashReason::Eval if checkArenaBounds reports egress
    //   - CrashReason::None otherwise (caller adds time-limit / source-end
    //     checks separately, matching minisim TrackerStepper convention)
    //
    // 030 V1 priming — `init` carries scenario-static configs (camera,
    // beacons, airframe proxy, flight arena, trail distance). `pCrashThisGen`
    // ramps per-gen so it stays separate (pulled from the per-eval EvalData
    // by the caller).
    //
    // Side effects:
    //   - cursor_ advances
    //   - history_ shifts left + slot 5 = new beacon projection
    //   - last_camera_view_ + last_target_sample_ populated for M2 dmp
    //   - chaseState.pitchCommand/rollCommand/throttleCommand updated by NN
    CrashReason tick(AircraftState& chaseState,
                     const gp_quat& chaseTrueOrientation,
                     NNControllerBackend& nn,
                     const WorkerInit& init,
                     gp_scalar pCrashThisGen);

    // For M2 dmp recording — caller pushes these into
    // 041 T020 — drained per scenario into EvalTick::cameraView /
    // EvalTick::targetSample, one entry per STEPPED tick. They are no longer
    // "parallel to the aircraftStateList push": that push included a pre-loop
    // initial state these buffers never had, which is exactly how the two
    // series came to start one tick apart.
    const CameraViewSample& lastCameraView() const { return last_camera_view_; }
    const CopiedTargetSample& lastTargetSample() const { return last_target_sample_; }

    // 041 T037 — the tick's target geometry, readable BEFORE tick() runs.
    //
    // WHY THIS EXISTS. The step score has to be computed before the NN acts, so
    // that `IN_ENVELOPE` describes the tick the policy is deciding rather than
    // the one it already decided. In pathgen that was never in question — the
    // rabbit is `path[pathIndex]`, a lookup. The tracker LOOKED like it had a
    // genuine ordering problem, because the only published target was
    // `lastTargetSample()`, written by tick().
    //
    // It does not: the tracker target is a PRELOADED trajectory indexed by a
    // cursor (`source_->samples[cursor_]`), structurally identical to pathgen's
    // `path[pathIndex]`. So the geometry for tick k is knowable before tick k
    // acts, in BOTH modes, and neither needs a tick k−1 fallback.
    //
    // ⚠️ Const and non-advancing. The cursor moves in tick() and nowhere else.
    //
    // ⚠️ The clamp is not defensive padding — it reproduces exhaustion
    // behaviour exactly. When the source runs out, tick() returns TimeLimit
    // without re-projecting, so `lastTargetSample()` still holds
    // `samples[size-1]`; clamping returns that same sample, which is what makes
    // moving the computation a RELOCATION rather than a change in the value.
    //
    // Returns false only when there is no source at all, in which case the
    // caller scores no geometry — the pre-existing behaviour for that case.
    bool peekTargetGeometry(const WorkerInit& init,
                            gp_vec3& rabbitPosition,
                            gp_vec3& velocity) const;
    int hullFiredCount() const { return hull_fired_count_; }
    bool sourceExhausted() const { return source_ == nullptr || cursor_ >= source_->samples.size(); }

private:
    // Project both wingtip beacons against the current target sample,
    // shift history left, write slot 5. Also populates last_camera_view_ +
    // last_target_sample_ for M2 dmp output.
    void projectAndShiftHistory(const SourceTickSample& target,
                                const AircraftState& chaseState,
                                const gp_quat& chaseTrueOrientation,
                                const WorkerInit& init);

    size_t cursor_ = 0;
    // 037 T022 — deep per-tick observation ring; history_ stays the 6-slot
    // gather VIEW materialized from the ring at the R5 ms-based lag offsets
    // (mirrors src/eval/tracker_stepper.cc — keep both bodies in lockstep).
    TrackerObservationRing obs_ring_{};
    TrackerHistoryWindow history_{};
    // 038 P0-D FR-P0H (A) — situational-awareness state; reset in initScenario,
    // advanced each tick(). Shared update rule with minisim TrackerStepper.
    SituationalAwarenessState sa_state_{};

    // 041 T038 — envelope occupancy accumulator (M2 flag source: perception).
    // Carried per-scenario state, so it MUST be reset at every scenario
    // boundary alongside the ring and the SA state — unreset state leaks
    // between scenarios and breaks the bitwise gate.
    autoc::eval::EnvelopeState envelope_{};

    // 040 T064 (FR-020a) — per-beacon acquisition state, carried across ticks
    // within a scenario. Reset through resetPerceptionState() alongside the ring
    // and the situational-awareness state; TrackerStepper holds the identical
    // member, and the two MUST reset identically or the test-only reference
    // certifies behaviour production does not have.
    autoc::eval::PerceptionCarryState perception_carry_{};

    // 040 US6 — this scenario's camera draw, captured in initScenario from
    // ScenarioMetadata and baked ONCE into rule_cfg_ per scenario (046-t2 perf:
    // avoids rebuilding 3 quaternions + copying 10 config structs every tick).
    autoc::eval::CameraDeltas camera_variation_{};
    autoc::eval::TickRuleConfig rule_cfg_{};
    bool lite_mode_ = false;
    autoc::eval::CrashHull crash_hull_{};
    uint32_t prng_state_ = 0;
    int hull_fired_count_ = 0;
    CameraViewSample last_camera_view_{};
    CopiedTargetSample last_target_sample_{};
    // Reference to source samples — set in initScenario. NOT owned.
    const SourceScenarioTrajectory* source_ = nullptr;
};
