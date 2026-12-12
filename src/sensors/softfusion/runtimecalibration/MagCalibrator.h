/*
  SlimeVR Code is placed under the MIT license
  Copyright (c) 2026 puppy sky (OstlerDev) & SlimeVR Contributors

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice and this permission notice shall be included in
  all copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
  THE SOFTWARE.
*/

#pragma once

#include "magneto1.4.h"
#include "vqf.h"
#include "motioncalmagcal.h"
#include "logging/Logger.h"

#include <functional>
#include <optional>
#include <memory>

#if PIO_UNIT_TESTING
  #define BENCHMARK_MAG_CALIBRATOR false
  #define MAGCAL_DEBUG true
  constexpr bool MAG_SERIAL_DEBUG = true;
#else
  #define BENCHMARK_MAG_CALIBRATOR true
  #define MAGCAL_DEBUG false
  constexpr bool MAG_SERIAL_DEBUG = false;
#endif
#if BENCHMARK_MAG_CALIBRATOR
#include "debugging/Benchmark.h"
#endif


/* How many points should we collect to try and find the calibration */
#define SAMPLES_TOTAL (64)

namespace SlimeVR::Sensors::RuntimeCalibration {

class HealthSampler {
public:
  void setHealthWindowSize(int size) {
    HEALTH_WINDOW = size;
    SMOOTHING_FACTOR = 2.0f/(HEALTH_WINDOW+1);
  }
  void setHealth(float newHealth) { health = newHealth; }
  float getHealth() { return health; }
  void addSample(float score) {
    float sampleHealth = scoreToHealth(score);
    // // Skip bad health samples, they are not indicative of the health of the calibration and are disturbances
    if (sampleHealth == -1.0f) { return; }
    // simple moving average to keep things lightweight and fast
    float healthDelta = SMOOTHING_FACTOR * (sampleHealth - health);
    health += healthDelta;
  }
private:
  int HEALTH_WINDOW = 500;
  float SMOOTHING_FACTOR = 2.0f/(HEALTH_WINDOW+1);
  const float ERROR_SCALER = 1.0f;
  float health = 0.0f;

  // returns 0-1 based on the sample health (1 being healthy, 0 being very bad)
  float scoreToHealth(float deviationScore) {
    float errorAmount = fabsf(deviationScore - 1.0f);
    if (errorAmount > 5) return -1.0f;
    if (errorAmount * ERROR_SCALER >= 1) return 0.0f;
    return 1.0f - (errorAmount * ERROR_SCALER);
  }
};

struct MagCalibration {
  float M_Bias[3] = {0.0f, 0.0f, 0.0f};
  float M_Ainv[3][3] = {
    {1.0f,0.0f,0.0f},
    {0.0f,1.0f,0.0f},
    {0.0f,0.0f,1.0f}
  };
  float hm = 1.0f;
  float hmSq = 0.5f / (1.0f * 1.0f); // kept here as an example
};
struct MagStatus {
  bool active = false;
  float duration = 0.0f;
  float recentCorrection = 0.0f;
};
struct MagSampleChange {
  float newSample[3];
  float oldSample[3];
  int index;
  uint32_t timestamp;
};
struct MagCalPoint {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;

  float minDist = 0.0f;
  float deviation = 0.0f;
  float trust = 0.0f;
  int8_t nn = -1; // max points allowed 127
};
struct MagPointDist {
  float minDist = INFINITY;
  int8_t nn = -1;
};

struct MagCalParams {
  /* The initial health for the Best calibration, higher values speed up the "warmup" of saved calibrations */
  float StartHealth = 0.7f;
  /* How many samples should be considered for the health state */
  int HealthWindowSize = 500;
  /* How much movement is required for a sample to affect the rolling health of active/candidate calibrations */
  bool UseDistMovementForHealth = false;
  float HealthMovementThreshold = 3.0f;
  /* Minimum angular velocity needed in order to update health. (in °/s) */
  bool UseGyrMovementForHealth = true;
  float HealthMinGyrMovement = 5.0f * M_PI/180.0;
  /* The health threshold for mag to be determined to be healthy, controls when 9D fusion is used */
  float MagHealthyThreshold = 0.8f;
  /* How long the mag needs to be in a healthy state before it will be used for fusion */
  uint32_t MagHealthyDuration = 15 * 1000;

  // should match value for vqf unhealthy max time, after which corrections are ignored. Disturbances less than this 
  // get corrected out :3
  float MagStatusUnhealthyThreshold = 60.0f;

  /* How frequently we should log all of the calibration data for debugging */
  uint32_t LogDumpFrequency = 15 * 1000;
  /* The delay on startup before points will start to be collected */
  uint32_t StartupCollectionDelay = 1 * 1000;

  /* How long until the sphere should be hardened to start rejecting values that deviate */
  uint32_t StartupHardenDelay = 10 * 60 * 1000;
  /* Number of improvement samples minimum before hardening */
  int StartupHardenImprovementSamples = 125;
  /* The health threshold for mag to be determined to be healthy, controls when 9D fusion is used */
  float StartupHealthHardenThreshold = 0.6f;
  /* The mag field threshold for mag to be determined to be healthy, controls when 9D fusion is used */
  /* This is in uT (microtesla) and is different for various locations around the globe. */
  float StartupHardenRadiusLowerThreshold = 40.0f;
  float StartupHardenRadiusUpperThreshold = 60.0f;
  /* How long should we allow for hardening to complete before allowing promotion of a candidate */
  uint32_t StartupHardeningDuration = 20 * 1000; 

  /* How frequently should we test incoming samples to determine if we should add them to our point cloud */
  int SampleFrequency = 5;
  /* The miniumum distance required when collecting new points to fill empty slots in our point cloud */
  bool UseDistanceFreshPoints = true;
  float MinDistanceFreshPoints = 5.0f;
  /* Minimum angular velocity required when collecting new points to fill empty slots in our point cloud. (in °/s) */
  bool UseGyrFreshPoints = false;
  float MinGyrFreshPoints = 15.0f * M_PI/180.0;
  /* How much should we penalize deviation from the ellipsoid skin when creating a weighted trust score for an incoming point */
  float DeviationScorePenalty = 1.0f / 0.05f; // a deviation of 0.1 will halve the spread score as a penalty
  /* The max deviation allowed before points are required to be thrown out to prevent bad calibrations */
  float NewPointsMaxDeviation = 0.3f;
  /* How much deviation is allowed in our point cloud from the ellipsoid before we should force remove it */
  float ForceRemoveDeviation = 0.15f;
  /* The minimum distance allowed when force removing the most deviated point during worst sample selection */
  int ForceRemoveMinDistance = 100;
  /* How much deviation from the average distance is allowed before force removing a point for deviated distance */
  float ForceRemoveDistanceMultiplier = 5.0f;
  /* How many times should we try to find a better point when forcing a point to be removed before attempting to */
  /* clean the bad point cloud by wiping a portion of the point cloud and wipe the bad point */
  /* This often happens when the mag is disturbed by a nearby magnet like a controller or other trackers strap */
  int ForceRemoveMaxRetries = 100;
  /* How long should we try to solve for a calibration to become the best before giving up and trying again. */
  /* We will reset the calibration after this long if there is still no best calibration found */
  bool EnableCandidateCalibrationTimeout = true;
  uint32_t CandidateCalibrationTimeout = 10 * 60 * 1000;
  float CandidateCalibrationTimeoutThreshold = 0.6f;
  /* If a candidate has not been promoted for this long, wipe the entire candidate and start fresh. This makes sure */
  /* that we are able to locate a new candidate if the users magnetic environment has a drastic shift that the */
  /* calibrators soft corrections are unable to handle. */
  bool EnableCandidateCalibrationDecay = false;
  uint32_t CandidateCalibrationDecayTime = 1 * 60 * 60 * 1000;
  int DecayInterval = 8;
  float CandidateHealthAfterDecay = 0.0f;

  /* The minimum amount of health that is required for a candidate to be promoted. Lower values encourages more frequent */
  /* reconvergence during calibration warmup, higher values make the first promotion wait longer. Lower values are recommended. */
  float CandidateMinPromotionHealth = 0.7f;
  /* How much better should the candidate be required to be than the currently accepted best. Prevents flipping to a new candidate */
  /* when it is just as good as the current best. */
  float CandidateImprovementMinimum = 0.05f;
  /* After promoting a candidate calibration how much should we remove from the candidate health? */
  bool CandidateApplyPenaltyAfterPromotion = false;
  float CandidateHealthPenaltyAfterPromotion = -0.10f;
  /* After promoting a candidate calibration what should we reset the candidate health to? */
  bool CandidateHealthResetAfterPromotion = true;
  float CandidateHealthAfterPromotion = 0.0f;
  /* How much should the current candidate health be penalized after a new ellipsoid is found. This prevents new ellipsoids from being */
  /* accepted while they are still young and refining. */
  float CandidateNewEllipsoidHealthPenalty = -0.00f;
  /* The minimum that the candidate health can go when applying the new ellipsoid health penalty */
  float CandidateNewEllipsoidHealthMin = 0.0f;
  /* The frequency that points will be removed after candidate promotion. This clears out part of the array */
  /* to force reconvergence, allowing a chance for possible bad datapoints to be removed. */
  bool EnablePointCleaning = true;
  int CleaningInterval = 16;

  /* Soft Calibration Requirements to be deemed healthy. Stops unhealthy ellipsoids from "locking in" too early. */
  /* Once a soft calibration is determined to be healthy we start restricting new point deviation from surface. */
  /* Also prevents the soft calibration from being a very distorted ellipsoid */
  float GoodSoftCalMajorMinimum = 0.5f;
  float GoodSoftCalMajorMaximum = 3.0f;
  float GoodSoftCalMajorMultiplier = 2.0f;
  float GoodSoftCalDiagMultiplier = 5.0f;
  /* The alternate threshold for determining soft-calibration health using ellipsoid health. Used in case the softcal thresholds fail */
  /* but we still want to trust the ellipsoid to get rid of deviations */
  float GoodSoftCalTrustThreshold = 0.7f;

  /* Throttle running heavy calculations for determining the best calibration for our set of points to this duration */
  /* This helps prevent lag when many new points are coming in */
  uint32_t ThrottleEllipsoidCalculation = 1 * 1000;

  /* Used only to report the health of the magnetometer to the server */
  /* The number of VQF yaw mag correction angles to sum together when reporting back the recent correction angle */
  int MagStatusCorrectionSamples = 25;
};

class MagCalibrator {
public:
  MagCalibrator(VQF* vqf) 
    : fusion(vqf), 
      vqfState(vqf->getState()), // bind to state once
      points(std::make_unique<MagCalPoint[]>(64)) 
  {
    resetCalibration(); // init
    activeHealth.setHealthWindowSize(params.HealthWindowSize);
    candidateHealth.setHealthWindowSize(params.HealthWindowSize);
    activeHealth.setHealth(params.StartHealth);
    magCorrectionMultiplier = 1.0f - (1.0f/params.MagStatusCorrectionSamples); // calculate once
  }

  int magMoveSampleAvg = 10;
  float magMovementMultiplier = 1.0f - (1.0f/magMoveSampleAvg); // calculate once
  float magAvgMovement = 0.0f;

  int magRefSampleAvg = 20000;
  float magRefMultiplier = 1.0f - (1.0f/magRefSampleAvg); // calculate once
  float magAvgRefNorm = 0.0f;
  float magAvgRefDip = 0.0f;
  void scaleMagSample(float* sample) {
    if (sample[0] == 0 && sample[1] == 0 && sample[2] == 0) { return; }
#if BENCHMARK_MAG_CALIBRATOR
    magScaleBM.before();
#endif
    tick(); // run all background updates required
    provideMagSample(sample);

    float movementFromLast = calculateDistance(sample[0], lastSample[0], sample[1], lastSample[1], sample[2], lastSample[2]);
    lastSample[0] = sample[0];
    lastSample[1] = sample[1];
    lastSample[2] = sample[2];

    float score = 0.0f;
    scaleAndScore(sample, &score, Best.M_Bias, Best.M_Ainv, Best.hmSq);

    bool updateHealth = true;
    if (params.UseDistMovementForHealth && movementFromLast < params.HealthMovementThreshold) {
      updateHealth = false;
    }
    if (params.UseGyrMovementForHealth && fusion->norm(vqfState.restLastGyrLp, 3) < params.HealthMinGyrMovement) {
      updateHealth = false;
    }

    magAvgMovement = magMovementMultiplier * magAvgMovement + movementFromLast;
    
    // only adjust health when movement is detected (don't improve health for sitting still)
    // consider requiring health to span a percentage of the sphere to calculate full 3d excitation.
    if (updateHealth){
      activeHealth.addSample(score);

      float candidateScore = 0.0f;
      float candidateSample[3] = {lastSample[0], lastSample[1], lastSample[2]};
      scaleAndScore(candidateSample, &candidateScore, Candidate.M_Bias, Candidate.M_Ainv, Candidate.hmSq);
      candidateHealth.addSample(candidateScore);
    }

    magAvgRefNorm = magRefMultiplier * magAvgRefNorm + vqfState.magNormDip[0];
    magAvgRefDip = magRefMultiplier * magAvgRefDip + vqfState.magNormDip[1];
#if BENCHMARK_MAG_CALIBRATOR
    magScaleBM.after();
#endif
  }

  // Enables/Disables VQF 9D fusion by disabling delta changes.
  bool magHealthy() { 
    // once the calibration is healthy 
    if (activeHealth.getHealth() > params.MagHealthyThreshold) { 
      if (magIsHealthy) { return true; }
      /* TODO: Consider only counting up time when movement is occuring similar to how VQF handles candidate time */
      if (now - magHealthySince > params.MagHealthyDuration) {
        magIsHealthy = true;
        // update the offset when we are healthy again to prevent snapping to new angle
        fusion->setMagCalibrationHealthy(true);
        // fusion->setNeedsMagDeltaOffset(true); // not needed since we have mag delta changes disabled in the same way that vqf disturbance disabling works.
        return true;
      }
    } else { 
      magHealthySince = now; // zero out
      magIsHealthy = false;
      fusion->setMagCalibrationHealthy(false);
    }
    return false; 
  }
  bool vqfReady() { return vqfHasBeenHealthy; }
  MagStatus getMagStatus() { return status; }

  void setCalibration(MagCalibration newCalib) { 
    Best = newCalib;
#if MAGCAL_DEBUG
    emitNewBest();
#endif
  }
  MagCalibration getCalibration() { return Best; }

  void setMBias(float M_Bias[3]) {
    Best.M_Bias[0] = M_Bias[0];
    Best.M_Bias[1] = M_Bias[1];
    Best.M_Bias[2] = M_Bias[2];
  }
  void setMAinv(float M_A_inv[3][3]) {
    for (int i = 0; i < 3; i++) {
      Best.M_Ainv[0][i] = M_A_inv[0][i];
      Best.M_Ainv[1][i] = M_A_inv[1][i];
      Best.M_Ainv[2][i] = M_A_inv[2][i];
    }
  }
  void setHM(float M_hm) {
    Best.hm = M_hm;
  }

#if MAGCAL_DEBUG
  // debug helpers
  void logCalibration() { logStatus(true); }
  float getTotalActiveDuration(){ return timeActive; }
  float getTotalHealthDuration(){ return totalHealthyTime; }
  float getTotalDisturbedDuration(){
    float disturbedFor = (now - lastHealthyTime) / 1000.0f;
    return totalDisturbedTime + disturbedFor;
  }
  void onNewBest(std::function<void(MagCalibration, long)>&& callback) { newBestCallback = callback; }
  void onNewCandidate(std::function<void(MagCalibration, long)>&& callback) { newCandidateCallback = callback; }
  void onSampleAccept(std::function<void(MagSampleChange)>&& callback) { sampleAcceptCallback = callback; }
#endif

private:
#if BENCHMARK_MAG_CALIBRATOR
  SlimeVR::Debugging::Benchmark magScaleBM{"MagCalibrator.scaleMagSample()"};
  SlimeVR::Debugging::Benchmark magCalibrateBM{"MagCalibrator.provideMagSample()"};
  SlimeVR::Debugging::Benchmark magnetoCalculateBM{"MagCalibrator.runMagneto()"};
  SlimeVR::Debugging::Benchmark magCheckBM{"MagCalibrator line checker"};
#endif
  Logging::Logger logger{"MagCalibrator"};
  VQF* fusion; // reference to vqf for direct access
  MagCalParams params;

  MagCalibration Best;
  MagCalibration Candidate;
  const VQFState& vqfState;

  // run background updates required.
  uint32_t now = 0;
  bool scheduledDistanceUpdate = false;
  int scheduledDistanceUpdatePoint = -1;
  bool scheduledFullTrustUpdate = false;
  void tick() {
    // update shared variables
    now = millis();

    // run scheduled/deferred updates, these run in between the scheduled SampleFrequency
    if (scheduledDistanceUpdate) {
      onPointUpdate(scheduledDistanceUpdatePoint);
      scheduledDistanceUpdate = false;
      // If we throttled in runCalibration, just update the single points new trust score
      if (!scheduledFullTrustUpdate) 
        recalculateTrustScore(scheduledDistanceUpdatePoint);
    }
    // run on the next cycle
    else if (scheduledFullTrustUpdate) {
      recalculateTrustScores();
      scheduledFullTrustUpdate = false;
    }

    // background updates
    magHealthy();
    updateStatus();
    logStatus();
  }

  MagStatus status;
  uint32_t statusLastChangeTS = 0;
  float magCorrectionMultiplier = 0.0f;
  float timeActive = 0;
  void updateStatus() {
    if (!status.active && magIsHealthy && !fusion->getMagDistDetected()) {
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("MagStatus Change SETTING TO ACTIVE | old status: active: %d, duration: %0.1f, recentCorrection: %0.1f", status.active, status.duration, status.recentCorrection);
      status.active = true;
      statusLastChangeTS = now;
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("[%lld] VQF: (current accepted mag field: norm %0.4f, dip %0.4f) (candidate mag field: time %0.2f, norm %0.4f, dip %0.4f), Latest Raw: (norm: %0.2f, dip: %0.2f), Avg Raw: (norm: %0.2f, dip: %0.2f)", now, vqfState.magRefNorm, vqfState.magRefDip, vqfState.magCandidateT, vqfState.magCandidateNorm, vqfState.magCandidateDip, vqfState.magNormDip[0], vqfState.magNormDip[1], magAvgRefNorm/magRefSampleAvg, magAvgRefDip/magRefSampleAvg);
    } else if (status.active && (!magIsHealthy || fusion->getMagDistDetected()) && status.duration > params.MagStatusUnhealthyThreshold) {
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("MagStatus Change SETTING TO INACTIVE | old status: active: %d, duration: %0.1f, recentCorrection: %0.1f", status.active, status.duration, status.recentCorrection);
      timeActive += status.duration;
      status.active = false;
      statusLastChangeTS = now;
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("[%lld] VQF: (current accepted mag field: norm %0.4f, dip %0.4f) (candidate mag field: time %0.2f, norm %0.4f, dip %0.4f), Latest Raw: (norm: %0.2f, dip: %0.2f), Avg Raw: (norm: %0.2f, dip: %0.2f)", now, vqfState.magRefNorm, vqfState.magRefDip, vqfState.magCandidateT, vqfState.magCandidateNorm, vqfState.magCandidateDip, vqfState.magNormDip[0], vqfState.magNormDip[1], magAvgRefNorm/magRefSampleAvg, magAvgRefDip/magRefSampleAvg);
    }

    // Rolling sum of the last params.MagStatusCorrectionSamples correction rates
    status.recentCorrection = magCorrectionMultiplier * status.recentCorrection + vqfState.lastMagCorrAngularRate;
    status.duration = (now - statusLastChangeTS) / 1000.0f;
  }

#if MAGCAL_DEBUG
  std::optional<std::function<void(MagCalibration, long)>> newBestCallback;
  void emitNewBest(){ 
    if (newBestCallback) (*newBestCallback)(Best, now); 
  }
  std::optional<std::function<void(MagCalibration, long)>> newCandidateCallback;
  void emitNewCandidate(){ 
    if (newCandidateCallback) (*newCandidateCallback)(Candidate, now); 
  }
  std::optional<std::function<void(MagSampleChange)>> sampleAcceptCallback;
  void emitSampleAccept(float newSample[3], float oldSample[3], int index){
    if (sampleAcceptCallback) {
      MagSampleChange changed{
        .newSample = {newSample[0], newSample[1], newSample[2]},
        .oldSample = {oldSample[0], oldSample[1], oldSample[2]},
        .index = index,
        .timestamp = now
      };
      (*sampleAcceptCallback)(changed);
    }
  }
#endif

  HealthSampler activeHealth;
  HealthSampler candidateHealth;

  uint32_t lastEllipsoidCreate = 0;

  bool magIsHealthy = false;
  long magHealthySince = 0;
  bool isSoftIronOkay = false;
  float lastSample[3] = {0.0f, 0.0f, 0.0f};

  uint32_t startTime = 0;
  bool startCalibration = false;
  uint32_t lastLogTime = 0;
  void logStatus(bool forcePrint = false){
    // wait to collect datapoints
    if (now - startTime > params.StartupCollectionDelay) {
      startCalibration = true;
    }
    // full log 
    if constexpr (MAG_SERIAL_DEBUG) {
      if (now - lastLogTime > params.LogDumpFrequency || forcePrint) {
        lastLogTime = now;
        float disturbedFor = (now - lastHealthyTime) / 1000.0f;
        logger.info("[%lld] VQF: Healthy Duration: %0.2f (current accepted mag field: norm %0.4f, dip %0.4f) Disturbed duration: %0.1f (candidate mag field: time %0.2f, norm %0.4f, dip %0.4f), Latest Raw: (norm: %0.2f, dip: %0.2f), Avg Raw: (norm: %0.2f, dip: %0.2f)", now, vqfState.magUndisturbedT, vqfState.magRefNorm, vqfState.magRefDip, disturbedFor, vqfState.magCandidateT, vqfState.magCandidateNorm, vqfState.magCandidateDip, vqfState.magNormDip[0], vqfState.magNormDip[1], magAvgRefNorm/magRefSampleAvg, magAvgRefDip/magRefSampleAvg);
        logger.info("MagStatus - active: %d, duration: %0.1f, recentCorrection: %0.1f, avgMovment: %0.1f", status.active, status.duration, status.recentCorrection, magAvgMovement/magMoveSampleAvg);
        logger.info("Active calibration health: %0.3f (magIsHealthy %d, magHealthyTime: %0.2f), Candidate calibration health: %0.3f", activeHealth.getHealth(), magIsHealthy, (now - magHealthySince) / 1000.0f, candidateHealth.getHealth());
        // log current best
        logger.info("Best Magneto1.4 calibration: (%0.2f, %0.2f, %0.2f, hm: %0.2f, spread: %0.1f, total error: %0.3f, improvement samples: %d)", Best.M_Bias[0], Best.M_Bias[1], Best.M_Bias[2], Best.hm, getTotalSpread(), getErrorTotal(), improvementSamples);
        // log current candidate
        logger.info("Candidate Magneto1.4 calibration: (%0.2f, %0.2f, %0.2f, hm: %0.2f, spread: %0.1f, total error: %0.3f, improvement samples: %d)", Candidate.M_Bias[0], Candidate.M_Bias[1], Candidate.M_Bias[2], Candidate.hm, getTotalSpread(), getErrorTotal(), improvementSamples);
      }
    }
  }

  /**
   * Helper functions to accumulate new points and adjust them over time. 
   */
  int improvementSamples = 0;
  std::unique_ptr<MagCalPoint[]> points;

  // scale and calculate score for how fit it is to the ellipsoid skin
  void scaleAndScore(float* sample, float* score, float M_Bias[3], float M_Ainv[3][3], float hmSq) {
    *score = 0.0f;
    // sanity check, don't run if we have not created a calibration yet.
    if (M_Bias[0] == 0 && M_Bias[1] == 0 && M_Bias[2] == 0) { return; }

    float mag_x = sample[0];
    float mag_y = sample[1];
    float mag_z = sample[2];
    // apply hard iron
    mag_x -= M_Bias[0];
    mag_y -= M_Bias[1];
    mag_z -= M_Bias[2];

    // // apply soft iron
    // float cx = M_Ainv[0][0] * mag_x + M_Ainv[0][1] * mag_y + M_Ainv[0][2] * mag_z;
    // float cy = M_Ainv[1][0] * mag_x + M_Ainv[1][1] * mag_y + M_Ainv[1][2] * mag_z;
    // float cz = M_Ainv[2][0] * mag_x + M_Ainv[2][1] * mag_y + M_Ainv[2][2] * mag_z;

    // float clength = cx * cx + cy * cy + cz * cz;
    float clength = mag_x * mag_x + mag_y * mag_y + mag_z * mag_z;
    float deviation = 0.5f + (clength * hmSq);
    *score = fabsf(deviation - 1.0f);

    // // only apply soft iron bias if it is within sane values
    // if (isGoodSoftCal(M_Ainv)) {
    //   sample[0] = cx;
    //   sample[1] = cy;
    //   sample[2] = cz;
    //   return;
    // }
    sample[0] = mag_x;
    sample[1] = mag_y;
    sample[2] = mag_z;
  }

  void resetCalibration(){
    improvementSamples = 0;
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      points[i] = {};
    }
    Best = {};
    Candidate = {};
  }
  void resetCandidateCalibration(){
    improvementSamples = 0;
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      points[i] = {};
    }
    Candidate = {};
    hardenStartTime = now;
    hasHardened = false;
    hasCompletedHardening = false;
  }
  inline bool isEmptySlot(int i) const {
    return points[i].x == 0.0f && points[i].y == 0.0f && points[i].z == 0.0f;
  }
  int getFirstEmpty(){
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      if (isEmptySlot(i)) {
        return i;
      }
    }
    return -1;
  }
  int countEmpty(){
    int emptyCount = 0;
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      if (isEmptySlot(i)) {
        emptyCount++;
      }
    }
    return emptyCount;
  }
  // find the worst sample that we should replace within the point cloud.
  // Either find the sample with the lowest spread for replacement,
  // or find the sample that severely deviates from 
  int forceReplaceCount = 0;
  bool isForceReplacing = false;
  int getWorstSample(){
    // Note: The for loop is split to run 3 times, this helps very minorly with efficiency if we have a force replacement to perform.

    // Replace highly deviated samples first to clear out samples with errors 
    // that might have been accumulated when the mag was being disturbed

    // first, sanity check using extreme spread distances, since those are likely to be errors
    // verify using the most deviated samples by using a basic average
    float currentBestDist = points[0].minDist;
    int bestDistIndex = 0;

    for (int i = 1; i < SAMPLES_TOTAL; i++) {
      if (points[i].minDist > currentBestDist) {
        currentBestDist = points[i].minDist;
        bestDistIndex = i;
      }
    }
    if (currentBestDist > params.ForceRemoveMinDistance && currentBestDist > averageDistance * params.ForceRemoveDistanceMultiplier) {
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("Force replacing deviated distance: %0.2f (avg: %0.2f), index: %d", currentBestDist, averageDistance, bestDistIndex);
      points[bestDistIndex].trust = 0;
      forceReplaceCount++;
      isForceReplacing = true;
      return bestDistIndex;
    }

    // if there are no isolated samples, next reject samples that deviate from ellipsoid skin.
    float worstErrorScore = points[0].deviation;
    int worstErrorSample = 0;
    for (int i = 1; i < SAMPLES_TOTAL; i++) {
      if (points[i].deviation > worstErrorScore) {
        worstErrorScore = points[i].deviation;
        worstErrorSample = i;
      }
    }
    if (worstErrorScore > params.ForceRemoveDeviation && isGoodSoftCal(Candidate.M_Ainv)) {
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("Force replacing deviated score: %0.4f, index: %d", worstErrorScore, worstErrorSample);
      // Set the weighted trust score to zero to force replacement of this sample.
      points[worstErrorSample].trust = 0;
      forceReplaceCount++;
      isForceReplacing = true;
      return worstErrorSample;
    }

    // If all samples are within threshold, then just replace the least spread point.
    float currentWorst = points[0].trust;
    int worstSample = 0;
    for (int i = 1; i < SAMPLES_TOTAL; i++) {
      if (points[i].trust < currentWorst) {
        currentWorst = points[i].trust;
        worstSample = i;
      }
    }
    isForceReplacing = false;
    return worstSample;
  }
  // get the minimum distance to any other point
  MagPointDist getMinDistance(const float* sample, int ignoreIndx = -1) {
    MagPointDist search{};
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      if (i == ignoreIndx || isEmptySlot(i)) continue;
      float dist = 0.0f; // float dist = calculateDistance(sample[0], points[i].x, sample[1], points[i].y, sample[2], points[i].z);

      // split out distance calculation to optimize and prevent unnessecary ops
      float dx = sample[0] - points[i].x;
      dist += (dx*dx);
      if (dist >= search.minDist) continue;

      float dy = sample[1] - points[i].y;
      dist += (dy*dy);
      if (dist >= search.minDist) continue;

      float dz = sample[2] - points[i].z;
      dist += (dz*dz);
      if (dist < search.minDist) {
        search.minDist = dist;
        search.nn = i;
      }
    }
    return search;
  }
  void updatePointMinDist(int idx) {
    float sample[3] = {points[idx].x, points[idx].y, points[idx].z};
    MagPointDist search = getMinDistance(sample, idx);
    points[idx].minDist = (search.nn == -1) ? 0.0f : search.minDist;
    points[idx].nn = search.nn;
  }
  float averageDistance = 0.0f;
  void onPointUpdate(int idx) {
    updatePointMinDist(idx);
    float distanceAccumulator = 0;
    int pointCount = 0;
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      if (isEmptySlot(i)) continue;
      pointCount++;

      if (i != idx) {
        if (points[i].nn == idx){
          // update only the nearest neighbor instead of all points
          updatePointMinDist(i);
        } else {
          // check if we need to update our nearest neighbor and distance
          float dist = 0.0f; // float dist = calculateDistance(points[idx].x, points[i].x, points[idx].y, points[i].y, points[idx].z, points[i].z);

          // split out distance calculation to optimize and prevent unnessecary ops
          float dx = points[idx].x - points[i].x;
          dist += (dx*dx);
          if (dist >= points[i].minDist) continue;

          float dy = points[idx].y - points[i].y;
          dist += (dy*dy);
          if (dist >= points[i].minDist) continue;

          float dz = points[idx].z - points[i].z;
          dist += (dz*dz);
          if (dist < points[i].minDist) {
            points[i].minDist = dist;
            points[i].nn = idx;
          }
        }
      }
      distanceAccumulator += points[i].minDist;
    }
    averageDistance = (pointCount > 0) ? distanceAccumulator/pointCount : 0.0f;
  }
  void recalculateMinDistance() {
    float distanceAccumulator = 0;
    int pointCount = 0;
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      if (isEmptySlot(i)) {
        points[i].nn = -1;
        points[i].minDist = INFINITY;
        continue;
      }
      updatePointMinDist(i);
      pointCount++;
      distanceAccumulator += points[i].minDist;
    }
    averageDistance = (pointCount > 0) ? distanceAccumulator/pointCount : 0.0f;
  }
  void recalculateTrustScore(int i) { 
    float sample[3] = {points[i].x, points[i].y, points[i].z};
    float score = 0.0f;
    scaleAndScore(sample, &score, Candidate.M_Bias, Candidate.M_Ainv, Candidate.hmSq);
    points[i].deviation = score;
    points[i].trust = calculateTrust(points[i].minDist, score);
  }
  void recalculateTrustScores() { 
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      recalculateTrustScore(i);
    }
  }
  float getTotalSpread(){
    float spread = 0;
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      if (isEmptySlot(i)) continue;
      spread += points[i].minDist;
    }
    return spread;
  }
  float getErrorTotal(){
    float totalError = 0;
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      totalError += points[i].deviation;
    }
    return totalError;
  }
  // Takes the raw distance from other points as well as the deviation from the ellipsoid skin
  // then creates a weighted penalty score and applys that to the spread.
  // Returns an overall calculated trust score. 
  float calculateTrust(float spreadScore, float deviationScore) {
    if (
      !isGoodSoftCal(Candidate.M_Ainv) 
      && candidateHealth.getHealth() < params.GoodSoftCalTrustThreshold // consider moving to isGoodSoftCal
    ) { return spreadScore; }
    float deviationNorm = params.DeviationScorePenalty * (deviationScore-1.0f);
    return spreadScore / (1.0f+(deviationNorm*deviationNorm));
  }
  // calculates raw distance between 2 3d points
  float calculateDistance(float x1, float x2, float y1, float y2, float z1, float z2){
    // optimized split out version is now used elsewhere to prevent excess float ops
    float dx = x1-x2; float dy = y1-y2; float dz = z1-z2;
    return (dx*dx) + (dy*dy) + (dz*dz);
  };

  bool hasHardened = false;
  uint32_t hardenedTimestamp = 0;
  uint32_t hardenStartTime = 0;
  bool isHardened() {
    if (hasHardened) return true;
    // wait to "harden" the calibration
    bool beforeHardenDelay = now - hardenStartTime < params.StartupHardenDelay;
    if (
      (
        beforeHardenDelay
        && improvementSamples < params.StartupHardenImprovementSamples 
        && candidateHealth.getHealth() < params.StartupHealthHardenThreshold
      )
      || Candidate.hm <= params.StartupHardenRadiusLowerThreshold 
      || Candidate.hm >= params.StartupHardenRadiusUpperThreshold
    ) {
      return false;
    }
    if constexpr (MAG_SERIAL_DEBUG) logger.debug("Hardened Candidate solver! time: %d, samples: %d, health: %0.1f/%0.1f, radius: %0.1f", !beforeHardenDelay, improvementSamples, candidateHealth.getHealth(), params.StartupHealthHardenThreshold, Candidate.hm);
    hasHardened = true;
    hardenedTimestamp = now;
    return true;
  }
  // Make sure that we give the calibration a time period after hardening before we "complete" hardening
  // Goes hand in hand with `isForceReplacing`, basically just gives time for forced replacements to work
  // on completing.
  bool hasCompletedHardening = false;
  bool hasHardenedLongEnough() {
    if (hasCompletedHardening) return true;
    if (now - hardenedTimestamp > params.StartupHardeningDuration && isHardened()) {
      hasCompletedHardening = true;
    }
    return hasCompletedHardening;
  }

  // experimental sanity check on soft-iron ellipsoid values (https://github.com/ysoldak/magcal/blob/master/magcal.go#L197)
  bool isGoodSoftCal(float M_Ainv[3][3]) {
    return isHardened();

    // Disabled for now since we no longer create ellipsoid calibrations.
    // Consider bringing back if we calibrate soft-iron again at some point, but if we do, make sure to update it once per
    // sample processing cycle, since it is currently dynamically calculated a ton of times unnessecarily.

    // // soft iron sanity checks
    // float x = M_Ainv[0][0];
    // float y = M_Ainv[1][1];
    // float z = M_Ainv[2][2];

    // float min = params.GoodSoftCalMajorMinimum;
    // float max = params.GoodSoftCalMajorMaximum;
    // float mmult = params.GoodSoftCalMajorMultiplier;
    // float dmult = params.GoodSoftCalDiagMultiplier;
    // if (x < min || y < min || z < min || x > max || y > max || z > max) {
    //   return false;
    // }
    // if (x > y*mmult || x > z*mmult || y > x*mmult || y > z*mmult || z > x*mmult || z > y*mmult) {
    //   return false;
    // }
    // // sanity check diagonals
    // float d1 = fabsf(M_Ainv[0][1] * dmult);
    // float d2 = fabsf(M_Ainv[0][2] * dmult);
    // float d3 = fabsf(M_Ainv[1][2] * dmult);
    // if (d1 > x || d1 > y || d1 > z || d2 > x || d2 > y || d2 > z || d3 > x || d3 > y || d3 > z) { 
    //   return false; 
    // }

    // return true;
  }

  bool doCalibrationsMatch() {
    // If we have not initialized the best calibration then return false
    if (!hasBestCalibration()) return false;
    // check if they are an exact match or not
    if (Candidate.M_Bias[0] != Best.M_Bias[0]) return false;
    if (Candidate.M_Bias[1] != Best.M_Bias[1]) return false;
    if (Candidate.M_Bias[2] != Best.M_Bias[2]) return false;
    for (int i = 0; i < 3; i++) {
      if (Candidate.M_Ainv[i][0] != Best.M_Ainv[i][0]) return false;
      if (Candidate.M_Ainv[i][1] != Best.M_Ainv[i][1]) return false;
      if (Candidate.M_Ainv[i][2] != Best.M_Ainv[i][2]) return false;
    }
    if (Candidate.hm != Best.hm) return false;
    return true;
  }
  bool hasBestCalibration() {
    if (Best.M_Bias[0] == 0 && Best.M_Bias[1] == 0 && Best.M_Bias[2] == 0) return false;
    return true;
  }

  /**
   * Handle creation of the calibration
   */
  int samplerDelay = 0;
  bool vqfHasBeenHealthy = false;
  float healthyDuration = 0;
  float totalHealthyTime = 0;
  float disturbedDuration = 0;
  float totalDisturbedTime = 0;
  long lastHealthyTime = 0;
  bool hasPromotedCandidateCalibration = false;
  uint32_t lastCandidateCalibrationTimeout = 0;
  uint32_t lastCandidatePromotion = 0;
  void provideMagSample(float* sample) {
    // delay to start calibration
    if (!startCalibration) { return; }
    // only collect a datapoint every X samples provided (unless we are filling initial array)
    samplerDelay++;
    if (samplerDelay % params.SampleFrequency != 0) { return; }
    samplerDelay = 0;
    
    // If we have a best calibration, and that best calibration has a good soft calibration, don't get rid of it in favor of a soft
    // calibration that is not a good soft calibration. Don't toss out good for bad.
    bool betterSoftCal = true;
    if (hasBestCalibration() && isGoodSoftCal(Best.M_Ainv) && !isGoodSoftCal(Candidate.M_Ainv)) { betterSoftCal = false; }
    // Check if the current candidate ellipsoid is the best one we have right now
    // We do this before accepting a new point and calculating a new ellipsoid
    // This means early on we will get lots of calibrations accepted then it becomes harder
    if (
      !doCalibrationsMatch() 
      && activeHealth.getHealth() < candidateHealth.getHealth() 
      && candidateHealth.getHealth() > params.CandidateMinPromotionHealth
      && candidateHealth.getHealth() - activeHealth.getHealth() >= params.CandidateImprovementMinimum
      && betterSoftCal 
      && isHardened() && hasHardenedLongEnough() && !isForceReplacing
    ) {
      hasPromotedCandidateCalibration = true;
      lastCandidatePromotion = now;
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("[%lld] Promoting Candidate Ellipsoid to Best Ellipsoid! Active Health: %0.3f, Candidate Health: %0.3f", now, activeHealth.getHealth(), candidateHealth.getHealth());
      Best = Candidate;
#if MAGCAL_DEBUG
      emitNewBest();
#endif
      // Wipe out part of the point cloud to force reconvergence of calibration
      if (params.EnablePointCleaning) {
        for (int i = 0; i < SAMPLES_TOTAL; i++) {
          if (i % params.CleaningInterval != 0) continue;
#if MAGCAL_DEBUG
          float oldSample[3] = {points[i].x, points[i].y, points[i].z};
#endif
          points[i] = {};
#if MAGCAL_DEBUG
          float newSample[3] = {0.0f, 0.0f, 0.0f};
          emitSampleAccept(newSample, oldSample, i);
#endif
        }
        recalculateMinDistance();
        
        // Make sure that we don't snap to a new heading when processing the next sample.
        fusion->setNeedsMagDeltaOffset(true);
      }

      // Reset or penalize candidate health to make the new candidate prove it's healthy over a new time period.
      if (params.CandidateApplyPenaltyAfterPromotion)
        candidateHealth.setHealth(candidateHealth.getHealth() + params.CandidateHealthPenaltyAfterPromotion);
      else if (params.CandidateHealthResetAfterPromotion)
        candidateHealth.setHealth(params.CandidateHealthAfterPromotion);
    }

    // Debug with VQF State.
    if constexpr (MAG_SERIAL_DEBUG) {
      if (vqfState.magDistDetected && vqfState.kMagInit != 1) {
        // Log duration that we were healthy!
        if (healthyDuration > 0) {
          logger.debug("[%lld] VQF: Mag is now disturbed! Was healthy for: %0.2f (current accepted mag field: norm %0.4f, dip: %0.4f)", now, healthyDuration, vqfState.magRefNorm, vqfState.magRefDip);
          totalHealthyTime += healthyDuration;
          healthyDuration = 0;
        }
        // Consider also tossing out any samples added to the array in the last 0.5 seconds
        // in case any bad samples have snuck in before VQF could trigger mag disturbance rejections

        // NOTE! Mag disturbance detection DOES NOT handle if a magnet is brought close by but doesn't change the
        // angle. We /might/ still want some way to detect if the sensor readings spiked out of reasonable ranges.
        // ignore provided sample
        // only start ignoring once VQF has been undisturbed a single time
        if (vqfHasBeenHealthy) {
          if (now % 10000 == 0) {
            float disturbedFor = (now - lastHealthyTime) / 1000.0f;
            logger.debug("[%lld] VQF: Mag is Disturbed! Disturbed duration: %0.1f (new candidate: time %0.2f, norm %0.4f, dip: %0.4f)", now, disturbedFor, vqfState.magCandidateT, vqfState.magCandidateNorm, vqfState.magCandidateDip);
          }
          disturbedDuration = vqfState.magRejectT;

          // Don't ignore incoming points by using VQF as the rejector. Good idea in theory, bad in practice. Too many points get
          // rejected which slows down convergence on good calibrations because VQF does not know the correct mag vector.
          // // If we have a healthy calibration, then listen to vqf and ignore the sample, otherwise, keep processing
          // // this filters out momentary disturbances, but allows updating when the disturbance is consistent.
          // // There is a chance that VQF will report disturbances before we have a good soft-iron calibration, and the
          // // disturbance reporting can filter out points that we need to add into our point cloud.
          // if (activeHealth.getHealth() > 0.92) {
          //   return;
          // }
        } else {
          if (now % 10000 == 0) logger.debug("[%lld] VQF: Calibrating for the first time (current candidate: time %0.2f, norm %0.4f, dip: %0.4f)", now, vqfState.magCandidateT, vqfState.magCandidateNorm, vqfState.magCandidateDip);
        }
      } else {
        long timeNow = now;
        if (!vqfHasBeenHealthy) logger.info("[%lld] VQF: Accepted mag heading for first time! Active calibration health: %0.3f, Candidate calibration health: %0.3f, Accepted candidate norm: %0.4f, dip: %0.4f", now, activeHealth.getHealth(), candidateHealth.getHealth(), vqfState.magRefNorm, vqfState.magRefDip);
        if (disturbedDuration > 0) {
          float disturbedFor = (timeNow - lastHealthyTime) / 1000.0f;
          logger.debug("[%lld] VQF: Mag is now healthy again! Was disturbed for: %0.2f (current accepted mag field: norm %0.4f, dip: %0.4f)", now, disturbedFor, vqfState.magRefNorm, vqfState.magRefDip);
          totalDisturbedTime += disturbedFor;
          disturbedDuration = 0;
        }
        lastHealthyTime = timeNow;
        vqfHasBeenHealthy = true;
        if (now % 10000 == 0) logger.debug("[%lld] VQF: Mag is healthy :3! Healthy duration: %0.2f, lastMagDisAngle: %0.2f,  Accepted candidate norm: %0.4f, dip: %0.4f", now, vqfState.magUndisturbedT, vqfState.lastMagDisAngle, vqfState.magRefNorm, vqfState.magRefDip);
        healthyDuration = vqfState.magUndisturbedT;
      }
    }

    // Reset the candidate calibration if we have never promoted after X amount of time
    if (
      params.EnableCandidateCalibrationTimeout
      && !hasPromotedCandidateCalibration 
      && now - lastCandidateCalibrationTimeout > params.CandidateCalibrationTimeout
      // && candidateHealth.getHealth() < params.CandidateCalibrationTimeoutThreshold
    ) {
      if constexpr (MAG_SERIAL_DEBUG) logger.info("[%lld] Candidate Calibration Timed Out!!! Resetting...", now);
      lastCandidateCalibrationTimeout = now;
      resetCandidateCalibration();
    }
    // Reset the calibration if we have not promoted within the last X amount of time.
    if (
      params.EnableCandidateCalibrationDecay
      && now - lastCandidatePromotion > params.CandidateCalibrationDecayTime
    ) {
      if constexpr (MAG_SERIAL_DEBUG) logger.info("[%lld] Candidate Calibration not promoted in a while!!! Decaying some points...", now);
      lastCandidatePromotion = now; // update to give an offset even though we have not promoted.

      for (int i = 0; i < SAMPLES_TOTAL; i++) {
        if (i % params.DecayInterval != 0) continue;
#if MAGCAL_DEBUG
        float oldSample[3] = {points[i].x, points[i].y, points[i].z};
#endif
        points[i] = {};
#if MAGCAL_DEBUG
        float newSample[3] = {0.0f, 0.0f, 0.0f};
        emitSampleAccept(newSample, oldSample, i);
#endif
      }
      candidateHealth.setHealth(params.CandidateHealthAfterDecay);
      recalculateMinDistance();
    }

    // first check if there are any still empty
    int emptyIndex = getFirstEmpty();
    MagPointDist search = getMinDistance(sample);
    float minDistance = search.minDist;
    // when building the array require a spread sample.
    if (params.UseDistanceFreshPoints && emptyIndex != -1 && minDistance < params.MinDistanceFreshPoints) return;
    if (params.UseGyrFreshPoints && emptyIndex != -1 && fusion->norm(vqfState.restLastGyrLp, 3) < params.MinGyrFreshPoints) return;
    
    if (emptyIndex != -1) {
      points[emptyIndex].x = sample[0];
      points[emptyIndex].y = sample[1];
      points[emptyIndex].z = sample[2];

      if constexpr (MAG_SERIAL_DEBUG) logger.debug("[%lld] Adding new datapoint to initial point cloud: %0.2f, %0.2f, %0.2f (dist: %0.2f) (indexFilled: %d)", now, sample[0], sample[1], sample[2], minDistance, emptyIndex);

      scheduledDistanceUpdate = true; // onPointUpdate(emptyIndex);
      scheduledDistanceUpdatePoint = emptyIndex;
      if (countEmpty() == 0) {
        runCalibration(true);
        // force log first calibration
        logStatus(true);
      }
#if MAGCAL_DEBUG
      float oldSample[3] = {0.0f, 0.0f, 0.0f};
      emitSampleAccept(sample, oldSample, emptyIndex);
#endif
      return;
    }

#if BENCHMARK_MAG_CALIBRATOR
    magCalibrateBM.before();
#endif
    // if there are not any empty slots, check if we are better than the worst sample, if so, replace it.
    int worstSample = getWorstSample();

    // if we are stuck in a bad state, go ahead and wipe out half of the points and specifically the point that is bad.
    if (forceReplaceCount > params.ForceRemoveMaxRetries) {
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("Force replacing stuck in bad state, wiping half of the point cloud to clear bad state...");
      forceReplaceCount = 0;
      // Wipe out part of the point cloud to force reconvergence
      if (params.EnablePointCleaning) {
        for (int i = 0; i < SAMPLES_TOTAL; i++) {
          if (i % params.CleaningInterval != 0) continue;
#if MAGCAL_DEBUG
          float oldSample[3] = {points[i].x, points[i].y, points[i].z};
#endif
          points[i] = {};
#if MAGCAL_DEBUG
          float newSample[3] = {0.0f, 0.0f, 0.0f};
          emitSampleAccept(newSample, oldSample, i);
#endif
        }
      }
      points[worstSample] = {};
      recalculateMinDistance();
#if BENCHMARK_MAG_CALIBRATOR
      magCalibrateBM.after();
#endif
      return;
    }

    // test how well the new point fits the existing ellipsoid
    float score = 0.0f;
    float testSample[3] = {sample[0], sample[1], sample[2]};
    scaleAndScore(&testSample[0], &score, Candidate.M_Bias, Candidate.M_Ainv, Candidate.hmSq);

    float weightedTrustScore = calculateTrust(minDistance, score);

    // hard ignore points that deviate from the **best** ellipsoid skin **UNLESS** we are force replacing a bad point
    // make sure there is either a good soft calibration **OR** that the calibration is healthy
    if (
      score > params.NewPointsMaxDeviation
      && (isGoodSoftCal(Candidate.M_Ainv))
      && points[worstSample].trust > 0.0f
    ) { 
#if BENCHMARK_MAG_CALIBRATOR
      magCalibrateBM.after();
#endif
      return; 
    }
    // don't accept bad samples in the first place.
    if (minDistance > averageDistance * params.ForceRemoveDistanceMultiplier && minDistance > params.ForceRemoveMinDistance) { 
#if BENCHMARK_MAG_CALIBRATOR
      magCalibrateBM.after();
#endif
      return; 
    }
    // if we are force replacing a point, make sure we are accepting a less deviated sample into the array instead of a worse sample
    if (points[worstSample].trust <= 0.0f && (score > params.ForceRemoveDeviation && score > points[worstSample].deviation) && isGoodSoftCal(Candidate.M_Ainv)) {
#if BENCHMARK_MAG_CALIBRATOR
      magCalibrateBM.after();
#endif
      return; 
    }

    // See if it is a better point than an existing one
    if ((weightedTrustScore > points[worstSample].trust || points[worstSample].trust <= 0.0f)) {
      forceReplaceCount = 0;
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("[%lld] Replacing!! Active health: %0.3f, Candidate health: %0.3f, Weighted Trust: %0.4f, Deviation Score: %0.4f, Raw Distance: %0.2f, New Point: (%0.2f, %0.2f, %0.2f) | Worst index: %d, worst trust: %0.4f, worst dist: %0.2f, worst score: %0.4f, worst Point: (%0.2f, %0.2f, %0.2f) ", now, activeHealth.getHealth(), candidateHealth.getHealth(), weightedTrustScore, score, minDistance, sample[0], sample[1], sample[2], worstSample, points[worstSample].trust, points[worstSample].minDist, points[worstSample].deviation, points[worstSample].x, points[worstSample].y, points[worstSample].z);
#if MAGCAL_DEBUG
      float oldSample[3] = {points[worstSample].x, points[worstSample].y, points[worstSample].z};
      float newSample[3] = {sample[0], sample[1], sample[2]};
#endif
      // replace the worst sample
      points[worstSample].x = sample[0];
      points[worstSample].y = sample[1];
      points[worstSample].z = sample[2];
      improvementSamples++;
      
      // use magneto
#if BENCHMARK_MAG_CALIBRATOR
      magCalibrateBM.after(); // stop before magneto
#endif
      runCalibration();
      // schedule an update of the min distance now that we have accepted a new point (and maybe created a new calibration)
      scheduledDistanceUpdate = true; // onPointUpdate(worstSample);
      scheduledDistanceUpdatePoint = worstSample;
#if MAGCAL_DEBUG
      emitSampleAccept(newSample, oldSample, worstSample);
#endif
    } else {
#if BENCHMARK_MAG_CALIBRATOR
      magCalibrateBM.after();
#endif
    }
  };

  void runCalibration(bool forceCreate = false) {
    // throttle how frequently the calibration algorithm is run (points are still adjusted)
    // defer until the next good point is found, don't schedule it.
    if (now - lastEllipsoidCreate <= params.ThrottleEllipsoidCalculation && !forceCreate) { 
      ellipsoidThrottleAttempts++;
      if constexpr (MAG_SERIAL_DEBUG) logger.debug("Throttling Ellipsoid creation! Throttled %d times during this period.", ellipsoidThrottleAttempts);
      return; 
    }
    ellipsoidThrottleAttempts = 0;
    lastEllipsoidCreate = now;

#if BENCHMARK_MAG_CALIBRATOR
    magnetoCalculateBM.before();
#endif
    // runMagneto();
    run4ElementCalib();
#if BENCHMARK_MAG_CALIBRATOR
    magnetoCalculateBM.after();
#endif

    // schedule/defer some updates to the next cycle(s)
    scheduledFullTrustUpdate = true; // recalculateTrustScores();

    // lower health trust score now that we calibrated a new ellipsoid
    // This will cause the trust score to go negative if frequent ellipsoid generation is occuring, this is intentional.
    candidateHealth.setHealth(
      std::max(
        params.CandidateNewEllipsoidHealthMin, 
        candidateHealth.getHealth() + params.CandidateNewEllipsoidHealthPenalty
      )
    );

#if MAGCAL_DEBUG
    emitNewCandidate();
#endif
    if constexpr (MAG_SERIAL_DEBUG) logger.debug("Candidate Calibration created! Active Health: %0.3f, Candidate Health: %0.3f", activeHealth.getHealth(), candidateHealth.getHealth());
  }

  // the hard iron bias/sphere center
  int ellipsoidThrottleAttempts = 0;
  void runMagneto() {
    // create a new calibration
    MagnetoCalibration* magneto = new MagnetoCalibration();
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      if (isEmptySlot(i)) continue; // skip empty samples
      magneto->sample(points[i].x, points[i].y, points[i].z);  
    }
    float M_BAinv[4][3];
    double hmTemp = Candidate.hm;
    magneto->current_calibration(M_BAinv, &hmTemp);
    delete magneto;

    Candidate.M_Bias[0] = M_BAinv[0][0];
    Candidate.M_Bias[1] = M_BAinv[0][1];
    Candidate.M_Bias[2] = M_BAinv[0][2];
    Candidate.hm = static_cast<float>(hmTemp);
    // precalculate the fast sqrt estimate version once to use downstream
    Candidate.hmSq = 0.5f / (Candidate.hm * Candidate.hm);

    for (int i = 0; i < 3; i++){
      Candidate.M_Ainv[0][i] = M_BAinv[1][i];
      Candidate.M_Ainv[1][i] = M_BAinv[2][i];
      Candidate.M_Ainv[2][i] = M_BAinv[3][i];
    }
  }

  // Kasa's Method for 4 element linear least squares sphere fitting.
  // Utilizes the MotionCal magcal algorithm to perform linear math to identify a radius and offset for the hard-iron calibration
  MotionCal_MagCalibration_t magcaler;
  void run4ElementCalib() {
    for (int i = 0; i < SAMPLES_TOTAL; i++) {
      if (isEmptySlot(i)) {
        magcaler.valid[i] = 0;
      } else {
        magcaler.valid[i] = 1;
      }
      magcaler.BpFast[0][i] = points[i].x;
      magcaler.BpFast[1][i] = points[i].y;
      magcaler.BpFast[2][i] = points[i].z;
    }

    // run solver
    fUpdateCalibration4INV(&magcaler);

    // set candidate to new "trial" outputs
    Candidate.M_Bias[0] = magcaler.trV[0];
    Candidate.M_Bias[1] = magcaler.trV[1];
    Candidate.M_Bias[2] = magcaler.trV[2];
    Candidate.hm = magcaler.trB;
    // precalculate the fast sqrt estimate version once to use downstream
    Candidate.hmSq = 0.5f / (Candidate.hm * Candidate.hm);
  }
};

}  // namespace SlimeVR::Sensors::RuntimeCalibration