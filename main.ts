/**
 * BitBot XL — Elite U18 competition racer
 * 
 * Predictive corners, sonar-line fusion, anti-interference, adaptive elite speed
 * 
 * No controller / no radio — fully autonomous
 */
/**
 * Line sensor fusion
 */
/**
 * Sonar fusion
 */
/**
 * Per-loop sensor snapshot (read once per tick)
 */
/**
 * Error history for predictive search
 */
function getStartBiasError () {
    if (input.runningTime() - raceStartMs > START_BIAS_MS) {
        return 0
    }
    return clamp(startLineBias * START_BIAS_GAIN, -20, 20)
}
// ---------------- HELPERS ----------------
function clamp (v: number, min: number, max: number) {
    if (v < min) {
        return min
    }
    if (v > max) {
        return max
    }
    return v
}
function pushErrorHistory (e: number) {
    slot = errHistIdx % ERROR_HISTORY_LEN
    errHistIdx += 1
    if (slot == 0) {
        errHist0 = e
    } else if (slot == 1) {
        errHist1 = e
    } else if (slot == 2) {
        errHist2 = e
    } else if (slot == 3) {
        errHist3 = e
    } else {
        errHist4 = e
    }
}
// ---------------- STATE HANDLERS ----------------
function doFollowLine () {
    left = snapLeft
    right = snapRight
    distance3 = snapDistance
    if (lineFullyLost()) {
        lineLosses += 1
        lostCount = 1
        arcDir = predictedSearchDir()
        lastSeenDir = arcDir
        setConfidence(-5)
        enterState(DriveState.LineLost)
basic.pause(LOOP_MS)
        return
    }
    if (!(lineConfirmed())) {
        setConfidence(-2)
    } else {
        lostCount = 0
        setConfidence(1)
    }
    rawError = computeFusedLineError(left, right)
    if (rawError < 0) {
        lastSeenDir = -1
        straightCount = 0
        wideLineCount = 0
    } else if (rawError > 0) {
        lastSeenDir = 1
        straightCount = 0
        wideLineCount = 0
    } else {
        straightCount += 1
        if (left == 1 && right == 1) {
            wideLineCount += 1
        } else {
            wideLineCount = 0
        }
    }
    smoothedError = ERROR_SMOOTH * rawError + (1 - ERROR_SMOOTH) * smoothedError
    smoothedError = smoothedError + getStartBiasError()
    pushErrorHistory(smoothedError)
    rawDerivative = smoothedError - lastError
    derivative = rawDerivative * DERIV_NEW_WEIGHT + lastDerivative * (1 - DERIV_NEW_WEIGHT)
    errorAccel = derivative - lastDerivative
    lastDerivative = derivative
    lastError = smoothedError
    if (Math.abs(smoothedError) < 8) {
        integral = 0
    } else {
        integral = clamp(integral + smoothedError / 25, 0 - INTEGRAL_CLAMP, INTEGRAL_CLAMP)
    }
    motorSpeed = Math.idiv(Math.abs(currentLeft) + Math.abs(currentRight), 2)
    gains = getAdaptiveGains(Math.abs(smoothedError), Math.abs(derivative), motorSpeed)
    kp2 = gains[0]
    kd2 = gains[1]
    correction = kp2 * smoothedError / 100 + kd2 * derivative + KI * integral
    correction = Math.idiv(correction * sensorQuality, 100)
    base2 = getFollowBaseSpeed(distance3)
    base2 = speedForCorrection(correction, base2)
    targetLeft = clamp(base2 + correction, -100, 100)
    targetRight = clamp(base2 - correction, -100, 100)
    if (Math.abs(correction) > 40) {
        setConfidence(-1)
    }
    sharpTurn = Math.abs(smoothedError) > 55 || Math.abs(derivative) > 35
    eliteRamp = isEliteStraight()
    driveSmooth(targetLeft, targetRight, sharpTurn, eliteRamp)
    basic.pause(LOOP_MS)
}
function computeFusedLineError (left: number, right: number) {
    if (left == 1 && right == 0) {
        return -100
    }
    if (left == 0 && right == 1) {
        return 100
    }
    if (left == 1 && right == 1) {
        return smoothedError * 0.25
    }
    // Transition / noisy reads: use vote scores before stable state catches up
    if (leftVoteScore != rightVoteScore) {
        return (rightVoteScore - leftVoteScore) / 2
    }
    return smoothedError
}
function readRightRaw () {
    return bitbot.readLine(BBLineSensor.Right)
}
function lineFullyLost () {
    return stableLeft == 0 && stableRight == 0 && lineLossStreak >= LINE_LOSS_CONFIRM
}
function updateLineSide (voted: number, stable: number, onStreak: number, offStreak: number) {
    if (voted == 1) {
        offStreak = 0
        if (stable == 0) {
            onStreak += 1
        } else {
            onStreak = LINE_ON_CONFIRM
        }
        if (onStreak >= LINE_ON_CONFIRM) {
            stable = 1
        }
    } else {
        onStreak = 0
        if (stable == 1) {
            offStreak += 1
        } else {
            offStreak = LINE_OFF_CONFIRM
        }
        if (offStreak >= LINE_OFF_CONFIRM) {
            stable = 0
        }
    }
    return [stable, onStreak, offStreak]
}
function lineSeenFast () {
    return instantLeft == 1 || instantRight == 1
}
input.onLogoEvent(TouchButtonEvent.Pressed, function () {
    basic.showNumber(confidence)
})
function sonarApproaching () {
    if (sonarTrendFill < SONAR_TREND_SAMPLES) {
        return false
    }
    return sonarTrend0 > sonarTrend1 && sonarTrend1 > sonarTrend2
}
function setConfidence (delta: number) {
    let CONFIDENCE_MIN = 0
    confidence = clamp(confidence + delta, CONFIDENCE_MIN, CONFIDENCE_MAX)
}
function sonarOutlier (sample: number, reference: number) {
    if (sample <= 0 || reference <= 0) {
        return false
    }
    // Reject spurious far echoes only; rolling median handles close glitches.
    return sample > reference + SONAR_MAX_JUMP_CM
}
function doGapRecover () {
    if (lineSeen()) {
        lostCount = 0
        enterState(DriveState.FollowLine)
basic.pause(LOOP_MS)
        return
    }
    if (input.runningTime() - gapRecoverStartMs >= GAP_RECOVER_MS) {
        searchStartMs = input.runningTime()
        lastArcSwitchMs = searchStartMs
        arcDir = predictedSearchDir()
        lastSeenDir = arcDir
        enterState(DriveState.SearchPivot)
basic.pause(LOOP_MS)
        return
    }
    deadReckonCm = deadReckonCm + Math.idiv(GAP_SPEED * LOOP_MS, 12)
    if (deadReckonCm > 18) {
        driveSmooth(GAP_SPEED + 2, GAP_SPEED + 2, false, false)
    } else {
        driveSmooth(GAP_SPEED, GAP_SPEED, false, false)
    }
    basic.showIcon(IconNames.Happy)
    basic.pause(LOOP_MS)
}
function lineSeen () {
    return lineSeenFast()
}
function pushSonarTrend (cm: number) {
    sonarTrend0 = sonarTrend1
    sonarTrend1 = sonarTrend2
    sonarTrend2 = cm
    if (sonarTrendFill < SONAR_TREND_SAMPLES) {
        sonarTrendFill += 1
    }
}
function tryClearObstacle () {
    stopAll()
    distance2 = snapDistance
    minQuality2 = SONAR_QUALITY_MIN_CLEAR
    if (isNoisySonar()) {
        minQuality2 = 70
    }
    if (distance2 >= OBSTACLE_OFF_CM && sonarQuality >= minQuality2) {
        obstacleClearStreak += 1
    } else {
        obstacleClearStreak = 0
    }
    if (obstacleClearStreak < requiredClearCount()) {
        basic.showIcon(IconNames.No)
        basic.pause(80)
        return true
    }
    obstacleLatched = false
    obstacleHitStreak = 0
    obstacleClearStreak = 0
    music.playTone(988, music.beat(BeatFraction.Eighth))
    basic.showIcon(IconNames.Happy)
    gapRecoverStartMs = input.runningTime()
    lostCount = 0
    arcDir = predictedSearchDir()
    lastSeenDir = arcDir
    resetPid()
    enterState(DriveState.GapRecover)
setConfidence(3)
    basic.pause(100)
    return true
}
input.onButtonPressed(Button.A, function () {
    if (isEliteStraight()) {
        basic.showString("E")
    } else {
        basic.showNumber(interferenceLevel)
    }
    basic.pause(350)
    basic.showNumber(sonarQuality)
    basic.pause(350)
    basic.showNumber(sensorQuality)
})
function doSearchPivot () {
    if (lineSeen()) {
        lostCount = 0
        enterState(DriveState.FollowLine)
basic.pause(LOOP_MS)
        return
    }
    now = input.runningTime()
    if (now - searchStartMs >= SEARCH_TIMEOUT_MS) {
        if (now - lastArcSwitchMs >= ARC_SWITCH_MS) {
            arcDir = arcDir * -1
            lastArcSwitchMs = now
        }
        arcSpeed = SEARCH_SPEED
        if (confidence < 35) {
            arcSpeed = 14
        }
        driveSmooth(arcSpeed * arcDir, Math.idiv(arcSpeed, 2) * arcDir, true, false)
        basic.showIcon(IconNames.Asleep)
    } else if (arcDir < 0) {
        driveSmooth(0 - SEARCH_SPEED, SEARCH_SPEED, true, false)
        basic.showIcon(IconNames.Confused)
    } else {
        driveSmooth(SEARCH_SPEED, 0 - SEARCH_SPEED, true, false)
        basic.showIcon(IconNames.Confused)
    }
    basic.pause(LOOP_MS)
}
function getCornerBrakePercent () {
    if (Math.abs(lastDerivative) > CORNER_PREDICT_DERIV) {
        brake = brake + 8
    }
    if (Math.abs(smoothedError) > CORNER_PREDICT_ERROR) {
        brake = brake + 10
    }
    if (Math.abs(errorAccel) > CORNER_PREDICT_ACCEL) {
        brake = brake + 8
    }
    return clamp(brake, 0, CORNER_BRAKE_MAX)
}
function readLeftRaw () {
    return bitbot.readLine(BBLineSensor.Left)
}
function getAdaptiveGains (absError: number, absDeriv: number, motorSpeed: number) {
    turnBlend = clamp(absError + absDeriv * 25, 0, 100)
    kp = KP_STRAIGHT + Math.idiv((KP_TURN - KP_STRAIGHT) * turnBlend, 100)
    kd = KD_STRAIGHT + Math.idiv((KD_TURN - KD_STRAIGHT) * turnBlend, 100)
    if (motorSpeed > 65) {
        kp = Math.idiv(kp * 88, 100)
        kd = Math.idiv(kd * 115, 100)
    }
    return [kp, kd]
}
// ---------------- SONAR ----------------
function tryDetectObstacle () {
    distance = snapDistance
    hitThreshold = OBSTACLE_ON_CM
    if (sonarApproaching() && sonarQuality >= 60) {
        hitThreshold += 2
    }
    minQuality = SONAR_QUALITY_MIN_HIT
    if (isNoisySonar()) {
        minQuality = 65
    }
    if (distance > 0 && distance < hitThreshold && sonarQuality >= minQuality) {
        if (shouldVetoObstacleHit()) {
            obstacleHitStreak = 0
        } else {
            obstacleHitStreak += 1
        }
    } else {
        obstacleHitStreak = 0
    }
    if (obstacleHitStreak < requiredHitCount()) {
        return false
    }
    obstacleLatched = true
    obstacleClearStreak = 0
    obstacleCount += 1
    stopAll()
    enterState(DriveState.ObstacleStop)
resetPid()
    basic.showIcon(IconNames.No)
    basic.pause(LOOP_MS)
    setConfidence(-6)
    return true
}
function speedForCorrection (correction: number, base: number) {
    a = Math.abs(correction)
    if (a > 50) {
        return MIN_SPEED - 4
    }
    if (a > 35) {
        return MIN_SPEED
    }
    if (a > 18) {
        return base - 10
    }
    return base
}
function markInterference (level: number) {
    interferenceLevel = clamp(level, 0, 100)
}
function scanAllSensors () {
    updateLineSensors()
    snapLeft = stableLeft
    snapRight = stableRight
    snapDistance = readSonarBurstCm()
}
function sonarBurstSpread (valid: number, s0: number, s1: number, s2: number) {
    if (valid <= 1) {
        return 0
    }
    lo = s0
    hi = s0
    if (valid >= 2) {
        if (s1 < lo) {
            lo = s1
        }
        if (s1 > hi) {
            hi = s1
        }
    }
    if (valid >= 3) {
        if (s2 < lo) {
            lo = s2
        }
        if (s2 > hi) {
            hi = s2
        }
    }
    return hi - lo
}
function pushSonarBuffer (cm: number) {
    if (sonarBufFill == 0) {
        sonarBuf0 = cm
        sonarBuf1 = cm
        sonarBuf2 = cm
        sonarBufFill = SONAR_BUFFER_LEN
    } else {
        sonarBuf0 = sonarBuf1
        sonarBuf1 = sonarBuf2
        sonarBuf2 = cm
    }
}
function lineConfirmed () {
    return stableLeft == 1 || stableRight == 1
}
input.onGesture(Gesture.Shake, function () {
    basic.showNumber(maxSpeedReached)
    basic.pause(400)
    basic.showNumber(obstacleCount)
})
function enableRadioForRemoteOnly () {
    radio.on()
radio.setGroup(RADIO_GROUP_ID)
    radio.setFrequencyBand(RADIO_FREQ_BAND)
    radio.setTransmitPower(3)
    radio.setTransmitSerialNumber(false)
}
function doLineLost () {
    if (lineSeen()) {
        lostCount = 0
        enterState(DriveState.FollowLine)
basic.pause(LOOP_MS)
        return
    }
    lostCount += 1
    setConfidence(-1)
    if (lostCount <= LOST_LIMIT) {
        coast = NORMAL_BASE_SPEED - 15
        if (confidence < 45) {
            coast = NORMAL_BASE_SPEED - 20
        }
        coast = clamp(coast, 20, 70)
        // Bias coast toward last predicted line side
        bias = Math.idiv(coast, 8) * lastSeenDir
        driveSmooth(coast + bias, coast - bias, false, false)
        basic.showIcon(IconNames.Square)
        basic.pause(LOOP_MS)
        return
    }
    searchStartMs = input.runningTime()
    lastArcSwitchMs = searchStartMs
    arcDir = predictedSearchDir()
    lastSeenDir = arcDir
    enterState(DriveState.SearchPivot)
basic.pause(LOOP_MS)
}
function stopAll () {
    bitbot.stop(BBStopMode.Brake)
    currentLeft = 0
    currentRight = 0
}
input.onButtonPressed(Button.AB, function () {
    running = true
    obstacleLatched = false
    obstacleHitStreak = 0
    obstacleClearStreak = 0
    lostCount = 0
    lineLossStreak = 0
    resetPid()
    primeSensors()
    enterState(DriveState.FollowLine)
basic.showIcon(IconNames.Yes)
})
function readSonarBurstCm () {
    ref = lastSonarCm
    sonarStaggerPause()
    if (sonarBufFill >= SONAR_BUFFER_LEN) {
        ref = median3(sonarBuf0, sonarBuf1, sonarBuf2)
    }
    while (j < SONAR_BURST_SAMPLES) {
        d = bitbot.sonar(BBPingUnit.Centimeters)
        if (d > 0 && d <= SONAR_VALID_MAX_CM) {
            if (!(sonarOutlier(d, ref))) {
                if (valid == 0) {
                    s0 = d
                } else if (valid == 1) {
                    s1 = d
                } else {
                    s2 = d
                }
                valid += 1
            }
        }
        basic.pause(SONAR_PING_GAP_MS)
        j += 1
    }
    if (valid == 0) {
        sonarInvalidStreak += 1
        sonarCrosstalkStreak += 1
        sonarQuality = clamp(sonarQuality - 15, 10, 100)
        markInterference(sonarQuality)
        return lastSonarCm
    }
    if (sonarInvalidStreak > 2) {
        sonarBufFill = 0
    }
    sonarInvalidStreak = 0
    spread = sonarBurstSpread(valid, s0, s1, s2)
    if (valid >= 2 && spread > SONAR_BURST_AGREE_CM) {
        sonarCrosstalkStreak += 1
        sonarQuality = clamp(sonarQuality - 20, 10, 100)
        markInterference(sonarQuality)
        return lastSonarCm
    }
    sonarCrosstalkStreak = 0
    if (valid == 1) {
        burst = s0
    } else if (valid == 2) {
        burst = Math.idiv(s0 + s1, 2)
    } else {
        burst = median3(s0, s1, s2)
    }
    sonarQuality = clamp(valid * 30 + 20 - spread * 2, 30, 100)
    markInterference(sonarQuality)
    pushSonarBuffer(burst)
    pushSonarTrend(burst)
    lastSonarCm = burst
    if (sonarBufFill < SONAR_BUFFER_LEN) {
        return burst
    }
    return median3(sonarBuf0, sonarBuf1, sonarBuf2)
}
// ---------------- INPUT ----------------
input.onButtonPressed(Button.B, function () {
    running = false
    enterState(DriveState.Stopped)
stopAll()
    basic.showIcon(IconNames.Skull)
})
function shouldVetoObstacleHit () {
    if (stableLeft != 1 || stableRight != 1) {
        return false
    }
    if (straightCount < 4) {
        return false
    }
    if (sonarApproaching() && sonarQuality >= 60) {
        return false
    }
    if (isNoisySonar()) {
        return true
    }
    if (sonarCrosstalkStreak >= 1 && snapDistance > OBSTACLE_ON_CM - 3) {
        return true
    }
    return false
}
function predictedSearchDir () {
    sum = errHist0 + errHist1 + errHist2 + errHist3 + errHist4
    if (sum < -20) {
        return -1
    }
    if (sum > 20) {
        return 1
    }
    return lastSeenDir
}
function getFollowBaseSpeed (distance: number) {
    base = NORMAL_BASE_SPEED
    if (isEliteStraight()) {
        base = ELITE_SPEED
    } else if (confidence >= 85 && straightCount >= STRAIGHT_BOOST_LOOPS) {
        base += FAST_BOOST
    } else if (confidence >= 65 && straightCount >= Math.idiv(STRAIGHT_BOOST_LOOPS, 2)) {
        base += 6
    }
    if (confidence <= 55) {
        base += 0 - 6
    }
    if (confidence <= 35) {
        base += 0 - 12
    }
    cornerBrake = getCornerBrakePercent()
    base = Math.idiv(base * (100 - cornerBrake), 100)
    base = Math.idiv(base * approachSpeedPercent(distance), 100)
    return clamp(base, MIN_SPEED, ELITE_SPEED)
}
function driveSmooth (targetLeft: number, targetRight: number, sharpTurn: boolean, eliteRamp: boolean) {
    targetLeft = clamp(targetLeft, -100, 100)
    targetRight = clamp(targetRight, -100, 100)
    rampStep = 6
    if (eliteRamp) {
        rampStep = 8
    }
    if (sharpTurn) {
        rampStep = 3
    }
    if (currentLeft < targetLeft) {
        currentLeft = Math.min(currentLeft + rampStep, targetLeft)
    } else if (currentLeft > targetLeft) {
        currentLeft = Math.max(currentLeft - rampStep, targetLeft)
    }
    if (currentRight < targetRight) {
        currentRight = Math.min(currentRight + rampStep, targetRight)
    } else if (currentRight > targetRight) {
        currentRight = Math.max(currentRight - rampStep, targetRight)
    }
    driveMotor(BBMotor.Left, currentLeft)
driveMotor(BBMotor.Right, currentRight)
absLeft = Math.abs(currentLeft)
    absRight = Math.abs(currentRight)
    if (absLeft > maxSpeedReached) {
        maxSpeedReached = absLeft
    }
    if (absRight > maxSpeedReached) {
        maxSpeedReached = absRight
    }
}
function isNoisySonar () {
    return sonarCrosstalkStreak >= 2 || sonarQuality < 55
}
function sonarStaggerPause () {
    jitter = input.runningTime() % SONAR_STAGGER_MAX_MS
    basic.pause(jitter + 2)
}
function requiredHitCount () {
    if (isNoisySonar()) {
        return SONAR_HIT_COUNT_NOISY
    }
    return OBSTACLE_HIT_COUNT
}
function updateLineSensors () {
    let votedLeft = burstVoteLine(BBLineSensor.Left)
let votedRight = burstVoteLine(BBLineSensor.Right)
instantLeft = votedLeft
    instantRight = votedRight
    leftVoteScore = votedLeft * 100
    rightVoteScore = votedRight * 100
    leftResult = updateLineSide(votedLeft, stableLeft, leftOnStreak, leftOffStreak)
    stableLeft = leftResult[0]
    leftOnStreak = leftResult[1]
    leftOffStreak = leftResult[2]
    rightResult = updateLineSide(votedRight, stableRight, rightOnStreak, rightOffStreak)
    stableRight = rightResult[0]
    rightOnStreak = rightResult[1]
    rightOffStreak = rightResult[2]
    if (stableLeft == 0 && stableRight == 0) {
        lineLossStreak += 1
    } else {
        lineLossStreak = 0
    }
    if (votedLeft == stableLeft) {
        agree += 1
    }
    if (votedRight == stableRight) {
        agree += 1
    }
    sensorQuality = clamp(agree * 40 + 20, 20, 100)
}
// ---------------- ANTI-INTERFERENCE ----------------
function initAntiInterference () {
    radio.off()
}
function primeSensors () {
    while (k < 2) {
        updateLineSensors()
        readSonarBurstCm()
        k += 1
    }
    snapLeft = stableLeft
    snapRight = stableRight
    snapDistance = lastSonarCm
}
function median3 (a: number, b: number, c: number) {
    if (a <= b && b <= c || c <= b && b <= a) {
        return b
    }
    if (b <= a && a <= c || c <= a && a <= b) {
        return a
    }
    return c
}
function requiredClearCount () {
    if (isNoisySonar()) {
        return SONAR_CLEAR_COUNT_NOISY
    }
    return OBSTACLE_CLEAR_COUNT
}
function approachSpeedPercent (distance: number) {
    if (distance <= 0 || distance >= OBSTACLE_APPROACH_CM) {
        return 100
    }
    span = OBSTACLE_APPROACH_CM - OBSTACLE_ON_CM
    if (span <= 0) {
        return 100
    }
    pct = Math.idiv((distance - OBSTACLE_ON_CM) * 50, span) + 50
    if (sonarApproaching()) {
        pct += 0 - 8
    }
    if (sonarQuality < 50) {
        pct += 0 - 5
    }
    return clamp(pct, 40, 100)
}
function isEliteStraight () {
    return straightCount >= ELITE_STRAIGHT_LOOPS && wideLineCount >= WIDE_LINE_LOOPS && sensorQuality >= 82 && interferenceLevel >= 65 && Math.abs(smoothedError) < 10 && Math.abs(lastDerivative) < 12 && confidence >= 80 && !(sonarApproaching())
}
function sampleStartLineBias () {
    updateLineSensors()
    if (stableLeft == 1 && stableRight == 0) {
        startLineBias = startLineBias - 1
    } else if (stableLeft == 0 && stableRight == 1) {
        startLineBias = startLineBias + 1
    }
}
function resetPid () {
    lastError = 0
    smoothedError = 0
    lastDerivative = 0
    errorAccel = 0
    integral = 0
    straightCount = 0
    wideLineCount = 0
    deadReckonCm = 0
    errHist0 = 0
    errHist1 = 0
    errHist2 = 0
    errHist3 = 0
    errHist4 = 0
    errHistIdx = 0
}
let pct = 0
let span = 0
let k = 0
let agree = 0
let rightOffStreak = 0
let rightOnStreak = 0
let rightResult: number[] = []
let leftOffStreak = 0
let leftOnStreak = 0
let leftResult: number[] = []
let jitter = 0
let absRight = 0
let absLeft = 0
let rampStep = 0
let cornerBrake = 0
let base = 0
let sum = 0
let burst = 0
let spread = 0
let sonarCrosstalkStreak = 0
let sonarInvalidStreak = 0
let s2 = 0
let s1 = 0
let s0 = 0
let valid = 0
let d = 0
let j = 0
let lastSonarCm = 0
let ref = 0
let bias = 0
let coast = 0
let maxSpeedReached = 0
let sonarBuf2 = 0
let sonarBuf1 = 0
let sonarBuf0 = 0
let sonarBufFill = 0
let hi = 0
let lo = 0
let a = 0
let obstacleCount = 0
let minQuality = 0
let hitThreshold = 0
let distance = 0
let kd = 0
let kp = 0
let turnBlend = 0
let brake = 0
let arcSpeed = 0
let now = 0
let interferenceLevel = 0
let obstacleHitStreak = 0
let obstacleLatched = false
let obstacleClearStreak = 0
let minQuality2 = 0
let distance2 = 0
let deadReckonCm = 0
let lastArcSwitchMs = 0
let searchStartMs = 0
let gapRecoverStartMs = 0
let sonarTrend2 = 0
let sonarTrend1 = 0
let sonarTrend0 = 0
let sonarTrendFill = 0
let instantRight = 0
let instantLeft = 0
let stable = 0
let onStreak = 0
let offStreak = 0
let lineLossStreak = 0
let stableRight = 0
let stableLeft = 0
let rightVoteScore = 0
let leftVoteScore = 0
let eliteRamp = false
let sharpTurn = false
let targetRight = 0
let targetLeft = 0
let base2 = 0
let correction = 0
let kd2 = 0
let kp2 = 0
let gains: number[] = []
let motorSpeed = 0
let errorAccel = 0
let lastDerivative = 0
let derivative = 0
let lastError = 0
let rawDerivative = 0
let smoothedError = 0
let wideLineCount = 0
let straightCount = 0
let rawError = 0
let lostCount = 0
let lineLosses = 0
let snapDistance = 0
let distance3 = 0
let snapRight = 0
let right = 0
let snapLeft = 0
let left = 0
let errHist4 = 0
let errHist3 = 0
let errHist2 = 0
let errHist1 = 0
let errHist0 = 0
let errHistIdx = 0
let slot = 0
let startLineBias = 0
let raceStartMs = 0
let sonarQuality = 0
let sensorQuality = 0
let confidence = 0
let arcDir = 0
let lastSeenDir = 0
let running = false
let CONFIDENCE_MAX = 0
let ERROR_HISTORY_LEN = 0
let STRAIGHT_BOOST_LOOPS = 0
let LOST_LIMIT = 0
let OBSTACLE_CLEAR_COUNT = 0
let OBSTACLE_HIT_COUNT = 0
let OBSTACLE_OFF_CM = 0
let OBSTACLE_ON_CM = 0
let RADIO_FREQ_BAND = 0
let RADIO_GROUP_ID = 0
let OBSTACLE_APPROACH_CM = 0
let SONAR_QUALITY_MIN_CLEAR = 0
let SONAR_QUALITY_MIN_HIT = 0
let SONAR_CLEAR_COUNT_NOISY = 0
let SONAR_HIT_COUNT_NOISY = 0
let SONAR_PING_GAP_MS = 0
let SONAR_STAGGER_MAX_MS = 0
let SONAR_TREND_SAMPLES = 0
let SONAR_VALID_MAX_CM = 0
let SONAR_BURST_AGREE_CM = 0
let SONAR_MAX_JUMP_CM = 0
let SONAR_BUFFER_LEN = 0
let SONAR_BURST_SAMPLES = 0
let LINE_LOSS_CONFIRM = 0
let LINE_OFF_CONFIRM = 0
let LINE_ON_CONFIRM = 0
let INTEGRAL_CLAMP = 0
let ERROR_SMOOTH = 0
let DERIV_NEW_WEIGHT = 0
let KI = 0
let KD_TURN = 0
let KP_TURN = 0
let KD_STRAIGHT = 0
let KP_STRAIGHT = 0
let GAP_RECOVER_MS = 0
let ARC_SWITCH_MS = 0
let SEARCH_TIMEOUT_MS = 0
let SEARCH_SPEED = 0
let GAP_SPEED = 0
let START_BIAS_GAIN = 0
let START_BIAS_MS = 0
let CORNER_BRAKE_MAX = 0
let CORNER_PREDICT_ACCEL = 0
let CORNER_PREDICT_ERROR = 0
let CORNER_PREDICT_DERIV = 0
let WIDE_LINE_LOOPS = 0
let ELITE_STRAIGHT_LOOPS = 0
let ELITE_SPEED = 0
let FAST_BOOST = 0
let MIN_SPEED = 0
let NORMAL_BASE_SPEED = 0
let LOOP_MS = 0
let currentRight = 0
let currentLeft = 0
let integral = 0
bitbot.select_model(BBModel.XL)
bitbot.BBBias(BBRobotDirection.Left, 5)
// ---------------- CONFIG ----------------
LOOP_MS = 10
NORMAL_BASE_SPEED = 58
MIN_SPEED = 30
FAST_BOOST = 12
ELITE_SPEED = 82
ELITE_STRAIGHT_LOOPS = 14
WIDE_LINE_LOOPS = 10
CORNER_PREDICT_DERIV = 26
CORNER_PREDICT_ERROR = 42
CORNER_PREDICT_ACCEL = 14
CORNER_BRAKE_MAX = 22
START_BIAS_MS = 2500
START_BIAS_GAIN = 6
GAP_SPEED = 24
SEARCH_SPEED = 16
SEARCH_TIMEOUT_MS = 1400
ARC_SWITCH_MS = 350
GAP_RECOVER_MS = 350
// Dual-gain PID: calm on straights, sharper on turns
KP_STRAIGHT = 18
KD_STRAIGHT = 11
KP_TURN = 30
KD_TURN = 18
KI = 2
DERIV_NEW_WEIGHT = 0.75
ERROR_SMOOTH = 0.6
INTEGRAL_CLAMP = 8
// Line sensor detection (majority vote resists IR / electrical glitches)
let LINE_BURST_SAMPLES = 5
let LINE_VOTES_REQUIRED = 3
LINE_ON_CONFIRM = 1
LINE_OFF_CONFIRM = 3
LINE_LOSS_CONFIRM = 4
// Sonar detection (crosstalk-resistant in crowded arenas)
SONAR_BURST_SAMPLES = 3
SONAR_BUFFER_LEN = 3
SONAR_MAX_JUMP_CM = 12
SONAR_BURST_AGREE_CM = 6
SONAR_VALID_MAX_CM = 120
SONAR_TREND_SAMPLES = 3
SONAR_STAGGER_MAX_MS = 9
SONAR_PING_GAP_MS = 5
SONAR_HIT_COUNT_NOISY = 3
SONAR_CLEAR_COUNT_NOISY = 4
SONAR_QUALITY_MIN_HIT = 55
SONAR_QUALITY_MIN_CLEAR = 60
OBSTACLE_APPROACH_CM = 28
// Unique radio band if you ever re-enable radio on a remote (not used while racing)
RADIO_GROUP_ID = 73
RADIO_FREQ_BAND = 47
OBSTACLE_ON_CM = 14
OBSTACLE_OFF_CM = 18
OBSTACLE_HIT_COUNT = 2
OBSTACLE_CLEAR_COUNT = 3
LOST_LIMIT = 12
STRAIGHT_BOOST_LOOPS = 8
ERROR_HISTORY_LEN = 5
CONFIDENCE_MAX = 100
enum DriveState {
    Stopped,
    FollowLine,
    ObstacleStop,
    GapRecover,
    LineLost,
    SearchPivot,
}
let state = DriveState.FollowLine
running = true
lastSeenDir = 1
arcDir = 1
confidence = 85
sensorQuality = 100
sonarQuality = 100
function driveMotor(motor: BBMotor, speed: number): void {
    speed = clamp(speed, -100, 100)
    if (speed >= 0) {
        bitbot.move(motor, BBDirection.Forward, speed)
    } else {
        bitbot.move(motor, BBDirection.Reverse, -speed)
    }
}
function burstVoteLine(side: BBLineSensor): number {
    let votes = 0
    let i = 0

    while (i < LINE_BURST_SAMPLES) {
        if (bitbot.readLine(side) == 1) {
            votes++
        }
        basic.pause(1)
        i++
    }

    if (votes >= LINE_VOTES_REQUIRED) {
        return 1
    }
    return 0
}
function enterState(next: DriveState): void {
    if (next != DriveState.FollowLine) {
        integral = 0
    }
    state = next
}
// ---------------- STARTUP ----------------
initAntiInterference()
basic.showString("READY")
basic.pause(300)
for (let l = 3; l > 0; l--) {
    basic.showNumber(l)
    sampleStartLineBias()
    basic.pause(300)
    sampleStartLineBias()
    basic.pause(300)
}
basic.showIcon(IconNames.Heart)
basic.pause(300)
primeSensors()
raceStartMs = input.runningTime()
enterState(DriveState.FollowLine)
// ---------------- MAIN LOOP ----------------
basic.forever(function () {
    if (!(running)) {
        stopAll()
        basic.pause(50)
        return
    }
    scanAllSensors()
    if (state == DriveState.ObstacleStop) {
        if (tryClearObstacle()) {
            return
        }
    } else if (!(obstacleLatched)) {
        if (tryDetectObstacle()) {
            return
        }
    }
    if (state == DriveState.FollowLine) {
        doFollowLine()
    } else if (state == DriveState.GapRecover) {
        doGapRecover()
    } else if (state == DriveState.LineLost) {
        doLineLost()
    } else if (state == DriveState.SearchPivot) {
        doSearchPivot()
    } else {
        basic.pause(LOOP_MS)
    }
})
