# BitBot XL — Advanced accuracy competition racer
# Dual-gain PID, filtered sensors, sonar approach braking, predictive recovery
# No controller required
bitbot.select_model(BBModel.XL)
bitbot.bb_bias(BBRobotDirection.LEFT, 5)
# ---------------- CONFIG ----------------
LOOP_MS = 10
NORMAL_BASE_SPEED = 58
MIN_SPEED = 30
FAST_BOOST = 12
GAP_SPEED = 24
SEARCH_SPEED = 16
SEARCH_TIMEOUT_MS = 1400
ARC_SWITCH_MS = 350
GAP_RECOVER_MS = 350
# Dual-gain PID: calm on straights, sharper on turns
KP_STRAIGHT = 18
KD_STRAIGHT = 11
KP_TURN = 30
KD_TURN = 18
KI = 2
DERIV_NEW_WEIGHT = 0.75
ERROR_SMOOTH = 0.6
INTEGRAL_CLAMP = 8
SENSOR_STABLE_READS = 2
SONAR_SAMPLES = 3
OBSTACLE_APPROACH_CM = 28
OBSTACLE_ON_CM = 14
OBSTACLE_OFF_CM = 18
OBSTACLE_HIT_COUNT = 2
OBSTACLE_CLEAR_COUNT = 3
LOST_LIMIT = 12
STRAIGHT_BOOST_LOOPS = 8
ERROR_HISTORY_LEN = 5
CONFIDENCE_MIN = 0
CONFIDENCE_MAX = 100
class DriveState(Enum):
    Stopped = 0
    FollowLine = 1
    ObstacleStop = 2
    GapRecover = 3
    LineLost = 4
    SearchPivot = 5
# ---------------- STATE ----------------
state = DriveState.FollowLine
running = True
lastError = 0
smoothedError = 0
lastDerivative = 0
integral = 0
lostCount = 0
lastSeenDir = 1
straightCount = 0
obstacleLatched = False
obstacleHitStreak = 0
obstacleClearStreak = 0
obstacleCount = 0
gapRecoverStartMs = 0
searchStartMs = 0
lastArcSwitchMs = 0
arcDir = 1
confidence = 85
lineLosses = 0
maxSpeedReached = 0
currentLeft = 0
currentRight = 0
# Sensor debounce
rawLeft = 0
rawRight = 0
stableLeft = 0
stableRight = 0
leftStableStreak = 0
rightStableStreak = 0
# Sonar rolling buffer
sonar0 = 0
sonar1 = 0
sonar2 = 0
sonarFill = 0
# Error history for predictive search
errHist0 = 0
errHist1 = 0
errHist2 = 0
errHist3 = 0
errHist4 = 0
errHistIdx = 0
# ---------------- HELPERS ----------------
def clamp(v: number, min2: number, max2: number):
    if v < min2:
        return min2
    if v > max2:
        return max2
    return v
def stopAll():
    global currentLeft, currentRight
    bitbot.stop(BBStopMode.BRAKE)
    currentLeft = 0
    currentRight = 0
def driveMotor(motor: BBMotor, speed: number):
    speed = clamp(speed, -100, 100)
    if speed >= 0:
        bitbot.move(motor, BBDirection.FORWARD, speed)
    else:
        bitbot.move(motor, BBDirection.REVERSE, -speed)
def driveSmooth(targetLeft: number, targetRight: number, sharpTurn: bool):
    global currentLeft, currentRight, maxSpeedReached
    targetLeft = clamp(targetLeft, -100, 100)
    targetRight = clamp(targetRight, -100, 100)
    rampStep = 6
    if sharpTurn:
        rampStep = 3
    if currentLeft < targetLeft:
        currentLeft = min(currentLeft + rampStep, targetLeft)
    elif currentLeft > targetLeft:
        currentLeft = max(currentLeft - rampStep, targetLeft)
    if currentRight < targetRight:
        currentRight = min(currentRight + rampStep, targetRight)
    elif currentRight > targetRight:
        currentRight = max(currentRight - rampStep, targetRight)
    driveMotor(BBMotor.LEFT, currentLeft)
    driveMotor(BBMotor.RIGHT, currentRight)
    absLeft = abs(currentLeft)
    absRight = abs(currentRight)
    if absLeft > maxSpeedReached:
        maxSpeedReached = absLeft
    if absRight > maxSpeedReached:
        maxSpeedReached = absRight
def readLeftRaw():
    return bitbot.read_line(BBLineSensor.LEFT)
def readRightRaw():
    return bitbot.read_line(BBLineSensor.RIGHT)
def primeSensors():
    global rawLeft, rawRight, stableLeft, stableRight, leftStableStreak, rightStableStreak
    rawLeft = readLeftRaw()
    rawRight = readRightRaw()
    stableLeft = rawLeft
    stableRight = rawRight
    leftStableStreak = SENSOR_STABLE_READS
    rightStableStreak = SENSOR_STABLE_READS
def updateStableSensors():
    global leftStableStreak, rawLeft, rightStableStreak, rawRight, stableLeft, stableRight
    newLeft = readLeftRaw()
    newRight = readRightRaw()
    if newLeft == rawLeft:
        leftStableStreak += 1
    else:
        leftStableStreak = 1
        rawLeft = newLeft
    if newRight == rawRight:
        rightStableStreak += 1
    else:
        rightStableStreak = 1
        rawRight = newRight
    if leftStableStreak >= SENSOR_STABLE_READS:
        stableLeft = rawLeft
    if rightStableStreak >= SENSOR_STABLE_READS:
        stableRight = rawRight
def readLeft():
    return stableLeft
def readRight():
    return stableRight
def median3(a: number, b: number, c: number):
    if (a <= b and b <= c) or (c <= b and b <= a):
        return b
    if (b <= a and a <= c) or (c <= a and a <= b):
        return a
    return c
def readFilteredDistanceCm():
    global sonar0, sonar1, sonar2, sonarFill
    d = bitbot.sonar(BBPingUnit.CENTIMETERS)
    if d > 0:
        if sonarFill == 0:
            sonar0 = d
            sonar1 = d
            sonar2 = d
            sonarFill = SONAR_SAMPLES
        else:
            sonar0 = sonar1
            sonar1 = sonar2
            sonar2 = d
    if sonarFill < SONAR_SAMPLES:
        return d
    return median3(sonar0, sonar1, sonar2)
def lineSeen():
    updateStableSensors()
    return stableLeft == 1 or stableRight == 1
def pushErrorHistory(e: number):
    global errHistIdx, errHist0, errHist1, errHist2, errHist3, errHist4
    slot = errHistIdx % ERROR_HISTORY_LEN
    errHistIdx += 1
    if slot == 0:
        errHist0 = e
    elif slot == 1:
        errHist1 = e
    elif slot == 2:
        errHist2 = e
    elif slot == 3:
        errHist3 = e
    else:
        errHist4 = e
def predictedSearchDir():
    sum2 = errHist0 + errHist1 + errHist2 + errHist3 + errHist4
    if sum2 < -20:
        return -1
    if sum2 > 20:
        return 1
    return lastSeenDir
def resetPid():
    global lastError, smoothedError, lastDerivative, integral, straightCount, errHist0, errHist1, errHist2, errHist3, errHist4, errHistIdx
    lastError = 0
    smoothedError = 0
    lastDerivative = 0
    integral = 0
    straightCount = 0
    errHist0 = 0
    errHist1 = 0
    errHist2 = 0
    errHist3 = 0
    errHist4 = 0
    errHistIdx = 0
def setConfidence(delta: number):
    global confidence
    confidence = clamp(confidence + delta, CONFIDENCE_MIN, CONFIDENCE_MAX)
def enterState(next2: DriveState):
    global integral, state
    if next2 != DriveState.FollowLine:
        integral = 0
    state = next2
def computeRawLineError(left: number, right: number):
    if left == 1 and right == 0:
        return -100
    if left == 0 and right == 1:
        return 100
    if left == 1 and right == 1:
        # Both on black: gently decay toward centre using last offset
        return smoothedError * 0.3
    return smoothedError
def getAdaptiveGains(absError: number, absDeriv: number):
    turnBlend = clamp(absError + absDeriv * 25, 0, 100)
    kp = KP_STRAIGHT + Math.idiv((KP_TURN - KP_STRAIGHT) * turnBlend, 100)
    kd = KD_STRAIGHT + Math.idiv((KD_TURN - KD_STRAIGHT) * turnBlend, 100)
    return [kp, kd]
def approachSpeedPercent(distance: number):
    if distance <= 0 or distance >= OBSTACLE_APPROACH_CM:
        return 100
    span = OBSTACLE_APPROACH_CM - OBSTACLE_ON_CM
    if span <= 0:
        return 100
    pct = Math.idiv((distance - OBSTACLE_ON_CM) * 50, span) + 50
    return clamp(pct, 45, 100)
def getFollowBaseSpeed(distance2: number):
    base = NORMAL_BASE_SPEED
    if confidence >= 85 and straightCount >= STRAIGHT_BOOST_LOOPS:
        base += FAST_BOOST
    elif confidence >= 65 and straightCount >= Math.idiv(STRAIGHT_BOOST_LOOPS, 2):
        base += 6
    if confidence <= 55:
        base -= 6
    if confidence <= 35:
        base -= 12
    base = Math.idiv(base * approachSpeedPercent(distance2), 100)
    return clamp(base, MIN_SPEED, 88)
def speedForCorrection(correction: number, base2: number):
    f = abs(correction)
    if f > 50:
        return MIN_SPEED - 4
    if f > 35:
        return MIN_SPEED
    if f > 18:
        return base2 - 10
    return base2
# ---------------- SONAR ----------------
def tryDetectObstacle():
    global obstacleHitStreak, obstacleLatched, obstacleClearStreak, obstacleCount
    distance3 = readFilteredDistanceCm()
    if distance3 > 0 and distance3 < OBSTACLE_ON_CM:
        obstacleHitStreak += 1
    else:
        obstacleHitStreak = 0
    if obstacleHitStreak < OBSTACLE_HIT_COUNT:
        return False
    obstacleLatched = True
    obstacleClearStreak = 0
    obstacleCount += 1
    stopAll()
    enterState(DriveState.ObstacleStop)
    resetPid()
    basic.show_icon(IconNames.NO)
    basic.pause(LOOP_MS)
    setConfidence(-6)
    return True
def tryClearObstacle():
    global obstacleClearStreak, obstacleLatched, obstacleHitStreak, gapRecoverStartMs, lostCount, arcDir, lastSeenDir
    stopAll()
    distance4 = readFilteredDistanceCm()
    if distance4 >= OBSTACLE_OFF_CM:
        obstacleClearStreak += 1
    else:
        obstacleClearStreak = 0
    if obstacleClearStreak < OBSTACLE_CLEAR_COUNT:
        basic.show_icon(IconNames.NO)
        basic.pause(80)
        return True
    obstacleLatched = False
    obstacleHitStreak = 0
    obstacleClearStreak = 0
    music.play_tone(988, music.beat(BeatFraction.EIGHTH))
    basic.show_icon(IconNames.HAPPY)
    gapRecoverStartMs = input.running_time()
    lostCount = 0
    arcDir = predictedSearchDir()
    lastSeenDir = arcDir
    resetPid()
    enterState(DriveState.GapRecover)
    setConfidence(3)
    basic.pause(100)
    return True
# ---------------- STATE HANDLERS ----------------
def doFollowLine():
    global lineLosses, lostCount, arcDir, lastSeenDir, straightCount, smoothedError, lastDerivative, lastError, integral, INTEGRAL_CLAMP
    updateStableSensors()
    left2 = stableLeft
    right2 = stableRight
    distance5 = readFilteredDistanceCm()
    if left2 == 0 and right2 == 0:
        lineLosses += 1
        lostCount = 1
        arcDir = predictedSearchDir()
        lastSeenDir = arcDir
        setConfidence(-5)
        enterState(DriveState.LineLost)
        basic.pause(LOOP_MS)
        return
    lostCount = 0
    setConfidence(1)
    rawError = computeRawLineError(left2, right2)
    if rawError < 0:
        lastSeenDir = -1
        straightCount = 0
    elif rawError > 0:
        lastSeenDir = 1
        straightCount = 0
    else:
        straightCount += 1
    smoothedError = ERROR_SMOOTH * rawError + (1 - ERROR_SMOOTH) * smoothedError
    pushErrorHistory(smoothedError)
    rawDerivative = smoothedError - lastError
    derivative = rawDerivative * DERIV_NEW_WEIGHT + lastDerivative * (1 - DERIV_NEW_WEIGHT)
    lastDerivative = derivative
    lastError = smoothedError
    if abs(smoothedError) < 8:
        integral = 0
    else:
        integral = clamp(integral + smoothedError / 25,
            -INTEGRAL_CLAMP,
            INTEGRAL_CLAMP)
    gains = getAdaptiveGains(abs(smoothedError), abs(derivative))
    kp2 = gains[0]
    kd2 = gains[1]
    correction2 = kp2 * smoothedError / 100 + kd2 * derivative + KI * integral
    base3 = getFollowBaseSpeed(distance5)
    base3 = speedForCorrection(correction2, base3)
    targetLeft2 = clamp(base3 + correction2, -100, 100)
    targetRight2 = clamp(base3 - correction2, -100, 100)
    if abs(correction2) > 40:
        setConfidence(-1)
    sharpTurn2 = abs(smoothedError) > 55 or abs(derivative) > 35
    driveSmooth(targetLeft2, targetRight2, sharpTurn2)
    basic.pause(LOOP_MS)
def doGapRecover():
    global lostCount, searchStartMs, lastArcSwitchMs, arcDir, lastSeenDir
    if lineSeen():
        lostCount = 0
        enterState(DriveState.FollowLine)
        basic.pause(LOOP_MS)
        return
    if input.running_time() - gapRecoverStartMs >= GAP_RECOVER_MS:
        searchStartMs = input.running_time()
        lastArcSwitchMs = searchStartMs
        arcDir = predictedSearchDir()
        lastSeenDir = arcDir
        enterState(DriveState.SearchPivot)
        basic.pause(LOOP_MS)
        return
    driveSmooth(GAP_SPEED, GAP_SPEED, False)
    basic.show_icon(IconNames.HAPPY)
    basic.pause(LOOP_MS)
def doLineLost():
    global lostCount, searchStartMs, lastArcSwitchMs, arcDir, lastSeenDir
    if lineSeen():
        lostCount = 0
        enterState(DriveState.FollowLine)
        basic.pause(LOOP_MS)
        return
    lostCount += 1
    setConfidence(-1)
    if lostCount <= LOST_LIMIT:
        coast = NORMAL_BASE_SPEED - 15
        if confidence < 45:
            coast = NORMAL_BASE_SPEED - 20
        coast = clamp(coast, 20, 70)
        # Bias coast toward last predicted line side
        bias = Math.idiv(coast, 8) * lastSeenDir
        driveSmooth(coast + bias, coast - bias, False)
        basic.show_icon(IconNames.SQUARE)
        basic.pause(LOOP_MS)
        return
    searchStartMs = input.running_time()
    lastArcSwitchMs = searchStartMs
    arcDir = predictedSearchDir()
    lastSeenDir = arcDir
    enterState(DriveState.SearchPivot)
    basic.pause(LOOP_MS)
def doSearchPivot():
    global lostCount, arcDir, lastArcSwitchMs, SEARCH_SPEED
    if lineSeen():
        lostCount = 0
        enterState(DriveState.FollowLine)
        basic.pause(LOOP_MS)
        return
    now = input.running_time()
    if now - searchStartMs >= SEARCH_TIMEOUT_MS:
        if now - lastArcSwitchMs >= ARC_SWITCH_MS:
            arcDir = arcDir * -1
            lastArcSwitchMs = now
        arcSpeed = SEARCH_SPEED
        if confidence < 35:
            arcSpeed = 14
        driveSmooth(arcSpeed * arcDir, Math.idiv(arcSpeed, 2) * arcDir, True)
        basic.show_icon(IconNames.ASLEEP)
    elif arcDir < 0:
        driveSmooth(-SEARCH_SPEED, SEARCH_SPEED, True)
        basic.show_icon(IconNames.CONFUSED)
    else:
        driveSmooth(SEARCH_SPEED, -SEARCH_SPEED, True)
        basic.show_icon(IconNames.CONFUSED)
    basic.pause(LOOP_MS)
# ---------------- INPUT ----------------

def on_button_pressed_b():
    global running
    running = False
    enterState(DriveState.Stopped)
    stopAll()
    basic.show_icon(IconNames.SKULL)
input.on_button_pressed(Button.B, on_button_pressed_b)

def on_button_pressed_ab():
    global running, obstacleLatched, obstacleHitStreak, obstacleClearStreak, lostCount
    running = True
    obstacleLatched = False
    obstacleHitStreak = 0
    obstacleClearStreak = 0
    lostCount = 0
    resetPid()
    enterState(DriveState.FollowLine)
    basic.show_icon(IconNames.YES)
input.on_button_pressed(Button.AB, on_button_pressed_ab)

# ---------------- STARTUP ----------------
basic.show_string("READY")
basic.pause(300)
i = 3
while i > 0:
    basic.show_number(i)
    basic.pause(600)
    i -= 1
basic.show_icon(IconNames.HEART)
basic.pause(300)
primeSensors()
enterState(DriveState.FollowLine)
# ---------------- MAIN LOOP ----------------

def on_forever():
    global running, obstacleLatched
    if not running:
        stopAll()
        basic.pause(50)
        return
    if state == DriveState.ObstacleStop:
        if tryClearObstacle():
            return
    elif not obstacleLatched:
        if tryDetectObstacle():
            return
    if state == DriveState.FollowLine:
        doFollowLine()
    elif state == DriveState.GapRecover:
        doGapRecover()
    elif state == DriveState.LineLost:
        doLineLost()
    elif state == DriveState.SearchPivot:
        doSearchPivot()
    else:
        basic.pause(LOOP_MS)
basic.forever(on_forever)
