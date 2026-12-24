#include "Axis.h"
#include <stdio.h>

// Diagnostic hook storage (null = disabled). See setDiagnosticCallback().
Axis::DiagnosticCallback Axis::_diagCallback = nullptr;

void Axis::setDiagnosticCallback(DiagnosticCallback callback) {
    _diagCallback = callback;
}

// ============================================
//           AXIS HANDLER CLASS
// ============================================
Axis::Axis(const char* nameIn, uint16_t startPosIn)
    : name(nameIn),
      startTime(millis()),                    // stamp the moment of creation
      duration(0),
      startPos(startPosIn),
      endPos(startPosIn),
      gradMode(false),
      lastShortTime(0),
      lastShortPos(startPosIn),
      meanLiveInterval(SHORT_MOVE_INTERVAL),
      liveCovergeSteps(1),
      liveMode(false),
      coeffA(0),
      coeffB(0),
      coeffC(0),
      coeffD((int64_t)startPosIn << 16),   // ready for instant hold
      bufferSet(false)
{}

// Returns the current axis position
uint16_t Axis::getPosition()
{
    // Check whether time is outside of movement bounds
    // zero duration means the axis is stopped
    // if out, auto-set new movement parameters via setTimeout() function
    if (millis() - startTime > duration && duration != 0 ) { setTimeout(); }

    // Get and return the current position
    uint16_t position = getPositionFromCurve(millis() - startTime);
    return position;
}

// Returns the current axis velocity
int32_t Axis::getVelocity(int perInterval)
{
    // Check whether time is outside of movement bounds
    // zero duration means the axis is stopped
    // if out, auto-set new movement parameters via setTimeout() function
    if (millis() - startTime > duration && duration != 0 ) { setTimeout(); }

    // Get and return the current position
    int32_t velocity = getVelocityFromCurve(millis() - startTime, perInterval);
    return velocity;
}

// Returns the time of the last received command
unsigned long Axis::getLast() {
    return startTime;
}

// Loads the axis buffer
void Axis::prepAxis(uint16_t targetPos,
                  InputType inputType,
                  uint32_t extendedParam,
                  MoveStyle style,
                  int32_t gradient)
{

    // Set buffer parameters
    bufferTargetPos = targetPos;
    bufferInputType = inputType;
    bufferExtendedParam = extendedParam;
    bufferMoveStyle = style;
    bufferGradient = gradient;
    bufferSet = true;

}

// Process the buffer parameters into current movement parameters and execute
bool Axis::setAxis()
{
    // Skip this function and return a negative if the buffer isn't set
    if (!bufferSet) { return false; }

    // Starting position for any new movement is always the current position
    uint16_t startPosIn = getPosition();
    uint32_t durationIn;    // This will be used to calculate the duration of the movement

    // Any new movement will be a SHORT command, or an extended command: SPEED or INTERVAL
    bool usePoint;
    switch (bufferInputType) {
        case InputType::SHORT:
            // Run the short command handler function
            usePoint = shortCmd(durationIn);
            if (!usePoint) return true;  // Live mode doesn't directly execute some commands
            break;
        case InputType::SPEED:
            liveMode = false;  // Extended command cancels live mode
            // Work out absolute distance to travel then work out time interval from speed
            durationIn = (startPosIn >= bufferTargetPos) ? (startPosIn - bufferTargetPos) : (bufferTargetPos - startPosIn);
            durationIn *= 100;  // Conversion from strange TCode "S" unit
            durationIn /= bufferExtendedParam;
            break;
        case InputType::INTERVAL:
            liveMode = false;  // Extended command cancels live mode
            // Time interval is time interval - simple
            durationIn = bufferExtendedParam;
            break;
    }

    gradMode = false;  // most movements do not use end gradient mode
    switch (bufferMoveStyle) {
        // Load movement into current parameters using setMotion() function
        case MoveStyle::RAMPED:     setMotion(durationIn, startPosIn, bufferTargetPos, false, false); break;
        case MoveStyle::EASE_IN:    setMotion(durationIn, startPosIn, bufferTargetPos, true, false); break;
        case MoveStyle::EASE_OUT:   setMotion(durationIn, startPosIn, bufferTargetPos, false, true); break;
        case MoveStyle::EASE_BOTH:  setMotion(durationIn, startPosIn, bufferTargetPos, true, true); break;
        // For gradient mode load movement into current parameters using setCubic() function
        case MoveStyle::GRADIENT:
            gradMode = true;
            {
                // Capture previous-move state BEFORE getVelocity() runs, because
                // getVelocity() may auto-fire setTimeout() and mutate startTime/duration.
                unsigned long diagPrevElapsed = millis() - startTime;
                uint32_t diagPrevDuration = duration;
                bool diagPrevRunning = (diagPrevDuration != 0 && diagPrevElapsed < diagPrevDuration);
                int32_t diagStartGrad = getVelocity();

                // Safety clamp: the inherited start gradient becomes the cubic's
                // starting tangent. If the axis was mid-sprint (e.g. a bare/short
                // command interrupted a few ms later by a long gradient move), that
                // tangent can be thousands of times the average velocity, which
                // makes the Hermite curve misbehave: a huge positive tangent rockets
                // far past the target (overshoot), and on long-duration moves the
                // tangent still dominates the curve so it sags far below the linear
                // path (undershoot).
                //
                // Cap the inherited start gradient so the curve's starting tangent
                // never exceeds 2x the average velocity (2 * delta / duration).
                // The 2x headroom preserves genuine gradient smoothness for short /
                // fast moves, while:
                //   - legitimate ramp sequences (e.g. L03333I500 -> L06666I500)
                //     naturally sit at exactly the average velocity and pass through
                //     unchanged;
                //   - long moves (e.g. a 375s hold) collapse to a clean, correct
                //     linear move to the target instead of sagging.
                int32_t diagDelta = (int32_t)bufferTargetPos - (int32_t)startPosIn;
                int32_t diagAbsDelta = (diagDelta < 0) ? -diagDelta : diagDelta;
                // maxStartGrad in gradient units = 2 * average velocity
                //   = 2 * (absDelta / durationIn) * 100   (the *100 is the TCode
                //     gradient unit conversion used by setCubic: m0 = grad*duration/100)
                int32_t maxStartGrad = (durationIn > 0) ? (diagAbsDelta * 200) / (int32_t)durationIn : 0;
                if (diagStartGrad > maxStartGrad)  diagStartGrad = maxStartGrad;
                if (diagStartGrad < -maxStartGrad) diagStartGrad = -maxStartGrad;

                setCubic(durationIn, startPosIn, bufferTargetPos, diagStartGrad, bufferGradient);
                if (_diagCallback) {
                    char diag[192];
                    // m0 is the cubic's starting tangent in position units:
                    // if m0 is huge relative to the position delta, the curve will
                    // rocket past the target (overshoot) before settling.
                    int64_t diagM0 = ((int64_t)diagStartGrad * (int64_t)durationIn) / 100;
                    snprintf(diag, sizeof(diag),
                        "GRAD %s tgt=%u dur=%lu grad=%ld sGrad=%ld prev[el=%lu du=%lu run=%d] live=%d m0=%lld delta=%d",
                        name ? name : "?", (unsigned)bufferTargetPos, (unsigned long)durationIn,
                        (long)bufferGradient, (long)diagStartGrad,
                        diagPrevElapsed, (unsigned long)diagPrevDuration, diagPrevRunning ? 1 : 0,
                        liveMode ? 1 : 0, (long long)diagM0, diagDelta);
                    _diagCallback(diag);
                }
            }
            break;
    }

    // The buffer has now been transfered to current parameters, so set the buffer as empty
    bufferSet = false;

    // The start point for the new axis movement is the current time
    startTime = millis();

    return true; // Flag to return that the axis movement has been updated
}

void Axis::setPos(uint16_t pos) {
    if (pos > 10000) pos = 10000;
    setMotion(0,pos,pos);
}

void Axis::stop() {
    uint16_t pos = getPosition();
    setMotion(0,pos,pos);
}

// Handler function for short commands
bool Axis::shortCmd(uint32_t& durationIn) {
    // Flag whether to use this live point or hold pending extrapolation
    bool usePoint = true;

    unsigned long lastInterval = millis() - lastShortTime;
    if (lastInterval < MIN_SHORT_INTERVAL) {
        // If the time since the last received short command is below the threshold, ignore command
        return false;
    } else if (lastInterval < LIVE_TRIGGER) {
        // If short commands are being received faster than the trigger threshold, use live mode.
        liveMode = true;   // This triggers live mode

        // The rolling mean average time interval between live commands is calculated here
        meanLiveInterval = meanLiveInterval*(MEAN_INTERVAL_STEPS-1) + lastInterval;
        meanLiveInterval /= MEAN_INTERVAL_STEPS;

        // Live commands use a linear ramped movement
        bufferMoveStyle = MoveStyle::RAMPED;

        // Extrapolated interval for this movement will be 1.25x the average time interval.
        // This means that the setTimeout() is called much less than 50% of the time
        durationIn = meanLiveInterval + meanLiveInterval/4;  
        
        // Run a gradual convergence if recovering from a signal gap
        // Also needs an acceleration limit imposed?
        if (liveCovergeSteps > 1) {
            // Project a point several time steps ahead of the new curve based on new data points
            int32_t projTargetPos = map(liveCovergeSteps*durationIn,0,durationIn,lastShortPos,bufferTargetPos);
            // Move to a point on this line that's 1 time step ahead
            projTargetPos = map(durationIn,0,liveCovergeSteps*durationIn,lastShortPos,projTargetPos);
            // Clamp and make this the movement target
            if (projTargetPos > 10000) { projTargetPos = 10000; }
            if (projTargetPos < 0) { projTargetPos = 0; }
            bufferTargetPos = (uint16_t)projTargetPos;
            // Move the coutner down toward 1 each received command
            liveCovergeSteps--;
        }

    // If we are still in live mode but a single command has come in after a delay
    } else if (liveMode) {
        liveCovergeSteps = LIVE_CONVERGE_STEPS;  // Reset the convergence counter
        usePoint = false;  // Do not use this data point to change motion
    } else {
        // Isolated command, so this is a simple move
        durationIn = SHORT_MOVE_INTERVAL;       
        bufferMoveStyle = MoveStyle::RAMPED;
    }

    if (_diagCallback) {
        char diag[192];
        snprintf(diag, sizeof(diag),
            "SHORT %s tgt=%u dur=%lu lastInt=%lu meanLive=%lu live=%d use=%d conv=%u",
            name ? name : "?", (unsigned)bufferTargetPos, (unsigned long)durationIn,
            lastInterval, (unsigned long)meanLiveInterval,
            liveMode ? 1 : 0, usePoint ? 1 : 0, (unsigned)liveCovergeSteps);
        _diagCallback(diag);
    }

    // Record the last short command as a data point for future extrapolation
    lastShortTime = millis();
    lastShortPos = bufferTargetPos; 

    return usePoint;   
}


// Pre-compute the cubic Hermite spline coefficients.
// This is the "setup" phase — done once per movement.
// We use Q16.16 fixed-point throughout so the hot evaluation path stays fast
// and accurate enough for the 0–10000 position range.
void Axis::setCubic(uint32_t durationIn,
                    uint16_t startPosIn,
                    uint16_t endPosIn,
                    int32_t startGradient,
                    int32_t endGradient)
{

    duration = durationIn;
    startPos = startPosIn;
    endPos   = endPosIn;
    gradMode = true;

    // Edge case: zero-duration move is just an instant jump
    if (duration == 0) {
        endPos = startPos;
        coeffA = coeffB = coeffC = 0;
        coeffD = (int64_t)startPos << 16;   // Q16.16 version of startPos
        return;
    }

    // Convert positions to Q16.16
    int64_t p0 = (int64_t)startPos << 16;
    int64_t p1 = (int64_t)endPos   << 16;

    // === GRADIENT SCALING ===
    // Gradient unit: position units per 100 µs
    // We need tangent in position units (not normalised) then convert to Q16.16
    //
    // Formula: m = gradient * (duration / 100) * 65536
    // The division by 100 converts the weird "per-100µs" unit into total delta over the whole move.
    int64_t m0 = ((int64_t)startGradient * (int64_t)duration * 65536LL) / 100LL;
    int64_t m1 = ((int64_t)endGradient   * (int64_t)duration * 65536LL) / 100LL;

    // === CUBIC HERMITE COEFFICIENTS ===
    // Standard cubic Hermite basis (p0, p1, m0, m1) gives the smoothest curve
    // that matches both positions and the desired start/end velocities.
    //
    //   pos(τ) = Aτ³ + Bτ² + Cτ + D
    //
    // where τ goes from 0.0 to 1.0
    coeffA = 2LL * p0 - 2LL * p1 + m0 + m1;
    coeffB = -3LL * p0 + 3LL * p1 - 2LL * m0 - m1;
    coeffC = m0;
    coeffD = p0;
}


// Pre-compute the cubic coefficients for a linear or eased in/out movement
// This is an alternate for the "setup" phase — done once per movement.
// As with setCubic we use Q16.16 fixed-point throughout so the hot evaluation path
// stays fast and accurate enough for the 0–10000 position range.
void Axis::setMotion(uint32_t durationIn,
                     uint16_t startPosIn,
                     uint16_t endPosIn,
                     bool easeIn,
                     bool easeOut)
{
    duration = durationIn;
    startPos = startPosIn;
    endPos   = endPosIn;

    // Edge case: zero-duration move is just an instant jump
    if (duration == 0) {
        endPos = startPos;
        coeffA = coeffB = coeffC = 0;
        coeffD = (int64_t)startPos << 16;
        return;
    }

    // Convert positions to Q16.16
    int64_t p0 = (int64_t)startPos << 16;
    int64_t p1 = (int64_t)endPos   << 16;
    int32_t deltaPos = (int32_t)endPos - (int32_t)startPos;

    if (!easeIn && !easeOut) {
        // === LINEAR ===
        // This is easy - set the coefficients directly
        // pos(τ) = p0 + (p1 - p0) * τ
        // → A=0, B=0, C=(p1-p0), D=p0   (all in Q16.16)
        coeffA = 0;
        coeffB = 0;
        coeffC = p1 - p0;                    // already scaled correctly
        coeffD = p0;

    } else { 

        // 
        int32_t startGrad = 0;
        int32_t endGrad   = 0;

        if (easeIn && !easeOut) {
            // === QUADRATIC EASE-IN (flat at start) ===
            // Velocity starts at 0, peaks at end
            startGrad = 0;
            // Average velocity is still delta/time, peak is twice that for pure quad
            int32_t deltaPos = (int32_t)endPos - (int32_t)startPos;
            if (duration > 0) {
                endGrad = (deltaPos * 200LL) / (int32_t)duration;   // 2× average
            }
        } else if (!easeIn && easeOut) {
            // === QUADRATIC EASE-OUT (flat at end) ===
            // Velocity peaks at start, ends at 0
            int32_t deltaPos = (int32_t)endPos - (int32_t)startPos;
            if (duration > 0) {
                startGrad = (deltaPos * 200LL) / (int32_t)duration; // 2× average
            }
            endGrad = 0;
        } else {
            // === CUBIC BOTH ENDS FLAT ===
            startGrad = 0;
            endGrad   = 0;
        }

        // Hand off to the full cubic calculator (reuses all fixed-point logic)
        setCubic(durationIn, startPosIn, endPosIn, startGrad, endGrad);
    }

    // Unset grad mode if motion has been set this way
    gradMode = false;
}


// Cubic "greedy" settle-to-rest.
// durationIn is treated as a *maximum* allowed settle time (ms).
// The curve will use a shorter duration if doing so lets the peak
// exactly kiss the axis limit (10000 or 0) in the direction of travel.
void Axis::setDecelStop(uint16_t currentPos, int32_t currentVel, uint32_t maxDuration)
{
    if (maxDuration == 0 || currentVel == 0 || currentPos >= 10000 || currentPos <= 0 ) {
        setMotion(0, currentPos, currentPos, false, false);
        return;
    }

    // Decide which limit we’re heading toward
    uint16_t limit = (currentVel > 0) ? 10000 : 0;

    int64_t p0 = (int64_t)currentPos << 16;
    int64_t limit_fp = (int64_t)limit << 16;
    int64_t delta = limit_fp - p0;           // signed distance to the limit we want to kiss

    // m0 that produces a peak exactly at the limit (from the τ=1/3 extremum)
    // peak excursion = m0 * 4/27  →  m0 = delta * 27/4
    int64_t m0_needed = (delta * 27LL) / 4LL;

    // m0 = currentVel * duration * 65536 / 100
    // → duration = m0 * 100 / (currentVel * 65536)
    int64_t absVel = currentVel; 
    int64_t durationNeeded = (m0_needed * 100LL) / (absVel * 65536LL);

    uint32_t actualDuration;
    if (durationNeeded > 0 && durationNeeded < maxDuration) {
        actualDuration = (uint32_t)durationNeeded;
    } else {
        actualDuration = maxDuration;
    }

    setCubic(actualDuration, currentPos, currentPos, currentVel, 0);
}


// Called if the movement goes out of bounds 
void Axis::setTimeout() {
    
    // Set new movement start point at end of old one
    startTime += duration;

    // If currently running under a gradient mode, set a deceleration
    if (gradMode || liveMode) {
        int32_t diagVel = getVelocityFromCurve(duration);
        if (_diagCallback) {
            char diag[160];
            snprintf(diag, sizeof(diag),
                "TIMEOUT-decel %s endPos=%u vel=%ld grad=%d live=%d",
                name ? name : "?", (unsigned)endPos, (long)diagVel, gradMode ? 1 : 0, liveMode ? 1 : 0);
            _diagCallback(diag);
        }
        setDecelStop(endPos, diagVel, DECEL_CYCLE_TIME );
    } else {
        // If we're not doing gradients - simple movement termination
        if (_diagCallback) {
            char diag[160];
            snprintf(diag, sizeof(diag),
                "TIMEOUT-stop %s endPos=%u live=%d",
                name ? name : "?", (unsigned)endPos, liveMode ? 1 : 0);
            _diagCallback(diag);
        }
        liveMode = false;                 // Live mode times out here
        setMotion(0,endPos,endPos);
    }

}

// Returns the interpolated position at the given elapsed time.
// Uses pure integer fixed-point arithmetic for speed on AVR.
uint16_t Axis::getPositionFromCurve(unsigned long elapsedUs)
{
    // If the time is out of bounds, set end case 
    if (elapsedUs >= duration) { return endPos; }
    if (elapsedUs <= 0) { return startPos; }

    // τ in Q16.16
    uint64_t tau  = ((uint64_t)elapsedUs << 16) / duration;

    uint64_t tau2 = (tau * tau) >> 16;           // Q16.16
    uint64_t tau3 = (tau2 * tau) >> 16;          // Q16.16

    // Full polynomial in Q32.32 → shift back to Q16.16
    int64_t pos_fp = (coeffA * (int64_t)tau3 >> 16)
                   + (coeffB * (int64_t)tau2 >> 16)
                   + (coeffC * (int64_t)tau  >> 16)
                   + coeffD;

    int32_t pos = (int32_t)((pos_fp + (1LL << 15)) >> 16);

    if (pos < 0)   return 0;
    if (pos > 10000) return 10000;
    return (uint16_t)pos;
}


// Returns instantaneous velocity at the given elapsed time.
// Output unit matches your gradient input: position units per 100 microseconds.
int32_t Axis::getVelocityFromCurve(unsigned long elapsedUs, int perInterval)
{
    // clamp time to duration range
    if (elapsedUs > duration) { elapsedUs = duration; }
    if (elapsedUs <= 0) { elapsedUs = 0; }

    // Zero-duration means the axis is stopped
    if (duration == 0) { return 0; }

    // Prevent div-by-zero or silly values
    if (perInterval < 1) perInterval = 1;
    if (perInterval > 100000) perInterval = 100000;

    // τ in Q16.16
    uint64_t tau  = ((uint64_t)elapsedUs << 16) / duration;
    uint64_t tau2 = (tau * tau) >> 16;

    // Derivative with respect to τ, still in Q16.16
    int64_t dpdtau_fp = (3LL * coeffA * (int64_t)tau2 >> 16)   // 3Aτ²
                      + (2LL * coeffB * (int64_t)tau  >> 16)   // 2Bτ
                      + coeffC;                                // C

    // === FINAL VELOCITY SCALING ===
    // dpdtau_fp * (perInterval * 1000) / (65536 * duration)
    int64_t numerator   = dpdtau_fp * (int64_t)perInterval;
    int64_t denominator = (int64_t)duration << 16;

    int64_t velocity = numerator / denominator;

    return (int32_t)velocity;
}