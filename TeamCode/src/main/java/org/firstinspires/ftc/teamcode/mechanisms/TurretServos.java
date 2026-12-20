package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.OpModes.tuningconfig.TargetDerivatives;

import dev.nextftc.control.feedback.PIDController;
import dev.nextftc.control.feedforward.SimpleFeedforward;
import dev.nextftc.hardware.actuators.NextCRServo;
import dev.nextftc.robot.Mechanism;

/**
 * Turret driven by two CR servos (servo2 mirrors servo1). Angle (degrees) is fed in with
 * setCurrentPos() from the encoder on the intakeMotor port.
 *
 * Closed loop, every periodic():
 *   power = PID(target - angle)                      position feedback
 *         + feedforward(targetVel, targetAccel)      kS / kV / kA
 *         + kPV * (targetVel - measuredVel)          velocity feedback  (the "kPV" term)
 *
 * targetVel comes from one of two places:
 *   - aimAtGoal(): computed analytically from the robot's field velocity + angular velocity, so the
 *     turret knows exactly how fast it must turn to stay on the goal (no filtered differencing).
 *   - otherwise (setTargetPos only, e.g. autos / tuner): differenced from the target by
 *     TargetDerivatives, like before.
 *
 * aimAtGoal() also aims at where the robot will be leadSeconds from now, which hides pose/servo latency.
 *
 * Gains are public static so they can be edited live in FTC Dashboard; the PID/feedforward objects
 * are rebuilt when a gain changes.
 */
@Config
public class TurretServos implements Mechanism {

    public static double kP = 0.015;
    public static double kI = 0.0;
    public static double kD = 0.001;   // overlaps with kPV; lower toward 0 as you raise kPV
    public static double kS = 0.02;
    public static double kV = 0.001;
    public static double kA = 0.0;

    // Velocity feedback: power per (deg/s) of (targetVel - measuredVel).
    public static double kPV = 0.0006;
    // Smoothing of the measured turret velocity. 1 = none (noisy), smaller = smoother but delayed.
    public static double velFilterAlpha = 0.5;
    // Extra power in the direction of the error to break through servo deadband. 0 = off.
    public static double stictionPower = 0.05;
    public static double stictionDeadband = 2.0;   // degrees; no stiction boost inside this error

    // Aim at where the robot will be this many seconds from now (seconds). 0 = off.
    public static double leadSeconds = 0.11;
    // Smoothing of the robot velocity estimated from pose. 1 = none, smaller = smoother.
    public static double robotVelAlpha = 0.5;

    public static double maxPower = 1.0;
    // Flip to -1 if positive power moves the turret toward a LOWER encoder angle.
    public static double outputSign = -1.0;
    // Soft limits in degrees (encoder frame). SET THESE TO YOUR REAL RANGE.
    public static double minAngle = -180.0;
    public static double maxAngle = 180.0;

    public static Pose botPose;

    // ---- Auto-aim ----
    // Robot y >= splitY aims at the upper goal point, otherwise at the lower one (field inches).
    public static double splitY = 72.0;
    public static double upperGoalX = 62.0;
    public static double upperGoalY = 80.0;
    public static double lowerGoalX = 55.0;
    public static double lowerGoalY = 59.0;
    // +1 if a positive turret angle turns counter-clockwise (same direction as Pedro heading).
    // -1 if positive turret angle turns clockwise (this robot: clockwise increases the angle).
    public static double angleSign = -1.0;
    // Turret encoder angle (deg) when the turret points straight out the front of the robot.
    // 0 if you zero the encoder with the turret facing forward.
    public static double turretZeroOffset = 0.0;

    // Turret pivot position relative to the robot's tracked pose point, in inches.
    // +forward = toward the front of the robot, +left = toward the robot's left.
    public static double turretForwardOffset = 2.0;
    public static double turretLeftOffset = 0.0;

    public double Pos1;
    public double targPos;
    public double currentPos;

    private boolean closedLoop = false;
    private double error = 0;
    private double output = 0;
    private double aimGoalX = 0;
    private double aimGoalY = 0;
    private double aimFieldAngleDeg = 0;

    // external (analytic) target velocity, deg/s
    private double extVelDeg = 0;
    private boolean useExtVel = false;
    private double usedTargetVel = 0;

    // measured turret velocity, deg/s
    private double measVel = 0;
    private double lastVelPos = 0;
    private long lastVelNanos = 0;
    private boolean velInit = false;
    private static final double MAX_PLAUSIBLE_TURRET_VEL = 3000.0;   // deg/s; ignore encoder jumps

    // robot velocity estimated from pose (field frame): in/s, in/s, rad/s
    private double robotVx = 0, robotVy = 0, robotOmega = 0;
    private double lastRobotX = 0, lastRobotY = 0, lastRobotHeading = 0;
    private long lastRobotNanos = 0;
    private boolean robotInit = false;
    private static final double MAX_PLAUSIBLE_ROBOT_VEL = 150.0;     // in/s; larger = pose was reset
    private static final double MAX_PLAUSIBLE_ROBOT_OMEGA = 30.0;    // rad/s

    private final TargetDerivatives targetDeriv = new TargetDerivatives();
    private PIDController turretPID = new PIDController(kP, kI, kD);
    private SimpleFeedforward turretFeedforward = new SimpleFeedforward(kS, kV, kA);
    private double usedKP = kP, usedKI = kI, usedKD = kD, usedKS = kS, usedKV = kV, usedKA = kA;

    NextCRServo turretServo1 = new NextCRServo("turretServo1");
    NextCRServo turretServo2 = new NextCRServo("turretServo2");

    public TurretServos() {}

    // ---------- manual ----------
    public Command run() {
        return instant(() -> turretServo1.setPower(1)).requiring(turretServo1);
    }
    public Command stop() {
        return instant(() -> turretServo1.setPower(0)).requiring(turretServo1);
    }
    public Command runOpposite() {
        return instant(() -> turretServo1.setPower(-1)).requiring(turretServo1);
    }
    /** Open-loop power; turns closed-loop off. */
    public void setManualPower(double power) {
        closedLoop = false;
        turretServo1.setPower(power);
    }

    // ---------- closed loop ----------
    /** Sets the target angle. Target velocity then comes from differencing, until setTargetVelocity() is called. */
    public void setTargetPos(double target) {
        targPos = target;
        useExtVel = false;
    }
    /** Target velocity in deg/s (use after setTargetPos in the same loop). */
    public void setTargetVelocity(double degPerSec) {
        extVelDeg = degPerSec;
        useExtVel = true;
    }
    public void setCurrentPos(double POS) { currentPos = POS; }
    public void setBotPose(Pose robotposition) { botPose = robotposition; }

    public void setClosedLoop(boolean enabled) {
        if (enabled && !closedLoop) {
            turretPID = new PIDController(kP, kI, kD);   // fresh PID state
            targetDeriv.reset();
        }
        closedLoop = enabled;
    }

    public double getError() { return error; }
    public double getOutput() { return output; }
    public double getMeasuredVelocity() { return measVel; }
    public double getTargetVelocity() { return usedTargetVel; }
    public double getRobotVx() { return robotVx; }
    public double getRobotVy() { return robotVy; }
    public double getRobotOmega() { return robotOmega; }

    // ---------- robot motion tracking ----------
    /**
     * Call EVERY loop with the robot's current pose (even when not aiming), so the robot velocity
     * estimate is always fresh. Also stores the pose for aimAtGoal().
     */
    public void trackRobot(Pose pose) {
        botPose = pose;
        long now = System.nanoTime();

        if (!robotInit) {
            lastRobotX = pose.x();
            lastRobotY = pose.y();
            lastRobotHeading = pose.heading();
            lastRobotNanos = now;
            robotVx = robotVy = robotOmega = 0;
            robotInit = true;
            return;
        }

        double dt = (now - lastRobotNanos) * 1e-9;
        if (dt < 1e-3) return;   // too close together; keep accumulating

        if (dt > 0.25) {         // long gap: don't trust a difference across it
            robotVx = robotVy = robotOmega = 0;
        } else {
            double rawVx = (pose.x() - lastRobotX) / dt;
            double rawVy = (pose.y() - lastRobotY) / dt;
            double rawOmega = normalizeRad(pose.heading() - lastRobotHeading) / dt;

            if (Math.hypot(rawVx, rawVy) > MAX_PLAUSIBLE_ROBOT_VEL
                    || Math.abs(rawOmega) > MAX_PLAUSIBLE_ROBOT_OMEGA) {
                // pose was teleported (setPose); ignore this sample
                robotVx = robotVy = robotOmega = 0;
            } else {
                robotVx += robotVelAlpha * (rawVx - robotVx);
                robotVy += robotVelAlpha * (rawVy - robotVy);
                robotOmega += robotVelAlpha * (rawOmega - robotOmega);
            }
        }

        lastRobotX = pose.x();
        lastRobotY = pose.y();
        lastRobotHeading = pose.heading();
        lastRobotNanos = now;
    }

    // ---------- auto-aim ----------
    private static double normalize180(double deg) {
        deg = deg % 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }

    private static double normalizeRad(double rad) {
        while (rad > Math.PI) rad -= 2.0 * Math.PI;
        while (rad <= -Math.PI) rad += 2.0 * Math.PI;
        return rad;
    }

    /** Picks the equivalent angle (deg + 360k) that is inside the limits and closest to reference. */
    private static double wrapIntoRange(double desired, double reference) {
        double best = Double.NaN;
        double bestDist = Double.MAX_VALUE;
        for (int k = -3; k <= 3; k++) {
            double c = desired + 360.0 * k;
            if (c < minAngle || c > maxAngle) continue;
            double d = Math.abs(c - reference);
            if (d < bestDist) {
                best = c;
                bestDist = d;
            }
        }
        if (Double.isNaN(best)) {   // no equivalent angle fits: use the nearest limit
            best = Math.max(minAngle, Math.min(maxAngle, normalize180(desired)));
        }
        return best;
    }

    /**
     * Turret angle (deg, encoder frame) that points at the goal, given the robot's field pose.
     * x and y in field inches, heading in radians (Pedro: counter-clockwise from field +x).
     * y >= splitY aims at (upperGoalX, upperGoalY), otherwise at (lowerGoalX, lowerGoalY).
     */
    public double calculateAimAngle(double x, double y, double heading) {
        // Field position of the turret pivot, not of the robot's tracked point.
        double turretX = x + turretForwardOffset * Math.cos(heading) - turretLeftOffset * Math.sin(heading);
        double turretY = y + turretForwardOffset * Math.sin(heading) + turretLeftOffset * Math.cos(heading);

        boolean upper = turretY >= splitY;
        aimGoalX = upper ? upperGoalX : lowerGoalX;
        aimGoalY = upper ? upperGoalY : lowerGoalY;

        double fieldAngle = Math.atan2(aimGoalY - turretY, aimGoalX - turretX);
        aimFieldAngleDeg = Math.toDegrees(fieldAngle);

        // angle of the goal relative to the front of the robot (CCW positive)
        double relative = normalize180(Math.toDegrees(fieldAngle - heading));

        double desired = angleSign * relative + turretZeroOffset;
        return wrapIntoRange(desired, currentPos);
    }

    /** Same, using the pose last given to setBotPose()/trackRobot(). Returns the current target if there is none. */
    public double calculateAimAngle() {
        if (botPose == null) return targPos;
        return calculateAimAngle(botPose.x(), botPose.y(), botPose.heading());
    }

    /**
     * Turret rate (deg/s) needed to keep pointing at the goal while the robot moves.
     * Field-frame robot velocity (in/s) and angular velocity omega (rad/s).
     * Uses the goal chosen by the most recent calculateAimAngle() call.
     */
    public double calculateAimVelocity(double x, double y, double heading,
                                       double vx, double vy, double omega) {
        // Pivot offset from the tracked point, in the field frame
        double ox = turretForwardOffset * Math.cos(heading) - turretLeftOffset * Math.sin(heading);
        double oy = turretForwardOffset * Math.sin(heading) + turretLeftOffset * Math.cos(heading);

        double turretX = x + ox;
        double turretY = y + oy;
        // Pivot velocity = robot velocity + omega x offset
        double tvx = vx - omega * oy;
        double tvy = vy + omega * ox;

        double rx = aimGoalX - turretX;
        double ry = aimGoalY - turretY;
        double r2 = rx * rx + ry * ry;
        if (r2 < 1e-6) return 0;

        double bearingRate = (ry * tvx - rx * tvy) / r2;   // rad/s, field-frame bearing to goal
        return Math.toDegrees(angleSign * (bearingRate - omega));
    }

    /**
     * Call every loop while aiming (after trackRobot): points the turret at the goal, using lead
     * compensation and an analytic velocity feedforward, and turns closed loop on.
     */
    public void aimAtGoal() {
        if (botPose == null) return;

        double px = botPose.x() + robotVx * leadSeconds;
        double py = botPose.y() + robotVy * leadSeconds;
        double ph = botPose.heading() + robotOmega * leadSeconds;

        double angle = calculateAimAngle(px, py, ph);   // also selects the goal
        double ff = calculateAimVelocity(px, py, ph, robotVx, robotVy, robotOmega);

        setTargetPos(angle);        // clears the external velocity flag...
        setTargetVelocity(ff);      // ...so set it after
        setClosedLoop(true);
    }

    public double getAimGoalX() { return aimGoalX; }
    public double getAimGoalY() { return aimGoalY; }
    public double getAimFieldAngle() { return aimFieldAngleDeg; }

    // ---------- measured turret velocity ----------
    private void updateMeasuredVelocity() {
        long now = System.nanoTime();
        if (!velInit) {
            lastVelPos = currentPos;
            lastVelNanos = now;
            measVel = 0;
            velInit = true;
            return;
        }
        double dt = (now - lastVelNanos) * 1e-9;
        if (dt < 1e-3) return;   // keep accumulating

        double raw = (currentPos - lastVelPos) / dt;
        if (Math.abs(raw) < MAX_PLAUSIBLE_TURRET_VEL) {
            measVel += velFilterAlpha * (raw - measVel);
        } else {
            measVel = 0;         // encoder was re-zeroed / jumped
        }
        lastVelPos = currentPos;
        lastVelNanos = now;
    }

    @Override
    public void periodic() {
        Pos1 = currentPos;
        updateMeasuredVelocity();
        targetDeriv.update(targPos);

        if (closedLoop) {
            if (kP != usedKP || kI != usedKI || kD != usedKD) {
                turretPID = new PIDController(kP, kI, kD);
                usedKP = kP; usedKI = kI; usedKD = kD;
            }
            if (kS != usedKS || kV != usedKV || kA != usedKA) {
                turretFeedforward = new SimpleFeedforward(kS, kV, kA);
                usedKS = kS; usedKV = kV; usedKA = kA;
            }

            double target = Math.max(minAngle, Math.min(maxAngle, targPos));
            error = target - currentPos;

            double targetVel = useExtVel ? extVelDeg : targetDeriv.getVelocity();
            double targetAccel = useExtVel ? 0.0 : targetDeriv.getAcceleration();
            usedTargetVel = targetVel;

            double u = turretPID.calculate(error)
                    + turretFeedforward.calculate(targetVel, targetAccel)
                    + kPV * (targetVel - measVel);

            if (stictionPower != 0.0 && Math.abs(error) > stictionDeadband) {
                u += Math.abs(stictionPower) * Math.signum(error);
            }

            if (currentPos >= maxAngle && u > 0) u = 0;   // never push past a limit
            if (currentPos <= minAngle && u < 0) u = 0;

            u = Math.max(-Math.abs(maxPower), Math.min(Math.abs(maxPower), u));
            output = u;
            turretServo1.setPower(outputSign * u);
        } else {
            error = 0;
            output = 0;
            usedTargetVel = 0;
        }

        turretServo2.setPower(turretServo1.getPower());
    }
}