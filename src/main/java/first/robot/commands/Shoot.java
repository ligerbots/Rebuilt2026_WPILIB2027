// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.commands;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;

import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;

import first.robot.FieldConstants;
import first.robot.subsystems.shooter.Shooter;
import first.robot.subsystems.shooter.Shooter.ShotType;
import first.robot.subsystems.shooter.ShooterFeeder;
import first.robot.subsystems.shooter.ShotValues;
import first.robot.subsystems.shooter.Turret;
import first.robot.utilities.HubShiftUtil;

/**
* Command that coordinates shooting at the hub target.
* Manages turret aiming, shooter spin-up, and feeder activation.
*/
public class Shoot extends Command {
    // *** Use a fixed, compile-time value only. That allows the compiler to completely remove the code
    private static final boolean PLOT_SHOT_VISUALIZATION = false;

    private static final double TEST_TIME_OF_FLIGHT_SEC = 0.0;

    private static record ShotSelection(Translation2d target, ShotType effectiveShotType) {}
    private enum PassSide {
        LEFT,
        RIGHT
    }

    private final Shooter m_shooter;
    private final Turret m_turret;
    private final ShooterFeeder m_feeder;
    private final Supplier<ChassisVelocities> m_speedsSupplier;
    private final Supplier<Pose2d> m_poseSupplier;

    private final Shooter.ShotType m_shotType;

    private static final double LATENCY_SECONDS_TRANSLATION = 0.05;
    private static final double LATENCY_SECONDS_ROTATION = 0.05;

    // seem to need to scale the TOF numbers down
    private static final double TOF_SCALE = 0.75;

    // private static final double FLYWHEEL_SCALE = 0.98;

    // for fixed shot only
    private final Translation2d m_fixedShotVector;

    // Once we hit speed once, keep feeding even if RPM dips while shooting.
    private boolean m_shooterOnTarget = false;
    private PassSide m_latchedPassSide = null;

    // Tunable values used in the Test command
    private final TunableDouble m_hoodTestAngle = Tunables.addDouble("hood/testAngle", 0.0);
    private final TunableDouble m_flywheelTestRpm = Tunables.addDouble("flywheel/testRPM", 0.0);
    private final TunableDouble m_kickerTestRpm = Tunables.addDouble("kicker/testRPM", 0.0);
    // private final TunableBoolean m_inTrenchZone = Tunables.addBoolean("shoot/inTrenchZone", false);

    // Values for the trench-area lockout code
    // time to use when computing "danger" of velocity
    private static final double TRENCH_SPEED_TIME_SEC = 1.0;
    private static final double TRENCH_X_TOLERANCE = UnitConversions.inchesToMeters(12.0);

    private Shoot(Shooter shooter, Turret turret, ShooterFeeder feeder,
            Supplier<Pose2d> poseSupplier, Supplier<ChassisVelocities> speeds,
            Shooter.ShotType shotType, double shotDistanceInches, Rotation2d turretHeading) {
        m_turret = turret;
        m_shooter = shooter;
        m_feeder = feeder;
        addRequirements(shooter, turret, feeder);
        
        m_poseSupplier = poseSupplier;
        m_speedsSupplier = speeds;

        m_shotType = shotType;

        // fixed shot only
        m_fixedShotVector = new Translation2d(UnitConversions.inchesToMeters(shotDistanceInches), turretHeading);
    }

    public Shoot(Shooter shooter, Turret turret, ShooterFeeder feeder,
            Supplier<Pose2d> poseSupplier, Supplier<ChassisVelocities> speeds, Shooter.ShotType shotType) {
        this(shooter, turret, feeder,
                poseSupplier, speeds, shotType, 0.0, Rotation2d.ZERO);
    }

    public Shoot(Shooter shooter, Turret turret, ShooterFeeder feeder,
                Supplier<Pose2d> poseSupplier, Supplier<ChassisVelocities> speeds, 
                double shotDistanceInches, Rotation2d turretHeading) {
        this(shooter, turret, feeder,
                poseSupplier, speeds, ShotType.FIXED, shotDistanceInches, turretHeading);
    }

    
    // Called when the command is initially scheduled.
    @Override
    public void initialize() {
        m_shooterOnTarget = false;
        m_latchedPassSide = null;
    }
    
    @Override
    public void execute() {
        // Pose is needed for plotting, so fetch it once here
        Pose2d robotPose = m_poseSupplier.get();
        Translation2d robotTranslation = robotPose.getTranslation();

        boolean inTrench = inTrenchZone(robotTranslation);
        Telemetry.log("shoot/inTrenchZone", inTrench);
        if (inTrench) {
            //lower hood and stop feeder belts if robot is going under trench
            m_shooter.getHood().setAngle(Degrees.of(0));
            m_feeder.stopFeederBelts();
            return; 
        }
            
        ShotType effectiveShotType;
        Translation2d shotVector;
        if (m_shotType == ShotType.FIXED) {
            shotVector = m_fixedShotVector;
            effectiveShotType = ShotType.HUB;
            
            if (PLOT_SHOT_VISUALIZATION) {
                m_turret.plotShotVectors(robotPose, shotVector, Translation2d.ZERO, Translation2d.ZERO);
            }
        } else {    
            ShotSelection shotSelection = targetForShotType(robotPose);
            effectiveShotType = shotSelection.effectiveShotType();
            shotVector = findMovingShotVector(robotPose, shotSelection.target(), effectiveShotType);
            // old static shot
            // Translation2d translationToTarget = Turret.getTranslationToGoal(robotPose, target);
        }

        ShotValues shotValues;
        if (m_shotType == ShotType.TEST) {
            shotValues = testShotValues();
        } else {
            shotValues = m_shooter.getShotValue(shotLookupDistance(robotPose, shotVector, effectiveShotType), effectiveShotType);
        }
        
        Angle angle = shotVector.getAngle().get().getMeasure();
        // don't bother now - should be in ShotTables anyway
        // shotValues.flyRPM *= FLYWHEEL_SCALE;

        m_turret.setAngle(angle);
        m_shooter.setShotValues(shotValues);
        m_feeder.setKickerRPM(shotValues.getFeedRPM());
        
        Telemetry.log("shoot/shotAngle", angle.in(Degrees));

        if (!m_shooterOnTarget && m_shooter.onTarget()) {
            m_shooterOnTarget = true;
        }

        if (!m_shooterOnTarget || m_turret.inDeadZone()) {
            // if in the dead zone, turn off the feed
            m_feeder.stopFeederBelts();

            if (PLOT_SHOT_VISUALIZATION) {
                // stop shooting, so clear visualization
                m_turret.clearShotVisualization();
            }
        } else {
            // everything is good. Shoot!
            m_feeder.runFeederBelts();
        }

    }
    
    @Override
    public void end(boolean interrupted) {
        m_shooter.stop();
        m_feeder.stop();
        HubShiftUtil.clearShotContext();

        // erase our velocity vector scribblings
        if (PLOT_SHOT_VISUALIZATION) {
            m_turret.clearShotVisualization();
        }
    }
    
    /**
    * Determines when the shoot command should end.
    * 
    * @return true when the command should terminate (currently stubbed)
    */
    @Override
    public boolean isFinished() {
        return false;
    }

    private ShotSelection targetForShotType(Pose2d robotPose) {
        switch (m_shotType) {
            case HUB:
                return new ShotSelection(FieldConstants.flipTranslation(FieldConstants.HUB_POSITION_BLUE), ShotType.HUB);
            case PASS:
                if (!FieldConstants.ENABLE_DYNAMIC_PASS_TARGETING) {
                    return new ShotSelection(FieldConstants.flipTranslation(standardPassTarget(selectionBlueLocation(robotPose))), ShotType.PASS);
                }
                return new ShotSelection(
                        FieldConstants.flipTranslation(calculatePassTarget(selectionBlueLocation(robotPose))),
                        ShotType.PASS);
            case OPPOSITE_ZONE:
                if (!FieldConstants.ENABLE_DYNAMIC_PASS_TARGETING) {
                    return new ShotSelection(FieldConstants.flipTranslation(standardPassTarget(selectionBlueLocation(robotPose))), ShotType.PASS);
                }
                return new ShotSelection(
                        FieldConstants.flipTranslation(calculatePassTarget(selectionBlueLocation(robotPose))),
                        ShotType.OPPOSITE_ZONE);
            
            // needed to suppress the warning
            // case TEST:
            //     return FieldConstants.flipTranslation(FieldConstants.HUB_POSITION_BLUE);
            default:
                break;
        }
        return autoShotSelection(robotPose);
    }

    // Determine where we should shoot based on the robot location
    private ShotSelection autoShotSelection(Pose2d robotPose) {
        Translation2d blueLocation = selectionBlueLocation(robotPose);
        Translation2d target;
        ShotType shotType;
        if (FieldConstants.ENABLE_OPPOSITE_ZONE_SHOT
                && blueLocation.getX() >= FieldConstants.OPPOSITE_ALLIANCE_ZONE_START_X_BLUE) {
            m_latchedPassSide = null;
            boolean passNeutral = m_shooter.getPassNeutral();

            if (passNeutral) {
                target = oppositeAllianceZoneTarget(blueLocation);
                shotType = ShotType.OPPOSITE_ZONE;
            } else {
                target = standardPassTarget(blueLocation);
                shotType = ShotType.PASS;
            };
            
        } else if (blueLocation.getX() < FieldConstants.HUB_POSITION_BLUE.getX()) {
            m_latchedPassSide = null;
            target = FieldConstants.HUB_POSITION_BLUE;
            shotType = ShotType.HUB;

        } else {
            target = FieldConstants.ENABLE_DYNAMIC_PASS_TARGETING
                    ? calculatePassTarget(blueLocation)
                    : standardPassTarget(blueLocation);
            shotType = ShotType.PASS;
        } 
        
        return new ShotSelection(FieldConstants.flipTranslation(target), shotType);
    }

    private Translation2d calculatePassTarget(Translation2d blueLocation) {
        double blueY = blueLocation.getY();
        boolean inCenterPassBand = blueY >= FieldConstants.PASSING_TARGET_LEFT_BLUE.getY()
                && blueY <= FieldConstants.PASSING_TARGET_RIGHT_BLUE.getY();

        if (!inCenterPassBand) {
            m_latchedPassSide = null;
            return new Translation2d(FieldConstants.PASSING_TARGET_LEFT_BLUE.getX(), blueY);
        }

        if (FieldConstants.ENABLE_PASS_SIDE_LATCH
                && m_latchedPassSide != null
                && passLatchStillValid(blueLocation, m_latchedPassSide)) {
            return passTargetForSide(m_latchedPassSide);
        }

        if (!FieldConstants.ENABLE_PASS_SIDE_LATCH) {
            return standardPassTarget(blueLocation);
        }

        if (m_latchedPassSide == null) {
            m_latchedPassSide = blueLocation.getY() < FieldConstants.FIELD_WIDTH / 2.0
                    ? PassSide.LEFT
                    : PassSide.RIGHT;
        }

        return m_latchedPassSide == PassSide.LEFT
                ? FieldConstants.PASSING_TARGET_LEFT_BLUE
                : FieldConstants.PASSING_TARGET_RIGHT_BLUE;
    }

    private static boolean passLatchStillValid(Translation2d blueLocation, PassSide latchedSide) {
        Translation2d latchedTarget = passTargetForSide(latchedSide);
        double distanceFromPassWall = Math.abs(blueLocation.getX() - latchedTarget.getX());
        double allowedYOffset = FieldConstants.PASS_LATCH_BASE_Y_TOLERANCE_BLUE
                + distanceFromPassWall * Math.tan(Math.toRadians(FieldConstants.PASS_LATCH_MAX_YAW_DEGREES));

        return Math.abs(blueLocation.getY() - latchedTarget.getY()) <= allowedYOffset;
    }

    private static Translation2d passTargetForSide(PassSide side) {
        return side == PassSide.LEFT
                ? FieldConstants.PASSING_TARGET_LEFT_BLUE
                : FieldConstants.PASSING_TARGET_RIGHT_BLUE;
    }

    private static Translation2d oppositeAllianceZoneTarget(Translation2d blueLocation) {
        boolean leftSide = blueLocation.getY() < FieldConstants.FIELD_WIDTH / 2.0;
        
        Translation2d nearTarget = leftSide
                ? FieldConstants.OPPOSITE_ZONE_TARGET_LINE_LEFT_NEAR_BLUE
                : FieldConstants.OPPOSITE_ZONE_TARGET_LINE_RIGHT_NEAR_BLUE;
        Translation2d farTarget = leftSide
                ? FieldConstants.OPPOSITE_ZONE_TARGET_LINE_LEFT_FAR_BLUE
                : FieldConstants.OPPOSITE_ZONE_TARGET_LINE_RIGHT_FAR_BLUE;

        double distanceFromSideWall = leftSide
                ? blueLocation.getY()
                : FieldConstants.FIELD_WIDTH - blueLocation.getY();
        double ratio = Math.clamp(
                distanceFromSideWall / FieldConstants.SIDE_WALL_TARGET_LINE_MAX_DISTANCE_BLUE,
                0.0,
                1.0);

        return farTarget.interpolate(nearTarget, ratio);
    }

    public static Translation2d shotAutoTarget(Pose2d robotPose) {
        Translation2d blueLocation = selectionBlueLocation(robotPose);
        Translation2d target;

        if (FieldConstants.ENABLE_OPPOSITE_ZONE_SHOT
                && blueLocation.getX() >= FieldConstants.OPPOSITE_ALLIANCE_ZONE_START_X_BLUE) {
            target = oppositeAllianceZoneTarget(blueLocation);
        } else if (blueLocation.getX() < FieldConstants.HUB_POSITION_BLUE.getX()) {
            target = FieldConstants.HUB_POSITION_BLUE;
        } else if (!FieldConstants.ENABLE_DYNAMIC_PASS_TARGETING) {
            target = standardPassTarget(blueLocation);
        } else if (blueLocation.getY() >= FieldConstants.PASSING_TARGET_LEFT_BLUE.getY()
                && blueLocation.getY() <= FieldConstants.PASSING_TARGET_RIGHT_BLUE.getY()) {
            target = standardPassTarget(blueLocation);
        } else {
            target = new Translation2d(FieldConstants.PASSING_TARGET_LEFT_BLUE.getX(), blueLocation.getY());
        }

        return FieldConstants.flipTranslation(target);
    }

    public Translation2d findMovingShotVector(Pose2d currentPose, Translation2d target, ShotType effectiveShotType) {
        // Telemetry.log("shoot/effectiveShotType", effectiveShotType.toString());
        // Telemetry.log("shoot/targetX", target.getX());
        ChassisVelocities speedInformation = m_speedsSupplier.get();
        Translation2d robotVelVector = new Translation2d(speedInformation.vx, speedInformation.vy);

        Telemetry.log("shoot/robotVel", robotVelVector.getNorm());
        Telemetry.log("shoot/robotOmega", speedInformation.omega);

        Pose2d futureRobotPose = new Pose2d(
            currentPose.getTranslation().plus(robotVelVector.times(LATENCY_SECONDS_TRANSLATION)),
            currentPose.getRotation().plus(Rotation2d.fromRadians(speedInformation.omega * LATENCY_SECONDS_ROTATION))
        );

        // Centripetal Velocity Calculator
        // This is the speed of the turret caused by the robot rotating
        double turretCentripetalSpeed = Math.abs(speedInformation.omega) * Turret.TURRET_OFFSET.getNorm();

        // net field direction of the "centripetal" velocity
        // do the sum directly to save some object constructors
        Rotation2d turretCentripetalDirection = Rotation2d.fromDegrees(
                futureRobotPose.getRotation().getDegrees() + 
                Turret.TURRET_OFFSET.getAngle().get().getDegrees() +
                Math.copySign(90.0, speedInformation.omega));
        
        Translation2d centripetalVelocity = new Translation2d(turretCentripetalSpeed, turretCentripetalDirection);
        // Translation2d centripetalVelocity = Translation2d.kZero;

        // net velocity of the turret: velocity of the robot's center, plus centripetal velocity around the center
        Translation2d turretVelTotal = robotVelVector.plus(centripetalVelocity);

        Pose2d lookaheadPose = futureRobotPose;

        Translation2d targetVector = Turret.getTranslationToGoal(lookaheadPose, target);
        double targetDistance = targetVector.getNorm();
        double previousTargetDistance = 0;
        double timeOfFlight = 0;

        for (int i = 0; i < 20; i++) {
            Distance lookupDistance = shotLookupDistance(lookaheadPose, targetVector, effectiveShotType);
            timeOfFlight = m_shooter.getShotValue(lookupDistance, effectiveShotType).getTimeOfFlight();
            // this is totally unsupported by real world!
            timeOfFlight *= TOF_SCALE;
            Translation2d offset = turretVelTotal.times(timeOfFlight);

            lookaheadPose = new Pose2d(
                futureRobotPose.getTranslation().plus(offset),
                futureRobotPose.getRotation()
            );

            targetVector = Turret.getTranslationToGoal(lookaheadPose, target);
            targetDistance = targetVector.getNorm();

            if (Math.abs(targetDistance - previousTargetDistance) < 0.03) {
                // if the target distance did not change much, we've converged enough
                break;
            }

            previousTargetDistance = targetDistance;
        }

        if (PLOT_SHOT_VISUALIZATION) {
            m_turret.plotShotVectors(futureRobotPose,
                    targetVector, robotVelVector.times(timeOfFlight),
                    centripetalVelocity.times(timeOfFlight));
        }

        HubShiftUtil.setShotContext(timeOfFlight, effectiveShotType == ShotType.HUB);

        Telemetry.log("shoot/tof", timeOfFlight);
        Telemetry.log("shoot/targetDistance", targetDistance);

        return targetVector;
    }

    private static Distance shotLookupDistance(Pose2d robotPose, Translation2d shotVector, ShotType effectiveShotType) {
        return Meters.of(shotVector.getNorm());
    }

    private static Translation2d selectionBlueLocation(Pose2d robotPose) {
        if (FieldConstants.USE_TURRET_POSITION_FOR_SHOT_SELECTION) {
            Translation2d turret = blueTurretLocation(robotPose);
            double sign = 1.0;
            if (turret.getY() > FieldConstants.FIELD_WIDTH / 2.0)
                sign = -1.0;
            return turret.plus(new Translation2d(0.0, UnitConversions.inchesToMeters(sign*12.0)));
        }
        return FieldConstants.flipTranslation(robotPose.getTranslation());
    }

    private static Translation2d blueTurretLocation(Pose2d robotPose) {
        return FieldConstants.flipTranslation(Turret.getTurretFieldPosition(robotPose));
    }

    private static Translation2d standardPassTarget(Translation2d blueLocation) {
        return blueLocation.getY() < FieldConstants.FIELD_WIDTH / 2.0
                ? FieldConstants.PASSING_TARGET_LEFT_BLUE
                : FieldConstants.PASSING_TARGET_RIGHT_BLUE;
    }

    private ShotValues testShotValues() {
        return new ShotValues(
                m_flywheelTestRpm.get(), m_kickerTestRpm.get(),
                Degrees.of(m_hoodTestAngle.get()),
                TEST_TIME_OF_FLIGHT_SEC);
    }
    
    //returns true if robot is going under the trench
    private boolean inTrenchZone(Translation2d robotTranslation) {
        ChassisVelocities speedInformation = m_speedsSupplier.get();
        Translation2d velocity = new Translation2d(speedInformation.vx, speedInformation.vy);
        // robot position after TRENCH_SPEED_TIME_SEC, given current velocity
        Translation2d nextRobotTranslation = robotTranslation.plus(velocity.times(TRENCH_SPEED_TIME_SEC));

        // check if the Y values are in the trench areas
        double currentY = robotTranslation.getY();
        double nextY = nextRobotTranslation.getY();

        boolean inTrenchYRegions = Math.max(currentY, nextY) > FieldConstants.TOP_TRENCH_LOWER_Y
                || Math.min(currentY, nextY) < FieldConstants.BOTTOM_TRENCH_UPPER_Y;
        if (!inTrenchYRegions) {
            return false;
        }

        // check if the X values are near the trench
        //  or if the robot will cross the trench in the next TRENCH_SPEED_TIME_SEC seconds
        double currentX = robotTranslation.getX();
        double nextX = nextRobotTranslation.getX();

        boolean crossingBlueTrench = Math.min(currentX, nextX) < FieldConstants.TRENCH_X_POS_BLUE
                && Math.max(currentX, nextX) > FieldConstants.TRENCH_X_POS_BLUE;
        boolean inBlueTrench = Math.abs(currentX - FieldConstants.TRENCH_X_POS_BLUE) < TRENCH_X_TOLERANCE;
        boolean crossingRedTrench = Math.min(currentX, nextX) < FieldConstants.TRENCH_X_POS_RED
                && Math.max(currentX, nextX) > FieldConstants.TRENCH_X_POS_RED;
        boolean inRedTrench = Math.abs(currentX - FieldConstants.TRENCH_X_POS_RED) < TRENCH_X_TOLERANCE;

        if (!crossingBlueTrench && !inBlueTrench && !crossingRedTrench && !inRedTrench) {
            return false;
        }

        return true;
    }
}
