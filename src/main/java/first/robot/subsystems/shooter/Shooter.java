// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.shooter;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.Distance;

public class Shooter extends SubsystemBase {
    public enum ShotType {
        HUB,
        PASS,
        OPPOSITE_ZONE,
        TEST,    // test shot using SmartDashboard values. See Shoot cmd
        AUTO,    // auto select hub vs pass
        FIXED    // fixed distance and turret heading
    }
    
    private final ShotTables m_shotTables = new ShotTables();

    private boolean m_passNeutral = true;

    // Manual adjust on the flywheel RPM
    // NOTE: this is a multiplicative change: +5%, +10%, etc
    private double m_flyFudge = 1.0;
    private static final double FLY_FUDGE_INCREMENT = 0.02;

    // Manual adjust on the flywheel RPM
    // NOTE: this is a multiplicative change: +5%, +10%, etc
    private double m_feedFudge = 1.0;
    private static final double FEED_FUDGE_INCREMENT = 0.05;

    // Manual adjust on the hood angle (additive)
    private double m_hoodFudgeDegree = 0.0;
    private static final double HOOD_FUDGE_INCREMENT_DEGREES = 0.5;
    
    private Hood m_hood = new Hood();
    private Flywheel m_flywheel = new Flywheel();

    /**
     * Constructs a Shooter subsystem
     */
    public Shooter() {
    }
    
    @Override
    public void periodic() {
        // Driver tuning controls
        Telemetry.log("shooter/flywheelFudge", m_flyFudge);
        Telemetry.log("shooter/hoodFudge", m_hoodFudgeDegree);
    }

    public Flywheel getFlywheel() {
        return m_flywheel;
    }

    public Hood getHood() {
        return m_hood;
    }
    
    /**
    * Stops all shooter-related subsystems.
    */
    public void stop() {
        m_flywheel.stop();
        m_hood.setAngle(Rotation2d.ZERO);
    }
    
    public boolean onTarget() {
        return m_flywheel.onTarget() && m_hood.onTarget();
    }

    public void setShotValues(ShotValues shotValues) {
        // Phase 2: Set shooter speed, and hood angle
        m_flywheel.setRPM(shotValues.getFlyRPM());
        m_hood.setAngle(shotValues.getHoodAngle());
    }

    public void increaseFlyFudge() {
        m_flyFudge += FLY_FUDGE_INCREMENT;
    }

    public void decreaseFlyFudge() {
        m_flyFudge -= FLY_FUDGE_INCREMENT;
    }

    public void increaseFeedFudge() {
        m_feedFudge += FEED_FUDGE_INCREMENT;
    }

    public void decreaseFeedFudge() {
        m_feedFudge -= FEED_FUDGE_INCREMENT;
    }

    public void increaseHoodFudge() {
        m_hoodFudgeDegree += HOOD_FUDGE_INCREMENT_DEGREES;
    }

    public void decreaseHoodFudge() {
        m_hoodFudgeDegree -= HOOD_FUDGE_INCREMENT_DEGREES;
    }

    public void setPassNeutral(boolean passNeutral) {
        m_passNeutral = passNeutral;
    }

    public boolean getPassNeutral() {
        return m_passNeutral;
    }

    /**
    * Sets the target distance for the shooter to use when calculating ballistic parameters.
    * 
    * @param distance The target distance in meters
    */
    public ShotValues getShotValue(Distance distance, ShotType shotType) {
        // Calculate distance to target and retrieve shooter hood angle and speed from shot type.
        if (shotType == ShotType.PASS)
            return m_shotTables.getPassShotValues(distance);
        if (shotType == ShotType.OPPOSITE_ZONE)
            return m_shotTables.getOppositeZoneShotValues(distance);

        ShotValues tableValues = m_shotTables.getHubShotValues(distance);

        // Make a *copy* with the values including the fudge factors
        ShotValues shotValues = new ShotValues(
            tableValues.getFlyRPM() * m_flyFudge, 
            tableValues.getFeedRPM() * m_feedFudge,
            tableValues.getHoodAngle().plus(Rotation2d.fromDegrees(m_hoodFudgeDegree)),
            tableValues.getTimeOfFlight());

        return shotValues;
    }
}
