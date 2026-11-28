// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.shooter;

import static org.wpilib.units.Units.Degrees;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.measure.Angle;

public class ShotValues {
    // NOTE: make them all private so that we can't change the values in the lookup tables
    // There was a bug where we adjusted values and the LUT changed. BAD!
    private double m_flyRPM;
    private double m_feedRPM;
    private Angle m_hoodAngle;
    private double m_timeOfFlight;

    /**
     * Creates a new ShotValues.
     * 
     * @param flyRPM       The shooter RPM
     * @param m_hoodAngle  The hood angle as a Rotation2d object
     * @param timeOfFlight The time of flight for the shot
     */
    public ShotValues(double flyRPM, double feedRPM, Angle hoodAngle, double timeOfFlight) {
        m_flyRPM = flyRPM;
        m_feedRPM = feedRPM;
        m_hoodAngle = hoodAngle;
        m_timeOfFlight = timeOfFlight;
    }

    // constructor which takes degrees - simplifies the table build code
    public ShotValues(double flyRPM, double feedRPM, double hoodAngleDeg, double timeOfFlight) {
        this(flyRPM, feedRPM, Degrees.of(hoodAngleDeg), timeOfFlight);
    }

    public ShotValues(ShotValues other) {
        m_flyRPM = other.m_flyRPM;
        m_feedRPM = other.m_feedRPM;
        m_hoodAngle = other.m_hoodAngle;
        m_timeOfFlight = other.m_timeOfFlight;
    }

    public double getFlyRPM() {
        return m_flyRPM;
    }

    public double getFeedRPM() {
        return m_feedRPM;
    }

    public Angle getHoodAngle() {
        return m_hoodAngle;
    }

    public double getTimeOfFlight() {
        return m_timeOfFlight;
    }

    /**
     * Interpolates between two ShootValue instances using linear interpolation.
     * 
     * @param start The starting ShootValue
     * @param end   The ending ShootValue to interpolate towards
     * @param ratio The interpolation ratio (0.0 to 1.0)
     * @return A new ShootValue instance with interpolated values
     */
    public static ShotValues interpolate(ShotValues start, ShotValues end, double ratio) {
        double interpolatedFlyRpm = MathUtil.lerp(start.m_flyRPM, end.m_flyRPM, ratio);
        double interpolatedFeedRPM = MathUtil.lerp(start.m_feedRPM, end.m_feedRPM, ratio);
        double interpolatedHoodAngleDeg = MathUtil.lerp(start.m_hoodAngle.in(Degrees), end.m_hoodAngle.in(Degrees), ratio);
        double interpolatedTimeOfFlight = MathUtil.lerp(start.m_timeOfFlight, end.m_timeOfFlight, ratio);
        return new ShotValues(interpolatedFlyRpm, interpolatedFeedRPM, interpolatedHoodAngleDeg,
                interpolatedTimeOfFlight);
    }
}
