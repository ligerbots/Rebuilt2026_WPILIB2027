// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.shooter;

import org.wpilib.math.interpolation.InterpolatingTreeMap;
import org.wpilib.math.interpolation.InverseInterpolator;
import org.wpilib.math.util.Units;

/** Add your docs here. */
public class ShotTables {
    
    private final InterpolatingTreeMap<Double, ShotValues>  m_hubShotLookupTable 
    = new InterpolatingTreeMap<Double, ShotValues>(InverseInterpolator.forDouble(), ShotValues::interpolate);

    private final InterpolatingTreeMap<Double, ShotValues>  m_passShotLookupTable 
    = new InterpolatingTreeMap<Double, ShotValues>(InverseInterpolator.forDouble(), ShotValues::interpolate);

    private final InterpolatingTreeMap<Double, ShotValues>  m_oppositeZoneShotLookupTable 
    = new InterpolatingTreeMap<Double, ShotValues>(InverseInterpolator.forDouble(), ShotValues::interpolate);

    public ShotTables() {
        m_hubShotLookupTable.put(Units.inchesToMeters(65.0), new ShotValues(2200, 3100, 2, 1.00)); // apr16
        m_hubShotLookupTable.put(Units.inchesToMeters(80.0), new ShotValues(2250, 3250, 4, 1.04)); // apr16
        m_hubShotLookupTable.put(Units.inchesToMeters(100.0), new ShotValues(2275, 3450, 7, 1.07)); // apr16
        m_hubShotLookupTable.put(Units.inchesToMeters(125.0), new ShotValues(2350, 3500, 9, 1.12)); // apr16
        m_hubShotLookupTable.put(Units.inchesToMeters(150.0), new ShotValues(2550, 3650, 11.5, 1.20)); // apr16
        m_hubShotLookupTable.put(Units.inchesToMeters(175.0), new ShotValues(2850, 3650, 14, 1.33)); // apr16
        m_hubShotLookupTable.put(Units.inchesToMeters(200.0), new ShotValues(2960, 3650, 15.5, 1.43)); // apr16 lowered
        m_hubShotLookupTable.put(Units.inchesToMeters(225.0), new ShotValues(3060, 3850, 17.25, 1.53)); // apr16 lowered
        m_hubShotLookupTable.put(Units.inchesToMeters(250.0), new ShotValues(3200, 3975, 18.25, 1.6)); // guess lowered

        m_passShotLookupTable.put(Units.inchesToMeters(120.0), new ShotValues(2000, 3600, 23.0, 1.15)); // apr12
        m_passShotLookupTable.put(Units.inchesToMeters(150.0), new ShotValues(2075, 3625, 23.5, 1.25)); //
        m_passShotLookupTable.put(Units.inchesToMeters(175.0), new ShotValues(2075, 3650, 23.5, 1.34)); //
        m_passShotLookupTable.put(Units.inchesToMeters(200.0), new ShotValues(2100, 3675, 23.5, 1.42)); //
        m_passShotLookupTable.put(Units.inchesToMeters(225.0), new ShotValues(2300, 3800, 23.5, 1.50)); //
        m_passShotLookupTable.put(Units.inchesToMeters(250.0), new ShotValues(2550, 3900, 23.5, 1.59)); //
        m_passShotLookupTable.put(Units.inchesToMeters(275.0), new ShotValues(2800, 3950, 23.5, 1.64)); //
        m_passShotLookupTable.put(Units.inchesToMeters(300.0), new ShotValues(3000, 4000, 23.5, 1.76)); //
        m_passShotLookupTable.put(Units.inchesToMeters(350.0), new ShotValues(3250, 4250, 23.5, 1.93)); //
        m_passShotLookupTable.put(Units.inchesToMeters(450.0), new ShotValues(4000, 4397, 23.5, 2.27)); //
        m_passShotLookupTable.put(Units.inchesToMeters(550.0), new ShotValues(4500, 4654, 23.6, 2.61)); //
        m_passShotLookupTable.put(Units.inchesToMeters(650.0), new ShotValues(5000, 4911, 23.6, 2.95)); //
        m_passShotLookupTable.put(Units.inchesToMeters(750.0), new ShotValues(5500, 5168, 23.7, 3.28)); //
        m_passShotLookupTable.put(Units.inchesToMeters(850.0), new ShotValues(6000, 5425, 23.7, 3.62)); //
        m_passShotLookupTable.put(Units.inchesToMeters(950.0), new ShotValues(6500, 5682, 23.7, 3.96)); //

        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(120.0), new ShotValues(2000, 3600, 23, 1.1)); // apr12
        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(150.0), new ShotValues(2075, 3625, 23.5, 1.12)); //
        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(175.0), new ShotValues(2075, 3650, 23.5, 1.15)); //
        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(200.0), new ShotValues(2100, 3675, 23.5, 1.23)); //
        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(225.0), new ShotValues(2300, 3800, 23.5, 1.28)); //
        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(250.0), new ShotValues(2450, 3900, 23.5, 1.33)); //
        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(275.0), new ShotValues(2550, 3950, 23.5, 1.38)); //
        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(300.0), new ShotValues(2850, 4000, 23.5, 1.43)); //
        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(350.0), new ShotValues(3100, 4250, 23.5, 1.54)); //
        m_oppositeZoneShotLookupTable.put(Units.inchesToMeters(600.0), new ShotValues(3600, 4750, 23.5, 1.54)); //
    }

    public ShotValues getHubShotValues(double distance) {
        return m_hubShotLookupTable.get(distance);
    }

    public ShotValues getPassShotValues(double distance) {
        return m_passShotLookupTable.get(distance);
    }

    public ShotValues getOppositeZoneShotValues(double distance) {
        return m_oppositeZoneShotLookupTable.get(distance);
    }
}
