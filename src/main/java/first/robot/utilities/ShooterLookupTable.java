package first.robot.utilities;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileNotFoundException;
import java.io.FileReader;
import java.io.IOException;
import java.util.Map;
import java.util.TreeMap;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.system.Filesystem;

/**
* Manages ballistic lookup tables for shooter parameters.
* Provides interpolation between data points for smooth shooter control.
*/
public class ShooterLookupTable { 
    private static final String LOOKUP_TABLE_DIRECTORY = "lookupTables/";
    
    private final TreeMap<Double, ShootValue> m_lookupTable;
    
    // Separator between values in each line (Distance/RPM/HoodAngle)
    private static final String SEPARATOR = ",";
    
    public ShooterLookupTable(String filename) {
        m_lookupTable = loadLookupTableFromFile(filename);
    }
    
    /**
    * Tuple-like structure containing shooter parameters.
    * Represents RPM and hood angle for a given distance.
    */
    public static class ShootValue {
        public double flyRPM;
        public double feedRPM;
        public Rotation2d hoodAngle;
        public double timeOfFlight;
        
        /**
        * Creates a new ShootValue.
        * 
        * @param flyRPM       The shooter RPM
        * @param hoodAngle The hood angle as a Rotation2d object
        * @param timeOfFlight The time of flight for the shot
        */
        public ShootValue(double flyRPM, double feedRPM, Rotation2d hoodAngle, double timeOfFlight) {
            this.flyRPM = flyRPM;
            this.feedRPM = feedRPM;
            this.hoodAngle = hoodAngle;
            this.timeOfFlight = timeOfFlight;
        }
        
        public ShootValue(ShootValue other) {
            this.flyRPM = other.flyRPM;
            this.feedRPM = other.feedRPM;
            this.hoodAngle = other.hoodAngle;
            this.timeOfFlight = other.timeOfFlight;
        }
    }
    
    /**
    * Interpolates between two ShootValue instances using linear interpolation.
    * 
    * @param start The starting ShootValue
    * @param end   The ending ShootValue to interpolate towards
    * @param ratio The interpolation ratio (0.0 to 1.0)
    * @return A new ShootValue instance with interpolated values
    */
    private static ShootValue interpolate(ShootValue start, ShootValue end, double ratio) {
        double interpolatedFlyRpm = start.flyRPM + (end.flyRPM - start.flyRPM) * ratio;
        double feedRPM = start.feedRPM + (end.feedRPM - start.feedRPM) * ratio;
        
        // Interpolate hood angle using Rotation2d arithmetic: start + (end - start) * ratio
        Rotation2d interpolatedHoodAngle = start.hoodAngle.plus(end.hoodAngle.minus(start.hoodAngle).times(ratio));
        double interpolatedTimeOfFlight = start.timeOfFlight + (end.timeOfFlight - start.timeOfFlight) * ratio;
        return new ShootValue(interpolatedFlyRpm, feedRPM, interpolatedHoodAngle, interpolatedTimeOfFlight);
    }
    
    /**
    * Retrieves shooter parameters for a given distance.
    * Performs linear interpolation if the distance falls between lookup table entries.
    * 
    * ** NOTE ** always return a copy so that the actual LUT values cannot get changed
    * 
    * @param distance The distance in meters
    * @return ShootValue containing RPM and hood angle, or null if distance is out of range
    */
    public ShootValue getShootValues(double distance) {
        Map.Entry<Double, ShootValue> before = m_lookupTable.floorEntry(distance);
        Map.Entry<Double, ShootValue> after = m_lookupTable.ceilingEntry(distance);
        
        // Handle out-of-range distances (eg. below min or above max value in lookup table)
        if (before == null) {
            return after != null ? new ShootValue(after.getValue()) : null;
        }
        if (after == null) {
            return new ShootValue(before.getValue());
        }
        
        double distanceDiff = after.getKey() - before.getKey();
        
        // protect against divide by zero
        if (distanceDiff < 1e-6)
            return new ShootValue(before.getValue());
        
        // Interpolate between two entries
        double ratio = (distance - before.getKey()) / distanceDiff;
        return ShooterLookupTable.interpolate(before.getValue(), after.getValue(), ratio);
    }
    
    
    /**
    * Loads a shooter lookup table from a file in the deploy/lookupTables/ directory.
    * 
    * File format: Distance(Inches)/RPM/HoodAngle(Degrees), newline-separated entries using "/" as delimiter.
    * 
    * @param fileName The name of the file (without extension) located in deploy/lookupTables/
    * @return A TreeMap representing the loaded lookup table, or null if an error occurs
    */
    private TreeMap<Double, ShootValue> loadLookupTableFromFile(String fileName) {
        try (BufferedReader br = new BufferedReader(
            new FileReader(
                new File(
                    Filesystem.getDeployDirectory(), LOOKUP_TABLE_DIRECTORY + fileName))))
        {
            TreeMap<Double, ShootValue> parsedTable = new TreeMap<>();

            String line;

            while ((line = br.readLine()) != null) {
                // Trim and remove all non-numeric/separator characters
                String cleanedEntry = line.replaceAll("[^0-9." + SEPARATOR + "]", "").trim();

                // Skip empty entries
                if (cleanedEntry.isEmpty()) {
                    continue;
                }

                // Parse the three separator-delimited values
                String[] values = cleanedEntry.split(SEPARATOR);

                try {
                    double distanceInches = Double.parseDouble(values[0]);
                    double flyRPM = Double.parseDouble(values[1]);
                    double feedRPM = Double.parseDouble(values[2]);
                    double hoodAngleDegrees = Double.parseDouble(values[3]);
                    double timeOfFlight = Double.parseDouble(values[4]);

                    // Convert distance from inches to meters
                    double distanceMeters = Units.inchesToMeters(distanceInches);
                    Rotation2d hoodAngle = Rotation2d.fromDegrees(hoodAngleDegrees);

                    parsedTable.put(distanceMeters, new ShootValue(flyRPM, feedRPM, hoodAngle, timeOfFlight));
                } catch (NumberFormatException e) {
                    // Skip entries with invalid number formats
                    continue;
                }
            }

            return parsedTable.isEmpty() ? null : parsedTable;
        } catch (FileNotFoundException e) {
            // Auto-generated catch block
            System.err.println("Lookup table file not found: " + fileName + " " + e.getStackTrace().toString());
        } catch (IOException e) {
            // Auto-generated catch block
            System.err.println("Error reading lookup table file: " + fileName + " " + e.getStackTrace().toString());
        }
        return null;
    }
                
    // ----------------------------------------------------------------------
    // Test code
    // We probably should run a unit test harness, but this works for now.

    public static void main(String[] args) {
        testInterpolation();
    }

    /**
     * Runs automated tests to verify the Chinese Remainder Theorem implementation.
     */
    private static void testInterpolation() {
        ShootValue sv1 = new ShootValue(1000, 1000, Rotation2d.fromDegrees(10.0), 1.0);
        ShootValue sv2 = new ShootValue(1500, 1800, Rotation2d.fromDegrees(23.0), 3.14);

        for (double ratio : new double[] { 0.0, 0.5, 0.9, 1.0 }) {
            ShootValue svRes = interpolate(sv1, sv2, ratio);
            System.out.println("Int " + ratio + ": fly " + svRes.flyRPM + " feed " + svRes.feedRPM + " ang " +
                    svRes.hoodAngle.getDegrees() + " tof " + svRes.timeOfFlight);
        }
    }
}