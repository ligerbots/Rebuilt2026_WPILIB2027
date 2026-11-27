package first.robot.subsystems;

import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Volts;

import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.alerts.AlertableCollection;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathfindingCommand;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;

import first.robot.Constants;
import first.robot.FieldConstants;
import first.robot.Robot;
import first.robot.commands.Shoot;
import first.robot.generated.TunerConstantsTestBot.TunerSwerveDrivetrain;
import first.robot.subsystems.shooter.Turret;

/**
 * Class that extends the Phoenix 6 SwerveDrivetrain class and implements
 * Subsystem so it can easily be used in command-based projects.
 */
public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {
    private static final double SIM_LOOP_PERIOD = 0.004; // 4 ms
    private static final double SIM_ODOMETRY_FREQUENCY_HZ = Constants.ROBOT_FREQUENCY_HZ;
    private Notifier m_simNotifier = null;
    private double m_lastSimTime;

    /** Alerts for all the devices on the drivetrain */
    private final AlertableCollection deviceAlerts = new AlertableCollection("Swerve");

    /* Blue alliance sees forward as 0 degrees (toward red alliance wall) */
    private static final Rotation2d BLUE_ALLIANCE_FORWARD_DIRECTION = Rotation2d.ZERO;
    /* Red alliance sees forward as 180 degrees (toward blue alliance wall) */
    private static final Rotation2d RED_ALLIANCE_FORWARD_DIRECTION = Rotation2d.PI;    
    /* Keep track if we've ever applied the operator perspective before or not */
    private boolean m_hasAppliedOperatorPerspective = false;

    // values from 2024 competition. Maybe should be tuned
    private static final PIDConstants PATH_PLANNER_TRANSLATION_PID = new PIDConstants(5, 0, 0);
    private static final PIDConstants PATH_PLANNER_ANGLE_PID       = new PIDConstants(5, 0, 0);

    // The auto visualizer needs the RobotConfig from PathPlanner, so keep around
    private RobotConfig m_robotConfig = null;

    private final SwerveRequest.ApplyRobotVelocity autoRequest = new SwerveRequest.ApplyRobotVelocity();

    /* Swerve requests to apply during SysId characterization */
    private final SwerveRequest.SysIdSwerveTranslation m_translationCharacterization = new SwerveRequest.SysIdSwerveTranslation();
    private final SwerveRequest.SysIdSwerveSteerGains m_steerCharacterization = new SwerveRequest.SysIdSwerveSteerGains();
    private final SwerveRequest.SysIdSwerveRotation m_rotationCharacterization = new SwerveRequest.SysIdSwerveRotation();

    private final AprilTagVision m_aprilTagVision;

    /* SysId routine for characterizing translation. This is used to find PID gains for the drive motors. */
    private final SysIdRoutine m_sysIdRoutineTranslation = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,        // Use default ramp rate (1 V/s)
            Volts.of(4), // Reduce dynamic step voltage to 4 V to prevent brownout
            null,        // Use default timeout (10 s)
            // Log state with SignalLogger class
            state -> SignalLogger.writeString("SysIdTranslation_State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            output -> setControl(m_translationCharacterization.withVolts(output)),
            null,
            this
        )
    );

    /* SysId routine for characterizing steer. This is used to find PID gains for the steer motors. */
    @SuppressWarnings("unused")
    private final SysIdRoutine m_sysIdRoutineSteer = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,        // Use default ramp rate (1 V/s)
            Volts.of(7), // Use dynamic voltage of 7 V
            null,        // Use default timeout (10 s)
            // Log state with SignalLogger class
            state -> SignalLogger.writeString("SysIdSteer_State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            volts -> setControl(m_steerCharacterization.withVolts(volts)),
            null,
            this
        )
    );

    /*
     * SysId routine for characterizing rotation.
     * This is used to find PID gains for the FieldCentricFacingAngle HeadingController.
     * See the documentation of SwerveRequest.SysIdSwerveRotation for info on importing the log to SysId.
     */
    @SuppressWarnings("unused")
    private final SysIdRoutine m_sysIdRoutineRotation = new SysIdRoutine(
        new SysIdRoutine.Config(
            /* This is in radians per second², but SysId only supports "volts per second" */
            Volts.of(Math.PI / 6).per(Second),
            /* This is in radians per second, but SysId only supports "volts" */
            Volts.of(Math.PI),
            null, // Use default timeout (10 s)
            // Log state with SignalLogger class
            state -> SignalLogger.writeString("SysIdRotation_State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            output -> {
                /* output is actually radians per second, but SysId only supports "volts" */
                setControl(m_rotationCharacterization.withRotationalRate(output.in(Volts)));
                /* also log the requested output for SysId */
                SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
            },
            null,
            this
        )
    );

    /* The SysId routine to test */
    private SysIdRoutine m_sysIdRoutineToApply = m_sysIdRoutineTranslation;

    /**
     * Constructs a CTRE SwerveDrivetrain using the specified constants.
     * <p>
     * This constructs the underlying hardware devices, so users should not construct
     * the devices themselves. If they need the devices, they can access them through
     * getters in the classes.
     *
     * @param drivetrainConstants   Drivetrain-wide constants for the swerve drive
     * @param modules               Constants for each specific module
     */
    public CommandSwerveDrivetrain(
        AprilTagVision aprilTagVision,
        SwerveDrivetrainConstants drivetrainConstants,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        // The default Phoenix odometry rate is more aggressive than we need for desktop sim,
        // which can cause "stale" status signal warnings from the module Talons.
        super(drivetrainConstants, Robot.isSimulation() ? SIM_ODOMETRY_FREQUENCY_HZ : 0.0, modules);
        registerAlerts();

        // failure in CTR code: if you don't have a default command, 
        //  the Drivetrain Subsystem is NOT registered with the Scheduler, so no periodic()
        // Force the registration no matter what
        CommandScheduler.getInstance().registerSubsystem(this);

        // setupPathPlanner();
        if (Utils.isSimulation()) {
            startSimThread();
        }

        m_aprilTagVision = aprilTagVision;

        // if (RobotBase.isReal() && Constants.OPTIMIZE_CAN) {
        //     optimizeCAN();
        // }
    }

    // /**
    //  * Constructs a CTRE SwerveDrivetrain using the specified constants.
    //  * <p>
    //  * This constructs the underlying hardware devices, so users should not construct
    //  * the devices themselves. If they need the devices, they can access them through
    //  * getters in the classes.
    //  *
    //  * @param drivetrainConstants     Drivetrain-wide constants for the swerve drive
    //  * @param odometryUpdateFrequency The frequency to run the odometry loop. If
    //  *                                unspecified or set to 0 Hz, this is 250 Hz on
    //  *                                CAN FD, and 100 Hz on CAN 2.0.
    //  * @param modules                 Constants for each specific module
    //  */
    // public CommandSwerveDrivetrain(
    //     AprilTagVision aprilTagVision,
    //     SwerveDrivetrainConstants drivetrainConstants,
    //     double odometryUpdateFrequency,
    //     SwerveModuleConstants<?, ?, ?>... modules
    // ) {
    //     super(drivetrainConstants, odometryUpdateFrequency, modules);
    //     // setupPathPlanner();
    //     if (Utils.isSimulation()) {
    //         startSimThread();
    //     }

    //     m_aprilTagVision = aprilTagVision;
    // }

    // /**
    //  * Constructs a CTRE SwerveDrivetrain using the specified constants.
    //  * <p>
    //  * This constructs the underlying hardware devices, so users should not construct
    //  * the devices themselves. If they need the devices, they can access them through
    //  * getters in the classes.
    //  *
    //  * @param drivetrainConstants       Drivetrain-wide constants for the swerve drive
    //  * @param odometryUpdateFrequency   The frequency to run the odometry loop. If
    //  *                                  unspecified or set to 0 Hz, this is 250 Hz on
    //  *                                  CAN FD, and 100 Hz on CAN 2.0.
    //  * @param odometryStandardDeviation The standard deviation for odometry calculation
    //  *                                  in the form [x, y, theta]ᵀ, with units in meters
    //  *                                  and radians
    //  * @param visionStandardDeviation   The standard deviation for vision calculation
    //  *                                  in the form [x, y, theta]ᵀ, with units in meters
    //  *                                  and radians
    //  * @param modules                   Constants for each specific module
    //  */
    // public CommandSwerveDrivetrain(
    //     AprilTagVision aprilTagVision,
    //     SwerveDrivetrainConstants drivetrainConstants,
    //     double odometryUpdateFrequency,
    //     Matrix<N3, N1> odometryStandardDeviation,
    //     Matrix<N3, N1> visionStandardDeviation,
    //     SwerveModuleConstants<?, ?, ?>... modules
    // ) {
    //     super(drivetrainConstants, odometryUpdateFrequency, odometryStandardDeviation, visionStandardDeviation, modules);
    //     if (Utils.isSimulation()) {
    //         startSimThread();
    //     }

    //     m_aprilTagVision = aprilTagVision;
    // }

    @Override
    public void close() {
        /* close the sim notifier before closing the drivetrain */
        if (m_simNotifier != null) {
            m_simNotifier.close();
            m_simNotifier = null;
        }
        super.close();
    }

    private void registerAlerts() {
        /* register alerts for all the devices in the drivetrain */
        for (final var module : getModules()) {
            deviceAlerts.withAlertable(module.getDriveMotor())
                .withAlertable(module.getSteerMotor())
                .withAlertable(module.getEncoder());
        }
        deviceAlerts.withAlertable(getPigeon2());
    }

    @SuppressWarnings("unused")
    private void optimizeCAN() {
        // According to CTRE Support, the variables needed for odometry have
        // already been set with the appropriate update frequency,
        // so only need to do the optimizeBus call

        // Optimize all the motors and CANcoders
        for (var module : this.getModules()) {
            module.getDriveMotor().optimizeBusUtilization();
            module.getSteerMotor().optimizeBusUtilization();
            module.getEncoder().optimizeBusUtilization();
        }

        // Also, do the Pigeon
        getPigeon2().optimizeBusUtilization();
    }
    
    /**
     * Returns a command that applies the specified control request to this swerve drivetrain.
     *
     * @param request Function returning the request to apply
     * @return Command to run
     */
    public Command applyRequest(Supplier<SwerveRequest> requestSupplier) {
        return run(() -> this.setControl(requestSupplier.get()));
    }

    /**
     * Runs the SysId Quasistatic test in the given direction for the routine
     * specified by {@link #m_sysIdRoutineToApply}.
     *
     * @param direction Direction of the SysId Quasistatic test
     * @return Command to run
     */
    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.quasistatic(direction);
    }

    /**
     * Runs the SysId Dynamic test in the given direction for the routine
     * specified by {@link #m_sysIdRoutineToApply}.
     *
     * @param direction Direction of the SysId Dynamic test
     * @return Command to run
     */
    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.dynamic(direction);
    }

    @Override
    public void periodic() {
        if (RobotBase.isSimulation()) {
            m_aprilTagVision.updateSimulation(this);
        }

        m_aprilTagVision.addVisionMeasurements(this);

        // This is here because it needs the odometry Pose. Leave it for now.
        Pose2d pose = getPose();
        Translation2d target = Shoot.shotAutoTarget(pose);
        Translation2d turretToTarget = Turret.getTranslationToGoal(pose, target);
        Telemetry.log("turret/distToShotTarget", Units.metersToInches(turretToTarget.getNorm()));

        Telemetry.log("drivetrain/pidgeonVelocityZWorld", getPigeon2().getAngularVelocityZWorld().getValueAsDouble());

        /*
         * Periodically try to apply the operator perspective.
         * If we haven't applied the operator perspective before, then we should apply it regardless of DS state.
         * This allows us to correct the perspective in case the robot code restarts mid-match.
         * Otherwise, only check and apply the operator perspective if the DS is disabled.
         * This ensures driving behavior doesn't change until an explicit disable event occurs during testing.
         */
        if (!m_hasAppliedOperatorPerspective || RobotState.isDisabled()) {
            MatchState.getAlliance().ifPresent(allianceColor -> {
                setOperatorForwardDirection(
                    allianceColor == Alliance.RED
                        ? RED_ALLIANCE_FORWARD_DIRECTION
                        : BLUE_ALLIANCE_FORWARD_DIRECTION
                );
                m_hasAppliedOperatorPerspective = true;
            });
        }

        deviceAlerts.report();
    }

    private void startSimThread() {
        m_lastSimTime = Utils.getCurrentTimeSeconds();
        /* Run simulation at a faster rate so PID gains behave more reasonably */
        m_simNotifier = new Notifier(() -> {
            final double currentTime = Utils.getCurrentTimeSeconds();
            double deltaTime = currentTime - m_lastSimTime;
            m_lastSimTime = currentTime;

            /* use the measured time delta, get battery voltage from WPILib */
            updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
        m_simNotifier.startPeriodic(SIM_LOOP_PERIOD);
    }

    /**
     * Set the robot pose on the field - generally used to set start of Auto
     * @param pose  Pose of the robot, relative to Blue (0,0)
     */
    public void setPose(Pose2d pose) {
        this.resetPose(pose);
    }
    
    /**
     * Fetch the current robot pose on the field
     * @return Pose2d of the robot
     */
    public Pose2d getPose() {
        return getState().Pose;
    }

    public ChassisVelocities getRobotCentricVelocity() {
        return getState().Velocity;
    }

    public ChassisVelocities getFieldCentricVelocity() {
        SwerveDriveState state = getState();
        return state.Velocity.toFieldRelative(state.Pose.getRotation());
    }

    public RobotConfig getPPRobotConfig() {
        return m_robotConfig;
    }

    public void setupPathPlanner() {
        try {
            // Load the RobotConfig from the settings file created by GUI. 
            // You should probably store this in your Constants file
            m_robotConfig = RobotConfig.fromGUISettings();

            // TODO: fix code to allow FF
            // final boolean enableFeedforward = true;
            // Configure AutoBuilder last
            AutoBuilder.configure(
                    // Robot pose supplier
                    this::getPose,   
                    // Method to reset odometry (will be called if your auto has a starting pose)
                    this::resetPose,
                    // ChassisVelocities supplier. MUST BE ROBOT RELATIVE
                    () -> this.getState().Velocity,
                    // Method that will drive the robot given ROBOT RELATIVE ChassisVelocities. Also
                    // optionally outputs individual module feedforwards
                    (speedsRobotRelative, moduleFeedForwards) -> {
                        // Consumer of ChassisVelocities to drive the robot
                        this.setControl(autoRequest.withVelocity(speedsRobotRelative));
                    },
                    // Version from CTRE example
                    // (velocity, feedforwards) -> setControl(
                    //     autoRequest.withVelocity(velocity.discretize(0.020))
                    //         .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                    //         .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())
                    // ),
                    // 
                    // PPHolonomicController is the built in path following controller for holonomic
                    // drive trains
                    new PPHolonomicDriveController(
                            PATH_PLANNER_TRANSLATION_PID,
                            PATH_PLANNER_ANGLE_PID),
                    // The robot configuration
                    m_robotConfig,
                    // whether to flip directions for Red
                    () -> FieldConstants.isRedAlliance(),
                    // Reference to this subsystem to set requirements
                    this
            );

        } catch (Exception e) {
            DriverStationErrors.reportError("Failed to load PathPlanner config and configure AutoBuilder", e.getStackTrace());
        }

        // Preload PathPlanner Path finding
        // IF USING CUSTOM PATHFINDER ADD BEFORE THIS LINE
        
        CommandScheduler.getInstance().schedule(PathfindingCommand.warmupCommand());
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
    }

    /**
     * Get the path follower with events.
     *
     * @param path PathPlanner path.
     * @return {@link AutoBuilder#followPath(PathPlannerPath)} path command.
     */
    public Command followPath(PathPlannerPath path) {
        // Create a path following command using AutoBuilder. This will also trigger event markers.
        return AutoBuilder.followPath(path);
    }

    public Command pathFindToPose(Pose2d targetPose, PathConstraints constraints) {
        
        return AutoBuilder.pathfindToPose(targetPose, constraints);
    }

    public static PathPlannerPath loadPath(String pathName) {
        try {
            PathPlannerPath path = PathPlannerPath.fromPathFile(pathName);
            return path;
        } catch (Exception e) {
            DriverStationErrors.reportError(String.format("Unable to load PP path %s", pathName), true);
        }
        return null;
    }
}
