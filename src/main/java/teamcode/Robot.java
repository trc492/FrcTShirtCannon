/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode;

import java.io.File;
import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.PrintStream;
import java.util.Locale;
import java.util.Scanner;
import java.util.stream.Stream;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.UsbCamera;
import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frclib.drivebase.FrcRobotBase;
import frclib.drivebase.FrcSwerveBase;
import frclib.drivebase.FrcSwerveDrive;
import frclib.drivebase.FrcRobotBase.ImuType;
import frclib.driverio.FrcDashboard;
import frclib.driverio.FrcMatchInfo;
import frclib.driverio.FrcXboxController;
import frclib.robotcore.FrcRobot;
import frclib.sensor.FrcAHRSGyro;
import frclib.sensor.FrcPdp;
import frclib.sensor.FrcRobotBattery;
import frclib.vision.FrcPhotonVision;
import frclib.vision.FrcPhotonVision.DetectedObject;
import teamcode.indicators.LEDIndicator;
import teamcode.subsystems.Cannon;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Tilter;
import teamcode.vision.Vision;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcAutoTask;
import trclib.robotcore.TrcBuildInfo;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot.RunMode;
import trclib.sensor.TrcRobotBattery;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcTimer;
import trclib.vision.TrcVisionRelocalize;

/**
 * The Main class is configured to instantiate and automatically run this class,
 * and to call the functions corresponding to each mode, as described in the TrcRobot
 * documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main class to reflect the name change.
 */
public class Robot extends FrcRobot
{
    public enum RelocalizationMode
    {
        Disabled,
        OneShot,
        Continuous
    }   //enum RelocalizationMode

    private static final String moduleName = Robot.class.getSimpleName();
    // Global objects.
    public final TrcDbgTrace globalTracer = TrcDbgTrace.getGlobalTracer();
    public FrcDashboard dashboard;
    private TrcBuildInfo buildInfo;
    private FrcMatchInfo matchInfo;
    // Inputs.
    public FrcXboxController driverController;
    public FrcXboxController operatorController;
    // Robot Drive.
    public DriveBase robotDriveBase;
    public FrcRobotBase.RobotInfo robotInfo;
    public FrcRobotBase robotBase;
    private TrcPose2D endOfAutoRobotPose = null;
    // Sensors and indicators.
    public FrcPdp pdp;
    public TrcRobotBattery battery;
    public AnalogInput pressureSensor;
    public LEDIndicator ledIndicator;
    // Vision.
    public Vision vision;
    public boolean hasVisionPoseEstimator = false;
    private RelocalizationMode relocalizationMode = RelocalizationMode.Disabled;
    public TrcVisionRelocalize trcVisionRelocalize = null;
    // Miscellaneous
    private boolean zeroCalibrated = false;
    // Hybrid mode objects.
    public Command m_autonomousCommand;
    //
    // Other subsystems.
    //
    public Tilter tilter;
    public Cannon cannon;
    //
    // Auto Tasks.
    //

    /**
     * Constructor: Create an instance of the object.
     */
    public Robot()
    {
        super(RobotParams.Robot.ROBOT_CODEBASE);
    }   //Robot

    /**
     * This method is called when the robot is first started up and should be used for any initialization code
     * including creation and initialization of all robot hardware and subsystems.
     *
     * To create a new subsystem, follow the steps below:
     * 1. Create the new subsystem class.
     * 2. Add a switch in RobotParams.Preferences to enable/disable the subsystem.
     * 3. Create a public class variable for the new subsystem.
     * 4. Instantiate and initialize the new subsystem object in robotInit under the "Create other subsystems" section.
     * 5. Put code in FrcTeleOp to operate the subsystem if necessary (i.e. slowPeriodic/xxxButtonEvent).
     */
    @SuppressWarnings("unused")
    @Override
    public void robotInit()
    {
        // Initialize global objects.
        dashboard = FrcDashboard.getInstance();
        createTeamFolderPath();
        DataLogManager.start();
        buildInfo = TrcBuildInfo.getBuildInfo();

        // Create and initialize inputs.
        if (RobotParams.Preferences.hasDriverGameController)
        {
            driverController = new FrcXboxController(
                "DriverController", RobotParams.HwConfig.XBOX_DRIVER_CONTROLLER);
            driverController.setLeftStickInverted(false, true);
            driverController.setRightStickInverted(false, true);
        }

        if (RobotParams.Preferences.hasOperatorGameController)
        {
            operatorController = new FrcXboxController(
                "OperatorController", RobotParams.HwConfig.XBOX_OPERATOR_CONTROLLER);
            operatorController.setLeftStickInverted(false, true);
            operatorController.setRightStickInverted(false, true);
        }

        // Create and initialize DriveBase and RobotInfo. This must be done early because subsequent components may
        // require it.
        robotDriveBase = new DriveBase(this);
        robotInfo = robotDriveBase.getRobotInfo();
        robotBase = robotDriveBase.getRobotBase();

        // Create and initialize sensors and indicators.
        if (RobotParams.Preferences.usePdp)
        {
            pdp = new FrcPdp(RobotParams.HwConfig.CANID_PDP, RobotParams.HwConfig.PDP_MODULE_TYPE);
            pdp.setSwitchableChannel(false);
            battery = new FrcRobotBattery(pdp);
        }

        if (RobotParams.Preferences.usePressureSensor)
        {
            pressureSensor = new AnalogInput(RobotParams.HwConfig.AIN_PRESSURE_SENSOR);
        }

        ledIndicator =
            RobotParams.Preferences.useLED && robotInfo.ledInfos != null? new LEDIndicator(robotInfo.ledInfos): null;

        // Create and initialize Vision subsystem.
        if (RobotParams.Preferences.useVision && robotInfo.camInfos != null)
        {
            vision = new Vision(this);
            if (RobotParams.Preferences.visionRelocalizeEnabled && robotBase != null)
            {
                if (RobotParams.Preferences.useWpiLibPoseEstimator &&
                    robotBase.driveBase instanceof FrcSwerveDrive)
                {
                    ((FrcSwerveDrive) robotBase.driveBase).createPoseEstimator(vision.cam1Vision);
                    hasVisionPoseEstimator = true;
                }
                else
                {
                    trcVisionRelocalize = new TrcVisionRelocalize(100);
                }
            }

            if (RobotParams.Preferences.showCameraStream)
            {
                UsbCamera camera = CameraServer.startAutomaticCapture("DriverDisplay", 0);
                camera.setResolution(160, 120);
                camera.setFPS(10);
            }
        }

        //
        // Create and initialize other subsystems.
        //

        // If robotType is VisionOnly, the robot controller is disconnected from the robot for testing vision.
        // In this case, we should not instantiate any robot hardware.
        if (RobotParams.Preferences.robotType != DriveBase.RobotType.VisionOnly)
        {
            if (RobotParams.Preferences.useSubsystems)
            {
                // Create subsystems.
                if (RobotParams.Preferences.useTilter)
                {
                    tilter = new Tilter();
                }

                if (RobotParams.Preferences.useCannon)
                {
                    cannon = new Cannon(pressureSensor != null? this::getPressure: null);
                }

                TrcSubsystem.publishToDashboardAll();

                // Create autotasks.
            }
        }

        // Miscellaneous.
        if (pdp != null)
        {
            pdp.registerEnergyUsedForAllUnregisteredChannels();
        }
        //
        // Miscellaneous initializations.
        //

        //
        // Create Robot Modes.
        //
        setupRobotModes(new FrcTeleOp(this), new FrcAuto(this), new FrcTest(this), new FrcDisabled(this));
    }   //robotInit

    /**
     * This method is called to prepare the robot before a robot mode is about to start.
     *
     * @param runMode specifies the current run mode.
     * @param prevMode specifies the previous run mode.
     */
    @Override
    public void robotStartMode(RunMode runMode, RunMode prevMode)
    {
        // Read FMS Match info and Build info.
        matchInfo = FrcMatchInfo.getMatchInfo();
        if (runMode == RunMode.DISABLED_MODE)
        {
            if (RobotParams.Preferences.useTraceLog)
            {
                // Entering Disabled mode, close previous trace log and re-open a new trace log for the next RunMode.
                // But don't enable trace logging because we don't want to log Disabled mode.
                closeTraceLog(matchInfo, prevMode);
                openTraceLog();
            }
        }
        else
        {
            // Start trace logging.
            setTraceLogEnabled(true);
            // Start RobotDrive.
            if (robotBase != null)
            {
                robotBase.driveBase.setOdometryEnabled(true, true);
                // Set ramp rate control in TeleOp.
                if (runMode == RunMode.TELEOP_MODE && robotInfo.driveOpenLoopRampRate != null)
                {
                    for (int i = 0; i < robotBase.driveMotors.length; i++)
                    {
                        robotBase.driveMotors[i].setOpenLoopRampRate(robotInfo.driveOpenLoopRampRate);
                    }
                }

                if (runMode != RunMode.AUTO_MODE)
                {
                    if (runMode == RunMode.TELEOP_MODE && endOfAutoRobotPose != null)
                    {
                        robotBase.driveBase.setFieldPosition(endOfAutoRobotPose);
                        endOfAutoRobotPose = null;
                    }

                    if (RobotParams.Preferences.useGyroAssist)
                    {
                        robotBase.driveBase.setGyroAssistEnabled(robotBase.pidDrive.getTurnPidCtrl());
                    }
                }

                // Enable LostComm detection.
                if (dashboard.getBoolean(
                        RobotParams.Preferences.DBKEY_COMMSTATUS_MONITOR,
                        RobotParams.Preferences.useCommStatusMonitor))
                {
                    super.setCommStatusMonitorEnabled(this::commStatusCallback);
                }
            }
            // Zero calibrate it only once. Don't do it again just because we are enabling/disabling robot.
            if (!zeroCalibrated &&
                dashboard.getBoolean(
                    RobotParams.Preferences.DBKEY_SUBSYSTEM_ZEROCAL, RobotParams.Preferences.zeroCalSubsystems))
            {
                if (runMode != RunMode.AUTO_MODE)
                {
                    zeroCalibrate(null, null);
                }
            }

            if (ledIndicator != null)
            {
                ledIndicator.reset();
            }
        }
        globalTracer.traceInfo(moduleName, matchInfo.eventDate + ": ***** " + runMode + " *****");
        globalTracer.traceInfo(moduleName, "<BuildInfo " + buildInfo + " />");
    }   //robotStartMode

    /**
     * This method is called to prepare the robot right after a robot mode has been stopped.
     *
     * @param runMode specifies the current run mode.
     * @param nextMode specifies the next run mode.
     */
    @Override
    public void robotStopMode(RunMode runMode, RunMode nextMode)
    {
        // Stop everything.
        cancelAll();
        if (runMode != RunMode.DISABLED_MODE && robotBase != null)
        {
            if (runMode == RunMode.AUTO_MODE)
            {
                endOfAutoRobotPose = robotBase.driveBase.getFieldPosition();
            }
            robotBase.driveBase.setOdometryEnabled(false);
        }
        // Stop subsystems.
        if (ledIndicator != null)
        {
            ledIndicator.reset();
        }
        // Performance status report.
        if (battery != null)
        {
            double totalEnergy = battery.getTotalEnergy();
            globalTracer.traceInfo(
                moduleName, "TotalEnergy=%.3fWh (%.2f%%)",
                totalEnergy, totalEnergy * 100.0 / RobotParams.HwConfig.BATTERY_CAPACITY_WATT_HOUR);
        }

        if (runMode != RunMode.DISABLED_MODE)
        {
            printPerformanceMetrics(globalTracer);
        }
        // Stop trace logging.
        setTraceLogEnabled(false);
    }   //robotStopMode

    /**
     * This method is called periodically in the specified run mode. This is typically used to execute periodic tasks
     * that's common to all run modes.
     *
     * @param runMode specifies the current run mode.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    public void robotPeriodic(RunMode runMode, boolean slowPeriodicLoop)
    {
        if (relocalizationMode != RelocalizationMode.Disabled)
        {
            if (relocalizeRobot() && relocalizationMode == RelocalizationMode.OneShot)
            {
                relocalizationMode = RelocalizationMode.Disabled;
            }
        }

        // Runtime runtime = Runtime.getRuntime();
        // long usedMemoryMB = (runtime.totalMemory() - runtime.freeMemory()) / (1024 * 1024);
        // dashboard.putNumber("Memory/UsedMB", usedMemoryMB);

        if (slowPeriodicLoop)
        {
            checkDashboardUpdateEnabled();
            if (dashboard.getBoolean(FrcAuto.DBKEY_CHOICES_REFRESH, false))
            {
                FrcAuto.autoChoices.fetchChoices();
                dashboard.putBoolean(FrcAuto.DBKEY_CHOICES_REFRESH, false);
                globalTracer.logInfo(moduleName, "MatchInfo", FrcMatchInfo.getMatchInfo().toString());
                globalTracer.logInfo(moduleName, "AutoChoices", FrcAuto.autoChoices.toString());
            }
        }

        if (RobotParams.Preferences.hybridMode)
        {
            // Runs the Command Based Scheduler. This is responsible for polling buttons, adding newly-scheduled
            // commands, running already-scheduled commands, removing finished or interrupted commands, and running
            // subsystem periodic() methods.  This must be called from the robot's periodic block in order for anything
            // in the Command-based framework to work.
            CommandScheduler.getInstance().run();
        }
    }   //robotPeriodic

    /**
     * This method is called periodically to check the Dashboard switch for enabling/disabling Dashboard update.
     */
    private void checkDashboardUpdateEnabled()
    {
        boolean updateDashboard = dashboard.getBoolean(
            RobotParams.Preferences.DBKEY_UPDATE_DASHBOARD, RobotParams.Preferences.updateDashboard);
        boolean updateEnabled = dashboard.isDashboardUpdateEnabled();

        if (!updateEnabled && updateDashboard)
        {
            dashboard.enableDashboardUpdate(1, true);
        }
        else if (updateEnabled && !updateDashboard)
        {
            dashboard.disableDashboardUpdate();
        }
    }   //checkDashboardUpdateEnabled

    /**
     * This method is called to cancel all pending operations and release the ownership of all subsystems.
     */
    public void cancelAll()
    {
        globalTracer.traceInfo(moduleName, "Cancel all operations.");
        if (RobotParams.Preferences.hybridMode)
        {
            // Cancels all running commands at the start of test mode.
            CommandScheduler.getInstance().cancelAll();
        }
        // Cancel auto tasks.
        TrcAutoTask.cancelAllTasks();
        // Cancel subsystems.
        if (robotBase != null) robotBase.cancel();
        TrcSubsystem.cancelAll();
    }   //cancelAll

    /**
     * This method zero calibrates all subsystems.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        globalTracer.traceInfo(moduleName, "Zero calibrate all subsystems.");
        TrcSubsystem.zeroCalibrateAll(owner, completionEvent);
        zeroCalibrated = true;
    }   //zeroCalibrate

    /**
     * This method retracts all appendages for robot high speed traveling.
     */
    public void turtle()
    {
        globalTracer.traceInfo(moduleName, "Turtle mode.");
        TrcSubsystem.resetStateAll();
    }   //turtle

    /**
     * This method creates and opens the trace log with the file name derived from the given match info.
     * Note that the trace log is disabled after it is opened. The caller must explicitly call setTraceLogEnabled
     * to enable/disable it.
     */
    public void openTraceLog()
    {
        if (!TrcDbgTrace.isTraceLogOpened())
        {
            TrcDbgTrace.openTraceLog(RobotParams.Robot.teamFolderPath + RobotParams.Robot.LOG_FOLDER_NAME, null);
        }
    }   //openTraceLog

    /**
     * This method closes the trace log if it was opened.
     *
     * @param matchInfo specifies the match info from which the trace log file name is derived.
     * @param prevRunMode specifies the previous run mode as the file name suffix.
     */
    public void closeTraceLog(FrcMatchInfo matchInfo, RunMode prevRunMode)
    {
        if (TrcDbgTrace.isTraceLogOpened())
        {
            if (prevRunMode == RunMode.INVALID_MODE)
            {
                TrcDbgTrace.deleteTraceLog();
            }
            else
            {
                String fileName = matchInfo.eventName != null?
                    String.format(
                        Locale.US, "%s_%s%03d_%s",
                        matchInfo.eventName, matchInfo.matchType, matchInfo.matchNumber, prevRunMode.name()):
                    prevRunMode.name();

                TrcDbgTrace.closeTraceLog(TrcTimer.getCurrentTimeString() + "!" + fileName);
            }
        }
    }   //closeTraceLog

    /**
     * This method enables/disables the trace log.
     *
     * @param enabled specifies true to enable trace log, false to disable.
     */
    public void setTraceLogEnabled(boolean enabled)
    {
        if (TrcDbgTrace.isTraceLogOpened())
        {
            TrcDbgTrace.setTraceLogEnabled(enabled);
        }
    }   //setTraceLogEnabled

    /**
     * This method checks if the team folder exists. If not, it will try creating the team folder in the VOL_PATH.
     * If VOL_PATH doesn't exist, it will create the team folder in the DEF_VOL_PATH.
     */
    public void createTeamFolderPath()
    {
        if (!new File(RobotParams.Robot.teamFolderPath).exists())
        {
            String volPath = new File(RobotParams.Robot.VOL_PATH).exists()?
                RobotParams.Robot.VOL_PATH: RobotParams.Robot.DEF_VOL_PATH;
            String teamFolderPath = volPath + RobotParams.Robot.TEAM_FOLDER_NAME;
            File teamFolder = new File(teamFolderPath);

            if (!teamFolder.exists())
            {
                teamFolder.mkdir();
            }
            RobotParams.Robot.teamFolderPath = teamFolderPath;
        }
    }   //createTeamFolderPath

    /**
     * This method relocalizes the robot using vision.
     *
     * @return true if vision sees AprilTag and relocalize successfully, false otherwise.
     */
    public boolean relocalizeRobot()
    {
        boolean seenAprilTag = false;

        if (vision != null &&
            dashboard.getBoolean(Vision.DBKEY_RELOCALIZE, RobotParams.Preferences.visionRelocalizeEnabled))
        {
            if (hasVisionPoseEstimator)
            {
                FrcSwerveDrive swerveDrive = (FrcSwerveDrive) robotBase.driveBase;
                seenAprilTag = swerveDrive.visionUpdate();
            }
            else if (trcVisionRelocalize != null)
            {
                TrcPose2D robotPose = robotBase.driveBase.getFieldPosition();
                double fpgaTime = Timer.getFPGATimestamp();
                trcVisionRelocalize.addTimedPose(fpgaTime, robotPose);
                DetectedObject aprilTagObj = vision.getBestDetectedAprilTag(null, null);

                if (aprilTagObj != null)
                {
                    seenAprilTag = true;
                    TrcPose2D robotVel = robotBase.driveBase.getRobotVelocity();
                    TrcPose2D relocalizedPose =
                        Math.hypot(robotVel.x, robotVel.y) > 0.01 || Math.abs(robotVel.angle) > 1.0?
                            trcVisionRelocalize.getRelocalizedPose(
                                aprilTagObj.timestamp, aprilTagObj.robotPose, robotPose):
                            aprilTagObj.robotPose;

                    robotBase.driveBase.setFieldPosition(relocalizedPose);
                    globalTracer.traceDebug(
                        moduleName,
                        "VisionRelocalize: Time=%.6f, Relocalize %s->%s, VisionPose[%d](time=%.6f, pose=%s)",
                        fpgaTime, robotPose, relocalizedPose, aprilTagObj.target.getFiducialId(),
                        aprilTagObj.timestamp, aprilTagObj.robotPose);
                }
            }

            if (ledIndicator != null)
            {
                ledIndicator.setStatusPatternState(LEDIndicator.APRILTAG_FOUND, seenAprilTag);
            }
        }

        return seenAprilTag;
    }   //relocalizeRobot

    /**
     * This method sets the relocalization mode.
     *
     * @param relocalizationMode specifies the relocalization mode.
     */
    public void setRelocalizationMode(RelocalizationMode relocalizationMode)
    {
        globalTracer.traceInfo(moduleName, "setRelocalizationMode to " + relocalizationMode);
        this.relocalizationMode = relocalizationMode;
    }   //setRelocalizationMode

    /**
     * This method retrieves the field zero compass heading from the calibration data file.
     *
     * @return calibration data of field zero compass heading.
     */
    private Double getFieldZeroCompassHeading()
    {
        try (Scanner in = new Scanner(
            new FileReader(RobotParams.Robot.teamFolderPath + RobotParams.Robot.FIELD_ZERO_CAL_FILE_NAME)))
        {
            return in.nextDouble();
        }
        catch (Exception e)
        {
            globalTracer.traceWarn(moduleName, "FieldZeroHeading file not found.");
            return null;
        }
    }   //getFieldZeroHeading

    /**
     * This method saves the compass heading value when the robot is facing field zero.
     */
    public void saveFieldZeroCompassHeading()
    {
        if (robotBase != null && robotBase.imu != null && robotInfo.imuType == ImuType.NavX)
        {
            try (PrintStream out = new PrintStream(
                new FileOutputStream(RobotParams.Robot.teamFolderPath + RobotParams.Robot.FIELD_ZERO_CAL_FILE_NAME)))
            {
                double fieldZeroHeading = ((FrcAHRSGyro) robotBase.imu).ahrs.getCompassHeading();

                out.println(fieldZeroHeading);
                out.close();
                globalTracer.traceInfo(moduleName, "FieldZeroCompassHeading=" + fieldZeroHeading);
            }
            catch (FileNotFoundException e)
            {
                e.printStackTrace();
            }
        }
    }   //saveFieldZeroCompassHeading

    /**
     * This method sets the robot's absolute field position. This is typically called at the beginning of a match for
     * robot localization. The provided pose should be the robot's starting position. If null, it will try to get the
     * robot start pose from the auto choices on the dashboard. Optionally, the caller can set useCompassHeading to
     * true for using compass heading to determine the true robot heading. This only works if the robot has been
     * calibrated on the competition field for its field zero position.
     * Note: if reading the field zero calibration file failed, it will behave as if useCompassHeading is false.
     *
     * @param pose speicifies the robot's starting position on the field.
     * @param useCompassHeading specifies true to use compass to determine the robot's true heading, false otherwise.
     */
    public void setFieldPosition(TrcPose2D pose, boolean useCompassHeading)
    {
        TrcPose2D robotPose = pose.clone();

        if (useCompassHeading && robotBase.imu != null && robotInfo.imuType == ImuType.NavX)
        {
            Double fieldZero = getFieldZeroCompassHeading();

            if (fieldZero != null)
            {
                robotPose.angle = ((FrcAHRSGyro) robotBase.imu).ahrs.getCompassHeading() - fieldZero;
            }
        }

        robotBase.driveBase.setFieldPosition(robotPose);
    }   //setFieldPosition

    /**
     * This method sets the robot's absolute field position. This is typically called at the beginning of a match for
     * robot localization. The provided pose should be the robot's starting position. If null, it will try to get the
     * robot start pose from the auto choices on the dashboard. Optionally, the caller can set  useCompassHeading to
     * true for using compass heading to determine the true robot heading. This only works if the robot has been
     * calibrated on the competition field for its field zero position.
     * Note: if reading the field zero calibration file failed, it will behave as if useCompassHeading is false.
     *
     * @param useCompassHeading specifies true to use compass to determine the robot's true heading, false otherwise.
     */
    public void setFieldPosition(boolean useCompassHeading)
    {
        setFieldPosition(null, useCompassHeading);
    }   //setFieldPosition

    /**
     * This method sets the robot's starting position according to the autonomous choices.
     *
     * @params specifies the autoChoices object to select the robot starting position.
     */
    public void setRobotStartPosition(FrcAuto.AutoChoices autoChoices)
    {
        int startPosIndex = FrcAuto.autoChoices.startPos.value;
        TrcPose2D robotPose = adjustPoseByAlliance(
            FrcAuto.autoChoices.alliance, RobotParams.Game.startPoses[startPosIndex]);
        setFieldPosition(robotPose, false);
    }   //setRobotStartPosition

    /**
     * This method uses the detect AprilTag to relocalize the robot's position.
     *
     * @param aprilTagObj specifies the detected AprilTag object to be used for relocalization.
     * @param inMotion specifies true if the robot is in motion, false if the robot is still.
     * @return true if relocalization is successful, false otherwise.
     */
    public boolean relocalizeRobotByAprilTag(FrcPhotonVision.DetectedObject aprilTagObj, boolean inMotion)
    {
        boolean success = false;

        if (aprilTagObj.robotPose != null)
        {
            TrcPose2D relocalizedPose;
            if (trcVisionRelocalize != null && inMotion)
            {
                double fpgaTime = Timer.getFPGATimestamp();
                TrcPose2D robotPose = robotBase.driveBase.getFieldPosition();
                relocalizedPose =
                    trcVisionRelocalize.getRelocalizedPose(aprilTagObj.timestamp, aprilTagObj.robotPose, robotPose);
                globalTracer.traceInfo(
                    moduleName,
                    ">>>>> VisionRelocalize: Time=%.6f, Before=%s, After=%s, VisionPose[%d](time=%.6f, pose=%s)",
                    fpgaTime, robotPose, relocalizedPose, aprilTagObj.target.getFiducialId(), aprilTagObj.timestamp,
                    aprilTagObj.robotPose);
            }
            else
            {
                relocalizedPose = aprilTagObj.robotPose;
                globalTracer.traceInfo(
                    moduleName,
                    ">>>>> VisionRelocalize: Before=%s, After=%s",
                    robotBase.driveBase.getFieldPosition(), aprilTagObj.robotPose);
            }
            robotBase.driveBase.setFieldPosition(relocalizedPose);
            success = true;
        }
        else
        {
            globalTracer.traceInfo(moduleName, ">>>>> Fail to re-localize: AprilTag not found.");
        }

        return success;
    }   //relocalizeRobotByAprilTag

    /**
     * This method is called when Comm Status changes state. This is an indication of losing or regaining comm.
     *
     * @param context specifies true for comm connected, false for comm disconnected.
     * @param canceled specifies true if callback is canceled.
     */
    private void commStatusCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            Boolean commStatus = (Boolean) context;

            if (!commStatus)
            {
                // We lost comm, do emergency shutdown to prevent damage.
                if (robotBase != null && robotBase instanceof FrcSwerveBase)
                {
                    ((FrcSwerveBase) robotBase).setXModeEnabled(null, true);
                    globalTracer.traceInfo(moduleName, "***** Putting robot in X-Mode. *****");
                    cancelAll();
                }
            }
        }
    }   //commStatusCallback

    /**
     * This method adjusts the given pose in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param x specifies x position in the blue alliance.
     * @param y specifies y position in the blue alliance.
     * @param heading specifies heading in the blue alliance.
     * @return pose adjusted to be in the specified alliance.
     */
    public TrcPose2D adjustPoseByAlliance(Alliance alliance, double x, double y, double heading)
    {
        TrcPose2D newPose = new TrcPose2D(x, y, heading);

        if (alliance == Alliance.Red)
        {
            // Translate blue alliance pose to red alliance pose.
            if (RobotParams.Game.mirroredField)
            {
                // Mirrored field.
                double angleDelta = (newPose.angle - 90.0)*2.0;
                newPose.angle -= angleDelta;
                newPose.y = RobotParams.Game.fieldLength - newPose.y;
            }
            else
            {
                // Symmetrical field.
                newPose.x = -RobotParams.Game.fieldWidth - newPose.x;
                newPose.y = RobotParams.Game.fieldLength - newPose.y;
                newPose.angle = (newPose.angle + 180.0) % 360.0;
            }
        }

        return newPose;
    }   //adjustPoseByAlliance

    /**
     * This method adjusts the given pose in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param pose specifies pose in the blue alliance.
     * @return pose adjusted to be in the specified alliance.
     */
    public TrcPose2D adjustPoseByAlliance(Alliance alliance, TrcPose2D pose)
    {
        return adjustPoseByAlliance(alliance, pose.x, pose.y, pose.angle);
    }   //adjustPoseByAlliance

    /**
     * This method adjusts the array of poses in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param poses specifies an array of poses in the blue alliance.
     * @return pose adjusted to be in the specified alliance.
     */
    public TrcPose2D[] adjustPathByAlliance(Alliance alliance, TrcPose2D... poses)
    {
        return Stream.of(poses)
                     .map(pose -> adjustPoseByAlliance(alliance, pose))
                     .toArray(TrcPose2D[]::new);
    }   //adjustPathByAlliance

    /**
     * This method adjusts the given pose by the given x and y offsets.
     *
     * @param pose specifies the pose that needs adjustment.
     * @param xOffset specifies the x offset.
     * @param yOffset specifies the y offset.
     * @return adjusted pose.
     */
    public TrcPose2D adjustPoseByOffset(TrcPose2D pose, double xOffset, double yOffset)
    {
        return pose.addRelativePose(new TrcPose2D(xOffset, yOffset, 0.0));
    }   //adjustPoseByOffset

    //
    // Getters for sensor data.
    //

    /**
     * This method returns the pressure value from the pressure sensor.
     *
     * @return pressure value.
     */
    public double getPressure()
    {
        return pressureSensor != null? (pressureSensor.getVoltage() - 0.5) * 50.0: 0.0;
    }   //getPressure

}   //class Robot
