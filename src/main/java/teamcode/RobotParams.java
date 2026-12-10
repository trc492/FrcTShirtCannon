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

import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import frclib.robotcore.FrcField;
import teamcode.subsystems.DriveBase.RobotType;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDbgTrace;

/**
 * This class contains robot constants and parameters.
 */
public class RobotParams
{
    /**
     * This class contains robot preferences. It enables/disables various robot features. This is especially useful
     * during robot development where some subsystems may not be available or ready yet. By disabling unavailable
     * subsystems, one can test the rest of the robot without the fear of code crashing when some subsystems are not
     * found.
     */
    public static class Preferences
    {
        private static final String DBKEY_PREFIX                = "Preferences/";
        public static final String DBKEY_COMMSTATUS_MONITOR     = DBKEY_PREFIX + "CommStatusMonitor";   //Boolean
        public static final String DBKEY_SUBSYSTEM_ZEROCAL      = DBKEY_PREFIX + "SubsystemZeroCal";    //Boolean
        public static final String DBKEY_UPDATE_DASHBOARD       = DBKEY_PREFIX + "UpdateDashboard";     //Boolean

        // Global config
        public static final RobotType robotType                 = RobotType.DifferentialRobot;
        public static final boolean inCompetition               = false;
        public static final boolean hybridMode                  = false;
        public static final boolean useTraceLog                 = true;
        public static final boolean useLoopPerformanceMonitor   = true;
        public static final boolean useCommStatusMonitor        = false;
        // Sensors and Indicators
        public static final boolean usePdp                      = false;
        public static final boolean usePressureSensor           = false;
        // Driver feedback
        // Status Update: Dashboard Update may affect robot loop time, don't do it when in competition.
        public static final boolean updateDashboard             = !inCompetition;   // Start up default value.
        public static final boolean useLED                      = true;
        public static final boolean useRumble                   = false;
        public static final boolean hasDriverGameController     = true;
        public static final boolean hasOperatorGameController   = false;
        // Vision
        public static final boolean useVision                   = false;
        public static final boolean showCameraStream            = false;
        public static final boolean visionRelocalizeEnabled     = true;
        public static final boolean useWpiLibPoseEstimator      = true;
        // Subsystem Switches
        public static final boolean useSubsystems               = true;
        public static final boolean zeroCalSubsystems           = false;
        public static final String testSubsystemName            = null;
        // Drive Base Subsystem
        public static final boolean useDriveBase                = true;
        public static final boolean useGyroAssist               = false;
        // Other Subsystems
        public static final boolean useTilter                   = true;
        public static final boolean showTilterStatus            = true;
        public static final boolean useCannon                   = true;
        public static final boolean showCannonStatus            = true;
        // Auto Tasks
    }   //class Preferences

    /**
     * This class contains the Robot Hardware Configurations.
     */
    public static class HwConfig
    {
        // Joystick ports.
        public static final int XBOX_DRIVER_CONTROLLER          = 0;
        public static final int XBOX_OPERATOR_CONTROLLER        = 1;
        // CAN Bus Names
        public static final String CANBUS_CANIVORE              = "CANivore_CanBus";
        // CAN IDs.
        public static final int CANID_PDP                       = 31;
        public static final int CANID_PCM                       = 30;
        public static final int CANID_PIGEON2                   = 10;
        // Drive Motor CAN IDs.
        public static final int CANID_FLDRIVE_MOTOR             = 3;    //Orange
        public static final int CANID_FRDRIVE_MOTOR             = 4;    //Yellow
        public static final int CANID_BLDRIVE_MOTOR             = 5;    //Green
        public static final int CANID_BRDRIVE_MOTOR             = 6;    //Blue
        // Swerve CAN IDs.
        public static final int CANID_FLSTEER_MOTOR             = 13;   //Orange
        public static final int CANID_FRSTEER_MOTOR             = 14;   //Yellow
        public static final int CANID_BLSTEER_MOTOR             = 15;   //Green
        public static final int CANID_BRSTEER_MOTOR             = 16;   //Blue
        public static final int CANID_FLSTEER_ENCODER           = 23;   //Orange
        public static final int CANID_FRSTEER_ENCODER           = 24;   //Yellow
        public static final int CANID_BLSTEER_ENCODER           = 25;   //Green
        public static final int CANID_BRSTEER_ENCODER           = 26;   //Blue
        // Subsystem CAN IDs.
        public static final int CANID_TILTER_MOTOR              = 7;

        // Analog Input ports.
        public static final int AIN_ULTRASONIC                  = 0;
        public static final int AIN_PRESSURE_SENSOR             = 3;

        // Digital Input/Output ports.
        public static final int DIN_TILTER_UPPER_LIMIT          = 4;
        public static final int DIN_TILTER_LOWER_LIMIT          = 5;

        // PWM channels.
        public static final int NUM_LEDS                        = 60;
        public static final int PWM_CHANNEL_LED                 = 9;

        // Relay channels.
        public static final int RELAY_LEFT_CANNON               = 0;
        public static final int RELAY_MID_CANNON                = 1;
        public static final int RELAY_RIGHT_CANNON              = 2;

        // Pneumatic channels.

        // PDP Channels.
        // Drive Base PDP Channels.
        public static final ModuleType PDP_MODULE_TYPE          = ModuleType.kRev;

        public static final double BATTERY_CAPACITY_WATT_HOUR   = 18.0*12.0;

        // Ultrasonic sensors.
        // public static final double SONAR_INCHES_PER_VOLT        = 1.0/0.0098; //9.8mV per inch
        // public static final double SONAR_ERROR_THRESHOLD        = 50.0; //value should not jump 50-in per time slice.
    }   //class HwConfig

    /**
     * This class contains Robot parameters.
     */
    public static class Robot
    {
        public static final String VOL_PATH                     = "/u";
        public static final String DEF_VOL_PATH                 = "/home/lvuser";
        public static final String TEAM_FOLDER_NAME             = "/trc492";
        public static String teamFolderPath                     = VOL_PATH + TEAM_FOLDER_NAME;
        public static final String LOG_FOLDER_NAME              = "/tracelogs";
        public static final String STEER_ZERO_CAL_FILE_NAME     = "/SteerZeroCalibration.txt";
        public static final String FIELD_ZERO_CAL_FILE_NAME     = "/FieldZeroCalibration.txt";
        public static final String ROBOT_CODEBASE               = "TShirtCannon";
        public static final double ROBOT_WIDTH                  = 34.5;     // Frame dimensions, including bumpers.
        public static final double ROBOT_LENGTH                 = 37.0;     // Frame dimensions, including bumpers.
    }   //class Robot

    /**
     * This class contains season specific game element information.
     */
    public static class Game
    {
        //
        // Game elapsed times.
        //
        public static final double AUTONOMOUS_PERIOD            = 15.0;     // in seconds
        public static final double TELEOP_PERIOD                = 135.0;    // in seconds
        public static final double ENDGAME_THRESHOLD            = 20.0;     // in seconds
        //
        // Field configuration and dimensions in inches.
        //
        public static final boolean mirroredField               = false;
        public static final double fieldWidth                   = FrcField.getFieldWidth();     //317.69
        public static final double fieldLength                  = FrcField.getFieldLength();    //651.22
        public static final double halfFieldWidth               = fieldWidth / 2.0;             //158.845
        public static final double halfFieldLength              = fieldLength / 2.0;            //325.61
        //
        // AprilTag locations.
        //
        private static TrcPose2D[] getAprilTagFieldPoses()
        {
            TrcPose2D[] poses = new TrcPose2D[32];

            for (int i = 0; i < poses.length; i++)
            {
                poses[i] = FrcField.getAprilTagFieldPose(i + 1);
                TrcDbgTrace.globalTraceDebug("AprilTagPoses", "[%d] %s", i, poses[i]);
            }

            return poses;
        }   //getAprilTagFieldPoses

        public static final TrcPose2D[] aprilTagFieldPoses      = getAprilTagFieldPoses();
        //
        // Robot starting locations.
        //
        public static final double STARTPOS_BLUE_Y              = Robot.ROBOT_LENGTH / 2.0;
        public static final double STARTPOS_RED_Y               = Game.fieldLength - STARTPOS_BLUE_Y;
        public static final double STARTPOS_1_X                 = -42.19;
        public static final double STARTPOS_2_X                 = -108.19;
        public static final double STARTPOS_3_X                 = -174.19;
        public static final TrcPose2D STARTPOS_BLUE_1           = new TrcPose2D(STARTPOS_1_X, STARTPOS_BLUE_Y, 180.0);
        public static final TrcPose2D STARTPOS_BLUE_2           = new TrcPose2D(STARTPOS_2_X, STARTPOS_BLUE_Y, 180.0);
        public static final TrcPose2D STARTPOS_BLUE_3           = new TrcPose2D(STARTPOS_3_X, STARTPOS_BLUE_Y, 180.0);
        public static final TrcPose2D STARTPOS_RED_1            = new TrcPose2D(STARTPOS_1_X, STARTPOS_RED_Y, 0.0);
        public static final TrcPose2D STARTPOS_RED_2            = new TrcPose2D(STARTPOS_2_X, STARTPOS_RED_Y, 0.0);
        public static final TrcPose2D STARTPOS_RED_3            = new TrcPose2D(STARTPOS_3_X, STARTPOS_RED_Y, 0.0);
        public static final TrcPose2D[] startPoses              =
        {
            STARTPOS_BLUE_1, STARTPOS_BLUE_2, STARTPOS_BLUE_3
        };
        //
        // Game element locations.
        //
    }   //class Game

}   //class RobotParams
