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

package teamcode.subsystems;

import frclib.driverio.FrcDashboard;
import frclib.motor.FrcCANTalonSRX;
import frclib.motor.FrcMotorActuator;
import frclib.motor.FrcMotorActuator.MotorType;
import teamcode.FrcTest;
import teamcode.RobotParams;
import trclib.dataprocessor.TrcUtil;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements the Tilter subsystem that tilts the cannon barrels. It is driven by a TalonSRX with a CTRE Mag
 * Encoder and lower and upper limit switches connected to the TalonSRX.
 */
public class Tilter extends TrcSubsystem<Tilter.Action>
{
    public static final String SUBSYSTEM_NAME = "Tilter";
    // Tilter has absolute encoder, so no need for zero calibration.
    public static final boolean NEED_ZERO_CAL = false;

    private static final String DBKEY_PREFIX = SUBSYSTEM_NAME + "/";
    private static final String DBKEY_SHOW_STATUS = DBKEY_PREFIX + "ShowStatus";                //Boolean
    private static final String DBKEY_POWER = DBKEY_PREFIX + "Power";                           //Number
    private static final String DBKEY_CURRENT = DBKEY_PREFIX + "Current";                       //Number
    private static final String DBKEY_POS = DBKEY_PREFIX + "Position";                          //Number
    private static final String DBKEY_TARGET = DBKEY_PREFIX + "Target";                         //Number
    private static final String DBKEY_ENCODER_COUNTS = DBKEY_PREFIX + "EncoderCounts";          //Number
    private static final String DBKEY_LOWER_LIMIT_ACTIVE = DBKEY_PREFIX + "LowerLimitActive";   //Boolean
    private static final String DBKEY_UPPER_LIMIT_ACTIVE = DBKEY_PREFIX + "UpperLimitActive";   //Boolean

    public static final class Params
    {
        public static final MotorType MOTOR_TYPE                = MotorType.CanTalonSrx;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_MODE_ENABLED    = true;

        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".motor";
        public static final int MOTOR_CANID                     = RobotParams.HwConfig.CANID_TILTER_MOTOR;
        public static final boolean MOTOR_INVERTED              = true;
        public static final boolean ENCODER_INVERTED            = true;
        public static final boolean LIMIT_SWITCHES_NORMALLY_CLOSED = false;

        public static final double PID_KP                       = 0.5;
        public static final double PID_KI                       = 0.0;
        public static final double PID_KD                       = 0.0;
        public static final double PID_KF                       = 0.0;
        public static final double PID_IZONE                    = 0.0;
        public static final double PID_TOLERANCE                = 1.0;
        public static final boolean USE_SOFTWARE_PID            = true;
        public static final TrcMotor.PidParams posPidParams     =
            new TrcMotor.PidParams()
                .setPidCoefficients(PID_KP, PID_KI, PID_KD, PID_KF, PID_IZONE)
                .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID);

        // CTRE Mag Encoder: absolute (pulse width) reading is 0-4095 per revolution. At startup, the quadrature
        // counter is synced to the absolute reading, so the tilter needs no zero calibration.
        // ABS_RANGE_LOW/HIGH are the absolute readings at the two ends of tilter travel. If the reading wraps from 4095
        // to 0 within the travel, set ABS_CROSS_ZERO to true.
        public static final int ABS_RANGE_LOW                   = 0;     //TODO: need to determine
        public static final int ABS_RANGE_HIGH                  = 4095;  //TODO: need to determine
        public static final boolean ABS_CROSS_ZERO              = false; //TODO: need to verify
        public static final double ENCODER_CPR                  = 4096.0;
        // Encoder revolutions per tilter revolution. For the absolute reading to be unique, the whole tilter travel
        // must be less than one encoder revolution.
        public static final double GEAR_RATIO                   = 1.0;
        // Talon sensor counts decrease as the tilt angle increases.
        public static final double DEG_PER_COUNT                = -360.0 / (ENCODER_CPR * GEAR_RATIO);
        public static final double ENC_ZERO_OFFSET              = 0.0;  //TODO: need to determine (encoder counts)
        public static final double POS_OFFSET                   = 0.0;  //TODO: need to determine (degrees)
        // Position range and presets in degrees.
        // Per Eric (12/18): 45 degrees is the max range and 30 degrees is for shop testing without hitting the ceiling.
        // TODO: MIN_POS and the zero reference are placeholders until ENC_ZERO_OFFSET/POS_OFFSET are measured on the
        // robot (the angle reference must match what the mechanical team means by "45 degrees").
        public static final double MIN_POS                      = 0.0;  //TODO: need to determine (degrees)
        public static final double SHOP_POS                     = 30.0; // Shop testing without hitting the ceiling.
        public static final double MAX_POS                      = 45.0; //TODO: need to verify on robot (degrees)
        public static final double POS_PRESET_TOLERANCE         = 2.0;
        // The tilter travel is less than one encoder revolution, so the presets must be within MIN_POS and MAX_POS.
        public static final double[] posPresets                 = {MIN_POS, SHOP_POS, MAX_POS};
        public static final double POWER_LIMIT                  = 0.3;
        // Talon supply current limit. The tilter current is expected to rise as the barrels tilt up (COG shift and
        // bungee cords stretching). Benchmark it with the Tilter/Current dashboard key and adjust.
        // TODO: placeholder values until the current draw is benchmarked across the range of travel.
        public static final double CURRENT_LIMIT                = 10.0; // holding current in amps
        public static final double CURRENT_TRIGGER_THRESHOLD    = 15.0; // amps that must be exceeded to start limiting
        public static final double CURRENT_TRIGGER_TIME         = 0.5;  // in seconds
    }   //class Params

    public enum Action
    {
        PresetUp,
        PresetDown
    }   //enum Action

    private final FrcDashboard dashboard;
    private final TrcMotor motor;
    private String tuneSubsystemName = null;

    /**
     * Constructor: Creates an instance of the object.
     */
    public Tilter()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        dashboard = FrcDashboard.getInstance();
        FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                Params.MOTOR_NAME, Params.MOTOR_TYPE, Params.MOTOR_INVERTED, Params.MOTOR_VOLTCOMP_ENABLED,
                Params.MOTOR_BRAKE_MODE_ENABLED, Params.MOTOR_CANID, null, null)
            .setPositionScaleAndOffset(Params.DEG_PER_COUNT, Params.POS_OFFSET, Params.ENC_ZERO_OFFSET)
            .setPositionPresets(Params.POS_PRESET_TOLERANCE, Params.posPresets);

        motor = new FrcMotorActuator(motorParams).getMotor();
        if (motor instanceof FrcCANTalonSRX)
        {
            FrcCANTalonSRX talonSrx = (FrcCANTalonSRX) motor;
            // Sync the quadrature counter to the Mag Encoder absolute position and select it as the feedback sensor.
            // The actuator builder applies the encoder offset.
            talonSrx.setAbsoluteZeroOffset(Params.ABS_RANGE_LOW, Params.ABS_RANGE_HIGH, Params.ABS_CROSS_ZERO, 0);
            talonSrx.setCurrentLimit(
                Params.CURRENT_LIMIT, Params.CURRENT_TRIGGER_THRESHOLD, Params.CURRENT_TRIGGER_TIME);
        }
        // Up is negative Talon output (reverse input), and down is positive Talon output (forward input).
        motor.setLimitSwitchesSwapped(true);
        // Phoenix 5 configures the Talon feedback connector and updates the polarity used by the dashboard.
        motor.setLowerLimitSwitchInverted(Params.LIMIT_SWITCHES_NORMALLY_CLOSED);
        motor.setUpperLimitSwitchInverted(Params.LIMIT_SWITCHES_NORMALLY_CLOSED);
        motor.setPositionSensorInverted(Params.ENCODER_INVERTED);
        motor.setPositionPidParameters(Params.posPidParams, null);
        if (Params.USE_SOFTWARE_PID)
        {
            // A higher angle target requires negative Talon output.
            motor.getPositionPidController().setInverted(true);
        }
        // TODO: Enable soft limits after the encoder scale and offsets are determined. TalonSRX enforces them natively
        // in all control modes (even manual override), so wrong values will lock up the tilter.
        // motor.setSoftPositionLimits(Params.MIN_POS, Params.MAX_POS, true);
    }   //Tilter

    /**
     * This method returns the tilter motor.
     *
     * @return tilter motor.
     */
    public TrcMotor getMotor()
    {
        return motor;
    }   //getMotor

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations and stops the tilter motor.
     */
    @Override
    public void cancel()
    {
        motor.cancel();
    }   //cancel

    /**
     * This method starts zero calibrate of the subsystem.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when zero calibration is done, can be null.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        // Tilter has an absolute encoder, so it never needs zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        motor.setPosition(Params.MIN_POS, true, Params.POWER_LIMIT);
    }   //resetState

    /**
     * This method is called when gamepad analog control is operated on the subsystem.
     *
     * @param altFunc specifies whether the alternate function button is held. Both trigger modes use direct power.
     * @param inputs specifies the tilter power (inputs[0]).
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        motor.setPower(-TrcUtil.clipRange(inputs[0]) * Params.POWER_LIMIT);
    }   //subsystemControl

    /**
     * This method is called to perform a subsystem action.
     *
     * @param action specifies the action to perform.
     * @param context specifies the action context, can be null.
     */
    @Override
    public void subsystemAction(Action action, Object context)
    {
        switch (action)
        {
            case PresetUp:
                motor.presetPositionUp(null, Params.POWER_LIMIT);
                break;

            case PresetDown:
                motor.presetPositionDown(null, Params.POWER_LIMIT);
                break;

            default:
                break;
        }
    }   //subsystemAction

    /**
     * This method is called to perform the subsystem tune action.
     *
     * @param action specifies the subsystem tune action to perform.
     * @param tuneSubsystemName specifies the subsystem object to tune.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneSubsystemName)
    {
        Double target = null;

        if (tuneSubsystemName.equalsIgnoreCase(Params.MOTOR_NAME))
        {
            target = action == TuneAction.SetNextTuneTargetUp?
                motor.presetPositionUp(null, Params.POWER_LIMIT):
                motor.presetPositionDown(null, Params.POWER_LIMIT);
            motor.tracer.traceInfo(
                instanceName, "Tune %s: action=%s, target=%.3f", tuneSubsystemName, action, target);
        }
    }   //tuneSubsystem

    /**
     * This method publishes the subsystem dashboard keys.
     */
    @Override
    public void publishToDashboard()
    {
        dashboard.refreshKey(DBKEY_SHOW_STATUS, RobotParams.Preferences.showTilterStatus);
        dashboard.refreshKey(DBKEY_POWER, 0.0);
        dashboard.refreshKey(DBKEY_CURRENT, 0.0);
        dashboard.refreshKey(DBKEY_POS, 0.0);
        dashboard.refreshKey(DBKEY_TARGET, 0.0);
        dashboard.refreshKey(DBKEY_ENCODER_COUNTS, 0.0);
        dashboard.refreshKey(DBKEY_LOWER_LIMIT_ACTIVE, false);
        dashboard.refreshKey(DBKEY_UPPER_LIMIT_ACTIVE, false);
    }   //publishToDashboard

    /**
     * This method updates the dashboard with the subsystem status.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    @Override
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        if (slowLoop && dashboard.getBoolean(DBKEY_SHOW_STATUS, RobotParams.Preferences.showTilterStatus))
        {
            dashboard.putNumber(DBKEY_POWER, motor.getPower());
            dashboard.putNumber(DBKEY_CURRENT, motor.getCurrent());
            dashboard.putNumber(DBKEY_POS, motor.getPosition());
            dashboard.putNumber(DBKEY_TARGET, motor.getPidTarget());
            dashboard.putNumber(DBKEY_ENCODER_COUNTS, motor.getMotorPosition());
            dashboard.putBoolean(DBKEY_LOWER_LIMIT_ACTIVE, motor.isLowerLimitSwitchActive());
            dashboard.putBoolean(DBKEY_UPPER_LIMIT_ACTIVE, motor.isUpperLimitSwitchActive());
        }

        // The following entries need to be updated at fast rate for plotting graphs.
        if (tuneSubsystemName != null)
        {
            if (tuneSubsystemName.equalsIgnoreCase(Params.MOTOR_NAME))
            {
                dashboard.putNumber(FrcTest.DBKEY_SUBSYSTEM_TUNE_INPUT, motor.getPosition());
            }
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to update subsystem parameters to the Dashboard.
     *
     * @param subsystemName specifies the name of the subsystem to be updated.
     */
    @Override
    public void updateParamsToDashboard(String subsystemName)
    {
        if (subsystemName.equalsIgnoreCase(Params.MOTOR_NAME))
        {
            FrcTest.testChoices.setSubsystemPidParameters(Params.posPidParams);
            dashboard.putNumber(FrcTest.DBKEY_SUBSYSTEM_TUNE_TARGET, Params.MIN_POS);
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to update subsystem parameters from the Dashboard.
     *
     * @param subsystemName specifies the name of the subsystem to be updated.
     */
    @Override
    public void updateParamsFromDashboard(String subsystemName)
    {
        tuneSubsystemName = null;
        if (subsystemName.equalsIgnoreCase(Params.MOTOR_NAME))
        {
            TrcMotor.PidParams pidParams = FrcTest.testChoices.getSubsystemPidParameters();
            double target = dashboard.getNumber(FrcTest.DBKEY_SUBSYSTEM_TUNE_TARGET, Params.MIN_POS);

            motor.setPositionPidParameters(pidParams, null);
            motor.setPosition(instanceName, 0.0, target, true, Params.POWER_LIMIT, null, 0.0);
            motor.tracer.traceInfo(
                instanceName, "Tune %s: PidParams=%s, target=%.3f", subsystemName, pidParams, target);
            tuneSubsystemName = subsystemName;
        }
    }   //updateParamsFromDashboard

}   //class Tilter
