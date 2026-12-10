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
import teamcode.RobotParams;
import trclib.controller.TrcPidController;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements the Tilter subsystem that tilts the cannon barrels. It is driven by a TalonSRX with external
 * lower and upper limit switches on DIO channels.
 */
public class Tilter extends TrcSubsystem<Tilter.Action>
{
    public enum Action
    {
    }   //enum Action

    public static final class Params
    {
        public static final String SUBSYSTEM_NAME               = "Tilter";
        public static final boolean NEED_ZERO_CAL               = false;

        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".motor";
        public static final MotorType MOTOR_TYPE                = MotorType.CanTalonSrx;
        public static final boolean MOTOR_INVERTED              = false;
        public static final String LOWER_LIMIT_NAME             = SUBSYSTEM_NAME + ".lowerLimit";
        public static final boolean LOWER_LIMIT_INVERTED        = false;
        public static final String UPPER_LIMIT_NAME             = SUBSYSTEM_NAME + ".upperLimit";
        public static final boolean UPPER_LIMIT_INVERTED        = false;

        public static final double POS_PID_KP                   = 0.5;
        public static final double POS_PID_KI                   = 0.0;
        public static final double POS_PID_KD                   = 0.0;
        public static final double POS_PID_TOLERANCE            = 0.0;
        public static final TrcPidController.PidCoefficients posPidCoeffs =
            new TrcPidController.PidCoefficients(POS_PID_KP, POS_PID_KI, POS_PID_KD, 0.0, 0.0);

        // Position range for PID power control. Position scale has not been calibrated, so these are raw sensor
        // units carried over from the 2023 code.
        public static final double MIN_POS                      = 60.0;
        public static final double MAX_POS                      = 120.0;
        public static final double POWER_LIMIT                  = 1.0;
    }   //class Params

    private static final String DBKEY_PREFIX = Params.SUBSYSTEM_NAME + "/";
    private static final String DBKEY_SHOW_STATUS = DBKEY_PREFIX + "ShowStatus";    //Boolean
    private static final String DBKEY_STATUS = DBKEY_PREFIX + "Status";             //String

    private final FrcDashboard dashboard;
    private final TrcMotor motor;

    /**
     * Constructor: Creates an instance of the object.
     */
    public Tilter()
    {
        super(Params.SUBSYSTEM_NAME, Params.NEED_ZERO_CAL);

        dashboard = FrcDashboard.getInstance();
        FrcMotorActuator.Params motorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                Params.MOTOR_NAME, Params.MOTOR_TYPE, Params.MOTOR_INVERTED, true, true,
                RobotParams.HwConfig.CANID_TILTER_MOTOR, null, null)
            .setLowerLimitSwitch(
                Params.LOWER_LIMIT_NAME, RobotParams.HwConfig.DIN_TILTER_LOWER_LIMIT, Params.LOWER_LIMIT_INVERTED)
            .setUpperLimitSwitch(
                Params.UPPER_LIMIT_NAME, RobotParams.HwConfig.DIN_TILTER_UPPER_LIMIT, Params.UPPER_LIMIT_INVERTED);
        motor = new FrcMotorActuator(motorParams).getMotor();
        if (motor instanceof FrcCANTalonSRX)
        {
            // Limit switches are wired to the roboRIO DIO, not the TalonSRX, so disable the onboard ones.
            FrcCANTalonSRX talonSrx = (FrcCANTalonSRX) motor;
            talonSrx.disableMotorRevLimitSwitch();
            talonSrx.disableMotorFwdLimitSwitch();
        }
        motor.setPositionPidParameters(
            new TrcMotor.PidParams()
                .setPidCoefficients(Params.posPidCoeffs)
                .setPidControlParams(Params.POS_PID_TOLERANCE, 0.0, true),
            null);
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
        // Zero calibration is not implemented yet (it was a TODO in the 2023 code). NEED_ZERO_CAL is false, so
        // zeroCalibrateAll will not call this.
        if (completionEvent != null)
        {
            completionEvent.signal();
        }
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        cancel();
    }   //resetState

    /**
     * This method is called when gamepad analog control is operated on the subsystem.
     *
     * @param altFunc specifies true for manual override (raw power), false for PID power control within range.
     * @param inputs specifies the tilter power (inputs[0]).
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        if (altFunc)
        {
            motor.setPower(inputs[0]);
        }
        else
        {
            motor.setPidPower(inputs[0], Params.POWER_LIMIT, Params.MIN_POS, Params.MAX_POS, true);
        }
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
        // Tilter has no actions.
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
        // Tilter doesn't support tuning.
    }   //tuneSubsystem

    /**
     * This method publishes the subsystem dashboard keys.
     */
    @Override
    public void publishToDashboard()
    {
        dashboard.refreshKey(DBKEY_SHOW_STATUS, false);
        dashboard.refreshKey(DBKEY_STATUS, "");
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
        if (slowLoop && dashboard.getBoolean(DBKEY_SHOW_STATUS, false))
        {
            dashboard.putString(
                DBKEY_STATUS,
                String.format(
                    "power=%.3f, pos=%.3f, limitSw=%s/%s",
                    motor.getPower(), motor.getPosition(), motor.isLowerLimitSwitchActive(),
                    motor.isUpperLimitSwitchActive()));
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
        // Tilter doesn't support tuning.
    }   //updateParamsToDashboard

    /**
     * This method is called to update subsystem parameters from the Dashboard.
     *
     * @param subsystemName specifies the name of the subsystem to be updated.
     */
    @Override
    public void updateParamsFromDashboard(String subsystemName)
    {
        // Tilter doesn't support tuning.
    }   //updateParamsFromDashboard

}   //class Tilter
