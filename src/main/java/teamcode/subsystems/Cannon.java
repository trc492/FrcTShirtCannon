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

import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.Relay.Direction;
import edu.wpi.first.wpilibj.Relay.Value;
import edu.wpi.first.wpilibj.Timer;
import frclib.driverio.FrcDashboard;
import frclib.output.FrcRelay;
import frclib.sensor.FrcAnalogSensor;
import teamcode.RobotParams;
import trclib.timer.TrcTimer;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements the Cannon subsystem: three sprinkler valves (left, middle, right barrels) driven through an
 * Enhanced FET driver board on the roboRIO relay channels, plus an optional PCM compressor that fills the air tank.
 */
public class Cannon extends TrcSubsystem<Cannon.Action>
{
    public static final String SUBSYSTEM_NAME = "Cannon";
    public static final boolean NEED_ZERO_CAL = false;

    private static final String DBKEY_PREFIX = SUBSYSTEM_NAME + "/";
    private static final String DBKEY_SHOW_STATUS = DBKEY_PREFIX + "ShowStatus";                //Boolean
    private static final String DBKEY_LEFT_CANNON_FIRING = DBKEY_PREFIX + "LeftCannonFiring";   //Boolean
    private static final String DBKEY_MID_CANNON_FIRING = DBKEY_PREFIX + "MidCannonFiring";     //Boolean
    private static final String DBKEY_RIGHT_CANNON_FIRING = DBKEY_PREFIX + "RightCannonFiring"; //Boolean
    private static final String DBKEY_PRESSURE = DBKEY_PREFIX + "Pressure";                     //Number (psi)
    private static final String DBKEY_PRESSURE_OK = DBKEY_PREFIX + "PressureOk";                //Boolean
    private static final String DBKEY_PRESSURE_RECOVERY_TIME = DBKEY_PREFIX + "PressureRecoveryTime"; //Number (seconds)
    private static final String DBKEY_COMPRESSOR_RUNNING = DBKEY_PREFIX + "CompressorRunning";  //Boolean
    private static final String DBKEY_PRESSURE_SWITCH_LOW = DBKEY_PREFIX + "PressureSwitchLow"; //Boolean
    private static final String DBKEY_COMPRESSOR_CURRENT = DBKEY_PREFIX + "CompressorCurrent";  //Number (amps)
    private static final String DBKEY_FIRE_STATUS = DBKEY_PREFIX + "FireStatus";                //String

    public static final class Params
    {
        public static final double FIRE_DURATION                = 0.2;  // in seconds
        public static final double OVERRIDE_FIRE_DURATION       = 1.2;  // in seconds
        public static final double FIRE_STATUS_HOLD_TIME        = 2.0;  // in seconds
        // REV analog pressure sensor: psi = (volts - 0.5) * 50.
        public static final String PRESSURE_SENSOR_NAME         = SUBSYSTEM_NAME + ".pressureSensor";
        public static final double PRESSURE_SENSOR_SCALE        = 50.0; // psi per volt
        public static final double PRESSURE_SENSOR_BIAS         = 0.5;  // in volts
        // Minimum tank pressure to allow firing.
        public static final boolean MIN_PRESSURE_CHECK_ENABLED  = true;
        public static final double MIN_FIRE_PRESSURE            = 80.0; // in psi
    }   //class Params

    public enum Action
    {
        FireLeft,
        FireMid,
        FireRight
    }   //enum Action

    private final FrcDashboard dashboard;
    private final Compressor compressor;
    private final FrcRelay leftCannon;
    private final FrcRelay midCannon;
    private final FrcRelay rightCannon;
    private final FrcAnalogSensor pressureSensor;
    private double fireStatusExpiryTime = 0.0;
    private double pressureRecoveryStartTime = -1.0;

    /**
     * Constructor: Creates an instance of the object.
     */
    public Cannon()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        if (RobotParams.Preferences.usePressureSensor)
        {
            pressureSensor = new FrcAnalogSensor(
                Params.PRESSURE_SENSOR_NAME, RobotParams.HwConfig.AIN_PRESSURE_SENSOR, Params.PRESSURE_SENSOR_SCALE,
                Params.PRESSURE_SENSOR_BIAS);
        }
        else
        {
            pressureSensor = null;
        }

        dashboard = FrcDashboard.getInstance();
        // The sprinkler valves may draw more current than the PCM can handle, so they are driven by an Enhanced FET
        // driver board. Driving that board from PCM channels inverts the valves (energized closes them), so it is
        // driven from the relay channels instead. With no solenoid allocated, nothing creates the PCM, so the
        // compressor would never run. The 2023 code allocated a dummy pneumatic channel for that; creating the
        // Compressor explicitly does the same job.
        compressor = RobotParams.Preferences.usePcm?
            new Compressor(RobotParams.HwConfig.CANID_PCM, PneumaticsModuleType.CTREPCM): null;
        if (compressor != null)
        {
            compressor.enableDigital();
        }

        leftCannon = new FrcRelay(
            SUBSYSTEM_NAME + ".left", RobotParams.HwConfig.RELAY_LEFT_CANNON, Direction.kForward);
        midCannon = new FrcRelay(
            SUBSYSTEM_NAME + ".mid", RobotParams.HwConfig.RELAY_MID_CANNON, Direction.kForward);
        rightCannon = new FrcRelay(
            SUBSYSTEM_NAME + ".right", RobotParams.HwConfig.RELAY_RIGHT_CANNON, Direction.kForward);
        closeAllValves();
    }   //Cannon

    /**
     * This method opens the valve of the specified barrel for the given duration and then closes it.
     *
     * @param relay specifies the relay of the barrel to fire.
     * @param override specifies true to use the longer override fire duration, false for the normal duration.
     */
    private void fire(FrcRelay relay, boolean override)
    {
        if (!isPressureOk(getPressure()))
        {
            updateFireStatus(false);
            return;
        }

        setFireStatus(override? "Fired (override)": "Fired");
        relay.set(Value.kOn, override? Params.OVERRIDE_FIRE_DURATION: Params.FIRE_DURATION);
    }   //fire

    /**
     * This method publishes the shot result and sets its display timeout.
     *
     * @param status specifies the status message.
     */
    private void setFireStatus(String status)
    {
        dashboard.putString(DBKEY_FIRE_STATUS, status);
        fireStatusExpiryTime = TrcTimer.getCurrentTime() + Params.FIRE_STATUS_HOLD_TIME;
    }   //setFireStatus

    /**
     * This method displays charging below the minimum and returns to ready once pressure recovers.
     *
     * @param pressureOk specifies whether the tank pressure is sufficient to fire.
     */
    private void updateFireStatus(boolean pressureOk)
    {
        if (!pressureOk)
        {
            dashboard.putString(DBKEY_FIRE_STATUS, "Charging");
            fireStatusExpiryTime = 0.0;
        }
        else if (TrcTimer.getCurrentTime() >= fireStatusExpiryTime)
        {
            dashboard.putString(DBKEY_FIRE_STATUS, "Ready");
        }
    }   //updateFireStatus

    /**
     * This method checks if the tank pressure is sufficient to fire.
     *
     * @param pressure specifies the measured tank pressure in psi.
     * @return true if firing is allowed, false if the pressure is below the minimum.
     */
    private boolean isPressureOk(double pressure)
    {
        return !Params.MIN_PRESSURE_CHECK_ENABLED || pressureSensor == null || pressure >= Params.MIN_FIRE_PRESSURE;
    }   //isPressureOk

    /**
     * This method returns the tank pressure.
     *
     * @return tank pressure in psi, 0.0 if there is no pressure sensor.
     */
    public double getPressure()
    {
        return pressureSensor != null? pressureSensor.getScaledValue(): 0.0;
    }   //getPressure

    /**
     * This method cancels any pending fire timers and closes all valves.
     */
    private void closeAllValves()
    {
        // FrcRelay.set(Value) cancels any pending duration timer before setting the value.
        leftCannon.set(Value.kOff);
        midCannon.set(Value.kOff);
        rightCannon.set(Value.kOff);
    }   //closeAllValves

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending fire operations and closes all valves.
     */
    @Override
    public void cancel()
    {
        closeAllValves();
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
        // Cannon does not need zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        closeAllValves();
    }   //resetState

    /**
     * This method is called when gamepad analog control is operated on the subsystem.
     *
     * @param altFunc specifies true if the gamepad AltFunc button is pressed, false otherwise.
     * @param inputs specifies an array of analog values.
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        // Cannon has no analog control.
    }   //subsystemControl

    /**
     * This method is called to perform a subsystem action.
     *
     * @param action specifies the barrel to fire.
     * @param context specifies a Boolean, true to use the override fire duration; null means false.
     */
    @Override
    public void subsystemAction(Action action, Object context)
    {
        boolean override = context instanceof Boolean && (Boolean) context;

        switch (action)
        {
            case FireLeft:
                fire(leftCannon, override);
                break;

            case FireMid:
                fire(midCannon, override);
                break;

            case FireRight:
                fire(rightCannon, override);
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
        // Cannon doesn't support tuning.
    }   //tuneSubsystem

    /**
     * This method publishes the subsystem dashboard keys.
     */
    @Override
    public void publishToDashboard()
    {
        double pressure = getPressure();
        boolean pressureOk = isPressureOk(pressure);
        dashboard.refreshKey(DBKEY_SHOW_STATUS, RobotParams.Preferences.showCannonStatus);
        dashboard.refreshKey(DBKEY_LEFT_CANNON_FIRING, false);
        dashboard.refreshKey(DBKEY_MID_CANNON_FIRING, false);
        dashboard.refreshKey(DBKEY_RIGHT_CANNON_FIRING, false);
        dashboard.refreshKey(DBKEY_PRESSURE, pressure);
        dashboard.refreshKey(DBKEY_PRESSURE_OK, pressureOk);
        dashboard.refreshKey(DBKEY_PRESSURE_RECOVERY_TIME, 0.0);
        if (compressor != null)
        {
            dashboard.refreshKey(DBKEY_COMPRESSOR_RUNNING, false);
            dashboard.refreshKey(DBKEY_PRESSURE_SWITCH_LOW, false);
            dashboard.refreshKey(DBKEY_COMPRESSOR_CURRENT, 0.0);
        }
        dashboard.refreshKey(DBKEY_FIRE_STATUS, pressureOk? "Ready": "Charging");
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
        if (slowLoop && dashboard.getBoolean(DBKEY_SHOW_STATUS, RobotParams.Preferences.showCannonStatus))
        {
            dashboard.putBoolean(DBKEY_LEFT_CANNON_FIRING, leftCannon.get() == Value.kOn);
            dashboard.putBoolean(DBKEY_MID_CANNON_FIRING, midCannon.get() == Value.kOn);
            dashboard.putBoolean(DBKEY_RIGHT_CANNON_FIRING, rightCannon.get() == Value.kOn);
            if (compressor != null)
            {
                dashboard.putBoolean(DBKEY_COMPRESSOR_RUNNING, compressor.isEnabled());
                dashboard.putBoolean(DBKEY_PRESSURE_SWITCH_LOW, compressor.getPressureSwitchValue());
                dashboard.putNumber(DBKEY_COMPRESSOR_CURRENT, compressor.getCurrent());
            }
            double pressure = getPressure();
            boolean pressureOk = isPressureOk(pressure);
            if (pressureSensor != null)
            {
                dashboard.putNumber(DBKEY_PRESSURE, pressure);
                dashboard.putBoolean(DBKEY_PRESSURE_OK, pressureOk);
                updatePressureRecoveryTime(pressureOk);
            }
            updateFireStatus(pressureOk);
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method publishes the time below minimum pressure and holds the result after recovery.
     *
     * @param pressureOk specifies whether the tank pressure has reached the minimum.
     */
    private void updatePressureRecoveryTime(boolean pressureOk)
    {
        double now = Timer.getFPGATimestamp();
        if (!pressureOk && pressureRecoveryStartTime < 0.0)
        {
            pressureRecoveryStartTime = now;
        }
        if (pressureRecoveryStartTime >= 0.0)
        {
            double recoveryTime = now - pressureRecoveryStartTime;
            dashboard.putNumber(DBKEY_PRESSURE_RECOVERY_TIME, Math.round(recoveryTime * 10.0) / 10.0);
            if (pressureOk)
            {
                pressureRecoveryStartTime = -1.0;
            }
        }
    }   //updatePressureRecoveryTime

    /**
     * This method is called to update subsystem parameters to the Dashboard.
     *
     * @param subsystemName specifies the name of the subsystem to be updated.
     */
    @Override
    public void updateParamsToDashboard(String subsystemName)
    {
        // Cannon doesn't support tuning.
    }   //updateParamsToDashboard

    /**
     * This method is called to update subsystem parameters from the Dashboard.
     *
     * @param subsystemName specifies the name of the subsystem to be updated.
     */
    @Override
    public void updateParamsFromDashboard(String subsystemName)
    {
        // Cannon doesn't support tuning.
    }   //updateParamsFromDashboard

}   //class Cannon
