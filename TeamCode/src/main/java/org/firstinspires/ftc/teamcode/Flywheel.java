package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ReadWriteFile;

import java.io.File;

/*
 * The shooter flywheel: goBILDA 96 mm Gecko wheel (50A) straight on a goBILDA 6000 RPM motor (no gearbox,
 * SKU 5000-0002-4008), "flywheel" on Expansion Hub motor port 1, encoder cable in Expansion Hub encoder port 1.
 * Shoots out the back of the robot.
 *
 * Hold RT: flywheel spins up and holds its speed (the encoder keeps it there between shots), off when let go.
 *          The screen says READY when it's up to speed: then LT feeds balls in.
 * Tap RT twice quickly: it stays on without holding (two quick buzzes). One tap of RT: back to normal (one buzz).
 * Hold BACK (SHARE on PlayStation-style pads): flywheel turns slowly BACKWARD to free a ball stuck under it.
 *          If the wheel is still spinning fast, it coasts down first.
 * Y / A: flywheel faster / slower (100 RPM steps), any time while driving. Light tick each step, heavy thud = can't go further.
 * The speed and direction are saved on the Control Hub.
 *
 * The wheel's side facing the intake must move UP. If it spins the other way, press X on the INIT screen.
 *
 * Velocity tuning (PIDF) and the 28 counts per turn are last year's (team 19439), same motor.
 */
public class Flywheel {

    private static final double TICKS_PER_REV = 28;           // 6000 RPM motor, encoder on the motor itself
    private static final int START_RPM = 3000;                // ball leaves at about 6.8 m/s (needs ~6 to reach the hive)
    private static final int MIN_RPM = 1000, MAX_RPM = 5800, STEP_RPM = 100;
    private static final int READY_TOLERANCE_RPM = 100;
    private static final double FREE_RPM = 6000;              // motor's top speed, for running by power alone
    private static final double BACKWARD_POWER = 0.3;          // slow, to roll a stuck ball back out
    private static final double BACKWARD_ONLY_BELOW_RPM = 1000; // don't slam a fast wheel into reverse
    private static final long DOUBLE_TAP_NS = 400_000_000L;   // second tap within this = stay on
    private static final long ENCODER_CHECK_NS = 1_500_000_000L;   // spinning this long with no encoder counts = its cable is out
    private static final long INIT_TOO_SLOW_NS = 2 * Guard.INIT_TOO_SLOW_NS;   // INIT sends several commands, so allow double
    private static final File SAVE_FILE = new File("/sdcard/FIRST/biobuzz_flywheel.txt");

    private DcMotorEx motor;
    private String problem = "";
    private int targetRpm = START_RPM;
    private boolean reversed;
    private boolean xWas, yWas, aWas, rtWas;
    private boolean reversing;
    private boolean locked;          // double-tapped: stays on until RT is tapped again
    private long lastTapNs;
    private boolean spinning;
    private boolean mayBeOn;   // a command failed while spinning: keep trying to stop it after RT is let go
    private boolean encoderBackward; // encoder counts the opposite way the motor turns: the hub's speed control would just go full power
    private boolean noEncoder;       // encoder cable missing: run by plain power instead of chasing a speed it can't see
    private long spinStartedNs;
    private final Guard guard = new Guard("Flywheel");
    private double rpm;

    public Flywheel(HardwareMap hardwareMap) {
        load();
        try {
            motor = hardwareMap.get(DcMotorEx.class, "flywheel");
            long started = System.nanoTime();
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // coast down, don't slam the wheel
            // F = 32767 / top speed in counts per second (6000 RPM x 28 / 60 = 2800) = about 11.7. Last year's 14.5 was
            // too high: it pushed the wheel past the target (3343 when set to 3200), then P (40) yanked it back, so it
            // kept swinging around the target and READY flashed. Old values, to go back: (40, 0.01, 4, 14.5)
            motor.setVelocityPIDFCoefficients(15, 0.5, 0, 12);
            motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            if (System.nanoTime() - started > INIT_TOO_SLOW_NS) {
                motor = null;
                problem = "Flywheel motor answered very slowly: is the Expansion Hub plugged in and powered?";
            }
        } catch (RuntimeException e) {
            motor = null;
            problem = "No flywheel motor: it should be \"flywheel\" on Expansion Hub motor port 1";
        }
    }

    public boolean available() {
        return motor != null;
    }

    /** INIT screen: X flips which way the flywheel spins (saved). Returns true when pressed. */
    public boolean checkFlipButton(Gamepad gamepad) {
        boolean pressed = gamepad.x && !xWas;
        xWas = gamepad.x;
        if (!pressed || motor == null) return false;
        reversed = !reversed;
        guard.run(() -> motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD));
        save();
        gamepad.rumble(200);
        return true;
    }

    /** Call every loop while driving. */
    public void update(Gamepad gamepad) {
        boolean held = gamepad.right_trigger > 0.3;
        if (held && !rtWas) {   // a new tap
            long now = System.nanoTime();
            if (locked) {
                locked = false;   // one tap: back to normal (still spins while this tap is held)
                gamepad.rumbleBlips(1);
                lastTapNs = 0;
            } else if (lastTapNs != 0 && now - lastTapNs < DOUBLE_TAP_NS) {
                locked = true;
                gamepad.rumbleBlips(2);
                lastTapNs = 0;
            } else {
                lastTapNs = now;
            }
        }
        rtWas = held;
        boolean back = gamepad.back;
        if (back) locked = false;
        boolean want = (held || locked) && !back;
        boolean changed = false;
        boolean faster = gamepad.y && !yWas, slower = gamepad.a && !aWas;
        if (faster || slower) {
            int before = targetRpm;
            targetRpm = Math.max(MIN_RPM, Math.min(MAX_RPM, targetRpm + (faster ? STEP_RPM : -STEP_RPM)));
            if (targetRpm == before) gamepad.rumble(1.0, 0, 400);   // heavy thud: already at the top/bottom
            else gamepad.rumble(0, 1.0, 80);                       // light tick: one step
            save();
            changed = true;
        }
        yWas = gamepad.y;
        aWas = gamepad.a;
        if (motor == null || !guard.ready(want || back || reversing || mayBeOn)) return;
        boolean speedChanged = changed;
        if (!guard.run(() -> drive(want, speedChanged, back))) {
            spinning = false;   // hub not answering: start over next time
            mayBeOn = true;
        } else {
            mayBeOn = false;
        }
    }

    private void drive(boolean want, boolean speedChanged, boolean back) {
        if (back) {
            if (spinning) motor.setPower(0);   // let it coast first
            spinning = false;
            rpm = Math.abs(motor.getVelocity()) / TICKS_PER_REV * 60;
            boolean slowEnough = noEncoder || rpm < BACKWARD_ONLY_BELOW_RPM;
            if (slowEnough && !reversing) {
                motor.setPower(-BACKWARD_POWER);
                reversing = true;
            }
            return;
        }
        if (reversing) {
            motor.setPower(0);
            reversing = false;
        }
        if (want && !spinning) {
            command();
            spinStartedNs = System.nanoTime();
        } else if (want && speedChanged) {
            command();
        } else if (!want && (spinning || mayBeOn)) {
            motor.setPower(0);
        }
        spinning = want;

        double signedRpm = motor.getVelocity() / TICKS_PER_REV * 60;   // + = the way it's being driven
        rpm = Math.abs(signedRpm);
        // Encoder counting backward (motor power wires swapped, or a mismatched cable): the hub then thinks the wheel
        // is going the wrong way, pushes full power forever, and changing the RPM does nothing. Control the speed here instead.
        if (spinning && !noEncoder && !encoderBackward && signedRpm < -300) {
            encoderBackward = true;
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (spinning && encoderBackward) motor.setPower(ownSpeedControl());
        // Spinning 1.5 s and the encoder still reads ~0: its cable is out, and chasing the speed would mean full power
        if (spinning && !noEncoder && rpm < 200 && System.nanoTime() - spinStartedNs > ENCODER_CHECK_NS) {
            noEncoder = true;
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            command();
        }
    }

    /** Power for the target speed, corrected by how far off the wheel is (used when the hub can't do it itself). */
    private double ownSpeedControl() {
        return Math.max(0, Math.min(1, targetRpm / FREE_RPM + 0.0004 * (targetRpm - rpm)));
    }

    private void command() {
        if (noEncoder) motor.setPower(targetRpm / FREE_RPM);
        else if (encoderBackward) motor.setPower(ownSpeedControl());
        else motor.setVelocity(targetRpm / 60.0 * TICKS_PER_REV);
    }

    public boolean ready() {
        if (noEncoder) return spinning && System.nanoTime() - spinStartedNs > ENCODER_CHECK_NS;
        return spinning && Math.abs(rpm - targetRpm) <= READY_TOLERANCE_RPM;
    }

    public void stop() {
        locked = false;
        if (motor != null && !guard.isDown()) guard.run(() -> motor.setPower(0));
        spinning = false;
    }

    public String status() {
        if (motor == null) return "<font color='#ffb74d'>Flywheel: " + problem + "</font>";
        if (guard.isDown()) return "<font color='#ff5252'>" + guard.problem() + "</font>";
        if (noEncoder) return String.format("Flywheel: <font color='#ffb74d'>no encoder signal (plug its small cable into Expansion Hub encoder port 1)</font>, running at about %d RPM by power  %s",
                targetRpm, spinning ? "<b>ON</b>" : Pad.text("<small>(hold {RT})</small>"));
        String warn = encoderBackward ? "  <small><font color='#ffb74d'>(encoder counts backward: speed kept by the code)</font></small>" : "";
        String state = reversing ? "<font color='#4fc3f7'><b>BACKWARD</b></font> (freeing a stuck ball)"
                : !spinning ? "off  <small>(hold {RT} · tap twice = stays on)</small>"
                : locked && ready() ? "<font color='#69f0ae'><b>READY</b></font> <b>· STAYS ON</b>, feed with {LT} <small>(tap {RT} to stop)</small>"
                : locked ? "<font color='#ffb74d'>spinning up</font> <b>· STAYS ON</b> <small>(tap {RT} to stop)</small>"
                : ready() ? "<font color='#69f0ae'><b>READY</b></font>, feed with {LT}"
                : "<font color='#ffb74d'>spinning up</font>";
        return Pad.text(String.format("Flywheel: %s   %.0f / <b>%d RPM</b>  <small>({Y}/{A}: speed)</small>%s", state, rpm, targetRpm, warn));
    }

    /** Match screen: a problem in words, or "" when it's fine. */
    public String trouble() {
        if (motor == null) return "<font color='#ffb74d'>Flywheel: " + problem + "</font>";
        if (guard.isDown()) return "<font color='#ff5252'>" + guard.problem() + "</font>";
        if (noEncoder) return "<font color='#ffb74d'>Flywheel encoder: no signal. Plug its small cable into Expansion Hub encoder port 1 (running by power for now).</font>";
        if (encoderBackward) return "<font color='#ffb74d'>Flywheel encoder counts backward: the code is keeping the speed.</font>";
        return "";
    }

    /** Match screen: the big top line, e.g. READY 3000 RPM · stays on. */
    public String matchLine() {
        if (motor == null || guard.isDown()) return "";
        String word, rest;
        if (reversing) {
            word = "<font color='#4fc3f7'>BACKWARD</font>";
            rest = "";
        } else if (!spinning) {
            word = "<font color='#9e9e9e'>Flywheel off</font>";
            rest = targetRpm + " RPM";
        } else if (ready()) {
            word = "<font color='#69f0ae'>READY</font>";
            rest = targetRpm + " RPM";
        } else {
            word = "<font color='#ffb74d'>SPINNING UP</font>";
            rest = String.format("%.0f → %d", rpm, targetRpm);
        }
        if (locked && !reversing) rest += " · stays on";
        return "<big><big><b>" + word + "</b></big></big>  <big>" + rest + "</big>";
    }

    public String help() {
        if (motor == null) return problem;
        return Pad.text("Flywheel: hold {RT} to spin (" + targetRpm + " RPM), tap {RT} twice = stays on, tap once = back to normal, hold {BACK} = slowly backward (stuck ball), {Y}/{A} = speed. Spinning the wrong way? Press {X} now.");
    }

    private void load() {
        if (!SAVE_FILE.exists()) return;
        try {
            for (String line : ReadWriteFile.readFile(SAVE_FILE).split("\n")) {
                line = line.trim();
                if (line.startsWith("rpm=")) targetRpm = Math.max(MIN_RPM, Math.min(MAX_RPM, Integer.parseInt(line.substring(4))));
                if (line.startsWith("reversed=")) reversed = line.endsWith("true");
            }
        } catch (RuntimeException ignored) {
            // A broken file just means the starting settings
        }
    }

    private void save() {
        ReadWriteFile.writeFile(SAVE_FILE, "rpm=" + targetRpm + "\nreversed=" + reversed + "\n");
    }
}
