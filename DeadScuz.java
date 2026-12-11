package ISE;
import java.awt.Color;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.Random;

import robocode.BulletHitEvent;
import robocode.HitByBulletEvent;
import robocode.HitWallEvent;
import robocode.Robot;
import robocode.RobotDeathEvent;
import robocode.Rules;
import robocode.ScannedRobotEvent;
import robocode.util.Utils;

/**
 * DeadScuz - Robot Robocode
 *
 * DeadScuz
 *  |- movement : perpendicular strafing, onHitWall (wall smoothing)
 *  |- defending: onHitByBullet -> energy < 50 ? Defend2 : Defend1
 *  |               Defend1 = perpendicular evasion
 *  |               Defend2 = predictive bullet dodging
 *  |- shooting : guess factor tracking  <-- feeds on / feeds --> tracking
 *  '- tracking : onScannedRobot velocity tracking
 *
 * A plain Robot cannot run actions in parallel, so run() is a time-sliced
 * cycle: radar lock -> learn -> aim/fire -> move step.
 *
 */
public class DeadScuz extends Robot {

    // ---- guess factor stats (static so they survive between rounds) ---- 
    // Array store hit statistics between rounds (segmented in SEGMENTS)
    private static final int BINS = 31;
    private static final int SEGMENTS = 4 * 3 * 3 * 3; // latVel x distance x accel x turn rate 
    private static final double[][] stats = new double[SEGMENTS][BINS];
    private static final double[] globalStats = new double[BINS];

    private static final double MARGIN = 36; // wall margin (robot is 36x36)
    private static final int MAX_SCAN_AGE = 8; // ticks a scan stays usable for learning

    // ---- tracking: latest data about the target (tracks the target's last data info)---- 
    private String tName;
    private double ex, ey, eVel, eHeading, eEnergy, eDist;
    private long eTime = -100;
    private double latVel, accel, turnRate; // lateral velocity, accel/tick, turn deg/tick
    private int latDir = 1;                 // lateral direction (+1 clockwise, -1 counter)

    // ---- waves ----
    //(tracks outgoing bullets for learning,incoming bullet waves for dodging and current evasion timers/directions)
    private final ArrayList<Shot> shots = new ArrayList<Shot>();   // our bullets (learning)
    private final ArrayList<EWave> enemyWaves = new ArrayList<EWave>(); // their bullets (dodging)
    private boolean shotDetected; //checks if the enemy firing based on our firing

    // ---- movement / defending ----
    private int strafeDir = 1;
    private int defendMode;   // 1 = perpendicular evasion, 2 = predictive dodging
    private long defendUntil;
    private final Random rnd = new Random();

    /** One of our bullets, stored until it passes the enemy so we can learn from it. */
    private static class Shot {
        double ox, oy, ref, speed, maxEsc;
        int dir, seg;
        long t;
    }

    /** One enemy bullet inferred from an energy drop. */
    private static class EWave {
        double ox, oy, speed, ang, lin; // origin, speed, head-on angle, linear-prediction angle
        long t;
    }

    // =====================================================================
    // Main loop
    // =====================================================================
    public void run() {
        setColors(Color.WHITE, Color.RED, Color.WHITE, Color.RED, Color.RED);
        setAdjustGunForRobotTurn(true);
        setAdjustRadarForGunTurn(true);
        setAdjustRadarForRobotTurn(true);

        while (true) {
            lockRadar();
            if (hasTarget()) {
                learn();
                shoot();
                move();
            }
        }
    }

    /** Plain Robot only has getHeading() in degrees. */
    private double headingRad() {
        return Math.toRadians(getHeading()); //returns heading 
    }

    private boolean hasTarget() {
        return tName != null && getTime() - eTime <= 20;
    }

    /** Enemy x at time t, extrapolated from the last scan along its heading and speed. */
    private double predX(long t) {
        return clampX(ex + Math.sin(eHeading) * eVel * Math.max(0, t - eTime));
    }

    private double predY(long t) {
        return clampY(ey + Math.cos(eHeading) * eVel * Math.max(0, t - eTime));
    }

    private double clampX(double x) {
        return Math.max(18, Math.min(getBattleFieldWidth() - 18, x));
    }

    private double clampY(double y) {
        return Math.max(18, Math.min(getBattleFieldHeight() - 18, y));
    }

    /** Sweep past the target's predicted bearing every cycle; full spin if lost. */
    private void lockRadar() {
        if (!hasTarget()) {
            turnRadarRight(360);
            return;
        }
        long now = getTime();
        double d = Utils.normalRelativeAngleDegrees(
                Math.toDegrees(Math.atan2(predX(now) - getX(), predY(now) - getY())) - getRadarHeading());
        turnRadarRight(d + (d >= 0 ? 30 : -30)); // overshoot so the beam crosses the target
    }

    // =====================================================================
    // TRACKING: onScannedRobot (velocity tracking)
    // =====================================================================
    public void onScannedRobot(ScannedRobotEvent e) {
        if (e.isSentryRobot()) {
            return; // no points or energy for hitting it, so never a target
        }
        long now = getTime();
        boolean same = e.getName().equals(tName);
        if (!same && tName != null && now - eTime < 20 && e.getDistance() > eDist - 100) {
            return; // stay on the current target unless the newcomer is clearly closer
        }

        double absB = headingRad() + e.getBearingRadians();
        double vel = e.getVelocity();
        double head = e.getHeadingRadians();

        if (same && now > eTime) {
            long dt = now - eTime;
            accel = (vel - eVel) / dt;
            turnRate = Math.toDegrees(Utils.normalRelativeAngle(head - eHeading)) / dt;
            double drop = eEnergy - e.getEnergy();
            if (drop > 0.09 && drop < 3.01) {
                addEnemyWave(drop, now); // uses the extrapolated previous position as origin
            }
        } else if (!same) {
            tName = e.getName();
            accel = 0;
            turnRate = 0;
            shots.clear();
            enemyWaves.clear();
        }

        latVel = vel * Math.sin(head - absB);
        if (Math.abs(latVel) > 0.1) {
            latDir = latVel > 0 ? 1 : -1;
        }
        ex = getX() + Math.sin(absB) * e.getDistance();
        ey = getY() + Math.cos(absB) * e.getDistance();
        eVel = vel;
        eHeading = head;
        eEnergy = e.getEnergy();
        eDist = e.getDistance();
        eTime = now;
    }

    public void onBulletHit(BulletHitEvent e) {
        if (e.getName().equals(tName)) {
            eEnergy = e.getEnergy(); // our hit is not an enemy shot
        }
    }

    public void onRobotDeath(RobotDeathEvent e) {
        if (e.getName().equals(tName)) {
            tName = null;
            shots.clear();
            enemyWaves.clear();
        }
    }

    /** Called from onScannedRobot, before ex/ey/eVel/eHeading/eTime are overwritten. */
    private void addEnemyWave(double power, long now) {
        long fired = now - 1; // energy drop shows one tick after the shot
        EWave w = new EWave();
        w.ox = predX(fired); // enemy position when it fired, not at the old scan
        w.oy = predY(fired);
        w.speed = Rules.getBulletSpeed(power);
        w.t = fired;
        w.ang = Math.atan2(getX() - w.ox, getY() - w.oy);
        w.lin = w.ang;
        // where a linear-predicting gun would aim: keep our current velocity and heading
        double v = getVelocity(), h = headingRad();
        for (int t = 1; t < 100; t++) {
            double px = getX() + Math.sin(h) * v * t, py = getY() + Math.cos(h) * v * t;
            if (w.speed * t >= Math.hypot(px - w.ox, py - w.oy)) {
                w.lin = Math.atan2(px - w.ox, py - w.oy);
                break;
            }
        }
        enemyWaves.add(w);
        shotDetected = true;
    }

    // =====================================================================
    // SHOOTING: guess factor tracking
    // features: lateral velocity, lateral direction, distance, acceleration, turn rate
    // =====================================================================
    private static int segment(double latVel, double dist, double accel, double turn) {
        int v = Math.min(3, (int) (Math.abs(latVel) / 2.01)); //velocity calculation
        int d = dist < 250 ? 0 : dist < 450 ? 1 : 2; //distance calculation
        int a = accel < -0.5 ? 0 : accel > 0.5 ? 2 : 1; //acceleration calculation
        int t = Math.abs(turn) < 0.5 ? 0 : Math.abs(turn) < 2 ? 1 : 2; //turn calculation
        return ((v * 3 + d) * 3 + a) * 3 + t; //returns the outputting tracking guess
    }

    private static double sum(double[] s) {
        double total = 0;
        for (int i = 0; i < s.length; i++) {
            total += s[i];
        }
        return total;
    }

    private static int bestBin(double[] s) {
        int best = BINS / 2; // ties go to head-on
        for (int i = 0; i < BINS; i++) {
            if (s[i] > s[best]) {
                best = i;
            }
        }
        return best;
    }

    private static void record(double[] s, int bin) {
        for (int i = 0; i < BINS; i++) {
            s[i] += 1.0 / (1 + (i - bin) * (i - bin)); // smoothed so near-misses still count
        }
    }

    /** Feed the stats: when one of our bullets has passed the enemy, store where it ended up. */
    private void learn() {
        long now = getTime();
        if (now - eTime > MAX_SCAN_AGE) {
            return;
        }
        double tx = predX(now), ty = predY(now);
        for (Iterator<Shot> it = shots.iterator(); it.hasNext();) {
            Shot s = it.next();
            if (now - s.t > 120) {
                it.remove();
            } else if ((now - s.t) * s.speed >= Math.hypot(tx - s.ox, ty - s.oy)) {
                double off = Utils.normalRelativeAngle(Math.atan2(tx - s.ox, ty - s.oy) - s.ref);
                double gf = Math.max(-1, Math.min(1, off / s.maxEsc * s.dir));
                int bin = (int) Math.round((gf + 1) / 2 * (BINS - 1));
                record(stats[s.seg], bin);
                record(globalStats, bin);
                it.remove();
            }
        }
    }

    private void shoot() {
        long now = getTime();
        double dist = Math.hypot(predX(now) - getX(), predY(now) - getY());

        double power = dist < 150 ? 3 : dist < 400 ? 2 : 1.2;
        power = Math.min(power, Math.min(getEnergy() / 5, (eEnergy + 0.1) / 4)); // don't overspend
        power = Math.max(0.1, power);

        double speed = Rules.getBulletSpeed(power);
        double maxEsc = Math.asin(8 / speed);
        int seg = segment(latVel, dist, accel, turnRate);
        double[] s = sum(stats[seg]) >= 3 ? stats[seg] : globalStats; // sparse segment -> use global
        double gf = bestBin(s) * 2.0 / (BINS - 1) - 1;

        // Aim for where the enemy will be when the gun has finished turning, then fire.
        double ref = Math.atan2(predX(now) - getX(), predY(now) - getY());
        double aim = ref + gf * latDir * maxEsc;
        for (int i = 0; i < 2; i++) { // refine once: turn time depends on the aim, aim on turn time
            double turn = Utils.normalRelativeAngleDegrees(Math.toDegrees(aim) - getGunHeading());
            long fireTime = now + (long) Math.ceil(Math.abs(turn) / Rules.GUN_TURN_RATE) + 1;
            ref = Math.atan2(predX(fireTime) - getX(), predY(fireTime) - getY());
            aim = ref + gf * latDir * maxEsc;
        }
        turnGunRight(Utils.normalRelativeAngleDegrees(Math.toDegrees(aim) - getGunHeading()));

        if (getGunHeat() == 0 && getEnergy() > power) {
            Shot sh = new Shot();
            sh.ox = getX();
            sh.oy = getY();
            sh.ref = ref;
            sh.speed = speed;
            sh.maxEsc = maxEsc;
            sh.dir = latDir;
            sh.seg = seg;
            sh.t = getTime(); // captured before fire(), which blocks a tick
            fire(power);
            shots.add(sh);
        }
    }

    // =====================================================================
    // MOVEMENT: perpendicular strafing + wall smoothing
    // =====================================================================
    private void move() {
        if (getTime() < defendUntil) {
            if (defendMode == 1) {
                defend1();
                return;
            }
            if (defend2()) {
                return;
            }
        }
        strafe();
    }

    private void strafe() {
        double toEnemy = Math.atan2(ex - getX(), ey - getY());
        double dist = Math.hypot(ex - getX(), ey - getY());
        if (shotDetected || rnd.nextDouble() < 0.15) { // reverse when they fire, and now and then
            strafeDir = -strafeDir;
            shotDetected = false;
        }
        double bias = dist < 250 ? 0.35 : dist > 450 ? -0.35 : 0; // drift away / toward to hold range
        go(toEnemy + strafeDir * (Math.PI / 2 + bias), 40 + rnd.nextInt(40));
    }

    /** Move `dist` px in direction `travel`, driving backwards instead of turning more than 90 degrees. */
    private void go(double travel, double dist) {
        travel = smooth(travel, dist);
        double turn = Utils.normalRelativeAngle(travel - headingRad());
        double sign = 1;
        if (Math.abs(turn) > Math.PI / 2) {
            turn = Utils.normalRelativeAngle(turn + Math.PI);
            sign = -1;
        }
        turnRight(Math.toDegrees(turn));
        ahead(sign * dist);
    }

    private boolean inside(double x, double y) {
        return x >= MARGIN && x <= getBattleFieldWidth() - MARGIN
                && y >= MARGIN && y <= getBattleFieldHeight() - MARGIN;
    }

    /** Wall smoothing: rotate the travel direction toward the arena centre until the path stays inside. */
    private double smooth(double angle, double dist) {
        double toCenter = Math.atan2(getBattleFieldWidth() / 2 - getX(), getBattleFieldHeight() / 2 - getY());
        for (int i = 0; i < 40
                && !inside(getX() + Math.sin(angle) * (dist + 20), getY() + Math.cos(angle) * (dist + 20)); i++) {
            angle += Utils.normalRelativeAngle(toCenter - angle) > 0 ? 0.1 : -0.1;
        }
        return angle;
    }

    /** Fallback when we actually touch a wall: head back toward the centre on that axis. */
    public void onHitWall(HitWallEvent e) {
        double x = getX(), y = getY(), w = getBattleFieldWidth(), h = getBattleFieldHeight();
        boolean xWall = Math.min(x, w - x) < Math.min(y, h - y);
        double heading = xWall ? (x > w / 2 ? 270 : 90) : (y > h / 2 ? 180 : 0); // Robocode: 0 = +y
        turnRight(Utils.normalRelativeAngleDegrees(heading - getHeading()));
        ahead(60);
    }

    // =====================================================================
    // DEFENDING
    // =====================================================================
    public void onHitByBullet(HitByBulletEvent e) {
        if (e.getName().equals(tName)) {
            eEnergy += Rules.getBulletHitBonus(e.getPower()); // their gain is not a shot
        }
        defendMode = getEnergy() < 50 ? 2 : 1;
        defendUntil = getTime() + (defendMode == 2 ? 60 : 12);
    }

    private double distCenter(double x, double y) {
        return Math.hypot(x - getBattleFieldWidth() / 2, y - getBattleFieldHeight() / 2);
    }

    /** Defend1: perpendicular evasion - break sideways off the line of fire, toward the roomier side. */
    private void defend1() {
        double toEnemy = Math.atan2(ex - getX(), ey - getY());
        double step = Math.hypot(ex - getX(), ey - getY()) < 250 ? 110 : 80; // closer -> bigger break
        double a = toEnemy + Math.PI / 2, b = toEnemy - Math.PI / 2;
        boolean pickA = distCenter(getX() + Math.sin(a) * step, getY() + Math.cos(a) * step)
                <= distCenter(getX() + Math.sin(b) * step, getY() + Math.cos(b) * step);
        strafeDir = pickA ? 1 : -1;
        go(pickA ? a : b, step);
    }

    /**
     * Defend2: predictive bullet dodging. Simulate each option (strafe either way, or stand still)
     * until every known enemy wave reaches us, and take the one that ends up farthest from where a
     * head-on or linear gun would aim. Waves come from tracking (enemy energy drops).
     * shortcut: ignores the turning time before a strafe starts; refine if dodging is weak.
     * Returns false if no enemy bullet is in the air.
     */
    private boolean defend2() {
        long now = getTime();
        for (Iterator<EWave> it = enemyWaves.iterator(); it.hasNext();) {
            EWave w = it.next();
            if (now - w.t > 150 || (now - w.t) * w.speed > Math.hypot(w.ox - getX(), w.oy - getY()) + 20) {
                it.remove(); // already passed us
            }
        }
        if (enemyWaves.isEmpty()) {
            return false;
        }
        int[] options = { strafeDir, -strafeDir, 0 };
        int best = 0;
        double bestDanger = Double.MAX_VALUE;
        for (int k = 0; k < options.length; k++) {
            double d = 0;
            for (EWave w : enemyWaves) {
                d += danger(w, options[k]);
            }
            if (d < bestDanger) {
                bestDanger = d;
                best = options[k];
            }
        }
        if (best != 0) {
            strafeDir = best;
            go(Math.atan2(ex - getX(), ey - getY()) + best * Math.PI / 2, 50);
        }
        return true;
    }

    /** Danger of option `dir` (+1/-1 strafe, 0 stand still) against one wave. */
    private double danger(EWave w, int dir) {
        double ux, uy, targetSpeed;
        if (dir != 0) {
            double travel = smooth(Math.atan2(ex - getX(), ey - getY()) + dir * Math.PI / 2, 60);
            ux = Math.sin(travel);
            uy = Math.cos(travel);
            targetSpeed = Rules.MAX_VELOCITY;
        } else { // standing still: we only brake along the current heading
            ux = Math.sin(headingRad());
            uy = Math.cos(headingRad());
            targetSpeed = 0;
        }
        double fw = getBattleFieldWidth(), fh = getBattleFieldHeight();
        double px = getX(), py = getY();
        double v = getVelocity() * (Math.sin(headingRad()) * ux + Math.cos(headingRad()) * uy);
        long age = getTime() - w.t;
        double danger = 0;
        for (int t = 1; t <= 60; t++) {
            // real acceleration: +1/tick speeding up, 2/tick braking or reversing
            if (targetSpeed == 0) {
                v = v > 0 ? Math.max(0, v - Rules.DECELERATION) : Math.min(0, v + Rules.DECELERATION);
            } else {
                v = Math.min(targetSpeed, v + (v < 0 ? Rules.DECELERATION : Rules.ACCELERATION));
            }
            px = Math.max(MARGIN, Math.min(fw - MARGIN, px + ux * v));
            py = Math.max(MARGIN, Math.min(fh - MARGIN, py + uy * v));
            double d = Math.hypot(px - w.ox, py - w.oy);
            if ((age + t) * w.speed >= d) {
                double a = Math.atan2(px - w.ox, py - w.oy);
                double sig = Math.atan(25 / d);
                double headOn = Utils.normalRelativeAngle(a - w.ang) / sig;
                double linear = Utils.normalRelativeAngle(a - w.lin) / sig;
                danger = Math.exp(-headOn * headOn / 2) + Math.exp(-linear * linear / 2);
                break;
            }
        }
        // position in the arena: mild pull to the centre (also keeps us in the BorderSentry's safe zone)
        return danger + 0.15 * distCenter(px, py) / 566;
    }
}
