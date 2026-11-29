package io.github.himynameisalexe.suberb;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoInput;
import se.hirt.searobots.api.TorpedoLaunchContext;
import se.hirt.searobots.api.TorpedoOutput;
import se.hirt.searobots.api.Vec3;

/**
 * Suberb's autonomous torpedo controller.
 * <p>
 * After launch, a torpedo has no communication link to its parent submarine and no friend-or-foe
 * identification (FFI). Everything it knows comes from {@code missionData}:
 * {@code x,y,z[,parentHeading,parentSpeed[,flags,targetVx,targetVy,gateRadius[,fixX,fixY]]]}, where the
 * parent heading and speed are where the submarine <i>plans</i> to go, fixX,fixY is the target's last
 * fixed position (the aim point already includes the lead), and {@code flags} switch on the
 * improved behaviours (each benchmarked separately):
 * <ul>
 * <li>{@code L} lead: aim at the intercept point using the target's estimated velocity, refined
 * from successive sonar fixes, instead of chasing its last position.</li>
 * <li>{@code P} passive: steer on passive sonar bearings between pings (the torpedo hears a
 * submarine at 1-2 km even at full speed).</li>
 * <li>{@code G} gate: only accept contacts near where the target can be, so a torpedo that missed
 * cannot wander off and lock onto us.</li>
 * <li>{@code S} search: after arriving without a target, circle the predicted target position.</li>
 * <li>{@code D} self-destruct when lost for long or nearly out of fuel, well clear of the parent.</li>
 * <li>{@code F} wider parent bubble (6 m/s growth instead of 2.5).</li>
 * <li>{@code R} rudder limit 0.7: the torpedo's rudder stalls past 30 degrees, and 0.7 turns ~37%
 * faster than full rudder.</li>
 * </ul>
 * Without flags it behaves like the original: run at the aim point, ping within 1.6 km, home on
 * the return closest to the expected target, ignoring returns that are probably the parent.
 */
public class SuberbTorpedo implements TorpedoController {

	private static final double ACQUISITION_RANGE_METERS = 1_600.0;
	private static final double FLOOR_CLEARANCE_METERS = 35.0;
	private static final double MIN_SURFACE_DEPTH = -12.0;

	/** Returns within this distance of where we think our parent is are ignored... */
	private static final double PARENT_SAFE_RADIUS = 350.0;
	/** ...and that bubble grows over time, because the parent may have changed course. */
	private static final double PARENT_UNCERTAINTY_GROWTH = 2.5; // metres per second
	private static final double PARENT_UNCERTAINTY_GROWTH_WIDE = 6.0;
	/** Returns behind us are only trusted when well clear of the parent bubble. */
	private static final double REAR_CONE_RADIANS = Math.toRadians(110.0);

	private static final double TORPEDO_SPEED = 22.0;
	private static final double MAX_TARGET_SPEED = 16.0;
	private static final double MAX_LEAD_METERS = 700.0;
	/** Gate: how fast the area the target can be in grows while we have no fix. */
	private static final double GATE_GROWTH = 8.0; // metres per second
	private static final double GATE_MAX = 2_500.0;
	private static final double SEARCH_RADIUS = 400.0;
	private static final double SELF_DESTRUCT_LOST_SECONDS = 45.0;
	private static final double SELF_DESTRUCT_PARENT_CLEARANCE = 600.0;

	private TerrainMap terrain;
	private double targetX;
	private double targetY;
	private double targetZ = -150.0;
	private boolean hasTarget;

	// Target motion estimate (flags L/P/G/S).
	private double targetVx = Double.NaN;
	private double targetVy = Double.NaN;
	private double lastFixX = Double.NaN;
	private double lastFixY = Double.NaN;
	private double lastFixTime = Double.NaN;
	private double gateRadius = 800.0;
	private boolean haveBaseFix;
	private double baseFixX;
	private double baseFixY;
	private double baseFixTime;
	private double secondsWithoutFix;
	private double searchAngle;
	private boolean arrivedWithoutTarget;

	private boolean leadFlag;
	private boolean passiveFlag;
	private boolean gateFlag;
	private boolean searchFlag;
	private boolean destructFlag;
	private double parentGrowth = PARENT_UNCERTAINTY_GROWTH;
	private double rudderLimit = 1.0;
	private static final double RUDDER_LIMIT_FLAG_R = 0.7;

	// Dead-reckoned parent submarine (where we were launched from, and how it planned to move).
	private Vec3 launchPos;
	private double parentHeading = Double.NaN;
	private double parentSpeed;
	private double secondsSinceLaunch;

	/** Decoy depth: deep enough not to be classified as a surface ship (shallower than -30 m). */
	private static final double DECOY_DEPTH = -160.0;
	/** Decoys ping this often so the enemy hears an "active submarine" far away from us. */
	private static final long DECOY_PING_TICKS = 500; // 10 seconds at 50 Hz
	private static final double DECOY_BOUNDARY_MARGIN = 700.0;

	private boolean decoy;
	private double decoyHeading;
	private double decoyThrottle;
	private BattleArea battleArea;
	private long ticks;

	@Override
	public void onLaunch(TorpedoLaunchContext context) {
		this.terrain = context.terrain();
		this.battleArea = context.config() != null ? context.config().battleArea() : null;
		this.launchPos = context.launchPosition();
		this.parentHeading = context.launchHeading();
		this.secondsSinceLaunch = 0.0;
		String data = context.missionData();
		if (data == null || data.isBlank()) {
			return;
		}
		if (data.startsWith("DECOY")) {
			parseDecoy(data);
			return;
		}
		String[] parts = data.split(",");
		if (parts.length >= 2) {
			try {
				targetX = Double.parseDouble(parts[0].trim());
				targetY = Double.parseDouble(parts[1].trim());
				if (parts.length >= 3) {
					targetZ = Double.parseDouble(parts[2].trim());
				}
				hasTarget = Double.isFinite(targetX) && Double.isFinite(targetY) && Double.isFinite(targetZ);
			} catch (NumberFormatException ignored) {
				hasTarget = false;
			}
			// The aim point is where the target is expected to be at the start.
			lastFixX = targetX;
			lastFixY = targetY;
			lastFixTime = 0.0;
			// Optional fields: a bad one must not cost us the aim point.
			try {
				if (parts.length >= 5) {
					double h = Double.parseDouble(parts[3].trim());
					double s = Double.parseDouble(parts[4].trim());
					if (Double.isFinite(h) && Double.isFinite(s)) {
						parentHeading = h;
						parentSpeed = Math.max(0.0, s);
					}
				}
				if (parts.length >= 6) {
					String flags = parts[5].trim();
					leadFlag = flags.indexOf('L') >= 0;
					passiveFlag = flags.indexOf('P') >= 0;
					gateFlag = flags.indexOf('G') >= 0;
					searchFlag = flags.indexOf('S') >= 0;
					destructFlag = flags.indexOf('D') >= 0;
					if (flags.indexOf('F') >= 0) {
						parentGrowth = PARENT_UNCERTAINTY_GROWTH_WIDE;
					}
					if (flags.indexOf('R') >= 0) {
						rudderLimit = RUDDER_LIMIT_FLAG_R;
					}
				}
				if (parts.length >= 8) {
					double vx = Double.parseDouble(parts[6].trim());
					double vy = Double.parseDouble(parts[7].trim());
					if (Double.isFinite(vx) && Double.isFinite(vy) && Math.hypot(vx, vy) <= MAX_TARGET_SPEED) {
						targetVx = vx;
						targetVy = vy;
					}
				}
				if (parts.length >= 9) {
					double g = Double.parseDouble(parts[8].trim());
					if (Double.isFinite(g) && g > 0) {
						gateRadius = g;
					}
				}
				if (parts.length >= 11) {
					// The aim point is already led by the sub. Predict from where the target is
					// now, or the lead would be applied twice.
					double fx = Double.parseDouble(parts[9].trim());
					double fy = Double.parseDouble(parts[10].trim());
					if (Double.isFinite(fx) && Double.isFinite(fy) && Double.isFinite(targetVx) && Double.isFinite(targetVy)) {
						lastFixX = fx;
						lastFixY = fy;
					}
				}
			} catch (NumberFormatException ignored) {
				// keep what parsed so far
			}
		}
	}

	@Override
	public void onTick(TorpedoInput input, TorpedoOutput output) {
		try {
			steer(input, output);
		} catch (RuntimeException e) {
			// An exception would forfeit the parent's match: keep running straight instead.
			output.setThrottle(1.0);
			output.setRudder(0.0);
			output.setSternPlanes(0.0);
		}
	}

	private void steer(TorpedoInput input, TorpedoOutput output) {
		Pose pose = input.self();
		Vec3 pos = pose.position();
		double dt = input.deltaTimeSeconds();
		secondsSinceLaunch += dt;
		ticks++;
		if (decoy) {
			runDecoy(input, output, pose);
			return;
		}

		// Keep full throttle so the negatively buoyant torpedo maintains lift and control authority.
		output.setThrottle(1.0);

		// 1. Update our aim point if we got a believable active sonar return this tick.
		double[] hit = findBestActiveReturn(input, pose);
		if (hit != null) {
			acceptFix(hit[0], hit[1]);
			if (Double.isFinite(hit[2])) {
				targetZ = hit[2];
			}
			hasTarget = true;
		} else {
			secondsWithoutFix += dt;
			if (passiveFlag && hasTarget) {
				steerEstimateOnPassiveBearing(input, pose);
			}
		}

		// 2. Ping with active sonar once near the target area (or if we have no target yet).
		double[] predicted = predictedTarget();
		double distToTarget = hasTarget ? Math.hypot(predicted[0] - pos.x(), predicted[1] - pos.y()) : 0.0;
		if (input.activeSonarCooldownTicks() == 0 && (!hasTarget || distToTarget < ACQUISITION_RANGE_METERS)) {
			output.activeSonarPing();
		}

		if (!hasTarget) {
			output.setRudder(0.0);
			output.setSternPlanes(0.0);
			return;
		}

		// 3. Lost: circle where the target should be, or blow ourselves up well away from the parent.
		double aimX = predicted[0];
		double aimY = predicted[1];
		if ((searchFlag || destructFlag) && secondsWithoutFix > 8.0 && distToTarget < 250.0) {
			arrivedWithoutTarget = true;
		}
		if (destructFlag && safeToSelfDestruct(pos)
				&& ((arrivedWithoutTarget && secondsWithoutFix > SELF_DESTRUCT_LOST_SECONDS) || input.fuelRemaining() < 2.0)) {
			output.detonate();
			return;
		}
		if (searchFlag && arrivedWithoutTarget && secondsWithoutFix > 8.0) {
			searchAngle += dt * TORPEDO_SPEED / SEARCH_RADIUS;
			aimX = predicted[0] + Math.sin(searchAngle) * SEARCH_RADIUS;
			aimY = predicted[1] + Math.cos(searchAngle) * SEARCH_RADIUS;
		} else if (leadFlag) {
			double[] lead = interceptPoint(pos, predicted, Double.isFinite(targetVx) ? targetVx : 0.0,
					Double.isFinite(targetVy) ? targetVy : 0.0);
			aimX = lead[0];
			aimY = lead[1];
		}

		// 4. Publish our current aim point for the 3D viewer and replays.
		output.publishTarget(aimX, aimY, targetZ);

		// 5. Steer toward the aim point while staying above the sea floor and below the surface.
		double desiredHeading = normalizeAngle(Math.atan2(aimX - pos.x(), aimY - pos.y()));
		double headingError = shortestAngleDelta(pose.heading(), desiredHeading);
		double rudder = Math.clamp(headingError / Math.toRadians(25.0), -rudderLimit, rudderLimit);

		double aimDist = Math.hypot(aimX - pos.x(), aimY - pos.y());
		double safeDepth = applyTerrainClearance(pos, pose.heading(), targetZ);
		double depthError = safeDepth - pos.z();
		double desiredPitch = Math.clamp(Math.atan2(depthError, Math.max(aimDist, 60.0)), -Math.toRadians(35.0),
				Math.toRadians(35.0));
		double pitchError = desiredPitch - pose.pitch();
		double sternPlanes = Math.clamp(pitchError / Math.toRadians(15.0), -1.0, 1.0);

		output.setRudder(Double.isFinite(rudder) ? rudder : 0.0);
		output.setSternPlanes(Double.isFinite(sternPlanes) ? sternPlanes : 0.0);
	}

	// ── Target estimate ─────────────────────────────────────────────

	/** Where the target should be now: last fix moved along its estimated velocity. */
	private double[] predictedTarget() {
		if (!(leadFlag || gateFlag || searchFlag) || !Double.isFinite(lastFixTime)) {
			return new double[] {targetX, targetY};
		}
		double age = secondsSinceLaunch - lastFixTime;
		double vx = Double.isFinite(targetVx) ? targetVx : 0.0;
		double vy = Double.isFinite(targetVy) ? targetVy : 0.0;
		return new double[] {lastFixX + vx * age, lastFixY + vy * age};
	}

	private void acceptFix(double x, double y) {
		double now = secondsSinceLaunch;
		// Velocity from fixes at least 3 s apart: single fixes are tens of metres off.
		double baseAge = now - baseFixTime;
		if (haveBaseFix && baseAge >= 3.0 && baseAge <= 12.0) {
			double vx = (x - baseFixX) / baseAge;
			double vy = (y - baseFixY) / baseAge;
			double speed = Math.hypot(vx, vy);
			if (speed > MAX_TARGET_SPEED) {
				vx *= MAX_TARGET_SPEED / speed;
				vy *= MAX_TARGET_SPEED / speed;
			}
			targetVx = Double.isFinite(targetVx) ? 0.5 * targetVx + 0.5 * vx : vx;
			targetVy = Double.isFinite(targetVy) ? 0.5 * targetVy + 0.5 * vy : vy;
		}
		if (!haveBaseFix || baseAge >= 3.0) {
			baseFixX = x;
			baseFixY = y;
			baseFixTime = now;
			haveBaseFix = true;
		}
		lastFixX = x;
		lastFixY = y;
		lastFixTime = now;
		targetX = x;
		targetY = y;
		secondsWithoutFix = 0.0;
		arrivedWithoutTarget = false;
	}

	/** Moves the predicted target onto the passive bearing that best matches it, keeping the range. */
	private void steerEstimateOnPassiveBearing(TorpedoInput input, Pose pose) {
		Vec3 pos = pose.position();
		double[] predicted = predictedTarget();
		double range = Math.hypot(predicted[0] - pos.x(), predicted[1] - pos.y());
		if (range < 50.0) {
			return;
		}
		double expectedBearing = Math.atan2(predicted[0] - pos.x(), predicted[1] - pos.y());
		double window = Math.clamp(Math.atan2(currentGate(), range), Math.toRadians(8.0), Math.toRadians(40.0));
		SonarContact best = null;
		double bestError = window;
		for (SonarContact c : input.sonarContacts()) {
			if (c.isActive() || c.classification() == SonarContact.Classification.TORPEDO) {
				continue;
			}
			double error = Math.abs(shortestAngleDelta(expectedBearing, c.bearing()));
			if (error < bestError) {
				double x = pos.x() + Math.sin(c.bearing()) * range;
				double y = pos.y() + Math.cos(c.bearing()) * range;
				if (!isProbablyParent(x, y, pose, c.bearing())) {
					bestError = error;
					best = c;
				}
			}
		}
		if (best == null) {
			return;
		}
		double x = pos.x() + Math.sin(best.bearing()) * range;
		double y = pos.y() + Math.cos(best.bearing()) * range;
		// Nudge the last fix so that the prediction lines up with the bearing.
		lastFixX += 0.3 * (x - predicted[0]);
		lastFixY += 0.3 * (y - predicted[1]);
	}

	private double currentGate() {
		return Math.min(GATE_MAX, gateRadius + GATE_GROWTH * secondsWithoutFix);
	}

	/** Where to aim so we meet a target at {@code predicted} moving with {@code (vx, vy)}. */
	private static double[] interceptPoint(Vec3 from, double[] predicted, double vx, double vy) {
		double ax = predicted[0];
		double ay = predicted[1];
		for (int i = 0; i < 4; i++) {
			double t = Math.hypot(ax - from.x(), ay - from.y()) / TORPEDO_SPEED;
			ax = predicted[0] + vx * t;
			ay = predicted[1] + vy * t;
		}
		double lead = Math.hypot(ax - predicted[0], ay - predicted[1]);
		if (lead > MAX_LEAD_METERS) {
			double s = MAX_LEAD_METERS / lead;
			ax = predicted[0] + (ax - predicted[0]) * s;
			ay = predicted[1] + (ay - predicted[1]) * s;
		}
		return new double[] {ax, ay};
	}

	private boolean safeToSelfDestruct(Vec3 pos) {
		double bubble = PARENT_SAFE_RADIUS + parentGrowth * secondsSinceLaunch;
		return distanceToParent(pos.x(), pos.y()) > Math.max(SELF_DESTRUCT_PARENT_CLEARANCE, 0.5 * bubble);
	}

	// ── Decoy mode ──────────────────────────────────────────────────

	private void parseDecoy(String data) {
		String[] parts = data.split(",");
		try {
			decoyHeading = parts.length > 1 ? Double.parseDouble(parts[1].trim()) : parentHeading;
			decoyThrottle = parts.length > 2 ? Double.parseDouble(parts[2].trim()) : 0.3;
		} catch (NumberFormatException e) {
			decoyHeading = parentHeading;
			decoyThrottle = 0.3;
		}
		if (!Double.isFinite(decoyHeading)) {
			decoyHeading = 0.0;
		}
		decoyThrottle = Double.isFinite(decoyThrottle) ? Math.clamp(decoyThrottle, 0.1, 1.0) : 0.3;
		decoy = true;
	}

	/**
	 * Runs slowly on a fixed course (below the 18 m/s "torpedo" classification threshold, so the
	 * enemy's sonar takes it for a submarine), turning back from the battle-area edge, and pings
	 * every few seconds like a hunting submarine would.
	 */
	private void runDecoy(TorpedoInput input, TorpedoOutput output, Pose pose) {
		Vec3 pos = pose.position();
		output.setThrottle(decoyThrottle);
		if (battleArea != null && battleArea.distanceToBoundary(pos.x(), pos.y()) < DECOY_BOUNDARY_MARGIN) {
			decoyHeading = normalizeAngle(Math.atan2(-pos.x(), -pos.y())); // head back toward the centre
		}
		if (ticks % DECOY_PING_TICKS == 0 && input.activeSonarCooldownTicks() == 0) {
			output.activeSonarPing();
		}
		double headingError = shortestAngleDelta(pose.heading(), decoyHeading);
		output.setRudder(Math.clamp(headingError / Math.toRadians(25.0), -1.0, 1.0));
		double safeDepth = applyTerrainClearance(pos, pose.heading(), DECOY_DEPTH);
		double desiredPitch = Math.clamp(Math.atan2(safeDepth - pos.z(), 200.0), -Math.toRadians(25.0),
				Math.toRadians(25.0));
		output.setSternPlanes(Math.clamp((desiredPitch - pose.pitch()) / Math.toRadians(15.0), -1.0, 1.0));
	}

	/**
	 * Picks the active return closest to where we expect the target, skipping returns that are
	 * probably our own parent submarine (and, with the gate flag, returns too far from where the
	 * target can be). Returns {@code {x, y, depth}} or {@code null}.
	 */
	private double[] findBestActiveReturn(TorpedoInput input, Pose pose) {
		Vec3 pos = pose.position();
		double[] predicted = predictedTarget();
		double gate = currentGate();
		double[] best = null;
		double bestScore = Double.POSITIVE_INFINITY;
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() == SonarContact.Classification.TORPEDO || !(c.range() > 0)) {
				continue;
			}
			double x = pos.x() + Math.sin(c.bearing()) * c.range();
			double y = pos.y() + Math.cos(c.bearing()) * c.range();
			if (isProbablyParent(x, y, pose, c.bearing())) {
				continue;
			}
			double fromExpected = Math.hypot(x - predicted[0], y - predicted[1]);
			if (gateFlag && hasTarget && fromExpected > gate) {
				continue;
			}
			// Closest to the expected target wins; with no expectation, the strongest echo wins.
			double score = hasTarget ? fromExpected : -c.signalExcess();
			if (score < bestScore) {
				bestScore = score;
				best = new double[] {x, y, c.estimatedDepth()};
			}
		}
		return best;
	}

	private double distanceToParent(double x, double y) {
		if (launchPos == null || !Double.isFinite(parentHeading)) {
			return Double.POSITIVE_INFINITY;
		}
		double travelled = parentSpeed * secondsSinceLaunch;
		double parentX = launchPos.x() + Math.sin(parentHeading) * travelled;
		double parentY = launchPos.y() + Math.cos(parentHeading) * travelled;
		return Math.hypot(x - parentX, y - parentY);
	}

	private boolean isProbablyParent(double x, double y, Pose pose, double bearing) {
		if (launchPos == null || !Double.isFinite(parentHeading)) {
			return false;
		}
		double distanceToParent = distanceToParent(x, y);
		double bubble = PARENT_SAFE_RADIUS + parentGrowth * secondsSinceLaunch;
		if (distanceToParent < bubble) {
			return true;
		}
		// Our parent is normally behind us, so be extra careful with echoes from astern.
		boolean astern = Math.abs(shortestAngleDelta(pose.heading(), bearing)) > REAR_CONE_RADIANS;
		return astern && distanceToParent < 2.0 * bubble;
	}

	private double applyTerrainClearance(Vec3 pos, double heading, double desiredDepth) {
		if (terrain == null) {
			return Math.min(desiredDepth, MIN_SURFACE_DEPTH);
		}
		double floorHere = terrain.elevationAt(pos.x(), pos.y());
		double floorAhead = terrain.elevationAt(pos.x() + Math.sin(heading) * 150.0,
				pos.y() + Math.cos(heading) * 150.0);
		double safeFloor = Math.max(floorHere, floorAhead) + FLOOR_CLEARANCE_METERS;
		return Math.min(Math.max(desiredDepth, safeFloor), MIN_SURFACE_DEPTH);
	}

	private static double normalizeAngle(double radians) {
		double a = radians % (2.0 * Math.PI);
		return a < 0 ? a + 2.0 * Math.PI : a;
	}

	private static double shortestAngleDelta(double from, double to) {
		double diff = normalizeAngle(to - from);
		return diff > Math.PI ? diff - 2.0 * Math.PI : diff;
	}
}
