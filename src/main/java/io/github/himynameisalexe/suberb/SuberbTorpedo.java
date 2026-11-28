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
 * identification (FFI). This controller:
 * <ol>
 * <li>Reads the aim point {@code x,y,z} and, optionally, the parent's heading and speed at launch
 * from {@code missionData}.</li>
 * <li>Runs toward the aim point at full throttle while clearing terrain.</li>
 * <li>Turns on active sonar once within acquisition range and homes on the return closest to the
 * expected target, ignoring returns that are probably its own parent submarine.</li>
 * </ol>
 */
public class SuberbTorpedo implements TorpedoController {

	private static final double ACQUISITION_RANGE_METERS = 1_600.0;
	private static final double FLOOR_CLEARANCE_METERS = 35.0;
	private static final double MIN_SURFACE_DEPTH = -12.0;

	/** Returns within this distance of where we think our parent is are ignored... */
	private static final double PARENT_SAFE_RADIUS = 350.0;
	/** ...and that bubble grows over time, because the parent may have changed course. */
	private static final double PARENT_UNCERTAINTY_GROWTH = 2.5; // metres per second
	/** Returns behind us are only trusted when well clear of the parent bubble. */
	private static final double REAR_CONE_RADIANS = Math.toRadians(110.0);

	private TerrainMap terrain;
	private double targetX;
	private double targetY;
	private double targetZ = -150.0;
	private boolean hasTarget;

	// Dead-reckoned parent submarine (where we were launched from, and how it was moving).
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
				if (parts.length >= 5) {
					double h = Double.parseDouble(parts[3].trim());
					double s = Double.parseDouble(parts[4].trim());
					if (Double.isFinite(h) && Double.isFinite(s)) {
						parentHeading = h;
						parentSpeed = Math.max(0.0, s);
					}
				}
			} catch (NumberFormatException ignored) {
				hasTarget = false;
			}
		}
	}

	@Override
	public void onTick(TorpedoInput input, TorpedoOutput output) {
		Pose pose = input.self();
		Vec3 pos = pose.position();
		secondsSinceLaunch += input.deltaTimeSeconds();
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
			targetX = hit[0];
			targetY = hit[1];
			if (Double.isFinite(hit[2])) {
				targetZ = hit[2];
			}
			hasTarget = true;
		}

		// 2. Ping with active sonar once near the target area (or if we have no target yet).
		double distToTarget = hasTarget ? Math.hypot(targetX - pos.x(), targetY - pos.y()) : 0.0;
		if (input.activeSonarCooldownTicks() == 0 && (!hasTarget || distToTarget < ACQUISITION_RANGE_METERS)) {
			output.activeSonarPing();
		}

		if (!hasTarget) {
			output.setRudder(0.0);
			output.setSternPlanes(0.0);
			return;
		}

		// 3. Publish our current aim point for the 3D viewer and replays.
		output.publishTarget(targetX, targetY, targetZ);

		// 4. Steer toward the target while staying above the sea floor and below the surface.
		double desiredHeading = normalizeAngle(Math.atan2(targetX - pos.x(), targetY - pos.y()));
		double headingError = shortestAngleDelta(pose.heading(), desiredHeading);
		double rudder = Math.clamp(headingError / Math.toRadians(25.0), -1.0, 1.0);

		double safeDepth = applyTerrainClearance(pos, pose.heading(), targetZ);
		double depthError = safeDepth - pos.z();
		double desiredPitch = Math.clamp(Math.atan2(depthError, Math.max(distToTarget, 60.0)), -Math.toRadians(35.0),
				Math.toRadians(35.0));
		double pitchError = desiredPitch - pose.pitch();
		double sternPlanes = Math.clamp(pitchError / Math.toRadians(15.0), -1.0, 1.0);

		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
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
	 * probably our own parent submarine. Returns {@code {x, y, depth}} or {@code null}.
	 */
	private double[] findBestActiveReturn(TorpedoInput input, Pose pose) {
		Vec3 pos = pose.position();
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
			// Closest to the expected target wins; with no expectation, the strongest echo wins.
			double score = hasTarget ? Math.hypot(x - targetX, y - targetY) : -c.signalExcess();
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
		double bubble = PARENT_SAFE_RADIUS + PARENT_UNCERTAINTY_GROWTH * secondsSinceLaunch;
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
