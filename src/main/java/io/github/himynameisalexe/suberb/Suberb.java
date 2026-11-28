package io.github.himynameisalexe.suberb;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.FiringSolution;
import se.hirt.searobots.api.MatchConfig;
import se.hirt.searobots.api.MatchContext;
import se.hirt.searobots.api.MatchResult;
import se.hirt.searobots.api.PathPlanner;
import se.hirt.searobots.api.Pose;
import se.hirt.searobots.api.Purpose;
import se.hirt.searobots.api.SonarContact;
import se.hirt.searobots.api.SonarTrack;
import se.hirt.searobots.api.StrategicWaypoint;
import se.hirt.searobots.api.SubmarineController;
import se.hirt.searobots.api.SubmarineInput;
import se.hirt.searobots.api.SubmarineOutput;
import se.hirt.searobots.api.TerrainMap;
import se.hirt.searobots.api.TorpedoController;
import se.hirt.searobots.api.TorpedoLaunchCommand;
import se.hirt.searobots.api.Vec3;
import se.hirt.searobots.api.Waypoint;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Suberb: an autonomous SeaRobots submarine, grown from the SeaRobots starter template.
 * <p>
 * Improvements over the starter:
 * <ul>
 * <li><b>Lead targeting:</b> torpedoes are aimed at the predicted intercept point, not where the
 * enemy is right now.</li>
 * <li><b>Friend-or-foe hints:</b> each torpedo is told our heading and speed at launch so it can
 * ignore sonar returns that are probably us (see {@link SuberbTorpedo}).</li>
 * <li><b>Terrain-aware in every mode:</b> when the straight line toward the goal crosses shallow
 * water, the built-in A* planner routes around it while evading, tracking, and pursuing too.</li>
 * <li><b>Smarter evasion:</b> only torpedoes heading toward us trigger evasion; we pick the beam
 * side that stays inside the battle area, has deep water ahead and needs the least turning, and
 * change depth away from the torpedo.</li>
 * <li><b>Counter-fire:</b> when a torpedo comes at us we immediately fire one back along its
 * bearing toward its launcher, and keep pinging and shooting while we evade.</li>
 * <li><b>CPU-safe planning:</b> A* detours are re-planned at most every few seconds, keeping us far
 * below the league's CPU cap.</li>
 * </ul>
 * <b>Coordinate conventions in SeaRobots:</b>
 * <ul>
 * <li>World axes: {@code +x} is east, {@code +y} is north, {@code z} is negative depth in metres
 * ({@code 0} = surface, {@code -200} = 200 m deep).</li>
 * <li>Heading &amp; bearing: radians clockwise from north ({@code 0} = north, {@code pi/2} =
 * east).</li>
 * <li>Actuators: rudder {@code -1} (port) to {@code +1} (starboard), stern planes {@code -1} (dive)
 * to {@code +1} (climb), throttle {@code -1..+1}, ballast {@code 0.5} = neutral buoyancy.</li>
 * </ul>
 */
public class Suberb implements SubmarineController {

	// ── Tactics switches (each one was benchmarked on its own) ───────
	//
	// Benchmark: 66 games against each of Default, Gemini, Claude and Codex (264 games, seed
	// 202612, 30 combat minutes), as wins - losses - draws:
	//   none of these switches        87 - 110 -  67
	//   STEALTH                       71 -  77 - 116
	//   COUNTER_FIRE                  95 -  67 - 102   <- shipped
	//   STEALTH + COUNTER_FIRE        62 -  71 - 131
	//   all three                     35 - 128 - 101

	/**
	 * Run slow and deep, ping rarely and shoot from further away. Speed costs 2 dB of noise per m/s
	 * plus up to 15 dB of cavitation, and cavitation starts later the deeper we are. It makes us
	 * harder to kill but turns many wins into draws, so it is off for now.
	 */
	private static final boolean STEALTH = false;
	/** When a torpedo comes at us, immediately fire one back along its bearing, then keep shooting while evading. */
	private static final boolean COUNTER_FIRE = true;
	/**
	 * Launch a slow, noisy, pinging decoy torpedo at the start so the enemy chases a fake
	 * "submarine". Torpedoes slower than 18 m/s are classified as submarines, but Gemini still
	 * tracked us rather than the decoy, and losing a torpedo of eight hurt: off.
	 */
	private static final boolean OPENING_DECOY = false;

	// ── Tuning constants ─────────────────────────────────────────────

	private static final double CRUISE_DEPTH = STEALTH ? -260.0 : -180.0;
	private static final double MIN_SURFACE_DEPTH = -35.0;
	private static final double FLOOR_CLEARANCE = 75.0;
	private static final double BOUNDARY_MARGIN = 1_100.0;
	private static final double BOUNDARY_MARGIN_PER_MPS = 50.0;

	// Top speed is ~15 m/s and speed grows with the square root of throttle.
	private static final double PATROL_THROTTLE = STEALTH ? 0.14 : 0.45; // ~5.6 vs ~10 m/s
	private static final double PURSUE_THROTTLE = STEALTH ? 0.25 : 0.70; // ~7.5 vs ~12.5 m/s
	private static final double EVADE_THROTTLE = 1.00;

	private static final double WAYPOINT_ARRIVAL_METERS = 250.0;
	private static final double FIRING_RANGE_METERS = STEALTH ? 3_500.0 : 2_400.0;
	private static final double FIRING_ALIGN_RADIANS = Math.toRadians(35.0);
	/**
	 * Proximity fuse distance (5-30 m allowed). Blast damage is 1200 * (1 - d/50)^2, so 18 m deals
	 * ~490 damage and 10 m ~770. In a 264-game benchmark a 10 m fuse plus closest-approach
	 * self-detonation won no more games than 18 m, so we keep the simpler setup.
	 */
	private static final double FUSE_RADIUS = 18.0;
	private static final long TORPEDO_COOLDOWN_TICKS = 600; // 12 seconds at 50 Hz
	private static final long PING_INTERVAL_TICKS = STEALTH ? 1_500 : 500; // 30 vs 10 seconds at 50 Hz
	private static final long EVADE_DURATION_TICKS = 900; // 18 seconds at 50 Hz
	private static final double CONTACT_EXPIRE_SECONDS = 45.0;

	/** Rough torpedo cruise speed, used to predict where the enemy will be when it arrives. */
	private static final double TORPEDO_SPEED_ESTIMATE = 22.0;
	/** Never lead the target by more than this, so a noisy speed estimate cannot throw us far off. */
	private static final double MAX_LEAD_METERS = 900.0;

	/** How far ahead we check for shallow water before deciding to route around it. */
	private static final double TERRAIN_LOOKAHEAD_METERS = 800.0;
	private static final long DETOUR_REPLAN_TICKS = 250; // 5 seconds at 50 Hz

	/**
	 * Our own torpedoes are heard as torpedo contacts too. For this long after a launch, a torpedo
	 * contact close to the launch bearing whose heading is unknown is assumed to be ours.
	 */
	private static final long OWN_TORPEDO_MEMORY_TICKS = 40 * 50;
	private static final double OWN_TORPEDO_BEARING_TOLERANCE = Math.toRadians(25.0);

	/**
	 * Counter-fire: the enemy usually launches from ~3.3 km and its torpedo comes more or less
	 * straight at us, so the launcher is roughly this far out along the torpedo's bearing.
	 */
	private static final double COUNTER_FIRE_RANGE = 3_300.0;
	private static final long COUNTER_FIRE_MIN_GAP_TICKS = 150; // 3 seconds at 50 Hz

	/**
	 * Decoy: torpedoes faster than 18 m/s are classified as torpedoes, anything slower as a
	 * submarine. At 30% throttle a torpedo runs ~12.6 m/s and is louder than a creeping sub.
	 */
	private static final long DECOY_LAUNCH_TICK = 100; // 2 seconds in, once the tube is ready
	private static final double DECOY_THROTTLE = 0.30;
	private static final double DECOY_SPEED = 12.6;
	private static final double DECOY_RUN_METERS = 3_000.0; // 240 s of fuel at DECOY_SPEED
	private static final long DECOY_LIFETIME_TICKS = 300 * 50; // fuel plus a little coasting
	private static final double DECOY_BEARING_TOLERANCE = Math.toRadians(10.0);
	private static final double DECOY_POSITION_TOLERANCE = 600.0;

	// ── Match state (reset in onMatchStart) ──────────────────────────

	private MatchConfig config;
	private TerrainMap terrain;
	private BattleArea battleArea;
	private PathPlanner pathPlanner;
	private SonarTrack targetTrack;

	private final List<StrategicWaypoint> objectives = new ArrayList<>();
	private int objectiveIndex;

	private List<Vec3> route = List.of();
	private int routeIndex;
	private int patrolPointIndex;

	private List<Vec3> detour = List.of();
	private int detourIndex;
	private long lastDetourPlanTick;
	private double detourGoalX;
	private double detourGoalY;

	private double lastKnownTargetDepth = CRUISE_DEPTH;
	private double lastTargetBearing = Double.NaN;
	private long lastTorpedoTick = -TORPEDO_COOLDOWN_TICKS;
	private double lastLaunchBearing = Double.NaN;
	private long lastPingTick = -PING_INTERVAL_TICKS;
	private long evadeUntilTick = -1;
	private double evadeHeading;
	private double evadeDepth = -240.0;
	private int evadeSide = -1;

	private boolean decoyLaunched;
	private long decoyLaunchTick;
	private double decoyLaunchX;
	private double decoyLaunchY;
	private double decoyHeading;

	// ── Identity ─────────────────────────────────────────────────────

	@Override
	public String name() {
		return "Suberb";
	}

	@Override
	public String shortName() {
		return "SB";
	}

	@Override
	public TorpedoController createTorpedoController() {
		return new SuberbTorpedo();
	}

	// ── Match lifecycle ──────────────────────────────────────────────

	@Override
	public void onMatchStart(MatchContext context) {
		this.config = context.config();
		this.terrain = context.terrain();
		this.battleArea = config.battleArea();

		// Built-in A* path planner: avoids cells shallower than -90 m with a 250 m safety margin.
		this.pathPlanner = new PathPlanner(terrain, -90.0, 250.0, 100.0);

		// Built-in contact tracker: retains and coasts the engine's sonar/TMA position fixes.
		this.targetTrack = new SonarTrack(config.maxSubSpeed());

		this.route = List.of();
		this.routeIndex = 0;
		this.patrolPointIndex = 0;
		this.objectiveIndex = 0;
		this.detour = List.of();
		this.detourIndex = 0;
		this.lastDetourPlanTick = -DETOUR_REPLAN_TICKS;
		this.lastKnownTargetDepth = CRUISE_DEPTH;
		this.lastTargetBearing = Double.NaN;
		this.lastTorpedoTick = -TORPEDO_COOLDOWN_TICKS;
		this.lastLaunchBearing = Double.NaN;
		this.lastPingTick = -PING_INTERVAL_TICKS;
		this.evadeUntilTick = -1;
		this.evadeDepth = -240.0;
		this.evadeSide = -1;
		this.decoyLaunched = false;
	}

	@Override
	public void setObjectives(List<StrategicWaypoint> mandatoryObjectives) {
		objectives.clear();
		if (mandatoryObjectives != null) {
			objectives.addAll(mandatoryObjectives);
		}
		objectiveIndex = 0;
		route = List.of();
	}

	@Override
	public void onMatchEnd(MatchResult result) {
		// Nothing to clean up; all per-match state is reset in onMatchStart().
	}

	// ── Main decision loop (called 50 times per second of sim time) ──

	@Override
	public void onTick(SubmarineInput input, SubmarineOutput output) {
		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		long tick = input.tick();

		// 0. Opening move: send a decoy off to draw the enemy's attention.
		maybeLaunchDecoy(input, output, pose);

		// 1. Inspect sonar contacts: separate incoming torpedoes from enemy submarines.
		SonarContact torpedoThreat = findIncomingTorpedo(input);
		SonarContact subContact = findBestSubmarineContact(input);

		// 2. Update our contact track so we remember the enemy between pings.
		if (subContact != null) {
			lastTargetBearing = subContact.bearing();
			if (Double.isFinite(subContact.estimatedDepth())) {
				lastKnownTargetDepth = subContact.estimatedDepth();
			}
		}
		SonarTrack.Estimate track = targetTrack.update(pos, subContact, input.deltaTimeSeconds()).orElse(null);
		if (track != null && track.secondsSinceContact() > CONTACT_EXPIRE_SECONDS) {
			targetTrack.reset();
			track = null;
			lastTargetBearing = Double.NaN;
		}
		if (track != null) {
			double aliveBelief = Math.max(0.1, 1.0 - track.secondsSinceContact() / CONTACT_EXPIRE_SECONDS);
			output.publishContactEstimate(track.toContactEstimate(aliveBelief, "enemy"));
		}

		// 3. Pick a high-level behavior: EVADE -> PURSUE -> TRACK -> PATROL.
		if (torpedoThreat != null) {
			if (tick >= evadeUntilTick) {
				// New threat: commit to one beam side so we do not flip-flop between them.
				evadeSide = chooseEvadeSide(pos, pose.heading(), torpedoThreat.bearing());
				evadeDepth = chooseEvadeDepth(pos, torpedoThreat);
				// Shoot back along the torpedo's bearing before turning away: the launcher is out there.
				counterFire(input, output, torpedoThreat);
			}
			// Run across the torpedo's path. (Running straight away to drain its fuel was tested
			// and lost ~20 more games out of 264, so beam evasion it is.)
			evadeHeading = normalizeAngle(torpedoThreat.bearing() + evadeSide * Math.PI / 2.0);
			evadeUntilTick = tick + EVADE_DURATION_TICKS;
		}

		double desiredHeading;
		double desiredDepth = CRUISE_DEPTH;
		double throttle;

		if (tick < evadeUntilTick) {
			output.setStatus("EVADE");
			double goalX = pos.x() + Math.sin(evadeHeading) * 2_000.0;
			double goalY = pos.y() + Math.cos(evadeHeading) * 2_000.0;
			desiredHeading = routeAroundTerrain(pos, evadeHeading, goalX, goalY, tick, output);
			desiredDepth = evadeDepth;
			throttle = EVADE_THROTTLE;
			if (COUNTER_FIRE && track != null) {
				// The enemy often sprints away from our counter-shot and gives itself away: follow up.
				maybePing(input, output);
				maybeFireTorpedo(input, output, track, true);
			}
		} else if (track != null) {
			output.setStatus("PURSUE");
			double directHeading = bearingTo(pos.x(), pos.y(), track.x(), track.y());
			desiredHeading = routeAroundTerrain(pos, directHeading, track.x(), track.y(), tick, output);
			// Sneaking up deep is quieter; the torpedo handles the depth difference.
			desiredDepth = STEALTH ? CRUISE_DEPTH : clampOperatingDepth(lastKnownTargetDepth);
			throttle = PURSUE_THROTTLE;

			// Ping periodically while hunting so we get a crisp range + depth fix.
			maybePing(input, output);
			maybeFireTorpedo(input, output, track, false);
		} else if (!Double.isNaN(lastTargetBearing)) {
			// We heard a bearing-only passive contact without a range fix yet: turn toward it and ping.
			output.setStatus("TRACK");
			double goalX = pos.x() + Math.sin(lastTargetBearing) * 2_000.0;
			double goalY = pos.y() + Math.cos(lastTargetBearing) * 2_000.0;
			desiredHeading = routeAroundTerrain(pos, lastTargetBearing, goalX, goalY, tick, output);
			throttle = PURSUE_THROTTLE;
			maybePing(input, output);
		} else {
			output.setStatus("PATROL");
			detour = List.of();
			Vec3 waypoint = nextNavigationWaypoint(pos, output);
			desiredHeading = bearingTo(pos.x(), pos.y(), waypoint.x(), waypoint.y());
			desiredDepth = waypoint.z();
			throttle = PATROL_THROTTLE;
		}

		// 4. Safety overrides: stay inside the battle area and clear of the sea floor.
		double speed = input.self().velocity().speed();
		desiredHeading = applyBoundarySafety(pos, Double.isFinite(speed) ? speed : 0.0, desiredHeading);
		desiredDepth = applyTerrainSafety(pos, desiredHeading, desiredDepth, input.recommendedTerrainClearance());

		// 5. Convert desired heading & depth into rudder, stern planes, ballast, and throttle.
		steer(pose, desiredHeading, desiredDepth, throttle, output);
	}

	// ── Sonar & weapons helpers ──────────────────────────────────────

	/**
	 * Returns the strongest torpedo contact that looks like it is coming for us. Torpedoes that are
	 * clearly running away from us (including our own, just after launch) are ignored.
	 */
	private SonarContact findIncomingTorpedo(SubmarineInput input) {
		SonarContact best = null;
		for (List<SonarContact> list : List.of(input.activeSonarReturns(), input.sonarContacts())) {
			for (SonarContact c : list) {
				if (c.classification() == SonarContact.Classification.TORPEDO && isIncoming(c, input.tick())
						&& !isProbablyOurDecoy(c, input) && (best == null || c.signalExcess() > best.signalExcess())) {
					best = c;
				}
			}
		}
		return best;
	}

	private boolean isIncoming(SonarContact torpedo, long tick) {
		double heading = torpedo.estimatedHeading();
		if (Double.isFinite(heading) && torpedo.solutionQuality() > 0.2) {
			// Moving roughly along the bearing from us to it means it is moving away from us.
			return Math.abs(shortestAngleDelta(torpedo.bearing(), heading)) > Math.toRadians(70.0);
		}
		// Heading unknown: shortly after we fired, a torpedo near our launch bearing is probably ours.
		boolean recentlyFired = tick - lastTorpedoTick < OWN_TORPEDO_MEMORY_TICKS && Double.isFinite(lastLaunchBearing);
		return !(recentlyFired
				&& Math.abs(shortestAngleDelta(lastLaunchBearing, torpedo.bearing())) < OWN_TORPEDO_BEARING_TOLERANCE);
	}

	private SonarContact findBestSubmarineContact(SubmarineInput input) {
		// Prefer active sonar returns (they include accurate range and depth).
		SonarContact best = null;
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() != SonarContact.Classification.TORPEDO && !isProbablyOurDecoy(c, input)
					&& (best == null || c.signalExcess() > best.signalExcess())) {
				best = c;
			}
		}
		if (best != null) {
			return best;
		}
		for (SonarContact c : input.sonarContacts()) {
			if (c.classification() != SonarContact.Classification.TORPEDO && !isProbablyOurDecoy(c, input)
					&& (best == null || c.signalExcess() > best.signalExcess())) {
				best = c;
			}
		}
		return best;
	}

	// ── Decoy & counter-fire ─────────────────────────────────────────

	/**
	 * Launches one decoy early in the match: a slow torpedo that the enemy's sonar classifies as a
	 * submarine, sent on the course furthest from our own that stays inside the battle area.
	 */
	private void maybeLaunchDecoy(SubmarineInput input, SubmarineOutput output, Pose pose) {
		if (!OPENING_DECOY || decoyLaunched || input.tick() < DECOY_LAUNCH_TICK
				|| input.self().torpedoesRemaining() <= 0) {
			return;
		}
		Vec3 pos = pose.position();
		double bestHeading = normalizeAngle(pose.heading() + Math.PI);
		double bestScore = Double.NEGATIVE_INFINITY;
		for (int i = 0; i < 12; i++) {
			double heading = i * Math.PI / 6.0;
			double score = Math.abs(shortestAngleDelta(pose.heading(), heading)); // diverge from our course
			double endX = pos.x() + Math.sin(heading) * DECOY_RUN_METERS;
			double endY = pos.y() + Math.cos(heading) * DECOY_RUN_METERS;
			if (!battleArea.contains(endX, endY) || battleArea.distanceToBoundary(endX, endY) < 800.0) {
				score -= 10.0;
			}
			if (!isPathClear(pos, heading, 1_500.0)) {
				score -= 3.0;
			}
			if (score > bestScore) {
				bestScore = score;
				bestHeading = heading;
			}
		}
		String mission = String.format(Locale.ROOT, "DECOY,%.4f,%.3f", bestHeading, DECOY_THROTTLE);
		output.launchTorpedo(new TorpedoLaunchCommand(bestHeading, 0.0, config.minFuseRadius(), mission));
		decoyLaunched = true;
		decoyLaunchTick = input.tick();
		decoyLaunchX = pos.x();
		decoyLaunchY = pos.y();
		decoyHeading = bestHeading;
	}

	/** True if a contact lines up with where our own decoy should be by now. */
	private boolean isProbablyOurDecoy(SonarContact c, SubmarineInput input) {
		if (!decoyLaunched || input.tick() - decoyLaunchTick > DECOY_LIFETIME_TICKS) {
			return false;
		}
		double seconds = (input.tick() - decoyLaunchTick) * input.deltaTimeSeconds();
		double run = Math.min(DECOY_RUN_METERS, DECOY_SPEED * seconds);
		double dx = decoyLaunchX + Math.sin(decoyHeading) * run;
		double dy = decoyLaunchY + Math.cos(decoyHeading) * run;
		Vec3 pos = input.self().pose().position();
		if (c.range() > 0 && Double.isFinite(c.range())) {
			double cx = pos.x() + Math.sin(c.bearing()) * c.range();
			double cy = pos.y() + Math.cos(c.bearing()) * c.range();
			return Math.hypot(cx - dx, cy - dy) < DECOY_POSITION_TOLERANCE;
		}
		if (Math.hypot(dx - pos.x(), dy - pos.y()) < 100.0) {
			return true; // still right next to us: any bearing could be it
		}
		double decoyBearing = bearingTo(pos.x(), pos.y(), dx, dy);
		return Math.abs(shortestAngleDelta(decoyBearing, c.bearing())) < DECOY_BEARING_TOLERANCE;
	}

	/** Fires one torpedo back along an incoming torpedo's bearing, toward where its launcher should be. */
	private void counterFire(SubmarineInput input, SubmarineOutput output, SonarContact threat) {
		if (!COUNTER_FIRE || input.self().torpedoesRemaining() <= 0
				|| input.tick() - lastTorpedoTick < COUNTER_FIRE_MIN_GAP_TICKS) {
			return;
		}
		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		double bearing = threat.bearing();
		double aimX = pos.x() + Math.sin(bearing) * COUNTER_FIRE_RANGE;
		double aimY = pos.y() + Math.cos(bearing) * COUNTER_FIRE_RANGE;
		launchAttackTorpedo(input, output, bearing, aimX, aimY);
		// Deliberately not recording lastLaunchBearing: that would make us ignore the very torpedo
		// we are running from, since it sits on the same bearing.
	}

	private void launchAttackTorpedo(SubmarineInput input, SubmarineOutput output, double bearing, double aimX,
			double aimY) {
		Pose pose = input.self().pose();
		// Mission data: aim point, then our own heading and speed so the torpedo can avoid us.
		double targetZ = clampOperatingDepth(lastKnownTargetDepth);
		double ownSpeed = input.self().velocity().speed();
		String mission = String.format(Locale.ROOT, "%.1f,%.1f,%.1f,%.4f,%.2f", aimX, aimY, targetZ, pose.heading(),
				Double.isFinite(ownSpeed) ? ownSpeed : 0.0);
		output.launchTorpedo(new TorpedoLaunchCommand(bearing, 0.0, FUSE_RADIUS, mission));
		lastTorpedoTick = input.tick();
	}

	private void maybePing(SubmarineInput input, SubmarineOutput output) {
		if (input.activeSonarCooldownTicks() == 0 && input.tick() - lastPingTick >= PING_INTERVAL_TICKS) {
			output.activeSonarPing();
			lastPingTick = input.tick();
		}
	}

	private void maybeFireTorpedo(SubmarineInput input, SubmarineOutput output, SonarTrack.Estimate track,
			boolean anyBearing) {
		if (input.self().torpedoesRemaining() <= 0) {
			return;
		}
		if (input.tick() - lastTorpedoTick < TORPEDO_COOLDOWN_TICKS) {
			return;
		}
		if (track.secondsSinceFix() > 15.0) {
			return;
		}

		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		double distance = Math.hypot(track.x() - pos.x(), track.y() - pos.y());
		if (distance > FIRING_RANGE_METERS || distance < 200.0) {
			return;
		}

		// Aim where the enemy will be when the torpedo gets there.
		double[] aim = interceptPoint(pos, track);
		double bearing = bearingTo(pos.x(), pos.y(), aim[0], aim[1]);
		double headingError = Math.abs(shortestAngleDelta(pose.heading(), bearing));
		// While evading we accept any bearing: the torpedo turns itself toward its aim point.
		if (!anyBearing && headingError > FIRING_ALIGN_RADIANS) {
			return;
		}

		// Publish the firing solution so it shows up in the 3D viewer and replays.
		output.publishFiringSolution(new FiringSolution(track.x(), track.y(), track.estimatedHeading(),
				track.estimatedSpeed(), track.solutionQuality()));
		launchAttackTorpedo(input, output, bearing, aim[0], aim[1]);
		lastLaunchBearing = bearing;
	}

	/**
	 * Predicts where the target will be when a torpedo reaches it, assuming it keeps its estimated
	 * course and speed. Falls back to the current position if the motion estimate is unreliable.
	 */
	private static double[] interceptPoint(Vec3 from, SonarTrack.Estimate track) {
		double heading = track.estimatedHeading();
		double speed = track.estimatedSpeed();
		if (!Double.isFinite(heading) || !Double.isFinite(speed) || speed <= 0.3 || track.solutionQuality() < 0.2) {
			return new double[] {track.x(), track.y()};
		}
		double vx = Math.sin(heading) * speed;
		double vy = Math.cos(heading) * speed;
		double ax = track.x();
		double ay = track.y();
		for (int i = 0; i < 4; i++) {
			double t = Math.hypot(ax - from.x(), ay - from.y()) / TORPEDO_SPEED_ESTIMATE;
			ax = track.x() + vx * t;
			ay = track.y() + vy * t;
		}
		double lead = Math.hypot(ax - track.x(), ay - track.y());
		if (lead > MAX_LEAD_METERS) {
			double s = MAX_LEAD_METERS / lead;
			ax = track.x() + (ax - track.x()) * s;
			ay = track.y() + (ay - track.y()) * s;
		}
		return new double[] {ax, ay};
	}

	// ── Evasion helpers ──────────────────────────────────────────────

	/**
	 * Picks which beam (+1 = starboard of the torpedo bearing, -1 = port) to run toward: never one
	 * that leads out of the battle area, preferably one with deep water ahead, and otherwise the one
	 * that needs the least turning.
	 */
	private int chooseEvadeSide(Vec3 pos, double currentHeading, double torpedoBearing) {
		double bestScore = Double.NEGATIVE_INFINITY;
		int bestSide = -1;
		for (int side : new int[] {-1, 1}) {
			double heading = normalizeAngle(torpedoBearing + side * Math.PI / 2.0);
			double score = -0.3 * Math.abs(shortestAngleDelta(currentHeading, heading));
			if (!isPathClear(pos, heading, TERRAIN_LOOKAHEAD_METERS)) {
				score -= 10.0;
			}
			double aheadX = pos.x() + Math.sin(heading) * 2_000.0;
			double aheadY = pos.y() + Math.cos(heading) * 2_000.0;
			if (!battleArea.contains(aheadX, aheadY) || battleArea.distanceToBoundary(aheadX, aheadY) < BOUNDARY_MARGIN) {
				score -= 100.0; // leaving the battle area forfeits the match: never worth it
			}
			if (score > bestScore) {
				bestScore = score;
				bestSide = side;
			}
		}
		return bestSide;
	}

	/** Changes depth away from the torpedo: dive if it is above us, climb if it is below. */
	private double chooseEvadeDepth(Vec3 pos, SonarContact torpedo) {
		double torpedoDepth = torpedo.estimatedDepth();
		if (!Double.isFinite(torpedoDepth)) {
			return clampOperatingDepth(STEALTH ? pos.z() - 120.0 : -240.0);
		}
		double target = torpedoDepth > pos.z() ? pos.z() - 120.0 : pos.z() + 120.0;
		if (STEALTH) {
			// Climbing toward the surface made us louder and got us killed shallow: never go above
			// -150 m, and dive unless the torpedo is clearly below us.
			target = torpedoDepth < pos.z() - 40.0 ? Math.min(pos.z() + 80.0, -150.0) : pos.z() - 120.0;
		}
		return clampOperatingDepth(target);
	}

	// ── Navigation & safety helpers ──────────────────────────────────

	/**
	 * Returns {@code directHeading} when the water ahead is deep enough; otherwise follows an A*
	 * detour toward the goal (re-planned every few seconds as the goal moves).
	 */
	private double routeAroundTerrain(Vec3 pos, double directHeading, double goalX, double goalY, long tick,
			SubmarineOutput output) {
		double distanceToGoal = Math.hypot(goalX - pos.x(), goalY - pos.y());
		if (isPathClear(pos, directHeading, Math.min(TERRAIN_LOOKAHEAD_METERS, distanceToGoal))) {
			detour = List.of();
			return directHeading;
		}

		// A* is expensive and the league caps CPU time, so re-plan at most every few seconds, and a
		// little sooner only if the goal moved a lot or we finished the detour. A failed search
		// (empty route) also waits out the full interval instead of retrying every tick.
		long sinceLastPlan = tick - lastDetourPlanTick;
		boolean goalMoved = Math.hypot(goalX - detourGoalX, goalY - detourGoalY) > 800.0;
		boolean detourFinished = !detour.isEmpty() && detourIndex >= detour.size();
		if (sinceLastPlan >= DETOUR_REPLAN_TICKS || ((goalMoved || detourFinished) && sinceLastPlan >= 50)) {
			detour = pathPlanner.findPath(pos.x(), pos.y(), goalX, goalY, CRUISE_DEPTH, 0.25, 250.0);
			detourIndex = 0;
			lastDetourPlanTick = tick;
			detourGoalX = goalX;
			detourGoalY = goalY;
		}
		while (detourIndex < detour.size()) {
			Vec3 wp = detour.get(detourIndex);
			if (Math.hypot(wp.x() - pos.x(), wp.y() - pos.y()) < WAYPOINT_ARRIVAL_METERS) {
				detourIndex++;
			} else {
				break;
			}
		}
		if (detourIndex >= detour.size()) {
			return directHeading; // no route found; terrain depth safety still keeps us off the floor
		}
		for (int i = detourIndex; i < detour.size(); i++) {
			Vec3 wp = detour.get(i);
			output.publishWaypoint(new Waypoint(wp.x(), wp.y(), wp.z(), i == detourIndex));
		}
		Vec3 next = detour.get(detourIndex);
		return bearingTo(pos.x(), pos.y(), next.x(), next.y());
	}

	private boolean isPathClear(Vec3 pos, double heading, double distance) {
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		for (double ahead = 100.0; ahead <= distance; ahead += 100.0) {
			if (!pathPlanner.isSafe(pos.x() + sinH * ahead, pos.y() + cosH * ahead)) {
				return false;
			}
		}
		return true;
	}

	private Vec3 nextNavigationWaypoint(Vec3 pos, SubmarineOutput output) {
		// Advance along mandatory navigation objectives if any were assigned.
		if (objectiveIndex < objectives.size()) {
			StrategicWaypoint obj = objectives.get(objectiveIndex);
			if (Math.hypot(obj.x() - pos.x(), obj.y() - pos.y()) < WAYPOINT_ARRIVAL_METERS) {
				objectiveIndex++;
				route = List.of();
			}
		}

		// Advance along the current A* route.
		while (routeIndex < route.size()) {
			Vec3 wp = route.get(routeIndex);
			if (Math.hypot(wp.x() - pos.x(), wp.y() - pos.y()) < WAYPOINT_ARRIVAL_METERS) {
				routeIndex++;
			} else {
				break;
			}
		}

		// Plan a fresh route whenever we finish the current one.
		if (routeIndex >= route.size()) {
			Vec3 goal = chooseNextGoal();
			route = pathPlanner.findPath(pos.x(), pos.y(), goal.x(), goal.y(), goal.z(), 0.25, 250.0);
			routeIndex = 0;
			if (route.isEmpty()) {
				route = List.of(goal);
			}
		}

		// Publish waypoints for the 3D viewer (toggle with W / G keys).
		for (int i = routeIndex; i < route.size(); i++) {
			Vec3 wp = route.get(i);
			output.publishWaypoint(new Waypoint(wp.x(), wp.y(), wp.z(), i == routeIndex));
		}
		Vec3 finalGoal = route.getLast();
		output.publishStrategicWaypoint(new Waypoint(finalGoal.x(), finalGoal.y(), finalGoal.z(), true),
				Purpose.PATROL);

		return route.get(routeIndex);
	}

	private Vec3 chooseNextGoal() {
		if (objectiveIndex < objectives.size()) {
			StrategicWaypoint obj = objectives.get(objectiveIndex);
			return new Vec3(obj.x(), obj.y(), clampOperatingDepth(obj.preferredDepth()));
		}

		// Simple 4-corner deep-water patrol square well inside the battle area.
		double radius = Math.max(1_000.0, battleArea.extent() * 0.45);
		double[][] corners = {{radius, radius}, {radius, -radius}, {-radius, -radius}, {-radius, radius}};
		double[] corner = corners[patrolPointIndex++ % corners.length];
		return new Vec3(corner[0], corner[1], CRUISE_DEPTH);
	}

	private double applyBoundarySafety(Vec3 pos, double speed, double desiredHeading) {
		// Faster means a wider turning circle, so start turning back earlier.
		double margin = BOUNDARY_MARGIN + BOUNDARY_MARGIN_PER_MPS * Math.max(0.0, speed);
		if (battleArea.distanceToBoundary(pos.x(), pos.y()) < margin) {
			// Turn smoothly back toward the center of the map (0, 0).
			return bearingTo(pos.x(), pos.y(), 0.0, 0.0);
		}
		return desiredHeading;
	}

	private double applyTerrainSafety(Vec3 pos, double heading, double desiredDepth, double advisedClearance) {
		double clearance = Math.max(FLOOR_CLEARANCE, advisedClearance);
		double shallowestFloor = terrain.elevationAt(pos.x(), pos.y());

		// Look ahead up to 500 m along our heading so we start climbing before rising terrain.
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		for (double ahead = 100.0; ahead <= 500.0; ahead += 100.0) {
			double floor = terrain.elevationAt(pos.x() + sinH * ahead, pos.y() + cosH * ahead);
			if (floor > shallowestFloor) {
				shallowestFloor = floor;
			}
		}

		double safeFloorCeiling = shallowestFloor + clearance;
		return clampOperatingDepth(Math.max(desiredDepth, safeFloorCeiling));
	}

	private double clampOperatingDepth(double depth) {
		double maxSafeDepth = config != null ? config.ratedDepth() + 40.0 : -360.0;
		return Math.clamp(depth, maxSafeDepth, MIN_SURFACE_DEPTH);
	}

	private static void steer(Pose pose, double desiredHeading, double desiredDepth, double throttle,
			SubmarineOutput output) {
		// Proportional yaw control: turn toward desiredHeading.
		double headingError = shortestAngleDelta(pose.heading(), desiredHeading);
		double rudder = Math.clamp(headingError / Math.toRadians(35.0), -1.0, 1.0);

		// Proportional depth control: aim for a modest pitch angle toward desiredDepth.
		double depthError = desiredDepth - pose.position().z(); // positive = need to climb
		double targetPitch = Math.clamp(depthError / 120.0, -Math.toRadians(20.0), Math.toRadians(20.0));
		double pitchError = targetPitch - pose.pitch();
		double sternPlanes = Math.clamp(pitchError / Math.toRadians(12.0), -1.0, 1.0);

		output.setEngineClutch(true);
		output.setThrottle(throttle);
		output.setRudder(rudder);
		output.setSternPlanes(sternPlanes);
		output.setBallast(0.5); // neutral buoyancy; let stern planes control depth cleanly
	}

	// ── Angle math helpers ───────────────────────────────────────────

	private static double bearingTo(double fromX, double fromY, double toX, double toY) {
		return normalizeAngle(Math.atan2(toX - fromX, toY - fromY));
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
