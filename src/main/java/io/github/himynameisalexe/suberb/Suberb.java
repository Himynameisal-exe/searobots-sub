package io.github.himynameisalexe.suberb;

import se.hirt.searobots.api.BattleArea;
import se.hirt.searobots.api.ExplosionEvent;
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
import java.util.Random;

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
	//   COUNTER_FIRE                  95 -  67 - 102   <- previous release
	//   STEALTH + COUNTER_FIRE        62 -  71 - 131
	//   all three                     35 - 128 - 101
	//
	// Same opponents and seed at the league's 120 combat minutes:
	//   COUNTER_FIRE                 100 -  86 -  78
	//   + TERRAIN_GUARD, RUDDER_LIMIT 0.6, torpedo flag R
	//                                148 -  54 -  62   <- previous release
	// Against Gemini alone that is still 4 - 45 - 17. Tried on top of it without a clear gain
	// against Gemini: hunting without pings, quiet speed below cavitation, 5/9/13 m fuses,
	// outrunning torpedoes (also tracked or pinging, or turning to the beam once a dead-reckoned
	// torpedo gets close), suppressive fire every 60/100 s, the other torpedo flags, a second
	// torpedo aimed at Gemini's juke side, and holding fire beyond 2 km against a fleeing target.
	//
	// On engine 0.1.4 (the December 2026 league version), same games:
	//   previous release             136 -  45 -  83   (Gemini  5 - 35 - 26)
	//   + LONG_SHOT_RANGE 3800       148 -  34 -  82   (Gemini 12 - 26 - 28)   <- shipped

	//
	// "STEALTH" above means all of: QUIET_PATROL, DEEP_EVADE, PURSUE_DEEP, slow pursuit (0.25),
	// 30 s pings and a 3.5 km firing range. It made us harder to kill but turned many wins into
	// draws, so it is split into the pieces below to keep the parts that help.

	/**
	 * Patrol slow and deep. Speed costs 2 dB of noise per m/s plus up to 15 dB of cavitation, and
	 * cavitation starts later the deeper we are.
	 */
	private static final boolean QUIET_PATROL = false;
	/** Evade downward (never above -150 m) instead of climbing toward the noisy surface. */
	private static final boolean DEEP_EVADE = false;
	/** Pursue at cruise depth instead of matching the target's depth. */
	private static final boolean PURSUE_DEEP = false;
	/** When a torpedo comes at us, immediately fire one back along its bearing, then keep shooting while evading. */
	private static final boolean COUNTER_FIRE = true;
	/**
	 * Launch a slow, noisy, pinging decoy torpedo at the start so the enemy chases a fake
	 * "submarine". Torpedoes slower than 18 m/s are classified as submarines, but Gemini still
	 * tracked us rather than the decoy, and losing a torpedo of eight hurt: off.
	 */
	private static final boolean OPENING_DECOY = false;
	/**
	 * Fire discipline: follow-up shots only with a fresh active-sonar fix, and never while one of
	 * our torpedoes may still be running toward the target. Without it we emptied the magazine while
	 * evading (846 follow-up shots in 226 games, 26% hits, 44 hits on ourselves).
	 */
	private static final boolean FIRE_DISCIPLINE = false;
	/**
	 * When a new shot is allowed. 0: only while fewer than {@link #MAX_TORPEDOES_IN_FLIGHT} of ours
	 * are running. Otherwise: only if the new aim point is at least this far from where every running
	 * torpedo is headed, i.e. when the new fix tells us something those torpedoes do not cover.
	 */
	private static final double NEW_INFO_SEPARATION = 0.0;
	private static final int MAX_TORPEDOES_IN_FLIGHT = 1;
	/**
	 * Torpedoes per aimed attack: 1 = single shot; 2 = also one at the side the target is most
	 * likely to escape to; 3 = a bracket at both sides. Four bow tubes make this possible.
	 */
	private static final int SALVO_SIZE = 1;
	private static final long SALVO_SPACING_TICKS = 100; // 2 seconds at 50 Hz
	/** The extra salvo torpedoes are not fired if that would leave fewer than this for counter-fire. */
	private static final int TORPEDO_RESERVE = 2;
	/** Shots fired while evading need an active-sonar fix at most this old. */
	private static final long EVADE_SHOT_MAX_FIX_AGE_TICKS = 4 * 50;
	/**
	 * Tubes point forward and a torpedo leaves the bow at our speed + 3 m/s before turning: shots far
	 * off the bow while we sprint are the ones that came back and hit us. Follow-up and salvo shots
	 * further off the bow than this are skipped (pi = no limit). Counter-fire is exempt.
	 */
	private static final double SAFE_LAUNCH_OFF_BOW = Math.PI;
	/**
	 * Behaviour flags for our torpedoes (see {@link SuberbTorpedo}): L lead, P passive bearings,
	 * G gate, S search, D self-destruct, F wider parent bubble, R rudder limit. Empty = original
	 * torpedo. Only R is on by default.
	 */
	private static final String TORPEDO_FLAGS = "R";
	/** Tell the torpedo where we are about to go (the evasion course) instead of where we point now. */
	private static final boolean TELL_PLANNED_COURSE = false;
	private static final double EVADE_SPEED_ESTIMATE = 14.5;
	/** How far from its aim point a torpedo may accept contacts at first (flag G). */
	private static final double AIMED_GATE_RADIUS = 600.0;
	private static final double COUNTER_FIRE_GATE_RADIUS = 1_500.0;
	/**
	 * Terrain guard. 462 hull strikes in 226 games cost ~300 HP per game, 400 of them bow first,
	 * often with a shoal ahead: the boat climbs only ~1-2 m/s, so climbing over terrain must start
	 * ~50 s ahead, and shoals must be steered around. The guard looks ahead by time, turns to the
	 * nearest heading we can actually clear, and uses ballast to help climb.
	 */
	private static final boolean TERRAIN_GUARD = true;
	/**
	 * Outrun torpedoes heard far away instead of dodging sideways. Enemy torpedoes run ~23 m/s for
	 * 240 s; we run 15 m/s. Gemini fires from ~3.4 km and we hear the launch within ~10 s: running
	 * straight away, it closes at only ~8 m/s and runs dry long before it reaches us, while a beam
	 * dodge lets it close at 20+ m/s (it reached us after ~150-180 s with fuel to spare).
	 */
	private static final boolean OUTRUN = false;
	private static final long OUTRUN_TICKS = 230 * 50;
	/** A torpedo whose sonar range estimate is closer than this is dodged sideways instead. */
	private static final double OUTRUN_MIN_RANGE = 600.0;
	private static final double OUTRUN_MAX_DEVIATION = Math.toRadians(60.0);
	/**
	 * Re-aim the run every second at "away from where the torpedo is now", and commit to one turn
	 * direction while the torpedo is more than 90 degrees off our stern (no flip-flopping mid-turn).
	 */
	private static final boolean OUTRUN_TRACK = false;
	/**
	 * Ping while running so a close torpedo shows up with a range (passive torpedo contacts never
	 * have one) and the last-ditch sideways dodge can trigger.
	 */
	private static final boolean OUTRUN_PING = false;
	/**
	 * Shoot first: we usually hear Gemini at ~4.7 km, ~110 s before it fires at ~3.4 km. With a good
	 * motion solution and nothing of ours in the water, fire from up to this range (0 = off).
	 */
	private static final double LONG_SHOT_RANGE = 3_800.0;
	private static final double LONG_SHOT_MIN_QUALITY = 0.5;
	/**
	 * Suppressive fire: if none of ours has been launched for SUPPRESS_INTERVAL_TICKS, shoot out to
	 * this range on a rougher fix (Gemini never fires while it is evading one of our torpedoes).
	 * Keeps TORPEDO_RESERVE torpedoes for counter-fire. 0 = off.
	 */
	private static final double SUPPRESS_RANGE = 0.0;
	private static final long SUPPRESS_INTERVAL_TICKS = 100 * 50;
	private static final double SUPPRESS_MIN_QUALITY = 0.3;
	private static final double SUPPRESS_MAX_FIX_AGE_SECONDS = 60.0;

	// ── Adaptive layer (within one match only: the league bans state carried between matches) ──
	/**
	 * Attack postures the adaptive layer chooses between. BASE is the attack above. SCOOT turns off
	 * the line of fire and sprints after each aimed shot, so the enemy's counter-shot and its
	 * motion solution point at where we were. PRESS holds fire at a fleeing target until it is
	 * close and pursues at full speed.
	 */
	private static final int POSTURE_BASE = 0;
	private static final int POSTURE_SCOOT = 1;
	private static final int POSTURE_PRESS = 2;
	private static final String[] POSTURE_NAMES = {"", " SCOOT", " PRESS"};
	/**
	 * -1 = adaptive: start with BASE, and after the first piece of evidence (a shot that hit or
	 * missed, an enemy torpedo coming at us, damage) pick each new engagement's posture by Thompson
	 * sampling over what has worked in this match, with old evidence fading out. 0..2 = always
	 * that posture (for benchmarking one posture on its own).
	 */
	private static final int POSTURE_MODE = POSTURE_BASE;
	/** Whether the adaptive layer may pick SCOOT (on its own SCOOT lost badly to Gemini). */
	private static final boolean ADAPT_USE_SCOOT = true;
	private static final double ADAPT_FORGET = 0.85;
	private static final long ADAPT_MIN_HOLD_TICKS = 60 * 50;
	private static final long SCOOT_TICKS = 30 * 50;
	private static final double SCOOT_ANGLE = Math.toRadians(75.0);
	private static final double PRESS_RANGE = 2_000.0;
	private static final double PRESS_SLOW_SPEED = 10.0;
	/**
	 * Bracket a slow target: our shots at an enemy that is aiming or firing (slow) within ~3 km hit
	 * 6 of 6 against Gemini, so there a second torpedo follows a few seconds later, aimed beside the
	 * first. 0 = off.
	 */
	private static final double SLOW_SALVO_RANGE = 0.0;
	private static final double SLOW_SALVO_OFFSET = 180.0;
	private static final long SLOW_SALVO_DELAY_TICKS = 4 * 50;
	/**
	 * Kill-shot check: before an aimed shot (except the first of the match, which keeps the enemy
	 * busy, and counter-fire), work out whether the target could still outrun the torpedo by
	 * turning straight away and running flat out; if so, hold fire and keep closing. Against a
	 * target already fleeing at 15 m/s that allows shots inside ~2 km, matching our record (0 hits in
	 * 58 stern chases from beyond 2.2 km); one with its bow towards us can be shot from ~3.3 km.
	 * 0 = off, 1 = aimed shots while pursuing, 2 = also follow-up shots while evading.
	 */
	private static final int KILL_SHOT_CHECK = 0;
	private static final double KILL_SHOT_TURN_RATE = Math.toRadians(2.5); // radians per second
	private static final double KILL_SHOT_REACTION_SECONDS = 3.0;
	private static final double KILL_SHOT_FUEL_SECONDS = 226.0; // 240 s of fuel minus spin-up
	private static final double KILL_SHOT_SUB_ACCEL = 0.2; // m/s^2
	private static final double KILL_SHOT_MARGIN = 1.1; // the enemy rarely runs perfectly
	/**
	 * Zigzag approach: while pursuing beyond ZIG_MIN_RANGE, steer ZIG_ANGLE off the bearing to the
	 * target and switch sides every ZIG_LEG_TICKS. Pointing straight at a target gives no bearing
	 * rate, so passive ranging (TMA) cannot converge; legs off the bearing give it one, and a
	 * zigzagging boat is harder for the enemy's own TMA. Kept under FIRING_ALIGN_RADIANS so shots
	 * stay possible on either leg. 0 = off.
	 */
	private static final double ZIG_ANGLE = 0.0;
	private static final long ZIG_LEG_TICKS = 75 * 50;
	private static final double ZIG_MIN_RANGE = 2_000.0;
	/**
	 * Escape-aware stalk: inside STALK_MAX_RANGE, never point the bow at the enemy. Steer STALK_ANGLE
	 * off its bearing (switching sides every STALK_LEG_TICKS, which also gives passive ranging a
	 * bearing rate) and fire from there at any bearing: the torpedo turns itself. Against Fable 5.2
	 * we were mostly shot while closing head-on: its torpedo then closes at ~35 m/s, our 180-degree
	 * turn takes ~70 s, and running afterwards is too late. From 60 degrees off, running away is a
	 * ~120 degree turn. 0 = off.
	 */
	private static final double STALK_ANGLE = 0.0;
	private static final double STALK_MAX_RANGE = 7_000.0;
	private static final double STALK_MIN_RANGE = 900.0;
	private static final long STALK_LEG_TICKS = 90 * 50;
	/**
	 * The rudder stalls past ~25 degrees: in a test at full speed, rudder 0.6 turned 153 degrees in
	 * 60 s and full rudder only 97. Every turn (evading, pursuing, avoiding terrain) is capped here.
	 */
	private static final double RUDDER_LIMIT = 0.6;
	/**
	 * When to ping while hunting (PURSUE and TRACK): 0 = every PING_INTERVAL, 1 = only when a fresh
	 * range fix would let us shoot right away, 2 = never. Gemini treats any contact louder than 70 dB
	 * as "the enemy pinged", answers with its own ping and fires on the fix it gets.
	 */
	private static final int PURSUE_PING = 0;
	private static final boolean EVADE_PING = true;
	/**
	 * While patrolling and hunting, stay below this fraction of the cavitation speed at our depth
	 * (5 m/s + 0.02 m/s per metre). Cavitation adds up to 15 dB on top of 2 dB per m/s. 0 = off.
	 */
	private static final double QUIET_SPEED_MARGIN = 0.0;
	private static final double GUARD_LOOKAHEAD_SECONDS = 50.0;
	private static final double GUARD_MIN_LOOKAHEAD = 400.0;
	private static final double GUARD_MAX_LOOKAHEAD = 900.0;
	/** Gap we keep between the hull's centre line and the floor (half-beam 6 m, pitching bow). */
	private static final double GUARD_HULL_GAP = 25.0;
	/** Conservative climb rate with ballast assist, after a lag while the boat pitches up. */
	private static final double GUARD_CLIMB_RATE = 1.6; // m/s
	private static final double GUARD_CLIMB_LAG_SECONDS = 8.0;

	// ── Tuning constants ─────────────────────────────────────────────

	private static final double CRUISE_DEPTH = QUIET_PATROL ? -260.0 : -180.0;
	private static final double MIN_SURFACE_DEPTH = -35.0;
	private static final double FLOOR_CLEARANCE = 75.0;
	private static final double BOUNDARY_MARGIN = 1_100.0;
	private static final double BOUNDARY_MARGIN_PER_MPS = 50.0;

	// Top speed is ~15 m/s and speed grows with the square root of throttle.
	private static final double PATROL_THROTTLE = QUIET_PATROL ? 0.14 : 0.45; // ~5.6 vs ~10 m/s
	private static final double PURSUE_THROTTLE = 0.70; // ~12.5 m/s
	private static final double EVADE_THROTTLE = 1.00;

	private static final double WAYPOINT_ARRIVAL_METERS = 250.0;
	private static final double FIRING_RANGE_METERS = 2_400.0;
	private static final double FIRING_ALIGN_RADIANS = Math.toRadians(35.0);
	/**
	 * Proximity fuse distance (5-30 m allowed). Blast damage is 1200 * (1 - d/50)^2, so 18 m deals
	 * ~490 damage and 10 m ~770. In a 264-game benchmark a 10 m fuse plus closest-approach
	 * self-detonation won no more games than 18 m, so we keep the simpler setup.
	 */
	private static final double FUSE_RADIUS = 18.0;
	private static final long TORPEDO_COOLDOWN_TICKS = 600; // 12 seconds at 50 Hz
	private static final long PING_INTERVAL_TICKS = 500; // 10 seconds at 50 Hz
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
	private long outrunUntilTick = -1;
	private double outrunHeading;
	private double outrunTurnSign;
	private double evadeHeading;
	private double evadeDepth = -240.0;
	private int evadeSide = -1;

	/**
	 * Our torpedoes that may still be running: aim point, the tick by which they should be done, and
	 * the posture that fired them (-1 = fired while evading, which the adaptive layer ignores).
	 */
	private record RunningTorpedo(double aimX, double aimY, long untilTick, int posture) {
	}

	private int posture;
	private long postureSinceTick;
	private boolean adaptEvidence;
	private boolean rechoosePosture;
	private boolean wasPursuing;
	private final double[] postureWins = new double[3];
	private final double[] postureLosses = new double[3];
	private Random adaptRandom;
	private int shotPosture = -1;
	private long scootUntilTick = -1;
	private double scootHeading;
	private boolean stalking;
	private int lastHp = Integer.MIN_VALUE;

	private final List<RunningTorpedo> runningTorpedoes = new ArrayList<>();
	/** Salvo torpedoes still to fire: aim x, aim y, fire tick, offset from the main aim point. */
	private final List<double[]> pendingSalvo = new ArrayList<>();
	private long lastActiveFixTick = Long.MIN_VALUE / 2;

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
		this.outrunUntilTick = -1;
		this.outrunTurnSign = 0.0;
		this.evadeDepth = -240.0;
		this.evadeSide = -1;
		this.decoyLaunched = false;
		this.runningTorpedoes.clear();
		this.pendingSalvo.clear();
		this.lastActiveFixTick = Long.MIN_VALUE / 2;
		// Adaptive layer: everything starts from scratch every match.
		this.posture = POSTURE_MODE >= 0 ? POSTURE_MODE : POSTURE_BASE;
		this.postureSinceTick = 0;
		this.adaptEvidence = false;
		this.rechoosePosture = false;
		this.wasPursuing = false;
		// Priors: BASE has won most of our games, the others have to earn their place.
		this.postureWins[POSTURE_BASE] = 2.0;
		this.postureLosses[POSTURE_BASE] = 1.0;
		this.postureWins[POSTURE_SCOOT] = 1.0;
		this.postureLosses[POSTURE_SCOOT] = 1.0;
		this.postureWins[POSTURE_PRESS] = 1.0;
		this.postureLosses[POSTURE_PRESS] = 1.0;
		this.adaptRandom = new Random(config.worldSeed() ^ 0x5DEECE66DL);
		this.shotPosture = -1;
		this.scootUntilTick = -1;
		this.lastHp = Integer.MIN_VALUE;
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
		try {
			decide(input, output);
		} catch (RuntimeException e) {
			// The league forfeits a match on any exception. A bug must cost one tick, not the match:
			// hold a straight, level course and try again next tick.
			output.setStatus("RECOVER");
			output.setEngineClutch(true);
			output.setThrottle(0.5);
			output.setRudder(0.0);
			output.setSternPlanes(0.0);
			output.setBallast(0.5);
		}
	}

	private void decide(SubmarineInput input, SubmarineOutput output) {
		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		long tick = input.tick();

		// 0. Opening move: send a decoy off to draw the enemy's attention.
		maybeLaunchDecoy(input, output, pose);

		// 1. Inspect sonar contacts: separate incoming torpedoes from enemy submarines.
		SonarContact torpedoThreat = findIncomingTorpedo(input);
		SonarContact subContact = findBestSubmarineContact(input);

		// 1b. Fire-discipline bookkeeping: which of our torpedoes have exploded, and when we last had an
		// active-sonar fix (passive fixes can be hundreds of metres off).
		for (ExplosionEvent explosion : input.explosionEvents()) {
			if (explosion.ownTorpedo() && !runningTorpedoes.isEmpty()) {
				// Forget the running torpedo whose aim point is closest to the explosion.
				double ex = pos.x() + Math.sin(explosion.bearing()) * explosion.rangeMetres();
				double ey = pos.y() + Math.cos(explosion.bearing()) * explosion.rangeMetres();
				RunningTorpedo closest = runningTorpedoes.getFirst();
				for (RunningTorpedo r : runningTorpedoes) {
					if (Math.hypot(r.aimX() - ex, r.aimY() - ey) < Math.hypot(closest.aimX() - ex, closest.aimY() - ey)) {
						closest = r;
					}
				}
				runningTorpedoes.remove(closest);
				learn(closest.posture(), explosion.submarineHit() ? 2.0 : 0.0, explosion.submarineHit() ? 0.0 : 1.0);
			}
		}
		for (RunningTorpedo r : runningTorpedoes) {
			if (r.untilTick() <= tick) {
				learn(r.posture(), 0.0, 1.0); // ran dry or lost: a miss
			}
		}
		runningTorpedoes.removeIf(r -> r.untilTick() <= tick);
		int hp = input.self().hp();
		if (lastHp != Integer.MIN_VALUE && hp < lastHp) {
			learn(posture, 0.0, 1.5); // we got hit in this posture
		}
		lastHp = hp;
		firePendingSalvo(input, output);
		for (SonarContact c : input.activeSonarReturns()) {
			if (c.classification() != SonarContact.Classification.TORPEDO && !isProbablyOurDecoy(c, input)) {
				lastActiveFixTick = tick;
			}
		}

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
				if (tick - postureSinceTick > 20 * 50) {
					learn(posture, 0.0, 0.5); // the enemy got a shot off at us in this posture
				}
				scootUntilTick = -1;
				// New threat: commit to one beam side so we do not flip-flop between them.
				evadeSide = chooseEvadeSide(pos, pose.heading(), torpedoThreat.bearing());
				evadeDepth = chooseEvadeDepth(pos, torpedoThreat);
				evadeHeading = normalizeAngle(torpedoThreat.bearing() + evadeSide * Math.PI / 2.0);
				evadeUntilTick = tick + EVADE_DURATION_TICKS;
				// Shoot back along the torpedo's bearing before turning away: the launcher is out there.
				counterFire(input, output, torpedoThreat);
				if (OUTRUN && tick >= outrunUntilTick && !isClose(torpedoThreat)) {
					outrunUntilTick = tick + OUTRUN_TICKS;
					outrunHeading = chooseOutrunHeading(pos, torpedoThreat.bearing());
					outrunTurnSign = 0.0;
				}
			}
			if (OUTRUN && tick < outrunUntilTick) {
				if (isClose(torpedoThreat)) {
					outrunUntilTick = tick; // it caught up anyway: last-ditch sideways dodge
				} else if (OUTRUN_TRACK) {
					if (tick % 50 == 0) {
						outrunHeading = chooseOutrunHeading(pos, torpedoThreat.bearing());
					}
				} else if (Math.abs(shortestAngleDelta(normalizeAngle(torpedoThreat.bearing() + Math.PI), outrunHeading)) > Math.toRadians(50.0)) {
					outrunHeading = chooseOutrunHeading(pos, torpedoThreat.bearing()); // it is not behind us
				}
			}
			// Run across the torpedo's path. (Running straight away to drain its fuel was tested
			// and lost ~20 more games out of 264, so beam evasion it is.)
			evadeHeading = normalizeAngle(torpedoThreat.bearing() + evadeSide * Math.PI / 2.0);
			evadeUntilTick = tick + EVADE_DURATION_TICKS;
		}

		double desiredHeading;
		double desiredDepth = CRUISE_DEPTH;
		double throttle;
		stalking = false; // set again below while pursuing

		if (OUTRUN && tick < outrunUntilTick) {
			// Straight away at full speed until the torpedo must have run dry; no shots astern.
			output.setStatus("OUTRUN");
			if (OUTRUN_PING) {
				maybePing(input, output);
			}
			double runHeading = outrunHeading;
			if (OUTRUN_TRACK) {
				double error = shortestAngleDelta(pose.heading(), outrunHeading);
				if (Math.abs(error) > Math.toRadians(90.0)) {
					if (outrunTurnSign == 0.0) {
						outrunTurnSign = Math.signum(error);
					}
					runHeading = normalizeAngle(pose.heading() + outrunTurnSign * Math.toRadians(90.0));
				} else if (Math.abs(error) < Math.toRadians(45.0)) {
					outrunTurnSign = 0.0;
				}
			}
			double goalX = pos.x() + Math.sin(runHeading) * 2_000.0;
			double goalY = pos.y() + Math.cos(runHeading) * 2_000.0;
			desiredHeading = OUTRUN_TRACK && TERRAIN_GUARD ? runHeading
					: routeAroundTerrain(pos, runHeading, goalX, goalY, tick, output);
			desiredDepth = evadeDepth;
			throttle = EVADE_THROTTLE;
		} else if (tick < evadeUntilTick) {
			output.setStatus("EVADE");
			wasPursuing = false;
			double goalX = pos.x() + Math.sin(evadeHeading) * 2_000.0;
			double goalY = pos.y() + Math.cos(evadeHeading) * 2_000.0;
			desiredHeading = routeAroundTerrain(pos, evadeHeading, goalX, goalY, tick, output);
			desiredDepth = evadeDepth;
			throttle = EVADE_THROTTLE;
			if (COUNTER_FIRE && track != null) {
				// The enemy often sprints away from our counter-shot and gives itself away: follow up.
				if (EVADE_PING) {
					maybePing(input, output);
				}
				maybeFireTorpedo(input, output, track, true);
			}
		} else if (tick < scootUntilTick) {
			// Shot fired: off the line of fire at full speed, so the answer goes where we were.
			output.setStatus("SCOOT");
			double goalX = pos.x() + Math.sin(scootHeading) * 2_000.0;
			double goalY = pos.y() + Math.cos(scootHeading) * 2_000.0;
			desiredHeading = routeAroundTerrain(pos, scootHeading, goalX, goalY, tick, output);
			throttle = EVADE_THROTTLE;
			wasPursuing = false;
		} else if (track != null) {
			if (!wasPursuing || rechoosePosture) {
				choosePosture(tick); // a new engagement: pick how to fight it
			}
			wasPursuing = true;
			output.setStatus("PURSUE" + POSTURE_NAMES[posture]);
			double directHeading = bearingTo(pos.x(), pos.y(), track.x(), track.y());
			double trackRange = Math.hypot(track.x() - pos.x(), track.y() - pos.y());
			if (ZIG_ANGLE > 0.0 && trackRange > ZIG_MIN_RANGE) {
				int side = (tick / ZIG_LEG_TICKS) % 2 == 0 ? 1 : -1;
				directHeading = normalizeAngle(directHeading + side * ZIG_ANGLE);
			}
			stalking = STALK_ANGLE > 0.0 && trackRange > STALK_MIN_RANGE && trackRange < STALK_MAX_RANGE;
			if (stalking) {
				int side = (tick / STALK_LEG_TICKS) % 2 == 0 ? 1 : -1;
				directHeading = normalizeAngle(directHeading + side * STALK_ANGLE);
			}
			desiredHeading = routeAroundTerrain(pos, directHeading, track.x(), track.y(), tick, output);
			// Sneaking up deep is quieter; the torpedo handles the depth difference.
			desiredDepth = PURSUE_DEEP ? CRUISE_DEPTH : clampOperatingDepth(lastKnownTargetDepth);
			throttle = posture == POSTURE_PRESS ? EVADE_THROTTLE : PURSUE_THROTTLE;

			// Ping while hunting so we get a crisp range + depth fix.
			maybeHuntingPing(input, output, track);
			maybeFireTorpedo(input, output, track, false);
		} else if (!Double.isNaN(lastTargetBearing)) {
			// We heard a bearing-only passive contact without a range fix yet: turn toward it and ping.
			wasPursuing = false;
			output.setStatus("TRACK");
			double goalX = pos.x() + Math.sin(lastTargetBearing) * 2_000.0;
			double goalY = pos.y() + Math.cos(lastTargetBearing) * 2_000.0;
			desiredHeading = routeAroundTerrain(pos, lastTargetBearing, goalX, goalY, tick, output);
			throttle = PURSUE_THROTTLE;
			if (PURSUE_PING == 0) {
				maybePing(input, output);
			}
		} else {
			wasPursuing = false;
			output.setStatus("PATROL");
			detour = List.of();
			Vec3 waypoint = nextNavigationWaypoint(pos, output);
			desiredHeading = bearingTo(pos.x(), pos.y(), waypoint.x(), waypoint.y());
			desiredDepth = waypoint.z();
			throttle = PATROL_THROTTLE;
		}

		if (QUIET_SPEED_MARGIN > 0.0 && tick >= evadeUntilTick && !(OUTRUN && tick < outrunUntilTick)) {
			// Throttle t gives about 15 * sqrt(t) m/s.
			double quietSpeed = QUIET_SPEED_MARGIN * (5.0 + 0.02 * Math.max(0.0, -pos.z()));
			throttle = Math.min(throttle, Math.min(1.0, Math.pow(quietSpeed / 15.0, 2)));
		}

		// 4. Safety overrides: stay inside the battle area and clear of the sea floor.
		double speed = input.self().velocity().speed();
		double safeSpeed = Double.isFinite(speed) ? speed : 0.0;
		desiredHeading = applyBoundarySafety(pos, safeSpeed, desiredHeading);
		if (TERRAIN_GUARD) {
			desiredHeading = applyTerrainGuard(pos, pose.heading(), desiredHeading, safeSpeed);
			desiredDepth = applyGuardDepth(pos, pose.heading(), desiredHeading, desiredDepth, safeSpeed,
					input.recommendedTerrainClearance());
		} else {
			desiredDepth = applyTerrainSafety(pos, desiredHeading, desiredDepth, input.recommendedTerrainClearance());
		}

		// 5. Convert desired heading & depth into rudder, stern planes, ballast, and throttle.
		steer(pose, desiredHeading, desiredDepth, throttle, output);
		if (TERRAIN_GUARD) {
			// Ballast assist: positive buoyancy when we need to climb, damped by our climb rate.
			double vz = input.self().velocity().linear().z();
			double depthError = desiredDepth - pos.z();
			double assist = Math.clamp(0.006 * depthError - 0.08 * vz, -0.15, 0.5);
			output.setBallast(Double.isFinite(assist) ? 0.5 + assist : 0.5);
		}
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
		launchAttackTorpedo(input, output, bearing, aimX, aimY, COUNTER_FIRE_GATE_RADIUS, Double.NaN, Double.NaN,
				Double.NaN, Double.NaN);
		// Deliberately not recording lastLaunchBearing: that would make us ignore the very torpedo
		// we are running from, since it sits on the same bearing.
	}

	/**
	 * Launches a torpedo at an aim point. The target's estimated velocity and current position
	 * (NaN when unknown) let the torpedo predict the target from where it is now; the aim point
	 * already includes our lead, so the torpedo must not lead it again.
	 */
	private void launchAttackTorpedo(SubmarineInput input, SubmarineOutput output, double bearing, double aimX,
			double aimY, double gateRadius, double targetVx, double targetVy, double fixX, double fixY) {
		Pose pose = input.self().pose();
		// Mission data: aim point, then where we are heading so the torpedo can avoid us, then the
		// torpedo behaviour flags, the target's estimated velocity, how far to look for it and
		// where the target is now.
		double targetZ = clampOperatingDepth(lastKnownTargetDepth);
		double ownSpeed = input.self().velocity().speed();
		double parentHeading = pose.heading();
		double parentSpeed = Double.isFinite(ownSpeed) ? ownSpeed : 0.0;
		if (TELL_PLANNED_COURSE && input.tick() < evadeUntilTick) {
			parentHeading = evadeHeading;
			parentSpeed = EVADE_SPEED_ESTIMATE;
		}
		String mission = String.format(Locale.ROOT, "%.1f,%.1f,%.1f,%.4f,%.2f,%s,%.3f,%.3f,%.0f,%.1f,%.1f", aimX, aimY,
				targetZ, parentHeading, parentSpeed, TORPEDO_FLAGS, targetVx, targetVy, gateRadius, fixX, fixY);
		output.launchTorpedo(new TorpedoLaunchCommand(bearing, 0.0, FUSE_RADIUS, mission));
		lastTorpedoTick = input.tick();
		// Expect it to be done (exploded or out of fuel) a while after it should reach the aim point.
		Vec3 pos = pose.position();
		double runSeconds = Math.min(245.0, Math.hypot(aimX - pos.x(), aimY - pos.y()) / TORPEDO_SPEED_ESTIMATE + 20.0);
		runningTorpedoes.add(new RunningTorpedo(aimX, aimY, input.tick() + (long) (runSeconds * 50.0), shotPosture));
	}

	/** True if no running torpedo of ours already covers this aim point (see NEW_INFO_SEPARATION). */
	private boolean newShotAllowed(double aimX, double aimY) {
		if (!pendingSalvo.isEmpty()) {
			return false;
		}
		if (NEW_INFO_SEPARATION <= 0.0) {
			return runningTorpedoes.size() < MAX_TORPEDOES_IN_FLIGHT;
		}
		for (RunningTorpedo r : runningTorpedoes) {
			if (Math.hypot(r.aimX() - aimX, r.aimY() - aimY) < NEW_INFO_SEPARATION) {
				return false;
			}
		}
		return true;
	}

	private boolean safeLaunchBearing(Pose pose, double bearing) {
		return Math.abs(shortestAngleDelta(pose.heading(), bearing)) <= SAFE_LAUNCH_OFF_BOW;
	}

	/**
	 * Queues the rest of a salvo around aim point (ax, ay): the side the target is most likely to
	 * escape to (away from the battle-area edge) first, then the other side.
	 */
	private void queueSalvo(Vec3 pos, double ax, double ay, long tick) {
		if (SALVO_SIZE <= 1) {
			return;
		}
		double dist = Math.hypot(ax - pos.x(), ay - pos.y());
		double offset = Math.clamp(0.3 * dist, 250.0, 600.0);
		// Unit vector perpendicular to our line of fire.
		double nx = (ay - pos.y()) / Math.max(dist, 1.0);
		double ny = -(ax - pos.x()) / Math.max(dist, 1.0);
		double[] right = {ax + nx * offset, ay + ny * offset};
		double[] left = {ax - nx * offset, ay - ny * offset};
		boolean rightFirst = battleArea.distanceToBoundary(right[0], right[1]) >= battleArea.distanceToBoundary(left[0], left[1]);
		double[] first = rightFirst ? right : left;
		double[] second = rightFirst ? left : right;
		pendingSalvo.add(new double[] {first[0], first[1], tick + SALVO_SPACING_TICKS, offset});
		if (SALVO_SIZE >= 3) {
			pendingSalvo.add(new double[] {second[0], second[1], tick + 2 * SALVO_SPACING_TICKS, offset});
		}
	}

	private void firePendingSalvo(SubmarineInput input, SubmarineOutput output) {
		if (pendingSalvo.isEmpty() || input.tick() < pendingSalvo.getFirst()[2]) {
			return;
		}
		double[] next = pendingSalvo.removeFirst();
		if (input.self().torpedoesRemaining() <= TORPEDO_RESERVE) {
			pendingSalvo.clear();
			return;
		}
		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		double bearing = bearingTo(pos.x(), pos.y(), next[0], next[1]);
		if (safeLaunchBearing(pose, bearing)) {
			launchAttackTorpedo(input, output, bearing, next[0], next[1], AIMED_GATE_RADIUS + next[3], Double.NaN,
					Double.NaN, Double.NaN, Double.NaN);
		}
	}

	private void maybeHuntingPing(SubmarineInput input, SubmarineOutput output, SonarTrack.Estimate track) {
		if (PURSUE_PING == 0) {
			maybePing(input, output);
			return;
		}
		if (PURSUE_PING == 2 || input.self().torpedoesRemaining() <= 0
				|| input.tick() - lastTorpedoTick < TORPEDO_COOLDOWN_TICKS || track.secondsSinceFix() < 8.0) {
			return;
		}
		// Only give ourselves away when the fix it buys lets us shoot at once.
		Vec3 pos = input.self().pose().position();
		if (Math.hypot(track.x() - pos.x(), track.y() - pos.y()) <= FIRING_RANGE_METERS + 400.0) {
			maybePing(input, output);
		}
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
		boolean suppress = SUPPRESS_RANGE > 0.0 && (lastTorpedoTick < 0 || input.tick() - lastTorpedoTick >= SUPPRESS_INTERVAL_TICKS)
				&& input.self().torpedoesRemaining() > TORPEDO_RESERVE && track.solutionQuality() >= SUPPRESS_MIN_QUALITY;
		if (track.secondsSinceFix() > (suppress ? SUPPRESS_MAX_FIX_AGE_SECONDS : 15.0)) {
			return;
		}
		if (FIRE_DISCIPLINE && anyBearing && input.tick() - lastActiveFixTick > EVADE_SHOT_MAX_FIX_AGE_TICKS) {
			// While evading, only shoot on a fresh active fix, not on a coasting estimate.
			return;
		}

		Pose pose = input.self().pose();
		Vec3 pos = pose.position();
		double distance = Math.hypot(track.x() - pos.x(), track.y() - pos.y());
		double maxRange = FIRING_RANGE_METERS;
		if (LONG_SHOT_RANGE > 0.0 && runningTorpedoes.isEmpty() && track.solutionQuality() >= LONG_SHOT_MIN_QUALITY) {
			maxRange = Math.max(maxRange, LONG_SHOT_RANGE);
		}
		if (suppress) {
			maxRange = Math.max(maxRange, SUPPRESS_RANGE);
		}
		boolean slowTarget = Double.isFinite(track.estimatedSpeed()) && track.solutionQuality() >= 0.2
				&& track.estimatedSpeed() < PRESS_SLOW_SPEED;
		if (posture == POSTURE_PRESS && !anyBearing && !slowTarget) {
			maxRange = Math.min(maxRange, PRESS_RANGE); // a fleeing target outruns long shots: get closer
		}
		if (distance > maxRange || distance < 200.0) {
			return;
		}

		// Aim where the enemy will be when the torpedo gets there.
		double[] aim = interceptPoint(pos, track);
		double bearing = bearingTo(pos.x(), pos.y(), aim[0], aim[1]);
		double headingError = Math.abs(shortestAngleDelta(pose.heading(), bearing));
		// While evading we accept any bearing: the torpedo turns itself toward its aim point.
		if (!anyBearing && !stalking && headingError > FIRING_ALIGN_RADIANS) {
			return;
		}
		if (!anyBearing && stalking && headingError > STALK_ANGLE + FIRING_ALIGN_RADIANS) {
			return; // off our stalking leg: wait for the leg that points the tubes the right way
		}
		boolean firstShot = input.self().torpedoesRemaining() >= config.torpedoCount();
		if (KILL_SHOT_CHECK > 0 && !firstShot && (!anyBearing || KILL_SHOT_CHECK >= 2) && canOutrun(pos, track)) {
			return; // it would run this one dry: save the torpedo for a shot it cannot escape
		}

		// Publish the firing solution so it shows up in the 3D viewer and replays.
		output.publishFiringSolution(new FiringSolution(track.x(), track.y(), track.estimatedHeading(),
				track.estimatedSpeed(), track.solutionQuality()));
		if (FIRE_DISCIPLINE && (!newShotAllowed(aim[0], aim[1]) || (anyBearing && !safeLaunchBearing(pose, bearing)))) {
			return; // a running torpedo already covers this, or the shot could come back at us
		}
		double[] velocity = targetVelocity(track);
		shotPosture = anyBearing ? -1 : posture;
		launchAttackTorpedo(input, output, bearing, aim[0], aim[1], AIMED_GATE_RADIUS, velocity[0], velocity[1],
				track.x(), track.y());
		shotPosture = -1;
		lastLaunchBearing = bearing;
		if (FIRE_DISCIPLINE) {
			queueSalvo(pos, aim[0], aim[1], input.tick());
		}
		if (SLOW_SALVO_RANGE > 0.0 && slowTarget && distance <= SLOW_SALVO_RANGE && pendingSalvo.isEmpty()
				&& input.self().torpedoesRemaining() > TORPEDO_RESERVE + 1) {
			// Beside the first aim point, on the side with more room (a juke goes where there is water).
			double nx = Math.cos(bearing);
			double ny = -Math.sin(bearing);
			double rx = aim[0] + nx * SLOW_SALVO_OFFSET;
			double ry = aim[1] + ny * SLOW_SALVO_OFFSET;
			double lx = aim[0] - nx * SLOW_SALVO_OFFSET;
			double ly = aim[1] - ny * SLOW_SALVO_OFFSET;
			boolean right = battleArea.distanceToBoundary(rx, ry) >= battleArea.distanceToBoundary(lx, ly);
			pendingSalvo.add(new double[] {right ? rx : lx, right ? ry : ly, input.tick() + SLOW_SALVO_DELAY_TICKS,
					SLOW_SALVO_OFFSET});
		}
		if (posture == POSTURE_SCOOT && !anyBearing) {
			// Turn off the line of fire, to the side with more room.
			double right = normalizeAngle(bearing + SCOOT_ANGLE);
			double left = normalizeAngle(bearing - SCOOT_ANGLE);
			double rx = pos.x() + Math.sin(right) * 1_500.0;
			double ry = pos.y() + Math.cos(right) * 1_500.0;
			double lx = pos.x() + Math.sin(left) * 1_500.0;
			double ly = pos.y() + Math.cos(left) * 1_500.0;
			scootHeading = battleArea.distanceToBoundary(rx, ry) >= battleArea.distanceToBoundary(lx, ly) ? right : left;
			scootUntilTick = input.tick() + SCOOT_TICKS;
		}
	}

	/**
	 * Could the target outrun a torpedo fired from {@code pos} now? Worst case for us: it reacts
	 * after a few seconds, turns straight away from us at the sub's turn rate and runs at full
	 * speed until the torpedo's fuel is gone.
	 */
	private boolean canOutrun(Vec3 pos, SonarTrack.Estimate track) {
		double d = Math.hypot(track.x() - pos.x(), track.y() - pos.y());
		double vMax = config.maxSubSpeed() > 0.0 ? config.maxSubSpeed() : 15.0;
		double v = Double.isFinite(track.estimatedSpeed()) ? Math.clamp(track.estimatedSpeed(), 0.0, vMax) : 0.0;
		double away = bearingTo(pos.x(), pos.y(), track.x(), track.y());
		double heading = track.estimatedHeading();
		double turn = Double.isFinite(heading) && v > 1.0 ? Math.abs(shortestAngleDelta(heading, away)) : Math.PI / 2.0;
		double turnSeconds = turn / KILL_SHOT_TURN_RATE;
		double react = KILL_SHOT_REACTION_SECONDS;
		// Radial gain while reacting, then while turning (mean of cos over the turn), then running.
		double gainReact = v * react * Math.cos(turn);
		double gainTurn = v * turnSeconds * (turn > 1e-6 ? Math.sin(turn) / turn : 1.0);
		double runSeconds = Math.max(0.0, KILL_SHOT_FUEL_SECONDS - react - turnSeconds);
		double accelLoss = Math.min((vMax - v) * (vMax - v) / (2.0 * KILL_SHOT_SUB_ACCEL), vMax * runSeconds);
		double targetRange = d + gainReact + gainTurn + vMax * runSeconds - accelLoss;
		double torpedoRange = TORPEDO_SPEED_ESTIMATE * KILL_SHOT_FUEL_SECONDS * KILL_SHOT_MARGIN;
		return !(targetRange <= torpedoRange); // NaN counts as "can escape": no shot on a bad estimate
	}

	// ── Adaptive layer ───────────────────────────────────────────────

	/** Adds evidence for a posture (ignored for shots fired while evading), fading out older evidence. */
	private void learn(int which, double wins, double losses) {
		if (which < 0 || which >= postureWins.length || (wins == 0.0 && losses == 0.0)) {
			return;
		}
		for (int i = 0; i < postureWins.length; i++) {
			// Fade towards a weak prior, so that one early result does not decide the whole match.
			postureWins[i] = 1.0 + (postureWins[i] - 1.0) * ADAPT_FORGET;
			postureLosses[i] = 1.0 + (postureLosses[i] - 1.0) * ADAPT_FORGET;
		}
		postureWins[which] += wins;
		postureLosses[which] += losses;
		adaptEvidence = true;
		rechoosePosture = true;
	}

	/**
	 * Thompson sampling: draw a plausible success rate for each posture from what we have seen
	 * (Beta(wins, losses), approximated by a normal draw) and take the best draw. Uncertain postures
	 * still get tried now and then; a posture that keeps failing fades out.
	 */
	private void choosePosture(long tick) {
		rechoosePosture = false;
		if (POSTURE_MODE >= 0 || !adaptEvidence) {
			return;
		}
		if (tick - postureSinceTick < ADAPT_MIN_HOLD_TICKS && wasPursuing) {
			rechoosePosture = true; // mid-engagement: give the current posture a fair chance first
			return;
		}
		int best = posture;
		double bestDraw = Double.NEGATIVE_INFINITY;
		for (int i = 0; i < postureWins.length; i++) {
			if (i == POSTURE_SCOOT && !ADAPT_USE_SCOOT) {
				continue;
			}
			double a = postureWins[i];
			double b = postureLosses[i];
			double mean = a / (a + b);
			double sd = Math.sqrt(a * b / ((a + b) * (a + b) * (a + b + 1.0)));
			double draw = mean + sd * adaptRandom.nextGaussian();
			if (draw > bestDraw) {
				bestDraw = draw;
				best = i;
			}
		}
		if (best != posture) {
			posture = best;
			postureSinceTick = tick;
		}
	}

	/** The target's estimated velocity {vx, vy}, or NaNs if the motion estimate is unreliable. */
	private static double[] targetVelocity(SonarTrack.Estimate track) {
		double heading = track.estimatedHeading();
		double speed = track.estimatedSpeed();
		if (!Double.isFinite(heading) || !Double.isFinite(speed) || track.solutionQuality() < 0.2) {
			return new double[] {Double.NaN, Double.NaN};
		}
		return new double[] {Math.sin(heading) * speed, Math.cos(heading) * speed};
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

	/** True if sonar has a decent range estimate putting this torpedo close to us. */
	private static boolean isClose(SonarContact torpedo) {
		// The engine gives torpedo contacts solution quality 0 and, when heard passively, range 0:
		// only an active return carries a usable range.
		return torpedo.range() > 0 && torpedo.range() < OUTRUN_MIN_RANGE;
	}

	/**
	 * Straight away from the torpedo, bent up to 60 degrees if that is needed to keep the next
	 * ~3.5 km of the run inside the battle area and in deep water.
	 */
	private double chooseOutrunHeading(Vec3 pos, double torpedoBearing) {
		double away = normalizeAngle(torpedoBearing + Math.PI);
		double best = away;
		double bestScore = Double.NEGATIVE_INFINITY;
		for (int i = 0; i <= 8; i++) {
			double deviation = (i % 2 == 0 ? 1 : -1) * ((i + 1) / 2) * Math.toRadians(15.0);
			if (Math.abs(deviation) > OUTRUN_MAX_DEVIATION + 1e-9) {
				continue;
			}
			double heading = normalizeAngle(away + deviation);
			double score = -Math.abs(deviation) / OUTRUN_MAX_DEVIATION;
			for (double run : new double[] {1_500.0, 3_500.0}) {
				double x = pos.x() + Math.sin(heading) * run;
				double y = pos.y() + Math.cos(heading) * run;
				if (!battleArea.contains(x, y) || battleArea.distanceToBoundary(x, y) < BOUNDARY_MARGIN) {
					score -= 5.0;
				}
			}
			if (!isPathClear(pos, heading, TERRAIN_LOOKAHEAD_METERS)) {
				score -= 2.0;
			}
			if (score > bestScore) {
				bestScore = score;
				best = heading;
			}
		}
		return best;
	}

	/** Changes depth away from the torpedo: dive if it is above us, climb if it is below. */
	private double chooseEvadeDepth(Vec3 pos, SonarContact torpedo) {
		double torpedoDepth = torpedo.estimatedDepth();
		if (!Double.isFinite(torpedoDepth)) {
			return clampOperatingDepth(DEEP_EVADE ? pos.z() - 120.0 : -240.0);
		}
		double target = torpedoDepth > pos.z() ? pos.z() - 120.0 : pos.z() + 120.0;
		if (DEEP_EVADE) {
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

	private double guardLookahead(double speed) {
		return Math.clamp(Math.max(speed, 4.0) * GUARD_LOOKAHEAD_SECONDS, GUARD_MIN_LOOKAHEAD, GUARD_MAX_LOOKAHEAD);
	}

	/** True if holding this heading would run the hull into terrain we cannot climb over in time. */
	private boolean headingBlocked(Vec3 pos, double heading, double speed) {
		double v = Math.max(speed, 4.0);
		double lookahead = guardLookahead(speed);
		double sinH = Math.sin(heading);
		double cosH = Math.cos(heading);
		for (double d = 50.0; d <= lookahead; d += 50.0) {
			double x = pos.x() + sinH * d;
			double y = pos.y() + cosH * d;
			if (!battleArea.contains(x, y)) {
				return true;
			}
			double seconds = d / v;
			double reachable = Math.min(MIN_SURFACE_DEPTH, pos.z() + Math.max(0.0, GUARD_CLIMB_RATE * (seconds - GUARD_CLIMB_LAG_SECONDS)));
			if (terrain.elevationAt(x, y) + GUARD_HULL_GAP > reachable) {
				return true;
			}
		}
		return false;
	}

	/**
	 * Keeps the desired heading if it (and the turn toward it) is clear, else the nearest clear one.
	 * Inside the boundary margin only headings that take us back inward (within 90 degrees of the
	 * bearing to the centre) count, so the guard cannot undo the boundary safety turn.
	 */
	private double applyTerrainGuard(Vec3 pos, double currentHeading, double desiredHeading, double speed) {
		if (turnClear(pos, currentHeading, desiredHeading, speed)) {
			return desiredHeading;
		}
		double margin = BOUNDARY_MARGIN + BOUNDARY_MARGIN_PER_MPS * Math.max(0.0, speed);
		boolean nearEdge = battleArea.distanceToBoundary(pos.x(), pos.y()) < margin;
		double inward = bearingTo(pos.x(), pos.y(), 0.0, 0.0);
		// First pass: candidate and the turn toward it clear; second pass: just the candidate.
		for (boolean checkTurn : new boolean[] {true, false}) {
			for (int i = 1; i <= 12; i++) {
				for (int side : new int[] {-1, 1}) {
					double candidate = normalizeAngle(desiredHeading + side * i * Math.toRadians(15.0));
					if (nearEdge && Math.abs(shortestAngleDelta(inward, candidate)) > Math.PI / 2.0) {
						continue;
					}
					boolean clear = checkTurn ? turnClear(pos, currentHeading, candidate, speed)
							: !headingBlocked(pos, candidate, speed);
					if (clear) {
						return candidate;
					}
				}
			}
		}
		return desiredHeading; // boxed in: the depth guard has to do its best
	}

	/** The heading is clear, and so is the heading halfway through the turn toward it. */
	private boolean turnClear(Vec3 pos, double currentHeading, double heading, double speed) {
		double halfway = normalizeAngle(currentHeading + shortestAngleDelta(currentHeading, heading) / 2.0);
		return !headingBlocked(pos, heading, speed) && !headingBlocked(pos, halfway, speed);
	}

	/** Depth floor from the terrain under the next ~50 s of travel along our current and desired heading. */
	private double applyGuardDepth(Vec3 pos, double currentHeading, double desiredHeading, double desiredDepth,
			double speed, double advisedClearance) {
		double clearance = Math.max(FLOOR_CLEARANCE, advisedClearance);
		double shallowestFloor = terrain.elevationAt(pos.x(), pos.y());
		double lookahead = guardLookahead(speed);
		for (double heading : new double[] {currentHeading, desiredHeading}) {
			double sinH = Math.sin(heading);
			double cosH = Math.cos(heading);
			for (double d = 50.0; d <= lookahead; d += 50.0) {
				shallowestFloor = Math.max(shallowestFloor, terrain.elevationAt(pos.x() + sinH * d, pos.y() + cosH * d));
			}
		}
		return clampOperatingDepth(Math.max(desiredDepth, shallowestFloor + clearance));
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
		// Math.clamp throws if min > max (or NaN), which would forfeit the match.
		if (!(maxSafeDepth < MIN_SURFACE_DEPTH)) {
			maxSafeDepth = MIN_SURFACE_DEPTH;
		}
		return Math.clamp(depth, maxSafeDepth, MIN_SURFACE_DEPTH);
	}

	private static void steer(Pose pose, double desiredHeading, double desiredDepth, double throttle,
			SubmarineOutput output) {
		// Proportional yaw control: turn toward desiredHeading.
		double headingError = shortestAngleDelta(pose.heading(), desiredHeading);
		double rudder = Math.clamp(headingError / Math.toRadians(35.0), -RUDDER_LIMIT, RUDDER_LIMIT);

		// Proportional depth control: aim for a modest pitch angle toward desiredDepth.
		double depthError = desiredDepth - pose.position().z(); // positive = need to climb
		double targetPitch = Math.clamp(depthError / 120.0, -Math.toRadians(20.0), Math.toRadians(20.0));
		double pitchError = targetPitch - pose.pitch();
		double sternPlanes = Math.clamp(pitchError / Math.toRadians(12.0), -1.0, 1.0);

		output.setEngineClutch(true);
		// A NaN from a bad estimate must not reach the actuators.
		output.setThrottle(Double.isFinite(throttle) ? throttle : 0.5);
		output.setRudder(Double.isFinite(rudder) ? rudder : 0.0);
		output.setSternPlanes(Double.isFinite(sternPlanes) ? sternPlanes : 0.0);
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
