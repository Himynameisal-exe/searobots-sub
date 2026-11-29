# Suberb

An autonomous submarine for [SeaRobots](https://github.com/thegreystone/searobots) and the
SeaRobots Open League, built on the
[searobots-template](https://github.com/thegreystone/searobots-template) starter.

The brain is [Suberb](src/main/java/io/github/himynameisalexe/suberb/Suberb.java) and its
torpedo is [SuberbTorpedo](src/main/java/io/github/himynameisalexe/suberb/SuberbTorpedo.java).

## What Suberb Adds Over the Starter

- **Lead targeting:** torpedoes aim at the predicted intercept point, not the enemy's current position.
- **Friend-or-foe hints:** each torpedo is told our heading and speed at launch and ignores
  sonar returns that are probably its own parent.
- **Terrain-aware in every mode:** the A* planner routes around shallow water while evading,
  tracking and pursuing, not just on patrol, with re-planning throttled to stay far below the
  league CPU cap.
- **Smarter evasion:** only torpedoes heading toward us trigger evasion; we pick the beam side
  that stays inside the battle area and has deep water ahead, and change depth away from the torpedo.
- **Counter-fire:** when a torpedo comes at us we immediately fire one back along its bearing
  toward its launcher, then keep pinging and shooting while we evade.
- **Terrain guard:** looks ahead by time (we climb only ~1-2 m/s), turns to the nearest heading
  whose whole turn is clear of shoals, never outward near the arena edge, and uses ballast to climb.
- **Rudder limits:** the sub's rudder stalls past ~25 degrees, so turns use at most 0.6 rudder
  (153 instead of 97 degrees in 60 s at full speed); torpedoes use 0.7 (flag `R`).

## Benchmark

66 games per opponent, `--seed 202612`, 30 combat minutes (wins - losses, draws in brackets):

| Opponent | Starter *(33 games)* | Suberb v1 | Suberb + counter-fire |
|---|---|---|---|
| Default | 5 - 8 (20) | 39 - 0 (27) | 39 - 2 (25) |
| Gemini | 0 - 30 (3) | 3 - 53 (10) | 2 - 39 (25) |
| Claude | 2 - 26 (5) | 18 - 28 (20) | **28 - 10** (28) |
| Codex | 4 - 22 (7) | 27 - 29 (10) | 26 - 16 (24) |
| **Total** | 11 - 86 (35) | 87 - 110 (67) | **95 - 67** (102) |

The same 66 games per opponent at the league's 120 combat minutes:

| Opponent | Suberb + counter-fire | + terrain guard, rudder limits |
|---|---|---|
| Default | 43 - 11 (12) | **57 - 3** (6) |
| Gemini | 2 - 44 (20) | 4 - 45 (17) |
| Claude | 29 - 11 (26) | **48 - 2** (16) |
| Codex | 26 - 20 (20) | **39 - 4** (23) |
| **Total** | 100 - 86 (78) | **148 - 54** (62) |

On engine 0.1.4 (the version the December 2026 league runs), same 66 games per opponent at 120
combat minutes:

| Opponent | Terrain guard, rudder limits | + long first shot |
|---|---|---|
| Default | 43 - 3 (20) | 41 - 3 (22) |
| Gemini | 5 - 35 (26) | **12 - 26** (28) |
| Claude | 42 - 1 (23) | **49 - 3** (14) |
| Codex | 46 - 6 (14) | 46 - 2 (18) |
| **Total** | 136 - 45 (83) | **148 - 34** (82) |

The long first shot (`LONG_SHOT_RANGE` 3800) fires at Gemini before it fires at us (we usually
hear it at ~4.7 km; it shoots from ~3.4 km), and Gemini does not fire while it evades.

Gemini is still the hard one. Its controller fires two-torpedo salvos from ~3.4 km, its torpedoes
hit about 80% of the time, and it jukes ours. These did not clearly help against it: hunting
without pings, quiet speed below cavitation, 5/9/13 m fuses, outrunning its torpedoes (also
turning to the beam once a dead-reckoned torpedo gets close), suppressive fire every 60-100 s, a
second torpedo aimed at its juke side, and holding fire beyond 2 km while it flees (our stern
chases from there almost always run dry).

Tried and rejected (no gain or worse in the same benchmark), kept as switches or notes in the code:

- Fleeing straight away from torpedoes.
- A 10 m fuse with closest-approach self-detonation.
- Stealth (`QUIET_PATROL`, `DEEP_EVADE`, `PURSUE_DEEP`, slow pursuit, rare pings): creeping deep
  at ~5-7 m/s. Fewer losses (77), but many wins became draws.
- `OPENING_DECOY`: a slow (12.6 m/s, so classified as a submarine), pinging decoy torpedo at the
  start. Gemini kept tracking the real sub, and the lost torpedo hurt: 35 - 128.

Torpedoes cannot sense or damage other torpedoes in this engine, so there is no hard- or
soft-kill defence against an incoming torpedo; shooting back at its launcher is the best answer.

### Against the December 2026 AI League subs

The AI League's subs (BSD-3, pinned commits from `searobots-league/ai-league/2026/12/entries`)
are far stronger than the house bots. The release against each, 34 games, engine 0.1.4:

| Opponent | Release | Opponent | Release |
|---|---|---|---|
| Fable 5.2 | 1 - 30 (3) | Sol 6.1 | 5 - 7 (22) |
| Gemini Carbon 4 | 8 - 24 (2) | Terra 6.1 | 22 - 3 (9) |
| Opus 5.5 | 7 - 19 (8) | Sonnet 5.5 | 26 - 3 (5) |
| Gemini Neon 4 | 6 - 17 (11) | Haiku 5.5 | 28 - 1 (5) |
| Gemini Argon 4 | 10 - 15 (9) | Astra 6.2 Carousel | 32 - 1 (1) |
| | | Starter Sub | 30 - 2 (2) |

Switches added for them, all off by default (the release behaves exactly as before), with their
paired result against the release over the four house bots and the eleven AI League subs:

- `POSTURE_MODE` -1: an in-match adaptive layer. It starts as the release, then picks each new
  engagement's posture (BASE, SCOOT = turn off the line of fire after a shot, PRESS = hold fire on
  a fleeing target until close) by Thompson sampling over this match's evidence (hits, misses,
  enemy shots, damage), with old evidence fading out. Nothing is carried between matches: the
  league bans that. +23 points over 638 games (z 1.3): better against the house bots, neutral
  against the AI League.
- `KILL_SHOT_CHECK` 2: before an aimed shot (except the first), check whether the target could
  turn away and outrun the torpedo; if so, hold fire. +11 points over 638 games (z 0.6), clearly
  better only against Gemini Carbon 4 (+16, z 2.5).
- `SLOW_SALVO_RANGE`: a second, offset torpedo at a slow target. Neutral against Gemini.
- `PURSUE_PING` 1/2 (fewer or no pings while hunting): better against Fable and Gemini Carbon,
  much worse against Gemini Argon, Neon and Sol, which find us anyway and we lose our range.
- `ZIG_ANGLE` 30 degrees (zigzag approach for passive ranging): better against Fable, worse
  against Gemini Carbon, Neon and Argon.

---

## Quick Start

Requires **JDK 25+** and **Maven 3.9+**.

1. Click **Use this template** on GitHub (or clone this repository).
2. Run `mvn test`. It compiles your sub the same way the league does and plays a short
   practice match.
3. Run `mvn -Pwatch` to watch your sub fight the built-in `Claude` submarine in the 3D viewer.

Then read `Suberb.onTick(...)` from top to bottom. That one method is the whole
"brain": listen, decide (evade, pursue, or patrol), stay safe, and steer.

---

## Important: How Your Submarine Is Compiled in the League

This repository includes a `pom.xml` purely for **local development, IDE support,
sparring, 3D visualization, and unit tests**.

**For security reasons, the SeaRobots League never runs Maven, Gradle, or any build
script from your repository.** Instead, the league fetches your pinned commit and compiles
your Java sources directly:

```bash
javac --release 25 -proc:none -cp searobots-api-<version>.jar -d out $(find src/main/java -name '*.java')
```

That means your submarine under `src/main/java/` must follow these rules:

- **Self-contained Java 25 source only** under `src/main/java/` (no precompiled JARs,
  no native code, no annotation processors), at most 64 `.java` files and 512 KB in total.
- **Zero external dependencies** other than `se.hirt.searobots:searobots-api` and the
  standard JDK 25 library.
- **No `searobots-engine` or `searobots-viewer` imports** in `src/main/java/` (both are
  `test` scope / dev profiles only, so your IDE and compiler enforce this automatically).
- **Safe JDK subset only:** no reflection (`java.lang.reflect`), `MethodHandles`/unsafe
  invokes, filesystem (`java.io`/`java.nio`), networking (`java.net`), threads/executors,
  `Runtime`/`ProcessBuilder`, `ClassLoader`, `System.out`, or `System.exit`.
- **Public no-arg constructor** on your `SubmarineController` class.
- **Readable source code** operating in good faith (no obfuscation or stalling).

`mvn -Pcheck` runs these checks locally, and CI runs them on every push.

---

## Developer Workflow (One-Line Maven Commands)

| Command | What It Does |
|---|---|
| `mvn test` | Runs fast unit tests, bare-`javac` compile check, and records a starter replay |
| `mvn -Pwatch` | Launches the **interactive 3D viewer** pitting your sub live against `Claude` |
| `mvn -Pwatch -Dopponent=codex -Dseed=2c` | Watch your sub live in 3D against `claude`, `codex`, `gemini`, `default`, `drone`, or another FQCN |
| `mvn -Pmatch33` | Runs **33 parallel headless league-rules matches** (alternating spawns + CPU guardrails) vs `Claude`, saving loss replays to `target/replays/` |
| `mvn -Pmatch33 -Dopponent=all` | Runs a **full gauntlet** (33 games each vs `Default`, `Gemini`, `Claude`, and `Codex`) with a combined scoreboard |
| `mvn -Pmatch33 -Dopponent=codex -Dseed=202612` | Reproducible 33-game A/B benchmark on fixed maps to measure whether a tweak improved win rate |
| `mvn -Preplay -Dreplay=target/replays/<file>.srl` | Opens any recorded `.srl` replay straight in the 3D visualizer |
| `mvn -Pcheck` | Runs the **league pre-flight check** (bare `javac -proc:none`, bytecode rules scan, 2-seed guarded smoke test) |
| `mvn -Pmanifest` | Prints a ready-to-paste `entries/<slug>.json` registration manifest using your current Git commit SHA |

Plain `mvn -Preplay` opens the practice match recorded by `mvn test`. Every live
`mvn -Pwatch` match is also recorded to `replays/` so you can rewatch it later.

> **macOS:** `-XstartOnFirstThread` is added automatically by the OS-activated Maven profile —
> Windows, Linux, and macOS all run the exact same `mvn -Pwatch` and `mvn -Preplay` commands.

### Sparring Against Another Local Submarine Repo

You can also test your sub head-to-head against a second submarine repository on your machine.
Build that repository first (`mvn compile` there), then point `-DextraCp` at its classes:

```bash
mvn -Pmatch33 -Dopponent=se.hirt.searobots.sub.geminineon.GeminiAttackSub \
  -DextraCp=../searobots-gemini-neon/target/classes

mvn -Pwatch -Dopponent=se.hirt.searobots.sub.geminineon.GeminiAttackSub \
  -DextraCp=../searobots-gemini-neon/target/classes
```

---

## Visualizing Your Submarine's "Brain" in 3D

`Suberb` publishes tactical telemetry via `output.publishContactEstimate(...)`,
`output.publishWaypoint(...)`, `output.publishStrategicWaypoint(...)`,
`output.publishFiringSolution(...)`, and `output.setStatus(...)`.

Inside `mvn -Pwatch` or `mvn -Preplay`, use these viewer hotkeys to inspect your submarine's
decisions in real time:

- **H**: Show all viewer controls
- **P**: Pause / resume (**N** steps forward a single tick)
- **1–6 / 0**: Simulation speed / maximum speed (**.** fast-forwards to the next pause event)
- **M**: 2D tactical map overlay
- **E**: Estimated enemy contact positions & uncertainty rings
- **W / G**: Planned A\* waypoints & strategic goals
- **S**: Active sonar ping rings
- **T**: Hull & torpedo trails
- **I**: Info HUD with your `setStatus` label and scores (hidden by default)
- **D / F / L**: Toggle pause on death / firing solution / torpedo launch
- **Space**: New random map (**Ctrl+R** re-runs the current seed, **Ctrl+C** copies it)
- **F2**: Simulation settings

---

## Making It Yours & Submitting to the League

1. Rename the package (`io.github.himynameisalexe.suberb`), `Suberb`, and `SuberbTorpedo` if
   you fork this. Then update the two places that name your controller class:
   `<sub.class>` in `pom.xml`, and
   `src/main/resources/META-INF/services/se.hirt.searobots.api.SubmarineController`
   (this lets the 3D viewer list your sub in its ship picker).
2. Update `name()` (2–24 characters) and `shortName()` (2-character sail code, `[A-Z0-9]{2}`).
3. Choose your license: update `LICENSE` and the matching SPDX id in `<license>` in `pom.xml`.
4. Run `mvn -Pmatch33 -Dopponent=all` and inspect any losses with `mvn -Preplay -Dreplay=...`.
5. Run `mvn -Pcheck` to catch league rule violations early.
6. Commit and push to your **public** GitHub repository.
7. Run `mvn -Pmanifest`, check the printed `githubUser` and `repo` fields, then open a
   Pull Request on [searobots-league](https://github.com/thegreystone/searobots-league)
   adding it as your `<YEAR>/<MONTH>/entries/<slug>.json` file.

---

## Next Ideas

- **Beat the strong AI subs:** Fable 5.2 wins most games with its first salvo inside 5-10
  minutes. It treats a boat that pings often as a hunter that does not run, and then fires any
  straight shot that arrives within ~185 s; it plans its own escape before every approach. What
  should work in this engine (every m/s costs 2 dB of our noise and 2 dB of our hearing, and
  anything in the listener's baffles is 20 dB quieter): get range passively from lead/lag legs
  instead of pinging, sprint and drift, approach a running enemy from its baffles and fire
  inside ~1.5 km, and fire only shots the target cannot outrun. Each of these should be chosen
  in-match from the enemy's behaviour, since every fixed version helped against some subs and
  hurt against others.
- **Beat Gemini:** our shots hit it mostly while it is slow (aiming or firing) and within
  ~2.5 km; stern chases after it sprints away from beyond ~2.2 km almost never hit. Getting the
  first accurate shot off sooner, or closing in while it is busy evading, is the open problem.
- **Quieter running, but still aggressive:** stealth survives better but rarely kills. Try
  creeping on patrol but closing fast once we have a firing solution.
- **Fewer pings:** a 220 dB ping reveals our position to the whole map.
- **Opening search:** both subs spawn 3.2-5.6 km from the centre. Use the terrain map to ping
  from a spot with line of sight over that ring, then relocate.

---

## Project Layout

```text
searobots-sub/
├── pom.xml                                        # Local dev, viewer, sparring & test profiles (NOT run by league)
├── LICENSE                                        # BSD-3-Clause; replace with your own choice
├── .github/workflows/ci.yml                       # Automatic CI on push/PR (tests + league pre-flight)
├── src/main/java/io/github/himynameisalexe/suberb/
│   ├── Suberb.java                                # The SubmarineController
│   └── SuberbTorpedo.java                         # The TorpedoController
├── src/main/resources/META-INF/services/
│   └── se.hirt.searobots.api.SubmarineController  # Names your controller class for the viewer
└── src/test/java/io/github/himynameisalexe/suberb/
    └── SuberbTest.java                            # Patrol test, combat replay, bare-javac check
```
