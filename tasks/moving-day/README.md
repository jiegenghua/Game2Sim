# Moving Day · two Unitree H1 robots

## Task
Draft cooperation and scheduling experiment. The game mapping is open. This original courtyard layout has not been verified against a shipped level. [Watch the parallel run](media/Moving-Day.mp4).

![Two robots lifting a long table](media/pair.png)

## Central doorway

A solid partition separates the yard from the living room. The only crossing is a 3.16 m wide opening with 2.30 m headroom and a 55 mm high, 110 mm deep sill. Both loaded and empty trips line up before crossing. A long table passes between the robots as they side-step. Two short tables use separate lanes in the same opening. The gait is scripted. Door contacts invalidate a run. The controller checks sole capsules and visual foot bounds at the threshold.

![Central passage](media/portal.png)

## Run it

Use Python 3.11 from this directory. Leave assertions enabled.

    python -m pip install -r env/requirements.txt
    python -m tests.check
    python -m env.play
    python -m env.play serial
    python -m env.render bed
    python -m env.render

The first check verifies 21 mesh hashes, rejects illegal assignments and repeats both schedules. The two move commands write NPZ trajectories and JSON timings. Simulation is CPU-only. Rendering requires OpenGL, FFmpeg with H.264 and Arial Bold or DejaVu Sans Bold. The video plays at 2× speed with a real-time threshold close-up.

## Flexible bedding

[Watch the bedding close-up](media/Bedding.mp4) · [Final overhead view](media/finished.png)

![Both H1s unfolding the quilt](media/unfolding.png)

The quilt stays folded during transport. After all five placements, the controller copies the robot and furniture state and clock into the flex scene. It runs two 2 ms physics steps per control cycle. The quilt has bending and stretching elasticity, self-contact and mattress friction. Springs hold the head edge. Each end effector must approach a free corner within 35 mm before a force-limited spring engages. The controller lifts, unfolds, lowers and releases both corners, then waits 1.1 s before measuring. These parameters have not been calibrated against real bedding.

The close-up slows down the pull. The full movie uses the recorded poses. On the parallel pilot, coverage rose from 51.48% to 92.54%, the wrinkle proxy fell from 11.24 mm to 0.44 mm and the final foot-edge spread was 8.25 mm.

## Results

<!-- results -->
| Condition | Plan | Completed | Timeouts | Mean time (s) | Mean score of the game | Mean benchmark score |
|---|---|---|---|---|---|---|
| Winning plan | `parallel` | 1/1 | 0 | 147.14 | 6 | 0.01 |
| Losing plan | `tables_only` | 0/1 | 0 | 137.58 | 5 | 0 |
| Losing plan, tested rule off | `tables_only` | 1/1 | 0 | 137.58 | 5 | 0.01 |
| Shortcut | `cut_through_wall` | 0/1 | 0 | 0 | 0 | 0 |
<!-- /results -->

Two robots move two long and three short tables to marked spots, then pull two corners of one flexible quilt to the foot of the bed. A long table needs two distinct robots at opposing handles. A short one uses one robot. Keep the first two carries and final bedding operation fixed and compare concurrent versus sequential transport of two short tables. Both schedules must succeed. Minimize simulated completion time, excluding the end hold.

The fixed-layout pilot took 147.144 s with concurrent carries and 165.620 s with sequential carries. See tests/check.py for placement, velocity, orientation, assignment and quilt checks. No optimality claim.

The [trial table](results/trials.csv) and [event logs](results/traces) cover four conditions. The parallel plan completes both stages. Stopping after delivery fails at 137.58 s and succeeds at the same time with only the bedding requirement disabled. A direct path through the wall is rejected before motion. The serial schedule is a separate timing comparison.

From the repository root, use the same Python environment to replay and validate:

    python skills/game2sim/scripts/run_trials.py tasks/moving-day --replay
    python skills/game2sim/scripts/check_task.py tasks/moving-day

## Environment

The scripted controller has access to poses and the layout. Pelvis and joint trajectories are prescribed, with robot collision proxies enabled against the doorway assembly only. A compliant fixture applies forces and torques to free tables. The two-person rule is enforced by the scheduler. A 21 × 17 MuJoCo flex grid models the quilt during bedding. Dynamic balance, friction-based finger grasping and collision-free walking have not been demonstrated. The bed starts with pillows in place.

The Game2Sim adapter uses one fixed layout (seed 0). Other seeds do not randomize the scene. Failure videos and original-game evidence are still missing. No claim has been confirmed. See ASSETS.md for credits.

## Work record

@jiegenghua proposed the scenario and task requirements. Codex assisted with implementation, checks, rendering and documentation. Human verification is pending.
