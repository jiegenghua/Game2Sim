# Moving Day · two Unitree H1 robots

## Task
Draft cooperation and scheduling experiment. The game mapping is open. This original courtyard layout has not been verified against a shipped level. [Watch the parallel run](media/Moving-Day.mp4).

![Two robots lifting a long table](media/pair.png)

## Run it

Use Python 3.11 from this directory. Leave assertions enabled.

    python -m pip install -r requirements.txt
    python check.py
    python move.py
    python move.py serial
    python render.py

The first check verifies 21 mesh hashes, rejects illegal assignments and repeats both schedules. The two move commands write NPZ trajectories and JSON timings. Simulation is CPU-only. Rendering requires OpenGL, FFmpeg with H.264 and Arial Bold or DejaVu Sans Bold. The video plays at 3× speed.

## Results

Two robots move two long and three short tables to marked spots, then pull the two halves of a quilt to the foot of the bed. A long table needs two distinct robots at opposing handles. A short one uses one robot. Keep the first two carries and final bedding operation fixed and compare concurrent versus sequential transport of two short tables. Both schedules must succeed. Minimize simulated completion time, excluding the end hold.

The fixed-layout pilot took 98.724 s with concurrent carries and 110.584 s with sequential carries. See check.py for placement, velocity, orientation, assignment and quilt checks. No optimality claim.

## Environment

The scripted controller has access to poses and the layout. Pelvis and joint trajectories are prescribed, with robot collisions disabled. A compliant fixture applies forces and torques to free tables. The two-person rule is enforced by the scheduler. The quilt uses sliding strips and tendon limits. Dynamic balance, contact grasping, cloth physics and collision-free walking have not been demonstrated. The bed starts with pillows in place.

This standalone pilot lacks the Game2Sim harness, seeded trials, failure recordings and original-game evidence. No claim has been confirmed. See ASSETS.md for credits.

## Work record

@jiegenghua proposed the scenario and task requirements. Codex assisted with implementation, checks, rendering and documentation. Human verification is pending.
