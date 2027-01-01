# Ember / Night Watch
A standalone overnight scenario with three already burning fires, two seated adults per fire, six free logs, and a Stretch 3. Seeds vary log and forest positions. The robot starts on the service path and drives along it under wheel feedback. The scripted planner knows the map and timers. It evaluates permutations of pending camps after each delivery, preferring feasible orders with less travel. The comparison policy minimizes time to the next delivery.

The starting fuel lasts 40, 72 and 98 seconds. Each distinct physical delivery adds 105 seconds. Dawn is at 212 seconds. An empty fire ends the task immediately and costs its two campers. The monster attack is a scripted terminal animation. The countdown freezes during that cutscene. The flame, campers and monster are visual. Grasping and driving are simulated by MuJoCo. Playback is accelerated.

Python 3.11, mujoco 3.3.7, numpy 1.26.0, Pillow 11.3.0. Use assertions. From this directory run:
    python watch.py 0 guard
    python watch.py 0 nearest
    python movie.py
Rendering uses OpenGL, ffmpeg with libx264 and macOS Arial Bold. JSON events are [simulation time, zero-based camp, log ID]. lost = -1 means no loss. The included model comes from google-deepmind/mujoco_menagerie, revision 75baad4273c9baa79bbafd158a96098831a96b3a. See hello_robot_stretch_3/LICENSE. Other assets are procedural.

## Reproducing the pilot

Install with `python -m pip install -r requirements.txt` in a Python 3.11 environment. Run `python check.py` for four seeds and three conditions in a temporary directory. The diagnostic `python watch.py 0 no-burn` follows the same nearest-first policy and disables termination on expiry only. The timers still advance. Use `python movie.py test` after the two seed-0 runs to render stills. Linux rendering can use DejaVu Sans Bold.

[Proposal and videos](https://github.com/primorLee/Game2Sim/issues/68). This standalone pilot does not implement the upstream evaluation harness.
