# Training a pilot

Simulator only: nothing here talks to a radio or a drone. Needs Python and PyTorch.

- `whoop_env.py`: many practice drones at once, with the physics of `../sim.cpp`, flying a course saved by the course editor
- `train.py`: teaches a small network to fly it fast without a crash
- `night.py`: a fast and a slow pilot for each course, side by side
- `show.py`: a page that replays flights; `stress.py`: how it does when the drone is not as expected
