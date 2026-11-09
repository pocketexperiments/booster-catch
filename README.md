# Booster Catch

A 2D rocket-booster simulator in a single web page. The booster arrives from the top right, and you fly it back down onto the "chopstick" arms of the launch tower on the left.

The game is also a small playground for trajectory optimization: you can design a flight path by hand, or let an automatic search find one.

**Play:** open `index.html` in a browser. A gamepad is recommended, but the keyboard works too.

## The model

- **Body:** a long uniform rigid rectangle, 70 m × 9 m, with 200 t dry mass and 100 t propellant.
- **State:** position, velocity, angle, angular rate, thrust, gimbal angle and mass.
- **Engine:** one gimballed engine at the bottom.
  - maximum thrust is 2× the starting weight;
  - minimum throttle is 30 %;
  - the gimbal tilts up to ±15° at no more than 30°/s;
  - thrust follows the command with a 0.25 s lag;
  - mass decreases with the propellant burned.
- **Air:** quadratic drag, split into an axial part and a broadside part.
- **Integration:** [numeric.js](https://github.com/sloisel/numeric) (Dormand–Prince RK45), with an RK4 fallback, at 60 steps per second. The controls are held constant over each step, so a recorded flight replays exactly.

All vehicle and physics values can be changed in the *Vehicle & physics* settings.

## The goal

Bring the two hardpoints (the yellow nubs) down onto the tower arms. The body passes between the arms, and the green mark shows the ideal spot.

A catch needs all of these at contact:

| Quantity | Limit |
|---|---|
| horizontal speed | ≤ 3 m/s |
| vertical speed | ≤ 4 m/s |
| tilt | ≤ 5° |
| rotation rate | ≤ 5°/s |

Anything else touching the tower or the ground is a crash. Choose *Easy*, *Normal* or *Hard* for the starting scenario.

## Controls

| Action | Gamepad | Keyboard |
|---|---|---|
| Throttle | left stick ↕ | W / S |
| Gimbal | right stick ↔ | A / D |
| Take over from a replay, then engine on/off | L3 (left stick click) | Space |
| Restart, correcting the base recording | A | Enter |
| Restart, already taken over | R3 (right stick click) | Q |
| Save over the base (after a catch or crash) | B | F |
| Save as a new recording | X | N |
| Free flight from the start | Y | R |
| Recordings list | Select | L |
| Pause | Start | P |
| Design mode | *Design path* button | M |

**Replay + correct.** A saved flight is replayed from the same start, and the sticks only add a small correction on top. Take over at any moment to fly the rest yourself.

**Rewind.** After a catch or a crash, push the right stick → to go back in time (← goes forward). Then press A to restart from that moment.

**Prediction lines.**
- The cyan line shows where the booster goes if the current thrust is held and the gimbal is centred. Its ticks show the body axis each second, and a ghost booster shows the position 1 s ahead.
- The dashed yellow line shows the path with the engine off.

**Checkpoints.** In the settings you can add circles to fly through, each with allowed velocity ranges. *Safety gates* additionally require that an engine-off fall from there ends at least 80 m from the tower. A catch only counts if every checkpoint was passed.

## Design mode and automatic search

Press **M** (or the *Design path* button) to open design mode. There the flight is a sequence of 2ⁿ equal-length segments, each with a constant throttle and gimbal:
- you set the values with sliders and see the whole resulting path at once;
- **Auto search** finds a catch automatically;
- **Scan durations** also searches for the shortest flight time, which uses the least propellant;
- **F** or **N** flies the design and saves it.

The search methods are explained, compared with standard trajectory-optimization methods and measured in [docs/trajectory-search.md](docs/trajectory-search.md):
- **Bidirectional "meet in the middle" shooting:** a flight from the start and one integrated backward from the catch are fitted together.
- **Coarse-to-fine pattern search.**
- **Newton (Levenberg–Marquardt) polish:** refines the result in the full model, with contacts and checkpoints as constraints.

## Storage

Recordings, designs and checkpoints are kept only in your browser's local storage. Nothing is sent anywhere. **CSV** exports the current flight.

## License

MIT, see [LICENSE](LICENSE). numeric.js is loaded from a CDN and has its own MIT licence.
