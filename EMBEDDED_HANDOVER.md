# Embedded handover — 50 ms Hermite candidate

## Planning and playback

Keep taught-point checking, exact Cartesian geometry, S-curve time scaling, analytical IK and branch selection on the planning side. The planner produces joint position knots at a nominal 50 ms interval. Compute joint slopes with MATLAB `gradient(q,t)` using the actual knot times, then set the initial, final and intermediate intended-stop slopes to zero in the playback payload. Retain the original planner estimates for diagnostics.

The playback side consumes the validated joint payload on a global 2 ms clock. Keep only the active interval coefficients and advance a monotonic cursor. This is the provisional candidate tested in Experiment 04. The project default still uses 50 ms planning with linear interpolation.

| Data | Units and meaning |
| --- | --- |
| `t[k]` | Seconds from trajectory start, strictly increasing |
| `q[k,1:6]` | Joint positions in rad, in robot_ver2 J1–J6 order and with the planner’s signs and offsets |
| `v[k,1:6]` | Joint velocities in rad/s, with exact zero at intended stops |
| Stop indices | Optional integer list of start, internal stop and final knot indices. Slopes already carry the stop values |
| Command clock configuration | Execution origin and nominal 0.002 s period, with the terminal tick/hold convention |

Coordinates, welding TCP poses, S-curve phase data and IK diagnostics belong to the planner or offline verification. The playback interface needs the joint records and timing above. Confirm joint units and ordering at the actual controller boundary before integration.

## Active interval arithmetic

The four coefficients use normalized interval progress and are calculated independently for each joint. Initialize the cursor at the first interval and prepare it before the first tick. This pseudocode describes Experiment 04 behavior.

```text
prepare(i):
    h = t[i+1] - t[i]
    delta = q[i+1] - q[i]
    left = h * v[i]
    right = h * v[i+1]
    a = q[i]
    b = left
    c = 3*delta - 2*left - right
    d = -2*delta + left + right
    retain only t[i], h, a, b, c, d

command(tick_time):
    while there is a later interval and tick_time >= t[i+1]:
        i = i + 1
        prepare(i)
    if tick_time >= t[last]:
        return q[last]
    if tick_time == t[i]:
        return q[i]
    u = (tick_time - t[i]) / h
    return a + u * (b + u * (c + u*d))
```

Use the actual interval duration, including shortened segment tails. At an exact interior knot the cursor selects the departing interval and returns the stored joint position. If several boundaries fall between successive ticks, advance through each crossed interval. Keep an off-grid stop in the knot list with its zero slope, while continuing the global command clock. A tick may fall on either side of a stop without issuing a command at the exact stop time. The first tick at or after the terminal time issues the exact final stored position and holds it. A commanded dwell policy, if required, is a controller decision.

## Trajectory payload

Let `N` be the actual knot count, `K = N−1` the interval count, `S` the retained stop-index count, and `M` the number of commands. Float32 formulas count four bytes per scalar. These are payload sizes.

| Representation | Bytes |
| --- | ---: |
| Positions and timestamps | `28N` |
| Positions, velocities and timestamps | `52N` |
| Positions, velocities, accelerations and timestamps | `76N` |
| Preferred active interval, including metadata | `52N + 96 + 8 + 4 + 4S` |
| Experiment 04 precomputed coefficients with the same retained knots | `52N + 100K + 4S` |
| Fully precomputed uniform position commands | `24M`, plus external clock/count metadata |

Active state includes 96 B for one six-joint coefficient block, 8 B for interval start and duration and an estimated 4 B for the cursor. Experiment 04 estimated a separate **112 B** arithmetic scratch allowance in float32 for the studied operations. It is an algorithmic estimate, so measure stack and working storage in the target implementation. The precomputed comparison retains the knot data plus 96 B of coefficients and 4 B of duration per interval.

| Path | 50 ms knots | Complete knot data (B) | Active payload (B) | Precomputed payload (B) | 2 ms linear knots / position payload (B) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Line | 114 | 5,928 | 6,044 | 17,236 | 2,826 / 79,128 |
| Arc | 118 | 6,136 | 6,252 | 17,844 | 2,926 / 81,928 |
| Full circle | 203 | 10,556 | 10,672 | 30,764 | 5,039 / 141,092 |
| Multi-segment | 429 | 22,308 | 22,440 | 65,132 | 10,683 / 299,124 |

Planning memory separately includes the robot model, IK branches, Cartesian poses, trajectory arrays and offline diagnostics. The MATLAB runs measured named trajectory arrays, so peak planner memory remains unknown. Playback also needs stack, buffers, alignment, communication, concurrency and safety state. The figures above leave that allocation to the embedded system design.

## Existing timing and numerical evidence

Experiment 02 measured 50 ms planning medians of **0.25–1.39 s**, versus **18.46–72.54 s** at 2 ms on the same MATLAB host. Experiment 04 measured float32 medians of **8.66–36.13 µs** to prepare an interval, **1.23–5.24 µs** for cached Horner position evaluation, and **8.78–35.34 µs** for cursor advancement plus preparation. The MATLAB active loop took **4.96–8.93 ms per entire trajectory** versus **0.97–1.58 ms** for vectorized evaluation with coefficients already available. These measurements characterize the host methods. An embedded latency budget needs target measurements under actual scheduling.

Experiment 04 observed exact same-precision numerical agreement between active and precomputed playback on the four demonstration paths. The largest float32 difference versus double was 8.08×10⁻⁷ rad in position and 1.65×10⁻⁵ rad/s in velocity. Timestamp quantization changed interval selection at some nominal knot ticks, with up to 0.946 µs command-clock rounding over the studied trajectories. Hermite provides continuous velocity in exact arithmetic, while acceleration can jump at knots. Joint reversals include legitimate IK turns and smaller interpolation-induced excursions. The reference studies leave physical weld tolerances, actuator limits, collision clearance and controller tracking open.

Existing evidence is in [Experiment 02](EXPERIMENT_02_REPORT.md), [Experiment 03](EXPERIMENT_03_REPORT.md), and [Experiment 04](EXPERIMENT_04_REPORT.md), including the [memory](evidence/experiment-04/active_interval_evaluation/active-memory.csv) and [timing](evidence/experiment-04/active_interval_evaluation/active-metrics.csv) CSVs.

## Confirm with the embedded teammate

- Which MCU and usable RAM budget apply? Where do the complete knot array, active interval, command buffers, and stack live?
- What is the longest supported path and maximum knot count? Is storage resident, loaded per path, or streamed with a defined underrun policy?
- Where does planning run and who validates the record before playback? How is a partial or rejected trajectory reported to the controller?
- What is the 2 ms compute budget under actual task scheduling, communication, monitoring and error handling? What are the available arithmetic types and compiler/FMA settings?
- Which timestamp representation and tick source will prevent avoidable loss of precision or accumulated clock drift? How are exact knots, off-grid stops, required dwell and final hold scheduled?
- What joint position command interface, units, ordering, acknowledgments and fault behavior does the controller expect?
