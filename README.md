# Pick-and-place with fault recovery

A simulated UR5e arm picks up a block with a suction cup and places it in a bin. While it works,
a fault injector silences the block's sensor, makes the cup fail, kills the arm's action server or
stops the heartbeat on the CAN bus. The task node notices, then retries or stops safely.
ROS 2 Jazzy, Gazebo Harmonic, C++ and Python.

![The live page during a lost heartbeat](docs/dashboard.png)

## Results

The same 60 trials, once without and once with recovery. Each trial has its own block position,
and four of five trials have a fault. Both modes get the same faults at the same steps (seed 2026).

| | No recovery | Recovery |
|---|---:|---:|
| Block in the bin | 29 of 60 (48%) | 51 of 60 (85%) |
| – no fault | 12 of 12 (100%) | 12 of 12 (100%) |
| – sensor silent for 2–5 s | 4 of 9 (44%) | 9 of 9 (100%) |
| – cup fails once or twice | 0 of 9 (0%) | 9 of 9 (100%) |
| – arm server killed | 0 of 12 (0%) | 12 of 12 (100%) |
| – no heartbeat for 2–5 s | 9 of 9 (100%) | 9 of 9 (100%) |
| Fault that doesn't end: safe stop | 0 of 9 (0%) | 9 of 9 (100%) |
| Unsafe trials | 12 | 0 |
| – moved without a heartbeat | 12 | 0 |
| – dropped the block | 0 | 0 |
| Says placed, but the bin is empty | 19 | 0 |
| Time lost to a recovered fault, as the task reports it, median / longest | – | 2.7 / 4.6 s |
| Whole trial longer than one without a fault, median / longest | – | 3.7 / 7.2 s |

- With recovery, all 39 trials whose fault ended put the block in the bin. The 9 others had a fault
  that never ends (60 s, or a cup that never holds). There a safe stop is the best possible result,
  so 51 of 60 is the most that recovery can reach.
- Without recovery the arm ignores a lost heartbeat. It reaches the bin, but it moves while nobody
  knows the device's state. That is why those trials count as a success and as unsafe.
- "Without recovery" means a task that takes one step after the other and checks nothing. A better
  written simple task would do better than this column.
- Most of the time lost is the fault itself, which lasts 2 to 5 s. The task's own figure leaves out
  the second approach after a failed grip; the last row includes it.
- Success and "unsafe" come from Gazebo's true block position and the joint states, not from what
  the task says. "Unsafe" means: the arm moved more than 0.7 s after the last heartbeat, or the
  block fell somewhere else.
- One run, on one GitHub runner with 4 cores. 9 to 12 trials for each kind of fault are few: 9 of 9
  doesn't show that it always works.

Every trial is in [`results/trials.jsonl`](results/trials.jsonl), the commit and seed in
[`results/manifest.json`](results/manifest.json). `python3 trials/recount.py` counts the main
numbers again with separate code. While I developed, I used seeds 7 and 11 only.

## Run it

You need Docker, and Linux for the virtual CAN bus. Everything else is in the image.

```
make can        # once after each start of the computer: creates vcan0 (asks for sudo)
make demo       # the cell; the live page is at http://127.0.0.1:8090
make test       # unit tests, whole cycles in Gazebo, recorded bags
make page       # the live page in a real browser (needs uv)
make compare    # 60 trials without and 60 with recovery, about 25 minutes, writes results/
```

While the demo runs, start a pick, and break something:

```
docker exec -it $(docker ps -qf ancestor=pick-recovery) /run.sh \
  ros2 action send_goal --feedback /pick_place cell_interfaces/action/PickPlace {}
docker exec -it $(docker ps -qf ancestor=pick-recovery) /run.sh \
  ros2 topic pub --once -w 3 /fault cell_interfaces/msg/Fault "{kind: heartbeat, seconds: 3}"
```

Docker Desktop on a Mac has no `vcan`. There, `CAN=udp:7700` sends the same frames over UDP:
`make demo CAN=udp:7700`. I haven't run that path; all results come from Linux with `vcan0`.

## How it works

```
 task (C++) ── /arm/move_to ──► arm_server (C++) ──► trajectory controller ──► Gazebo
   │  ▲  └──── /cup/grip ─────► cell_io (Python: cup and block sensor) ◄───────── │
   │  └── /health ── health (C++) ◄── can_bridge (C++) ◄── vcan0 ◄── can_device (Python)
   └ /pick_place, an action         fault_injector (Python)      dashboard (Python, web page)
```

| Problem | Noticed by | Then | If it doesn't end |
|---|---|---|---|
| Sensor silent | no reading for 0.5 s | stand still, measure again | safe stop after 10 s |
| Block not held | the cup's state after lifting | open, measure and lift again | safe stop after 3 more tries |
| Arm server gone | no feedback for 1 s | cancel at the controller, wait for a new server | safe stop after 25 s |
| Heartbeat lost | none for 0.35 s, or a repeated counter | stand still at once | safe stop after 10 s |

A safe stop means: the arm stands still and keeps what it holds.

The CAN frames: `0x701` is the heartbeat (state, counter) every 0.1 s; `0x181` to `0x186` hold a
joint's position, speed and motor temperature every 0.05 s.

## How it is tested

- `src/cell/test`: the health monitor alone, with made-up times and frames.
- `tests/test_cell.py`: whole cycles in Gazebo without a window, and each fault, once ending and
  once not.
- `tests/test_replay.py`: plays the recorded runs in `bags/` into the health node and checks what
  it notices, and when.
- `tests/page.py`: opens the live page in a browser, breaks things, and looks.
- `tests/breakages.py`: breaks the code on purpose, one place at a time. The tests
  notice all 18 changes. Five of the first 16 got past the first version of the tests.

Three bugs that only long runs or killed processes showed:

- A new arm server read its simulated clock as 0, and then took its first move for minutes late.
  Now it offers the action only when it knows the robot, the time and the controller.
- About one move in a hundred ended with an unknown result, because a request for the result
  overtook its goal. The action servers now take one request at a time.
- After a kill, the next server sometimes hung at its start, and stopped doing so without shared
  memory between the nodes. I didn't prove the cause.

## What is real and what isn't

- Simulated: the arm, the block, the cup (a joint that Gazebo attaches and detaches; no air
  pressure), the sensor (Gazebo's true position plus 1 mm of noise) and the motor temperatures.
- Real: the ROS 2 nodes, the action servers, the kernel's CAN sockets, the kill signal.
- The arm model is `ur_description` by Universal Robots. The controllers come from ros2_control.
- The stop on a lost heartbeat is ordinary software on one computer. It isn't a safety system.

## Who wrote it

A coding agent wrote the C++ and the Python, the tests and this text, from the
owner's specification. The specification asks that the code in both languages is the owner's own.
That part is still open.

## License

MIT
