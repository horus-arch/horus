# horus_web

The web page of the operator, and what connects a browser to HORUS. The page chooses the setup and the subject, calibrates the
sensors, starts and stops the protocols, shows what is wrong, and has the emergency stop. It runs in any browser, on the
computer of HORUS or on a tablet next to the person who wears the device. HORUS works without it: everything that it does can
be done from the console and from Python too (see [horus_commander](../horus_commander/README.md)).

## Use

Start HORUS. The page is started with it:

```bash
ros2 launch horus_bringup horus.launch.py
```

Open `http://localhost:8080`. The menu has five screens, in the order of a session:

| Screen | What you do there |
|---|---|
| `Setup` | choose the setup and the subject, start it, stop it |
| `Subjects` | choose another subject or make one while the setup runs, and fill in the body measurements and how far the joints go |
| `Calibration` | press the buttons of the sensors, look at their data, and calibrate every muscle, segment or joint, or type its values |
| `Run` | switch the actuators on, start a protocol, let it finish or stop it, reset, move a device by hand, mark a moment, and see what is recorded |
| `System` | see what is wrong, how every part is, and the load of the computer; switch a device or a node off and on |

The bar on top is always there: the mode, the setup that runs, the subject, a light for every device and sensor, and the
emergency stop.

To open the page from a tablet or another computer, let the network in:

```bash
ros2 launch horus_bringup horus.launch.py web_address:=0.0.0.0
```

Then open `http://<address of the computer of HORUS>:8080` there. A firewall must let the ports 8080 (the page) and 8765 (the
bridge) through.

**The bridge has no passwords:** whoever can reach it can command HORUS. Use a network that you trust.

## How it works

| Part | Does |
|---|---|
| the bridge (`foxglove_bridge`) | carries topics and services between ROS and a browser, over a WebSocket |
| the server (`page_server`) | gives the files of the page to the browser |
| the page (`web/`) | runs in the browser, and talks to HORUS through the bridge only |

**The page builds itself from what HORUS says.** It has no list of devices, sensors, muscles, calibrations or protocols, and it
knows no message type: the bridge describes them.

| You add | Change in the page |
|---|---|
| a device, a sensor of a message type that has a view, a button of a sensor, a calibration, an input of a behavior | none |
| a message type | one view (see Extend). Until then it is shown as text |

### The emergency stop

It is sent as soon as the finger or the mouse goes down, on the topic that the safety controllers read themselves, ten times per
second until HORUS says that it stopped. Until then the button says `STOPPING`, and after half a second `NOT CONFIRMED`. It is
never asked twice and never switched off. The space bar and Enter press it only when the button has the focus. **It does not
replace a physical emergency stop.**

### The page is the operator

It tells the supervisor four times per second that it is there, under a name of its own. When the page that started a protocol is
closed, or its connection is lost, while a device moves, that is an emergency stop. With two pages the one that started the
protocol counts, and both can stop it. A page in a hidden tab goes on: its heartbeat has a timer of its own.

A connection without any message for 3 s counts as lost: the page says `NO CONNECTION`, and connects again. It then begins empty,
because another setup may answer. What went silent is said to be silent, and never shown as if it were true.

### What is grey, and why

A screen or a button that cannot be used now is grey, with the reason. It shows what HORUS would refuse by itself.

| What | Grey while |
|---|---|
| `Setup`, `Subjects` | a device may move, or a trial is recorded |
| `Calibration` | a protocol runs, or nothing can be calibrated. The `Done` of a step of the protocol is on `Run` |
| the start of a protocol | something is against it, such as actuators that are off or a calibration that it needs |
| switching a device or its actuators on | a protocol runs, or in an emergency stop before the reset |

### The lights

| Light | Meaning |
|---|---|
| green | it works |
| yellow | a part of it warns |
| red | a part reports an error, or went silent |
| grey | it is stopped, switched off, or its actuators are off; or it does not say how it is |

### By hand

When the behavior that runs takes values, such as `manual` in the protocol `Manual`, `Run` has the card `By hand`, with a slider and
a box for each.

- The range of a slider is the one of the joint in the description of the device, or the one of the command in the safety
  controller, made smaller by the limits of the subject. An input without a range has only a box.
- A value goes out when the slider is let go, or with Enter. Escape gives it up. The arrows move a slider on the screen only.
- It goes through the safety controller, as every other command, and stays until another one is set or the protocol ends.
- A joint moves at 5, 10 or 25 % of its largest velocity, as the operator chooses.

### Calibrations

A press on a unit runs the action `calibrate` of its node, and shows the progress, a way to cancel it, and the result or the
reason. One that collects until the operator says so has the button `Done`. This works also for a calibration that somebody else
started. With a subject selected, every unit shows its saved results, and `Use` puts an older one back in use. A calibration
whose values are typed has a box for each value and the button `Save`.

### What it costs

With the demo and one page, as a part of one processor core: the bridge uses about 0 % without a page, 4 % with `System`
and 23 % with `Calibration`, which shows the data of every sensor. Every page that is connected costs again, also a
forgotten tab.

The page is built with `npm`, which needs the internet the first time: without it, the build of this package fails. On a computer
without `npm` the package builds without the page, and the launch file says that there is none.

## Interface

| Topic or service | What the page does with it |
|---|---|
| `/horus/supervisor/state`, `command`, `estop`, `heartbeat` | reads the mode and what is wrong; starts, stops, resets, switches a device or its actuators; the emergency stop; says that it is there |
| `/horus/session/state`, `select_subject`, `list_subjects`, `mark` | reads the subject, the trial, and the sensors with their buttons; selects a subject; marks a moment |
| `/horus/launcher/state`, `start`, `stop`, `list_subjects` | lists, starts and stops the setups |
| `/horus/lifecycle_manager/manage_nodes` | starts or stops one node of the setup |
| `/diagnostics` | reads how every part is |
| `/horus/calibrations`, and `calibrate`, `finish`, `list_calibrations`, `load_calibration` of each node | calibrates |
| `<node>/...` | reads the data of a node while its card shows them |
| the `service` of a button | calls it (`std_srvs/Trigger`) |
| `/devices/<name>/robot_description`, `dynamic_joint_states`, and the parameters of `safety_controller` | reads the ranges and the values of the card `By hand` |
| `/devices/<name>/generator_server/inputs`, `set_inputs`, `finish` | reads and sets the inputs of a behavior; lets it finish |
| `/human/model/state`, `set_measurements`, `set_joint_limits` | reads and writes the body of the subject |

| Argument of `web.launch.py` | Default | Meaning |
|---|---|---|
| `web_address` | `127.0.0.1` | who can open the page and reach the bridge. `127.0.0.1`: this computer; `0.0.0.0`: also the network |
| `web_port` | `8080` | port of the page |
| `bridge_port` | `8765` | port of the bridge. With another port, open the page as `http://localhost:8080/?bridge=<port>` |

`ros2 launch horus_web web.launch.py` starts the page alone, next to a HORUS that already runs.

For every page that connects, the bridge writes one error, `received subscribe request for unknown channel: 1`. It is about the
load of the computer, which arrives all the same.

## Extend

The page is in `web/`, written in TypeScript with Vue.

| Folder | Content |
|---|---|
| `src/ros/` | the connection to the bridge: topics, services and actions by name, for any message type |
| `src/horus/` | what HORUS says, the commands of the operator, the heartbeat, and what is locked |
| `src/views/` | one view for each message type that the page can draw |
| `src/shell/` | the bar that is always there, with the emergency stop, and the menu |
| `src/pages/` | the screens and their cards |

**A view for a new message type** is one file and one line:

1. Write `src/views/MyTypeView.vue`. It gets the name of a topic as `topic`, and receives the messages with
   `useTopic`. `MuscleActivationArrayView.vue` is a short example.
2. Add the type and the view to the list in `src/views/index.ts`.

**A screen** is one line in the list `screens` of `src/router.ts`. When it can be locked, say so in `src/horus/locks.ts`.

To change the page, run it from its sources next to a HORUS that runs, and open `http://localhost:5173`. It loads again at every
saved change:

```bash
cd horus_web/web && npm install && npm run dev
```

Check the types, and run the tests that need no HORUS:

```bash
npm run check && npm test
```

## Test

`page_unit` runs the tests of `web/test/unit`, without HORUS: what the page makes of the messages, what it sends, and what is
locked when. `web/test/ros/page_check.ts` is the code of the page against a running HORUS; `test_page` of
[horus_system_tests](../horus_system_tests/README.md) runs it on the demo. Both are skipped without `npm`.
