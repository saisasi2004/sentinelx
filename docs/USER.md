# How to use SentinelX

SentinelX is a simulated security robot. It drives around a warehouse, looks for things that should not be there, takes
a photo of each one and saves it in a list. You control it from a web page.

**The one thing to remember:** wait until the status at the top right says **Idle**. Until then the robot will not move and
*Start patrol* stays off.

The red numbers in the pictures were added for this guide. They are not part of the app.

## Your first patrol

### 1. Start the app

Open a terminal and run:

```bash
cd ~/sentinelx && source install/setup.bash && ros2 launch sentinelx_bringup sentinelx.launch.py
```

Two windows open, Gazebo and RViz. Then open <http://127.0.0.1:8080> in your browser. This page is the one you work with.

Keep the terminal open. It prints a lot of text, and that is normal.

### 2. Wait until the robot is ready

The status at the top right goes from *Initializing* to *Localizing* to **Idle** by itself. This takes up to a minute. At
**Idle** the robot knows where it is, and you can go on.

**Only if it stays on *Localizing* for more than a minute,** set the position yourself. Click **Mapping**:

![Setting the start position](images/user/2-start-position.png)

Scroll down to the box **Initial pose**, then:

1. Click **Use origin**. This is the place where the robot always starts.
2. Click **Set pose**, then **OK** in the question that appears.

If a small message says *Declined*, wait 10 seconds and click **Set pose** again.

### 3. Start the patrol

![Ready to start](images/user/3-start-patrol.png)

Click **Mission Control**, then **Start patrol** (1). The status (2) changes to *Patrolling*. If the message says
*Nav2 is still activating* or *Camera not ready*, wait a few seconds and click again.

### 4. Watch it

![Robot on patrol](images/user/4-patrolling.png)

The blue arrow on the map is the robot. The blue line is where it is going, and the green line is where it has been.

| Button | What it does |
| --- | --- |
| **Pause** (1) | Stops the robot. You can continue later |
| **Return** (2) | Sends the robot back to its dock |
| **E-stop** (3) | Stops at once and locks the robot, see [emergency stop](#emergency-stop) |

The robot visits the eight racks R01 to R08 once, then stops with *Mission complete*. Click **Start patrol** for another
round.

After **Pause** the buttons change:

![Paused robot](images/user/5-paused.png)

**Resume** (1) continues, **End mission** (2) ends this patrol, and **Return** (3) goes back to the dock.

### 5. Close the app

Press `Ctrl+C` in the terminal and wait until you can type again, up to 20 seconds. Red lines such as
*process has died* are normal at this moment.

## Try another warehouse

There are five warehouses. When you load one, Gazebo changes to it and the robot does the rest by itself: it explores
first, and then it checks every checkpoint on the map it made.

> This part is new. Compact 02 has been tried from start to end, the other new ones not yet. The pictures in this guide are
> older and do not show the box *Environment*.

**Once, before the first use,** build the new files. Close the app, then run:

```bash
cd ~/sentinelx && scripts/build
```

Then start the app as in step 1, and:

1. Open **Mapping**. The box **Environment** is at the top.
2. Choose a warehouse and click **Load environment**, then **OK**.
3. Gazebo and RViz close and open again with the new warehouse. Wait.
4. Watch the list in the box. Each line changes from *Waiting* to *Running* to *Done*:
   *Explore the warehouse*, *Save the map*, *Load the map*, *Find the robot on it*, *Check the checkpoints*.

| Warehouse | What is different | Checkpoints |
| --- | --- | --- |
| West 01 | The first one. Two rows of racks and one long aisle | 8 |
| Compact 02 | Small room, racks against the walls. Start with this one, it is the quickest | 4 |
| Rooms 03 | A hall and two rooms with doorways | 6 |
| Islands 04 | Racks turned sideways, back to back | 8 |
| Corner 05 | L-shaped hall | 6 |

Every rack has its ArUco marker, R01 has marker 1 and so on. The robot stops in front of each one.

- **To stop it,** click **Pause**. While it still explores, **Explore and check** in the same box goes on. During the check,
  **Resume** goes on.
- **The map is saved by itself** with a name such as `rooms-1`. The next time it is `rooms-2`.
- **A checkpoint the robot cannot reach** is skipped and named in the box.
- **Load map** lists only maps of the warehouse that is open now.

To start directly with one of them, add its name (`west`, `compact`, `rooms`, `islands` or `corner`):

```bash
cd ~/sentinelx && source install/setup.bash && ros2 launch sentinelx_bringup sentinelx.launch.py environment:=compact
```

## Give the robot something to find

The warehouse is empty at first, so a normal patrol finds nothing. Put an object in its way:

![Choosing a scenario](images/user/6-scenario.png)

1. The robot must be stopped. If it is on patrol, click **Pause**, then **End mission**.
2. Open **Diagnostics**, choose `yellow` (1) and click **Apply** (2). *Loaded now: yellow* appears below.
3. Click **Start patrol**.

| Choice | What appears |
| --- | --- |
| `clear` | Nothing |
| `yellow` | A yellow package |
| `red` | A red hazard |
| `tagged` | A package with a marker, in the wrong place |
| `pair` | Two objects |
| `blocked` | An obstacle that blocks the aisle, so the robot must find another way |
| `cart` | A moving cart. It does not stop for the robot and can touch it |

In **Perception** you can watch the camera while the robot finds the object and drives up to it:

![The camera finds the package](images/user/7-found.png)

Then open **Incidents**. Click the blue name (1) to see the photo:

![List of incidents](images/user/8-incidents.png)

![Photo and details](images/user/9-incident-detail.png)

Scroll down in this window and click **Acknowledge** ("I have seen it") or **Resolve** ("it is done"), then **OK**. **CSV** and
**JSON** in the list download all records.

## Send the robot to a place

![Choosing a destination](images/user/10-go-to-point.png)

Open **Navigation**. The robot must be stopped.

- **Any place:** click the map, then **Send goal** (1) and **OK**.
- **A rack or your own saved point:** choose it in the list (2) and click **Go** (3).

The robot refuses places inside racks, near walls or in the restricted zone, and a message tells you so.

## Drive it yourself

![Manual drive](images/user/11-manual.png)

Open **Manual drive** and click **Take control** (1). **Hold** an arrow key or an arrow button (2). The robot stops when
you let go, and it also stops by itself before it hits something. Click **Exit manual** (3) when you are done.

## Emergency stop

Click **E-stop** at the top right, on any page. To release it:

![Releasing the emergency stop](images/user/12-estop.png)

Open **Diagnostics**, click **Reset E-stop** (1) and then **OK**. The robot stays still until you click **Resume** or
start something new.

## Make your own map

You do not need this for patrols. A finished map, `west`, is included. Do it only if you want to see how mapping works.

Start the app again first, because mapping must begin at the robot's start position.

![Making a map](images/user/13-new-map.png)

1. In **Mapping**, click **Start SLAM** (1) and **OK**. You do not set a position for this.
2. Click **Explore** (2). If it says *Declined*, wait a few seconds and click again. The robot drives around by itself
   for about 7 minutes. **Pause** (3) ends it earlier.
3. **Save it, or it is lost.** Type a name without spaces (4), for example `mymap`, and click **Save map** (5).
4. Close the app and start it with your map:

```bash
cd ~/sentinelx && source install/setup.bash && ros2 launch sentinelx_bringup sentinelx.launch.py revision:=mymap
```

*Start patrol* is off while you make a map. To get back to patrols, close the app and start it normally.

## The two other windows

You can ignore both. Closing them does not stop the robot.

**Gazebo** shows the simulated warehouse in 3D. Drag with the mouse to look around, and scroll to zoom.

![Gazebo window](images/user/window-gazebo.png)

**RViz** shows what the robot knows: map, sensors, path and camera. The robot appears when the status is *Idle*.
With **2D Goal Pose** (1) you can also send the robot somewhere: click it, then click and drag on the map. **2D Pose
Estimate** (2) sets the position in the same way.

![RViz window](images/user/window-rviz.png)

To start without one of them, which also makes a slow computer faster:

```bash
cd ~/sentinelx && source install/setup.bash && ros2 launch sentinelx_bringup sentinelx.launch.py gazebo:=false rviz:=false
```

## When something does not work

| What you see | What to do |
| --- | --- |
| *Localization pending* | The robot does not know where it is. Set the position, [step 2](#2-wait-until-the-robot-is-ready) |
| The box *Environment* is missing in **Mapping** | The browser shows an old page. Press `Ctrl+Shift+R` once |
| *Start patrol* is grey | Look at the status at the top right. *Localizing*: step 2. *Patrolling*: it is already running. *E-stop*: [reset it](#emergency-stop). If you started SLAM, start the app again |
| A message starts with *Declined* | The robot refused and the message says why. Just after the start, wait 10 seconds and click again |
| Other buttons are grey | The robot is moving. Click **Pause** |
| *SentinelX has new files that are not installed yet* | Run `cd ~/sentinelx && scripts/build` once, then start again |
| The box *Environment* says *Restart SentinelX* | An older copy is still running. Press `Ctrl+C` in its terminal and start again |
| The box *Environment* says *Stopped at the step …* | The reason is next to it. Click **Load environment** to begin again |
| You clicked **Load map** | Wait for *Idle*. The robot keeps its position. If it did not know it before, set it in **Mapping** |
| *Not lined up with the dock* | The robot is not where it thinks it is. Click **Return** again. If it fails again, set the position in **Mapping**: click the robot's real place on the map, type its direction and click **Set pose** |
| You moved the robot with the mouse in Gazebo | Set the position again in the same way. Small pushes, for example by the cart, are corrected without you |
| The robot pauses by itself | The computer was too slow for a moment. Click **Resume**. If it happens often, start without the two windows |
| *Telemetry unavailable* | The app is not running. Start it in the terminal |
| The page does not open | Wait 20 seconds and reload. Check that the terminal is still running |
| The terminal repeats *Message Filter dropping message* or *Please set the initial pose* | Normal while the app starts, until the status is *Idle* |

More detail for developers is in the [README](../README.md) and [limitations](limitations.md).
