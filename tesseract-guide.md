# Tesseract guide

**This guide explains how Tesseract plans robot-arm motion, as set up in this repo.** [Tesseract](https://github.com/tesseract-robotics/tesseract) is an open-source C++ framework (ROS-Industrial) that turns a goal such as "put the tool at this pose" into a collision-free, time-stamped sequence of joint values that a robot arm can execute. In this repo a ROS 2 planning server wraps it, and the Python client `revised_planning_client.py` sends it requests. Four ideas explain almost everything the server does: the **environment** (the robot and its surroundings), the **program** (the motion you want), **profiles** (tuning settings) and the **pipeline** (the chain of planning steps). The guide explains each, then every step and planner in the chain and the settings that change its behaviour. Robotics terms are defined where they first appear and collected in [Terms used throughout](#terms-used-throughout).

## Contents

- <details><summary><a href="#overview">Overview</a></summary>

  - [The request at a glance](#the-request-at-a-glance)
  - [Terms used throughout](#terms-used-throughout)
  - [How to read this guide](#how-to-read-this-guide)

  </details>
- <details><summary><a href="#environment">Environment</a></summary>

  - [What the environment contains](#what-the-environment-contains)
  - [Loaded at bringup, changed by commands](#loaded-at-bringup-changed-by-commands)
  - [The client does not send the environment: the cache](#the-client-does-not-send-the-environment-the-cache)
  - <details><summary><a href="#where-the-environment-shows-up-in-a-request">Where the environment shows up in a request</a></summary>

    - [`initial_state` in the response](#initial_state-in-the-response)

    </details>

  </details>
- <details><summary><a href="#program-profile-and-pipeline">Program, profile and pipeline</a></summary>

  - [What the revised client sends](#what-the-revised-client-sends)
  - <details><summary><a href="#program-what-to-do">Program: what to do</a></summary>

    - [The start waypoint](#the-start-waypoint)

    </details>
  - [Profile: how to plan](#profile-how-to-plan)
  - [Pipeline: which steps run](#pipeline-which-steps-run)

  </details>
- <details><summary><a href="#pipeline-graph-trajoptpipeline">Pipeline graph: TrajOptPipeline</a></summary>

  - [Reading the graph](#reading-the-graph)
  - [What each step does, and its profile namespace](#what-each-step-does-and-its-profile-namespace)
  - [The real executed graph](#the-real-executed-graph)

  </details>
- <details><summary><a href="#pipelines-what-they-are-for">Pipelines: what they are for</a></summary>

  - [The shipped pipelines](#the-shipped-pipelines)
  - [Raster pipelines](#raster-pipelines)
  - [All pipeline diagrams](#all-pipeline-diagrams)

  </details>
- <details><summary><a href="#pipeline-steps-and-their-profiles">Pipeline steps and their profiles</a></summary>

  - [Which config belongs to which task](#which-config-belongs-to-which-task)
  - [How a task finds its profile](#how-a-task-finds-its-profile)
  - [ProcessInputTask and FormatInputTask](#processinputtask-and-formatinputtask)
  - [MinLengthTask](#minlengthtask)
  - [DiscreteContactCheckTask](#discretecontactchecktask)
  - [IterativeSplineParameterizationTask](#iterativesplineparameterizationtask)

  </details>
- <details><summary><a href="#planning-algorithms">Planning algorithms</a></summary>

  - [The planners at a glance](#the-planners-at-a-glance)
  - <details><summary><a href="#shared-concepts">Shared concepts</a></summary>

    - [Where each profile is looked up](#where-each-profile-is-looked-up)
    - <details><summary><a href="#collision-settings">Collision settings</a></summary>

      - [Setting pair margins and allowed collisions](#setting-pair-margins-and-allowed-collisions)

      </details>
    - [What an omitted field means in a profile override](#what-an-omitted-field-means-in-a-profile-override)

    </details>
  - <details><summary><a href="#ompl">OMPL</a></summary>

    - [OMPL version](#ompl-version)
    - [How OMPL runs](#how-ompl-runs)
    - [`solver_config`](#solver_config)
    - [Collision checking in OMPL](#collision-checking-in-ompl)
    - [OMPL example](#ompl-example)
    - [Planner reference](#planner-reference)

    </details>
  - <details><summary><a href="#trajopt">TrajOpt</a></summary>

    - <details><summary><a href="#how-trajopt-runs-in-tesseract">How TrajOpt runs in Tesseract</a></summary>

      - [The unknowns and the seed](#the-unknowns-and-the-seed)
      - [Terms: costs and constraints](#terms-costs-and-constraints)
      - [Which config makes which term](#which-config-makes-which-term)

      </details>
    - [Move profile (`trajopt_default_move`)](#move-profile-trajopt_default_move)
    - [Composite profile (`trajopt_default_composite`)](#composite-profile-trajopt_default_composite)
    - <details><summary><a href="#solver-profile-trajoptosqpsolverprofile">Solver profile (<code>TrajOptOSQPSolverProfile</code>)</a></summary>

      - [Can Tesseract switch the QP solver?](#can-tesseract-switch-the-qp-solver)
      - [Why OSQP has its own profile](#why-osqp-has-its-own-profile)
      - [`opt_params` (the trust-region SQP)](#opt_params-the-trust-region-sqp)
      - [`settings` (OSQP) and `update_workspace`](#settings-osqp-and-update_workspace)

      </details>
    - [TrajOpt example](#trajopt-example)
    - [Tuning recipes](#tuning-recipes)

    </details>
  - [TrajOpt IFOPT](#trajopt-ifopt)
  - <details><summary><a href="#descartes">Descartes</a></summary>

    - <details><summary><a href="#how-descartes-runs">How Descartes runs</a></summary>

      - [Which config acts at which stage](#which-config-acts-at-which-stage)

      </details>
    - [Move profile (`DescartesDefaultMoveProfile`)](#move-profile-descartesdefaultmoveprofile)
    - [Solver profile (`DescartesLadderGraphSolverProfile`)](#solver-profile-descartesladdergraphsolverprofile)

    </details>
  - [Simple planner](#simple-planner)
  - [What a request can set](#what-a-request-can-set)

  </details>

---

## Overview

### The request at a glance

```mermaid
sequenceDiagram
    participant C as Client (revised_planning_client.py)
    participant S as Planning server
    C->>C: read /joint_states, build the start waypoint
    C->>S: GetMotionPlan goal (program, task_name, optional profiles)
    S->>S: take a copy of the environment from the cache
    S->>S: run the pipeline (format, seed, plan, collision check, timing)
    S-->>C: trajectory and initial_state
    C->>C: convert and publish the trajectory
```

An **action** is a ROS 2 request that runs for a while and reports progress; this one is
`tesseract_get_structured_motion_plan` (type `GetMotionPlan`).

### Terms used throughout

| Term | Meaning |
|---|---|
| **Waypoint** | One target of a motion: either joint values (*joint waypoint*) or a tool pose (*Cartesian waypoint*). Tesseract's exact variants are in [Program: what to do](#program-what-to-do). A trajectory is a list of waypoints. |
| **State** | Tesseract uses the word in three senses, so this guide avoids it as a general term. A *joint state* is a snapshot of every joint's current value. A *`StateWaypoint`* is a kind of waypoint: a complete, exact set of joint values. OMPL's *state* is one point in its search space. For the entries of a program, seed or trajectory the guide says **waypoint**. |
| **Collision margin** | The clearance, in metres, that must remain between two objects. Objects closer than the margin count as colliding. |
| **Planner**, **pipeline** | A planner is one algorithm (OMPL, TrajOpt, ...). A pipeline is a chain of steps that includes planners; see [Pipeline: which steps run](#pipeline-which-steps-run). |

### How to read this guide

- **The client** is `revised_planning_client.py` (package `revised_planning_client_py`, parameters in
  its `config/revised_planning_client.yaml`). It changes often, so the guide names its ROS
  parameters and functions, never line numbers. See [What the revised client sends](#what-the-revised-client-sends).
- **Parameter tables** share one layout. *Type* is bool, int, float, string, enum or list. *Unit*
  is SI (metres `m`, radians `rad`, seconds `s`); `-` means dimensionless. *Min / max* is the accepted
  range: a plain range is **enforced** (the server or Tesseract rejects values outside it); a range
  starting with `~` is **not enforced** by any code I found, so it is the range the algorithm is
  defined for and an out-of-range value is passed on silently. `inf` means no upper limit. *Default*
  is the Tesseract 0.35.0 C++ default, which is what the server uses. Tables that only map a name to a
  concept link to the full parameter table instead.
- **Sources and confidence.** Facts come from the Tesseract 0.35.0 source (`tesseract`,
  [`tesseract_planning`](https://github.com/tesseract-robotics/tesseract_planning),
  [`trajopt`](https://github.com/tesseract-robotics/trajopt)), this repo's revised server and client
  and the OMPL documentation. Nothing was run against the planning server, so the two measured
  observations in the text (the start-of-trajectory jerk and the slow-down timings) are
  *(unverified)*. Where behaviour is inferred from code the text says so, and *(unverified)* marks
  anything I could not confirm.

---

## Environment

The **environment** (`tesseract::environment::Environment`) is Tesseract's model of the robot and
the world it works in. Programs say *what* to do, profiles say *how*, and the environment is the
*where*: the single object every planner, collision check and kinematics call reads from.

### What the environment contains

Kinematics and collision are both **part of the environment**: it exposes them as
`getKinematicGroup()`, `getDiscreteContactManager()`, `getAllowedCollisionMatrix()` and so on, so a
planner never loads a solver or a collision checker itself. Each part comes from a file at bringup
and can be changed by a command while the server runs.

| Part | What it is | Comes from | Changed at runtime by (command) |
|---|---|---|---|
| **Scene graph** | The tree of links joined by joints, with each link's visual and collision shapes | URDF | `ADD_LINK`, `MOVE_LINK`, `REMOVE_LINK`, `ADD_SCENE_GRAPH` |
| **Joint state** | The current value of every joint, and so the pose of every link | The server parameters `initial_joint_names` and `initial_joint_positions`, applied once at bringup (the launch file fills them from `config/initial_positions.yaml`); a joint not listed keeps the value Tesseract assigns on load (I believe zero, *unverified*); see [`initial_state`](#initial_state-in-the-response) | `UPDATE_JOINT_STATE` |
| **Joint limits** | Position, velocity and acceleration limit of each joint; used by planners and by time parameterization | URDF `<limit>` | `CHANGE_JOINT_POSITION_LIMITS` (also `_VELOCITY_` and `_ACCELERATION_` variants) |
| **Planning groups** | Named chains of links to plan for, such as `ur_arm` (`base_link` to `tool0`) | SRDF `<group>` | `ADD_KINEMATICS_INFORMATION` |
| **Kinematics** | The FK and IK solvers of each group, loaded as plugins. `manipulator_ik_solver` in the request picks one; empty picks the group default (`URInvKin` for `ur_arm`; the alternative is `KDLInvKinChainLMA`) | SRDF `<kinematics_plugin_config>`, which points to a copy of `config/tesseract_kinematics_plugins.yaml` | `ADD_KINEMATICS_INFORMATION` |
| **Collision checkers** | "Contact managers", loaded as plugins. *Discrete* ones test poses (Bullet BVH is the default; Bullet simple and FCL are also loaded); *continuous* ones test the volume swept between two poses (Bullet cast) | SRDF `<contact_managers_plugin_config>`, which points to `contact_manager_plugins.yaml` | `ADD_CONTACT_MANAGERS_PLUGIN_INFO`, `SET_ACTIVE_*_CONTACT_MANAGER` |
| **Allowed collisions** | The allowed collision matrix (ACM): link pairs the checker ignores, such as neighbouring links of the arm | SRDF `<disable_collisions>` | `MODIFY_ALLOWED_COLLISIONS`, `REMOVE_ALLOWED_COLLISION_LINK`, `CHANGE_LINK_COLLISION_ENABLED` |
| **Collision margins** | The default and per-pair clearance | SRDF `<collision_margins>`; this cell has none, so the margin is 0 | `CHANGE_COLLISION_MARGINS` |

The `contact_manager_config` field in profiles adjusts margins and allowed collisions for one check
*without* changing the environment; see [Collision settings](#collision-settings).

### Loaded at bringup, changed by commands

- **Bringup.** The server builds the environment once, when it starts. The launch file
  (`revised_planning_server/launch/planning_server.launch.py`) expands the xacro into the URDF string
  `robot_description` (adding `tesseract:make_convex="true"`, which turns mesh collision shapes into
  convex hulls) and builds the SRDF string `robot_description_semantic` with the two plugin-config
  entries inserted. The server node's environment monitor parses both. Changing the URDF, SRDF or
  kinematics YAML therefore means restarting the server.
- **Changes at runtime.** After bringup the world can change: add, move or remove a link (a box
  standing in for an obstacle), change allowed collisions or margins. Each change is an
  `EnvironmentCommand` (the names in the table above) sent in a `tesseract_msgs/srv/ModifyEnvironment`
  request to the monitor's service `/<monitor_namespace>/modify_tesseract`, here
  `/revised_planning_server/modify_tesseract`. The request's `id` must equal the environment's name
  (the service `get_tesseract_information` in the same namespace returns it) and, unless `append` is
  true, its `revision` must equal the current one; otherwise the response is `success: false`. Every
  accepted change raises the environment's **revision** number, except `UPDATE_JOINT_STATE`, which is
  not a tracked command.
- **Not per request.** A `GetMotionPlan` goal also has a `commands` field. The revised server applies
  those commands to the **live** environment (`monitor_->environment().applyCommands`), not to the
  request's clone, so they behave exactly like a `modify_tesseract` call: the change stays for every
  later request until it is removed. The field `environment_state` is different: the server rejects any
  request that sets it ("not supported by the minimum structured request implementation").
- **Client side.** The planning client (`revised_planning_client`) does not send `commands`. A second
  node, `modify_scene_client`, adds or removes one box, sphere or cylinder through `modify_tesseract` (it reads
  the environment's `id` from `get_tesseract_information` and sets `append`, so no revision is needed).
  Run it before the planning client when a plan needs the object, for example
  `ros2 launch revised_planning_client_py modify_scene_client.launch.py`; its parameters
  (`modify_scene` = `add` or `remove`, `collision_object_*`) are in `config/modify_scene_client.yaml`.

### The client does not send the environment: the cache

A `GetMotionPlan` goal carries a program, a pipeline name and optional profiles, never the
environment. The server holds the live environment and must hand each request its own copy: planners
must not modify the live one, and building a copy re-creates the scene graph, kinematics and collision
checkers. So the server keeps a **cache**, a pool of ready-made clones:

1. A request takes one clone (`getCachedEnvironment()`), sets it to the live environment's current
   joint state and plans on it. The clone is used once and then discarded.
2. A timer calls `refreshCache()` every `cache_refresh_rate` seconds. If the live environment's
   revision changed, the whole pool is rebuilt; if two or fewer clones are left, it is topped up to
   `cache_size`.
3. A request also refreshes before it takes a clone, so a plan never runs on geometry older than the
   live revision.

`cache_size` is therefore how many requests can start back to back without waiting for a clone, and
the memory cost of the pool (each clone is a full environment). **Both are ROS parameters of the
server node and are set at bringup** in the server's launch file.

| Server parameter | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `robot_description` | string (URDF XML) | - | non-empty | none, required | The URDF; the server exits without it. |
| `robot_description_semantic` | string (SRDF XML) | - | non-empty | none, required | The SRDF, including the plugin-config entries. |
| `monitor_namespace` | string | - | non-empty | none, required | Prefix of the monitor's services and topics. The client passes the same value to the trajectory conversion service. |
| `monitored_namespace` | string | - | any | empty (off) | Mirror the environment of another monitor. |
| `publish_environment` | bool | - | true, false | false | Publish the environment so RViz and Workbench can show it. |
| `initial_joint_names` | list of string | - | joint names of the environment | empty | Joints whose value is set once at startup, together with `initial_joint_positions`. |
| `initial_joint_positions` | list of float | rad (m for a prismatic joint) | one value per name; the code does not check the length, and a shorter list is read past its end | empty | The values for `initial_joint_names`. The shipped launch file passes the entries of `config/initial_positions.yaml`. |
| `cache_size` | int | environments | ~1 ... inf | 5 | Size of the clone pool. Below 1 the pool would be empty when a request pops from it. |
| `cache_refresh_rate` | float | s (a period, despite the name) | ~> 0 ... inf | 0.1 | Interval of the refresh timer. The source has a TODO noting the name is misleading. |
| `task_composer_config` | string (file path) | - | an existing YAML file | empty | The pipeline definitions (`task_composer_plugins.yaml`). Empty loads none, and every request fails with "task is not supported". |

### Where the environment shows up in a request

- **Pipeline input.** The pipeline's data storage holds three entries: `planning_input` (the
  program), `environment` and `profiles`. Steps such as
  [`FormatInputTask`](#processinputtask-and-formatinputtask) and every planner receive the
  environment from there.
- **Planning starts from the program, not from the environment's state.** The start of the plan is
  the first waypoint of the program (the client builds it from `/joint_states`). The environment's own
  joint state matters for the joints the planner does not move, such as a gripper, and for
  `initial_state`.
- **Many "it should work" failures are environment failures.** A start waypoint in collision, a TCP
  frame that does not exist, or a planning group without an IK solver are properties of the
  environment, not of your program or profile.

#### `initial_state` in the response

`response.initial_state` is a list of (joint name, value) pairs: the position of **every joint in the
planning copy of the environment**, captured when the request was accepted (radians for revolute
joints, metres for prismatic). It is not the plan's start waypoint and it is not part of the
trajectory. The trajectory contains only the joints of the planned group, but Workbench replays the
whole scene, so the client forwards `initial_state` to the trajectory conversion service, which stores
it in the Tesseract `Trajectory` message and fails with "initial_state must contain every trajectory
joint" if a planned joint is missing.

*Does it follow the real robot?* Not in this bringup, as far as I can tell. The copy takes the live
environment's joint state, and I found no code in the revised server that subscribes that
environment to `/joint_states` (the server never starts a joint-state monitor; only the client reads
`/joint_states`, to build the start waypoint). So the values are the ones the server was started with (`initial_joint_names` and
`initial_joint_positions`; `config/initial_positions.yaml` in the shipped launch file) plus any
`UPDATE_JOINT_STATE` command, which is correct for the arm's plan (the start comes from the program) but
means the gripper in a replay may not be where the real one is. I did not run the server to confirm
*(unverified)*.

---

## Program, profile and pipeline

Three terms that are easy to confuse. In one line each:

| Term | Answers the question | Lives in | How it is set today |
|---|---|---|---|
| **Program** | *What* should the robot do? | The action goal (`goal.request.program`) | Built by the client in `_try_send_goal()` from its parameters, or by the `build_program()` of a program file (next section) |
| **Profile** | *How* should a planner do it? (tuning) | The server's profile dictionary; optional per-request overrides in `goal.request.profiles` | Server defaults, registered in `loadDefaultPlannerProfiles()`, plus whatever the client sends from its `profiles_file` (empty: nothing is sent, so every default applies) |
| **Pipeline** | *Which steps* run to get from program to trajectory? | The server (`task_composer_plugins.yaml`) | Chosen by name with the client parameter `task_name` |

### What the revised client sends

`_try_send_goal()` waits for the action server and a complete `/joint_states` message, then builds
one `GetMotionPlan` goal. These client parameters shape the request (the others name the action, set
timeouts or choose how the result is published; see the client's `config/README.md`):

| Client parameter | Type | Unit | Min / max | Default | Goes into |
|---|---|---|---|---|---|
| `task_name` | string | - | a pipeline the server has loaded | `TrajOptPipeline` | `request.task_name`: the pipeline |
| `executor_name` | string | - | an executor the server has; empty selects the server's first | `TaskflowExecutor` | `request.executor_name`: what runs the pipeline's task graph |
| `manipulator` | string | - | an SRDF group name | `ur_arm` | `ManipulatorInfo.manipulator`: the group to plan for |
| `working_frame` | string | - | a link name | `base_link` | `ManipulatorInfo.working_frame`: the frame the target is expressed in |
| `tcp_frame` | string | - | a link name | `tool0` | `ManipulatorInfo.tcp_frame`: the frame that must reach the target |
| `manipulator_ik_solver` | string | - | an IK plugin of the group; empty = group default | empty (the shipped YAML sets `URInvKin`) | `ManipulatorInfo.manipulator_ik_solver` |
| `joint_names` | list of string | - | exactly the group's joints, all present in `/joint_states` | the six UR joints | Joint names of the start waypoint; the values are the latest `/joint_states` |
| `target_position` | list of 3 floats `[x, y, z]` | m | within the arm's reach (not checked by the client) | `[0.40, -0.20, 0.45]` | Position of the Cartesian target |
| `target_orientation` | list of 4 floats `[x, y, z, w]` | - | not all zero; the client normalises it to unit length | `[0, 1, 0, 0]` | Orientation of the Cartesian target |
| `linear` | bool | - | true, false | false | Move type of the target: `LINEAR` (straight tool path) or `FREESPACE` |
| `profiles_file` | string | - | a readable planner profiles YAML, or empty | empty in the node; the launch file sets the installed `config/planner_profiles.yaml`, or `profiles/<name>.yaml` when launched with `program:=<name>` and that file exists | `request.profiles`: the planner profiles sent with the request (see [What a request can set](#what-a-request-can-set)). Empty sends none |
| `program_file` | string | - | a Python file defining `build_program()`, or empty | empty (the launch argument `program:=<name>` sets it to the installed `programs/<name>.py`) | `request.program`: replaces the built-in program (a start waypoint and one target) with the program the file builds |
| `explain` | bool | - | true, false | true | `request.dotgraph`: asks the server for the executed task graph, from which the client logs the task times and the task that failed |

Everything else in the goal is fixed: `debug` and `save_io` are false (the server rejects them
anyway). In the built-in program every instruction carries the profile name `DEFAULT`, except a linear
target, which carries `LINEAR`; a program file chooses its own names. `profiles` is empty unless
`profiles_file` is set, so by default the server's profiles run unchanged; with a file, only the entries
whose names the program uses can affect the plan (for the built-in program that is `DEFAULT`, since
it never names another).

### Program: what to do

A **program** is the ordered list of motions you want, in Tesseract's command language. It is a
`CompositeInstruction` (a list of instructions that can nest) holding `MoveInstruction`s. The revised
client's built-in program is two moves: from the arm's current joint values to one Cartesian target.
A program file (`program_file`) can list any flat sequence of moves instead.

Each `MoveInstruction` has:

- **A waypoint**, the target of that move. It comes in three kinds:
  - `StateWaypoint`: an exact, complete set of joint values (joint names plus positions). Planners
    always hold it fixed. The client adds one as the first instruction, built from `/joint_states` ([The start waypoint](#the-start-waypoint)).
  - `JointWaypoint`: a joint-space target that may be *constrained* (reach these values, within a
    tolerance) or *unconstrained* (a filler the planner may move; `MinLengthTask` inserts these).
  - `CartesianWaypoint`: a tool pose (position plus quaternion) in `working_frame`. The planner needs
    inverse kinematics to reach it, which is why the request names an IK solver. The built-in
    program's second instruction is one.
- **A move type.** `FREESPACE` means any collision-free path is fine. `LINEAR` means the tool must
  move in a straight line.
- **A profile name**, the string in `MoveInstruction.profile`. This is the link to the next section.
- **ManipulatorInfo.** Which planning group to plan for (`ur_arm`), the working frame (`base_link`)
  and the tool frame (`tool0`).

A program says nothing about *how* to plan. It is the same program whether OMPL or TrajOpt solves it.

#### The start waypoint

A move means "plan from the previous waypoint to this one", so the first move needs something to
start from, and it must be a joint-space waypoint: a `CartesianWaypoint` does not say which of the
arm's joint configurations to start in. The revised client therefore puts a `StateWaypoint` built from
`/joint_states` in front of every program, so a program file lists only its targets. (Without it the
program fails late: the pipeline plans, then `IterativeSplineParameterizationTask` throws
`tried to cast CartesianWaypointPoly to StateWaypointPoly` because the first waypoint is still a pose.)

**The planner does not check that this waypoint is where the arm is.** The trajectory begins at
whatever the first waypoint says. If it differs from the real joints, the plan is still reported as
succeeded, but the first trajectory point is not the arm's position: the arm has to jump to it, which
shows as a jerk at the start of the trajectory (seen on the Workbench with joint 1 offset by 0.3 rad
*(unverified: an observation I could not reproduce from the source)*),
and collisions are checked from the wrong configuration. A program that begins with its own
`StateWaypoint` or `JointWaypoint` is sent as written, so this only happens if you do that on purpose.

### Profile: how to plan

A **profile** is a bundle of tuning settings for one planner or step: for example the OMPL planner
type and planning time, the TrajOpt collision margin and smoothness weights, or the tolerance on a
Cartesian target.

Profiles are stored by `(namespace, name)` in the server's **profile dictionary**:

- The **namespace** is the planner task that reads it, such as `OMPLMotionPlannerTask` or
  `TrajOptMotionPlannerTask`.
- The **name** is a label, such as `DEFAULT` or `RRTSTAR_FAST`.

The link between program and profile is a plain string match. If a `MoveInstruction` has
`profile = 'X'`, each planner step looks for `X` in its own namespace. If it finds nothing it silently
uses the planner's built-in default profile (not the registered `DEFAULT` entry; see
[How a task finds its profile](#how-a-task-finds-its-profile)). A typo or a mismatched namespace gives
no error. It just uses defaults, and "my change had no effect" is the symptom. (For a program file,
the revised client does catch the typo case: when it has a profiles file it raises if the program uses
a name, other than `DEFAULT`, that no entry in the file defines. It checks the name only, not the
namespace.)

The server registers a `DEFAULT` profile for every namespace. A request can carry **overrides** in
`goal.request.profiles`; the server merges them with its dictionary for that one request only, and an
override replaces the registered entry of the same namespace, profile type and name as a whole. **Every
step of every pipeline can be overridden** (see [What a request can set](#what-a-request-can-set)). The
revised client sends the profiles in its `profiles_file`; when that is empty, **every profile setting in
this guide is the Tesseract default**, which is also what the server registers. The same holds for any
field a sent profile leaves out
([What an omitted field means](#what-an-omitted-field-means-in-a-profile-override)).

TrajOpt has two profile kinds that matter here:

- **Move profile.** Applies per instruction, for example how strongly to pull toward a Cartesian
  pose, or the tolerance allowed on it.
- **Composite profile.** Applies to the whole program, for example collision margin and smoothness
  weights.

### Pipeline: which steps run

A **pipeline** is a pre-defined chain of steps (a task graph) that turns a program into a finished
trajectory. You do not build it in the client. You pick one by name with `task_name`, and the server
runs it. Pipelines are defined in `task_composer_plugins.yaml`.

A single planner (OMPL, TrajOpt) only finds a path. A pipeline also prepares the input and checks and
finishes the output. `TrajOptPipeline`, for example, runs:

1. Process and format the input program (see [`ProcessInputTask` and `FormatInputTask`](#processinputtask-and-formatinputtask)).
2. **Min-length task**, which builds a joint-space interpolated *seed* path.
3. **TrajOpt**, which optimizes the seed.
4. **Contact check**, which verifies the result is collision-free.
5. **Time parameterization**, which adds velocities, accelerations and timestamps so the arm can
   execute the path.

Other pipelines (`OMPLPipeline`, `FreespacePipeline`, `DescartesFPipeline`, ...) chain different steps; they are listed in
[Why a pipeline is a chain](#the-shipped-pipelines).

Each step in a pipeline reads profiles from **its own namespace**. This is how the three concepts
connect: the pipeline decides which namespaces are consulted, and the program's profile names are
looked up in each of them. If you changed only `task_name` to `OMPLPipeline`, the same program would
be planned by OMPL, and the TrajOpt profiles would be ignored, because OMPL never reads that
namespace.

---

## Pipeline graph: TrajOptPipeline

A pipeline is a directed graph defined in `task_composer_plugins.yaml`. This is the graph for
`TrajOptPipeline`.

```mermaid
flowchart TD
    IN([planning_input<br/>program + environment + profiles]) --> P

    subgraph TrajOptPipeline
        P["ProcessInputTask<br/>check the program"] --> F["FormatInputTask<br/>align joint order"]
        F --> M

        subgraph M["MotionPlanningTask = TrajOptTask"]
            direction TB
            ML[MinLengthTask<br/>interpolated seed] -- ok --> TO[TrajOptMotionPlannerTask<br/>optimize]
            TO -- ok --> DC[DiscreteContactCheckTask<br/>collision check]
            DC -- ok --> ISP[IterativeSplineParameterizationTask<br/>time parameterization]
            ISP -- ok --> DONE([DoneTask])
            ML -. fail .-> ERR([ErrorTask])
            TO -. fail .-> ERR
            DC -. fail .-> ERR
            ISP -. fail .-> ERR
        end
    end

    DONE --> OUT([output_data<br/>trajectory])
```

### Reading the graph

- **It is nested.** `TrajOptPipeline` is a small outer graph (`ProcessInputTask`,
  `FormatInputTask`) whose last node, `MotionPlanningTask`, is itself another graph, `TrajOptTask`.
  The YAML says this with `task: TrajOptTask`. In this YAML only `TrajOptPipeline` uses
  `TrajOptTask`; the other pipelines nest their own task graphs.
- **Solid arrows are the happy path; dashed arrows are failures.** Each inner step is a
  *conditional* task: it returns success or failure. In the YAML, an edge lists its destinations in
  order, `[ErrorTask, NextTask]`, where the first is the failure branch and the second is the success
  branch. So every step has a route to `ErrorTask`, the time parameterization included.
- **Arrows are control flow, not data flow.** Tasks exchange data through named entries in one shared
  data storage (`planning_input`, `environment`, `profiles`, `input_data`, `output_data`); each task's
  YAML lists which entries it reads and writes. The arrows only say which task runs next.
- **The terminals are `DoneTask` and `ErrorTask`.** If the graph ends in `ErrorTask`, the server
  reports the plan as unsuccessful, and the client logs the `status_string`. The outer
  `MotionPlanningTask` has `abort_terminal: 0`, an index into the inner graph's `terminals`, so
  reaching its first terminal (`ErrorTask`) aborts the pipeline.

### What each step does, and its profile namespace

A step looks up profiles in the namespace **equal to its own node name** (unless its YAML entry
sets a `namespace`). This matches the namespace
constants in the revised server's `loadDefaultPlannerProfiles()`.

| Step | Does | Profile namespace it reads | Parameters |
|---|---|---|---|
| `ProcessInputTask`, `FormatInputTask` | Check the program type and align its joint order with the planning group. See [ProcessInputTask and FormatInputTask](#processinputtask-and-formatinputtask) | none | none |
| `MinLengthTask` | Interpolates the program in joint space so TrajOpt has enough waypoints to optimize. This is the **seed**. See [MinLengthTask](#minlengthtask) | `MinLengthTask` | [MinLengthTask](#minlengthtask) |
| `TrajOptMotionPlannerTask` | Runs TrajOpt starting from the seed | `TrajOptMotionPlannerTask` | [Move](#move-profile-trajopt_default_move), [composite](#composite-profile-trajopt_default_composite) and [solver](#solver-profile-trajoptosqpsolverprofile) profiles; other planners' profiles are in [All Pipelines](tesseract-guide-pipelines.md) |
| `DiscreteContactCheckTask` | Re-checks the result for collisions, independently of TrajOpt. See [DiscreteContactCheckTask](#discretecontactchecktask) | `DiscreteContactCheckTask` | [DiscreteContactCheckTask](#discretecontactchecktask) |
| `IterativeSplineParameterizationTask` | Adds velocities, accelerations and timestamps. See [IterativeSplineParameterizationTask](#iterativesplineparameterizationtask) | `IterativeSplineParameterizationTask` | [IterativeSplineParameterizationTask](#iterativesplineparameterizationtask) |

Profile fields come from the C++ headers in `tesseract_planning`. Two practical points:

- **The speed knob is `max_velocity_scaling_factor`** (and the acceleration one) in the
  `IterativeSplineParameterizationTask` namespace. They default to 1.0, meaning the joint limits from
  the URDF. Setting 0.2 gives a trajectory at 20% of the limits, but with the revised client you must
  set it in **both** ISP profiles (see [IterativeSplineParameterizationTask](#iterativesplineparameterizationtask)).
- **A request can override the profile of every step** in the table below: OMPL, TrajOpt (move,
  composite and solver), TrajOpt IFOPT, Descartes, Simple, `MinLengthTask`, `DiscreteContactCheckTask`
  and `IterativeSplineParameterizationTask`. Each has a message in `tesseract_planning_profile_msgs` and a
  conversion in `tesseract_planning_conversions`. The revised client sends them from its `profiles_file`
  (see [What a request can set](#what-a-request-can-set)).

This is why overriding only `TrajOptMotionPlannerTask` profiles does not change the final collision
check or the timing: those steps read their own namespaces. If a TrajOpt plan passes the optimizer but
fails at `DiscreteContactCheckTask`, the optimizer's margin was looser than the checker's. Tune both.

### The real executed graph

The request's `dotgraph` field (`goal.request.dotgraph = true`; the revised client sets it from its `explain`
parameter, which is true by default) makes the server return a Graphviz dot description of the graph
that actually ran, with per-node results. Useful when a plan fails and you want to see which node
aborted. The revised client reads it to log how long each task took and which task failed.

---

## Pipelines: what they are for

### The shipped pipelines

Each planner covers a weakness of the one before it (a seed ignores obstacles, OMPL is jagged, TrajOpt
cannot change the route, Descartes plans nothing between poses), so the pipelines chain them. Every
step can fail into `ErrorTask`, and one failure fails the request, so a pipeline returns a verified,
timed trajectory or nothing.

| Pipeline | Steps (after input formatting) |
|---|---|
| `OMPLPipeline` | MinLength → OMPL → contact check → timing |
| `TrajOptPipeline` | MinLength → TrajOpt → contact check → timing |
| `FreespacePipeline` | MinLength → OMPL → TrajOpt → contact check → timing (the general-purpose choice) |
| `CartesianPipeline` | MinLength → Descartes → TrajOpt → contact check → timing |
| `DescartesFPipeline`, `DescartesDPipeline` | MinLength → Descartes → contact check → timing (`F` float, `D` double; `…NPC…` skips the contact check) |

The `*Ifopt*` variants swap TrajOpt for TrajOpt IFOPT.

### Raster pipelines

A **raster** is a tool pass that must follow a prescribed path: a painting stroke, a weld seam, a scan
line. Between passes the arm only has to get from one place to the next. These are different
problems, so the Raster pipelines plan them with different recipes (Tesseract's names for the recipes
are `CartesianTask` and `FreespaceTask`):

- **Pass: `CartesianTask`.** MinLength → Descartes → TrajOpt → contact check → timing. Descartes keeps
  the tool pose exact and chooses the IK branch, so the path cannot flip its wrist mid-pass.
- **Start, end and (in the `Ft` pipelines) transitions: `FreespaceTask`.** MinLength → OMPL → TrajOpt → contact check →
  timing. No pose is prescribed, so the planner is free to search for a route.

The program must have the shape `[from_start] [raster 1] [transition 1] [raster 2] … [raster N]
[to_end]`. `RasterMotionTask` splits it and builds a sub-graph:

```text
1. every raster is planned on its own, from its own start waypoint   (no edges between them)
2. transition i is planned after raster i and raster i+1 are done:
     its start := last waypoint of raster i, its end := first waypoint of raster i+1
   from_start is planned after raster 1 (its end := raster 1's first waypoint);
   to_end is planned after raster N (its start := raster N's last waypoint)
3. the pieces are stitched in order into one trajectory
```

The variant names are three independent switches:

| In the name | Meaning |
|---|---|
| `Ft` or `Ct` | **F**reespace or **C**artesian **t**ransition: how the transitions between passes are planned. `Ft` (OMPL, then TrajOpt) when passes are separated by obstacles or large moves. `Ct` (Descartes, then TrajOpt) when the moves between passes are short and in clear space, so the whole job stays Cartesian |
| `Only` | The program has no `from_start` and `to_end` pieces; it starts and ends with a raster |
| `Global` | `Descartes` runs once over the whole program before it is split. The IK choice then comes from one search across all passes, not one search per pass (my reading of the YAML; I did not run it) |

All start with `SimpleMotionPlannerTask`, which fills the program with interpolated waypoints (see
[Simple planner](#simple-planner)), then run `RasterMotionTask`. That gives eight pipelines:
`RasterFtPipeline`, `RasterCtPipeline`, `RasterFtOnlyPipeline`, `RasterCtOnlyPipeline` and their four
`Global` versions. The revised client's programs are a flat list of moves (a program file cannot nest
composites), so it cannot build the nested program a raster pipeline needs.

### All pipeline diagrams

Every pipeline drawn as a diagram, with the profile namespaces and fields of its planner tasks, is in
[tesseract-guide-pipelines.md](tesseract-guide-pipelines.md). It is generated by
`scripts/pipeline_graph.py <task_composer_plugins.yaml> --compact --all`, where
`task_composer_plugins.yaml` is the plugin file that defines every task and pipeline; re-run the script
if that file changes.

---

## Pipeline steps and their profiles

A pipeline is a chain of tasks, and every task reads its own profile. This section maps each profile
to the task that reads it, and explains the steps that are not planners: `ProcessInputTask`,
`FormatInputTask`, `MinLengthTask`, `DiscreteContactCheckTask` and
`IterativeSplineParameterizationTask`. The planners themselves are in
[Planning algorithms](#planning-algorithms). Facts are read from the `tesseract_planning` 0.35.0
source and this repo's server.

### Which config belongs to which task

A profile is addressed by four levels in a `ProfileDictionary` entry, and the first level decides
which task reads it. Written as YAML for readability (the `ProfileDictionary` message has the same
nesting):

```yaml
profiles:
  OMPLMotionPlannerTask:        # 1. namespace: the task that reads this profile
    MY_PROFILE:                 # 2. name: matched against the profile string on the program / moves
      ompl_real_vector_move:    # 3. profile type
        solver_config: {}       # 4. fields: all of these are read by OMPLMotionPlannerTask only
        contact_manager_config: {}
        collision_check_config: {}
```

`contact_manager_config` and `collision_check_config` are **not** pipeline-wide settings. They are two
struct types that several profiles embed, and each copy takes effect only in the task that reads the
profile it sits in. In the YAML above they belong to the OMPL planner task and are used while it
samples. The final collision check of the finished trajectory has its own copy, in a different profile
in a different namespace (`DiscreteContactCheckTask`), which a request overrides with `contact_check`.
`solver_config` exists only in the OMPL profile.

Every step that appears in any pipeline, with the profile it reads:

| Step | Used in | Namespace | Profile class | Holds | Name taken from | Request override (`ProfilePoly` field) |
|---|---|---|---|---|---|---|
| `ProcessInputTask`, `FormatInputTask` | every pipeline | none | none | none | none | none: no profile |
| `MinLengthTask` | every pipeline except the top level of the Raster ones (their nested tasks use it) | `MinLengthTask` | `MinLengthProfile` | the seed size | program | `min_length` |
| `SimpleMotionPlannerTask` | first step of the Raster pipelines | `SimpleMotionPlannerTask` | one of seven `SimplePlanner…MoveProfile` classes | step counts or segment lengths | each move | `simple_fixed_size`, `simple_fixed_size_assign`, `simple_fixed_size_assign_no_ik`, `simple_lvs`, `simple_lvs_assign`, `simple_lvs_assign_no_ik`, `simple_lvs_no_ik` (the field picks the class) |
| `OMPLMotionPlannerTask` | `OMPLPipeline`, `FreespacePipeline`, Raster transitions | `OMPLMotionPlannerTask` | `OMPLRealVectorMoveProfile` | OMPL solver, plus the two shared structs | each move | `ompl_real_vector_move` |
| `TrajOptMotionPlannerTask` | `TrajOptPipeline`, `FreespacePipeline`, `CartesianPipeline`, Raster | `TrajOptMotionPlannerTask` | `TrajOptDefaultMoveProfile` | the four waypoint configs | each move | `trajopt_default_move` |
| | | | `TrajOptDefaultCompositeProfile` | two collision terms (each embeds the two shared structs), smoothing, singularity | program | `trajopt_default_composite` |
| | | | `TrajOptOSQPSolverProfile` | optimizer and QP solver settings | program | `trajopt_osqp_solver` |
| `TrajOptIfoptMotionPlannerTask` | the `*Ifopt*` pipelines | `TrajOptIfoptMotionPlannerTask` | `TrajOptIfoptDefaultMoveProfile` | the four waypoint configs | each move | `trajopt_ifopt_default_move` |
| | | | `TrajOptIfoptDefaultCompositeProfile` | two collision terms, smoothing | program | `trajopt_ifopt_default_composite` |
| | | | `TrajOptIfoptOSQPSolverProfile` | optimizer and QP solver settings | program | `trajopt_ifopt_osqp_solver` |
| `DescartesMotionPlannerTask` (`float` and `double` variants) | `Descartes*` pipelines, `CartesianPipeline`, Raster passes and `Raster*Global` | `DescartesMotionPlannerTask` | `DescartesDefaultMoveProfile` | pose sampling, IK, vertex and edge collision checks | each move | `descartes_default_move_float`, `descartes_default_move_double` |
| | | | `DescartesLadderGraphSolverProfile` | thread count | program | `descartes_ladder_graph_solver_float`, `…_double` |
| `DiscreteContactCheckTask` | every pipeline except the `*NPC*` ones | `DiscreteContactCheckTask` | `ContactCheckProfile` | the two shared structs | program | `contact_check` |
| `IterativeSplineParameterizationTask` | every pipeline | `IterativeSplineParameterizationTask` | `IterativeSplineParameterizationCompositeProfile` | limits, scaling factors | program | `iterative_spline_composite` |
| | | | `IterativeSplineParameterizationMoveProfile` | the two scaling factors | each move | `iterative_spline_move` |
| `RasterMotionTask`, `RasterOnlyMotionTask` | Raster pipelines | none of its own | none | It splits the program and runs nested `CartesianTask` and `FreespaceTask` graphs, whose steps read their own profiles | none | none: no profile |

`DoneTask` and `ErrorTask` are terminal nodes and read no profile.

Where the two shared structs appear:

| Task | Where the structs sit | What they control |
|---|---|---|
| `OMPLMotionPlannerTask` | directly in `OMPLRealVectorMoveProfile` | The validity checks OMPL makes while sampling and extending. |
| `TrajOptMotionPlannerTask` | inside `collision_cost_config` and `collision_constraint_config` of the composite profile | The two collision terms of the optimization problem. |
| `DescartesMotionPlannerTask` | `vertex_*` and `edge_*` pairs in the move profile | The check of each IK candidate and, optionally, of each edge. |
| `DiscreteContactCheckTask` | directly in `ContactCheckProfile` | The check of the finished trajectory. |

With a profile name `X`, every step looks for `<its own namespace> / X`; a step
that finds nothing uses its built-in default. Only entries you defined under the matching namespace change
anything.

### How a task finds its profile

- **The match is exact on `(namespace, name)`.** The name comes from the program (for composite and
  solver profiles, `MinLengthTask`, `DiscreteContactCheckTask` and the ISP composite profile) or from
  each move (for move profiles).
- **A missing name does not fall back to the registered `DEFAULT` entry.** `ProfileDictionary` does an
  exact lookup, and when it finds nothing the task uses a default-constructed profile written into the
  task code (`MinLengthProfile()`, `ContactCheckProfile()`, and so on). The server registers
  default-constructed copies under `DEFAULT`, so the two are the same unless `DEFAULT` was customised.
  A move or program that carries no explicit profile has the literal name `DEFAULT`, which does match
  the registered entry. The revised client's built-in program names its moves `DEFAULT` (and `LINEAR`
  for a linear target, which no profile uses), so a customised `DEFAULT` entry applies to its moves.
- **One exception:** the ISP *move* profile has no built-in default; see
  [IterativeSplineParameterizationTask](#iterativesplineparameterizationtask).

### ProcessInputTask and FormatInputTask

The first two nodes of every pipeline prepare the request; neither plans anything and neither has a
profile.

- **`ProcessInputTask`** (`ProcessPlanningInputTask`) takes the `planning_input` entry of the pipeline's
  data storage, checks that it is a program (a `CompositeInstruction`) and passes it on as the
  pipeline's working copy. If it is anything else the pipeline fails with "Input is not a Composite
  Instruction, aborting...".
- **`FormatInputTask`** (`FormatPlanningInputTask`) reads the program and the environment and runs
  `formatProgram()`. For every move whose waypoint is a state, joint or Cartesian waypoint (a Cartesian
  waypoint only if it carries a joint seed), it **reorders the waypoint's joint names and values to the
  joint order of the planning group** (`env.getGroupJointNames(manipulator)`), because planners and
  kinematics index joints by position in that order. This is why the client's `joint_names` may be in
  any order. If a waypoint's joint names differ from the group's in count or in name, the task
  throws ("Joint name sizes do not match!" for a different count, "Joint names do not match!" for a
  different name) and the request fails. A program that needed no reordering
  reports "Successful", one that was reordered "Successful (Formatting Required)".

### MinLengthTask

`MinLengthTask` makes sure the program has enough waypoints, and turns the program's waypoints into a
dense **seed**: a rough path that the next step refines. It does no planning. It runs first in
`TrajOptPipeline`, `OMPLPipeline`, `FreespacePipeline`, the Descartes and Cartesian pipelines and their
IFOPT variants. The Raster pipelines use `SimpleMotionPlannerTask` instead.

**What a segment is.** A segment is the span between two consecutive move instructions of the flattened
program (nested composites included). The first instruction, normally the start waypoint, only anchors
the first segment. Each later move ends one segment.

**What it does.**

1. Count the move instructions, `cnt`, start included. If `cnt >= min_length`, the program passes
   through unchanged.
2. Otherwise compute `subdivisions = ceil(min_length / (cnt - 1))`. Every segment gets the same number
   of steps, however long it is.
3. Run the Simple planner with a fixed-size profile (`SimplePlannerFixedSizeMoveProfile`,
   `freespace_steps = linear_steps = subdivisions`) over the program.

Each segment is cut into `subdivisions` equal steps, so one segment adds `subdivisions` new waypoints
and the result has `1 + (cnt - 1) * subdivisions` waypoints:

| Moves in the program (`cnt`) | `subdivisions` | Waypoints afterwards |
|---|---|---|
| 2 (start + one goal) | 10 | 11 |
| 3 | 5 | 11 |
| 5 | 3 | 13 |
| 9 | 2 | 17 |
| 10 or more | none | unchanged |

```
before (cnt = 2):   start ●─────────────────────────────● goal (Cartesian pose)

after  (11 waypoints): start ●──○──○──○──○──○──○──○──○──○──● goal (same pose, plus a joint seed)
                              └──────── 9 new waypoints ───┘
```

How the new waypoints get their values, per segment:

- **Goal is a Cartesian waypoint.** Inverse kinematics picks the IK solution closest to the previous
  waypoint in joint space (or the goal's own joint seed, if it already has one). The new waypoints are
  a straight line in **joint space** from the previous waypoint to that solution. If IK finds no
  solution, they repeat the previous waypoint. The goal keeps its Cartesian pose and gains the IK
  solution as a joint seed.
- **`FREESPACE` move.** The new waypoints are unconstrained joint waypoints. Planners treat them as
  free: OMPL skips them as goals, TrajOpt gives them no waypoint terms, and Descartes skips them and
  fills them in by interpolation afterwards.
- **`LINEAR` move.** The tool pose is also interpolated along a straight line, and the new waypoints
  become Cartesian waypoints that carry their joint values as a seed. TrajOpt and Descartes then hold
  the tool on that line at every step.
- **Goal is a joint or state waypoint.** The new waypoints are joint-space interpolation between the
  two.

**What it does not do.** No collision checking and no optimization. The seed can pass straight through
an obstacle; that is what the planner after it has to fix.

**Why `min_length` matters.**

| Planner | Effect of a larger `min_length` |
|---|---|
| TrajOpt, TrajOpt IFOPT | More variables (waypoints times joints) and a denser collision and smoothness problem. Slower, but gives the optimizer more room and makes between-waypoint collisions less likely. With the default `DISCRETE` collision check, only these waypoints are checked. |
| OMPL | Only sets the minimum number of waypoints in the output path, since OMPL interpolates up to the segment's waypoint count. |
| Descartes | The extra `FREESPACE` waypoints are skipped; for `LINEAR` moves each extra waypoint is another Cartesian waypoint in the graph. |

**Profile: `MinLengthProfile`** (namespace `MinLengthTask`, selected by the program's profile name).
A request overrides it with `min_length`.

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `min_length` | int | waypoints | ~1 ... inf (a value at or below the program's move count changes nothing) | 10 | Minimum number of waypoints the seed gets. |

To change it, send `min_length: {min_length: 20}` under `MinLengthTask` / `DEFAULT` in the client's
profiles file; a value of 0 or below is rejected when the request is validated. Without it the
Tesseract default of 10 applies. The step fails with *"MinLengthTask, failed to subdivid!"* if the Simple
planner cannot process the program.

### DiscreteContactCheckTask

`DiscreteContactCheckTask` is a **post-check**: it takes the finished trajectory and tests it for
collisions, independently of whatever planner made it. It does not change the trajectory. It is the
gate between planning and time parameterization, and is absent from the `*NPC*` ("no post check")
Descartes pipelines.

**What it does.**

1. Builds a discrete contact manager from the environment, with the manipulator's links as the moving
   objects, and applies the profile's `contact_manager_config` (margin, allowed pairs).
2. Runs `contactCheckProgram` on the trajectory with the profile's `collision_check_config`. For each
   pair of consecutive waypoints with `LVS_DISCRETE`, if their joint-space distance is greater than
   `longest_valid_segment_length`, the path between them is cut into `ceil(distance / length) + 1`
   evenly spaced configurations, and each is checked. Plain `DISCRETE` checks only the trajectory's own
   waypoints. Link poses come from the environment's state solver (the component that turns joint
   values into link poses).
3. Passes (continue to the next task) when there is no contact. With a contact it fails the pipeline
   into `ErrorTask`, and the status message carries a condensed summary of which links collided, where
   along the path.

**Profile: `ContactCheckProfile`** (namespace `DiscreteContactCheckTask`, selected by the program's
profile name). A request overrides it with `contact_check`. The two embedded structs are described in
[Collision settings](#collision-settings); this task's built-in defaults differ from theirs, which is why
both are optional in the message: **leave `contact_manager_config` or `collision_check_config` out and the
task keeps the defaults below**, whereas a config you do send starts from the plain struct defaults
(`DISCRETE`, 0.005, unset margin) for every field you leave out:

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `contact_manager_config.default_margin` | float | m | ~0 ... inf | 0 | A pair closer than the margin is a collision. At 0 only real penetration fails. |
| `collision_check_config.evaluator_type` | enum | - | `DISCRETE` or `LVS_DISCRETE` (any other type throws, because this task uses a discrete contact manager) | `LVS_DISCRETE` | How the path between waypoints is sampled. |
| `collision_check_config.longest_valid_segment_length` | float | rad | > 0 ... inf | 0.05 | Spacing of the checked configurations between neighbours. Smaller is stricter and slower. |
| `collision_check_config.check_program_mode` | enum | - | `ALL`, `ALL_EXCEPT_START`, `ALL_EXCEPT_END`, `START_ONLY`, `END_ONLY`, `INTERMEDIATE_ONLY` | `ALL` | Which waypoints to test. |
| `collision_check_config.exit_condition` | enum | - | `FIRST`, `ONE_PER_STEP`, `ALL` | `FIRST` | `FIRST` stops at the first contact; the others collect more, for diagnosis. |
| `collision_check_config.contact_request` | struct | - | see [Collision settings](#collision-settings) | test type `ALL` | What to compute per contact. |

How it relates to the planners: it tests the *trajectory*, so it catches what a planner's own checking
missed (OMPL at a coarse `longest_valid_segment_length`, TrajOpt with `DISCRETE` between sparse
waypoints, or an optimizer that stopped with a constraint violated). The default check is quite strict
in the *spacing* (0.05 rad) and lenient in the *margin* (0). So a plan usually fails here because of a
collision between waypoints, not because of clearance. The remedy is on the planner side: check more
densely (`LVS_DISCRETE` in the planner's collision config) or use a margin larger than the post-check's.
No other continuous-collision post-check is wired into the shipped pipelines.

### IterativeSplineParameterizationTask

`IterativeSplineParameterizationTask` (ISP) is **time parameterization**: it turns the geometric path
into a timed trajectory. It does not move the waypoints; it assigns each one a time, a joint velocity
and a joint acceleration so that no joint exceeds its limits. It is the last step before `DoneTask`.

**What it does.**

1. Reads the joint velocity and acceleration limits of the manipulator from the environment (the URDF
   `<limit velocity>`; the `acceleration` attribute is a Tesseract extension and defaults to 0.5 times
   the velocity limit when missing). If `override_limits` is set it uses the profile's
   `velocity_limits` and `acceleration_limits` instead. Limits are multiplied by the scaling factors.
2. Per joint, fits a clamped cubic spline through the waypoints. Time intervals start at the shortest
   the velocity limits allow.
3. Stretches intervals wherever the spline's acceleration exceeds its limit, repeating until every
   joint is within about 1 % of its bounds, then makes a final adjustment to force the trajectory
   inside them.
4. Writes `time_from_start`, velocity and acceleration onto every waypoint. Positions are unchanged.

It fails (the pipeline goes to `ErrorTask`) if a scaling factor is not in (0, 1], if a limit is not
positive, if the start or end velocity or acceleration is out of bounds, or if there are too few
points: it needs at least 4 points, and with `add_points` it adds two itself, so 2 input waypoints are
enough.

**Composite profile** (`IterativeSplineParameterizationCompositeProfile`, selected by the program's
profile name). A request overrides it with `iterative_spline_composite`. In the message the two limit
matrices are four per-joint arrays, `velocity_limits_lower` / `_upper` and `acceleration_limits_lower` /
`_upper` (the two columns of each matrix; both of a pair must have one entry per joint).

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `max_velocity_scaling_factor` | float | - (fraction of the velocity limit) | > 0 ... 1 | 1.0 | **The speed knob.** 0.2 gives a trajectory at 20 % of the limits. |
| `max_acceleration_scaling_factor` | float | - (fraction of the acceleration limit) | > 0 ... 1 | 1.0 | The same for acceleration. Lower gives gentler starts and stops and a longer trajectory. |
| `override_limits` | bool | - | true, false | false | Use `velocity_limits` and `acceleration_limits` instead of the manipulator's. |
| `velocity_limits` | list of `[lower, upper]`, one row per joint | rad/s (m/s for a prismatic joint) | lower < upper | empty | Only read when `override_limits` is true. |
| `acceleration_limits` | list of `[lower, upper]`, one row per joint | rad/s² (m/s²) | lower < upper | empty | Only read when `override_limits` is true. |
| `add_points` | bool | - | true, false | true | Insert two helper points near the first and last waypoints so the spline can start and end at the requested acceleration (zero by default). The helper points are removed from the output. With false nothing is inserted or moved, so the spline's end accelerations are whatever the fit gives (it is clamped on the end velocities only). |
| `minimum_time_delta` | float | s | ~0 ... inf | machine epsilon (about 2.2e-16) | Smallest allowed time between consecutive waypoints. Raise it if the solver produces near-zero intervals. |

**Move profile** (`IterativeSplineParameterizationMoveProfile`, selected by each move's profile name).
A request overrides it with `iterative_spline_move`.

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `max_velocity_scaling_factor` | float | - | > 0 ... 1 | 1.0 | Per-waypoint velocity scaling. |
| `max_acceleration_scaling_factor` | float | - | > 0 ... 1 | 1.0 | Per-waypoint acceleration scaling. |

Each waypoint's factors start from the composite profile; if a move profile is found for the waypoint's
move, its factors **replace** them for that waypoint. The lookup has no built-in default, but the
server registers a move profile under `DEFAULT` with factors 1.0. The revised client's built-in program
names every move `DEFAULT` (a linear target `LINEAR`, which has no entry), so **lowering only the composite factors
would not slow a plan: the `DEFAULT` move profile puts the factors back to 1.0 at every waypoint
whose move is named `DEFAULT`.**

**Configuration.** Without a client override the factors are 1.0 and the trajectory runs at the URDF
limits. To slow the arm down, send **both** profiles under `IterativeSplineParameterizationTask` /
`DEFAULT` with the factors lowered:

```yaml
IterativeSplineParameterizationTask:
  DEFAULT:
    iterative_spline_composite: {max_velocity_scaling_factor: 0.2, max_acceleration_scaling_factor: 0.2}
    iterative_spline_move: {max_velocity_scaling_factor: 0.2, max_acceleration_scaling_factor: 0.2}
```

On the simple UR cell this took a `TrajOptPipeline` plan from 3.03 s to 6.16 s *(unverified: a
measurement I could not reproduce from the source)*: the trajectory slowed down, but not by the factor
of five the numbers suggest, so check the duration rather than assuming it.
Sending only the composite profile leaves the server's `DEFAULT` move profile (factors 1.0) in force for
every move named `DEFAULT`, which is every move of the built-in program.

---

## Planning algorithms

A pipeline's planning step runs one of five motion planners: OMPL, TrajOpt, TrajOpt IFOPT, Descartes or
the Simple planner. This section explains what each one does and which profile fields change its
behaviour. [All Pipelines](tesseract-guide-pipelines.md) shows which pipeline chains which planner. Field
names and defaults are read from the Tesseract 0.35.0 C++ headers, the OMPL 1.5.2 internals (what
Tesseract really runs, see [OMPL version](#ompl-version)) and this repo's profile messages and their
server-side conversion.

### The planners at a glance

| Planner | Profile namespace | Role in Tesseract |
|---|---|---|
| **OMPL** | `OMPLMotionPlannerTask` | Sampling-based route finder; the result differs from run to run |
| **TrajOpt** | `TrajOptMotionPlannerTask` | Optimizes the seed; it cannot change the route, so it needs a collision-free seed |
| **TrajOpt IFOPT** | `TrajOptIfoptMotionPlannerTask` | Same role on the IFOPT framework |
| **Descartes** | `DescartesMotionPlannerTask` | Picks one IK solution per Cartesian waypoint; plans nothing in between |
| **Simple** | `SimpleMotionPlannerTask` | Interpolation for seeds; no collision checking |

A planner returning success is not the same as the pipeline succeeding: `DiscreteContactCheckTask` and
`IterativeSplineParameterizationTask` run afterwards and can still fail (see
[Pipeline graph: TrajOptPipeline](#pipeline-graph-trajoptpipeline)).

### Shared concepts

#### Where each profile is looked up

A planner reads up to three kinds of profile, all from its own namespace:

| Planner | Move profile (name from each `MoveInstruction`) | Composite profile (name from the program) | Solver profile (name from the program) |
|---|---|---|---|
| OMPL | `OMPLRealVectorMoveProfile`, read from the move that ends each segment | none | none |
| TrajOpt | `TrajOptDefaultMoveProfile` | `TrajOptDefaultCompositeProfile` | `TrajOptOSQPSolverProfile` |
| TrajOpt IFOPT | `TrajOptIfoptDefaultMoveProfile` | `TrajOptIfoptDefaultCompositeProfile` | `TrajOptIfoptOSQPSolverProfile` |
| Descartes | `DescartesDefaultMoveProfile` | none | `DescartesLadderGraphSolverProfile` |
| Simple | one of seven `SimplePlanner…MoveProfile` classes | none | none |

"The program" is the top-level `CompositeInstruction`, whose own `profile` string is separate from the
strings on its moves. The revised client's built-in program sets the program's to `DEFAULT` and each
move's to `DEFAULT` (`LINEAR` for a linear target); a program file sets its own names. So for TrajOpt, a profile name has to be on the program for the
composite and solver profiles to be found, and on the moves for the move profile. A name that is
missing in a namespace falls back to the planner's built-in default profile, as described in
[How a task finds its profile](#how-a-task-finds-its-profile).

In a two-planner pipeline such as `FreespacePipeline` the same name is looked up in both namespaces. A
profile defined only under `OMPLMotionPlannerTask` leaves TrajOpt on its defaults.

#### Collision settings

OMPL, TrajOpt, TrajOpt IFOPT, Descartes and `DiscreteContactCheckTask` all take the same two collision
building blocks. Which task reads which copy is in
[Which config belongs to which task](#which-config-belongs-to-which-task).

**`contact_manager_config`** configures the collision checker (the environment's contact manager) for
one check, on top of what the environment already holds. It never changes the environment itself.

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `default_margin` | float, optional (an empty list means unset) | m | ~0 ... inf | unset: keeps the environment's margin, which is **0** in this cell (the SRDF has no `<collision_margins>`) | Two objects closer than this count as colliding. A value, including `0.0`, overrides the environment's margin. |
| `pair_margin_override_type` | enum | - | `NONE` (0), `REPLACE` (1), `MODIFY` (2) | `NONE` | How `pair_margins` combines with the checker's existing pair table; see below. |
| `pair_margins` | list of `{first_link, second_link, margin}` | margin in m | link names non-empty and different, no pair twice; margin ~0 ... inf; the list must be empty when the type is `NONE` | empty | Clearance for individual link pairs. |
| `acm_override_type` | enum | - | `NONE` (0), `ASSIGN` (1), `AND` (2), `OR` (3) | `NONE` | How `allowed_collisions` combines with the environment's allowed collision matrix; see below. |
| `allowed_collisions` | list of `{first_link, second_link, reason}` | - | link names non-empty and different, no pair twice; empty when the type is `NONE` | empty | Link pairs the checker ignores. `reason` is free text. |
| `object_enabled` | list of `{object_name, enabled}` | - | name non-empty, no name twice | empty | Switches named collision objects on or off for this check. Objects not listed keep their state. |

##### Setting pair margins and allowed collisions

*Margins.* The checker holds one `default_margin` plus a **pair table**: clearances for particular
link pairs. For two objects it uses their entry in the pair table if there is one, otherwise
`default_margin`. A pair entry applies to that pair only, whether it is larger or smaller than the
default. The environment fills the table from the SRDF `<collision_margins>`; this cell has none, so
the table starts empty and every pair uses the default.

`pair_margins` is your list of such entries (two link names and a margin in metres; the order of the
two names does not matter). `pair_margin_override_type` says what happens to the checker's existing
table when your list arrives:

| Type | Result | Use it when |
|---|---|---|
| `NONE` | Your list is not applied. The list must then be empty: a non-empty list with `NONE` is **rejected** by the server ("pair margin override type is NONE but pair collision margins exist!"), not ignored. | You only set `default_margin`. |
| `REPLACE` | The existing table is thrown away and replaced by your list. Pairs you do not list fall back to `default_margin`. | You want exactly your pairs and nothing inherited. |
| `MODIFY` | Your pairs are added to the existing table; a pair already in it is updated; other existing pairs stay. | You adjust a few pairs (the usual choice). |

Example: the existing table is `{(forearm_link, table): 0.05}` and you send `(wrist_3_link, table): 0.03`.
`REPLACE` leaves `{(wrist_3_link, table): 0.03}`, so forearm and table fall back to the default.
`MODIFY` leaves both. In this cell the table starts empty, so `REPLACE` and `MODIFY` give the same
result today; prefer `MODIFY`, which keeps working if someone adds SRDF margins later.

```yaml
contact_manager_config:
  default_margin: 0.01                # 1 cm clearance for every pair ...
  pair_margin_override_type: MODIFY   # ... except the pairs listed below
  pair_margins:
    - {first_link: wrist_3_link, second_link: table, margin: 0.05}
```

*Allowed collisions* work the same way for the pairs the checker ignores. The environment's set comes
from the SRDF `<disable_collisions>` entries (neighbouring links of the arm):

| Type | Result |
|---|---|
| `NONE` | Your list is not applied and must be empty (otherwise rejected). |
| `ASSIGN` | Replaces the environment's set with your list. **Handle with care:** the SRDF's neighbouring-link exceptions disappear, and adjacent arm links then report contact unless you list them again. |
| `OR` | A pair is ignored if the environment's set *or* your list allows it. Use it to **add** exceptions. |
| `AND` | A pair is ignored only if *both* allow it. Use it to **remove** exceptions: list every pair you still want ignored and omit the one that should count again. |

**`collision_check_config`** says how to check:

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `evaluator_type` | enum | - | `NONE` (0), `DISCRETE` (1), `LVS_DISCRETE` (2), `CONTINUOUS` (3), `LVS_CONTINUOUS` (4) | `DISCRETE` | Discrete types test poses; continuous types test the volume swept between two poses. `LVS_*` also subdivide the motion between the given poses so that no checked pose is further than `longest_valid_segment_length` from the next. Plain `DISCRETE` and `CONTINUOUS` check only the poses the planner already has (OMPL is the exception, see [OMPL](#ompl)). |
| `longest_valid_segment_length` | float | rad (metres for a prismatic joint) | > 0 ... inf | 0.005 | Subdivision step. For joint-space motion it is the Euclidean norm of the joint change. Smaller is safer and slower. |
| `check_program_mode` | enum | - | `ALL` (0), `ALL_EXCEPT_START` (1), `ALL_EXCEPT_END` (2), `START_ONLY` (3), `END_ONLY` (4), `INTERMEDIATE_ONLY` (5) | `ALL` | Which waypoints of a trajectory to check. Matters where a whole trajectory is checked, such as `DiscreteContactCheckTask`; I did not find the OMPL or TrajOpt code reading it. |
| `exit_condition` | enum | - | `FIRST` (0), `ONE_PER_STEP` (1), `ALL` (2) | `FIRST` | When to stop: at the first contact, after one per interpolated step, or collect all. Same caveat as above. |
| `contact_request` | struct | - | the four fields below | defaults below | What to compute per contact. Leave at the defaults. OMPL and Descartes override the test type internally. |

`contact_request`:

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `test_type` | enum | - | `FIRST` (0), `CLOSEST` (1), `ALL` (2), `LIMITED` (3) | `ALL` | Which contacts to collect. |
| `calculate_penetration` | bool | - | true, false | true | Compute penetration depth for intersecting objects. |
| `calculate_distance` | bool | - | true, false | true | Compute separation distance within the margin. |
| `contact_limit` | int | contacts | 0 ... inf; > 0 when `test_type` is `LIMITED` | 0 | Stop after this many contacts (only with `LIMITED`). |

Rule of thumb: the **margin** sets how much clearance you get, and the **evaluator and segment
length** set how likely a thin obstacle between two checked poses is to be missed. A margin of 0 lets
the path graze an obstacle, which a real arm with calibration error cannot afford.

#### What an omitted field means in a profile override

**A field the client leaves out takes the Tesseract default, and nothing carries over between requests.**
Every setting in a profile message is an **optional field**: a sequence of at most one element
(`float64[<=1] planning_time`). Empty means "not set"; one element is the value to use. The server
converts a profile message by starting from the default-constructed C++ profile and overwriting only
the fields that carry a value. So a request that sets `planning_time` and nothing else gets that
`planning_time` and Tesseract's value for everything else, whatever an earlier request sent: the server
builds each request's profiles from its own defaults, so request 1 setting `max_solutions: 4` has no
effect on request 2.

In the YAML you write the plain value or mapping, and the client loader wraps it:

```yaml
ompl_real_vector_move:
  solver_config:
    planning_time: 10.0      # max_solutions, simplify, optimize and the planners keep Tesseract's values
```

The rules, in one table:

| Kind of field | Written as | Left out means |
|---|---|---|
| A number, flag or enum (`planning_time`, `enabled`, `evaluator_type`) | the plain value; an enum takes its name (`LVS_DISCRETE`) | the Tesseract value |
| A nested config (`solver_config`, `collision_check_config`, `opt_params`, `settings`) | a mapping | the profile's own copy, untouched; one you send is applied onto it field by field |
| A list (`planners`, `velocity_coeff`, `pair_margins`, a tolerance or weight vector) | a list; a fixed-size vector must have exactly its size (a Cartesian one also accepts a single value for all six) | the Tesseract value (the default planners, one weight per joint, no pairs) |
| A string (`manipulator_ik_solver`) | text | the Tesseract value (empty) |

Two kinds of nested config work differently on purpose, because the Tesseract default is *not* the
config's own default: the four `trajopt_default_move` and four `trajopt_ifopt_default_move` configs
(the cost configs are **disabled**, the constraint configs enabled), and the Descartes
`vertex_contact_manager_config` and `edge_contact_manager_config` (margin 0), and the `contact_check`
configs (margin 0, `LVS_DISCRETE`, 0.05 rad). A config of these kinds that you **send** replaces the
profile's copy and starts from the plain config defaults. So sending `cartesian_cost_config: {coeff: [...]}`
turns that cost term **on** (a plain config has `enabled: true`), while leaving it out keeps it off.

Three more details:

- `bitrrt.cost_threshold` defaults to infinity, which a message cannot hold. Leave it out for no limit.
  A value at or above the largest double is also read as infinity. Never send 0: nothing would be
  expanded.
- `min_approx_improve_frac` and `max_time` (both optimizers) default to "no limit" and were already optional.
- `solver_config.planners` empty keeps the default profile's planners (Tesseract documents them as
  **two `RRTConnect` planners in parallel**). List planners only to replace them.

A unit test guards the message definitions: it builds each message with nothing set and requires the
converted object to equal the one Tesseract builds by default. That covers the shared structs
(`ContactManagerConfig`, `CollisionCheckConfig`, `ContactRequest`, `CollisionCoeffData`,
`TrajOptCollisionConfig`, the waypoint configs), the configs the OMPL profile embeds, all 14 OMPL planner
entries, `OMPLSolverConfig`, and every profile in [What a request can set](#what-a-request-can-set).
A second test, which runs only when the environment variable `SHIPPED_PROFILES_CDR` names the
serialized `planner_profiles.yaml`, requires every `DEFAULT` entry in the client's shipped file to equal
the Tesseract default. The shipped OMPL `DEFAULT` does not (see
[What a request can set](#what-a-request-can-set)), so I expect that test to fail *(unverified: I did not run it)*.

What is **not** kept: a profile you send replaces the server's entry for that namespace, profile type
and name **as a whole**. The server does not merge field by field into its current entry, so a field you
leave out gets the Tesseract default, not whatever the server had registered. The server registers only
Tesseract defaults, so the two are the same unless the server was changed.

---

### OMPL

[OMPL](https://ompl.kavrakilab.org/) plans by random sampling and needs no seed. I found no random seed
being set in Tesseract, so every run draws different samples.

#### OMPL version

Tesseract and MoveIt do not run the same OMPL in this image. Tesseract's OMPL planner library links
Ubuntu's **OMPL 1.5.2** (`libompl.so.16`); MoveIt uses Jazzy's **OMPL 1.7**. A MoveIt versus Tesseract
comparison therefore compares two OMPL versions. I diffed the two for everything this guide says about
OMPL internals (the `range` default, `ParallelPlan` termination, the valid-segment arithmetic, the
planners' defaults, `simplifySolution()`) and found no difference. 1.7 does add exception catching in
`ParallelPlan` threads, a different configuration order in `RRTConnect`, and `INVALID_GOAL` statuses in
several planners where 1.5.2 reports a timeout.

#### How OMPL runs

1. **One OMPL problem per segment.** The program is cut at its constrained waypoints (the start
   waypoint, then each Cartesian, state or constrained joint waypoint). Each segment is planned on its
   own with the full `planning_time`. The unconstrained joint waypoints that `MinLengthTask` inserted
   in between are not goals; they only set how many waypoints the segment is interpolated to.
2. **Search space.** The manipulator's joint vector, bounded by the URDF joint limits and sampled
   uniformly. (OMPL calls it the *state space*; a state is one point in it, that is, one set of joint
   values.) Every joint has weight 1, so the "distance" the planners use is the plain Euclidean norm of
   the joint difference.
3. **Start and goal.** A joint or state waypoint is used as it is. A Cartesian waypoint goes through
   inverse kinematics (the request's `manipulator_ik_solver`); every IK solution that is inside the
   limits and collision-free becomes a goal, plus the redundant copies the IK group offers. If none
   survive, planning throws *"All goal states are either in collision or outside limits"* (*"All start
   states ..."* for a Cartesian start). A joint or state waypoint that is in collision is only logged as
   an error before planning, not rejected.
4. **Parallel planners.** Every entry in `planners` runs in its own thread on the same problem, using
   OMPL's `ParallelPlan`.
5. **Result.** The best path is optionally simplified, then interpolated up to at least the number of
   waypoints the segment has in the program, and written back. The pipeline continues with the contact
   check and time parameterization. OMPL's path is only as smooth as its samples, which is why
   `FreespacePipeline` follows it with TrajOpt.

#### `solver_config`

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `planning_time` | float | s | > 0 ... inf | 5.0 | Time budget **per segment**. A program with three goal waypoints can take up to three times this. |
| `max_solutions` | int | solutions | 1 ... inf | 10 | Only used when `optimize` is true: planning stops once this many solutions have been collected. With `optimize: false` it has no effect. |
| `simplify` | bool | - | true, false | false | After planning, shortcut and smooth the path with OMPL's `simplifySolution()`. Cheap, and usually a clear gain for RRT-family paths. The path is interpolated back up afterwards, so the number of output waypoints does not drop below the segment's count. |
| `optimize` | bool | - | true, false | true | Keep planning after the first solution and return the shortest one found. See below. |
| `planners` | list of planner entries | - | ~1 ... inf entries; a planner type may repeat (14 types, below) | two `RRTConnect` | One entry per planner; each runs in its own thread. |

**How `optimize` changes termination.**

- `optimize: false` makes one call to `ParallelPlan::solve(planning_time, 1, max_solutions, false)`.
  OMPL's documentation says that with `hybridize = false` the other planners are stopped as soon as
  `minSolCount` (here 1) solutions exist, and `maxSolCount` is only used when hybridizing. So the
  planners are a **race**: the first path from any thread is returned, or failure at `planning_time`. A
  list of different planners is a cheap way to cover several scene types.
- `optimize: true` attaches an objective, the **joint-space path length** (all joints weighted
  equally), and repeats that call until `max_solutions` solutions are collected or `planning_time` is
  used up. The shortest path is returned. This objective is fixed; it is a protected virtual in C++ and
  not a profile field. RRT-style planners may not improve much between rounds, so for real path-length
  gains use `rrt_star`, or `simplify: true`, or follow OMPL with TrajOpt.

A failed solve reports *"Failed to find valid solution: ..."* with a reason such as *"Exceeded allowed
time"*. The reason is only filled in when `optimize` is true; with `optimize: false` the message ends
after the colon.

#### Collision checking in OMPL

OMPL reads `contact_manager_config` and two fields of `collision_check_config`: `evaluator_type` and
`longest_valid_segment_length`. The other fields are not used (the validators hard-code `FIRST`).

| `evaluator_type` | What OMPL does |
|---|---|
| `DISCRETE`, `LVS_DISCRETE` | Same behaviour for both. Every sampled configuration is checked with the discrete contact manager, and every tree extension is checked at the spacing set by `longest_valid_segment_length`. |
| `CONTINUOUS`, `LVS_CONTINUOUS` | Same behaviour for both. Every extension is split at the same spacing and each piece is checked with a swept-volume (continuous) test, which cannot tunnel through a thin obstacle between two poses. Slower. |
| `NONE` | No collision checking during planning. Obstacles are ignored; the contact check afterwards will catch them. |

**Units of `longest_valid_segment_length`.** It is a distance in **joint space, in radians** (metres
for a prismatic joint). It is one number for the whole arm: the length of the joint-difference vector
between two configurations, `‖q₂ − q₁‖₂`, over all joints together. It is not a per-joint limit and not
a distance in Cartesian space. Tesseract converts it to OMPL's relative form, `fraction = length /
max_extent`, where `max_extent` is the norm of `upper − lower` over the joints (28.8 rad for the UR arm
in this cell: five joints with a 4π range, `elbow_joint` limited to ±π by `ur_description`). OMPL then
splits a motion into `ceil(‖q₂ − q₁‖₂ / length)` pieces and checks each piece's end, so the fraction
cancels out and the rule is simply:

> number of collision checks per extension ≈ joint-space length of the extension ÷ `longest_valid_segment_length`

| `longest_valid_segment_length` | Checks along a 1 rad motion (about) | Largest step of one joint |
|---|---|---|
| 0.005 (default) | 200 | about 0.3° |
| 0.02 | 50 | about 1.1° |
| 0.05 | 20 | about 2.9° |

A value of 0 or less is replaced by a fraction of `0.01`, i.e. one hundredth of `max_extent` (0.29 rad
here), which is much coarser than the default. (The server's profile conversion rejects values of 0 or
less, so this only applies to profiles built in C++.) The same field and units apply wherever `collision_check_config` is
used with an `LVS_*` type: TrajOpt, Descartes and `DiscreteContactCheckTask` subdivide each pair of
waypoints into steps of at most this joint-space norm.

The default `0.005` is a very fine step for a 6-joint arm, so collision checking is likely to dominate
the runtime (I did not measure it). Raising it to `0.02` to `0.05` is a reasonable first experiment for
speed, at the risk of missing thin obstacles. Treat those numbers as starting points to test on your
scene, not tested optima.

The contact check after planning (`DiscreteContactCheckTask`) has its own margin. If OMPL's margin is
smaller than that one, a path can pass OMPL and then fail the check.

#### OMPL example

Same nesting as a `ProfileDictionary` entry. This races two `rrt_connect` threads with different step
lengths, simplifies the winner, and checks motion at a coarser step with 1 cm clearance:

```yaml
profiles:
  OMPLMotionPlannerTask:
    RACE_SIMPLIFY:
      ompl_real_vector_move:
        solver_config:
          planning_time: 5.0      # must be > 0
          max_solutions: 10       # must be > 0 (unused while optimize is false)
          simplify: true
          optimize: false
          planners:               # each entry is one thread; leave out to keep two rrt_connect
            - rrt_connect: {range: 0.5}
            - rrt_connect: {range: 0.0}
        collision_check_config:
          evaluator_type: DISCRETE
          longest_valid_segment_length: 0.02
        contact_manager_config:
          default_margin: 0.01
```

It applies to moves (and a program) whose profile name is `RACE_SIMPLIFY`, with `task_name:
OMPLPipeline` or `FreespacePipeline`. The revised client's built-in program names its moves `DEFAULT`,
so to use this profile as it is, register it under the name `DEFAULT` in the server, or name the moves
`RACE_SIMPLIFY` in a program file and send the profile in `goal.request.profiles`.

#### Planner reference

Fourteen planners are available. The YAML key is what goes in the `planners` list.

Descriptions summarize OMPL's own documentation (<https://ompl.kavrakilab.org/planners.html>);
parameter names and defaults come from Tesseract's `ompl_planner_configurator.h`. Defaults are the C++
ones, and an entry you send with a field left out keeps that default (see
[above](#what-an-omitted-field-means-in-a-profile-override)): `rrt_star: {}` is the default RRT*.

**Start here:** `rrt_connect` is Tesseract's default. For a shorter path use `rrt_star` with
`optimize: true`, or `rrt_connect` with `simplify: true`. This repo has no benchmark for the others.

| Planner | Parameters |
|---|---|
| `rrt_connect` | `range` |
| `rrt` | `range`, `goal_bias` |
| `rrt_star` | `range`, `goal_bias`, `delay_collision_checking` |
| `trrt`, `bitrrt` | `range`, `goal_bias` (trrt only), `temp_change_factor`, `init_temperature`, `frontier_threshold`, `frontier_node_ratio`, `cost_threshold` (bitrrt only) |
| `est`, `sbl`, `kpiece1`, `bkpiece1`, `lbkpiece1` | `range`; `goal_bias` (est, kpiece1); `border_fraction` (kpiece family); `failed_expansion_score_factor` (kpiece1, bkpiece1); `min_valid_path_fraction` (kpiece family) |
| `prm`, `prm_star`, `lazy_prm_star` | `max_nearest_neighbors` (prm only); the others take none (`prm_star: {}`) |
| `spars` | `max_failures`, `dense_delta_fraction`, `sparse_delta_fraction`, `stretch_factor` |

Planner parameters (a planner entry is named after its key, for example `rrt_star: {range: 0.5}`):

| Parameter | Used by | Type | Unit | Min / max | C++ default | Effect |
|---|---|---|---|---|---|---|
| `range` | all tree planners | float | rad (joint-space distance) | ~0 ... inf | 0 = let OMPL choose | The longest single extension of a tree. OMPL's choice is 20 % of the maximum extent (about 5.8 rad here: effectively unlimited). If trees stall in clutter, try an explicit smaller value such as `0.5` and compare. |
| `goal_bias` | rrt, rrt_star, trrt, est, kpiece1 | float | probability | ~0 ... 1 | 0.05 | Probability of sampling a goal instead of a random configuration. Higher pulls the tree toward the goal sooner but can pin it against an obstacle in between; 0.05 is the usual compromise. |
| `delay_collision_checking` | rrt_star | bool | - | true, false | true | Check the cheapest parent first, which saves many collision checks. |
| `temp_change_factor` | trrt, bitrrt | float | - | ~> 0 ... inf | 2.0 (trrt), 0.1 (bitrrt) | How much to raise or lower the temperature. |
| `init_temperature` | trrt, bitrrt | float | cost (rad of path length) | ~> 0 ... inf | 1e-5 (trrt), 100 (bitrrt) | Starting temperature. |
| `frontier_threshold` | trrt, bitrrt | float | rad | ~0 ... inf | 0 | Distance from the nearest neighbour above which a new configuration counts as frontier. |
| `frontier_node_ratio` | trrt, bitrrt | float | - | ~0 ... 1 | 0.1 | Non-frontier to frontier ratio (0.1 = one per ten). |
| `cost_threshold` | bitrrt | float | cost (rad of path length) | ~0 ... inf | inf. **Never send 0**: nothing would be expanded | Motions costing more than this are not expanded. |
| `border_fraction` | kpiece1, bkpiece1, lbkpiece1 | float | fraction of time | ~> 0 ... 1 | 0.9 | Share of effort spent on the border of the explored grid. |
| `failed_expansion_score_factor` | kpiece1, bkpiece1 | float | - | ~0 ... 1 | 0.5 | Scale applied to a grid cell's score when expanding it fails. |
| `min_valid_path_fraction` | kpiece1, bkpiece1, lbkpiece1 | float | fraction | ~0 ... 1 | 0.5 | Accept partially valid motions that are valid beyond this fraction. |
| `max_nearest_neighbors` | prm | int | neighbours | ~1 ... inf | 10 | Number of nearest neighbours each roadmap node connects to. |
| `max_failures` | spars | int | failures | ~1 ... inf | 1000 | Stop after this many failures. |
| `dense_delta_fraction` | spars | float | fraction of maximum extent | ~0 ... 1 | 0.001 | Connection distance of the dense graph. |
| `sparse_delta_fraction` | spars | float | fraction of maximum extent | ~0 ... 1 | 0.25 | Connection distance of the sparse roadmap. |
| `stretch_factor` | spars | float | - | ~1 ... inf | 3 | Allowed path stretch of the sparse roadmap's graph spanner. |

---

### TrajOpt

TrajOpt optimizes a seed trajectory. In a pipeline the seed comes from `MinLengthTask`: the program's
waypoints interpolated in joint space until there are at least `min_length` waypoints (10 by default).

#### How TrajOpt runs in Tesseract

##### The unknowns and the seed

The unknowns are the joint values at every waypoint of the program: N waypoints by 6 joints. After
`MinLengthTask` a start-plus-goal program has 11 waypoints, so TrajOpt solves for 66 numbers. The
**seed** is the starting guess for all of them, the joint values the program already carries (for
`TrajOptPipeline`, a straight joint-space interpolation; for `FreespacePipeline`, the OMPL path).
TrajOpt only moves these numbers. It never adds or removes waypoints, so the output has exactly as many
waypoints as the seed.

TrajOpt has **no notion of time**. "Velocity" means the difference between consecutive waypoints
(radians per step), "acceleration" the second difference and "jerk" the third. Seconds come later, from
`IterativeSplineParameterizationTask`.

The waypoints fall into two groups:

- **Pinned waypoints.** The start (a state waypoint) is held fixed. A Cartesian or joint goal gets
  target terms from the move profile.
- **Free waypoints.** The interpolated waypoints in between have no target of their own. Only the
  whole-trajectory terms (smoothness, collision) shape them. They are what the optimizer "bends".

##### Terms: costs and constraints

Each requirement (reach this pose, stay clear of that link, move smoothly) is an **error** that is zero
when met. A **cost** adds `coeff × error` to the objective, so it can be traded against other costs. A
**constraint** must hold when the run ends: the solver raises its weight (start 10, ×10 per round, at
most 5 rounds) until the violation is below `cnt_tolerance`, and otherwise fails with
`OPT_PENALTY_ITERATION_LIMIT`. Two details that are easy to miss:

- **`coeff` also sets how strict a constraint is.** The solver compares `coeff × error`, not the bare
  error, with `cnt_tolerance` (1e-4). With `coeff` 5 the pose must be within `2e-5` m or rad.
- **Collision is both a cost and a constraint in the default profile.** The cost starts steering early,
  the constraint guarantees the final clearance. Set `enabled: false` on one to keep the other.

##### Which config makes which term

| Profile and field | Term it creates | Applies to |
|---|---|---|
| move: `cartesian_constraint_config` | Tool pose error against the waypoint (position, then orientation), zero inside the tolerance band | that one waypoint |
| move: `cartesian_cost_config` | The same error | that one waypoint |
| move: `joint_constraint_config`, `joint_cost_config` | Joint values against the waypoint's joint target | that waypoint, for constrained joint waypoints only |
| composite: `collision_constraint_config` | Clearance error `margin − distance` for every link pair within range | every waypoint, or every pair of waypoints, depending on `evaluator_type` |
| composite: `collision_cost_config` | The same error | the same |
| composite: `smooth_velocities` (`velocity_coeff`) | Squared step between consecutive waypoints | the whole trajectory; needs 2 waypoints |
| composite: `smooth_accelerations` (`acceleration_coeff`) | Squared second difference | the whole trajectory; needs 3 waypoints |
| composite: `smooth_jerks` (`jerk_coeff`) | Squared third difference | the whole trajectory; needs 5 waypoints |
| composite: `avoid_singularity` (`avoid_singularity_coeff`) | Closeness of the TCP to a singularity (a pose where the arm loses a direction of motion) | the whole trajectory |
| solver profile | None: it sets how the iterations run | none |

Types, units, ranges and defaults of every field are in the profile tables below. The smoothing costs
shape the free waypoints: alone, they give the evenly spaced straight line in joint space, which an
interpolated seed already is. Collision terms push waypoints off obstacles and the smoothing keeps the
push gentle. Raising a coefficient makes that term win: `velocity_coeff` pulls waypoints together,
`collision_coeff_data` pushes them off obstacles harder.

A local method, TrajOpt cannot change which side of an obstacle the path takes, which is why
`FreespacePipeline` runs OMPL first. With `evaluator_type: DISCRETE` only the waypoints are checked, so
a short motion can slip past a thin obstacle between two waypoints; `LVS_DISCRETE` checks in between.

#### Move profile (`trajopt_default_move`)

One per instruction. It decides how that waypoint's target is enforced. It holds four configs, all with
the same fields:

- `cartesian_constraint_config`: the tool pose at a Cartesian waypoint as a **constraint**.
- `cartesian_cost_config`: the same pose as a weighted **cost**.
- `joint_constraint_config`, `joint_cost_config`: the same for constrained joint waypoints. A
  `StateWaypoint` (the start) is held fixed whatever these say. Unconstrained joint waypoints, the seed
  waypoints, get no terms at all.

| Field | Type | Unit | Min / max | C++ default | Effect |
|---|---|---|---|---|---|
| `enabled` | bool | - | true, false | constraints true, **costs false** | Whether the term is added. Leave the whole config out and the cost configs stay disabled; a cost config you send has `enabled: true` unless you write `false` (see [above](#what-an-omitted-field-means-in-a-profile-override)). |
| `use_tolerance_override` | bool | - | true, false | false | Use the tolerances below instead of the ones stored on the waypoint. Useful to give the cost a tighter or looser band than the constraint. |
| `lower_tolerance` | Cartesian: 6 floats `[dx dy dz rx ry rz]`; joint: 1 float per joint | m for `dx dy dz`; rad for `rx ry rz` (joint: rad, or m for a prismatic joint) | -inf ... 0 (~), and `lower <= upper` (enforced: otherwise TrajOpt throws "Inverted tolerance band") | Cartesian: all 0; joint: empty (give both when overriding) | Lower edge of the error band that costs nothing: no penalty or violation while `lower <= error <= upper`, per axis. `rx ry rz` is the angle-axis rotation error. The error is computed as `target⁻¹ · source`, so all six components are in the **waypoint's own frame**: `dz` is along the waypoint's z axis and `rz` is a rotation about it. |
| `upper_tolerance` | as `lower_tolerance` | as `lower_tolerance` | 0 (~) ... inf, and `>= lower` | Cartesian: all 0; joint: empty (give both when overriding) | Upper edge of the band. |
| `coeff` | Cartesian: 6 floats, or 1 float repeated; joint: 1 float per joint or 1 repeated | - (weight) | ~0 ... inf; any other count of values throws | 5 for every axis | For a cost the penalty weight; for a constraint a scale on its violation, which also sets how strictly it is met (the solver compares `coeff × error` with `cnt_tolerance`; see [Terms](#terms-costs-and-constraints)). Setting an axis to 0 leaves that axis free. |

Practical notes:

- **Constraint, not cost, is the default** for hitting a Cartesian target. A hard constraint with a zero
  tolerance band asks for the exact pose; if the pose is unreachable or the tolerances are too tight the
  run ends in `OPT_PENALTY_ITERATION_LIMIT`. Give it slack with a band, for example ±1 mm.
- **A tool that is symmetric about its z axis** (a torch, a drill) should not be forced to one rotation.
  Widen the last axis of the band (`lower -3.14`, `upper 3.14`) or set its `coeff` entry to 0 (a zero
  weight removes that axis from the error). Because the error is in the waypoint's frame, this frees
  rotation about the waypoint's z axis, which is the tool z axis when the waypoint is the tool pose.
- **Cost and constraint together** (what a request override gives you if you send `cartesian_cost_config`
  and leave `enabled` alone) is legal but redundant: the constraint already forces the pose. Use a cost
  alone with `cartesian_constraint_config: {enabled: false}` for a soft target.

#### Composite profile (`trajopt_default_composite`)

One per program. It adds the terms that cover the whole trajectory.

| Field | Type | Unit | Min / max | C++ default | Effect |
|---|---|---|---|---|---|
| `collision_cost_config` | struct (table below) | - | - | enabled | Collision avoidance as a soft penalty. |
| `collision_constraint_config` | struct (table below) | - | - | **enabled** | Collision avoidance as a hard constraint. Both collision configs are enabled in a default-constructed profile in this checkout, so the default problem has collision as a cost *and* a constraint. The upstream examples either set the constraint `enabled = false` or configure it explicitly. |
| `smooth_velocities` | bool | - | true, false | true | Penalize joint velocity (target 0) at every waypoint. |
| `velocity_coeff` | list of floats, one per joint | - (weight) | ~0 ... inf | empty = 5 per joint | Weight of the velocity penalty, against 1 for acceleration and jerk by default. |
| `smooth_accelerations` | bool | - | true, false | true | Penalize joint acceleration. Needs at least 3 waypoints. |
| `acceleration_coeff` | list of floats, one per joint | - (weight) | ~0 ... inf | empty = 1 per joint | Weight of the acceleration penalty. |
| `smooth_jerks` | bool | - | true, false | true | Penalize joint jerk. Needs at least 5 waypoints; with fewer, TrajOpt throws, which `MinLengthTask` normally prevents by giving at least 10. The header comments claim accelerations and jerks default to false; the field initializers say true, and the message agrees with the initializers. |
| `jerk_coeff` | list of floats, one per joint | - (weight) | ~0 ... inf | empty = 1 per joint | Weight of the jerk penalty. |
| `avoid_singularity` | bool | - | true, false | false | Penalize closeness to kinematic singularities, evaluated at the TCP frame. |
| `avoid_singularity_coeff` | float | - (weight) | ~0 ... inf | 5.0 | Weight of that penalty. |

A `*_coeff` list, when given, needs one entry per joint.

**Each `collision_*_config` has the same fields:**

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `enabled` | bool | - | true, false | true | Whether this collision term is added. |
| `contact_manager_config` | struct | - | see [Collision settings](#collision-settings) | environment margin (0) | The **margin** is the distance below which the term is active. Set `default_margin` (m) for clearance; this is the main collision knob. |
| `collision_check_config` | struct | - | see [Collision settings](#collision-settings) | `DISCRETE`, 0.005 rad | How motion between waypoints is checked (table below). |
| `collision_coeff_data.default_coefficient` | float | - (weight) | ~0 ... inf | 1.0 | Weight of the collision term. For a cost it scales the penalty; for a constraint it scales the violation in the merit function. |
| `collision_coeff_data.pair_coefficients` | list of `{first_link, second_link, coefficient}` | - (weight) | link names non-empty and different, no pair twice; coefficient ~0 ... inf | empty | Weight per link pair. **A coefficient of 0 turns that pair off.** |
| `collision_margin_buffer` | float | m | 0 ... inf (negative is rejected) | 0.01 | Extra distance added to the *detection* range but not to the error: contacts up to `margin + buffer` are found, but only the part below `margin` counts. It lets the optimizer see an obstacle coming before it is penalized. |
| `max_num_cnt` | int | contacts | 1 ... inf (0 or less is rejected) | 3 | Not used by TrajOpt; read only by TrajOpt IFOPT. |

**How `evaluator_type` is used by the TrajOpt collision terms:**

| `evaluator_type` | What is checked |
|---|---|
| `DISCRETE` | Each waypoint on its own. One term per waypoint, except fixed ones such as the start waypoint. Cheapest, but with a 10-waypoint seed it can miss an obstacle between waypoints. |
| `LVS_DISCRETE` | Each pair of neighbouring waypoints, with interpolated configurations in between spaced by at most `longest_valid_segment_length`. |
| `CONTINUOUS` | The volume swept between each pair of neighbouring waypoints, no subdivision. |
| `LVS_CONTINUOUS` | The swept volume, with each pair subdivided at `longest_valid_segment_length`. Safest, slowest. |
| `NONE` | Do not use. The term builder only special-cases `DISCRETE`, so `NONE` falls into the continuous branch and behaves like `LVS_CONTINUOUS` (swept volumes, subdivided at `longest_valid_segment_length`), not like "no checking". To turn collision off, set `enabled: false`. |

If TrajOpt succeeds but `DiscreteContactCheckTask` fails, the optimizer was looser than the checker
(see [Pipeline graph: TrajOptPipeline](#pipeline-graph-trajoptpipeline)). Raise the margin, and use
`LVS_DISCRETE` so that the configurations between the seed's waypoints are checked too.

#### Solver profile (`TrajOptOSQPSolverProfile`)

The solver profile holds the optimizer's own parameters (the trust-region loop) and chooses and configures the **QP solver** (the routine that solves the
convex subproblem of each iteration). A request overrides it with `trajopt_osqp_solver` (fields `opt_params`,
`settings`, `update_workspace`). The message exposes the OSQP settings a user would tune; it leaves
`linsys_solver`, `device`, `allocate_solution`, `profiler_level`, `rho_is_vec` and the `cg_*` settings at
Tesseract's values (backend and memory choices, not tuning). `opt_params` omits `log_results` and `log_dir`,
which make the server write files. The server checks the values the way OSQP does (for example `rho > 0`,
`0 < alpha < 2`, `max_iter > 0`) and rejects the request before planning.

##### Can Tesseract switch the QP solver?

**Not by configuration.** The TrajOpt library underneath (`trajopt_sco`) knows several QP solvers,
and its [README](https://github.com/tesseract-robotics/trajopt) lists them: BPMPD, Gurobi, OSQP (the
default) and qpOASES (the README of upstream `master`, which is newer than 0.35.0, also lists PIQP; the 0.35.0
source used here has no PIQP back end, so it is not available in this build). A build contains only the back ends
compiled in; a host build of this source has OSQP, BPMPD and qpOASES, and no Gurobi (it needs a
licence).

The README says you select one with the `TRAJOPT_CONVEX_SOLVER` environment variable. **That does not
work through Tesseract.** The variable is read only when the requested model type is `AUTO_SOLVER`,
and Tesseract's planner never asks for `AUTO_SOLVER`: it passes whatever its solver profile reports
(`pci->basic_info.convex_solver = solver_profile->getSolverType()`), and the only solver profile
Tesseract ships, `TrajOptOSQPSolverProfile`, always reports `OSQP`. The same holds for TrajOpt IFOPT,
whose `trajopt_sqp` library has an abstract `QPSolver` with a single implementation, `OSQPEigenSolver`.

##### Why OSQP has its own profile

The solver profile is the extension point for the solver choice. The base class `TrajOptSolverProfile`
has two virtual methods the planner calls: `getSolverType()` (which back end) and
`createSolverConfig()` (that back end's settings). Each back end has different settings (OSQP has its
own `settings` struct and `update_workspace`), so each gets its own subclass; only the trust-region
parameters (`opt_params`) are common. `TrajOptOSQPSolverProfile` is simply the one subclass that exists.

To use another solver you would need to (1) build `trajopt_sco` with that back end; (2) write a
`TrajOptSolverProfile` subclass whose `getSolverType()` returns, say, `ModelType::QPOASES`; (3) register
it under `TrajOptMotionPlannerTask` in `loadDefaultPlannerProfiles()` in place of the OSQP one and
rebuild; (4) if requests should select it, add a profile message and conversion (the OSQP profile has one,
`trajopt_osqp_solver`; the other solvers do not). I have not tried this
*(unverified)*. Note that the Gurobi, BPMPD and qpOASES model constructors take no configuration
argument, so for them only the solver type would matter, not `createSolverConfig()`.

##### `opt_params` (the trust-region SQP)

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `max_iter` | int | iterations | ~1 ... inf | 50 | Iteration limit per penalty round. |
| `trust_box_size` | float | rad (joint values) | ~> 0 ... inf | 0.1 | Initial trust region size. |
| `min_trust_box_size` | float | rad | ~> 0 ... inf | 1e-4 | Converged once the region shrinks below this. |
| `min_approx_improve` | float | cost units | ~0 ... inf | 1e-4 | Converged once the predicted improvement drops below this. |
| `min_approx_improve_frac` | float | fraction of the cost | ~0 ... inf | lowest double (off) | The same, as a fraction of the cost. |
| `improve_ratio_threshold` | float | - | ~0 ... 1 | 0.25 | Minimum real/predicted improvement to accept a step. |
| `trust_shrink_ratio` | float | - | ~> 0 ... 1 | 0.1 | Region scaling after a bad step. |
| `trust_expand_ratio` | float | - | ~1 ... inf | 1.5 | Region scaling after a good step. |
| `cnt_tolerance` | float | `coeff` × (m or rad) | ~0 ... inf | 1e-4 | A constraint counts as satisfied when its violation, **multiplied by the constraint's `coeff`**, is below this. With `coeff` 5 that is an error below 2e-5 (m or rad). |
| `initial_merit_error_coeff` | float | - | ~> 0 ... inf | 10 | Starting weight on constraint violations. |
| `merit_coeff_increase_ratio` | float | - | ~> 1 ... inf | 10 | Multiplier applied to a violated constraint's weight each penalty round. |
| `max_merit_coeff_increases` | float (a count) | penalty rounds | ~0 ... inf | 5 | Penalty rounds before giving up with `OPT_PENALTY_ITERATION_LIMIT`. |
| `inflate_constraints_individually` | bool | - | true, false | true | Inflate only the constraints that are violated. |
| `max_qp_solver_failures` | int | failures | ~0 ... inf | 3 | QP failures tolerated before `OPT_FAILED`. |
| `max_time` | float | s | ~> 0 ... inf | no limit (largest double) | Wall-clock limit, giving `OPT_TIME_LIMIT`. |
| `num_threads` | int | threads | ~0 ... inf | 0 | Above 1 uses the multi-threaded optimizer. |

##### `settings` (OSQP) and `update_workspace`

`settings` is [OSQP's own settings struct](https://osqp.org/docs/interfaces/solver_settings.html).
Tesseract starts from OSQP's defaults and overrides these (the request message takes `true` / `false` for the
0-or-1 fields, and its defaults are the values below on top of OSQP's):

| Field | Type | Unit | Min / max | Tesseract value | Effect |
|---|---|---|---|---|---|
| `eps_abs` | float | - | ~> 0 ... inf | 1e-4 | Absolute convergence tolerance of each QP. |
| `eps_rel` | float | - | ~> 0 ... inf | 1e-6 | Relative convergence tolerance. |
| `max_iter` | int | iterations | ~1 ... inf | 8192 | OSQP iteration limit per QP. |
| `polishing` | int (0 or 1) | - | 0, 1 | 1 | Refine the solution after OSQP converges. |
| `adaptive_rho` | int (0 or 1) | - | 0, 1 | 1 | Let OSQP adapt its step-size parameter. |
| `verbose` | int (0 or 1) | - | 0, 1 | 0 | Print solver output. |
| `check_dualgap` | int (0 or 1) | - | 0, 1 | 0 | Also test the duality gap when checking termination. |
| `update_workspace` | bool (profile field) | - | true, false | false | When true, update the existing OSQP workspace in place (implicitly warm-started) after a successfully solved QP instead of rebuilding it; with false, OSQP is only warm-started explicitly if `warm_starting` is on. |

**Reading a failure.** The server reports *"Failed to find valid solution: <status>"*:

| Status | Meaning | What to look at |
|---|---|---|
| `OPT_SCO_ITERATION_LIMIT` | `max_iter` reached. At the limit the run still counts as converged if every constraint is within `cnt_tolerance`, so seeing this status means constraints are still violated. | More `max_iter`, a better seed, looser tolerances. |
| `OPT_PENALTY_ITERATION_LIMIT` | Constraints are still violated after `max_merit_coeff_increases` penalty rounds. Usually the problem is infeasible. | An unreachable Cartesian target, a start or goal in collision, tolerances too tight. Fix the problem before raising the limit. |
| `OPT_TIME_LIMIT` | `max_time` exceeded. | Raise it, or reduce the problem. |
| `OPT_FAILED` | The QP solver failed more than `max_qp_solver_failures` times. | Badly scaled costs (very large coefficients), or OSQP settings. |

#### TrajOpt example

Only the fields that differ from the server's behaviour are written. It keeps the Cartesian target as a
constraint with a ±1 mm band, leaves rotation about the tool z free, turns the jerk cost off, and gives
the collision cost clearance and between-waypoint checking. The cost terms in the move profile are
disabled explicitly here for clarity; leaving the cost configs out has the same effect, but a cost config you send is enabled unless you say otherwise.

```yaml
profiles:
  TrajOptMotionPlannerTask:
    TRAJOPT_FREE_YAW:
      trajopt_default_move:
        cartesian_cost_config: {enabled: false}
        joint_cost_config: {enabled: false}
        cartesian_constraint_config:
          use_tolerance_override: true
          lower_tolerance: [-0.001, -0.001, -0.001, 0.0, 0.0, -3.14]
          upper_tolerance: [0.001, 0.001, 0.001, 0.0, 0.0, 3.14]
      trajopt_default_composite:
        smooth_jerks: false
        collision_constraint_config: {enabled: false}
        collision_cost_config:
          contact_manager_config: {default_margin: 0.02}
          collision_check_config:
            evaluator_type: LVS_DISCRETE
            longest_valid_segment_length: 0.05
          collision_coeff_data: {default_coefficient: 20.0}
```

The program, not just its moves, must carry the profile name for the composite profile to be found. The
revised client uses the name `DEFAULT` for both, so register this under `DEFAULT` to apply it.

#### Tuning recipes

| Symptom | Change |
|---|---|
| Plan fails in `DiscreteContactCheckTask` | Raise `default_margin` in the collision configs to at least the checker's, and use `LVS_DISCRETE`. |
| The path skims obstacles | Raise `default_margin` and `collision_coeff_data.default_coefficient`. |
| Ends in `OPT_PENALTY_ITERATION_LIMIT` | Treat it as an infeasible problem first (reachability, start waypoint in collision), then widen the Cartesian tolerance band. |
| The motion is jerky or takes detours | Keep the smoothing costs on; raise `velocity_coeff` to pull waypoints together. |
| One orientation axis does not matter | Open its tolerance band or set its `coeff` to 0. |
| Too slow | Fewer waypoints (`min_length` in `MinLengthTask`), `DISCRETE` instead of `LVS_*`, jerk cost off. |
| Collision between seed waypoints | `LVS_DISCRETE` or `LVS_CONTINUOUS`. |

---

### TrajOpt IFOPT

The same job as TrajOpt, built on the IFOPT optimization framework with its own trust-region SQP
(`trajopt_sqp`). It is used by `TrajOptIfoptPipeline` and `FreespaceIfoptPipeline`. The profiles look
alike, with the differences below. A request overrides them with `trajopt_ifopt_default_move`,
`trajopt_ifopt_default_composite` and `trajopt_ifopt_osqp_solver`. The move profile reuses the TrajOpt waypoint
config messages; its four configs are optional (omitted keeps the Tesseract default: costs disabled,
constraints enabled). The solver message has `opt_params` (`max_iterations` and `initial_trust_box_size`
here, where TrajOpt says `max_iter` and `trust_box_size`; no `num_threads`) and the same OSQP `settings`.

- **Move profile** (`TrajOptIfoptDefaultMoveProfile`). The same four configs (`cartesian_cost_config`,
  `cartesian_constraint_config`, `joint_cost_config`, `joint_constraint_config`) with the same fields,
  types, units and defaults as TrajOpt, costs disabled and constraints enabled.
- **Composite profile** (`TrajOptIfoptDefaultCompositeProfile`). `collision_cost_config` and
  `collision_constraint_config` (the same structure as in TrajOpt, both enabled), then
  `smooth_velocities` (**true**), `smooth_accelerations` (**false**), `smooth_jerks` (**false**) and
  their `*_coeff`. There is no `avoid_singularity`. Defaults differ from TrajOpt, where all three
  smoothing costs are on. Collision costs are applied as hinge costs and smoothing as squared costs.
- **`max_num_cnt`** (int, contacts, default 3, must be positive) matters only here. IFOPT needs a fixed
  number of constraints, so each collision term keeps only the worst `max_num_cnt` link pairs per
  waypoint.
- **Solver profile** (`TrajOptIfoptOSQPSolverProfile`). `opt_params` is a `trajopt_sqp::SQPParameters`
  with the same defaults, units and meanings as TrajOpt's `opt_params` table, except that the iteration
  limit is `max_iterations` (50) and the initial region is `initial_trust_box_size` (0.1 rad); there is
  no `num_threads`. `qp_settings` holds the OSQP settings, defaulted by `trajopt_sqp::OSQPEigenSolver`.
  The QP solver cannot be switched either (see
  [Can Tesseract switch the QP solver?](#can-tesseract-switch-the-qp-solver)).

I did not read the IFOPT collision evaluators, so the TrajOpt evaluator-type table above may not apply
to it one to one.

---

### Descartes

Descartes picks one joint configuration (one IK solution) per Cartesian waypoint, minimizing total
joint-space travel. It plans nothing between waypoints.

#### How Descartes runs

1. **Candidates per Cartesian waypoint.** The target pose is optionally rotated about an axis of the
   tool (the *pose sampler*). Each pose goes through IK, which gives several joint solutions (a UR has
   up to 8 per pose). Solutions outside the joint limits, and, if `enable_collision` is on, those in
   collision, are dropped. A constrained joint waypoint is a single fixed candidate. Unconstrained joint
   waypoints are skipped and interpolated afterwards.
2. **Graph.** Candidates for consecutive waypoints are connected. The edge cost is the Euclidean
   distance between the two joint configurations. The number of edges between two waypoints is the
   product of their candidate counts, so doubling the samples quadruples the work.
3. **Search.** The `LadderGraphSolver` finds the cheapest chain. The result is globally optimal *over
   the sampled candidates*, which is why Descartes is good at choosing among IK solutions (elbow up or
   down, wrist flip) along a whole path rather than greedily at each step.
4. **Output.** One joint configuration per waypoint, nothing in between. It is not smooth and not time
   parameterized, so Descartes is followed by interpolation or TrajOpt.

With only a start and one goal there is nothing to optimize beyond picking the IK solution nearest the
start. With the revised client's start-plus-one-target program that makes Descartes a (useful)
IK-branch selector, not a planner.

Failures are reported as *"Failed to build graph"* (typically a waypoint with no valid candidate, or an
exception during the build) or *"Failed to find valid solution"* (no connected chain). In the logs,
*"Descartes vertex failure: No IK solutions were found"* means the pose is unreachable, and *"All IK
solutions found were in collision or invalid"* means every candidate was filtered.

##### Which config acts at which stage

A request can override all of these profile fields (see [What a request can set](#what-a-request-can-set)); the table shows where each one acts.

| Stage | Fields | What it changes |
|---|---|---|
| 1. Pose sampling | `target_pose_fixed`, `target_pose_sample_axis`, `target_pose_sample_resolution`, `target_pose_sample_min`, `target_pose_sample_max` | How many tool poses are tried per waypoint (rotations about the tool axis) |
| 2. Inverse kinematics | `manipulator_ik_solver`, `use_redundant_joint_solutions` | How many joint candidates each pose gives |
| 3. Node check | `enable_collision`, `allow_collision`, `vertex_contact_manager_config`, `vertex_collision_check_config` | Which candidates are deleted (or only made more expensive, with `allow_collision`) |
| 4. Link check | `enable_edge_collision`, `edge_contact_manager_config`, `edge_collision_check_config` | Which links are deleted. Off by default |
| 5. Search | solver profile `num_threads` | Speed of building the graph; the answer does not change |

Stages 1 and 2 decide how big the graph is, stage 3 and 4 decide what is allowed in it, and the search
itself has no tuning knob.

#### Move profile (`DescartesDefaultMoveProfile`)

A request overrides it with `descartes_default_move_float` and `descartes_default_move_double` (see
[Float and double](#solver-profile-descartesladdergraphsolverprofile)). `vertex_contact_manager_config` and
`edge_contact_manager_config` are optional: omitted keeps the default margin of 0 shown below.

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `target_pose_fixed` | bool | - | true, false | true | `true`: use the waypoint pose as given. `false`: rotate it about `target_pose_sample_axis`. |
| `target_pose_sample_axis` | list of 3 floats | - (direction in the **tool frame**) | non-zero vector (~) | (0, 0, 1) | Axis to rotate about (the pose is multiplied by an `AngleAxis`). Z for a symmetric tool such as a torch or a drill. |
| `target_pose_sample_resolution` | float | rad | ~> 0 ... 2π | π/2 | Angle step between samples. |
| `target_pose_sample_min` | float | rad | ~-π ... π | −π | Start of the angle range. |
| `target_pose_sample_max` | float | rad | ~`min` ... π | π/2 | End of the angle range. With the defaults the samples are −π, −π/2, 0, π/2: four poses. The maximum is π minus the resolution so that −π and π are not both sampled; keep that relationship if you change the resolution. |
| `manipulator_ik_solver` | string | - | an IK plugin of the group; empty = group default | empty | Overrides the IK solver for this waypoint, for example `URInvKin`. |
| `allow_collision` | bool | - | true, false | false | If true, collisions do not reject a candidate or an edge; they raise its cost according to the distance to the nearest collision. Useful when a later planner (TrajOpt) will fix them. |
| `enable_collision` | bool | - | true, false | true | Check each candidate for collision. |
| `vertex_contact_manager_config`, `vertex_collision_check_config` | struct | - | see [Collision settings](#collision-settings) | margin 0, defaults | Settings for the candidate check. For a single configuration, the contact manager config (margin, allowed collisions) is what matters in practice. |
| `enable_edge_collision` | bool | - | true, false | **false** | Check the motion between candidates of neighbouring waypoints. Off by default, so by default only the candidates are collision-checked and the path between them is not. |
| `edge_contact_manager_config`, `edge_collision_check_config` | struct | - | see [Collision settings](#collision-settings) | margin 0, defaults | Settings for the edge check. An edge is checked as a 2-waypoint trajectory, so `DISCRETE` tests just its two ends; use `LVS_DISCRETE` or `LVS_CONTINUOUS` for the check to mean anything. |
| `use_redundant_joint_solutions` | bool | - | true, false | false | Add copies of every solution shifted by ±2π on joints that can turn more than a full revolution, so the path can choose a different wrap-around (as I read it). Multiplies the candidates. |
| `debug` | bool | - | true, false | false | Log collision details. |

The candidate count per waypoint is (poses sampled) × (IK solutions) × (copies from redundant
solutions). A resolution of 0.1 rad over a full turn is 63 poses, so up to about 500 candidates and
about 250 000 edges between two waypoints. Keep the sampling as coarse as the task allows.

#### Solver profile (`DescartesLadderGraphSolverProfile`)

A request overrides it with `descartes_ladder_graph_solver_float` and `descartes_ladder_graph_solver_double`.

| Field | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|
| `num_threads` | int | threads | ~1 ... inf | 1 | Threads used when building the graph. Raise it for large graphs. |

**Float and double.** The two variants are different profile types, and a request sets each with its own
`ProfilePoly` field. A name that should apply to every Descartes pipeline needs **both** fields (the
shipped YAML writes them with a YAML anchor). The `float` Descartes planner (`DescartesFMotionPlannerTaskFactory`) is used by
`DescartesFPipeline`, `DescartesFNPCPipeline`, `CartesianPipeline` and all eight Raster pipelines (the
passes of every one through `CartesianTask`, plus the extra whole-program step of the four `Global` ones);
the `double` planner only by `DescartesDPipeline` and `DescartesDNPCPipeline`. The server registers its
default Descartes move profile only for `double`. The two planners look profiles up by different profile
types, so the `float` planner never finds a registered `double` profile and builds its own default;
with unchanged defaults the two behave the same, but editing the server's registered Descartes default
changes the `double` pipelines only. `NPC` means "no post check": those
pipelines skip `DiscreteContactCheckTask`.

---

### Simple planner

The Simple planner is an **interpolator**: it fills the space between waypoints with intermediate
waypoints. No collision check, no optimization. It exists to produce seeds, in two places:

- **`MinLengthTask`** builds its own fixed-size profile internally (`subdivisions = ceil(min_length / (n − 1))`
  steps per segment). The seed density for TrajOpt and OMPL is therefore set by `min_length` (default
  10), **not** by the Simple planner profiles.
- **`SimpleMotionPlannerTask`**, the first step of the Raster pipelines, reads the
  `SimpleMotionPlannerTask` namespace; the server default is `SimplePlannerLVSNoIKMoveProfile`.

Seven move-profile classes exist, built from three choices: **LVS** (step count from how far the target
is) or **FixedSize** (a fixed step count); with IK or **NoIK** (uses only the joint seed stored on a
Cartesian waypoint); plain or **Assign** (every intermediate waypoint gets the target's joint values,
so only the poses of a `LINEAR` move vary). A `LINEAR` move also interpolates the tool pose along a
straight line; a `FREESPACE` move produces unconstrained joint waypoints. A request overrides them with
one `ProfilePoly` field per class: `simple_fixed_size`, `simple_fixed_size_assign`,
`simple_fixed_size_assign_no_ik` (fields `freespace_steps`, `linear_steps`) and `simple_lvs`,
`simple_lvs_assign`, `simple_lvs_assign_no_ik`, `simple_lvs_no_ik` (the length and step fields). A profile
name selects **one** class: the planner looks the name up as a `SimplePlannerMoveProfile`, so two classes
under one name are rejected.

| Field | Classes | Type | Unit | Min / max | Default | Effect |
|---|---|---|---|---|---|---|
| `state_longest_valid_segment_length` | LVS | float | rad | ~> 0 ... inf | 5° (0.0873) | Largest joint-space distance between successive waypoints. |
| `translation_longest_valid_segment_length` | LVS | float | m | ~> 0 ... inf | 0.1 | Largest tool translation between successive waypoints. |
| `rotation_longest_valid_segment_length` | LVS | float | rad | ~> 0 ... inf | 5° (0.0873) | Largest tool rotation between successive waypoints. |
| `min_steps`, `max_steps` | LVS | int | steps | ~1 ... inf (`min_steps <= max_steps`) | 1, no limit | Bounds on the step count. The count is the largest of the three limits' counts, clamped to these. |
| `freespace_steps`, `linear_steps` | FixedSize | int | steps | ~1 ... inf | 10, 10 | Steps per `FREESPACE` or `LINEAR` segment. |

---

### What a request can set

A request overrides a profile by putting it in `goal.request.profiles`. **Every profile in this guide has
a message**, so every step of every pipeline can be tuned from the client. The revised client fills
`profiles` from its `profiles_file` parameter (the installed `config/planner_profiles.yaml` in the
launch file; empty sends nothing). The file has the shape of the `ProfileDictionary` message:
`profiles: <namespace>: <name>: <ProfilePoly field>: <message fields>`.

| Step | Namespace | `ProfilePoly` field(s) | Looked up by |
|---|---|---|---|
| OMPL | `OMPLMotionPlannerTask` | `ompl_real_vector_move` | move |
| TrajOpt | `TrajOptMotionPlannerTask` | `trajopt_default_move` | move |
| | | `trajopt_default_composite`, `trajopt_osqp_solver` | program |
| TrajOpt IFOPT | `TrajOptIfoptMotionPlannerTask` | `trajopt_ifopt_default_move` | move |
| | | `trajopt_ifopt_default_composite`, `trajopt_ifopt_osqp_solver` | program |
| Descartes | `DescartesMotionPlannerTask` | `descartes_default_move_float`, `descartes_default_move_double` | move |
| | | `descartes_ladder_graph_solver_float`, `descartes_ladder_graph_solver_double` | program |
| Simple | `SimpleMotionPlannerTask` | `simple_fixed_size`, `simple_fixed_size_assign`, `simple_fixed_size_assign_no_ik`, `simple_lvs`, `simple_lvs_assign`, `simple_lvs_assign_no_ik`, `simple_lvs_no_ik` | move |
| `MinLengthTask` | `MinLengthTask` | `min_length` | program |
| `DiscreteContactCheckTask` | `DiscreteContactCheckTask` | `contact_check` | program |
| `IterativeSplineParameterizationTask` | `IterativeSplineParameterizationTask` | `iterative_spline_composite` | program |
| | | `iterative_spline_move` | move |

Each `ProfileEntry` holds exactly one `ProfilePoly` alternative. To change two profile types of one
planner (say the TrajOpt move and composite profiles), write two entries with the same name.

**What happens to what you send**

- The built-in program has moves named `DEFAULT` (a linear target `LINEAR`) and a program named
  `DEFAULT`, so only the entries named `DEFAULT` change its plans. Entries with other names do nothing
  unless a program (from a program file) names them.
- An entry replaces the server's entry of the same namespace, profile type and name. Everything else keeps
  the server's registered profile, which is the Tesseract default.
- The server logs `Applied N request-specific profile override(s): <namespace>/<name> ...` for every
  request that carries profiles.
- Each profile is validated when the request arrives, before planning. A rejected value fails the
  request with the entry named, for example *"Failed to apply request-specific profile overrides:
  TrajOptMotionPlannerTask/DEFAULT: the maximum number of iterations must be positive"*.

**What you get if you send nothing.** With an empty `profiles_file`, or a file without an entry for a
step, that step runs the Tesseract default: the server registers a default-constructed Tesseract profile
under `DEFAULT` for each step (the Descartes `float` profiles and solver profiles are not registered), and
a step that finds no entry builds the same default itself. For OMPL
that is two `RRTConnect` planners in parallel with a 5 s planning time, up to 10 solutions and
`optimize: true`. The one exception to "registered equals built-in" is the iterative spline *move*
profile, which Tesseract has no default for: the server registers one with scaling factors 1.0, which
changes nothing until the composite profile is lowered.

**Traps**

- **Lower both iterative spline profiles** to slow the arm (see
  [IterativeSplineParameterizationTask](#iterativesplineparameterizationtask)).
- **Descartes needs both `_float` and `_double`** for a name that should apply to every Descartes
  pipeline; `CartesianPipeline` reads the float ones and `DescartesDPipeline` the double ones.
- **Simple planner: one class per name.**
- **Sending a cost config enables it** (`trajopt_default_move`, `trajopt_ifopt_default_move`): leave the
  config out to keep the cost off.
- A profile for a step the chosen pipeline does not run does nothing, and no error is raised.

The repository's `config/planner_profiles.yaml` in `revised_planning_client_py` is a worked example of
this shape, with the fields written out. It has a `DEFAULT` entry for the TrajOpt solver, TrajOpt IFOPT,
Descartes, the Simple planner, the contact check and the iterative spline steps (all Tesseract defaults),
none for `MinLengthTask` or the TrajOpt move and composite profiles, and some named examples
(`FREESPACE_TABLE`, `TRAJOPT_TUNED` and others). **Its OMPL `DEFAULT` is not the Tesseract default:**
`max_solutions` is 20 and the second `rrt_connect` has `range: 0.5`, so with the stock launch file OMPL
does not run the profile this guide describes as the default.

To add another profile type, add a message under `tesseract_planning_profile_msgs`, a `ProfilePoly` field
for it and the conversion in `tesseract_planning_conversions`, with a test that the message at its
defaults equals the Tesseract default.
