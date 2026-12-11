# 6. Driving Isaac Sim from Claude Code (MCP)

**Optional.** Nothing in the navigation stack needs this. It lets an AI assistant (Claude Code)
control a running Isaac Sim through the **Model Context Protocol** (MCP): open a scene, press
Play/Stop, read the logs, inspect prims, run Python inside Isaac, capture camera images. It was
used to develop and test this project, e.g. to open `factory_dog.usda`, play it and check the
logs without touching the GUI.

It uses the open-source **isaacsim-mcp-server** (https://github.com/whats2000/isaacsim-mcp-server,
tested at commit `00e16bb`, with Isaac Sim 6.0). It has two halves:

```
 Claude Code ──stdio──▶ MCP server (run_mcp_server.sh) ──TCP localhost:8766──▶ extension inside Isaac Sim
```

1. an **extension inside Isaac Sim** (`isaac.sim.mcp_extension`) that listens on `localhost:8766`;
   it's loaded when Isaac is started with the repo's launcher script.
2. the **MCP server** that Claude Code starts and talks to; it forwards the calls to the extension.

## One-time setup

```bash
cd ~
git clone https://github.com/whats2000/isaacsim-mcp-server
cd isaacsim-mcp-server
./scripts/setup_python_env.sh                # creates .venv (needs `uv`: https://docs.astral.sh/uv/)
```

Register the MCP server with Claude Code. Use `-s user` so it works from any folder (without it,
it only works when Claude Code is started from the folder you ran the command in):

```bash
claude mcp add -s user isaac-sim ~/isaacsim-mcp-server/scripts/run_mcp_server.sh
claude mcp list                               # isaac-sim: ... - ✔ Connected (once Isaac is running)
```

## Every time: start Isaac Sim with the extension

Start Isaac **with this launcher** instead of `isaac-sim.sh`. It loads the MCP extension. Isaac is
installed at `~/isaac_sim`, but the launcher looks in `~/isaacsim` by default, so point it there:

```bash
ISAACSIM_ROOT=$HOME/isaac_sim ~/isaacsim-mcp-server/scripts/run_isaac_sim.sh
```

Note the **space** before `~/isaacsim-mcp-server/...` (one line, variable first). Or set it
permanently:

```bash
echo 'export ISAACSIM_ROOT=$HOME/isaac_sim' >> ~/.bashrc
```

Ready when the terminal prints:

```
Isaac Sim MCP server started on localhost:8766
```

Then start Claude Code (`claude`) and ask it to work with Isaac, e.g.
*"open ~/tts_robot/jetracer/factory_dog.usda in Isaac, press play and check the logs for errors"*.
The isaac-sim tools (`get_scene_info`, `play_simulation`, `stop_simulation`, `get_isaac_logs`,
`execute_script`, `capture_image`, …) are then available to it.

The Isaac started this way is a normal Isaac Sim. You can run the whole navigation stack
against it as in [03_RUN_CAR.md](03_RUN_CAR.md) / [04_RUN_DOG.md](04_RUN_DOG.md) (ROS domain 0
unless you set `ROS_DOMAIN_ID` before launching it).

## Things that tripped us up

| Symptom | Cause / fix |
|---|---|
| `launcher for engine 'physx' not found at: /home/<you>/isaacsim/isaac-sim.sh` | `ISAACSIM_ROOT` not set **for that command**. `ISAACSIM_ROOT=...` alone on its own line doesn't reach the script; use `export`, or put it in front of the command on the same line. |
| `claude mcp list` doesn't show `isaac-sim` | It was added without `-s user` in another folder. Re-add with `-s user`. |
| isaac-sim tools fail / time out | Isaac isn't running, or was started with `isaac-sim.sh` (no extension). Start it with `run_isaac_sim.sh`. |
| A scene opened via MCP shows the robot not moving in USD queries | During Play, physics writes poses to Fabric, not USD. Read positions through PhysX (`omni.physx.get_physx_interface().get_rigidbody_transformation(path)`). |
| Use **PhysX**, not Newton | `run_isaac_sim.sh --newton` exists, but joint drives don't converge on Newton; the robots here need PhysX (the default). |
