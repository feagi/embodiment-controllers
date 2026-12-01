# MuJoCo Pencil Balancer

Two base motors drive a five-bar linkage with a cup at its tip. A pencil stands in the cup, and the brain keeps it upright by moving the cup under it.

![overview](media/overview.png)

## FEAGI I/O

| I/O | What |
|---|---|
| Positional servo output, 2 devices | Left and right base motors (±1.2 rad) |
| Servo encoder position / velocity | The two base motors |
| Vision, 2 cameras | `cam_left`, `cam_right`, about 90° apart, facing the pencil |

There is no IMU on the pencil, matching the real rig. To score or reward balance, use the `pencil` body's tilt.

## Run

With FEAGI running (see [../README.md](../README.md)), from `simulators/mujoco`:

```bash
python controller.py \
  --ip 127.0.0.1 --port 8000 \
  --feagi-zmq-motor-port 5564 --feagi-zmq-registration-port 30001 --feagi-zmq-sensory-port 5558 \
  --feagi-zmq-connection-timeout-ms 5000 --feagi-zmq-registration-retries 10 \
  --feagi-zmq-heartbeat-interval-s 5.0 --feagi-http-timeout-s 30.0 \
  --model_xml pencil_balancer/pencil_balancer.xml \
  --agent_id "<your agent id>" --auth-token-b64 "<token>"
```

Keep `mujoco_feagi_mappings.json` next to the XML.

## Differences from the real rig

- The cameras send RGB frames. The real rig uses event cameras.
- Camera height, distance and field of view are estimates. To change them, edit the z of `camera_left_mount` / `camera_right_mount` and the cameras' `fovy`.
