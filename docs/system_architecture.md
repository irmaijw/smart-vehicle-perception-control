# System architecture

CARLA owns simulated physics. One client claims the idle asynchronous Town01 world, scopes synchronous stepping and destroys its actors before restoring settings. Map waypoints and ego state support steering. Scripted target actors and instance annotations are evaluation references and do not supply obstacle states to the controller.

```mermaid
flowchart LR
  W["CARLA world and ego"] --> S["Sensors and bounded queues"]
  S --> F["YOLO, projection and fusion"]
  F --> T["Multi-object tracking"]
  T --> C["Longitudinal arbitration and waypoint steering"]
  W -->|"Ego state and map waypoints"| C
  C --> A["Ego throttle, brake and steer"]
  A --> W
  T --> D["Full-screen dashboard"]
  C --> D
  S -. "Saved input only" .-> X["Experimental Phase 7D occupancy"]
  W -. "Evaluation references only" .-> E["Offline scoring"]
  X -.-> E
```

## Acquisition and synchronization

```mermaid
flowchart LR
  A["Authoritative synchronous tick"] --> B["Register source frame and timestamp"]
  C["RGB, LiDAR, GNSS, IMU callbacks"] --> D["Owned samples in bounded frame buckets"]
  D --> E["Exact frame and timestamp join"]
  B --> E
  E --> F["Complete bundle or explicit missing/invalid fields"]
  F --> G["Detector, tracker and freshness checks"]
  F -.-> H["Optional recording and offline replay"]
  I["Collision callback"] --> J["Bounded event log"]
```

Callback arrival order can differ from frame order. A delayed sample cannot substitute for a different frame. See [sensor acquisition](../reports/phase_2_validation.json), [world lifecycle](../src/simulation/world_manager.py) and [exact-frame join](../src/sensors/synchronizer.py).
