# Vehicle control and safety states

Map-assisted pursuit generates bounded steering. The longitudinal loop is PI, the proportional–integral subset of PID, with anti-windup. ACC uses tracked lead gap, closing speed and configured time headway. Fresh relevant estimates drive TTC and stopping-distance checks. Emergency braking commands full brake with zero throttle when the emergency condition holds. Positive throttle and brake are mutually exclusive in the validated controller.

```mermaid
flowchart TD
  O["Evaluate exact-frame health, freshness and relevant corridor evidence"] --> H{"Observation healthy?"}
  H -->|No| M["CAUTION, then DEGRADED or SAFE_STOP under timeout rules"]
  H -->|Yes| B{"Emergency condition or hold active?"}
  B -->|Yes| A["EMERGENCY_BRAKING"]
  B -->|No| U{"Unresolved corridor candidate?"}
  U -->|Yes| C["CAUTION"]
  U -->|No| L{"Fresh relevant lead?"}
  L -->|Yes| F["FOLLOWING"]
  L -->|No| R["CRUISE"]
  M --> N["Re-evaluate next tick"]
  A --> N
  C --> N
  F --> N
  R --> N
```

Unhealthy perception still preserves active emergency brake priority. Healthy recovery is evaluated on subsequent ticks and actuator slew limits still apply. Waypoints come from the CARLA map. Scenario actor ground truth is restricted to fixture setup and scoring. See [controller](../src/control/controller.py), [route pursuit](../src/control/route.py) and [validation and limitations](known_limitations.md).
