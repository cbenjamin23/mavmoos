# ArduPlane control

Select `vehicle_profile=arduplane` with the `arduplane_control` startup provider. It groups stock-helm guidance, native modes, bounded Guided actions and verified runway execution behind one vehicle-control owner. The conventional `plane` model runs in owned local SITL. The FC owns flight stabilization, throttle and airspeed. The baseline flight starts in qualified native Loiter. The lifecycle fixture additionally starts from a disarmed runway and exercises takeoff and landing through `iMAVLink`. [Firmware fixture](../../config/firmware/arduplane-4.6.3-plane.json) · [Native mission](../../missions/plane_sitl/README.md)

| Operator intent | MOOS request | Expected FC behavior |
| --- | --- | --- |
| Start helm navigation | `MAVMOOS_NAV_CONTROL=acquire` | From qualified airborne Loiter, ask for Guided 15 once. Wait for a new heartbeat confirming Guided and a fresh stock helm decision after the grant. |
| Hand control back | `MAVMOOS_NAV_CONTROL=release` | Retire queued guidance and request Loiter 12 once if the qualified FC still reports armed Guided. |
| Select native Loiter | `MAVMOOS_COMMAND=id=unique,action=loiter` | Relinquish an owned Guided grant or switch from qualified airborne RTL. The FC flies its own orbit. |
| Return | `MAVMOOS_COMMAND=id=unique,action=rtl` | Relinquish an owned Guided grant or switch from qualified airborne Loiter. The FC returns to a home orbit at 65 m above home. |
| Ground Manual | `MAVMOOS_COMMAND=id=unique,action=manual` | Recover from disarmed and stationary RTL or Loiter on the runway. |
| Arm or disarm | `MAVMOOS_COMMAND=id=unique,action=arm` or `action=disarm` | Send a non-forced command in stationary ground Manual. Arming requires selected FC prearm health. |
| Direct waypoint | `MAVMOOS_CONTROL_REQUEST=schema=1,id=unique,action=goto,strategy=guided,lat=…,lon=…,height=…` | Acquire from qualified Loiter, measure arrival in the admitted envelope and restore native Loiter. |
| Guided orbit | `MAVMOOS_CONTROL_REQUEST=schema=1,id=unique,action=hold,strategy=guided` | Fly a verified orbit at the current position and height. Optional `lat,lon` and `height` choose the center. |
| Relative course | `MAVMOOS_CONTROL_REQUEST=schema=1,id=unique,action=adjust_course,strategy=guided,delta=45` | From idle native Loiter, fly a bounded leg offset from the fresh measured ground track. |
| Relative altitude | `MAVMOOS_CONTROL_REQUEST=schema=1,id=unique,action=adjust_altitude,strategy=guided,delta=12` | From idle native Loiter, orbit the initial position while tracking the offset height above home. Complete on observed altitude change and restore Loiter. |
| Display home | `MAVMOOS_CONTROL_REQUEST=schema=1,id=unique,action=visualize_home` | Publish a marker from fresh selected HOME and the configured MOOS projection. |
| End direct control | `MAVMOOS_CONTROL_REQUEST=schema=1,id=unique,action=cancel,target=operation_id` | Retire the specific direct grant and request native Loiter. |
| Adjust airspeed | `MAVMOOS_COMMAND=id=unique,action=change_speed,delta=-4` or `action=reset_speed_min` | Remain in owned Guided. Send a bounded airspeed command and wait for a matching protocol receipt and measured airspeed. |
| Runway takeoff or landing | `MAVMOOS_MISSION_CONTROL=schema=1,id=unique,action=takeoff,verification_id=…,revision=…,content_id=…` or `action=land` | Execute the bound stored plan. Finish in airborne Loiter after takeoff or disarmed Manual after landing. |
| Release uncertain execution | `MAVMOOS_MISSION_CONTROL=schema=1,id=unique,action=release,target=operation_id` | Resolve a locally retained lease only after fresh safe native handback evidence. |

`MAVMOOS_COMMAND_RESULT` separates queue admission, local send and fresh FC mode. Use a new command ID for each operation. Native mode requests require a fresh, qualified autonomous state. A request already in the intended native mode returns `NO_OP`. Guided airspeed adjustment uses 15–28 m/s, with a maximum 8 m/s change per request. Relative changes start from the current helm airspeed target or the last confirmed operator adjustment. A new helm speed can replace that adjustment. For a direct waypoint or orbit, the first adjustment starts from the configured 22 m/s cruise setting.

Relative course accepts a signed 10–90° offset from the selected aircraft's current ground track and projects one point 300 m ahead. Relative altitude accepts a signed 5–25 m offset from the current home-relative height. The target must fit the ordinary Plane envelope. Both require idle native Loiter and establish a new bounded Guided operation, with an optional original timeout of 10–120 seconds. Arrival or the measured altitude change hands control back to native Loiter. An overlapping direct or stock-helm owner rejects the request. This interface adapts pArduBridge's `CHANGE_COURSE` and `CHANGE_ALTITUDE` to finite operations and the established point-target path. The native witness measures movement and altitude, while software tests fence a target encoded just before pilot takeover. Operator qualification · [pArduBridge command path](https://github.com/cbenjamin23/moos-ivp-uav-base/blob/e34a62ef49c2be42215a69c351850cbd85881486/src/pArduBridge/ArduBridge.cpp#L204-L223)

## Helm guidance

- `DESIRED_HEADING` sets the course over ground in degrees clockwise from true north via `MAV_CMD_GUIDED_CHANGE_HEADING`.
- `DESIRED_SPEED` sets an airspeed of 15–28 m/s via `MAV_CMD_GUIDED_CHANGE_SPEED`. Actual groundspeed also depends on the wind.
- `DESIRED_ALTITUDE` sets a height of 45–120 m above the flight controller's home via `MAV_CMD_GUIDED_CHANGE_ALTITUDE`. ArduPlane chooses the climb and descent rates. The observed aircraft must remain within 35–160 m above home.
- The ordinary helm state must be fresh `DRIVE` with `IVPHELM_ALLSTOP=clear`. The shared adapter binds the source and groups the three scalars by their original publication ages, publication span and acquisition boundary. The `ARRIVAL_GROUPED` label describes that evidence.

MAVMOOS sends these three Guided commands directly, following pArduBridge. It sends an update when the requested course, airspeed or height changes by at least 2°, 0.25 m/s or 1 m respectively, with at least half a second between updates to the same field. The bridge waits for one addressed flight-controller acknowledgement at a time. If a reply is missing, it retires the helm grant and requests Loiter. An acknowledgement is a command receipt. The SITL tests independently check the measured course, airspeed and height.

The bridge still checks a 300 m projection against the operating area to leave room for the aircraft to turn back. Geographic operator requests such as `goto` and `hold` use `MAV_CMD_DO_REPOSITION` and verify the controller's reported point. [Pinned ArduPlane Guided command handler](https://github.com/ArduPilot/ardupilot/blob/3fc7011a7d3dc047cbb17d8bd98ee94577d144c6/ArduPlane/GCS_Mavlink.cpp#L910-L1025)

## Stock helm tasks

Set `operation_helm_enabled=true` and `operation_helm_tasks=return,survey,voronoi` to expose the corresponding task requests. A mission can also configure `waypoint`. These operations select a configured stock behavior. The mission owns its waypoint, survey or partition geometry.

1. Start in qualified native Loiter with no other operation holding control.
2. Post `MAVMOOS_CONTROL_REQUEST=schema=1,id=unique,action=return,strategy=helm,timeout=55`. The selector publishes `MAVMOOS_HELM_OPERATION=return` and `MAVMOOS_OPERATION_RETURN_UPDATE=points=x,y` for the projected home route. Survey and Voronoi publish their own selector values for mission-defined routes.
3. Bind the behavior condition to `MAVMOOS_HELM_OPERATION` and configure `activeflag = MAVMOOS_HELM_TASK_READY=return` for the return behavior. Each other configured behavior uses its own action in the flag. `MAVMOOS_PLANE_HELM_TASK_STATUS` reports `acquire_ready=true` after a fresh exact flag from the configured `helm_source`.
4. Send a separate `MAVMOOS_NAV_CONTROL=acquire` while the flag is fresh. The original publication must follow the selector and be within two seconds at acquisition. The operation must still have the full native Guided acquisition window available. An early or stale acquire does not become a pending request. After acquisition, the ordinary adapter requires fresh `DRIVE`, clear all-stop and the complete stock scalar group.
5. Cancel with `MAVMOOS_CONTROL_REQUEST=schema=1,id=unique,action=cancel,target=task_id` or release navigation. Original timeout, changed home/observations or external mode takeover also retires the task. The bounded normal all-stop pause remains available within the task's original deadline.

The active flag confirms that the configured behavior produced an active objective after selection. The adapter checks the later helm outputs. The task deadline applies to acquisition, guidance and any pause between behaviors. The task retains exclusive access to Guided until it ends. [Native task configuration](../../tests/plane_native/task_behaviors.bhv) · [pHelmIvP activity transition](https://github.com/moos-ivp/moos-ivp/blob/023fb54e00692611ecee2cd6f1138d10eec2127e/ivp/src/lib_helmivp/BehaviorSet.cpp#L825-L838)

## Verified runway execution

Enable `control_mission_execution=true`, load `missions` and configure an owned `auto_recovery_directory` to use the runway commands. The input plan has six rows in order. They are home, `NAV_TAKEOFF`, `NAV_LOITER_UNLIM`, approach entry, final approach and `NAV_LAND`. The two approach rows are regular `NAV_WAYPOINT` commands at matching heights. They must provide 160–360 m of aligned approach before the final landing glide. The bridge checks geometry before upload and compares the complete stored plan after readback. Copy the verification ID, revision and content ID from `MAVMOOS_STORED_MISSION_PROOF` into the command. Upload is limited to disarmed, grounded Manual.

Takeoff selects mission item 1, observes the new FC cursor and then requests AUTO. The bridge confirms climb and progression to the hold item before handing back to Loiter. On 4.6.3, landing selects item 3 and observes the same independent cursor boundary before AUTO. The aircraft flies the verified entry and final approach to touchdown. This path retains `RTL_AUTOLAND=0`. The firmware rejects arming with a stored `DO_LAND_START` marker and that RTL setting. `MIS_RESTART=0` is verified for both cursor-based workflows. [Pinned pre-arm policy](https://github.com/ArduPilot/ardupilot/blob/3fc7011a7d3dc047cbb17d8bd98ee94577d144c6/ArduPlane/AP_Arming.cpp#L436-L449)

The 4.7.2 profile explicitly enables `plane_native_autoland=true` with runway execution enabled. It verifies the selected firmware release and revision, its arming and watchdog settings, and the native approach configuration. The bound runway must agree with the grounded arming heading. A landing request uses native AUTOLAND 26. The FC computes and flies its own base and final approach. The 4.6.3 AUTO landing and 4.7.2 AUTOLAND remain separate firmware cells. [Plane 4.7.2 fixture](../../config/firmware/arduplane-4.7.2-plane.json) · [Native AUTOLAND](https://ardupilot.org/plane/docs/mode_autoland.html)

A landing mode confirmation means the FC entered its approach. Completion requires fresh grounded motion evidence, a disarmed heartbeat and observed Manual after the handback. The authority marker persists if link loss, a wrong cursor, expiry or an unexpected mode prevents a confirmed handback. Mode and motion evidence are independent of command ACKs.

## Handback and loss

`MAVMOOS_PLANE_STATUS` reports airborne readiness and measured airspeed. `MAVMOOS_RUNTIME_STATUS` reports the firmware checks, Guided confirmation, guidance acknowledgements, direct waypoint readback and native handback. Use both statuses before sending an acquire.

A brief `NothingToDo` or `NoGoalBehavior` can pause helm input while the aircraft continues on its last course. The bridge requires acknowledged guidance, recent course and altitude observations within tolerance, and room to turn inside the operating area. Fresh helm input can resume within the configured window while ArduPlane stays in Guided. A longer outage, invalid input or unacknowledged command ends the grant. With a fresh armed Guided heartbeat, the bridge requests Loiter once. Link loss, unconfirmed handback or a restart into Guided stops the bridge heartbeat watched by the controller. ArduPlane then applies its own return-to-launch failsafe. Helm acquisition starts again with an explicit request from Loiter.

Pilot mode selection revokes the grant as soon as current FC mode is observed. The watched heartbeat continues across a healthy takeover. At this firmware pin, the watchdog can later enter RTL in FBWA if the actual link is lost. The direct fixture scopes the residual packet check to delivery outside Guided. A delayed UDP datagram already accepted by the OS carries neither an authority epoch nor an expiry on the wire. [Control coverage](../development/control-coverage.md)
