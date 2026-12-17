# Public interface overview

## Navigation request

Action: `/guide/navigate`, type: `ai_interfaces/action/GuideToDestination`.
A request supplies a unique `request_id`, a destination ID (`A`–`D`), and `valid_until`.
The bridge checks readiness and resolves destination coordinates from its own map-bound file.
See the action definition for the exact Goal, Result and Feedback fields.

## Navigation state

Topic: `/robot/navigation_state`, type: `ai_interfaces/msg/NavigationState`.
Use a reliable, transient-local subscription and check both message freshness and
`ready_for_goal`. An old retained READY message is not permission to send another goal.
An accepted Action goal is not proof that physical navigation has started or completed.

## VR

The VR bridge serves WebSocket messages on the configured interface/port.
Map-relative and odometry-relative poses are different coordinate frames.
Respect the frame ID and origin of each message; do not silently substitute stale poses.
The supplied arena and destination coordinates are synthetic display examples.

## Recovery

Cancel using the Action/bridge recovery interfaces.
Recover terminal outcomes with the same request ID rather than replaying a navigation goal.
Unknown or unconfirmed outcomes remain blocked until reconciled.
A network reconnection alone does not prove that localization and sensors are ready.
