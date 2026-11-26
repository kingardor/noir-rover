# The day the Scout is back

Noir v2 was built without the robot. The app has run against the simulator, and the bridge has
run against a local ROS master with a stand-in Scout (`scripts/fake_scout_node.py`). Neither can
tell us how the real firmware behaves. This is the list of things to check the first time he is
switched on, in order. Start with the wheels off the floor for the motor-direction and stop checks. Lower him
onto a clear, level surface for tests that need traction or odometry.

## Before you start

1. `make doctor`. Everything above "The robot" should say OK.
2. `/etc/hosts` has `10.42.0.1 linaro-alip`. Without it no camera or sensor data arrives.
3. In `settings.json` (or Setup), `ros_ip` is this Mac's address on the robot's network
   (`ifconfig | grep 10.42.`). The default is `10.42.0.181`.

## Connect

4. `make run-scout`, open http://localhost:8012, go to Setup. The Robot link list should fill in
   from top to bottom: ROS environment, robot name, robot reachable, bridge, camera wheels and
   sensors. If it stops at a step, that step's sentence says what is wrong. "Reconnect" restarts
   the bridge, which is also how `/cmd_vel` is re-established after the robot restarts.

## Which way is which

5. **Turning.** Setup's last step turns him about 30° and asks which way he went. Answer it.
   The old code disagreed with itself about whether a positive turn is left or right; this
   check settles it and saves `turn_sign` and `roll_sign`. The result also says how he turned:
   `firmware` (the robot's own precise turn worked) or a fallback (`vio`, `imu`, `timed`). The
   firmware turn returned an error every time on the old build, so a fallback is expected.
6. **Forward and sideways.** In Drive, tap W, then D. Forward should be forward and D should
   slide him to his right. If either is wrong, stop and fix the mapping in `src/robot/scout.py`
   (the only place that knows the raw axes) before going further.

## Stopping

7. **Does he stop when commands stop?** Hold W, then close the browser tab. He should stop
   within about half a second: the bridge sends one zero when a held command expires.
8. **Does he stop if the bridge dies?** Wheels off the floor. Hold W and kill the bridge
   process (identify the bridge listener with `lsof -nP -iTCP:8011 -sTCP:LISTEN` first). What we know: the app restarts the bridge, and
   the bridge's first word to the wheels is one zero. Against the stand-in robot that zero
   arrived about 2 s after the kill. What we don't know: whether the real motor node stops by
   itself sooner. Time it. If he keeps rolling for those seconds, treat Boost as unsafe near
   stairs until a watchdog on the robot itself is in place.
9. **Does Stop cancel a precise move?** Ask him to drive forward two metres and press Stop
   halfway. Precise moves run in steps of at most 0.3 m with Stop checked between steps, and
   Stop also sends the firmware's zero action, so he should stop within one step.
10. **Does 0.4 s feel right?** Drive from a phone over Wi-Fi. If driving stutters, the phone's
    commands are arriving late; if he overshoots when you let go, the hold is too long. The
    value is `HOLD_S` in `src/contracts.py`. 0.1 s was tried on the old build and was jerky.

## Seeing and sensing

11. **Camera delay.** Film a clock next to the screen. Drive shows frames per second and the
    age of the picture; compare the age it reports with what the clock says.
12. **Range sensor.** Put him 0.2, 0.3 and 0.5 m from a wall and read "Ahead" in Drive. Forward
    is blocked inside the stop distance (0.30 m by default, in Setup). If the sensor reads long,
    raise the stop distance.
13. **Low light, floor level.** Ask "what do you see?" in the rooms he will actually patrol.
    The model was only tested on the simulator's drawn rooms and two drawings.
14. **Faces.** People → Introduce someone, five captures. Then walk out and back in. The match
    threshold (0.36) is a starting point for the new face model, not a tuned value.

## Missions

15. **Follow.** Start Follow and walk away slowly. The gains are the ones tuned on the old
    build with a different face detector; re-tune only if he hunts left and right.
16. **Patrol.** Missions lists the routes stored on the robot. Start one, stop it, start it
    again. Record a new route by driving it once by hand. During playback the firmware controls
    the motors. Check manual takeover and obstacle response independently of the app’s direct wheel limits.
17. **Go home** does not work on the Scout yet. The app has no way to find the real dock, so he
    answers "I can't find the dock." It works in the simulator, where the dock's position is known.

## Still unknown after this list

- Whether the robot's own speaker can play his voice (today the browser does).
- How long the battery lasts with the camera streaming all day.
