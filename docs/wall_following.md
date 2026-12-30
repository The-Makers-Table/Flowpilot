# How the wall-following works

Code: `wall_follow_command()`, `nearest_wall()` and `wall_follow_loop()` in [`src/auto_navigate.py`](../src/auto_navigate.py).

## The idea

Keep one hand on the right-hand wall and keep walking. For the drone this becomes one sentence:

> Keep the nearest point of the wall 0.6 m away and at 3 o'clock.

## The failure that led to it

The first version measured the wall only straight to the right (±15°) and moved sideways to correct the distance. When the wall ended, the right-hand reading jumped to several metres, so the drone slid right to find it again, towards the corner it had just passed. That corner was on the diagonal, between the forward and right-hand cones, where the code did not look. In 9 of 20 simulated flights the propellers would have hit a wall, a door frame or furniture.

![Before and after the corner rule](images/corner_rule_before_after.png)

## The rule

Ten times a second, find the nearest point between 30° and 130° (0° is ahead, 90° is right). Call its distance *d* and its bearing *b*. Then add two motions at right angles to each other:

- **along the wall**, at a constant speed *v*, perpendicular to the direction of the point
- **towards the wall**, at a speed *c* = 0.8 (*d* − 0.6 m), limited to ±0.3 m/s

```text
forward  = v · sin b + c · cos b
right    = −v · cos b + c · sin b
yaw rate = 2.0 · (b − 90°)          limited to ±40 °/s
```

| Situation | Bearing *b* | What the equations do |
|---|---|---|
| Straight wall | 90° | `forward = v`, `right = c`, no yaw: plain wall following |
| Wall ends | more than 90° | The nearest point is now the corner. The motion swings right and the drone yaws right, so it circles the corner at 0.6 m |
| Obstacle on the front-right diagonal | less than 90° | It moves away and yaws left. The old version was blind here |

No separate corner manoeuvre is needed: a corner is the same rule applied to a single point. `CORNER` is a named state (*b* above 105°) only so that the drone slows from 0.35 to 0.25 m/s and the dashboard can show it.

**Check by hand.** Circling a corner of radius 0.6 m at 0.25 m/s needs a yaw rate of 0.25 / 0.6 = 0.42 rad/s, or 24 °/s. With a gain of 2.0 that takes a steady bearing error of 12°, well inside the 130° search limit.

## Two details that matter

- **Noise.** On a flat wall several 5° sectors are almost equally close, so the single nearest one jumps around. The bearing used is the middle of the run of sectors within 10 % of the minimum.
- **Why stop at 130°.** After a left turn, the wall just followed is behind the drone. Searching further back would mistake it for the new wall.

A wall ahead (closer than 0.85 m) is still handled by the `TURNING` state, a timed 90° left turn. Small errors in that turn are corrected afterwards by the yaw term.
