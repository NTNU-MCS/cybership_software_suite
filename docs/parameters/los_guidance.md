# Los Guidance Parameters

Default Config
```yaml
los_guidance:
  ros__parameters:
    arrival_radius: 0.3
    desired_speed: 0.3
    heading_gain: 1.0
    lookahead: 1.4

```

## desired_speed

Speed along the path (m/s)


* Type: `double`

* Default Value: 0.3

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## lookahead

Distance along the path to the point the vessel steers for (m)


* Type: `double`

* Default Value: 1.4

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## heading_gain

Turn rate per heading error (1/s)


* Type: `double`

* Default Value: 1.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## arrival_radius

Distance to the last waypoint at which the goal is reached (m)


* Type: `double`

* Default Value: 0.3

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



