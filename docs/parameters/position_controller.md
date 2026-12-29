# Position Controller Parameters

Default Config
```yaml
position_controller:
  ros__parameters:
    autostart: true
    control:
      d_gain:
        vel: ''
        yaw: ''
      i_gain:
        pos: 0.0
        yaw: 0.0
      max_integral_error:
        pos: 1.0
        yaw: 1.4
      p_gain:
        pos: ''
        yaw: ''
      success_hold_time: 1.0
      tolerance:
        pos: 0.25
        yaw: 0.1
    dt: 0.05
    filter:
      delta: '{1.0, 1.0, 1.0}'
      omega: '{0.15, 0.15, 0.15}'
    metrics:
      interval: 1.0
      window_size: 200.0
    vessel:
      beam: ''
      draft: ''
      length: ''

```

## dt

Time step of the control loop (s)


* Type: `double`

* Default Value: 0.05

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## autostart

Activate the lifecycle node at startup. Otherwise it is only configured, and waits inactive


* Type: `bool`

* Default Value: true

## vessel.length

Length of the vessel in the controller's model (m)


* Type: `double`


*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## vessel.beam

Width of the vessel in the controller's model (m)


* Type: `double`


*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## vessel.draft

Draft of the vessel in the controller's model (m)


* Type: `double`


*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## control.p_gain.pos

Proportional gain on the position error


* Type: `double`


*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.p_gain.yaw

Proportional gain on the heading error


* Type: `double`


*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.i_gain.pos

Integral gain on the position error


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.i_gain.yaw

Integral gain on the heading error


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.d_gain.vel

Gain on the velocity error, the derivative gain of the position control


* Type: `double`


*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.d_gain.yaw

Gain on the turn rate error


* Type: `double`


*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.max_integral_error.pos

Largest integral of the position error (m s)


* Type: `double`

* Default Value: 1.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.max_integral_error.yaw

Largest integral of the heading error (rad s)


* Type: `double`

* Default Value: 1.4

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.tolerance.pos

Distance at which a goal counts as reached (m)


* Type: `double`

* Default Value: 0.25

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## control.tolerance.yaw

Heading error at which a goal counts as reached (rad)


* Type: `double`

* Default Value: 0.1

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## control.success_hold_time

Time the vessel must stay within tolerance before the goal succeeds (s)


* Type: `double`

* Default Value: 1.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## filter.omega

Natural frequency of the reference filter for [x, y, yaw] (rad/s), higher is faster


* Type: `double_array`

* Default Value: {0.15, 0.15, 0.15}

*Constraints:*
 - length must be equal to 3

*Additional Constraints:*



## filter.delta

Damping ratio of the reference filter for [x, y, yaw]. Below 1.0 the reference can pass the goal before it settles


* Type: `double_array`

* Default Value: {1.0, 1.0, 1.0}

*Constraints:*
 - length must be equal to 3
 - each element of array must be greater than or equal to 0.1

*Additional Constraints:*



## metrics.window_size

Number of samples in the tracking error statistics


* Type: `int`

* Default Value: 200

*Constraints:*
 - greater than 0

*Additional Constraints:*



## metrics.interval

Time between published statistics (s)


* Type: `double`

* Default Value: 1.0

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



