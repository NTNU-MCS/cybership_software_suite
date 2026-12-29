# Velocity Controller Parameters

Default Config
```yaml
velocity_controller:
  ros__parameters:
    autostart: true
    control:
      d_gain:
        surge: 0.0
        sway: 0.0
        yaw: 0.0
      filter_alpha: 0.1
      i_gain:
        surge: 0.0
        sway: 0.0
        yaw: 0.0
      i_max: 1.0
      p_gain:
        surge: ''
        sway: ''
        yaw: ''
    dt: 0.05
    metrics:
      interval: 1.0
      window_size: 50.0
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



## control.p_gain.surge

Proportional gain in surge


* Type: `double`


*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.p_gain.sway

Proportional gain in sway


* Type: `double`


*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.p_gain.yaw

Proportional gain in yaw


* Type: `double`


*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.i_gain.surge

Integral gain in surge


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.i_gain.sway

Integral gain in sway


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.i_gain.yaw

Integral gain in yaw


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.d_gain.surge

Derivative gain in surge


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.d_gain.sway

Derivative gain in sway


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.d_gain.yaw

Derivative gain in yaw


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.i_max

Largest integral of the velocity error, 0.0 turns integral action off


* Type: `double`

* Default Value: 1.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.filter_alpha

Smoothing of the derivatives, lower is smoother


* Type: `double`

* Default Value: 0.1

*Constraints:*
 - parameter must be within bounds [0.0, 1.0]

*Additional Constraints:*



## metrics.window_size

Number of samples in the tracking error statistics


* Type: `int`

* Default Value: 50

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



