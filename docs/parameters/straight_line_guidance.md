# Straight Line Guidance Parameters

Default Config
```yaml
straight_line_guidance:
  ros__parameters:
    control:
      frequency: 20.0
      kd: ''
      ki: '{0.0, 0.0, 0.0}'
      kp: ''
      law: ''
      max_force: 5.0
      max_torque: 2.0
    guidance:
      align_heading: false
      k: 8.0
      lam: 0.01
      psi_ref_deg: 0.0
      sigma: 1.0
      use_vessel_pos: true
      v_d: 0.0
    vessel:
      beam: ''
      draft: ''
      length: ''

```

## guidance.lam

Path regularisation, much smaller than 1. Read when a line is set


* Type: `double`

* Default Value: 0.01

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## guidance.k

Steepness of the speed ramp. Read when a line is set


* Type: `double`

* Default Value: 8.0

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## guidance.v_d

Desired speed along the line, negative to go back (m/s)


* Type: `double`

* Default Value: 0.0

## guidance.psi_ref_deg

Heading reference (deg), unless align_heading is set


* Type: `double`

* Default Value: 0.0

## guidance.sigma

Speed ramp: 0 for a step, 1 for a smooth start and stop


* Type: `int`

* Default Value: 1

*Constraints:*
 - one of the specified values: [0, 1]

*Additional Constraints:*



## guidance.align_heading

Point the vessel along the line


* Type: `bool`

* Default Value: false

## guidance.use_vessel_pos

Start the line at the vessel's position. Read when a line is set


* Type: `bool`

* Default Value: true

## vessel.length

Length of the vessel in the controller's model (m)


* Type: `double`

* Read only: True

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## vessel.beam

Width of the vessel in the controller's model (m)


* Type: `double`

* Read only: True

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## vessel.draft

Draft of the vessel in the controller's model (m)


* Type: `double`

* Read only: True

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## control.law

Tracking controller


* Type: `string`

* Read only: True

*Constraints:*
 - one of the specified values: ['feedback_linearization', 'body_frame_pid']

*Additional Constraints:*



## control.kp

Proportional gains for [surge, sway, yaw]


* Type: `double_array`


*Constraints:*
 - length must be equal to 3
 - each element of array must be greater than or equal to 0.0

*Additional Constraints:*



## control.kd

Derivative gains for [surge, sway, yaw]


* Type: `double_array`


*Constraints:*
 - length must be equal to 3
 - each element of array must be greater than or equal to 0.0

*Additional Constraints:*



## control.ki

Integral gains for [surge, sway, yaw]; body_frame_pid only


* Type: `double_array`

* Default Value: {0.0, 0.0, 0.0}

*Constraints:*
 - length must be equal to 3
 - each element of array must be greater than or equal to 0.0

*Additional Constraints:*



## control.frequency

Rate of the control loop (Hz)


* Type: `double`

* Default Value: 20.0
* Read only: True

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## control.max_force

Largest force in surge and in sway (N)


* Type: `double`

* Default Value: 5.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## control.max_torque

Largest torque in yaw (Nm)


* Type: `double`

* Default Value: 2.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



