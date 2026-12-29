# Simulator Parameters

Default Config
```yaml
simulator:
  ros__parameters:
    body_frame_id: base_link_ned
    command_timeout: 0.5
    dt: 0.01
    hull:
      beam: ''
      draft: ''
      gm_phi: 0.02
      gm_theta: 0.02
      length: ''
    initial_conditions:
      position:
        x: 0.0
        y: 0.0
        yaw: 0.0
      velocity:
        surge: 0.0
        sway: 0.0
        yaw_rate: 0.0
    layout:
      <thrusters>:
        angle: 0.0
        deadband: 0.0
        frame_id: ''
        gain: 1.0
        limit: 0.0
        position: ''
        type: ''
    tf_prefix: ''
    thrusters: ''
    world_frame_id: world

```

## dt

Time step of the simulation and period of its output (s)


* Type: `double`

* Default Value: 0.01
* Read only: True

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## world_frame_id

Frame in which the vessel moves


* Type: `string`

* Default Value: "world"

## body_frame_id

Frame of the vessel, without tf_prefix


* Type: `string`

* Default Value: "base_link_ned"

## tf_prefix

Prefix for the vessel's frames, usually its name


* Type: `string`

* Default Value: ""

## initial_conditions.position.x

Start position north (m)


* Type: `double`

* Default Value: 0.0

## initial_conditions.position.y

Start position east (m)


* Type: `double`

* Default Value: 0.0

## initial_conditions.position.yaw

Start heading (rad)


* Type: `double`

* Default Value: 0.0

## initial_conditions.velocity.surge

Start speed forwards (m/s)


* Type: `double`

* Default Value: 0.0

## initial_conditions.velocity.sway

Start speed towards starboard (m/s)


* Type: `double`

* Default Value: 0.0

## initial_conditions.velocity.yaw_rate

Start turn rate (rad/s)


* Type: `double`

* Default Value: 0.0

## hull.length

Length of the hull (m)


* Type: `double`

* Read only: True

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## hull.beam

Width of the hull (m)


* Type: `double`

* Read only: True

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## hull.draft

Draft of the hull (m)


* Type: `double`

* Read only: True

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## hull.gm_phi

Metacentric height in roll (m)


* Type: `double`

* Default Value: 0.02
* Read only: True

## hull.gm_theta

Metacentric height in pitch (m)


* Type: `double`

* Default Value: 0.02
* Read only: True

## command_timeout

A thruster stops when it gets no command for this long, as on the real vessels (s)


* Type: `double`

* Default Value: 0.5

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## thrusters

Names of the thrusters on the vessel. Each needs an entry in layout, and listens to thruster/<name>/command


* Type: `string_array`

* Read only: True

*Constraints:*
 - parameter is not empty
 - contains no duplicates

*Additional Constraints:*



## layout.<thrusters>.type

azimuth can push in any direction in the horizontal plane, fixed only along angle


* Type: `string`

* Read only: True

*Constraints:*
 - one of the specified values: ['azimuth', 'fixed']

*Additional Constraints:*



## layout.<thrusters>.position

True position, [x, y, z] in the body frame (m)


* Type: `double_array`

* Read only: True

*Constraints:*
 - length must be equal to 3

*Additional Constraints:*



## layout.<thrusters>.angle

True direction of a fixed thruster, from the bow towards starboard (rad)


* Type: `double`

* Default Value: 0.0
* Read only: True

## layout.<thrusters>.frame_id

Frame of the thruster, without tf_prefix


* Type: `string`

* Read only: True

## layout.<thrusters>.limit

Commands are limited to this in x and in y, 0.0 for no limit


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## layout.<thrusters>.deadband

Commands smaller than this produce no force


* Type: `double`

* Default Value: 0.0

*Constraints:*
 - greater than or equal to 0.0

*Additional Constraints:*



## layout.<thrusters>.gain

Force per unit of command, after limit and deadband


* Type: `double`

* Default Value: 1.0
