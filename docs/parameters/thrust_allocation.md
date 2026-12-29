# Thrust Allocation Parameters

Default Config
```yaml
thrust_allocation:
  ros__parameters:
    allocator:
      gamma: 0.01
      mu: 0.1
      rho: 1.0
      type: ''
    autostart: true
    command_timeout: 0.5
    frequency: 20.0
    layout:
      <thrusters>:
        angle: 0.0
        desired_force: '{0.0, 0.0}'
        position: ''
        rate_limit: 0.1
        reference_angle: 0.0
        saturation_limit: 1.0
        type: ''
        weight: 1.0
    publish_zero_on_deactivate: true
    thrusters: ''

```

## frequency

Rate at which thruster commands are published (Hz)


* Type: `double`

* Default Value: 20.0

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## command_timeout

All thrusters are commanded to zero when no force arrives for this long, so forces must be sent faster than 2 Hz by default (s)


* Type: `double`

* Default Value: 0.5

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## autostart

Configure and activate the lifecycle node at startup


* Type: `bool`

* Default Value: true

## publish_zero_on_deactivate

Command zero force to all thrusters when the node is deactivated


* Type: `bool`

* Default Value: true

## allocator.type

Allocation method


* Type: `string`


*Constraints:*
 - one of the specified values: ['pseudo_inverse', 'minimum_magnitude_and_azimuth']

*Additional Constraints:*



## allocator.gamma

Steepest descent gain; minimum_magnitude_and_azimuth only


* Type: `double`

* Default Value: 0.01

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## allocator.mu

Maneuvering gradient gain, larger than gamma; minimum_magnitude_and_azimuth only


* Type: `double`

* Default Value: 0.1

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## allocator.rho

Safety gain that keeps thrusters within saturation_limit; minimum_magnitude_and_azimuth only


* Type: `double`

* Default Value: 1.0

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## thrusters

Names of the thrusters to use. Each needs an entry in layout, and is commanded on thruster/<name>/command


* Type: `string_array`


*Constraints:*
 - parameter is not empty
 - contains no duplicates

*Additional Constraints:*



## layout.<thrusters>.type

azimuth can push in any direction in the horizontal plane, fixed only along angle


* Type: `string`


*Constraints:*
 - one of the specified values: ['azimuth', 'fixed']

*Additional Constraints:*



## layout.<thrusters>.position

Position the allocation assumes, [x, y, z] in the body frame (m)


* Type: `double_array`


*Constraints:*
 - length must be equal to 3

*Additional Constraints:*



## layout.<thrusters>.angle

Direction of a fixed thruster, from the bow towards starboard (rad)


* Type: `double`

* Default Value: 0.0

## layout.<thrusters>.weight

Cost of using this thruster; higher means it is used less


* Type: `double`

* Default Value: 1.0

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## layout.<thrusters>.saturation_limit

Largest force (N); minimum_magnitude_and_azimuth only


* Type: `double`

* Default Value: 1.0

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## layout.<thrusters>.rate_limit

Largest change of force (N/s); minimum_magnitude_and_azimuth only


* Type: `double`

* Default Value: 0.1

*Constraints:*
 - greater than 0.0

*Additional Constraints:*



## layout.<thrusters>.reference_angle

Preferred direction of an azimuth thruster, from the bow towards starboard (rad); minimum_magnitude_and_azimuth only


* Type: `double`

* Default Value: 0.0

## layout.<thrusters>.desired_force

Preferred force [x, y] of an azimuth thruster (N); pseudo_inverse only


* Type: `double_array`

* Default Value: {0.0, 0.0}

*Constraints:*
 - length must be equal to 2

*Additional Constraints:*


