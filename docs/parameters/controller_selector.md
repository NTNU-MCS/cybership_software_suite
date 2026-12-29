# Controller Selector Parameters

Default Config
```yaml
controller_selector:
  ros__parameters:
    controllers: '{position_controller, velocity_controller}'
    initial: control/force/command/position
    topics: '{control/force/command/position, control/force/command/velocity}'

```

## controllers

Names of the controllers to manage, which are lifecycle nodes


* Type: `string_array`

* Default Value: {"position_controller", "velocity_controller"}
* Read only: True

*Constraints:*
 - parameter is not empty

*Additional Constraints:*



## topics

Topic on which each controller publishes its force, in the order of controllers


* Type: `string_array`

* Default Value: {"control/force/command/position", "control/force/command/velocity"}
* Read only: True

*Constraints:*
 - parameter is not empty

*Additional Constraints:*



## initial

Topic selected at startup


* Type: `string`

* Default Value: "control/force/command/position"
* Read only: True

