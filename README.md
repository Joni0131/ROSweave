- [ROSweave](#rosweave)
- [Origin](#origin)
- [Functionality](#functionality)
  - [WebServer](#webserver)
  - [OperationMode](#operationmode)
    - [Configurator](#configurator)
      - [Setup MicroRos](#setup-microros)
      - [Create Components](#create-components)
    - [Loop](#loop)
- [Extension](#extension)
  - [Desgin](#desgin)
  - [Webserver](#webserver-1)
  - [Component Class](#component-class)
  - [Generator](#generator)
- [MicroRos Agent](#microros-agent)

# ROSweave

ROSweave provides an in the field configuration of a esp32 micro-ros node with predefined connected components.

# Origin

During my work on my rospCar repository i realized that the software archticture only allwoed one static esp configuration. 
I came to the conclusion so that other people can use this software as well that I have to make the whole system more configurable.

With this repo I aim to address those problems and also so I can better continue on my actual project.

# Functionality

The esp has two operating modes, the webserver mode and the operation mode, this allows even in the field to adjust the configuration. 

## WebServer

The Webserver is using a SPIFFS to store the configuration in a json style format on the esp. During the creation of the json file the user can also see its content so theoratically even building a whole simulation of the esp and its interfaces could be achievable.

On this webserver the user is selecting the Hardware components that he wants to connect and on what pins they are connected.

It is also not possible to assign the same pin to multiple devices

## OperationMode

During the operation mode the system has the following states

### Configurator

During this step the filesystem is prepared and the configuration from the webserver is parsed.

#### Setup MicroRos

First the Background MicroRos components are setup.

#### Create Components

Based on the configuration generator functions are called to create objects of the component type.

#### Published and subscribed topics

Components use standard ROS 2 message types, so the topics can be consumed by Nav2, `robot_state_publisher`, and the usual ROS tools:

| Component | Direction | Topic | Type | Notes |
|---|---|---|---|---|
| Servo `SG90_180` | subscribe | `<name>_target` | `std_msgs/msg/Float64` | target angle in radians |
| Servo `SG90_360` | subscribe | `<name>_target` | `std_msgs/msg/Float64` | target angular velocity in rad/s |
| Servo | publish | `<name>_info` | `sensor_msgs/msg/JointState` | one joint; uses `config.jointName` and `config.frameId` |
| HC-SR04 | publish | `<name>_info` | `sensor_msgs/msg/Range` | uses `config.frameId`, `minRange`, `maxRange`, `variance`, and `fieldOfView` |
| N10 Lidar | publish | `/scan` (configurable) | `sensor_msgs/msg/LaserScan` | uses `config.topic`, `config.frameId`, `config.bins` (32-720), `rangeMin`, `rangeMax`; one scan per revolution |

`<name>` is the component name from the web UI. The servo joint name defaults to the component name; set `jointName` to the matching URDF joint (for example `front_left_steer_joint`). `frameId` defaults to `base_link`. The N10 topic defaults to `/scan`; rename it per scanner (for example `/scan_rear`) in the web UI when running more than one.

The HC-SR04 defaults are `minRange = 0.02 m`, `maxRange = 4.0 m`, `variance = 0.01 m^2`, and a 30 degree field of view. A missing echo publishes `maxRange`, which tells Nav2 "no obstacle" instead of "obstacle at zero".

#### Device definition (planned)

The configuration already carries per-component `frameId` and `jointName`, so sensor placement is expressed in the same frame tree as the robot model. The web UI preserves an optional top-level `robot` object, so a future upload step can add the robot geometry and sensor placement without changing the firmware contract.

### Loop

During the loop all publisher, subscriber and services are spinning with a set frequency, that is much faster than the frequency of the publishers. 

# Extension

Extending the code with more components is quite straight forward.

## Desgin

Decide what is necessary for your component. Does it need publisher, subscriber, services? What is their cycle time? What pins and pin capabilities are necessary.

## Webserver

Create a new component in the webserver that generates the config in the normal style.

## Component Class

Create a new component class that implements the initiator and the necessary callback functions.

## Generator

Implement a new function that parses the config and generates a instance of the new class.

# MicroRos Agent

For the other side of the MicroRos architecture I prepared and adjusted a podman container so the messages and services from the extra packages of the platformio are taken and available in the ros2 environment.

The firmware-side changes needed for interface/simulation compatibility are
recorded in [`docs/README.md`](docs/README.md).

