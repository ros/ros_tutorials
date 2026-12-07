Tutorials
=========

These steps use every interface of ``turtlesim``, with the ``ros2`` command line tools.
The `ROS 2 beginner tutorials <https://docs.ros.org/en/lyrical/Get-Started/Introducing-Turtlesim/Introducing-Turtlesim.html>`_ explain the concepts behind them.

Each step uses several terminals: source ROS 2 in each of them.

1. Installation
---------------

Install the package:

.. code-block:: console

   $ sudo apt install ros-lyrical-turtlesim

Or build it from source, in a workspace:

.. code-block:: console

   $ mkdir -p ~/turtlesim_ws/src && cd ~/turtlesim_ws/src
   $ git clone https://github.com/ros/ros_tutorials.git -b lyrical
   $ cd ~/turtlesim_ws
   $ rosdep install --from-paths src --ignore-src -y
   $ colcon build --packages-up-to turtlesim
   $ source install/setup.bash

2. Starting turtlesim
---------------------

Start the simulator:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node
   [INFO] [...] [turtlesim]: Starting turtlesim with node name /turtlesim
   [INFO] [...] [turtlesim]: Spawning turtle [turtle1] at x=[5.544445], y=[5.544445], theta=[0.000000]

A window opens with ``turtle1`` in its center.
In a second terminal, start the keyboard teleoperation:

.. code-block:: console

   $ ros2 run turtlesim turtle_teleop_key
   Reading from keyboard
   ---------------------------
   Use arrow keys to move the turtle.
   Use g|b|v|c|d|e|r|t keys to rotate to absolute orientations. 'f' to cancel a rotation.
   'q' to quit.

With this terminal focused, the arrow keys drive the turtle, which draws its trail.

.. image:: images/turtlesim.png
   :alt: the turtlesim window with a turtle and its trail
   :width: 300

Keep both running for the next steps.

3. Inspecting the node
----------------------

.. code-block:: console

   $ ros2 node list
   /teleop_turtle
   /turtlesim
   $ ros2 topic list -t
   /parameter_events [rcl_interfaces/msg/ParameterEvent]
   /rosout [rcl_interfaces/msg/Log]
   /turtle1/cmd_vel [geometry_msgs/msg/Twist]
   /turtle1/color_sensor [turtlesim_msgs/msg/Color]
   /turtle1/pose [turtlesim_msgs/msg/Pose]
   $ ros2 action list -t
   /turtle1/rotate_absolute [turtlesim_msgs/action/RotateAbsolute]

``ros2 service list -t`` shows the services of :ref:`turtlesim_node`, with the parameter services of each node.

4. Topics
---------

Print the pose of the turtle:

.. code-block:: console

   $ ros2 topic echo /turtle1/pose
   x: 5.544444561004639
   y: 5.544444561004639
   theta: 0.0
   linear_velocity: 0.0
   angular_velocity: 0.0
   ---

The pose is published at about 62 Hz.
Stop it with ``Ctrl+C``, and drive the turtle in a circle by publishing velocity commands:

.. code-block:: console

   $ ros2 topic pub --rate 1 /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0}, angular: {z: 1.8}}"

The turtle stops 1 second after the last command: stop the publisher with ``Ctrl+C`` and the turtle stops.
With ``--once`` instead of ``--rate 1``, it moves for 1 second.

``color_sensor`` gives the color of the trail under the turtle.
On its own trail, it is the color of the pen, (179, 184, 255) by default:

.. code-block:: console

   $ ros2 topic echo --once /turtle1/color_sensor
   r: 179
   g: 184
   b: 255
   ---

5. Services
-----------

Spawn a second turtle; without a name, it is named ``turtle2``:

.. code-block:: console

   $ ros2 service call /spawn turtlesim_msgs/srv/Spawn "{x: 2, y: 2, theta: 0.2, name: ''}"
   requester: making request: turtlesim_msgs.srv.Spawn_Request(x=2.0, y=2.0, theta=0.2, name='')

   response:
   turtlesim_msgs.srv.Spawn_Response(name='turtle2')

``turtle2`` has its own topics, services and action: ``/turtle2/cmd_vel``, ``/turtle2/pose``, etc.
Spawning a turtle with the name of an existing one returns an empty name, and ``turtlesim_node`` logs ``A turtle named [turtle2] already exists``.

Remove it:

.. code-block:: console

   $ ros2 service call /kill turtlesim_msgs/srv/Kill "{name: 'turtle2'}"

Change the pen of ``turtle1`` to a red line of 5 pixels, then drive the turtle to see it:

.. code-block:: console

   $ ros2 service call /turtle1/set_pen turtlesim_msgs/srv/SetPen "{r: 255, g: 0, b: 0, width: 5, 'off': 0}"

With ``'off': 1``, the turtle doesn't draw.

Teleport the turtle to x=1, y=1, pointing up, then 2 m forward:

.. code-block:: console

   $ ros2 service call /turtle1/teleport_absolute turtlesim_msgs/srv/TeleportAbsolute "{x: 1.0, y: 1.0, theta: 1.57}"
   $ ros2 service call /turtle1/teleport_relative turtlesim_msgs/srv/TeleportRelative "{linear: 2.0, angular: 0.0}"
   $ ros2 topic echo --once /turtle1/pose
   x: 1.0015925168991089
   y: 2.9999992847442627
   theta: 1.5700000524520874
   linear_velocity: 0.0
   angular_velocity: 0.0
   ---

The teleports also draw the trail.
A turtle sent outside the window stops at the wall, at 0 or 11.088889.

Erase the trails, or reset everything: the turtles, the trails and ``turtle1`` in the center:

.. code-block:: console

   $ ros2 service call /clear std_srvs/srv/Empty
   $ ros2 service call /reset std_srvs/srv/Empty

6. Parameters
-------------

.. code-block:: console

   $ ros2 param describe /turtlesim background_r
   Parameter name: background_r
     Type: integer
     Description: Red channel of the background color
     Constraints:
       Min value: 0
       Max value: 255
       Step: 1
   $ ros2 param set /turtlesim background_r 150
   Set parameter successful

The background changes at once.
Values out of range are rejected:

.. code-block:: console

   $ ros2 param set /turtlesim background_r 300
   Setting parameter failed: Parameter {background_r} doesn't comply with integer range.

The parameters can also be set when starting the node:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node --ros-args -p background_r:=150 -p background_g:=0 -p background_b:=0

With ``holonomic`` set to ``true``, the turtle also moves sideways, with ``linear.y``:

.. code-block:: console

   $ ros2 param set /turtlesim holonomic true
   $ ros2 topic pub --once /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {y: 1.0}}"

The turtle moves 1 m to its left, without turning.
With ``holonomic`` set to ``false``, the default, the same command does nothing.

7. Actions
----------

Rotate the turtle to π/2, pointing up, and print the feedback:

.. code-block:: console

   $ ros2 action send_goal /turtle1/rotate_absolute turtlesim_msgs/action/RotateAbsolute "{theta: 1.57}" --feedback
   Waiting for an action server to become available...
   Sending goal:
        theta: 1.57

   Goal accepted with ID: 7e79760012f24e04a4ac0ccfcd9c3398

   Feedback:
       remaining: 1.5700000524520874
   ...
   Feedback:
       remaining: 0.018000006675720215

   Result:
       delta: -1.5520000457763672

   Goal finished with status: SUCCEEDED

The turtle turns at 1 rad/s and stops within 0.02 rad of the goal.
The result ``delta`` is the start orientation minus the end orientation.

``turtle_teleop_key`` sends the same goals with the keys around ``f``: for example ``r`` rotates the turtle to π/2, and ``f`` cancels the rotation:

.. code-block:: text

   [INFO] [...] [turtlesim]: Rotation goal canceled

A velocity command during a rotation aborts the goal, for example with an arrow key:

.. code-block:: text

   [WARN] [...] [turtlesim]: Velocity command received during rotation goal. Aborting goal

and ``ros2 action send_goal`` ends with ``Goal finished with status: ABORTED``.

Stop ``turtlesim_node`` and ``turtle_teleop_key`` with ``Ctrl+C``, or ``q`` for the teleoperation.

8. Drawing a square
-------------------

Start ``turtlesim_node`` again, and ``draw_square`` in a second terminal:

.. code-block:: console

   $ ros2 run turtlesim turtlesim_node
   $ ros2 run turtlesim draw_square
   [INFO] [...] [draw_square]: New goal [7.544445 5.544445, 0.000000]
   [INFO] [...] [draw_square]: Reached goal
   [INFO] [...] [draw_square]: New goal [7.448444 5.544445, 1.570796]
   [INFO] [...] [draw_square]: Reached goal
   ...

``draw_square`` resets the simulator, then drives the turtle along a square of 2 m until it is stopped:

.. image:: images/draw_square.png
   :alt: the turtlesim window with turtle1 drawing a square
   :width: 300

.. _mimic_tutorial:

9. Two simulators and mimic
---------------------------

``multisim.launch.py`` starts two simulators, in the namespaces ``turtlesim1`` and ``turtlesim2``:

.. code-block:: console

   $ ros2 launch turtlesim multisim.launch.py
   $ ros2 node list
   /turtlesim1/turtlesim
   /turtlesim2/turtlesim

``mimic`` makes the turtle of ``turtlesim2`` copy the turtle of ``turtlesim1``: remap its input to the pose of the first turtle, and its output to the velocity command of the second one:

.. code-block:: console

   $ ros2 run turtlesim mimic --ros-args -r input/pose:=/turtlesim1/turtle1/pose -r output/cmd_vel:=/turtlesim2/turtle1/cmd_vel

Drive the first turtle, with ``turtle_teleop_key`` in its namespace:

.. code-block:: console

   $ ros2 run turtlesim turtle_teleop_key --ros-args -r __ns:=/turtlesim1

Both turtles move the same way, and have the same pose:

.. code-block:: console

   $ ros2 topic echo --once /turtlesim1/turtle1/pose
   x: 8.809348106384277
   y: 6.52747917175293
   theta: 0.3840000033378601
   ...
   $ ros2 topic echo --once /turtlesim2/turtle1/pose
   x: 8.809348106384277
   y: 6.52747917175293
   theta: 0.3840000033378601
   ...

The `launch tutorial <https://docs.ros.org/en/lyrical/Developer-Tools/Launch/Creating-Launch-Files.html>`_ starts the same nodes from a single launch file.

10. Known issues
----------------

* ``color_sensor`` gives (255, 255, 255) where there is no trail, instead of the background color.
* ``draw_square`` computes its first goal before the reset is done: if ``turtle1`` is not in the center when it starts, the turtle can't reach the goal and gets stuck against a wall.
* The ``Oh no! I hit the wall!`` warning prints the position with y going down, from the top of the window, instead of the coordinates of the turtle.
