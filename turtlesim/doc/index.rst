turtlesim
=========

``turtlesim`` is a small 2D simulator made for teaching ROS 2.
It draws turtles in a window, and each turtle is driven through ROS 2 topics, services, actions and parameters.
The `ROS 2 beginner tutorials <https://docs.ros.org/en/rolling/Get-Started/Introducing-Turtlesim/Introducing-Turtlesim.html>`_ use it to introduce nodes, topics, services, parameters, actions and launch files.
Its interfaces are defined in `turtlesim_msgs <https://docs.ros.org/en/rolling/p/turtlesim_msgs/>`_.

.. code-block:: console

   $ sudo apt install ros-rolling-turtlesim
   $ ros2 run turtlesim turtlesim_node

In a second terminal, drive the turtle with the arrow keys:

.. code-block:: console

   $ ros2 run turtlesim turtle_teleop_key

.. image:: images/turtlesim.png
   :alt: the turtlesim window with a turtle and its trail
   :width: 300

Follow :doc:`tutorials` to use every interface of ``turtlesim`` step by step.

.. toctree::
   :maxdepth: 2

   self
   tutorials
   Package information </standards>

1. Executables
--------------

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Executable
     - Description
   * - :ref:`turtlesim_node`
     - The simulator: a window with one turtle, ``turtle1``, and the interfaces to drive it and spawn more turtles.
   * - :ref:`turtle_teleop_key`
     - Drives ``turtle1`` with the arrow keys, and rotates it to absolute orientations with the ``RotateAbsolute`` action.
   * - :ref:`draw_square`
     - Resets the simulator and drives ``turtle1`` along a square.
   * - :ref:`mimic`
     - Makes a turtle copy the movements of another one.

.. _turtlesim_node:

1.1 turtlesim_node
^^^^^^^^^^^^^^^^^^

Opens the turtlesim window and spawns ``turtle1`` in its center.
The node is named ``turtlesim``.
Each turtle has its own topics, services and action, under its name; the services to spawn, kill and reset turtles are global.

**Parameters**

* ``background_r``, ``background_g``, ``background_b`` (integer, 0 to 255, default: 69, 86, 255): color of the background.
  They can be changed at runtime.
* ``holonomic`` (bool, default: ``false``): if ``true``, the turtles also move sideways, with ``linear.y`` of the velocity command.

**Subscribed topics**, for each turtle:

* ``<turtle>/cmd_vel`` (``geometry_msgs/msg/Twist``): velocity of the turtle, ``linear.x`` in m/s and ``angular.z`` in rad/s.
  The turtle stops 1 second after the last command.

**Published topics**, for each turtle, at about 62 Hz:

* ``<turtle>/pose`` (``turtlesim_msgs/msg/Pose``): position, orientation and velocities of the turtle.
* ``<turtle>/color_sensor`` (``turtlesim_msgs/msg/Color``): color under the turtle: its trail, or the background.

The topics are reliable, with a history of 7 messages.

**Services**

* ``spawn`` (``turtlesim_msgs/srv/Spawn``): spawns a turtle at a position.
  Without a name, it is named ``turtle<N>``; the response gives the name, empty if a turtle with that name already exists.
* ``kill`` (``turtlesim_msgs/srv/Kill``): removes a turtle.
* ``clear`` (``std_srvs/srv/Empty``): erases the trails.
* ``reset`` (``std_srvs/srv/Empty``): removes all the turtles, erases the trails and spawns ``turtle1`` in the center.
* ``<turtle>/set_pen`` (``turtlesim_msgs/srv/SetPen``): color and width of the trail, or no trail with ``off: 1``.
* ``<turtle>/teleport_absolute`` (``turtlesim_msgs/srv/TeleportAbsolute``): moves the turtle to a position and orientation.
* ``<turtle>/teleport_relative`` (``turtlesim_msgs/srv/TeleportRelative``): turns the turtle, then moves it forward.

**Action servers**

* ``<turtle>/rotate_absolute`` (``turtlesim_msgs/action/RotateAbsolute``): rotates the turtle to an orientation, at 1 rad/s.
  The feedback is the remaining angle.
  A velocity command, or a new goal, aborts the current goal.

.. _turtle_teleop_key:

1.2 turtle_teleop_key
^^^^^^^^^^^^^^^^^^^^^

Reads the keyboard of its terminal, which must have the focus, and drives ``turtle1``.
Each arrow key sends one velocity command, so the turtle moves for 1 second.
The node is named ``teleop_turtle``.

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Key
     - Action
   * - ↑ / ↓
     - Move forward / backward.
   * - ← / →
     - Turn left / right.
   * - ``e`` ``r`` ``t`` / ``d`` ``g`` / ``c`` ``v`` ``b``
     - Rotate to an absolute orientation: the direction of the key from ``f``.
       ``g`` is 0 (right), ``r`` is π/2 (up), ``d`` is π (left) and ``v`` is -π/2 (down).
   * - ``f``
     - Cancel the rotation.
   * - ``q``
     - Quit.

**Parameters**

* ``scale_linear`` (double, default: 2.0): linear velocity of the arrow keys, in m/s.
* ``scale_angular`` (double, default: 2.0): angular velocity of the arrow keys, in rad/s.

**Published topics**

* ``turtle1/cmd_vel`` (``geometry_msgs/msg/Twist``)

**Action clients**

* ``turtle1/rotate_absolute`` (``turtlesim_msgs/action/RotateAbsolute``)

.. _draw_square:

1.3 draw_square
^^^^^^^^^^^^^^^

Resets the simulator, then drives ``turtle1`` along a square of 2 m, forever: forward at 1 m/s, then a turn of 90 degrees at 0.4 rad/s.
It logs each goal.
The node is named ``draw_square``.

**Subscribed topics**

* ``turtle1/pose`` (``turtlesim_msgs/msg/Pose``)

**Published topics**

* ``turtle1/cmd_vel`` (``geometry_msgs/msg/Twist``)

**Service clients**

* ``reset`` (``std_srvs/srv/Empty``)

.. _mimic:

1.4 mimic
^^^^^^^^^

Copies the linear and angular velocity of a turtle to the velocity command of another turtle, so that it repeats its movements.
Remap its topics to the turtles to use.
The node is named ``turtle_mimic``.

**Subscribed topics**

* ``input/pose`` (``turtlesim_msgs/msg/Pose``): pose of the turtle to copy.

**Published topics**

* ``output/cmd_vel`` (``geometry_msgs/msg/Twist``): velocity command of the turtle that copies.

2. Launch files
---------------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Launch file
     - Description
   * - ``multisim.launch.py``
     - Two simulators, in the namespaces ``turtlesim1`` and ``turtlesim2``.
       See :ref:`mimic_tutorial`.

3. Coordinates
--------------

* The window is 500x500 pixels, and 11.09x11.09 m: a turtle image is 1 m.
* The origin is the bottom left corner, x goes right and y goes up.
* ``turtle1`` starts in the center, at x=5.544445, y=5.544445.
* The orientation ``theta`` is in radians, from -π to π, counterclockwise: 0 points right and π/2 points up.
* A turtle that reaches a wall stops there, and the simulator logs ``Oh no! I hit the wall!``.
* Each turtle gets a random image, from the ROS 2 distributions.
