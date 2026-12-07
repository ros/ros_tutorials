turtlesim_msgs
==============

``turtlesim_msgs`` defines the messages, services and actions of `turtlesim <https://docs.ros.org/en/rolling/p/turtlesim/>`_.
They are in their own package so that other nodes can talk to ``turtlesim`` without depending on its executables.

.. code-block:: console

   $ sudo apt install ros-rolling-turtlesim-msgs
   $ ros2 interface package turtlesim_msgs

.. toctree::
   :maxdepth: 2

   self
   Message definitions </interfaces/message_definitions>
   Service definitions </interfaces/service_definitions>
   Action definitions </interfaces/action_definitions>
   Package information </standards>

All lengths are in meters, angles in radians and colors in 0 to 255.
The window is about 11.09 m wide, with ``(0, 0)`` at the bottom left; ``theta`` is 0 when the turtle looks to the right, and grows counterclockwise.

1. Messages
-----------

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Message
     - Topic
     - Description
   * - :doc:`Pose </interfaces/msg/Pose>`
     - ``/<turtle>/pose``
     - Position ``x`` and ``y``, heading ``theta`` in ``[-pi, pi]``, and the current ``linear_velocity`` and ``angular_velocity``.
   * - :doc:`Color </interfaces/msg/Color>`
     - ``/<turtle>/color_sensor``
     - Color ``r``, ``g``, ``b`` of the pixel under the turtle: the background, or a trail.

.. code-block:: console

   $ ros2 topic echo --once /turtle1/pose
   x: 5.544444561004639
   y: 5.544444561004639
   theta: 0.0
   linear_velocity: 0.0
   angular_velocity: 0.0

The turtles are driven with ``geometry_msgs/msg/Twist`` on ``/<turtle>/cmd_vel``, not with a message of this package.

2. Services
-----------

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Service
     - Server
     - Description
   * - :doc:`Spawn </interfaces/srv/Spawn>`
     - ``/spawn``
     - Adds a turtle at ``x``, ``y``, ``theta``.
       If ``name`` is empty, one is chosen (``turtle2``, ``turtle3``...).
       Returns the name, or an empty name if a turtle with that name already exists.
   * - :doc:`Kill </interfaces/srv/Kill>`
     - ``/kill``
     - Removes the turtle ``name``.
   * - :doc:`SetPen </interfaces/srv/SetPen>`
     - ``/<turtle>/set_pen``
     - Sets the color and ``width`` (in pixels) of the trail. ``off: 1`` stops drawing.
   * - :doc:`TeleportAbsolute </interfaces/srv/TeleportAbsolute>`
     - ``/<turtle>/teleport_absolute``
     - Moves the turtle to ``x``, ``y`` and turns it to ``theta``.
   * - :doc:`TeleportRelative </interfaces/srv/TeleportRelative>`
     - ``/<turtle>/teleport_relative``
     - Turns the turtle by ``angular``, then moves it ``linear`` forward.

Only ``Spawn`` has a response: the other services return an empty one.

.. code-block:: console

   $ ros2 service call /spawn turtlesim_msgs/srv/Spawn "{x: 2, y: 2, theta: 0.2, name: ''}"
   ...
   response:
   turtlesim_msgs.srv.Spawn_Response(name='turtle2')

.. note::

   YAML reads an unquoted ``off`` as ``false``. Quote the field on the command line:

   .. code-block:: console

      $ ros2 service call /turtle1/set_pen turtlesim_msgs/srv/SetPen "{r: 255, g: 0, b: 0, width: 5, 'off': 1}"

3. Actions
----------

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Action
     - Server
     - Description
   * - :doc:`RotateAbsolute </interfaces/action/RotateAbsolute>`
     - ``/<turtle>/rotate_absolute``
     - Turns the turtle to the heading ``theta``.
       The feedback ``remaining`` is the angle left to turn.
       The result ``delta`` is the start heading minus the final one: the angle turned, with the opposite sign.

.. code-block:: console

   $ ros2 action send_goal /turtle1/rotate_absolute turtlesim_msgs/action/RotateAbsolute "{theta: 1.57}"
   ...
   Result:
       delta: -1.5520000457763672

   Goal finished with status: SUCCEEDED

The `turtlesim tutorials <https://docs.ros.org/en/rolling/p/turtlesim/tutorials.html>`_ use every interface step by step.
