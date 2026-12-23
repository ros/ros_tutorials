^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package turtlesim_msgs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.11.5 (2026-12-23)
-------------------
* Remove ADD_LINTER_TESTS from generated-code lint on interface packages (`#212 <https://github.com/ros/ros_tutorials/issues/212>`_)
  rosidl_generate_interfaces(... ADD_LINTER_TESTS) makes the generator
  lint its own generated C/C++/Python message bindings (cpplint,
  cppcheck, uncrustify, mypy) as part of every colcon test run of this
  package. That check belongs to the generator test suite
  (ros2/rosidl rosidl_generator_tests), which exists to catch style
  regressions in the generator itself - it is not actionable from an
  interface package, since any failure here is a rosidl bug, not
  something this package can fix.
  On CI dashboards this shows up as a large, mostly-fixed chunk of test
  wall-clock time spent relinting generated code on every build,
  disproportionately so on Windows where each lint invocation is a
  separate subprocess spawn. See
  https://github.com/mjcarroll/ros-project-management/issues/19 for the
  measurements.
* Contributors: Michael Carroll

1.11.4 (2026-10-22)
-------------------
* Include missing dependency (`#206 <https://github.com/ros/ros_tutorials/issues/206>`_)
* Contributors: Alejandro Hernández Cordero

1.11.3 (2026-09-04)
-------------------

1.11.2 (2026-06-25)
-------------------

1.11.1 (2026-05-13)
-------------------

1.11.0 (2026-05-06)
-------------------

1.10.8 (2026-04-24)
-------------------

1.10.7 (2026-03-24)
-------------------

1.10.6 (2026-02-25)
-------------------

1.10.5 (2026-02-03)
-------------------

1.10.4 (2025-12-23)
-------------------

1.10.3 (2025-12-10)
-------------------
* fix: swap action and message file group names in CMakeLists.txt (`#186 <https://github.com/ros/ros_tutorials/issues/186>`_) (`#187 <https://github.com/ros/ros_tutorials/issues/187>`_)
* Contributors: mergify[bot]

1.10.2 (2025-10-03)
-------------------
* fix cmake deprecation (`#182 <https://github.com/ros/ros_tutorials/issues/182>`_)
* Contributors: mosfet80

1.10.1 (2025-05-26)
-------------------

1.10.0 (2025-04-25)
-------------------

1.9.2 (2024-07-09)
------------------
* Create turtlesim_msgs (`#169 <https://github.com/ros/ros_tutorials/issues/169>`_)
* Contributors: Alejandro Hernández Cordero
