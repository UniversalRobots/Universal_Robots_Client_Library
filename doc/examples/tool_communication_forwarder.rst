:github_url: https://github.com/UniversalRobots/Universal_Robots_Client_Library/blob/master/doc/examples/tool_communication_forwarder.rst

.. _tool_communication_forwarder_example:

Tool communication forwarder example
====================================

Universal Robots' tool connector provides an RS485 interface. With the `ToolComm Forwarder URCap
<https://github.com/UniversalRobots/Universal_Robots_ToolComm_Forwarder_URCap>`_ installed, the
robot makes this interface available on a TCP port (54321 by default). The
``urcl::ToolCommForwarder`` relays this TCP port to a local pseudo terminal, so that any serial /
Modbus RTU client on the remote PC can use the tool's RS485 interface like a local serial device.

Before running the example, make sure that

- the ToolComm Forwarder URCap is installed and running on the robot,
- the tool communication interface (baud rate, parity, stop bits, idle chars) and the tool voltage
  are configured according to your device, e.g. in the robot's installation, and
- the robot is powered on.

The example's source code can be found in `tool_communication_forwarder.cpp
<https://github.com/UniversalRobots/Universal_Robots_Client_Library/blob/master/examples/tool_communication_forwarder.cpp>`_.

Besides the robot's IP address and the number of seconds to run (``0`` runs until the example is
interrupted with Ctrl-C), it optionally takes the URCap's TCP port and the device name as
arguments:

.. literalinclude:: ../../examples/tool_communication_forwarder.cpp
   :language: c++
   :caption: examples/tool_communication_forwarder.cpp
   :linenos:
   :lineno-match:
   :start-at: uint16_t tcp_port = DEFAULT_TCP_PORT;
   :end-before: std::signal(SIGINT, signalHandler);

The forwarder creates the device synchronously in ``start()``. The connection to the robot is
established in the background and is re-established automatically if it drops:

.. literalinclude:: ../../examples/tool_communication_forwarder.cpp
   :language: c++
   :caption: examples/tool_communication_forwarder.cpp
   :linenos:
   :lineno-match:
   :start-at: urcl::ToolCommForwarder forwarder(
   :end-before: const auto start_time

While the example is running, ``/tmp/ttyUR`` can be used by any serial client. Data written to the
device while the forwarder is not connected to the robot is discarded. ``stop()`` closes the device
and removes the link again:

.. literalinclude:: ../../examples/tool_communication_forwarder.cpp
   :language: c++
   :caption: examples/tool_communication_forwarder.cpp
   :linenos:
   :lineno-match:
   :start-at: // Closes the device
   :end-at: return 0;

Only one forwarder can use a device at a time. While it is running, it holds a lock on
``<device_name>.lock``.
