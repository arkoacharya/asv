"""ROS-free core of pixhawk_tools: no rclpy and no pymavlink imports in this package.

    ids        MAVLink identities of everything on the link (C-018) and enums we read
    streams    the message plan: which messages the Jetson asks for, at what rate, and why
    params     the ArduPilot link baseline, parameter names by firmware generation, checks
    link       rate and loss meters, FCU reboot detection, link state
    override   the override handshake: choosing a channel that moves nothing, the verdict
    report     check results with levels (PASS / WARN / FAIL) shared by probe and monitor
"""
