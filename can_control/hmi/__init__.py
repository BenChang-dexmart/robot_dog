"""Operator HMI: 3D URDF view, live posing of one joint at a time, research pages.

Phase 1 (prototype.py): layouts and mock data. Phase 2 (app.py): ROS 2 client of the running driver
(ros_bridge.py) or a simulated driver (sim_source.py, MOCK). Nothing here opens a CAN socket, starts a driver
or sets a TX policy; every Enable(true) and motor command goes through live.LiveController.
Design notes: docs/design/2026-10-01_hmi_design_note.md, docs/design/2026-10-01_hmi_phase2_note.md
"""
