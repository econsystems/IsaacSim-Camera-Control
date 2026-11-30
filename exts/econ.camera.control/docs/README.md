# e-con Camera Control

One control window for every e-con camera in an Isaac Sim stage (menu **e-con Cameras**).

- Finds e-con cameras in the stage by themselves and gives each unit its own ROS 2 namespace.
- Publishes the camera twin's ROS 2 outputs with a per-sensor, per-output selection.
- Simulated sensor outputs: RAW images with gain and noise, rectified IR stereo pairs with
  `camera_info`, colour images through a simple ISP, and pseudo depth (Isaac Sim's simulated
  stereo depth with the camera's own geometry).
- IR dot projector on/off with one checkbox.

Supported camera: e-con NetraVis6L_USB. Add it with the `econ.netravis.menu` extension
(<https://github.com/econsystems/NetraVis-IsaacSim-Camera>).

Requirements: NVIDIA Isaac Sim 6.0.1 or 6.2.0 on Linux. For ROS 2 publishing Isaac Sim's bundled
ROS 2 libraries are used; viewing the topics needs ROS 2 Humble or Jazzy.

Full documentation: <https://github.com/econsystems/IsaacSim-Camera-Control>
