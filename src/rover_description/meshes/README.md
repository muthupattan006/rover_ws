# `rover_description/meshes`

Place your existing STL meshes from `remote/rover_bot/meshes/` here:
- Chassis STL
- Rocker / bogie STLs
- 6 wheel STLs
- `pycam.STL`
- `lidar.STL` (decorative only — CAC 2027 wall-free nav uses Orbbec Gemini E)

Then reference them in your URDF as:
`package://rover_description/meshes/<filename>.STL`
