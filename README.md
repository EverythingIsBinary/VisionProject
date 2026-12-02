# Vision-Project
Vision is a project for Orbiter-2024 to launch a spacecraft from Earth to Moon and return to Earth. The spacecraft is the Kankoh Maru, a Single-Stage To Orbit (SSTO) vessel. GNC and vessel Lua scripts have been developed that so far enable launch to Earth orbit or to Moon orbit from a custom MFD.

The Kankoh Maru is based on the mesh, textures and animations developed by Orbiter contributor Buck Rogers. It is a Single-Stage to Orbit spacecraft. I have developed a Lua script for the vessel (KM16.lua) that implements the vessel physics such as mass, thrust, centre of gravity and moments of inertia. The main thruster has thrust vectoring in pitch and yaw and there is a separate RCS for attitude control. The KM thrust vectoring is controlled by a second order closed-loop control system with Proportional-Derivative (PD) control of pitch and yaw. The RCS is controlled by a phase-space bang-bang controller. Attitude is based on quaternion calculations to avoid Euler angle problems caused by gimbal lock.

Guidance and Navigation is provided by two separate Lua scripts (VIGS16_Earth.lua and VIGS16_Moon.lua)
