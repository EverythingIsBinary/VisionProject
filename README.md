# Vision Project
Vision is a project for Orbiter-2024 to launch a spacecraft from Earth to Moon and return to Earth. The spacecraft is the Kankoh Maru, a Single-Stage To Orbit (SSTO) vessel. GNC and vessel Lua scripts have been developed that so far enable launch to Earth orbit or to Moon orbit from a custom MFD.

The Kankoh Maru is based on the mesh, textures and animations developed by Orbiter contributor Buck Rogers. It is a Single-Stage to Orbit spacecraft. A Lua script for the vessel (KM16.lua) implements the vessel physics such as mass, thrust, centre of gravity and moments of inertia. The main thruster has thrust vectoring in pitch and yaw and there is a separate Reaction Control System (RCS) for attitude control. The KM thrust vectoring is controlled by a second order closed-loop control system with Proportional-Derivative (PD) control of pitch and yaw. The RCS is controlled by a phase-space bang-bang controller. Attitude is based on quaternion calculations to avoid Euler angle problems caused by gimbal lock.

Guidance and Navigation is provided by two separate Lua scripts (VIGS16_Earth.lua and VIGS16_Moon.lua). Both do the same job, but one for Moon launch , other from Earth. The script sets up an inertial frame work based on the launch heading, cross range and vertical up. The vessel is launched on an open loop pitched ascent profile, which gives way at a specified altitude to the Iterative Guidance System which uses a linear tangent law to determine a smooth pitch curve to bring the vessel to orbit at a pre-determined altitude and velocity leading to a circular orbit (100km above Moon, 185km above Earth). The vessel then switches to an Earth-North-Up (ENU) framework to place the vessel in a prograde-hold attitude.

Guidance is passed to the KM vessel script via a shared file. For ascent, the guidance is a vector derived from the desired pitch and yaw. The KM responds to this using its vectored thrust. Attitude guidance can also be implemented using the RCS. The guidance script passes target pitch, yaw and roll to the KM. The KM interprets these using quaternion maths to determine the error and calculate the vehicle x, y and z axis rotations required for the phase-space control system. During ascent, roll is held at zero by the RCS, and the prograde attitude is controlled in pitch, yaw and roll by the RCS.

A custom multi-function display (Orbiter MFD) was developed to give pilot controlled launch. The Flight Control System (FCS) MFD allows the pilot to select the guidance script for the launch scenario, start the launch script and monitor launch stages, attitude and altitude as the script runs.

## Future Development

- Extend FCS to set and display Mission-Elapsed Time (MET), perform manual burn, timed burn, set attitude.
- Develop: guidance for transfer from Earth orbit to Moon orbit.
- descent programme
- Moon landing programme
- transfer from Moon orbit to Earth
- re-entry programme
- Earth landing programme

## Development & AI Collaboration

This project was developed in collaboration with AI tools—specifically **Gemini**, **ChatGPT**, and **GitHub Copilot**—which assisted with code generation, troubleshooting, and structure. All architecture, logic, and final testing were reviewed and verified by the author.
