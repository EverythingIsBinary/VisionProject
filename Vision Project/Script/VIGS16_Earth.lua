-- VIGS16_Earth.lua


-- Run from FCS MFD
-- Incorporates:
-- New ascent profile open loop pitchover to 80km, then initiate IGS. Still something of a big (60 deg) change in
-- pitch at handover to IGS. Added guidance freeze at end of IGS instead of allowing it to run to its end. This avoids big pitch swing
-- at end and the need for prograde function to make a big swing back. Now have smoother orbit insertion with a very
-- small effect on final orbit: 101.6 x 99.6km eccentricity 0.0005 (was 101.4 x 100km ecc 0.0004)

-- Changes made to ATTITUDE and RCS_STATE:
--     MANUAL = 0, -- controlled by pilot from keyboard
--     PITCH = 1, -- not used, but retained for future use
--     YAW = 2, -- not used, but retained for future use
--     ROLL = 3, -- not used, but retained for future use
--     AUTO = 4 -- controlled by guidance script (ASCENT and IGS keep roll at 0 using ATTITUDE.ZERO_ROLL,
--                  ATTITUDE.GUIDANCE and ATTITUDE.PROGRADE control pitch, yaw and roll )


-- VIGS16.lua

-- Guidance script for KM16.lua
-- Incorporates:
-- Main thruster level and attitude guidance in pitch and yaw as vector relative to launch frame of reference
-- RCS on/off and attitude guidance. Pitch, yaw and roll as angles relative to East-North-Up (ENU) frame of reference  used when in orbit)

-- Additions/modifications:
-- Allow pilot or guidance script to select frame of reference? As per REFSSMAT in Apollo Saturn.

local function VIGS16_Earth(should_stop)

    term.out("Launch to orbit ...")

    -- Open a log file for diagnostic tracking
    local logfile = assert(io.open("VIGS16_Earth_log.txt","w"))
    if not logfile then
        error("Cannot open VIGS16 log")
    end

    -- Helper to output text concurrently to both terminal and log file
    local function logline(s)
        term.out(s)
        logfile:write(s .. "\n")
    end


    -- ============================================================================
    --  Vessel & Environment Setup
    -- ============================================================================
    local v = vessel.get_focusinterface()
    if v == nil then
        term.out("Error: No vessel context available.")
        return
    end

    local ref = v:get_gravityref()
    local planet_radius = oapi.get_size(ref)

    -- ============================================================================
    --  Constants & Configuration
    -- ============================================================================
    local G_CONSTANT = 6.6743e-11       -- Universal Gravitation constant
    local body_mass = oapi.get_mass(ref) -- Planetary mass extracted from reference
    local mu = G_CONSTANT * body_mass   -- Standard gravitational parameter

    local Target = {
                    altitude = 185000,  -- 185 km target apogee
                    vr = 0.0,           -- Radial velocity for orbit    
                    vt =  math.sqrt(mu / (planet_radius + 185000))       -- Tangential velocity for orbit
    }

     logline(string.format(
            "radius %.4e, mu %.4e\n\n",
            planet_radius, mu))

    -- ============================================================================
    --  State Machine Definitions
    -- ============================================================================
    local STATE = {
        ASCENT = 1,
        IGS = 2,
        CIRCULARISE = 3,
        PARKING_ORBIT = 4,
        PITCH_RATE = 5,
        DONE = 7
    }
    local state = STATE.ASCENT

    -- ============================================================================
    --  RCS State Machine Definitions
    -- ============================================================================
    local RCS_STATE = {
        MANUAL = 0,
        PITCH = 1,
        YAW = 2,
        ROLL = 3,
        AUTO = 4 
        
    }


    -- =============================================================================
    -- Attitude state machine definitions
    -- ATTITUDE.GUIDANCE: KM follows the attitude target supplied by the guidance script.
    -- ATTITUDE.PROGRADE: KM calculates and maintains its own orbital prograde attitude.
    -- ATTITUDE.ZERO_ROLL: KM uses RCS to maintain 0 roll during main engine thrust vectoring of pitch and yaw
    -- =============================================================================
    local ATTITUDE = {
        GUIDANCE  = 0,
        PROGRADE  = 1,
        ZERO_ROLL = 2
}


    -- ============================================================================
    -- Guidance packet to send guidance commands and parameters to vessel
    -- ============================================================================
    local GuidanceCommand = {
        pitch      = 0.0,
        pitch_rate = 0.0,
        yaw        = 0.0,
        yaw_rate   = 0.0,
        roll_err   = 0.0,
        time       = 0.0,
        main_thruster = 0.0,
        target_body_vector_global = 
            {
                x = 0.0,
                y = 0.0, 
                z = 0.0
            },

        RCS_command = RCS_STATE.MANUAL,
        Attitude_command = ATTITUDE.GUIDANCE,

        target_quat =
            {
                w = 0.0,
                x = 0.0,
                y = 0.0,
                z = 0.0

            },

        target_pitch = 0.0,
        target_yaw = 0.0,
        target_roll = 0.0
                
    }

    -- ============================================================================
    -- Guidance variables and parameters
    -- ============================================================================
    local guidance_dt = 0.05           -- 20 Hz

    local next_guidance_time = oapi.get_simtime()

    local previous_cmd_pitch = 0.0

    local IGS_GuidanceState = {
    frozen = false
}

    ---------------------------------------------------------------------------
    -- Vector guidance reference frame
    ---------------------------------------------------------------------------

    local LaunchDownrange = nil
    local LaunchCrossrange = nil
    local VectorFrameInitialised = false


    ---------------------------------------------------------------------------
    -- Capture launch reference frame
    --
    -- Body axes:
    --   +Z = thrust axis
    --   +Y = launch downrange
    --   +X = launch crossrange
    ---------------------------------------------------------------------------

    local function initialise_vector_frame(v)

        if VectorFrameInitialised then
            return
        end

        local p0 = v:get_globalpos()

        -- Body +Y in global coordinates
        local p_downrange = v:local2global({x=0, y=1, z=0})  -- v:local2global({x=0, y=0, z=1})

        LaunchDownrange = {
            x = p_downrange.x - p0.x,
            y = p_downrange.y - p0.y,
            z = p_downrange.z - p0.z
        }


        -- Body +X in global coordinates
        local p_crossrange = v:local2global({x=1, y=0, z=0})

        LaunchCrossrange = {
            x = p_crossrange.x - p0.x,
            y = p_crossrange.y - p0.y,
            z = p_crossrange.z - p0.z
        }


        LaunchDownrange = vec.unit(LaunchDownrange)
        LaunchCrossrange = vec.unit(LaunchCrossrange)


        VectorFrameInitialised = true

    end

    ---------------------------------------------------------------------------
    -- Convert pitch/yaw command into desired thrust vector in global frame
    --
    -- Pitch (ORBITER STANDARD):
    --   0 degrees  = horizontal (horizon)
    --   90 degrees = vertical (straight up)
    --
    -- Yaw:
    --   0 degrees  = launch plane (downrange)
    ---------------------------------------------------------------------------

    local function get_target_body_vector_global(v, cmd_pitch, cmd_yaw)

        initialise_vector_frame(v)

        -------------------------------------------------------
        -- Local vertical
        -------------------------------------------------------

        local h_planet = v:get_surfaceref()

        local p_planet = oapi.get_globalpos(h_planet)
        local p_vessel = v:get_globalpos()


        local Up = {
            x = p_vessel.x - p_planet.x,
            y = p_vessel.y - p_planet.y,
            z = p_vessel.z - p_planet.z
        }

        Up = vec.unit(Up)


        -------------------------------------------------------
        -- Project launch downrange onto local horizontal plane
        -------------------------------------------------------

        local downrange_dot_up = vec.dotp(LaunchDownrange, Up)

        local d =
        {
            x = LaunchDownrange.x - Up.x * downrange_dot_up,
            y = LaunchDownrange.y - Up.y * downrange_dot_up,
            z = LaunchDownrange.z - Up.z * downrange_dot_up
        }

        local Downrange = vec.unit(d)


        -------------------------------------------------------
        -- Complete horizontal frame
        -------------------------------------------------------

        local Crossrange = vec.unit(vec.crossp(Up, Downrange))


        -------------------------------------------------------
        -- Construct desired thrust vector (Swapped Sin/Cos)
        -------------------------------------------------------

        -- Standard Spherical Coordinates: 
        -- Vertical axis uses Sine. Horizontal plane uses Cosine.
        local sp = math.sin(cmd_pitch)
        local cp = math.cos(cmd_pitch)

        local cy = math.cos(cmd_yaw)
        local sy = math.sin(cmd_yaw)


        local target =
        {
            x = Up.x * sp
            - Downrange.x * cp * cy
            + Crossrange.x * cp * sy,

            y = Up.y * sp
            - Downrange.y * cp * cy
            + Crossrange.y * cp * sy,

            z = Up.z * sp
            - Downrange.z * cp * cy
            + Crossrange.z * cp * sy
        }

        
        return vec.unit(target)

    end



    -- ============================================================================
    -- 5. Helper Functions (Environment, Kinematics & Attitude)
    -- ============================================================================



    -- Yields simulation frames to pause for a designated duration
    local function wait_sim(seconds)
        local t0 = oapi.get_simtime()
        local tend = t0 + seconds
        while oapi.get_simtime() < tend do
            proc.skip()
        end
    end

    local function get_vt_vr(v)

        -- 1. Get position and velocity relative to central body (Inertial/ECI)
        local r_vec = v:get_relativepos(ref)
        local v_vec = v:get_relativevel(ref)

        -- 2. Scalar radius and planet radius
        local r = vec.length(r_vec)
        local R_planet = oapi.get_size(ref)
        
        -- Altitude above sea level
        local alt = r - R_planet

        -- 3. Unit vector pointing straight up from planet centre
        local u_r = vec.div(r_vec, r)

        -- 4. Radial velocity (vr): scalar projection of velocity onto radial vector
        local vr = vec.dotp(v_vec, u_r)

        -- 5. Total inertial speed
        local v_tot = vec.length(v_vec)

        -- 6. Tangential velocity (vt): Pythagorean separation of inertial components
        local vt = math.sqrt(math.max(0, v_tot^2 - vr^2))

        return vt, vr

    end



    -- Computes global position and velocity vectors relative to the Earth
    local function get_rel_pos_vel(v, ref)
        local gpos_ship = v:get_globalpos()
        local gpos_earth = oapi.get_globalpos(ref)
        local gvel_ship = v:get_globalvel()
        local gvel_earth = oapi.get_globalvel(ref)
        
        local rx = gpos_ship.x - gpos_earth.x
        local ry = gpos_ship.y - gpos_earth.y
        local rz = gpos_ship.z - gpos_earth.z
        local rmag = math.sqrt(rx^2 + ry^2 + rz^2)
        
        local vx = gvel_ship.x - gvel_earth.x
        local vy = gvel_ship.y - gvel_earth.y
        local vz = gvel_ship.z - gvel_earth.z
        local vmag = math.sqrt(vx^2 + vy^2 + vz^2)
        
        return rx, ry, rz, rmag, vx, vy, vz, vmag
    end


    -- Gets local velocity vector transformed into the horizon frame
    local function get_velocity_local(v)
        local vel = v:get_airspeedvector(REFFRAME.HORIZON)
        return vel.x, vel.y, vel.z -- x = sideways, y = radial (up), z = forward
    end

    -- Computes current prograde pitch direction in radians
    local function get_prograde_pitch(v)
        local vx, vy, vz = get_velocity_local(v)
        local angle_rad = math.atan2(vz, vy)
        return angle_rad + math.pi
    end

    local function get_pitch_angle_signed(v)   

        -- 1. Planet zenith in global
        local h_planet = v:get_surfaceref()
        local p_planet = oapi.get_globalpos(h_planet)
        local p_vessel = v:get_globalpos()

        local zenith_global = {
            x = p_vessel.x - p_planet.x,
            y = p_vessel.y - p_planet.y,
            z = p_vessel.z - p_planet.z
        }

        -- Normalise
        local len_z = math.sqrt(zenith_global.x^2 + zenith_global.y^2 + zenith_global.z^2)
        zenith_global.x = zenith_global.x / len_z
        zenith_global.y = zenith_global.y / len_z
        zenith_global.z = zenith_global.z / len_z

        -- 2. Thrust direction in global (UPDATED: Now local +Z)
        local p_tip = v:local2global({x=0, y=0, z=1})
        local body_global = {   -- vector body points along, i.e. z-axis
            x = p_tip.x - p_vessel.x,
            y = p_tip.y - p_vessel.y,
            z = p_tip.z - p_vessel.z
        }

        local len_b = math.sqrt(body_global.x^2 + body_global.y^2 + body_global.z^2)
        body_global.x = body_global.x / len_b
        body_global.y = body_global.y / len_b
        body_global.z = body_global.z / len_b

        -- 3. Convert both to LOCAL using rotation matrix transpose
        local R = v:get_rotationmatrix()

        local function to_local(g)
            return {
                x = R.m11*g.x + R.m21*g.y + R.m31*g.z,
                y = R.m12*g.x + R.m22*g.y + R.m32*g.z,
                z = R.m13*g.x + R.m23*g.y + R.m33*g.z
            }
        end

        local zenith_local  = to_local(zenith_global)
        local body_local  = to_local(body_global)

        -- 4. Signed angle in pitch plane (UPDATED: rotation about X, tracking Z and Y)
        -- Cosine of the angle comes from the dot product
        local cos_theta = vec.dotp(zenith_local, body_local)

        -- Sine component tracks how far the Z-aligned nose dips into the Y-axis
        local sin_theta = zenith_local.y*body_local.z - zenith_local.z*body_local.y

        -- This returns an angle in radians relative to vertical (Zenith)
        local angle_from_vertical = math.atan2(sin_theta, cos_theta)

        -- Convert to Orbiter standard: 90 degrees when looking straight up at zenith, 
        -- 0 degrees when looking parallel to the horizon.
        return (math.pi / 2) - angle_from_vertical
    end


    -- Defines the open-loop piecewise linear pitch profile based on altitude
    local function ascent_pitch_program(alt_m)
    local alt_km = alt_m / 1000.0

    if alt_km < 1.0 then
        return math.rad(90.0)

    elseif alt_km < 10.0 then
        local t = (alt_km - 1.0) / 9.0
        return math.rad(90.0 - t * 3.0)

    elseif alt_km < 30.0 then
        local t = (alt_km - 10.0) / 20.0
        return math.rad(87.0 - t * 12.0)

    elseif alt_km < 50.0 then
        local t = (alt_km - 30.0) / 20.0
        return math.rad(75.0 - t * 25.0)

    elseif alt_km < 80.0 then
        local t = (alt_km - 50.0) / 30.0
        return math.rad(50.0 - t * 30.0)

    elseif alt_km < 100.0 then
        local t = (alt_km - 80.0) / 20.0
        return math.rad(20.0 - t * 20.0)

    else
        return math.rad(0.0)
    end
end

    

     -- Send guidance packet to vessel
    local function send_guidance_command(packet)

        -- Guidance command packet format:
        -- 1  pitch
        -- 2  pitch_rate
        -- 3  yaw
        -- 4  yaw_rate
        -- 5  roll_err
        -- 6  time
        -- 7  main_thruster
        -- 8  target_body_vector_global.x
        -- 9  target_body_vector_global.y
        -- 10  target_body_vector_global.z
        -- 11 RCS_command
        -- 12 Attitude_command
        -- 13 target_quat.w
        -- 14 target_quat.x
        -- 15 target_quat.y
        -- 16 target_quat.z
        -- 17 target_pitch
        -- 18 target_yaw
        -- 19 target_roll

        
        
        local temp_dir = os.getenv("TEMP") or "."
        local file_path = temp_dir .. "\\orbiter_command_packet.txt"

        local file = io.open(file_path, "w")

        if file then

            file:write(string.format("%.12f\n", packet.pitch))
            file:write(string.format("%.12f\n", packet.pitch_rate))
            file:write(string.format("%.12f\n", packet.yaw))
            file:write(string.format("%.12f\n", packet.yaw_rate))
            file:write(string.format("%.12f\n", packet.roll_err))
            file:write(string.format("%.6f\n", packet.time))
            file:write(string.format("%.6f\n", packet.main_thruster))

            -- Target body vector
            file:write(string.format("%.12f\n", packet.target_body_vector_global.x))
            file:write(string.format("%.12f\n", packet.target_body_vector_global.y))
            file:write(string.format("%.12f\n", packet.target_body_vector_global.z))

            -- RCS command
            file:write(string.format("%.12f\n", packet.RCS_command))

            -- Attitude command
            file:write(string.format("%.12f\n", packet.Attitude_command))

            -- Target quaternion
            file:write(string.format("%.12f\n", packet.target_quat.w))
            file:write(string.format("%.12f\n", packet.target_quat.x))
            file:write(string.format("%.12f\n", packet.target_quat.y))
            file:write(string.format("%.12f\n", packet.target_quat.z))

            -- Target attitude
            file:write(string.format("%.12f\n", packet.target_pitch))
            file:write(string.format("%.12f\n", packet.target_yaw))
            file:write(string.format("%.12f\n", packet.target_roll))
            

            file:close()

        else
            term.out("Error: Could not open command packet file.")
        end

    end


    local function send_mfd_status()

        local temp_dir = os.getenv("TEMP") or "."
        local file_path = temp_dir .. "\\orbiter_mfd_status.txt"

        local file = io.open(file_path, "w")

        if file then

            file:write(string.format("%d\n", state))

            file:close()

        else
            term.out("Error: Could not open MFD status file.")
        end

    end



    -- ============================================================================

    -- Logic Modules, Sequence Initialization, and Main Loop

    -- ============================================================================


    -- Evaluates current conditions and determines if a state change should occur
    local function update_state_transitions(current_state, nav, target)
   if current_state == STATE.ASCENT then
        --if nav.altitude > 1000 then --   Vertical ascent to 1km, then IGS
        if nav.altitude > 100000 then -- IGS at 100km alt
            term.out("Ascent pitch program complete. Go for IGS.")
            return STATE.IGS
        end
    
        elseif current_state == STATE.IGS then
        if nav.vt >= target.vt then
            --v:set_thrustergrouplevel(THGROUP.MAIN, 0.0)
            GuidanceCommand.main_thruster = 0.0
            send_guidance_command(GuidanceCommand)
            term.out("--- TARGET REACHED --- MECO")
            return STATE.PARKING_ORBIT
        end
    
    end
    return current_state
end






    -- ======================================================
-- NAVIGATION MODULE
-- ======================================================

local NavigationState = {}


-- ======================================================
-- MAIN NAVIGATION UPDATE FUNCTION
-- ======================================================

local function update_navigation_state(v, ref)

    -------------------------------------------------
    -- Position and inertial velocity
    -------------------------------------------------

    local rx, ry, rz, radius, vx, vy, vz, speed =
        get_rel_pos_vel(v, ref)

    -------------------------------------------------
    -- Local velocity components
    -------------------------------------------------
    -- Retain existing ENU / flight-mechanics conventions.
    --
    -- vr > 0 = climbing
    -- vt > 0 = forward
    -------------------------------------------------

    local vt, vr = get_vt_vr(v)

    -------------------------------------------------
    -- Vehicle properties
    -------------------------------------------------

    local mass = v:get_mass()

    local th = v:get_thrusterhandle(THGROUP.MAIN, 0)

    local acceleration =
        v:get_thrusterlevel(th)
        * v:get_thrustermax(th)
        / mass

    -------------------------------------------------
    -- Orbital elements supplied by Orbiter
    -------------------------------------------------

    local elements, orbit = v:get_elementsex()

    local semiMajorAxis = elements.a
    local eccentricity = elements.e

    local periapsis_radius = orbit.PeD
    local apoapsis_radius = orbit.ApD

    -------------------------------------------------
    -- Specific orbital energy
    -------------------------------------------------
    -- Derived from Orbiter's semi-major axis.
    -------------------------------------------------

    local energy = -mu / (2.0 * semiMajorAxis)

    -------------------------------------------------
    -- Specific angular momentum
    -------------------------------------------------
    -- Derived from Orbiter's orbital elements.
    -------------------------------------------------

    local angularMomentum =
        math.sqrt(mu * semiMajorAxis * (1.0 - eccentricity * eccentricity))

    -------------------------------------------------
    -- Populate NavigationState
    -------------------------------------------------

    NavigationState.time = oapi.get_simtime()

    -------------------------------------------------
    -- Position
    -------------------------------------------------

    NavigationState.rx = rx
    NavigationState.ry = ry
    NavigationState.rz = rz

    NavigationState.radius = radius
    NavigationState.altitude = radius - planet_radius

    -------------------------------------------------
    -- Velocity
    -------------------------------------------------

    NavigationState.vx = vx
    NavigationState.vy = vy
    NavigationState.vz = vz

    NavigationState.speed = speed

    NavigationState.vr = vr
    NavigationState.vt = vt

    -------------------------------------------------
    -- Orbital Elements
    -------------------------------------------------

    NavigationState.energy = energy
    NavigationState.angularMomentum = angularMomentum
    NavigationState.semiMajorAxis = semiMajorAxis
    NavigationState.eccentricity = eccentricity

    NavigationState.periapsis = periapsis_radius
    NavigationState.apoapsis = apoapsis_radius

    -------------------------------------------------
    -- Vehicle
    -------------------------------------------------

    NavigationState.mass = mass
    NavigationState.acceleration = acceleration

end

    -- ============================================================================
    -- Logging / Telemetry Layer
    -- ============================================================================
    -- Telemetry logging function
   local function log_telemetry(nav, cmd)

    local log_str = string.format(

        "T %.1f | ALT %.0f | VR %.2f | VT %.2f | SPEED %.2f | MASS %.0f | ACC %.3f |\n" ..
        "RX %.0f RY %.0f RZ %.0f |\n" ..
        "ENG %.3e H %.3e SMA %.0f ECC %.5f AP %.0f PE %.0f |\n" ..
        "CMD_PITCH %.2f CMD_RATE %.2f CMD_T %.1f\n",

        -- Time
        nav.time,

        -- Position / altitude
        nav.altitude,
        nav.vr,
        nav.vt,
        nav.speed,

        -- Vehicle
        nav.mass,
        nav.acceleration,

        -- Position vector
        nav.rx,
        nav.ry,
        nav.rz,

        -- Orbital quantities
        nav.energy,
        nav.angularMomentum,
        nav.semiMajorAxis,
        nav.eccentricity,
        nav.apoapsis - planet_radius,
        nav.periapsis - planet_radius,

        -- Guidance command
        math.deg(cmd.pitch),
        math.deg(cmd.pitch_rate),
        cmd.time
    )

    logline(log_str)

end


    -- Computes and applies Iterative Guidance System polynomial laws 

-- IGS guidance state
local previous_vt = nil
local previous_time = nil

-- IGS guidance freeze
local igs_guidance_frozen = false
local frozen_pitch = nil
local last_igs_pitch = nil

local IGS_FREEZE_T = 1.5




local function run_igs_guidance(nav, gcmd, target, next_guidance_time)

    local h = nav.altitude
    local vr = nav.vr
    local vt = nav.vt

    --------------------------------------------------
    -- Guidance timeframe estimation
    --------------------------------------------------

    local deltaVt = target.vt - vt

    local rocket_acc = nav.acceleration
    local pitch_now = get_pitch_angle_signed(v)

    local tangential_acc = rocket_acc * math.cos(pitch_now)

    local T = 0.1

    if tangential_acc > 0.01 then
        T = deltaVt / tangential_acc
    end

    if T < 0.1 then
        T = 0.1
    end

    --------------------------------------------------
    -- Measure actual tangential acceleration
    --------------------------------------------------

    local measured_at = 0.0

    if previous_vt ~= nil and previous_time ~= nil then

        local sample_dt = nav.time - previous_time

        if sample_dt > 0.0 then
            measured_at = (vt - previous_vt) / sample_dt
        end
    end

    previous_vt = vt
    previous_time = nav.time

    --------------------------------------------------
    -- Diagnostic time-to-go estimates
    --------------------------------------------------

    local T_total = -1.0
    local T_tangential = -1.0

    if rocket_acc > 0.01 then
        T_total = deltaVt / rocket_acc
    end

    if measured_at > 0.01 and deltaVt > 0.0 then
        T_tangential = deltaVt / measured_at
    end

    --------------------------------------------------
    -- Current attitude diagnostics
    --------------------------------------------------

    local pitch_now_deg = math.deg(pitch_now)
    local angvel_deg = math.deg(v:get_angvel().x)

    --------------------------------------------------
    -- Guidance freeze
    --------------------------------------------------

    if igs_guidance_frozen then

        local frozen_pitch_deg = math.deg(frozen_pitch)
        local pitch_lag_deg = frozen_pitch_deg - pitch_now_deg

        logline(string.format(
            "IGS FROZEN, Alt %.0f, Vt %.1f, Vr %.1f, " ..
            "FrozenPitch %.2f, PitchNow %.2f, Pitch lag %.2f, " ..
            "AngVel %.2f, Rocket acc %.1f, T %.2f, " ..
            "T_total %.2f, T_tangential %.2f, " ..
            "MeasuredAt %.3f, DeltaVt %.3f\n\n",

            h,
            vt,
            vr,
            frozen_pitch_deg,
            pitch_now_deg,
            pitch_lag_deg,
            angvel_deg,
            rocket_acc,
            T,
            T_total,
            T_tangential,
            measured_at,
            deltaVt
        ))

        return frozen_pitch
    end

    --------------------------------------------------
    -- Check whether guidance should freeze
    --------------------------------------------------

    if T <= IGS_FREEZE_T then

        igs_guidance_frozen = true

        -- Hold the last pitch command calculated
        -- during normal IGS guidance.
        frozen_pitch = last_igs_pitch

        -- Fallback if no previous command exists.
        if frozen_pitch == nil then
            frozen_pitch = pitch_now
        end

        local frozen_pitch_deg = math.deg(frozen_pitch)
        local pitch_lag_deg = frozen_pitch_deg - pitch_now_deg

        logline(string.format(
            "IGS FREEZE, Alt %.0f, Vt %.1f, Vr %.1f, " ..
            "T %.2f, FrozenPitch %.2f, PitchNow %.2f, " ..
            "Pitch lag %.2f, AngVel %.2f, Rocket acc %.1f, " ..
            "T_total %.2f, T_tangential %.2f, " ..
            "MeasuredAt %.3f, DeltaVt %.3f\n\n",

            h,
            vt,
            vr,
            T,
            frozen_pitch_deg,
            pitch_now_deg,
            pitch_lag_deg,
            angvel_deg,
            rocket_acc,
            T_total,
            T_tangential,
            measured_at,
            deltaVt
        ))

        return frozen_pitch
    end

    --------------------------------------------------
    -- Centrifugal and gravitational updates
    --------------------------------------------------

    local GPlanet = mu / (planet_radius + h)^2
    local centrifugal = (vt * vt) / (planet_radius + h)
    local netG = GPlanet - centrifugal

    --------------------------------------------------
    -- Error matching criteria
    --------------------------------------------------

    local deltaVrReq = target.vr - vr
    local deltaHReq = target.altitude - h

    --------------------------------------------------
    -- Polynomial matrix components
    --------------------------------------------------

    local Kv = deltaVrReq + netG * T
    local Kh = deltaHReq - vr * T + 0.5 * netG * T * T

    local T2 = T * T
    local T3 = T * T * T

    local B = (6 * Kv * T - 12 * Kh) / (rocket_acc * T3)
    local A = (Kv / (rocket_acc * T)) - 0.5 * B * T

    -- Preserve unlimited values for diagnostics.
    local A_raw = A
    local B_raw = B

    --------------------------------------------------
    -- Safeguard bounding arrays
    --------------------------------------------------

    if A > 10 then
        A = 10
    elseif A < -10 then
        A = -10
    end

    if B > 10 then
        B = 10
    elseif B < -10 then
        B = -10
    end

    --------------------------------------------------
    -- Convert elevation gamma to local pitch
    --------------------------------------------------

    local gamma_rad = math.atan(A)
    local command_pitch = gamma_rad

    --------------------------------------------------
    -- Predicted pitch profile diagnostics
    --------------------------------------------------

    local predicted_end = A_raw + B_raw * T

    local gamma_start = math.deg(math.atan(A_raw))
    local gamma_end = math.deg(math.atan(predicted_end))

    local zero_crossing = -1.0

    if math.abs(B_raw) > 0.000001 then
        zero_crossing = -A_raw / B_raw
    end

    --------------------------------------------------
    -- Save latest valid pitch command
    --------------------------------------------------

    last_igs_pitch = command_pitch

    --------------------------------------------------
    -- Normal IGS telemetry
    --------------------------------------------------

    local command_pitch_deg = math.deg(command_pitch)
    local pitch_lag_deg = command_pitch_deg - pitch_now_deg

    logline(string.format(
        "IGS, Alt %.0f, Vt %.1f, Vr %.1f, " ..
        "gamma %.2f, CmdPitch %.2f, PitchNow %.2f, " ..
        "Pitch lag %.2f, AngVel %.2f, Rocket acc %.1f, " ..
        "A_raw %.5f, B_raw %.5f, A %.5f, B %.5f, " ..
        "T %.2f, T_total %.2f, T_tangential %.2f, " ..
        "MeasuredAt %.3f, GPlanet %.2f, " ..
        "DeltaVt %.3f, Kv %.5f, Kh %.5f, " ..
        "GammaStart %.2f, GammaEnd %.2f, ZeroCrossing %.3f\n\n",

        h,
        vt,
        vr,
        math.deg(gamma_rad),
        command_pitch_deg,
        pitch_now_deg,
        pitch_lag_deg,
        angvel_deg,
        rocket_acc,
        A_raw,
        B_raw,
        A,
        B,
        T,
        T_total,
        T_tangential,
        measured_at,
        GPlanet,
        deltaVt,
        Kv,
        Kh,
        gamma_start,
        gamma_end,
        zero_crossing
    ))

    return command_pitch
end





    -- Set RCS target attitude
    local target_pitch = math.rad(0.0)
    local target_yaw   = math.rad(0.0)
    local target_roll  = math.rad(0.0)


    -- Send the initial structured vector package over to the vessel space
     GuidanceCommand.RCS_command = RCS_STATE.AUTO
    GuidanceCommand.Attitude_command = ATTITUDE.ZERO_ROLL
    GuidanceCommand.RCS_target_pitch = target_pitch
    GuidanceCommand.RCS_target_yaw = target_yaw
    GuidanceCommand.RCS_target_roll = target_roll

    term.out("Launch in 5 seconds...\n")
    wait_sim(5)

    GuidanceCommand.main_thruster = 1.0
    send_guidance_command(GuidanceCommand)
    send_mfd_status()

    term.out("ENGINE START\n")


    -- ============================================================================
    -- Main Real-Time Control Loop
    -- ============================================================================
    -- ============================================================================

    local command_pitch = 0.0
    local command_pitch_rate = 0.0
    local command_yaw = 0.0
    local command_yaw_rate = 0.0



    -- ============================================================================
    -- REAL-TIME MONITORING RUN LOOP
    -- ============================================================================
    while state ~= STATE.DONE do

        -- if STOP command received from KM MFD:
        if should_stop and should_stop() then
            logline("VIGS16 STOP REQUESTED")
            break
        end

        update_navigation_state(v, ref)

        -- Process state changes
        state = update_state_transitions(state, NavigationState, Target)
        
        -- Execute current guidance module
        if state == STATE.ASCENT then
            command_pitch = ascent_pitch_program(NavigationState.altitude)
            command_yaw = math.rad(0)

            GuidanceCommand.pitch = command_pitch
            GuidanceCommand.yaw = 0.0
            GuidanceCommand.roll_err = -v:get_bank()

            GuidanceCommand.target_body_vector_global = get_target_body_vector_global(v, command_pitch, command_yaw)
            -- Send GuidanceCommand packet to rocket
            send_guidance_command(GuidanceCommand)
            send_mfd_status()

            log_telemetry(NavigationState, GuidanceCommand)
            
        elseif state == STATE.IGS then
            if NavigationState.time >= next_guidance_time then
        
                command_pitch = run_igs_guidance(NavigationState, GuidanceCommand, Target, next_guidance_time)
                
                command_yaw = 0.0

                cmd_pitch_rate = (command_pitch - previous_cmd_pitch) / guidance_dt

                previous_cmd_pitch = command_pitch

                GuidanceCommand.pitch = command_pitch
                GuidanceCommand.pitch_rate = cmd_pitch_rate
                GuidanceCommand.roll_err = -v:get_bank()

                logline(string.format(
            "IGS, PITCH RATE TEST: CmdPitch %.2f, CmdPitchRate %.2f\n\n",
            math.deg(command_pitch), math.deg(cmd_pitch_rate)
        ))

                GuidanceCommand.time = NavigationState.time

                GuidanceCommand.target_body_vector_global = get_target_body_vector_global(v, command_pitch, command_yaw)

                send_guidance_command(GuidanceCommand)
                send_mfd_status()

                next_guidance_time = next_guidance_time + guidance_dt 

            end

        
        

        elseif state == STATE.PARKING_ORBIT then

            term.out("PARKING ORBIT")

            log_telemetry(NavigationState, GuidanceCommand)

            GuidanceCommand.target_pitch = 0.0
            GuidanceCommand.target_yaw = 0.0
            GuidanceCommand.target_roll = 0.0
            GuidanceCommand.Attitude_command = ATTITUDE.PROGRADE
            GuidanceCommand.RCS_command = RCS_STATE.AUTO
            send_guidance_command(GuidanceCommand)
            send_mfd_status()

        end

        proc.skip()
    end

    -- ---------------------------------------------------
    -- Guidance programme shutdown
    -- ---------------------------------------------------

    logline("VIGS16 SHUTDOWN")

    -- Main engine OFF
    GuidanceCommand.main_thruster = 0.0

    -- RCS automatic control OFF
    GuidanceCommand.RCS_command = RCS_STATE.MANUAL

    -- Send final command to spacecraft
    send_guidance_command(GuidanceCommand)

    logline("MAIN ENGINE OFF")
    logline("RCS MANUAL")
    logline("VIGS16 STOPPED")

    if logfile then logfile:close() end

end

    return VIGS16_Earth
