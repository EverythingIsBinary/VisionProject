-- KM16.lua
-- Kankoh Maru incorporating:
-- Thrust vectoring in pitch and yaw for main engine
-- RCS with manual and automatic control
-- RCS using phase-space control
-- Attitude control via RCS based on quaternions
-- Orbiter-standard vessel axis orientation: left-handed, x right wing, y dorsal up, z nose
-- Landing gear and small and large engine bays animation controlled from keyboard

-- Currently, main engine thrust vectoring based on launch frame of reference and
-- RCS attitude based on East-North-Up (ENU) frame of reference (used when in orbit)
-- Addition/modification: Allow pilot or guidance script to select frame of reference? As per REFSSMAT in Apollo Saturn.


local th_main = nil
local hProp = nil
local initialised = false

local MAX_GIMBAL_RAD = math.rad(5.0)-- Hard 5-degree structural limit

local GainSchedule = require("KM13_GAIN_SCHED")

local Kp = 0.506
local Kd = 1.264

local Kplant = 0

local MAX_MAIN_THRUST = 6000000

-- Vessel physical parameters

-- PMI values from config file
local pitch_PMI = 42.24
local yaw_PMI = 42.10
local roll_PMI = 31.98

-- RCS torques
local RCS_pitch_torque = 158596.2 -- Nm
local RCS_yaw_torque = 156362.5 -- Nm
local RCS_roll_torque = 160830.0 --Nm

-- RCS deadbands and max slew rate
local theta_db =  0.005 -- attitude angle deadband in rad
local omega_db =   0.001 -- Velocity Deadband / Drift Limit: The maximum allowable drift speed in rad/s
local omega_max = math.rad(1) -- Maximum Slew Rate Limit : Caps the maximum angular velocity during large maneuvers. (set here at 1 degree/s)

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
local rcs_state = RCS_STATE.MANUAL


-- =============================================================================
-- Attitude state machine definitions
-- ATTITUDE.GUIDANCE: KM follows the attitude target supplied by the guidance script.
-- ATTITUDE.PROGRADE: KM calculates and maintains its own orbital prograde attitude. 
-- =============================================================================
local ATTITUDE = {
    GUIDANCE  = 0,
    PROGRADE  = 1,
    ZERO_ROLL = 2
}

local attitude_state = ATTITUDE.GUIDANCE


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

-- Tracking keys for active attitude control states
local is_pitching_up   = false
local is_pitching_down = false

local is_yawing_left  = false
local is_yawing_right = false

local is_rolling_left  = false
local is_rolling_right = false



-- Animation variables
local anim_gear = nil
local gear_state = 0.0
local gear_dir = 0        -- -1 = retracting, 0 = stationary, 1 = deploying
local gear_target = 0     -- 0 = tucked away, 1 = locked down
local GEAR_DURATION = 6.7 -- DURATION=6.7 from the config file

local anim_beng = nil
local beng_state = 0.0
local beng_dir = 0        -- -1 = closing, 0 = stationary, 1 = opening
local beng_target = 0     -- 0 = closed, 1 = open
local BENG_DURATION = 6.0 -- DURATION=6.0 from page 19 of the KMINI PDF (from Kankoh.ini that came with the Kankoh Maru .zip file)

local anim_seng = nil
local seng_state = 0.0
local seng_dir = 0        -- -1 = closing, 0 = stationary, 1 = opening
local seng_target = 0     -- 0 = closed, 1 = open
local SENG_DURATION = 6.0 -- DURATION=6.0 from page 20 of the PDF

local anim_dock = nil
local dock_state = 0.0
local dock_dir = 0        -- -1 = closing, 0 = stationary, 1 = opening
local dock_target = 0     -- 0 = closed, 1 = open
local DOCK_DURATION = 5.0 -- DURATION=5.0 from the config file



function init_spacecraft3_animations(v)
    if anim_gear then return end 
    
    local mesh_idx = 0 

    -- 1. Create the master timeline track reference
    anim_gear = v:create_animation(0.0)

    -- Helper function to build a raw rotation structure that Orbiter handles natively
    local function make_rotation_comp(grp_id, pivot, axis, angle)
        return MGROUP_ROTATE(mesh_idx, {grp_id}, pivot, axis, angle)
    end

    -------------------------------------------------------------------------
    -- GEAR DOORS: Components 0 to 7 (Timeline 0.1 to 0.4)
    -------------------------------------------------------------------------
    v:add_animationcomponent(anim_gear, 0.1, 0.4, make_rotation_comp(6, _V(7.4, 0.98, -6.45), _V(0.85, 0, 0.55), math.rad(95)))
    v:add_animationcomponent(anim_gear, 0.1, 0.4, make_rotation_comp(9, _V(7.4, -0.98, -6.45), _V(-0.85, 0, -0.55), math.rad(95)))
    v:add_animationcomponent(anim_gear, 0.1, 0.4, make_rotation_comp(11, _V(-7.4, 0.98, -6.45), _V(0.85, 0, -0.55), math.rad(95)))
    v:add_animationcomponent(anim_gear, 0.1, 0.4, make_rotation_comp(8, _V(-7.4, -0.98, -6.45), _V(-0.85, 0, 0.55), math.rad(95)))
    v:add_animationcomponent(anim_gear, 0.1, 0.4, make_rotation_comp(27, _V(-0.98, 7.4, -6.45), _V(0, 0.85, 0.55), math.rad(95)))
    v:add_animationcomponent(anim_gear, 0.1, 0.4, make_rotation_comp(32, _V(0.98, 7.4, -6.45), _V(0, -0.85, -0.55), math.rad(95)))
    v:add_animationcomponent(anim_gear, 0.1, 0.4, make_rotation_comp(10, _V(-0.98, -7.4, -6.45), _V(0, 0.85, -0.55), math.rad(95)))
    v:add_animationcomponent(anim_gear, 0.1, 0.4, make_rotation_comp(7, _V(0.98, -7.4, -6.45), _V(0, -0.85, 0.55), math.rad(95)))

    -------------------------------------------------------------------------
    -- GEAR BRACES & LEGS: Components 8 to 15 (Timeline 0.4 to 0.9)
    -- FIXED: Parent argument completely removed to bypass strict handle type exceptions!
    -------------------------------------------------------------------------
    -- Assembly 4 (Brace + Leg)
    v:add_animationcomponent(anim_gear, 0.4, 0.9, make_rotation_comp(3, _V(4.41, 0.0, -6.12), _V(0, 1, 0), math.rad(60)))
    v:add_animationcomponent(anim_gear, 0.4, 0.8, make_rotation_comp(0, _V(8.09, 0.0, -4.64), _V(0, -1, 0), math.rad(48))) 

    -- Assembly 3 (Brace + Leg)
    v:add_animationcomponent(anim_gear, 0.4, 0.9, make_rotation_comp(35, _V(0.0, 4.41, -6.12), _V(-1, 0, 0), math.rad(60)))
    v:add_animationcomponent(anim_gear, 0.4, 0.8, make_rotation_comp(28, _V(0.0, 8.09, -4.64), _V(1, 0, 0), math.rad(48))) 

    -- Assembly 2 (Brace + Leg)
    v:add_animationcomponent(anim_gear, 0.4, 0.9, make_rotation_comp(5, _V(-4.41, 0.0, -6.12), _V(0, -1, 0), math.rad(60)))
    v:add_animationcomponent(anim_gear, 0.4, 0.8, make_rotation_comp(2, _V(-8.09, 0.0, -4.64), _V(0, 1, 0), math.rad(48))) 

    -- Assembly 1 (Brace + Leg)
    v:add_animationcomponent(anim_gear, 0.4, 0.9, make_rotation_comp(4, _V(0.0, -4.41, -6.12), _V(1, 0, 0), math.rad(60)))
    v:add_animationcomponent(anim_gear, 0.4, 0.8, make_rotation_comp(1, _V(0.0, -8.09, -4.64), _V(-1, 0, 0), math.rad(48))) 


     -------------------------------------------------------------------------
    -- BIG ENGINE DOORS (Sequence 2)
    -------------------------------------------------------------------------
    local mesh_idx = 0
    anim_beng = v:create_animation(0.0) -- Starts closed (0.0)

    -- [ANIM_COMP_20] All doors slightly pop outward on Z from timeline 0.1 to 0.4
    local comp_20 = MGROUP_TRANSLATE(mesh_idx, {19, 20, 21, 34}, _V(0, 0, 0.1))
    v:add_animationcomponent(anim_beng, 0.1, 0.4, comp_20)

    -- [ANIM_COMP_21] All doors slide backward on Z from timeline 0.5 to 0.9
    local comp_21 = MGROUP_TRANSLATE(mesh_idx, {19, 20, 21, 34}, _V(0, 0, -0.8))
    v:add_animationcomponent(anim_beng, 0.5, 0.9, comp_21)

    -- [ANIM_COMP_22 to 25] Doors slide outward diagonally from timeline 0.3 to 0.9
    local comp_22 = MGROUP_TRANSLATE(mesh_idx, {19}, _V(-1.21, 1.21, 0))
    v:add_animationcomponent(anim_beng, 0.3, 0.9, comp_22)

    local comp_23 = MGROUP_TRANSLATE(mesh_idx, {20}, _V(1.21, 1.21, 0))
    v:add_animationcomponent(anim_beng, 0.3, 0.9, comp_23)

    local comp_24 = MGROUP_TRANSLATE(mesh_idx, {21}, _V(1.21, -1.21, 0))
    v:add_animationcomponent(anim_beng, 0.3, 0.9, comp_24)

    local comp_25 = MGROUP_TRANSLATE(mesh_idx, {34}, _V(-1.21, -1.21, 0))
    v:add_animationcomponent(anim_beng, 0.3, 0.9, comp_25)

    -- [ANIM_COMP_26 to 29] Doors twist outward on a rotation axis from timeline 0.3 to 0.9
    local comp_26 = MGROUP_ROTATE(mesh_idx, {19}, _V(5, -5, -6.8), _V(1, 1, 0), math.rad(5))
    v:add_animationcomponent(anim_beng, 0.3, 0.9, comp_26)

    local comp_27 = MGROUP_ROTATE(mesh_idx, {20}, _V(-5, -5, -6.8), _V(1, -1, 0), math.rad(5))
    v:add_animationcomponent(anim_beng, 0.3, 0.9, comp_27)

    local comp_28 = MGROUP_ROTATE(mesh_idx, {21}, _V(-5, 5, -6.8), _V(-1, -1, 0), math.rad(5))
    v:add_animationcomponent(anim_beng, 0.3, 0.9, comp_28)

    local comp_29 = MGROUP_ROTATE(mesh_idx, {34}, _V(5, 5, -6.8), _V(-1, 1, 0), math.rad(5))
    v:add_animationcomponent(anim_beng, 0.3, 0.9, comp_29)

    -------------------------------------------------------------------------
    -- SMALL ENGINE DOORS (Sequence 3)
    -------------------------------------------------------------------------
    anim_seng = v:create_animation(0.0) -- Starts closed (0.0)

    -- [ANIM_COMP_30] Pop all 8 doors slightly outward along Z (0.1 to 0.3)
    local s_comp_30 = MGROUP_TRANSLATE(mesh_idx, {12, 13, 14, 15, 16, 17, 18, 33}, _V(0, 0, 0.2))
    v:add_animationcomponent(anim_seng, 0.1, 0.3, s_comp_30)

    -- [ANIM_COMP_31] Slide all 8 doors backward along Z (0.4 to 0.9)
    local s_comp_31 = MGROUP_TRANSLATE(mesh_idx, {12, 13, 14, 15, 16, 17, 18, 33}, _V(0, 0, -1.1))
    v:add_animationcomponent(anim_seng, 0.4, 0.9, s_comp_31)

    -- [ANIM_COMP_32 to 39] Slide panels radially outward along the X/Y horizon plane (0.3 to 0.9)
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_TRANSLATE(mesh_idx, {12}, _V(-2.25, -1.1, 0)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_TRANSLATE(mesh_idx, {13}, _V(-2.25, 1.1, 0)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_TRANSLATE(mesh_idx, {14}, _V(-1.1, 2.25, 0)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_TRANSLATE(mesh_idx, {15}, _V(1.1, 2.25, 0)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_TRANSLATE(mesh_idx, {16}, _V(2.25, 1.1, 0)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_TRANSLATE(mesh_idx, {17}, _V(2.25, -1.1, 0)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_TRANSLATE(mesh_idx, {18}, _V(1.1, -2.25, 0)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_TRANSLATE(mesh_idx, {33}, _V(-1.1, -2.25, 0)))

    -- [ANIM_COMP_40 to 47] Twist panels slightly outward at an angle (0.3 to 0.9)
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_ROTATE(mesh_idx, {12}, _V(5.7, 2.4, -7), _V(-0.45, 1, 0), math.rad(10)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_ROTATE(mesh_idx, {13}, _V(5.7, -2.4, -7), _V(0.45, 1, 0), math.rad(10)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_ROTATE(mesh_idx, {14}, _V(2.4, -5.7, -7), _V(1, 0.45, 0), math.rad(10)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_ROTATE(mesh_idx, {15}, _V(-2.4, -5.7, -7), _V(1, -0.45, 0), math.rad(10)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_ROTATE(mesh_idx, {16}, _V(-5.7, -2.4, -7), _V(0.45, -1, 0), math.rad(10)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_ROTATE(mesh_idx, {17}, _V(-5.7, 2.4, -7), _V(-0.45, -1, 0), math.rad(10)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_ROTATE(mesh_idx, {18}, _V(-2.4, 5.7, -7), _V(-1, -0.45, 0), math.rad(10)))
    v:add_animationcomponent(anim_seng, 0.3, 0.9, MGROUP_ROTATE(mesh_idx, {33}, _V(2.4, 5.7, -7), _V(-1, 0.45, 0), math.rad(10)))

        -------------------------------------------------------------------------
    -- DOCKING HATCH (Sequence 1)
    -------------------------------------------------------------------------
    anim_dock = v:create_animation(0.0) -- Starts closed (0.0)

    -- [ANIM_COMP_16 to 19] Hatch segments slide apart outward diagonally
    v:add_animationcomponent(anim_dock, 0.0, 1.0, MGROUP_TRANSLATE(mesh_idx, {22}, _V(-0.5, 0.5, -0.2)))
    v:add_animationcomponent(anim_dock, 0.0, 1.0, MGROUP_TRANSLATE(mesh_idx, {23}, _V(-0.5, -0.5, -0.2)))
    v:add_animationcomponent(anim_dock, 0.0, 1.0, MGROUP_TRANSLATE(mesh_idx, {24}, _V(0.5, -0.5, -0.2)))
    v:add_animationcomponent(anim_dock, 0.0, 1.0, MGROUP_TRANSLATE(mesh_idx, {25}, _V(0.5, 0.5, -0.2)))


end

local function reset_guidance_command(packet)
    -- Ensure guidance command packet elements are all 0 when KM is set up.
    -- Otherwise values left over from previous sim are in the guidance packet file
    -- and will be used immediately by KM
    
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

        file:write(string.format("%.12f\n", packet.target_pitch))
        file:write(string.format("%.12f\n", packet.target_yaw))
        file:write(string.format("%.12f\n", packet.target_roll))


        file:close()

    else
        term.out("Error: Could not open command packet file.")
    end

end

reset_guidance_command(GuidanceCommand)


-- Log files and debug helpers

-- Open a log file for diagnostic tracking
    local logfile = assert(io.open("KM16_log.txt","w"))
    if not logfile then
    error("Cannot open KM16 log")
end

-- Helper to output text concurrently to both terminal and log file
local function logline(s)
    --term.out(s)
    oapi.dbg_out(s)
    logfile:write(s .. "\n")
end


---------------------------------------------------------
-- Convert a global vector into vessel local coordinates
---------------------------------------------------------

local function global_to_local(v, g)

    local R = v:get_rotationmatrix()

    return
    {
        x = R.m11*g.x + R.m21*g.y + R.m31*g.z,
        y = R.m12*g.x + R.m22*g.y + R.m32*g.z,
        z = R.m13*g.x + R.m23*g.y + R.m33*g.z
    }

end


-- Main engine thrust and exhaust table
local PARTICLE_EMISSIVE = 0
local PARTICLE_DIFFUSE = 1
local LVL_LIN = 1
local LVL_PSQRT = 4
local ATM_FLAT = 0
local ATM_PLOG = 2

-- Corrected table layouts using the exact naming syntax required by vi:add_exhauststream
local   srb_contrail = {
        srcsize = 12.0,
        srcrate = 3,
        v0 = 200.0,
        srcspread = 0.25,
        lifetime = 12.0,
        growthrate = 11,
        atmslowdown = 10.0,
        ltype = PARTICLE_DIFFUSE,
        levelmap = LVL_PSQRT,
        lmin = 0,
        lmax = 0.7,
        atmsmap = ATM_PLOG,
        amin = 1e-6,
        amax = 0.1
}

local   srb_exhaust = {
        srcsize = 6.0,
        srcrate = 40,
        v0 = 250.0,
        srcspread = 0.04,
        lifetime = 0.4,
        growthrate = 20,
        atmslowdown = 6.0,
        ltype = PARTICLE_EMISSIVE,
        levelmap = LVL_PSQRT,
        lmin = 1,
        lmax = 1,
        atmsmap = ATM_FLAT,
        amin = 1,
        amax = 1
}

local   srb_bolt = {
        srcsize = 8.0,
        srcrate = 35,            -- Increased from 20 to make the pulse sequence look solid and bright
        v0 = 260.0,             -- Increased from 0.0 so the flame pulses blast downward at high velocity
        srcspread = 0.02,        -- Tightened from 0.1 to keep the shock diamonds locked in a straight line
        lifetime = 0.85,         -- Increased from 0.3 to let the pulses survive long enough to exit the static cone
        growthrate = 12,        -- Slightly reduced to keep the flame core sharp instead of fading into a giant cloud
        atmslowdown = 1.0,      -- Lowered from 3.0 so the pulses don't stall out immediately upon spawning
        ltype = PARTICLE_EMISSIVE,
        levelmap = LVL_LIN,
        lmin = 0,
        lmax = 1,
        atmsmap = ATM_FLAT,
        amin = 1,
        amax = 1
}

-- RCS thrusters
rcs_pitch  = {}  -- Dedicated Pitch Nozzles [Nose Bottom/Top, Tail Bottom/Top]
rcs_yaw    = {}  -- Dedicated Yaw Nozzles [Nose Right/Left, Tail Rim Right/Left]
rcs_roll   = {}  -- Dedicated Roll Nozzles [Wide-Stance Tail CCW/CW pairs]
rcs_lin_xy = {}  -- Front X/Y Translation Packs

function init_vessel_rcs_system(v, h_prop)
    local rcs_force = 8935.0 

    local function create_nozzle(pos, plume_dir, width, length, force_override)
        local push_dir = force_override or _V(-plume_dir.x, -plume_dir.y, -plume_dir.z)
        local thruster_spec = { pos = pos, dir = push_dir, maxth0 = rcs_force, hprop = h_prop }
        local th_handle = v:create_thruster(thruster_spec)
        v:add_exhaust(th_handle, length, width, pos, plume_dir)
        return th_handle
    end

    -- =======================================================
    -- PURE-COUPLE RCS THRUSTER DEFINITIONS (Pitch, Yaw, Roll)
    -- =======================================================

    -------------------------------------------------------
    -- 1. PITCH ARRAY (8 Thrusters: Consistent Hull Skin Geometry)
    -------------------------------------------------------
    -- Pitch UP:   Nose pushes Down (-Y) [Upper Skin] + Tail pushes Up (+Y) [Lower Skin]
    -- Pitch DOWN: Nose pushes Up (+Y)   [Lower Skin] + Tail pushes Down (-Y) [Upper Skin]
    -- Zero Cross-Coupling: X = ±0.5 (nose) and X = ±0.7 (tail) symmetrical pairs cancel roll/yaw.

    -- Nose Pitch Pairs (Z = 12.5)
    rcs_pitch[1] = create_nozzle(_V(-0.5,  2.6, 12.5), _V(0,  1, 0), 0.4, 1.5, _V(0, -1, 0)) -- Nose Down (-Y) [Upper Skin]
    rcs_pitch[2] = create_nozzle(_V( 0.5,  2.6, 12.5), _V(0,  1, 0), 0.4, 1.5, _V(0, -1, 0)) -- Nose Down (-Y) [Upper Skin]
    rcs_pitch[3] = create_nozzle(_V(-0.5, -2.6, 12.5), _V(0, -1, 0), 0.4, 1.5, _V(0,  1, 0)) -- Nose Up (+Y)   [Lower Skin]
    rcs_pitch[4] = create_nozzle(_V( 0.5, -2.6, 12.5), _V(0, -1, 0), 0.4, 1.5, _V(0,  1, 0)) -- Nose Up (+Y)   [Lower Skin]

    -- Tail Pitch Pairs (Z = -5.0)
    rcs_pitch[5] = create_nozzle(_V(-0.7, -9.0, -5.0), _V(0, -1, 0), 0.7, 2.0, _V(0,  1, 0)) -- Tail Up (+Y)   [Lower Skin]
    rcs_pitch[6] = create_nozzle(_V( 0.7, -9.0, -5.0), _V(0, -1, 0), 0.7, 2.0, _V(0,  1, 0)) -- Tail Up (+Y)   [Lower Skin]
    rcs_pitch[7] = create_nozzle(_V(-0.7,  9.0, -5.0), _V(0,  1, 0), 0.7, 2.0, _V(0, -1, 0)) -- Tail Down (-Y) [Upper Skin]
    rcs_pitch[8] = create_nozzle(_V( 0.7,  9.0, -5.0), _V(0,  1, 0), 0.7, 2.0, _V(0, -1, 0)) -- Tail Down (-Y) [Upper Skin]

    -------------------------------------------------------
    -- 2. YAW ARRAY (8 Thrusters: Zero Lateral Translation)
    -------------------------------------------------------
    -- Yaw RIGHT: Nose pushes Right (+X) + Tail pushes Left (-X)
    -- Yaw LEFT:  Nose pushes Left (-X) + Tail pushes Right (+X)
    -- Hull radius: Nose (Z=12.5) = 2.6m | Tail (Z=-5.0) = 9.0m

    -- Nose Yaw Pairs (Z = 12.5, Y = 0.0)
    rcs_yaw[1] = create_nozzle(_V(-2.6, 0.0, 12.5), _V(-1, 0, 0), 0.1, 0.4, _V( 1, 0, 0)) -- Nose Right (+X) [Port Skin]
    rcs_yaw[2] = create_nozzle(_V( 2.6, 0.0, 12.5), _V(-1, 0, 0), 0.1, 0.4, _V( 1, 0, 0)) -- Nose Right (+X) [Stbd Skin]
    rcs_yaw[3] = create_nozzle(_V(-2.6, 0.0, 12.5), _V( 1, 0, 0), 0.1, 0.4, _V(-1, 0, 0)) -- Nose Left (-X)  [Port Skin]
    rcs_yaw[4] = create_nozzle(_V( 2.6, 0.0, 12.5), _V( 1, 0, 0), 0.1, 0.4, _V(-1, 0, 0)) -- Nose Left (-X)  [Stbd Skin]

    -- Tail Yaw Pairs (Z = -5.0, Y = 0.0)
    rcs_yaw[5] = create_nozzle(_V(-9.0, 0.0, -5.0), _V( 1, 0, 0), 0.2, 0.7, _V(-1, 0, 0)) -- Tail Left (-X)  [Port Skin]
    rcs_yaw[6] = create_nozzle(_V( 9.0, 0.0, -5.0), _V( 1, 0, 0), 0.2, 0.7, _V(-1, 0, 0)) -- Tail Left (-X)  [Stbd Skin]
    rcs_yaw[7] = create_nozzle(_V(-9.0, 0.0, -5.0), _V(-1, 0, 0), 0.2, 0.7, _V( 1, 0, 0)) -- Tail Right (+X) [Port Skin]
    rcs_yaw[8] = create_nozzle(_V( 9.0, 0.0, -5.0), _V(-1, 0, 0), 0.2, 0.7, _V( 1, 0, 0)) -- Tail Right (+X) [Stbd Skin]


    -------------------------------------------------------
    -- 3. ROLL ARRAY (Visible Plumes & Pure Roll)
    -------------------------------------------------------
    -- Passing width = 0.4, length = 1.5 -> add_exhaust gets length = 1.5m, width = 0.4m

    -- Port Roll Pairs (X = -8.0, Z = 0.0)
    rcs_roll[1] = create_nozzle(_V(-8.0,  0.5, 0.0), _V(0, -1, 0), 0.4, 1.5, _V(0,  1, 0)) -- Port Up (+Y)
    rcs_roll[2] = create_nozzle(_V(-8.0, -0.5, 0.0), _V(0, -1, 0), 0.4, 1.5, _V(0,  1, 0)) -- Port Up (+Y)
    rcs_roll[3] = create_nozzle(_V(-8.0,  0.5, 0.0), _V(0,  1, 0), 0.4, 1.5, _V(0, -1, 0)) -- Port Down (-Y)
    rcs_roll[4] = create_nozzle(_V(-8.0, -0.5, 0.0), _V(0,  1, 0), 0.4, 1.5, _V(0, -1, 0)) -- Port Down (-Y)

    -- Starboard Roll Pairs (X = +8.0, Z = 0.0)
    rcs_roll[5] = create_nozzle(_V( 8.0,  0.5, 0.0), _V(0,  1, 0), 0.4, 1.5, _V(0, -1, 0)) -- Starboard Down (-Y)
    rcs_roll[6] = create_nozzle(_V( 8.0, -0.5, 0.0), _V(0,  1, 0), 0.4, 1.5, _V(0, -1, 0)) -- Starboard Down (-Y)
    rcs_roll[7] = create_nozzle(_V( 8.0,  0.5, 0.0), _V(0, -1, 0), 0.4, 1.5, _V(0,  1, 0)) -- Starboard Up (+Y)
    rcs_roll[8] = create_nozzle(_V( 8.0, -0.5, 0.0), _V(0, -1, 0), 0.4, 1.5, _V(0,  1, 0)) -- Starboard Up (+Y)

end
    
function set_hardware_pitch_actuation(v, cmd_torque)
    if not rcs_pitch[1] then return end
    if cmd_torque > 1.0 then cmd_torque = 1.0 elseif cmd_torque < -1.0 then cmd_torque = -1.0 end

    for i = 1, 8 do v:set_thrusterlevel(rcs_pitch[i], 0.0) end

    if cmd_torque > 0 then
        -- Pitch UP: Nose UP [3,4] (+Y force) + Tail DOWN [7,8] (-Y force)
        v:set_thrusterlevel(rcs_pitch[3], cmd_torque)
        v:set_thrusterlevel(rcs_pitch[4], cmd_torque)
        v:set_thrusterlevel(rcs_pitch[7], cmd_torque)
        v:set_thrusterlevel(rcs_pitch[8], cmd_torque)
    elseif cmd_torque < 0 then
        -- Pitch DOWN: Nose DOWN [1,2] (-Y force) + Tail UP [5,6] (+Y force)
        local t = -cmd_torque
        v:set_thrusterlevel(rcs_pitch[1], t)
        v:set_thrusterlevel(rcs_pitch[2], t)
        v:set_thrusterlevel(rcs_pitch[5], t)
        v:set_thrusterlevel(rcs_pitch[6], t)
    end
end

function set_hardware_yaw_actuation(v, cmd_torque)
    if not rcs_yaw[1] then return end

    if cmd_torque > 1.0 then cmd_torque = 1.0 
    elseif cmd_torque < -1.0 then cmd_torque = -1.0 end

    -- Neutralize all yaw thrusters
    for i = 1, 8 do v:set_thrusterlevel(rcs_yaw[i], 0.0) end

    if cmd_torque > 0 then
        -- Yaw RIGHT: Nose Right [1,2] (+X force) + Tail Left [5,6] (-X force)
        v:set_thrusterlevel(rcs_yaw[1], cmd_torque)
        v:set_thrusterlevel(rcs_yaw[2], cmd_torque)
        v:set_thrusterlevel(rcs_yaw[5], cmd_torque)
        v:set_thrusterlevel(rcs_yaw[6], cmd_torque)
    elseif cmd_torque < 0 then
        -- Yaw LEFT: Nose Left [3,4] (-X force) + Tail Right [7,8] (+X force)
        local t = -cmd_torque
        v:set_thrusterlevel(rcs_yaw[3], t)
        v:set_thrusterlevel(rcs_yaw[4], t)
        v:set_thrusterlevel(rcs_yaw[7], t)
        v:set_thrusterlevel(rcs_yaw[8], t)
    end
end

function set_hardware_roll_actuation(v, cmd_torque)
    if not rcs_roll[1] then return end
    if cmd_torque > 1.0 then cmd_torque = 1.0 elseif cmd_torque < -1.0 then cmd_torque = -1.0 end

   for i = 1, 8 do v:set_thrusterlevel(rcs_roll[i], 0.0) end
    if cmd_torque > 0 then
        -- Roll RIGHT: Port Up [1,2] + Starboard Down [5,6]
        v:set_thrusterlevel(rcs_roll[1], cmd_torque)
        v:set_thrusterlevel(rcs_roll[2], cmd_torque)
        v:set_thrusterlevel(rcs_roll[5], cmd_torque)
        v:set_thrusterlevel(rcs_roll[6], cmd_torque)
    elseif cmd_torque < 0 then
        -- Roll LEFT: Port Down [3,4] + Starboard Up [7,8]
        local t = -cmd_torque
        v:set_thrusterlevel(rcs_roll[3], t)
        v:set_thrusterlevel(rcs_roll[4], t)
        v:set_thrusterlevel(rcs_roll[7], t)
        v:set_thrusterlevel(rcs_roll[8], t)
    end
end




function clbk_setclasscaps(cfg)

    -- Four landing gear contact points
    local td_points = {
        {pos={x= 9.5, y= 0.0, z=-9.68},
         stiffness=1e8, damping=1e6, mu=1.0, mu_lng=1.0},

        {pos={x=-9.5, y= 0.0, z=-9.68},
         stiffness=1e8, damping=1e6, mu=1.0, mu_lng=1.0},

        {pos={x= 0.0, y= 9.5, z=-9.68},
         stiffness=1e8, damping=1e6, mu=1.0, mu_lng=1.0},

        {pos={x= 0.0, y=-9.5, z=-9.68},
         stiffness=1e8, damping=1e6, mu=1.0, mu_lng=1.0}
    }

    vi:set_touchdownpoints(td_points)
    
    
    -- 2. Main propulsion fuel tank
    -- New total propellant: 422,500 kg. 
    -- Reserving 2,500 kg for the deep-space RCS system leaves 420,000 kg for main flight.
    h_prop_main = vi:create_propellantresource(422500)

     -- Define the main thruster
    -- Relocated to z = -9.0 to establish the physical leverage arm (Lc = 9m)
    th_main = vi:create_thruster({
        pos={x=0, y=0, z=-9.0},   -- Placed 9m below the Center of Mass along flight axis
        dir={x=0, y=0, z=1},       -- Blasts exhaust straight DOWN (-Z relative to mesh) to push ship UP
        maxth0=MAX_MAIN_THRUST, 
        hprop=h_prop_main,
        isp0=8829,  
        isp_ref=8829
    })

    local ok = vi:create_thrustergroup({th_main}, THGROUP.MAIN)

    local plume_pos = {x=0, y=0, z=-2.5}     
    local plume_dir = {x=0, y=0, z=-1}      

    -- 1. Restore your massive stretched static plume to get the violet streak back!
    vi:add_exhaust(th_main, 125.0, 8.0, plume_pos, plume_dir)

    -- 2. Keep the heavy launch smoke contrail active
    vi:add_exhauststream(th_main, plume_pos, srb_contrail)

    -- 3. Keep the hot exhaust gas expansion layer active
    vi:add_exhauststream(th_main, plume_pos, srb_exhaust)

    -- 4. Clean up or omit srb_bolt so it stops washing out the violet color
    -- vi:add_exhauststream(th_main, plume_pos, srb_bolt)

    -- Dedicated Lunar-Duration RCS Propellant Tank Asset
    h_prop_rcs = vi:create_propellantresource(2500)

    -- Initialize 40-nozzle RCS systems using the new 2.5-ton handle
    init_vessel_rcs_system(vi, h_prop_rcs)

end



local function read_guidance_command()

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
    
    local packet = {
    pitch      = 0.0,
    pitch_rate = 0.0,
    yaw        = 0.0,
    yaw_rate   = 0.0,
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

    local temp_dir = os.getenv("TEMP") or "."
    local file_path = temp_dir .. "\\orbiter_command_packet.txt"

    local file = io.open(file_path, "r")

    if file then
        packet.pitch      = tonumber(file:read("*l")) or 0.0
        packet.pitch_rate = tonumber(file:read("*l")) or 0.0
        packet.yaw      = tonumber(file:read("*l")) or 0.0
        packet.yaw_rate = tonumber(file:read("*l")) or 0.0
        packet.roll_err = tonumber(file:read("*l")) or 0.0
        packet.time       = tonumber(file:read("*l")) or 0.0
        packet.main_thruster  = tonumber(file:read("*l")) or 0.0

        packet.target_body_vector_global =
        {
            x = tonumber(file:read("*l")) or 0.0,
            y = tonumber(file:read("*l")) or 0.0,
            z = tonumber(file:read("*l")) or 0.0
        }

        
        packet.RCS_command = tonumber(file:read("*l")) or 0.0
        packet.Attitude_command = tonumber(file:read("*l")) or 0.0
        
        packet.target_quat =
        {
            w = tonumber(file:read("*l")) or 0.0,
            x = tonumber(file:read("*l")) or 0.0,
            y = tonumber(file:read("*l")) or 0.0,
            z = tonumber(file:read("*l")) or 0.0
        }

        packet.target_pitch = tonumber(file:read("*l")) or 0.0
        packet.target_yaw = tonumber(file:read("*l")) or 0.0
        packet.target_roll = tonumber(file:read("*l")) or 0.0

        file:close()
    end

    return packet

end

---------------------------------------------------------------------------
-- Return the current rocket body direction (body +Z axis) in global coordinates
--
-- Returns:
--      Unit vector in global frame
---------------------------------------------------------------------------

local function get_current_body_vector_global(v)

    -- Vessel position in global coordinates
    local p_vessel = v:get_globalpos()

    -- One metre along the body +Z axis
    local p_tip = v:local2global({x=0, y=0, z=1})

    -- Global rocket body direction
    local body = {
        x = p_tip.x - p_vessel.x,
        y = p_tip.y - p_vessel.y,
        z = p_tip.z - p_vessel.z
    }

    -- Normalise  --  could use Orbiter function vec.normalise here, but what to keep maths explicit for readability
    local len = math.sqrt(
        body.x*body.x +
        body.y*body.y +
        body.z*body.z
    )

    body.x = body.x / len
    body.y = body.y / len
    body.z = body.z / len

    return body

end

-- ----------------------------------------------------------------------------
-- Quaternion Helper Functions
-- ----------------------------------------------------------------------------
-- Quaternion Multiplication: q1 * q2
function q_mul(q1, q2)
    return {
        w = q1.w*q2.w - q1.x*q2.x - q1.y*q2.y - q1.z*q2.z,
        x = q1.w*q2.x + q1.x*q2.w + q1.y*q2.z - q1.z*q2.y,
        y = q1.w*q2.y - q1.x*q2.z + q1.y*q2.w + q1.z*q2.x,
        z = q1.w*q2.z + q1.x*q2.y - q1.y*q2.x + q1.z*q2.w
    }
end



local function q_conj(q)
    return { w = q.w, x = -q.x, y = -q.y, z = -q.z }
end


local function matrix_to_quaternion(M)
    local trace = M.m11 + M.m22 + M.m33
    local q = {w = 1, x = 0, y = 0, z = 0}

    if trace > 0 then
        local s = 0.5 / math.sqrt(trace + 1.0)
        q.w = 0.25 / s
        q.x = (M.m32 - M.m23) * s  
        q.y = (M.m13 - M.m31) * s  
        q.z = (M.m21 - M.m12) * s  
    elseif (M.m11 > M.m22) and (M.m11 > M.m33) then
        local s = 2.0 * math.sqrt(1.0 + M.m11 - M.m22 - M.m33)
        q.w = (M.m32 - M.m23) / s
        q.x = 0.25 * s
        q.y = (M.m12 + M.m21) / s
        q.z = (M.m13 + M.m31) / s
    elseif M.m22 > M.m33 then
        local s = 2.0 * math.sqrt(1.0 + M.m22 - M.m11 - M.m33)
        q.w = (M.m13 - M.m31) / s
        q.x = (M.m12 + M.m21) / s
        q.y = 0.25 * s
        q.z = (M.m23 + M.m32) / s
    else
        local s = 2.0 * math.sqrt(1.0 + M.m33 - M.m11 - M.m22)
        q.w = (M.m21 - M.m12) / s
        q.x = (M.m13 + M.m31) / s
        q.y = (M.m23 + M.m32) / s
        q.z = 0.25 * s
    end

    local len = math.sqrt(q.w^2 + q.x^2 + q.y^2 + q.z^2)
    return {w = q.w / len, x = q.x / len, y = q.y / len, z = q.z / len}
end


function RCS_pulse(theta_e, omega, alpha)

    local u = 0.0

    -- Parabolic switching function S
    local S = theta_e + (omega * math.abs(omega)) / (2.0 * alpha)

    if math.abs(theta_e) < theta_db then
        if math.abs(omega) < omega_db then
            u = 0.0  -- Coast inside deadband
        else
            u = (omega > 0) and -1.0 or 1.0  -- Rate damping
        end

    elseif math.abs(omega) > omega_max then
        u = (omega > 0) and -1.0 or 1.0  -- Rate limit brake

    elseif S > 0 then
        u =-1.0   -- Demand Positive Torque when error/switching is positive
    else
        u = 1.0  -- Demand Negative Torque when error/switching is negative
    end
    
    return u
end

function RCS_yaw_pulse(theta_e, omega, alpha)

    local u = 0.0

    -- Switching function
    local S = theta_e - (omega * math.abs(omega)) / (2.0 * alpha)

    if math.abs(theta_e) < theta_db then

        if math.abs(omega) < omega_db then
            u = 0.0
        else
            -- Rate damping
            u = (omega > 0) and 1.0 or -1.0
        end

    elseif math.abs(omega) > omega_max then

        -- Rate limiting
        u = (omega > 0) and 1.0 or -1.0

    elseif S > 0 then

        u = 1.0

    else

        u = -1.0

    end

    return u
end


function DefineTargetAttitude(heading, pitch, roll, u_East, u_North, u_Up)
    -- ============================================================================
    -- PURE ORBITER-ALIGNED ENU ROTATION EQUATIONS
    -- ============================================================================
    
    local V1_E = -math.cos(heading) * math.cos(roll) + math.sin(heading) * math.sin(pitch) * math.sin(roll)
    
    local V1_N = math.sin(heading) * math.cos(roll)
             + math.cos(heading) * math.sin(pitch) * math.sin(roll)
    local V1_U = -math.cos(pitch) * math.sin(roll)
    
    
    local V3_E = math.sin(heading) * math.cos(pitch)
    local V3_N = math.cos(heading) * math.cos(pitch)
    local V3_U =  math.sin(pitch)

    -- Transform Column 1 into Global Star Frame
    local target_global_col1 = {
        x = (V1_E * u_East.x) + (V1_N * u_North.x) + (V1_U * u_Up.x),
        y = (V1_E * u_East.y) + (V1_N * u_North.y) + (V1_U * u_Up.y),
        z = (V1_E * u_East.z) + (V1_N * u_North.z) + (V1_U * u_Up.z)
    }

    -- Transform Column 3 into Global Star Frame
    local target_global_col3 = {
        x = (V3_E * u_East.x) + (V3_N * u_North.x) + (V3_U * u_Up.x),
        y = (V3_E * u_East.y) + (V3_N * u_North.y) + (V3_U * u_Up.y),
        z = (V3_E * u_East.z) + (V3_N * u_North.z) + (V3_U * u_Up.z)
    }
    
    return target_global_col1, target_global_col3
end

function get_prograde_attitude(v, ref, R_planet, u_Up)

    -- Planet pole: column 2 of the planet rotation matrix
    local u_Pole2 = vec.unit({
        x = R_planet.m12,
        y = R_planet.m22,
        z = R_planet.m32
    })

    -- Construct the column-2 horizontal reference frame
    local u_East2 = vec.unit(vec.crossp(u_Pole2, u_Up))
    local u_North2 = vec.crossp(u_Up, u_East2)

    -- Orbital velocity relative to the reference body
    local v_Prograde = v:get_relativevel(ref)

    -- Project orbital velocity onto the reference frame
    local prograde_East2  = vec.dotp(v_Prograde, u_East2)
    local prograde_North2 = vec.dotp(v_Prograde, u_North2)
    local prograde_Up2    = vec.dotp(v_Prograde, u_Up)

    -- Convert to Orbiter HORIZON components
    local horizon_x = -prograde_East2
    local horizon_z =  prograde_North2

    -- Calculate target attitude
    local prograde_heading = math.atan2(horizon_x, horizon_z)

    local horizontal_speed = math.sqrt(
        horizon_x * horizon_x +
        horizon_z * horizon_z
    )

    local prograde_pitch = math.atan2(
        prograde_Up2,
        horizontal_speed
    )

    local prograde_roll = 0.0

    return prograde_heading, prograde_pitch, prograde_roll

end

function RCS_control_attitude(target_pitch, target_yaw, target_roll)
    local ref = vi:get_gravityref()
    local R_planet = oapi.get_rotationmatrix(ref)
    local relPos = vi:get_relativepos(ref)
    local u_Up = vec.unit(relPos)

    local u_Pole = vec.unit({
    x = R_planet.m12,
    y = R_planet.m22,
    z = R_planet.m32
    })

    local u_East = vec.unit(vec.crossp(u_Pole, u_Up))
    local u_North = vec.crossp(u_Up, u_East)



    local test_col1, test_col3 = DefineTargetAttitude(-target_yaw, target_pitch, target_roll, u_East, u_North, u_Up)

    -- Column 2 is the orthogonal vertical cross-product anchor
    local test_up = vec.crossp(test_col3, test_col1) 

    local M_target = {
        m11 = test_col1.x,  m12 = test_up.x,  m13 = test_col3.x,
        m21 = test_col1.y,  m22 = test_up.y,  m23 = test_col3.y,
        m31 = test_col1.z,  m32 = test_up.z,  m33 = test_col3.z
    }

    -- Generate q_target and q_current simultaneously
    local q_target = matrix_to_quaternion(M_target)

    -- Generate current attitude quaternion
    local R = vi:get_rotationmatrix()

    -- Explicitly align Orbiter's native matrix to our named matrix layout
    local M_current = {
        m11 = R.m11,  m12 = R.m12,  m13 = R.m13,
        m21 = R.m21,  m22 = R.m22,  m23 = R.m23,
        m31 = R.m31,  m32 = R.m32,  m33 = R.m33
    }


    local q_current = matrix_to_quaternion(M_current)

    -- Calculate target-to-current error quaternion

    local q_err = q_mul(q_conj(q_current), q_target)

    -- Enforce Shortest Path (Mutate q_err directly so logs and control stay in sync)
    if q_err.w < 0 then
        q_err = { w = -q_err.w, x = -q_err.x, y = -q_err.y, z = -q_err.z }
    end



    -- Clamp w to avoid domain errors in acos
    local w_clamped = math.min(math.max(q_err.w, 0.0), 1.0)
    local angle_rad = 2.0 * math.acos(w_clamped)

    local pitch_err, yaw_err, roll_err = 0.0, 0.0, 0.0
    local vec_len = math.sqrt(q_err.x*q_err.x + q_err.y*q_err.y + q_err.z*q_err.z)

    if vec_len > 1e-6 and angle_rad > 1e-6 then
        local scale_rad = angle_rad / vec_len
        pitch_err = q_err.x * scale_rad  -- Rotation about local X (Pitch)
        yaw_err   = q_err.y * scale_rad  -- Rotation about local Y (Yaw)
        roll_err  = q_err.z * scale_rad  -- Rotation about local Z (Roll)
    end

    
    -- Calculate Angular Acceleration Capabilities (alpha)
    local current_mass = vi:get_mass()
    local pitch_I = pitch_PMI * current_mass
    local pitch_alpha = (RCS_pitch_torque * 2.0) / pitch_I

    local yaw_I = yaw_PMI * current_mass
    local yaw_alpha = (RCS_yaw_torque * 2.0) / yaw_I

    local roll_I = roll_PMI * current_mass
    local roll_alpha = RCS_roll_torque / roll_I

    -- Get Current Body Angular Velocity
    local ang_vel = vi:get_angvel()

    -- Deadbands for axis stage-switching
    local deadband_angle = math.rad(0.1)  -- 0.1 degrees
    local deadband_rate  = 0.002          -- Clean crawl rate

    -- Initialize all hardware commands to zero
    local u_pitch, u_yaw, u_roll = 0.0, 0.0, 0.0

    -- Yaw
    if math.abs(yaw_err) > deadband_angle or math.abs(ang_vel.y) > deadband_rate then
        
        u_yaw = RCS_yaw_pulse(yaw_err, ang_vel.y, yaw_alpha)
        set_hardware_yaw_actuation(vi, u_yaw)
    end

    -- Pitch Convergence
    if math.abs(pitch_err) > deadband_angle or math.abs(ang_vel.x) > deadband_rate then
        u_pitch = RCS_pulse(pitch_err, ang_vel.x, pitch_alpha)
        set_hardware_pitch_actuation(vi, u_pitch)
    end

    -- Roll
    if math.abs(roll_err) > deadband_angle or math.abs(ang_vel.z) > deadband_rate then
        u_roll = RCS_pulse(roll_err, ang_vel.z, roll_alpha)
        set_hardware_roll_actuation(vi, u_roll) 
    end
end



function clbk_prestep(simt, simdt, mjd)
    
    oapi.dbg_out("KM16")

    -- Read live flight state values for monitoring only
    
    local angular_velocity = vi:get_angvel()
    local current_pitch_rate = angular_velocity.x
    local y_rate = angular_velocity.y  -- yaw
    local z_rate = angular_velocity.z  -- roll

    -- Get guidance packet from guidance script
    local cmd = read_guidance_command()

    local error_d = - current_pitch_rate

    local error_dyaw = - y_rate

    
    -------------------------------------------------------
    -- Vector attitude controller diagnostic
    -------------------------------------------------------

    local current_body_vector_global =
        get_current_body_vector_global(vi)

    local target_body_vector_global =
        cmd.target_body_vector_global

   
    -------------------------------------------------------
    -- Calculate attitude error
    -------------------------------------------------------


    local cos_error = vec.dotp(current_body_vector_global, target_body_vector_global)

    -- Numerical protection
    if cos_error > 1 then cos_error = 1 end
    if cos_error < -1 then cos_error = -1 end

    local error_angle = math.acos(cos_error)

    local error_axis_global = vec.crossp(
        current_body_vector_global,
        target_body_vector_global
    )

    -- Normalise error axis

    local axis_length =
        math.sqrt(
            error_axis_global.x^2 +
            error_axis_global.y^2 +
            error_axis_global.z^2
        )

    if axis_length > 1e-8 then

        error_axis_global.x =
            error_axis_global.x / axis_length

        error_axis_global.y =
            error_axis_global.y / axis_length

        error_axis_global.z =
            error_axis_global.z / axis_length

    end


    -------------------------------------------------------
    -- Convert correction axis to vessel frame
    -------------------------------------------------------

    local error_axis_local =
        global_to_local(vi, error_axis_global)

    -------------------------------------------------------
    -- Vector controller estimate
    -------------------------------------------------------
    -- Resolve the rotation vector into the body pitch (X)
    -- and yaw (Y) axes. The minus signs produce corrective
    -- rather than reinforcing gimbal commands.

    local vector_pitch_error =
        -error_angle * error_axis_local.x

    local vector_yaw_error =
        -error_angle * error_axis_local.y



    ----------------------------------------------------
    -- Vector proportional errors
    ----------------------------------------------------

    local error_p    = vector_pitch_error
    local error_pyaw = vector_yaw_error

    local main_thrust_level = cmd.main_thruster

    -------------------------------------------------------
    -- Dynamic gain scheduling
    -------------------------------------------------------

    local mass = vi:get_mass()

    local commanded_thrust = MAX_MAIN_THRUST * main_thrust_level


    Kp, Kd, Kplant =
        GainSchedule.calculate(
            mass,
            commanded_thrust
        )

    -- Execute the core PD control equation
    -- Using same Kp and Kd for pitch and yaw. In reality, their moments of inertia are different, but not by much. I may at some point try calculating
    -- separate Kp and Kd for the two axes. If I implement roll, that has a rather lower moment of inertia and may need rather different values of Kp and Kd.
    -- Also, I will probably do roll using RCS which will use its own bang-bang phase space control so won't need Kp and Kd at all for roll.

    local pitch_control_output = (Kp * error_p) + (Kd * error_d)

    local yaw_control_output = (Kp * error_pyaw) + (Kd * error_dyaw)

    -- 5. Actuator Saturation Guard (Clipping hard at 5-degree limits)
    local pitch_is_saturated = "NO"
    if pitch_control_output > MAX_GIMBAL_RAD then
        pitch_control_output = MAX_GIMBAL_RAD
        pitch_is_saturated = "UP_LIMIT"
    elseif pitch_control_output < -MAX_GIMBAL_RAD then
        pitch_control_output = -MAX_GIMBAL_RAD
        pitch_is_saturated = "DN_LIMIT"
    end

    local yaw_is_saturated = "NO"
    if yaw_control_output > MAX_GIMBAL_RAD then
        yaw_control_output = MAX_GIMBAL_RAD
        yaw_is_saturated = "UP_LIMIT"
    elseif yaw_control_output < -MAX_GIMBAL_RAD then
        yaw_control_output = -MAX_GIMBAL_RAD
        yaw_is_saturated = "DN_LIMIT"
    end

    -- Apply to vertical flight layout (Y-Flight Vector)
    local gimbal_pitch = pitch_control_output -- pitch gimbal angle (theta)

    local gimbal_yaw = yaw_control_output  -- yaw gimbal angle (phi)

        -- Thrust direction in local vessel pitch frame:
        -- constructs a unit vector in the Y–Z plane using theta (pitch angle), and phi (yaw angle [0.0 for now])
        -- where cos(theta), sin(theta), cos(phi), sin(phi) define the rotated thrust axis in Orbiter’s local coordinates.
        -- _V is a helper function to create a vector object in Orbiter’s Lua API.
    
    -- local thrust_dir = _V(-math.cos(gimbal_pitch) * math.sin(gimbal_yaw), math.cos(gimbal_pitch) * math.cos(gimbal_yaw), math.sin(gimbal_pitch)) -- takes pitch and yaw into account

    -- Baseline thrust is along the Z-axis. 
    -- Pitch rotates around X (Z-Y plane). Yaw rotates around Y (Z-X plane).
    local thrust_dir = _V(
        math.cos(gimbal_pitch) * math.sin(gimbal_yaw), 
    -math.sin(gimbal_pitch), 
        math.cos(gimbal_pitch) * math.cos(gimbal_yaw)
    )


    vi:set_thrusterdir(th_main, thrust_dir)

    vi:set_thrusterlevel(th_main, main_thrust_level) 


    -------------------------------------------------------------------------
    -- UNIFIED 3-AXIS PHASE-SPACE CONTROLLER FRAMEWORK
    -------------------------------------------------------------------------
    -- RCS phase state trajectory and pulse direction variables
    local omega = 0.0
    local theta_e = 0.0
    local alpha = 0.0
    local u = 0.0

    local current_mass = vi:get_mass()

    if cmd.RCS_command == RCS_STATE.MANUAL then
        -- RCS pitch OFF
        -- Manual attitude control
        -- Safe Reset: Neutralise all relevant actuator lines every single frame
    -- Set all pitch thrusters to off
        for i = 1, 8 do vi:set_thrusterlevel(rcs_pitch[i], 0.0) end

        if is_pitching_down then
            
            -- --- BALANCED PITCH DOWN ACTUATION ---
            logline("Pitching down")
            vi:set_thrusterlevel(rcs_pitch[1], 1.0)
            vi:set_thrusterlevel(rcs_pitch[2], 1.0)
            vi:set_thrusterlevel(rcs_pitch[5], 1.0)
            vi:set_thrusterlevel(rcs_pitch[6], 1.0)
        elseif is_pitching_up then
           
            -- --- BALANCED PITCH UP ACTUATION ---
            local avx = vi:get_angvel().x
            logline(string.format("Pitching up -> w: %.6f", avx))
            vi:set_thrusterlevel(rcs_pitch[3], 1.0)
            vi:set_thrusterlevel(rcs_pitch[4], 1.0)
            vi:set_thrusterlevel(rcs_pitch[7], 1.0)
            vi:set_thrusterlevel(rcs_pitch[8], 1.0)
        end

        -- Neutralize all yaw thrusters
        -- Set all yaw thrusters to off
        for i = 1, 8 do vi:set_thrusterlevel(rcs_yaw[i], 0.0) end

        if is_yawing_right then
            -- Yaw RIGHT (+X force): Fire Left Nose Pair (rcs_yaw[3] & rcs_yaw[4])
            logline("Yawing right")
            vi:set_thrusterlevel(rcs_yaw[1], 1.0)
            vi:set_thrusterlevel(rcs_yaw[2], 1.0)
            vi:set_thrusterlevel(rcs_yaw[5], 1.0)
            vi:set_thrusterlevel(rcs_yaw[6], 1.0)

        elseif is_yawing_left then
            -- Yaw LEFT (-X force): Fire Right Nose Pair (rcs_yaw[1] & rcs_yaw[2])
            logline("Yawing left") 
            vi:set_thrusterlevel(rcs_yaw[3], 1.0)
            vi:set_thrusterlevel(rcs_yaw[4], 1.0)
            vi:set_thrusterlevel(rcs_yaw[7], 1.0)
            vi:set_thrusterlevel(rcs_yaw[8], 1.0)
        end

        

        -- Set all roll thrusters to off
        for i = 1, 8 do vi:set_thrusterlevel(rcs_roll[i], 0.0) end

        if is_rolling_right then     -- Roll RIGHT (CW)
            logline("Rolling right")
            vi:set_thrusterlevel(rcs_roll[1], 1.0)
            vi:set_thrusterlevel(rcs_roll[2], 1.0)
            vi:set_thrusterlevel(rcs_roll[5], 1.0)
            vi:set_thrusterlevel(rcs_roll[6], 1.0)
        elseif is_rolling_left then -- Roll LEFT (CCW)
            logline("Rolling left")
            vi:set_thrusterlevel(rcs_roll[3], 1.0)
            vi:set_thrusterlevel(rcs_roll[4], 1.0)
            vi:set_thrusterlevel(rcs_roll[7], 1.0)
            vi:set_thrusterlevel(rcs_roll[8], 1.0)
        end

   
    elseif cmd.RCS_command == RCS_STATE.AUTO then  
        logline("RCS_STATE.AUTO\n")

        local target_pitch = 0.0
        local target_yaw = 0.0
        local target_roll = 0.0

        if cmd.Attitude_command == ATTITUDE.GUIDANCE then
            -- Get target attitude from guidance packet
            logline("ATTITUDE.GUIDANCE\n")
            target_pitch = cmd.target_pitch
            target_yaw = cmd.target_yaw
            target_roll = cmd.target_roll

            RCS_control_attitude(target_pitch, target_yaw, target_roll)

        elseif cmd.Attitude_command == ATTITUDE.PROGRADE then
            logline("ATTITUDE.PROGRADE\n")
            -- Get target attitude from get_prograde_attitude
            local ref = vi:get_gravityref()
            local R_planet = oapi.get_rotationmatrix(ref)
            local relPos = vi:get_relativepos(ref)
            local u_Up = vec.unit(relPos)
           
            local pro_yaw, pro_pitch, pro_roll = get_prograde_attitude(vi, ref, R_planet, u_Up)
            target_pitch = pro_pitch
            target_yaw = pro_yaw
            target_roll = pro_roll

            RCS_control_attitude(target_pitch, target_yaw, target_roll)

            logline(string.format("Prograde p/y/r: %.2f/%.2f/%.2f\n", target_pitch, target_yaw, target_roll))

        

        
        elseif cmd.Attitude_command == ATTITUDE.ZERO_ROLL then  
            logline("RCS_STATE.ZERO_ROLL\n")

            local roll_err = cmd.roll_err
            local roll_I = roll_PMI * current_mass
            local roll_alpha = RCS_roll_torque / roll_I

            -- Get Current Body Angular Velocity
            local ang_vel = vi:get_angvel()

            -- Deadbands for axis stage-switching
            local deadband_angle = math.rad(0.1)  -- 0.1 degrees
            local deadband_rate  = 0.002          -- Clean crawl rate

            -- Initialize all hardware commands to zero
            local u_roll = 0.0

            
            -- Roll
            if math.abs(roll_err) > deadband_angle or math.abs(ang_vel.z) > deadband_rate then
                u_roll = RCS_pulse(roll_err, ang_vel.z, roll_alpha)
                set_hardware_roll_actuation(vi, u_roll) 
            end
        end
    end

    logline(string.format("RCS command: %.0f, Attitude command: %.0f\n", 
    cmd.RCS_command, cmd.Attitude_command))

    -----------------------------------------------------
     -- Engine bays and landing gear animations
    -----------------------------------------------------

    -- Initialize if it hasn't run yet

    if not anim_gear then
        init_spacecraft3_animations(vi)
    end

    -- Process execution timelines smoothly across frames
    if gear_dir ~= 0 then
        local deployment_speed = 1.0 / GEAR_DURATION
        gear_state = gear_state + (gear_dir * deployment_speed * simdt)

        -- Firm boundary constraint capturing
        if gear_target == 1 and gear_state >= 1.0 then
            gear_state = 1.0
            gear_dir = 0
            oapi.dbg_out("LANDING GEAR SYSTEM: Fully Deployed & Locked.")
        elseif gear_target == 0 and gear_state <= 0.0 then
            gear_state = 0.0
            gear_dir = 0
            oapi.dbg_out("LANDING GEAR SYSTEM: Retracted and Stowed.")
        end

        -- Push coordinates directly into Orbiter's renderer engine instance
        vi:set_animation(anim_gear, gear_state)
    end



    if beng_dir ~= 0 then
        local speed = 1.0 / BENG_DURATION
        beng_state = beng_state + (beng_dir * speed * simdt)

        -- Clean boundary snapping
        if beng_target == 1 and beng_state >= 1.0 then
            beng_state = 1.0
            beng_dir = 0
            oapi.dbg_out("ENGINE DOORS: Fully Deployed.")
        elseif beng_target == 0 and beng_state <= 0.0 then
            beng_state = 0.0
            beng_dir = 0
            oapi.dbg_out("ENGINE DOORS: Fully Sealed.")
        end

        -- Push directly to the engine renderer
        vi:set_animation(anim_beng, beng_state)
    end


    if seng_dir ~= 0 then
        local speed = 1.0 / SENG_DURATION
        seng_state = seng_state + (seng_dir * speed * simdt)

        -- Boundary limits tracking
        if seng_target == 1 and seng_state >= 1.0 then
            seng_state = 1.0
            seng_dir = 0
            oapi.dbg_out("AUX ENGINE DOORS: Fully Open.")
        elseif seng_target == 0 and seng_state <= 0.0 then
            seng_state = 0.0
            seng_dir = 0
            oapi.dbg_out("AUX ENGINE DOORS: Fully Closed.")
        end

        vi:set_animation(anim_seng, seng_state)
    end

    if dock_dir ~= 0 then
        local speed = 1.0 / DOCK_DURATION
        dock_state = dock_state + (dock_dir * speed * simdt)

        if dock_target == 1 and dock_state >= 1.0 then
            dock_state = 1.0
            dock_dir = 0
            oapi.dbg_out("DOCKING HATCH: Fully Open.")
        elseif dock_target == 0 and dock_state <= 0.0 then
            dock_state = 0.0
            dock_dir = 0
            oapi.dbg_out("DOCKING HATCH: Fully Sealed.")
        end

        vi:set_animation(anim_dock, dock_state)
    end

    --logline(string.format("RCS_STATE = %.0f", cmd.RCS_command))
            
end


function clbk_consumebufferedkey(key, down, kstate)
    -- Only act on the downward structural stroke of the keypress
    if not down then return false end

    if key == OAPI_KEY.G then
        if gear_target == 0 then
            gear_target = 1
            gear_dir = 1   -- Establish deployment vector direction
            oapi.dbg_out("LANDING GEAR SYSTEM: Deployment initiated...")
        else
            gear_target = 0
            gear_dir = -1  -- Establish retraction vector direction
            oapi.dbg_out("LANDING GEAR SYSTEM: Retraction initiated...")
        end
        return true -- Successfully intercepted and consumed
    end

    if key == OAPI_KEY.NUMPAD1 then
        if beng_target == 0 then
            beng_target = 1
            beng_dir = 1   -- Opening vector
            oapi.dbg_out("ENGINE DOORS: Opening sequence triggered...")
        else
            beng_target = 0
            beng_dir = -1  -- Closing vector
            oapi.dbg_out("ENGINE DOORS: Closing sequence triggered...")
        end
        return true
    end

    if key == OAPI_KEY.NUMPAD2 then
        if seng_target == 0 then
            seng_target = 1
            seng_dir = 1   -- Expand open
            oapi.dbg_out("AUX ENGINE DOORS: Opening sequence activated...")
        else
            seng_target = 0
            seng_dir = -1  -- Retract shut
            oapi.dbg_out("AUX ENGINE DOORS: Closing sequence activated...")
        end
        return true
    end

    if key == OAPI_KEY.K then
        if dock_target == 0 then
            dock_target = 1
            dock_dir = 1   -- Sliding open
            oapi.dbg_out("DOCKING HATCH: Opening...")
        else
            dock_target = 0
            dock_dir = -1  -- Sliding closed
            oapi.dbg_out("DOCKING HATCH: Closing...")
        end
        return true
    end

    return false
end



function clbk_consumedirectkey(kstate)
    is_pitching_up   = oapi.keydown(kstate, OAPI_KEY.DOWN)
    is_pitching_down = oapi.keydown(kstate, OAPI_KEY.UP)
    is_yawing_left   = oapi.keydown(kstate, OAPI_KEY.LEFT)
    is_yawing_right  = oapi.keydown(kstate, OAPI_KEY.RIGHT)
    
    -- Poll standard Numpad Roll keys
    is_rolling_left  = oapi.keydown(kstate, OAPI_KEY.NUMPAD4)
    is_rolling_right = oapi.keydown(kstate, OAPI_KEY.NUMPAD6)

    -- If any active attitude key is held, consume the frame action safely
    if is_pitching_up or is_pitching_down or is_yawing_left or is_yawing_right or is_rolling_left or is_rolling_right then
        return true
    end

    return false
end























