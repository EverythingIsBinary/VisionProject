-- ================================================================
-- KM13_GAIN_SCHED.lua
--
-- Dynamic PD gain scheduling for KM13 main engine gimbal control
-- ================================================================


local GainSchedule = {}


-- Orbiter PMI interpretation verified experimentally

local PMI = 42.24


-- Distance from COG to engine gimbal plane

local MOMENT_ARM = 9.0 -- 15.6


-- Desired closed-loop response

local ZETA = 1.0
local WN = 0.8



function GainSchedule.calculate(mass, thrust)

    -- Rotational inertia

    local inertia = mass * PMI


    -- Current plant gain

    local Kplant = (thrust * MOMENT_ARM) / inertia


    if Kplant < 1e-8 then
        return 0, 0, Kplant
    end


    local Kp = (WN * WN) / Kplant

    local Kd = (2 * ZETA * WN) / Kplant


    return Kp, Kd, Kplant

end


return GainSchedule