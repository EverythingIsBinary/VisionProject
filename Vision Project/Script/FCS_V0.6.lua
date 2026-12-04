
-- ===================================================
-- KANKOH MARU FLIGHT CONTROL SYSTEM
-- FCS.lua
-- Prototype 0.6
-- Added pilot selection of guidance script
-- ===================================================

local temp = os.getenv("TEMP") or "."

local command_file = temp .. "\\orbiter_fcs_command.txt"
local status_file  = temp .. "\\orbiter_fcs_status.txt"


-- ---------------------------------------------------
-- Programme state
-- ---------------------------------------------------

local active_programme = nil
local programme_frames = 0

local vigs16_job = nil
local vigs16_monitor_active = false

local STAGE_DURATION = 600

local vigs16_stop_requested = false

local allowed_guidance_scripts = {
    VIGS16_Moon = true,
    VIGS16_Earth = true
}

local active_vigs16_script = nil


-- ---------------------------------------------------
-- Status reporting
-- ---------------------------------------------------

local function send_status(message)

    local file = io.open(status_file, "w")

    if file then
        file:write(message .. "\n")
        file:close()
    end

end


-- ---------------------------------------------------
-- Dummy Launch programme
-- ---------------------------------------------------

local function launch()

    active_programme = "LAUNCH"
    programme_frames = 0

    send_status("LAUNCH: PREPARING")

end


local function update_launch()

    programme_frames = programme_frames + 1

    if programme_frames == STAGE_DURATION then

        send_status("LAUNCH: STAGE 2")

    elseif programme_frames >= STAGE_DURATION * 2 then

        active_programme = nil

        send_status("COMPLETE")

    end

end


-- ---------------------------------------------------
-- Land programme
-- ---------------------------------------------------

local function land()

    active_programme = "LAND"
    programme_frames = 0

    send_status("LAND: APPROACH")

end


local function update_land()

    programme_frames = programme_frames + 1

    if programme_frames == STAGE_DURATION then

        send_status("LAND: STAGE 2")

    elseif programme_frames >= STAGE_DURATION * 2 then

        active_programme = nil

        send_status("COMPLETE")

    end

end


-- ---------------------------------------------------
-- Programme update dispatcher
-- ---------------------------------------------------

local function update_programme()

    if active_programme == "LAUNCH" then

        update_launch()

    elseif active_programme == "LAND" then

        update_land()

    end

end


-- ---------------------------------------------------
-- Start VIGS16 guidance programme
-- ---------------------------------------------------

local function start_vigs16(script_name)

    if not allowed_guidance_scripts[script_name] then
        send_status("UNKNOWN GUIDANCE SCRIPT")
        return
    end

    local script_path = "./Script/" .. script_name .. ".lua"

    local programme_loader, load_error = loadfile(script_path)

    if not programme_loader then
        send_status("VIGS16 LOAD FAILED: " .. tostring(load_error))
        return
    end

    local test_programme = programme_loader()

    if type(test_programme) ~= "function" then
        send_status(script_name .. ": NOT A FUNCTION")
        return
    end

    active_programme = "VIGS16"
    active_vigs16_script = script_name

    send_status(script_name .. ": STARTING")

    vigs16_stop_requested = false

    vigs16_job = proc.bg(function()

        test_programme(function()
            return vigs16_stop_requested
        end)

    end)

    vigs16_monitor_active = true

    send_status(script_name .. ": RUNNING")

end


-- ---------------------------------------------------
-- Command processing
-- ---------------------------------------------------

local function check_command()

    local file = io.open(command_file, "r")

    if not file then
        return
    end

    local command = file:read("*l")
    file:close()

    os.remove(command_file)

    if command == nil then
        return
    end

   local action, argument = string.match(command, "^(%S+)%s*(%S*)$")

    if action == "STOP" then

        if active_programme == "VIGS16" then

            vigs16_stop_requested = true
            send_status("VIGS16 STOP REQUESTED")

        else

            send_status("NO ACTIVE PROGRAMME")

        end

         return

    end


    if active_programme ~= nil then
        return
    end

    if action == "LAUNCH" then

        start_vigs16(argument)

    elseif action == "LAND" then

        land()

    else

        send_status("UNKNOWN COMMAND")

    end

end


-- ---------------------------------------------------
-- Monitor VIGS16_Test
-- ---------------------------------------------------

local function monitor_vigs16()

    if not vigs16_monitor_active then
        return
    end

    local co = branch[vigs16_job]

    if coroutine.status(co) == "dead" then

        if vigs16_stop_requested then

            send_status(active_vigs16_script .. ": STOPPED")

        else

                send_status(active_vigs16_script .. ": FAILED")

        end

        vigs16_monitor_active = false
        vigs16_job = nil
        active_programme = nil
        vigs16_stop_requested = false
        active_vigs16_script = nil

    end

end


-- ---------------------------------------------------
-- Initialisation
-- ---------------------------------------------------

send_status("READY")

term.out("KANKOH MARU FCS INITIALISED")
term.out("Waiting for MFD commands...")


-- ---------------------------------------------------
-- Main loop
-- ---------------------------------------------------

while true do

    check_command()

    update_programme()

    proc.skip()

    monitor_vigs16()

end
