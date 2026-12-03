
-- ===================================================
-- Kankoh Maru Flight Computer MFD
-- Version 0.8
-- Three-panel Flight Overview
-- ===================================================

local temp = os.getenv("TEMP") or "."

local fcs_command_file = temp .. "\\orbiter_fcs_command.txt"
local fcs_status_file  = temp .. "\\orbiter_fcs_status.txt"

local button_message = "NO COMMAND"
local fcs_status = "WAITING"

-- Available guidance programmes
local guidance_scripts = {
    "VIGS16_Moon",
    "VIGS16_Earth"
}

local selected_guidance_script = 1

-- Send a command to the FCS
local function send_fcs_command(command)

    local file = io.open(fcs_command_file, "w")

    if not file then
        return false
    end

    file:write(command .. "\n")
    file:close()

    return true
end

-- Read the latest FCS status
local function read_fcs_status()

    local file = io.open(fcs_status_file, "r")

    if not file then
        return "NO FCS"
    end

    local status = file:read("*l")
    file:close()

    return status or "NO STATUS"
end

-- MFD button labels
function buttonlabel(bt)

    if bt == 0 then
        return "LCH"

    elseif bt == 1 then
        return "LND"

    elseif bt == 2 then
        return "STP"

    elseif bt == 3 then
        return "SEL"

    end

    return nil

end


-- MFD button menu
function buttonmenu()

    return {
        {l1 = "Run Launch programme",      sel = "l"},
        {l1 = "Run Land programme",        sel = "d"},
        {l1 = "Stop active programme",     sel = "s"},
        {l1 = "Select guidance programme", sel = "e"}
    }, 4

end


-- Handle button presses
function consumebutton(bt,event)

    if bt < 0 or bt > 3 then
        return false
    end

    if event % PANEL_MOUSE.LBPRESSED == PANEL_MOUSE.LBDOWN then

        if bt == 0 then

            send_fcs_command("LAUNCH " .. guidance_scripts[selected_guidance_script])

        elseif bt == 1 then

            send_fcs_command("LAND")

        elseif bt == 2 then

            send_fcs_command("STOP")

        elseif bt == 3 then

            selected_guidance_script =
                (selected_guidance_script % #guidance_scripts) + 1

        end

        return true

    end

    return false

end

local function draw_panel(skp, x, y, w, h)

    skp:line(x,     y,     x + w, y)
    skp:line(x,     y + h, x + w, y + h)
    skp:line(x,     y,     x,     y + h)
    skp:line(x + w, y,     x + w, y + h)

end

local function read_guidance_modes()

    local temp_dir = os.getenv("TEMP") or "."
    local file_path = temp_dir .. "\\orbiter_command_packet.txt"

    local file = io.open(file_path, "r")

    if not file then
        return nil, nil
    end

    local rcs_command
    local attitude_command

    for i = 1, 12 do

        local line = file:read("*l")

        if not line then
            file:close()
            return nil, nil
        end

        if i == 11 then
            rcs_command = tonumber(line)
        elseif i == 12 then
            attitude_command = tonumber(line)
        end

    end

    file:close()

    return rcs_command, attitude_command

end

local function get_rcs_name(command)

    local names = {
        [0] = "MANUAL",
        [1] = "PITCH",
        [2] = "YAW",
        [3] = "ROLL",
        [4] = "AUTO"
    }

    return names[command] or "UNKNOWN"

end


local function get_attitude_name(command)

    local names = {
        [0] = "GUIDANCE",
        [1] = "PROGRADE",
        [2] = "ZERO_ROLL"
    }

    return names[command] or "UNKNOWN"

end


local function read_guidance_state()

    local temp_dir = os.getenv("TEMP") or "."
    local file_path = temp_dir .. "\\orbiter_mfd_status.txt"

    local file = io.open(file_path, "r")

    if not file then
        return nil
    end

    local line = file:read("*l")

    file:close()

    return tonumber(line)

end


local function get_guidance_state_name(state)

    local names = {
        [1] = "ASCENT",
        [2] = "IGS",
        [3] = "CIRCULARISE",
        [4] = "PARKING ORBIT",
        [5] = "PITCH RATE",
        [7] = "DONE"
    }

    return names[state] or "UNKNOWN"

end

--------------------------
-- TEMP
--------------------------
local test_counter = 0
local test_started = false

function update(skp)

    local ch, cw = skp:get_charsize()

    fcs_status = read_fcs_status()

    local vi = vessel.get_focusinterface()

    local altitude = vi:get_altitude(ALTMODE.MEANRAD)
    local altitude_km = altitude / 1000

    -- Orbital speed
    local reference = vi:get_gravityref()
    local orbital_velocity = vi:get_relativevel(reference)

    local orbital_speed = math.sqrt(
        orbital_velocity.x * orbital_velocity.x +
        orbital_velocity.y * orbital_velocity.y +
        orbital_velocity.z * orbital_velocity.z
    )

    -- Attitude
    local heading = math.deg(vi:get_yaw())
    local pitch   = math.deg(vi:get_pitch())
    local roll    = -math.deg(vi:get_bank()) -- minus makes my roll match Orbiter Surface MFD which shows R(ight) or L(left)

    local rcs_command, attitude_command = read_guidance_modes()

    local rcs_text = "N/A"
    local attitude_text = "N/A"

    if rcs_command ~= nil then
        rcs_text = get_rcs_name(rcs_command)
        attitude_text = get_attitude_name(attitude_command)
    end

    local guidance_state = read_guidance_state()

    local guidance_text = "N/A"

    if guidance_state ~= nil then
        guidance_text = get_guidance_state_name(guidance_state)
    end

    -- -----------------------------------------------
    -- Display geometry
    -- -----------------------------------------------

    local left = 2 * cw

    local col1 = left
    local col2 = left + 17 * cw

    local panel_w = 16 * cw
    local full_w  = 33 * cw

    local top_y    = 4 * ch
    local bottom_y = 12 * ch

    local top_h    = 7 * ch
    local bottom_h = 7 * ch

    -- -----------------------------------------------
    -- Display settings
    -- -----------------------------------------------

    mfd:set_title(skp, "KANKOH MARU")
    skp:set_backgroundmode(SKP.TRANSPARENT)

    -- -----------------------------------------------
    -- Header
    -- -----------------------------------------------

    skp:set_textcolor(0xffffff)

    -- skp:text(left, 2 * ch, "KANKOH MARU", 11)

    skp:set_textcolor(0x00ff00)

    skp:text(left + 23 * cw, 2 * ch, "FC-MFD 01", 9)

    skp:line(left, 3 * ch, left + full_w, 3 * ch)

    -- -----------------------------------------------
    -- Panel outlines
    -- -----------------------------------------------

    skp:set_textcolor(0x00ff00)

    draw_panel(skp, col1, top_y, panel_w, top_h)
    draw_panel(skp, col2, top_y, panel_w, top_h)
    draw_panel(skp, left, bottom_y, full_w, bottom_h)

    -- -----------------------------------------------
    -- PANEL 1: FLIGHT COMPUTER
    -- -----------------------------------------------

    skp:set_textcolor(0xffffff)

    skp:text(col1 + 0.5 * cw, top_y + ch,
             "FLIGHT COMPUTER", 15)

    skp:set_textcolor(0x00ff00)

    skp:text(col1 + cw, top_y + 2 * ch,
             "SELECTED PROG:", 16)

    skp:set_textcolor(0x00ff00)

    local selected_script = guidance_scripts[selected_guidance_script]

    skp:text(col1 + cw, top_y + 3 * ch,
             selected_script, #selected_script)

    skp:text(col1 + cw, top_y + 4 * ch,
             "MISSION PHASE", 13)

    skp:set_textcolor(0x00ff00)

    --[[ skp:text(col1 + cw, top_y + 5 * ch,
             "PARKING ORBIT", 13) ]]

    skp:text(col1 + cw, top_y + 5 * ch,
         guidance_text, 16)

    -- -----------------------------------------------
    -- PANEL 2: ORBIT
    -- -----------------------------------------------

    skp:set_textcolor(0xffffff)

    skp:text(col2 + cw, top_y + ch,
             "ORBIT", 5)

    skp:set_textcolor(0x00ff00)

    skp:text(col2 + cw, top_y + 2 * ch,
             "TYPE: CIRCULAR", 14)

    --[[ skp:text(col2 + cw, top_y + 3 * ch,
             "ALT: 100.2 km", 13) ]]

    skp:text(col2 + cw, top_y + 3 * ch,
         string.format("ALT: %6.1f km", altitude_km), 14)

    --[[ skp:text(col2 + cw, top_y + 4 * ch,
             "VEL: 1634 m/s", 13) ]]

    skp:text(col2 + cw, top_y + 4 * ch,
         string.format("VEL: %.0f m/s", orbital_speed), 14)

    -- -----------------------------------------------
    -- PANEL 3: ATTITUDE CONTROL
    -- -----------------------------------------------

    skp:set_textcolor(0xffffff)

    skp:text(left + cw, bottom_y + ch,
             "ATTITUDE CONTROL", 16)

    skp:set_textcolor(0x00ff00)

    -- Left column
    --[[ skp:text(left + cw, bottom_y + 3 * ch,
             "RCS: GO", 7)

    skp:text(left + cw, bottom_y + 4 * ch,
             "MODE: PROGRADE", 14) ]]

    skp:text(left + cw, bottom_y + 3 * ch,
         "RCS: " .. rcs_text, 11)

    skp:text(left + cw, bottom_y + 4 * ch,
         "MODE: " .. attitude_text, 16)

    -- Right column
    --[[ skp:text(left + 20 * cw, bottom_y + 3 * ch,
             "HDG: 117.4", 10)

    skp:text(left + 20 * cw, bottom_y + 4 * ch,
             "PITCH: +1.7", 11)

    skp:text(left + 20 * cw, bottom_y + 5 * ch,
             "ROLL: +2.0", 11) ]]

    skp:text(left + 17 * cw, bottom_y + 3 * ch,
         string.format("HDG: %+.1f", heading), 10)

    skp:text(left + 17 * cw, bottom_y + 4 * ch,
         string.format("PITCH: %+.1f", pitch), 12)

    skp:text(left + 17 * cw, bottom_y + 5 * ch,
         string.format("ROLL: %+.1f", roll), 10)

    local fcs_message = "FCS: " .. fcs_status
    
    skp:text(col1 + cw, top_y + 6 * ch,
         fcs_message, #fcs_message)

    --[[ skp:text(col1 + cw, top_y + 3 * ch,
         button_message, #button_message)
 ]]
    --[[ local run_status = "RUN: " .. type(run)
    skp:text(left, 20 * ch, run_status, 12) ]]

    --[[ local run_info = debug.getinfo(run)
local run_source = run_info and run_info.source or "UNKNOWN"

skp:text(left, 20 * ch, run_source, 30) ]]

--[[ local found = 0

for k, v in pairs(oapi) do
    if string.find(string.lower(k), "script")
       or string.find(string.lower(k), "lua")
       or string.find(string.lower(k), "interpreter") then

        found = found + 1
        skp:text(left, (20 + found) * ch,
                 k .. " = " .. tostring(v), 40)
    end
end

if found == 0 then
    skp:text(left, 21 * ch, "No matching oapi functions", 30)
end ]]

    --[[ skp:text(left, 20 * ch,
         "proc: " .. tostring(proc), 30)

skp:text(left, 21 * ch,
         "proc.bg: " .. tostring(proc and proc.bg), 30)

skp:text(left, 22 * ch,
         "proc.skip: " .. tostring(proc and proc.skip), 30)
 ]]
         --[[ if not test_started then
    test_started = true

    proc.bg(function()
        while true do
            test_counter = test_counter + 1
            --proc.skip()
            coroutine.yield()
        end
    end)
end

skp:text(left, 20 * ch,
         "BACKGROUND TEST: " .. tostring(test_counter), 35) ]]


    return true

end
