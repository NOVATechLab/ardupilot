-- Steering rack control
-- Potentiometer: PB0 (ADC1_INP9)
-- Drive (JRVS_RACK_DRV):
--   0 = two relays:            RELAY1 (PE8) = LEFT, RELAY2 (PE7) = RIGHT
--   1 = Cytron MD20A (PWM+DIR): RELAY1 (PE8) = PWM (held HIGH = 100%), RELAY2 (PE7) = DIR
--   2 = Cytron MD20A + software slowdown near center (soft/low-frequency chop
--       of the PWM pin, NOT a true hardware PWM - PE8 has no timer channel in
--       this hwdef and AP_Scripting has no API to set an output's carrier
--       frequency, so a real 1-20kHz PWM is not achievable from Lua; see
--       debug/STEERING_RACK_README.md for details)
-- Steering command: SRV_Channels output ch1 (GroundSteering, SERVO1_FUNCTION=26)
-- Alignment on/off: JRVS_RACK_OL, switchable in flight via an RCx_OPTION=300 channel

-- ── Parameters (visible in GCS under JRVS_ tab) ──────────────────────────
local PARAM_TABLE_KEY    = 72
local PARAM_TABLE_PREFIX = "JRVS_"

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 12),
    "RACK: failed to add param table")
assert(param:add_param(PARAM_TABLE_KEY, 1,  "RACK_V_MIN",   2.00), "RACK: param 1")
assert(param:add_param(PARAM_TABLE_KEY, 2,  "RACK_V_CTR",   2.62), "RACK: param 2")
assert(param:add_param(PARAM_TABLE_KEY, 3,  "RACK_V_MAX",   3.26), "RACK: param 3")
assert(param:add_param(PARAM_TABLE_KEY, 4,  "RACK_DB_C",    0.07), "RACK: param 4")
assert(param:add_param(PARAM_TABLE_KEY, 5,  "RACK_DB_M",    0.04), "RACK: param 5")
assert(param:add_param(PARAM_TABLE_KEY, 6,  "RACK_OL",      0),    "RACK: param 6")
assert(param:add_param(PARAM_TABLE_KEY, 7,  "RACK_DRV",     0),    "RACK: param 7")
assert(param:add_param(PARAM_TABLE_KEY, 8,  "RACK_REV_MS",  500),  "RACK: param 8")
assert(param:add_param(PARAM_TABLE_KEY, 9,  "RACK_STL_MS",  500),  "RACK: param 9")
assert(param:add_param(PARAM_TABLE_KEY, 10, "RACK_STL_V",   0.01), "RACK: param 10")
assert(param:add_param(PARAM_TABLE_KEY, 11, "RACK_SLW_V",   0.15), "RACK: param 11")
assert(param:add_param(PARAM_TABLE_KEY, 12, "RACK_SLW_PC",  40),   "RACK: param 12")

-- Full names: JRVS_RACK_V_MIN, JRVS_RACK_V_CTR, JRVS_RACK_V_MAX
--             JRVS_RACK_DB_C (deadband at center),  JRVS_RACK_DB_M (deadband while moving)
--             JRVS_RACK_OL   (0=alignment on/closed loop, 1=alignment off/open loop)
--             JRVS_RACK_DRV  (0=two relays LEFT/RIGHT, 1=Cytron PWM+DIR, 2=Cytron + soft slowdown)
--             JRVS_RACK_REV_MS (0-2000ms, pause before reversing direction)
--             JRVS_RACK_STL_MS (200-2000ms, stall detection window)
--             JRVS_RACK_STL_V  (0.005-0.05V, minimum pot movement required within STL_MS)
--             JRVS_RACK_SLW_V  (0.05-0.5V, distance from center where slowdown engages, DRV=2 only)
--             JRVS_RACK_SLW_PC (20-100%, reduced duty while slowing down, DRV=2 only)
local p_v_min  = Parameter(); p_v_min:init("JRVS_RACK_V_MIN")
local p_v_ctr  = Parameter(); p_v_ctr:init("JRVS_RACK_V_CTR")
local p_v_max  = Parameter(); p_v_max:init("JRVS_RACK_V_MAX")
local p_db_c   = Parameter(); p_db_c:init("JRVS_RACK_DB_C")
local p_db_m   = Parameter(); p_db_m:init("JRVS_RACK_DB_M")
local p_ol     = Parameter(); p_ol:init("JRVS_RACK_OL")
local p_drv    = Parameter(); p_drv:init("JRVS_RACK_DRV")
local p_rev_ms = Parameter(); p_rev_ms:init("JRVS_RACK_REV_MS")
local p_stl_ms = Parameter(); p_stl_ms:init("JRVS_RACK_STL_MS")
local p_stl_v  = Parameter(); p_stl_v:init("JRVS_RACK_STL_V")
local p_slw_v  = Parameter(); p_slw_v:init("JRVS_RACK_SLW_V")
local p_slw_pc = Parameter(); p_slw_pc:init("JRVS_RACK_SLW_PC")

-- ── Constants ─────────────────────────────────────────────────────────────
local RELAY_LEFT   = 0   -- RELAY1 = PE8 (relay instance is 0-based!)
local RELAY_RIGHT  = 1   -- RELAY2 = PE7
local MD_PWM       = 0   -- Cytron: same RELAY1/PE8 pin, used as the PWM (enable) input
local MD_DIR       = 1   -- Cytron: same RELAY2/PE7 pin, used as DIR (HIGH = RIGHT)
local DRV_RELAY       = 0
local DRV_CYTRON      = 1
local DRV_CYTRON_SLOW = 2
local SOFT_PWM_PERIOD_MS = 100 -- software chop period for DRV=2 slowdown (NOT true HW PWM)
local POT_CHANNEL  = 9   -- ADC1_INP9 = PB0
local FUNC_STEERING = 26 -- SRV_Channel k_steering (GroundSteering), NOT a channel index
local PWM_MIN      = 1100
local PWM_CENTER   = 1500
local PWM_MAX      = 1900
local PWM_DEADBAND = 50  -- joystick center deadband (µs)
local HW_GUARD     = 0.05 -- stop relay when within 50mV of hard limit
local RC_AUX_ALIGN = 300 -- RC_Channel AUX_FUNC SCRIPTING_1: alignment on/off switch

local pot = analog:channel()
assert(pot:set_pin(POT_CHANNEL), "RACK: invalid analog pin")

local last_state = nil  -- "LEFT" / "RIGHT" / "CENTER" / "LIMIT_MAX" / "LIMIT_MIN" / "BLOCKED" / ...
local log_counter = 0   -- throttles the periodic GCS status message
local sw_prev = nil     -- last seen alignment switch position (nil = none seen yet)

-- Direction codes used in the dataflash STRK log and as DIR_STOP sentinel for "no block"
local DIR_STOP  = 0
local DIR_RIGHT = 1
local DIR_LEFT  = 2

-- ── Drive helpers ─────────────────────────────────────────────────────────
-- Both drivers use the same two pins, only their meaning differs:
--   relays: PE8 = LEFT coil, PE7 = RIGHT coil
--   Cytron: PE8 = PWM held fully on/off (or software-chopped for DRV=2), PE7 = DIR
local drv_dir = DIR_STOP     -- direction actually being driven right now
local drv_type = nil         -- JRVS_RACK_DRV the pins were last driven for

-- Pause-before-reverse (JRVS_RACK_REV_MS): counted from the moment the motor
-- actually stopped, not from the reversal request. Only a direction opposite
-- to the last one driven is held; the same direction, or any direction once
-- REV_MS has elapsed since the stop, starts immediately.
local last_dir     = DIR_STOP     -- last non-stop direction actually driven
local stop_time_ms = -1000000     -- millis() when drive last transitioned to STOP

-- Stall protection (JRVS_RACK_STL_MS/STL_V): the pot must move at least STL_V
-- within every STL_MS window while a direction is actively driven, otherwise
-- that direction is stalled (obstruction, slipping coupler, jammed mechanics).
local stall_ref_v       = nil      -- pot voltage at the start of the current window
local stall_ref_t       = 0        -- millis() the window/reference was last reset
local stall_dir         = DIR_STOP -- direction the current window belongs to
local stall_blocked_dir = DIR_STOP -- direction currently refused after a stall (DIR_STOP = none)
local stall_retry_full  = false    -- true while probing at 100% after a stall at reduced speed
local current_duty      = 1.0      -- duty actually applied to drv_dir this tick (DRV=2 only)

local function drive_pins(dir, duty)
    local t = p_drv:get()
    if t ~= drv_type then
        -- driver changed (or first call): both pins low before reinterpreting
        -- them - a Cytron "RIGHT" (PE7+PE8 high) would be both coils in relay mode
        relay:off(RELAY_LEFT)
        relay:off(RELAY_RIGHT)
        drv_type = t
        local msg = "RACK: driver relays"
        if t == DRV_CYTRON then
            msg = "RACK: driver Cytron PWM+DIR"
        elseif t == DRV_CYTRON_SLOW then
            msg = "RACK: driver Cytron PWM+DIR (soft slowdown)"
        end
        gcs:send_text(6, msg)
        return
    end
    if t == DRV_CYTRON or t == DRV_CYTRON_SLOW then
        if dir == DIR_STOP then
            relay:off(MD_PWM)
        else
            -- DIR first, then enable, so the bridge never starts the wrong way
            if dir == DIR_RIGHT then relay:on(MD_DIR) else relay:off(MD_DIR) end
            if t == DRV_CYTRON_SLOW and duty < 1.0 then
                -- software soft-PWM: chop the enable pin within a fixed period.
                -- Coarse (tens of Hz) and not a substitute for real hardware
                -- PWM, but smooths the final approach to center.
                local phase = millis():toint() % SOFT_PWM_PERIOD_MS
                if phase < duty * SOFT_PWM_PERIOD_MS then
                    relay:on(MD_PWM)
                else
                    relay:off(MD_PWM)
                end
            else
                relay:on(MD_PWM)
            end
        end
    else
        if dir == DIR_LEFT then
            relay:off(RELAY_RIGHT)
            relay:on(RELAY_LEFT)
        elseif dir == DIR_RIGHT then
            relay:off(RELAY_LEFT)
            relay:on(RELAY_RIGHT)
        else
            relay:off(RELAY_LEFT)
            relay:off(RELAY_RIGHT)
        end
    end
end

local function drive(dir, duty)
    duty = duty or 1.0
    local now = millis():toint()

    if dir ~= DIR_STOP then
        if drv_dir ~= DIR_STOP and dir ~= drv_dir then
            -- live reversal: motor is still actively driving the other way
            -- (e.g. stick thrown from lock to lock) - force an immediate stop
            -- and (re)start the pause clock from this instant, below.
            dir = DIR_STOP
        elseif last_dir ~= DIR_STOP and dir ~= last_dir
               and (now - stop_time_ms) < p_rev_ms:get() then
            dir = DIR_STOP -- already stopped recently in the opposite direction
        end
    end

    if dir == DIR_STOP then
        if drv_dir ~= DIR_STOP then
            stop_time_ms = now -- just transitioned to stop: start the pause clock
        end
        drv_dir = DIR_STOP
        drive_pins(DIR_STOP, 1.0)
    else
        drv_dir  = dir
        last_dir = dir
        drive_pins(dir, duty)
    end
end

local function relay_stop() drive(DIR_STOP) end

-- Once a direction has stalled it stays refused until the commanded direction
-- changes (center or the opposite side) - this stops the script hammering an
-- obstruction every tick. The opposite direction is free immediately (subject
-- to the normal reversal pause in drive()).
local function apply_stall_block(dir)
    if stall_blocked_dir == DIR_STOP then
        return dir
    end
    if dir == stall_blocked_dir then
        return DIR_STOP
    end
    stall_blocked_dir = DIR_STOP -- commanded direction changed: lift the block
    return dir
end

-- Stall detection: must be called once per update() with the direction that
-- is ACTUALLY being driven right now (drv_dir), after reversal pause/blocking
-- have already been applied by drive().
local function stall_check(pot_valid, pot_v, now)
    if not pot_valid then
        stall_ref_v = nil -- force a fresh window once the pot reading recovers
        return
    end
    if drv_dir == DIR_STOP then
        stall_ref_v = nil
        stall_retry_full = false
        return
    end
    if stall_ref_v == nil or stall_dir ~= drv_dir then
        stall_ref_v = pot_v
        stall_ref_t = now
        stall_dir   = drv_dir
        return
    end
    if math.abs(pot_v - stall_ref_v) >= p_stl_v:get() then
        stall_ref_v = pot_v -- confirmed movement: slide the window forward
        stall_ref_t = now
        stall_retry_full = false -- movement proved out: slowdown can resume
        return
    end
    if (now - stall_ref_t) < p_stl_ms:get() then
        return -- window not elapsed yet
    end

    -- no measurable movement for a full STL_MS window
    if p_drv:get() == DRV_CYTRON_SLOW and current_duty < 1.0 and not stall_retry_full then
        -- stalled at reduced speed: prove it's a real stall at full power first
        stall_retry_full = true
        stall_ref_v = pot_v
        stall_ref_t = now
        gcs:send_text(6, "RACK: stall at reduced speed, retry @100%")
        return
    end

    gcs:send_text(4, string.format("RACK: stall pot=%.2fV dir=%d", pot_v, drv_dir))
    stall_blocked_dir = drv_dir
    stall_retry_full = false
    drive(DIR_STOP)
end

-- ── Map PWM → target pot voltage ─────────────────────────────────────────
local function get_target_v(pwm)
    local v_min = p_v_min:get()
    local v_ctr = p_v_ctr:get()
    local v_max = p_v_max:get()
    local cl = PWM_CENTER - PWM_DEADBAND
    local ch = PWM_CENTER + PWM_DEADBAND

    if pwm < cl then
        local t = (pwm - PWM_MIN) / (cl - PWM_MIN)
        return v_min + t * (v_ctr - v_min)
    elseif pwm > ch then
        local t = (pwm - ch) / (PWM_MAX - ch)
        return v_ctr + t * (v_max - v_ctr)
    else
        return v_ctr
    end
end

-- ── Alignment on/off switch ──────────────────────────────────────────────
-- One RC channel with RCx_OPTION=300 carries the operator's choice. It can be
-- driven by a switch on the CRSF transmitter or by a GS-WEB "RC Override
-- TOGGLE" quick action - both arrive here as the same aux position
-- (>1800us = HIGH, <1200us = LOW, in between = MIDDLE).
--
-- Only a *change* to an extreme position writes JRVS_RACK_OL, which buys two
-- properties we want:
--   * transmitter and GCS can both set the mode, last one wins - neither has
--     to keep holding the channel for its choice to stick;
--   * MIDDLE means "nobody is commanding". A GS-WEB override that lapses after
--     RC_OVERRIDE_TIME (3s: link drop, app closed) drops the channel back to
--     the transmitter's neutral, and the mode stays as last chosen instead of
--     silently flipping mid-drive. This is why the transmitter side must be a
--     3-position switch centred at neutral, or the channel left unassigned.
local function poll_align_switch()
    local sw = rc:get_aux_cached(RC_AUX_ALIGN)
    if sw == nil or sw == sw_prev then
        return
    end
    sw_prev = sw
    if sw == 1 then     -- MIDDLE: only remember it, so a later return to an
        return          -- extreme still reads as a change
    end
    p_ol:set_and_save(sw == 2 and 0 or 1)   -- HIGH = alignment on (closed loop)
    gcs:send_text(6, sw == 2 and "RACK: alignment ON (switch)"
                              or "RACK: alignment OFF (switch)")
end

-- ── Main loop ─────────────────────────────────────────────────────────────
local function update()
    poll_align_switch()

    local pwm   = SRV_Channels:get_output_pwm(FUNC_STEERING)
    local pot_v = pot:voltage_average()
    local v_min = p_v_min:get()
    local v_max = p_v_max:get()
    local v_ctr = p_v_ctr:get()
    local now   = millis():toint()
    local pot_valid = pot_v >= 0.1 and pot_v <= 3.3

    -- no valid steering output yet (pre-arm / failsafe / unassigned) → hold
    if pwm == nil then
        relay_stop()
        if last_state ~= "NO_PWM" then
            gcs:send_text(4, "RACK: no steering output")
            last_state = "NO_PWM"
        end
        return update, 200
    end

    -- ── ALIGNMENT OFF / open loop (JRVS_RACK_OL=1) ──────────────────────────
    -- The potentiometer is ignored for steering and the relays follow the
    -- stick directly, so the operator steers by eye. Reversal pause and stall
    -- protection still apply (motor protection doesn't depend on control
    -- mode) - stall protection only if the pot signal itself is valid.
    --
    -- Doubles as the diagnostic mode for telling apart "pot/feedback problem"
    -- from "relay/board/motor problem": if the rack moves correctly here, the
    -- pot or its wiring is the fault; if it still doesn't move, the fault is
    -- downstream of the relay (board, wiring to the motor, or the motor).
    --
    -- NOTE: no software end-stop protection here - the rack is on its own
    -- mechanical stops, so don't park the stick at full lock.
    if p_ol:get() > 0 then
        local dir = DIR_STOP
        if pwm < PWM_CENTER - PWM_DEADBAND then
            dir = DIR_LEFT
        elseif pwm > PWM_CENTER + PWM_DEADBAND then
            dir = DIR_RIGHT
        end

        local pre_dir = dir
        dir = apply_stall_block(dir)

        current_duty = 1.0
        drive(dir)
        stall_check(pot_valid, pot_v, now)

        if dir == DIR_STOP and pre_dir ~= DIR_STOP then
            if last_state ~= "OL_BLOCKED" then
                gcs:send_text(4, "RACK OL: blocked by stall, waiting for command change")
                last_state = "OL_BLOCKED"
            end
        elseif dir == DIR_LEFT then
            if last_state ~= "OL_LEFT" then
                gcs:send_text(6, "RACK OL: turn LEFT")
                last_state = "OL_LEFT"
            end
        elseif dir == DIR_RIGHT then
            if last_state ~= "OL_RIGHT" then
                gcs:send_text(6, "RACK OL: turn RIGHT")
                last_state = "OL_RIGHT"
            end
        else
            if last_state ~= "OL_CENTER" then
                gcs:send_text(6, "RACK OL: stop")
                last_state = "OL_CENTER"
            end
        end

        log_counter = log_counter + 1
        if log_counter >= 20 then
            log_counter = 0
            gcs:send_text(6, string.format(
                "RACK OL p=%d pot=%.2f d=%d (pot ignored)", pwm, pot_v, dir))
        end

        return update, 50
    end

    -- pot sanity check (disconnected or shorted)
    if not pot_valid then
        relay_stop()
        gcs:send_text(4, string.format("RACK: pot fault %.2fV", pot_v))
        return update, 200
    end

    local target_v = get_target_v(pwm)
    local error_v  = target_v - pot_v
    local commanding_center = math.abs(pwm - PWM_CENTER) < PWM_DEADBAND
    local deadband = commanding_center and p_db_c:get() or p_db_m:get()

    local dir = DIR_STOP
    local commanded_dir = DIR_STOP -- raw desired side from the error sign, ignoring hw limits
    local limit_state = nil -- set when stopped because of a hardware limit, for logging

    if math.abs(error_v) <= deadband then
        dir = DIR_STOP
    elseif error_v > 0 then
        commanded_dir = DIR_RIGHT
        if pot_v >= v_max - HW_GUARD then
            dir = DIR_STOP
            limit_state = "LIMIT_MAX"
        else
            dir = DIR_RIGHT
        end
    else
        commanded_dir = DIR_LEFT
        if pot_v <= v_min + HW_GUARD then
            dir = DIR_STOP
            limit_state = "LIMIT_MIN"
        else
            dir = DIR_LEFT
        end
    end

    -- software slowdown near center (DRV=2 only): only on the final approach
    -- to a centered command, and not while proving out a stall at full power
    local duty = 1.0
    if dir ~= DIR_STOP and p_drv:get() == DRV_CYTRON_SLOW and commanding_center
       and math.abs(pot_v - v_ctr) < p_slw_v:get() and not stall_retry_full then
        duty = p_slw_pc:get() / 100.0
    end

    -- the stall block tracks the *commanded* side (error sign), not whatever
    -- `dir` resolves to - a hardware limit stop must not be mistaken for a
    -- command change and silently lift an unrelated stall block
    local allowed_dir = apply_stall_block(commanded_dir)
    local blocked_now = commanded_dir ~= DIR_STOP and allowed_dir == DIR_STOP
    if blocked_now then
        dir = DIR_STOP
    end

    current_duty = (dir ~= DIR_STOP) and duty or 1.0
    drive(dir, duty)
    stall_check(true, pot_v, now)

    if blocked_now then
        if last_state ~= "BLOCKED" then
            gcs:send_text(4, "RACK: blocked by stall, waiting for command change")
            last_state = "BLOCKED"
        end
    elseif dir == DIR_STOP and limit_state ~= nil then
        if last_state ~= limit_state then
            gcs:send_text(4, string.format("RACK: %s limit reached %.2fV",
                limit_state == "LIMIT_MAX" and "max" or "min", pot_v))
            last_state = limit_state
        end
    elseif dir == DIR_STOP then
        if last_state ~= "CENTER" then
            gcs:send_text(6, string.format("RACK: centered pot=%.2fV", pot_v))
            last_state = "CENTER"
        end
    elseif dir == DIR_RIGHT then
        if last_state ~= "RIGHT" then
            gcs:send_text(6, string.format(
                "RACK: turn RIGHT pot=%.2fV tgt=%.2fV", pot_v, target_v))
            last_state = "RIGHT"
        end
    else
        if last_state ~= "LEFT" then
            gcs:send_text(6, string.format(
                "RACK: turn LEFT pot=%.2fV tgt=%.2fV", pot_v, target_v))
            last_state = "LEFT"
        end
    end

    -- ── Periodic GCS status (~1 Hz) so you can watch it live in Messages ──
    log_counter = log_counter + 1
    if log_counter >= 20 then
        log_counter = 0
        gcs:send_text(6, string.format(
            "RACK p=%d pot=%.2f e=%+.2f d=%d duty=%.0f%%",
            pwm, pot_v, error_v, dir, current_duty * 100))
    end

    -- run faster while actively soft-PWM-ing so the chop period is resolved
    -- with enough steps; otherwise the normal 20 Hz is plenty
    if p_drv:get() == DRV_CYTRON_SLOW and dir ~= DIR_STOP and duty < 1.0 then
        return update, 10
    end
    return update, 50  -- 20 Hz
end

gcs:send_text(6, "steering_rack: ready | params JRVS_RACK_V_*/DB_*/OL/DRV/REV_MS/STL_*/SLW_*")
return update()
