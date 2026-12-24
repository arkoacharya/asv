--[[ control_switch.lua : who may drive the boat. ArduPilot Rover 4.7.3, runs on the Pixhawk.
     Replaces practice_no_tx.lua. Runs always, competition included (SCR_ENABLE 1).

  Takeover switch = the channel with RCn_OPTION 46 (channel 6 on this boat).

  LOW   PILOT side.  Only the sticks drive. The Jetson is refused. The boat first stops (HOLD) and
        the pilot gets MANUAL once the throttle stick has been centred for 0.3 s: the FS-i6 throttle
        does not spring back, and its bottom is full reverse.
  HIGH  JETSON side. Only the Jetson drives. The sticks do nothing, armed or not. While the Jetson
        is not commanding steering, throttle AND sideways, the boat is in HOLD (motors stopped).
        Without this, ArduPilot gives the sticks back 0.5 s after the Jetson goes quiet.
        After any silence the motors are released only once the Jetson has sent NEUTRAL for 0.1 s:
        commands left in a queue by a crashed MAVROS must not drive the boat when it restarts.
  Transmitter never heard since power-up:
        SCR_USER1 0 (competition): nobody drives.   SCR_USER1 1 (PRACTICE ONLY): JETSON side.
        Handbook 5.3: remote controller off must mean 0 % thrust.

  PILOT_STEER_TYPE must be 3, or the Jetson is refused: with the default (0) Rover turns the
  steering round whenever the boat goes backwards, and position hold would turn the wrong way.

  Named value SWITCH, twice a second and on every change (the Jetson's actuator gate reads it):
  0 locked, 1 pilot must centre the throttle, 2 pilot, 3 Jetson side, silent, 4 Jetson driving,
  5 Jetson refused (PILOT_STEER_TYPE); +10 in practice mode.
  Installed by: ros2 run pixhawk_tools control_switch competition | practice | status           ]]

local OVERRIDE_ENABLE, LOW, HIGH = 46, 0, 2
local MANUAL, HOLD = 0, 4
local WARN, NOTICE = 4, 5
local RC_CHANNELS_OVERRIDE = 70
local PERIOD_MS = 20
local WAIT_MS = 5000          -- practice: time for the receiver to start after power-up
local SWITCH_TICKS = 3        -- switch must read the same this many times (60 ms)
local CENTRE_US = 60          -- throttle counts as centred within this of its trim
local CENTRE_TICKS = 15       -- ... for this many checks in a row (0.3 s)
local START_TICKS = 5         -- Jetson must send neutral for 0.1 s before the motors are released to it

local sw_ch
for n = 1, 16 do
  if param:get('RC' .. n .. '_OPTION') == OVERRIDE_ENABLE then sw_ch = n end
end
local function map(name, default) return math.floor(param:get(name) or default) end
local thr_ch = map('RCMAP_THROTTLE', 3)
local axes = { map('RCMAP_ROLL', 1), thr_ch, map('RCMAP_YAW', 4) }   -- steering, throttle, sideways
local thr_trim = param:get('RC' .. thr_ch .. '_TRIM') or 1500
local gcs_id = map('MAV_GCS_SYSID', 245)
local gcs_hi = math.max(gcs_id, map('MAV_GCS_SYSID_HI', 0))
local practice = param:get('SCR_USER1') == 1
-- stop before ArduPilot's own timeout would hand the channels back to the sticks
local timeout = param:get('RC_OVERRIDE_TIME') or 0.5
local SILENT_MS = timeout > 0 and math.max(100, math.min(400, timeout * 1000 - 100)) or 400

local who = 'nobody'          -- 'nobody' | 'pilot' | 'jetson'
local heard, waiting, driving = false, false, false
local ticks, sw_pos, sw_ticks = 0, nil, 0
local last = {}               -- channel -> time of the Jetson's last command for it
local value = {}              -- channel -> that command
local neutral = {}            -- channel -> {trim, dead zone}
for _, ch in ipairs(axes) do
  neutral[ch] = { param:get('RC' .. ch .. '_TRIM') or 1500, math.max(5, param:get('RC' .. ch .. '_DZ') or 0) }
end
local next_note, next_value, last_value, next_refusal = 0, 0, -1, 0

local function now() return millis():toint() end

local function pwm(ch)
  local v = rc:get_pwm(ch)
  if v and v > 800 and v < 2200 then return v end
  return nil                  -- never heard
end

local function hold()
  if vehicle:get_mode() ~= HOLD then vehicle:set_mode(HOLD) end
end

-- Read every override message since the last call, exactly the ones ArduPilot itself accepts.
local function read_jetson()
  while true do
    local msg = mavlink:receive_chan()
    if not msg then return end
    local sys = string.byte(msg, 8)
    if string.unpack('<I3', msg, 10) == RC_CHANNELS_OVERRIDE and sys >= gcs_id and sys <= gcs_hi then
      for _, ch in ipairs(axes) do
        local v = string.unpack('<H', msg, 13 + 2 * (ch - 1))
        if v == 0 then last[ch] = nil                 -- released
        elseif v ~= 65535 then last[ch], value[ch] = now(), v end   -- 65535 = no change
      end
    end
  end
end

local function jetson_commands()
  local t = now()
  for _, ch in ipairs(axes) do
    if not last[ch] or t - last[ch] > SILENT_MS then return false end
  end
  return true
end

local function jetson_neutral()
  for _, ch in ipairs(axes) do
    if math.abs(value[ch] - neutral[ch][1]) > neutral[ch][2] then return false end
  end
  return true
end

local function steer_ok() return param:get('PILOT_STEER_TYPE') == 3 end

local function to_jetson(text)
  hold()                      -- the sticks stop acting now
  read_jetson()
  last = {}                   -- only commands sent from here on count
  rc:run_aux_function(OVERRIDE_ENABLE, HIGH)
  who, waiting, driving, ticks = 'jetson', false, false, 0
  gcs:send_text(NOTICE, text)
end

local function to_pilot()
  hold()                      -- before the overrides are dropped, so the stick cannot act
  rc:run_aux_function(OVERRIDE_ENABLE, LOW)
  who, waiting, driving, ticks = 'pilot', true, false, 0
  gcs:send_text(WARN, 'SWITCH: pilot side, centre the throttle stick')
end

local function read_switch()
  local v = pwm(sw_ch)
  if not v then return nil end
  local p = v > 1800 and 'high' or v < 1200 and 'low' or 'middle'
  sw_ticks = p == sw_pos and sw_ticks + 1 or 1
  sw_pos = p
  return sw_ticks >= SWITCH_TICKS and p or nil
end

local function update()
  local t = now()
  read_jetson()

  local p = read_switch()
  if p == 'middle' and not heard then p = 'low' end   -- first contact: only a clear HIGH is HIGH
  if p then heard = true end
  if p == 'high' and who ~= 'jetson' then
    to_jetson('SWITCH: Jetson side, sticks are off')
  elseif p == 'low' and who ~= 'pilot' then
    to_pilot()
  elseif not heard and practice and who == 'nobody' and t > WAIT_MS then
    to_jetson('SWITCH: Jetson side (practice)')
  end

  if who == 'pilot' then
    if waiting then
      hold()
      local v = pwm(thr_ch)
      ticks = (v and math.abs(v - thr_trim) <= CENTRE_US) and ticks + 1 or 0
      if ticks >= CENTRE_TICKS then
        waiting = false
        vehicle:set_mode(MANUAL)
        gcs:send_text(NOTICE, 'SWITCH: you have control')
      end
    end
  elseif who == 'jetson' then
    if not steer_ok() then
      driving, ticks = false, 0
      if t > next_refusal then
        next_refusal = t + 10000
        gcs:send_text(3, 'SWITCH: Jetson refused, set PILOT_STEER_TYPE 3')
      end
    elseif not jetson_commands() then
      ticks = 0
      if driving then
        driving = false
        gcs:send_text(WARN, 'SWITCH: Jetson silent, stopped')
      end
    elseif not driving then
      ticks = jetson_neutral() and ticks + 1 or 0
      if ticks >= START_TICKS then
        driving = true
        vehicle:set_mode(MANUAL)                      -- once; a later HOLD from elsewhere stands
        gcs:send_text(NOTICE, 'SWITCH: Jetson is driving')
      end
    end
    if not driving then hold() end
  else
    hold()
  end

  if not heard and t > WAIT_MS and t > next_note then
    next_note = t + 20000
    gcs:send_text(WARN, practice and 'PRACTICE: no transmitter, Jetson may drive'
                                  or 'SWITCH: no transmitter, boat is locked')
  end
  local n = who == 'pilot' and (waiting and 1 or 2)
            or who == 'jetson' and (not steer_ok() and 5 or driving and 4 or 3) or 0
  if practice then n = n + 10 end
  if n ~= last_value or t > next_value then
    last_value, next_value = n, t + 500
    gcs:send_named_float('SWITCH', n)
  end
end

local function run()
  local ok, err = pcall(update)
  if not ok then              -- never leave the sticks live on the Jetson side
    if who ~= 'pilot' then pcall(hold) end
    gcs:send_text(3, 'SWITCH script error: ' .. tostring(err))
    return run, 200
  end
  return run, PERIOD_MS
end

if not sw_ch then
  gcs:send_text(3, 'SWITCH: no RCn_OPTION 46, script stopped')
  error('no RCn_OPTION 46')   -- a script error also blocks arming
end
mavlink:init(20, 1)
mavlink:register_rx_msgid(RC_CHANNELS_OVERRIDE)
gcs:send_text(WARN, practice and 'SWITCH script on: PRACTICE, not for competition' or 'SWITCH script on: competition')
return run, 500
