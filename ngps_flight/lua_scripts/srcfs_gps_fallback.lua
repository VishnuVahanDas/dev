local PARAM_TABLE_KEY = 73
local PARAM_TABLE_PREFIX = 'SRCFS_'
local MAV_SEVERITY = {CRITICAL = 2, WARNING = 4, INFO = 6}
local PERIOD_MS = 100

assert(param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, 8), 'srcfs: could not add param table')
local function bind_add_param(name, idx, default)
  assert(param:add_param(PARAM_TABLE_KEY, idx, name, default), string.format('srcfs: could not add %s%s', PARAM_TABLE_PREFIX, name))
  return Parameter(PARAM_TABLE_PREFIX .. name)
end
local SRCFS_ENABLE = bind_add_param('ENABLE', 1, 1)
local SRCFS_DIST_M = bind_add_param('DIST_M', 2, 20)
local SRCFS_VO_TO_S = bind_add_param('VO_TO_S', 3, 0.5)
local SRCFS_GPS_FIX = bind_add_param('GPS_FIX', 4, 3)
-- Optional latching source selector on a SPRING-CENTRED RC input (e.g. the Herelink wheel, ch11),
-- for transmitters without a spare 2/3-position switch. 0 = off.
-- Flick past SW_HI and back to centre: request ExtNav (source set 2). Flick below SW_LO: GPS (set 1).
-- Each flick acts once; the input must return to centre (between SW_LO and SW_HI) before the next.
-- ExtNav is only selected if VISO_TYPE > 0 and visual odometry is healthy; the fallback below
-- still returns to GPS on its own. Do not also give this channel an RCx_OPTION.
local SRCFS_SW_CH = bind_add_param('SW_CH', 5, 0)
local SRCFS_SW_HI = bind_add_param('SW_HI', 6, 1800)
local SRCFS_SW_LO = bind_add_param('SW_LO', 7, 1250)

local vo_bad_since_ms = nil
local warned_no_gps = false
local sw_last = 'centre'   -- last debounced wheel position: 'low' | 'centre' | 'high'
local sw_pending = nil     -- position seen once, waiting for a second sample to confirm
local VISO_TYPE = Parameter('VISO_TYPE')

-- Latching selector on a spring-centred input. Called every PERIOD_MS.
local function wheel_switch()
  local ch = SRCFS_SW_CH:get()
  if ch <= 0 or not rc:has_valid_input() then
    sw_pending = nil
    return
  end
  local pwm = rc:get_pwm(ch)
  if not pwm or pwm <= 0 then
    return
  end
  local pos = 'centre'
  if pwm >= SRCFS_SW_HI:get() then
    pos = 'high'
  elseif pwm <= SRCFS_SW_LO:get() then
    pos = 'low'
  end
  if pos == sw_last then
    sw_pending = nil
    return
  end
  if sw_pending ~= pos then   -- debounce: the new position must be seen on two samples (~100 ms)
    sw_pending = pos
    return
  end
  sw_pending = nil
  sw_last = pos
  if pos == 'high' then
    if ahrs:get_posvelyaw_source_set() ~= 0 then
      gcs:send_text(MAV_SEVERITY.INFO, 'SRCFS: wheel up: already on vision')
    elseif VISO_TYPE:get() <= 0 then
      gcs:send_text(MAV_SEVERITY.WARNING, 'SRCFS: wheel up ignored: gps profile')
    elseif not (visual_odom and visual_odom:healthy()) then
      gcs:send_text(MAV_SEVERITY.WARNING, 'SRCFS: wheel up ignored: vision unhealthy')
    else
      ahrs:set_posvelyaw_source_set(1)
      vo_bad_since_ms = nil
      gcs:send_text(MAV_SEVERITY.CRITICAL, 'SRCFS: wheel -> src2 vision')
    end
  elseif pos == 'low' then
    if ahrs:get_posvelyaw_source_set() ~= 0 then
      ahrs:set_posvelyaw_source_set(0)
      gcs:send_text(MAV_SEVERITY.CRITICAL, 'SRCFS: wheel -> src1 GPS')
    else
      gcs:send_text(MAV_SEVERITY.INFO, 'SRCFS: wheel down: already on GPS')
    end
  end
end

local function gps_ok()
  return gps:num_sensors() > 0 and gps:status(0) >= SRCFS_GPS_FIX:get()
end

local function reason_to_fall_back(now_ms)
  if vehicle:has_ekf_failsafed() then
    return 'EKF failsafe'
  end
  if not rc:has_valid_input() then
    return 'RC lost'
  end
  if battery:has_failsafed() then
    return 'battery failsafe'
  end
  if visual_odom and not visual_odom:healthy() then
    vo_bad_since_ms = vo_bad_since_ms or now_ms
    if (now_ms - vo_bad_since_ms) >= SRCFS_VO_TO_S:get() * 1000 then
      return 'VisOdom unhealthy'
    end
  else
    vo_bad_since_ms = nil
  end
  local dist_max = SRCFS_DIST_M:get()
  if dist_max > 0 and gps_ok() then
    local ekf_loc = ahrs:get_location()
    local gps_loc = gps:location(0)
    if ekf_loc and gps_loc then
      local d = ekf_loc:get_distance(gps_loc)
      if d > dist_max then
        return string.format('vision %.0fm off GPS', d)
      end
    end
  end
  return nil
end

local function update()
  if SRCFS_ENABLE:get() <= 0 then
    return update, 1000
  end
  local now_ms = millis():toint()
  wheel_switch()
  if ahrs:get_posvelyaw_source_set() == 0 then
    vo_bad_since_ms = nil
    warned_no_gps = false
    return update, PERIOD_MS
  end
  local reso = reason_to_fall_back(now_ms)
  if reso then
    if gps_ok() then
      ahrs:set_posvelyaw_source_set(0)
      gcs:send_text(MAV_SEVERITY.CRITICAL, 'SRCFS: ' .. reso .. ' -> src1 GPS')
      vo_bad_since_ms = nil
      warned_no_gps = false
    elseif not warned_no_gps then
      gcs:send_text(MAV_SEVERITY.CRITICAL, 'SRCFS: ' .. reso .. ', no GPS: stay')
      warned_no_gps = true
    end
  end
  return update, PERIOD_MS
end

gcs:send_text(MAV_SEVERITY.INFO, 'SRCFS: GPS fallback loaded')
return update, 1000
