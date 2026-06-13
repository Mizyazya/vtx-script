-- VTXD — ArduPilot Lua script for VTX control via SmartAudio / IRC Tramp
-- ─────────────────────────────────────────────────────────────────────
-- v3.0
--   + Динамічне N-позиційне перемикання потужності (PIT + активні PLVL1..5)
--   + Правильні межі зон RC (центруються на EdgeTX 988..2012 мкс)
--   + Повідомлення: тип VTX при DETECTED, SA>>/TR>> при відправці, ACK при підтвердженні
--   + SA channel retry з лімітом спроб (SA_CHAN_MAX_RETRIES) та затримкою
--   + Blackbox логування (параметр VTXD_LOG_EN, таблиця VTXD у Dataflash)
--   + Таймаут втрати зв'язку як параметр VTXD_TIMEOUT (секунди)
--   + Виправлено Tramp index-mode display map (pwr 4→PLVL3, 5→PLVL4, 6→PLVL5)
--   + Версія скрипта виводиться у Messages при старті
--   + Файл vtxd.pdef.xml з описами параметрів для MissionPlanner (UA/EN)
-- v3.1
--   ! Видалено повідомлення "Danger Drones (PTN PNH)"
--   * ACK спрощено: "OK {freq}MHz {power}" замість повного рядка стану
--   * ACK виводиться лише після реальної команди, не при плановому опитуванні
-- v3.2
--   * Виправлено: OK більше не виводиться при кожному циклі опитування —
--     req_pending=true тепер встановлюється лише коли реально відправлено команду
-- v3.3
--   * Виправлено: OK більше не показується для застарілої команди якщо користувач
--     встиг переключитись поки чекали ACK (порівняння RC позиції в state 7)
--   * Зменшено затримку циклу підтвердження: 900 мс → ~450 мс (state6: 600→250, state7: 200→100)
-- ─────────────────────────────────────────────────────────────────────
local SCRIPT_NAME = "VTXD"
local SCRIPT_VER  = "3.3"
local _serial = serial
local _gcs    = gcs
local _param  = param
local _rc     = rc
local _hal    = hal
if not _serial or not _gcs or not _param then return end
local PARAM_TABLE_KEY = 76
local PARAM_TABLE_PREFIX = "VTXD_"
local BUFF_RX = {}
-- MAX_COMM_TIMEOUT is now driven by VTXD_TIMEOUT parameter (seconds)
local last_valid_response_time = 0
local last_target_band = 4 
local last_target_chan = 1
local last_target_mw   = 25
local BAND_NAMES = {'A', 'B', 'E', 'F', 'R', 'L', '1G3_A', '1G3_B', 'X', '3G3_A', '3G3_B'}
local floor  = math.floor
local m_log  = math.log
local m_milli = millis
local s_fmt  = string.format
local t_ins  = table.insert
function bind_add_param(name, idx, default_value)
    assert(_param:add_param(PARAM_TABLE_KEY, idx, name, default_value), s_fmt('could not add param %s', name))
    local p = Parameter()
    assert(p:init(PARAM_TABLE_PREFIX .. name), s_fmt('could not find %s', name))
    return p
end
local count = 21
assert(_param:add_table(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, count), "could not add param table")
local VTXD_POWER_SW = bind_add_param('Power_SW', 1, 7)
local VTXD_CHAN_SW = bind_add_param('Chan_SW', 2, 10)
local VTX_PLVL1 = bind_add_param('PLVL1', 3, 25)
local VTX_PLVL2 = bind_add_param('PLVL2', 4, 400)
local VTX_PLVL3 = bind_add_param('PLVL3', 5, 800)
local VTX_PLVL4 = bind_add_param('PLVL4', 6, -1)
local VTX_PLVL5 = bind_add_param('PLVL5', 7, -1)
local plvl_params = { VTX_PLVL1, VTX_PLVL2, VTX_PLVL3, VTX_PLVL4, VTX_PLVL5 }
local VTX_CH_SCH = {}
local VTX_CH_BND = {}
VTX_CH_SCH[1] = bind_add_param('CH1_CH', 8, 1)
VTX_CH_BND[1] = bind_add_param('CH1_BND', 9, 4)
VTX_CH_SCH[2] = bind_add_param('CH2_CH', 10, 3)
VTX_CH_BND[2] = bind_add_param('CH2_BND', 11, 4)
VTX_CH_SCH[3] = bind_add_param('CH3_CH', 12, 4)
VTX_CH_BND[3] = bind_add_param('CH3_BND', 13, 4)
VTX_CH_SCH[4] = bind_add_param('CH4_CH', 14, 6)
VTX_CH_BND[4] = bind_add_param('CH4_BND', 15, 4)
VTX_CH_SCH[5] = bind_add_param('CH5_CH', 16, 7)
VTX_CH_BND[5] = bind_add_param('CH5_BND', 17, 4)
VTX_CH_SCH[6] = bind_add_param('CH6_CH', 18, 8)
VTX_CH_BND[6] = bind_add_param('CH6_BND', 19, 4)
local VTXD_TIMEOUT = bind_add_param('TIMEOUT',  20, 60)
local VTXD_LOG_EN  = bind_add_param('LOG_EN',   21, 0)
local port = nil
local last_probe_time = 0
local last_confirmed_freq  = 0
local probe_state = 0 
local req_pending = false
local last_pwr_pos = -1
local last_ch_pos = -1
local pending_ack_p_pos = -1   -- p_pos в момент відправки команди (для перевірки в state 7)
local pending_ack_c_pos = -1
local last_num_pwr_pos  = 2    -- кешована кількість позицій перемикача потужності
local pending_sa_power = nil
local pending_sa_time = 0
local pending_sa_chan_idx  = nil -- цільовий індекс каналу SA (0-39), nil = немає очікування
local pending_sa_chan_time = 0
local pending_sa_chan_retries = 0
local last_sa_chan = -1           -- останній підтверджений канал SA з відповіді VTX
-- Рекомендовано 4 спроби; збільшуй якщо VTX часто губить команди на шумній лінії
local SA_CHAN_MAX_RETRIES = 4
-- Рекомендовано 350 мс; менше 200 мс не рекомендується — VTX може не встигнути перемкнути
local SA_CHAN_RETRY_DELAY_MS = 350
local pending_tr_power = nil
local pending_tr_pit = nil
local pending_tr_freq = nil
local pending_tr_time = 0
local SA_BAUD = 4800
local TR_BAUD = 9600
local tr_pmax = 0 
local tr_index_mode = false 
local tr_vtx_freq = 0
local tr_vtx_pwr  = 0
local tr_vtx_pit  = -1
local VTX_NONE = 0
local VTX_SA10 = 1
local VTX_SA20 = 2
local VTX_SA21 = 3
local VTX_TRMP = 4
local detected_vtx = VTX_NONE
local VIDEO_CHANNELS = {
    [0] = { 5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725 }, 
    [1] = { 5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866 }, 
    [2] = { 5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945 }, 
    [3] = { 5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880 }, 
    [4] = { 5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917 }, 
    [5] = { 5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621 }, 
    [6] = { 1080, 1120, 1160, 1200, 1240, 1280, 1320, 1360 }, 
    [7] = { 1080, 1120, 1160, 1200, 1258, 1280, 1320, 1360 }, 
    [8] = { 4990, 5020, 5050, 5080, 5110, 5140, 5170, 5200 }, 
    [9] = { 3330, 3350, 3370, 3390, 3410, 3430, 3450, 3470 }, 
    [10]= { 3170, 3190, 3210, 3230, 3250, 3270, 3290, 3310 }  
}
local function send_msg(severity, text)
    if _gcs then _gcs:send_text(severity or 6, s_fmt("[%s] %s", SCRIPT_NAME, text)) end
end
local LOG_EVT_DETECT    = 1
local LOG_EVT_CMD_CH    = 2
local LOG_EVT_CMD_PW    = 3
local LOG_EVT_ACK       = 4
local LOG_EVT_LINKLOST  = 5
local function vtx_log(evt, band, ch, freq, pwr_mw, pit)
    if not logger then return end
    if floor(VTXD_LOG_EN:get() or 0) == 0 then return end
    if not logger:is_logging() then return end
    logger:write('VTXD',
        'TimeUS,Evt,VtxT,Band,Ch,Pit,Freq,Pwr',
        'QBBBBBHH',
        micros(),
        evt,
        detected_vtx,
        band or last_target_band,
        ch   or last_target_chan,
        pit  or 0,
        freq or 0,
        math.min(pwr_mw or 0, 65535))
end
local function flush_port()
    if not port then return end
    while port:available() > 0 do port:read() end
end
local function clear_buff_rx()
    for i = 1, #BUFF_RX do BUFF_RX[i] = nil end
end
local last_printed_msg = ""
local last_printed_time = 0
local function send_unified_status(fq)
    local band_n = BAND_NAMES[last_target_band + 1] or "?"
    local pwr_str = (last_pwr_pos == 0) and "PIT" or s_fmt("%dmW", last_target_mw)
    local msg = band_n..last_target_chan.." Fq:"..fq.." Pw:"..pwr_str
    local now = m_milli()
    if msg ~= last_printed_msg or (now - last_printed_time) >= 120000 then
        send_msg(6, msg)
        last_printed_msg = msg
        last_printed_time = now
    end
end
local function CRC8(payload)
    local crc = 0;
    for i = 1, #payload do
        crc = crc ~ payload[i]
        for j = 1, 8 do
            if (crc & 0x80) ~= 0 then crc = (crc << 1) ~ 0xD5 else crc = crc << 1 end
        end
    end
    return crc & 0xFF
end
local function send_sa_raw(pkt)
    if not port then return end
    for i = 1, #pkt do
        port:write(pkt[i])
    end
end
local function send_sa_get_settings()
    if not port then return end
    local pkt = {0xAA, 0x55, 0x03, 0x01} 
    local pkt_data = {0xAA, 0x55, 0x03, 0x00}
    local crc = CRC8(pkt_data)
    send_sa_raw({0x00, 0xAA, 0x55, 0x03, 0x00, crc, 0x00})
end
local function send_sa_cmd(cmd_id, payload_byte)
    if not port then return end
    local pkt_data = {0xAA, 0x55, cmd_id, 1, payload_byte}
    local crc = CRC8(pkt_data)
    send_sa_raw({0x00, 0xAA, 0x55, cmd_id, 1, payload_byte, crc, 0x00})
end
local function send_tramp_cmd(cmd_char, val16)
    if not port then return end
    local pkt = {0x0F, string.byte(cmd_char), val16 & 0xFF, (val16 >> 8) & 0xFF}
    for i = 5, 14 do pkt[i] = 0x00 end
    local cksum = 0
    for i = 2, 14 do cksum = cksum + pkt[i] end
    pkt[15] = cksum % 256
    pkt[16] = 0x00
    port:write(0x00)
    for i = 1, 16 do port:write(pkt[i]) end
    port:write(0x00)
end
local function request_vtx_state()
    if detected_vtx >= VTX_SA10 and detected_vtx <= VTX_SA21 then
        send_sa_get_settings()
    elseif detected_vtx == VTX_TRMP then
        send_tramp_cmd('v', 0)
    end
end
local function process_sa_response(response)
    if #response < 5 then return nil end
    local start_idx = 0
    for i = 1, #response - 1 do
        if response[i] == 0xAA and response[i+1] == 0x55 then start_idx = i break end
    end
    if start_idx == 0 then return nil end
    local id = response[start_idx + 2]
    local len = response[start_idx + 3]
    if #response < (start_idx + 3 + len + 1) then return nil end
    local payload = {}
    for i = 3, 3 + len do table.insert(payload, response[start_idx + i - 1]) end
    if CRC8(payload) ~= response[start_idx + 3 + len] then return nil end
    local details = nil
    if len >= 5 then
        local ch = response[start_idx + 4]
        local p_val = response[start_idx + 5]
        local md = response[start_idx + 6]
        local fq = (response[start_idx + 7] << 8) | response[start_idx + 8]
        local pit_active = ((md & 1) ~= 0) or ((md & 2) ~= 0) or ((md & 4) ~= 0)
        local md_desc = pit_active and "PIT" or "NORM"
        local pwr_disp = pit_active and 0 or (p_val + 1)
        last_sa_chan = ch
        last_confirmed_freq = fq
        details = "SA: Ch:"..ch.." Pw:"..pwr_disp.." Md:"..md_desc.." Fq:"..fq
    end
    if id == 0x01 then
        detected_vtx = VTX_SA10 return "SmartAudio 1.0", details
    elseif id == 0x11 then
        detected_vtx = VTX_SA21 return "SmartAudio 2.1", details
    elseif id == 0x09 then
        local pwr = response[start_idx + 5]
        if pwr and (pwr & 0x80) ~= 0 then
            detected_vtx = VTX_SA21 return "SmartAudio 2.1", details
        else
            detected_vtx = VTX_SA20 return "SmartAudio 2.0", details
        end
    end
    if details then 
        local fq = (response[start_idx + 7] << 8) | response[start_idx + 8]
        last_valid_response_time = m_milli() 
        send_unified_status(fq)
    end 
    return nil
end
local function process_tr_response(response)
    local start_idx = 0
    for i = 1, #response - 1 do
        if response[i] == 0x0F and response[i+1] == 0x76 then start_idx = i break end
    end
    if start_idx == 0 then return nil end
    if #response < (start_idx + 15) then return nil end
    local fq = response[start_idx + 2] | (response[start_idx + 3] << 8)
    local pwr = response[start_idx + 4] | (response[start_idx + 5] << 8)
    local control_byte = response[start_idx + 6] 
    local pit_active = (response[start_idx + 7] ~= 0)
    local pit_desc = pit_active and "PIT" or "NORM"
    detected_vtx = VTX_TRMP
    local disp_pwr = pwr
    if not tr_index_mode and pwr > 0 and pwr <= 10 then
        tr_index_mode = true
            end
    if tr_index_mode then
        if pwr >= 1 and pwr <= 6 then
            -- pwr 1=PIT, 2..6 → PLVL1..PLVL5
            local mapped_idx = pwr - 1
            if mapped_idx == 0 then
                disp_pwr = 0
            else
                local p_val = floor(_param:get(s_fmt("%sPLVL%d", PARAM_TABLE_PREFIX, mapped_idx)) or 0)
                if p_val > 0 then disp_pwr = p_val end
            end
        end
    end
    last_confirmed_freq = fq
    last_valid_response_time = m_milli()
    send_unified_status(fq)
    tr_vtx_freq = fq
    tr_vtx_pwr  = pwr
    tr_vtx_pit  = pit_active and 0 or 1
    local details = "TR: Fq:"..fq.." Pw:"..disp_pwr.." mW (i:"..pwr..") ["..pit_desc.."]"
    return "IRC Tramp", details
end
local function check_port()
    if port then return true end
    port = _serial:find_serial(0)
    if not port then
        if m_milli() - last_probe_time > 10000 then
            send_msg(4, "Waiting for UART (Protocol=28)...")
            last_probe_time = m_milli()
        end
        return false
    end
    return true
end
local function get_rc_pwm_val(param_obj)
    if not _rc then return nil end
    local ch_num = floor(param_obj:get() or 0)
    if ch_num < 1 or ch_num > 16 then return nil end
    return _rc:get_pwm(ch_num)
end
local RC_MIN = 988
local RC_MAX = 2012
local function get_rc_pos(param_obj, num_positions)
    local pwm = get_rc_pwm_val(param_obj)
    if not pwm then return -1 end
    if num_positions <= 1 then return 0 end
    local step = (RC_MAX - RC_MIN) / (num_positions - 1)
    local pos = floor((pwm - RC_MIN) / step + 0.5)
    if pos < 0 then pos = 0 end
    if pos >= num_positions then pos = num_positions - 1 end
    return pos
end
local function mw_to_dbm(mw)
    if mw <= 0 then return 0 end
    return floor(10 * (m_log(mw) / m_log(10)) + 0.5)
end
local function tramp_mw_to_val(mw, plvls)
    if mw <= 0 then return 0 end
    if tr_index_mode and plvls then
        if mw == 25 then return 2
        elseif mw == 800 then return 3
        elseif mw == 2500 then return 4
        else
            for i = 1, #plvls do
                if plvls[i].mw == mw then return math.min(i + 1, 4) end
            end
        end
        return 2
    end
    if tr_pmax == 600 then
        if mw <= 25 then return 25
        elseif mw <= 200 then return 100
        elseif mw <= 500 then return 200
        elseif mw <= 1500 then return 400
        else return 600 end
    end
    return mw 
end
function update()
    local now = m_milli()
    if not check_port() then return update, 2000 end
    if pending_sa_power and now >= pending_sa_time then
        send_sa_cmd(0x05, pending_sa_power)
        pending_sa_power = nil
    end
    if pending_sa_chan_idx ~= nil and now >= pending_sa_chan_time then
        if last_sa_chan == pending_sa_chan_idx then
            pending_sa_chan_idx = nil
            pending_sa_chan_retries = 0
        elseif pending_sa_chan_retries >= SA_CHAN_MAX_RETRIES then
            send_msg(4, "SA: Ch cmd failed after " .. SA_CHAN_MAX_RETRIES .. " retries")
            pending_sa_chan_idx = nil
            pending_sa_chan_retries = 0
        else
            send_sa_cmd(0x07, pending_sa_chan_idx)
            pending_sa_chan_retries = pending_sa_chan_retries + 1
            pending_sa_chan_time = now + SA_CHAN_RETRY_DELAY_MS
        end
    end
    if now >= pending_tr_time then
        if pending_tr_freq ~= nil then
            if tr_vtx_freq == pending_tr_freq then
                pending_tr_freq = nil
            elseif math.abs(tr_vtx_freq - pending_tr_freq) > 500 then
                 pending_tr_freq = nil
            else
                send_tramp_cmd('F', pending_tr_freq)
                pending_tr_time = now + 400 
            end
        elseif pending_tr_power ~= nil then
            if tr_vtx_pwr == pending_tr_power then
                pending_tr_power = nil
            else
                send_tramp_cmd('P', pending_tr_power)
                pending_tr_time = now + 200
            end
        elseif pending_tr_pit ~= nil then
            if tr_vtx_pit == pending_tr_pit then
                pending_tr_pit = nil
            else
                send_tramp_cmd('I', pending_tr_pit)
                pending_tr_time = now + 200
            end
        end
    end
    if probe_state == 0 then
        port:begin(SA_BAUD) flush_port()
        send_msg(6, SCRIPT_NAME .. " v" .. SCRIPT_VER)
        local _cnt = 0
        for i = 1, 5 do
            if (floor(plvl_params[i]:get() or -1)) >= 0 then _cnt = _cnt + 1 end
        end
        send_msg(6, "Pwr levels: PIT+" .. _cnt .. " (" .. (1 + _cnt) .. " pos)")
        send_msg(6, "VTX autoprobing")
        send_sa_get_settings()
        probe_state = 1
        last_probe_time = now
        return update, 50
    elseif probe_state == 1 then
        if now - last_probe_time > 200 then
            if port:available() >= 5 then
                clear_buff_rx()
                while port:available() > 0 do table.insert(BUFF_RX, port:read()) end
                local res, details = process_sa_response(BUFF_RX)
                if res then
                    send_msg(6, "VTX DETECTED: " .. res)
                    if details then send_msg(6, details) end
                    vtx_log(LOG_EVT_DETECT, last_target_band, last_target_chan, 0, 0, 0)
                    last_valid_response_time = now
                    probe_state = 5
                    return update, 1000
                end
            end
                        port:begin(TR_BAUD)
            probe_state = 2
            last_probe_time = now
            return update, 50
        end
        return update, 20
    elseif probe_state == 2 then
        flush_port()
        send_tramp_cmd('r', 0)
        probe_state = 3
        last_probe_time = now
        return update, 100
    elseif probe_state == 3 then
        if now - last_probe_time > 200 then
            if port:available() >= 16 then
                clear_buff_rx()
                while port:available() > 0 do table.insert(BUFF_RX, port:read()) end
                local r_ok = false
                for i = 1, #BUFF_RX - 1 do
                    if BUFF_RX[i] == 0x0F and BUFF_RX[i+1] == string.byte('r') and #BUFF_RX >= (i + 15) then
                        local pmax = BUFF_RX[i+6] | (BUFF_RX[i+7] << 8)
                        if pmax > 0 then 
                            tr_pmax = pmax 
                            if tr_pmax <= 10 then 
                                tr_index_mode = true
                                                            end
                        end
                        r_ok = true
                        break
                    end
                end
                flush_port()
                send_tramp_cmd('v', 0)
                probe_state = 31 
                last_probe_time = now
                return update, 100
            end
        end
        if now - last_probe_time > 400 then
            send_msg(4, "AutoDetect sequence failed. HALT")
            probe_state = 99
            return update, 1000
        end
        return update, 20
    elseif probe_state == 31 then
        if now - last_probe_time > 200 then
            if port:available() >= 16 then
                clear_buff_rx()
                while port:available() > 0 do table.insert(BUFF_RX, port:read()) end
                local res, details = process_tr_response(BUFF_RX)
                if res then
                    send_msg(6, "VTX DETECTED: " .. res)
                    if details then send_msg(6, details) end
                    vtx_log(LOG_EVT_DETECT, last_target_band, last_target_chan, 0, 0, 0)
                    last_valid_response_time = now
                    probe_state = 5
                    return update, 1000
                end
            end
            send_msg(4, "AutoDetect sequence failed. Waiting...")
            last_probe_time = now
            probe_state = 99 
            return update, 1000
        end
        return update, 20
    elseif probe_state == 5 then
        local active_plvls = {}
        for i = 1, 5 do
            local val = floor(plvl_params[i]:get() or -1)
            if val >= 0 then
                t_ins(active_plvls, {sa_idx = i - 1, mw = val})
            end
        end
        if #active_plvls == 0 then
            t_ins(active_plvls, {sa_idx = 0, mw = 25})
        end
        local num_pwr_pos = 1 + #active_plvls
        last_num_pwr_pos = num_pwr_pos
        local p_pos = get_rc_pos(VTXD_POWER_SW, num_pwr_pos)
        local c_pos = get_rc_pos(VTXD_CHAN_SW, 6)
        local timeout_ms = math.max(5000, floor((VTXD_TIMEOUT:get() or 60)) * 1000)
        if last_valid_response_time > 0 and now - last_valid_response_time > timeout_ms then
            send_msg(4, "Link lost! Resetting...")
            vtx_log(LOG_EVT_LINKLOST, last_target_band, last_target_chan, 0, 0, 0)
            last_valid_response_time = 0
            detected_vtx = VTX_NONE
            probe_state = 0
            return update, 2000
        end
        if p_pos ~= -1 and c_pos ~= -1 then
            local sa_f_index = 0
                if p_pos ~= last_pwr_pos or c_pos ~= last_ch_pos then
                    local p_changed = (p_pos ~= last_pwr_pos)
                    local c_changed = (c_pos ~= last_ch_pos)
                    local sa_p_index = 0
                    local target_mw = 0
                    if p_pos == 0 then
                        sa_p_index = 0
                        target_mw = 0
                    else
                        local lvl = active_plvls[p_pos]
                        if lvl then
                            sa_p_index = lvl.sa_idx
                            target_mw = lvl.mw
                        end
                    end
                    local sel_bnd = floor(VTX_CH_BND[c_pos + 1]:get() or 4)
                    local sel_chn = floor(VTX_CH_SCH[c_pos + 1]:get() or 1)
                    if sel_chn < 1 then sel_chn = 1 end
                    if sel_chn > 8 then sel_chn = 8 end
                    last_target_band = sel_bnd
                    last_target_chan = sel_chn
                    last_target_mw   = target_mw
                    local target_freq = 0
                    if VIDEO_CHANNELS[sel_bnd] then
                        target_freq = VIDEO_CHANNELS[sel_bnd][sel_chn]
                    end
                    sa_f_index = (sel_bnd * 8) + (sel_chn - 1)
                    local pwr_str = (p_pos == 0) and "PIT" or s_fmt("%dmW", target_mw)
                                        flush_port()
                    if detected_vtx >= VTX_SA10 and detected_vtx <= VTX_SA21 then
                        if c_changed then
                            send_sa_cmd(0x07, sa_f_index)
                            pending_sa_chan_idx = sa_f_index
                            pending_sa_chan_retries = 0
                            pending_sa_chan_time = now + SA_CHAN_RETRY_DELAY_MS
                            send_msg(6, "SA>> Ch:" .. sa_f_index .. " " .. (BAND_NAMES[sel_bnd + 1] or "?") .. sel_chn .. " " .. target_freq .. "MHz")
                            vtx_log(LOG_EVT_CMD_CH, sel_bnd, sel_chn, target_freq, target_mw, 0)
                            last_ch_pos = c_pos
                        end
                        if p_changed then
                            local final_pw = nil
                            if detected_vtx == VTX_SA21 then
                                if p_pos == 0 then
                                    send_sa_cmd(0x0B, 0x01)
                                    final_pw = nil
                                else
                                    send_sa_cmd(0x0B, 0x04)
                                    final_pw = mw_to_dbm(target_mw) | 0x80
                                end
                            elseif detected_vtx == VTX_SA20 then
                                if p_pos == 0 then
                                    send_sa_cmd(0x0B, 0x01)
                                    final_pw = nil
                                else
                                    send_sa_cmd(0x0B, 0x04)
                                    final_pw = sa_p_index
                                end
                            elseif detected_vtx == VTX_SA10 then
                                local dac_tbl = {7, 16, 25, 40, 40}
                                final_pw = (p_pos == 0) and 7 or dac_tbl[sa_p_index + 1]
                            end
                            if final_pw then
                                send_sa_cmd(0x05, final_pw)
                                pending_sa_power = final_pw
                                pending_sa_time = now + 500
                            end
                            send_msg(6, "SA>> Pw:" .. pwr_str)
                            vtx_log(LOG_EVT_CMD_PW, sel_bnd, sel_chn, target_freq, target_mw, p_pos == 0 and 1 or 0)
                            last_pwr_pos = p_pos
                        end
                    elseif detected_vtx == VTX_TRMP then
                        if p_changed then
                            if p_pos == 0 then
                                if tr_index_mode then
                                    pending_tr_power = 1
                                    pending_tr_pit = 0
                                else
                                    pending_tr_power = 25
                                    pending_tr_pit = 0
                                end
                            else
                                pending_tr_power = tramp_mw_to_val(target_mw, active_plvls)
                                pending_tr_pit = 1
                            end
                            pending_tr_time = now
                            send_msg(6, "TR>> Pw:" .. pwr_str)
                            vtx_log(LOG_EVT_CMD_PW, sel_bnd, sel_chn, target_freq, target_mw, p_pos == 0 and 1 or 0)
                            last_pwr_pos = p_pos
                        elseif c_changed then
                            pending_tr_freq = target_freq
                            pending_tr_time = now
                            send_msg(6, "TR>> Fq:" .. target_freq)
                            vtx_log(LOG_EVT_CMD_CH, sel_bnd, sel_chn, target_freq, target_mw, 0)
                            last_ch_pos = c_pos
                        end
                    end
                    req_pending = true
                    pending_ack_p_pos = p_pos
                    pending_ack_c_pos = c_pos
                end
                last_probe_time = now
                probe_state = 6
                return update, 100
        end
        return update, 200
    elseif probe_state == 6 then
        if now - last_probe_time > 250 then
            flush_port()
            request_vtx_state()
            probe_state = 7
            last_probe_time = now
            return update, 100
        end
        return update, 20
    elseif probe_state == 7 then
        if now - last_probe_time > 100 then
            local had_pending = req_pending
            req_pending = false
            probe_state = 5
            if port:available() > 0 then
                clear_buff_rx()
                while port:available() > 0 do table.insert(BUFF_RX, port:read()) end
                local res, details = nil, nil
                if detected_vtx >= VTX_SA10 and detected_vtx <= VTX_SA21 then
                    res, details = process_sa_response(BUFF_RX)
                elseif detected_vtx == VTX_TRMP then
                    res, details = process_tr_response(BUFF_RX)
                end
                if details then
                    last_valid_response_time = now
                    if had_pending then
                        -- Перевіряємо чи користувач не переключився поки чекали ACK
                        local cur_p = get_rc_pos(VTXD_POWER_SW, last_num_pwr_pos)
                        local cur_c = get_rc_pos(VTXD_CHAN_SW, 6)
                        if cur_p == pending_ack_p_pos and cur_c == pending_ack_c_pos then
                            local ack_pw = (last_pwr_pos == 0) and "PIT" or (last_target_mw .. "mW")
                            send_msg(6, "OK " .. last_confirmed_freq .. "MHz " .. ack_pw)
                        end
                    end
                    vtx_log(LOG_EVT_ACK, last_target_band, last_target_chan, 0, last_target_mw, last_pwr_pos == 0 and 1 or 0)
                end
            end
            return update, 500
        end
        return update, 20
    elseif probe_state == 99 then
        if now - last_probe_time > 60000 then
            send_msg(6, "Retrying AutoDetect...")
            probe_state = 0
            return update, 100
        end
        return update, 1000
    end
    return update, 1000
end
local vtx_enable_param = _param:get('VTX_ENABLE')
if vtx_enable_param and vtx_enable_param > 0 then
    _param:set_and_save('VTX_ENABLE', 0)
    send_msg(4, "set VTX_ENABLE=0 and reboot autopilot")
end
return update, 1000