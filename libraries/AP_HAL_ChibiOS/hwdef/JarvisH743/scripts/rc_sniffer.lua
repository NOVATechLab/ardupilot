-- Raw RC input sniffer: dumps whatever arrives on a scripting serial port,
-- cycling baudrates, to check if/what is actually received before trusting
-- RC protocol auto-detect.
-- Setup: SERIAL2_PROTOCOL=28 (UART3/USART3, PC10 TX / PC11 RX), SCR_ENABLE=1, reboot.
-- If nothing looks sane, also try SERIAL2_OPTIONS=1 (InvertRX) + reboot,
-- since this script cannot toggle RX invert itself.

local uart = serial:find_serial(0)
if not uart then
    gcs:send_text(3, "SNIFFER: no scripting serial found, set SERIAL2_PROTOCOL=28")
    return
end

local BAUDS = {100000, 115200, 420000}
local baud_idx = 1
local window_bytes = 0
local window_start = millis()
local hist = {}
local last_dump = "-"

uart:begin(BAUDS[baud_idx])
gcs:send_text(6, string.format("SNIFFER: start @ %d baud", BAUDS[baud_idx]))

function update()
    local n = tonumber(uart:available()) or 0
    if n > 0 then
        local s = uart:readstring(n)
        if s and #s > 0 then
            window_bytes = window_bytes + #s
            for i = 1, #s do
                local b = s:byte(i)
                hist[b] = (hist[b] or 0) + 1
            end
            local tail = (#s > 8) and s:sub(#s - 7) or s
            local hex = {}
            for i = 1, #tail do
                hex[i] = string.format("%02X", tail:byte(i))
            end
            last_dump = table.concat(hex, " ")
        end
    end

    local now = millis()
    if now - window_start >= 2000 then
        -- each line kept well under the 50-char STATUSTEXT field so
        -- nothing relies on GCS chunk reassembly
        gcs:send_text(6, string.format("B%d: %dB/2s", BAUDS[baud_idx], window_bytes))
        gcs:send_text(6, string.format("HEX: %s", last_dump))

        local top_b, top_n = nil, 0
        for b, c in pairs(hist) do
            if c > top_n then
                top_b, top_n = b, c
            end
        end
        if top_b then
            gcs:send_text(6, string.format("TOP: 0x%02X x%d", top_b, top_n))
        end

        window_bytes = 0
        hist = {}
        last_dump = "-"
        window_start = now

        baud_idx = (baud_idx % #BAUDS) + 1
        uart:begin(BAUDS[baud_idx])
    end

    return update, 100
end

return update, 1000
