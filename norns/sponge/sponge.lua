-- sponge
-- play a WiFi sponge
--
-- the sponge is found on
-- the network by its name
-- in sponges.scd

engine.name = "Sponge"

local sponge_name = "rubik"
local status = "starting..."
local octave = nil

function init()
  engine.start_sponge(sponge_name)
  redraw()
end

-- Messages from the engine (same as the stage display on a computer).
function osc.event(path, args, from)
  if path == "/sponge/ready" then
    status = "ready"
  elseif path == "/" .. sponge_name then
    octave = math.floor(args[1])
  end
  redraw()
end

function redraw()
  screen.clear()
  screen.level(15)
  screen.font_size(8)
  screen.move(0, 10)
  screen.text(sponge_name .. ": " .. status)
  if octave then
    screen.font_size(32)
    screen.move(64, 56)
    screen.text_center(octave)
  end
  screen.update()
end
