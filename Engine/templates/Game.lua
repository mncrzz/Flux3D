-- Move the spheres or add a new object named Pickup to change the course.
local radius = 1.1
local pickups, collected = {}, {}
local score, seconds = 0, 0
local counter, hint, panel

local function restart()
    for _, item in ipairs(pickups) do item:setActive(true) end
    collected, score, seconds = {}, 0, 0
    ui.setText(hint, "Walk through the blue lights   /   WASD")
end

function onStart(self)
    pickups = scene.findAll("Pickup")
    panel = ui.createPanel(20, 20, 326, 77, .035, .045, .06, .84)
    ui.setCornerRadius(panel, 12)
    counter = ui.createText("", 38, 29, 26)
    hint = ui.createText("", 38, 62, 17)
    restart()
end

function onReload()
    for _, item in ipairs(pickups) do item:setActive(true) end
    ui.remove(panel)
    ui.remove(counter)
    ui.remove(hint)
end

function onUpdate(self, dt)
    if #pickups == 0 then
        ui.setText(hint, "Add a sphere named Pickup to the scene")
        return
    end
    if score == #pickups then
        if input.isKeyDown("R") then restart() end
        return
    end
    seconds = seconds + dt
    local x, _, z = camera.getViewRay()
    for _, item in ipairs(pickups) do
        if not collected[item.id] then
            local px, _, pz = item:getPosition()
            if (px - x)^2 + (pz - z)^2 <= radius^2 then
                item:setActive(false)
                collected[item.id] = true
                score = score + 1
                audio.play2D("sounds/pickup.wav", .45, .9 + score * .055)
            end
        end
    end
    ui.setText(counter, string.format("%d / %d      %.1f s", score, #pickups, seconds))
    if score == #pickups then ui.setText(hint, "Course complete   /   R to restart") end
end
