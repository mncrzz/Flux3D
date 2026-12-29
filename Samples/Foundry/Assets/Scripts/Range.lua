-- Training range. Set the starting slot here, or switch with 1..4 during Play.
local slot = 1
local weapons = {
    { name = "G17", size = 17, interval = .16, reach = .15, sight = .016, sound = "shot", kick = 7 },
    { name = "K24", size = 24, interval = .11, reach = .41, sight = .042, sound = "rifle", kick = 4, auto = true },
    { name = "R30", size = 30, interval = .13, reach = .53, sight = .042, sound = "rifle", kick = 5, auto = true },
    { name = "P6", size = 6, interval = .8, reach = .63, sight = .027, sound = "blast", kick = 10 },
}
local elapsed, phase, stride, aim, sinceShot = 0, 0, 0, 0, 1
local reload, inspect, swap, nextSlot, dry = -1, -1, -1, slot, false
local torch, visible, wasDown = false, true, false
local previous, plates, hud = {}, {}, {}
local count = 0
local score, hitTime, nextStep = 0, 0, math.pi
local sin, cos, exp = math.sin, math.cos, math.exp

local function smooth(a, b, t)
    t = math.max(0, math.min(1, (t - a) / (b - a)))
    return t * t * (3 - 2 * t)
end

local function pressed(key)
    local down = input.isKeyDown(key)
    local edge = down and not previous[key]
    previous[key] = down
    return edge
end

local function play(clip, volume)
    audio.play2D("Assets/Sound/" .. clip .. ".wav", volume, .97 + math.random() * .06)
end

local function text(anchor, align, x, y, size)
    local id = ui.createText("", x, y, size)
    ui.setSize(id, 0, size * 1.3)
    ui.setAnchor(id, anchor)
    ui.setAlign(id, align)
    return id
end

local function resetPlates()
    score = 0
    for _, plate in pairs(plates) do
        plate.hit, plate.spin = false, 0
    end
end

local function swingPlates(dt)
    for _, plate in pairs(plates) do
        local dest = plate.hit and 1.269 or 0
        if plate.angle ~= dest or plate.spin ~= 0 then
            local remaining = math.min(dt, .25)
            while remaining > 0 do
                local h = math.min(remaining, .004)
                plate.spin = plate.spin + ((dest - plate.angle) * 93 - plate.spin * 7.9) * h
                plate.angle = plate.angle + plate.spin * h
                if plate.angle > 1.479 then plate.angle, plate.spin = 1.479, -.37 * plate.spin end
                if plate.angle < 0 then plate.angle, plate.spin = 0, -.21 * plate.spin end
                remaining = remaining - h
            end
            if math.abs(plate.angle - dest) < .0006 and math.abs(plate.spin) < .019 then
                plate.angle, plate.spin = dest, 0
            end
            plate.disc:setRotation(plate.x - math.deg(plate.angle), plate.y, plate.z)
        end
    end
end

function onStart(self)
    for _, w in ipairs(weapons) do w.ammo = w.size end
    for _, disc in ipairs(scene.findAll("Steel disc")) do
        local x, y, z = disc:getRotation()
        plates[disc.id] = {disc = disc, x = x, y = y, z = z, angle = 0, spin = 0, hit = false}
        count = count + 1
    end
    hud.score = text("top-right", "right", -24, 16, 21)
    hud.ammo = text("bottom-right", "right", -24, -16, 24)
    hud.keys = text("bottom-left", "left", 24, -16, 17)
    hud.reticle = text("center", "center", 0, 0, 20)
    ui.setText(hud.keys, "1-4   Switch      R   Reload      I   Inspect      F   Light      H   Holster      G   Reset")
    audio.play2D("Assets/Sound/room.wav", .12, 1, true)
    print("Foundry 07 / Range ready")
end

function onReload()
    for _, id in pairs(hud) do ui.remove(id) end
    for _, plate in pairs(plates) do plate.disc:setRotation(plate.x, plate.y, plate.z) end
    camera.setViewModel(nil)
    camera.setFlashlight(false)
    audio.stopAll()
end

local function fire(w)
    sinceShot = 0
    w.ammo = w.ammo - 1
    play(w.sound .. math.random(0, slot == 1 and 2 or 1), .65)
    camera.shake(.18, 2.8)
    local x, y, z, dx, dy, dz = camera.getViewRay()
    local hit = physics.raycast(x, y, z, dx, dy, dz, 100)
    if not hit.hit then return end
    scene.decal(hit.x, hit.y, hit.z, hit.nx, hit.ny, hit.nz, .055, 24, .12, .09, .065, hit.id)
    local plate = plates[hit.id]
    if plate then
        play("ring" .. math.random(0, 1), .34)
        hitTime = .2
        plate.spin = 5.3 + math.random() * 1.9
        if not plate.hit then
            score = score + 1
            plate.hit = true
        end
    else
        audio.play3D("Assets/Sound/chip" .. math.random(0, 1) .. ".wav", hit.x, hit.y, hit.z, .43)
    end
end

local function actions(dt)
    local w = weapons[slot]
    local locked = input.isCursorLocked()
    local down = locked and input.isMouseDown(0)
    local ready = reload < 0 and inspect < 0 and swap < 0
    if locked and pressed("F") then
        torch = not torch
        camera.setFlashlight(torch)
        play("click", .26)
    end
    if locked and (pressed("G") or pressed("T")) then resetPlates() end
    if locked and pressed("H") and ready then visible = not visible end
    if ready and locked and visible then
        for i = 1, #weapons do
            if i ~= slot and input.isKeyDown(tostring(i)) then
                swap, nextSlot = 0, i
                play("cloth0", .37)
                break
            end
        end
        if swap < 0 then
            if pressed("R") and w.ammo < w.size then
                reload, dry = 0, w.ammo == 0
                play(slot == 1 and "release" or "slide", .38)
            elseif pressed("I") then
                inspect = 0
                play("cloth0", .26)
            elseif down and (w.auto or not wasDown) and sinceShot >= w.interval then
                if w.ammo > 0 then fire(w) elseif not wasDown then play("click", .4) end
            end
        end
    end
    wasDown = down
    if swap >= 0 then
        swap = swap + dt
        if swap >= .28 then slot = nextSlot end
        if swap > .59 then swap = -1 end
    end
    if reload >= 0 then
        local old = reload
        reload = reload + dt
        if old < .84 and reload >= .84 then play(slot == 1 and "seat" or "insert", .52) end
        if dry and old < 1.21 and reload >= 1.21 then play(slot == 1 and "rack" or "boltback", .43) end
        if reload > 1.61 then
            w.ammo = w.size
            reload = -1
        end
    end
    if inspect >= 0 then
        inspect = inspect + dt
        if inspect > 2.4 then inspect = -1 end
    end
    local aiming = locked and visible and ready and input.isMouseDown(1)
    aim = aim + ((aiming and 1 or 0) - aim) * (1 - exp(-15 * dt))
end

local function animate(w, dt)
    local moving = input.isCursorLocked() and (input.isKeyDown("W") or input.isKeyDown("A")
        or input.isKeyDown("S") or input.isKeyDown("D"))
    stride = stride + ((moving and 1 or 0) - stride) * (1 - exp(-9 * dt))
    phase = phase + stride * dt * (input.isKeyDown("SHIFT") and 10.8 or 7.6)
    if phase > nextStep then
        play("step" .. math.random(0, 5), .24 * stride)
        nextStep = nextStep + math.pi
    end
    local free = 1 - aim
    local breath = sin(elapsed * 1.63)
    camera.setFov(70 - 19 * aim)
    camera.setRoll((stride * .59 * sin(phase) + breath * .12) * free)
    if not visible then return end
    local reloadPose = smooth(0, .3, reload) * (1 - smooth(1.16, 1.61, reload))
    local look = smooth(0, .53, inspect) * (1 - smooth(1.78, 2.4, inspect))
    local lower = smooth(0, .28, swap) * (1 - smooth(.28, .59, swap))
    local recoil = w.kick * sin(29 * sinceShot) * exp(-12 * sinceShot)
    local slide = .033 * (1 - smooth(.014, .085, sinceShot))
    if dry and reload > 0 then slide = .033 * smooth(1.15, 1.23, reload) * (1 - smooth(1.27, 1.39, reload)) end
    local pump = smooth(.18, .34, sinceShot) * (1 - smooth(.34, .55, sinceShot))
    local pistol = slot == 1
    camera.setViewModel {
        model = slot, reach = w.reach, aim = aim, dry = dry,
        reload = reload, feed = reload % .5, inspect = inspect, slide = slide, pump = pump,
        trigger = 1 - smooth(.05, .13, sinceShot), flash = 1.9 * exp(-68 * sinceShot),
        drift = stride * sin(phase),
        x = ((pistol and .079 or .123) + .011 * stride * sin(phase)) * free - .041 * reloadPose - .08 * look,
        y = ((pistol and -.082 or -.131) - .008 * stride * cos(2 * phase) + .0025 * breath) * free
            - w.sight * aim + .036 * reloadPose - .38 * lower + .0013 * recoil,
        z = (pistol and -.379 or -.313) * free - (pistol and .459 or .183) * aim + .003 * recoil - .08 * look,
        pitch = (pistol and -4.3 or 1.1) * free + recoil + 14 * reloadPose - 34 * lower + 12 * look,
        yaw = (pistol and 7.18 or 8.23) * free + 22 * reloadPose - 49 * look,
        roll = (6.7 - 1.4 * stride * sin(phase)) * free - .31 * recoil + 42 * reloadPose - 17 * look,
    }
end

function onUpdate(self, dt)
    elapsed, sinceShot = elapsed + dt, sinceShot + dt
    hitTime = math.max(0, hitTime - dt)
    actions(dt)
    swingPlates(dt)
    local w = weapons[slot]
    animate(w, dt)
    ui.setText(hud.reticle, hitTime > 0 and "×" or (aim < .7 and visible and "+" or ""))
    local progress = string.format("PLATES    %d / %d", score, count)
    ui.setText(hud.score, count == 0 and "" or progress .. (score == count and "    G   Restart" or ""))
    local ammo = reload >= 0 and "Reloading" or w.ammo == 0 and "R   Reload" or string.format("%02d / %02d", w.ammo, w.size)
    ui.setText(hud.ammo, visible and w.name .. "     " .. ammo or "H   Draw")
    local width = ui.getScreenSize()
    ui.setVisible(hud.keys, elapsed < 9 and aim < .2 and width >= 760)
end
