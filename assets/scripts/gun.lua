-- Physics-block shooting gun (ADR-0024) — a MonoBehaviour-style ECS script on
-- the player, and the engine's one gun (ADR-0283: the C++ ShootingSystem it was
-- ported from is gone). On "fire" it spawns a dynamic, swept (CCD) cube along the
-- camera aim. On start it ALSO generates a gun viewmodel
-- with the procgen builders and spawns it as its own camera-following entity.
--
-- `camera`/`input`/`spawn`/`sound` are the gameplay surface; `mesh.*` are the
-- procgen builders — both open in the ScriptSystem VM (ADR-0023/0024). The
-- muzzle sound is the PROCEDURAL "sfx/shot" clip the arena registers at start
-- (sfx.gunshot -> AudioSystem::registerClip, ADR-0071) — no sound file exists.

local M = {}

-- A shove, not a crash: the cube weighs what its size makes it (as water, 3.4 kg), and somebody of 77 kg keeps their feet.
-- (0.5 m at 50 m/s was 125 kg at 180 km/h, and threw a person off the level.)
local SPEED = 20.0   -- launch speed (m/s)
local SIZE  = 0.15   -- bullet cube edge (m)
local MAX   = 500    -- bullet cap, like the C++ shooter

-- BARE HANDS push what is in front of you, at the point you look at, the way you look: a shove with both hands, or a kick.
--   on       the action that does it
--   reach    how far it gets, from the eye (m)
--   below    how far under the eye it starts (m). A kick lands about the hips: as hard, high on the chest, it spun somebody
--            heels over head
--   across   how wide a hand or a foot is (m)
--   impulse  how hard (N s): somebody of 77 kg, if all of them went with it, would leave at impulse / 77 m/s
--   speed    how fast the hand or the foot goes (m/s). What it hits leaves no faster: an arm gives way, and takes little of a kick
local PUSHES = {
    -- the shove: somebody puts a foot out, or a few, and nearly always keeps their feet
    { on = "fire", reach = 1.5, below = 0.1, across = 0.2, impulse = 60, speed = 5 },
    -- the kick: how they stand decides whether they stay up. Dancing on the flat, nearly all do (30 of 32)
    { on = "kick", reach = 1.8, below = 0.55, across = 0.15, impulse = 90, speed = 12 },
}

-- A little gun, kit-bashed from primitives. The barrel runs along local +Z (the
-- "forward" the follow script aims down the camera direction).
local function build_gun()
    local receiver = mesh.box({ 0.09, 0.12, 0.34 })
    local barrel = mesh.translate(
        mesh.rotate_x(mesh.cylinder(0.028, 0.55), math.pi * 0.5),  -- Y-up -> +Z
        { 0.0, 0.03, 0.34 })
    local grip = mesh.translate(
        mesh.rotate_x(mesh.box({ 0.07, 0.20, 0.09 }), 0.35),
        { 0.0, -0.16, -0.10 })
    local sight = mesh.translate(mesh.box({ 0.02, 0.04, 0.05 }), { 0.0, 0.10, 0.10 })
    return mesh.recompute_normals(mesh.merge({ receiver, barrel, grip, sight }))
end

-- The viewmodel's own behaviour: glue itself to the camera every frame, barrel
-- pointing where you look. Snap PrevTransform so it renders crisp (no smear).
-- Slot 1 = bare hands (gun stowed out of sight), slot 2 = gun drawn, slot 3 = the map (gun stowed;
-- CityMapToolSystem). The viewmodel tracks the slot
-- itself (it can't be hidden via the API, so it stows far below the world when holstered). The main
-- script tracks the same slot keys independently to gate firing — both start on slot 1.
--
-- FIRST PERSON ONLY (camera.first_person()): a viewmodel is the first-person
-- hand — in a vehicle's chase camera or the on-foot shoulder rig it would just
-- float beside the player. Slot presses are ignored outside first person (you
-- can't draw the gun while driving), and the drawn/holstered state survives the
-- ride: step out of the car and the gun is back in your hand.
local FOLLOW = [[
local G = { equipped = false }
function G:update(e, dt)
    local fp = camera.first_person()
    if fp then
        if input.pressed("slot_2") then self.equipped = true end
        if input.pressed("slot_1") then self.equipped = false end
        if input.pressed("slot_3") then self.equipped = false end   -- the map
        if input.pressed("slot_4") or input.pressed("slot_5") or input.pressed("slot_6") or
           input.pressed("slot_7") or input.pressed("slot_8") then
            self.equipped = false   -- the chute, the suit, the grapple
        end
    end
    if not (self.equipped and fp and camera.hands_free()) then   -- holstered, or the hands are busy: stow it
        entity.set_position(e, { 0.0, -100000.0, 0.0 })
        entity.snap_prev(e)
        return
    end
    local eye, fwd, right = camera.eye(), camera.forward(), camera.right()
    entity.set_position(e, {
        eye[1] + fwd[1] * 0.35 + right[1] * 0.18,
        eye[2] + fwd[2] * 0.35 + right[2] * 0.18 - 0.18,
        eye[3] + fwd[3] * 0.35 + right[3] * 0.18,
    })
    entity.look_along(e, fwd)
    entity.snap_prev(e)
end
return G
]]

function M:start(e)
    self.fired = 0
    self.equipped = false        -- start with bare hands; press 2 to draw the gun, 1 to put it away
    self.bare = true             -- nothing in them at all: neither the gun nor a map, a chute, a grapple
    spawn.model{
        mesh      = build_gun(),
        position  = { 0.0, -100000.0, 0.0 },   -- spawn holstered (slot 1 = bare hands)
        color     = { 0.14, 0.14, 0.16 },
        metallic  = 0.9,
        roughness = 0.25,
        script    = FOLLOW,
    }
end

function M:update(e, dt)
    -- Same first-person gate as the viewmodel (see FOLLOW): no drawing or
    -- firing from the driver's seat or the shoulder rig.
    local fp = camera.first_person()
    if fp then
        if input.pressed("slot_2") then self.equipped = true end
        if input.pressed("slot_1") then self.equipped = false end
        if input.pressed("slot_3") then self.equipped = false end   -- the map
        if input.pressed("slot_4") or input.pressed("slot_5") or input.pressed("slot_6") or
           input.pressed("slot_7") or input.pressed("slot_8") then
            self.equipped = false   -- the chute, the suit, the grapple
        end
        for slot = 1, 8 do
            if input.pressed("slot_" .. slot) then self.bare = slot == 1 end
        end
    end
    if not (fp and camera.hands_free()) then return end   -- third person / climbing
    if self.bare and input.pointer_free() then
        for _, push in ipairs(PUSHES) do
            if input.pressed(push.on) then
                local eye = camera.eye()
                physics.push{ from = { eye[1], eye[2] - push.below, eye[3] }, along = camera.forward(), reach = push.reach, across = push.across,
                              impulse = push.impulse, speed = push.speed }
            end
        end
    end
    if not self.equipped then return end
    if self.fired >= MAX then return end
    if not input.pressed("fire") or not input.pointer_free() then return end   -- a click on a UI panel is not a shot

    local eye   = camera.eye()
    local fwd   = camera.forward()
    local right = camera.right()

    -- Muzzle: in front of the eye, nudged right and down (mirrors the C++ one).
    local pos = {
        eye[1] + fwd[1] * 0.5 + right[1] * 0.2,
        eye[2] + fwd[2] * 0.5 + right[2] * 0.2 - 0.15,
        eye[3] + fwd[3] * 0.5 + right[3] * 0.2,
    }
    local vel = { fwd[1] * SPEED, fwd[2] * SPEED, fwd[3] * SPEED }

    spawn.block{
        position    = pos,
        origin      = eye,     -- a muzzle behind a pane from the eye swallows the shot
        ccd         = true,    -- small and fast: swept, or it tunnels through a thin wall
        velocity    = vel,
        size        = SIZE,
        restitution = 0.7,
        friction    = 0.3,
        color       = { 1.0, 0.85, 0.1 },
        emission    = { 0.5, 0.3, 0.0 },
    }
    -- Muzzle crack: flat (it's the player's own gun), pitch jittered so rapid
    -- fire doesn't sound machine-stamped.
    sound.play{
        clip   = "sfx/shot",
        volume = 0.9,
        pitch  = 0.95 + 0.1 * math.random(),
    }
    self.fired = self.fired + 1
end

return M
