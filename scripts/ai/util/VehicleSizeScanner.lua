--[[
This file is part of Courseplay (https://github.com/Courseplay)
Copyright (C) 2025 Courseplay Dev Team

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.
]]

--- A utility to scan the actual vehicle size using overlap boxes.
VehicleSizeScanner = CpObject()

function VehicleSizeScanner:init()
    self.logger = Logger('VehicleSizeScanner', Logger.level.debug, CpDebug.DBG_IMPLEMENTS)
end

--- Scan the size of the given vehicle, using the given reference node (or the root node if nil).
--- This function uses overlap boxes moved towards the vehicle from all four directions to find the extents
--- by detecting collisions between the box and the vehicle.
---@param vehicle Vehicle
---@param referenceNode number|nil
---@return number front distance of the frontmost point from the reference node
---@return number rear distance of the rearmost point from the reference node
---@return number left distance of the leftmost point from the reference node
---@return number right distance of the rightmost point from the reference node
function VehicleSizeScanner:scan(vehicle, referenceNode)
    self.allSidesFound = true
    self.left = self:_measureDimension(vehicle, referenceNode, 50, 0.1, 'x')
    self.right = self:_measureDimension(vehicle, referenceNode, -50, -0.1, 'x')
    self.front = self:_measureDimension(vehicle, referenceNode, 50, 0.1, 'z')
    self.rear = self:_measureDimension(vehicle, referenceNode, -50, -0.1, 'z')
    self.logger:debug(vehicle, 'Front: %.1f Rear: %.1f Left: %.1f Right: %.1f ',
            self.front, self.rear, self.left, self.right)
    return self.front, self.rear, self.left, self.right
end

--- false if the last scan did not hit the vehicle from every side (no collision geometry), the
--- dimensions of the missing sides are then defaults, not measurements
function VehicleSizeScanner:isComplete()
    return self.allSidesFound
end

function VehicleSizeScanner:getLength()
    -- front is positive z, rear is negative z
    return self.front - self.rear
end

function VehicleSizeScanner:getWidth()
    -- left is positive x, right is negative x
    return self.left - self.right
end

function VehicleSizeScanner:_measureDimension(vehicle, referenceNode, startDistance, endDistance, axis)
    local step = endDistance > startDistance and 0.1 or -0.1
    local boxHalfSize = 25
    local obX, obY, obZ, getLocalPosition
    if axis == 'x' then
        getLocalPosition = function(node, d)
            return localToWorld(node, d, 0, 0)
        end
        -- a rectangle (thin box) in the y-z plane, moving along the x axis
        obX, obY, obZ = 0.1, 10, boxHalfSize
    elseif axis == 'y' then
        getLocalPosition = function(node, d)
            return localToWorld(node, 0, d, 0)
        end
        -- a rectangle (thin box) in the x-z plane, moving along the y axis
        obX, obY, obZ = boxHalfSize, 0.1, boxHalfSize
    elseif axis == 'z' then
        getLocalPosition = function(node, d)
            return localToWorld(node, 0, 0, d)
        end
        -- a rectangle (thin box) in the x-y plane, moving along the z axis
        obX, obY, obZ = boxHalfSize, 10, 0.1
    end
    local dimension = 3
    local node = referenceNode or vehicle.rootNode
    local xRot, yRot, zRot = getWorldRotation(node)
    self.vehicleBeingScanned = vehicle
    self.scannedVehicleFound = false
    -- create an overlap box, very thin, like a plane and move it towards the vehicle until we find a collision
    for ix = startDistance, endDistance, step do
        local x, y, z = getLocalPosition(vehicle.rootNode, ix)
        overlapBox(x, y, z, xRot, yRot, zRot, obX, obY, obZ, "_overlapBoxCallback", self, CpUtil.getDefaultCollisionFlags(), true, true, true, true)
        if self.scannedVehicleFound then
            --PathfinderUtil.addOverlapBox(x, y, z, xRot, yRot, zRot, obX, obY, obZ)
            dimension = ix
            break
        end
    end
    if not self.scannedVehicleFound then
        self.allSidesFound = false
    end
    return dimension
end

--- Left and right extents of the vehicle in slices behind referenceNode, along the root node's axes. A wide
--- implement is often only wide at the rear (rake rotors, sprayer booms), which a single box can't follow.
---@param referenceNode number the slices are relative to this node, usually the input attacher joint
---@param sliceLength number
---@param maxLength number scan this far behind referenceNode
---@return table [{zFront, zRear, left, right}] front to rear, left positive, slices without the vehicle left out
function VehicleSizeScanner:scanSlices(vehicle, referenceNode, sliceLength, maxLength)
    local root = vehicle.rootNode
    local rx, ry, rz = localToLocal(referenceNode, root, 0, 0, 0)
    local xRot, yRot, zRot = getWorldRotation(root)
    local reach = 25
    self.vehicleBeingScanned = vehicle
    local function hits(x1, x2, z1, z2)
        self.scannedVehicleFound = false
        local x, y, z = localToWorld(root, (x1 + x2) / 2, ry, (z1 + z2) / 2)
        overlapBox(x, y, z, xRot, yRot, zRot, (x2 - x1) / 2, 5, (z2 - z1) / 2, '_overlapBoxCallback', self,
                CpUtil.getDefaultCollisionFlags(), true, true, true, true)
        return self.scannedVehicleFound
    end
    local slices = {}
    for zFront = rz, rz - maxLength + sliceLength / 2, -sliceLength do
        local zRear = zFront - sliceLength
        if hits(rx - reach, rx + reach, zRear, zFront) then
            -- a box from x to the far side hits the vehicle exactly when the vehicle reaches past x
            local inside, outside = rx - reach, rx + reach
            while outside - inside > 0.05 do
                local x = (inside + outside) / 2
                if hits(x, rx + reach, zRear, zFront) then
                    inside = x
                else
                    outside = x
                end
            end
            local left = outside
            inside, outside = rx + reach, rx - reach
            while inside - outside > 0.05 do
                local x = (inside + outside) / 2
                if hits(rx - reach, x, zRear, zFront) then
                    inside = x
                else
                    outside = x
                end
            end
            table.insert(slices, { zFront = zFront - rz, zRear = zRear - rz, left = left - rx, right = outside - rx })
        end
    end
    return slices
end

function VehicleSizeScanner:_overlapBoxCallback(transformId)
    local collidingObject = g_currentMission.nodeToObject[transformId]
    if collidingObject and self.vehicleBeingScanned == collidingObject then
        self.scannedVehicleFound = true
    end
end

