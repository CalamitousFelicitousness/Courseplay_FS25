--- Checks a planned path of a vehicle and its towed implement against static objects: poles, trees, fences,
--- buildings. Vehicles and bales are left to the proximity sensor. The outline is PathfinderUtil.VehicleData's,
--- the towed implement in slices, its axle following the hitch along the path, so it cuts inside a curve.
---@class RigSweep
RigSweep = CpObject()
RigSweep.step = 0.5
--- Height band above the terrain, skipping ground clutter and overhead lines
RigSweep.minHeight = 0.3
RigSweep.maxHeight = 2.5

---@param clearance number distance to keep from objects
function RigSweep:init(vehicle, clearance)
    self.vehicle = vehicle
    self.vehicleData = PathfinderUtil.VehicleData(vehicle, true, 0, clearance)
    self.towedImplement = self.vehicleData:getTowedImplement()
    if self.towedImplement then
        self.hitchOffset = self.vehicleData:getHitchOffset()
        self.hitchToAxle = self:getHitchToAxleDistance()
    end
    local reverserNode = AIUtil.getReverserNode(vehicle, nil, true)
    if reverserNode then
        local _, _, dz = localToLocal(reverserNode, vehicle:getAIDirectionNode(), 0, 0, 0)
        self.reverserOffset = math.abs(dz)
    end
end

local function getHelperNode()
    if not RigSweep.helperNode then
        RigSweep.helperNode = CpUtil.createNode('rigSweepHelper', 0, 0, 0)
    end
    return RigSweep.helperNode
end

--- Distance from the hitch to the towed implement's axle, along the implement
function RigSweep:getHitchToAxleDistance()
    local implement = self.towedImplement
    local joint = implement:getActiveInputAttacherJoint()
    if joint and implement.steeringAxleNode then
        local _, _, jz = localToLocal(joint.node, implement.rootNode, 0, 0, 0)
        local _, _, az = localToLocal(implement.steeringAxleNode, implement.rootNode, 0, 0, 0)
        if jz - az > 0.5 then
            return jz - az
        end
    end
    return AIUtil.getTowBarLength(self.vehicle) or 3
end

---@return number|nil current heading (y rotation) of the towed implement
function RigSweep:getTowedImplementYRot()
    if self.towedImplement then
        local dx, _, dz = localDirectionToWorld(self.towedImplement.rootNode, 0, 0, 1)
        return MathUtil.getYRotationFromDirection(dx, dz)
    end
end

--- Course waypoints driven in reverse are where the reverser node goes, the direction node is ahead of them
---@return table points with the reverse ones moved to the direction node
function RigSweep:getDirectionNodePoints(points)
    if not self.reverserOffset or self.reverserOffset < 0.1 then
        return points
    end
    local result = {}
    for i, p in ipairs(points) do
        local q = p
        if p.rev then
            local a, b = points[i - 1], points[i + 1]
            local dirX, dirZ
            if a and MathUtil.vector2Length(p.x - a.x, p.z - a.z) > 0.01 then
                dirX, dirZ = MathUtil.vector2Normalize(p.x - a.x, p.z - a.z)
            elseif b and b.rev and MathUtil.vector2Length(b.x - p.x, b.z - p.z) > 0.01 then
                dirX, dirZ = MathUtil.vector2Normalize(b.x - p.x, b.z - p.z)
            end
            if dirX then
                -- dir is the way the rig moves, backwards
                q = { x = p.x - dirX * self.reverserOffset, z = p.z - dirZ * self.reverserOffset, rev = true }
            end
        end
        table.insert(result, q)
    end
    return result
end

--- Poses along a polyline, every step meters.
---@param points table [{x, z, rev}] positions of the vehicle's direction node, rev when reversing to the point, then
--- the position of the reverser node, like on a course
---@param towedYRot number|nil heading of the towed implement at the first point, aligned with the vehicle if nil
---@return table [{x, z, yRot, towedYRot, d, rev}], d is the distance from the first point
function RigSweep:getPoses(points, towedYRot)
    points = self:getDirectionNodePoints(points)
    local poses = {}
    local axleX, axleZ
    local function addPose(x, z, yRot, d, rev)
        local pose = { x = x, z = z, yRot = yRot, d = d, rev = rev }
        if self.towedImplement then
            local dirX, dirZ = MathUtil.getDirectionFromYRotation(yRot)
            local hitchX, hitchZ = x + dirX * self.hitchOffset, z + dirZ * self.hitchOffset
            if not axleX or rev then
                -- in reverse the implement is steered along the path, following the hitch it would jackknife
                local tx, tz = MathUtil.getDirectionFromYRotation((not rev and towedYRot) or yRot)
                axleX, axleZ = hitchX - tx * self.hitchToAxle, hitchZ - tz * self.hitchToAxle
            end
            -- the axle moves towards the hitch, keeping its distance
            local tx, tz = hitchX - axleX, hitchZ - axleZ
            local length = MathUtil.vector2Length(tx, tz)
            tx, tz = tx / length, tz / length
            axleX, axleZ = hitchX - tx * self.hitchToAxle, hitchZ - tz * self.hitchToAxle
            pose.towedYRot = MathUtil.getYRotationFromDirection(tx, tz)
        end
        table.insert(poses, pose)
    end
    local d, yRot = 0, nil
    for i = 1, #points - 1 do
        local p, n = points[i], points[i + 1]
        local length = MathUtil.vector2Length(n.x - p.x, n.z - p.z)
        if length > 0.01 then
            local dirX, dirZ = (n.x - p.x) / length, (n.z - p.z) / length
            yRot = MathUtil.getYRotationFromDirection(dirX, dirZ) + (n.rev and math.pi or 0)
            local nSteps = math.ceil(length / self.step)
            for j = 0, nSteps - 1 do
                local s = length * j / nSteps
                addPose(p.x + dirX * s, p.z + dirZ * s, yRot, d + s, n.rev)
            end
            d = d + length
        end
    end
    if yRot then
        addPose(points[#points].x, points[#points].z, yRot, d, points[#points].rev)
    end
    return poses
end

---@return table [{x, z, rev}] waypoints of the course
function RigSweep.getCoursePoints(course)
    local points = {}
    for i = 1, course:getNumberOfWaypoints() do
        local x, _, z = course:getWaypointPosition(i)
        table.insert(points, { x = x, z = z, rev = course:isReverseAt(i) })
    end
    return points
end

function RigSweep:overlapBoxCallback(transformId)
    if not getHasClassId(transformId, ClassIds.TERRAIN_TRANSFORM_GROUP) and
            not PathfinderCollisionDetector.NODES_TO_IGNORE[transformId] then
        self.objectName = getName(transformId)
    end
end

function RigSweep:overlaps(node, boxParams)
    local halfHeight = (self.maxHeight - self.minHeight) / 2
    local x, y, z = localToWorld(node, boxParams.xOffset, self.minHeight + halfHeight, boxParams.zOffset)
    local xRot, yRot, zRot = getWorldRotation(node)
    self.objectName = nil
    overlapBox(x, y, z, xRot, yRot, zRot, boxParams.width, halfHeight, boxParams.length, 'overlapBoxCallback', self,
            CpUtil.getDefaultCollisionFlags(), false, false, true, true)
    if self.objectName then
        self.lastHit = { x, y, z, xRot, yRot, zRot, boxParams.width, halfHeight, boxParams.length }
    end
    return self.objectName ~= nil
end

---@return string|nil name of a static object the rig overlaps at this pose
function RigSweep:findObjectAtPose(pose)
    local node = getHelperNode()
    PathfinderUtil.setWorldPositionAndRotationOnTerrain(node, pose.x, pose.z, pose.yRot, 0)
    if self:overlaps(node, self.vehicleData:getVehicleOverlapBoxParams()) then
        return self.objectName
    end
    if self.towedImplement then
        local x, _, z = localToWorld(node, 0, 0, self.hitchOffset)
        PathfinderUtil.setWorldPositionAndRotationOnTerrain(node, x, z, pose.towedYRot, 0)
        if self:overlaps(node, self.vehicleData:getTowedImplementOverlapBoxParams()) then
            local slices = self.vehicleData:getTowedImplementSliceBoxParams()
            if not slices or #slices == 0 then
                return self.objectName
            end
            for _, boxParams in ipairs(slices) do
                if self:overlaps(node, boxParams) then
                    return self.objectName
                end
            end
        end
    end
end

--- First pose where the rig runs into a static object. An object the rig already overlaps at the first pose (a
--- fence alongside) is ignored until the rig is clear of it.
---@return number|nil index of the pose
---@return string|nil name of the object
---@return string|nil name of the object overlapped at the first pose
function RigSweep:findFirstCollision(poses)
    local i, alreadyTouching = 1, nil
    while i <= #poses do
        local objectName = self:findObjectAtPose(poses[i])
        if not objectName then
            break
        end
        alreadyTouching = objectName
        i = i + 1
    end
    for j = i + 1, #poses do
        local objectName = self:findObjectAtPose(poses[j])
        if objectName then
            return j, objectName, alreadyTouching
        end
    end
    return nil, nil, alreadyTouching
end

--- The last box that hit an object, in red
function RigSweep:draw()
    if self.lastHit then
        local x, y, z, xRot, yRot, zRot, width, height, length = unpack(self.lastHit)
        DebugUtil.drawOverlapBox(x, y, z, xRot, yRot, zRot, width, height, length, 1, 0, 0)
    end
end
