--- Keeps the rig clear of static objects at the end of a row. When the run-out to the raise point or the calculated
--- turn after it would hit something (a pole just past the field edge), ends the row earlier and/or starts the next
--- row later, by as little as needed. When no shift clears it, the row ends before an obstacle in the run-out and the
--- turn is left to the pathfinder.
---@class RowEndClearance
RowEndClearance = CpObject()
RowEndClearance.clearance = 0.5
RowEndClearance.shiftStep = 2
RowEndClearance.maxShift = 10
--- Raise this far before an obstacle in the run-out when no calculated turn is clear
RowEndClearance.stopDistance = 1
--- How far a turn ending in reverse may pass the point where it lowers and ends
RowEndClearance.loweringOverrun = 1

---@param driveStrategy AIDriveStrategyFieldWorkCourse
---@param turnContext TurnContext
function RowEndClearance:init(vehicle, driveStrategy, turnContext, workWidth)
    self.vehicle = vehicle
    self.driveStrategy = driveStrategy
    self.turnContext = turnContext
    self.workWidth = workWidth
    self.turningRadius = AIUtil.getTurningRadius(vehicle)
    local _, steeringLength = AIUtil.getSteeringParameters(vehicle)
    self.steeringLength = steeringLength
    self.sweep = RigSweep(vehicle, self.clearance)
    self.early, self.late = 0, 0
end

function RowEndClearance:debug(...)
    CpUtil.debugVehicle(CpDebug.DBG_TURN, self.vehicle, 'Row end clearance: ' .. string.format(...))
end

local function getStartNode()
    if not RowEndClearance.startNode then
        RowEndClearance.startNode = CpUtil.createNode('rowEndClearanceStart', 0, 0, 0)
    end
    return RowEndClearance.startNode
end

--- (early, late) pairs, smallest total first
function RowEndClearance:getShifts()
    local shifts = {}
    local n = math.floor(self.maxShift / self.shiftStep)
    for sum = 0, 2 * n do
        for early = math.min(sum, n), math.max(0, sum - n), -1 do
            table.insert(shifts, { early * self.shiftStep, (sum - early) * self.shiftStep })
        end
    end
    return shifts
end

--- Poses from the vehicle straight to where the implements are raised, then along the calculated turn from there,
--- with the current shift of the row ends.
---@return table poses
---@return number length of the run-out
function RowEndClearance:getPoses()
    local workEndNode = self.turnContext.workEndNode
    local dx, _, dz = localToLocal(self.vehicle:getAIDirectionNode(), workEndNode, 0, 0, 0)
    local frontMarker, backMarker = self.driveStrategy:getFrontAndBackMarkers()
    local raiseMarker = self.driveStrategy:getImplementRaiseLate() and backMarker or frontMarker
    local runOut = math.max(0, -(dz + raiseMarker))
    local startNode = getStartNode()
    local x, y, z = localToWorld(workEndNode, dx, 0, dz + runOut)
    setTranslation(startNode, x, y, z)
    local _, yRot, _ = getWorldRotation(workEndNode)
    setRotation(startNode, 0, yRot, 0)
    local turnCourse = CourseTurn.createCalculatedTurnManeuver(self.vehicle, self.driveStrategy, self.turnContext,
            startNode, self.turningRadius, self.workWidth, self.steeringLength):getCourse()
    local points = {}
    x, _, z = localToWorld(workEndNode, dx, 0, dz)
    table.insert(points, { x = x, z = z })
    -- the turn may not start here: moved back to stay on the field, it begins reversing from here
    x, _, z = getWorldTranslation(startNode)
    table.insert(points, { x = x, z = z })
    for _, p in ipairs(RigSweep.getCoursePoints(turnCourse)) do
        table.insert(points, p)
    end
    return self:cutReverseEnding(self.sweep:getPoses(points, self.towedYRot)), runOut
end

--- A turn ending in reverse ends when the implements lower, with the vehicle at vehicleAtTurnEndNode, before the
--- end of its course.
---@return table poses up to there
function RowEndClearance:cutReverseEnding(poses)
    local node = self.turnContext.vehicleAtTurnEndNode
    local _, y, _ = getWorldTranslation(node)
    local first = #poses + 1
    while first > 1 and poses[first - 1].rev do
        first = first - 1
    end
    for i = first, #poses do
        local _, _, dz = worldToLocal(node, poses[i].x, y, poses[i].z)
        if dz < -self.loweringOverrun then
            for j = #poses, i, -1 do
                table.remove(poses, j)
            end
            break
        end
    end
    return poses
end

--- Shift the row ends until the run-out and the calculated turn are clear.
function RowEndClearance:check()
    self.towedYRot = self.sweep:getTowedImplementYRot()
    local firstHit
    for _, shift in ipairs(self:getShifts()) do
        local early, late = shift[1], shift[2]
        self.turnContext:shiftRowEnds(early, late)
        local poses, runOut = self:getPoses()
        local ix, objectName, alreadyTouching = self.sweep:findFirstCollision(poses)
        if not firstHit and alreadyTouching then
            self:debug('already within %.1f m of %s, ignoring it until clear', self.clearance, alreadyTouching)
        end
        if not ix then
            self.early, self.late = early, late
            if firstHit then
                self:debug('%s %.1f m ahead (%s), ending the row %.1f m early and starting the next %.1f m late',
                        firstHit.objectName, firstHit.d, firstHit.inRunOut and 'run-out' or 'turn', early, late)
            else
                self:debug('run-out (%.1f m) and turn clear', runOut)
            end
            return
        end
        firstHit = firstHit or { objectName = objectName, d = poses[ix].d, runOut = runOut,
                                 inRunOut = poses[ix].d <= runOut }
    end
    self.blocked = true
    self.objectName = firstHit.objectName
    self.early = firstHit.inRunOut and (firstHit.runOut - firstHit.d + self.stopDistance) or 0
    self.late = 0
    self.turnContext:shiftRowEnds(self.early, self.late)
    self:debug('%s %.1f m ahead (%s), no calculated turn clears it, ending the row %.1f m early for a pathfinder turn',
            firstHit.objectName, firstHit.d, firstHit.inRunOut and 'run-out' or 'turn', self.early)
end

---@return boolean true if an object is near enough to the row end to change the turn
function RowEndClearance:isObstacleNear()
    return self.blocked or self.early > 0 or self.late > 0
end

---@return string|nil name of the static object the rig would hit following course from where it is now
function RowEndClearance:findObjectOnCourse(course)
    local poses = self:cutReverseEnding(self.sweep:getPoses(RigSweep.getCoursePoints(course),
            self.sweep:getTowedImplementYRot()))
    local ix, objectName = self.sweep:findFirstCollision(poses)
    if ix then
        self:debug('%s %.1f m along the turn course', objectName, poses[ix].d)
        return objectName
    end
end

function RowEndClearance:draw()
    self.sweep:draw()
end
