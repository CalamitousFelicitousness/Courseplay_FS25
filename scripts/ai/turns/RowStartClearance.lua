--- Keeps the rig clear of static objects where it starts a row it drives to rather than turns into, like the first
--- row of the job. Implements unfold only at the end of the drive there, so this runs after they did, with the rig's
--- working outline. Starts the row later, by as little as needed, until the rig is clear where it lowers, then checks
--- the rest of the way there.
---@class RowStartClearance
RowStartClearance = CpObject()

---@param turnContext RowStartOrFinishContext
function RowStartClearance:init(vehicle, turnContext)
    self.vehicle = vehicle
    self.turnContext = turnContext
    self:measureRig()
end

--- Take the rig's outline as it is now, after folding or unfolding
function RowStartClearance:measureRig()
    self.sweep = RigSweep(self.vehicle, RowEndClearance.clearance)
end

function RowStartClearance:debug(...)
    CpUtil.debugVehicle(CpDebug.DBG_TURN, self.vehicle, 'Row start clearance: ' .. string.format(...))
end

---@return string|nil name of a static object the rig, aligned with the row, is on where it lowers or just after
function RowStartClearance:findObjectAtLoweringPoint()
    local node = self.turnContext.vehicleAtTurnEndNode
    local points = {}
    for _, d in ipairs({ 0, RowEndClearance.shiftStep }) do
        local x, _, z = localToWorld(node, 0, 0, d)
        table.insert(points, { x = x, z = z })
    end
    for _, pose in ipairs(self.sweep:getPoses(points)) do
        local objectName = self.sweep:findObjectAtPose(pose)
        if objectName then
            return objectName
        end
    end
end

--- Start the row late until the rig is clear where it lowers.
---@return number meters the row starts late
function RowStartClearance:check()
    local firstHit
    for late = 0, RowEndClearance.maxShift, RowEndClearance.shiftStep do
        self.turnContext:shiftRowEnds(0, late)
        local objectName = self:findObjectAtLoweringPoint()
        if not objectName then
            if firstHit then
                self:debug('%s at the lowering point, starting the row %.1f m late', firstHit, late)
            else
                self:debug('lowering point clear')
            end
            return late
        end
        firstHit = firstHit or objectName
    end
    self.turnContext:shiftRowEnds(0, 0)
    self:debug('%s at the lowering point, starting up to %.1f m late does not clear it', firstHit,
            RowEndClearance.maxShift)
    return 0
end

---@param startIx number first waypoint ahead of the vehicle
---@return string|nil name of the static object the rig would hit following course from where it is now
function RowStartClearance:findObjectOnCourse(course, startIx)
    local x, _, z = getWorldTranslation(self.vehicle:getAIDirectionNode())
    local points = { { x = x, z = z } }
    for i = startIx, course:getNumberOfWaypoints() do
        x, _, z = course:getWaypointPosition(i)
        table.insert(points, { x = x, z = z, rev = course:isReverseAt(i) })
    end
    local poses = self.sweep:getPoses(points, self.sweep:getTowedImplementYRot())
    local ix, objectName, alreadyTouching = self.sweep:findFirstCollision(poses)
    if alreadyTouching then
        self:debug('already within %.1f m of %s, ignoring it until clear', RowEndClearance.clearance, alreadyTouching)
    end
    if ix then
        self:debug('%s %.1f m along the way to the row start', objectName, poses[ix].d)
        return objectName
    end
    self:debug('way to the row start clear')
end

function RowStartClearance:draw()
    self.sweep:draw()
end
