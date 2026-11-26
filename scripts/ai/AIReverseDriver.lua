--[[
This file is part of Courseplay (https://github.com/Courseplay/courseplay)
Copyright (C) 2021 Satis, Peter Vaiko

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

The AIReverseDriver takes over the steering if there is a towed implement
or a trailer to be reversed.

We control the Giants vehicles by passing a goal point (in the vehicle's reference frame)
to the AIVehicleUtil.driveToPoint() function. The goal point is calculated by the
PurePursuitController and when driving forward or backward without a towed implement,
it can directly be used.

When driving backwards with a towed implement, we want the implement to follow the path
so the PurePursuitController uses a reference node on the implement to calculate a goal point
towards which the implement needs to be steered to stay on the path.

We can't use this goal point to directly control the tractor, we need to calculate a
'virtual' goal point for the tractor to be able to use AIVehicleUtil.driveToPoint().

This works by calculating the hitch angle (angle between the tractor and the trailer) that
would result in turning the implement towards the goal point. For the details, see the
papers referenced below.

]]--

---@class AIReverseDriver
AIReverseDriver = CpObject()

-- The controller never asks for more than 35 degrees, past this the implement can't be straightened in reverse
AIReverseDriver.jackknifeAngle = math.rad(65)
AIReverseDriver.jackknifeTimeMs = 1500
-- pull forward until the implement is within this angle, or for at most this distance
AIReverseDriver.straightenedAngle = math.rad(15)
AIReverseDriver.maxStraighteningDistance = 20
-- per course, after this many the course can't be reversed with this implement
AIReverseDriver.maxStraighteningAttempts = 3

---@param course Course
function AIReverseDriver:init(vehicle, ppc)
    self.vehicle = vehicle
    self.settings = vehicle:getCpSettings()
    ---@type PurePursuitController
    self.ppc = ppc
    self.jackknifed = CpDelayedBoolean()
    self.straightening = false
    self.straighteningAttempts = 0
    -- the main implement (towed) or trailer we are controlling
    self.reversingImplement = AIUtil.getFirstReversingImplementWithWheels(self.vehicle)
    if self.reversingImplement then
        self.steeringLength = AIUtil.getTowBarLength(self.vehicle) or 3
        self:setReversingProperties(self.reversingImplement)
    else
        self:debug('No towed implement found.')
    end
    self:debug('AIReverseDriver created.')
    -- TODO_22
    -- handle HookLift
end

function AIReverseDriver:debug(...)
    CpUtil.debugVehicle(CpDebug.DBG_REVERSE, self.vehicle, ...)
end

--- Drive data while the PPC follows a reverse course with a towed implement. When the implement jackknifes,
--- pulls forward (moveForwards true) to straighten it before reversing again.
---@return number|nil, number|nil, boolean, number gx, gz, moveForwards, maxSpeed; nil if the PPC can reverse alone
function AIReverseDriver:getDriveData()
    if self.reversingImplement == nil then
        -- no wheeled implement, simple reversing the PPC can handle by itself
        return nil
    end

    -- if there's a reverser node on the tool, use that, otherwise the steering node
    -- the reverser direction node, if exists, works better for tools with offset or for
    -- rotating plows where it remains oriented and placed correctly
    local trailerNode = AIVehicleUtil.getAIToolReverserDirectionNode(self.vehicle) or self.reversingImplement.steeringAxleNode
    local trailerFrontNode = self.reversingImplement.reversingProperties.frontNode

    local tx, ty, tz = self.ppc:getGoalPointPosition()
    local lxTrailer, lzTrailer = AIVehicleUtil.getDriveDirection(trailerNode, tx, ty, tz)
    self:showDirection(trailerNode, lxTrailer, lzTrailer, 1, 0, 0)

    local maxTractorAngle = math.rad(75)

    -- for articulated vehicles use the articulated axis' rotation node as it is a better indicator or the
    -- vehicle's orientation than the direction node which often turns/moves with an articulated vehicle part
    -- TODO: consolidate this with AITurn:getTurnNode() and if getAIDirectionNode() considers this already
    local tractorNode
    local useArticulatedAxisRotationNode = SpecializationUtil.hasSpecialization(ArticulatedAxis, self.vehicle.specializations) and self.vehicle.spec_articulatedAxis.rotationNode
    if useArticulatedAxisRotationNode then
        tractorNode = self.vehicle.spec_articulatedAxis.rotationNode
    else
        tractorNode = self.vehicle:getAIDirectionNode()
    end

    local hitchAngle = self:getHitchAngle(tractorNode, trailerNode)
    if not self.straightening and not self.gaveUpStraightening and
            self.jackknifed:get(math.abs(hitchAngle) > self.jackknifeAngle, self.jackknifeTimeMs) then
        self:startStraightening(hitchAngle)
    end
    if self.straightening then
        local gx, gz, moveForwards, maxSpeed = self:straighten(hitchAngle)
        if gx then
            return gx, gz, moveForwards, maxSpeed
        end
    end

    local lx, lz, angleDiff

    if self.reversingImplement.reversingProperties.isPivot then
        -- The trailer/implement has a front axle (or dolly) with a draw bar.
        -- The current Courseplay dev team has no idea how this works :), this is magic
        -- from the old code, written by Satissis (Claus).
        -- TODO: adapt a documented algorithm for these trailers
        local xTrailer, yTrailer, zTrailer = getWorldTranslation(trailerNode);
        local xFrontNode, yFrontNode, zFrontNode = getWorldTranslation(trailerFrontNode)
        local lxFrontNode, lzFrontNode = AIVehicleUtil.getDriveDirection(trailerFrontNode, xTrailer, yTrailer, zTrailer)
        self:showDirection(trailerFrontNode, lxFrontNode, lzFrontNode, 0, 1, 0)

        local lxTractor, lzTractor = AIVehicleUtil.getDriveDirection(tractorNode, xFrontNode, yFrontNode, zFrontNode)
        self:showDirection(tractorNode, lxTractor, lzTractor, 0, 0.7, 0)

        local rotDelta = (self.reversingImplement.reversingProperties.nodeDistance *
                (0.5 - (0.023 * self.reversingImplement.reversingProperties.nodeDistance - 0.073)))
        local trailerToWaypointAngle = self:getLocalYRotationToPoint(trailerNode, tx, ty, tz, -1) * rotDelta
        trailerToWaypointAngle = CpMathUtil.clamp(trailerToWaypointAngle, -math.rad(90), math.rad(90))

        local dollyToTrailerAngle = self:getLocalYRotationToPoint(trailerFrontNode, xTrailer, yTrailer, zTrailer, -1)

        local tractorToDollyAngle = self:getLocalYRotationToPoint(tractorNode, xFrontNode, yFrontNode, zFrontNode, -1)

        local rearAngleDiff = (dollyToTrailerAngle - trailerToWaypointAngle)
        rearAngleDiff = CpMathUtil.clamp(rearAngleDiff, -math.rad(45), math.rad(45))

        local frontAngleDiff = (tractorToDollyAngle - dollyToTrailerAngle)
        frontAngleDiff = CpMathUtil.clamp(frontAngleDiff, -math.rad(45), math.rad(45))

        angleDiff = (frontAngleDiff - rearAngleDiff) *
                (1.5 - (self.reversingImplement.reversingProperties.nodeDistance * 0.4 - 0.9) + rotDelta)
        angleDiff = CpMathUtil.clamp(angleDiff, -math.rad(45), math.rad(45))

        lx, lz = MathUtil.getDirectionFromYRotation(angleDiff)
    else
        -- the trailer/implement is like a semi-trailer, has a rear axle only, the front of the implement
        -- is supported by the tractor
        local crossTrackError, orientationError, curvatureError, currentHitchAngle = self:calculateErrors(tractorNode, trailerNode)
        angleDiff = self:calculateHitchCorrectionAngle(crossTrackError, orientationError, curvatureError, currentHitchAngle)
        angleDiff = CpMathUtil.clamp(angleDiff, -maxTractorAngle, maxTractorAngle)

        lx, lz = MathUtil.getDirectionFromYRotation(angleDiff)
    end

    self:showDirection(tractorNode, lx, lz, 0.7, 0, 1)
    -- do a little bit of damping if using the articulated axis as lx tends to oscillate around 0 which results in the
    -- speed adjustment kicking in and slowing down the vehicle.
    if useArticulatedAxisRotationNode and math.abs(lx) < 0.04 then
        lx = 0
    end
    -- construct an artificial goal point to drive to
    lx, lz = -lx * self.ppc:getLookaheadDistance(), -lz * self.ppc:getLookaheadDistance()
    -- AIDriveStrategy wants a global position to drive to (which it later converts to local, but whatever...)
    local gx, _, gz = localToWorld(self.vehicle:getAIDirectionNode(), lx, 0, lz)
    return gx, gz, false, self.settings.reverseSpeed:getValue()
end

---@return number, number angle between the tractor and the implement (0 when aligned), implement heading
function AIReverseDriver:getHitchAngle(tractorNode, trailerNode)
    local dx, _, dz = localDirectionToWorld(trailerNode, 0, 0, -1)
    local trailerAngle = MathUtil.getYRotationFromDirection(dx, dz)
    dx, _, dz = localDirectionToWorld(tractorNode, 0, 0, -1)
    local tractorAngle = MathUtil.getYRotationFromDirection(dx, dz)
    return CpMathUtil.getDeltaAngle(tractorAngle, trailerAngle), trailerAngle
end

function AIReverseDriver:startStraightening(hitchAngle)
    local course = self.ppc:getCourse()
    if course ~= self.straighteningCourse then
        self.straighteningCourse = course
        self.straighteningAttempts = 0
    end
    self.straighteningAttempts = self.straighteningAttempts + 1
    if self.straighteningAttempts > self.maxStraighteningAttempts then
        CpUtil.infoVehicle(self.vehicle, 'Implement jackknifed in reverse (hitch angle %.0f) %d times on this course, giving up',
                math.deg(hitchAngle), self.maxStraighteningAttempts)
        self.gaveUpStraightening = true
        self.vehicle:stopCurrentAIJob(AIMessageCpError.new())
        return
    end
    self:debug('Implement jackknifed (hitch angle %.0f), pulling forward to straighten it, attempt %d',
            math.deg(hitchAngle), self.straighteningAttempts)
    self.straightening = true
    local x, _, z = getWorldTranslation(self.vehicle:getAIDirectionNode())
    self.straighteningStartX, self.straighteningStartZ = x, z
    self.jackknifed:reset()
end

--- Drive straight forward, the implement follows and lines up behind the tractor.
---@return number|nil, number|nil, boolean, number gx, gz, moveForwards, maxSpeed; nil when done straightening
function AIReverseDriver:straighten(hitchAngle)
    local directionNode = self.vehicle:getAIDirectionNode()
    local x, _, z = getWorldTranslation(directionNode)
    local distance = MathUtil.vector2Length(x - self.straighteningStartX, z - self.straighteningStartZ)
    if math.abs(hitchAngle) < self.straightenedAngle or distance > self.maxStraighteningDistance then
        self:debug('Straightened to hitch angle %.0f after %.1f m, reversing again', math.deg(hitchAngle), distance)
        self.straightening = false
        return nil
    end
    local gx, _, gz = localToWorld(directionNode, 0, 0, self.ppc:getLookaheadDistance())
    return gx, gz, true, self.settings.reverseSpeed:getValue()
end

function AIReverseDriver:getLocalYRotationToPoint(node, x, y, z, direction)
    direction = direction or 1
    local dx, _, dz = worldToLocal(node, x, y, z)
    dx = dx * direction
    dz = dz * direction
    return MathUtil.getYRotationFromDirection(dx, dz)
end

function AIReverseDriver:showDirection(node, lx, lz, r, g, b)
    if CpDebug:isChannelActive(CpDebug.DBG_REVERSE, self.vehicle) then
        local x, y, z = getWorldTranslation(node)
        local tx, _, tz = localToWorld(node, lx * 5, y, lz * 5)
        DebugUtil.drawDebugLine(x, y + 5, z, tx, y + 5, tz, r or 1, g or 0, b or 0)
    end
end

--- Another Claus magic code to determine if the trailer has a front axle and find a node
--- for it to control.
---@param implement table implement.object
function AIReverseDriver:setReversingProperties(implement)
    if implement.reversingProperties and implement.reversingProperties.frontNode then
        return
    end
    self:debug('setReversingProperties for %s', CpUtil.getName(implement))

    implement.reversingProperties = {}

    local attacherVehicle = self.reversingImplement:getAttacherVehicle()

    if attacherVehicle == self.vehicle or ImplementUtil.isAttacherModule(attacherVehicle) then
        implement.reversingProperties.frontNode = ImplementUtil.getRealTrailerFrontNode(implement)
    else
        implement.reversingProperties.frontNode = ImplementUtil.getRealDollyFrontNode(attacherVehicle)
        if implement.reversingProperties.frontNode then
            self:debug('--> self.reversingImplement %s has dolly', CpUtil.getName(implement))
        else
            self:debug('--> self.reversingImplement %s has invalid dolly -> use implement own front node',
                    CpUtil.getName(implement))
            implement.reversingProperties.frontNode = ImplementUtil.getRealTrailerFrontNode(implement)
        end
    end

    implement.reversingProperties.nodeDistance = ImplementUtil.getRealTrailerDistanceToPivot(implement)
    self:debug("--> tz: %.1f real trailer distance to pivot: %s",
            implement.reversingProperties.nodeDistance, tostring(implement.steeringAxleNode))

    if implement.steeringAxleNode == implement.reversingProperties.frontNode then
        self:debug('--> implement.steeringAxleNode == implement.reversingProperties.frontNode')
        implement.reversingProperties.isPivot = false
    else
        implement.reversingProperties.isPivot = true
    end

    self:debug('--> isPivot=%s, frontNode=%s',
            tostring(implement.reversingProperties.isPivot), tostring(implement.reversingProperties.frontNode))
end

--- The reversing algorithm here is based on the papers:
---    Peter Ridley and Peter Corke. Load haul dump vehicle kinematics and control.
---        Journal of dynamic systems, measurement, and control, 125(1):54–59, 2003.
--- and
---    Amro Elhassan. Autonomous driving system for reversing an articulated vehicle, 2015
--- Calculate the path following errors (also called path disturbance inputs in the context of a controller)
function AIReverseDriver:calculateErrors(tractorNode, trailerNode)

    -- PPC already has the cross track error (lateral error)
    local crossTrackError = self.ppc:getCrossTrackError() --+ self.settings.toolOffsetX:getValue()

    -- Calculate the orientation error, the angle between the trailers current direction and
    -- the path direction
    local referencePathAngle = self.ppc:getCurrentWaypointYRotation()

    local currentHitchAngle, trailerAngle = self:getHitchAngle(tractorNode, trailerNode)
    local orientationError = CpMathUtil.getDeltaAngle(trailerAngle, referencePathAngle)

    -- The curvature (1/r) error is between the curvature of the path and the curvature of the tractor-trailer.
    -- This is really needed only when we are trying to follow a curved path in reverse
    local curvature = (2 * math.sin(currentHitchAngle / 2)) / calcDistanceFrom(tractorNode, trailerNode)
    local currentWp = self.ppc:getCurrentWaypoint()
    local curvatureError = currentWp.curvature - curvature

    return crossTrackError, orientationError, curvatureError, currentHitchAngle
end

--- Based on the current errors, calculate the required correction (in controller terms, use different gains for
--- different disturbances to calculate the controller's output, which in our case is just an angle the tractor
--- needs to drive to, in the tractor's local coordinate system.)
function AIReverseDriver:calculateHitchCorrectionAngle(crossTrackError, orientationError, curvatureError, currentHitchAngle)
    -- the following constants must be tuned based on experiments.

    -- base cross track error gain. 0.6-0.7 for longer implements, 0.5 for shorter ones, should be adjusted based on
    -- the steering length
    local kXeBase = -0.5 - self.steeringLength / 50
    -- base orientation error gain
    local kOeBase = 6
    -- base curvature error gain. 0 for now, as currently we only drive straight reverse
    local kCeBase = 0

    -- gain correction
    local gainCorrection = 1.5

    local hitchAngle = gainCorrection * (
            kXeBase * crossTrackError +
                    kOeBase * orientationError +
                    kCeBase * curvatureError
    )
    local maxHitchAngle = math.rad(35)
    hitchAngle = CpMathUtil.clamp(hitchAngle, -maxHitchAngle, maxHitchAngle)

    local correctionAngle = -(hitchAngle - currentHitchAngle)

    if CpDebug:isChannelActive(CpDebug.DBG_REVERSE, self.vehicle) then
        local text = string.format('xte=%.1f oe=%.1f ce=%.1f current=%.1f reference=%.1f correction=%.1f',
                crossTrackError, math.deg(orientationError), curvatureError, math.deg(currentHitchAngle), math.deg(hitchAngle), math.deg(correctionAngle))
        setTextColor(1, 1, 0, 1)
        renderText(0.3, 0.3, 0.015, text)
    end

    return correctionAngle
end