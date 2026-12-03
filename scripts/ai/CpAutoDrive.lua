--- Applies the AutoDrive section of a Courseplay job to the vehicle's AutoDrive state.
--- AutoDrive takes over a job stopped empty or full (onCpEmpty, onCpFull) with its current mode and
--- destinations, and hands the vehicle back only within 30 m of its first destination.
CpAutoDrive = {}

--- Values of the adHandover job parameter.
CpAutoDrive.HANDOVER_OFF = 0
CpAutoDrive.HANDOVER_REFILL = 1
CpAutoDrive.HANDOVER_UNLOAD = 2

--- AutoDrive:StartDriving() destination for the vehicle's park destination.
CpAutoDrive.PARK_DESTINATION = -3

CpAutoDrive.settingNames = {"adHandover", "adTarget", "adReturn", "adPark"}

function CpAutoDrive.isAvailable()
	return FS25_AutoDrive ~= nil and FS25_AutoDrive.AutoDrive ~= nil and FS25_AutoDrive.ADGraphManager ~= nil
end

local function getStateModule(vehicle)
	return vehicle and vehicle.ad and vehicle.ad.stateModule
end

local function hasSettings(jobParameters)
	return jobParameters ~= nil and jobParameters.adHandover ~= nil
end

--- AutoDrive destination names, nearest to x, z first, or sorted by name without a position.
---@return string[]
function CpAutoDrive.getDestinationNames(x, z)
	local names = {}
	if not CpAutoDrive.isAvailable() then
		return names
	end
	local graph = FS25_AutoDrive.ADGraphManager
	local destinations, found = {}, {}
	for _, marker in pairs(graph:getMapMarkers()) do
		local point = graph:getWayPointById(marker.id)
		if point and marker.name and not found[marker.name] then
			found[marker.name] = true
			local distance = x and MathUtil.vector2Length(point.x - x, point.z - z) or 0
			table.insert(destinations, {name = marker.name, distance = distance})
		end
	end
	table.sort(destinations, function(a, b)
		if a.distance ~= b.distance then
			return a.distance < b.distance
		end
		return a.name < b.name
	end)
	for i, destination in ipairs(destinations) do
		names[i] = destination.name
	end
	return names
end

---@return number|nil AutoDrive map marker index of the destination
function CpAutoDrive.getMarkerIndex(name)
	if name == nil or name == CpAIParameterAutoDriveDestination.NONE or not CpAutoDrive.isAvailable() then
		return nil
	end
	local marker = FS25_AutoDrive.ADGraphManager:getMapMarkerByName(name)
	return marker and marker.markerIndex
end

--- Position of the destination's waypoint and the heading AutoDrive leaves it with.
---@return number|nil x
---@return number|nil z
---@return number|nil yRotation
function CpAutoDrive.getDestinationPosition(name)
	if CpAutoDrive.getMarkerIndex(name) == nil then
		return
	end
	local graph = FS25_AutoDrive.ADGraphManager
	local point = graph:getWayPointById(graph:getMapMarkerByName(name).id)
	if point == nil then
		return
	end
	local nextPoint = point.out and point.out[1] and graph:getWayPointById(point.out[1])
	local previousPoint = point.incoming and point.incoming[1] and graph:getWayPointById(point.incoming[1])
	local yRotation
	if nextPoint then
		yRotation = MathUtil.getYRotationFromDirection(nextPoint.x - point.x, nextPoint.z - point.z)
	elseif previousPoint then
		yRotation = MathUtil.getYRotationFromDirection(point.x - previousPoint.x, point.z - previousPoint.z)
	end
	return point.x, point.z, yRotation
end

--- Where a full unloader hands over to AutoDrive: the start and return point, where AutoDrive hands back.
---@return boolean true if AutoDrive unloads for the job
---@return number|nil x
---@return number|nil z
---@return number|nil yRotation
function CpAutoDrive.getUnloadHandoverPosition(jobParameters)
	if not hasSettings(jobParameters) or not CpAutoDrive.isAvailable()
			or jobParameters.adHandover:getValue() ~= CpAutoDrive.HANDOVER_UNLOAD then
		return false
	end
	return true, CpAutoDrive.getDestinationPosition(jobParameters.adReturn:getValue())
end

--- Jobs that restart only near the field need AutoDrive to hand back near it.
---@return boolean false if the start and return point is more than maxDistance from the field
function CpAutoDrive.isReturnPointNearField(jobParameters, fieldPolygon, maxDistance)
	local isAutoDriveUnload, x, z = CpAutoDrive.getUnloadHandoverPosition(jobParameters)
	if not isAutoDriveUnload or x == nil or fieldPolygon == nil
			or CpMathUtil.isPointInPolygon(fieldPolygon, x, z)
			or CpMathUtil.isWithinDistanceToPolygon(fieldPolygon, x, z, maxDistance) then
		return true
	end
	jobParameters.adReturn:setIsValid(false)
	return false
end

--- Copies the AutoDrive section between parameters of the same job type.
function CpAutoDrive.copySettings(jobParameters, otherJobParameters)
	if not hasSettings(jobParameters) or not hasSettings(otherJobParameters) or jobParameters == otherJobParameters then
		return
	end
	for _, name in ipairs(CpAutoDrive.settingNames) do
		if jobParameters[name] and otherJobParameters[name] then
			jobParameters[name]:copy(otherJobParameters[name])
		end
	end
end

--- Parameters of the vehicle's own job of this type, the one AutoDrive restarts.
local function getVehicleJobParameters(job, vehicle)
	local jobParameters = job:getCpJobParameters()
	if jobParameters and jobParameters.getSettings and vehicle then
		return jobParameters.getSettings(vehicle)
	end
end

--- Fills empty destinations with the vehicle's current AutoDrive destinations.
function CpAutoDrive.prefillDestinations(jobParameters, vehicle)
	local state = getStateModule(vehicle)
	if state == nil or not hasSettings(jobParameters) then
		return
	end
	if jobParameters.adTarget:getValue() == CpAIParameterAutoDriveDestination.NONE and state:getSecondMarkerName() then
		jobParameters.adTarget:setValue(state:getSecondMarkerName())
	end
	if jobParameters.adReturn:getValue() == CpAIParameterAutoDriveDestination.NONE and state:getFirstMarkerName() then
		jobParameters.adReturn:setValue(state:getFirstMarkerName())
	end
end

---@return boolean isValid
---@return string|nil errorText
function CpAutoDrive.validate(jobParameters)
	if not hasSettings(jobParameters) or not CpAutoDrive.isAvailable() then
		return true
	end
	local used = {}
	for _, name in ipairs(CpAutoDrive.settingNames) do
		if jobParameters[name] then
			jobParameters[name]:setIsValid(true)
		end
	end
	if jobParameters.adHandover:getValue() ~= CpAutoDrive.HANDOVER_OFF then
		local useGiantsUnload = jobParameters.useGiantsUnload
		if useGiantsUnload and not useGiantsUnload:getIsDisabled() and useGiantsUnload:getValue() then
			jobParameters.adHandover:setIsValid(false)
			return false, g_i18n:getText("CP_error_autoDrive_giantsUnload")
		end
		table.insert(used, jobParameters.adTarget)
		table.insert(used, jobParameters.adReturn)
	end
	if jobParameters.adPark and jobParameters.adPark:getValue() ~= CpAIParameterAutoDriveDestination.NONE then
		table.insert(used, jobParameters.adPark)
	end
	for _, setting in ipairs(used) do
		local name = setting:getValue()
		if name == CpAIParameterAutoDriveDestination.NONE then
			setting:setIsValid(false)
			local title = string.gsub(setting:getTitle(), "%s*:%s*$", "")
			return false, string.format(g_i18n:getText("CP_error_autoDrive_noDestination"), title)
		elseif CpAutoDrive.getMarkerIndex(name) == nil then
			setting:setIsValid(false)
			return false, string.format(g_i18n:getText("CP_error_autoDrive_destinationNotFound"), name)
		end
	end
	return true
end

--- Selects the products the implements were last filled with for AutoDrive's load mode.
local function selectRefillFillTypes(vehicle, state)
	local autoDrive = FS25_AutoDrive.AutoDrive
	local supported = autoDrive.getValidSupportedFillTypesALfirst(vehicle)
	local fillTypes = {}
	for _, unit in ipairs(autoDrive.getAllUnits(vehicle) or {}) do
		if unit.getFillUnits then
			for fillUnitIndex in ipairs(unit:getFillUnits()) do
				local fillType = unit:getFillUnitLastValidFillType(fillUnitIndex)
				if fillType ~= FillType.UNKNOWN and table.contains(supported, fillType)
						and not table.contains(fillTypes, fillType) then
					table.insert(fillTypes, fillType)
				end
			end
		end
	end
	if #fillTypes == 0 then
		return
	end
	state:setFillType(fillTypes[1])
	for _, fillType in ipairs(fillTypes) do
		if not table.contains(state:getSelectedFillTypes(), fillType) then
			state:setSelectedFillTypes(fillTypes)
			return
		end
	end
end

--- Sets AutoDrive's mode, destinations and Courseplay restart for a handover. Server only.
local function configureHandover(vehicle, state, handover, targetName, returnName)
	local autoDrive, stateModule = FS25_AutoDrive.AutoDrive, FS25_AutoDrive.ADStateModule
	state:setMode(handover == CpAutoDrive.HANDOVER_REFILL and autoDrive.MODE_LOAD or autoDrive.MODE_PICKUPANDDELIVER)
	if state:getFirstMarkerName() ~= returnName then
		state:setFirstMarkerByName(returnName)
	end
	if state:getSecondMarkerName() ~= targetName then
		state:setSecondMarkerByName(targetName)
	end
	state:setAutomaticPickupTarget(false)
	state:setAutomaticUnloadTarget(false)
	if state:getUsedHelper() ~= stateModule.HELPER_CP then
		state:setUsedHelper(stateModule.HELPER_CP)
	end
	state:setStartHelper(true)
	--- With a loop count, pick up and deliver parks at its target instead of returning to the first destination.
	if state:getLoopCounter() ~= 0 then
		state:setLoopCounter(0)
	end
	if handover == CpAutoDrive.HANDOVER_REFILL then
		selectRefillFillTypes(vehicle, state)
	end
end

--- Applies the job's handover to AutoDrive. Server only.
function CpAutoDrive.onJobStarted(job, vehicle)
	local jobParameters = job:getCpJobParameters()
	if not hasSettings(jobParameters) or not CpAutoDrive.isAvailable() then
		return
	end
	if not job:getIsHudJob() then
		CpAutoDrive.copySettings(getVehicleJobParameters(job, vehicle), jobParameters)
	end
	local state = getStateModule(vehicle)
	local handover = jobParameters.adHandover:getValue()
	if state == nil or state:isActive() or handover == CpAutoDrive.HANDOVER_OFF then
		return
	end
	configureHandover(vehicle, state, handover, jobParameters.adTarget:getValue(), jobParameters.adReturn:getValue())
	job:debug("AutoDrive set to mode %d, target %s, return to %s", state:getMode(),
		tostring(state:getSecondMarkerName()), tostring(state:getFirstMarkerName()))
end

--- Started too far from the field, AutoDrive drives the job's vehicle there first.
---@return boolean true if the job unloads with AutoDrive and its start and return point is close to the field
function CpAutoDrive.getCanDriveToField(vehicle, job)
	local jobParameters = job:getCpJobParameters()
	local maxDistance = job.minStartDistanceToField
	local fieldPolygon = vehicle:cpGetFieldPolygon()
	local state = getStateModule(vehicle)
	if maxDistance == nil or fieldPolygon == nil or state == nil or state:isActive() then
		return false
	end
	local isAutoDriveUnload, x = CpAutoDrive.getUnloadHandoverPosition(jobParameters)
	if not isAutoDriveUnload or x == nil or not CpAutoDrive.validate(jobParameters)
			or not CpAutoDrive.isReturnPointNearField(jobParameters, fieldPolygon, maxDistance) then
		return false
	end
	local vx, _, vz = getWorldTranslation(vehicle.rootNode)
	return not CpMathUtil.isPointInPolygon(fieldPolygon, vx, vz)
		and not CpMathUtil.isWithinDistanceToPolygon(fieldPolygon, vx, vz, maxDistance)
end

--- Sends the vehicle to the job's start and return point with AutoDrive, from the server or a client.
function CpAutoDrive.requestDriveToField(vehicle, job)
	local jobParameters = job:getCpJobParameters()
	local handover, targetName, returnName = jobParameters.adHandover:getValue(),
		jobParameters.adTarget:getValue(), jobParameters.adReturn:getValue()
	if vehicle.isServer then
		CpAutoDrive.driveToField(vehicle, handover, targetName, returnName)
	else
		g_client:getServerConnection():sendEvent(
			CpAutoDriveDriveToFieldEvent.new(vehicle, handover, targetName, returnName))
	end
end

--- Pick up and deliver, started with room left, drives to its start and return point and starts Courseplay there.
--- Server only.
function CpAutoDrive.driveToField(vehicle, handover, targetName, returnName)
	local state = getStateModule(vehicle)
	if state == nil or state:isActive() or not CpAutoDrive.isAvailable() then
		return
	end
	configureHandover(vehicle, state, handover, targetName, returnName)
	CpUtil.debugVehicle(CpDebug.DBG_FIELDWORK, vehicle, "AutoDrive drives to %s, Courseplay starts there", returnName)
	state:getCurrentMode():start()
end

local function getParkIndex(job)
	local jobParameters = job:getCpJobParameters()
	return jobParameters and jobParameters.adPark and CpAutoDrive.getMarkerIndex(jobParameters.adPark:getValue())
end

--- Before the stop event: AutoDrive's own park at job end, when enabled there, goes to the job's park destination.
--- Server only.
function CpAutoDrive.onJobStopping(job, vehicle, event)
	local state = getStateModule(vehicle)
	local parkIndex = getParkIndex(job)
	if event == "onCpFinished" and state and parkIndex then
		state:setParkDestinationAtJobFinished(parkIndex)
	end
end

--- After the stop event: parks a finished job with AutoDrive, unless AutoDrive already took over. Server only.
function CpAutoDrive.onJobStopped(job, vehicle, event)
	local state = getStateModule(vehicle)
	local parkIndex = getParkIndex(job)
	if event ~= "onCpFinished" or state == nil or parkIndex == nil or state:isActive() then
		return
	end
	vehicle.ad.onRouteToRefuel = false
	vehicle.ad.onRouteToRepair = false
	vehicle.ad.restartCP = false
	--- AutoDrive would otherwise hand the parked vehicle back to Courseplay.
	state:setStartHelper(false)
	job:debug("Job finished, AutoDrive parks at %s", job:getCpJobParameters().adPark:getValue())
	FS25_AutoDrive.AutoDrive:StartDriving(vehicle, nil, CpAutoDrive.PARK_DESTINATION)
end

---@return string|nil what AutoDrive does for the job, for the HUD
function CpAutoDrive.getHudText(jobParameters)
	if not hasSettings(jobParameters) or not CpAutoDrive.isAvailable() then
		return nil
	end
	local handover = jobParameters.adHandover:getValue()
	if handover == CpAutoDrive.HANDOVER_REFILL then
		return string.format(g_i18n:getText("CP_autoDrive_hud_refill"), jobParameters.adTarget:getString())
	elseif handover == CpAutoDrive.HANDOVER_UNLOAD then
		return string.format(g_i18n:getText("CP_autoDrive_hud_unload"), jobParameters.adTarget:getString())
	elseif jobParameters.adPark and jobParameters.adPark:getValue() ~= CpAIParameterAutoDriveDestination.NONE then
		return string.format(g_i18n:getText("CP_autoDrive_hud_park"), jobParameters.adPark:getString())
	end
end
